//! Plane-based mesh cutting / splitting (`X`, `Y`, `Z`, part-local axes, or arbitrary
//! picked part planes) with direct conformal watertight capping and optional cylindrical
//! alignment pins & recessed sockets with configurable clearance tolerance.

use std::collections::HashMap;
use std::f32::consts::TAU;

use rapier3d::glamx::Vec3;

use crate::manifold::{ManifoldReport, repair_if_needed, weld_vertices};
use crate::model::{Aabb, Transform3x4, TriMesh, clamp_finite, orthonormal_basis, transform_point};
use crate::text_mesh::{point_in_ring, signed_area_2d, triangulate_loops};
use crate::voxel::MeshBvh;
use crate::{NestCraftError, Result};

#[path = "cut_joints.rs"]
mod cut_joints;
pub use cut_joints::{
    CastellatedAxis, CastellatedOptions, CutJointMode, JointPreview, LipGrooveOptions,
    LipGrooveStyle, preview_cut_castellated, preview_cut_lip_groove,
};

/// Signed-distance epsilon (mm) for classifying vertices as lying on the cut plane.
const PLANE_EPS: f64 = 1e-5;
/// Tolerance (mm) for identifying open boundary edges that lie on the cut plane.
const CAP_EDGE_PLANE_EPS: f64 = 1e-3;
/// Minimum 2D wall margin (mm) between a socket/pin rim and the cut cross-section perimeter.
const PIN_WALL_MARGIN_MM: f32 = 0.8;
/// Minimum 3D wall thickness (mm) behind a recessed socket bottom.
const SOCKET_BACK_WALL_MM: f32 = 0.6;
/// Minimum edge-to-edge spacing (mm) between neighboring alignment sockets.
const PIN_MIN_GAP_MM: f32 = 1.2;

/// Principal axis selector for World or Part-Local cutting planes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CutAxis {
    /// Cut perpendicular to the X axis (YZ plane).
    X,
    /// Cut perpendicular to the Y axis (XZ plane).
    Y,
    /// Cut perpendicular to the Z axis (XY plane).
    #[default]
    Z,
}

impl CutAxis {
    /// Unit axis vector `[x, y, z]`.
    #[must_use]
    pub fn unit_vec(self) -> [f32; 3] {
        match self {
            Self::X => [1.0, 0.0, 0.0],
            Self::Y => [0.0, 1.0, 0.0],
            Self::Z => [0.0, 0.0, 1.0],
        }
    }

    /// Coordinate index `0 = X`, `1 = Y`, `2 = Z`.
    #[must_use]
    pub fn index(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
            Self::Z => 2,
        }
    }
}

/// Which half(s) of the cut to retain.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CutKeep {
    /// Keep both positive (`+`) and negative (`-`) halves as separate parts.
    #[default]
    Both,
    /// Keep only the positive (`+`) half (`dot(p - origin, normal) >= 0`).
    Positive,
    /// Keep only the negative (`-`) half (`dot(p - origin, normal) <= 0`).
    Negative,
}

/// Which half carries the protruding male alignment pins (the opposite half gets recessed sockets).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PinSide {
    /// Male pins protrude from the `-` half into recessed sockets in the `+` half.
    #[default]
    Negative,
    /// Male pins protrude from the `+` half into recessed sockets in the `-` half.
    Positive,
}

/// Oriented 3D cutting plane defined by a world-space point `origin` and unit `normal`.
///
/// Points with `dot(p - origin, normal) >= 0` belong to the positive (`+`) half;
/// points with `dot(p - origin, normal) <= 0` belong to the negative (`-`) half.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CutPlane {
    /// Point lying on the plane in world millimetres.
    pub origin: [f32; 3],
    /// Unit normal vector pointing toward the positive (`+`) half.
    pub normal: [f32; 3],
}

impl CutPlane {
    /// Construct a world-axis cutting plane at `position_mm` along `axis`.
    #[must_use]
    pub fn from_world_axis(axis: CutAxis, position_mm: f32) -> Self {
        let pos = if position_mm.is_finite() { position_mm } else { 0.0 };
        let mut origin = [0.0_f32; 3];
        origin[axis.index()] = pos;
        Self {
            origin,
            normal: axis.unit_vec(),
        }
    }

    /// Construct a cutting plane aligned to an instance's local `X`, `Y`, or `Z` axis.
    ///
    /// `local_pos_mm` is the coordinate along the part's local `axis` (within `local_bounds`).
    #[must_use]
    pub fn from_local_axis(
        transform: &Transform3x4,
        local_bounds: Aabb,
        axis: CutAxis,
        local_pos_mm: f32,
    ) -> Self {
        let pos = if local_pos_mm.is_finite() { local_pos_mm } else { 0.0 };
        let mut local_origin = [
            0.5 * (local_bounds[0][0] + local_bounds[1][0]),
            0.5 * (local_bounds[0][1] + local_bounds[1][1]),
            0.5 * (local_bounds[0][2] + local_bounds[1][2]),
        ];
        local_origin[axis.index()] = pos;
        let origin = transform_point(transform, local_origin);

        let col = axis.index();
        let raw_n = Vec3::new(transform[0][col], transform[1][col], transform[2][col]);
        let normal = if raw_n.length_squared() > 1e-16 {
            raw_n.normalize().to_array()
        } else {
            axis.unit_vec()
        };
        Self { origin, normal }
    }

    /// Construct an arbitrary cutting plane from a point, normal vector, and normal offset (mm).
    pub fn from_point_normal(origin: [f32; 3], normal: [f32; 3], offset_mm: f32) -> Result<Self> {
        if !origin.iter().all(|v| v.is_finite()) || !normal.iter().all(|v| v.is_finite()) {
            return Err(NestCraftError::InvalidInput(
                "cut plane origin and normal must be finite".to_owned(),
            ));
        }
        let n_vec = Vec3::from_array(normal);
        if n_vec.length_squared() <= 1e-16 {
            return Err(NestCraftError::InvalidInput(
                "cut plane normal must be non-zero".to_owned(),
            ));
        }
        let n = n_vec.normalize().to_array();
        let off = if offset_mm.is_finite() { offset_mm } else { 0.0 };
        Ok(Self {
            origin: [
                origin[0] + n[0] * off,
                origin[1] + n[1] * off,
                origin[2] + n[2] * off,
            ],
            normal: n,
        })
    }

    /// Return the same geometric plane with inverted normal (swapping `+` and `-` halves).
    #[must_use]
    pub fn flipped(self) -> Self {
        Self {
            origin: self.origin,
            normal: [-self.normal[0], -self.normal[1], -self.normal[2]],
        }
    }

    /// Signed distance from `p` to this plane in `f64` millimetres.
    #[must_use]
    pub fn signed_distance_f64(&self, p: [f32; 3]) -> f64 {
        (f64::from(p[0]) - f64::from(self.origin[0])) * f64::from(self.normal[0])
            + (f64::from(p[1]) - f64::from(self.origin[1])) * f64::from(self.normal[1])
            + (f64::from(p[2]) - f64::from(self.origin[2])) * f64::from(self.normal[2])
    }

    /// Deterministic right-handed orthonormal basis `(u, v, n)` for this plane.
    #[must_use]
    pub fn basis(&self) -> ([f32; 3], [f32; 3], [f32; 3]) {
        let n = Vec3::from_array(self.normal).normalize_or(Vec3::Z).to_array();
        let (u, v) = orthonormal_basis(n);
        (u, v, n)
    }

    /// Project a 3D point onto this plane's 2D `(u, v)` coordinates.
    #[must_use]
    pub fn project_2d(&self, p: [f32; 3], u: [f32; 3], v: [f32; 3]) -> [f32; 2] {
        let d = Vec3::from_array(p) - Vec3::from_array(self.origin);
        [d.dot(Vec3::from_array(u)), d.dot(Vec3::from_array(v))]
    }

    /// Lift a 2D `(u, v)` point and normal offset `h` back to 3D world space.
    #[must_use]
    pub fn lift_3d(&self, uv: [f32; 2], h: f32, u: [f32; 3], v: [f32; 3], n: [f32; 3]) -> [f32; 3] {
        [
            self.origin[0] + u[0] * uv[0] + v[0] * uv[1] + n[0] * h,
            self.origin[1] + u[1] * uv[0] + v[1] * uv[1] + n[1] * h,
            self.origin[2] + u[2] * uv[0] + v[2] * uv[1] + n[2] * h,
        ]
    }
}

/// Configuration for cylindrical alignment pins and recessed sockets along the cut plane.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AlignmentPinOptions {
    /// Whether to generate alignment pins and matching sockets.
    pub enabled: bool,
    /// Target number of pins (`1..=6`).
    pub count: usize,
    /// Male pin outer diameter in millimetres (`1.0..=30.0`).
    pub diameter_mm: f32,
    /// Male pin protrusion height in millimetres (`1.0..=30.0`).
    pub height_mm: f32,
    /// Clearance tolerance in millimetres (`0.0..=2.0`) added radially and in depth to female sockets.
    pub tolerance_mm: f32,
    /// Lead-in chamfer at the male pin tip in millimetres (`0.0..=0.25 * diameter`).
    pub chamfer_mm: f32,
    /// Draft (taper) angle per side in degrees (`0.0..=30.0`, default `3.0`).
    ///
    /// Positive values taper the male pin narrower toward the tip and match the
    /// female socket slope so radial clearance stays constant along the pin.
    pub draft_deg: f32,
    /// Which half receives the protruding male pins (the opposite half gets recessed sockets).
    pub pin_side: PinSide,
    /// Radial cylinder segments (`8..=64`, default `24`).
    pub segments: u32,
}

impl Default for AlignmentPinOptions {
    fn default() -> Self {
        Self {
            enabled: false,
            count: 2,
            diameter_mm: 4.0,
            height_mm: 4.0,
            tolerance_mm: 0.25,
            chamfer_mm: 0.4,
            draft_deg: 3.0,
            pin_side: PinSide::Negative,
            segments: 24,
        }
    }
}

impl AlignmentPinOptions {
    /// Return a sanitized copy with all fields clamped to safe geometric bounds.
    #[must_use]
    pub fn sanitized(self) -> Self {
        let diameter_mm = clamp_finite(self.diameter_mm, 4.0, 1.0, 30.0);
        let height_mm = clamp_finite(self.height_mm, 4.0, 1.0, 30.0);
        let tolerance_mm = clamp_finite(self.tolerance_mm, 0.25, 0.0, 2.0);
        let max_chamfer = (diameter_mm * 0.25).min(height_mm * 0.35);
        let chamfer_mm = clamp_finite(self.chamfer_mm, 0.4, 0.0, max_chamfer);
        let draft_deg = clamp_finite(self.draft_deg, 3.0, 0.0, 30.0);
        Self {
            enabled: self.enabled,
            count: self.count.clamp(1, 6),
            diameter_mm,
            height_mm,
            tolerance_mm,
            chamfer_mm,
            draft_deg,
            pin_side: self.pin_side,
            segments: self.segments.clamp(8, 64),
        }
    }
}

/// Configuration options for [`split_mesh_by_plane`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CutOptions {
    /// Which half(s) to retain.
    pub keep: CutKeep,
    /// Which interlocking joint geometry to generate along the split plane.
    ///
    /// Note: if `joint_mode` is [`CutJointMode::None`] and `pins.enabled` is `true`,
    /// cylindrical alignment pins are still generated for backward compatibility.
    pub joint_mode: CutJointMode,
    /// Optional cylindrical alignment pin & socket settings.
    pub pins: AlignmentPinOptions,
    /// Optional perimeter lip & groove settings.
    pub lip_groove: LipGrooveOptions,
    /// Optional castellated (square-wave / finger joint) settings.
    pub castellated: CastellatedOptions,
    /// Automatically run [`crate::manifold::repair_mesh`] if a resulting half is not watertight manifold.
    pub auto_repair: bool,
}

impl Default for CutOptions {
    fn default() -> Self {
        Self {
            keep: CutKeep::Both,
            joint_mode: CutJointMode::None,
            pins: AlignmentPinOptions::default(),
            lip_groove: LipGrooveOptions::default(),
            castellated: CastellatedOptions::default(),
            auto_repair: true,
        }
    }
}

/// Geometric description of a placed alignment pin/socket pair on the cut plane.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlacedPin {
    /// Pin center on the cut plane in world millimetres.
    pub center_world: [f32; 3],
    /// Pin center in the cut plane's 2D `(u, v)` coordinates.
    pub uv: [f32; 2],
    /// Male pin base radius (mm).
    pub radius_mm: f32,
    /// Male pin tip radius before chamfer (mm), narrowed when `draft_deg > 0`.
    pub tip_radius_mm: f32,
    /// Female socket opening radius (`radius_mm + tolerance_mm`).
    pub socket_radius_mm: f32,
    /// Female socket bottom radius (mm), matching the pin taper slope.
    pub socket_tip_radius_mm: f32,
    /// Male pin protrusion length (mm).
    pub height_mm: f32,
    /// Female socket depth (`height_mm + tolerance_mm`).
    pub socket_depth_mm: f32,
}

/// Output mesh and manifold report for one side of a plane split.
#[derive(Debug, Clone)]
pub struct CutSideOutput {
    /// Resulting watertight triangle mesh.
    pub mesh: TriMesh,
    /// Manifold diagnostics on the final mesh.
    pub report: ManifoldReport,
    /// Whether `repair_mesh` was applied.
    pub repaired: bool,
}

/// Output of [`split_mesh_by_plane`].
#[derive(Debug, Clone)]
pub struct CutResult {
    /// Positive half (`dot(p - origin, normal) >= 0`), if requested and non-empty.
    pub positive: Option<CutSideOutput>,
    /// Negative half (`dot(p - origin, normal) <= 0`), if requested and non-empty.
    pub negative: Option<CutSideOutput>,
    /// Alignment pins placed on the cut plane (empty if disabled or none fit).
    pub placed_pins: Vec<PlacedPin>,
    /// Optional diagnostic note when fewer pins than requested could fit or a joint was skipped.
    pub skipped_pins_reason: Option<String>,
    /// Concise summary of the generated joint feature (e.g. `"step lip & groove"` or `"castellated joint (5 teeth)"`).
    pub joint_summary: Option<String>,
}

/// Split a world-space [`TriMesh`] along `plane` into capped watertight positive and/or negative halves.
pub fn split_mesh_by_plane(
    mesh: &TriMesh,
    plane: &CutPlane,
    options: &CutOptions,
) -> Result<CutResult> {
    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        return Err(NestCraftError::InvalidInput(
            "cannot split an empty mesh".to_owned(),
        ));
    }
    let norm_plane = CutPlane::from_point_normal(plane.origin, plane.normal, 0.0)?;
    let effective_joint = match options.joint_mode {
        CutJointMode::None if options.pins.enabled => CutJointMode::Pins,
        other => other,
    };
    match effective_joint {
        CutJointMode::LipAndGroove => {
            return cut_joints::split_lip_and_groove(
                mesh,
                &norm_plane,
                options.keep,
                &options.lip_groove,
                options.auto_repair,
            );
        }
        CutJointMode::Castellated => {
            return cut_joints::split_castellated(
                mesh,
                &norm_plane,
                options.keep,
                &options.castellated,
                options.auto_repair,
            );
        }
        CutJointMode::None | CutJointMode::Pins => {}
    }

    let (u, v, n) = norm_plane.basis();

    let (pos_raw, neg_raw) = clip_mesh_by_plane(mesh, &norm_plane);
    let has_pos = !pos_raw.indices.is_empty();
    let has_neg = !neg_raw.indices.is_empty();

    if !has_pos && !has_neg {
        return Err(NestCraftError::InvalidInput(
            "mesh produced no triangles after plane split".to_owned(),
        ));
    }

    // If the plane does not intersect the mesh (everything lies strictly on one side),
    // return the intact mesh on whichever side it occupies without unnecessary remeshing.
    if !has_pos || !has_neg {
        let pins_note = if effective_joint == CutJointMode::Pins {
            Some("Cut plane does not intersect this part (no cross-section for pins)".to_owned())
        } else {
            None
        };
        let side_out = finalize_side_mesh(mesh.clone(), options.auto_repair);
        let positive = if has_pos && matches!(options.keep, CutKeep::Both | CutKeep::Positive) {
            Some(side_out.clone())
        } else {
            None
        };
        let negative = if has_neg && matches!(options.keep, CutKeep::Both | CutKeep::Negative) {
            Some(side_out)
        } else {
            None
        };
        return Ok(CutResult {
            positive,
            negative,
            placed_pins: Vec::new(),
            skipped_pins_reason: pins_note,
            joint_summary: None,
        });
    }

    let pos_welded = weld_raw_mesh(&pos_raw.positions, &pos_raw.indices);
    let neg_welded = weld_raw_mesh(&neg_raw.positions, &neg_raw.indices);

    let pos_loops = extract_cut_loops(&pos_welded.positions, &pos_welded.indices, &norm_plane, u, v);
    let neg_loops = extract_cut_loops(&neg_welded.positions, &neg_welded.indices, &norm_plane, u, v);

    let mut pin_opts = options.pins.sanitized();
    pin_opts.enabled = effective_joint == CutJointMode::Pins;
    let (placed_pins, skipped_pins_reason) = if pin_opts.enabled {
        // Use the common cross-section loops (prefer whichever side has loops, typically identical).
        let ref_loops: Vec<Vec<[f32; 2]>> = if !pos_loops.is_empty() {
            pos_loops.iter().map(|l| l.uv.clone()).collect()
        } else {
            neg_loops.iter().map(|l| l.uv.clone()).collect()
        };
        plan_alignment_pins(
            &ref_loops,
            &pos_welded,
            &neg_welded,
            &norm_plane,
            u,
            v,
            n,
            &pin_opts,
        )
    } else {
        (Vec::new(), None)
    };

    let want_pos = matches!(options.keep, CutKeep::Both | CutKeep::Positive);
    let want_neg = matches!(options.keep, CutKeep::Both | CutKeep::Negative);

    let positive = if want_pos {
        let is_male = pin_opts.pin_side == PinSide::Positive;
        let capped = cap_and_add_pins(
            &pos_welded,
            &pos_loops,
            &norm_plane,
            u,
            v,
            n,
            true,
            &placed_pins,
            is_male,
            &pin_opts,
        )?;
        Some(finalize_side_mesh(capped, options.auto_repair))
    } else {
        None
    };

    let negative = if want_neg {
        let is_male = pin_opts.pin_side == PinSide::Negative;
        let capped = cap_and_add_pins(
            &neg_welded,
            &neg_loops,
            &norm_plane,
            u,
            v,
            n,
            false,
            &placed_pins,
            is_male,
            &pin_opts,
        )?;
        Some(finalize_side_mesh(capped, options.auto_repair))
    } else {
        None
    };

    let joint_summary = (!placed_pins.is_empty())
        .then(|| format!("{} alignment pin(s)", placed_pins.len()));
    Ok(CutResult {
        positive,
        negative,
        placed_pins,
        skipped_pins_reason,
        joint_summary,
    })
}

/// Lightweight preview of where alignment pins will land on `plane` for `mesh`.
pub fn preview_cut_pins(
    mesh: &TriMesh,
    plane: &CutPlane,
    pin_opts: &AlignmentPinOptions,
) -> (Vec<PlacedPin>, Option<String>) {
    if !pin_opts.enabled || mesh.positions.is_empty() || mesh.indices.is_empty() {
        return (Vec::new(), None);
    }
    let Ok(norm_plane) = CutPlane::from_point_normal(plane.origin, plane.normal, 0.0) else {
        return (Vec::new(), None);
    };
    let (u, v, n) = norm_plane.basis();
    let (pos_raw, neg_raw) = clip_mesh_by_plane(mesh, &norm_plane);
    if pos_raw.indices.is_empty() || neg_raw.indices.is_empty() {
        return (
            Vec::new(),
            Some("Cut plane does not intersect the part".to_owned()),
        );
    }
    let pos_welded = weld_raw_mesh(&pos_raw.positions, &pos_raw.indices);
    let neg_welded = weld_raw_mesh(&neg_raw.positions, &neg_raw.indices);
    let loops: Vec<Vec<[f32; 2]>> =
        extract_cut_loops(&pos_welded.positions, &pos_welded.indices, &norm_plane, u, v)
            .into_iter()
            .map(|l| l.uv)
            .collect();
    let clean_opts = pin_opts.sanitized();
    plan_alignment_pins(&loops, &pos_welded, &neg_welded, &norm_plane, u, v, n, &clean_opts)
}

#[derive(Default)]
struct RawMesh {
    positions: Vec<[f32; 3]>,
    indices: Vec<[u32; 3]>,
}

impl RawMesh {
    fn push_tri(&mut self, a: [f32; 3], b: [f32; 3], c: [f32; 3]) {
        // Drop degenerate zero-area slivers.
        let va = Vec3::from_array(a);
        let cr = (Vec3::from_array(b) - va).cross(Vec3::from_array(c) - va);
        let area2_sq = f64::from(cr.x) * f64::from(cr.x)
            + f64::from(cr.y) * f64::from(cr.y)
            + f64::from(cr.z) * f64::from(cr.z);
        if area2_sq <= 1e-18 {
            return;
        }
        let base = self.positions.len() as u32;
        self.positions.push(a);
        self.positions.push(b);
        self.positions.push(c);
        self.indices.push([base, base + 1, base + 2]);
    }
}

/// Step 1: Classify and clip every triangle of `mesh` against `plane`.
fn clip_mesh_by_plane(mesh: &TriMesh, plane: &CutPlane) -> (RawMesh, RawMesh) {
    let mut pos = RawMesh::default();
    let mut neg = RawMesh::default();

    for (ti, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
        let p = [
            mesh.positions[i0 as usize],
            mesh.positions[i1 as usize],
            mesh.positions[i2 as usize],
        ];
        let d = [
            plane.signed_distance_f64(p[0]),
            plane.signed_distance_f64(p[1]),
            plane.signed_distance_f64(p[2]),
        ];
        let s = [classify_dist(d[0]), classify_dist(d[1]), classify_dist(d[2])];

        let has_p = s.contains(&1);
        let has_n = s.contains(&-1);

        if has_p && !has_n {
            pos.push_tri(p[0], p[1], p[2]);
        } else if has_n && !has_p {
            neg.push_tri(p[0], p[1], p[2]);
        } else if !has_p && !has_n {
            // Coplanar triangle: assign to whichever side it already caps outward.
            let tri_n = mesh
                .tri_normals
                .get(ti)
                .copied()
                .unwrap_or_else(|| {
                    let p0 = Vec3::from_array(p[0]);
                    (Vec3::from_array(p[1]) - p0)
                        .cross(Vec3::from_array(p[2]) - p0)
                        .normalize_or(Vec3::Z)
                        .to_array()
                });
            if Vec3::from_array(tri_n).dot(Vec3::from_array(plane.normal)) > 0.0 {
                neg.push_tri(p[0], p[1], p[2]);
            } else {
                pos.push_tri(p[0], p[1], p[2]);
            }
        } else {
            // Strictly straddling: has at least one +1 and one -1 vertex.
            clip_straddling_tri(p, d, s, &mut pos, &mut neg);
        }
    }

    (pos, neg)
}

fn classify_dist(d: f64) -> i8 {
    if d > PLANE_EPS {
        1
    } else if d < -PLANE_EPS {
        -1
    } else {
        0
    }
}

fn lerp_plane_cross(a: [f32; 3], da: f64, b: [f32; 3], db: f64) -> [f32; 3] {
    let denom = da - db;
    let t = if denom.abs() > 1e-18 {
        (da / denom).clamp(0.0, 1.0)
    } else {
        0.5
    };
    [
        (f64::from(a[0]) + (f64::from(b[0]) - f64::from(a[0])) * t) as f32,
        (f64::from(a[1]) + (f64::from(b[1]) - f64::from(a[1])) * t) as f32,
        (f64::from(a[2]) + (f64::from(b[2]) - f64::from(a[2])) * t) as f32,
    ]
}

fn clip_straddling_tri(
    p: [[f32; 3]; 3],
    d: [f64; 3],
    s: [i8; 3],
    pos: &mut RawMesh,
    neg: &mut RawMesh,
) {
    // Case A: one vertex is on the plane (s == 0), one is +1, one is -1.
    if let Some(zero_i) = s.iter().position(|&v| v == 0) {
        let i1 = (zero_i + 1) % 3;
        let i2 = (zero_i + 2) % 3;
        let mid = lerp_plane_cross(p[i1], d[i1], p[i2], d[i2]);
        if s[i1] > 0 {
            pos.push_tri(p[zero_i], p[i1], mid);
            neg.push_tri(p[zero_i], mid, p[i2]);
        } else {
            neg.push_tri(p[zero_i], p[i1], mid);
            pos.push_tri(p[zero_i], mid, p[i2]);
        }
        return;
    }

    // Case B: no vertex on the plane; either 1 vertex is +1 (2 are -1) or 1 is -1 (2 are +1).
    let pos_count = s.iter().filter(|&&v| v > 0).count();
    let lone_sign = if pos_count == 1 { 1_i8 } else { -1_i8 };
    let Some(lone_i) = s.iter().position(|&v| v == lone_sign) else {
        return;
    };
    let i1 = (lone_i + 1) % 3;
    let i2 = (lone_i + 2) % 3;

    let q1 = lerp_plane_cross(p[lone_i], d[lone_i], p[i1], d[i1]);
    let q2 = lerp_plane_cross(p[lone_i], d[lone_i], p[i2], d[i2]);

    if lone_sign > 0 {
        pos.push_tri(p[lone_i], q1, q2);
        neg.push_tri(q1, p[i1], p[i2]);
        neg.push_tri(q1, p[i2], q2);
    } else {
        neg.push_tri(p[lone_i], q1, q2);
        pos.push_tri(q1, p[i1], p[i2]);
        pos.push_tri(q1, p[i2], q2);
    }
}

/// Spatial welding of vertices at `0.1 µm` via [`weld_vertices`].
fn weld_raw_mesh(positions: &[[f32; 3]], indices: &[[u32; 3]]) -> RawMesh {
    let (out_pos, welded_idx, _) = weld_vertices(positions, indices);
    let out_idx = welded_idx
        .into_iter()
        .filter(|&[a, b, c]| a != b && b != c && c != a)
        .collect();
    RawMesh {
        positions: out_pos,
        indices: out_idx,
    }
}

struct CutLoop {
    uv: Vec<[f32; 2]>,
    xyz: Vec<[f32; 3]>,
}

/// Extract closed 2D `(u, v)` boundary loops (with their exact original 3D positions)
/// formed by unmatched half-edges lying on `plane`.
fn extract_cut_loops(
    positions: &[[f32; 3]],
    indices: &[[u32; 3]],
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
) -> Vec<CutLoop> {
    // Count directed half-edges.
    let mut directed: HashMap<(u32, u32), usize> = HashMap::with_capacity(indices.len() * 3);
    for &[a, b, c] in indices {
        for (e0, e1) in [(a, b), (b, c), (c, a)] {
            *directed.entry((e0, e1)).or_insert(0) += 1;
        }
    }

    // Collect unmatched directed edges (a -> b) whose endpoints lie on the cut plane.
    // The cap needs the reverse edge (b -> a), so we build adjacency from `b` to `a`.
    let mut adj: HashMap<u32, Vec<u32>> = HashMap::new();
    let mut edge_count = 0usize;
    for (&(a, b), &cnt) in &directed {
        let rev_cnt = directed.get(&(b, a)).copied().unwrap_or(0);
        if cnt > rev_cnt {
            let da = plane.signed_distance_f64(positions[a as usize]).abs();
            let db = plane.signed_distance_f64(positions[b as usize]).abs();
            if da <= CAP_EDGE_PLANE_EPS && db <= CAP_EDGE_PLANE_EPS {
                for _ in 0..(cnt - rev_cnt) {
                    adj.entry(b).or_default().push(a);
                    edge_count += 1;
                }
            }
        }
    }
    if edge_count < 3 {
        return Vec::new();
    }

    // Deterministic start order by vertex index.
    let mut starts: Vec<u32> = adj.keys().copied().collect();
    starts.sort_unstable();

    let mut used_edges: HashMap<(u32, u32), usize> = HashMap::new();
    let mut loops: Vec<CutLoop> = Vec::new();

    for start in starts {
        while let Some(next) = pick_unused_next(&adj, &used_edges, start, None, positions, plane, u, v) {
            *used_edges.entry((start, next)).or_insert(0) += 1;

            let mut chain: Vec<u32> = vec![start, next];
            let mut prev = start;
            let mut curr = next;
            let mut closed = false;

            for _ in 0..=edge_count {
                if curr == start {
                    chain.pop();
                    closed = true;
                    break;
                }
                let Some(nxt) =
                    pick_unused_next(&adj, &used_edges, curr, Some(prev), positions, plane, u, v)
                else {
                    break;
                };
                *used_edges.entry((curr, nxt)).or_insert(0) += 1;
                chain.push(nxt);
                prev = curr;
                curr = nxt;
            }

            if closed && chain.len() >= 3 {
                let mut ring_uv: Vec<[f32; 2]> = Vec::with_capacity(chain.len());
                let mut ring_xyz: Vec<[f32; 3]> = Vec::with_capacity(chain.len());
                for vi in chain {
                    let xyz = positions[vi as usize];
                    let pt = plane.project_2d(xyz, u, v);
                    if ring_uv
                        .last()
                        .is_none_or(|prev_pt| dist_sq_2d(*prev_pt, pt) > 1e-10)
                    {
                        ring_uv.push(pt);
                        ring_xyz.push(xyz);
                    }
                }
                if ring_uv.len() >= 3
                    && ring_uv
                        .first()
                        .zip(ring_uv.last())
                        .is_some_and(|(f, l)| dist_sq_2d(*f, *l) <= 1e-10)
                {
                    ring_uv.pop();
                    ring_xyz.pop();
                }
                if ring_uv.len() >= 3 && signed_area_2d(&ring_uv).abs() > 1e-8 {
                    loops.push(CutLoop {
                        uv: ring_uv,
                        xyz: ring_xyz,
                    });
                }
            }
        }
    }

    loops
}

#[allow(clippy::too_many_arguments)]
fn pick_unused_next(
    adj: &HashMap<u32, Vec<u32>>,
    used: &HashMap<(u32, u32), usize>,
    curr: u32,
    prev: Option<u32>,
    positions: &[[f32; 3]],
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
) -> Option<u32> {
    let neighbors = adj.get(&curr)?;
    let mut candidates: Vec<u32> = Vec::new();
    let mut seen: HashMap<u32, usize> = HashMap::new();
    for &nb in neighbors {
        let total_avail = neighbors.iter().filter(|&&x| x == nb).count();
        let already_used = used.get(&(curr, nb)).copied().unwrap_or(0);
        let entry = seen.entry(nb).or_insert(0);
        if *entry == 0 && already_used < total_avail {
            candidates.push(nb);
        }
        *entry += 1;
    }
    if candidates.is_empty() {
        return None;
    }
    if candidates.len() == 1 {
        return Some(candidates[0]);
    }
    let Some(prev_v) = prev else {
        candidates.sort_unstable();
        return Some(candidates[0]);
    };

    // At pinch vertices, pick the sharpest left turn in 2D (u, v) to decompose figure-8s cleanly.
    let p_prev = plane.project_2d(positions[prev_v as usize], u, v);
    let p_curr = plane.project_2d(positions[curr as usize], u, v);
    let in_dir = [p_curr[0] - p_prev[0], p_curr[1] - p_prev[1]];
    let in_ang = in_dir[1].atan2(in_dir[0]);

    let mut best = candidates[0];
    let mut best_turn = f32::INFINITY;
    for &nb in &candidates {
        let p_nb = plane.project_2d(positions[nb as usize], u, v);
        let out_ang = (p_nb[1] - p_curr[1]).atan2(p_nb[0] - p_curr[0]);
        let turn = (out_ang - (in_ang + std::f32::consts::PI)).rem_euclid(TAU);
        let turn = if turn == 0.0 { TAU } else { turn };
        if turn < best_turn {
            best_turn = turn;
            best = nb;
        }
    }
    Some(best)
}

/// Plan safe interior locations for alignment pins across the cut cross-section loops.
#[allow(clippy::too_many_arguments)]
fn plan_alignment_pins(
    loops: &[Vec<[f32; 2]>],
    pos_half: &RawMesh,
    neg_half: &RawMesh,
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
    n: [f32; 3],
    pin_opts: &AlignmentPinOptions,
) -> (Vec<PlacedPin>, Option<String>) {
    if loops.is_empty() {
        return (
            Vec::new(),
            Some("No closed cut cross-section found for alignment pins".to_owned()),
        );
    }

    let pin_radius = 0.5 * pin_opts.diameter_mm;
    let socket_radius = pin_radius + pin_opts.tolerance_mm;
    let pin_height = pin_opts.height_mm;
    let socket_depth = pin_height + pin_opts.tolerance_mm;
    let min_boundary_clearance = socket_radius + PIN_WALL_MARGIN_MM;
    let min_center_dist = 2.0 * socket_radius + PIN_MIN_GAP_MM;

    // Socket direction: protrudes from the pin half into the socket half.
    let (socket_dir, socket_mesh, pin_mesh) = match pin_opts.pin_side {
        PinSide::Negative => (n, pos_half, neg_half),
        PinSide::Positive => ([-n[0], -n[1], -n[2]], neg_half, pos_half),
    };

    // Collect 2D candidate grid points across all loop AABBs.
    let mut min_uv = [f32::INFINITY; 2];
    let mut max_uv = [f32::NEG_INFINITY; 2];
    for ring in loops {
        for &pt in ring {
            min_uv[0] = min_uv[0].min(pt[0]);
            min_uv[1] = min_uv[1].min(pt[1]);
            max_uv[0] = max_uv[0].max(pt[0]);
            max_uv[1] = max_uv[1].max(pt[1]);
        }
    }
    let span_u = max_uv[0] - min_uv[0];
    let span_v = max_uv[1] - min_uv[1];
    if span_u < 2.0 * min_boundary_clearance || span_v < 2.0 * min_boundary_clearance {
        return (
            Vec::new(),
            Some(format!(
                "Cross-section ({span_u:.1}×{span_v:.1} mm) is too narrow for Ø{:.1} mm pins",
                pin_opts.diameter_mm
            )),
        );
    }

    const GRID: usize = 28;
    let mut candidates: Vec<([f32; 2], f32)> = Vec::new();
    for gu in 0..GRID {
        let fu = (gu as f32 + 0.5) / GRID as f32;
        let cu = min_uv[0] + fu * span_u;
        for gv in 0..GRID {
            let fv = (gv as f32 + 0.5) / GRID as f32;
            let cv = min_uv[1] + fv * span_v;
            let pt = [cu, cv];
            if !point_in_cross_section(pt, loops) {
                continue;
            }
            let bdist = min_dist_to_loops(pt, loops);
            if bdist >= min_boundary_clearance {
                candidates.push((pt, bdist));
            }
        }
    }

    if candidates.is_empty() {
        return (
            Vec::new(),
            Some(format!(
                "No interior region fits Ø{:.1} mm pin + {:.2} mm tolerance + wall margin — try Lip/Groove or Castellated",
                pin_opts.diameter_mm, pin_opts.tolerance_mm
            )),
        );
    }

    // Filter candidates by 3D depth on the socket half (so sockets never pierce the outer shell)
    // and clearance on the pin half (so protruding pins don't hit overhanging walls).
    let (Ok(socket_tri), Ok(pin_tri)) = (
        TriMesh::from_indexed(socket_mesh.positions.clone(), socket_mesh.indices.clone()),
        TriMesh::from_indexed(pin_mesh.positions.clone(), pin_mesh.indices.clone()),
    ) else {
        return (
            Vec::new(),
            Some("No valid 3D interior location for alignment pins".to_owned()),
        );
    };
    let socket_bvh = MeshBvh::build(&socket_tri);
    let pin_bvh = MeshBvh::build(&pin_tri);

    let req_socket_depth = socket_depth + SOCKET_BACK_WALL_MM;
    let req_pin_clearance = pin_height + 0.2;
    let mut valid: Vec<([f32; 2], f32)> = Vec::new();
    let mut rejected_by_depth = 0usize;

    for (uv, bdist) in candidates {
        if check_pin_3d_clearance(
            uv,
            socket_radius,
            req_socket_depth,
            req_pin_clearance,
            plane,
            u,
            v,
            socket_dir,
            &socket_bvh,
            &socket_tri,
            &pin_bvh,
            &pin_tri,
        ) {
            valid.push((uv, bdist));
        } else {
            rejected_by_depth += 1;
        }
    }

    if valid.is_empty() {
        let reason = if rejected_by_depth > 0 {
            format!(
                "Part is too thin along the cut normal for {:.1} mm deep sockets (reduce pin height)",
                socket_depth
            )
        } else {
            "No valid 3D interior location for alignment pins".to_owned()
        };
        return (Vec::new(), Some(reason));
    }

    // Greedily pick up to `pin_opts.count` well-separated interior points.
    let mut chosen: Vec<[f32; 2]> = Vec::with_capacity(pin_opts.count);
    for _ in 0..pin_opts.count {
        let mut best_idx: Option<usize> = None;
        let mut best_score = f32::NEG_INFINITY;

        for (idx, &(uv, bdist)) in valid.iter().enumerate() {
            let score = if chosen.is_empty() {
                bdist
            } else {
                let mut min_d = f32::INFINITY;
                for &prev in &chosen {
                    min_d = min_d.min(dist_sq_2d(uv, prev).sqrt());
                }
                if min_d < min_center_dist {
                    continue;
                }
                // Balance spreading pins apart for rotational stability while staying well inside walls.
                min_d.min(bdist * 2.5)
            };
            if score > best_score {
                best_score = score;
                best_idx = Some(idx);
            }
        }

        if let Some(idx) = best_idx {
            chosen.push(valid[idx].0);
        } else {
            break;
        }
    }

    let (tip_radius_mm, socket_tip_radius_mm) = drafted_radii(
        pin_radius,
        pin_height,
        pin_opts.tolerance_mm,
        pin_opts.draft_deg,
    );
    let placed: Vec<PlacedPin> = chosen
        .into_iter()
        .map(|uv| PlacedPin {
            center_world: plane.lift_3d(uv, 0.0, u, v, n),
            uv,
            radius_mm: pin_radius,
            tip_radius_mm,
            socket_radius_mm: socket_radius,
            socket_tip_radius_mm,
            height_mm: pin_height,
            socket_depth_mm: socket_depth,
        })
        .collect();

    let note = if placed.len() < pin_opts.count {
        Some(format!(
            "Placed {} of {} requested pins (limited by cross-section size/depth)",
            placed.len(),
            pin_opts.count
        ))
    } else {
        None
    };

    (placed, note)
}

#[allow(clippy::too_many_arguments)]
fn check_pin_3d_clearance(
    uv: [f32; 2],
    socket_radius: f32,
    req_socket_depth: f32,
    req_pin_clearance: f32,
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
    socket_dir: [f32; 3],
    socket_bvh: &MeshBvh,
    socket_mesh: &TriMesh,
    pin_bvh: &MeshBvh,
    pin_mesh: &TriMesh,
) -> bool {
    // Sample center + 8 rim points on the socket circle.
    let mut offsets = Vec::with_capacity(9);
    offsets.push([0.0_f32, 0.0]);
    for k in 0..8 {
        let ang = (k as f32) * (TAU / 8.0);
        offsets.push([socket_radius * ang.cos(), socket_radius * ang.sin()]);
    }

    for off in offsets {
        let p_plane = plane.lift_3d([uv[0] + off[0], uv[1] + off[1]], 0.0, u, v, socket_dir);
        let ray_origin = [
            p_plane[0] + socket_dir[0] * 1e-3,
            p_plane[1] + socket_dir[1] * 1e-3,
            p_plane[2] + socket_dir[2] * 1e-3,
        ];

        // 1. Socket half must have solid thickness >= req_socket_depth along socket_dir.
        let Some((hit_socket, _)) =
            socket_bvh.raycast(socket_mesh, ray_origin, socket_dir, 1e-4, f32::MAX, None)
        else {
            return false;
        };
        if hit_socket < req_socket_depth {
            return false;
        }

        // 2. Pin half must not have overhanging geometry blocking the protruding pin along socket_dir.
        if pin_bvh
            .raycast(pin_mesh, ray_origin, socket_dir, 1e-4, req_pin_clearance, None)
            .is_some()
        {
            return false;
        }
    }

    true
}

/// Build the conformal 2D cap (with pin/socket openings) and stitch male pins or female sockets.
#[allow(clippy::too_many_arguments)]
fn cap_and_add_pins(
    half: &RawMesh,
    cut_loops: &[CutLoop],
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
    n: [f32; 3],
    is_positive_half: bool,
    placed_pins: &[PlacedPin],
    is_male: bool,
    pin_opts: &AlignmentPinOptions,
) -> Result<TriMesh> {
    let mut out = RawMesh {
        positions: half.positions.clone(),
        indices: half.indices.clone(),
    };

    if !cut_loops.is_empty() {
        let mut all_loops: Vec<Vec<[f32; 2]>> = Vec::with_capacity(cut_loops.len() + placed_pins.len());
        let mut exact_xyz: HashMap<(u32, u32), [f32; 3]> = HashMap::new();
        for cl in cut_loops {
            all_loops.push(cl.uv.clone());
            for (&uv, &xyz) in cl.uv.iter().zip(&cl.xyz) {
                exact_xyz.insert((uv[0].to_bits(), uv[1].to_bits()), xyz);
            }
        }
        let segs = pin_opts.segments as usize;

        // Right-handed frame `(u_c, v_c, dir)` where `dir` points into the socket half
        // (i.e. outward from the male pin half, inward into the female socket half).
        let pin_dir = match pin_opts.pin_side {
            PinSide::Negative => n,
            PinSide::Positive => [-n[0], -n[1], -n[2]],
        };
        let (u_c, v_c) = match pin_opts.pin_side {
            PinSide::Negative => (u, v),
            PinSide::Positive => (u, [-v[0], -v[1], -v[2]]),
        };

        // Add pin/socket base circles as hole loops in the 2D `(u, v)` cap, recording exact 3D points.
        for pin in placed_pins {
            let r = if is_male {
                pin.radius_mm
            } else {
                pin.socket_radius_mm
            };
            let mut circle = Vec::with_capacity(segs);
            for k in 0..segs {
                let ang = (k as f32) * (TAU / segs as f32);
                let du = r * ang.cos();
                let dv = r * ang.sin();
                let pt_3d = [
                    pin.center_world[0] + u_c[0] * du + v_c[0] * dv,
                    pin.center_world[1] + u_c[1] * du + v_c[1] * dv,
                    pin.center_world[2] + u_c[2] * du + v_c[2] * dv,
                ];
                let uv = plane.project_2d(pt_3d, u, v);
                exact_xyz.insert((uv[0].to_bits(), uv[1].to_bits()), pt_3d);
                circle.push(uv);
            }
            all_loops.push(circle);
        }

        if let Some(poly) = triangulate_loops(&all_loops) {
            let base = out.positions.len() as u32;
            for &uv in &poly.verts {
                let xyz = exact_xyz
                    .get(&(uv[0].to_bits(), uv[1].to_bits()))
                    .copied()
                    .unwrap_or_else(|| plane.lift_3d(uv, 0.0, u, v, n));
                out.positions.push(xyz);
            }
            for &[a, b, c] in &poly.tris {
                if is_positive_half {
                    // Positive half cap faces `-n` (CW in `(u, v)`).
                    out.indices.push([base + a, base + c, base + b]);
                } else {
                    // Negative half cap faces `+n` (CCW in `(u, v)`).
                    out.indices.push([base + a, base + b, base + c]);
                }
            }

            // Stitch male pin cones/cylinders or recessed female socket cavities directly onto the circle loops.
            for pin in placed_pins {
                if is_male {
                    let r = pin.radius_mm;
                    let r_tip = pin.tip_radius_mm;
                    let h = pin.height_mm;
                    let ch = pin_opts.chamfer_mm;
                    let eff_slope = if h > 1e-6 { (r - r_tip) / h } else { 0.0 };
                    if ch > 1e-3 && ch < r_tip * 0.45 && ch < h * 0.45 {
                        let h_pre = h - ch;
                        let r_pre = r - eff_slope * h_pre;
                        let r_end = (r_pre - ch).max(r_tip * 0.5).max(0.15);
                        append_revolved_rings(
                            &mut out,
                            pin.center_world,
                            u_c,
                            v_c,
                            pin_dir,
                            &[(r, 0.0), (r_pre, h_pre), (r_end, h)],
                            segs,
                            false,
                        );
                    } else {
                        append_revolved_rings(
                            &mut out,
                            pin.center_world,
                            u_c,
                            v_c,
                            pin_dir,
                            &[(r, 0.0), (r_tip, h)],
                            segs,
                            false,
                        );
                    }
                } else {
                    append_revolved_rings(
                        &mut out,
                        pin.center_world,
                        u_c,
                        v_c,
                        pin_dir,
                        &[
                            (pin.socket_radius_mm, 0.0),
                            (pin.socket_tip_radius_mm, pin.socket_depth_mm),
                        ],
                        segs,
                        true,
                    );
                }
            }
        }
    }

    let welded = weld_raw_mesh(&out.positions, &out.indices);
    TriMesh::from_indexed(welded.positions, welded.indices)
}

/// Compute male pin tip radius and matching female socket bottom radius for a draft angle.
/// Both share the same effective taper slope so radial clearance stays constant along the pin.
fn drafted_radii(base_r: f32, height: f32, tol: f32, draft_deg: f32) -> (f32, f32) {
    if height <= 1e-6 || draft_deg <= 0.0 {
        return (base_r, base_r + tol);
    }
    let min_tip_r = (base_r * 0.25).max(0.2).min(base_r);
    let slope = draft_deg.to_radians().tan().max(0.0);
    let taper = (height * slope).min((base_r - min_tip_r).max(0.0));
    let pin_tip_r = base_r - taper;
    let eff_slope = taper / height;
    let socket_depth = height + tol;
    let socket_tip_r = (base_r + tol - socket_depth * eff_slope)
        .max(pin_tip_r)
        .min(base_r + tol);
    (pin_tip_r, socket_tip_r)
}

/// Append a revolved cylindrical/chamfered profile defined by `(radius, height)` rings along `+dir`,
/// capped at the final ring. Set `inward = true` for recessed sockets (flipped normals).
#[allow(clippy::too_many_arguments)]
fn append_revolved_rings(
    out: &mut RawMesh,
    center: [f32; 3],
    u_c: [f32; 3],
    v_c: [f32; 3],
    dir: [f32; 3],
    rings: &[(f32, f32)],
    segs: usize,
    inward: bool,
) {
    let Some(&(_, end_h)) = rings.last() else {
        return;
    };
    if rings.len() < 2 {
        return;
    }

    let mut ring_starts = Vec::with_capacity(rings.len());
    for &(r, h) in rings {
        let start = out.positions.len() as u32;
        for k in 0..segs {
            let ang = (k as f32) * (TAU / segs as f32);
            let (sa, ca) = ang.sin_cos();
            out.positions.push([
                center[0] + u_c[0] * (r * ca) + v_c[0] * (r * sa) + dir[0] * h,
                center[1] + u_c[1] * (r * ca) + v_c[1] * (r * sa) + dir[1] * h,
                center[2] + u_c[2] * (r * ca) + v_c[2] * (r * sa) + dir[2] * h,
            ]);
        }
        ring_starts.push(start);
    }

    for pair in ring_starts.windows(2) {
        let s0 = pair[0];
        let s1 = pair[1];
        for k in 0..segs {
            let k1 = (k + 1) % segs;
            let a0 = s0 + k as u32;
            let a1 = s0 + k1 as u32;
            let b0 = s1 + k as u32;
            let b1 = s1 + k1 as u32;
            if inward {
                out.indices.push([a1, a0, b0]);
                out.indices.push([a1, b0, b1]);
            } else {
                out.indices.push([a0, a1, b1]);
                out.indices.push([a0, b1, b0]);
            }
        }
    }

    let Some(&last_start) = ring_starts.last() else {
        return;
    };
    let cap_center = out.positions.len() as u32;
    out.positions.push([
        center[0] + dir[0] * end_h,
        center[1] + dir[1] * end_h,
        center[2] + dir[2] * end_h,
    ]);
    for k in 0..segs {
        let k1 = (k + 1) % segs;
        if inward {
            out.indices
                .push([cap_center, last_start + k1 as u32, last_start + k as u32]);
        } else {
            out.indices
                .push([cap_center, last_start + k as u32, last_start + k1 as u32]);
        }
    }
}

fn finalize_side_mesh(mesh: TriMesh, auto_repair: bool) -> CutSideOutput {
    let (mesh, report, repaired) = repair_if_needed(mesh, auto_repair);
    CutSideOutput {
        mesh,
        report,
        repaired,
    }
}

// ---------------------------------------------------------------------------
// 2D geometry helpers
// ---------------------------------------------------------------------------

fn point_in_cross_section(p: [f32; 2], loops: &[Vec<[f32; 2]>]) -> bool {
    let mut count = 0usize;
    for ring in loops {
        if point_in_ring(p, ring) {
            count += 1;
        }
    }
    count % 2 == 1
}

fn dist_sq_2d(a: [f32; 2], b: [f32; 2]) -> f32 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    dx * dx + dy * dy
}

fn point_seg_dist_2d(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
    let ab = [b[0] - a[0], b[1] - a[1]];
    let len2 = ab[0] * ab[0] + ab[1] * ab[1];
    if len2 <= 1e-12 {
        return dist_sq_2d(p, a).sqrt();
    }
    let t = (((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / len2).clamp(0.0, 1.0);
    let proj = [a[0] + ab[0] * t, a[1] + ab[1] * t];
    dist_sq_2d(p, proj).sqrt()
}

fn min_dist_to_loops(p: [f32; 2], loops: &[Vec<[f32; 2]>]) -> f32 {
    let mut best = f32::INFINITY;
    for ring in loops {
        let n = ring.len();
        for i in 0..n {
            let d = point_seg_dist_2d(p, ring[i], ring[(i + 1) % n]);
            if d < best {
                best = d;
            }
        }
    }
    best
}

#[cfg(test)]
#[path = "tests/cut.rs"]
mod tests;
