//! Plane-based mesh cutting / splitting (`X`, `Y`, `Z`, part-local axes, or arbitrary
//! picked part planes) with direct conformal watertight capping and optional cylindrical
//! alignment pins & recessed sockets with configurable clearance tolerance.

use std::collections::HashMap;
use std::f32::consts::TAU;

use crate::manifold::{ManifoldReport, analyze_mesh, repair_mesh};
use crate::model::{Aabb, Transform3x4, TriMesh, clamp_finite, transform_point};
use crate::text_mesh::triangulate_loops;
use crate::{NestCraftError, Result};

/// Signed-distance epsilon (mm) for classifying vertices as lying on the cut plane.
const PLANE_EPS: f64 = 1e-5;
/// Tolerance (mm) for identifying open boundary edges that lie on the cut plane.
const CAP_EDGE_PLANE_EPS: f64 = 1e-3;
/// Spatial vertex welding tolerance (mm), matching `manifold.rs`.
const WELD_EPS: f64 = 1e-4;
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

    /// Short display label.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::X => "X",
            Self::Y => "Y",
            Self::Z => "Z",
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
        let raw_n = [transform[0][col], transform[1][col], transform[2][col]];
        let normal = normalize3(raw_n).unwrap_or_else(|| axis.unit_vec());
        Self { origin, normal }
    }

    /// Construct an arbitrary cutting plane from a point, normal vector, and normal offset (mm).
    pub fn from_point_normal(origin: [f32; 3], normal: [f32; 3], offset_mm: f32) -> Result<Self> {
        if !origin.iter().all(|v| v.is_finite()) || !normal.iter().all(|v| v.is_finite()) {
            return Err(NestCraftError::InvalidInput(
                "cut plane origin and normal must be finite".to_owned(),
            ));
        }
        let n = normalize3(normal).ok_or_else(|| {
            NestCraftError::InvalidInput("cut plane normal must be non-zero".to_owned())
        })?;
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
        let n = normalize3(self.normal).unwrap_or([0.0, 0.0, 1.0]);
        let ref_axis = if n[2].abs() < 0.9 {
            [0.0_f32, 0.0, 1.0]
        } else {
            [1.0_f32, 0.0, 0.0]
        };
        let u = normalize3(cross3(ref_axis, n)).unwrap_or([1.0, 0.0, 0.0]);
        let v = normalize3(cross3(n, u)).unwrap_or([0.0, 1.0, 0.0]);
        (u, v, n)
    }

    /// Project a 3D point onto this plane's 2D `(u, v)` coordinates.
    #[must_use]
    pub fn project_2d(&self, p: [f32; 3], u: [f32; 3], v: [f32; 3]) -> [f32; 2] {
        let d = [
            p[0] - self.origin[0],
            p[1] - self.origin[1],
            p[2] - self.origin[2],
        ];
        [dot3(d, u), dot3(d, v)]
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
        Self {
            enabled: self.enabled,
            count: self.count.clamp(1, 6),
            diameter_mm,
            height_mm,
            tolerance_mm,
            chamfer_mm,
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
    /// Optional cylindrical alignment pin & socket settings.
    pub pins: AlignmentPinOptions,
    /// Automatically run [`repair_mesh`] if a resulting half is not watertight manifold.
    pub auto_repair: bool,
}

impl Default for CutOptions {
    fn default() -> Self {
        Self {
            keep: CutKeep::Both,
            pins: AlignmentPinOptions::default(),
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
    /// Male pin radius (mm).
    pub radius_mm: f32,
    /// Female socket radius (`radius_mm + tolerance_mm`).
    pub socket_radius_mm: f32,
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
    /// Optional diagnostic note when fewer pins than requested could fit.
    pub skipped_pins_reason: Option<String>,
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
        let pins_note = if options.pins.enabled {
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
        });
    }

    let pos_welded = weld_raw_mesh(&pos_raw.positions, &pos_raw.indices);
    let neg_welded = weld_raw_mesh(&neg_raw.positions, &neg_raw.indices);

    let pos_loops = extract_cut_loops(&pos_welded.positions, &pos_welded.indices, &norm_plane, u, v);
    let neg_loops = extract_cut_loops(&neg_welded.positions, &neg_welded.indices, &norm_plane, u, v);

    let pin_opts = options.pins.sanitized();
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

    Ok(CutResult {
        positive,
        negative,
        placed_pins,
        skipped_pins_reason,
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
        let ab = sub3(b, a);
        let ac = sub3(c, a);
        let cr = cross3(ab, ac);
        let area2_sq = f64::from(cr[0]) * f64::from(cr[0])
            + f64::from(cr[1]) * f64::from(cr[1])
            + f64::from(cr[2]) * f64::from(cr[2]);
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
                .unwrap_or_else(|| compute_normal(p[0], p[1], p[2]));
            if dot3(tri_n, plane.normal) > 0.0 {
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

/// Quantized spatial welding of vertices at `WELD_EPS` (0.1 µm).
fn weld_raw_mesh(positions: &[[f32; 3]], indices: &[[u32; 3]]) -> RawMesh {
    let inv = 1.0 / WELD_EPS;
    let mut cell_map: HashMap<(i64, i64, i64), u32> = HashMap::with_capacity(positions.len());
    let mut remap: Vec<u32> = Vec::with_capacity(positions.len());
    let mut out_pos: Vec<[f32; 3]> = Vec::with_capacity(positions.len());

    for &p in positions {
        let key = (
            (f64::from(p[0]) * inv).round() as i64,
            (f64::from(p[1]) * inv).round() as i64,
            (f64::from(p[2]) * inv).round() as i64,
        );
        if let Some(&idx) = cell_map.get(&key) {
            remap.push(idx);
        } else {
            let idx = out_pos.len() as u32;
            cell_map.insert(key, idx);
            out_pos.push(p);
            remap.push(idx);
        }
    }

    let mut out_idx: Vec<[u32; 3]> = Vec::with_capacity(indices.len());
    for &[a, b, c] in indices {
        let ra = remap[a as usize];
        let rb = remap[b as usize];
        let rc = remap[c as usize];
        if ra != rb && rb != rc && rc != ra {
            out_idx.push([ra, rb, rc]);
        }
    }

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
        loop {
            let Some(next) = pick_unused_next(&adj, &used_edges, start, None, positions, plane, u, v)
            else {
                break;
            };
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
        let mut turn = out_ang - (in_ang + std::f32::consts::PI);
        while turn <= 0.0 {
            turn += TAU;
        }
        while turn > TAU {
            turn -= TAU;
        }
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
                "No interior region fits Ø{:.1} mm pin + {:.2} mm tolerance + wall margin",
                pin_opts.diameter_mm, pin_opts.tolerance_mm
            )),
        );
    }

    // Filter candidates by 3D depth on the socket half (so sockets never pierce the outer shell)
    // and clearance on the pin half (so protruding pins don't hit overhanging walls).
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
            socket_mesh,
            pin_mesh,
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

    let placed: Vec<PlacedPin> = chosen
        .into_iter()
        .map(|uv| PlacedPin {
            center_world: plane.lift_3d(uv, 0.0, u, v, n),
            uv,
            radius_mm: pin_radius,
            socket_radius_mm: socket_radius,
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
    socket_mesh: &RawMesh,
    pin_mesh: &RawMesh,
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
        let Some(hit_socket) = closest_ray_hit(ray_origin, socket_dir, socket_mesh) else {
            return false;
        };
        if hit_socket < req_socket_depth {
            return false;
        }

        // 2. Pin half must not have overhanging geometry blocking the protruding pin along socket_dir.
        if let Some(hit_pin) = closest_ray_hit(ray_origin, socket_dir, pin_mesh)
            && hit_pin < req_pin_clearance
        {
            return false;
        }
    }

    true
}

fn closest_ray_hit(origin: [f32; 3], dir: [f32; 3], mesh: &RawMesh) -> Option<f32> {
    let mut best: Option<f32> = None;
    for &[i0, i1, i2] in &mesh.indices {
        let a = mesh.positions[i0 as usize];
        let b = mesh.positions[i1 as usize];
        let c = mesh.positions[i2 as usize];
        if let Some(t) = ray_tri_hit(origin, dir, a, b, c)
            && t > 1e-4
            && best.is_none_or(|b_t| t < b_t)
        {
            best = Some(t);
        }
    }
    best
}

fn ray_tri_hit(orig: [f32; 3], dir: [f32; 3], a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> Option<f32> {
    let e1 = sub3(b, a);
    let e2 = sub3(c, a);
    let p = cross3(dir, e2);
    let det = dot3(e1, p);
    if det.abs() < 1e-8 {
        return None;
    }
    let inv_det = 1.0 / det;
    let tvec = sub3(orig, a);
    let u = dot3(tvec, p) * inv_det;
    if !(-1e-5..=1.0 + 1e-5).contains(&u) {
        return None;
    }
    let q = cross3(tvec, e1);
    let v = dot3(dir, q) * inv_det;
    if v < -1e-5 || u + v > 1.0 + 1e-5 {
        return None;
    }
    let t = dot3(e2, q) * inv_det;
    if t > 0.0 { Some(t) } else { None }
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

            // Stitch male pin cylinders or recessed female socket cavities directly onto the circle loops.
            for pin in placed_pins {
                if is_male {
                    append_male_pin(
                        &mut out,
                        pin.center_world,
                        u_c,
                        v_c,
                        pin_dir,
                        pin.radius_mm,
                        pin.height_mm,
                        pin_opts.chamfer_mm,
                        segs,
                    );
                } else {
                    append_female_socket(
                        &mut out,
                        pin.center_world,
                        u_c,
                        v_c,
                        pin_dir,
                        pin.socket_radius_mm,
                        pin.socket_depth_mm,
                        segs,
                    );
                }
            }
        }
    }

    let welded = weld_raw_mesh(&out.positions, &out.indices);
    TriMesh::from_indexed(welded.positions, welded.indices)
}

/// Append a protruding male alignment pin (cylinder + optional tip chamfer + top cap)
/// along `+dir` from `center` with outward normals.
#[allow(clippy::too_many_arguments)]
fn append_male_pin(
    out: &mut RawMesh,
    center: [f32; 3],
    u_c: [f32; 3],
    v_c: [f32; 3],
    dir: [f32; 3],
    radius: f32,
    height: f32,
    chamfer: f32,
    segs: usize,
) {
    let ring_pt = |r: f32, h: f32, k: usize| -> [f32; 3] {
        let ang = (k as f32) * (TAU / segs as f32);
        let ca = ang.cos();
        let sa = ang.sin();
        [
            center[0] + u_c[0] * (r * ca) + v_c[0] * (r * sa) + dir[0] * h,
            center[1] + u_c[1] * (r * ca) + v_c[1] * (r * sa) + dir[1] * h,
            center[2] + u_c[2] * (r * ca) + v_c[2] * (r * sa) + dir[2] * h,
        ]
    };

    let use_chamfer = chamfer > 1e-3 && chamfer < radius * 0.45 && chamfer < height * 0.45;
    let body_h = if use_chamfer { height - chamfer } else { height };
    let tip_r = if use_chamfer { radius - chamfer } else { radius };

    let base_start = out.positions.len() as u32;
    for k in 0..segs {
        out.positions.push(ring_pt(radius, 0.0, k));
    }
    let mid_start = out.positions.len() as u32;
    for k in 0..segs {
        out.positions.push(ring_pt(radius, body_h, k));
    }

    // Cylindrical side wall (outward normal).
    for k in 0..segs {
        let k1 = (k + 1) % segs;
        let b0 = base_start + k as u32;
        let b1 = base_start + k1 as u32;
        let m0 = mid_start + k as u32;
        let m1 = mid_start + k1 as u32;
        out.indices.push([b0, b1, m1]);
        out.indices.push([b0, m1, m0]);
    }

    let top_start = if use_chamfer {
        let ts = out.positions.len() as u32;
        for k in 0..segs {
            out.positions.push(ring_pt(tip_r, height, k));
        }
        for k in 0..segs {
            let k1 = (k + 1) % segs;
            let m0 = mid_start + k as u32;
            let m1 = mid_start + k1 as u32;
            let t0 = ts + k as u32;
            let t1 = ts + k1 as u32;
            out.indices.push([m0, m1, t1]);
            out.indices.push([m0, t1, t0]);
        }
        ts
    } else {
        mid_start
    };

    // Flat top cap facing `+dir`.
    let top_center = out.positions.len() as u32;
    out.positions.push([
        center[0] + dir[0] * height,
        center[1] + dir[1] * height,
        center[2] + dir[2] * height,
    ]);
    for k in 0..segs {
        let k1 = (k + 1) % segs;
        out.indices
            .push([top_center, top_start + k as u32, top_start + k1 as u32]);
    }
}

/// Append a recessed female socket cavity extending along `+dir` into the socket half,
/// with inward-pointing wall normals and bottom cap facing `-dir`.
#[allow(clippy::too_many_arguments)]
fn append_female_socket(
    out: &mut RawMesh,
    center: [f32; 3],
    u_c: [f32; 3],
    v_c: [f32; 3],
    dir: [f32; 3],
    radius: f32,
    depth: f32,
    segs: usize,
) {
    let ring_pt = |h: f32, k: usize| -> [f32; 3] {
        let ang = (k as f32) * (TAU / segs as f32);
        let ca = ang.cos();
        let sa = ang.sin();
        [
            center[0] + u_c[0] * (radius * ca) + v_c[0] * (radius * sa) + dir[0] * h,
            center[1] + u_c[1] * (radius * ca) + v_c[1] * (radius * sa) + dir[1] * h,
            center[2] + u_c[2] * (radius * ca) + v_c[2] * (radius * sa) + dir[2] * h,
        ]
    };

    let open_start = out.positions.len() as u32;
    for k in 0..segs {
        out.positions.push(ring_pt(0.0, k));
    }
    let bot_start = out.positions.len() as u32;
    for k in 0..segs {
        out.positions.push(ring_pt(depth, k));
    }

    // Inward cylindrical socket wall.
    for k in 0..segs {
        let k1 = (k + 1) % segs;
        let o0 = open_start + k as u32;
        let o1 = open_start + k1 as u32;
        let b0 = bot_start + k as u32;
        let b1 = bot_start + k1 as u32;
        out.indices.push([o1, o0, b0]);
        out.indices.push([o1, b0, b1]);
    }

    // Socket bottom cap facing `-dir` (outward from the solid into the cavity).
    let bot_center = out.positions.len() as u32;
    out.positions.push([
        center[0] + dir[0] * depth,
        center[1] + dir[1] * depth,
        center[2] + dir[2] * depth,
    ]);
    for k in 0..segs {
        let k1 = (k + 1) % segs;
        out.indices
            .push([bot_center, bot_start + k1 as u32, bot_start + k as u32]);
    }
}

fn finalize_side_mesh(mut mesh: TriMesh, auto_repair: bool) -> CutSideOutput {
    let mut report = analyze_mesh(&mesh);
    let mut repaired = false;
    if auto_repair
        && !report.is_watertight_manifold()
        && let Ok((fixed, _summary)) = repair_mesh(&mesh)
    {
        let fixed_report = analyze_mesh(&fixed);
        if fixed_report.is_watertight_manifold()
            || fixed_report.boundary_edge_count <= report.boundary_edge_count
        {
            mesh = fixed;
            report = fixed_report;
            repaired = true;
        }
    }
    CutSideOutput {
        mesh,
        report,
        repaired,
    }
}

// ---------------------------------------------------------------------------
// 2D / 3D geometry helpers
// ---------------------------------------------------------------------------

fn signed_area_2d(ring: &[[f32; 2]]) -> f32 {
    let n = ring.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0_f64;
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        sum += f64::from(a[0]) * f64::from(b[1]) - f64::from(b[0]) * f64::from(a[1]);
    }
    (0.5 * sum) as f32
}

fn point_in_ring_2d(p: [f32; 2], ring: &[[f32; 2]]) -> bool {
    let n = ring.len();
    let mut inside = false;
    let mut j = n.saturating_sub(1);
    for i in 0..n {
        let pi = ring[i];
        let pj = ring[j];
        let intersect = ((pi[1] > p[1]) != (pj[1] > p[1]))
            && (p[0] < (pj[0] - pi[0]) * (p[1] - pi[1]) / ((pj[1] - pi[1]) + 1e-18) + pi[0]);
        if intersect {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn point_in_cross_section(p: [f32; 2], loops: &[Vec<[f32; 2]>]) -> bool {
    let mut count = 0usize;
    for ring in loops {
        if point_in_ring_2d(p, ring) {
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

fn sub3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot3(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize3(v: [f32; 3]) -> Option<[f32; 3]> {
    let len_sq = f64::from(v[0]) * f64::from(v[0])
        + f64::from(v[1]) * f64::from(v[1])
        + f64::from(v[2]) * f64::from(v[2]);
    if !len_sq.is_finite() || len_sq <= 1e-16 {
        return None;
    }
    let inv = 1.0 / len_sq.sqrt();
    Some([
        (f64::from(v[0]) * inv) as f32,
        (f64::from(v[1]) * inv) as f32,
        (f64::from(v[2]) * inv) as f32,
    ])
}

fn compute_normal(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> [f32; 3] {
    normalize3(cross3(sub3(b, a), sub3(c, a))).unwrap_or([0.0, 0.0, 1.0])
}

#[cfg(test)]
mod tests {
    use std::f32::consts::PI;

    use super::*;
    use crate::model::{BuildJob, IDENTITY_TRANSFORM, MachineProfile};
    use crate::primitives::{box_mesh, tube_mesh};

    #[test]
    fn split_box_world_xyz_watertight_and_conserves_volume() {
        let b = box_mesh(20.0, 30.0, 40.0).expect("box mesh");
        let orig_vol = b.volume_mm3;

        for (axis, pos, frac) in [
            (CutAxis::X, 2.0_f32, 0.4), // X in [-10, 10], cut at 2 -> + is 8/20=0.4
            (CutAxis::Y, -3.0_f32, 0.6), // Y in [-15, 15], cut at -3 -> + is 18/30=0.6
            (CutAxis::Z, 15.0_f32, 0.625), // Z in [0, 40], cut at 15 -> + is 25/40=0.625
        ] {
            let plane = CutPlane::from_world_axis(axis, pos);
            let res = split_mesh_by_plane(&b, &plane, &CutOptions::default()).expect("split");
            let pos_out = res.positive.expect("pos half");
            let neg_out = res.negative.expect("neg half");

            assert!(
                pos_out.report.is_watertight_manifold(),
                "axis {axis:?} pos not watertight: {:?}",
                pos_out.report
            );
            assert!(
                neg_out.report.is_watertight_manifold(),
                "axis {axis:?} neg not watertight: {:?}",
                neg_out.report
            );
            assert!(
                (pos_out.mesh.volume_mm3 + neg_out.mesh.volume_mm3 - orig_vol).abs() < 1e-2,
                "volume mismatch for {axis:?}"
            );
            assert!(
                (pos_out.mesh.volume_mm3 - orig_vol * frac).abs() < 1e-1,
                "positive volume fraction mismatch for {axis:?}"
            );
        }
    }

    #[test]
    fn split_box_diagonal_part_plane_watertight() {
        let b = box_mesh(20.0, 20.0, 20.0).expect("box mesh");
        let plane =
            CutPlane::from_point_normal([0.0, 0.0, 10.0], [1.0, 0.0, 1.0], 0.0).expect("plane");
        let res = split_mesh_by_plane(&b, &plane, &CutOptions::default()).expect("split");
        let pos_out = res.positive.expect("pos");
        let neg_out = res.negative.expect("neg");

        assert!(pos_out.report.is_watertight_manifold(), "{:?}", pos_out.report);
        assert!(neg_out.report.is_watertight_manifold(), "{:?}", neg_out.report);
        assert!((pos_out.mesh.volume_mm3 - neg_out.mesh.volume_mm3).abs() < 1.0);
        assert!((pos_out.mesh.volume_mm3 + neg_out.mesh.volume_mm3 - b.volume_mm3).abs() < 1.0);
    }

    #[test]
    fn split_hollow_tube_preserves_hole_and_watertightness() {
        let tube = tube_mesh(30.0, 14.0, 24.0, 32).expect("tube");
        let plane = CutPlane::from_world_axis(CutAxis::Z, 12.0);
        let res = split_mesh_by_plane(&tube, &plane, &CutOptions::default()).expect("split");
        let pos_out = res.positive.expect("pos");
        let neg_out = res.negative.expect("neg");

        assert!(pos_out.report.is_watertight_manifold(), "{:?}", pos_out.report);
        assert!(neg_out.report.is_watertight_manifold(), "{:?}", neg_out.report);
        assert!(
            (pos_out.mesh.volume_mm3 + neg_out.mesh.volume_mm3 - tube.volume_mm3).abs() < 1.0
        );
    }

    #[test]
    fn split_keep_single_side_only() {
        let b = box_mesh(20.0, 20.0, 20.0).expect("box");
        let plane = CutPlane::from_world_axis(CutAxis::Z, 10.0);

        let pos_only = split_mesh_by_plane(
            &b,
            &plane,
            &CutOptions {
                keep: CutKeep::Positive,
                ..CutOptions::default()
            },
        )
        .expect("pos only");
        assert!(pos_only.positive.is_some());
        assert!(pos_only.negative.is_none());

        let neg_only = split_mesh_by_plane(
            &b,
            &plane,
            &CutOptions {
                keep: CutKeep::Negative,
                ..CutOptions::default()
            },
        )
        .expect("neg only");
        assert!(neg_only.positive.is_none());
        assert!(neg_only.negative.is_some());
    }

    #[test]
    fn split_with_alignment_pins_and_tolerance_is_watertight_and_accurate() {
        let b = box_mesh(40.0, 30.0, 30.0).expect("box");
        let plane = CutPlane::from_world_axis(CutAxis::Z, 15.0);
        let opts = CutOptions {
            keep: CutKeep::Both,
            pins: AlignmentPinOptions {
                enabled: true,
                count: 2,
                diameter_mm: 4.0,
                height_mm: 5.0,
                tolerance_mm: 0.25,
                chamfer_mm: 0.0,
                pin_side: PinSide::Negative,
                segments: 24,
            },
            auto_repair: false,
        };

        let res = split_mesh_by_plane(&b, &plane, &opts).expect("split with pins");
        assert_eq!(res.placed_pins.len(), 2, "expected 2 pins placed");

        let pos_out = res.positive.expect("socket half");
        let neg_out = res.negative.expect("pin half");
        assert!(
            pos_out.report.is_watertight_manifold(),
            "socket half not watertight: {:?}",
            pos_out.report
        );
        assert!(
            neg_out.report.is_watertight_manifold(),
            "pin half not watertight: {:?}",
            neg_out.report
        );

        let half_vol = b.volume_mm3 * 0.5;
        let expected_pin_vol = 2.0 * f64::from(PI * 2.0 * 2.0 * 5.0);
        let expected_sock_vol = 2.0 * f64::from(PI * 2.25 * 2.25 * 5.25);

        assert!(
            (neg_out.mesh.volume_mm3 - (half_vol + expected_pin_vol)).abs() < 6.0,
            "pin half volume {} vs expected {}",
            neg_out.mesh.volume_mm3,
            half_vol + expected_pin_vol
        );
        assert!(
            (pos_out.mesh.volume_mm3 - (half_vol - expected_sock_vol)).abs() < 8.0,
            "socket half volume {} vs expected {}",
            pos_out.mesh.volume_mm3,
            half_vol - expected_sock_vol
        );
    }

    #[test]
    fn split_pins_respect_thin_part_depth_guard() {
        // Height 6 mm cut at Z=3 -> only 3 mm thick on each side; 5 mm socket must be skipped.
        let thin = box_mesh(30.0, 30.0, 6.0).expect("thin box");
        let plane = CutPlane::from_world_axis(CutAxis::Z, 3.0);
        let opts = CutOptions {
            keep: CutKeep::Both,
            pins: AlignmentPinOptions {
                enabled: true,
                count: 2,
                diameter_mm: 4.0,
                height_mm: 5.0,
                tolerance_mm: 0.25,
                chamfer_mm: 0.4,
                pin_side: PinSide::Negative,
                segments: 24,
            },
            auto_repair: false,
        };
        let res = split_mesh_by_plane(&thin, &plane, &opts).expect("split thin");
        assert!(res.placed_pins.is_empty(), "pins should be skipped on thin part");
        assert!(res.skipped_pins_reason.is_some());
        let pos_out = res.positive.expect("pos");
        let neg_out = res.negative.expect("neg");
        assert!(pos_out.report.is_watertight_manifold(), "pos report: {:?}", pos_out.report);
        assert!(neg_out.report.is_watertight_manifold(), "neg report: {:?}", neg_out.report);
    }

    #[test]
    fn apply_split_results_updates_build_job_and_inherits_metadata() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let mesh = box_mesh(20.0, 20.0, 20.0).expect("box");
        let pid = job.add_part("Bracket", std::sync::Arc::new(mesh.clone()));
        let iid = job.add_instance(pid, IDENTITY_TRANSFORM).expect("inst");
        if let Some(inst) = job.instances.iter_mut().find(|i| i.id == iid) {
            inst.color = Some([200, 100, 50]);
        }

        let plane = CutPlane::from_world_axis(CutAxis::Z, 10.0);
        let res = split_mesh_by_plane(&mesh, &plane, &CutOptions::default()).expect("split");
        let created = job
            .apply_split_results(
                vec![(
                    iid,
                    res.positive.map(|s| s.mesh),
                    res.negative.map(|s| s.mesh),
                )],
                false,
            )
            .expect("apply split");

        assert_eq!(created.len(), 2);
        assert!(job.instance(iid).is_none());
        for &cid in &created {
            let inst = job.instance(cid).expect("created inst");
            assert_eq!(inst.color, Some([200, 100, 50]));
        }
    }

    #[test]
    fn split_local_rotated_axis_and_positive_side_chamfered_pins() {
        // Rotate a 30x30x30 box by 35 degrees around Z and split along its local X axis.
        let b = box_mesh(30.0, 30.0, 30.0).expect("box");
        let ang = 35.0_f32.to_radians();
        let (s, c) = ang.sin_cos();
        let tf: Transform3x4 = [
            [c, -s, 0.0, 50.0],
            [s, c, 0.0, 40.0],
            [0.0, 0.0, 1.0, 5.0],
        ];
        let world_mesh = b.transformed(&tf).expect("transformed");
        let plane = CutPlane::from_local_axis(&tf, b.bounds, CutAxis::X, 0.0);
        let opts = CutOptions {
            keep: CutKeep::Both,
            pins: AlignmentPinOptions {
                enabled: true,
                count: 2,
                diameter_mm: 4.0,
                height_mm: 4.0,
                tolerance_mm: 0.3,
                chamfer_mm: 0.4,
                pin_side: PinSide::Positive,
                segments: 24,
            },
            auto_repair: false,
        };
        let res = split_mesh_by_plane(&world_mesh, &plane, &opts).expect("local split");
        assert_eq!(res.placed_pins.len(), 2);
        let pos_out = res.positive.expect("pos");
        let neg_out = res.negative.expect("neg");
        assert!(pos_out.report.is_watertight_manifold(), "pos report: {:?}", pos_out.report);
        assert!(neg_out.report.is_watertight_manifold(), "neg report: {:?}", neg_out.report);
    }
}
