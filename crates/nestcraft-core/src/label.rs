//! 3D part text labeling: running serial templates, global XYZ axis snapping,
//! interactive surface frame calculation, and batch Extrude/Subtract application.

use std::sync::Arc;

use rapier3d::glamx::Vec3;

use crate::boolean::{BooleanOp, merge_meshes_fast, mesh_boolean_local};
use crate::manifold::{analyze_mesh, repair_if_needed};
use crate::model::{
    Aabb, BuildJob, InstanceId, PartId, Transform3x4, TriMesh, clamp_finite, inv_rigid_point,
    inv_rigid_vec, rot_vec, transform_point,
};
use crate::text_mesh::{
    SubdividedPoly2D, TextAlign, TextMeshOptions, build_text_mesh, extrude_subdivided_polys_mapped,
    layout_text_polys_mm, subdivide_poly2d,
};
use crate::voxel::MeshBvh;
use crate::{NestCraftError, Result};

/// One of the 6 global build-chamber axis directions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GlobalAxisSide {
    /// Top (`+Z` normal, `u = +X`, `v = +Y`).
    #[default]
    PosZ,
    /// Bottom (`-Z` normal, `u = +X`, `v = -Y`).
    NegZ,
    /// Front (`-Y` normal, `u = +X`, `v = +Z`).
    NegY,
    /// Back (`+Y` normal, `u = -X`, `v = +Z`).
    PosY,
    /// Right (`+X` normal, `u = +Y`, `v = +Z`).
    PosX,
    /// Left (`-X` normal, `u = -Y`, `v = +Z`).
    NegX,
}

impl GlobalAxisSide {
    /// All 6 sides in UI display order.
    pub const ALL: [Self; 6] = [
        Self::PosZ,
        Self::NegZ,
        Self::NegY,
        Self::PosY,
        Self::PosX,
        Self::NegX,
    ];

    /// Short display label.
    pub fn label(self) -> &'static str {
        match self {
            Self::PosZ => "+Z Top",
            Self::NegZ => "-Z Bottom",
            Self::NegY => "-Y Front",
            Self::PosY => "+Y Back",
            Self::PosX => "+X Right",
            Self::NegX => "-X Left",
        }
    }

    /// Right-handed global basis `(u_dir, v_dir, n_dir)` so text reads upright from outside.
    pub fn basis(self) -> ([f32; 3], [f32; 3], [f32; 3]) {
        match self {
            Self::PosZ => ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
            Self::NegZ => ([1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]),
            Self::NegY => ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]),
            Self::PosY => ([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
            Self::PosX => ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
            Self::NegX => ([0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]),
        }
    }

    /// Snap an arbitrary world-space unit normal to the closest global axis side.
    pub fn nearest_from_normal(n: [f32; 3]) -> Self {
        let ax = n[0].abs();
        let ay = n[1].abs();
        let az = n[2].abs();
        if az >= ax && az >= ay {
            if n[2] >= 0.0 { Self::PosZ } else { Self::NegZ }
        } else if ay >= ax {
            if n[1] >= 0.0 { Self::PosY } else { Self::NegY }
        } else if n[0] >= 0.0 {
            Self::PosX
        } else {
            Self::NegX
        }
    }

    /// Center point on the corresponding outer face of `wb`.
    pub(crate) fn face_center_on_bounds(self, wb: Aabb) -> [f32; 3] {
        let center = [
            0.5 * (wb[0][0] + wb[1][0]),
            0.5 * (wb[0][1] + wb[1][1]),
            0.5 * (wb[0][2] + wb[1][2]),
        ];
        match self {
            Self::PosZ => [center[0], center[1], wb[1][2]],
            Self::NegZ => [center[0], center[1], wb[0][2]],
            Self::PosY => [center[0], wb[1][1], center[2]],
            Self::NegY => [center[0], wb[0][1], center[2]],
            Self::PosX => [wb[1][0], center[1], center[2]],
            Self::NegX => [wb[0][0], center[1], center[2]],
        }
    }

    /// Raycast from outside this side's AABB face inward onto `mesh` (under `transform`),
    /// returning the world-space surface hit point or falling back to the AABB face center.
    pub(crate) fn raycast_surface_point(
        &self,
        mesh: &TriMesh,
        transform: &Transform3x4,
        wb: Aabb,
    ) -> [f32; 3] {
        let (_, _, n) = self.basis();
        let face_pt = self.face_center_on_bounds(wb);
        raycast_inward_to_surface(mesh, transform, wb, face_pt, n).unwrap_or(face_pt)
    }
}

/// Anchor position when placing a label via interactive viewport face pick.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PickedAnchor {
    /// Center the label at the exact clicked surface point.
    #[default]
    ClickPosition,
    /// Center the label at the centroid of the picked coplanar face.
    FaceCenter,
}

/// How the label is positioned and oriented on each target part.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LabelPlacement {
    /// Automatically raycast onto the chosen global build-chamber side of each part,
    /// with text axes strictly aligned to global XYZ.
    GlobalSide(GlobalAxisSide),
    /// Place at an interactively picked surface point/face in world space.
    PickedSurface {
        /// World-space clicked point on the part surface.
        world_point: [f32; 3],
        /// World-space outward normal of the picked triangle.
        world_normal: [f32; 3],
        /// World-space center of the picked coplanar face.
        face_center: [f32; 3],
        /// When true, snaps the label normal & baseline/up axes to the nearest global `±X/±Y/±Z`.
        snap_to_global_xyz: bool,
        /// Whether to anchor at the clicked point or the coplanar face center.
        anchor: PickedAnchor,
    },
}

impl Default for LabelPlacement {
    fn default() -> Self {
        Self::GlobalSide(GlobalAxisSide::PosZ)
    }
}

/// Geometry operation applied when embedding a label into a part.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LabelOperation {
    /// Raised 3D text protruding outward from the part surface.
    Extrude {
        /// When true, appends closed watertight glyph shells directly instead of running a
        /// boolean union (instant, always succeeds even on non-manifold STLs).
        fast_shell_merge: bool,
    },
    /// Recessed 3D text subtracted (engraved/debossed) into the part surface.
    Subtract,
}

impl Default for LabelOperation {
    fn default() -> Self {
        Self::Extrude {
            fast_shell_merge: false,
        }
    }
}

/// Text template with optional running serial placeholders.
///
/// Supported tokens (case-insensitive):
/// - `{serial}` or `{n}`: running serial formatted with `serial_padding` digits
/// - `{serial:04}` or `{n:04}`: running serial with explicit zero-padding width
/// - `{part}` or `{name}`: part prototype name
/// - `{id}`: numeric instance ID
/// - `{date}`: current UTC date in ISO 8601 format (`YYYY-MM-DD`)
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LabelTemplate {
    /// Template pattern string (e.g. `"SN-{serial:03}"` or `"PART-A"`).
    pub pattern: String,
    /// Starting serial number for the first selected part (`index = 0`).
    pub serial_start: i64,
    /// Increment per part.
    pub serial_step: i64,
    /// Default zero-padding width for `{serial}` / `{n}` when no `:0N` width is specified.
    pub serial_padding: usize,
}

impl Default for LabelTemplate {
    fn default() -> Self {
        Self {
            pattern: "SN-{serial:03}".to_owned(),
            serial_start: 1,
            serial_step: 1,
            serial_padding: 3,
        }
    }
}

impl LabelTemplate {
    /// Returns `true` if `pattern` contains any running-serial token (`{serial...}` or `{n...}`).
    pub fn has_serial_token(&self) -> bool {
        let lower = self.pattern.to_ascii_lowercase();
        lower.contains("{serial}")
            || lower.contains("{serial:")
            || lower.contains("{n}")
            || lower.contains("{n:")
    }

    /// Resolve the template for the `index`-th part in a batch.
    pub fn resolve(&self, index: usize, part_name: &str, instance_id: InstanceId) -> String {
        let serial_val = self
            .serial_start
            .saturating_add((index as i64).saturating_mul(self.serial_step));
        let mut out = String::with_capacity(self.pattern.len() + 16);
        let bytes = self.pattern.as_bytes();
        let mut i = 0usize;

        while i < bytes.len() {
            if bytes[i] == b'{'
                && let Some(rel_end) = self.pattern[i + 1..].find('}')
            {
                let token = &self.pattern[i + 1..i + 1 + rel_end];
                let lower = token.trim().to_ascii_lowercase();
                if let Some(replacement) =
                    resolve_token(&lower, serial_val, self.serial_padding, part_name, instance_id)
                {
                    out.push_str(&replacement);
                    i += rel_end + 2;
                    continue;
                }
            }
            if let Some(ch) = self.pattern[i..].chars().next() {
                out.push(ch);
                i += ch.len_utf8();
            } else {
                break;
            }
        }
        out
    }
}

fn resolve_token(
    lower: &str,
    serial_val: i64,
    default_pad: usize,
    part_name: &str,
    instance_id: InstanceId,
) -> Option<String> {
    if lower == "serial" || lower == "n" {
        return Some(format_serial(serial_val, default_pad));
    }
    if let Some(spec) = lower.strip_prefix("serial:").or_else(|| lower.strip_prefix("n:")) {
        let width = spec.parse::<usize>().unwrap_or(default_pad).min(12);
        return Some(format_serial(serial_val, width));
    }
    if lower == "part" || lower == "name" {
        return Some(part_name.to_owned());
    }
    if lower == "id" {
        return Some(instance_id.0.to_string());
    }
    if lower == "date" {
        return Some(current_iso_date());
    }
    None
}

fn current_iso_date() -> String {
    match std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH) {
        Ok(d) => {
            let ts = crate::report::format_utc_timestamp(d.as_secs());
            ts.split_once(' ').map_or(ts.as_str(), |(date, _)| date).to_owned()
        }
        Err(_) => "2026-01-01".to_owned(),
    }
}

fn format_serial(val: i64, pad: usize) -> String {
    let pad = pad.min(12);
    if pad <= 1 {
        val.to_string()
    } else if val < 0 {
        format!("-{:0width$}", val.unsigned_abs(), width = pad)
    } else {
        format!("{val:0pad$}")
    }
}

/// Curvature axis when wrapping text onto a cylinder.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CylinderWrapAxis {
    /// Wrap horizontally along the text baseline (`u` curves around the cylinder, `v` runs along its axis).
    #[default]
    Horizontal,
    /// Wrap vertically across the text height (`v` curves around the cylinder, `u` runs along its axis).
    Vertical,
}

/// Bend direction for in-plane circular arc text.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ArcDirection {
    /// Arch along the top of a circle (clockwise, center below text).
    #[default]
    Top,
    /// Curve along the bottom of a circle (counter-clockwise, center above text).
    Bottom,
}

/// How the 3D text geometry conforms to the target surface.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum LabelConform {
    /// Planar flat text tangent to the placement frame.
    #[default]
    Flat,
    /// In-plane circular arc of `radius_mm` (flat on the plane, coradial to a cylinder/ring).
    Arc {
        radius_mm: f32,
        direction: ArcDirection,
        /// When true, the arc center is placed at the frame anchor (or projected
        /// `cylinder_center_world`) so the text sits at `radius_mm` and `Rotation` orbits it
        /// around the ring. When false, the text midpoint stays at the frame anchor.
        center_at_anchor: bool,
        /// Optional world-space point on a user-picked cylinder axis; projected onto the label
        /// plane to serve as the exact coradial arc center (works even when the cylinder is a hole).
        cylinder_center_world: Option<[f32; 3]>,
    },
    /// Wrap around the outside (convex) of a cylinder of `radius_mm`.
    ConvexCylinder {
        radius_mm: f32,
        axis: CylinderWrapAxis,
    },
    /// Wrap around the inside (concave bore) of a cylinder of `radius_mm`.
    ConcaveCylinder {
        radius_mm: f32,
        axis: CylinderWrapAxis,
    },
    /// Orthographically project every text vertex from the placement plane onto the part mesh surface.
    ProjectToSurface,
}

impl LabelConform {
    /// Returns `true` for 3D cylindrical wrap modes where `(U, V)` offsets slide along the cylinder.
    pub fn is_cylinder_wrap(self) -> bool {
        matches!(self, Self::ConvexCylinder { .. } | Self::ConcaveCylinder { .. })
    }
}

/// Complete configuration for applying a 3D text label to one or more part instances.
#[derive(Debug, Clone, PartialEq)]
pub struct LabelConfig {
    /// Text / running-serial template.
    pub template: LabelTemplate,
    /// Extrude (emboss) or Subtract (engrave).
    pub operation: LabelOperation,
    /// Physical text height in millimetres.
    pub height_mm: f32,
    /// Extrusion height or engraving depth in millimetres.
    pub depth_mm: f32,
    /// Letter spacing multiplier (`1.0` = normal).
    pub letter_spacing: f32,
    /// Line-to-line vertical pitch multiplier for multiline labels (`1.25` = 125%).
    pub line_spacing: f32,
    /// Horizontal text alignment for multiline labels.
    pub align: TextAlign,
    /// Variable-font weight (`400.0` = regular, `700.0` = bold).
    pub font_weight: f32,
    /// Face index inside a `.ttc` collection.
    pub font_index: u32,
    /// In-plane rotation around the surface normal in degrees.
    pub rotation_deg: f32,
    /// In-plane `(u, v)` offset in millimetres (or circumferential/axial offset on cylinders).
    pub offset_uv_mm: [f32; 2],
    /// Surface/radial normal offset in millimetres (`+` outward along normal, `-` inward).
    pub offset_n_mm: f32,
    /// Surface placement & global XYZ snap mode.
    pub placement: LabelPlacement,
    /// Surface shaping / conforming mode (Flat, Arc, Convex/Concave Cylinder, Project to Surface).
    pub conform: LabelConform,
}

impl Default for LabelConfig {
    fn default() -> Self {
        Self {
            template: LabelTemplate::default(),
            operation: LabelOperation::default(),
            height_mm: 5.0,
            depth_mm: 0.6,
            letter_spacing: 1.0,
            line_spacing: 1.25,
            align: TextAlign::Center,
            font_weight: 600.0,
            font_index: 0,
            rotation_deg: 0.0,
            offset_uv_mm: [0.0, 0.0],
            offset_n_mm: 0.0,
            placement: LabelPlacement::default(),
            conform: LabelConform::default(),
        }
    }
}

/// Right-handed 3D coordinate frame `(origin, u_dir, v_dir, n_dir)`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LabelFrame {
    pub origin: [f32; 3],
    pub u_dir: [f32; 3],
    pub v_dir: [f32; 3],
    pub n_dir: [f32; 3],
}

impl LabelFrame {
    /// Map a point `[u, v, n]` in label-local coordinates into this frame's space.
    pub fn map_point(&self, p: [f32; 3]) -> [f32; 3] {
        [
            self.origin[0] + self.u_dir[0] * p[0] + self.v_dir[0] * p[1] + self.n_dir[0] * p[2],
            self.origin[1] + self.u_dir[1] * p[0] + self.v_dir[1] * p[1] + self.n_dir[1] * p[2],
            self.origin[2] + self.u_dir[2] * p[0] + self.v_dir[2] * p[1] + self.n_dir[2] * p[2],
        ]
    }

    /// Transform a world-space frame into an instance's local mesh space using the inverse
    /// of its rigid 3x4 transform (`R^T * (p - t)`).
    pub fn to_local(&self, m: &Transform3x4) -> Self {
        Self {
            origin: inv_rigid_point(m, self.origin),
            u_dir: Vec3::from_array(inv_rigid_vec(m, self.u_dir))
                .normalize_or(Vec3::X)
                .to_array(),
            v_dir: Vec3::from_array(inv_rigid_vec(m, self.v_dir))
                .normalize_or(Vec3::X)
                .to_array(),
            n_dir: Vec3::from_array(inv_rigid_vec(m, self.n_dir))
                .normalize_or(Vec3::X)
                .to_array(),
        }
    }
}

/// Summary returned after applying labels to a batch of instances.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LabelApplySummary {
    /// Number of instances labeled.
    pub labeled_count: usize,
    /// Number of instances that fell back to fast shell merge (e.g. non-manifold part on Extrude).
    pub fallback_merge_count: usize,
    /// Resolved label strings applied (in order).
    pub applied_texts: Vec<String>,
    /// Part IDs whose meshes were created or updated (for cache invalidation).
    pub touched_part_ids: Vec<PartId>,
}

/// Compute the world-space [`LabelFrame`] for placing a label on `instance_id` inside `job`.
pub fn compute_world_label_frame(
    job: &BuildJob,
    instance_id: InstanceId,
    cfg: &LabelConfig,
) -> Option<LabelFrame> {
    let inst = job.instances.iter().find(|i| i.id == instance_id)?;
    let proto = job.part(inst.part_id)?;
    let wb = inst.mesh_world_bounds(&proto.mesh);

    let (base_origin, base_u, base_v, base_n) = match cfg.placement {
        LabelPlacement::GlobalSide(side) => {
            let (u, v, n) = side.basis();
            (side.face_center_on_bounds(wb), u, v, n)
        }
        LabelPlacement::PickedSurface {
            world_point,
            world_normal,
            face_center,
            snap_to_global_xyz,
            anchor,
        } => {
            let pt = match anchor {
                PickedAnchor::ClickPosition => world_point,
                PickedAnchor::FaceCenter => face_center,
            };
            if snap_to_global_xyz {
                let side = GlobalAxisSide::nearest_from_normal(world_normal);
                let (u, v, n) = side.basis();
                (pt, u, v, n)
            } else {
                let n = Vec3::from_array(world_normal).normalize_or(Vec3::X).to_array();
                let (u, v) = build_tangent_basis_aligned_to_global(n);
                (pt, u, v, n)
            }
        }
    };

    // Apply in-plane rotation around `base_n`.
    let rad = clamp_finite(cfg.rotation_deg, 0.0, -360.0, 360.0).to_radians();
    let (s, c) = rad.sin_cos();
    let u_vec = (Vec3::from_array(base_u) * c + Vec3::from_array(base_v) * s).normalize_or(Vec3::X);
    let v_vec = Vec3::from_array(base_n).cross(u_vec).normalize_or(Vec3::X);
    let u_dir = u_vec.to_array();
    let v_dir = v_vec.to_array();

    // Apply in-plane (u, v) offset. For cylindrical wrap modes, (u, v) offset is applied in
    // unwrapped cylinder coordinates before wrapping so U slides cleanly around the cylinder
    // circumference without breaking tangency.
    let (off_u, off_v) = if cfg.conform.is_cylinder_wrap() {
        (0.0_f32, 0.0_f32)
    } else {
        (
            clamp_finite(cfg.offset_uv_mm[0], 0.0, -1000.0, 1000.0),
            clamp_finite(cfg.offset_uv_mm[1], 0.0, -1000.0, 1000.0),
        )
    };
    let has_offset = off_u.abs() > 1e-4 || off_v.abs() > 1e-4;
    let target_pt = (Vec3::from_array(base_origin) + u_vec * off_u + v_vec * off_v).to_array();

    // If an explicit cylinder center was picked for Arc mode, project it orthogonally onto the
    // label plane (without raycasting at the center itself, which may be an empty bore/hole).
    let final_origin = if let LabelConform::Arc {
        cylinder_center_world: Some(cyl_c),
        ..
    } = cfg.conform
    {
        let plane_pt = match cfg.placement {
            LabelPlacement::GlobalSide(side) => {
                side.raycast_surface_point(&proto.mesh, &inst.transform, wb)
            }
            LabelPlacement::PickedSurface { .. } => base_origin,
        };
        let n_v = Vec3::from_array(base_n);
        let c_v = Vec3::from_array(cyl_c);
        let p_v = Vec3::from_array(plane_pt);
        let proj = c_v - n_v * (c_v - p_v).dot(n_v);
        (proj + u_vec * off_u + v_vec * off_v).to_array()
    } else {
        // For GlobalSide placement (or when offset moved off the initial point), raycast inward
        // along `-base_n` to seat the label directly onto the actual part surface.
        match cfg.placement {
            LabelPlacement::GlobalSide(side) if !has_offset => {
                side.raycast_surface_point(&proto.mesh, &inst.transform, wb)
            }
            LabelPlacement::GlobalSide(_) => {
                raycast_inward_to_surface(&proto.mesh, &inst.transform, wb, target_pt, base_n)
                    .unwrap_or(target_pt)
            }
            LabelPlacement::PickedSurface { .. } if has_offset => {
                raycast_inward_to_surface(&proto.mesh, &inst.transform, wb, target_pt, base_n)
                    .unwrap_or(target_pt)
            }
            LabelPlacement::PickedSurface { .. } => target_pt,
        }
    };

    Some(LabelFrame {
        origin: final_origin,
        u_dir,
        v_dir,
        n_dir: base_n,
    })
}

/// Build a world-space 3D preview [`TriMesh`] of the label on `instance_id` for the isolated
/// Label Studio viewport.
pub fn build_label_preview_mesh_world(
    job: &BuildJob,
    instance_id: InstanceId,
    text: &str,
    cfg: &LabelConfig,
    font_bytes: Option<&[u8]>,
) -> Option<TriMesh> {
    if text.trim().is_empty() {
        return None;
    }
    let inst = job.instances.iter().find(|i| i.id == instance_id)?;
    let proto = job.part(inst.part_id)?;
    let world_frame = compute_world_label_frame(job, instance_id, cfg)?;
    let local_frame = world_frame.to_local(&inst.transform);
    let depth_mm = clamp_finite(cfg.depth_mm, 0.6, 0.05, 50.0);
    let height_mm = clamp_finite(cfg.height_mm, 5.0, 0.5, 500.0);
    // For Subtract preview, lift slightly proud of the surface (+0.08 mm) so the red cutter
    // silhouette is unmistakably visible on top of the solid part surface.
    let (z_min_mm, z_max_mm) = match cfg.operation {
        LabelOperation::Extrude { .. } => (-0.05, depth_mm),
        LabelOperation::Subtract => (-depth_mm, 0.08),
    };
    let opts = TextMeshOptions {
        height_mm,
        z_min_mm,
        z_max_mm,
        letter_spacing: cfg.letter_spacing,
        line_spacing: cfg.line_spacing,
        align: cfg.align,
        font_weight: cfg.font_weight,
        font_index: cfg.font_index,
    };
    let local_mesh = build_label_tool_mesh_local(
        text,
        font_bytes,
        &opts,
        &local_frame,
        cfg.conform,
        cfg.offset_uv_mm,
        cfg.offset_n_mm,
        &proto.mesh,
        cfg.placement,
    )
    .ok()?;
    let world_positions: Vec<[f32; 3]> = local_mesh
        .positions
        .iter()
        .map(|&p| transform_point(&inst.transform, p))
        .collect();
    TriMesh::from_indexed(world_positions, local_mesh.indices).ok()
}

/// Apply 3D text labels to `instance_ids` inside `job`.
///
/// Automatically forks unique [`PartPrototype`]s whenever an instance shares its `PartId`
/// with unselected siblings or receives a distinct serialized label string.
pub fn apply_labels_to_instances(
    job: &mut BuildJob,
    instance_ids: &[InstanceId],
    cfg: &LabelConfig,
    font_bytes: Option<&[u8]>,
) -> Result<LabelApplySummary> {
    if instance_ids.is_empty() {
        return Err(NestCraftError::InvalidInput(
            "no parts selected for labeling".to_owned(),
        ));
    }

    let depth_mm = clamp_finite(cfg.depth_mm, 0.6, 0.05, 50.0);
    let height_mm = clamp_finite(cfg.height_mm, 5.0, 0.5, 500.0);
    let embed_mm = 0.15_f32.min(depth_mm * 0.5).max(0.05);

    let (z_min_mm, z_max_mm) = match cfg.operation {
        LabelOperation::Extrude { .. } => (-embed_mm, depth_mm),
        LabelOperation::Subtract => (-depth_mm, embed_mm),
    };

    let mut applied_texts = Vec::with_capacity(instance_ids.len());
    let mut touched_part_ids = Vec::new();
    let mut fallback_merge_count = 0usize;

    // If PickedSurface is used across a batch (e.g. multiplied serial copies), capture the
    // reference instance's transform so each copy receives the label at the same local spot.
    let ref_transform = instance_ids
        .first()
        .and_then(|&id| job.instances.iter().find(|i| i.id == id))
        .map(|i| i.transform);

    for (batch_idx, &iid) in instance_ids.iter().enumerate() {
        let Some(inst_pos) = job.instances.iter().position(|i| i.id == iid) else {
            continue;
        };
        let orig_part_id = job.instances[inst_pos].part_id;
        let inst_transform = job.instances[inst_pos].transform;
        let Some(orig_proto) = job.part(orig_part_id).cloned() else {
            continue;
        };

        let resolved_text = cfg.template.resolve(batch_idx, &orig_proto.name, iid);
        if resolved_text.trim().is_empty() {
            return Err(NestCraftError::InvalidInput(
                "resolved label text is empty".to_owned(),
            ));
        }

        let mut inst_cfg = cfg.clone();
        if batch_idx > 0
            && let Some(ref_tf) = ref_transform
        {
            if let LabelPlacement::PickedSurface {
                world_point,
                world_normal,
                face_center,
                snap_to_global_xyz,
                anchor,
            } = cfg.placement
            {
                let lp = inv_rigid_point(&ref_tf, world_point);
                let lfc = inv_rigid_point(&ref_tf, face_center);
                let ln = Vec3::from_array(inv_rigid_vec(&ref_tf, world_normal))
                    .normalize_or(Vec3::X)
                    .to_array();
                inst_cfg.placement = LabelPlacement::PickedSurface {
                    world_point: transform_point(&inst_transform, lp),
                    world_normal: Vec3::from_array(rot_vec(&inst_transform, ln))
                        .normalize_or(Vec3::X)
                        .to_array(),
                    face_center: transform_point(&inst_transform, lfc),
                    snap_to_global_xyz,
                    anchor,
                };
            }
            if let LabelConform::Arc {
                cylinder_center_world: Some(cyl_c),
                radius_mm,
                direction,
                center_at_anchor,
            } = cfg.conform
            {
                let lc = inv_rigid_point(&ref_tf, cyl_c);
                inst_cfg.conform = LabelConform::Arc {
                    radius_mm,
                    direction,
                    center_at_anchor,
                    cylinder_center_world: Some(transform_point(&inst_transform, lc)),
                };
            }
        }

        let world_frame = compute_world_label_frame(job, iid, &inst_cfg).ok_or_else(|| {
            NestCraftError::InvalidInput("could not compute label placement frame".to_owned())
        })?;
        let local_frame = world_frame.to_local(&inst_transform);

        let text_opts = TextMeshOptions {
            height_mm,
            z_min_mm,
            z_max_mm,
            letter_spacing: cfg.letter_spacing,
            line_spacing: cfg.line_spacing,
            align: cfg.align,
            font_weight: cfg.font_weight,
            font_index: cfg.font_index,
        };
        let tool_mesh = build_label_tool_mesh_local(
            &resolved_text,
            font_bytes,
            &text_opts,
            &local_frame,
            inst_cfg.conform,
            inst_cfg.offset_uv_mm,
            inst_cfg.offset_n_mm,
            &orig_proto.mesh,
            inst_cfg.placement,
        )?;

        let raw_mesh = match cfg.operation {
            LabelOperation::Extrude { fast_shell_merge } => {
                if fast_shell_merge {
                    merge_meshes_fast(&orig_proto.mesh, &tool_mesh)?
                } else {
                    let is_manifold = analyze_mesh(&orig_proto.mesh).is_watertight_manifold();
                    if is_manifold {
                        match mesh_boolean_local(&orig_proto.mesh, &tool_mesh, BooleanOp::Union) {
                            Ok(m) if !m.indices.is_empty() => m,
                            _ => {
                                fallback_merge_count += 1;
                                merge_meshes_fast(&orig_proto.mesh, &tool_mesh)?
                            }
                        }
                    } else {
                        fallback_merge_count += 1;
                        merge_meshes_fast(&orig_proto.mesh, &tool_mesh)?
                    }
                }
            }
            LabelOperation::Subtract => {
                mesh_boolean_local(&orig_proto.mesh, &tool_mesh, BooleanOp::Difference)?
            }
        };

        // Automatically repair any non-manifold seam or inconsistent normals after boolean
        // so the labeled part renders cleanly without requiring a manual "Fix" pass.
        let should_repair = !matches!(
            cfg.operation,
            LabelOperation::Extrude {
                fast_shell_merge: true
            }
        );
        let (new_mesh, _, _) = repair_if_needed(raw_mesh, should_repair);

        // Fork a unique PartPrototype if any other instance shares `orig_part_id`.
        let shared_count = job
            .instances
            .iter()
            .filter(|i| i.part_id == orig_part_id)
            .count();
        let target_part_id = if shared_count > 1 {
            let new_pid = job.add_part(orig_proto.name.clone(), Arc::new(new_mesh));
            if let Some(p) = job.part_mut(new_pid) {
                p.default_constraint = orig_proto.default_constraint;
                p.quoting = orig_proto.quoting;
            }
            job.instances[inst_pos].part_id = new_pid;
            new_pid
        } else {
            job.replace_part_mesh(orig_part_id, Arc::new(new_mesh));
            orig_part_id
        };

        if !touched_part_ids.contains(&target_part_id) {
            touched_part_ids.push(target_part_id);
        }
        applied_texts.push(resolved_text);
    }

    Ok(LabelApplySummary {
        labeled_count: applied_texts.len(),
        fallback_merge_count,
        applied_texts,
        touched_part_ids,
    })
}

#[allow(clippy::too_many_arguments)]
fn build_label_tool_mesh_local(
    text: &str,
    font_bytes: Option<&[u8]>,
    text_opts: &TextMeshOptions,
    local_frame: &LabelFrame,
    conform: LabelConform,
    offset_uv_mm: [f32; 2],
    offset_n_mm: f32,
    part_mesh: &TriMesh,
    placement: LabelPlacement,
) -> Result<TriMesh> {
    let off_n = clamp_finite(offset_n_mm, 0.0, -500.0, 500.0);
    let z0 = text_opts.z_min_mm + off_n;
    let z1 = text_opts.z_max_mm + off_n;
    if z1 <= z0 + 1e-4 {
        return Err(NestCraftError::InvalidInput(
            "text extrusion z_max_mm must exceed z_min_mm".to_owned(),
        ));
    }

    match conform {
        LabelConform::Flat => {
            let mut shifted_opts = *text_opts;
            shifted_opts.z_min_mm = z0;
            shifted_opts.z_max_mm = z1;
            let raw = build_text_mesh(text, font_bytes, &shifted_opts)?;
            let positions: Vec<[f32; 3]> = raw
                .positions
                .iter()
                .map(|&p| local_frame.map_point(p))
                .collect();
            TriMesh::from_indexed(positions, raw.indices)
        }
        LabelConform::Arc {
            radius_mm,
            direction,
            center_at_anchor,
            ..
        } => {
            let r_nom = clamp_finite(radius_mm, 20.0, 1.0, 10_000.0);
            let max_edge = (r_nom * 4.0_f32.to_radians()).clamp(0.35, 1.5);
            let polys = layout_text_polys_mm(text, font_bytes, text_opts)?;
            let sub_polys: Vec<SubdividedPoly2D> = polys
                .iter()
                .map(|p| subdivide_poly2d(p, max_edge))
                .collect();
            extrude_subdivided_polys_mapped(&sub_polys, |[u, v]| {
                let theta = u / r_nom;
                let (s, c) = theta.sin_cos();
                let (up, vp) = match direction {
                    ArcDirection::Top => {
                        let r = (r_nom + v).max(0.1);
                        let vp = if center_at_anchor {
                            r * c
                        } else {
                            r * c - r_nom
                        };
                        (r * s, vp)
                    }
                    ArcDirection::Bottom => {
                        let r = (r_nom - v).max(0.1);
                        let vp = if center_at_anchor {
                            -r * c
                        } else {
                            r_nom - r * c
                        };
                        (r * s, vp)
                    }
                };
                (
                    local_frame.map_point([up, vp, z0]),
                    local_frame.map_point([up, vp, z1]),
                )
            })
        }
        LabelConform::ConvexCylinder { radius_mm, axis } => {
            let r_nom = clamp_finite(radius_mm, 20.0, 1.0, 10_000.0);
            let max_edge = (r_nom * 4.0_f32.to_radians()).clamp(0.35, 1.5);
            let off_u = clamp_finite(offset_uv_mm[0], 0.0, -1000.0, 1000.0);
            let off_v = clamp_finite(offset_uv_mm[1], 0.0, -1000.0, 1000.0);
            let r0 = (r_nom + z0).max(0.1);
            let r1 = (r_nom + z1).max(r0 + 0.05);
            let polys = layout_text_polys_mm(text, font_bytes, text_opts)?;
            let sub_polys: Vec<SubdividedPoly2D> = polys
                .iter()
                .map(|p| subdivide_poly2d(p, max_edge))
                .collect();
            extrude_subdivided_polys_mapped(&sub_polys, |[u, v]| {
                let uw = u + off_u;
                let vw = v + off_v;
                let (p0, p1) = match axis {
                    CylinderWrapAxis::Horizontal => {
                        let (s, c) = (uw / r_nom).sin_cos();
                        ([r0 * s, vw, r0 * c - r_nom], [r1 * s, vw, r1 * c - r_nom])
                    }
                    CylinderWrapAxis::Vertical => {
                        let (s, c) = (vw / r_nom).sin_cos();
                        ([uw, r0 * s, r0 * c - r_nom], [uw, r1 * s, r1 * c - r_nom])
                    }
                };
                (local_frame.map_point(p0), local_frame.map_point(p1))
            })
        }
        LabelConform::ConcaveCylinder { radius_mm, axis } => {
            let r_nom = clamp_finite(radius_mm, 20.0, 1.0, 10_000.0);
            let max_edge = (r_nom * 4.0_f32.to_radians()).clamp(0.35, 1.5);
            let off_u = clamp_finite(offset_uv_mm[0], 0.0, -1000.0, 1000.0);
            let off_v = clamp_finite(offset_uv_mm[1], 0.0, -1000.0, 1000.0);
            let r1 = (r_nom - z1).max(0.1);
            let r0 = (r_nom - z0).max(r1 + 0.05);
            let polys = layout_text_polys_mm(text, font_bytes, text_opts)?;
            let sub_polys: Vec<SubdividedPoly2D> = polys
                .iter()
                .map(|p| subdivide_poly2d(p, max_edge))
                .collect();
            extrude_subdivided_polys_mapped(&sub_polys, |[u, v]| {
                let uw = u + off_u;
                let vw = v + off_v;
                let (p0, p1) = match axis {
                    CylinderWrapAxis::Horizontal => {
                        let (s, c) = (uw / r_nom).sin_cos();
                        ([r0 * s, vw, r_nom - r0 * c], [r1 * s, vw, r_nom - r1 * c])
                    }
                    CylinderWrapAxis::Vertical => {
                        let (s, c) = (vw / r_nom).sin_cos();
                        ([uw, r0 * s, r_nom - r0 * c], [uw, r1 * s, r_nom - r1 * c])
                    }
                };
                (local_frame.map_point(p0), local_frame.map_point(p1))
            })
        }
        LabelConform::ProjectToSurface => {
            let height_mm = clamp_finite(text_opts.height_mm, 5.0, 0.5, 500.0);
            let max_edge = (height_mm * 0.12).clamp(0.35, 1.2);
            let polys = layout_text_polys_mm(text, font_bytes, text_opts)?;
            let sub_polys: Vec<SubdividedPoly2D> = polys
                .iter()
                .map(|p| subdivide_poly2d(p, max_edge))
                .collect();

            let mut min_u = f32::INFINITY;
            let mut max_u = f32::NEG_INFINITY;
            let mut min_v = f32::INFINITY;
            let mut max_v = f32::NEG_INFINITY;
            for sp in &sub_polys {
                for &[u, v] in &sp.verts {
                    min_u = min_u.min(u);
                    max_u = max_u.max(u);
                    min_v = min_v.min(v);
                    max_v = max_v.max(v);
                }
            }
            let text_span = (max_u - min_u).max(max_v - min_v).max(4.0);
            let extent = (Vec3::from_array(part_mesh.bounds[1])
                - Vec3::from_array(part_mesh.bounds[0]))
            .length()
            .max(10.0);
            let full_back = extent + 2.0;
            let primary_back = match placement {
                LabelPlacement::GlobalSide(_) => full_back,
                LabelPlacement::PickedSurface { .. } => full_back.min(text_span.max(12.0)),
            };

            let bvh = MeshBvh::build(part_mesh);
            let n_v = Vec3::from_array(local_frame.n_dir);
            let ray_dir = (-n_v).to_array();

            // Raycast every unique vertex once and record hits + coordinates for overhanging fallback.
            let total_verts: usize = sub_polys.iter().map(|sp| sp.verts.len()).sum();
            let mut elevations: Vec<Option<f32>> = Vec::with_capacity(total_verts);
            let mut valid_samples: Vec<([f32; 2], f32)> = Vec::with_capacity(total_verts);

            for sp in &sub_polys {
                for &uv in &sp.verts {
                    let base = Vec3::from_array(local_frame.map_point([uv[0], uv[1], 0.0]));
                    let ray_origin = (base + n_v * primary_back).to_array();
                    let hit = bvh
                        .raycast(part_mesh, ray_origin, ray_dir, 1e-6, f32::MAX, None)
                        .map(|(t, _)| primary_back - t)
                        .or_else(|| {
                            if (full_back - primary_back).abs() > 1e-3 {
                                let far_origin = (base + n_v * full_back).to_array();
                                bvh.raycast(part_mesh, far_origin, ray_dir, 1e-6, f32::MAX, None)
                                    .map(|(t, _)| full_back - t)
                            } else {
                                None
                            }
                        });
                    if let Some(h) = hit {
                        valid_samples.push((uv, h));
                    }
                    elevations.push(hit);
                }
            }

            // Fill any overhanging vertices using the nearest valid 2D sample so edges never spike.
            let mut resolved_h: Vec<f32> = Vec::with_capacity(total_verts);
            let mut idx = 0usize;
            for sp in &sub_polys {
                for &uv in &sp.verts {
                    let h = if let Some(hit_h) = elevations.get(idx).copied().flatten() {
                        hit_h
                    } else if let Some((_, nearest_h)) = valid_samples.iter().min_by(|(a, _), (b, _)| {
                        let da = (a[0] - uv[0]).powi(2) + (a[1] - uv[1]).powi(2);
                        let db = (b[0] - uv[0]).powi(2) + (b[1] - uv[1]).powi(2);
                        da.total_cmp(&db)
                    }) {
                        *nearest_h
                    } else {
                        0.0
                    };
                    resolved_h.push(h);
                    idx += 1;
                }
            }

            let mut cursor = 0usize;
            extrude_subdivided_polys_mapped(&sub_polys, |uv| {
                let h = resolved_h.get(cursor).copied().unwrap_or(0.0);
                cursor += 1;
                (
                    local_frame.map_point([uv[0], uv[1], h + z0]),
                    local_frame.map_point([uv[0], uv[1], h + z1]),
                )
            })
        }
    }
}

fn raycast_inward_to_surface(
    mesh: &TriMesh,
    transform: &Transform3x4,
    wb: Aabb,
    target_pt: [f32; 3],
    outward_n: [f32; 3],
) -> Option<[f32; 3]> {
    let extent = (Vec3::from_array(wb[1]) - Vec3::from_array(wb[0]))
        .length()
        .max(10.0);
    let n_v = Vec3::from_array(outward_n);
    let ray_origin_w = (Vec3::from_array(target_pt) + n_v * (extent + 2.0)).to_array();
    let ray_dir_w = (-n_v).to_array();
    let ray_origin_l = inv_rigid_point(transform, ray_origin_w);
    let ray_dir_l = Vec3::from_array(inv_rigid_vec(transform, ray_dir_w))
        .normalize_or(Vec3::X)
        .to_array();
    let bvh = MeshBvh::build(mesh);
    let (t_hit, _) = bvh.raycast(mesh, ray_origin_l, ray_dir_l, 1e-6, f32::MAX, None)?;
    let local_hit = (Vec3::from_array(ray_origin_l) + Vec3::from_array(ray_dir_l) * t_hit).to_array();
    Some(transform_point(transform, local_hit))
}

fn build_tangent_basis_aligned_to_global(n: [f32; 3]) -> ([f32; 3], [f32; 3]) {
    // Prefer global +Z as "up" unless the face is nearly horizontal, in which case use +Y.
    let nv = Vec3::from_array(n);
    let ref_up = if nv.z.abs() < 0.9 {
        Vec3::Z
    } else if nv.z >= 0.0 {
        Vec3::Y
    } else {
        Vec3::NEG_Y
    };
    let u = ref_up.cross(nv).normalize_or(Vec3::X);
    let v = nv.cross(u).normalize_or(Vec3::X);
    (u.to_array(), v.to_array())
}

#[cfg(test)]
#[path = "tests/label.rs"]
mod tests;
