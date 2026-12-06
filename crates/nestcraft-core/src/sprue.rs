//! Parametric SLS Sprue Studio: tapered breakaway branches ("splinters"),
//! Wheel (radial hub / open ring) and Tree (1-sided / 2-sided / 4-way runner)
//! cluster generators with auto-clearance spacing, optional 3D ID label tags,
//! and automatic `PartGroup` creation.

use std::f32::consts::{PI, TAU};
use std::sync::Arc;

use crate::boolean::RayBvh;
use crate::label::GlobalAxisSide;
use crate::model::{
    Aabb, BuildJob, GroupId, IDENTITY_TRANSFORM, InstanceId, PartId, Transform3x4, TriMesh,
    clamp_finite, transform_point,
};
use crate::text_mesh::{TextAlign, TextMeshOptions, build_text_mesh, measure_text_mm};
use crate::{NestCraftError, Result};

/// Radial segments used for tapered branches and cylindrical spines.
const BRANCH_SEGMENTS: usize = 16;
/// Radial segments used for the central spine cylinder.
const SPINE_SEGMENTS: usize = 20;
/// Major segments used for an open-ring wheel hub.
const RING_MAJOR_SEGMENTS: usize = 36;
/// Tube cross-section segments for an open-ring wheel hub.
const RING_TUBE_SEGMENTS: usize = 14;

/// Hub style for a radial [`SprueLayout::Wheel`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum WheelHubStyle {
    /// Solid central post cylinder with spokes extending to the center.
    #[default]
    SolidPost,
    /// Open toroidal ring at the spoke tips (saves powder on large wheels).
    OpenRing,
}

/// Branching pattern along the spine for [`SprueLayout::Tree`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TreePattern {
    /// Single-sided comb (`0°`).
    OneSided,
    /// Two-sided opposing runner (`0°`, `180°`).
    #[default]
    TwoSided,
    /// Four-way cross casting tree (`0°`, `90°`, `180°`, `270°`).
    FourWay,
}

impl TreePattern {
    /// Branch angles (in radians) per row along the spine.
    pub fn row_angles_rad(self) -> &'static [f32] {
        match self {
            Self::OneSided => &[0.0],
            Self::TwoSided => &[0.0, PI],
            Self::FourWay => &[0.0, 0.5 * PI, PI, 1.5 * PI],
        }
    }
}

/// Cluster layout when connecting parts with a spine/hub.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SprueLayout {
    /// Radial wheel around a central post or open ring, optionally stacked in tiers.
    Wheel {
        hub_style: WheelHubStyle,
        tiers: usize,
    },
    /// Linear central spine with branches along its length.
    Tree { pattern: TreePattern },
}

impl Default for SprueLayout {
    fn default() -> Self {
        Self::Wheel {
            hub_style: WheelHubStyle::SolidPost,
            tiers: 1,
        }
    }
}

/// How the branch ("splinter") attachment point and direction are chosen on the source part.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SprueAnchor {
    /// Automatically raycast onto the chosen global build-chamber side of the part.
    GlobalSide(GlobalAxisSide),
    /// Interactively picked surface point & outward normal in world space.
    PickedSurface {
        world_point: [f32; 3],
        world_normal: [f32; 3],
        snap_to_global_xyz: bool,
    },
}

impl Default for SprueAnchor {
    fn default() -> Self {
        Self::GlobalSide(GlobalAxisSide::NegX)
    }
}

/// Complete configuration for generating a sprue cluster or standalone splinters.
#[derive(Debug, Clone, PartialEq)]
pub struct SprueConfig {
    /// Where the branch attaches on the primary part.
    pub anchor: SprueAnchor,
    /// Gate diameter right at the part surface (mm) — thin breakaway point.
    pub connection_diameter_mm: f32,
    /// Branch diameter at the far end / spine junction (mm).
    pub ending_diameter_mm: f32,
    /// Exposed branch length from part surface to far end / hub (mm).
    pub branch_length_mm: f32,
    /// Penetration depth into the part along `-branch_dir` (mm) for solid fusion.
    pub embed_mm: f32,
    /// Whether to generate a connecting spine/hub across all copies.
    pub connect_spine: bool,
    /// Diameter of the central spine post or open ring tube (mm).
    pub spine_diameter_mm: f32,
    /// Cluster layout (`Wheel` or `Tree`) when `connect_spine` is true.
    pub layout: SprueLayout,
    /// Total number of part instances in the cluster (`1..=200`).
    pub copies: usize,
    /// Target minimum clearance gap between neighboring parts (mm).
    pub part_gap_mm: f32,
    /// Automatically compute wheel radius / tree pitch from part extents + `part_gap_mm`.
    pub auto_spacing: bool,
    /// Manual hub radius (Wheel) or row pitch (Tree) in mm when `auto_spacing` is false.
    pub manual_spacing_mm: f32,
    /// Emboss a 3D identification label tag onto the hub/spine when `connect_spine` is true.
    pub label_enabled: bool,
    /// Text for the 3D ID tag (defaults to part name if empty).
    pub label_text: String,
    /// Protrusion height of the 3D label text (mm).
    pub label_depth_mm: f32,
    /// Display name for the created `PartGroup`.
    pub group_name: String,
}

impl Default for SprueConfig {
    fn default() -> Self {
        Self {
            anchor: SprueAnchor::default(),
            connection_diameter_mm: 1.2,
            ending_diameter_mm: 2.5,
            branch_length_mm: 6.0,
            embed_mm: 0.6,
            connect_spine: true,
            spine_diameter_mm: 4.0,
            layout: SprueLayout::default(),
            copies: 6,
            part_gap_mm: 2.5,
            auto_spacing: true,
            manual_spacing_mm: 12.0,
            label_enabled: true,
            label_text: String::new(),
            label_depth_mm: 0.6,
            group_name: String::new(),
        }
    }
}

/// Diagnostic & dimensional summary for a computed sprue cluster.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SprueMetrics {
    /// Total number of part copies placed in the cluster.
    pub part_count: usize,
    /// Outer world-space bounding dimensions `[W, D, H]` of the full cluster (mm).
    pub cluster_size_mm: [f32; 3],
    /// Effective wheel hub radius (Wheel) or row pitch (Tree) in mm.
    pub effective_spacing_mm: f32,
    /// Effective branch length from part surface to hub/spine surface (mm).
    pub effective_branch_length_mm: f32,
    /// Resolved world-space anchor point on slot 0.
    pub anchor_point: [f32; 3],
    /// Resolved world-space outward branch direction on slot 0.
    pub anchor_dir: [f32; 3],
}

/// Live preview payload used by both Sprue Studio rendering and final [`create_sprue_cluster`].
#[derive(Debug, Clone)]
pub struct SpruePreview {
    /// World-space transforms for all `copies` part instances (slot 0 is the primary part).
    pub part_transforms: Vec<Transform3x4>,
    /// Combined watertight mesh containing all branches, optional spine/hub, and optional label tag.
    pub sprue_mesh: TriMesh,
    /// Combined world-space AABB of all parts + sprue mesh.
    pub bounds: Aabb,
    /// Dimensional & spacing metrics.
    pub metrics: SprueMetrics,
}

/// Result returned after committing a sprue cluster into a [`BuildJob`].
#[derive(Debug, Clone)]
pub struct SprueCreateResult {
    /// Auto-created `PartGroup` containing all part copies and the sprue mesh.
    pub group_id: GroupId,
    /// Prototype ID of the generated sprue/spine mesh.
    pub sprue_part_id: PartId,
    /// Instance ID of the generated sprue/spine mesh.
    pub sprue_instance_id: InstanceId,
    /// All part instance IDs in the cluster (including the original primary instance).
    pub part_instance_ids: Vec<InstanceId>,
    /// Upward Z lift applied so the entire cluster sits at or above `job.min_z_mm`.
    pub lifted_z_mm: f32,
    /// Cluster dimensional metrics.
    pub metrics: SprueMetrics,
}

#[derive(Debug, Clone, Copy)]
struct SanitizedParams {
    r_conn: f32,
    r_end: f32,
    branch_len: f32,
    embed: f32,
    connect_spine: bool,
    r_spine: f32,
    layout: SprueLayout,
    copies: usize,
    part_gap: f32,
    auto_spacing: bool,
    manual_spacing: f32,
    label_enabled: bool,
    label_depth: f32,
}

fn sanitize_params(cfg: &SprueConfig) -> Result<SanitizedParams> {
    let vals = [
        cfg.connection_diameter_mm,
        cfg.ending_diameter_mm,
        cfg.branch_length_mm,
        cfg.embed_mm,
        cfg.spine_diameter_mm,
        cfg.part_gap_mm,
        cfg.manual_spacing_mm,
        cfg.label_depth_mm,
    ];
    if vals.iter().any(|v| !v.is_finite()) {
        return Err(NestCraftError::InvalidInput(
            "Sprue parameters must be finite numbers".to_owned(),
        ));
    }
    let conn_d = clamp_finite(cfg.connection_diameter_mm, 1.2, 0.4, 15.0);
    let end_d = clamp_finite(cfg.ending_diameter_mm, 2.5, 0.4, 20.0);
    let branch_len = clamp_finite(cfg.branch_length_mm, 6.0, 1.0, 100.0);
    let embed = clamp_finite(cfg.embed_mm, 0.6, 0.0, 5.0);
    let spine_d = clamp_finite(cfg.spine_diameter_mm, 4.0, 1.0, 25.0);
    let part_gap = clamp_finite(cfg.part_gap_mm, 2.5, 0.2, 100.0);
    let manual_spacing = clamp_finite(cfg.manual_spacing_mm, 12.0, 1.0, 500.0);
    let label_depth = clamp_finite(cfg.label_depth_mm, 0.6, 0.2, 3.0);
    let copies = cfg.copies.clamp(1, 200);
    let layout = match cfg.layout {
        SprueLayout::Wheel { hub_style, tiers } => SprueLayout::Wheel {
            hub_style,
            tiers: tiers.clamp(1, 10),
        },
        SprueLayout::Tree { pattern } => SprueLayout::Tree { pattern },
    };

    Ok(SanitizedParams {
        r_conn: 0.5 * conn_d,
        r_end: 0.5 * end_d,
        branch_len,
        embed,
        connect_spine: cfg.connect_spine,
        r_spine: 0.5 * spine_d,
        layout,
        copies,
        part_gap,
        auto_spacing: cfg.auto_spacing,
        manual_spacing,
        label_enabled: cfg.label_enabled,
        label_depth,
    })
}

/// Resolve the world-space attachment point and outward unit branch direction on `instance_id`.
pub fn resolve_anchor(
    job: &BuildJob,
    instance_id: InstanceId,
    anchor: SprueAnchor,
) -> Result<([f32; 3], [f32; 3])> {
    let inst = job
        .instances
        .iter()
        .find(|i| i.id == instance_id)
        .ok_or_else(|| NestCraftError::InvalidInput("Target instance not found".to_owned()))?;
    let proto = job
        .part(inst.part_id)
        .ok_or_else(|| NestCraftError::InvalidInput("Target part prototype not found".to_owned()))?;

    match anchor {
        SprueAnchor::PickedSurface {
            world_point,
            world_normal,
            snap_to_global_xyz,
        } => {
            if !world_point.iter().all(|v| v.is_finite())
                || !world_normal.iter().all(|v| v.is_finite())
            {
                return Err(NestCraftError::InvalidInput(
                    "Picked surface point/normal must be finite".to_owned(),
                ));
            }
            let dir = if snap_to_global_xyz {
                GlobalAxisSide::nearest_from_normal(world_normal).basis().2
            } else {
                normalize3(world_normal)
            };
            Ok((world_point, dir))
        }
        SprueAnchor::GlobalSide(side) => {
            let (_, _, n) = side.basis();
            let wb = inst.mesh_world_bounds(&proto.mesh);
            let center = [
                0.5 * (wb[0][0] + wb[1][0]),
                0.5 * (wb[0][1] + wb[1][1]),
                0.5 * (wb[0][2] + wb[1][2]),
            ];
            let face_pt = match side {
                GlobalAxisSide::PosZ => [center[0], center[1], wb[1][2]],
                GlobalAxisSide::NegZ => [center[0], center[1], wb[0][2]],
                GlobalAxisSide::PosY => [center[0], wb[1][1], center[2]],
                GlobalAxisSide::NegY => [center[0], wb[0][1], center[2]],
                GlobalAxisSide::PosX => [wb[1][0], center[1], center[2]],
                GlobalAxisSide::NegX => [wb[0][0], center[1], center[2]],
            };

            // Raycast from just outside the AABB face inward along -n to land on the actual mesh.
            let local_origin = inv_rigid_point(&inst.transform, add3(face_pt, scale3(n, 2.0)));
            let local_dir = normalize3(inv_rigid_vec(&inst.transform, scale3(n, -1.0)));
            let bvh = RayBvh::build(&proto.mesh);
            if let Some((hit_t, _)) = bvh.ray_closest_hit(&proto.mesh, local_origin, local_dir) {
                let local_hit = add3(local_origin, scale3(local_dir, hit_t));
                let world_hit = transform_point(&inst.transform, local_hit);
                return Ok((world_hit, n));
            }
            Ok((face_pt, n))
        }
    }
}

/// Compute the complete live preview (part transforms, sprue mesh, bounds, metrics)
/// for `instance_id` without mutating `job`.
pub fn compute_sprue_preview(
    job: &BuildJob,
    instance_id: InstanceId,
    cfg: &SprueConfig,
    font_bytes: Option<&[u8]>,
) -> Result<SpruePreview> {
    let p = sanitize_params(cfg)?;
    let inst = job
        .instances
        .iter()
        .find(|i| i.id == instance_id)
        .ok_or_else(|| NestCraftError::InvalidInput("Target instance not found".to_owned()))?;
    let proto = job
        .part(inst.part_id)
        .ok_or_else(|| NestCraftError::InvalidInput("Target part prototype not found".to_owned()))?;

    let (anchor_pt, branch_dir) = resolve_anchor(job, instance_id, cfg.anchor)?;
    let (tangent_dir, axis_dir) = build_cluster_axes(branch_dir);

    // Measure part extents in the local anchor frame (branch_dir, tangent_dir, axis_dir).
    let mut d_min = f32::INFINITY;
    let mut d_max = f32::NEG_INFINITY;
    let mut t_min = f32::INFINITY;
    let mut t_max = f32::NEG_INFINITY;
    let mut a_min = f32::INFINITY;
    let mut a_max = f32::NEG_INFINITY;
    for &v in &proto.mesh.positions {
        let vw = transform_point(&inst.transform, v);
        let rel = sub3(vw, anchor_pt);
        let d = dot3(rel, branch_dir);
        let t = dot3(rel, tangent_dir);
        let a = dot3(rel, axis_dir);
        d_min = d_min.min(d);
        d_max = d_max.max(d);
        t_min = t_min.min(t);
        t_max = t_max.max(t);
        a_min = a_min.min(a);
        a_max = a_max.max(a);
    }
    if !d_min.is_finite() {
        return Err(NestCraftError::InvalidInput(
            "Target part mesh is empty".to_owned(),
        ));
    }

    let d_overhang = d_max.max(0.0);
    let t_half = t_min.abs().max(t_max.abs()).max(0.5);
    let a_span = (a_max - a_min).max(1.0);

    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut indices: Vec<[u32; 3]> = Vec::new();
    let mut part_transforms: Vec<Transform3x4> = Vec::with_capacity(p.copies);

    let effective_spacing_mm: f32;
    let effective_branch_length_mm: f32;

    if !p.connect_spine {
        // Standalone splinters (no connecting spine/hub).
        effective_spacing_mm = p.part_gap;
        effective_branch_length_mm = p.branch_len;
        let wb = inst.mesh_world_bounds(&proto.mesh);
        let part_w = (wb[1][0] - wb[0][0]).max(1.0) + p.part_gap;
        let part_d = (wb[1][1] - wb[0][1]).max(1.0) + p.part_gap;
        let cols = (p.copies as f32).sqrt().ceil().max(1.0) as usize;

        for idx in 0..p.copies {
            let col = idx % cols;
            let row = idx / cols;
            let shift = [col as f32 * part_w, row as f32 * part_d, 0.0];
            let mut tf = inst.transform;
            tf[0][3] += shift[0];
            tf[1][3] += shift[1];
            tf[2][3] += shift[2];
            part_transforms.push(tf);

            let p_slot = add3(anchor_pt, shift);
            let start = sub3(p_slot, scale3(branch_dir, p.embed));
            let end = add3(p_slot, scale3(branch_dir, p.branch_len));
            append_tapered_frustum(
                &mut positions,
                &mut indices,
                start,
                end,
                p.r_conn,
                p.r_end,
                BRANCH_SEGMENTS,
            );
        }
    } else {
        match p.layout {
            SprueLayout::Wheel { hub_style, tiers } => {
                let eff_tiers = tiers.clamp(1, 10).min(p.copies.max(1));
                let spokes_per_tier = p.copies.div_ceil(eff_tiers);
                let tier_pitch = a_span + p.part_gap;

                // Minimum anchor radius for collision-free neighboring spokes.
                let min_inner_radius = p.r_spine + 0.5 * p.part_gap;
                let auto_anchor_r = if spokes_per_tier >= 3 {
                    let half_angle = PI / (spokes_per_tier as f32);
                    let sin_a = half_angle.sin().max(0.05);
                    let r_tan = (t_half + 0.5 * p.part_gap) / sin_a + d_overhang;
                    r_tan.max(p.r_spine + p.branch_len).max(min_inner_radius + d_overhang)
                } else if spokes_per_tier == 2 {
                    (p.r_spine + p.branch_len).max(min_inner_radius + d_overhang)
                } else {
                    p.r_spine + p.branch_len
                };

                let hub_radius = if p.auto_spacing {
                    (auto_anchor_r - p.branch_len).max(p.r_spine)
                } else {
                    p.manual_spacing.max(p.r_spine)
                };

                let anchor_radius = match hub_style {
                    WheelHubStyle::SolidPost => (hub_radius + p.branch_len).max(p.r_spine + p.branch_len),
                    WheelHubStyle::OpenRing => hub_radius + p.branch_len,
                };

                effective_spacing_mm = hub_radius;
                effective_branch_length_mm = match hub_style {
                    WheelHubStyle::SolidPost => (anchor_radius - p.r_spine).max(p.branch_len),
                    WheelHubStyle::OpenRing => p.branch_len,
                };

                // Center of tier 0 so slot 0 stays right at inst.transform!
                let center0 = add3(anchor_pt, scale3(branch_dir, anchor_radius));

                for idx in 0..p.copies {
                    let tier = idx / spokes_per_tier;
                    let spoke = idx % spokes_per_tier;
                    let theta = if spokes_per_tier > 0 {
                        TAU * (spoke as f32) / (spokes_per_tier as f32)
                    } else {
                        0.0
                    };
                    let tier_shift = scale3(axis_dir, tier as f32 * tier_pitch);
                    let slot_tf = compose_axis_rotate_translate(
                        &inst.transform,
                        center0,
                        axis_dir,
                        theta,
                        tier_shift,
                    );
                    part_transforms.push(slot_tf);

                    let slot_anchor = add3(
                        add3(center0, rotate_vec_around_axis(sub3(anchor_pt, center0), axis_dir, theta)),
                        tier_shift,
                    );
                    let slot_dir = normalize3(rotate_vec_around_axis(branch_dir, axis_dir, theta));
                    let tier_center = add3(center0, tier_shift);

                    let branch_start = sub3(slot_anchor, scale3(slot_dir, p.embed));
                    let branch_end = match hub_style {
                        WheelHubStyle::SolidPost => tier_center,
                        WheelHubStyle::OpenRing => {
                            // Extend to the centerline of the open ring so the branch fuses cleanly.
                            sub3(tier_center, scale3(slot_dir, hub_radius))
                        }
                    };
                    append_tapered_frustum(
                        &mut positions,
                        &mut indices,
                        branch_start,
                        branch_end,
                        p.r_conn,
                        p.r_end,
                        BRANCH_SEGMENTS,
                    );
                }

                let tier_top_offset = (eff_tiers.saturating_sub(1)) as f32 * tier_pitch;
                let hub_cap_pad = p.r_end.max(p.r_spine) + 0.8;
                let label_top_center: [f32; 3];

                match hub_style {
                    WheelHubStyle::SolidPost => {
                        let post_start = sub3(center0, scale3(axis_dir, hub_cap_pad));
                        let post_end = add3(center0, scale3(axis_dir, tier_top_offset + hub_cap_pad));
                        append_tapered_frustum(
                            &mut positions,
                            &mut indices,
                            post_start,
                            post_end,
                            p.r_spine,
                            p.r_spine,
                            SPINE_SEGMENTS,
                        );
                        label_top_center = post_end;
                    }
                    WheelHubStyle::OpenRing => {
                        for tier in 0..eff_tiers {
                            let tc = add3(center0, scale3(axis_dir, tier as f32 * tier_pitch));
                            append_ring(
                                &mut positions,
                                &mut indices,
                                tc,
                                axis_dir,
                                hub_radius.max(p.r_spine * 1.4),
                                p.r_spine,
                                RING_MAJOR_SEGMENTS,
                                RING_TUBE_SEGMENTS,
                            );
                        }
                        if eff_tiers > 1 {
                            // Connect stacked rings with 3 evenly spaced vertical tie posts.
                            let r_ring = hub_radius.max(p.r_spine * 1.4);
                            for k in 0..3 {
                                let ang = TAU * (k as f32) / 3.0 + (PI / 3.0);
                                let radial = rotate_vec_around_axis(branch_dir, axis_dir, ang);
                                let p0 = add3(center0, scale3(radial, r_ring));
                                let p1 = add3(p0, scale3(axis_dir, tier_top_offset));
                                append_tapered_frustum(
                                    &mut positions,
                                    &mut indices,
                                    p0,
                                    p1,
                                    p.r_spine * 0.85,
                                    p.r_spine * 0.85,
                                    12,
                                );
                            }
                        }
                        // Place label tag on the +branch_dir side of the top ring.
                        let r_ring = hub_radius.max(p.r_spine * 1.4);
                        let top_ring_pt = add3(
                            add3(center0, scale3(axis_dir, tier_top_offset)),
                            scale3(branch_dir, r_ring),
                        );
                        label_top_center = add3(top_ring_pt, scale3(axis_dir, p.r_spine));
                    }
                }

                if p.label_enabled {
                    let tag_text = resolve_label_text(&cfg.label_text, &proto.name, p.copies);
                    if !tag_text.is_empty() {
                        append_label_tag(
                            &mut positions,
                            &mut indices,
                            label_top_center,
                            tangent_dir,
                            axis_dir,
                            branch_dir,
                            p.r_spine,
                            &tag_text,
                            p.label_depth,
                            font_bytes,
                        );
                    }
                }
            }
            SprueLayout::Tree { pattern } => {
                let angles = pattern.row_angles_rad();
                let per_row = angles.len().max(1);
                let num_rows = p.copies.div_ceil(per_row);

                let auto_pitch = a_span + p.part_gap;
                let row_pitch = if p.auto_spacing {
                    auto_pitch
                } else {
                    p.manual_spacing.max(1.0)
                };

                // For 4-way trees, ensure branches are long enough that 90°-adjacent parts don't collide.
                let eff_branch_len = if p.auto_spacing && matches!(pattern, TreePattern::FourWay) {
                    let min_radial = (t_half + 0.5 * p.part_gap) + d_overhang;
                    p.branch_len.max(min_radial - p.r_spine)
                } else {
                    p.branch_len
                };

                effective_spacing_mm = row_pitch;
                effective_branch_length_mm = eff_branch_len;

                // Spine centerline passes through C0 so slot 0 stays right at inst.transform.
                let center0 = add3(anchor_pt, scale3(branch_dir, eff_branch_len + p.r_spine));

                for idx in 0..p.copies {
                    let row = idx / per_row;
                    let lane = idx % per_row;
                    let theta = angles[lane];
                    let row_shift = scale3(axis_dir, row as f32 * row_pitch);

                    let slot_tf = compose_axis_rotate_translate(
                        &inst.transform,
                        center0,
                        axis_dir,
                        theta,
                        row_shift,
                    );
                    part_transforms.push(slot_tf);

                    let slot_anchor = add3(
                        add3(center0, rotate_vec_around_axis(sub3(anchor_pt, center0), axis_dir, theta)),
                        row_shift,
                    );
                    let slot_dir = normalize3(rotate_vec_around_axis(branch_dir, axis_dir, theta));
                    let spine_pt = add3(center0, row_shift);

                    let branch_start = sub3(slot_anchor, scale3(slot_dir, p.embed));
                    append_tapered_frustum(
                        &mut positions,
                        &mut indices,
                        branch_start,
                        spine_pt,
                        p.r_conn,
                        p.r_end,
                        BRANCH_SEGMENTS,
                    );
                }

                let spine_pad = p.r_end.max(p.r_spine) + 1.0;
                let spine_start = sub3(center0, scale3(axis_dir, spine_pad));
                let spine_end = add3(
                    center0,
                    scale3(axis_dir, (num_rows.saturating_sub(1)) as f32 * row_pitch + spine_pad),
                );
                append_tapered_frustum(
                    &mut positions,
                    &mut indices,
                    spine_start,
                    spine_end,
                    p.r_spine,
                    p.r_spine,
                    SPINE_SEGMENTS,
                );

                if p.label_enabled {
                    let tag_text = resolve_label_text(&cfg.label_text, &proto.name, p.copies);
                    if !tag_text.is_empty() {
                        append_label_tag(
                            &mut positions,
                            &mut indices,
                            spine_end,
                            tangent_dir,
                            axis_dir,
                            branch_dir,
                            p.r_spine,
                            &tag_text,
                            p.label_depth,
                            font_bytes,
                        );
                    }
                }
            }
        }
    }

    let sprue_mesh = TriMesh::from_indexed(positions, indices)?;

    // Compute combined world AABB of all parts + sprue mesh.
    let mut bounds = sprue_mesh.bounds;
    for tf in &part_transforms {
        let pb = proto.mesh.world_bounds(tf);
        for axis in 0..3 {
            bounds[0][axis] = bounds[0][axis].min(pb[0][axis]);
            bounds[1][axis] = bounds[1][axis].max(pb[1][axis]);
        }
    }

    let cluster_size_mm = [
        (bounds[1][0] - bounds[0][0]).max(0.0),
        (bounds[1][1] - bounds[0][1]).max(0.0),
        (bounds[1][2] - bounds[0][2]).max(0.0),
    ];

    let metrics = SprueMetrics {
        part_count: p.copies,
        cluster_size_mm,
        effective_spacing_mm,
        effective_branch_length_mm,
        anchor_point: anchor_pt,
        anchor_dir: branch_dir,
    };

    Ok(SpruePreview {
        part_transforms,
        sprue_mesh,
        bounds,
        metrics,
    })
}

/// Apply the sprue cluster to `job`: updates the primary instance, adds `copies - 1`
/// instances sharing the same `PartId`, adds the sprue mesh prototype + instance,
/// clamps the cluster above `job.min_z_mm`, and groups everything into a `PartGroup`.
pub fn create_sprue_cluster(
    job: &mut BuildJob,
    instance_id: InstanceId,
    cfg: &SprueConfig,
    font_bytes: Option<&[u8]>,
) -> Result<SprueCreateResult> {
    let preview = compute_sprue_preview(job, instance_id, cfg, font_bytes)?;
    let (part_id, part_name, orig_color) = {
        let inst = job
            .instances
            .iter()
            .find(|i| i.id == instance_id)
            .ok_or_else(|| NestCraftError::InvalidInput("Target instance not found".to_owned()))?;
        let proto = job
            .part(inst.part_id)
            .ok_or_else(|| NestCraftError::InvalidInput("Target part prototype not found".to_owned()))?;
        (inst.part_id, proto.name.clone(), inst.color)
    };

    let floor_z = job.min_z_mm.max(0.0);
    let lift = if preview.bounds[0][2] < floor_z {
        floor_z - preview.bounds[0][2]
    } else {
        0.0
    };

    let kind_label = if !cfg.connect_spine {
        "Sprue"
    } else {
        match cfg.layout {
            SprueLayout::Wheel { .. } => "Sprue Wheel",
            SprueLayout::Tree { .. } => "Sprue Tree",
        }
    };

    let group_seed = cfg.group_name.trim();
    let group_name = if !group_seed.is_empty() {
        group_seed.to_owned()
    } else {
        format!("{kind_label}: {part_name} (×{})", preview.part_transforms.len())
    };
    let sprue_part_name = format!("{kind_label} ({part_name})");

    let gid = job.create_group(group_name);

    let mut part_instance_ids = Vec::with_capacity(preview.part_transforms.len());
    for (idx, tf_raw) in preview.part_transforms.iter().enumerate() {
        let mut tf = *tf_raw;
        tf[2][3] += lift;
        if idx == 0 {
            if let Some(inst) = job.instances.iter_mut().find(|i| i.id == instance_id) {
                inst.transform = tf;
            }
            let _ = job.set_instance_group(instance_id, Some(gid));
            part_instance_ids.push(instance_id);
        } else {
            let new_iid = job.add_instance(part_id, tf)?;
            if let Some(col) = orig_color
                && let Some(inst) = job.instances.iter_mut().find(|i| i.id == new_iid)
            {
                inst.color = Some(col);
            }
            let _ = job.set_instance_group(new_iid, Some(gid));
            part_instance_ids.push(new_iid);
        }
    }

    let sprue_pid = job.add_part(sprue_part_name, Arc::new(preview.sprue_mesh));
    let mut sprue_tf = IDENTITY_TRANSFORM;
    sprue_tf[2][3] = lift;
    let sprue_iid = job.add_instance(sprue_pid, sprue_tf)?;
    let _ = job.set_instance_group(sprue_iid, Some(gid));

    Ok(SprueCreateResult {
        group_id: gid,
        sprue_part_id: sprue_pid,
        sprue_instance_id: sprue_iid,
        part_instance_ids,
        lifted_z_mm: lift,
        metrics: preview.metrics,
    })
}

fn resolve_label_text(raw: &str, part_name: &str, copies: usize) -> String {
    let trimmed = raw.trim();
    if !trimmed.is_empty() {
        return trimmed.to_owned();
    }
    let short_name: String = part_name.trim().chars().take(12).collect();
    if short_name.is_empty() {
        format!("x{copies}")
    } else if copies > 1 {
        format!("{short_name} x{copies}")
    } else {
        short_name
    }
}

/// Append a closed, watertight tapered frustum (or cylinder when `r_start == r_end`)
/// from `start` to `end` with outward-facing triangles.
fn append_tapered_frustum(
    positions: &mut Vec<[f32; 3]>,
    indices: &mut Vec<[u32; 3]>,
    start: [f32; 3],
    end: [f32; 3],
    r_start: f32,
    r_end: f32,
    segments: usize,
) {
    let axis_vec = sub3(end, start);
    let len = length3(axis_vec);
    if len < 1e-4 {
        return;
    }
    let segs = segments.max(6);
    let r0 = r_start.max(0.05);
    let r1 = r_end.max(0.05);
    let dir = scale3(axis_vec, 1.0 / len);
    let (u, v) = build_perp_basis(dir);

    let base = positions.len() as u32;
    let c0 = base;
    let c1 = base + 1;
    positions.push(start);
    positions.push(end);

    let ring0 = base + 2;
    let ring1 = ring0 + segs as u32;
    for i in 0..segs {
        let ang = TAU * (i as f32) / (segs as f32);
        let (s, c) = ang.sin_cos();
        let radial = add3(scale3(u, c), scale3(v, s));
        positions.push(add3(start, scale3(radial, r0)));
    }
    for i in 0..segs {
        let ang = TAU * (i as f32) / (segs as f32);
        let (s, c) = ang.sin_cos();
        let radial = add3(scale3(u, c), scale3(v, s));
        positions.push(add3(end, scale3(radial, r1)));
    }

    for i in 0..segs {
        let next = (i + 1) % segs;
        let a0 = ring0 + i as u32;
        let b0 = ring0 + next as u32;
        let a1 = ring1 + i as u32;
        let b1 = ring1 + next as u32;

        // Side quad (outward normal).
        indices.push([a0, b0, b1]);
        indices.push([a0, b1, a1]);
        // Start cap (normal -dir).
        indices.push([c0, b0, a0]);
        // End cap (normal +dir).
        indices.push([c1, a1, b1]);
    }
}

/// Append a closed, watertight toroidal ring centered at `center` around `axis`.
#[allow(clippy::too_many_arguments)]
fn append_ring(
    positions: &mut Vec<[f32; 3]>,
    indices: &mut Vec<[u32; 3]>,
    center: [f32; 3],
    axis: [f32; 3],
    major_r: f32,
    tube_r: f32,
    major_segs: usize,
    tube_segs: usize,
) {
    let m_segs = major_segs.max(12);
    let t_segs = tube_segs.max(8);
    let r_maj = major_r.max(tube_r * 1.15);
    let r_tube = tube_r.max(0.1);
    let a = normalize3(axis);
    let (u, v) = build_perp_basis(a);

    let base = positions.len() as u32;
    for i in 0..m_segs {
        let phi = TAU * (i as f32) / (m_segs as f32);
        let (sp, cp) = phi.sin_cos();
        let radial = add3(scale3(u, cp), scale3(v, sp));
        let ring_center = add3(center, scale3(radial, r_maj));

        for j in 0..t_segs {
            let theta = TAU * (j as f32) / (t_segs as f32);
            let (st, ct) = theta.sin_cos();
            let offset = add3(scale3(radial, ct * r_tube), scale3(a, st * r_tube));
            positions.push(add3(ring_center, offset));
        }
    }

    for i in 0..m_segs {
        let next_i = (i + 1) % m_segs;
        for j in 0..t_segs {
            let next_j = (j + 1) % t_segs;
            let v00 = base + (i * t_segs + j) as u32;
            let v10 = base + (next_i * t_segs + j) as u32;
            let v11 = base + (next_i * t_segs + next_j) as u32;
            let v01 = base + (i * t_segs + next_j) as u32;
            indices.push([v00, v10, v11]);
            indices.push([v00, v11, v01]);
        }
    }
}

/// Append an oriented watertight rectangular box in local frame `(u, v, n)`.
#[allow(clippy::too_many_arguments)]
fn append_oriented_box(
    positions: &mut Vec<[f32; 3]>,
    indices: &mut Vec<[u32; 3]>,
    origin: [f32; 3],
    u: [f32; 3],
    v: [f32; 3],
    n: [f32; 3],
    u_range: [f32; 2],
    v_range: [f32; 2],
    n_range: [f32; 2],
) {
    let map = |lu: f32, lv: f32, ln: f32| -> [f32; 3] {
        [
            origin[0] + u[0] * lu + v[0] * lv + n[0] * ln,
            origin[1] + u[1] * lu + v[1] * lv + n[1] * ln,
            origin[2] + u[2] * lu + v[2] * lv + n[2] * ln,
        ]
    };
    let base = positions.len() as u32;
    positions.extend_from_slice(&[
        map(u_range[0], v_range[0], n_range[0]), // 0
        map(u_range[1], v_range[0], n_range[0]), // 1
        map(u_range[1], v_range[1], n_range[0]), // 2
        map(u_range[0], v_range[1], n_range[0]), // 3
        map(u_range[0], v_range[0], n_range[1]), // 4
        map(u_range[1], v_range[0], n_range[1]), // 5
        map(u_range[1], v_range[1], n_range[1]), // 6
        map(u_range[0], v_range[1], n_range[1]), // 7
    ]);
    let tris: [[u32; 3]; 12] = [
        [0, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [1, 2, 6],
        [1, 6, 5],
        [2, 3, 7],
        [2, 7, 6],
        [3, 0, 4],
        [3, 4, 7],
    ];
    for [a, b, c] in tris {
        indices.push([base + a, base + b, base + c]);
    }
}

/// Append a small flat ID tag at the top of the spine/hub with embossed 3D text.
#[allow(clippy::too_many_arguments)]
fn append_label_tag(
    positions: &mut Vec<[f32; 3]>,
    indices: &mut Vec<[u32; 3]>,
    anchor_top: [f32; 3],
    u_dir: [f32; 3],
    v_dir: [f32; 3],
    n_dir: [f32; 3],
    r_spine: f32,
    text: &str,
    emboss_depth: f32,
    font_bytes: Option<&[u8]>,
) {
    let text_height = 4.2_f32;
    let opts = TextMeshOptions {
        height_mm: text_height,
        z_min_mm: -0.15,
        z_max_mm: emboss_depth,
        letter_spacing: 1.0,
        line_spacing: 1.2,
        align: TextAlign::Center,
        font_weight: 600.0,
        font_index: 0,
    };

    let [text_w, text_h] = measure_text_mm(text, font_bytes, &opts);

    let pad_x = 2.0_f32;
    let pad_y = 1.4_f32;
    let plate_w = (text_w + 2.0 * pad_x).clamp(8.0, 90.0);
    let plate_h = (text_h + 2.0 * pad_y).clamp(6.5, 24.0);
    let plate_t = 1.6_f32;

    // Ensure right-handed basis (u, v, n) so triangles stay outward-facing.
    let u = normalize3(u_dir);
    let v = normalize3(v_dir);
    let n = normalize3(cross3(u, v));
    let _ = n_dir;

    // Overlap slightly into the spine/ring top so the tag fuses cleanly.
    let v_start = -r_spine.min(1.0);
    let v_end = v_start + plate_h;
    let half_w = 0.5 * plate_w;
    let half_t = 0.5 * plate_t;

    append_oriented_box(
        positions,
        indices,
        anchor_top,
        u,
        v,
        n,
        [-half_w, half_w],
        [v_start, v_end],
        [-half_t, half_t],
    );

    if let Ok(text_mesh) = build_text_mesh(text, font_bytes, &opts) {
        let v_center = 0.5 * (v_start + v_end);
        let text_origin = add3(
            add3(anchor_top, scale3(v, v_center)),
            scale3(n, half_t),
        );
        let base = positions.len() as u32;
        for &pt in &text_mesh.positions {
            positions.push([
                text_origin[0] + u[0] * pt[0] + v[0] * pt[1] + n[0] * pt[2],
                text_origin[1] + u[1] * pt[0] + v[1] * pt[1] + n[1] * pt[2],
                text_origin[2] + u[2] * pt[0] + v[2] * pt[1] + n[2] * pt[2],
            ]);
        }
        for &[a, b, c] in &text_mesh.indices {
            indices.push([base + a, base + b, base + c]);
        }
    }
}

/// Build `(tangent_dir, axis_dir)` perpendicular to `branch_dir` so `(branch_dir, tangent_dir, axis_dir)`
/// is right-handed and `axis_dir` prefers global `+Z` when `branch_dir` is mostly horizontal.
fn build_cluster_axes(branch_dir: [f32; 3]) -> ([f32; 3], [f32; 3]) {
    let d = normalize3(branch_dir);
    let pref_axis = if d[2].abs() < 0.88 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let proj = dot3(pref_axis, d);
    let axis = normalize3(sub3(pref_axis, scale3(d, proj)));
    let tangent = normalize3(cross3(axis, d));
    let axis_ortho = normalize3(cross3(d, tangent));
    (tangent, axis_ortho)
}

fn build_perp_basis(dir: [f32; 3]) -> ([f32; 3], [f32; 3]) {
    let d = normalize3(dir);
    let ref_v = if d[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let u = normalize3(cross3(ref_v, d));
    let v = normalize3(cross3(d, u));
    (u, v)
}

/// Compose a rigid rotation by `theta` around `axis` passing through `pivot`, plus `extra_shift`,
/// on the left of `base_tf`: `p' = pivot + R(axis, theta) * (base_tf * p - pivot) + extra_shift`.
fn compose_axis_rotate_translate(
    base_tf: &Transform3x4,
    pivot: [f32; 3],
    axis: [f32; 3],
    theta: f32,
    extra_shift: [f32; 3],
) -> Transform3x4 {
    let r = rotation_matrix_3x3(axis, theta);
    let mut out = IDENTITY_TRANSFORM;
    for row in 0..3 {
        for col in 0..3 {
            out[row][col] = r[row][0] * base_tf[0][col]
                + r[row][1] * base_tf[1][col]
                + r[row][2] * base_tf[2][col];
        }
        let t_rel = [
            base_tf[0][3] - pivot[0],
            base_tf[1][3] - pivot[1],
            base_tf[2][3] - pivot[2],
        ];
        out[row][3] = pivot[row]
            + (r[row][0] * t_rel[0] + r[row][1] * t_rel[1] + r[row][2] * t_rel[2])
            + extra_shift[row];
    }
    out
}

fn rotation_matrix_3x3(axis: [f32; 3], theta: f32) -> [[f32; 3]; 3] {
    let a = normalize3(axis);
    let (s, c) = theta.sin_cos();
    let t = 1.0 - c;
    let (x, y, z) = (a[0], a[1], a[2]);
    [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ]
}

fn rotate_vec_around_axis(v: [f32; 3], axis: [f32; 3], theta: f32) -> [f32; 3] {
    let r = rotation_matrix_3x3(axis, theta);
    [
        r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
        r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
        r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
    ]
}

fn inv_rigid_point(m: &Transform3x4, p: [f32; 3]) -> [f32; 3] {
    let dx = p[0] - m[0][3];
    let dy = p[1] - m[1][3];
    let dz = p[2] - m[2][3];
    [
        m[0][0] * dx + m[1][0] * dy + m[2][0] * dz,
        m[0][1] * dx + m[1][1] * dy + m[2][1] * dz,
        m[0][2] * dx + m[1][2] * dy + m[2][2] * dz,
    ]
}

fn inv_rigid_vec(m: &Transform3x4, v: [f32; 3]) -> [f32; 3] {
    [
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2],
    ]
}

fn add3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale3(a: [f32; 3], s: f32) -> [f32; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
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

fn length3(a: [f32; 3]) -> f32 {
    dot3(a, a).sqrt()
}

fn normalize3(a: [f32; 3]) -> [f32; 3] {
    let l = length3(a);
    if l > 1e-6 && l.is_finite() {
        [a[0] / l, a[1] / l, a[2] / l]
    } else {
        [0.0, 0.0, 1.0]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::manifold::analyze_mesh;
    use crate::model::{MachineProfile, transform_from_translation_euler_deg};
    use crate::primitives::box_mesh;

    fn make_job_with_small_part() -> (BuildJob, InstanceId) {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let mesh = Arc::new(box_mesh(10.0, 8.0, 6.0).expect("box"));
        let pid = job.add_part("Clip", mesh);
        let iid = job
            .add_instance(
                pid,
                transform_from_translation_euler_deg([50.0, 50.0, 2.0], [0.0, 0.0, 0.0]),
            )
            .expect("inst");
        (job, iid)
    }

    #[test]
    fn wheel_solid_post_and_open_ring_generate_watertight_meshes() {
        let (job, iid) = make_job_with_small_part();
        let ttf = include_bytes!("../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");

        for (hub_style, tiers) in [
            (WheelHubStyle::SolidPost, 1),
            (WheelHubStyle::OpenRing, 2),
        ] {
            let cfg = SprueConfig {
                layout: SprueLayout::Wheel { hub_style, tiers },
                copies: 8,
                label_enabled: true,
                label_text: "CLIP-8".to_owned(),
                ..Default::default()
            };
            let prev = compute_sprue_preview(&job, iid, &cfg, Some(ttf)).expect("wheel preview");
            assert_eq!(prev.part_transforms.len(), 8);
            assert!(prev.sprue_mesh.indices.len() > 100);
            let rep = analyze_mesh(&prev.sprue_mesh);
            assert!(
                rep.is_watertight_manifold(),
                "wheel ({hub_style:?}, tiers={tiers}) manifold: {rep:?}"
            );
        }
    }

    #[test]
    fn tree_patterns_generate_watertight_meshes_and_proper_counts() {
        let (job, iid) = make_job_with_small_part();
        for pattern in [
            TreePattern::OneSided,
            TreePattern::TwoSided,
            TreePattern::FourWay,
        ] {
            let cfg = SprueConfig {
                layout: SprueLayout::Tree { pattern },
                copies: 8,
                label_enabled: false,
                ..Default::default()
            };
            let prev = compute_sprue_preview(&job, iid, &cfg, None).expect("tree preview");
            assert_eq!(prev.part_transforms.len(), 8);
            let rep = analyze_mesh(&prev.sprue_mesh);
            assert!(
                rep.is_watertight_manifold(),
                "tree ({pattern:?}) manifold: {rep:?}"
            );
        }
    }

    #[test]
    fn standalone_splinter_without_spine_is_watertight() {
        let (job, iid) = make_job_with_small_part();
        let cfg = SprueConfig {
            connect_spine: false,
            copies: 3,
            connection_diameter_mm: 1.0,
            ending_diameter_mm: 2.2,
            branch_length_mm: 7.0,
            ..Default::default()
        };
        let prev = compute_sprue_preview(&job, iid, &cfg, None).expect("standalone");
        assert_eq!(prev.part_transforms.len(), 3);
        let rep = analyze_mesh(&prev.sprue_mesh);
        assert!(rep.is_watertight_manifold(), "standalone manifold: {rep:?}");
    }

    #[test]
    fn create_sprue_cluster_groups_parts_shares_prototype_and_clamps_floor() {
        let (mut job, iid) = make_job_with_small_part();
        let orig_pid = job.instances[0].part_id;
        let cfg = SprueConfig {
            layout: SprueLayout::Wheel {
                hub_style: WheelHubStyle::SolidPost,
                tiers: 1,
            },
            copies: 6,
            label_enabled: true,
            label_text: "BATCH-A".to_owned(),
            ..Default::default()
        };

        let res = create_sprue_cluster(&mut job, iid, &cfg, None).expect("create sprue");
        assert_eq!(res.part_instance_ids.len(), 6);
        assert_eq!(job.groups.len(), 1);
        assert_eq!(job.instances.len(), 7); // 6 parts + 1 sprue mesh
        assert!(job.is_instance_above_floor(res.sprue_instance_id));

        for &pid_iid in &res.part_instance_ids {
            let inst = job
                .instances
                .iter()
                .find(|i| i.id == pid_iid)
                .expect("part inst");
            assert_eq!(inst.part_id, orig_pid, "copies must share prototype");
            assert_eq!(inst.group_id, Some(res.group_id));
            assert!(job.is_instance_above_floor(pid_iid));
        }
        let sprue_inst = job
            .instances
            .iter()
            .find(|i| i.id == res.sprue_instance_id)
            .expect("sprue inst");
        assert_eq!(sprue_inst.group_id, Some(res.group_id));
    }

    #[test]
    fn rejects_non_finite_parameters_without_panicking() {
        let (job, iid) = make_job_with_small_part();
        let bad = SprueConfig {
            connection_diameter_mm: f32::NAN,
            ..Default::default()
        };
        assert!(compute_sprue_preview(&job, iid, &bad, None).is_err());

        let bad_pick = SprueConfig {
            anchor: SprueAnchor::PickedSurface {
                world_point: [f32::INFINITY, 0.0, 0.0],
                world_normal: [0.0, 0.0, 1.0],
                snap_to_global_xyz: false,
            },
            ..Default::default()
        };
        assert!(compute_sprue_preview(&job, iid, &bad_pick, None).is_err());
    }
}
