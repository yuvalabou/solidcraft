//! AMT Blast Hanger generator (`Class::Shared`, pure Rust).
//!
//! Generates watertight manifold hanging eyelets / open C-hooks with tapered breakaway stems
//! (and optional multi-part rack bars) for suspending parts during AMT PostPro / media-blasting.

use std::f32::consts::TAU;
use std::sync::Arc;

use rapier3d::glamx::Vec3;

use crate::label::GlobalAxisSide;
use crate::model::{
    Aabb, BuildJob, GroupId, IDENTITY_TRANSFORM, InstanceId, PartId, Transform3x4, TriMesh,
    orthonormal_basis, transform_from_translation_euler_deg,
};
use crate::{NestCraftError, Result};

/// Hanger eyelet geometry style.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum HangerStyle {
    /// Closed circular eyelet ring.
    #[default]
    ClosedEyelet,
    /// Open C-shaped hook for quick hanging on rack pins.
    OpenHook,
}

/// Where the hanger stem attaches to the target part.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum HangerAnchor {
    /// Attach at the center of the selected world-space bounding-box side.
    GlobalSide(GlobalAxisSide),
    /// Attach at a user-picked surface point and outward normal.
    PickedSurface {
        world_point: [f32; 3],
        world_normal: [f32; 3],
        snap_to_global_xyz: bool,
    },
}

impl Default for HangerAnchor {
    fn default() -> Self {
        Self::GlobalSide(GlobalAxisSide::PosZ)
    }
}

/// Configuration for generating an AMT blast hanger.
#[derive(Debug, Clone, PartialEq)]
pub struct AmtHangerConfig {
    pub style: HangerStyle,
    pub anchor: HangerAnchor,
    /// Inner diameter of the hanging eyelet/hook (mm).
    pub hook_inner_diameter_mm: f32,
    /// Radial wall thickness of the eyelet/hook ring (mm).
    pub ring_thickness_mm: f32,
    /// Thickness of the eyelet/hook along its transverse axis (mm).
    pub depth_mm: f32,
    /// Diameter of the breakaway stem at the hanger end (mm).
    pub stem_diameter_mm: f32,
    /// Diameter of the breakaway stem at the part contact tip (mm).
    pub tip_diameter_mm: f32,
    /// Clearance between part anchor and eyelet bottom (mm).
    pub stem_length_mm: f32,
    /// Number of copies to hang (when `1`, attaches directly to the selected part(s);
    /// when `> 1` for a single selected part, creates a horizontal rack bar with `copies` hangers).
    pub copies: usize,
    /// Horizontal gap between adjacent copies on a multi-part rack (mm).
    pub part_gap_mm: f32,
    /// Optional project tree group name.
    pub group_name: String,
}

impl Default for AmtHangerConfig {
    fn default() -> Self {
        Self {
            style: HangerStyle::ClosedEyelet,
            anchor: HangerAnchor::default(),
            hook_inner_diameter_mm: 8.0,
            ring_thickness_mm: 3.0,
            depth_mm: 3.5,
            stem_diameter_mm: 2.6,
            tip_diameter_mm: 1.6,
            stem_length_mm: 8.0,
            copies: 1,
            part_gap_mm: 6.0,
            group_name: String::new(),
        }
    }
}

/// Live preview geometry for AMT Blast Hanger Studio.
#[derive(Debug, Clone)]
pub struct HangerPreview {
    pub hanger_mesh: Arc<TriMesh>,
    pub extra_part_transforms: Vec<Transform3x4>,
    pub bounds: Aabb,
}

/// Result of creating an AMT blast hanger in a [`BuildJob`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AmtHangerResult {
    pub group_id: GroupId,
    pub hanger_part_id: PartId,
    pub hanger_instance_id: InstanceId,
    pub created_instance_ids: Vec<InstanceId>,
}

fn validate_config(cfg: &AmtHangerConfig) -> Result<()> {
    let vals = [
        cfg.hook_inner_diameter_mm,
        cfg.ring_thickness_mm,
        cfg.depth_mm,
        cfg.stem_diameter_mm,
        cfg.tip_diameter_mm,
        cfg.stem_length_mm,
        cfg.part_gap_mm,
    ];
    if vals.iter().any(|v| !v.is_finite()) {
        return Err(NestCraftError::InvalidInput(
            "AMT hanger parameters must be finite numbers".to_owned(),
        ));
    }
    if cfg.hook_inner_diameter_mm < 2.0
        || cfg.ring_thickness_mm < 0.8
        || cfg.depth_mm < 0.8
        || cfg.stem_diameter_mm < 0.6
        || cfg.tip_diameter_mm < 0.4
        || cfg.stem_length_mm < 1.0
        || cfg.part_gap_mm < 0.0
        || cfg.copies == 0
    {
        return Err(NestCraftError::InvalidInput(
            "AMT hanger dimensions must be positive".to_owned(),
        ));
    }
    Ok(())
}

fn snap_to_cardinal(n: Vec3) -> Vec3 {
    let ax = n.x.abs();
    let ay = n.y.abs();
    let az = n.z.abs();
    if ax >= ay && ax >= az {
        Vec3::new(if n.x >= 0.0 { 1.0 } else { -1.0 }, 0.0, 0.0)
    } else if ay >= ax && ay >= az {
        Vec3::new(0.0, if n.y >= 0.0 { 1.0 } else { -1.0 }, 0.0)
    } else {
        Vec3::new(0.0, 0.0, if n.z >= 0.0 { 1.0 } else { -1.0 })
    }
}

fn resolve_hanger_anchor(wb: Aabb, anchor: &HangerAnchor) -> (Vec3, Vec3) {
    let cx = 0.5 * (wb[0][0] + wb[1][0]);
    let cy = 0.5 * (wb[0][1] + wb[1][1]);
    let cz = 0.5 * (wb[0][2] + wb[1][2]);
    match *anchor {
        HangerAnchor::GlobalSide(side) => match side {
            GlobalAxisSide::PosZ => (Vec3::new(cx, cy, wb[1][2]), Vec3::Z),
            GlobalAxisSide::NegZ => (Vec3::new(cx, cy, wb[0][2]), Vec3::NEG_Z),
            GlobalAxisSide::PosX => (Vec3::new(wb[1][0], cy, cz), Vec3::X),
            GlobalAxisSide::NegX => (Vec3::new(wb[0][0], cy, cz), Vec3::NEG_X),
            GlobalAxisSide::PosY => (Vec3::new(cx, wb[1][1], cz), Vec3::Y),
            GlobalAxisSide::NegY => (Vec3::new(cx, wb[0][1], cz), Vec3::NEG_Y),
        },
        HangerAnchor::PickedSurface {
            world_point,
            world_normal,
            snap_to_global_xyz,
        } => {
            let pt = Vec3::from_array(world_point);
            let n = Vec3::from_array(world_normal).normalize_or_zero();
            let dir = if n.length_squared() < 1e-6 {
                Vec3::Z
            } else if snap_to_global_xyz {
                snap_to_cardinal(n)
            } else {
                n
            };
            (pt, dir)
        }
    }
}

fn append_transformed_mesh(
    positions: &mut Vec<[f32; 3]>,
    indices: &mut Vec<[u32; 3]>,
    src: &TriMesh,
    origin: Vec3,
    u: Vec3,
    v: Vec3,
    w: Vec3,
) {
    let base = positions.len() as u32;
    for &[lx, ly, lz] in &src.positions {
        let p = origin + u * lx + v * ly + w * lz;
        positions.push(p.to_array());
    }
    for &[a, b, c] in &src.indices {
        indices.push([base + a, base + b, base + c]);
    }
}

/// Build a closed ring or open C-hook in local `(u, v, w)` coordinates (`w` = outward stem direction),
/// with its bottom outer tangent at `w = 0`.
fn build_eyelet_or_hook(cfg: &AmtHangerConfig) -> Result<TriMesh> {
    let r_in = cfg.hook_inner_diameter_mm * 0.5;
    let r_out = r_in + cfg.ring_thickness_mm;
    let half_y = cfg.depth_mm * 0.5;
    let cz = r_out;
    let segs: usize = 36;

    let (a_start, a_end, closed) = match cfg.style {
        HangerStyle::ClosedEyelet => (0.0_f32, TAU, true),
        HangerStyle::OpenHook => {
            let gap_half = 35.0_f32.to_radians();
            (gap_half, TAU - gap_half, false)
        }
    };

    let n = if closed { segs } else { segs + 1 };
    let mut positions = Vec::with_capacity(n * 4);
    for i in 0..n {
        let t = (i as f32) / (segs as f32);
        let ang = a_start + t * (a_end - a_start);
        let (sa, ca) = ang.sin_cos();
        let x_in = r_in * ca;
        let z_in = cz + r_in * sa;
        let x_out = r_out * ca;
        let z_out = cz + r_out * sa;
        positions.push([x_in, -half_y, z_in]);
        positions.push([x_out, -half_y, z_out]);
        positions.push([x_in, half_y, z_in]);
        positions.push([x_out, half_y, z_out]);
    }

    let i_neg = |k: usize| -> u32 { (k * 4) as u32 };
    let o_neg = |k: usize| -> u32 { (k * 4 + 1) as u32 };
    let i_pos = |k: usize| -> u32 { (k * 4 + 2) as u32 };
    let o_pos = |k: usize| -> u32 { (k * 4 + 3) as u32 };

    let mut indices = Vec::with_capacity(segs * 8 + 4);
    for i in 0..segs {
        let j = if closed { (i + 1) % segs } else { i + 1 };
        indices.push([i_neg(i), o_neg(i), o_neg(j)]);
        indices.push([i_neg(i), o_neg(j), i_neg(j)]);
        indices.push([i_pos(j), o_pos(j), o_pos(i)]);
        indices.push([i_pos(j), o_pos(i), i_pos(i)]);
        indices.push([o_neg(i), o_pos(i), o_pos(j)]);
        indices.push([o_neg(i), o_pos(j), o_neg(j)]);
        indices.push([i_neg(j), i_pos(j), i_pos(i)]);
        indices.push([i_neg(j), i_pos(i), i_neg(i)]);
    }

    if !closed {
        indices.push([i_neg(0), i_pos(0), o_pos(0)]);
        indices.push([i_neg(0), o_pos(0), o_neg(0)]);
        let last = n - 1;
        indices.push([o_neg(last), o_pos(last), i_pos(last)]);
        indices.push([o_neg(last), i_pos(last), i_neg(last)]);
    }

    TriMesh::from_indexed(positions, indices)
}

/// Build a vertical tapered frustum stem along local `+Z` from `z0` (`r0`) to `z1` (`r1`).
fn build_tapered_stem(z0: f32, r0: f32, z1: f32, r1: f32) -> Result<TriMesh> {
    let segs = 20usize;
    let mut positions = Vec::with_capacity(segs * 2 + 2);
    positions.push([0.0, 0.0, z0]);
    positions.push([0.0, 0.0, z1]);
    for i in 0..segs {
        let ang = (i as f32) * TAU / (segs as f32);
        let (sa, ca) = ang.sin_cos();
        positions.push([r0 * ca, r0 * sa, z0]);
        positions.push([r1 * ca, r1 * sa, z1]);
    }
    let mut indices = Vec::with_capacity(segs * 4);
    for i in 0..segs {
        let j = (i + 1) % segs;
        let b0 = (2 + i * 2) as u32;
        let t0 = b0 + 1;
        let b1 = (2 + j * 2) as u32;
        let t1 = b1 + 1;
        indices.push([0, b1, b0]);
        indices.push([1, t0, t1]);
        indices.push([b0, b1, t1]);
        indices.push([b0, t1, t0]);
    }
    TriMesh::from_indexed(positions, indices)
}

/// Compute a live 3D preview of the AMT blast hanger and any rack copy transforms.
pub fn compute_hanger_preview(
    job: &BuildJob,
    instance_id: InstanceId,
    cfg: &AmtHangerConfig,
) -> Result<HangerPreview> {
    let hanger_mesh = Arc::new(generate_amt_hanger_mesh(job, &[instance_id], cfg)?);
    let mut extra_part_transforms = Vec::new();
    let mut bounds = hanger_mesh.bounds;

    if let Some(src) = job.instance(instance_id)
        && let Some(proto) = job.part(src.part_id)
    {
        let wb = src.mesh_world_bounds(&proto.mesh);
        for k in 0..3 {
            bounds[0][k] = bounds[0][k].min(wb[0][k]);
            bounds[1][k] = bounds[1][k].max(wb[1][k]);
        }
        if cfg.copies > 1 {
            let pitch = (wb[1][0] - wb[0][0]).max(1.0) + cfg.part_gap_mm;
            for c in 1..cfg.copies {
                let mut tf = src.transform;
                tf[0][3] += (c as f32) * pitch;
                let c_wb = proto.mesh.world_bounds(&tf);
                for k in 0..3 {
                    bounds[0][k] = bounds[0][k].min(c_wb[0][k]);
                    bounds[1][k] = bounds[1][k].max(c_wb[1][k]);
                }
                extra_part_transforms.push(tf);
            }
        }
    }

    Ok(HangerPreview {
        hanger_mesh,
        extra_part_transforms,
        bounds,
    })
}

/// Generate a watertight AMT blast hanger [`TriMesh`] positioned for `instance_ids`.
pub fn generate_amt_hanger_mesh(
    job: &BuildJob,
    instance_ids: &[InstanceId],
    cfg: &AmtHangerConfig,
) -> Result<TriMesh> {
    validate_config(cfg)?;
    if instance_ids.is_empty() {
        return Err(NestCraftError::InvalidInput(
            "Select at least 1 part to create an AMT blast hanger".to_owned(),
        ));
    }

    let mut anchors: Vec<(Vec3, Vec3, Aabb)> = Vec::new();
    let mut max_part_dx = 0.0_f32;
    for &iid in instance_ids {
        let Some(inst) = job.instance(iid) else {
            continue;
        };
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let wb = inst.mesh_world_bounds(&proto.mesh);
        max_part_dx = max_part_dx.max((wb[1][0] - wb[0][0]).max(1.0));
        let (pt, dir) = resolve_hanger_anchor(wb, &cfg.anchor);
        anchors.push((pt, dir, wb));
    }
    if anchors.is_empty() {
        return Err(NestCraftError::InvalidInput(
            "No valid part instances found for AMT blast hanger".to_owned(),
        ));
    }

    let mut positions = Vec::new();
    let mut indices = Vec::new();

    let eyelet = build_eyelet_or_hook(cfg)?;
    let r_tip = cfg.tip_diameter_mm * 0.5;
    let r_stem = cfg.stem_diameter_mm * 0.5;
    let overlap = 0.6_f32;

    if anchors.len() == 1 && cfg.copies > 1 {
        let (base_pt, dir, _) = anchors[0];
        let pitch = max_part_dx + cfg.part_gap_mm;
        let stem = build_tapered_stem(-overlap, r_tip, cfg.stem_length_mm + overlap, r_stem)?;
        let (u_arr, v_arr) = orthonormal_basis(dir.to_array());
        let (u, v) = (Vec3::from_array(u_arr), Vec3::from_array(v_arr));

        let bar_start = base_pt + dir * cfg.stem_length_mm;
        let bar_end = bar_start + Vec3::X * ((cfg.copies as f32 - 1.0) * pitch);
        let bar_mid = (bar_start + bar_end) * 0.5;
        let bar_len = (cfg.copies as f32 - 1.0) * pitch + cfg.stem_diameter_mm * 2.0;
        let bar_h = cfg.stem_diameter_mm.max(2.5);
        let bar_mesh = crate::primitives::box_mesh(bar_len, cfg.depth_mm, bar_h)?;
        append_transformed_mesh(
            &mut positions,
            &mut indices,
            &bar_mesh,
            bar_mid - Vec3::X * (bar_len * 0.5) - Vec3::Y * (cfg.depth_mm * 0.5),
            Vec3::X,
            Vec3::Y,
            Vec3::Z,
        );
        append_transformed_mesh(
            &mut positions,
            &mut indices,
            &eyelet,
            bar_mid + Vec3::Z * (bar_h - overlap),
            Vec3::X,
            Vec3::Y,
            Vec3::Z,
        );
        for c in 0..cfg.copies {
            let pt = base_pt + Vec3::X * ((c as f32) * pitch);
            append_transformed_mesh(&mut positions, &mut indices, &stem, pt, u, v, dir);
        }
    } else if anchors.len() == 1 {
        let (pt, dir, _) = anchors[0];
        let (u_arr, v_arr) = orthonormal_basis(dir.to_array());
        let (u, v) = (Vec3::from_array(u_arr), Vec3::from_array(v_arr));
        let stem = build_tapered_stem(-overlap, r_tip, cfg.stem_length_mm + overlap, r_stem)?;
        append_transformed_mesh(&mut positions, &mut indices, &stem, pt, u, v, dir);
        append_transformed_mesh(
            &mut positions,
            &mut indices,
            &eyelet,
            pt + dir * cfg.stem_length_mm,
            u,
            v,
            dir,
        );
    } else {
        let min_x = anchors.iter().map(|a| a.0.x).fold(f32::INFINITY, f32::min);
        let max_x = anchors.iter().map(|a| a.0.x).fold(f32::NEG_INFINITY, f32::max);
        let avg_y = anchors.iter().map(|a| a.0.y).sum::<f32>() / (anchors.len() as f32);
        let top_z = anchors.iter().map(|a| a.2[1][2]).fold(f32::NEG_INFINITY, f32::max);
        let bar_z = top_z + cfg.stem_length_mm;
        let bar_h = cfg.stem_diameter_mm.max(2.5);
        let bar_len = (max_x - min_x).max(0.0) + cfg.stem_diameter_mm * 2.0;
        let bar_cx = 0.5 * (min_x + max_x);
        let bar_mesh = crate::primitives::box_mesh(bar_len, cfg.depth_mm, bar_h)?;
        append_transformed_mesh(
            &mut positions,
            &mut indices,
            &bar_mesh,
            Vec3::new(bar_cx - bar_len * 0.5, avg_y - cfg.depth_mm * 0.5, bar_z),
            Vec3::X,
            Vec3::Y,
            Vec3::Z,
        );
        append_transformed_mesh(
            &mut positions,
            &mut indices,
            &eyelet,
            Vec3::new(bar_cx, avg_y, bar_z + bar_h - overlap),
            Vec3::X,
            Vec3::Y,
            Vec3::Z,
        );
        for &(pt, _, wb) in &anchors {
            let z0 = wb[1][2] - overlap;
            let stem = build_tapered_stem(z0, r_tip, bar_z + overlap, r_stem)?;
            append_transformed_mesh(
                &mut positions,
                &mut indices,
                &stem,
                Vec3::new(pt.x, pt.y, 0.0),
                Vec3::X,
                Vec3::Y,
                Vec3::Z,
            );
        }
    }

    TriMesh::from_indexed(positions, indices)
}

/// Generate an AMT blast hanger around `instance_ids`, group them, and place into `job`.
pub fn create_amt_hanger(
    job: &mut BuildJob,
    instance_ids: &[InstanceId],
    cfg: &AmtHangerConfig,
) -> Result<AmtHangerResult> {
    let hanger_mesh = generate_amt_hanger_mesh(job, instance_ids, cfg)?;
    let group_seed = cfg.group_name.trim();
    let group_name = if group_seed.is_empty() {
        format!("AMT Hanger #{}", job.groups.len() + 1)
    } else {
        group_seed.to_owned()
    };
    let gid = job.create_group(group_name.clone());

    let mut created_ids = Vec::new();
    for &id in instance_ids {
        let _ = job.set_instance_group(id, Some(gid));
        created_ids.push(id);
    }

    if instance_ids.len() == 1
        && cfg.copies > 1
        && let Some(src) = job.instance(instance_ids[0]).cloned()
        && let Some(proto) = job.part(src.part_id)
    {
        let wb = src.mesh_world_bounds(&proto.mesh);
        let pitch = (wb[1][0] - wb[0][0]).max(1.0) + cfg.part_gap_mm;
        for c in 1..cfg.copies {
            let mut tf = src.transform;
            tf[0][3] += (c as f32) * pitch;
            if let Ok(dup_id) = job.add_instance(src.part_id, tf) {
                let _ = job.set_instance_group(dup_id, Some(gid));
                created_ids.push(dup_id);
            }
        }
    }

    let hanger_pid = job.add_part(group_name, Arc::new(hanger_mesh));
    let hanger_iid = job.add_instance(hanger_pid, IDENTITY_TRANSFORM)?;
    let _ = job.set_instance_group(hanger_iid, Some(gid));
    created_ids.push(hanger_iid);

    let floor_z = job.min_z_mm.max(0.0);
    let mut min_z = f32::INFINITY;
    for &id in &created_ids {
        if let Some(z) = job.instance_min_z(id) {
            min_z = min_z.min(z);
        }
    }
    if min_z.is_finite() && min_z < floor_z {
        let lift = floor_z - min_z;
        for inst in &mut job.instances {
            if created_ids.contains(&inst.id) {
                let mut t = inst.translation();
                t[2] += lift;
                let euler = inst.euler_deg();
                inst.transform = transform_from_translation_euler_deg(t, euler);
            }
        }
    }

    Ok(AmtHangerResult {
        group_id: gid,
        hanger_part_id: hanger_pid,
        hanger_instance_id: hanger_iid,
        created_instance_ids: created_ids,
    })
}

#[cfg(test)]
#[path = "tests/hanger.rs"]
mod tests;
