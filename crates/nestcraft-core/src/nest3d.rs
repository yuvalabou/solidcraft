//! Constructive 3D true-shape SLS auto-nester (`Stage 1` multi-order BLBF)
//! with resource guardrails, open-cavity support, topological interlocking rejection,
//! Z-ceiling enforcement, incremental scope controls, Stage 3 gravity settle,
//! and exact `MeshBvh` / `collision.rs` verification.

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use rayon::ThreadPoolBuilder;
use rayon::prelude::*;

use crate::interlock::{
    InterlockConfig, SparsePartWords, TraySolidPart, VoxelAabb, can_candidate_peel_with_cluster,
    tight_solid_bounds,
};
use crate::model::{
    Aabb, BuildJob, InstanceId, PartId, PartInstance, RotationConstraint, Transform3x4, TriMesh,
    aabbs_overlap, clamp_finite, transform_point,
};
use crate::voxel::{
    BitGrid3D, CpuBudget, EdtScratch, MemoryEstimate, MeshBvh,
    PartVoxelConfig, XyRotationStep, ZRotationStep,
    adaptive_part_half_clearance_mm, auto_fit_resolution_mm, build_part_orientation_catalog,
    dilate_clearance_mask, estimate_voxel_memory_bytes, estimated_orientation_count,
    generate_candidate_rotations, is_cancelled, rotation_from_transform,
    voxelize_mesh_flood_fill,
};
use crate::{NestCraftError, Result};

/// Quality/speed preset for 3D auto-nesting.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Nest3dPreset {
    Fast,
    #[default]
    Balanced,
    Refined,
    Custom,
}

/// How part-to-part clearance is computed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ClearanceMode {
    #[default]
    Fixed,
    AdaptiveByPartMass,
}

/// Override policy for per-part rotation constraints.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum OrientationFreedom {
    #[default]
    RespectPartConstraints,
    /// Respect per-part locks while capping `Free` parts to Z-axis yaw only (locks X/Y tilt).
    CapZOnly,
    ForceFixed,
    ForceZOnly,
    ForceFree,
}

/// Execution phase reported via [`Nest3dProgress`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Nest3dPhase {
    Preprocessing,
    Constructive,
    Compacting,
    Verifying,
    Done,
}

/// Full configuration for 3D auto-nesting.
#[derive(Debug, Clone, PartialEq)]
pub struct Nest3dConfig {
    pub preset: Nest3dPreset,
    pub selected_only: bool,
    pub keep_in_bounds_fixed: bool,
    pub min_distance_mm: f32,
    pub clearance_mode: ClearanceMode,
    pub adaptive_max_distance_mm: f32,
    pub separate_z_distance: bool,
    pub min_z_distance_mm: f32,
    pub resolution_mm: f32,
    pub wall_margin_mm: f32,
    pub min_z_mm: f32,
    pub max_z_limit_mm: Option<f32>,
    pub prevent_interlocking: bool,
    pub allow_open_cavities: bool,
    pub avoid_no_build_zone: bool,
    pub blbf_portfolios: usize,
    pub respect_part_constraints: bool,
    pub xy_rotation_step: XyRotationStep,
    pub z_rotation_step: ZRotationStep,
    pub use_pca_prealign: bool,
    pub gravity_settle_after: bool,
    pub allow_micro_rotations: bool,
    pub max_tilt_deg: f32,
    pub time_limit_secs: f32,
    pub part_time_limit_secs: f32,
    pub cpu_budget: CpuBudget,
    pub max_memory_bytes: Option<usize>,
}

impl Default for Nest3dConfig {
    fn default() -> Self {
        Self {
            preset: Nest3dPreset::Balanced,
            selected_only: true,
            keep_in_bounds_fixed: false,
            min_distance_mm: 2.5,
            clearance_mode: ClearanceMode::Fixed,
            adaptive_max_distance_mm: 5.0,
            separate_z_distance: false,
            min_z_distance_mm: 3.5,
            resolution_mm: 2.5,
            wall_margin_mm: 5.0,
            min_z_mm: 0.0,
            max_z_limit_mm: None,
            prevent_interlocking: true,
            allow_open_cavities: true,
            avoid_no_build_zone: true,
            blbf_portfolios: 1,
            respect_part_constraints: true,
            xy_rotation_step: XyRotationStep::Deg90,
            z_rotation_step: ZRotationStep::Deg45,
            use_pca_prealign: true,
            gravity_settle_after: true,
            allow_micro_rotations: false,
            max_tilt_deg: 10.0,
            time_limit_secs: 20.0,
            part_time_limit_secs: 20.0,
            cpu_budget: CpuBudget::Balanced,
            max_memory_bytes: None,
        }
    }
}

impl Nest3dConfig {
    /// Initialize configuration seeded with machine margins and clearances from `job`.
    pub fn from_job(job: &BuildJob) -> Self {
        let clearance = job.clearance_mm.max(0.0);
        Self {
            min_distance_mm: clearance,
            adaptive_max_distance_mm: (clearance * 2.0).max(clearance + 1.5),
            min_z_distance_mm: (clearance + 1.0).max(clearance),
            wall_margin_mm: job.wall_margin_mm.max(0.0),
            min_z_mm: job.min_z_mm.max(0.0),
            ..Self::default()
        }
    }

    /// Apply a preset (`Fast`, `Balanced`, `Refined`, `Custom`) while keeping scope/clearance settings.
    pub fn apply_preset(&mut self, preset: Nest3dPreset) {
        self.preset = preset;
        match preset {
            Nest3dPreset::Fast => {
                self.resolution_mm = 4.0;
                self.xy_rotation_step = XyRotationStep::Deg90;
                self.z_rotation_step = ZRotationStep::Deg90;
                self.gravity_settle_after = false;
                self.allow_micro_rotations = false;
                self.time_limit_secs = 8.0;
            }
            Nest3dPreset::Balanced => {
                self.resolution_mm = 2.5;
                self.xy_rotation_step = XyRotationStep::Deg90;
                self.z_rotation_step = ZRotationStep::Deg45;
                self.gravity_settle_after = true;
                self.allow_micro_rotations = false;
                self.time_limit_secs = 20.0;
            }
            Nest3dPreset::Refined => {
                self.resolution_mm = 2.0;
                self.xy_rotation_step = XyRotationStep::Deg45;
                self.z_rotation_step = ZRotationStep::Deg30;
                self.gravity_settle_after = true;
                self.allow_micro_rotations = true;
                self.max_tilt_deg = 10.0;
                self.time_limit_secs = 45.0;
            }
            Nest3dPreset::Custom => {}
        }
    }

    /// Effective Stage 1 BLBF portfolio count clamped to `1..=MAX_BLBF_PORTFOLIOS` (`1..=6`).
    pub fn effective_blbf_portfolios(&self) -> usize {
        self.blbf_portfolios.clamp(1, MAX_BLBF_PORTFOLIOS)
    }

    /// Effective Z ceiling inside the machine envelope, clamped to `[min_z + 1.0, machine_z - wall_margin]`.
    pub fn effective_max_z(&self, job: &BuildJob) -> f32 {
        compute_effective_max_z(job, self.wall_margin_mm, self.min_z_mm, self.max_z_limit_mm)
    }

    /// Resolve effective rotation constraint for an instance, capped by the XY/Z rotation sliders.
    pub fn effective_constraint(&self, inst_constraint: RotationConstraint) -> RotationConstraint {
        let global_cap = match (self.xy_rotation_step, self.z_rotation_step) {
            (XyRotationStep::Locked0, ZRotationStep::Locked0) => RotationConstraint::Fixed,
            (XyRotationStep::Locked0, _) => RotationConstraint::ZOnly,
            _ => RotationConstraint::Free,
        };
        if !self.respect_part_constraints {
            return global_cap;
        }
        match (inst_constraint, global_cap) {
            (RotationConstraint::Fixed, _) | (_, RotationConstraint::Fixed) => RotationConstraint::Fixed,
            (RotationConstraint::ZOnly, _) | (_, RotationConstraint::ZOnly) => RotationConstraint::ZOnly,
            (RotationConstraint::Free, RotationConstraint::Free) => RotationConstraint::Free,
        }
    }

    /// Resolve Stage 3 physics orientation freedom from `respect_part_constraints` and XY/Z sliders.
    ///
    /// When `xy_rotation_step` is `0°` or `180°`, X/Y tilt is always locked during gravity settling
    /// to avoid layer stair-stepping, while Z-axis micro-yaw remains allowed if `z_rotation_step != 0°`.
    pub fn effective_orientation_freedom(&self) -> OrientationFreedom {
        let xy_tilt_locked = matches!(
            self.xy_rotation_step,
            XyRotationStep::Locked0 | XyRotationStep::Deg180
        );
        match (self.respect_part_constraints, xy_tilt_locked, self.z_rotation_step) {
            (_, true, ZRotationStep::Locked0) => OrientationFreedom::ForceFixed,
            (false, true, _) => OrientationFreedom::ForceZOnly,
            (true, true, _) => OrientationFreedom::CapZOnly,
            (false, false, _) => OrientationFreedom::ForceFree,
            (true, false, _) => OrientationFreedom::RespectPartConstraints,
        }
    }

    /// Half-clearance `(r_xy_mm, r_z_mm)` for a prototype with solid volume `volume_mm3`.
    pub fn part_half_clearance_xy_z(&self, volume_mm3: f64) -> (f32, f32) {
        compute_part_half_clearance_xy_z(
            self.min_distance_mm,
            self.clearance_mode,
            self.adaptive_max_distance_mm,
            self.separate_z_distance,
            self.min_z_distance_mm,
            volume_mm3,
        )
    }
}

/// Shared effective Z ceiling helper used by [`Nest3dConfig`] and [`crate::compact::GravitySettleConfig`].
pub(crate) fn compute_effective_max_z(
    job: &BuildJob,
    wall_margin_mm: f32,
    min_z_mm: f32,
    max_z_limit_mm: Option<f32>,
) -> f32 {
    let [_, _, wz] = job.machine.size_mm();
    let wm = clamp_finite(wall_margin_mm, 0.0, 0.0, 500.0);
    let min_z = clamp_finite(min_z_mm, 0.0, 0.0, 2000.0);
    let ceiling = (wz - wm).max(min_z + 1.0);
    match max_z_limit_mm {
        Some(cap) => clamp_finite(cap, ceiling, min_z + 1.0, ceiling),
        None => ceiling,
    }
}

/// Shared half-clearance `(r_xy_mm, r_z_mm)` helper used by [`Nest3dConfig`] and [`crate::compact::GravitySettleConfig`].
pub(crate) fn compute_part_half_clearance_xy_z(
    min_distance_mm: f32,
    clearance_mode: ClearanceMode,
    adaptive_max_distance_mm: f32,
    separate_z_distance: bool,
    min_z_distance_mm: f32,
    volume_mm3: f64,
) -> (f32, f32) {
    let min_xy = min_distance_mm.max(0.0);
    let min_z = if separate_z_distance {
        min_z_distance_mm.max(0.0)
    } else {
        min_xy
    };
    match clearance_mode {
        ClearanceMode::Fixed => (0.5 * min_xy, 0.5 * min_z),
        ClearanceMode::AdaptiveByPartMass => {
            let max_xy = adaptive_max_distance_mm.max(min_xy);
            let r_xy = adaptive_part_half_clearance_mm(volume_mm3, min_xy, max_xy);
            let r_z = if separate_z_distance {
                if min_xy > 1e-4 {
                    r_xy * (min_z / min_xy)
                } else {
                    0.5 * min_z
                }
            } else {
                r_xy
            };
            (r_xy, r_z)
        }
    }
}

/// Wall-clock phase timings for a 3D auto-nesting run.
///
/// Phase durations are measured sequentially so their sum is always `<= total_wall_ms`.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Nest3dPhaseTimings {
    pub catalog_wall_ms: f64,
    pub placement_wall_ms: f64,
    pub compaction_wall_ms: f64,
    pub exact_repair_wall_ms: f64,
    pub total_wall_ms: f64,
}

/// Per-prototype catalog voxelization profile (worker/CPU time).
#[derive(Debug, Clone, PartialEq)]
pub struct Nest3dCatalogProfile {
    pub part_id: PartId,
    pub orientation_count: usize,
    pub voxel_count: usize,
    pub catalog_work_ms: f64,
}

/// Per-instance placement profile (worker/CPU time and search counters).
#[derive(Debug, Clone, PartialEq)]
pub struct Nest3dInstanceProfile {
    pub part_id: PartId,
    pub instance_id: InstanceId,
    pub orientation_count: usize,
    pub candidates_tested: u64,
    pub collision_checks: u64,
    pub placement_ms: f64,
    pub placed: bool,
}

/// Complete profiling snapshot for a 3D auto-nesting run.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Nest3dProfile {
    pub phases: Nest3dPhaseTimings,
    pub catalog_parts: Vec<Nest3dCatalogProfile>,
    pub instances: Vec<Nest3dInstanceProfile>,
}

/// Progress update emitted during 3D auto-nesting.
#[derive(Debug, Clone)]
pub struct Nest3dProgress {
    pub phase: Nest3dPhase,
    pub label: String,
    pub done: usize,
    pub total: usize,
    pub best_max_z_mm: f32,
    pub best_density_pct: f64,
    pub best_placed: usize,
    pub best_overflow: usize,
    pub generation: usize,
    pub elapsed_ms: u64,
    pub live_transforms: Option<Vec<(InstanceId, Transform3x4)>>,
    pub catalog_snapshot: Option<Vec<Nest3dCatalogProfile>>,
    pub latest_instance_profile: Option<Nest3dInstanceProfile>,
}

/// Summary returned by [`nest_3d`] and [`nest_3d_with_callbacks`].
#[derive(Debug, Clone, PartialEq)]
pub struct Nest3dResult {
    pub placed_count: usize,
    pub overflow_count: usize,
    pub fixed_count: usize,
    pub max_z_mm: f32,
    pub packing_density_pct: f64,
    pub interlock_rejected_attempts: usize,
    pub exact_gate_repairs: usize,
    pub stopped_early: bool,
    pub elapsed_ms: u64,
    pub estimated_peak_bytes: usize,
    pub profile: Option<Nest3dProfile>,
}

/// Return `true` when `inst` lies wholly inside the raw machine envelope
/// (`[bed_min_x..bed_max_x, bed_min_y..bed_max_y, 0.0..machine_z]`, without strict `wall_margin_mm`).
pub fn instance_inside_raw_machine(job: &BuildJob, inst: &PartInstance) -> bool {
    let Some(proto) = job.part(inst.part_id) else {
        return false;
    };
    let wb = inst.mesh_world_bounds(&proto.mesh);
    let ([bx0, by0], [bx1, by1]) = job.bed_xy_bounds();
    let [_, _, bz] = job.machine.size_mm();
    const EPS: f32 = 1e-3;
    wb[0][0] >= bx0 - EPS
        && wb[1][0] <= bx1 + EPS
        && wb[0][1] >= by0 - EPS
        && wb[1][1] <= by1 + EPS
        && wb[0][2] >= -EPS
        && wb[1][2] <= bz + EPS
}

struct ScopePartition {
    movable_indices: Vec<usize>,
    fixed_indices: Vec<usize>,
}

fn partition_instances(
    job: &BuildJob,
    cfg: &Nest3dConfig,
    selected: Option<&HashSet<InstanceId>>,
) -> ScopePartition {
    let sel_filter = cfg
        .selected_only
        .then_some(selected)
        .flatten()
        .filter(|s| !s.is_empty());

    let mut movable_indices = Vec::new();
    let mut fixed_indices = Vec::new();
    for (idx, inst) in job.instances.iter().enumerate() {
        if !job.is_instance_visible(inst) {
            continue;
        }
        let selected_ok = sel_filter.is_none_or(|s| s.contains(&inst.id));
        let fixed_by_bounds = cfg.keep_in_bounds_fixed && instance_inside_raw_machine(job, inst);
        let is_movable = !inst.locked && selected_ok && !fixed_by_bounds;
        if is_movable {
            movable_indices.push(idx);
        } else {
            fixed_indices.push(idx);
        }
    }
    ScopePartition {
        movable_indices,
        fixed_indices,
    }
}

fn estimate_geometry_inputs(
    job: &BuildJob,
    cfg: &Nest3dConfig,
    movable_indices: &[usize],
) -> ([f32; 3], [usize; 3], Vec<([f32; 3], usize)>, f32, usize) {
    let pitch = clamp_finite(cfg.resolution_mm, 2.5, 2.0, 5.0);
    let ([bx0, by0], [bx1, by1]) = job.bed_xy_bounds();
    let wm = clamp_finite(cfg.wall_margin_mm, 0.0, 0.0, 500.0);
    let min_z = clamp_finite(cfg.min_z_mm, 0.0, 0.0, 2000.0);
    let max_z = cfg.effective_max_z(job);
    let span = [
        ((bx1 - bx0) - 2.0 * wm).max(pitch),
        ((by1 - by0) - 2.0 * wm).max(pitch),
        (max_z - min_z).max(pitch),
    ];

    let mut max_half_xy = 0.0_f32;
    let mut max_half_z = 0.0_f32;
    let mut unique_boxes = Vec::new();
    let mut seen_parts = HashSet::new();

    for &idx in movable_indices {
        let inst = &job.instances[idx];
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let (hx, hz) = cfg.part_half_clearance_xy_z(proto.mesh.volume_mm3);
        max_half_xy = max_half_xy.max(hx);
        max_half_z = max_half_z.max(hz);
        if seen_parts.insert(proto.id) {
            let eff_c = cfg.effective_constraint(inst.constraint);
            let orient_est = estimated_orientation_count(
                eff_c,
                cfg.xy_rotation_step,
                cfg.z_rotation_step,
            );
            unique_boxes.push((proto.mesh.dimensions(), orient_est));
        }
    }

    let pad_xy = if max_half_xy > 0.0 {
        (max_half_xy / pitch + 0.35).ceil() as usize + 2
    } else {
        2
    };
    let pad_z = if max_half_z > 0.0 {
        (max_half_z / pitch + 0.35).ceil() as usize + 2
    } else {
        2
    };
    let tray_dims = [
        ((span[0] / pitch + 1e-4).floor().max(1.0) as usize) + 2 * pad_xy,
        ((span[1] / pitch + 1e-4).floor().max(1.0) as usize) + 2 * pad_xy,
        ((span[2] / pitch + 1e-4).floor().max(1.0) as usize) + 2 * pad_z,
    ];
    let max_clear_mm = (max_half_xy * 2.0).max(max_half_z * 2.0);
    let workers = cfg.cpu_budget.resolve_workers().min(cfg.effective_blbf_portfolios());
    (span, tray_dims, unique_boxes, max_clear_mm, workers)
}

/// Estimate peak voxel/EDT RAM requirement (bytes) before starting 3D nesting.
pub fn estimate_nest3d_memory(
    job: &BuildJob,
    cfg: &Nest3dConfig,
    selected: Option<&HashSet<InstanceId>>,
) -> MemoryEstimate {
    let scope = partition_instances(job, cfg, selected);
    let (_, tray_dims, unique_boxes, max_clear_mm, workers) =
        estimate_geometry_inputs(job, cfg, &scope.movable_indices);
    estimate_voxel_memory_bytes(
        tray_dims,
        &unique_boxes,
        cfg.resolution_mm,
        max_clear_mm,
        workers,
    )
}

/// Return the finest `resolution_mm >= cfg.resolution_mm` (up to `4.0 mm`) that stays within
/// `max_memory_bytes`.
pub fn auto_fit_nest3d_resolution(
    job: &BuildJob,
    cfg: &Nest3dConfig,
    selected: Option<&HashSet<InstanceId>>,
    max_memory_bytes: usize,
) -> f32 {
    let scope = partition_instances(job, cfg, selected);
    let (span, _, unique_boxes, max_clear_mm, workers) =
        estimate_geometry_inputs(job, cfg, &scope.movable_indices);
    auto_fit_resolution_mm(
        span,
        &unique_boxes,
        cfg.resolution_mm,
        max_clear_mm,
        workers,
        max_memory_bytes,
    )
}

/// Run 3D auto-nesting synchronously using default callbacks.
pub fn nest_3d(
    job: &mut BuildJob,
    cfg: &Nest3dConfig,
    selected: Option<&HashSet<InstanceId>>,
) -> Result<Nest3dResult> {
    nest_3d_with_callbacks(job, cfg, selected, None, None, None)
}

type CatalogKey = (PartId, u8, [u32; 9]);

/// Maximum number of deterministic Stage 1 BLBF part-ordering portfolios.
pub const MAX_BLBF_PORTFOLIOS: usize = 6;

use crate::voxel::SparseBitGrid3D as SparseBitMask;

/// 2-level coarse 4ֳ—4ֳ—4 bitmask hierarchy alongside `tray_clearance`:
/// - `any`: bit `(cx, cy, cz)` is 1 iff ANY fine voxel in the 4ֳ—4ֳ—4 block is 1 (fast accept).
/// - `full`: bit `(cx, cy, cz)` is 1 iff ALL 64 fine voxels in the 4ֳ—4ֳ—4 block are 1 (fast reject + X-skip).
#[derive(Clone)]
struct CoarseGrid3D {
    any: BitGrid3D,
    full: BitGrid3D,
}

#[inline]
fn is_coarse_block_full(tray: &BitGrid3D, cx: usize, y0: usize, z0: usize) -> bool {
    let x0 = cx << 2;
    let wx = x0 >> 6;
    let mask4 = 0xF_u64 << (x0 & 63);
    let t_ny = tray.ny;
    let t_wx = tray.words_x;
    let words = &tray.words;
    for dz in 0..4 {
        let z_off = (z0 + dz) * t_ny;
        for dy in 0..4 {
            let idx = (z_off + y0 + dy) * t_wx + wx;
            if (words[idx] & mask4) != mask4 {
                return false;
            }
        }
    }
    true
}

impl CoarseGrid3D {
    fn new(fine_nx: usize, fine_ny: usize, fine_nz: usize, max_bytes: Option<usize>) -> Result<Self> {
        let cnx = fine_nx.div_ceil(4);
        let cny = fine_ny.div_ceil(4);
        let cnz = fine_nz.div_ceil(4);
        Ok(Self {
            any: BitGrid3D::new(cnx, cny, cnz, max_bytes)?,
            full: BitGrid3D::new(cnx, cny, cnz, max_bytes)?,
        })
    }

    fn update_from_stamp(
        &mut self,
        tray_clearance: &BitGrid3D,
        mask: &BitGrid3D,
        ox: usize,
        oy: usize,
        oz: usize,
    ) {
        self.update_from_stamp_signed(tray_clearance, mask, ox as isize, oy as isize, oz as isize);
    }

    fn update_from_stamp_signed(
        &mut self,
        tray_clearance: &BitGrid3D,
        mask: &BitGrid3D,
        ox: isize,
        oy: isize,
        oz: isize,
    ) {
        let fnx = tray_clearance.nx;
        let fny = tray_clearance.ny;
        let fnz = tray_clearance.nz;
        let mut cx_min = usize::MAX;
        let mut cx_max = 0_usize;
        let mut cy_min = usize::MAX;
        let mut cy_max = 0_usize;
        let mut cz_min = usize::MAX;
        let mut cz_max = 0_usize;

        for iz in 0..mask.nz {
            let tz = oz + iz as isize;
            if tz < 0 || (tz as usize) >= fnz {
                continue;
            }
            let cz = (tz as usize) >> 2;
            let mz_off = iz * mask.ny;
            for iy in 0..mask.ny {
                let ty = oy + iy as isize;
                if ty < 0 || (ty as usize) >= fny {
                    continue;
                }
                let cy = (ty as usize) >> 2;
                let m_row = (mz_off + iy) * mask.words_x;
                for wx in 0..mask.words_x {
                    let mut w = mask.words[m_row + wx];
                    if w == 0 {
                        continue;
                    }
                    let base_x = wx * 64;
                    while w != 0 {
                        let b = w.trailing_zeros() as usize;
                        w &= w - 1;
                        let tx = ox + (base_x + b) as isize;
                        if tx < 0 || (tx as usize) >= fnx {
                            continue;
                        }
                        let cx = (tx as usize) >> 2;
                        self.any.set(cx, cy, cz);
                        cx_min = cx_min.min(cx);
                        cx_max = cx_max.max(cx);
                        cy_min = cy_min.min(cy);
                        cy_max = cy_max.max(cy);
                        cz_min = cz_min.min(cz);
                        cz_max = cz_max.max(cz);
                    }
                }
            }
        }

        if cx_min > cx_max {
            return;
        }
        let max_full_cx = fnx >> 2;
        let max_full_cy = fny >> 2;
        let max_full_cz = fnz >> 2;
        if max_full_cx == 0 || max_full_cy == 0 || max_full_cz == 0 {
            return;
        }
        let fx_end = cx_max.min(max_full_cx - 1);
        let fy_end = cy_max.min(max_full_cy - 1);
        let fz_end = cz_max.min(max_full_cz - 1);
        for cz in cz_min..=fz_end {
            let z0 = cz << 2;
            for cy in cy_min..=fy_end {
                let y0 = cy << 2;
                for cx in cx_min..=fx_end {
                    if self.full.get(cx, cy, cz) || !self.any.get(cx, cy, cz) {
                        continue;
                    }
                    if is_coarse_block_full(tray_clearance, cx, y0, z0) {
                        self.full.set(cx, cy, cz);
                    }
                }
            }
        }
    }
}

fn build_coarse_footprint(mask: &BitGrid3D, max_bytes: Option<usize>) -> Result<SparseBitMask> {
    let cnx = mask.nx.saturating_add(3).div_ceil(4).max(1);
    let cny = mask.ny.saturating_add(3).div_ceil(4).max(1);
    let cnz = mask.nz.saturating_add(3).div_ceil(4).max(1);
    let mut grid = BitGrid3D::new(cnx, cny, cnz, max_bytes)?;
    for iz in 0..mask.nz {
        let cz0 = iz >> 2;
        let cz1 = (iz + 3) >> 2;
        let mz_off = iz * mask.ny;
        for iy in 0..mask.ny {
            let cy0 = iy >> 2;
            let cy1 = (iy + 3) >> 2;
            let m_row = (mz_off + iy) * mask.words_x;
            for wx in 0..mask.words_x {
                let mut w = mask.words[m_row + wx];
                if w == 0 {
                    continue;
                }
                let base_x = wx * 64;
                while w != 0 {
                    let b = w.trailing_zeros() as usize;
                    w &= w - 1;
                    let ix = base_x + b;
                    let cx0 = ix >> 2;
                    let cx1 = (ix + 3) >> 2;
                    for cz in cz0..=cz1 {
                        for cy in cy0..=cy1 {
                            for cx in cx0..=cx1 {
                                grid.set(cx, cy, cz);
                            }
                        }
                    }
                }
            }
        }
    }
    Ok(SparseBitMask::from_grid(&grid))
}

fn find_probe_voxel(mask: &BitGrid3D, tight_solid: VoxelAabb) -> Option<[usize; 3]> {
    let cx = (tight_solid[0][0] + tight_solid[1][0]) / 2;
    let cy = (tight_solid[0][1] + tight_solid[1][1]) / 2;
    let cz = (tight_solid[0][2] + tight_solid[1][2]) / 2;
    if mask.get(cx, cy, cz) {
        return Some([cx, cy, cz]);
    }
    for iz in tight_solid[0][2]..tight_solid[1][2] {
        for iy in tight_solid[0][1]..tight_solid[1][1] {
            for ix in tight_solid[0][0]..tight_solid[1][0] {
                if mask.get(ix, iy, iz) {
                    return Some([ix, iy, iz]);
                }
            }
        }
    }
    None
}

#[derive(Clone)]
struct CachedMaskEntry {
    rotation: [[f32; 3]; 3],
    grid_origin_mm: [f32; 3],
    rotated_dims_mm: [f32; 3],
    solid_mask: Arc<BitGrid3D>,
    sparse_solid: Arc<SparsePartWords>,
    clearance_mask: BitGrid3D,
    tight_solid: VoxelAabb,
    local_rot_wb: Aabb,
    sparse_clearance: SparseBitMask,
    coarse_footprint: SparseBitMask,
    probe_voxel: Option<[usize; 3]>,
}

#[derive(Clone)]
struct FixedObstacle {
    mesh: Arc<TriMesh>,
    bvh: Arc<MeshBvh>,
    transform: Transform3x4,
    world_bounds: Aabb,
    half_xy_z: (f32, f32),
}

#[derive(Clone)]
struct PlacedNeighbor {
    inst_id: InstanceId,
    transform: Transform3x4,
}

struct InstanceOrderKey {
    idx: usize,
    id: InstanceId,
    vol: f64,
    bbox_vol: f32,
    max_dim: f32,
    min_orient_z: f32,
    area: f64,
    catalog_key: CatalogKey,
}

struct PortfolioOutcome {
    transforms: Vec<(usize, Transform3x4)>,
    placed_count: usize,
    overflow_count: usize,
    max_z_mm: f32,
    total_placed_vol_mm3: f64,
    interlock_rejections: usize,
    stopped_early: bool,
    instance_profiles: Vec<Nest3dInstanceProfile>,
}

fn constraint_tag(c: RotationConstraint) -> u8 {
    match c {
        RotationConstraint::Free => 0,
        RotationConstraint::ZOnly => 1,
        RotationConstraint::Fixed => 2,
    }
}

fn rot_bits_key(rot: &[[f32; 3]; 3]) -> [u32; 9] {
    let norm = |v: f32| if v == 0.0 { 0.0_f32.to_bits() } else { v.to_bits() };
    [
        norm(rot[0][0]),
        norm(rot[0][1]),
        norm(rot[0][2]),
        norm(rot[1][0]),
        norm(rot[1][1]),
        norm(rot[1][2]),
        norm(rot[2][0]),
        norm(rot[2][1]),
        norm(rot[2][2]),
    ]
}

/// Remove world-Z yaw from a 3x3 rotation matrix so `ZOnly` instances with the same tilt
/// share a single canonical orientation catalog regardless of initial Z-rotation.
fn canonicalize_z_only_rotation(rot: &[[f32; 3]; 3]) -> [[f32; 3]; 3] {
    let c0_xy = rot[0][0].hypot(rot[1][0]);
    let phi = if c0_xy > 1e-4 {
        rot[1][0].atan2(rot[0][0])
    } else {
        rot[1][1].atan2(rot[0][1])
    };
    let (s, c) = (-phi).sin_cos();
    let mut out = [[0.0_f32; 3]; 3];
    for col in 0..3 {
        let x = rot[0][col];
        let y = rot[1][col];
        out[0][col] = c * x - s * y;
        out[1][col] = s * x + c * y;
        out[2][col] = rot[2][col];
    }
    for row in &mut out {
        for v in row {
            if v.abs() < 1e-5 {
                *v = 0.0;
            }
        }
    }
    out
}

fn quantized_rot_key(rot: &[[f32; 3]; 3]) -> [u32; 9] {
    let q = |v: f32| ((v * 10_000.0).round() as i32) as u32;
    [
        q(rot[0][0]),
        q(rot[0][1]),
        q(rot[0][2]),
        q(rot[1][0]),
        q(rot[1][1]),
        q(rot[1][2]),
        q(rot[2][0]),
        q(rot[2][1]),
        q(rot[2][2]),
    ]
}

fn catalog_key_and_base_rot(
    part_id: PartId,
    rot: [[f32; 3]; 3],
    eff_c: RotationConstraint,
    cfg: &Nest3dConfig,
) -> (CatalogKey, [[f32; 3]; 3]) {
    if eff_c == RotationConstraint::ZOnly && cfg.z_rotation_step != ZRotationStep::Locked0 {
        let canon = canonicalize_z_only_rotation(&rot);
        let ckey = (part_id, constraint_tag(eff_c), quantized_rot_key(&canon));
        return (ckey, canon);
    }
    let needs_base_rot = eff_c != RotationConstraint::Free
        || cfg.z_rotation_step == ZRotationStep::Locked0
        || cfg.xy_rotation_step == XyRotationStep::Deg180;
    let rkey = if needs_base_rot {
        rot_bits_key(&rot)
    } else {
        [0_u32; 9]
    };
    ((part_id, constraint_tag(eff_c), rkey), rot)
}

type CatalogSpec = (CatalogKey, Arc<TriMesh>, [[f32; 3]; 3], RotationConstraint, (f32, f32));

fn collect_catalog_specs(
    job: &BuildJob,
    cfg: &Nest3dConfig,
    movable_indices: &[usize],
) -> Vec<CatalogSpec> {
    let mut catalog_specs: Vec<CatalogSpec> = Vec::new();
    let mut seen_catalogs: HashSet<CatalogKey> = HashSet::new();
    for &idx in movable_indices {
        let inst = &job.instances[idx];
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let eff_c = cfg.effective_constraint(inst.constraint);
        let rot = rotation_from_transform(&inst.transform);
        let (ckey, base_rot) = catalog_key_and_base_rot(proto.id, rot, eff_c, cfg);
        if seen_catalogs.insert(ckey) {
            let halves = cfg.part_half_clearance_xy_z(proto.mesh.volume_mm3);
            catalog_specs.push((ckey, Arc::clone(&proto.mesh), base_rot, eff_c, halves));
        }
    }
    catalog_specs
}

fn should_stop(cancel: Option<&AtomicBool>, stop_and_apply: Option<&AtomicBool>) -> bool {
    is_cancelled(cancel) || is_cancelled(stop_and_apply)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn pair_violates_clearance(
    mesh_a: &TriMesh,
    bvh_a: &MeshBvh,
    tf_a: &Transform3x4,
    wb_a: Aabb,
    half_a: (f32, f32),
    mesh_b: &TriMesh,
    bvh_b: &MeshBvh,
    tf_b: &Transform3x4,
    wb_b: Aabb,
    half_b: (f32, f32),
) -> bool {
    let req_xy = (half_a.0 + half_b.0).max(0.0);
    let req_z = (half_a.1 + half_b.1).max(0.0);
    let max_req = req_xy.max(req_z);
    let pad_a = [
        [wb_a[0][0] - max_req, wb_a[0][1] - max_req, wb_a[0][2] - max_req],
        [wb_a[1][0] + max_req, wb_a[1][1] + max_req, wb_a[1][2] + max_req],
    ];
    if !aabbs_overlap(pad_a, wb_b) {
        return false;
    }

    if MeshBvh::violates_clearance(bvh_a, mesh_a, tf_a, bvh_b, mesh_b, tf_b, req_xy, req_z) {
        return true;
    }

    // Check full containment inside closed neighbor shells when surfaces don't intersect.
    if aabbs_overlap(wb_a, wb_b) {
        if let Some(v0) = mesh_a.positions.first() {
            let wp = transform_point(tf_a, *v0);
            if aabbs_overlap([wp, wp], wb_b) && bvh_b.point_inside_x_ray(mesh_b, tf_b, wp) {
                return true;
            }
        }
        if let Some(v0) = mesh_b.positions.first() {
            let wp = transform_point(tf_b, *v0);
            if aabbs_overlap([wp, wp], wb_a) && bvh_a.point_inside_x_ray(mesh_a, tf_a, wp) {
                return true;
            }
        }
    }
    false
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn nbz_violated(
    mesh_a: &TriMesh,
    bvh_a: &MeshBvh,
    tf_a: &Transform3x4,
    wb_a: Aabb,
    nbz_mesh: &TriMesh,
    nbz_bvh: &MeshBvh,
    nbz_tf: &Transform3x4,
    nbz_wb: Aabb,
    nbz_clearance: f32,
) -> bool {
    let pad = nbz_clearance.max(0.0);
    let pad_a = [
        [wb_a[0][0] - pad, wb_a[0][1] - pad, wb_a[0][2] - pad],
        [wb_a[1][0] + pad, wb_a[1][1] + pad, wb_a[1][2] + pad],
    ];
    if !aabbs_overlap(pad_a, nbz_wb) {
        return false;
    }
    if MeshBvh::violates_clearance(bvh_a, mesh_a, tf_a, nbz_bvh, nbz_mesh, nbz_tf, pad, pad) {
        return true;
    }
    if aabbs_overlap(wb_a, nbz_wb)
        && let Some(v0) = mesh_a.positions.first()
    {
        let wp = transform_point(tf_a, *v0);
        if aabbs_overlap([wp, wp], nbz_wb) && nbz_bvh.point_inside_x_ray(nbz_mesh, nbz_tf, wp) {
            return true;
        }
    }
    false
}

fn aabb_of_rotated_mesh(mesh: &TriMesh, tf: &Transform3x4) -> Aabb {
    mesh.world_bounds(tf)
}

fn place_overflow_strip(
    indices: &[usize],
    transforms_out: &mut HashMap<usize, Transform3x4>,
    job: &BuildJob,
    cfg: &Nest3dConfig,
    bed_max_x: f32,
    bed_min_y: f32,
    bed_max_y: f32,
) {
    let min_z = cfg.min_z_mm.max(0.0);
    let gap = cfg.min_distance_mm.max(1.0);
    let mut ox = bed_max_x + 15.0;
    let mut oy = bed_min_y;
    let mut row_w = 0.0_f32;
    let max_row_y = bed_max_y.max(bed_min_y + 100.0);

    for &idx in indices {
        let inst = &job.instances[idx];
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let cur_tf = transforms_out.get(&idx).copied().unwrap_or(inst.transform);
        let rot = if cfg.effective_constraint(inst.constraint) == RotationConstraint::Fixed {
            [
                [inst.transform[0][0], inst.transform[0][1], inst.transform[0][2]],
                [inst.transform[1][0], inst.transform[1][1], inst.transform[1][2]],
                [inst.transform[2][0], inst.transform[2][1], inst.transform[2][2]],
            ]
        } else {
            [
                [cur_tf[0][0], cur_tf[0][1], cur_tf[0][2]],
                [cur_tf[1][0], cur_tf[1][1], cur_tf[1][2]],
                [cur_tf[2][0], cur_tf[2][1], cur_tf[2][2]],
            ]
        };
        let zero_tf = [
            [rot[0][0], rot[0][1], rot[0][2], 0.0],
            [rot[1][0], rot[1][1], rot[1][2], 0.0],
            [rot[2][0], rot[2][1], rot[2][2], 0.0],
        ];
        let wb0 = aabb_of_rotated_mesh(&proto.mesh, &zero_tf);
        let dx = (wb0[1][0] - wb0[0][0]).max(0.1);
        let dy = (wb0[1][1] - wb0[0][1]).max(0.1);

        if oy > bed_min_y && oy + dy > max_row_y {
            oy = bed_min_y;
            ox += row_w + gap;
            row_w = 0.0;
        }
        let tf = [
            [rot[0][0], rot[0][1], rot[0][2], ox - wb0[0][0]],
            [rot[1][0], rot[1][1], rot[1][2], oy - wb0[0][1]],
            [rot[2][0], rot[2][1], rot[2][2], min_z - wb0[0][2]],
        ];
        transforms_out.insert(idx, tf);
        oy += dy + gap;
        row_w = row_w.max(dx);
    }
}

struct PlacementEnv<'a> {
    job: &'a BuildJob,
    cfg: &'a Nest3dConfig,
    base_items: &'a [InstanceOrderKey],
    catalogs: &'a HashMap<CatalogKey, Vec<CachedMaskEntry>>,
    bvh_map: &'a HashMap<PartId, Arc<MeshBvh>>,
    fixed_obstacles: &'a [FixedObstacle],
    fixed_tray_solids: &'a [TraySolidPart],
    nbz_exact: &'a Option<(Arc<TriMesh>, Arc<MeshBvh>, Transform3x4, Aabb, f32)>,
    interlock_cfg: InterlockConfig,
    stage1_deadline: Option<Instant>,
    part_time_limit: Option<Duration>,
    tray_world_origin: [f32; 3],
    tray_min: [f32; 3],
    tray_max: [f32; 3],
    usable_nx: usize,
    usable_ny: usize,
    usable_nz: usize,
    tray_nx: usize,
    tray_ny: usize,
    tray_nz: usize,
    tray_pad: [usize; 3],
    pitch: f32,
}

struct PlaceItemOutcome {
    placed: Option<(Transform3x4, Aabb, usize)>,
    interlock_rejections: usize,
    stopped: bool,
    timed_out: bool,
    orientation_count: usize,
    candidates_tested: u64,
    collision_checks: u64,
}

#[allow(clippy::too_many_arguments)]
fn place_single_item(
    env: &PlacementEnv<'_>,
    item_pos: usize,
    tray_clearance: &mut BitGrid3D,
    coarse_tray: &mut CoarseGrid3D,
    tray_solid: &mut BitGrid3D,
    placed: &mut Vec<PlacedNeighbor>,
    placed_tray_solids: &mut Vec<TraySolidPart>,
    oz_floor_cache: &mut HashMap<(CatalogKey, usize), usize>,
    parallel_pool: Option<&rayon::ThreadPool>,
    cancel: Option<&AtomicBool>,
    stop_and_apply: Option<&AtomicBool>,
) -> PlaceItemOutcome {
    let empty_outcome = PlaceItemOutcome {
        placed: None,
        interlock_rejections: 0,
        stopped: false,
        timed_out: false,
        orientation_count: 0,
        candidates_tested: 0,
        collision_checks: 0,
    };
    let item = &env.base_items[item_pos];
    let inst = &env.job.instances[item.idx];
    let Some(proto) = env.job.part(inst.part_id) else {
        return empty_outcome;
    };
    let bvh = env
        .bvh_map
        .get(&proto.id)
        .cloned()
        .unwrap_or_else(|| Arc::new(MeshBvh::build(&proto.mesh)));
    let Some(catalog) = env.catalogs.get(&item.catalog_key) else {
        return empty_outcome;
    };
    if catalog.is_empty() {
        return empty_outcome;
    }
    let orientation_count = catalog.len();

    struct BestCand {
        z_top: usize,
        orient_idx: usize,
        origin: [usize; 3],
        stamp_hi_xy: [usize; 2],
        from_fallback: bool,
        tf: Transform3x4,
        wb: Aabb,
        solid_aabb: VoxelAabb,
    }

    let eff_fixed_rot = env.cfg.effective_constraint(inst.constraint) == RotationConstraint::Fixed;
    let tray_clearance_ref: &BitGrid3D = tray_clearance;
    let coarse_tray_ref: &CoarseGrid3D = coarse_tray;
    let tray_solid_ref: &BitGrid3D = tray_solid;
    let placed_tray_solids_ref: &[TraySolidPart] = placed_tray_solids;
    let oz_floor_ref: &HashMap<(CatalogKey, usize), usize> = oz_floor_cache;

    let probe_indices: Vec<usize> = (0..catalog.len()).collect();
    let pack_best_z = |z_top: usize, oz: usize| -> u64 {
        ((z_top.min(u32::MAX as usize) as u64) << 32) | (oz.min(u32::MAX as usize) as u64)
    };
    let shared_best_key = std::sync::atomic::AtomicU64::new(u64::MAX);
    let deadline_hit = |deadline: Option<Instant>| deadline.is_some_and(|d| Instant::now() >= d);
    let item_deadline = env
        .part_time_limit
        .and_then(|d| Instant::now().checked_add(d));

    struct OrientEvalOutcome {
        best: Option<BestCand>,
        interlock_rej: usize,
        stopped: bool,
        timed_out: bool,
        candidates_tested: u64,
        collision_checks: u64,
    }

    let eval_orientation = |orient_idx: usize| -> OrientEvalOutcome {
        let empty_orient = OrientEvalOutcome {
            best: None,
            interlock_rej: 0,
            stopped: false,
            timed_out: false,
            candidates_tested: 0,
            collision_checks: 0,
        };
        let Some(entry) = catalog.get(orient_idx) else {
            return empty_orient;
        };
        if should_stop(cancel, stop_and_apply) || deadline_hit(env.stage1_deadline) {
            return OrientEvalOutcome {
                stopped: true,
                ..empty_orient
            };
        }
        if deadline_hit(item_deadline) {
            return OrientEvalOutcome {
                timed_out: true,
                ..empty_orient
            };
        }
        let s_lo = entry.tight_solid[0];
        let s_hi = entry.tight_solid[1];
        let solid_dx = s_hi[0].saturating_sub(s_lo[0]);
        let solid_dy = s_hi[1].saturating_sub(s_lo[1]);
        let solid_dz = s_hi[2].saturating_sub(s_lo[2]);
        if solid_dx > env.usable_nx || solid_dy > env.usable_ny || solid_dz > env.usable_nz {
            return empty_orient;
        }

        let ox_min = (env.tray_pad[0] as isize - s_lo[0] as isize).max(0) as usize;
        let oy_min = (env.tray_pad[1] as isize - s_lo[1] as isize).max(0) as usize;
        let oz_min = (env.tray_pad[2] as isize - s_lo[2] as isize)
            .max(0)
            .max(oz_floor_ref.get(&(item.catalog_key, orient_idx)).copied().unwrap_or(0) as isize)
            as usize;
        let ox_max = (env.tray_pad[0] + env.usable_nx)
            .saturating_sub(s_hi[0])
            .min(env.tray_nx.saturating_sub(entry.clearance_mask.nx));
        let oy_max = (env.tray_pad[1] + env.usable_ny)
            .saturating_sub(s_hi[1])
            .min(env.tray_ny.saturating_sub(entry.clearance_mask.ny));
        let oz_max = (env.tray_pad[2] + env.usable_nz)
            .saturating_sub(s_hi[2])
            .min(env.tray_nz.saturating_sub(entry.clearance_mask.nz));
        if ox_min > ox_max || oy_min > oy_max || oz_min > oz_max {
            return empty_orient;
        }

        let cur_shared_key = shared_best_key.load(Ordering::Relaxed);
        if cur_shared_key < u64::MAX && pack_best_z(oz_min + s_hi[2], oz_min) > cur_shared_key {
            return empty_orient;
        }

        let rot = if eff_fixed_rot {
            [
                [inst.transform[0][0], inst.transform[0][1], inst.transform[0][2]],
                [inst.transform[1][0], inst.transform[1][1], inst.transform[1][2]],
                [inst.transform[2][0], inst.transform[2][1], inst.transform[2][2]],
            ]
        } else {
            entry.rotation
        };
        let local_rot_wb = entry.local_rot_wb;
        const BEPS: f32 = 1e-3;

        let mut local_best: Option<BestCand> = None;
        let mut local_interlock_rej = 0_usize;
        let mut local_stopped = false;
        let mut local_timed_out = false;
        let mut candidates_tested = 0_u64;
        let mut collision_checks = 0_u64;

        'oz_loop: for oz in oz_min..=oz_max {
            if should_stop(cancel, stop_and_apply) || deadline_hit(env.stage1_deadline) {
                local_stopped = true;
                break;
            }
            if deadline_hit(item_deadline) {
                local_timed_out = true;
                break;
            }
            let z_top = oz + s_hi[2];
            let cand_key = pack_best_z(z_top, oz);
            let cur_best_key = shared_best_key.load(Ordering::Relaxed);
            if cur_best_key < u64::MAX && cand_key > cur_best_key {
                break;
            }

            let mut tz = env.tray_world_origin[2] + (oz as f32) * env.pitch - entry.grid_origin_mm[2];
            let min_wz = tz + local_rot_wb[0][2];
            if min_wz < env.tray_min[2] {
                tz += env.tray_min[2] - min_wz;
            }
            if tz + local_rot_wb[1][2] > env.tray_max[2] + BEPS {
                break;
            }

            for oy in oy_min..=oy_max {
                if should_stop(cancel, stop_and_apply) || deadline_hit(env.stage1_deadline) {
                    local_stopped = true;
                    break 'oz_loop;
                }
                if deadline_hit(item_deadline) {
                    local_timed_out = true;
                    break 'oz_loop;
                }
                let ty = env.tray_world_origin[1] + (oy as f32) * env.pitch - entry.grid_origin_mm[1];
                if ty + local_rot_wb[0][1] < env.tray_min[1] - BEPS
                    || ty + local_rot_wb[1][1] > env.tray_max[1] + BEPS
                {
                    continue;
                }

                let mut ox = ox_min;
                while ox <= ox_max {
                    let tx = env.tray_world_origin[0] + (ox as f32) * env.pitch - entry.grid_origin_mm[0];
                    if tx + local_rot_wb[0][0] < env.tray_min[0] - BEPS
                        || tx + local_rot_wb[1][0] > env.tray_max[0] + BEPS
                    {
                        ox += 1;
                        continue;
                    }

                    candidates_tested += 1;
                    collision_checks += 1;

                    // Fast reject: if a guaranteed-set probe voxel lands in a 100%-full 4x4x4 coarse block,
                    // jump `ox` directly past the occupied coarse block.
                    if let Some([px, py, pz]) = entry.probe_voxel {
                        let gx = ox + px;
                        let gy = oy + py;
                        let gz = oz + pz;
                        if coarse_tray_ref.full.get(gx >> 2, gy >> 2, gz >> 2) {
                            ox += 4 - (gx & 3);
                            continue;
                        }
                    }

                    // 2-level coarse-to-fine overlap test:
                    // If coarse_footprint misses coarse_tray.any, fine overlap is impossible.
                    let coarse_hit = entry.coarse_footprint.overlaps_at(
                        &coarse_tray_ref.any,
                        ox >> 2,
                        oy >> 2,
                        oz >> 2,
                    );
                    if coarse_hit && entry.sparse_clearance.overlaps_at(tray_clearance_ref, ox, oy, oz) {
                        ox += 1;
                        continue;
                    }

                    let wb = [
                        [
                            tx + local_rot_wb[0][0],
                            ty + local_rot_wb[0][1],
                            tz + local_rot_wb[0][2],
                        ],
                        [
                            tx + local_rot_wb[1][0],
                            ty + local_rot_wb[1][1],
                            tz + local_rot_wb[1][2],
                        ],
                    ];
                    let tf = [
                        [rot[0][0], rot[0][1], rot[0][2], tx],
                        [rot[1][0], rot[1][1], rot[1][2], ty],
                        [rot[2][0], rot[2][1], rot[2][2], tz],
                    ];

                    if let Some((nbz_mesh, nbz_bvh, nbz_tf, nbz_wb, nbz_cl)) = env.nbz_exact {
                        collision_checks += 1;
                        if nbz_violated(&proto.mesh, &bvh, &tf, wb, nbz_mesh, nbz_bvh, nbz_tf, *nbz_wb, *nbz_cl) {
                            ox += 1;
                            continue;
                        }
                    }

                    if env.cfg.prevent_interlocking {
                        if should_stop(cancel, stop_and_apply) || deadline_hit(env.stage1_deadline) {
                            local_stopped = true;
                            break 'oz_loop;
                        }
                        if deadline_hit(item_deadline) {
                            local_timed_out = true;
                            break 'oz_loop;
                        }
                        collision_checks += 1;
                        if !can_candidate_peel_with_cluster(
                            tray_solid_ref,
                            &entry.solid_mask,
                            &entry.sparse_solid,
                            [s_lo, s_hi],
                            [ox, oy, oz],
                            placed_tray_solids_ref,
                            &env.interlock_cfg,
                            env.cfg.max_memory_bytes,
                            cancel,
                        )
                        .unwrap_or(false)
                        {
                            local_interlock_rej += 1;
                            ox += 1;
                            continue;
                        }
                    }

                    // First-Fit win for this orientation!
                    shared_best_key.fetch_min(pack_best_z(z_top, oz), Ordering::Relaxed);
                    let solid_aabb = [
                        [ox + s_lo[0], oy + s_lo[1], oz + s_lo[2]],
                        [ox + s_hi[0], oy + s_hi[1], oz + s_hi[2]],
                    ];
                    local_best = Some(BestCand {
                        z_top,
                        orient_idx,
                        origin: [ox, oy, oz],
                        stamp_hi_xy: [ox, oy],
                        from_fallback: false,
                        tf,
                        wb,
                        solid_aabb,
                    });
                    break 'oz_loop;
                }
            }
        }

        OrientEvalOutcome {
            best: local_best,
            interlock_rej: local_interlock_rej,
            stopped: local_stopped,
            timed_out: local_timed_out,
            candidates_tested,
            collision_checks,
        }
    };

    let orient_results: Vec<OrientEvalOutcome> = if probe_indices.len() > 1
        && let Some(pool) = parallel_pool
    {
        pool.install(|| probe_indices.par_iter().map(|&idx| eval_orientation(idx)).collect())
    } else {
        probe_indices.iter().map(|&idx| eval_orientation(idx)).collect()
    };

    let mut best: Option<BestCand> = None;
    let mut interlock_rejections = 0_usize;
    let mut stopped = false;
    let mut timed_out = false;
    let mut candidates_tested = 0_u64;
    let mut collision_checks = 0_u64;
    for res in orient_results {
        interlock_rejections += res.interlock_rej;
        stopped |= res.stopped;
        timed_out |= res.timed_out;
        candidates_tested += res.candidates_tested;
        collision_checks += res.collision_checks;
        if let Some(cand) = res.best {
            let replaces = match &best {
                None => true,
                Some(cur) => {
                    (cand.z_top, cand.origin[2], cand.origin[1], cand.origin[0], cand.orient_idx)
                        < (cur.z_top, cur.origin[2], cur.origin[1], cur.origin[0], cur.orient_idx)
                }
            };
            if replaces {
                best = Some(cand);
            }
        }
    }

    if best.is_none() && !stopped && !timed_out && env.pitch >= 2.0 {
        // Sub-voxel half-pitch XY exact-BVH fallback for coarse resolutions where conservative
        // integer voxel dilation rejects narrow valid corridors.
        let half_a = env.cfg.part_half_clearance_xy_z(proto.mesh.volume_mm3);
        let step = 0.5 * env.pitch;
        const BEPS: f32 = 1e-3;
        let mut all_obstacles: Vec<FixedObstacle> =
            Vec::with_capacity(env.fixed_obstacles.len() + placed.len());
        all_obstacles.extend_from_slice(env.fixed_obstacles);
        for pl in placed.iter() {
            if let Some(p_inst) = env.job.instances.iter().find(|i| i.id == pl.inst_id)
                && let Some(p_proto) = env.job.part(p_inst.part_id)
            {
                let p_bvh = env
                    .bvh_map
                    .get(&p_proto.id)
                    .cloned()
                    .unwrap_or_else(|| Arc::new(MeshBvh::build(&p_proto.mesh)));
                let wb = crate::model::transform_aabb(p_proto.mesh.bounds, &pl.transform);
                all_obstacles.push(FixedObstacle {
                    mesh: Arc::clone(&p_proto.mesh),
                    bvh: p_bvh,
                    transform: pl.transform,
                    world_bounds: wb,
                    half_xy_z: env.cfg.part_half_clearance_xy_z(p_proto.mesh.volume_mm3),
                });
            }
        }

        'fallback_orient: for (orient_idx, entry) in catalog.iter().enumerate() {
            if should_stop(cancel, stop_and_apply) || deadline_hit(env.stage1_deadline) {
                stopped = true;
                break;
            }
            if deadline_hit(item_deadline) {
                timed_out = true;
                break;
            }
            let s_lo = entry.tight_solid[0];
            let s_hi = entry.tight_solid[1];
            let rot = if eff_fixed_rot {
                [
                    [inst.transform[0][0], inst.transform[0][1], inst.transform[0][2]],
                    [inst.transform[1][0], inst.transform[1][1], inst.transform[1][2]],
                    [inst.transform[2][0], inst.transform[2][1], inst.transform[2][2]],
                ]
            } else {
                entry.rotation
            };
            let local_rot_wb = entry.local_rot_wb;
            let part_dx = local_rot_wb[1][0] - local_rot_wb[0][0];
            let part_dy = local_rot_wb[1][1] - local_rot_wb[0][1];
            let part_dz = local_rot_wb[1][2] - local_rot_wb[0][2];
            if part_dx > env.tray_max[0] - env.tray_min[0] + BEPS
                || part_dy > env.tray_max[1] - env.tray_min[1] + BEPS
                || part_dz > env.tray_max[2] - env.tray_min[2] + BEPS
            {
                continue;
            }
            let oz_min = (env.tray_pad[2] as isize - s_lo[2] as isize).max(0) as usize;
            let oz_max = (env.tray_pad[2] + env.usable_nz)
                .saturating_sub(s_hi[2])
                .min(env.tray_nz.saturating_sub(entry.clearance_mask.nz));
            if oz_min > oz_max {
                continue;
            }
            let nx_steps = (((env.tray_max[0] - part_dx - env.tray_min[0]).max(0.0)) / step).floor() as usize;
            let ny_steps = (((env.tray_max[1] - part_dy - env.tray_min[1]).max(0.0)) / step).floor() as usize;

            for oz in oz_min..=oz_max {
                if should_stop(cancel, stop_and_apply) || deadline_hit(env.stage1_deadline) {
                    stopped = true;
                    break 'fallback_orient;
                }
                if deadline_hit(item_deadline) {
                    timed_out = true;
                    break 'fallback_orient;
                }
                let mut tz = env.tray_world_origin[2] + (oz as f32) * env.pitch - entry.grid_origin_mm[2];
                let min_wz = tz + local_rot_wb[0][2];
                if min_wz < env.tray_min[2] {
                    tz += env.tray_min[2] - min_wz;
                }
                if tz + local_rot_wb[1][2] > env.tray_max[2] + BEPS {
                    break;
                }
                for iy in 0..=ny_steps {
                    if should_stop(cancel, stop_and_apply) || deadline_hit(env.stage1_deadline) {
                        stopped = true;
                        break 'fallback_orient;
                    }
                    if deadline_hit(item_deadline) {
                        timed_out = true;
                        break 'fallback_orient;
                    }
                    let wy0 = env.tray_min[1] + (iy as f32) * step;
                    let ty = wy0 - local_rot_wb[0][1];
                    if ty + local_rot_wb[1][1] > env.tray_max[1] + BEPS {
                        continue;
                    }
                    for ix in 0..=nx_steps {
                        if ix & 15 == 0 {
                            if should_stop(cancel, stop_and_apply) || deadline_hit(env.stage1_deadline) {
                                stopped = true;
                                break 'fallback_orient;
                            }
                            if deadline_hit(item_deadline) {
                                timed_out = true;
                                break 'fallback_orient;
                            }
                        }
                        let wx0 = env.tray_min[0] + (ix as f32) * step;
                        let tx = wx0 - local_rot_wb[0][0];
                        if tx + local_rot_wb[1][0] > env.tray_max[0] + BEPS {
                            continue;
                        }
                        candidates_tested += 1;
                        let wb = [
                            [
                                tx + local_rot_wb[0][0],
                                ty + local_rot_wb[0][1],
                                tz + local_rot_wb[0][2],
                            ],
                            [
                                tx + local_rot_wb[1][0],
                                ty + local_rot_wb[1][1],
                                tz + local_rot_wb[1][2],
                            ],
                        ];
                        let tf = [
                            [rot[0][0], rot[0][1], rot[0][2], tx],
                            [rot[1][0], rot[1][1], rot[1][2], ty],
                            [rot[2][0], rot[2][1], rot[2][2], tz],
                        ];
                        if let Some((nbz_mesh, nbz_bvh, nbz_tf, nbz_wb, nbz_cl)) = env.nbz_exact {
                            collision_checks += 1;
                            if nbz_violated(&proto.mesh, &bvh, &tf, wb, nbz_mesh, nbz_bvh, nbz_tf, *nbz_wb, *nbz_cl) {
                                continue;
                            }
                        }
                        let mut collides = false;
                        for obs in &all_obstacles {
                            collision_checks += 1;
                            if pair_violates_clearance(
                                &proto.mesh,
                                &bvh,
                                &tf,
                                wb,
                                half_a,
                                &obs.mesh,
                                &obs.bvh,
                                &obs.transform,
                                obs.world_bounds,
                                obs.half_xy_z,
                            ) {
                                collides = true;
                                break;
                            }
                        }
                        if collides {
                            continue;
                        }
                        let fx = (tx + entry.grid_origin_mm[0] - env.tray_world_origin[0]) / env.pitch;
                        let fy = (ty + entry.grid_origin_mm[1] - env.tray_world_origin[1]) / env.pitch;
                        let max_ox = env.tray_nx.saturating_sub(entry.clearance_mask.nx);
                        let max_oy = env.tray_ny.saturating_sub(entry.clearance_mask.ny);
                        let ox_lo = (fx.floor().max(0.0) as usize).min(max_ox);
                        let ox_hi = (fx.ceil().max(0.0) as usize).min(max_ox);
                        let oy_lo = (fy.floor().max(0.0) as usize).min(max_oy);
                        let oy_hi = (fy.ceil().max(0.0) as usize).min(max_oy);
                        let ox = (fx.round().max(0.0) as usize).min(max_ox);
                        let oy = (fy.round().max(0.0) as usize).min(max_oy);
                        if env.cfg.prevent_interlocking {
                            collision_checks += 1;
                            if !can_candidate_peel_with_cluster(
                                tray_solid_ref,
                                &entry.solid_mask,
                                &entry.sparse_solid,
                                [s_lo, s_hi],
                                [ox, oy, oz],
                                placed_tray_solids_ref,
                                &env.interlock_cfg,
                                env.cfg.max_memory_bytes,
                                cancel,
                            )
                            .unwrap_or(false)
                            {
                                interlock_rejections += 1;
                                continue;
                            }
                        }
                        let solid_aabb = [
                            [ox_lo + s_lo[0], oy_lo + s_lo[1], oz + s_lo[2]],
                            [ox_hi + s_hi[0], oy_hi + s_hi[1], oz + s_hi[2]],
                        ];
                        best = Some(BestCand {
                            z_top: oz + s_hi[2],
                            orient_idx,
                            origin: [ox_lo, oy_lo, oz],
                            stamp_hi_xy: [ox_hi, oy_hi],
                            from_fallback: true,
                            tf,
                            wb,
                            solid_aabb,
                        });
                        break 'fallback_orient;
                    }
                }
            }
        }
    }

    if let Some(winner) = best {
        let entry = &catalog[winner.orient_idx];
        let [ox, oy, oz] = winner.origin;
        if !winner.from_fallback {
            let floor_entry = oz_floor_cache
                .entry((item.catalog_key, winner.orient_idx))
                .or_insert(0);
            *floor_entry = (*floor_entry).max(oz);
        }
        // For half-voxel fallback placements, stamp all integer corners touched by the shifted
        // footprint so the voxel grid stays conservative relative to `winner.tf`.
        for sy in oy..=winner.stamp_hi_xy[1] {
            for sx in ox..=winner.stamp_hi_xy[0] {
                tray_clearance.stamp_at(&entry.clearance_mask, sx, sy, oz);
                coarse_tray.update_from_stamp(tray_clearance, &entry.clearance_mask, sx, sy, oz);
                tray_solid.stamp_at(&entry.solid_mask, sx, sy, oz);
            }
        }
        placed_tray_solids.push(TraySolidPart {
            solid: Arc::clone(&entry.solid_mask),
            sparse: Arc::clone(&entry.sparse_solid),
            origin: [ox as isize, oy as isize, oz as isize],
            tight: entry.tight_solid,
            world_aabb: winner.solid_aabb,
        });
        placed.push(PlacedNeighbor {
            inst_id: inst.id,
            transform: winner.tf,
        });
        PlaceItemOutcome {
            placed: Some((winner.tf, winner.wb, winner.orient_idx)),
            interlock_rejections,
            stopped,
            timed_out: false,
            orientation_count,
            candidates_tested,
            collision_checks,
        }
    } else {
        PlaceItemOutcome {
            placed: None,
            interlock_rejections,
            stopped,
            timed_out,
            orientation_count,
            candidates_tested,
            collision_checks,
        }
    }
}

/// Run 3D auto-nesting with cooperative cancellation, early stop-and-apply, and live progress updates.
pub fn nest_3d_with_callbacks(
    job: &mut BuildJob,
    cfg: &Nest3dConfig,
    selected: Option<&HashSet<InstanceId>>,
    cancel: Option<&AtomicBool>,
    stop_and_apply: Option<&AtomicBool>,
    progress: Option<&(dyn Fn(Nest3dProgress) + Sync)>,
) -> Result<Nest3dResult> {
    if let Some(mut proxy) = crate::model::RigidGroupProxyJob::build(job, cfg.selected_only, selected)
    {
        let proxy_sel = proxy.proxy_selected.as_ref();
        let proxy_map = &proxy.map;
        let orig_snapshot = &*job;
        let mapped_cb = |mut prog: Nest3dProgress| {
            if let Some(cb) = progress {
                if let Some(live) = prog.live_transforms.as_ref() {
                    prog.live_transforms = Some(proxy_map.map_live_transforms(orig_snapshot, live));
                }
                cb(prog);
            }
        };
        let mapped_progress: Option<&(dyn Fn(Nest3dProgress) + Sync)> =
            progress.map(|_| &mapped_cb as &(dyn Fn(Nest3dProgress) + Sync));
        let mut res = nest_3d_with_callbacks(
            &mut proxy.proxy_job,
            cfg,
            proxy_sel,
            cancel,
            stop_and_apply,
            mapped_progress,
        )?;
        let (placed_extra, overflow_extra) =
            proxy_map.apply_back(&proxy.proxy_job, job, instance_inside_raw_machine);
        res.placed_count += placed_extra;
        res.overflow_count += overflow_extra;
        res.max_z_mm = job.max_z_mm();
        res.packing_density_pct = job.packing_density_pct();
        return Ok(res);
    }

    let t0 = Instant::now();
    let scope = partition_instances(job, cfg, selected);
    let fixed_count = scope.fixed_indices.len();

    #[allow(clippy::too_many_arguments)]
    let emit_full = |phase: Nest3dPhase,
                     label: String,
                     done: usize,
                     total: usize,
                     best_max_z_mm: f32,
                     best_density_pct: f64,
                     best_placed: usize,
                     best_overflow: usize,
                     generation: usize,
                     live_transforms: Option<Vec<(InstanceId, Transform3x4)>>,
                     catalog_snapshot: Option<Vec<Nest3dCatalogProfile>>,
                     latest_instance_profile: Option<Nest3dInstanceProfile>| {
        if let Some(cb) = progress {
            cb(Nest3dProgress {
                phase,
                label,
                done,
                total,
                best_max_z_mm,
                best_density_pct,
                best_placed,
                best_overflow,
                generation,
                elapsed_ms: t0.elapsed().as_millis() as u64,
                live_transforms,
                catalog_snapshot,
                latest_instance_profile,
            });
        }
    };

    #[allow(clippy::too_many_arguments)]
    let emit = |phase: Nest3dPhase,
                label: String,
                done: usize,
                total: usize,
                best_max_z_mm: f32,
                best_density_pct: f64,
                best_placed: usize,
                best_overflow: usize,
                generation: usize,
                live_transforms: Option<Vec<(InstanceId, Transform3x4)>>| {
        emit_full(
            phase,
            label,
            done,
            total,
            best_max_z_mm,
            best_density_pct,
            best_placed,
            best_overflow,
            generation,
            live_transforms,
            None,
            None,
        );
    };

    if scope.movable_indices.is_empty() {
        let max_z = job.max_z_mm();
        let density = job.packing_density_pct();
        emit(
            Nest3dPhase::Done,
            "Nothing movable to nest".to_owned(),
            1,
            1,
            max_z,
            density,
            0,
            0,
            0,
            None,
        );
        let total_wall_ms = t0.elapsed().as_secs_f64() * 1000.0;
        return Ok(Nest3dResult {
            placed_count: 0,
            overflow_count: 0,
            fixed_count,
            max_z_mm: max_z,
            packing_density_pct: density,
            interlock_rejected_attempts: 0,
            exact_gate_repairs: 0,
            stopped_early: false,
            elapsed_ms: t0.elapsed().as_millis() as u64,
            estimated_peak_bytes: 0,
            profile: Some(Nest3dProfile {
                phases: Nest3dPhaseTimings {
                    total_wall_ms,
                    ..Nest3dPhaseTimings::default()
                },
                catalog_parts: Vec::new(),
                instances: Vec::new(),
            }),
        });
    }

    let est = estimate_nest3d_memory(job, cfg, selected);
    if let Some(limit) = cfg.max_memory_bytes
        && est.total_bytes > limit
    {
        return Err(NestCraftError::InvalidInput(format!(
            "estimated RAM ({:.1} MB) exceeds limit ({:.1} MB) ג€” increase resolution_mm or limit",
            est.total_bytes as f64 / (1024.0 * 1024.0),
            limit as f64 / (1024.0 * 1024.0)
        )));
    }

    let pitch = clamp_finite(cfg.resolution_mm, 2.5, 2.0, 5.0);
    let ([bx0, by0], [bx1, by1]) = job.bed_xy_bounds();
    let wm = clamp_finite(cfg.wall_margin_mm, 0.0, 0.0, 500.0);
    let min_z = clamp_finite(cfg.min_z_mm, 0.0, 0.0, 2000.0);
    let max_z_limit = cfg.effective_max_z(job);
    let tray_min = [bx0 + wm, by0 + wm, min_z];
    let tray_max = [
        (bx1 - wm).max(tray_min[0] + pitch),
        (by1 - wm).max(tray_min[1] + pitch),
        max_z_limit.max(tray_min[2] + pitch),
    ];
    let usable_nx = ((tray_max[0] - tray_min[0]) / pitch + 1e-4).floor().max(1.0) as usize;
    let usable_ny = ((tray_max[1] - tray_min[1]) / pitch + 1e-4).floor().max(1.0) as usize;
    let usable_nz = ((tray_max[2] - tray_min[2]) / pitch + 1e-4).floor().max(1.0) as usize;

    // Collect part prototypes & half-clearances across movable and fixed instances.
    let mut max_half_xy = 0.0_f32;
    let mut max_half_z = 0.0_f32;
    let mut bvh_map: HashMap<PartId, Arc<MeshBvh>> = HashMap::new();

    for &idx in scope.movable_indices.iter().chain(scope.fixed_indices.iter()) {
        let inst = &job.instances[idx];
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let (hx, hz) = cfg.part_half_clearance_xy_z(proto.mesh.volume_mm3);
        max_half_xy = max_half_xy.max(hx);
        max_half_z = max_half_z.max(hz);
        bvh_map
            .entry(proto.id)
            .or_insert_with(|| Arc::new(MeshBvh::build(&proto.mesh)));
    }

    let catalog_specs = collect_catalog_specs(job, cfg, &scope.movable_indices);

    let max_pad_xy = if max_half_xy > 0.0 {
        (max_half_xy / pitch + 0.8660254).ceil() as usize + 3
    } else {
        3
    };
    let max_pad_z = if max_half_z > 0.0 {
        (max_half_z / pitch + 0.8660254).ceil() as usize + 3
    } else {
        3
    };
    let tray_pad = [max_pad_xy, max_pad_xy, max_pad_z];
    let tray_nx = usable_nx + 2 * tray_pad[0];
    let tray_ny = usable_ny + 2 * tray_pad[1];
    let tray_nz = usable_nz + 2 * tray_pad[2];
    let tray_world_origin = [
        tray_min[0] - (tray_pad[0] as f32) * pitch,
        tray_min[1] - (tray_pad[1] as f32) * pitch,
        tray_min[2] - (tray_pad[2] as f32) * pitch,
    ];

    let workers = cfg.cpu_budget.resolve_workers();
    let pool = ThreadPoolBuilder::new().num_threads(workers).build().ok();

    let total_pre = catalog_specs.len().max(1);
    emit(
        Nest3dPhase::Preprocessing,
        format!("Voxelizing 0/{total_pre} parts ({workers} threads)..."),
        0,
        total_pre,
        job.max_z_mm(),
        job.packing_density_pct(),
        0,
        0,
        0,
        None,
    );

    let catalog_t0 = Instant::now();
    let done_pre = AtomicUsize::new(0);
    let build_one_catalog = |(ckey, mesh, rot, eff_c, halves): &(
        CatalogKey,
        Arc<TriMesh>,
        [[f32; 3]; 3],
        RotationConstraint,
        (f32, f32),
    )| -> Result<(CatalogKey, Vec<CachedMaskEntry>, Nest3dCatalogProfile)> {
        if is_cancelled(cancel) {
            return Err(NestCraftError::InvalidInput("3D nesting cancelled".to_owned()));
        }
        let cat_item_t0 = Instant::now();
        let candidates = generate_candidate_rotations(
            mesh,
            *rot,
            *eff_c,
            cfg.xy_rotation_step,
            cfg.z_rotation_step,
            cfg.use_pca_prealign,
        );
        let voxel_cfg = PartVoxelConfig {
            resolution_mm: pitch,
            half_clearance_xy_mm: if halves.0 > 0.0 {
                halves.0 + 0.5160254 * pitch
            } else {
                0.0
            },
            half_clearance_z_mm: if halves.1 > 0.0 {
                halves.1 + 0.5160254 * pitch
            } else {
                0.0
            },
            fill_open_cavities: !cfg.allow_open_cavities,
            coarse_prune_pitch_mm: (pitch * 3.0).clamp(2.5, 5.0),
            max_memory_bytes: cfg.max_memory_bytes,
        };
        let raw_catalog = build_part_orientation_catalog(mesh, &candidates, voxel_cfg, cancel)?;
        let entries = raw_catalog
            .into_iter()
            .filter_map(|orient| {
                let tight_solid = tight_solid_bounds(&orient.solid_mask)?;
                let r = orient.rotation;
                let zero_tf = [
                    [r[0][0], r[0][1], r[0][2], 0.0],
                    [r[1][0], r[1][1], r[1][2], 0.0],
                    [r[2][0], r[2][1], r[2][2], 0.0],
                ];
                let local_rot_wb = aabb_of_rotated_mesh(mesh, &zero_tf);
                let sparse_clearance = SparseBitMask::from_grid(&orient.clearance_mask);
                let coarse_footprint =
                    build_coarse_footprint(&orient.clearance_mask, cfg.max_memory_bytes).ok()?;
                let probe_voxel = find_probe_voxel(&orient.clearance_mask, tight_solid);
                let sparse_solid = Arc::new(SparsePartWords::from_grid(&orient.solid_mask));
                let solid_mask = Arc::new(orient.solid_mask);
                Some(CachedMaskEntry {
                    rotation: orient.rotation,
                    grid_origin_mm: orient.grid_origin_mm,
                    rotated_dims_mm: orient.rotated_dims_mm,
                    solid_mask,
                    sparse_solid,
                    clearance_mask: orient.clearance_mask,
                    tight_solid,
                    local_rot_wb,
                    sparse_clearance,
                    coarse_footprint,
                    probe_voxel,
                })
            })
            .collect::<Vec<_>>();
        let catalog_work_ms = cat_item_t0.elapsed().as_secs_f64() * 1000.0;
        let voxel_count = entries
            .first()
            .map_or(0, |e| e.solid_mask.count_ones());
        let cat_prof = Nest3dCatalogProfile {
            part_id: ckey.0,
            orientation_count: entries.len(),
            voxel_count,
            catalog_work_ms,
        };
        let d = done_pre.fetch_add(1, Ordering::Relaxed) + 1;
        emit(
            Nest3dPhase::Preprocessing,
            format!("Voxelizing {d}/{total_pre} parts..."),
            d,
            total_pre,
            0.0,
            0.0,
            0,
            0,
            0,
            None,
        );
        Ok((*ckey, entries, cat_prof))
    };

    let catalog_vec: Vec<(CatalogKey, Vec<CachedMaskEntry>, Nest3dCatalogProfile)> =
        if let Some(ref p) = pool {
            p.install(|| catalog_specs.par_iter().map(build_one_catalog).collect::<Result<Vec<_>>>())?
        } else {
            catalog_specs
                .iter()
                .map(build_one_catalog)
                .collect::<Result<Vec<_>>>()?
        };
    let catalog_wall_ms = catalog_t0.elapsed().as_secs_f64() * 1000.0;

    if is_cancelled(cancel) {
        return Err(NestCraftError::InvalidInput("3D nesting cancelled".to_owned()));
    }

    let mut catalogs: HashMap<CatalogKey, Vec<CachedMaskEntry>> =
        HashMap::with_capacity(catalog_vec.len());
    let mut catalog_by_part: HashMap<PartId, Nest3dCatalogProfile> = HashMap::new();
    for (ckey, entries, prof) in catalog_vec {
        catalogs.insert(ckey, entries);
        catalog_by_part
            .entry(prof.part_id)
            .and_modify(|existing| {
                existing.orientation_count += prof.orientation_count;
                existing.voxel_count = existing.voxel_count.max(prof.voxel_count);
                existing.catalog_work_ms += prof.catalog_work_ms;
            })
            .or_insert(prof);
    }
    let mut catalog_parts: Vec<Nest3dCatalogProfile> = catalog_by_part.into_values().collect();
    catalog_parts.sort_by_key(|p| p.part_id.0);

    emit_full(
        Nest3dPhase::Preprocessing,
        format!("Catalog complete ({} unique parts)", catalog_parts.len()),
        total_pre,
        total_pre,
        job.max_z_mm(),
        job.packing_density_pct(),
        0,
        0,
        0,
        None,
        Some(catalog_parts.clone()),
        None,
    );

    // Build reusable base tray stamped with all static obstacles (fixed instances + NoBuildZone).
    let mut base_tray_clearance = BitGrid3D::new(tray_nx, tray_ny, tray_nz, cfg.max_memory_bytes)?;
    let mut base_coarse_tray = CoarseGrid3D::new(tray_nx, tray_ny, tray_nz, cfg.max_memory_bytes)?;
    let mut base_tray_solid = BitGrid3D::new(tray_nx, tray_ny, tray_nz, cfg.max_memory_bytes)?;
    let mut fixed_obstacles = Vec::with_capacity(scope.fixed_indices.len());
    let mut fixed_tray_solids: Vec<TraySolidPart> = Vec::with_capacity(scope.fixed_indices.len());

    // Deduplicate and parallelize fixed-obstacle voxelization + EDT dilation.
    type FixedProtoKey = (PartId, [u32; 9], u32, u32);
    struct FixedMaskData {
        solid: Arc<BitGrid3D>,
        sparse_solid: Arc<SparsePartWords>,
        clear: BitGrid3D,
        origin_mm: [f32; 3],
        tight: Option<VoxelAabb>,
    }
    let mut fixed_proto_specs: Vec<(FixedProtoKey, Arc<TriMesh>, [[f32; 3]; 3], (f32, f32))> =
        Vec::new();
    let mut seen_fixed_protos: HashSet<FixedProtoKey> = HashSet::new();
    for &idx in &scope.fixed_indices {
        let inst = &job.instances[idx];
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let rot = rotation_from_transform(&inst.transform);
        let (hx, hz) = cfg.part_half_clearance_xy_z(proto.mesh.volume_mm3);
        let fkey: FixedProtoKey = (proto.id, rot_bits_key(&rot), hx.to_bits(), hz.to_bits());
        if seen_fixed_protos.insert(fkey) {
            fixed_proto_specs.push((fkey, Arc::clone(&proto.mesh), rot, (hx, hz)));
        }
    }

    let build_one_fixed = |edt_scratch: &mut EdtScratch,
                           (fkey, mesh, rot, (hx, hz)): &(
        FixedProtoKey,
        Arc<TriMesh>,
        [[f32; 3]; 3],
        (f32, f32),
    )|
     -> Result<(FixedProtoKey, FixedMaskData)> {
        if is_cancelled(cancel) {
            return Err(NestCraftError::InvalidInput("3D nesting cancelled".to_owned()));
        }
        let rxy_vox = if *hx > 0.0 { *hx / pitch + 0.8660254 } else { 0.0 };
        let rz_vox = if *hz > 0.0 { *hz / pitch + 0.8660254 } else { 0.0 };
        let pad_f = [rxy_vox.ceil() as usize, rxy_vox.ceil() as usize, rz_vox.ceil() as usize];
        let (solid, origin_mm, _) =
            voxelize_mesh_flood_fill(mesh, rot, pitch, pad_f, false, cfg.max_memory_bytes, cancel)?;
        let clear = dilate_clearance_mask(
            &solid,
            rxy_vox,
            rz_vox,
            edt_scratch,
            cfg.max_memory_bytes,
            cancel,
        )?;
        let tight = tight_solid_bounds(&solid);
        let sparse_solid = Arc::new(SparsePartWords::from_grid(&solid));
        Ok((
            *fkey,
            FixedMaskData {
                solid: Arc::new(solid),
                sparse_solid,
                clear,
                origin_mm,
                tight,
            },
        ))
    };

    let fixed_mask_vec: Vec<(FixedProtoKey, FixedMaskData)> = if fixed_proto_specs.len() > 1
        && let Some(ref p) = pool
    {
        p.install(|| {
            fixed_proto_specs
                .par_iter()
                .map_init(EdtScratch::default, build_one_fixed)
                .collect::<Result<Vec<_>>>()
        })?
    } else {
        let mut local_edt = EdtScratch::default();
        fixed_proto_specs
            .iter()
            .map(|spec| build_one_fixed(&mut local_edt, spec))
            .collect::<Result<Vec<_>>>()?
    };
    let fixed_mask_map: HashMap<FixedProtoKey, FixedMaskData> = fixed_mask_vec.into_iter().collect();

    for &idx in &scope.fixed_indices {
        if is_cancelled(cancel) {
            return Err(NestCraftError::InvalidInput("3D nesting cancelled".to_owned()));
        }
        let inst = &job.instances[idx];
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let bvh = bvh_map
            .get(&proto.id)
            .cloned()
            .unwrap_or_else(|| Arc::new(MeshBvh::build(&proto.mesh)));
        let rot = rotation_from_transform(&inst.transform);
        let (hx, hz) = cfg.part_half_clearance_xy_z(proto.mesh.volume_mm3);
        let fkey: FixedProtoKey = (proto.id, rot_bits_key(&rot), hx.to_bits(), hz.to_bits());
        if let Some(fmask) = fixed_mask_map.get(&fkey) {
            let ox = ((inst.transform[0][3] + fmask.origin_mm[0] - tray_world_origin[0]) / pitch).round() as isize;
            let oy = ((inst.transform[1][3] + fmask.origin_mm[1] - tray_world_origin[1]) / pitch).round() as isize;
            let oz = ((inst.transform[2][3] + fmask.origin_mm[2] - tray_world_origin[2]) / pitch).round() as isize;

            base_tray_solid.stamp_at_signed(&fmask.solid, ox, oy, oz);
            base_tray_clearance.stamp_at_signed(&fmask.clear, ox, oy, oz);
            base_coarse_tray.update_from_stamp_signed(&base_tray_clearance, &fmask.clear, ox, oy, oz);

            if let Some(tight) = fmask.tight {
                let clipped_lo = [
                    (ox + tight[0][0] as isize).clamp(0, tray_nx as isize) as usize,
                    (oy + tight[0][1] as isize).clamp(0, tray_ny as isize) as usize,
                    (oz + tight[0][2] as isize).clamp(0, tray_nz as isize) as usize,
                ];
                let clipped_hi = [
                    (ox + tight[1][0] as isize).clamp(0, tray_nx as isize) as usize,
                    (oy + tight[1][1] as isize).clamp(0, tray_ny as isize) as usize,
                    (oz + tight[1][2] as isize).clamp(0, tray_nz as isize) as usize,
                ];
                if clipped_lo[0] < clipped_hi[0]
                    && clipped_lo[1] < clipped_hi[1]
                    && clipped_lo[2] < clipped_hi[2]
                {
                    fixed_tray_solids.push(TraySolidPart {
                        solid: Arc::clone(&fmask.solid),
                        sparse: Arc::clone(&fmask.sparse_solid),
                        origin: [ox, oy, oz],
                        tight,
                        world_aabb: [clipped_lo, clipped_hi],
                    });
                }
            }
        }
        fixed_obstacles.push(FixedObstacle {
            mesh: Arc::clone(&proto.mesh),
            bvh,
            transform: inst.transform,
            world_bounds: inst.mesh_world_bounds(&proto.mesh),
            half_xy_z: (hx, hz),
        });
    }
    drop(fixed_mask_map);
    fixed_obstacles.sort_by(|a, b| a.world_bounds[0][0].total_cmp(&b.world_bounds[0][0]));
    let mut edt_scratch = EdtScratch::default();

    let nbz_exact: Option<(Arc<TriMesh>, Arc<MeshBvh>, Transform3x4, Aabb, f32)> =
        if cfg.avoid_no_build_zone
            && let Some(zone) = &job.no_build_zone
            && zone.enabled
        {
            let nbz_tf = zone.transform();
            let nbz_rot = rotation_from_transform(&nbz_tf);
            let nbz_bvh = Arc::new(MeshBvh::build(&zone.mesh));
            let nbz_rad_xy = (zone.clearance_mm.max(0.0) + max_half_xy) / pitch + 0.5;
            let nbz_rad_z = (zone.clearance_mm.max(0.0) + max_half_z) / pitch + 0.5;
            let pad_n = [
                nbz_rad_xy.ceil() as usize,
                nbz_rad_xy.ceil() as usize,
                nbz_rad_z.ceil() as usize,
            ];
            let (solid_n, origin_n, _) = voxelize_mesh_flood_fill(
                &zone.mesh,
                &nbz_rot,
                pitch,
                pad_n,
                true,
                cfg.max_memory_bytes,
                cancel,
            )?;
            let clear_n = dilate_clearance_mask(
                &solid_n,
                nbz_rad_xy,
                nbz_rad_z,
                &mut edt_scratch,
                cfg.max_memory_bytes,
                cancel,
            )?;
            let ox = ((nbz_tf[0][3] + origin_n[0] - tray_world_origin[0]) / pitch).round() as isize;
            let oy = ((nbz_tf[1][3] + origin_n[1] - tray_world_origin[1]) / pitch).round() as isize;
            let oz = ((nbz_tf[2][3] + origin_n[2] - tray_world_origin[2]) / pitch).round() as isize;
            // No-Build Zone is a keep-out region for placement, NOT a physical printed part:
            // stamp it into `base_tray_clearance` only (never `base_tray_solid`) so it does not
            // falsely block depowdering escape paths during interlocking checks.
            base_tray_clearance.stamp_at_signed(&clear_n, ox, oy, oz);
            base_coarse_tray.update_from_stamp_signed(&base_tray_clearance, &clear_n, ox, oy, oz);
            Some((
                Arc::clone(&zone.mesh),
                nbz_bvh,
                nbz_tf,
                zone.world_bounds(),
                zone.clearance_mm.max(0.0),
            ))
        } else {
            None
        };
    drop(edt_scratch);

    // Precompute ordering keys for the 6 deterministic constructive portfolios.
    let mut base_items = Vec::with_capacity(scope.movable_indices.len());
    for &idx in &scope.movable_indices {
        let inst = &job.instances[idx];
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let eff_c = cfg.effective_constraint(inst.constraint);
        let rot = rotation_from_transform(&inst.transform);
        let (catalog_key, _) = catalog_key_and_base_rot(proto.id, rot, eff_c, cfg);
        let dims = proto.mesh.dimensions();
        let bbox_vol = dims[0] * dims[1] * dims[2];
        let max_dim = dims[0].max(dims[1]).max(dims[2]);
        let min_orient_z = catalogs
            .get(&catalog_key)
            .and_then(|cat| cat.first())
            .map_or(dims[2], |e| e.rotated_dims_mm[2]);
        base_items.push(InstanceOrderKey {
            idx,
            id: inst.id,
            vol: proto.mesh.volume_mm3,
            bbox_vol,
            max_dim,
            min_orient_z,
            area: proto.mesh.surface_area_mm2,
            catalog_key,
        });
    }

    let portfolio_count = cfg.effective_blbf_portfolios();
    let mut orderings: Vec<Vec<usize>> = Vec::with_capacity(portfolio_count);
    for kind in 0..portfolio_count {
        let mut perm: Vec<usize> = (0..base_items.len()).collect();
        match kind {
            0 => perm.sort_by(|&a, &b| {
                base_items[b]
                    .vol
                    .total_cmp(&base_items[a].vol)
                    .then_with(|| base_items[a].id.0.cmp(&base_items[b].id.0))
            }),
            1 => perm.sort_by(|&a, &b| {
                base_items[b]
                    .bbox_vol
                    .total_cmp(&base_items[a].bbox_vol)
                    .then_with(|| base_items[a].id.0.cmp(&base_items[b].id.0))
            }),
            2 => perm.sort_by(|&a, &b| {
                base_items[b]
                    .max_dim
                    .total_cmp(&base_items[a].max_dim)
                    .then_with(|| base_items[a].id.0.cmp(&base_items[b].id.0))
            }),
            3 => perm.sort_by(|&a, &b| {
                base_items[b]
                    .min_orient_z
                    .total_cmp(&base_items[a].min_orient_z)
                    .then_with(|| base_items[a].id.0.cmp(&base_items[b].id.0))
            }),
            4 => perm.sort_by(|&a, &b| {
                base_items[b]
                    .area
                    .total_cmp(&base_items[a].area)
                    .then_with(|| base_items[a].id.0.cmp(&base_items[b].id.0))
            }),
            _ => {
                // Alternating largest/smallest interleaving helps small parts fill gaps inside big ones.
                perm.sort_by(|&a, &b| {
                    base_items[b]
                        .vol
                        .total_cmp(&base_items[a].vol)
                        .then_with(|| base_items[a].id.0.cmp(&base_items[b].id.0))
                });
                let mut interleaved = Vec::with_capacity(perm.len());
                let mut lo = 0_usize;
                let mut hi = perm.len();
                let mut take_front = true;
                while lo < hi {
                    if take_front {
                        interleaved.push(perm[lo]);
                        lo += 1;
                    } else {
                        hi -= 1;
                        interleaved.push(perm[hi]);
                    }
                    take_front = !take_front;
                }
                perm = interleaved;
            }
        }
        orderings.push(perm);
    }

    let bed_vol_xy = f64::from((bx1 - bx0).max(1.0)) * f64::from((by1 - by0).max(1.0));
    let fixed_vol_mm3: f64 = scope
        .fixed_indices
        .iter()
        .filter_map(|&idx| job.part(job.instances[idx].part_id).map(|p| p.mesh.volume_mm3))
        .sum();
    let fixed_max_z: f32 = fixed_obstacles
        .iter()
        .map(|f| f.world_bounds[1][2])
        .fold(0.0_f32, f32::max);

    let stage1_deadline = if cfg.time_limit_secs.is_finite() && cfg.time_limit_secs > 0.0 {
        let secs = clamp_finite(cfg.time_limit_secs, 20.0, 0.5, 3600.0);
        Some(t0 + Duration::from_secs_f32(secs))
    } else {
        None
    };
    let part_time_limit = if cfg.part_time_limit_secs.is_finite() && cfg.part_time_limit_secs > 0.0 {
        Some(Duration::from_secs_f32(cfg.part_time_limit_secs.min(3600.0)))
    } else {
        None
    };

    let env = PlacementEnv {
        job,
        cfg,
        base_items: &base_items,
        catalogs: &catalogs,
        bvh_map: &bvh_map,
        fixed_obstacles: &fixed_obstacles,
        fixed_tray_solids: &fixed_tray_solids,
        nbz_exact: &nbz_exact,
        interlock_cfg: InterlockConfig {
            max_bfs_states: 1024,
            use_diagonals: true,
        },
        stage1_deadline,
        part_time_limit,
        tray_world_origin,
        tray_min,
        tray_max,
        usable_nx,
        usable_ny,
        usable_nz,
        tray_nx,
        tray_ny,
        tray_nz,
        tray_pad,
        pitch,
    };

    let total_stage1_steps = (portfolio_count * base_items.len()).max(1);
    let portfolio_noun = if portfolio_count == 1 {
        "portfolio"
    } else {
        "portfolios"
    };
    emit(
        Nest3dPhase::Constructive,
        format!("Running {portfolio_count} 3D BLBF {portfolio_noun}..."),
        0,
        total_stage1_steps,
        job.max_z_mm(),
        job.packing_density_pct(),
        0,
        base_items.len(),
        0,
        None,
    );

    struct Stage1Incumbent {
        has_complete: bool,
        overflow_count: usize,
        max_z_mm: f32,
        total_placed_vol_mm3: f64,
        density_pct: f64,
        placed_count: usize,
        last_preview_ms: u64,
    }

    let stage1_incumbent = Mutex::new(Stage1Incumbent {
        has_complete: false,
        overflow_count: usize::MAX,
        max_z_mm: f32::INFINITY,
        total_placed_vol_mm3: 0.0,
        density_pct: 0.0,
        placed_count: 0,
        last_preview_ms: 0,
    });
    let stage1_steps_done = AtomicUsize::new(0);
    let done_portfolios = AtomicUsize::new(0);

    let run_portfolio = |(portfolio_idx, perm): (usize, &Vec<usize>)| -> Result<PortfolioOutcome> {
        let mut tray_clearance = base_tray_clearance.clone();
        let mut coarse_tray = base_coarse_tray.clone();
        let mut tray_solid = base_tray_solid.clone();
        let mut placed: Vec<PlacedNeighbor> = Vec::with_capacity(perm.len());
        let mut placed_tray_solids = env.fixed_tray_solids.to_vec();

        let mut transforms_out: Vec<(usize, Transform3x4)> = Vec::with_capacity(perm.len());
        let mut overflow_items: Vec<usize> = Vec::new();
        let mut instance_profiles: Vec<Nest3dInstanceProfile> = Vec::with_capacity(perm.len());
        let mut max_z_mm = fixed_max_z;
        let mut total_placed_vol_mm3 = fixed_vol_mm3;
        let mut interlock_rejections = 0_usize;
        let mut stopped = false;
        let mut oz_floor_cache: HashMap<(CatalogKey, usize), usize> = HashMap::new();

        for (step_idx, &item_pos) in perm.iter().enumerate() {
            let done_now = stage1_steps_done.fetch_add(1, Ordering::Relaxed) + 1;
            if should_stop(cancel, stop_and_apply)
                || env.stage1_deadline.is_some_and(|d| Instant::now() >= d)
            {
                stopped = true;
                overflow_items.extend_from_slice(&perm[step_idx..]);
                break;
            }
            let item_pool = if portfolio_count == 1 {
                pool.as_ref()
            } else {
                None
            };
            let inst_t0 = Instant::now();
            let outcome = place_single_item(
                &env,
                item_pos,
                &mut tray_clearance,
                &mut coarse_tray,
                &mut tray_solid,
                &mut placed,
                &mut placed_tray_solids,
                &mut oz_floor_cache,
                item_pool,
                cancel,
                stop_and_apply,
            );
            let placement_ms = inst_t0.elapsed().as_secs_f64() * 1000.0;
            interlock_rejections += outcome.interlock_rejections;
            let is_placed = outcome.placed.is_some();
            let inst_profile = Nest3dInstanceProfile {
                part_id: base_items[item_pos].catalog_key.0,
                instance_id: base_items[item_pos].id,
                orientation_count: outcome.orientation_count,
                candidates_tested: outcome.candidates_tested,
                collision_checks: outcome.collision_checks,
                placement_ms,
                placed: is_placed,
            };
            instance_profiles.push(inst_profile.clone());

            if let Some((tf, wb, _chosen_orient)) = outcome.placed {
                max_z_mm = max_z_mm.max(wb[1][2]);
                total_placed_vol_mm3 += base_items[item_pos].vol;
                transforms_out.push((base_items[item_pos].idx, tf));
            } else {
                overflow_items.push(item_pos);
            }

            if portfolio_idx == 0 {
                let now_ms = t0.elapsed().as_millis() as u64;
                let mut should_stream = false;
                if is_placed
                    && let Ok(mut guard) = stage1_incumbent.lock()
                    && !guard.has_complete
                    && (step_idx == 0
                        || step_idx + 1 == perm.len()
                        || now_ms.saturating_sub(guard.last_preview_ms) >= 120)
                {
                    guard.last_preview_ms = now_ms;
                    should_stream = true;
                }
                let live = if should_stream {
                    Some(
                        placed
                            .iter()
                            .map(|pl| (pl.inst_id, pl.transform))
                            .collect::<Vec<_>>(),
                    )
                } else {
                    None
                };
                let density_so_far = if max_z_mm > 1e-4 {
                    (total_placed_vol_mm3 / (bed_vol_xy * f64::from(max_z_mm))) * 100.0
                } else {
                    0.0
                };
                let label = if outcome.timed_out {
                    format!(
                        "Constructive BLBF ({}/{}): part #{} timed out, set aside",
                        step_idx + 1,
                        perm.len(),
                        base_items[item_pos].id.0
                    )
                } else {
                    format!("Constructive BLBF ({}/{})...", step_idx + 1, perm.len())
                };
                emit_full(
                    Nest3dPhase::Constructive,
                    label,
                    done_now.min(total_stage1_steps),
                    total_stage1_steps,
                    max_z_mm,
                    density_so_far,
                    placed.len(),
                    base_items.len().saturating_sub(placed.len()),
                    0,
                    live,
                    None,
                    Some(inst_profile),
                );
            }

            if outcome.stopped {
                stopped = true;
                overflow_items.extend_from_slice(&perm[(step_idx + 1)..]);
                break;
            }
        }

        let overflow_count = overflow_items.len();
        let placed_count = placed.len();
        if !overflow_items.is_empty() {
            let overflow_inst_indices: Vec<usize> =
                overflow_items.iter().map(|&p| base_items[p].idx).collect();
            let mut tf_map: HashMap<usize, Transform3x4> = transforms_out.iter().copied().collect();
            place_overflow_strip(&overflow_inst_indices, &mut tf_map, job, cfg, bx1, by0, by1);
            for idx in &overflow_inst_indices {
                if let Some(tf) = tf_map.get(idx).copied() {
                    transforms_out.push((*idx, tf));
                }
            }
        }

        let d = done_portfolios.fetch_add(1, Ordering::Relaxed) + 1;
        let density_pct = if max_z_mm > 1e-4 {
            (total_placed_vol_mm3 / (bed_vol_xy * f64::from(max_z_mm))) * 100.0
        } else {
            0.0
        };

        let mut is_new_incumbent = false;
        let mut inc_snapshot = (max_z_mm, density_pct, placed_count, overflow_count);
        if let Ok(mut guard) = stage1_incumbent.lock() {
            let beats = !guard.has_complete
                || (overflow_count < guard.overflow_count)
                || (overflow_count == guard.overflow_count
                    && (max_z_mm + 1e-4 < guard.max_z_mm
                        || ((max_z_mm - guard.max_z_mm).abs() <= 1e-4
                            && total_placed_vol_mm3 > guard.total_placed_vol_mm3)));
            if beats {
                guard.has_complete = true;
                guard.overflow_count = overflow_count;
                guard.max_z_mm = max_z_mm;
                guard.total_placed_vol_mm3 = total_placed_vol_mm3;
                guard.density_pct = density_pct;
                guard.placed_count = placed_count;
                is_new_incumbent = true;
            }
            inc_snapshot = (
                guard.max_z_mm,
                guard.density_pct,
                guard.placed_count,
                guard.overflow_count,
            );
        }

        let live_payload = if is_new_incumbent {
            Some(
                transforms_out
                    .iter()
                    .filter_map(|&(idx, tf)| job.instances.get(idx).map(|inst| (inst.id, tf)))
                    .collect::<Vec<_>>(),
            )
        } else {
            None
        };

        emit(
            Nest3dPhase::Constructive,
            format!("Constructive portfolio {d}/{portfolio_count}..."),
            stage1_steps_done.load(Ordering::Relaxed).min(total_stage1_steps),
            total_stage1_steps,
            inc_snapshot.0,
            inc_snapshot.1,
            inc_snapshot.2,
            inc_snapshot.3,
            0,
            live_payload,
        );

        Ok(PortfolioOutcome {
            transforms: transforms_out,
            placed_count,
            overflow_count,
            max_z_mm,
            total_placed_vol_mm3,
            interlock_rejections,
            stopped_early: stopped,
            instance_profiles,
        })
    };

    let placement_t0 = Instant::now();
    let indexed_orderings: Vec<(usize, &Vec<usize>)> = orderings.iter().enumerate().collect();
    let outcomes: Vec<PortfolioOutcome> = if portfolio_count > 1
        && let Some(ref p) = pool
    {
        p.install(|| indexed_orderings.par_iter().copied().map(run_portfolio).collect::<Result<Vec<_>>>())?
    } else {
        indexed_orderings
            .into_iter()
            .map(run_portfolio)
            .collect::<Result<Vec<_>>>()?
    };
    let placement_wall_ms = placement_t0.elapsed().as_secs_f64() * 1000.0;

    if is_cancelled(cancel) {
        return Err(NestCraftError::InvalidInput("3D nesting cancelled".to_owned()));
    }

    let total_interlock_rejections: usize = outcomes.iter().map(|o| o.interlock_rejections).sum();
    let stage1_stopped = outcomes.iter().any(|o| o.stopped_early);

    let best = outcomes
        .into_iter()
        .min_by(|a, b| {
            a.overflow_count
                .cmp(&b.overflow_count)
                .then_with(|| a.max_z_mm.total_cmp(&b.max_z_mm))
                .then_with(|| b.total_placed_vol_mm3.total_cmp(&a.total_placed_vol_mm3))
        })
        .ok_or_else(|| NestCraftError::InvalidInput("no nesting portfolio completed".to_owned()))?;
    let best_placed_count = best.placed_count;
    let best_overflow_count = best.overflow_count;
    let best_placed_vol_mm3 = best.total_placed_vol_mm3;
    let best_instance_profiles = best.instance_profiles;
    let mut applied_tf: HashMap<usize, Transform3x4> = best.transforms.into_iter().collect();

    // Release voxel structures immediately (staged memory release before Stage 3 / exact gate).
    drop(base_tray_clearance);
    drop(base_coarse_tray);
    drop(base_tray_solid);
    drop(catalogs);

    if is_cancelled(cancel) {
        return Err(NestCraftError::InvalidInput("3D nesting cancelled".to_owned()));
    }

    for (&idx, &tf) in &applied_tf {
        if let Some(inst) = job.instances.get_mut(idx) {
            inst.transform = tf;
        }
    }

    let mut gate_repairs: Vec<usize> = Vec::new();
    let mut overflow_id_set: HashSet<InstanceId> = HashSet::new();
    for &idx in &scope.movable_indices {
        if let Some(inst) = job.instances.get(idx)
            && let Some(proto) = job.part(inst.part_id)
        {
            let wb = inst.mesh_world_bounds(&proto.mesh);
            if wb[0][0] > bx1 + 5.0 {
                overflow_id_set.insert(inst.id);
            }
        }
    }

    // Stage 3: Physics Gravity Compaction (Rapier3D + V-HACD), excluding overflow strip instances.
    let mut stage3_stopped_early = false;
    let mut compaction_wall_ms = 0.0_f64;
    if cfg.gravity_settle_after && !is_cancelled(cancel) && !is_cancelled(stop_and_apply) {
        let compaction_t0 = Instant::now();
        let placed_before = scope.movable_indices.len().saturating_sub(overflow_id_set.len());
        let overflow_before = overflow_id_set.len();
        emit(
            Nest3dPhase::Compacting,
            "Physics gravity compaction (V-HACD)...".to_owned(),
            0,
            1,
            job.max_z_mm(),
            job.packing_density_pct(),
            placed_before,
            overflow_before,
            0,
            None,
        );
        let pre_density_s3 = job.packing_density_pct();
        let settle_cfg = crate::compact::GravitySettleConfig::from_nest3d(cfg);
        let settle_cb = |sp: crate::compact::GravitySettleProgress| {
            let approx_density = if sp.max_z_mm > 1e-4 {
                (best_placed_vol_mm3 / (bed_vol_xy * f64::from(sp.max_z_mm))) * 100.0
            } else {
                pre_density_s3
            };
            emit(
                Nest3dPhase::Compacting,
                format!("Physics gravity compaction (step {}/{})", sp.step, sp.total_steps),
                sp.step as usize,
                sp.total_steps.max(1) as usize,
                sp.max_z_mm,
                approx_density,
                placed_before,
                overflow_before,
                0,
                sp.preview_transforms,
            );
        };
        let s3 = crate::compact::gravity_settle_with_orientation_freedom(
            job,
            &settle_cfg,
            cfg.effective_orientation_freedom(),
            selected,
            Some(&overflow_id_set),
            cancel,
            stop_and_apply,
            Some(&settle_cb),
        )?;
        stage3_stopped_early = s3.stopped_early;
        for &idx in &scope.movable_indices {
            if let Some(inst) = job.instances.get(idx) {
                applied_tf.insert(idx, inst.transform);
            }
        }
        compaction_wall_ms = compaction_t0.elapsed().as_secs_f64() * 1000.0;
    }

    // Exact Final Gate: single X-axis Sweep-and-Prune exact BVH + NBZ verification pass
    // covering isotropic, anisotropic, and adaptive clearances uniformly.
    let exact_repair_t0 = Instant::now();
    emit(
        Nest3dPhase::Verifying,
        "Running exact final clearance gate...".to_owned(),
        1,
        1,
        job.max_z_mm(),
        job.packing_density_pct(),
        best_placed_count,
        best_overflow_count,
        0,
        None,
    );

    struct GateItem {
        inst_idx: usize,
        inst_id: InstanceId,
        mesh: Arc<TriMesh>,
        bvh: Arc<MeshBvh>,
        transform: Transform3x4,
        wb: Aabb,
        half: (f32, f32),
        max_half: f32,
    }

    let mut gate_items: Vec<GateItem> = Vec::with_capacity(scope.movable_indices.len());
    let mut max_gate_half = 0.0_f32;
    for &idx in &scope.movable_indices {
        let Some(inst) = job.instances.get(idx) else {
            continue;
        };
        if overflow_id_set.contains(&inst.id) {
            continue;
        }
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let bvh = bvh_map
            .get(&proto.id)
            .cloned()
            .unwrap_or_else(|| Arc::new(MeshBvh::build(&proto.mesh)));
        let wb = inst.mesh_world_bounds(&proto.mesh);
        let half = cfg.part_half_clearance_xy_z(proto.mesh.volume_mm3);
        let mh = half.0.max(half.1);
        max_gate_half = max_gate_half.max(mh);
        gate_items.push(GateItem {
            inst_idx: idx,
            inst_id: inst.id,
            mesh: Arc::clone(&proto.mesh),
            bvh,
            transform: inst.transform,
            wb,
            half,
            max_half: mh,
        });
    }
    gate_items.sort_by(|a, b| a.wb[0][0].total_cmp(&b.wb[0][0]));

    let max_fixed_half = fixed_obstacles
        .iter()
        .map(|f| f.half_xy_z.0.max(f.half_xy_z.1))
        .fold(0.0_f32, f32::max);

    for pos_a in 0..gate_items.len() {
        let a = &gate_items[pos_a];
        if overflow_id_set.contains(&a.inst_id) {
            continue;
        }
        let mut bad = false;
        if let Some((ref nbz_mesh, ref nbz_bvh, ref nbz_tf, nbz_wb, nbz_cl)) = nbz_exact
            && nbz_violated(&a.mesh, &a.bvh, &a.transform, a.wb, nbz_mesh, nbz_bvh, nbz_tf, nbz_wb, nbz_cl)
        {
            bad = true;
        }
        if !bad {
            let fx_pad = a.max_half + max_fixed_half + 1e-2;
            let fx_x_lo = a.wb[0][0] - fx_pad;
            let fx_x_hi = a.wb[1][0] + fx_pad;
            for fx in &fixed_obstacles {
                if fx.world_bounds[0][0] > fx_x_hi {
                    break;
                }
                if fx.world_bounds[1][0] < fx_x_lo {
                    continue;
                }
                if pair_violates_clearance(
                    &a.mesh,
                    &a.bvh,
                    &a.transform,
                    a.wb,
                    a.half,
                    &fx.mesh,
                    &fx.bvh,
                    &fx.transform,
                    fx.world_bounds,
                    fx.half_xy_z,
                ) {
                    bad = true;
                    break;
                }
            }
        }
        if !bad {
            let max_req = a.max_half + max_gate_half + 1e-2;
            let x_hi = a.wb[1][0] + max_req;
            for b in &gate_items[(pos_a + 1)..] {
                if b.wb[0][0] > x_hi {
                    break;
                }
                if overflow_id_set.contains(&b.inst_id) {
                    continue;
                }
                if pair_violates_clearance(
                    &a.mesh,
                    &a.bvh,
                    &a.transform,
                    a.wb,
                    a.half,
                    &b.mesh,
                    &b.bvh,
                    &b.transform,
                    b.wb,
                    b.half,
                ) {
                    bad = true;
                    break;
                }
            }
        }
        if bad {
            gate_repairs.push(a.inst_idx);
            overflow_id_set.insert(a.inst_id);
        }
    }

    let exact_gate_repairs = gate_repairs.len();
    if !gate_repairs.is_empty() {
        let all_overflow_indices: Vec<usize> = scope
            .movable_indices
            .iter()
            .copied()
            .filter(|&idx| job.instances.get(idx).is_some_and(|i| overflow_id_set.contains(&i.id)))
            .collect();
        place_overflow_strip(&all_overflow_indices, &mut applied_tf, job, cfg, bx1, by0, by1);
        for &idx in &all_overflow_indices {
            if let (Some(inst), Some(tf)) = (job.instances.get_mut(idx), applied_tf.get(&idx).copied()) {
                inst.transform = tf;
            }
        }
    }
    let exact_repair_wall_ms = exact_repair_t0.elapsed().as_secs_f64() * 1000.0;

    let final_overflow = overflow_id_set.len();
    let final_placed = scope.movable_indices.len().saturating_sub(final_overflow);
    let final_max_z = job.max_z_mm();
    let final_density = job.packing_density_pct();
    let stopped_early = stage1_stopped || stage3_stopped_early || is_cancelled(stop_and_apply);

    emit(
        Nest3dPhase::Done,
        "3D nesting complete".to_owned(),
        1,
        1,
        final_max_z,
        final_density,
        final_placed,
        final_overflow,
        0,
        None,
    );

    let total_wall_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let profile = Nest3dProfile {
        phases: Nest3dPhaseTimings {
            catalog_wall_ms,
            placement_wall_ms,
            compaction_wall_ms,
            exact_repair_wall_ms,
            total_wall_ms,
        },
        catalog_parts,
        instances: best_instance_profiles,
    };

    Ok(Nest3dResult {
        placed_count: final_placed,
        overflow_count: final_overflow,
        fixed_count,
        max_z_mm: final_max_z,
        packing_density_pct: final_density,
        interlock_rejected_attempts: total_interlock_rejections,
        exact_gate_repairs,
        stopped_early,
        elapsed_ms: t0.elapsed().as_millis() as u64,
        estimated_peak_bytes: est.total_bytes,
        profile: Some(profile),
    })
}

#[cfg(test)]
#[path = "tests/nest3d.rs"]
mod tests;
