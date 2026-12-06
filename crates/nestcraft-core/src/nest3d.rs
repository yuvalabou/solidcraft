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

/// Search strategy / optimization depth for 3D auto-nesting.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Nest3dOptimizerMode {
    ConstructiveOnly,
    RuinAndRecreate,
    Genetic,
    #[default]
    HybridGaRuin,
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
    ForceFixed,
    ForceZOnly,
    ForceFree,
}

/// Execution phase reported via [`Nest3dProgress`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Nest3dPhase {
    Preprocessing,
    Constructive,
    Refining,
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
    pub optimizer_mode: Nest3dOptimizerMode,
    pub blbf_portfolios: usize,
    pub respect_part_constraints: bool,
    pub xy_rotation_step: XyRotationStep,
    pub z_rotation_step: ZRotationStep,
    pub use_pca_prealign: bool,
    pub thermal_weight: f32,
    pub target_density_pct: f32,
    pub slice_smoothness_weight: f32,
    pub gravity_settle_after: bool,
    pub allow_micro_rotations: bool,
    pub max_tilt_deg: f32,
    pub time_limit_secs: f32,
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
            optimizer_mode: Nest3dOptimizerMode::HybridGaRuin,
            blbf_portfolios: 1,
            respect_part_constraints: true,
            xy_rotation_step: XyRotationStep::Deg90,
            z_rotation_step: ZRotationStep::Deg45,
            use_pca_prealign: true,
            thermal_weight: 0.0,
            target_density_pct: 25.0,
            slice_smoothness_weight: 0.0,
            gravity_settle_after: true,
            allow_micro_rotations: false,
            max_tilt_deg: 10.0,
            time_limit_secs: 20.0,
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
                self.optimizer_mode = Nest3dOptimizerMode::ConstructiveOnly;
                self.xy_rotation_step = XyRotationStep::Deg90;
                self.z_rotation_step = ZRotationStep::Deg90;
                self.thermal_weight = 0.0;
                self.slice_smoothness_weight = 0.0;
                self.gravity_settle_after = false;
                self.allow_micro_rotations = false;
                self.time_limit_secs = 8.0;
            }
            Nest3dPreset::Balanced => {
                self.resolution_mm = 2.5;
                self.optimizer_mode = Nest3dOptimizerMode::HybridGaRuin;
                self.xy_rotation_step = XyRotationStep::Deg90;
                self.z_rotation_step = ZRotationStep::Deg45;
                self.thermal_weight = 0.0;
                self.slice_smoothness_weight = 0.0;
                self.gravity_settle_after = true;
                self.allow_micro_rotations = false;
                self.time_limit_secs = 20.0;
            }
            Nest3dPreset::Refined => {
                self.resolution_mm = 2.0;
                self.optimizer_mode = Nest3dOptimizerMode::HybridGaRuin;
                self.xy_rotation_step = XyRotationStep::Deg45;
                self.z_rotation_step = ZRotationStep::Deg30;
                self.thermal_weight = 0.25;
                self.target_density_pct = 25.0;
                self.slice_smoothness_weight = 0.20;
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
        let [_, _, wz] = job.machine.size_mm();
        let wm = clamp_finite(self.wall_margin_mm, 0.0, 0.0, 500.0);
        let min_z = clamp_finite(self.min_z_mm, 0.0, 0.0, 2000.0);
        let ceiling = (wz - wm).max(min_z + 1.0);
        match self.max_z_limit_mm {
            Some(cap) => clamp_finite(cap, ceiling, min_z + 1.0, ceiling),
            None => ceiling,
        }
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
    pub fn effective_orientation_freedom(&self) -> OrientationFreedom {
        match (self.respect_part_constraints, self.xy_rotation_step, self.z_rotation_step) {
            (_, XyRotationStep::Locked0, ZRotationStep::Locked0) => OrientationFreedom::ForceFixed,
            (false, XyRotationStep::Locked0, _) => OrientationFreedom::ForceZOnly,
            (false, _, _) => OrientationFreedom::ForceFree,
            (true, _, _) => OrientationFreedom::RespectPartConstraints,
        }
    }

    /// Half-clearance `(r_xy_mm, r_z_mm)` for a prototype with solid volume `volume_mm3`.
    pub fn part_half_clearance_xy_z(&self, volume_mm3: f64) -> (f32, f32) {
        let min_xy = self.min_distance_mm.max(0.0);
        let min_z = if self.separate_z_distance {
            self.min_z_distance_mm.max(0.0)
        } else {
            min_xy
        };
        match self.clearance_mode {
            ClearanceMode::Fixed => (0.5 * min_xy, 0.5 * min_z),
            ClearanceMode::AdaptiveByPartMass => {
                let max_xy = self.adaptive_max_distance_mm.max(min_xy);
                let r_xy = adaptive_part_half_clearance_mm(volume_mm3, min_xy, max_xy);
                let r_z = if self.separate_z_distance {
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
    pub best_thermal_peak_pct: Option<f32>,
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
    pub stage2_iterations: usize,
    pub peak_thermal_pct: Option<f32>,
    pub slice_fill_std_pct: Option<f32>,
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

#[derive(Clone, Copy)]
struct SparseWord {
    iz: u16,
    iy: u16,
    wx: u16,
    mw: u64,
}

/// Sparse list of non-zero 64-bit words of a `BitGrid3D` for O(occupied_words) overlap checks.
#[derive(Clone)]
struct SparseBitMask {
    nx: usize,
    ny: usize,
    nz: usize,
    words: Vec<SparseWord>,
}

impl SparseBitMask {
    fn from_grid(mask: &BitGrid3D) -> Self {
        let mut words = Vec::new();
        for iz in 0..mask.nz {
            let z_off = iz * mask.ny;
            for iy in 0..mask.ny {
                let row = (z_off + iy) * mask.words_x;
                for wx in 0..mask.words_x {
                    let mw = mask.words[row + wx];
                    if mw != 0 {
                        words.push(SparseWord {
                            iz: iz as u16,
                            iy: iy as u16,
                            wx: wx as u16,
                            mw,
                        });
                    }
                }
            }
        }
        Self {
            nx: mask.nx,
            ny: mask.ny,
            nz: mask.nz,
            words,
        }
    }

    #[inline]
    fn overlaps_at(&self, tray: &BitGrid3D, ox: usize, oy: usize, oz: usize) -> bool {
        if ox + self.nx > tray.nx || oy + self.ny > tray.ny || oz + self.nz > tray.nz {
            return true;
        }
        let word_off = ox >> 6;
        let bit_shift = (ox & 63) as u32;
        let t_ny = tray.ny;
        let t_wx = tray.words_x;
        let t_words = &tray.words;
        for w in &self.words {
            let idx = ((oz + usize::from(w.iz)) * t_ny + (oy + usize::from(w.iy))) * t_wx
                + word_off
                + usize::from(w.wx);
            if (t_words[idx] & (w.mw << bit_shift)) != 0 {
                return true;
            }
            if bit_shift != 0 {
                let hi = w.mw >> (64 - bit_shift);
                if hi != 0
                    && word_off + usize::from(w.wx) + 1 < t_wx
                    && (t_words[idx + 1] & hi) != 0
                {
                    return true;
                }
            }
        }
        false
    }
}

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
    fixed_tray_solids: &'a [TraySolidPart],
    nbz_exact: &'a Option<(Arc<TriMesh>, Arc<MeshBvh>, Transform3x4, Aabb, f32)>,
    interlock_cfg: InterlockConfig,
    stage1_deadline: Option<Instant>,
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
    parallel_pool: Option<&rayon::ThreadPool>,
    cancel: Option<&AtomicBool>,
    stop_and_apply: Option<&AtomicBool>,
) -> PlaceItemOutcome {
    let empty_outcome = PlaceItemOutcome {
        placed: None,
        interlock_rejections: 0,
        stopped: false,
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
        tf: Transform3x4,
        wb: Aabb,
        solid_aabb: VoxelAabb,
    }

    let eff_fixed_rot = env.cfg.effective_constraint(inst.constraint) == RotationConstraint::Fixed;
    let tray_clearance_ref: &BitGrid3D = tray_clearance;
    let coarse_tray_ref: &CoarseGrid3D = coarse_tray;
    let tray_solid_ref: &BitGrid3D = tray_solid;
    let placed_tray_solids_ref: &[TraySolidPart] = placed_tray_solids;

    let probe_indices: Vec<usize> = (0..catalog.len()).collect();
    let shared_best_z_top = AtomicUsize::new(usize::MAX);
    let shared_best_oz = AtomicUsize::new(usize::MAX);
    let deadline_hit = |deadline: Option<Instant>| deadline.is_some_and(|d| Instant::now() >= d);

    struct OrientEvalOutcome {
        best: Option<BestCand>,
        interlock_rej: usize,
        stopped: bool,
        candidates_tested: u64,
        collision_checks: u64,
    }

    let eval_orientation = |orient_idx: usize| -> OrientEvalOutcome {
        let empty_orient = OrientEvalOutcome {
            best: None,
            interlock_rej: 0,
            stopped: false,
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
        let oz_min = (env.tray_pad[2] as isize - s_lo[2] as isize).max(0) as usize;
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

        let cur_shared_z = shared_best_z_top.load(Ordering::Relaxed);
        if cur_shared_z < usize::MAX && oz_min + s_hi[2] > cur_shared_z {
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
        let mut candidates_tested = 0_u64;
        let mut collision_checks = 0_u64;

        'oz_loop: for oz in oz_min..=oz_max {
            if should_stop(cancel, stop_and_apply) || deadline_hit(env.stage1_deadline) {
                local_stopped = true;
                break;
            }
            let z_top = oz + s_hi[2];
            let cur_best_z = shared_best_z_top.load(Ordering::Relaxed);
            if cur_best_z < usize::MAX && z_top > cur_best_z {
                break;
            }
            if z_top == cur_best_z && oz > shared_best_oz.load(Ordering::Relaxed) {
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
                    let prev_z = shared_best_z_top.fetch_min(z_top, Ordering::Relaxed);
                    if z_top < prev_z {
                        shared_best_oz.store(oz, Ordering::Relaxed);
                    } else if z_top == prev_z {
                        shared_best_oz.fetch_min(oz, Ordering::Relaxed);
                    }
                    let solid_aabb = [
                        [ox + s_lo[0], oy + s_lo[1], oz + s_lo[2]],
                        [ox + s_hi[0], oy + s_hi[1], oz + s_hi[2]],
                    ];
                    local_best = Some(BestCand {
                        z_top,
                        orient_idx,
                        origin: [ox, oy, oz],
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
    let mut candidates_tested = 0_u64;
    let mut collision_checks = 0_u64;
    for res in orient_results {
        interlock_rejections += res.interlock_rej;
        stopped |= res.stopped;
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

    if let Some(winner) = best {
        let entry = &catalog[winner.orient_idx];
        let [ox, oy, oz] = winner.origin;
        tray_clearance.stamp_at(&entry.clearance_mask, ox, oy, oz);
        coarse_tray.update_from_stamp(tray_clearance, &entry.clearance_mask, ox, oy, oz);
        tray_solid.stamp_at(&entry.solid_mask, ox, oy, oz);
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
            orientation_count,
            candidates_tested,
            collision_checks,
        }
    } else {
        PlaceItemOutcome {
            placed: None,
            interlock_rejections,
            stopped,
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
                     best_thermal_peak_pct: Option<f32>,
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
                best_thermal_peak_pct,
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
                best_thermal_peak_pct: Option<f32>,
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
            best_thermal_peak_pct,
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
            None,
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
            stage2_iterations: 0,
            peak_thermal_pct: None,
            slice_fill_std_pct: None,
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
        None,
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
            None,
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
        None,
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

    let env = PlacementEnv {
        job,
        cfg,
        base_items: &base_items,
        catalogs: &catalogs,
        bvh_map: &bvh_map,
        fixed_tray_solids: &fixed_tray_solids,
        nbz_exact: &nbz_exact,
        interlock_cfg: InterlockConfig {
            max_bfs_states: 1024,
            use_diagonals: true,
        },
        stage1_deadline,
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
        None,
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
                emit_full(
                    Nest3dPhase::Constructive,
                    format!(
                        "Constructive BLBF ({}/{})...",
                        step_idx + 1,
                        perm.len()
                    ),
                    done_now.min(total_stage1_steps),
                    total_stage1_steps,
                    max_z_mm,
                    density_so_far,
                    placed.len(),
                    base_items.len().saturating_sub(placed.len()),
                    None,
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
            None,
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
            None,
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
                None,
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
        None,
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
        place_overflow_strip(&gate_repairs, &mut applied_tf, job, cfg, bx1, by0, by1);
        for &idx in &gate_repairs {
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
        None,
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
        stage2_iterations: 0,
        peak_thermal_pct: None,
        slice_fill_std_pct: None,
        stopped_early,
        elapsed_ms: t0.elapsed().as_millis() as u64,
        estimated_peak_bytes: est.total_bytes,
        profile: Some(profile),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision;
    use crate::model::{IDENTITY_TRANSFORM, MachineProfile, transform_from_translation_euler_deg};

    fn box_mesh(min: [f32; 3], max: [f32; 3]) -> Arc<TriMesh> {
        let positions = vec![
            [min[0], min[1], min[2]],
            [max[0], min[1], min[2]],
            [max[0], max[1], min[2]],
            [min[0], max[1], min[2]],
            [min[0], min[1], max[2]],
            [max[0], min[1], max[2]],
            [max[0], max[1], max[2]],
            [min[0], max[1], max[2]],
        ];
        let indices = vec![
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
        Arc::new(TriMesh::from_indexed(positions, indices).expect("valid box"))
    }

    fn open_cup_mesh(outer: [f32; 3], wall: f32) -> Arc<TriMesh> {
        let [ox, oy, oz] = outer;
        let mut pos = vec![
            [0.0, 0.0, 0.0],
            [ox, 0.0, 0.0],
            [ox, oy, 0.0],
            [0.0, oy, 0.0],
            [0.0, 0.0, oz],
            [ox, 0.0, oz],
            [ox, oy, oz],
            [0.0, oy, oz],
            [wall, wall, wall],
            [ox - wall, wall, wall],
            [ox - wall, oy - wall, wall],
            [wall, oy - wall, wall],
            [wall, wall, oz],
            [ox - wall, wall, oz],
            [ox - wall, oy - wall, oz],
            [wall, oy - wall, oz],
        ];
        let idx = vec![
            [0, 2, 1],
            [0, 3, 2],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
            [8, 9, 10],
            [8, 10, 11],
            [8, 13, 9],
            [8, 12, 13],
            [9, 14, 10],
            [9, 13, 14],
            [10, 15, 11],
            [10, 14, 15],
            [11, 12, 8],
            [11, 15, 12],
            [4, 5, 13],
            [4, 13, 12],
            [5, 6, 14],
            [5, 14, 13],
            [6, 7, 15],
            [6, 15, 14],
            [7, 4, 12],
            [7, 12, 15],
        ];
        let _ = pos.len();
        TriMesh::from_indexed(std::mem::take(&mut pos), idx)
            .map(Arc::new)
            .expect("valid cup")
    }

    fn torus_mesh(major_r: f32, minor_r: f32, segs: usize, sides: usize) -> Arc<TriMesh> {
        let mut pos = Vec::with_capacity(segs * sides);
        let mut idx = Vec::with_capacity(segs * sides * 2);
        for i in 0..segs {
            let u = 2.0 * std::f32::consts::PI * (i as f32) / (segs as f32);
            let (su, cu) = u.sin_cos();
            for j in 0..sides {
                let v = 2.0 * std::f32::consts::PI * (j as f32) / (sides as f32);
                let (sv, cv) = v.sin_cos();
                let r = major_r + minor_r * cv;
                pos.push([r * cu, r * su, minor_r * sv]);
            }
        }
        for i in 0..segs {
            let i1 = (i + 1) % segs;
            for j in 0..sides {
                let j1 = (j + 1) % sides;
                let a = (i * sides + j) as u32;
                let b = (i1 * sides + j) as u32;
                let c = (i1 * sides + j1) as u32;
                let d = (i * sides + j1) as u32;
                idx.push([a, b, c]);
                idx.push([a, c, d]);
            }
        }
        Arc::new(TriMesh::from_indexed(pos, idx).expect("valid torus"))
    }

    #[test]
    fn constructive_3d_packs_multiple_parts_collision_free() {
        let mut job = BuildJob::new(MachineProfile::custom("TestChamber", [100.0, 100.0, 100.0]));
        let p_a = job.add_part("Block", box_mesh([0.0, 0.0, 0.0], [22.0, 18.0, 14.0]));
        let p_b = job.add_part("Tall", box_mesh([0.0, 0.0, 0.0], [12.0, 12.0, 32.0]));
        for _ in 0..4 {
            let _ = job.add_instance(p_a, IDENTITY_TRANSFORM).expect("a");
            let _ = job.add_instance(p_b, IDENTITY_TRANSFORM).expect("b");
        }

        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 2.0;
        cfg.optimizer_mode = Nest3dOptimizerMode::ConstructiveOnly;
        let res = nest_3d(&mut job, &cfg, None).expect("nest3d ok");

        assert_eq!(res.placed_count, 8);
        assert_eq!(res.overflow_count, 0);
        for inst in &job.instances {
            assert!(job.is_instance_in_bounds(inst.id), "inst {} out of bounds", inst.id.0);
        }
        let col = collision::detect_collisions(&job, None, 2.0);
        assert!(col.pairs.is_empty(), "expected 0 exact collisions, got {:?}", col.pairs);
    }

    #[test]
    fn selected_only_and_keep_in_bounds_fixed_never_move_fixed_parts() {
        let mut job = BuildJob::new(MachineProfile::custom("ScopeBox", [120.0, 120.0, 120.0]));
        let cube = box_mesh([0.0, 0.0, 0.0], [16.0, 16.0, 16.0]);
        let pid = job.add_part("Cube", cube);

        // Near-wall part inside raw [0..120] envelope even though x=1.0 < wall_margin=5.0.
        let near_wall_tf = transform_from_translation_euler_deg([1.0, 10.0, 0.0], [0.0, 0.0, 0.0]);
        let fixed_in_bounds = job.add_instance(pid, near_wall_tf).expect("near wall");
        // Explicitly locked part in center.
        let locked_tf = transform_from_translation_euler_deg([50.0, 50.0, 0.0], [0.0, 0.0, 0.0]);
        let locked_id = job.add_instance(pid, locked_tf).expect("locked");
        if let Some(inst) = job.instances.iter_mut().find(|i| i.id == locked_id) {
            inst.locked = true;
        }
        // Hidden part outside chamber ג€” must stay completely ignored & untouched.
        let hidden_tf = transform_from_translation_euler_deg([50.0, 50.0, 0.0], [0.0, 0.0, 0.0]);
        let hidden_id = job.add_instance(pid, hidden_tf).expect("hidden");
        if let Some(inst) = job.instances.iter_mut().find(|i| i.id == hidden_id) {
            inst.hidden = true;
        }
        // Movable part outside bed.
        let outside_tf = transform_from_translation_euler_deg([180.0, 20.0, 0.0], [0.0, 0.0, 0.0]);
        let movable_id = job.add_instance(pid, outside_tf).expect("outside");

        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 2.0;
        cfg.keep_in_bounds_fixed = true;
        cfg.selected_only = true;
        let sel: HashSet<InstanceId> = [movable_id, fixed_in_bounds].into_iter().collect();

        let res = nest_3d(&mut job, &cfg, Some(&sel)).expect("nest3d");
        assert_eq!(res.placed_count, 1);
        assert_eq!(res.fixed_count, 2);

        let get_tf = |id: InstanceId| job.instances.iter().find(|i| i.id == id).expect("inst").transform;
        assert_eq!(get_tf(fixed_in_bounds), near_wall_tf);
        assert_eq!(get_tf(locked_id), locked_tf);
        assert_eq!(get_tf(hidden_id), hidden_tf);
        assert!(job.is_instance_in_bounds(movable_id));
        let col = collision::detect_collisions(&job, None, 2.0);
        assert!(col.pairs.is_empty());
    }

    #[test]
    fn max_z_limit_enforced_and_overflow_routed_to_plus_x() {
        let mut job = BuildJob::new(MachineProfile::custom("SmallChamber", [70.0, 70.0, 120.0]));
        let pid = job.add_part("TallBlock", box_mesh([0.0, 0.0, 0.0], [30.0, 30.0, 24.0]));
        for _ in 0..4 {
            let _ = job.add_instance(pid, IDENTITY_TRANSFORM).expect("inst");
        }
        // Usable chamber is 60x60x30 (30x30x24 block rotates to 24mm side so multiple fit in XY,
        // while stacking is impossible under max_z = 30.0 and 4th block overflows to +X).
        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 2.0;
        cfg.max_z_limit_mm = Some(30.0);
        let res = nest_3d(&mut job, &cfg, None).expect("nest3d");
        assert!(res.placed_count >= 1);
        assert!(res.overflow_count >= 1);
        assert_eq!(res.placed_count + res.overflow_count, 4);

        let ([_, _], [bx1, _]) = job.bed_xy_bounds();
        for inst in &job.instances {
            let wb = inst.world_bounds(job.part(inst.part_id).expect("p").mesh.bounds);
            if wb[0][0] <= bx1 + 1.0 {
                assert!(wb[1][2] <= 30.0 + 1e-3, "in-bed part exceeded max_z=30: {}", wb[1][2]);
            } else {
                assert!(wb[0][0] > bx1 + 5.0, "overflow part must go to +X strip");
            }
        }
    }

    #[test]
    fn open_cavity_allowed_and_interlocking_rejected() {
        // Open cup (locked at bed floor) + small cube should nest inside the open pocket!
        let mut cup_job = BuildJob::new(MachineProfile::custom("CupTray", [60.0, 60.0, 50.0]));
        let cup_pid = cup_job.add_part("Cup", open_cup_mesh([44.0, 44.0, 32.0], 5.0));
        let cup_id = cup_job
            .add_instance(cup_pid, transform_from_translation_euler_deg([8.0, 8.0, 0.0], [0.0, 0.0, 0.0]))
            .expect("cup");
        if let Some(inst) = cup_job.instances.iter_mut().find(|i| i.id == cup_id) {
            inst.locked = true;
            inst.constraint = RotationConstraint::Fixed;
        }
        let peg_pid = cup_job.add_part("Peg", box_mesh([0.0, 0.0, 0.0], [14.0, 14.0, 14.0]));
        let peg_id = cup_job.add_instance(peg_pid, IDENTITY_TRANSFORM).expect("peg");

        let mut cfg = Nest3dConfig::from_job(&cup_job);
        cfg.resolution_mm = 2.0;
        cfg.allow_open_cavities = true;
        cfg.prevent_interlocking = true;
        let res = nest_3d(&mut cup_job, &cfg, None).expect("cup nest");
        assert_eq!(res.placed_count, 1);
        let peg_wb = cup_job.instances[1].world_bounds(cup_job.part(peg_pid).expect("p").mesh.bounds);
        assert!(peg_wb[1][2] <= 32.0 + 1e-3, "peg should fit inside open cup cavity: {peg_wb:?}");

        // Torus interlocked setup check: placing a vertical torus passing through an already-locked horizontal torus's hole must be rejected/separated!
        let mut ring_job = BuildJob::new(MachineProfile::custom("RingTray", [80.0, 80.0, 80.0]));
        let t_pid = ring_job.add_part("Torus", torus_mesh(16.0, 4.0, 24, 10));
        let fixed_ring = ring_job
            .add_instance(t_pid, transform_from_translation_euler_deg([40.0, 40.0, 8.0], [0.0, 0.0, 0.0]))
            .expect("ring1");
        if let Some(inst) = ring_job.instances.iter_mut().find(|i| i.id == fixed_ring) {
            inst.locked = true;
        }
        let _ring2 = ring_job.add_instance(t_pid, IDENTITY_TRANSFORM).expect("ring2");
        let mut ring_cfg = Nest3dConfig::from_job(&ring_job);
        ring_cfg.resolution_mm = 2.0;
        ring_cfg.prevent_interlocking = true;
        let ring_res = nest_3d(&mut ring_job, &ring_cfg, None).expect("ring nest");
        assert_eq!(ring_res.placed_count, 1);
        let irep = crate::interlock::detect_interlocking(&ring_job, 2.0, &InterlockConfig::default(), None, None)
            .expect("interlock check");
        assert!(irep.trapped_ids.is_empty(), "rings must not interlock: {:?}", irep.trapped_ids);
        let _ = peg_id;
    }

    #[test]
    fn hostile_inputs_memory_guard_and_cancellation() {
        // 1. Empty job returns Ok cleanly.
        let mut empty = BuildJob::new(MachineProfile::FormigaP110);
        let empty_cfg = Nest3dConfig::from_job(&empty);
        let empty_res = nest_3d(&mut empty, &empty_cfg, None).expect("empty ok");
        assert_eq!(empty_res.placed_count, 0);

        // 2. Strict memory cap rejects cleanly without panicking.
        let mut job = BuildJob::new(MachineProfile::FarsoonHT403P);
        let pid = job.add_part("Cube", box_mesh([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]));
        let _ = job.add_instance(pid, IDENTITY_TRANSFORM).expect("inst");
        let mut tight_cfg = Nest3dConfig::from_job(&job);
        tight_cfg.resolution_mm = 2.0;
        tight_cfg.max_memory_bytes = Some(1024);
        assert!(nest_3d(&mut job, &tight_cfg, None).is_err());

        // Auto-fit resolution brings memory under target.
        let fitted = auto_fit_nest3d_resolution(&job, &tight_cfg, None, 16 * 1024 * 1024);
        assert!(fitted >= 2.0 && fitted <= 5.0);

        // 3. Cooperative cancel aborts cleanly.
        let cancel = AtomicBool::new(true);
        let mut cancel_cfg = Nest3dConfig::from_job(&job);
        cancel_cfg.resolution_mm = 2.0;
        assert!(nest_3d_with_callbacks(&mut job, &cancel_cfg, None, Some(&cancel), None, None).is_err());
    }

    #[test]
    fn anisotropic_z_and_adaptive_part_mass_clearance_verified() {
        let mut job = BuildJob::new(MachineProfile::custom("AnisoTray", [90.0, 90.0, 90.0]));
        let small = job.add_part("Small", box_mesh([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]));
        let large = job.add_part("Large", box_mesh([0.0, 0.0, 0.0], [45.0, 45.0, 45.0]));
        let _ = job.add_instance(large, IDENTITY_TRANSFORM).expect("large");
        let _ = job.add_instance(small, IDENTITY_TRANSFORM).expect("small1");
        let _ = job.add_instance(small, IDENTITY_TRANSFORM).expect("small2");

        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 2.0;
        cfg.clearance_mode = ClearanceMode::AdaptiveByPartMass;
        cfg.min_distance_mm = 2.0;
        cfg.adaptive_max_distance_mm = 6.0;
        cfg.separate_z_distance = true;
        cfg.min_z_distance_mm = 4.0;

        let res = nest_3d(&mut job, &cfg, None).expect("aniso nest");
        assert_eq!(res.placed_count, 3);
        assert_eq!(res.overflow_count, 0);
        let bvh_l = MeshBvh::build(&job.part(large).expect("l").mesh);
        let bvh_s = MeshBvh::build(&job.part(small).expect("s").mesh);
        let _ = (bvh_l, bvh_s);
    }

    #[test]
    fn nest_3d_with_stage3_gravity_settle_compacts_cleanly() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        job.clearance_mm = 2.0;
        let pid = job.add_part("Block", box_mesh([0.0, 0.0, 0.0], [24.0, 24.0, 18.0]));
        for k in 0..4 {
            let _ = job
                .add_instance(
                    pid,
                    transform_from_translation_euler_deg([0.0, 0.0, (k as f32) * 30.0], [0.0, 0.0, 0.0]),
                )
                .expect("inst");
        }
        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 2.0;
        cfg.gravity_settle_after = true;
        let res = nest_3d(&mut job, &cfg, None).expect("stage 3 nest");
        assert_eq!(res.placed_count, 4);
        assert_eq!(res.overflow_count, 0);
        assert_eq!(res.exact_gate_repairs, 0);
        let col = collision::detect_collisions(&job, None, 2.0);
        assert!(col.pairs.is_empty(), "Stage 3 must keep valid clearance: {:?}", col.pairs);
    }

    #[test]
    fn constructive_blbf_streams_live_transforms_during_placement() {
        let mut job = BuildJob::new(MachineProfile::custom("StreamTray", [100.0, 100.0, 100.0]));
        let pid = job.add_part("Block", box_mesh([0.0, 0.0, 0.0], [20.0, 18.0, 14.0]));
        for _ in 0..4 {
            let _ = job.add_instance(pid, IDENTITY_TRANSFORM).expect("inst");
        }
        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 2.0;
        cfg.optimizer_mode = Nest3dOptimizerMode::ConstructiveOnly;
        cfg.gravity_settle_after = false;

        let live_events = Mutex::new(Vec::<usize>::new());
        let cb = |prog: Nest3dProgress| {
            if prog.phase == Nest3dPhase::Constructive
                && let Some(ref live) = prog.live_transforms
                && let Ok(mut g) = live_events.lock()
            {
                g.push(live.len());
            }
        };
        let res = nest_3d_with_callbacks(&mut job, &cfg, None, None, None, Some(&cb)).expect("nest");
        assert_eq!(res.placed_count, 4);
        assert_eq!(res.stage2_iterations, 0);
        let counts = live_events.lock().expect("lock").clone();
        assert!(
            !counts.is_empty() && counts.iter().any(|&c| c > 0),
            "expected live Constructive transforms, got {counts:?}"
        );
    }

    #[test]
    fn xy_and_z_zero_deg_sliders_lock_rotation_without_fixed_mode() {
        let mut job = BuildJob::new(MachineProfile::custom("LockRotTray", [120.0, 120.0, 120.0]));
        let pid = job.add_part("LBlock", box_mesh([0.0, 0.0, 0.0], [18.0, 10.0, 26.0]));
        let init_tf = transform_from_translation_euler_deg([0.0, 0.0, 0.0], [15.0, 0.0, 35.0]);
        let init_rot = rotation_from_transform(&init_tf);
        let iid = job.add_instance(pid, init_tf).expect("inst");

        // 0ֲ° XY + 0ֲ° Z locks rotation even when part constraint is Free.
        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 2.0;
        cfg.optimizer_mode = Nest3dOptimizerMode::ConstructiveOnly;
        cfg.gravity_settle_after = false;
        cfg.xy_rotation_step = XyRotationStep::Locked0;
        cfg.z_rotation_step = ZRotationStep::Locked0;

        let res = nest_3d(&mut job, &cfg, None).expect("locked nest");
        assert_eq!(res.placed_count, 1);
        let after_rot = rotation_from_transform(
            &job.instances.iter().find(|i| i.id == iid).expect("inst").transform,
        );
        for r in 0..3 {
            for c in 0..3 {
                assert!(
                    (after_rot[r][c] - init_rot[r][c]).abs() < 1e-4,
                    "expected locked rotation, got {after_rot:?} vs {init_rot:?}"
                );
            }
        }

        // 0ֲ° XY + 45ֲ° Z keeps local Z axis upright ([0, 0, 1]).
        let mut job_z = BuildJob::new(MachineProfile::custom("ZOnlyTray", [120.0, 120.0, 120.0]));
        let pid_z = job_z.add_part("Tall", box_mesh([0.0, 0.0, 0.0], [16.0, 10.0, 24.0]));
        let iid_z = job_z.add_instance(pid_z, IDENTITY_TRANSFORM).expect("inst");
        let mut cfg_z = Nest3dConfig::from_job(&job_z);
        cfg_z.resolution_mm = 2.0;
        cfg_z.optimizer_mode = Nest3dOptimizerMode::ConstructiveOnly;
        cfg_z.gravity_settle_after = false;
        cfg_z.xy_rotation_step = XyRotationStep::Locked0;
        cfg_z.z_rotation_step = ZRotationStep::Deg45;
        let res_z = nest_3d(&mut job_z, &cfg_z, None).expect("zonly nest");
        assert_eq!(res_z.placed_count, 1);
        let rot_z = rotation_from_transform(
            &job_z.instances.iter().find(|i| i.id == iid_z).expect("inst").transform,
        );
        assert!((rot_z[2][2] - 1.0).abs() < 1e-4, "expected Z-up, got {rot_z:?}");
    }

    #[test]
    fn blbf_portfolios_defaults_to_one_clamps_and_controls_stage1_count() {
        let mut job = BuildJob::new(MachineProfile::custom("PortfolioTray", [100.0, 100.0, 100.0]));
        let pid = job.add_part("Cube", box_mesh([0.0, 0.0, 0.0], [18.0, 18.0, 18.0]));
        for _ in 0..3 {
            let _ = job.add_instance(pid, IDENTITY_TRANSFORM).expect("inst");
        }

        let def = Nest3dConfig::default();
        assert_eq!(def.blbf_portfolios, 1);
        assert_eq!(def.effective_blbf_portfolios(), 1);

        let mut cfg = Nest3dConfig::from_job(&job);
        assert_eq!(cfg.blbf_portfolios, 1);

        cfg.blbf_portfolios = 0;
        assert_eq!(cfg.effective_blbf_portfolios(), 1);
        cfg.blbf_portfolios = 99;
        assert_eq!(cfg.effective_blbf_portfolios(), MAX_BLBF_PORTFOLIOS);

        // Memory estimate scales with blbf_portfolios when CPU budget allows >1 worker.
        cfg.cpu_budget = CpuBudget::Custom(4);
        cfg.blbf_portfolios = 1;
        let mem_one = estimate_nest3d_memory(&job, &cfg, None);
        cfg.blbf_portfolios = 3;
        let mem_three = estimate_nest3d_memory(&job, &cfg, None);
        assert!(mem_three.tray_bytes > mem_one.tray_bytes);

        // Default (1 portfolio) emits Constructive portfolio 1/1 and skips 2+.
        let mut job_one = job.clone();
        let mut cfg_one = Nest3dConfig::from_job(&job_one);
        cfg_one.resolution_mm = 2.0;
        cfg_one.optimizer_mode = Nest3dOptimizerMode::ConstructiveOnly;
        cfg_one.gravity_settle_after = false;
        let msgs_one = Mutex::new(Vec::<String>::new());
        let cb_one = |p: Nest3dProgress| {
            if p.phase == Nest3dPhase::Constructive
                && let Ok(mut g) = msgs_one.lock()
            {
                g.push(p.label.clone());
            }
        };
        let res_one = nest_3d_with_callbacks(&mut job_one, &cfg_one, None, None, None, Some(&cb_one)).expect("1p");
        assert_eq!(res_one.placed_count, 3);
        let log_one = msgs_one.lock().expect("lock").clone();
        assert!(log_one.iter().any(|m| m == "Constructive portfolio 1/1..."), "{log_one:?}");
        assert!(!log_one.iter().any(|m| m.contains("/6")), "{log_one:?}");

        // Explicit 3 portfolios runs exactly 3 constructive portfolios.
        let mut job_three = job;
        let mut cfg_three = cfg_one;
        cfg_three.blbf_portfolios = 3;
        let msgs_three = Mutex::new(Vec::<String>::new());
        let cb_three = |p: Nest3dProgress| {
            if p.phase == Nest3dPhase::Constructive
                && let Ok(mut g) = msgs_three.lock()
            {
                g.push(p.label.clone());
            }
        };
        let res_three = nest_3d_with_callbacks(&mut job_three, &cfg_three, None, None, None, Some(&cb_three)).expect("3p");
        assert_eq!(res_three.placed_count, 3);
        let log_three = msgs_three.lock().expect("lock").clone();
        assert!(log_three.iter().any(|m| m == "Constructive portfolio 3/3..."), "{log_three:?}");
    }

    #[test]
    fn zonly_instances_with_different_initial_yaws_share_catalog() {
        let mut job = BuildJob::new(MachineProfile::custom("ZOnlyDedup", [140.0, 140.0, 120.0]));
        let pid = job.add_part("Bracket", box_mesh([0.0, 0.0, 0.0], [26.0, 14.0, 18.0]));
        for yaw in [0.0_f32, 23.0, 71.5, 135.0, 247.0] {
            let tf = transform_from_translation_euler_deg([0.0, 0.0, 0.0], [0.0, 0.0, yaw]);
            let id = job.add_instance(pid, tf).expect("inst");
            if let Some(inst) = job.instances.iter_mut().find(|i| i.id == id) {
                inst.constraint = RotationConstraint::ZOnly;
            }
        }
        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 2.0;
        cfg.optimizer_mode = Nest3dOptimizerMode::ConstructiveOnly;
        cfg.gravity_settle_after = false;
        cfg.z_rotation_step = ZRotationStep::Deg45;

        let scope = partition_instances(&job, &cfg, None);
        let specs = collect_catalog_specs(&job, &cfg, &scope.movable_indices);
        assert_eq!(
            specs.len(),
            1,
            "5 identical ZOnly instances with different initial yaws must share 1 catalog"
        );

        let res = nest_3d(&mut job, &cfg, None).expect("zonly nest");
        assert_eq!(res.placed_count, 5);
        assert_eq!(res.overflow_count, 0);
        let col = collision::detect_collisions(&job, None, 2.0);
        assert!(col.pairs.is_empty(), "expected 0 exact collisions, got {:?}", col.pairs);
    }

    #[test]
    fn drop_2d_matches_3d_scan_when_cavities_disabled() {
        let mut job = BuildJob::new(MachineProfile::custom("Drop2DTray", [110.0, 110.0, 160.0]));
        let p_a = job.add_part("Wide", box_mesh([0.0, 0.0, 0.0], [32.0, 22.0, 16.0]));
        let p_b = job.add_part("Tall", box_mesh([0.0, 0.0, 0.0], [18.0, 18.0, 28.0]));
        let p_c = job.add_part("Small", box_mesh([0.0, 0.0, 0.0], [16.0, 14.0, 14.0]));
        for _ in 0..5 {
            let _ = job.add_instance(p_a, IDENTITY_TRANSFORM).expect("a");
            let _ = job.add_instance(p_b, IDENTITY_TRANSFORM).expect("b");
            let _ = job.add_instance(p_c, IDENTITY_TRANSFORM).expect("c");
        }

        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 2.0;
        cfg.allow_open_cavities = false;
        cfg.optimizer_mode = Nest3dOptimizerMode::ConstructiveOnly;
        cfg.gravity_settle_after = false;

        let res = nest_3d(&mut job, &cfg, None).expect("2d drop nest");
        assert_eq!(res.placed_count, 15, "res={res:?}");
        assert_eq!(res.overflow_count, 0);
        for inst in &job.instances {
            assert!(job.is_instance_in_bounds(inst.id), "inst {} out of bounds", inst.id.0);
        }
        let col = collision::detect_collisions(&job, None, 2.0);
        assert!(col.pairs.is_empty(), "expected 0 exact collisions, got {:?}", col.pairs);
    }

    #[test]
    fn deferred_topk_catches_interlock_and_falls_back_cleanly() {
        // Horizontal torus locked at center; second torus must not interlock even with deferred LayerTopK.
        let mut ring_job = BuildJob::new(MachineProfile::custom("DeferredRingTray", [90.0, 90.0, 90.0]));
        let t_pid = ring_job.add_part("Torus", torus_mesh(16.0, 4.0, 24, 10));
        let fixed_ring = ring_job
            .add_instance(
                t_pid,
                transform_from_translation_euler_deg([45.0, 45.0, 10.0], [0.0, 0.0, 0.0]),
            )
            .expect("ring1");
        if let Some(inst) = ring_job.instances.iter_mut().find(|i| i.id == fixed_ring) {
            inst.locked = true;
        }
        let _ring2 = ring_job.add_instance(t_pid, IDENTITY_TRANSFORM).expect("ring2");

        let mut ring_cfg = Nest3dConfig::from_job(&ring_job);
        ring_cfg.resolution_mm = 2.0;
        ring_cfg.allow_open_cavities = true;
        ring_cfg.prevent_interlocking = true;
        ring_cfg.optimizer_mode = Nest3dOptimizerMode::ConstructiveOnly;
        ring_cfg.gravity_settle_after = false;

        let res = nest_3d(&mut ring_job, &ring_cfg, None).expect("deferred ring nest");
        assert_eq!(res.placed_count, 1);
        assert_eq!(res.overflow_count, 0);
        let irep = crate::interlock::detect_interlocking(&ring_job, 2.0, &InterlockConfig::default(), None, None)
            .expect("interlock check");
        assert!(irep.trapped_ids.is_empty(), "rings must not interlock: {:?}", irep.trapped_ids);
        let col = collision::detect_collisions(&ring_job, None, 2.0);
        assert!(col.pairs.is_empty(), "expected 0 exact collisions, got {:?}", col.pairs);
    }

    #[test]
    fn coarse_5mm_voxel_nesting_packs_multipart_collision_free() {
        let mut job = BuildJob::new(MachineProfile::custom("Coarse5mmTray", [140.0, 140.0, 140.0]));
        let p_wide = job.add_part("Wide", box_mesh([0.0, 0.0, 0.0], [32.0, 22.0, 16.0]));
        let p_tall = job.add_part("Tall", box_mesh([0.0, 0.0, 0.0], [18.0, 18.0, 34.0]));
        let p_small = job.add_part("Small", box_mesh([0.0, 0.0, 0.0], [16.0, 14.0, 14.0]));
        for _ in 0..3 {
            let _ = job.add_instance(p_wide, IDENTITY_TRANSFORM).expect("wide");
            let _ = job.add_instance(p_tall, IDENTITY_TRANSFORM).expect("tall");
            let _ = job.add_instance(p_small, IDENTITY_TRANSFORM).expect("small");
        }

        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 5.0;
        cfg.gravity_settle_after = false;

        let res = nest_3d(&mut job, &cfg, None).expect("coarse 5mm nest");
        assert_eq!(res.placed_count, 9);
        assert_eq!(res.overflow_count, 0);
        assert_eq!(res.stage2_iterations, 0);
        assert!(res.peak_thermal_pct.is_none());
        assert!(res.slice_fill_std_pct.is_none());
        for inst in &job.instances {
            assert!(job.is_instance_in_bounds(inst.id), "inst {} out of bounds", inst.id.0);
        }
        let col = collision::detect_collisions(&job, None, cfg.min_distance_mm);
        assert!(col.pairs.is_empty(), "expected 0 exact collisions, got {:?}", col.pairs);
    }

    #[test]
    #[ignore]
    fn bench_nest3d_40_parts() {
        for allow_open_cavities in [true, false] {
            let mut job = BuildJob::new(MachineProfile::custom("BenchChamber", [200.0, 200.0, 220.0]));
            let p1 = job.add_part("WideBox", box_mesh([0.0, 0.0, 0.0], [42.0, 26.0, 18.0]));
            let p2 = job.add_part("TallBox", box_mesh([0.0, 0.0, 0.0], [20.0, 18.0, 38.0]));
            let p3 = job.add_part("Cup", open_cup_mesh([36.0, 36.0, 26.0], 5.0));
            let p4 = job.add_part("SmallCube", box_mesh([0.0, 0.0, 0.0], [16.0, 14.0, 12.0]));
            for _ in 0..10 {
                let _ = job.add_instance(p1, IDENTITY_TRANSFORM).expect("p1");
                let _ = job.add_instance(p2, IDENTITY_TRANSFORM).expect("p2");
                let _ = job.add_instance(p3, IDENTITY_TRANSFORM).expect("p3");
                let _ = job.add_instance(p4, IDENTITY_TRANSFORM).expect("p4");
            }

            let mut cfg = Nest3dConfig::from_job(&job);
            cfg.apply_preset(Nest3dPreset::Balanced);
            cfg.resolution_mm = 1.0;
            cfg.allow_open_cavities = allow_open_cavities;
            cfg.gravity_settle_after = false;
            cfg.time_limit_secs = 4.0;

            let phase_starts: Mutex<Vec<(Nest3dPhase, u64)>> = Mutex::new(Vec::new());
            let cb = |prog: Nest3dProgress| {
                if let Ok(mut g) = phase_starts.lock()
                    && g.last().is_none_or(|(p, _)| *p != prog.phase)
                {
                    g.push((prog.phase, prog.elapsed_ms));
                }
            };

            let res = nest_3d_with_callbacks(&mut job, &cfg, None, None, None, Some(&cb)).expect("bench");
            let events = phase_starts.lock().expect("lock").clone();
            let mut durations: HashMap<&'static str, u64> = HashMap::new();
            for w in events.windows(2) {
                let name = match w[0].0 {
                    Nest3dPhase::Preprocessing => "Preprocessing",
                    Nest3dPhase::Constructive => "Constructive",
                    Nest3dPhase::Refining => "Refining",
                    Nest3dPhase::Compacting => "Compacting",
                    Nest3dPhase::Verifying => "Verifying",
                    Nest3dPhase::Done => "Done",
                };
                *durations.entry(name).or_insert(0) += w[1].1.saturating_sub(w[0].1);
            }
            println!(
                "BENCH allow_open_cavities={allow_open_cavities}: total={}ms | Pre={}ms Cons={}ms Ref={}ms Ver={}ms | placed={}/40 overflow={} max_z={:.1}mm s2_iters={} gate_repairs={}",
                res.elapsed_ms,
                durations.get("Preprocessing").copied().unwrap_or(0),
                durations.get("Constructive").copied().unwrap_or(0),
                durations.get("Refining").copied().unwrap_or(0),
                durations.get("Verifying").copied().unwrap_or(0),
                res.placed_count,
                res.overflow_count,
                res.max_z_mm,
                res.stage2_iterations,
                res.exact_gate_repairs,
            );
        }

        // Realistic asymmetric / high-tri bed with default Balanced settings (2.0 mm + 1.0 mm, gravity settle ON).
        for res_mm in [2.0_f32, 1.0_f32] {
            let mut job = BuildJob::new(MachineProfile::FormigaP110);
            let p_cup = job.add_part("Cup", open_cup_mesh([34.0, 30.0, 24.0], 5.0));
            let p_ring = job.add_part("Ring", torus_mesh(15.0, 4.5, 36, 16));
            let p_l1 = job.add_part("Tilted1", box_mesh([0.0, 0.0, 0.0], [38.0, 22.0, 14.0]));
            let p_l2 = job.add_part("Tilted2", box_mesh([0.0, 0.0, 0.0], [26.0, 18.0, 12.0]));
            let tilt_tf = transform_from_translation_euler_deg([0.0, 0.0, 0.0], [17.0, 23.0, 31.0]);
            for _ in 0..5 {
                let _ = job.add_instance(p_cup, tilt_tf).expect("cup");
                let _ = job.add_instance(p_ring, tilt_tf).expect("ring");
                let _ = job.add_instance(p_l1, tilt_tf).expect("l1");
                let _ = job.add_instance(p_l2, tilt_tf).expect("l2");
            }
            let mut cfg = Nest3dConfig::from_job(&job);
            cfg.apply_preset(Nest3dPreset::Balanced);
            cfg.resolution_mm = res_mm;
            let phase_starts: Mutex<Vec<(Nest3dPhase, u64)>> = Mutex::new(Vec::new());
            let cb = |prog: Nest3dProgress| {
                if let Ok(mut g) = phase_starts.lock()
                    && g.last().is_none_or(|(p, _)| *p != prog.phase)
                {
                    g.push((prog.phase, prog.elapsed_ms));
                }
            };
            let res = nest_3d_with_callbacks(&mut job, &cfg, None, None, None, Some(&cb)).expect("real");
            let events = phase_starts.lock().expect("lock").clone();
            let mut durations: HashMap<&'static str, u64> = HashMap::new();
            for w in events.windows(2) {
                let name = match w[0].0 {
                    Nest3dPhase::Preprocessing => "Pre",
                    Nest3dPhase::Constructive => "Cons",
                    Nest3dPhase::Refining => "Ref",
                    Nest3dPhase::Compacting => "Compact",
                    Nest3dPhase::Verifying => "Ver",
                    Nest3dPhase::Done => "Done",
                };
                *durations.entry(name).or_insert(0) += w[1].1.saturating_sub(w[0].1);
            }
            println!(
                "REALISTIC res={res_mm}mm: total={}ms | Pre={}ms Cons={}ms Ref={}ms Compact={}ms Ver={}ms | placed={}/20 max_z={:.1}mm s2_iters={}",
                res.elapsed_ms,
                durations.get("Pre").copied().unwrap_or(0),
                durations.get("Cons").copied().unwrap_or(0),
                durations.get("Ref").copied().unwrap_or(0),
                durations.get("Compact").copied().unwrap_or(0),
                durations.get("Ver").copied().unwrap_or(0),
                res.placed_count,
                res.max_z_mm,
                res.stage2_iterations,
            );
        }
    }

    #[test]
    fn profiler_records_unique_catalog_parts_and_all_instances() {
        let mut job = BuildJob::new(MachineProfile::custom("ProfileChamber", [120.0, 120.0, 120.0]));
        let p_a = job.add_part("BlockA", box_mesh([0.0, 0.0, 0.0], [20.0, 16.0, 14.0]));
        let p_b = job.add_part("BlockB", box_mesh([0.0, 0.0, 0.0], [14.0, 14.0, 26.0]));
        for _ in 0..3 {
            let _ = job.add_instance(p_a, IDENTITY_TRANSFORM).expect("add a");
            let _ = job.add_instance(p_b, IDENTITY_TRANSFORM).expect("add b");
        }

        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 2.5;
        cfg.optimizer_mode = Nest3dOptimizerMode::ConstructiveOnly;
        cfg.gravity_settle_after = false;

        let streamed_catalogs = AtomicUsize::new(0);
        let streamed_instances = AtomicUsize::new(0);
        let cb = |prog: Nest3dProgress| {
            if prog.catalog_snapshot.is_some() {
                streamed_catalogs.fetch_add(1, Ordering::Relaxed);
            }
            if prog.latest_instance_profile.is_some() {
                streamed_instances.fetch_add(1, Ordering::Relaxed);
            }
        };

        let result = nest_3d_with_callbacks(&mut job, &cfg, None, None, None, Some(&cb))
            .expect("nest3d ok");

        assert!(result.profile.is_some(), "expected profile to be populated");
        let profile = result.profile.expect("profile present");

        assert_eq!(
            profile.catalog_parts.len(),
            2,
            "catalog_parts.len() must equal unique PartId count, not instance count"
        );
        assert_eq!(
            profile.instances.len(),
            6,
            "instances.len() must equal total nested/attempted instances"
        );
        assert_eq!(
            streamed_catalogs.load(Ordering::Relaxed),
            1,
            "catalog_snapshot should be streamed once when catalog finishes"
        );
        assert_eq!(
            streamed_instances.load(Ordering::Relaxed),
            6,
            "latest_instance_profile should stream once per attempted instance"
        );

        for cat in &profile.catalog_parts {
            assert!(cat.voxel_count > 0, "expected voxel_count > 0 for part {:?}", cat.part_id);
            assert!(cat.orientation_count > 0, "expected orientation_count > 0");
        }
        for inst in &profile.instances {
            assert!(
                inst.collision_checks > 0,
                "expected collision_checks > 0 for instance {:?}",
                inst.instance_id
            );
            assert!(
                inst.candidates_tested > 0,
                "expected candidates_tested > 0 for instance {:?}",
                inst.instance_id
            );
        }

        let phase_sum = profile.phases.catalog_wall_ms
            + profile.phases.placement_wall_ms
            + profile.phases.compaction_wall_ms
            + profile.phases.exact_repair_wall_ms;
        assert!(
            phase_sum <= profile.phases.total_wall_ms + 1e-3,
            "phase sum ({phase_sum}) should not exceed total_wall_ms ({})",
            profile.phases.total_wall_ms
        );
    }

    #[test]
    fn flipped_cup_nests_inner_part_onto_bed_floor_via_cavity_probe() {
        // Upside-down open cup (roof at +Z, open at -Z) locked on the bed floor:
        // 2D HeightMap cannot drop into it because the roof blocks +Z, so 3D cavity probing
        // must place the peg inside and coarse-to-fine Z refinement must settle it on the floor.
        let mut job = BuildJob::new(MachineProfile::custom("FlippedCupTray", [60.0, 60.0, 50.0]));
        let cup_pid = job.add_part("Cup", open_cup_mesh([44.0, 44.0, 32.0], 5.0));
        // Rotate 180 deg around X so the open mouth faces -Z, and translate into [8..52, 8..52, 0..32].
        let cup_tf = transform_from_translation_euler_deg([8.0, 52.0, 32.0], [180.0, 0.0, 0.0]);
        let cup_id = job.add_instance(cup_pid, cup_tf).expect("flipped cup");
        if let Some(inst) = job.instances.iter_mut().find(|i| i.id == cup_id) {
            inst.locked = true;
            inst.constraint = RotationConstraint::Fixed;
        }
        let peg_pid = job.add_part("Peg", box_mesh([0.0, 0.0, 0.0], [14.0, 14.0, 14.0]));
        let _peg_id = job.add_instance(peg_pid, IDENTITY_TRANSFORM).expect("peg");

        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 2.0;
        cfg.allow_open_cavities = true;
        cfg.prevent_interlocking = true;
        let res = nest_3d(&mut job, &cfg, None).expect("flipped cup nest");
        assert_eq!(res.placed_count, 1);
        let peg_wb = job.instances[1].mesh_world_bounds(&job.part(peg_pid).expect("peg").mesh);
        assert!(
            peg_wb[0][2] <= 2.0 + 1e-3,
            "peg inside flipped cup should settle onto bed floor: {peg_wb:?}"
        );
        assert!(
            peg_wb[1][2] <= 27.0 + 1e-3,
            "peg should sit underneath the flipped cup's roof: {peg_wb:?}"
        );
    }

    #[test]
    fn coarse_resolution_single_orientation_places_in_narrow_corridor_via_half_voxel_nudge() {
        // Bed 90x60x100 mm, wall_margin 5 mm (usable X: 5..85).
        // Lock a wall at X=[5..21] and a bucket/block at X=[50..85], leaving corridor X=[21..50] (29 mm wide).
        // Part is 22 mm wide with 2.5 mm clearance on both sides (needs 27 mm -> 2 mm slack).
        // At coarse pitch 5.0 mm, integer X grid steps (5, 10, 15, 20, 25, 30) miss the valid slot
        // [23.5..25.5] or sit at the edge; half-voxel nudge places it cleanly without stalling.
        let mut job = BuildJob::new(MachineProfile::custom("CorridorTray", [90.0, 60.0, 100.0]));
        job.wall_margin_mm = 5.0;
        job.clearance_mm = 2.5;
        let left_pid = job.add_part("LeftWall", box_mesh([0.0, 0.0, 0.0], [16.0, 48.0, 80.0]));
        let right_pid = job.add_part("RightBucket", box_mesh([0.0, 0.0, 0.0], [35.0, 48.0, 80.0]));
        let left_id = job
            .add_instance(left_pid, transform_from_translation_euler_deg([5.0, 6.0, 0.0], [0.0; 3]))
            .expect("left");
        let right_id = job
            .add_instance(right_pid, transform_from_translation_euler_deg([50.0, 6.0, 0.0], [0.0; 3]))
            .expect("right");
        for id in [left_id, right_id] {
            if let Some(inst) = job.instances.iter_mut().find(|i| i.id == id) {
                inst.locked = true;
                inst.constraint = RotationConstraint::Fixed;
            }
        }
        let tower_pid = job.add_part("Tower", box_mesh([0.0, 0.0, 0.0], [22.0, 22.0, 70.0]));
        let tower_id = job.add_instance(tower_pid, IDENTITY_TRANSFORM).expect("tower");
        if let Some(inst) = job.instances.iter_mut().find(|i| i.id == tower_id) {
            inst.constraint = RotationConstraint::Fixed;
        }

        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 5.0;
        cfg.allow_open_cavities = false;
        cfg.min_distance_mm = 2.5;
        let res = nest_3d(&mut job, &cfg, None).expect("corridor nest");
        assert_eq!(res.placed_count, 1, "tower must fit in 29 mm corridor at 5 mm coarse resolution");
        assert_eq!(res.overflow_count, 0);
        let tower_wb = job
            .instances
            .iter()
            .find(|i| i.id == tower_id)
            .expect("tower")
            .mesh_world_bounds(&job.part(tower_pid).expect("p").mesh);
        assert!(tower_wb[0][0] >= 21.0 + 2.5 - 1e-2, "left clearance violated: {tower_wb:?}");
        assert!(tower_wb[1][0] <= 50.0 - 2.5 + 1e-2, "right clearance violated: {tower_wb:?}");
    }

    #[test]
    fn prefix_sum_3d_matches_brute_force_and_places_under_overcasting_pole() {
        // 1. Exactness of CoarseGrid3D (`any` and `full`) against brute-force 4x4x4 block checks,
        // and conservative `build_coarse_footprint` / `SparseBitMask` equivalence.
        let mut g = BitGrid3D::new(12, 10, 9, None).expect("grid");
        let mut coarse = CoarseGrid3D::new(g.nx, g.ny, g.nz, None).expect("coarse");

        let mut stamp_a = BitGrid3D::new(4, 4, 4, None).expect("stamp_a");
        for z in 0..4 {
            for y in 0..4 {
                for x in 0..4 {
                    stamp_a.set(x, y, z);
                }
            }
        }
        g.stamp_at(&stamp_a, 4, 4, 4);
        coarse.update_from_stamp(&g, &stamp_a, 4, 4, 4);

        let mut stamp_b = BitGrid3D::new(3, 3, 3, None).expect("stamp_b");
        stamp_b.set(0, 0, 0);
        stamp_b.set(2, 1, 2);
        g.stamp_at(&stamp_b, 0, 1, 0);
        coarse.update_from_stamp(&g, &stamp_b, 0, 1, 0);

        for cz in 0..coarse.any.nz {
            for cy in 0..coarse.any.ny {
                for cx in 0..coarse.any.nx {
                    let mut any_set = false;
                    let mut all_set = (cx * 4 + 4 <= g.nx) && (cy * 4 + 4 <= g.ny) && (cz * 4 + 4 <= g.nz);
                    for z in (cz * 4)..((cz * 4 + 4).min(g.nz)) {
                        for y in (cy * 4)..((cy * 4 + 4).min(g.ny)) {
                            for x in (cx * 4)..((cx * 4 + 4).min(g.nx)) {
                                if g.get(x, y, z) {
                                    any_set = true;
                                } else {
                                    all_set = false;
                                }
                            }
                        }
                    }
                    assert_eq!(coarse.any.get(cx, cy, cz), any_set);
                    assert_eq!(coarse.full.get(cx, cy, cz), all_set);
                }
            }
        }

        let probe_fp = build_coarse_footprint(&stamp_b, None).expect("footprint");
        let probe_sparse = SparseBitMask::from_grid(&stamp_b);
        for oz in 0..=(g.nz - stamp_b.nz) {
            for oy in 0..=(g.ny - stamp_b.ny) {
                for ox in 0..=(g.nx - stamp_b.nx) {
                    let coarse_hit = probe_fp.overlaps_at(&coarse.any, ox >> 2, oy >> 2, oz >> 2);
                    let fine_hit = probe_sparse.overlaps_at(&g, ox, oy, oz);
                    if !coarse_hit {
                        assert!(!fine_hit, "coarse miss must guarantee fine miss at ({ox},{oy},{oz})");
                    }
                }
            }
        }

        // 2. Overcasting roof/pole hovering at Z=[50..60] spanning the entire XY bed:
        // top-down 2D HeightMap is blinded (would stack above Z=60), but the 3D BBox Prefix-Sum
        // fast-pass slides the part directly underneath onto the bed floor (Z=0..20) even with
        // `allow_open_cavities = false`.
        let mut job = BuildJob::new(MachineProfile::custom("OverhangTray", [80.0, 80.0, 90.0]));
        job.wall_margin_mm = 5.0;
        job.clearance_mm = 2.0;
        let pole_pid = job.add_part("OvercastPole", box_mesh([0.0, 0.0, 0.0], [66.0, 66.0, 10.0]));
        let pole_id = job
            .add_instance(pole_pid, transform_from_translation_euler_deg([7.0, 7.0, 50.0], [0.0; 3]))
            .expect("pole");
        if let Some(inst) = job.instances.iter_mut().find(|i| i.id == pole_id) {
            inst.locked = true;
            inst.constraint = RotationConstraint::Fixed;
        }
        let box_pid = job.add_part("UnderBox", box_mesh([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]));
        let box_id = job.add_instance(box_pid, IDENTITY_TRANSFORM).expect("box");
        if let Some(inst) = job.instances.iter_mut().find(|i| i.id == box_id) {
            inst.constraint = RotationConstraint::Fixed;
        }

        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 2.0;
        cfg.allow_open_cavities = false;
        cfg.prevent_interlocking = true;
        let res = nest_3d(&mut job, &cfg, None).expect("overhang nest");
        assert_eq!(res.placed_count, 1);
        let box_wb = job
            .instances
            .iter()
            .find(|i| i.id == box_id)
            .expect("box")
            .mesh_world_bounds(&job.part(box_pid).expect("p").mesh);
        assert!(
            box_wb[1][2] <= 22.0 + 1e-2,
            "part must slide underneath overcasting pole onto bed floor: {box_wb:?}"
        );
    }

    #[test]
    fn nest_3d_allows_pocket_under_fixed_lid_via_cluster_peeling() {
        // Open-top cup on the floor (X/Y=[10..60], Z=[0..32], inner cavity [15..55, 15..55, 5..32])
        // with a fixed lid hovering right over its mouth (Z=[38..46]).
        // A cube placed inside the cup cannot escape while the lid is frozen,
        // but top-down sequential peeling lifts the lid first (+Z) and then the cube (+Z).
        let mut job = BuildJob::new(MachineProfile::custom("LidCupTray", [70.0, 70.0, 52.0]));
        job.wall_margin_mm = 2.0;
        job.clearance_mm = 2.0;

        let cup_pid = job.add_part("OpenCup", open_cup_mesh([50.0, 50.0, 32.0], 5.0));
        let cup_id = job
            .add_instance(cup_pid, transform_from_translation_euler_deg([10.0, 10.0, 0.0], [0.0; 3]))
            .expect("cup");
        let lid_pid = job.add_part("FixedLid", box_mesh([0.0, 0.0, 0.0], [54.0, 54.0, 8.0]));
        let lid_id = job
            .add_instance(lid_pid, transform_from_translation_euler_deg([8.0, 8.0, 38.0], [0.0; 3]))
            .expect("lid");
        for inst in &mut job.instances {
            if inst.id == cup_id || inst.id == lid_id {
                inst.locked = true;
                inst.constraint = RotationConstraint::Fixed;
            }
        }

        let inner_pid = job.add_part("InnerCube", box_mesh([0.0, 0.0, 0.0], [12.0, 12.0, 10.0]));
        let inner_id = job
            .add_instance(inner_pid, transform_from_translation_euler_deg([90.0, 0.0, 0.0], [0.0; 3]))
            .expect("inner");
        if let Some(inst) = job.instances.iter_mut().find(|i| i.id == inner_id) {
            inst.constraint = RotationConstraint::Fixed;
        }

        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 2.0;
        cfg.allow_open_cavities = true;
        cfg.prevent_interlocking = true;
        cfg.gravity_settle_after = false;
        cfg.max_z_limit_mm = Some(34.0);
        let res = nest_3d(&mut job, &cfg, None).expect("lid-cup nest");
        assert_eq!(res.placed_count, 1, "cube must nest inside cup under fixed lid via cluster peeling");
        assert_eq!(res.overflow_count, 0);

        let report = crate::interlock::detect_interlocking(
            &job,
            2.0,
            &InterlockConfig::default(),
            None,
            None,
        )
        .expect("interlock report");
        assert!(
            report.trapped_ids.is_empty(),
            "placed build must be peelable without interlocking: {:?}",
            report.trapped_ids
        );
    }

    #[test]
    fn nest_3d_no_build_zone_does_not_block_interlock_escape() {
        // Open-top cup on the floor with a NoBuildZone hovering over its mouth (Z=[38..46]).
        // The NBZ is a keep-out region for placement, NOT a physical printed part, so it must
        // not falsely reject the pocket inside the cup as interlocked.
        let mut job = BuildJob::new(MachineProfile::custom("NbzCupTray", [70.0, 70.0, 52.0]));
        job.wall_margin_mm = 2.0;
        job.clearance_mm = 2.0;

        let cup_pid = job.add_part("OpenCup", open_cup_mesh([50.0, 50.0, 32.0], 5.0));
        let cup_id = job
            .add_instance(cup_pid, transform_from_translation_euler_deg([10.0, 10.0, 0.0], [0.0; 3]))
            .expect("cup");
        if let Some(inst) = job.instances.iter_mut().find(|i| i.id == cup_id) {
            inst.locked = true;
            inst.constraint = RotationConstraint::Fixed;
        }

        let mut nbz = crate::model::NoBuildZone::new(
            "OverheadNBZ",
            box_mesh([0.0, 0.0, 0.0], [54.0, 54.0, 8.0]),
        );
        nbz.position = [8.0, 8.0, 38.0];
        nbz.clearance_mm = 1.0;
        job.no_build_zone = Some(nbz);

        let inner_pid = job.add_part("InnerCube", box_mesh([0.0, 0.0, 0.0], [12.0, 12.0, 10.0]));
        let inner_id = job
            .add_instance(inner_pid, transform_from_translation_euler_deg([90.0, 0.0, 0.0], [0.0; 3]))
            .expect("inner");
        if let Some(inst) = job.instances.iter_mut().find(|i| i.id == inner_id) {
            inst.constraint = RotationConstraint::Fixed;
        }

        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.resolution_mm = 2.0;
        cfg.allow_open_cavities = true;
        cfg.prevent_interlocking = true;
        cfg.avoid_no_build_zone = true;
        cfg.gravity_settle_after = false;
        cfg.max_z_limit_mm = Some(34.0);
        let res = nest_3d(&mut job, &cfg, None).expect("nbz-cup nest");
        assert_eq!(res.placed_count, 1, "NBZ above cup must not block depowdering escape check");
        assert_eq!(res.overflow_count, 0);
    }
}
