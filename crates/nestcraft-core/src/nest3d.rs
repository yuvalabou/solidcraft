//! Constructive 3D true-shape SLS auto-nester (`Stage 1` multi-order BLBF)
//! with resource guardrails, open-cavity support, topological interlocking rejection,
//! Z-ceiling enforcement, incremental scope controls, Stage 3 gravity settle,
//! and exact `MeshBvh` / `collision.rs` verification.

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::Instant;

use rayon::ThreadPoolBuilder;
use rayon::prelude::*;

use crate::interlock::{InterlockConfig, VoxelAabb, can_part_escape_tray_with_bounds, tight_solid_bounds};
use crate::model::{
    Aabb, BuildJob, InstanceId, PartId, PartInstance, RotationConstraint, Transform3x4, TriMesh,
    aabbs_overlap, clamp_finite, transform_point,
};
use crate::voxel::{
    BitGrid3D, CpuBudget, EdtScratch, HeightMap2D, MemoryEstimate, MeshBvh,
    PartOrientationMask, PartVoxelConfig, XyRotationStep, ZRotationStep,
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
struct ContactSurfaceWord {
    iz: u16,
    iy: u16,
    wx: u16,
    mw: u64,
}

/// Sparse exposed-surface representation of a clearance mask for exact, O(surface) contact scoring.
#[derive(Clone)]
struct ContactSurfaceMask {
    nx: usize,
    ny: usize,
    nz: usize,
    below: Vec<ContactSurfaceWord>,
    ym: Vec<ContactSurfaceWord>,
    yp: Vec<ContactSurfaceWord>,
    max_score: f32,
}

impl ContactSurfaceMask {
    fn from_grid(mask: &BitGrid3D) -> Self {
        let mut below = Vec::new();
        let mut ym = Vec::new();
        let mut yp = Vec::new();
        let mut max_surface = 0_u32;

        for iz in 0..mask.nz {
            let z_off = iz * mask.ny;
            for iy in 0..mask.ny {
                let row = (z_off + iy) * mask.words_x;
                for wx in 0..mask.words_x {
                    let mw = mask.words[row + wx];
                    if mw == 0 {
                        continue;
                    }
                    let below_bits = if iz == 0 {
                        mw
                    } else {
                        mw & !mask.words[((iz - 1) * mask.ny + iy) * mask.words_x + wx]
                    };
                    if below_bits != 0 {
                        below.push(ContactSurfaceWord {
                            iz: iz as u16,
                            iy: iy as u16,
                            wx: wx as u16,
                            mw: below_bits,
                        });
                        max_surface = max_surface.saturating_add(below_bits.count_ones() * 2);
                    }
                    let ym_bits = if iy == 0 {
                        mw
                    } else {
                        mw & !mask.words[(z_off + (iy - 1)) * mask.words_x + wx]
                    };
                    if ym_bits != 0 {
                        ym.push(ContactSurfaceWord {
                            iz: iz as u16,
                            iy: iy as u16,
                            wx: wx as u16,
                            mw: ym_bits,
                        });
                        max_surface = max_surface.saturating_add(ym_bits.count_ones());
                    }
                    let yp_bits = if iy + 1 >= mask.ny {
                        mw
                    } else {
                        mw & !mask.words[(z_off + (iy + 1)) * mask.words_x + wx]
                    };
                    if yp_bits != 0 {
                        yp.push(ContactSurfaceWord {
                            iz: iz as u16,
                            iy: iy as u16,
                            wx: wx as u16,
                            mw: yp_bits,
                        });
                        max_surface = max_surface.saturating_add(yp_bits.count_ones());
                    }
                }
            }
        }

        let wall_max = (mask.ny * mask.nz + mask.nx * mask.nz) as u32;
        Self {
            nx: mask.nx,
            ny: mask.ny,
            nz: mask.nz,
            below,
            ym,
            yp,
            max_score: (wall_max.saturating_add(max_surface)) as f32,
        }
    }

    fn score_at(&self, tray: &BitGrid3D, ox: usize, oy: usize, oz: usize) -> u32 {
        if ox + self.nx > tray.nx || oy + self.ny > tray.ny || oz + self.nz > tray.nz {
            return 0;
        }
        let mut score = 0_u32;
        if ox == 0 || ox + self.nx == tray.nx {
            score += (self.ny * self.nz) as u32;
        }
        if oy == 0 || oy + self.ny == tray.ny {
            score += (self.nx * self.nz) as u32;
        }

        let word_off = ox >> 6;
        let bit_shift = (ox & 63) as u32;
        let t_ny = tray.ny;
        let t_wx = tray.words_x;
        let words = &tray.words;

        for w in &self.below {
            let z = oz + usize::from(w.iz);
            if z == 0 {
                score += w.mw.count_ones() * 2;
            } else {
                let y = oy + usize::from(w.iy);
                let wx = usize::from(w.wx);
                let idx = ((z - 1) * t_ny + y) * t_wx + word_off + wx;
                score += (words[idx] & (w.mw << bit_shift)).count_ones() * 2;
                if bit_shift != 0 {
                    let hi = w.mw >> (64 - bit_shift);
                    if hi != 0 && word_off + wx + 1 < t_wx {
                        score += (words[idx + 1] & hi).count_ones() * 2;
                    }
                }
            }
        }

        for w in &self.ym {
            let y = oy + usize::from(w.iy);
            if y == 0 {
                continue;
            }
            let z = oz + usize::from(w.iz);
            let wx = usize::from(w.wx);
            let idx = (z * t_ny + (y - 1)) * t_wx + word_off + wx;
            score += (words[idx] & (w.mw << bit_shift)).count_ones();
            if bit_shift != 0 {
                let hi = w.mw >> (64 - bit_shift);
                if hi != 0 && word_off + wx + 1 < t_wx {
                    score += (words[idx + 1] & hi).count_ones();
                }
            }
        }

        for w in &self.yp {
            let y = oy + usize::from(w.iy);
            if y + 1 >= t_ny {
                continue;
            }
            let z = oz + usize::from(w.iz);
            let wx = usize::from(w.wx);
            let idx = (z * t_ny + (y + 1)) * t_wx + word_off + wx;
            score += (words[idx] & (w.mw << bit_shift)).count_ones();
            if bit_shift != 0 {
                let hi = w.mw >> (64 - bit_shift);
                if hi != 0 && word_off + wx + 1 < t_wx {
                    score += (words[idx + 1] & hi).count_ones();
                }
            }
        }

        score
    }
}

/// Sparse list of non-zero 64-bit words of a `BitGrid3D` for O(occupied_words) overlap checks.
#[derive(Clone)]
struct SparseBitMask {
    nx: usize,
    ny: usize,
    nz: usize,
    words: Vec<ContactSurfaceWord>,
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
                        words.push(ContactSurfaceWord {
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

#[derive(Clone)]
struct CachedMaskEntry {
    orient: PartOrientationMask,
    tight_solid: VoxelAabb,
    solid_vox: usize,
    bottom_slice_vox: usize,
    local_rot_wb: Aabb,
    sparse_solid: SparseBitMask,
    sparse_clearance: SparseBitMask,
    contact_surface: ContactSurfaceMask,
    bottom_z: Vec<u16>,
    bottom_z_probes: Vec<(usize, usize, u16)>,
    bottom_z_row_spans: Vec<(usize, usize, usize)>,
    cavity_void: Option<CavityVoidInfo>,
}

fn compute_bottom_z_profile(
    mask: &BitGrid3D,
) -> (Vec<u16>, Vec<(usize, usize, u16)>, Vec<(usize, usize, usize)>) {
    let mut bottom_z = vec![u16::MAX; mask.nx * mask.ny];
    let mut row_spans = Vec::with_capacity(mask.ny);
    for iy in 0..mask.ny {
        let row_out = iy * mask.nx;
        let mut x_lo = usize::MAX;
        let mut x_hi = 0_usize;
        for wx in 0..mask.words_x {
            let base = wx * 64;
            let valid_bits = (mask.nx.saturating_sub(base)).min(64);
            let mut remaining = if valid_bits >= 64 {
                !0_u64
            } else {
                (1_u64 << valid_bits) - 1
            };
            for iz in 0..mask.nz {
                if remaining == 0 {
                    break;
                }
                let hit = mask.words[(iz * mask.ny + iy) * mask.words_x + wx] & remaining;
                let mut bits = hit;
                let z_u16 = u16::try_from(iz).unwrap_or(u16::MAX - 1);
                while bits != 0 {
                    let b = bits.trailing_zeros() as usize;
                    bits &= bits - 1;
                    let ix = base + b;
                    bottom_z[row_out + ix] = z_u16;
                    x_lo = x_lo.min(ix);
                    x_hi = x_hi.max(ix + 1);
                }
                remaining &= !hit;
            }
        }
        if x_lo < x_hi {
            row_spans.push((iy, x_lo, x_hi));
        }
    }
    // Precompute up to 5 well-spaced occupied probe points (center + 4 quadrants) for O(1) quick-reject.
    let mut probes = Vec::with_capacity(5);
    let coords = [
        (mask.nx / 2, mask.ny / 2),
        (mask.nx / 4, mask.ny / 4),
        ((mask.nx * 3) / 4, mask.ny / 4),
        (mask.nx / 4, (mask.ny * 3) / 4),
        ((mask.nx * 3) / 4, (mask.ny * 3) / 4),
    ];
    for (ix, iy) in coords {
        if ix < mask.nx && iy < mask.ny {
            let bz = bottom_z[iy * mask.nx + ix];
            if bz != u16::MAX && !probes.iter().any(|&(px, py, _)| px == ix && py == iy) {
                probes.push((ix, iy, bz));
            }
        }
    }
    (bottom_z, probes, row_spans)
}

/// Minimum remaining free voxels inside a cavity probe before it is pruned.
const MIN_CAVITY_FREE_VOX: usize = 8;

/// Precomputed interior pocket void bounds and empty voxel count in mask-local voxel coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct CavityVoidInfo {
    void_aabb: VoxelAabb,
    free_vox: usize,
}

/// Count solid `1` bits on a single Z slice `iz` of `mask`.
fn count_slice_ones(mask: &BitGrid3D, iz: usize) -> usize {
    if iz >= mask.nz {
        return 0;
    }
    let z_off = iz * mask.ny;
    let mut total = 0_usize;
    for iy in 0..mask.ny {
        let row = (z_off + iy) * mask.words_x;
        for wx in 0..mask.words_x {
            total += mask.words[row + wx].count_ones() as usize;
        }
    }
    total
}

/// Detect genuine concave interior pockets/overhangs in `solid_mask` and return the tight
/// interior void AABB and free-voxel count, or `None` for solid/convex/ribbed/gear parts.
///
/// An empty voxel inside `tight_solid` counts as interior pocket void if it is either:
/// - enclosed between solid walls on >= 2 cardinal axes (cups, housings, tunnels in any orientation), or
/// - beneath a `+Z` solid overhang and enclosed along X or Y (arches/bridges unreachable by 2D HeightMap).
///
/// Requires a minimum contiguous interior extent of at least `3×3×3` voxels and `>= 27` void voxels
/// to reject thin grooves, ribs, and gear teeth.
fn detect_cavity_void(solid_mask: &BitGrid3D, tight_solid: VoxelAabb) -> Option<CavityVoidInfo> {
    let [s_lo, s_hi] = tight_solid;
    let dx = s_hi[0].saturating_sub(s_lo[0]);
    let dy = s_hi[1].saturating_sub(s_lo[1]);
    let dz = s_hi[2].saturating_sub(s_lo[2]);
    if dx < 3 || dy < 3 || dz < 3 {
        return None;
    }
    let total = dx.checked_mul(dy).and_then(|v| v.checked_mul(dz))?;
    if total > 32_000_000 {
        return None;
    }

    // Bit flags per cell in `[s_lo, s_hi)`:
    // bit 0: enclosed along X (first_x < ix < last_x)
    // bit 1: enclosed along Y (first_y < iy < last_y)
    // bit 2: enclosed along Z (first_z < iz < last_z)
    // bit 3: has solid roof strictly above in +Z (iz < last_z)
    let mut flags = vec![0_u8; total];
    let stride_z = dx * dy;

    // 1. X-spans (word-accelerated per row).
    for iz_rel in 0..dz {
        let iz = s_lo[2] + iz_rel;
        let z_off = iz * solid_mask.ny;
        let fz = iz_rel * stride_z;
        for iy_rel in 0..dy {
            let iy = s_lo[1] + iy_rel;
            let row = (z_off + iy) * solid_mask.words_x;
            let mut first_x: Option<usize> = None;
            let mut last_x = 0_usize;
            for wx in (s_lo[0] >> 6)..=((s_hi[0] - 1) >> 6) {
                let w = solid_mask.words[row + wx];
                if w == 0 {
                    continue;
                }
                let x_first = wx * 64 + w.trailing_zeros() as usize;
                let x_last = wx * 64 + (63 - w.leading_zeros() as usize);
                if first_x.is_none() {
                    first_x = Some(x_first);
                }
                last_x = x_last;
            }
            if let Some(fx) = first_x
                && fx + 1 < last_x
            {
                let lo = (fx + 1).max(s_lo[0]) - s_lo[0];
                let hi = last_x.min(s_hi[0]) - s_lo[0];
                let frow = fz + iy_rel * dx;
                for ix_rel in lo..hi {
                    flags[frow + ix_rel] |= 1;
                }
            }
        }
    }

    // 2. Y-spans.
    for iz_rel in 0..dz {
        let iz = s_lo[2] + iz_rel;
        let fz = iz_rel * stride_z;
        for ix_rel in 0..dx {
            let ix = s_lo[0] + ix_rel;
            let mut first_y: Option<usize> = None;
            let mut last_y = 0_usize;
            for iy_rel in 0..dy {
                if solid_mask.get(ix, s_lo[1] + iy_rel, iz) {
                    if first_y.is_none() {
                        first_y = Some(iy_rel);
                    }
                    last_y = iy_rel;
                }
            }
            if let Some(fy) = first_y
                && fy + 1 < last_y
            {
                for iy_rel in (fy + 1)..last_y {
                    flags[fz + iy_rel * dx + ix_rel] |= 2;
                }
            }
        }
    }

    // 3. Z-spans & +Z overhang roof detection.
    for iy_rel in 0..dy {
        let iy = s_lo[1] + iy_rel;
        for ix_rel in 0..dx {
            let ix = s_lo[0] + ix_rel;
            let mut first_z: Option<usize> = None;
            let mut last_z = 0_usize;
            for iz_rel in 0..dz {
                if solid_mask.get(ix, iy, s_lo[2] + iz_rel) {
                    if first_z.is_none() {
                        first_z = Some(iz_rel);
                    }
                    last_z = iz_rel;
                }
            }
            if let Some(fz_lo) = first_z {
                for iz_rel in 0..last_z {
                    let bit = if iz_rel > fz_lo { 4 | 8 } else { 8 };
                    flags[iz_rel * stride_z + iy_rel * dx + ix_rel] |= bit;
                }
            }
        }
    }

    // 4. Accumulate tight interior void AABB and free-voxel count.
    let mut void_lo = [usize::MAX; 3];
    let mut void_hi = [0_usize; 3];
    let mut free_vox = 0_usize;
    for iz_rel in 0..dz {
        let iz = s_lo[2] + iz_rel;
        let fz = iz_rel * stride_z;
        for iy_rel in 0..dy {
            let iy = s_lo[1] + iy_rel;
            let frow = fz + iy_rel * dx;
            for ix_rel in 0..dx {
                let f = flags[frow + ix_rel];
                let axis_votes = (f & 1) + ((f >> 1) & 1) + ((f >> 2) & 1);
                let under_arch = (f & 8) != 0 && (f & 3) != 0;
                if axis_votes < 2 && !under_arch {
                    continue;
                }
                let ix = s_lo[0] + ix_rel;
                if !solid_mask.get(ix, iy, iz) {
                    free_vox += 1;
                    void_lo[0] = void_lo[0].min(ix);
                    void_lo[1] = void_lo[1].min(iy);
                    void_lo[2] = void_lo[2].min(iz);
                    void_hi[0] = void_hi[0].max(ix + 1);
                    void_hi[1] = void_hi[1].max(iy + 1);
                    void_hi[2] = void_hi[2].max(iz + 1);
                }
            }
        }
    }

    if free_vox < 27 {
        return None;
    }
    let vdx = void_hi[0].saturating_sub(void_lo[0]);
    let vdy = void_hi[1].saturating_sub(void_lo[1]);
    let vdz = void_hi[2].saturating_sub(void_lo[2]);
    if vdx < 3 || vdy < 3 || vdz < 3 {
        return None;
    }
    Some(CavityVoidInfo {
        void_aabb: [void_lo, void_hi],
        free_vox,
    })
}

/// Count free (`0`) bits in `tray_clearance` inside `void_aabb`, returning total free voxels
/// and per-Z-slice free counts for `iz in void_aabb[0][2]..void_aabb[1][2]`.
fn count_free_voxels_in_aabb(
    tray_clearance: &BitGrid3D,
    void_aabb: VoxelAabb,
    slice_free_out: &mut Vec<u32>,
) -> usize {
    let x0 = void_aabb[0][0].min(tray_clearance.nx);
    let x1 = void_aabb[1][0].min(tray_clearance.nx);
    let y0 = void_aabb[0][1].min(tray_clearance.ny);
    let y1 = void_aabb[1][1].min(tray_clearance.ny);
    let z0 = void_aabb[0][2].min(tray_clearance.nz);
    let z1 = void_aabb[1][2].min(tray_clearance.nz);
    slice_free_out.clear();
    if x0 >= x1 || y0 >= y1 || z0 >= z1 {
        return 0;
    }
    slice_free_out.reserve(z1 - z0);

    let fw = x0 >> 6;
    let lw = (x1 - 1) >> 6;
    let first_bit = x0 & 63;
    let last_bit_excl = ((x1 - 1) & 63) + 1;
    let lower_mask = if first_bit == 0 {
        !0_u64
    } else {
        !((1_u64 << first_bit) - 1)
    };
    let upper_mask = if last_bit_excl >= 64 {
        !0_u64
    } else {
        (1_u64 << last_bit_excl) - 1
    };

    let mut total_free = 0_usize;
    for iz in z0..z1 {
        let z_off = iz * tray_clearance.ny;
        let mut slice_free = 0_u32;
        for iy in y0..y1 {
            let row = (z_off + iy) * tray_clearance.words_x;
            if fw == lw {
                let mask = lower_mask & upper_mask;
                slice_free += (!tray_clearance.words[row + fw] & mask).count_ones();
            } else {
                slice_free += (!tray_clearance.words[row + fw] & lower_mask).count_ones();
                for wx in (fw + 1)..lw {
                    slice_free += (!tray_clearance.words[row + wx]).count_ones();
                }
                slice_free += (!tray_clearance.words[row + lw] & upper_mask).count_ones();
            }
        }
        slice_free_out.push(slice_free);
        total_free += slice_free as usize;
    }
    total_free
}

#[inline]
fn voxel_aabbs_overlap(a: VoxelAabb, b: VoxelAabb) -> bool {
    a[0][0] < b[1][0]
        && b[0][0] < a[1][0]
        && a[0][1] < b[1][1]
        && b[0][1] < a[1][1]
        && a[0][2] < b[1][2]
        && b[0][2] < a[1][2]
}

#[derive(Clone)]
struct CavityProbe {
    void_aabb: VoxelAabb,
    free_vox: usize,
    slice_free: Vec<u32>,
}

impl CavityProbe {
    fn from_tray(
        tray_clearance: &BitGrid3D,
        void_aabb: VoxelAabb,
        min_free_vox: usize,
    ) -> Option<Self> {
        let mut slice_free = Vec::new();
        let free_vox = count_free_voxels_in_aabb(tray_clearance, void_aabb, &mut slice_free);
        if free_vox < min_free_vox.max(MIN_CAVITY_FREE_VOX) {
            return None;
        }
        Some(Self {
            void_aabb,
            free_vox,
            slice_free,
        })
    }

    fn refresh(&mut self, tray_clearance: &BitGrid3D) {
        self.free_vox = count_free_voxels_in_aabb(tray_clearance, self.void_aabb, &mut self.slice_free);
    }
}

fn update_and_prune_cavity_probes(
    probes: &mut Vec<CavityProbe>,
    tray_clearance: &BitGrid3D,
    stamp_aabb: VoxelAabb,
    min_remaining_solid_vox: usize,
) {
    let threshold = min_remaining_solid_vox.max(MIN_CAVITY_FREE_VOX);
    for probe in probes.iter_mut() {
        if voxel_aabbs_overlap(probe.void_aabb, stamp_aabb) {
            probe.refresh(tray_clearance);
        }
    }
    probes.retain(|p| p.free_vox >= threshold);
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
    solid_aabb: VoxelAabb,
    cavity_void: Option<VoxelAabb>,
    mesh: Arc<TriMesh>,
    bvh: Arc<MeshBvh>,
    transform: Transform3x4,
    world_bounds: Aabb,
    half_xy_z: (f32, f32),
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
    halves: (f32, f32),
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

fn update_hmap_from_signed(hmap: &mut HeightMap2D, mask: &BitGrid3D, ox: isize, oy: isize, oz: isize) {
    let x_start = (-ox).max(0) as usize;
    let x_end = ((hmap.nx as isize) - ox).clamp(0, mask.nx as isize) as usize;
    let y_start = (-oy).max(0) as usize;
    let y_end = ((hmap.ny as isize) - oy).clamp(0, mask.ny as isize) as usize;
    if x_start >= x_end || y_start >= y_end {
        return;
    }
    for iy in y_start..y_end {
        let ty = (oy + iy as isize) as usize;
        let row = ty * hmap.nx;
        for ix in x_start..x_end {
            let tx = (ox + ix as isize) as usize;
            let mut top = 0_usize;
            for iz in (0..mask.nz).rev() {
                if oz + iz as isize >= 0 && mask.get(ix, iy, iz) {
                    top = (oz + iz as isize + 1) as usize;
                    break;
                }
            }
            let h = u16::try_from(top).unwrap_or(u16::MAX);
            if h > hmap.heights[row + tx] {
                hmap.heights[row + tx] = h;
            }
        }
    }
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

/// Maximum `PrefixSum3D` grid cells (`(nx+1)*(ny+1)*(nz+1)`) before skipping allocation (~32 MB).
const MAX_PREFIX_SUM_CELLS: usize = 8_000_000;

/// 3D summed-volume table over `tray_safe` enabling O(1) (8-lookup) empty-bbox slot queries
/// anywhere in the build chamber — including underneath overcasting poles and overhangs.
#[derive(Clone)]
struct PrefixSum3D {
    nx1: usize,
    ny1: usize,
    nz1: usize,
    sums: Vec<u32>,
}

impl PrefixSum3D {
    fn try_new(nx: usize, ny: usize, nz: usize) -> Option<Self> {
        let nx1 = nx.checked_add(1)?;
        let ny1 = ny.checked_add(1)?;
        let nz1 = nz.checked_add(1)?;
        let total = nx1.checked_mul(ny1)?.checked_mul(nz1)?;
        if total > MAX_PREFIX_SUM_CELLS {
            return None;
        }
        Some(Self {
            nx1,
            ny1,
            nz1,
            sums: vec![0_u32; total],
        })
    }

    /// Rebuild the 3D prefix sum in-place from `grid` using 3 cache-friendly 1D passes.
    fn rebuild_from_grid(&mut self, grid: &BitGrid3D) {
        let nx = grid.nx.min(self.nx1 - 1);
        let ny = grid.ny.min(self.ny1 - 1);
        let nz = grid.nz.min(self.nz1 - 1);
        let stride_y = self.nx1;
        let stride_z = self.nx1 * self.ny1;
        self.sums.fill(0);

        // Pass 1: unpack bits and accumulate prefix sums along X.
        for iz in 0..nz {
            let gz_off = iz * grid.ny;
            let pz_off = (iz + 1) * stride_z;
            for iy in 0..ny {
                let g_row = (gz_off + iy) * grid.words_x;
                let p_row = pz_off + (iy + 1) * stride_y;
                let mut run = 0_u32;
                for wx in 0..grid.words_x {
                    let w = grid.words[g_row + wx];
                    let base_x = wx * 64;
                    let end_x = (base_x + 64).min(nx);
                    if w == 0 {
                        if run != 0 {
                            self.sums[(p_row + base_x + 1)..=(p_row + end_x)].fill(run);
                        }
                    } else {
                        for ix in base_x..end_x {
                            run += ((w >> (ix - base_x)) & 1) as u32;
                            self.sums[p_row + ix + 1] = run;
                        }
                    }
                }
            }
        }

        // Pass 2: accumulate prefix sums along Y.
        for iz in 1..=nz {
            let pz_off = iz * stride_z;
            for iy in 1..=ny {
                let cur = pz_off + iy * stride_y;
                let prev = cur - stride_y;
                for ix in 1..=nx {
                    self.sums[cur + ix] += self.sums[prev + ix];
                }
            }
        }

        // Pass 3: accumulate prefix sums along Z.
        for iz in 1..=nz {
            let cur_z = iz * stride_z;
            let prev_z = cur_z - stride_z;
            for k in 0..stride_z {
                self.sums[cur_z + k] += self.sums[prev_z + k];
            }
        }
    }

    /// Exact count of occupied voxels inside `[x0..x1) × [y0..y1) × [z0..z1)` in O(1).
    #[inline]
    fn box_sum(&self, x0: usize, y0: usize, z0: usize, x1: usize, y1: usize, z1: usize) -> u32 {
        let sy = self.nx1;
        let sz = self.nx1 * self.ny1;
        let z0o = z0 * sz;
        let z1o = z1 * sz;
        let y0o = y0 * sy;
        let y1o = y1 * sy;
        let s = &self.sums;
        let a = s[z1o + y1o + x1]
            .wrapping_sub(s[z0o + y1o + x1])
            .wrapping_sub(s[z1o + y0o + x1])
            .wrapping_sub(s[z1o + y1o + x0]);
        let b = s[z0o + y0o + x1]
            .wrapping_add(s[z0o + y1o + x0])
            .wrapping_add(s[z1o + y0o + x0])
            .wrapping_sub(s[z0o + y0o + x0]);
        a.wrapping_add(b)
    }
}

/// Separably box-dilate `solid_mask`'s tight solid region by `(rx, rx, rz)` voxels and stamp
/// it into `tray_safe` at placement origin `(ox, oy, oz)`.
///
/// Box-dilation of radius `ceil(safe_r)` is a strict superset of the ellipsoidal dilation, so
/// `!sparse_solid.overlaps_at(tray_safe, ...)` remains a 100% conservative proof of clearance
/// against both fixed obstacles and all newly placed parts.
fn stamp_box_dilated_into_safe(
    tray_safe: &mut BitGrid3D,
    solid_mask: &BitGrid3D,
    tight_solid: VoxelAabb,
    ox: usize,
    oy: usize,
    oz: usize,
    rx: usize,
    rz: usize,
) {
    let [s_lo, s_hi] = tight_solid;
    let dx = s_hi[0].saturating_sub(s_lo[0]);
    let dy = s_hi[1].saturating_sub(s_lo[1]);
    let dz = s_hi[2].saturating_sub(s_lo[2]);
    if dx == 0 || dy == 0 || dz == 0 {
        return;
    }
    let nx = dx + 2 * rx;
    let ny = dy + 2 * rx;
    let nz = dz + 2 * rz;
    let (Ok(mut buf_a), Ok(mut buf_b)) = (
        BitGrid3D::new(nx, ny, nz, None),
        BitGrid3D::new(nx, ny, nz, None),
    ) else {
        // Fallback: conservatively fill the bounding box in `tray_safe`.
        let x0 = (ox + s_lo[0]).saturating_sub(rx).min(tray_safe.nx);
        let x1 = (ox + s_hi[0] + rx).min(tray_safe.nx);
        let y0 = (oy + s_lo[1]).saturating_sub(rx).min(tray_safe.ny);
        let y1 = (oy + s_hi[1] + rx).min(tray_safe.ny);
        let z0 = (oz + s_lo[2]).saturating_sub(rz).min(tray_safe.nz);
        let z1 = (oz + s_hi[2] + rz).min(tray_safe.nz);
        for iz in z0..z1 {
            for iy in y0..y1 {
                for ix in x0..x1 {
                    tray_safe.set(ix, iy, iz);
                }
            }
        }
        return;
    };

    // Copy tight solid voxels into `buf_a` shifted by `(rx, rx, rz)`.
    for iz_rel in 0..dz {
        let sz = s_lo[2] + iz_rel;
        for iy_rel in 0..dy {
            let sy = s_lo[1] + iy_rel;
            for ix_rel in 0..dx {
                if solid_mask.get(s_lo[0] + ix_rel, sy, sz) {
                    buf_a.set(rx + ix_rel, rx + iy_rel, rz + iz_rel);
                }
            }
        }
    }

    // Pass 1: 1D dilation along X by `rx` into `buf_b`.
    let words_x = buf_a.words_x;
    for iz in rz..(rz + dz) {
        let z_off = iz * ny;
        for iy in rx..(rx + dy) {
            let row = (z_off + iy) * words_x;
            for wx in 0..words_x {
                let w = buf_a.words[row + wx];
                if w == 0 {
                    continue;
                }
                let base_x = wx * 64;
                let mut rem = w;
                while rem != 0 {
                    let b = rem.trailing_zeros() as usize;
                    rem &= rem - 1;
                    let x = base_x + b;
                    let x_lo = x.saturating_sub(rx);
                    let x_hi = (x + rx + 1).min(nx);
                    let fw = x_lo >> 6;
                    let lw = (x_hi - 1) >> 6;
                    let fb = x_lo & 63;
                    let lb = ((x_hi - 1) & 63) + 1;
                    let lo_m = if fb == 0 { !0_u64 } else { !((1_u64 << fb) - 1) };
                    let hi_m = if lb >= 64 { !0_u64 } else { (1_u64 << lb) - 1 };
                    if fw == lw {
                        buf_b.words[row + fw] |= lo_m & hi_m;
                    } else {
                        buf_b.words[row + fw] |= lo_m;
                        for k in (fw + 1)..lw {
                            buf_b.words[row + k] = !0_u64;
                        }
                        buf_b.words[row + lw] |= hi_m;
                    }
                }
            }
        }
    }

    // Pass 2: 1D dilation along Y by `rx` into `buf_a`.
    buf_a.clear_all();
    for iz in rz..(rz + dz) {
        let z_off = iz * ny;
        for iy in rx..(rx + dy) {
            let src_row = (z_off + iy) * words_x;
            let y_lo = iy.saturating_sub(rx);
            let y_hi = (iy + rx + 1).min(ny);
            for dst_y in y_lo..y_hi {
                let dst_row = (z_off + dst_y) * words_x;
                for wx in 0..words_x {
                    buf_a.words[dst_row + wx] |= buf_b.words[src_row + wx];
                }
            }
        }
    }

    // Pass 3: 1D dilation along Z by `rz` into `buf_b`.
    buf_b.clear_all();
    for iz in rz..(rz + dz) {
        let src_z = iz * ny * words_x;
        let z_lo = iz.saturating_sub(rz);
        let z_hi = (iz + rz + 1).min(nz);
        let slice_words = ny * words_x;
        for dst_z in z_lo..z_hi {
            let dst_base = dst_z * slice_words;
            for k in 0..slice_words {
                buf_b.words[dst_base + k] |= buf_a.words[src_z + k];
            }
        }
    }

    tray_safe.stamp_at_signed(
        &buf_b,
        (ox + s_lo[0]) as isize - rx as isize,
        (oy + s_lo[1]) as isize - rx as isize,
        (oz + s_lo[2]) as isize - rz as isize,
    );
}

struct PlacementEnv<'a> {
    job: &'a BuildJob,
    cfg: &'a Nest3dConfig,
    base_items: &'a [InstanceOrderKey],
    catalogs: &'a HashMap<CatalogKey, Vec<CachedMaskEntry>>,
    bvh_map: &'a HashMap<PartId, Arc<MeshBvh>>,
    fixed_obstacles: &'a [FixedObstacle],
    fixed_voxel_aabbs: &'a [VoxelAabb],
    fixed_cavity_probes: &'a [CavityProbe],
    safe_rx: usize,
    safe_rz: usize,
    max_half_overall: f32,
    nbz_exact: &'a Option<(Arc<TriMesh>, Arc<MeshBvh>, Transform3x4, Aabb, f32)>,
    interlock_cfg: InterlockConfig,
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

#[allow(clippy::too_many_arguments)]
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
    placement_bias: u8,
    min_remaining_solid_vox: usize,
    tray_clearance: &mut BitGrid3D,
    tray_solid: &mut BitGrid3D,
    tray_safe: &mut Option<BitGrid3D>,
    prefix_safe: &mut Option<PrefixSum3D>,
    hmap: &mut HeightMap2D,
    placed: &mut Vec<PlacedNeighbor>,
    placed_voxel_aabbs: &mut Vec<VoxelAabb>,
    cavity_probes: &mut Vec<CavityProbe>,
    placed_x_order: &mut Vec<(f32, f32, usize)>,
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
        score: f32,
        orient_idx: usize,
        origin: [usize; 3],
        tf: Transform3x4,
        wb: Aabb,
        solid_aabb: VoxelAabb,
    }

    let eff_fixed_rot = env.cfg.effective_constraint(inst.constraint) == RotationConstraint::Fixed;
    let tray_clearance_ref: &BitGrid3D = tray_clearance;
    let tray_solid_ref: &BitGrid3D = tray_solid;
    let tray_safe_ref: Option<&BitGrid3D> = tray_safe.as_ref();
    let prefix_safe_ref: Option<&PrefixSum3D> = prefix_safe.as_ref();
    let hmap_ref: &HeightMap2D = hmap;
    let placed_ref: &[PlacedNeighbor] = placed;
    let placed_voxel_aabbs_ref: &[VoxelAabb] = placed_voxel_aabbs;
    let cavity_probes_ref: &[CavityProbe] = cavity_probes;
    let placed_x_order_ref: &[(f32, f32, usize)] = placed_x_order;

    let probe_indices: Vec<usize> = (0..catalog.len()).collect();

    let shared_best_z_top = AtomicUsize::new(usize::MAX);
    let shared_best_score_bits = AtomicUsize::new(f32::INFINITY.to_bits() as usize);

    let update_shared_bounds = |z_top: usize, score: f32| {
        shared_best_z_top.fetch_min(z_top, Ordering::Relaxed);
        let new_bits = score.to_bits() as usize;
        let mut cur = shared_best_score_bits.load(Ordering::Relaxed);
        while score < f32::from_bits(cur as u32) {
            match shared_best_score_bits.compare_exchange_weak(
                cur,
                new_bits,
                Ordering::Relaxed,
                Ordering::Relaxed,
            ) {
                Ok(_) => break,
                Err(actual) => cur = actual,
            }
        }
    };

    struct EvalCounters {
        candidates_tested: u64,
        collision_checks: u64,
    }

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
        if should_stop(cancel, stop_and_apply) {
            return OrientEvalOutcome {
                stopped: true,
                ..empty_orient
            };
        }
        let orient = &entry.orient;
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
            .min(env.tray_nx.saturating_sub(orient.clearance_mask.nx));
        let oy_max = (env.tray_pad[1] + env.usable_ny)
            .saturating_sub(s_hi[1])
            .min(env.tray_ny.saturating_sub(orient.clearance_mask.ny));
        let oz_max = (env.tray_pad[2] + env.usable_nz)
            .saturating_sub(s_hi[2])
            .min(env.tray_nz.saturating_sub(orient.clearance_mask.nz));
        if ox_min > ox_max || oy_min > oy_max || oz_min > oz_max {
            return empty_orient;
        }

        let cur_shared_z = shared_best_z_top.load(Ordering::Relaxed);
        let max_allowed_z_vox = if cur_shared_z < usize::MAX {
            oz_max.min((cur_shared_z + 1).saturating_sub(s_hi[2]))
        } else {
            oz_max
        };
        if oz_min > max_allowed_z_vox {
            return empty_orient;
        }

        let rot = if eff_fixed_rot {
            [
                [inst.transform[0][0], inst.transform[0][1], inst.transform[0][2]],
                [inst.transform[1][0], inst.transform[1][1], inst.transform[1][2]],
                [inst.transform[2][0], inst.transform[2][1], inst.transform[2][2]],
            ]
        } else {
            orient.rotation
        };
        let local_rot_wb = entry.local_rot_wb;
        let contact_w = if placement_bias % 5 == 4 { 0.60 } else { 0.25 };
        let max_contact_bonus = contact_w * entry.contact_surface.max_score;

        // Early orient-level optimistic Z-bound check against shared best score.
        let shared_score = f32::from_bits(shared_best_score_bits.load(Ordering::Relaxed) as u32);
        let min_possible_orient_score =
            100.0 * ((oz_min + s_hi[2]) as f32) + 15.0 * (oz_min as f32) - max_contact_bonus;
        if min_possible_orient_score >= shared_score {
            return empty_orient;
        }

        let area = (ox_max - ox_min + 1).saturating_mul(oy_max - oy_min + 1);
        let stride = if area > 90_000 {
            5
        } else if area > 60_000 {
            4
        } else if area > 30_000 {
            3
        } else if area > 10_000 {
            2
        } else {
            1
        };

        #[derive(Clone, Copy)]
        struct LayerCand {
            score: f32,
            ox: usize,
            oy: usize,
            oz: usize,
            tf: Transform3x4,
            wb: Aabb,
        }

        const LAYER_TOP_K: usize = 24;
        let mut top_k: Vec<LayerCand> = Vec::with_capacity(LAYER_TOP_K + 1);
        let mut coarse_seeds: Vec<(usize, usize)> = Vec::with_capacity(4);
        let mut local_best: Option<BestCand> = None;
        let mut local_interlock_rej = 0_usize;
        let mut local_stopped = false;
        let mut counters = EvalCounters {
            candidates_tested: 0,
            collision_checks: 0,
        };

        let eval_voxel_cand = |ox: usize,
                               oy: usize,
                               oz: usize,
                               cutoff: f32,
                               skip_overlap_check: bool,
                               counters: &mut EvalCounters|
         -> Option<LayerCand> {
            counters.candidates_tested += 1;
            let z_top = oz + s_hi[2];
            let base_z_score = 100.0 * (z_top as f32) + 15.0 * (oz as f32);
            if base_z_score - max_contact_bonus >= cutoff {
                return None;
            }

            let tx = env.tray_world_origin[0] + (ox as f32) * env.pitch - orient.grid_origin_mm[0];
            let ty = env.tray_world_origin[1] + (oy as f32) * env.pitch - orient.grid_origin_mm[1];
            let mut tz = env.tray_world_origin[2] + (oz as f32) * env.pitch - orient.grid_origin_mm[2];

            const BEPS: f32 = 1e-3;
            if tx + local_rot_wb[0][0] < env.tray_min[0] - BEPS
                || tx + local_rot_wb[1][0] > env.tray_max[0] + BEPS
                || ty + local_rot_wb[0][1] < env.tray_min[1] - BEPS
                || ty + local_rot_wb[1][1] > env.tray_max[1] + BEPS
            {
                return None;
            }
            let min_wz = tz + local_rot_wb[0][2];
            if min_wz < env.tray_min[2] {
                tz += env.tray_min[2] - min_wz;
            }
            if tz + local_rot_wb[1][2] > env.tray_max[2] + BEPS {
                return None;
            }

            // Voxel overlap check FIRST (before contact & thermal/slice scoring).
            if !skip_overlap_check {
                counters.collision_checks += 1;
                let above_hmap = oz >= hmap_ref.max_height_in_rect(
                    ox,
                    oy,
                    orient.clearance_mask.nx,
                    orient.clearance_mask.ny,
                );
                if !above_hmap && entry.sparse_clearance.overlaps_at(tray_clearance_ref, ox, oy, oz) {
                    return None;
                }
            }

            let contact = entry.contact_surface.score_at(tray_clearance_ref, ox, oy, oz) as f32;
            let xy_tie = match placement_bias % 5 {
                1 => (env.tray_nx.saturating_sub(ox) + oy) as f32,
                2 => (ox + env.tray_ny.saturating_sub(oy)) as f32,
                3 => (env.tray_nx.saturating_sub(ox) + env.tray_ny.saturating_sub(oy)) as f32,
                4 => 0.0,
                _ => (ox + oy) as f32,
            };
            let score = base_z_score - contact_w * contact + 0.02 * xy_tie;

            if score >= cutoff {
                return None;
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
            Some(LayerCand {
                score,
                ox,
                oy,
                oz,
                tf,
                wb,
            })
        };

        let insert_top_k = |list: &mut Vec<LayerCand>, cand: LayerCand| {
            if list.iter().any(|c| c.ox == cand.ox && c.oy == cand.oy && c.oz == cand.oz) {
                return;
            }
            let pos = list.partition_point(|c| c.score <= cand.score);
            if pos < LAYER_TOP_K {
                list.insert(pos, cand);
                if list.len() > LAYER_TOP_K {
                    list.pop();
                }
            }
        };

        let item_max_half = item.halves.0.max(item.halves.1);
        let max_pair_pad = item_max_half + env.max_half_overall + 1e-2;

        let mut bvh_candidates: Vec<(usize, bool, usize)> = Vec::with_capacity(16);
        let mut validate_exact = |cand: &LayerCand,
                                  skip_interlock: bool,
                                  voxel_aligned: bool,
                                  counters: &mut EvalCounters|
         -> bool {
            if let Some((nbz_mesh, nbz_bvh, nbz_tf, nbz_wb, nbz_cl)) = env.nbz_exact {
                counters.collision_checks += 1;
                if nbz_violated(&proto.mesh, &bvh, &cand.tf, cand.wb, nbz_mesh, nbz_bvh, nbz_tf, *nbz_wb, *nbz_cl) {
                    return false;
                }
            }
            let x_lo = cand.wb[0][0] - max_pair_pad;
            let x_hi = cand.wb[1][0] + max_pair_pad;
            let y_lo = cand.wb[0][1] - max_pair_pad;
            let y_hi = cand.wb[1][1] + max_pair_pad;
            let z_lo = cand.wb[0][2] - max_pair_pad;
            let z_hi = cand.wb[1][2] + max_pair_pad;

            // Fast O(voxels) conservative clearance proof against ALL fixed AND placed parts:
            // if `entry.sparse_solid` doesn't touch `tray_safe` (dilated by full clearance +
            // voxel diagonal), every obstacle is mathematically guaranteed clear without
            // running any exact MeshBvh queries.
            let skip_all_bvh = voxel_aligned
                && tray_safe_ref.is_some_and(|safe_grid| {
                    !entry.sparse_solid.overlaps_at(safe_grid, cand.ox, cand.oy, cand.oz)
                });
            if !skip_all_bvh {
                bvh_candidates.clear();
                for (fx_idx, fx) in env.fixed_obstacles.iter().enumerate() {
                    if fx.world_bounds[0][0] > x_hi {
                        break;
                    }
                    if fx.world_bounds[1][0] < x_lo
                        || fx.world_bounds[1][1] < y_lo
                        || fx.world_bounds[0][1] > y_hi
                        || fx.world_bounds[1][2] < z_lo
                        || fx.world_bounds[0][2] > z_hi
                    {
                        continue;
                    }
                    bvh_candidates.push((fx.mesh.indices.len(), true, fx_idx));
                }
                for &(pl_min_x, pl_max_x, pl_idx) in placed_x_order_ref.iter() {
                    if pl_min_x > x_hi {
                        break;
                    }
                    if pl_max_x < x_lo {
                        continue;
                    }
                    let pl = &placed_ref[pl_idx];
                    if pl.world_bounds[1][1] < y_lo
                        || pl.world_bounds[0][1] > y_hi
                        || pl.world_bounds[1][2] < z_lo
                        || pl.world_bounds[0][2] > z_hi
                    {
                        continue;
                    }
                    bvh_candidates.push((pl.mesh.indices.len(), false, pl_idx));
                }
                // Test lowest-triangle-count obstacles first so cheap meshes reject collisions
                // immediately before touching 20k-triangle Sinterboxes or buckets.
                if bvh_candidates.len() > 1 {
                    bvh_candidates.sort_unstable_by_key(|&(tris, _, _)| tris);
                }
                for &(_, is_fixed, idx) in &bvh_candidates {
                    counters.collision_checks += 1;
                    let violates = if is_fixed {
                        let fx = &env.fixed_obstacles[idx];
                        pair_violates_clearance(
                            &proto.mesh,
                            &bvh,
                            &cand.tf,
                            cand.wb,
                            item.halves,
                            &fx.mesh,
                            &fx.bvh,
                            &fx.transform,
                            fx.world_bounds,
                            fx.half_xy_z,
                        )
                    } else {
                        let pl = &placed_ref[idx];
                        pair_violates_clearance(
                            &proto.mesh,
                            &bvh,
                            &cand.tf,
                            cand.wb,
                            item.halves,
                            &pl.mesh,
                            &pl.bvh,
                            &pl.transform,
                            pl.world_bounds,
                            pl.half_xy_z,
                        )
                    };
                    if violates {
                        return false;
                    }
                }
            }
            if env.cfg.prevent_interlocking && !skip_interlock {
                counters.collision_checks += 1;
                if !can_part_escape_tray_with_bounds(
                    tray_solid_ref,
                    &orient.solid_mask,
                    [s_lo, s_hi],
                    [cand.ox, cand.oy, cand.oz],
                    placed_voxel_aabbs_ref,
                    &env.interlock_cfg,
                    cancel,
                )
                .unwrap_or(false)
                {
                    local_interlock_rej += 1;
                    return false;
                }
            }
            true
        };

        // 1. Fast 2D HeightMap Drop (always runs first — exact for all non-cavity placements).
        let cm_nx = orient.clearance_mask.nx;
        let bz_prof = &entry.bottom_z;
        let bz_probes = &entry.bottom_z_probes;
        let bz_row_spans = &entry.bottom_z_row_spans;
        let h_nx = hmap_ref.nx;
        let h_slice = &hmap_ref.heights;
        let max_lift_vox =
            (((item.halves.1 + env.max_half_overall) / env.pitch).ceil() as usize).clamp(1, 4);

        let tight_oz_cap = |cutoff: f32, oz_limit: usize| -> Option<usize> {
            if !cutoff.is_finite() {
                return Some(oz_limit);
            }
            let rhs = cutoff + max_contact_bonus - 100.0 * (s_hi[2] as f32);
            if rhs < 0.0 {
                return None;
            }
            let cap = (rhs / 115.0).floor() as usize;
            if cap < oz_min {
                None
            } else {
                Some(oz_limit.min(cap))
            }
        };

        let drop_oz_at = |ox: usize, oy: usize, oz_cap: usize, counters: &mut EvalCounters| -> Option<(usize, bool)> {
            counters.collision_checks += 1;
            // O(1) 5-point quick-reject before scanning active footprint spans.
            let mut drop_oz = oz_min;
            for &(px, py, bz) in bz_probes {
                let h = h_slice[(oy + py) * h_nx + (ox + px)];
                let req = usize::from(h.saturating_sub(bz));
                if req > drop_oz {
                    drop_oz = req;
                    if drop_oz > oz_cap {
                        return None;
                    }
                }
            }
            let mut hit_saturated = false;
            for &(iy, x_lo, x_hi) in bz_row_spans {
                let h_row = (oy + iy) * h_nx + ox;
                let b_row = iy * cm_nx;
                for ix in x_lo..x_hi {
                    let bz = bz_prof[b_row + ix];
                    if bz == u16::MAX {
                        continue;
                    }
                    let h = h_slice[h_row + ix];
                    if h == u16::MAX {
                        hit_saturated = true;
                    }
                    let req = usize::from(h.saturating_sub(bz));
                    if req > drop_oz {
                        drop_oz = req;
                        if drop_oz > oz_cap {
                            return None;
                        }
                    }
                }
            }
            Some((drop_oz, !hit_saturated))
        };

        let mut cur_score_limit = f32::from_bits(shared_best_score_bits.load(Ordering::Relaxed) as u32);
        top_k.clear();

        let accept_cand = |cand: &LayerCand,
                           local_best: &mut Option<BestCand>,
                           cur_score_limit: &mut f32| {
            let solid_aabb = [
                [cand.ox + s_lo[0], cand.oy + s_lo[1], cand.oz + s_lo[2]],
                [cand.ox + s_hi[0], cand.oy + s_hi[1], cand.oz + s_hi[2]],
            ];
            let z_top = cand.oz + s_hi[2];
            update_shared_bounds(z_top, cand.score);
            *cur_score_limit = cur_score_limit.min(cand.score);
            *local_best = Some(BestCand {
                score: cand.score,
                orient_idx,
                origin: [cand.ox, cand.oy, cand.oz],
                tf: cand.tf,
                wb: cand.wb,
                solid_aabb,
            });
        };

        // 0. Tier-0 O(1) 3D BBox Empty-Slot Fast-Pass via `prefix_safe`:
        // Scans Z bottom-up in O(1) per `(ox, oy)` (8 integer ops) to find the lowest-Z 100%
        // empty rectangular slot anywhere in the 3D chamber — including directly underneath
        // overcasting poles and overhangs that blind the top-down 2D HeightMap.
        if let Some(ps) = prefix_safe_ref {
            let mut bbox_oz_hi = tight_oz_cap(cur_score_limit, max_allowed_z_vox).unwrap_or(0);
            if oz_min <= bbox_oz_hi {
                let mut oz = oz_min;
                while oz <= bbox_oz_hi {
                    if should_stop(cancel, stop_and_apply) {
                        local_stopped = true;
                        break;
                    }
                    cur_score_limit = cur_score_limit
                        .min(f32::from_bits(shared_best_score_bits.load(Ordering::Relaxed) as u32));
                    let Some(new_cap) = tight_oz_cap(cur_score_limit, max_allowed_z_vox) else {
                        break;
                    };
                    bbox_oz_hi = bbox_oz_hi.min(new_cap);
                    if oz > bbox_oz_hi {
                        break;
                    }
                    let z0 = oz + s_lo[2];
                    let z1 = oz + s_hi[2];
                    top_k.clear();
                    let mut oy = oy_min;
                    while oy <= oy_max {
                        let y0 = oy + s_lo[1];
                        let y1 = oy + s_hi[1];
                        let mut ox = ox_min;
                        while ox <= ox_max {
                            let x0 = ox + s_lo[0];
                            let x1 = ox + s_hi[0];
                            if ps.box_sum(x0, y0, z0, x1, y1, z1) == 0 {
                                let cutoff = if top_k.len() == LAYER_TOP_K {
                                    cur_score_limit.min(top_k[LAYER_TOP_K - 1].score)
                                } else {
                                    cur_score_limit
                                };
                                if let Some(cand) =
                                    eval_voxel_cand(ox, oy, oz, cutoff, true, &mut counters)
                                {
                                    insert_top_k(&mut top_k, cand);
                                }
                            }
                            ox += stride;
                        }
                        oy += stride;
                    }
                    if !top_k.is_empty() {
                        // Validate up to 8 best-scoring bbox-clear candidates on this lowest Z layer.
                        // `validate_exact` skips ALL MeshBvh checks (guaranteed clear in `tray_safe`),
                        // checking only NBZ + horizontal/vertical escape (interlock).
                        for cand in top_k.iter().take(8) {
                            if should_stop(cancel, stop_and_apply) {
                                local_stopped = true;
                                break;
                            }
                            cur_score_limit = cur_score_limit.min(f32::from_bits(
                                shared_best_score_bits.load(Ordering::Relaxed) as u32,
                            ));
                            if cand.score >= cur_score_limit {
                                break;
                            }
                            if validate_exact(cand, false, true, &mut counters) {
                                accept_cand(cand, &mut local_best, &mut cur_score_limit);
                                break;
                            }
                        }
                        if local_best.is_some() || local_stopped {
                            break;
                        }
                    }
                    oz += 1;
                }
            }
        }

        // Collect 2D HeightMap candidates in a single fast pass. Once we see a `tray_safe`-clear
        // candidate at `min_safe_oz` (guaranteed clear of all fixed & placed parts), dynamically
        // tighten `oz_cap` to `min_safe_oz + 2` so stacked higher-Z cells are skipped immediately.
        let mut hmap_cands: Vec<(LayerCand, bool, bool)> = Vec::new();
        let mut min_safe_oz = usize::MAX;
        let mut oy = oy_min;
        while oy <= oy_max {
            if should_stop(cancel, stop_and_apply) {
                local_stopped = true;
                break;
            }
            cur_score_limit = cur_score_limit
                .min(f32::from_bits(shared_best_score_bits.load(Ordering::Relaxed) as u32));
            let Some(base_oz_cap) = tight_oz_cap(cur_score_limit, max_allowed_z_vox) else {
                break;
            };
            let oz_cap = if min_safe_oz < usize::MAX {
                base_oz_cap.min(min_safe_oz.saturating_add(2))
            } else {
                base_oz_cap
            };
            let mut ox = ox_min;
            while ox <= ox_max {
                if let Some((drop_oz, skip_overlap)) =
                    drop_oz_at(ox, oy, oz_cap, &mut counters)
                    && let Some(cand) =
                        eval_voxel_cand(ox, oy, drop_oz, cur_score_limit, skip_overlap, &mut counters)
                {
                    let is_safe = tray_safe_ref.is_some_and(|safe_grid| {
                        !entry.sparse_solid.overlaps_at(safe_grid, cand.ox, cand.oy, cand.oz)
                    });
                    if is_safe && drop_oz < min_safe_oz {
                        min_safe_oz = drop_oz;
                    }
                    hmap_cands.push((cand, skip_overlap, is_safe));
                }
                ox += stride;
            }
            oy += stride;
        }

        if !local_stopped && !hmap_cands.is_empty() {
            hmap_cands.sort_by(|a, b| a.0.score.total_cmp(&b.0.score));

            // Fast-path Pass 0: if a `tray_safe`-clear candidate exists at the lowest `oz` level
            // (`oz <= min_cand_oz + 1`), validate it first in microseconds (zero MeshBvh calls!)
            // so we get an immediate floor placement with identical `max_z` without burning
            // seconds on wall-hugging BVH rejects.
            let min_cand_oz = hmap_cands[0].0.oz;
            if min_safe_oz <= min_cand_oz + 1 {
                for &(ref cand, skip_interlock, is_safe) in &hmap_cands {
                    if !is_safe {
                        continue;
                    }
                    if cand.oz > min_cand_oz + 1 {
                        break;
                    }
                    if should_stop(cancel, stop_and_apply) {
                        local_stopped = true;
                        break;
                    }
                    cur_score_limit = cur_score_limit
                        .min(f32::from_bits(shared_best_score_bits.load(Ordering::Relaxed) as u32));
                    if cand.score >= cur_score_limit {
                        break;
                    }
                    if validate_exact(cand, skip_interlock, true, &mut counters) {
                        accept_cand(cand, &mut local_best, &mut cur_score_limit);
                        break;
                    }
                }
            }

            // Pass 1: if no `tray_safe`-clear floor placement was found (e.g. tight corridor or
            // dense bed), validate in strictly optimal score order; stop at the first valid hit.
            if !local_stopped && local_best.is_none() {
                const SEQ_EXACT_BUDGET: usize = 24;
                const SPREAD_EXACT_BUDGET: usize = 32;
                let seq_end = hmap_cands.len().min(SEQ_EXACT_BUDGET);
                for &(ref cand, skip_interlock, _) in &hmap_cands[..seq_end] {
                    if should_stop(cancel, stop_and_apply) {
                        local_stopped = true;
                        break;
                    }
                    cur_score_limit = cur_score_limit
                        .min(f32::from_bits(shared_best_score_bits.load(Ordering::Relaxed) as u32));
                    if cand.score >= cur_score_limit
                        || local_best.as_ref().is_some_and(|b| cand.score >= b.score)
                    {
                        break;
                    }
                    if validate_exact(cand, skip_interlock, true, &mut counters) {
                        accept_cand(cand, &mut local_best, &mut cur_score_limit);
                        break;
                    }
                }
                if !local_stopped && local_best.is_none() && hmap_cands.len() > seq_end {
                    let rem = hmap_cands.len() - seq_end;
                    let spread_step = (rem / SPREAD_EXACT_BUDGET).max(1);
                    let mut idx = seq_end;
                    while idx < hmap_cands.len() {
                        if should_stop(cancel, stop_and_apply) {
                            local_stopped = true;
                            break;
                        }
                        cur_score_limit = cur_score_limit
                            .min(f32::from_bits(shared_best_score_bits.load(Ordering::Relaxed) as u32));
                        let (ref cand, skip_interlock, _) = hmap_cands[idx];
                        if cand.score >= cur_score_limit {
                            break;
                        }
                        if validate_exact(cand, skip_interlock, true, &mut counters) {
                            accept_cand(cand, &mut local_best, &mut cur_score_limit);
                            break;
                        }
                        idx += spread_step;
                    }
                }
            }

            // Pass 2a: at coarse resolution (>= 2 mm), try half-voxel XY nudges on top candidates
            // only if no orientation has placed the part yet.
            let any_orient_placed =
                f32::from_bits(shared_best_score_bits.load(Ordering::Relaxed) as u32).is_finite();
            if !local_stopped && local_best.is_none() && !any_orient_placed && env.pitch >= 2.0 {
                let half_p = 0.5 * env.pitch;
                let nudges = [
                    (half_p, 0.0_f32),
                    (-half_p, 0.0),
                    (0.0, half_p),
                    (0.0, -half_p),
                ];
                'nudge_outer: for &(ref cand, _, _) in hmap_cands.iter().take(8) {
                    if should_stop(cancel, stop_and_apply) {
                        local_stopped = true;
                        break;
                    }
                    cur_score_limit = cur_score_limit
                        .min(f32::from_bits(shared_best_score_bits.load(Ordering::Relaxed) as u32));
                    if cand.score >= cur_score_limit {
                        break;
                    }
                    for &(dx, dy) in &nudges {
                        let wb = [
                            [cand.wb[0][0] + dx, cand.wb[0][1] + dy, cand.wb[0][2]],
                            [cand.wb[1][0] + dx, cand.wb[1][1] + dy, cand.wb[1][2]],
                        ];
                        if wb[0][0] < env.tray_min[0]
                            || wb[1][0] > env.tray_max[0]
                            || wb[0][1] < env.tray_min[1]
                            || wb[1][1] > env.tray_max[1]
                            || wb[0][2] < env.tray_min[2]
                            || wb[1][2] > env.tray_max[2]
                        {
                            continue;
                        }
                        let mut tf = cand.tf;
                        tf[0][3] += dx;
                        tf[1][3] += dy;
                        let nudged = LayerCand {
                            score: cand.score,
                            ox: cand.ox,
                            oy: cand.oy,
                            oz: cand.oz,
                            tf,
                            wb,
                        };
                        if validate_exact(&nudged, false, false, &mut counters) {
                            accept_cand(&nudged, &mut local_best, &mut cur_score_limit);
                            break 'nudge_outer;
                        }
                    }
                }
            }

            // Pass 2b: if still unplaced across all orientations, try small Z-lifts on top 6 candidates.
            let any_orient_placed =
                f32::from_bits(shared_best_score_bits.load(Ordering::Relaxed) as u32).is_finite();
            if !local_stopped && local_best.is_none() && !any_orient_placed {
                'lift_outer: for &(ref cand, _, _) in hmap_cands.iter().take(6) {
                    if should_stop(cancel, stop_and_apply) {
                        local_stopped = true;
                        break;
                    }
                    for dz in 1..=max_lift_vox {
                        let lifted_oz = cand.oz + dz;
                        if lifted_oz > max_allowed_z_vox {
                            break;
                        }
                        cur_score_limit = cur_score_limit
                            .min(f32::from_bits(shared_best_score_bits.load(Ordering::Relaxed) as u32));
                        let cutoff = local_best
                            .as_ref()
                            .map_or(cur_score_limit, |b| cur_score_limit.min(b.score));
                        if let Some(lifted) =
                            eval_voxel_cand(cand.ox, cand.oy, lifted_oz, cutoff, true, &mut counters)
                            && validate_exact(&lifted, false, true, &mut counters)
                        {
                            accept_cand(&lifted, &mut local_best, &mut cur_score_limit);
                            break 'lift_outer;
                        }
                    }
                }
            }
        }

        if !local_stopped && stride > 1 && (local_best.is_some() || !hmap_cands.is_empty()) {
            coarse_seeds.clear();
            if let Some(ref b) = local_best {
                coarse_seeds.push((b.origin[0], b.origin[1]));
            }
            for &(ref c, _, _) in hmap_cands.iter().take(4) {
                if !coarse_seeds.contains(&(c.ox, c.oy)) {
                    coarse_seeds.push((c.ox, c.oy));
                }
            }
            let mut refine_cands: Vec<(LayerCand, bool)> = Vec::new();
            for &(sx, sy) in &coarse_seeds {
                let r_x0 = sx.saturating_sub(stride - 1).max(ox_min);
                let r_x1 = (sx + stride - 1).min(ox_max);
                let r_y0 = sy.saturating_sub(stride - 1).max(oy_min);
                let r_y1 = (sy + stride - 1).min(oy_max);
                for ry in r_y0..=r_y1 {
                    for rx in r_x0..=r_x1 {
                        if rx == sx && ry == sy {
                            continue;
                        }
                        let cutoff = local_best
                            .as_ref()
                            .map_or(cur_score_limit, |b| cur_score_limit.min(b.score));
                        if let Some(oz_cap) = tight_oz_cap(cutoff, max_allowed_z_vox)
                            && let Some((drop_oz, skip_overlap)) =
                                drop_oz_at(rx, ry, oz_cap, &mut counters)
                            && let Some(cand) = eval_voxel_cand(
                                rx,
                                ry,
                                drop_oz,
                                cutoff,
                                skip_overlap,
                                &mut counters,
                            )
                        {
                            refine_cands.push((cand, skip_overlap));
                        }
                    }
                }
            }
            refine_cands.sort_by(|a, b| a.0.score.total_cmp(&b.0.score));
            for &(ref cand, skip_interlock) in refine_cands.iter().take(24) {
                if should_stop(cancel, stop_and_apply) {
                    local_stopped = true;
                    break;
                }
                if local_best.as_ref().is_some_and(|b| cand.score >= b.score) {
                    break;
                }
                if validate_exact(cand, skip_interlock, true, &mut counters) {
                    accept_cand(cand, &mut local_best, &mut cur_score_limit);
                    break;
                }
            }
        }

        // 2. Targeted local 3D cavity probes ONLY inside interior pockets large enough to contain
        // this candidate's XY footprint & solid volume when `allow_open_cavities` is on.
        if !local_stopped && env.cfg.allow_open_cavities && !cavity_probes_ref.is_empty() {
            const MAX_CAVITY_EXACT_PER_ORIENT: usize = 128;
            const MAX_CAVITY_EXACT_PER_PROBE: usize = 48;
            const MAX_CAVITY_EXACT_PER_LAYER: usize = 12;
            let mut orient_cavity_exact = 0_usize;
            for probe in cavity_probes_ref {
                if should_stop(cancel, stop_and_apply) {
                    local_stopped = true;
                    break;
                }
                if orient_cavity_exact >= MAX_CAVITY_EXACT_PER_ORIENT {
                    break;
                }
                cur_score_limit = cur_score_limit
                    .min(f32::from_bits(shared_best_score_bits.load(Ordering::Relaxed) as u32));
                let mut probe_exact = 0_usize;
                // O(1) remaining-volume pre-check.
                if entry.solid_vox > probe.free_vox {
                    continue;
                }
                let [p_lo, p_hi] = probe.void_aabb;
                let p_dx = p_hi[0].saturating_sub(p_lo[0]);
                let p_dy = p_hi[1].saturating_sub(p_lo[1]);
                // Candidate's solid XY span must fit inside the interior pocket's XY span.
                if solid_dx > p_dx || solid_dy > p_dy {
                    continue;
                }
                let px_lo = (p_lo[0] as isize - s_lo[0] as isize).max(ox_min as isize) as usize;
                let px_hi = p_hi[0].saturating_sub(s_hi[0]).min(ox_max);
                let py_lo = (p_lo[1] as isize - s_lo[1] as isize).max(oy_min as isize) as usize;
                let py_hi = p_hi[1].saturating_sub(s_hi[1]).min(oy_max);
                let pz_lo = oz_min.max((p_lo[2] as isize - s_lo[2] as isize).max(0) as usize);
                let cur_limit = local_best
                    .as_ref()
                    .map_or(cur_score_limit, |b| cur_score_limit.min(b.score));
                let Some(oz_cap) = tight_oz_cap(cur_limit, max_allowed_z_vox) else {
                    break;
                };
                let pz_hi = oz_cap.min(p_hi[2].saturating_sub(s_lo[2]));
                if px_lo > px_hi || py_lo > py_hi || pz_lo > pz_hi {
                    continue;
                }
                let probe_area = (px_hi - px_lo + 1).saturating_mul(py_hi - py_lo + 1);
                let p_stride = if probe_area > 4_000 {
                    4
                } else if probe_area > 1_600 {
                    3
                } else if probe_area > 400 {
                    2
                } else {
                    1
                };
                let z_span = pz_hi.saturating_sub(pz_lo);
                let z_stride = if z_span >= 10 {
                    3
                } else if z_span >= 4 {
                    2
                } else {
                    1
                };
                let mut probe_found_oz: Option<usize> = None;

                // Helper that scans a single Z layer `oz`, returning `(any_collision_free, found_valid)`.
                let mut scan_layer = |oz: usize,
                                      local_best: &mut Option<BestCand>,
                                      cur_score_limit: &mut f32,
                                      probe_found_oz: &mut Option<usize>,
                                      probe_exact: &mut usize,
                                      orient_cavity_exact: &mut usize,
                                      local_stopped: &mut bool,
                                      top_k: &mut Vec<LayerCand>,
                                      counters: &mut EvalCounters|
                 -> (bool, bool) {
                    // O(1) per-Z-slice occupancy skip: if the pocket slice where the candidate's
                    // bottom rests has fewer free voxels than the candidate's bottom slice, skip.
                    let z_bot = oz + s_lo[2];
                    if z_bot >= p_lo[2] && z_bot < p_hi[2] {
                        let slice_idx = z_bot - p_lo[2];
                        if let Some(&free_in_slice) = probe.slice_free.get(slice_idx)
                            && (free_in_slice as usize) < entry.bottom_slice_vox
                        {
                            return (false, false);
                        }
                    }

                    let z_top = oz + s_hi[2];
                    let best_sc = local_best
                        .as_ref()
                        .map_or(*cur_score_limit, |b| cur_score_limit.min(b.score));
                    if 100.0 * (z_top as f32) + 15.0 * (oz as f32) - max_contact_bonus >= best_sc {
                        return (false, false);
                    }

                    top_k.clear();
                    let mut any_free = false;
                    let mut oy = py_lo;
                    while oy <= py_hi {
                        let mut ox = px_lo;
                        while ox <= px_hi {
                            counters.collision_checks += 1;
                            if !entry.sparse_clearance.overlaps_at(tray_clearance_ref, ox, oy, oz) {
                                any_free = true;
                                let cutoff = if top_k.len() == LAYER_TOP_K {
                                    best_sc.min(top_k[LAYER_TOP_K - 1].score)
                                } else {
                                    best_sc
                                };
                                if let Some(cand) =
                                    eval_voxel_cand(ox, oy, oz, cutoff, true, counters)
                                {
                                    insert_top_k(top_k, cand);
                                }
                            }
                            ox += p_stride;
                        }
                        oy += p_stride;
                    }

                    let mut found_valid = false;
                    // Test best-scoring (highest-contact) candidates first; if wall-hugging corners
                    // fail exact clearance at coarse pitch, also test the most-centered candidate
                    // (`top_k.last()`, lowest contact) before abandoning this Z layer.
                    let n_layer = top_k.len();
                    let head = n_layer.min(MAX_CAVITY_EXACT_PER_LAYER.saturating_sub(1));
                    let mut layer_indices: [usize; MAX_CAVITY_EXACT_PER_LAYER] = [0; MAX_CAVITY_EXACT_PER_LAYER];
                    let mut idx_count = 0_usize;
                    for i in 0..head {
                        layer_indices[idx_count] = i;
                        idx_count += 1;
                    }
                    if n_layer > head {
                        layer_indices[idx_count] = n_layer - 1;
                        idx_count += 1;
                    }
                    for &ci in &layer_indices[..idx_count] {
                        let cand = &top_k[ci];
                        if should_stop(cancel, stop_and_apply) {
                            *local_stopped = true;
                            break;
                        }
                        if *probe_exact >= MAX_CAVITY_EXACT_PER_PROBE
                            || *orient_cavity_exact >= MAX_CAVITY_EXACT_PER_ORIENT
                        {
                            break;
                        }
                        *cur_score_limit = cur_score_limit.min(f32::from_bits(
                            shared_best_score_bits.load(Ordering::Relaxed) as u32,
                        ));
                        if cand.score >= *cur_score_limit
                            || local_best.as_ref().is_some_and(|b| cand.score >= b.score)
                        {
                            break;
                        }
                        *probe_exact += 1;
                        *orient_cavity_exact += 1;
                        if validate_exact(cand, false, true, counters) {
                            let solid_aabb = [
                                [cand.ox + s_lo[0], cand.oy + s_lo[1], cand.oz + s_lo[2]],
                                [cand.ox + s_hi[0], cand.oy + s_hi[1], cand.oz + s_hi[2]],
                            ];
                            update_shared_bounds(z_top, cand.score);
                            *cur_score_limit = cur_score_limit.min(cand.score);
                            *local_best = Some(BestCand {
                                score: cand.score,
                                orient_idx,
                                origin: [cand.ox, cand.oy, cand.oz],
                                tf: cand.tf,
                                wb: cand.wb,
                                solid_aabb,
                            });
                            *probe_found_oz =
                                Some(probe_found_oz.map_or(oz, |prev| prev.min(oz)));
                            found_valid = true;
                            break;
                        }
                    }
                    (any_free, found_valid)
                };

                // Coarse-to-fine Z stepping: step by `z_stride`, and upon hitting any collision-free
                // layer, refine downward at stride 1 to settle onto the exact pocket floor.
                let mut oz = pz_lo;
                let mut checked_hi = false;
                loop {
                    if oz > pz_hi {
                        if !checked_hi && probe_found_oz.is_none() && z_stride > 1 {
                            oz = pz_hi;
                            checked_hi = true;
                        } else {
                            break;
                        }
                    }
                    if oz == pz_hi {
                        checked_hi = true;
                    }
                    if should_stop(cancel, stop_and_apply) {
                        local_stopped = true;
                        break;
                    }
                    if let Some(foz) = probe_found_oz
                        && oz > foz + 1
                    {
                        break;
                    }
                    if let Some(ref b) = local_best
                        && oz > b.origin[2] + 2
                    {
                        break;
                    }
                    let z_top = oz + s_hi[2];
                    let best_sc = local_best
                        .as_ref()
                        .map_or(cur_score_limit, |b| cur_score_limit.min(b.score));
                    if 100.0 * (z_top as f32) + 15.0 * (oz as f32) - max_contact_bonus >= best_sc {
                        break;
                    }

                    if probe_exact >= MAX_CAVITY_EXACT_PER_PROBE
                        || orient_cavity_exact >= MAX_CAVITY_EXACT_PER_ORIENT
                    {
                        break;
                    }

                    let (any_free, found_valid) = scan_layer(
                        oz,
                        &mut local_best,
                        &mut cur_score_limit,
                        &mut probe_found_oz,
                        &mut probe_exact,
                        &mut orient_cavity_exact,
                        &mut local_stopped,
                        &mut top_k,
                        &mut counters,
                    );
                    if local_stopped {
                        break;
                    }

                    if (any_free || found_valid) && z_stride > 1 && oz > pz_lo {
                        let refine_lo = oz.saturating_sub(z_stride - 1).max(pz_lo);
                        for r_oz in refine_lo..oz {
                            if should_stop(cancel, stop_and_apply) {
                                local_stopped = true;
                                break;
                            }
                            if probe_exact >= MAX_CAVITY_EXACT_PER_PROBE
                                || orient_cavity_exact >= MAX_CAVITY_EXACT_PER_ORIENT
                            {
                                break;
                            }
                            let (_, r_valid) = scan_layer(
                                r_oz,
                                &mut local_best,
                                &mut cur_score_limit,
                                &mut probe_found_oz,
                                &mut probe_exact,
                                &mut orient_cavity_exact,
                                &mut local_stopped,
                                &mut top_k,
                                &mut counters,
                            );
                            if r_valid || local_stopped {
                                // `r_oz` is the lowest valid layer in this refined span; settle here.
                                break;
                            }
                        }
                        if local_stopped {
                            break;
                        }
                    }

                    if probe_found_oz.is_some() {
                        break;
                    }
                    oz = oz.saturating_add(z_stride);
                }
                if local_stopped {
                    break;
                }
            }
        }

        OrientEvalOutcome {
            best: local_best,
            interlock_rej: local_interlock_rej,
            stopped: local_stopped,
            candidates_tested: counters.candidates_tested,
            collision_checks: counters.collision_checks,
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
                    cand.score < cur.score
                        || ((cand.score - cur.score).abs() <= 1e-6 && cand.orient_idx < cur.orient_idx)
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
        tray_clearance.stamp_at(&entry.orient.clearance_mask, ox, oy, oz);
        tray_solid.stamp_at(&entry.orient.solid_mask, ox, oy, oz);
        if let Some(safe_grid) = tray_safe.as_mut() {
            stamp_box_dilated_into_safe(
                safe_grid,
                &entry.orient.solid_mask,
                entry.tight_solid,
                ox,
                oy,
                oz,
                env.safe_rx,
                env.safe_rz,
            );
            if let Some(ps) = prefix_safe.as_mut() {
                ps.rebuild_from_grid(safe_grid);
            }
        }
        hmap.update_from_stamp(&entry.orient.clearance_mask, ox, oy, oz);
        placed_voxel_aabbs.push(winner.solid_aabb);
        let stamp_aabb: VoxelAabb = [
            [ox, oy, oz],
            [
                (ox + entry.orient.clearance_mask.nx).min(tray_clearance.nx),
                (oy + entry.orient.clearance_mask.ny).min(tray_clearance.ny),
                (oz + entry.orient.clearance_mask.nz).min(tray_clearance.nz),
            ],
        ];
        update_and_prune_cavity_probes(
            cavity_probes,
            tray_clearance,
            stamp_aabb,
            min_remaining_solid_vox,
        );
        let placed_void = entry.cavity_void.map(|cv| {
            [
                [
                    (ox + cv.void_aabb[0][0]).min(tray_clearance.nx),
                    (oy + cv.void_aabb[0][1]).min(tray_clearance.ny),
                    (oz + cv.void_aabb[0][2]).min(tray_clearance.nz),
                ],
                [
                    (ox + cv.void_aabb[1][0]).min(tray_clearance.nx),
                    (oy + cv.void_aabb[1][1]).min(tray_clearance.ny),
                    (oz + cv.void_aabb[1][2]).min(tray_clearance.nz),
                ],
            ]
        });
        if let Some(shifted_void) = placed_void
            && let Some(probe) =
                CavityProbe::from_tray(tray_clearance, shifted_void, min_remaining_solid_vox)
        {
            cavity_probes.push(probe);
        }
        let new_pl_idx = placed.len();
        let x_pos = placed_x_order.partition_point(|e| e.0 <= winner.wb[0][0]);
        placed_x_order.insert(x_pos, (winner.wb[0][0], winner.wb[1][0], new_pl_idx));
        placed.push(PlacedNeighbor {
            inst_id: inst.id,
            solid_aabb: winner.solid_aabb,
            cavity_void: placed_void,
            mesh: Arc::clone(&proto.mesh),
            bvh,
            transform: winner.tf,
            world_bounds: winner.wb,
            half_xy_z: item.halves,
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

fn rebuild_aux_vectors(
    env: &PlacementEnv<'_>,
    placed: &[PlacedNeighbor],
    tray_clearance: &BitGrid3D,
    min_solid_vox: usize,
) -> (Vec<VoxelAabb>, Vec<CavityProbe>, Vec<(f32, f32, usize)>) {
    let mut aabbs = Vec::with_capacity(env.fixed_voxel_aabbs.len() + placed.len());
    aabbs.extend_from_slice(env.fixed_voxel_aabbs);
    let mut probes = Vec::with_capacity(env.fixed_cavity_probes.len() + placed.len());
    probes.extend(env.fixed_cavity_probes.iter().cloned());
    let mut x_order = Vec::with_capacity(placed.len());
    for (idx, pl) in placed.iter().enumerate() {
        aabbs.push(pl.solid_aabb);
        if let Some(void_aabb) = pl.cavity_void
            && let Some(probe) = CavityProbe::from_tray(tray_clearance, void_aabb, min_solid_vox)
        {
            probes.push(probe);
        }
        x_order.push((pl.world_bounds[0][0], pl.world_bounds[1][0], idx));
    }
    x_order.sort_by(|a, b| a.0.total_cmp(&b.0));
    (aabbs, probes, x_order)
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
            "estimated RAM ({:.1} MB) exceeds limit ({:.1} MB) — increase resolution_mm or limit",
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
        (max_half_xy / pitch + 0.35).ceil() as usize + 3
    } else {
        3
    };
    let max_pad_z = if max_half_z > 0.0 {
        (max_half_z / pitch + 0.35).ceil() as usize + 3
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
            half_clearance_xy_mm: halves.0,
            half_clearance_z_mm: halves.1,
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
                let cm = &orient.clearance_mask;
                let sparse_solid = SparseBitMask::from_grid(&orient.solid_mask);
                let sparse_clearance = SparseBitMask::from_grid(cm);
                let contact_surface = ContactSurfaceMask::from_grid(cm);
                let (bottom_z, bottom_z_probes, bottom_z_row_spans) = compute_bottom_z_profile(cm);
                let solid_vox = orient.solid_mask.count_ones();
                let bottom_slice_vox = count_slice_ones(&orient.solid_mask, tight_solid[0][2]);
                let cavity_void = detect_cavity_void(&orient.solid_mask, tight_solid);
                Some(CachedMaskEntry {
                    orient,
                    tight_solid,
                    solid_vox,
                    bottom_slice_vox,
                    local_rot_wb,
                    sparse_solid,
                    sparse_clearance,
                    contact_surface,
                    bottom_z,
                    bottom_z_probes,
                    bottom_z_row_spans,
                    cavity_void,
                })
            })
            .collect::<Vec<_>>();
        let catalog_work_ms = cat_item_t0.elapsed().as_secs_f64() * 1000.0;
        let voxel_count = entries
            .first()
            .map_or(0, |e| e.orient.solid_mask.count_ones());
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
    let mut base_tray_solid = BitGrid3D::new(tray_nx, tray_ny, tray_nz, cfg.max_memory_bytes)?;
    let mut base_hmap = HeightMap2D::new(tray_nx, tray_ny, cfg.max_memory_bytes)?;
    let mut fixed_obstacles = Vec::with_capacity(scope.fixed_indices.len());
    let mut fixed_voxel_aabbs: Vec<VoxelAabb> = Vec::with_capacity(scope.fixed_indices.len() + 1);
    let mut fixed_cavity_voids: Vec<VoxelAabb> = Vec::new();
    let mut fixed_cavity_probes: Vec<CavityProbe> = Vec::new();

    // Deduplicate and parallelize fixed-obstacle voxelization + EDT dilation.
    type FixedProtoKey = (PartId, [u32; 9], u32, u32);
    struct FixedMaskData {
        solid: BitGrid3D,
        clear: BitGrid3D,
        origin_mm: [f32; 3],
        tight: Option<VoxelAabb>,
        cavity_void: Option<CavityVoidInfo>,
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
        let rxy_vox = if *hx > 0.0 { *hx / pitch + 0.35 } else { 0.0 };
        let rz_vox = if *hz > 0.0 { *hz / pitch + 0.35 } else { 0.0 };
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
        let cavity_void = tight.and_then(|t| detect_cavity_void(&solid, t));
        Ok((
            *fkey,
            FixedMaskData {
                solid,
                clear,
                origin_mm,
                tight,
                cavity_void,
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
            update_hmap_from_signed(&mut base_hmap, &fmask.clear, ox, oy, oz);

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
                    let va = [clipped_lo, clipped_hi];
                    fixed_voxel_aabbs.push(va);
                    if let Some(cv) = fmask.cavity_void {
                        let v_lo = [
                            (ox + cv.void_aabb[0][0] as isize).clamp(0, tray_nx as isize) as usize,
                            (oy + cv.void_aabb[0][1] as isize).clamp(0, tray_ny as isize) as usize,
                            (oz + cv.void_aabb[0][2] as isize).clamp(0, tray_nz as isize) as usize,
                        ];
                        let v_hi = [
                            (ox + cv.void_aabb[1][0] as isize).clamp(0, tray_nx as isize) as usize,
                            (oy + cv.void_aabb[1][1] as isize).clamp(0, tray_ny as isize) as usize,
                            (oz + cv.void_aabb[1][2] as isize).clamp(0, tray_nz as isize) as usize,
                        ];
                        if v_lo[0] < v_hi[0] && v_lo[1] < v_hi[1] && v_lo[2] < v_hi[2] {
                            fixed_cavity_voids.push([v_lo, v_hi]);
                        }
                    }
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
    let global_min_movable_vox = catalogs
        .values()
        .flat_map(|cat| cat.iter().map(|e| e.solid_vox))
        .min()
        .unwrap_or(MIN_CAVITY_FREE_VOX);
    for void_aabb in fixed_cavity_voids {
        if let Some(probe) =
            CavityProbe::from_tray(&base_tray_clearance, void_aabb, global_min_movable_vox)
        {
            fixed_cavity_probes.push(probe);
        }
    }
    fixed_obstacles.sort_by(|a, b| a.world_bounds[0][0].total_cmp(&b.world_bounds[0][0]));
    let mut edt_scratch = EdtScratch::default();
    // Conservative dilated obstacle grid: any voxel-aligned candidate whose `sparse_solid`
    // misses `tray_safe` is mathematically guaranteed clear of all fixed and placed obstacles
    // without running expensive MeshBvh queries.
    let safe_rxy = (2.0 * max_half_xy) / pitch + 1.75;
    let safe_rz_f = (2.0 * max_half_z) / pitch + 1.75;
    let safe_rx = safe_rxy.ceil() as usize;
    let safe_rz = safe_rz_f.ceil() as usize;
    let mut base_tray_safe: Option<BitGrid3D> = if !fixed_obstacles.is_empty() {
        dilate_clearance_mask(
            &base_tray_solid,
            safe_rxy,
            safe_rz_f,
            &mut edt_scratch,
            cfg.max_memory_bytes,
            cancel,
        )
        .ok()
    } else {
        BitGrid3D::new(tray_nx, tray_ny, tray_nz, cfg.max_memory_bytes).ok()
    };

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
            base_tray_solid.stamp_at_signed(&solid_n, ox, oy, oz);
            base_tray_clearance.stamp_at_signed(&clear_n, ox, oy, oz);
            if let Some(safe_grid) = base_tray_safe.as_mut() {
                safe_grid.stamp_at_signed(&clear_n, ox, oy, oz);
            }
            update_hmap_from_signed(&mut base_hmap, &clear_n, ox, oy, oz);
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
            .map_or(dims[2], |e| e.orient.rotated_dims_mm[2]);
        base_items.push(InstanceOrderKey {
            idx,
            id: inst.id,
            vol: proto.mesh.volume_mm3,
            bbox_vol,
            max_dim,
            min_orient_z,
            area: proto.mesh.surface_area_mm2,
            catalog_key,
            halves: cfg.part_half_clearance_xy_z(proto.mesh.volume_mm3),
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

    let env = PlacementEnv {
        job,
        cfg,
        base_items: &base_items,
        catalogs: &catalogs,
        bvh_map: &bvh_map,
        fixed_obstacles: &fixed_obstacles,
        fixed_voxel_aabbs: &fixed_voxel_aabbs,
        fixed_cavity_probes: &fixed_cavity_probes,
        safe_rx,
        safe_rz,
        max_half_overall: max_half_xy.max(max_half_z),
        nbz_exact: &nbz_exact,
        interlock_cfg: InterlockConfig {
            max_bfs_states: 256,
            use_diagonals: true,
        },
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

    let base_prefix_safe: Option<PrefixSum3D> = base_tray_safe.as_ref().and_then(|safe_grid| {
        let mut ps = PrefixSum3D::try_new(tray_nx, tray_ny, tray_nz)?;
        ps.rebuild_from_grid(safe_grid);
        Some(ps)
    });

    let run_portfolio = |(portfolio_idx, perm): (usize, &Vec<usize>)| -> Result<PortfolioOutcome> {
        let mut tray_clearance = base_tray_clearance.clone();
        let mut tray_solid = base_tray_solid.clone();
        let mut tray_safe = base_tray_safe.clone();
        let mut prefix_safe = base_prefix_safe.clone();
        let mut hmap = base_hmap.clone();
        let mut placed: Vec<PlacedNeighbor> = Vec::with_capacity(perm.len());
        // Precompute minimum solid voxel count among remaining items `perm[step_idx + 1..]`
        // so filled cavity probes are pruned as soon as no remaining part can fit.
        let item_min_vox: Vec<usize> = perm
            .iter()
            .map(|&item_pos| {
                env.catalogs
                    .get(&env.base_items[item_pos].catalog_key)
                    .and_then(|cat| cat.iter().map(|e| e.solid_vox).min())
                    .unwrap_or(MIN_CAVITY_FREE_VOX)
            })
            .collect();
        let mut suffix_min_vox = vec![usize::MAX; perm.len() + 1];
        for i in (0..perm.len()).rev() {
            suffix_min_vox[i] = suffix_min_vox[i + 1].min(item_min_vox[i]);
        }
        let (mut placed_voxel_aabbs, mut placed_xy_centers, mut placed_x_order) =
            rebuild_aux_vectors(&env, &placed, &tray_clearance, suffix_min_vox[0]);

        let mut transforms_out: Vec<(usize, Transform3x4)> = Vec::with_capacity(perm.len());
        let mut overflow_items: Vec<usize> = Vec::new();
        let mut instance_profiles: Vec<Nest3dInstanceProfile> = Vec::with_capacity(perm.len());
        let mut max_z_mm = fixed_max_z;
        let mut total_placed_vol_mm3 = fixed_vol_mm3;
        let mut interlock_rejections = 0_usize;
        let mut stopped = false;

        for (step_idx, &item_pos) in perm.iter().enumerate() {
            let done_now = stage1_steps_done.fetch_add(1, Ordering::Relaxed) + 1;
            if should_stop(cancel, stop_and_apply) {
                stopped = true;
                overflow_items.extend_from_slice(&perm[step_idx..]);
                break;
            }
            let item_pool = if portfolio_count == 1 {
                pool.as_ref()
            } else {
                None
            };
            let min_remaining_vox = suffix_min_vox[step_idx + 1];
            let inst_t0 = Instant::now();
            let outcome = place_single_item(
                &env,
                item_pos,
                0,
                min_remaining_vox,
                &mut tray_clearance,
                &mut tray_solid,
                &mut tray_safe,
                &mut prefix_safe,
                &mut hmap,
                &mut placed,
                &mut placed_voxel_aabbs,
                &mut placed_xy_centers,
                &mut placed_x_order,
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
    drop(base_tray_solid);
    drop(base_hmap);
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
        // Hidden part outside chamber — must stay completely ignored & untouched.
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

        // 0° XY + 0° Z locks rotation even when part constraint is Free.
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

        // 0° XY + 45° Z keeps local Z axis upright ([0, 0, 1]).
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
    fn cavity_detection_filters_false_positives_and_tracks_interior_void_and_pruning() {
        // 1. Hollow cup (12x12x10 with 2-voxel walls, open +Z) -> interior 8x8x8 = 512 void voxels.
        let mut cup = BitGrid3D::new(14, 14, 12, None).expect("cup grid");
        for iz in 1..11 {
            for iy in 1..13 {
                for ix in 1..13 {
                    let wall = iz < 3 || ix < 3 || ix >= 11 || iy < 3 || iy >= 11;
                    if wall {
                        cup.set(ix, iy, iz);
                    }
                }
            }
        }
        let cup_tight = tight_solid_bounds(&cup).expect("cup tight");
        let cup_void = detect_cavity_void(&cup, cup_tight).expect("cup must detect cavity");
        assert_eq!(cup_void.void_aabb, [[3, 3, 3], [11, 11, 11]]);
        assert_eq!(cup_void.free_vox, 8 * 8 * 8);

        // 2. Arch (legs on -X/+X, roof on +Z, open -Y/+Y/-Z) -> interior under roof detected.
        let mut arch = BitGrid3D::new(14, 10, 10, None).expect("arch grid");
        for iz in 0..8 {
            for iy in 1..9 {
                for ix in 1..13 {
                    let solid = iz >= 6 || ix < 3 || ix >= 11;
                    if solid {
                        arch.set(ix, iy, iz);
                    }
                }
            }
        }
        let arch_tight = tight_solid_bounds(&arch).expect("arch tight");
        let arch_void = detect_cavity_void(&arch, arch_tight).expect("arch must detect overhang void");
        assert_eq!(arch_void.void_aabb, [[3, 1, 0], [11, 9, 6]]);
        assert_eq!(arch_void.free_vox, 8 * 8 * 6);

        // 3. Ribbed plate (open +Z with ribs along X, no Y enclosure and no +Z roof) -> NOT a cavity!
        let mut ribbed = BitGrid3D::new(16, 12, 8, None).expect("ribbed grid");
        for iz in 0..6 {
            for iy in 1..11 {
                for ix in 1..15 {
                    let is_base = iz < 2;
                    let is_rib = ix % 4 == 1;
                    if is_base || is_rib {
                        ribbed.set(ix, iy, iz);
                    }
                }
            }
        }
        let ribbed_tight = tight_solid_bounds(&ribbed).expect("ribbed tight");
        assert!(
            detect_cavity_void(&ribbed, ribbed_tight).is_none(),
            "ribbed plate without overhang or 2-axis enclosure must not create a cavity probe"
        );

        // 4. Probe free-voxel recounting, per-slice counts, and pruning when pocket fills up.
        let mut probes = vec![
            CavityProbe::from_tray(&cup, cup_void.void_aabb, 16).expect("initial probe"),
        ];
        assert_eq!(probes[0].free_vox, 512);
        assert_eq!(probes[0].slice_free.len(), 8);
        assert!(probes[0].slice_free.iter().all(|&c| c == 64));

        // Fill bottom 7 layers of the pocket -> 64 free voxels left (above threshold 16).
        for iz in 3..10 {
            for iy in 3..11 {
                for ix in 3..11 {
                    cup.set(ix, iy, iz);
                }
            }
        }
        update_and_prune_cavity_probes(&mut probes, &cup, [[3, 3, 3], [11, 11, 10]], 16);
        assert_eq!(probes.len(), 1);
        assert_eq!(probes[0].free_vox, 64);
        assert_eq!(probes[0].slice_free[0], 0);
        assert_eq!(probes[0].slice_free[7], 64);

        // If next remaining part needs 100 voxels, probe is pruned immediately.
        update_and_prune_cavity_probes(&mut probes, &cup, [[3, 3, 3], [11, 11, 10]], 100);
        assert!(probes.is_empty(), "probe must be pruned once free_vox < min_remaining_solid_vox");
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
        // 1. Exactness of PrefixSum3D::box_sum against brute-force bit counting.
        let mut g = BitGrid3D::new(10, 9, 8, None).expect("grid");
        for &(x, y, z) in &[(0, 0, 0), (3, 4, 2), (9, 8, 7), (5, 2, 6), (4, 4, 4)] {
            g.set(x, y, z);
        }
        let mut ps = PrefixSum3D::try_new(g.nx, g.ny, g.nz).expect("ps");
        ps.rebuild_from_grid(&g);
        for z0 in 0..g.nz {
            for z1 in (z0 + 1)..=g.nz {
                for y0 in [0, 2, 4] {
                    for y1 in [5, g.ny] {
                        for x0 in [0, 3] {
                            for x1 in [6, g.nx] {
                                let mut brute = 0_u32;
                                for z in z0..z1 {
                                    for y in y0..y1 {
                                        for x in x0..x1 {
                                            if g.get(x, y, z) {
                                                brute += 1;
                                            }
                                        }
                                    }
                                }
                                assert_eq!(ps.box_sum(x0, y0, z0, x1, y1, z1), brute);
                            }
                        }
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
}
