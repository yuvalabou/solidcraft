//! NestCraft application state, I/O, and part-manipulation logic.

use crate::viewport;
use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::sync::{Arc, Mutex};

use nestcraft_core::io::threemf::ThreeMfLoadedItem;
use nestcraft_core::io::{nestc, stl, threemf};
use nestcraft_core::manifold::{self, ManifoldReport};
use nestcraft_core::model::{
    BedOrigin, BuildJob, GroupId, IDENTITY_TRANSFORM, InstanceId, MachineProfile, NoBuildZone, PartId, TriMesh,
};
use nestcraft_core::sinterbox::{self, CageShape, LabelPanel, SinterboxConfig};
use serde::{Deserialize, Serialize};
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::{Container, Surface};
use solidcraft_ui_kit::view_compass::Drag as CompassDrag;
use solidcraft_viewport::{Camera, StandardView};
use solidcraft_viewport_gpu::view::{GpuScene, MovingLayer, SceneSlot, SharedTris};

pub(crate) const COLLISION_VOXEL_PITCH_MM: f32 = 3.0;
pub(crate) const INTERLOCK_VOXEL_PITCH_MM: f32 = 1.5;

pub(crate) struct DragState {
    pub(crate) anchor_id: InstanceId,
    pub(crate) instances: Vec<(InstanceId, [f32; 3])>,
    pub(crate) start_hit: [f32; 3],
    pub(crate) plane_z: f32,
    pub(crate) min_allowed_dz: f32,
}

#[derive(Debug, Clone)]
pub(crate) struct RotateDragState {
    pub(crate) pivot: [f32; 3],
    pub(crate) pivot_screen: egui::Pos2,
    pub(crate) axis: usize,
    pub(crate) angle_rad: f32,
    pub(crate) prev_pos: egui::Pos2,
    pub(crate) edge_tangent: egui::Vec2,
    pub(crate) instances: Vec<(InstanceId, [[f32; 4]; 3])>,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct DragZoneState {
    pub(crate) start_position: [f32; 3],
    pub(crate) start_hit: [f32; 3],
    pub(crate) plane_z: f32,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct BoxSelectState {
    pub(crate) start: egui::Pos2,
    pub(crate) current: egui::Pos2,
    pub(crate) additive: bool,
}

pub(crate) enum ImportedKind {
    Stl(Arc<TriMesh>, Arc<SharedTris>),
    ThreeMf(Vec<(ThreeMfLoadedItem, Arc<SharedTris>)>),
}

pub(crate) type PostImportCheckItem = (
    InstanceId,
    PartId,
    String,
    Arc<TriMesh>,
    nestcraft_core::model::Transform3x4,
);

pub(crate) enum PostImportCheckMsg {
    Manifold(PartId, ManifoldReport),
    ThinWall(InstanceId, String, f32),
    Done,
}

pub(crate) struct ActivePostImportCheckTask {
    pub(crate) rx: Receiver<PostImportCheckMsg>,
}

/// Duration before the post-import thin-wall warning banner auto-dismisses.
pub(crate) const THIN_WALL_WARNING_TTL: std::time::Duration = std::time::Duration::from_secs(5);

/// Lock-free / wait-free progress tracker for parallel multi-file batches
/// (part import and STL export). Workers only touch their own per-item atomic
/// slot and update their own worker stage via `try_lock`, so dual-bar progress
/// reporting never blocks or serializes multithreaded work.
pub(crate) struct ParallelBatchProgress {
    item_permille: Vec<AtomicU32>,
    completed: AtomicUsize,
    workers: usize,
    worker_stages: Vec<Mutex<(usize, String)>>,
    focused_item: AtomicUsize,
}

impl ParallelBatchProgress {
    pub(crate) fn new(total: usize, workers: usize, initial_stage: String) -> Self {
        let worker_slots = workers.max(1);
        Self {
            item_permille: (0..total).map(|_| AtomicU32::new(0)).collect(),
            completed: AtomicUsize::new(0),
            workers: worker_slots,
            worker_stages: (0..worker_slots)
                .map(|_| Mutex::new((usize::MAX, initial_stage.clone())))
                .collect(),
            focused_item: AtomicUsize::new(usize::MAX),
        }
    }

    pub(crate) fn set_item_progress(
        &self,
        worker_id: usize,
        item_idx: usize,
        frac: f32,
        stage: impl FnOnce() -> String,
    ) {
        let pm = (frac.clamp(0.0, 1.0) * 1000.0).round() as u32;
        if let Some(slot) = self.item_permille.get(item_idx) {
            slot.fetch_max(pm, Ordering::Relaxed);
        }
        if let Some(m) = self.worker_stages.get(worker_id)
            && let Ok(mut g) = m.try_lock()
        {
            g.0 = item_idx;
            g.1 = stage();
        }
    }

    pub(crate) fn finish_item(&self, worker_id: usize, item_idx: usize, stage: String) -> usize {
        if let Some(slot) = self.item_permille.get(item_idx) {
            slot.store(1000, Ordering::Relaxed);
        }
        if let Some(m) = self.worker_stages.get(worker_id)
            && let Ok(mut g) = m.try_lock()
        {
            g.0 = item_idx;
            g.1 = stage;
        }
        self.completed.fetch_add(1, Ordering::Relaxed) + 1
    }

    /// Snapshot `(completed, total, global_frac, file_frac, file_stage, workers)`
    /// for rendering the two-tier progress modal without blocking any worker.
    pub(crate) fn snapshot(&self) -> (usize, usize, f32, f32, String, usize) {
        let total = self.item_permille.len();
        let completed = self.completed.load(Ordering::Relaxed).min(total);
        if total == 0 {
            return (0, 0, 0.0, 0.0, String::new(), self.workers);
        }
        let sum_pm: u64 = self
            .item_permille
            .iter()
            .map(|a| u64::from(a.load(Ordering::Relaxed).min(1000)))
            .sum();
        let global_frac = (sum_pm as f32 / (total as f32 * 1000.0)).clamp(0.0, 1.0);

        // Keep the secondary bar focused on one active item until it finishes
        // so concurrent threads don't cause the per-file bar to flicker backwards.
        let mut focus = self.focused_item.load(Ordering::Relaxed);
        let focus_valid = focus < total
            && self
                .item_permille
                .get(focus)
                .is_some_and(|a| a.load(Ordering::Relaxed) < 1000);
        if !focus_valid {
            focus = self
                .item_permille
                .iter()
                .position(|a| {
                    let v = a.load(Ordering::Relaxed);
                    v > 0 && v < 1000
                })
                .or_else(|| {
                    self.item_permille
                        .iter()
                        .position(|a| a.load(Ordering::Relaxed) < 1000)
                })
                .unwrap_or(total - 1);
            self.focused_item.store(focus, Ordering::Relaxed);
        }

        let file_frac = self
            .item_permille
            .get(focus)
            .map_or(1.0, |a| (a.load(Ordering::Relaxed).min(1000) as f32) / 1000.0);

        let mut file_stage = String::new();
        for m in &self.worker_stages {
            if let Ok(g) = m.try_lock() {
                if g.0 == focus && !g.1.is_empty() {
                    file_stage = g.1.clone();
                    break;
                }
                if file_stage.is_empty() && !g.1.is_empty() {
                    file_stage = g.1.clone();
                }
            }
        }
        (completed, total, global_frac, file_frac, file_stage, self.workers)
    }
}

#[derive(Debug, Clone)]
pub(crate) enum KeepOrDeleteAction {
    SplitShells(Vec<InstanceId>),
    MergeSelected(Vec<InstanceId>),
}

pub(crate) enum BackgroundLoadOutcome {
    Imported {
        name: String,
        kind: ImportedKind,
    },
    OpenedBed {
        job: Box<BuildJob>,
        path: Option<PathBuf>,
        path_display: String,
    },
    Failed(String),
}

pub(crate) struct ActiveLoadTask {
    pub(crate) rx: Receiver<BackgroundLoadOutcome>,
    pub(crate) progress: Arc<ParallelBatchProgress>,
    pub(crate) completed: usize,
    pub(crate) total: usize,
    pub(crate) imported_files: usize,
    pub(crate) imported_items: usize,
    pub(crate) below_zero_instances: Vec<(InstanceId, f32)>,
    pub(crate) imported_for_check: Vec<PostImportCheckItem>,
    pub(crate) pushed_undo: bool,
    pub(crate) errors: Vec<String>,
}

pub(crate) struct ActiveExportStlTask {
    pub(crate) rx: Receiver<Result<usize, String>>,
    pub(crate) progress: Arc<ParallelBatchProgress>,
    pub(crate) dir: PathBuf,
}

pub(crate) enum CalcOutcome {
    Collision {
        report: nestcraft_core::collision::CollisionReport,
        cache: Box<nestcraft_core::collision::CollisionCache>,
    },
    Interlock(std::result::Result<nestcraft_core::interlock::InterlockReport, String>),
    Nest2d {
        job: Box<BuildJob>,
        result: nestcraft_core::nest2d::Nest2dResult,
    },
    Nest2dFailed(String),
    Thermal(nestcraft_core::thermal::ThermalMapReport),
    Slice(nestcraft_core::slice::SliceDistribution),
    CleaningSheetReady {
        html: String,
        save_path: Option<PathBuf>,
        item_count: usize,
        total_parts: usize,
    },
    BooleanReady {
        mesh: nestcraft_core::model::TriMesh,
        report: nestcraft_core::manifold::ManifoldReport,
        repaired: bool,
        op: nestcraft_core::boolean::BooleanOp,
        target_id: InstanceId,
        source_ids: Vec<InstanceId>,
        keep_originals: bool,
    },
    BooleanFailed(String),
    ShellReady {
        mesh: nestcraft_core::model::TriMesh,
        target_id: InstanceId,
        keep_original: bool,
    },
    ShellFailed(String),
    SplitReady {
        results: Vec<crate::ui_modals::split::SplitInstanceOutput>,
        keep_originals: bool,
    },
    SplitFailed(String),
    ZCompReady {
        results: Vec<(InstanceId, nestcraft_core::compensate::ZCompResult)>,
        keep_originals: bool,
    },
    ZCompFailed(String),
}

pub(crate) struct BackgroundCalcTask {
    pub(crate) title: String,
    pub(crate) show_progress: bool,
    pub(crate) completed: Arc<AtomicUsize>,
    pub(crate) total: Arc<AtomicUsize>,
    pub(crate) cancel: Arc<AtomicBool>,
    pub(crate) rx: Receiver<CalcOutcome>,
}

pub(crate) enum Nest3dMsg {
    Progress(nestcraft_core::nest3d::Nest3dProgress),
    Finished {
        job: Box<BuildJob>,
        result: nestcraft_core::nest3d::Nest3dResult,
    },
    SettleFinished {
        job: Box<BuildJob>,
        result: nestcraft_core::compact::GravitySettleResult,
    },
    Cancelled,
    Failed(String),
}

pub(crate) struct ActiveNest3dTask {
    pub(crate) cancel: Arc<AtomicBool>,
    pub(crate) stop_and_apply: Arc<AtomicBool>,
    pub(crate) pre_nest_snapshot: UndoSnapshot,
    pub(crate) started_at: std::time::Instant,
    pub(crate) latest: nestcraft_core::nest3d::Nest3dProgress,
    pub(crate) rx: Receiver<Nest3dMsg>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct SavedBedConfig {
    pub(crate) machine_name: String,
    pub(crate) size_mm_bits: [u32; 3],
    pub(crate) bed_origin: BedOrigin,
    pub(crate) wall_margin_bits: u32,
    pub(crate) min_z_bits: u32,
    pub(crate) clearance_bits: u32,
    pub(crate) material_id: String,
}

impl SavedBedConfig {
    pub(crate) fn from_job(job: &BuildJob) -> Self {
        let norm = |f: f32| if f == 0.0 { 0.0_f32.to_bits() } else { f.to_bits() };
        let sz = job.machine.size_mm();
        Self {
            machine_name: job.machine.name().to_owned(),
            size_mm_bits: [norm(sz[0]), norm(sz[1]), norm(sz[2])],
            bed_origin: job.bed_origin,
            wall_margin_bits: norm(job.wall_margin_mm),
            min_z_bits: norm(job.min_z_mm),
            clearance_bits: norm(job.clearance_mm),
            material_id: job.material_id.clone(),
        }
    }
}

pub(crate) enum SaveOutcome {
    Saved {
        path: PathBuf,
        path_display: String,
        file_name: String,
        saved_config: SavedBedConfig,
    },
    Failed(String),
}

pub(crate) struct ActiveSaveTask {
    pub(crate) file_name: String,
    pub(crate) progress_permille: Arc<AtomicUsize>,
    pub(crate) stage: Arc<Mutex<String>>,
    pub(crate) rx: Receiver<SaveOutcome>,
}

#[derive(Clone)]
pub(crate) struct UndoSnapshot {
    pub(crate) job: BuildJob,
    pub(crate) selected: Option<InstanceId>,
    pub(crate) selected_set: HashSet<InstanceId>,
    pub(crate) selection_anchor: Option<InstanceId>,
}

pub(crate) fn load_single_file_outcome_with_progress(
    path: &Path,
    inner_parallelism: usize,
    on_progress: &(dyn Fn(f32, String) + Sync),
) -> BackgroundLoadOutcome {
    let file_name = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("file")
        .to_owned();
    on_progress(0.10, format!("Reading {file_name}..."));
    let bytes = match std::fs::read(path) {
        Ok(b) => b,
        Err(e) => return BackgroundLoadOutcome::Failed(format!("Failed to read {}: {e}", path.display())),
    };
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .map(str::to_ascii_lowercase)
        .unwrap_or_default();
    if ext == "nestc" {
        on_progress(0.50, format!("Opening project {file_name}..."));
        match nestc::read_nestc(&bytes) {
            Ok(job) => {
                on_progress(1.0, format!("Opened {file_name}"));
                BackgroundLoadOutcome::OpenedBed {
                    job: Box::new(job),
                    path: Some(path.to_path_buf()),
                    path_display: path.display().to_string(),
                }
            }
            Err(e) => BackgroundLoadOutcome::Failed(format!("Open bed error: {e}")),
        }
    } else if ext == "3mf" {
        on_progress(0.35, format!("Parsing 3MF {file_name}..."));
        match threemf::read_threemf(&bytes) {
            Ok(items) => {
                let mut unique_meshes: Vec<(usize, Arc<TriMesh>)> = Vec::new();
                let mut seen_ptrs: HashSet<usize> = HashSet::new();
                for item in &items {
                    let key = Arc::as_ptr(&item.mesh) as usize;
                    if seen_ptrs.insert(key) {
                        unique_meshes.push((key, Arc::clone(&item.mesh)));
                    }
                }
                let n_unique = unique_meshes.len().max(1);
                let mesh_workers = inner_parallelism.min(n_unique).clamp(1, 16);
                let tris_by_ptr: HashMap<usize, Arc<SharedTris>> =
                    if mesh_workers <= 1 || unique_meshes.len() <= 1 {
                        unique_meshes
                            .into_iter()
                            .enumerate()
                            .map(|(idx, (key, mesh))| {
                                let frac = 0.55 + 0.40 * ((idx + 1) as f32 / n_unique as f32);
                                on_progress(
                                    frac,
                                    format!("Building normals ({file_name} {}/{n_unique})...", idx + 1),
                                );
                                (key, viewport::mesh_to_shared_tris(&mesh))
                            })
                            .collect()
                    } else {
                        let next = AtomicUsize::new(0);
                        let done_meshes = AtomicUsize::new(0);
                        let results: Mutex<Vec<(usize, Arc<SharedTris>)>> =
                            Mutex::new(Vec::with_capacity(unique_meshes.len()));
                        let unique_ref = &unique_meshes;
                        let file_name_ref = &file_name;
                        std::thread::scope(|s| {
                            for _ in 0..mesh_workers {
                                s.spawn(|| {
                                    let mut local = Vec::new();
                                    loop {
                                        let idx = next.fetch_add(1, Ordering::Relaxed);
                                        let Some((key, mesh)) = unique_ref.get(idx) else {
                                            break;
                                        };
                                        local.push((*key, viewport::mesh_to_shared_tris(mesh)));
                                        let done = done_meshes.fetch_add(1, Ordering::Relaxed) + 1;
                                        let frac = 0.55 + 0.40 * (done as f32 / n_unique as f32);
                                        on_progress(
                                            frac,
                                            format!(
                                                "Building normals ({file_name_ref} {done}/{n_unique})..."
                                            ),
                                        );
                                    }
                                    if let Ok(mut g) = results.lock() {
                                        g.extend(local);
                                    }
                                });
                            }
                        });
                        results.into_inner().unwrap_or_default().into_iter().collect()
                    };

                let prepared = items
                    .into_iter()
                    .filter_map(|item| {
                        let key = Arc::as_ptr(&item.mesh) as usize;
                        let tris = tris_by_ptr.get(&key)?;
                        Some((item, Arc::clone(tris)))
                    })
                    .collect();
                on_progress(1.0, format!("Loaded {file_name}"));
                BackgroundLoadOutcome::Imported {
                    name: file_name,
                    kind: ImportedKind::ThreeMf(prepared),
                }
            }
            Err(e) => BackgroundLoadOutcome::Failed(format!("3MF import error: {e}")),
        }
    } else if ext == "stl" {
        on_progress(0.35, format!("Parsing STL {file_name}..."));
        match stl::parse_stl(&bytes) {
            Ok(mesh) => {
                let mesh = Arc::new(mesh);
                on_progress(0.70, format!("Building normals ({file_name})..."));
                let tris = viewport::mesh_to_shared_tris(&mesh);
                let stem = path
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .unwrap_or("part")
                    .to_owned();
                on_progress(1.0, format!("Loaded {file_name}"));
                BackgroundLoadOutcome::Imported {
                    name: stem,
                    kind: ImportedKind::Stl(mesh, tris),
                }
            }
            Err(e) => BackgroundLoadOutcome::Failed(format!("STL import error: {e}")),
        }
    } else {
        BackgroundLoadOutcome::Failed(format!(
            "Unsupported file '{}' (expected .stl, .3mf, or .nestc)",
            path.display()
        ))
    }
}

pub(crate) struct DupDialogState {
    pub(crate) open: bool,
    pub(crate) axes: [bool; 3],
    pub(crate) counts: [usize; 3],
    pub(crate) total: usize,
    pub(crate) exact_total: bool,
    pub(crate) gap_mm: [f32; 3],
}

impl Default for DupDialogState {
    fn default() -> Self {
        Self {
            open: false,
            axes: [true, true, false],
            counts: [2, 1, 1],
            total: 2,
            exact_total: false,
            gap_mm: [2.5; 3],
        }
    }
}

#[derive(Default)]
pub(crate) struct MoveDialogState {
    pub(crate) open: bool,
    pub(crate) mode_idx: usize,
    pub(crate) xyz: [f32; 3],
}

pub(crate) struct ScaleDialogState {
    pub(crate) open: bool,
    pub(crate) uniform: bool,
    pub(crate) keep_open: bool,
    pub(crate) mode_idx: usize,
    pub(crate) pct: [f32; 3],
    pub(crate) abs_mm: [f32; 3],
    pub(crate) factor: [f32; 3],
    pub(crate) base_dims: [f32; 3],
    pub(crate) initial_dims: [f32; 3],
    pub(crate) initial_snapshot: Option<UndoSnapshot>,
    pub(crate) applied_in_session: usize,
}

impl Default for ScaleDialogState {
    fn default() -> Self {
        Self {
            open: false,
            uniform: true,
            keep_open: false,
            mode_idx: 0,
            pct: [100.0; 3],
            abs_mm: [10.0; 3],
            factor: [1.0; 3],
            base_dims: [10.0; 3],
            initial_dims: [10.0; 3],
            initial_snapshot: None,
            applied_in_session: 0,
        }
    }
}

pub(crate) struct SinterboxDialogState {
    pub(crate) open: bool,
    pub(crate) shape_idx: usize,
    pub(crate) inner_clearance: f32,
    pub(crate) window_mm: f32,
    pub(crate) window_auto: bool,
    pub(crate) bar_mm: f32,
    pub(crate) bar_auto: bool,
    pub(crate) label_enabled: bool,
    pub(crate) label_text: String,
    pub(crate) label_panel_idx: usize,
    pub(crate) label_depth: f32,
    pub(crate) group_name: String,
    pub(crate) group_name_edited: bool,
    pub(crate) transparent: bool,
    pub(crate) single_copies: usize,
    pub(crate) single_gap: f32,
}

impl Default for SinterboxDialogState {
    fn default() -> Self {
        Self {
            open: false,
            shape_idx: 0,
            inner_clearance: 2.5,
            window_mm: 4.0,
            window_auto: true,
            bar_mm: 0.80,
            bar_auto: true,
            label_enabled: true,
            label_text: String::new(),
            label_panel_idx: 0,
            label_depth: 0.8,
            group_name: String::new(),
            group_name_edited: false,
            transparent: true,
            single_copies: 1,
            single_gap: 2.5,
        }
    }
}

pub(crate) struct ColorPickerState {
    pub(crate) open: bool,
    pub(crate) rgb: [u8; 3],
    pub(crate) undo_pushed: bool,
}

impl Default for ColorPickerState {
    fn default() -> Self {
        Self {
            open: false,
            rgb: [220, 220, 220],
            undo_pushed: false,
        }
    }
}

pub(crate) struct FailedPrintDialogState {
    pub(crate) open: bool,
    pub(crate) z_mm: f32,
    pub(crate) filter: usize,
    pub(crate) source_label: String,
    pub(crate) external_job: Option<BuildJob>,
}

impl Default for FailedPrintDialogState {
    fn default() -> Self {
        Self {
            open: false,
            z_mm: 0.0,
            filter: 0,
            source_label: "Current Bed".to_owned(),
            external_job: None,
        }
    }
}

pub(crate) struct SliceDistPanelState {
    pub(crate) open: bool,
    pub(crate) step_mm: f32,
    pub(crate) bed_scale: bool,
    pub(crate) cache: Option<nestcraft_core::slice::SliceDistribution>,
    pub(crate) dirty: bool,
}

impl Default for SliceDistPanelState {
    fn default() -> Self {
        Self {
            open: false,
            step_mm: 1.0,
            bed_scale: false,
            cache: None,
            dirty: false,
        }
    }
}

#[derive(Default)]
pub(crate) struct StairPanelState {
    pub(crate) open: bool,
    pub(crate) config: nestcraft_core::stair::StairConfig,
    pub(crate) selected_only: bool,
    pub(crate) report: Option<nestcraft_core::stair::StairReport>,
}

pub(crate) struct ExportStlDialogState {
    pub(crate) open: bool,
    pub(crate) selected_only: bool,
    pub(crate) prefix: String,
    pub(crate) suffix: String,
    pub(crate) include_id: bool,
    pub(crate) apply_transform: bool,
    pub(crate) collision_error: Option<String>,
}

impl Default for ExportStlDialogState {
    fn default() -> Self {
        Self {
            open: false,
            selected_only: false,
            prefix: String::new(),
            suffix: String::new(),
            include_id: true,
            apply_transform: true,
            collision_error: None,
        }
    }
}

pub(crate) struct CustomMachineDialogState {
    pub(crate) open: bool,
    pub(crate) name: String,
    pub(crate) size_mm: [f32; 3],
    pub(crate) wall_margin: f32,
    pub(crate) min_z: f32,
    pub(crate) clearance: f32,
    pub(crate) bed_origin: BedOrigin,
    pub(crate) material_id: String,
    pub(crate) z_warning_enabled: bool,
    pub(crate) z_warning_threshold_mm: f32,
    pub(crate) ip_address: String,
}

impl Default for CustomMachineDialogState {
    fn default() -> Self {
        Self {
            open: false,
            name: String::new(),
            size_mm: [250.0, 250.0, 300.0],
            wall_margin: 5.0,
            min_z: 0.0,
            clearance: 2.5,
            bed_origin: BedOrigin::FrontLeft,
            material_id: "pa2200".to_owned(),
            z_warning_enabled: false,
            z_warning_threshold_mm: 520.0,
            ip_address: String::new(),
        }
    }
}

/// Target of a right-click context menu in the 3D viewport.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ViewportContextTarget {
    Part(InstanceId),
    NoBuildZone,
    EmptySpace,
}

pub(crate) struct NestCraftApp {
    pub(crate) job: BuildJob,
    pub(crate) selected: Option<InstanceId>,
    pub(crate) selected_set: HashSet<InstanceId>,
    pub(crate) selection_anchor: Option<InstanceId>,
    pub(crate) camera: Camera,
    pub(crate) scene_cache: viewport::SceneCache,
    pub(crate) scene_slot: SceneSlot,
    pub(crate) moving_slot: SceneSlot,
    pub(crate) hl_slot: SceneSlot,
    pub(crate) empty_slot: SceneSlot,
    pub(crate) scene_key: u64,
    pub(crate) hl_key: u64,
    pub(crate) moving_key: u64,
    pub(crate) moving_target: Option<viewport::DragExclude>,
    pub(crate) align_face_target: Option<InstanceId>,
    pub(crate) hovered_face: Option<(InstanceId, usize)>,
    pub(crate) scene_dirty: bool,
    pub(crate) status: String,
    pub(crate) euler_edit: HashMap<InstanceId, [f32; 3]>,
    pub(crate) dup: DupDialogState,
    pub(crate) move_dlg: MoveDialogState,
    pub(crate) scale_dlg: ScaleDialogState,
    pub(crate) sinterbox: SinterboxDialogState,
    pub(crate) label_ui: crate::ui_modals::labels::LabelUiState,
    pub(crate) sprue_ui: crate::ui_modals::sprue::SprueUiState,
    pub(crate) hanger_ui: crate::ui_modals::hanger::AmtHangerDialogState,
    pub(crate) measure_ui: crate::ui_modals::measure::MeasureUiState,
    pub(crate) boolean_ui: crate::ui_modals::boolean::BooleanUiState,
    pub(crate) shell_ui: crate::ui_modals::shell::ShellUiState,
    pub(crate) z_comp_ui: crate::ui_modals::compensate::ZCompUiState,
    pub(crate) edit_mesh_ui: crate::ui_modals::edit_mesh::EditMeshUiState,
    pub(crate) move_face_ui: crate::ui_modals::move_face::MoveFaceUiState,
    pub(crate) split_ui: crate::ui_modals::split::SplitUiState,
    pub(crate) firewall_ui: crate::ui_modals::firewall::FirewallDialogState,
    pub(crate) color_picker: ColorPickerState,
    pub(crate) pending_keep_delete: Option<KeepOrDeleteAction>,
    pub(crate) export_stl: ExportStlDialogState,
    /// When true the No-Build Zone mesh can be picked and dragged in the viewport.
    pub(crate) nbz_editing: bool,
    pub(crate) report_dialog_open: bool,
    pub(crate) report_preview: Option<nestcraft_core::report::BuildReport>,
    pub(crate) quoting_db_dialog_open: bool,
    pub(crate) quoting_db_ui: crate::ui_modals::quoting_db::QuotingDbUiState,
    pub(crate) quoting_config: nestcraft_core::report::QuotingConfig,
    pub(crate) quote_search: crate::ui_modals::quote_search::QuoteSearchState,
    pub(crate) recent_jobs: Vec<PathBuf>,
    pub(crate) updater: crate::update::Updater,
    pub(crate) cleaning_sheet_dialog_open: bool,
    pub(crate) cleaning_sheet_config: nestcraft_core::cleaning_sheet::CleaningSheetConfig,
    pub(crate) capturer: Option<Arc<solidcraft_viewport_gpu::capture::Capturer>>,
    pub(crate) failed_print: FailedPrintDialogState,
    pub(crate) nest2d_dialog_open: bool,
    pub(crate) nest2d_config: nestcraft_core::nest2d::Nest2dConfig,
    pub(crate) nest2d_last_result: Option<nestcraft_core::nest2d::Nest2dResult>,
    pub(crate) nest3d_dialog_open: bool,
    pub(crate) nest3d_advanced_open: bool,
    pub(crate) nest3d_config: nestcraft_core::nest3d::Nest3dConfig,
    pub(crate) nest3d_last_result: Option<nestcraft_core::nest3d::Nest3dResult>,
    pub(crate) nest3d_profile: Option<nestcraft_core::nest3d::Nest3dProfile>,
    pub(crate) nest3d_profiler_open: bool,
    pub(crate) nest3d_profiler_ui: crate::ui_modals::nest3d_profiler::Nest3dProfilerUiState,
    pub(crate) nest3d_task: Option<ActiveNest3dTask>,
    pub(crate) nest3d_sys_avail_ram_bytes: u64,
    pub(crate) gravity_settle_dialog_open: bool,
    pub(crate) gravity_settle_config: nestcraft_core::compact::GravitySettleConfig,
    pub(crate) gravity_settle_last_result: Option<nestcraft_core::compact::GravitySettleResult>,
    pub(crate) slice_dist: SliceDistPanelState,
    pub(crate) thermal_map_open: bool,
    pub(crate) thermal_cloud_visible: bool,
    pub(crate) show_z_warning_zone: bool,
    pub(crate) thermal_report: Option<nestcraft_core::thermal::ThermalMapReport>,
    pub(crate) thermal_dirty: bool,
    pub(crate) collision_check_active: bool,
    pub(crate) collision_cache: nestcraft_core::collision::CollisionCache,
    pub(crate) collision_report: Option<nestcraft_core::collision::CollisionReport>,
    pub(crate) collision_overlay_nonempty: bool,
    pub(crate) interlock_check_active: bool,
    pub(crate) interlock_report: Option<nestcraft_core::interlock::InterlockReport>,
    pub(crate) interlock_dirty: bool,
    pub(crate) stair: StairPanelState,
    pub(crate) drag_state: Option<DragState>,
    pub(crate) rotate_gizmo_open: bool,
    pub(crate) rotate_drag: Option<RotateDragState>,
    pub(crate) drag_zone: Option<DragZoneState>,
    pub(crate) box_select: Option<BoxSelectState>,
    pub(crate) zoom_rect_mode: bool,
    pub(crate) zoom_rect: Option<(egui::Pos2, egui::Pos2)>,
    pub(crate) viewport_aspect: f64,
    pub(crate) load_task: Option<ActiveLoadTask>,
    pub(crate) post_import_check_task: Option<ActivePostImportCheckTask>,
    pub(crate) export_stl_task: Option<ActiveExportStlTask>,
    pub(crate) save_task: Option<ActiveSaveTask>,
    pub(crate) save_hint: Option<(String, bool, std::time::Instant)>,
    pub(crate) current_bed_path: Option<PathBuf>,
    pub(crate) last_saved_config: Option<SavedBedConfig>,
    pub(crate) calc_task: Option<BackgroundCalcTask>,
    pub(crate) below_zero_import_dialog: Vec<(InstanceId, f32)>,
    pub(crate) thin_wall_warnings: Vec<(InstanceId, String, f32)>,
    pub(crate) thin_wall_warning_since: Option<std::time::Instant>,
    pub(crate) undo_stack: Vec<UndoSnapshot>,
    pub(crate) redo_stack: Vec<UndoSnapshot>,
    pub(crate) viewport_ctx_menu: Option<ViewportContextTarget>,
    pub(crate) compass_drag: CompassDrag,
    #[cfg(test)]
    pub(crate) sample_counter: u32,
    pub(crate) library: crate::library::LibraryState,
    pub(crate) manifold_cache: HashMap<PartId, ManifoldReport>,
    pub(crate) part_thumbs: HashMap<PartId, egui::TextureHandle>,
    pub(crate) expanded_parts: HashSet<PartId>,
    pub(crate) scroll_tree_to_selection: Option<InstanceId>,
    pub(crate) active_machine_slot: usize,
    pub(crate) machine_presets: [MachinePresetConfig; MACHINE_SLOT_COUNT],
    pub(crate) machine_ping: crate::machine_status::MachinePingMonitor,
    pub(crate) custom_machine: CustomMachineDialogState,
    pub(crate) orthographic_view: bool,
    pub(crate) new_group_name: String,
    pub(crate) view_bar_rect: Option<egui::Rect>,
    pub(crate) repair_badge_rect: Option<egui::Rect>,
    pub(crate) error_inspect: Option<MeshErrorInspection>,
    pub(crate) studio_prev_camera: Option<Camera>,
    pub(crate) studio_hud_rect: Option<egui::Rect>,
}

/// Active isolated mesh-error inspection state in the 3D viewport.
#[derive(Clone)]
pub(crate) struct MeshErrorInspection {
    pub(crate) part_id: PartId,
    pub(crate) transform: nestcraft_core::model::Transform3x4,
    pub(crate) errors: manifold::MeshErrors,
    pub(crate) xray_edges: bool,
}

pub(crate) fn default_true() -> bool {
    true
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub(crate) struct NoBuildZoneConfig {
    pub(crate) name: String,
    pub(crate) position: [f32; 3],
    pub(crate) rotation_deg: [f32; 3],
    pub(crate) clearance_mm: f32,
    pub(crate) enabled: bool,
    pub(crate) visible: bool,
    #[serde(default = "default_true")]
    pub(crate) locked: bool,
}

impl From<&NoBuildZone> for NoBuildZoneConfig {
    fn from(z: &NoBuildZone) -> Self {
        Self {
            name: z.name.clone(),
            position: z.position,
            rotation_deg: z.rotation_deg,
            clearance_mm: z.clearance_mm,
            enabled: z.enabled,
            visible: z.visible,
            locked: z.locked,
        }
    }
}

pub(crate) const MACHINE_SLOT_COUNT: usize = 6;
pub(crate) const P100_MACHINE_SLOT: usize = 2;
pub(crate) const CUSTOM_MACHINE_SLOT: usize = 5;
/// Effective Formiga P110 / P110 Velocis / P100 build envelope after scaling (`mm`).
pub(crate) const FORMIGA_EFFECTIVE_SIZE_MM: [f32; 3] = [195.0, 240.0, 300.0];
pub(crate) const FORMIGA_WALL_MARGIN_MM: f32 = 10.0;
pub(crate) const FARSOON_WALL_MARGIN_MM: f32 = 17.0;
pub(crate) const CURRENT_MACHINE_PRESET_VERSION: u32 = 5;

/// Default network IP address for each built-in machine slot (from shop wiki).
pub(crate) fn default_ip_for_slot(slot: usize) -> Option<&'static str> {
    match slot {
        0 => Some("192.115.0.101"),
        1 => Some("192.115.0.105"),
        2 => Some("192.115.0.100"),
        3 => Some("192.115.0.180"),
        4 => Some("192.115.0.169"),
        _ => None,
    }
}

pub(crate) fn slot_supports_no_build_zone(slot: usize) -> bool {
    slot != P100_MACHINE_SLOT
}

/// Fixed material ID for machines locked to a single powder, or `None` when selectable.
pub(crate) fn slot_fixed_material_id(slot: usize) -> Option<&'static str> {
    match slot {
        0 | 1 => Some("pa2200"),
        P100_MACHINE_SLOT => Some("pa3200gb"),
        _ => None,
    }
}

fn normalize_machine_presets(presets: &mut [MachinePresetConfig; MACHINE_SLOT_COUNT]) {
    for (slot, preset) in presets.iter_mut().enumerate() {
        if let Some(fixed) = slot_fixed_material_id(slot) {
            preset.material_id = fixed.to_owned();
        }
        if preset.version < 2 && matches!(slot, 0 | 1 | P100_MACHINE_SLOT) {
            preset.size_mm = FORMIGA_EFFECTIVE_SIZE_MM;
        }
        if preset.version < 3 {
            match slot {
                0 | 1 | P100_MACHINE_SLOT => preset.wall_margin_mm = FORMIGA_WALL_MARGIN_MM,
                3 | 4 => preset.wall_margin_mm = FARSOON_WALL_MARGIN_MM,
                _ => {}
            }
        }
        if preset.version < 4 && matches!(slot, 3 | 4) && preset.z_warning_threshold_mm.is_none() {
            preset.z_warning_threshold_mm = Some(520.0);
        }
        if preset.version < 5 && preset.ip_address.is_none() {
            preset.ip_address = default_ip_for_slot(slot).map(str::to_owned);
        }
        preset.version = CURRENT_MACHINE_PRESET_VERSION;
    }
}

fn default_preset_material_id() -> String {
    "pa2200".to_owned()
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub(crate) struct MachinePresetConfig {
    pub(crate) name: String,
    pub(crate) size_mm: [f32; 3],
    pub(crate) wall_margin_mm: f32,
    pub(crate) min_z_mm: f32,
    pub(crate) clearance_mm: f32,
    #[serde(default)]
    pub(crate) bed_origin: BedOrigin,
    #[serde(default = "default_preset_material_id")]
    pub(crate) material_id: String,
    #[serde(default)]
    pub(crate) z_warning_threshold_mm: Option<f32>,
    #[serde(default)]
    pub(crate) ip_address: Option<String>,
    #[serde(default)]
    pub(crate) version: u32,
}

pub(crate) fn default_machine_presets() -> [MachinePresetConfig; MACHINE_SLOT_COUNT] {
    [
        MachinePresetConfig {
            name: "EOS Formiga P110".to_owned(),
            size_mm: FORMIGA_EFFECTIVE_SIZE_MM,
            wall_margin_mm: FORMIGA_WALL_MARGIN_MM,
            min_z_mm: 0.0,
            clearance_mm: 2.5,
            bed_origin: BedOrigin::FrontLeft,
            material_id: "pa2200".to_owned(),
            z_warning_threshold_mm: None,
            ip_address: default_ip_for_slot(0).map(str::to_owned),
            version: CURRENT_MACHINE_PRESET_VERSION,
        },
        MachinePresetConfig {
            name: "EOS Formiga P110 Velocis".to_owned(),
            size_mm: FORMIGA_EFFECTIVE_SIZE_MM,
            wall_margin_mm: FORMIGA_WALL_MARGIN_MM,
            min_z_mm: 0.0,
            clearance_mm: 2.5,
            bed_origin: BedOrigin::FrontLeft,
            material_id: "pa2200".to_owned(),
            z_warning_threshold_mm: None,
            ip_address: default_ip_for_slot(1).map(str::to_owned),
            version: CURRENT_MACHINE_PRESET_VERSION,
        },
        MachinePresetConfig {
            name: "EOS Formiga P100".to_owned(),
            size_mm: FORMIGA_EFFECTIVE_SIZE_MM,
            wall_margin_mm: FORMIGA_WALL_MARGIN_MM,
            min_z_mm: 0.0,
            clearance_mm: 2.5,
            bed_origin: BedOrigin::FrontLeft,
            material_id: "pa3200gb".to_owned(),
            z_warning_threshold_mm: None,
            ip_address: default_ip_for_slot(2).map(str::to_owned),
            version: CURRENT_MACHINE_PRESET_VERSION,
        },
        MachinePresetConfig {
            name: "Farsoon HT403P".to_owned(),
            size_mm: MachineProfile::FarsoonHT403P.size_mm(),
            wall_margin_mm: FARSOON_WALL_MARGIN_MM,
            min_z_mm: 0.0,
            clearance_mm: 2.5,
            bed_origin: BedOrigin::Center,
            material_id: "pa2200".to_owned(),
            z_warning_threshold_mm: Some(520.0),
            ip_address: default_ip_for_slot(3).map(str::to_owned),
            version: CURRENT_MACHINE_PRESET_VERSION,
        },
        MachinePresetConfig {
            name: "Farsoon SS403P".to_owned(),
            size_mm: MachineProfile::FarsoonHT403P.size_mm(),
            wall_margin_mm: FARSOON_WALL_MARGIN_MM,
            min_z_mm: 0.0,
            clearance_mm: 2.5,
            bed_origin: BedOrigin::Center,
            material_id: "fs3300".to_owned(),
            z_warning_threshold_mm: Some(520.0),
            ip_address: default_ip_for_slot(4).map(str::to_owned),
            version: CURRENT_MACHINE_PRESET_VERSION,
        },
        MachinePresetConfig {
            name: "Custom SLS".to_owned(),
            size_mm: [250.0, 250.0, 300.0],
            wall_margin_mm: 5.0,
            min_z_mm: 0.0,
            clearance_mm: 2.5,
            bed_origin: BedOrigin::FrontLeft,
            material_id: "pa2200".to_owned(),
            z_warning_threshold_mm: None,
            ip_address: None,
            version: CURRENT_MACHINE_PRESET_VERSION,
        },
    ]
}

const RECENT_JOBS_FILE: &str = "recent_jobs.json";
const MAX_RECENT_JOBS: usize = 12;

pub(crate) fn load_recent_jobs_from_dir(dir: &Path) -> Vec<PathBuf> {
    let Ok(bytes) = std::fs::read(dir.join(RECENT_JOBS_FILE)) else {
        return Vec::new();
    };
    serde_json::from_slice::<Vec<PathBuf>>(&bytes).unwrap_or_default()
}

/// Write `bytes` to `path` via a sibling temporary file and atomic rename so a mid-write failure never truncates an existing file.
pub(crate) fn write_bytes_atomic(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    use std::io::Write as _;
    let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) else {
        return std::fs::write(path, bytes);
    };
    let stem = path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| "file".to_owned());
    let tmp = parent.join(format!(".{stem}.tmp.{}", std::process::id()));
    let write_res = (|| -> std::io::Result<()> {
        let mut f = std::fs::File::create(&tmp)?;
        f.write_all(bytes)?;
        f.sync_all()?;
        Ok(())
    })();
    if let Err(e) = write_res {
        let _ = std::fs::remove_file(&tmp);
        return Err(e);
    }
    if let Err(_e) = std::fs::rename(&tmp, path) {
        #[cfg(windows)]
        let rename_res = {
            let _ = std::fs::remove_file(path);
            std::fs::rename(&tmp, path)
        };
        #[cfg(not(windows))]
        let rename_res = Err(_e);
        if let Err(err) = rename_res {
            let _ = std::fs::remove_file(&tmp);
            return Err(err);
        }
    }
    Ok(())
}

/// Serialize `value` as pretty JSON and write it atomically to `dir/filename`.
pub(crate) fn save_json_atomic<T: serde::Serialize + ?Sized>(
    dir: &Path,
    filename: &str,
    value: &T,
) -> Result<(), String> {
    std::fs::create_dir_all(dir)
        .map_err(|e| format!("Failed to create {}: {e}", dir.display()))?;
    let json = serde_json::to_string_pretty(value)
        .map_err(|e| format!("Failed to serialize {filename}: {e}"))?;
    write_bytes_atomic(&dir.join(filename), json.as_bytes())
        .map_err(|e| format!("Failed to write {filename}: {e}"))
}

/// Read and deserialize JSON from `dir/filename`, returning `None` if missing or invalid.
pub(crate) fn load_json_from_dir<T: serde::de::DeserializeOwned>(
    dir: &Path,
    filename: &str,
) -> Option<T> {
    let bytes = std::fs::read(dir.join(filename)).ok()?;
    serde_json::from_slice(&bytes).ok()
}

pub(crate) fn save_recent_jobs_to_dir(dir: &Path, paths: &[PathBuf]) -> Result<(), String> {
    save_json_atomic(dir, RECENT_JOBS_FILE, paths)
}

pub(crate) fn nestcraft_data_dir() -> Option<PathBuf> {
    #[cfg(target_os = "windows")]
    let base = std::env::var_os("LOCALAPPDATA").or_else(|| std::env::var_os("APPDATA"));
    #[cfg(not(target_os = "windows"))]
    let base = std::env::var_os("XDG_DATA_HOME").or_else(|| {
        std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/share").into_os_string())
    });
    base.map(|b| PathBuf::from(b).join("NestCraft"))
}

pub(crate) fn save_machine_presets_to_dir(
    dir: &Path,
    presets: &[MachinePresetConfig; MACHINE_SLOT_COUNT],
) -> Result<(), String> {
    save_json_atomic(dir, "machines.json", presets)
}

pub(crate) fn save_quoting_config_to_dir(
    dir: &Path,
    cfg: &nestcraft_core::report::QuotingConfig,
) -> Result<(), String> {
    save_json_atomic(dir, "quoting.json", cfg)
}

pub(crate) fn load_quoting_config_from_dir(
    dir: &Path,
) -> Option<nestcraft_core::report::QuotingConfig> {
    load_json_from_dir::<nestcraft_core::report::QuotingConfig>(dir, "quoting.json")
        .map(|c| c.sanitized())
}

pub(crate) fn load_machine_presets_from_dir(
    dir: &Path,
) -> Option<[MachinePresetConfig; MACHINE_SLOT_COUNT]> {
    let mut presets =
        load_json_from_dir::<[MachinePresetConfig; MACHINE_SLOT_COUNT]>(dir, "machines.json")?;
    normalize_machine_presets(&mut presets);
    Some(presets)
}

pub(crate) fn no_build_zone_dir_for_slot(slot: usize) -> Option<PathBuf> {
    let subdir = match slot {
        0 | 1 => "p110",
        2 => return None,
        3 => "ht403p",
        4 => "ss403p",
        _ => "custom",
    };
    nestcraft_data_dir().map(|d| d.join("no_build_zone").join(subdir))
}

pub(crate) fn load_no_build_zone_for_slot(slot: usize) -> Option<NoBuildZone> {
    if !slot_supports_no_build_zone(slot) {
        return None;
    }
    let dir = no_build_zone_dir_for_slot(slot)?;
    load_no_build_zone_from_dir(&dir)
}

pub(crate) fn sanitize_ascii_filename_part(s: &str) -> String {
    s.chars()
        .filter(|c| c.is_ascii())
        .map(|c| if c.is_ascii_alphanumeric() || matches!(c, '-' | '_') { c } else { '_' })
        .collect()
}

pub(crate) fn export_part_menu_label(selected_count: usize) -> &'static str {
    if selected_count > 1 {
        "Export Parts..."
    } else {
        "Export Part..."
    }
}

/// Format an elapsed duration in milliseconds using adaptive units:
/// `< 1 s` in ms (`"420 ms"`), `1 s .. < 1 min` in seconds (`"12.3 s"`),
/// and `>= 1 min` in minutes and seconds (`"2m 05s"`).
pub(crate) fn format_elapsed_ms(ms: u64) -> String {
    if ms < 1_000 {
        return format!("{ms} ms");
    }
    let tenths = ms.saturating_add(50) / 100;
    if tenths < 600 {
        let secs = tenths / 10;
        let frac = tenths % 10;
        format!("{secs}.{frac} s")
    } else {
        let total_secs = ms.saturating_add(500) / 1_000;
        let mins = total_secs / 60;
        let secs = total_secs % 60;
        format!("{mins}m {secs:02}s")
    }
}

#[derive(Clone, Copy)]
pub(crate) enum ColorMenuChoice {
    OpenPicker,
    Set(Option<[u8; 3]>),
}

pub(crate) fn show_submenu(ui: &mut egui::Ui, label: &str, body: impl FnOnce(&mut egui::Ui)) {
    let btn = ui.add(egui::Button::new(format!("{label} ▸")));
    Container::new(ui.ctx(), Surface::Popup).submenu().show(ui, &btn, body);
}

pub(crate) fn show_color_submenu(ui: &mut egui::Ui) -> Option<ColorMenuChoice> {
    const PRESETS: &[(&str, [u8; 3])] = &[
        ("Red", [224, 72, 72]),
        ("Orange", [235, 140, 52]),
        ("Yellow", [235, 200, 56]),
        ("Green", [72, 188, 108]),
        ("Cyan", [56, 188, 212]),
        ("Blue", [72, 136, 236]),
        ("Purple", [168, 104, 232]),
        ("White", [232, 234, 238]),
    ];
    let mut choice = None;
    show_submenu(ui, "Color", |ui| {
        if ui.button("Color Picker...").clicked() {
            choice = Some(ColorMenuChoice::OpenPicker);
            ui.close();
        }
        ui.separator();
        for &(label, rgb) in PRESETS {
            let swatch = egui::RichText::new("■").color(egui::Color32::from_rgb(rgb[0], rgb[1], rgb[2]));
            ui.horizontal(|ui| {
                ui.label(swatch);
                if ui.button(label).clicked() {
                    choice = Some(ColorMenuChoice::Set(Some(rgb)));
                    ui.close();
                }
            });
        }
        ui.separator();
        if ui.button("Reset Default").clicked() {
            choice = Some(ColorMenuChoice::Set(None));
            ui.close();
        }
    });
    choice
}

pub(crate) const THUMB_PX: usize = 20;

pub(crate) fn render_part_thumbnail(mesh: &TriMesh) -> egui::ColorImage {
    let mut rgba = vec![0_u8; THUMB_PX * THUMB_PX * 4];
    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        return egui::ColorImage::from_rgba_unmultiplied([THUMB_PX, THUMB_PX], &rgba);
    }
    let right = [0.707_106_77_f32, -0.707_106_77, 0.0];
    let up = [-0.408_248_3_f32, -0.408_248_3, 0.816_496_6];
    let fwd = [0.577_350_26_f32, 0.577_350_26, 0.577_350_26];
    let light = [0.35_f32, -0.25, 0.90];
    let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

    let mut min_u = f32::INFINITY;
    let mut max_u = f32::NEG_INFINITY;
    let mut min_v = f32::INFINITY;
    let mut max_v = f32::NEG_INFINITY;
    let p_step = (mesh.positions.len() / 2000).max(1);
    for p in mesh.positions.iter().step_by(p_step) {
        let u = dot(*p, right);
        let v = dot(*p, up);
        min_u = min_u.min(u);
        max_u = max_u.max(u);
        min_v = min_v.min(v);
        max_v = max_v.max(v);
    }
    let span = (max_u - min_u).max(max_v - min_v).max(1e-4);
    let pad = 1.5_f32;
    let usable = THUMB_PX as f32 - 2.0 * pad;
    let scale = usable / span;
    let cx = (min_u + max_u) * 0.5;
    let cy = (min_v + max_v) * 0.5;
    let half = THUMB_PX as f32 * 0.5;
    let project = |p: [f32; 3]| -> [f32; 3] {
        [
            half + (dot(p, right) - cx) * scale,
            half - (dot(p, up) - cy) * scale,
            dot(p, fwd),
        ]
    };

    let mut zbuf = [f32::NEG_INFINITY; THUMB_PX * THUMB_PX];
    let t_step = (mesh.indices.len() / 500).max(1);
    for (tri_i, tri) in mesh.indices.iter().enumerate().step_by(t_step) {
        let Some(&p0) = mesh.positions.get(tri[0] as usize) else { continue };
        let Some(&p1) = mesh.positions.get(tri[1] as usize) else { continue };
        let Some(&p2) = mesh.positions.get(tri[2] as usize) else { continue };
        let a = project(p0);
        let b = project(p1);
        let c = project(p2);
        let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        if area.abs() < 1e-4 {
            continue;
        }
        let inv_area = 1.0 / area;
        let n = mesh.tri_normals.get(tri_i).copied().unwrap_or([0.0, 0.0, 1.0]);
        let shade = (0.38 + 0.62 * dot(n, light).abs()).clamp(0.0, 1.0);
        let lum = (shade * 255.0).round() as u8;

        let x0 = (a[0].min(b[0]).min(c[0]).floor() as isize).clamp(0, THUMB_PX as isize - 1) as usize;
        let x1 = (a[0].max(b[0]).max(c[0]).ceil() as isize).clamp(0, THUMB_PX as isize - 1) as usize;
        let y0 = (a[1].min(b[1]).min(c[1]).floor() as isize).clamp(0, THUMB_PX as isize - 1) as usize;
        let y1 = (a[1].max(b[1]).max(c[1]).ceil() as isize).clamp(0, THUMB_PX as isize - 1) as usize;
        for py in y0..=y1 {
            let fy = py as f32 + 0.5;
            for px in x0..=x1 {
                let fx = px as f32 + 0.5;
                let w0 = ((b[0] - fx) * (c[1] - fy) - (b[1] - fy) * (c[0] - fx)) * inv_area;
                let w1 = ((c[0] - fx) * (a[1] - fy) - (c[1] - fy) * (a[0] - fx)) * inv_area;
                let w2 = 1.0 - w0 - w1;
                if w0 >= -1e-3 && w1 >= -1e-3 && w2 >= -1e-3 {
                    let z = w0 * a[2] + w1 * b[2] + w2 * c[2];
                    let idx = py * THUMB_PX + px;
                    if z > zbuf[idx] {
                        zbuf[idx] = z;
                        let off = idx * 4;
                        rgba[off] = lum;
                        rgba[off + 1] = lum;
                        rgba[off + 2] = lum;
                        rgba[off + 3] = 255;
                    }
                }
            }
        }
    }
    egui::ColorImage::from_rgba_unmultiplied([THUMB_PX, THUMB_PX], &rgba)
}

pub(crate) fn format_export_stl_stem(
    prefix: &str,
    part_name: &str,
    instance_id: u32,
    include_id: bool,
    suffix: &str,
) -> String {
    let clean_prefix = sanitize_ascii_filename_part(prefix);
    let clean_suffix = sanitize_ascii_filename_part(suffix);
    let clean_name = sanitize_ascii_filename_part(part_name);
    let base = if include_id {
        format!("{clean_prefix}{clean_name}_{instance_id}{clean_suffix}")
    } else {
        format!("{clean_prefix}{clean_name}{clean_suffix}")
    };
    if base.is_empty() {
        format!("part_{instance_id}")
    } else {
        base
    }
}

pub(crate) fn save_no_build_zone_config_to_dir(dir: &Path, zone: &NoBuildZone) -> Result<(), String> {
    let cfg = NoBuildZoneConfig::from(zone);
    save_json_atomic(dir, "config.json", &cfg)
}

pub(crate) fn load_no_build_zone_from_dir(dir: &Path) -> Option<NoBuildZone> {
    let stl_bytes = std::fs::read(dir.join("zone.stl")).ok()?;
    let mesh = stl::parse_stl(&stl_bytes).ok()?;
    let cfg_bytes = std::fs::read(dir.join("config.json")).ok()?;
    let cfg: NoBuildZoneConfig = serde_json::from_slice(&cfg_bytes).ok()?;
    Some(NoBuildZone {
        name: cfg.name,
        mesh: Arc::new(mesh),
        position: cfg.position,
        rotation_deg: cfg.rotation_deg,
        clearance_mm: cfg.clearance_mm,
        enabled: cfg.enabled,
        visible: cfg.visible,
        locked: cfg.locked,
    })
}

pub(crate) const VIEW_CYCLE: [StandardView; 7] = [
    StandardView::Iso,
    StandardView::Top,
    StandardView::Bottom,
    StandardView::Front,
    StandardView::Back,
    StandardView::Right,
    StandardView::Left,
];

pub(crate) fn view_label(view: StandardView) -> &'static str {
    match view {
        StandardView::Iso => "Iso",
        StandardView::Top => "Top",
        StandardView::Bottom => "Bottom",
        StandardView::Front => "Front",
        StandardView::Back => "Back",
        StandardView::Right => "Right",
        StandardView::Left => "Left",
    }
}

pub(crate) fn distribute_compact_grid(total: usize, enabled: [bool; 3]) -> [usize; 3] {
    let total = total.max(1);
    let active: Vec<usize> = (0..3).filter(|&k| enabled[k]).collect();
    let mut out = [1usize; 3];
    match active.as_slice() {
        [] => out[0] = total,
        &[a] => out[a] = total,
        &[a, b] => {
            let mut best = (total, 1usize, total, total - 1);
            let limit = (total as f64).sqrt().ceil() as usize + 1;
            for x in 1..=limit {
                let y = total.div_ceil(x);
                let prod = x * y;
                let spread = x.abs_diff(y);
                let score = (prod, spread);
                if score < (best.2, best.3) {
                    best = (x.max(y), x.min(y), prod, spread);
                }
            }
            out[a] = best.0;
            out[b] = best.1;
        }
        _ => {
            let mut best = (total, 1usize, 1usize, total, total - 1);
            let limit = (total as f64).cbrt().ceil() as usize + 2;
            for z in 1..=limit {
                let rem = total.div_ceil(z);
                let y_lim = (rem as f64).sqrt().ceil() as usize + 1;
                for y in 1..=y_lim {
                    let x = total.div_ceil(y * z);
                    let prod = x * y * z;
                    let max_d = x.max(y).max(z);
                    let min_d = x.min(y).min(z);
                    let spread = max_d - min_d;
                    if (prod, spread) < (best.3, best.4) {
                        let mut dims = [x, y, z];
                        dims.sort_unstable_by(|a, b| b.cmp(a));
                        best = (dims[0], dims[1], dims[2], prod, spread);
                    }
                }
            }
            out = [best.0, best.1, best.2];
        }
    }
    out
}


impl NestCraftApp {
    pub(crate) fn new_with_capturer(
        capturer: Option<Arc<solidcraft_viewport_gpu::capture::Capturer>>,
    ) -> Self {
        let machine_presets = nestcraft_data_dir()
            .and_then(|d| load_machine_presets_from_dir(&d))
            .unwrap_or_else(default_machine_presets);
        let p0 = &machine_presets[0];
        let mut job = BuildJob::new(MachineProfile::custom(&p0.name, p0.size_mm));
        job.wall_margin_mm = p0.wall_margin_mm;
        job.min_z_mm = p0.min_z_mm;
        job.clearance_mm = p0.clearance_mm;
        job.bed_origin = p0.bed_origin;
        job.material_id = p0.material_id.clone();
        job.no_build_zone = load_no_build_zone_for_slot(0);
        let nest3d_config = nestcraft_core::nest3d::Nest3dConfig::from_job(&job);
        let mut camera = viewport::default_camera_with_origin(&job.machine, job.bed_origin);
        camera.distance *= (camera.fov * 0.5).tan() / 0.4;
        camera.fov = 0.0;
        let gravity_settle_config = nestcraft_core::compact::GravitySettleConfig::from_job(&job);
        let quoting_config = nestcraft_data_dir()
            .and_then(|d| load_quoting_config_from_dir(&d))
            .unwrap_or_else(|| nestcraft_core::report::QuotingConfig::for_job(&job));
        let quote_search_dirs = nestcraft_data_dir()
            .map(|d| crate::ui_modals::quote_search::load_quote_search_dirs_from_dir(&d))
            .unwrap_or_default();
        let cached_quote_index = nestcraft_data_dir().and_then(|d| {
            crate::ui_modals::quote_search::load_quote_search_index_from_dir(
                &d,
                &quote_search_dirs,
            )
        });
        let quote_search_index_loaded = cached_quote_index.is_some();
        let quote_search_index = cached_quote_index.unwrap_or_default();
        let recent_jobs = nestcraft_data_dir()
            .map(|d| load_recent_jobs_from_dir(&d))
            .unwrap_or_default();
        let updater = crate::update::Updater::with_data_dir(nestcraft_data_dir());
        let scene_cache = viewport::SceneCache::default();
        Self {
            job,
            selected: None,
            selected_set: HashSet::new(),
            selection_anchor: None,
            camera,
            scene_cache,
            scene_slot: Arc::new(Mutex::new(None)),
            moving_slot: Arc::new(Mutex::new(None)),
            hl_slot: Arc::new(Mutex::new(None)),
            empty_slot: Arc::new(Mutex::new(None)),
            scene_key: 1,
            hl_key: 0,
            moving_key: 1,
            moving_target: None,
            align_face_target: None,
            hovered_face: None,
            scene_dirty: true,
            status: "Ready — import an STL/3MF or add a part from the Library.".to_owned(),
            euler_edit: HashMap::new(),
            dup: DupDialogState::default(),
            move_dlg: MoveDialogState::default(),
            scale_dlg: ScaleDialogState::default(),
            sinterbox: SinterboxDialogState::default(),
            label_ui: crate::ui_modals::labels::LabelUiState::default(),
            sprue_ui: crate::ui_modals::sprue::SprueUiState::default(),
            hanger_ui: crate::ui_modals::hanger::AmtHangerDialogState::default(),
            measure_ui: crate::ui_modals::measure::MeasureUiState::default(),
            boolean_ui: crate::ui_modals::boolean::BooleanUiState::default(),
            shell_ui: crate::ui_modals::shell::ShellUiState::default(),
            z_comp_ui: crate::ui_modals::compensate::ZCompUiState::default(),
            edit_mesh_ui: crate::ui_modals::edit_mesh::EditMeshUiState::default(),
            move_face_ui: crate::ui_modals::move_face::MoveFaceUiState::default(),
            split_ui: crate::ui_modals::split::SplitUiState::default(),
            firewall_ui: crate::ui_modals::firewall::FirewallDialogState::default(),
            color_picker: ColorPickerState::default(),
            pending_keep_delete: None,
            export_stl: ExportStlDialogState::default(),
            nbz_editing: false,
            report_dialog_open: false,
            report_preview: None,
            quoting_db_dialog_open: false,
            quoting_db_ui: crate::ui_modals::quoting_db::QuotingDbUiState::default(),
            quoting_config,
            quote_search: crate::ui_modals::quote_search::QuoteSearchState {
                dirs: quote_search_dirs,
                index: quote_search_index,
                index_loaded: quote_search_index_loaded,
                ..Default::default()
            },
            recent_jobs,
            updater,
            cleaning_sheet_dialog_open: false,
            cleaning_sheet_config: nestcraft_core::cleaning_sheet::CleaningSheetConfig::default(),
            capturer,
            failed_print: FailedPrintDialogState::default(),
            nest2d_dialog_open: false,
            nest2d_config: nestcraft_core::nest2d::Nest2dConfig::default(),
            nest2d_last_result: None,
            nest3d_dialog_open: false,
            nest3d_advanced_open: false,
            nest3d_config,
            nest3d_last_result: None,
            nest3d_profile: None,
            nest3d_profiler_open: false,
            nest3d_profiler_ui: crate::ui_modals::nest3d_profiler::Nest3dProfilerUiState::default(),
            nest3d_task: None,
            nest3d_sys_avail_ram_bytes: 4 * 1024 * 1024 * 1024,
            gravity_settle_dialog_open: false,
            gravity_settle_config,
            gravity_settle_last_result: None,
            slice_dist: SliceDistPanelState::default(),
            thermal_map_open: false,
            thermal_cloud_visible: true,
            show_z_warning_zone: false,
            thermal_report: None,
            collision_check_active: false,
            collision_cache: nestcraft_core::collision::CollisionCache::new(),
            collision_report: None,
            collision_overlay_nonempty: false,
            interlock_check_active: false,
            interlock_report: None,
            interlock_dirty: false,
            thermal_dirty: false,
            stair: StairPanelState::default(),
            drag_state: None,
            rotate_gizmo_open: false,
            rotate_drag: None,
            drag_zone: None,
            box_select: None,
            zoom_rect_mode: false,
            zoom_rect: None,
            viewport_aspect: 16.0 / 9.0,
            load_task: None,
            post_import_check_task: None,
            export_stl_task: None,
            save_task: None,
            save_hint: None,
            current_bed_path: None,
            last_saved_config: None,
            calc_task: None,
            below_zero_import_dialog: Vec::new(),
            thin_wall_warnings: Vec::new(),
            thin_wall_warning_since: None,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            viewport_ctx_menu: None,
            compass_drag: CompassDrag::default(),
            #[cfg(test)]
            sample_counter: 0,
            library: crate::library::LibraryState::default(),
            manifold_cache: HashMap::new(),
            part_thumbs: HashMap::new(),
            expanded_parts: HashSet::new(),
            scroll_tree_to_selection: None,
            active_machine_slot: 0,
            machine_presets,
            machine_ping: crate::machine_status::MachinePingMonitor::default(),
            custom_machine: CustomMachineDialogState::default(),
            orthographic_view: true,
            new_group_name: String::new(),
            view_bar_rect: None,
            repair_badge_rect: None,
            error_inspect: None,
            studio_prev_camera: None,
            studio_hud_rect: None,
        }
    }

    pub(crate) fn manifold_report(&mut self, part_id: PartId) -> Option<ManifoldReport> {
        if let Some(report) = self.manifold_cache.get(&part_id) {
            return Some(report.clone());
        }
        let mesh = self.job.part(part_id)?.mesh.clone();
        let report = manifold::analyze_mesh(&mesh);
        self.manifold_cache.insert(part_id, report.clone());
        Some(report)
    }

    pub(crate) fn faulty_placed_instance_ids_cached(&self) -> Vec<InstanceId> {
        self.job
            .instances
            .iter()
            .filter_map(|inst| {
                self.manifold_cache
                    .get(&inst.part_id)
                    .filter(|r| !r.is_watertight_manifold())
                    .map(|_| inst.id)
            })
            .collect()
    }

    #[cfg(test)]
    pub(crate) fn faulty_placed_instance_ids(&mut self) -> Vec<InstanceId> {
        let pairs: Vec<(InstanceId, PartId)> = self.job.instances.iter().map(|i| (i.id, i.part_id)).collect();
        pairs
            .into_iter()
            .filter_map(|(iid, pid)| {
                self.manifold_report(pid)
                    .filter(|r| !r.is_watertight_manifold())
                    .map(|_| iid)
            })
            .collect()
    }

    pub(crate) fn apply_machine_slot(&mut self, slot: usize) {
        let idx = slot.min(MACHINE_SLOT_COUNT - 1);
        self.active_machine_slot = idx;
        let material_id = slot_fixed_material_id(idx)
            .map(str::to_owned)
            .unwrap_or_else(|| self.machine_presets[idx].material_id.clone());
        self.machine_presets[idx].material_id = material_id.clone();
        let p = &self.machine_presets[idx];
        self.job.machine = MachineProfile::custom(&p.name, p.size_mm);
        self.job.wall_margin_mm = p.wall_margin_mm;
        self.job.min_z_mm = p.min_z_mm;
        self.job.clearance_mm = p.clearance_mm;
        self.job.bed_origin = p.bed_origin;
        self.job.material_id = material_id;
        self.sync_z_warning_cache();
        self.quoting_config.apply_machine_defaults(&self.job.machine);
        self.job.no_build_zone = load_no_build_zone_for_slot(idx);
        self.camera = self.default_camera_for_job();
        self.mark_dirty();
        if self.report_dialog_open {
            self.regenerate_report_preview();
        }
        self.status = format!("Active machine: {}", self.job.machine.name());
    }

    pub(crate) fn regenerate_report_preview(&mut self) {
        let mut rep = nestcraft_core::report::BuildReport::generate_with_config(
            &self.job,
            &self.quoting_config,
        );
        rep.logo_png = self
            .quoting_config
            .logo_png_path
            .as_deref()
            .and_then(|p| std::fs::read(p).ok());
        self.report_preview = Some(rep);
    }

    pub(crate) fn build_export_report(&self) -> nestcraft_core::report::BuildReport {
        let mut rep = nestcraft_core::report::BuildReport::generate_with_config(
            &self.job,
            &self.quoting_config,
        );
        rep.logo_png = self
            .quoting_config
            .logo_png_path
            .as_deref()
            .and_then(|p| std::fs::read(p).ok());
        rep.views = crate::report_views::render_platform_views(&self.job, self.capturer.as_deref());
        rep.part_thumbnails =
            crate::report_views::render_part_thumbnails(&self.job, &rep, self.capturer.as_deref());
        rep
    }

    pub(crate) fn persist_quoting_config(&self) {
        if let Some(dir) = nestcraft_data_dir() {
            let _ = save_quoting_config_to_dir(&dir, &self.quoting_config);
        }
    }

    pub(crate) fn open_report_dialog(&mut self) {
        self.regenerate_report_preview();
        self.report_dialog_open = true;
    }

    pub(crate) fn open_cleaning_sheet_dialog(&mut self, force_selected: bool) {
        use nestcraft_core::cleaning_sheet::CleaningSheetScope;
        self.cleaning_sheet_config.scope = if force_selected || !self.selected_set.is_empty() {
            CleaningSheetScope::Selected
        } else {
            CleaningSheetScope::AllVisible
        };
        self.cleaning_sheet_dialog_open = true;
    }

    pub(crate) fn cleaning_sheet_job_title(&self) -> String {
        self.current_bed_path
            .as_deref()
            .and_then(|p| p.file_stem())
            .and_then(|s| s.to_str())
            .filter(|s| !s.trim().is_empty())
            .unwrap_or("Untitled Bed")
            .to_owned()
    }

    pub(crate) fn start_cleaning_sheet_generation(&mut self, save_path: Option<PathBuf>) {
        self.start_cleaning_sheet_generation_for(
            self.job.clone(),
            self.selected_set.clone(),
            self.cleaning_sheet_job_title(),
            self.cleaning_sheet_config.clone(),
            save_path,
        );
    }

    pub(crate) fn start_cleaning_sheet_generation_for(
        &mut self,
        job: BuildJob,
        selected: HashSet<InstanceId>,
        job_title: String,
        cfg: nestcraft_core::cleaning_sheet::CleaningSheetConfig,
        save_path: Option<PathBuf>,
    ) {
        let mat_name = self.quoting_config.material_entry_by_id(&job.material_id).name;
        let capturer = self.capturer.clone();
        let cam_angles = (self.camera.yaw, self.camera.pitch);
        self.spawn_calc_task("Generating Cleaning Sheet", true, move |c, t| {
            let mut sheet =
                nestcraft_core::cleaning_sheet::CleaningSheet::collect_with_material_name(
                    &job,
                    &selected,
                    job_title,
                    cfg,
                    Some(&mat_name),
                );
            crate::cleaning_sheet::render_cleaning_sheet_thumbnails(
                &mut sheet,
                &job,
                capturer.as_deref(),
                cam_angles,
                Some(&|done, tot| {
                    c.store(done, Ordering::Relaxed);
                    t.store(tot.max(1), Ordering::Relaxed);
                }),
            );
            let item_count = sheet.items.len();
            let total_parts = sheet.total_instances;
            let html = sheet.to_html();
            CalcOutcome::CleaningSheetReady {
                html,
                save_path,
                item_count,
                total_parts,
            }
        });
    }

    pub(crate) fn open_failed_print_dialog(&mut self) {
        self.failed_print.external_job = None;
        self.failed_print.source_label = "Current Bed".to_owned();
        if self.failed_print.z_mm <= 0.0 {
            self.failed_print.z_mm = (self.job.max_z_mm() * 0.5).max(0.0);
        }
        self.failed_print.open = true;
    }

    pub(crate) fn is_nest3d_running(&self) -> bool {
        self.nest3d_task.is_some()
    }

    pub(crate) fn refresh_available_ram(&mut self) {
        if let Ok(mut sys) = sysinfo::System::new_with_specifics(
            sysinfo::RefreshKind::nothing()
                .with_memory(sysinfo::MemoryRefreshKind::nothing().with_ram()),
        ) {
            sys.refresh_memory();
            let avail = sys.available_memory();
            if avail > 0 {
                self.nest3d_sys_avail_ram_bytes = avail;
            }
        }
    }

    pub(crate) fn sync_nest3d_ceiling_overlay(&mut self) {
        let next = if self.nest3d_dialog_open || self.is_nest3d_running() {
            self.nest3d_config
                .max_z_limit_mm
                .map(|_| self.nest3d_config.effective_max_z(&self.job))
        } else {
            None
        };
        if self.scene_cache.max_z_limit_mm != next {
            self.scene_cache.max_z_limit_mm = next;
            self.scene_dirty = true;
        }
    }

    pub(crate) fn open_nest3d_dialog(&mut self) {
        if self.is_nest3d_running() {
            return;
        }
        self.refresh_available_ram();
        self.nest3d_config.min_distance_mm = self.job.clearance_mm.max(0.0);
        self.nest3d_config.wall_margin_mm = self.job.wall_margin_mm.max(0.0);
        self.nest3d_config.min_z_mm = self.job.min_z_mm.max(0.0);
        self.nest3d_config.selected_only = !self.selected_set.is_empty();
        self.nest3d_dialog_open = true;
        self.sync_nest3d_ceiling_overlay();
    }

    pub(crate) fn open_gravity_settle_dialog(&mut self) {
        if self.is_nest3d_running() {
            return;
        }
        self.gravity_settle_config.min_distance_mm = self.job.clearance_mm.max(0.0);
        self.gravity_settle_config.wall_margin_mm = self.job.wall_margin_mm.max(0.0);
        self.gravity_settle_config.min_z_mm = self.job.min_z_mm.max(0.0);
        if self.selected_set.is_empty() {
            self.gravity_settle_config.selected_only = false;
        }
        self.gravity_settle_dialog_open = true;
    }

    pub(crate) fn open_nest2d_dialog(&mut self) {
        self.nest2d_config.min_distance_mm = self.job.clearance_mm;
        self.nest2d_config.wall_margin_mm = self.job.wall_margin_mm;
        self.nest2d_config.selected_only = !self.selected_set.is_empty();
        self.nest2d_dialog_open = true;
    }

    pub(crate) fn open_custom_platform_dialog(&mut self) {
        let p = &self.machine_presets[self.active_machine_slot.min(MACHINE_SLOT_COUNT - 1)];
        self.custom_machine.name = p.name.clone();
        self.custom_machine.size_mm = self.job.machine.size_mm();
        self.custom_machine.wall_margin = self.job.wall_margin_mm;
        self.custom_machine.min_z = self.job.min_z_mm;
        self.custom_machine.clearance = self.job.clearance_mm;
        self.custom_machine.bed_origin = self.job.bed_origin;
        self.custom_machine.material_id = p.material_id.clone();
        self.custom_machine.z_warning_enabled = p.z_warning_threshold_mm.is_some();
        self.custom_machine.z_warning_threshold_mm = p.z_warning_threshold_mm.unwrap_or(520.0);
        self.custom_machine.ip_address = p.ip_address.clone().unwrap_or_default();
        self.custom_machine.open = true;
    }

    pub(crate) fn poll_machine_pings(&mut self, ctx: &egui::Context) {
        let ips: [Option<String>; MACHINE_SLOT_COUNT] =
            std::array::from_fn(|i| self.machine_presets[i].ip_address.clone());
        self.machine_ping.tick(ctx, &ips);
    }

    pub(crate) fn orient_selected_to_min_bbox(&mut self) {
        let ids: Vec<InstanceId> = self
            .ordered_selected_ids()
            .into_iter()
            .filter(|&iid| {
                self.job.instance(iid).is_some_and(|i| {
                    !i.locked && i.constraint != nestcraft_core::model::RotationConstraint::Fixed
                })
            })
            .collect();
        if ids.is_empty() {
            if !self.selected_set.is_empty() {
                self.status = "Selected part(s) have Fixed rotation or locked placement".to_owned();
            }
            return;
        }
        self.push_undo();
        let mut changed = 0usize;
        for iid in ids {
            let Some(inst) = self.job.instance(iid) else {
                continue;
            };
            let Some(proto) = self.job.part(inst.part_id).cloned() else {
                continue;
            };
            let old_wb = inst.mesh_world_bounds(&proto.mesh);
            let old_cx = 0.5 * (old_wb[0][0] + old_wb[1][0]);
            let old_cy = 0.5 * (old_wb[0][1] + old_wb[1][1]);
            let old_min_z = old_wb[0][2];

            let rot = nestcraft_core::voxel::min_bbox_orientation(&proto.mesh);
            let mut tf = [
                [rot[0][0], rot[0][1], rot[0][2], 0.0],
                [rot[1][0], rot[1][1], rot[1][2], 0.0],
                [rot[2][0], rot[2][1], rot[2][2], 0.0],
            ];
            let mut dummy = inst.clone();
            dummy.transform = tf;
            let new_wb = dummy.mesh_world_bounds(&proto.mesh);
            let new_cx = 0.5 * (new_wb[0][0] + new_wb[1][0]);
            let new_cy = 0.5 * (new_wb[0][1] + new_wb[1][1]);
            tf[0][3] = old_cx - new_cx;
            tf[1][3] = old_cy - new_cy;
            tf[2][3] = old_min_z - new_wb[0][2];

            if let Some(inst_mut) = self.job.instances.iter_mut().find(|i| i.id == iid) {
                inst_mut.transform = tf;
                self.euler_edit.insert(iid, inst_mut.euler_deg());
                changed += 1;
            }
        }
        if changed > 0 {
            self.mark_dirty();
            self.status = format!("Oriented {changed} part(s) to minimum bounding box");
        }
    }

    pub(crate) fn split_part_shells(&mut self, part_id: PartId) {
        let Some(proto) = self.job.part(part_id).cloned() else {
            return;
        };
        let Ok(shells) = manifold::split_shells(&proto.mesh) else {
            self.status = format!("Failed to split shells for '{}'", proto.name);
            return;
        };
        if shells.len() <= 1 {
            self.status = format!("'{}' has only 1 shell.", proto.name);
            return;
        }
        let count = shells.len();
        for (idx, shell_mesh) in shells.into_iter().enumerate() {
            let name = format!("{} [Shell {}]", proto.name, idx + 1);
            let pid = self.job.add_part(name, Arc::new(shell_mesh));
            if let Ok(iid) = self.job.add_instance_on_floor_next(pid) {
                self.select_instance(Some(iid));
            }
        }
        self.mark_dirty();
        self.status = format!("Split '{}' into {count} shell parts.", proto.name);
    }

    pub(crate) fn repair_part_mesh(&mut self, part_id: PartId) -> bool {
        let Some(proto) = self.job.part(part_id).cloned() else {
            return false;
        };
        let (repaired, summary) = match manifold::repair_mesh(&proto.mesh) {
            Ok(res) => res,
            Err(e) => {
                self.status = format!("Failed to repair '{}': {e}", proto.name);
                return false;
            }
        };
        if !self.job.replace_part_mesh(part_id, Arc::new(repaired)) {
            return false;
        }
        self.scene_cache.parts.remove(&part_id);
        self.manifold_cache.insert(part_id, summary.after.clone());
        self.part_thumbs.remove(&part_id);
        self.refresh_error_inspection();
        self.mark_dirty();

        let mut details = Vec::new();
        if summary.welded_vertices > 0 {
            details.push(format!("welded {} verts", summary.welded_vertices));
        }
        let dropped = summary.removed_degenerate_tris
            + summary.removed_duplicate_tris
            + summary.removed_non_manifold_tris;
        if dropped > 0 {
            details.push(format!("removed {dropped} bad tris"));
        }
        if summary.filled_hole_tris > 0 {
            details.push(format!("filled {} hole tris", summary.filled_hole_tris));
        }
        if summary.flipped_tris > 0 {
            details.push(format!("flipped {} tris", summary.flipped_tris));
        }
        let detail_str = if details.is_empty() {
            String::new()
        } else {
            format!(" ({})", details.join(", "))
        };

        if summary.after.is_watertight_manifold() {
            self.status = format!("Repaired '{}' — now watertight{detail_str}.", proto.name);
        } else {
            self.status = format!(
                "Partially repaired '{}' ({} open · {} flipped · {} non-manifold remaining){detail_str}.",
                proto.name,
                summary.after.boundary_edge_count,
                summary.after.flipped_edge_count,
                summary.after.non_manifold_edge_count,
            );
        }
        true
    }

    pub(crate) fn repair_selected_parts(&mut self) {
        let mut part_ids: Vec<PartId> = Vec::new();
        for &iid in &self.selected_set {
            if let Some(inst) = self.job.instances.iter().find(|i| i.id == iid)
                && !part_ids.contains(&inst.part_id)
            {
                part_ids.push(inst.part_id);
            }
        }
        if part_ids.is_empty() {
            return;
        }
        part_ids.sort_by_key(|pid| pid.0);

        self.push_undo();
        let mut repaired_count = 0_usize;
        let mut watertight_count = 0_usize;
        for &pid in &part_ids {
            if self.repair_part_mesh(pid) {
                repaired_count += 1;
                if self
                    .manifold_cache
                    .get(&pid)
                    .is_some_and(ManifoldReport::is_watertight_manifold)
                {
                    watertight_count += 1;
                }
            }
        }

        if repaired_count == 0 {
            self.undo_stack.pop();
        } else if part_ids.len() > 1 {
            self.status = format!(
                "Repaired {repaired_count} part(s) ({watertight_count} watertight)."
            );
        }
    }

    /// Save the build-chamber camera (if not already in an isolated studio),
    /// close any active isolated studio without restoring the camera, and clear
    /// transient viewport interaction modes.
    pub(crate) fn enter_isolated_studio(&mut self) {
        if self.studio_prev_camera.is_none() {
            self.studio_prev_camera = Some(self.camera);
        }
        self.clear_active_studio_state();
        self.rotate_gizmo_open = false;
        self.drag_state = None;
        self.rotate_drag = None;
        self.clear_align_face_mode();
        self.zoom_rect_mode = false;
        self.zoom_rect = None;
    }

    fn clear_active_studio_state(&mut self) {
        self.error_inspect = None;
        self.label_ui.open = false;
        self.edit_mesh_ui.open = false;
        self.edit_mesh_ui.selected_tris.clear();
        self.edit_mesh_ui.hovered_tri = None;
        self.edit_mesh_ui.box_drag_start = None;
        self.edit_mesh_ui.box_drag_current = None;
        self.edit_mesh_ui.adjacency = None;
        self.move_face_ui.open = false;
        self.move_face_ui.selected_cyls.clear();
        self.move_face_ui.selected_planar = None;
        self.move_face_ui.hovered_tri = None;
        self.move_face_ui.hovered_tris.clear();
        self.sprue_ui.open = false;
        self.sprue_ui.cached_preview = None;
        self.hanger_ui.open = false;
        self.hanger_ui.cached_preview = None;
        self.measure_ui.open = false;
        self.measure_ui.pending_picks.clear();
        self.measure_ui.hovered_snap = None;
        self.measure_ui.feature_index = None;
        self.measure_ui.bvh_cache.clear();
        self.measure_ui.heatmap_report = None;
        self.measure_ui.heatmap_visible = false;
        self.studio_hud_rect = None;
    }

    /// Exit whichever isolated studio is currently active, restoring the saved camera.
    pub(crate) fn close_active_studio(&mut self) {
        let was_open = self.error_inspect.is_some()
            || self.label_ui.open
            || self.edit_mesh_ui.open
            || self.move_face_ui.open
            || self.sprue_ui.open
            || self.hanger_ui.open
            || self.measure_ui.open;
        if !was_open {
            return;
        }
        self.clear_active_studio_state();
        if let Some(prev_cam) = self.studio_prev_camera.take() {
            self.camera = prev_cam;
        }
        self.clear_align_face_mode();
        self.mark_dirty();
    }

    pub(crate) fn open_error_inspection(&mut self, part_id: PartId, instance_id: Option<InstanceId>) {
        let Some(proto) = self.job.part(part_id).cloned() else {
            return;
        };
        let transform = instance_id
            .and_then(|iid| self.job.instances.iter().find(|i| i.id == iid))
            .or_else(|| self.job.instances.iter().find(|i| i.part_id == part_id))
            .map(|inst| inst.transform)
            .unwrap_or(viewport::INSPECT_DEFAULT_TRANSFORM);
        let errors = manifold::collect_mesh_errors(&proto.mesh);
        let xray_edges = self.error_inspect.as_ref().is_none_or(|prev| prev.xray_edges);

        self.enter_isolated_studio();

        let wb = proto.mesh.world_bounds(&transform);
        viewport::frame_camera_on_bounds(&mut self.camera, wb, 1.35);

        self.error_inspect = Some(MeshErrorInspection {
            part_id,
            transform,
            errors,
            xray_edges,
        });
        self.mark_dirty();
        self.status = format!("Inspecting mesh errors for '{}' (Esc to exit).", proto.name);
    }

    pub(crate) fn close_error_inspection(&mut self) {
        if self.error_inspect.is_some() {
            self.close_active_studio();
            self.status = "Exited mesh error inspection.".to_owned();
        }
    }

    pub(crate) fn zoom_camera_to_mesh_errors(&mut self) {
        let Some(insp) = &self.error_inspect else {
            return;
        };
        let Some(local_bounds) = insp.errors.bounds() else {
            return;
        };
        let world_bounds = nestcraft_core::model::transform_aabb(local_bounds, &insp.transform);
        viewport::frame_camera_on_bounds(&mut self.camera, world_bounds, 2.2);
    }

    pub(crate) fn refresh_error_inspection(&mut self) {
        let Some(part_id) = self.error_inspect.as_ref().map(|i| i.part_id) else {
            return;
        };
        if let Some(proto) = self.job.part(part_id) {
            let errors = manifold::collect_mesh_errors(&proto.mesh);
            if let Some(insp) = &mut self.error_inspect {
                insp.errors = errors;
            }
        } else {
            self.close_error_inspection();
        }
    }

    pub(crate) fn request_shells_to_parts(&mut self, ids: Vec<InstanceId>) {
        if ids.is_empty() {
            return;
        }
        let any_multi_shell = ids.iter().any(|id| {
            self.job
                .instances
                .iter()
                .find(|i| i.id == *id)
                .and_then(|inst| self.job.part(inst.part_id))
                .and_then(|proto| manifold::split_shells(&proto.mesh).ok())
                .is_some_and(|shells| shells.len() > 1)
        });
        if !any_multi_shell {
            self.status = "Selected part(s) have only 1 shell.".to_owned();
            return;
        }
        self.pending_keep_delete = Some(KeepOrDeleteAction::SplitShells(ids));
    }

    pub(crate) fn shells_to_parts_for_with_keep(&mut self, ids: Vec<InstanceId>, keep_source: bool) {
        if ids.is_empty() {
            return;
        }
        self.push_undo();
        let mut split_sources = 0usize;
        let mut created_all = Vec::new();
        for id in ids {
            if let Ok(created) = self.job.split_instance_shells_with_options(id, keep_source)
                && !created.is_empty()
            {
                split_sources += 1;
                if !keep_source {
                    self.euler_edit.remove(&id);
                    self.selected_set.remove(&id);
                }
                created_all.extend(created);
            }
        }
        if created_all.is_empty() {
            self.undo_stack.pop();
            self.status = "Selected part(s) have only 1 shell.".to_owned();
            return;
        }
        if !keep_source {
            self.purge_unused_part_caches();
        }
        self.select_instances(&created_all);
        self.status = format!(
            "Split {split_sources} part(s) into {} shell parts{}.",
            created_all.len(),
            if keep_source { " (kept original)" } else { "" }
        );
    }

    pub(crate) fn request_merge_selected_parts(&mut self) {
        if self.selected_set.len() < 2 {
            self.status = "Select at least 2 parts to merge.".to_owned();
            return;
        }
        let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        self.pending_keep_delete = Some(KeepOrDeleteAction::MergeSelected(ids));
    }

    pub(crate) fn merge_selected_parts_with_keep(&mut self, ids: &[InstanceId], keep_sources: bool) {
        if ids.len() < 2 {
            self.status = "Select at least 2 parts to merge.".to_owned();
            return;
        }
        self.push_undo();
        match self.job.merge_instances_with_options(ids, keep_sources) {
            Ok(merged_id) => {
                if !keep_sources {
                    for id in ids {
                        self.euler_edit.remove(id);
                    }
                    self.purge_unused_part_caches();
                }
                self.select_instance(Some(merged_id));
                self.mark_dirty();
                self.status = format!(
                    "Merged {} parts into #{}{}",
                    ids.len(),
                    merged_id.0,
                    if keep_sources { " (kept originals)" } else { "" }
                );
            }
            Err(e) => {
                self.undo_stack.pop();
                self.status = format!("Merge failed: {e}");
            }
        }
    }

    pub(crate) fn group_selected_parts(&mut self, name: String) {
        if self.selected_set.is_empty() {
            return;
        }
        self.push_undo();
        let gid = self.job.create_group(name);
        let sel_ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        let mut assigned = 0usize;
        for sel in sel_ids {
            if self.job.set_instance_group(sel, Some(gid)) {
                assigned += 1;
            }
        }
        self.mark_dirty();
        self.status = format!("Grouped {assigned} part(s)");
    }

    pub(crate) fn ungroup_selected_parts(&mut self) {
        let grouped_ids: Vec<InstanceId> = self
            .job
            .instances
            .iter()
            .filter(|i| self.selected_set.contains(&i.id) && i.group_id.is_some())
            .map(|i| i.id)
            .collect();
        if grouped_ids.is_empty() {
            return;
        }
        self.push_undo();
        let mut changed = 0usize;
        for id in grouped_ids {
            if self.job.set_instance_group(id, None) {
                changed += 1;
            }
        }
        if changed > 0 {
            self.mark_dirty();
            self.status = format!("Ungrouped {changed} part(s)");
        }
    }

    /// Ordered selected instance IDs (primary selection first, then remaining in job order).
    pub(crate) fn ordered_selected_ids(&self) -> Vec<InstanceId> {
        let mut out = Vec::with_capacity(self.selected_set.len().max(1));
        if let Some(primary) = self.selected
            && self.job.instance(primary).is_some()
        {
            out.push(primary);
        }
        for inst in &self.job.instances {
            if self.selected_set.contains(&inst.id) && Some(inst.id) != self.selected {
                out.push(inst.id);
            }
        }
        out
    }

    /// Human-readable `"#<id> <name>"` label for an instance, or `"#<id>"` if missing.
    pub(crate) fn instance_label(&self, id: InstanceId) -> String {
        if let Some(inst) = self.job.instance(id)
            && let Some(proto) = self.job.part(inst.part_id)
        {
            return format!("#{} {}", id.0, proto.name);
        }
        format!("#{}", id.0)
    }

    /// Build a world-space transformed copy of an instance's mesh.
    pub(crate) fn snapshot_world_mesh(&self, id: InstanceId) -> Option<TriMesh> {
        let inst = self.job.instance(id)?;
        let proto = self.job.part(inst.part_id)?;
        proto.mesh.transformed(&inst.transform).ok()
    }

    /// Expand any collapsed prototype headers for the current selection and queue tree scroll-to.
    pub(crate) fn reveal_selection_in_tree(&mut self) {
        for inst in &self.job.instances {
            if self.selected_set.contains(&inst.id) || self.selected == Some(inst.id) {
                self.expanded_parts.insert(inst.part_id);
            }
        }
        self.scroll_tree_to_selection = self
            .selected
            .or_else(|| self.selected_set.iter().copied().next());
    }

    /// Replace the active selection with `ids`, setting primary & anchor to `ids.last()`.
    pub(crate) fn select_instances(&mut self, ids: &[InstanceId]) {
        self.selected_set.clear();
        for &id in ids {
            self.selected_set.insert(id);
        }
        let primary = ids.last().copied();
        self.selected = primary;
        self.selection_anchor = primary;
        if let Some(iid) = primary
            && let Some(inst) = self.job.instance(iid)
        {
            self.euler_edit.insert(iid, inst.euler_deg());
        }
        self.reveal_selection_in_tree();
        self.mark_dirty();
    }

    /// Visit every currently selected instance mutably in job order.
    pub(crate) fn for_each_selected_mut(
        &mut self,
        mut f: impl FnMut(&mut nestcraft_core::model::PartInstance),
    ) {
        for inst in &mut self.job.instances {
            if self.selected_set.contains(&inst.id) {
                f(inst);
            }
        }
    }

    pub(crate) fn select_instance(&mut self, id: Option<InstanceId>) {
        match id {
            Some(iid) => self.select_instances(&[iid]),
            None => self.select_instances(&[]),
        }
    }

    /// Select `id` and, if it belongs to a group (e.g. Sinterbox, AMT Hanger, Sprue),
    /// select all members of that group together.
    pub(crate) fn select_instance_or_group(&mut self, id: Option<InstanceId>) {
        let Some(iid) = id else {
            self.select_instances(&[]);
            return;
        };
        if let Some(gid) = self.job.instance(iid).and_then(|i| i.group_id) {
            let mut group_ids: Vec<InstanceId> = self
                .job
                .instances
                .iter()
                .filter(|i| i.group_id == Some(gid))
                .map(|i| i.id)
                .collect();
            // Keep the clicked instance as primary (`last()`).
            if let Some(pos) = group_ids.iter().position(|&x| x == iid) {
                group_ids.remove(pos);
                group_ids.push(iid);
            }
            self.select_instances(&group_ids);
        } else {
            self.select_instances(&[iid]);
        }
    }

    /// Return the active selection expanded to include all siblings of any selected group member
    /// so grouped assemblies (Sinterbox, AMT Hanger, Sprue, Firewall) transform as a rigid unit.
    pub(crate) fn effective_transform_ids(&self) -> HashSet<InstanceId> {
        let mut out = self.selected_set.clone();
        let group_ids: HashSet<GroupId> = self
            .job
            .instances
            .iter()
            .filter(|i| self.selected_set.contains(&i.id))
            .filter_map(|i| i.group_id)
            .collect();
        if !group_ids.is_empty() {
            for inst in &self.job.instances {
                if inst.group_id.is_some_and(|g| group_ids.contains(&g)) {
                    out.insert(inst.id);
                }
            }
        }
        out
    }

    pub(crate) fn select_all_visible(&mut self) {
        let visible_ids: Vec<InstanceId> = self
            .job
            .instances
            .iter()
            .filter(|inst| self.job.is_instance_visible(inst))
            .map(|inst| inst.id)
            .collect();
        self.select_instances(&visible_ids);
        let count = visible_ids.len();
        self.status = if count == 0 {
            "No visible parts to select".to_owned()
        } else {
            format!("Selected all {count} visible part(s)")
        };
    }

    pub(crate) fn toggle_select_instance(&mut self, id: InstanceId) {
        if self.selected_set.contains(&id) {
            self.selected_set.remove(&id);
            if self.selected == Some(id) {
                self.selected = self.selected_set.iter().copied().next();
            }
        } else {
            self.selected_set.insert(id);
            self.selected = Some(id);
            if let Some(inst) = self.job.instances.iter().find(|i| i.id == id) {
                self.euler_edit.insert(id, inst.euler_deg());
            }
        }
        self.selection_anchor = Some(id);
        self.reveal_selection_in_tree();
        self.mark_dirty();
    }

    pub(crate) fn select_tree_range(&mut self, ordered_ids: &[InstanceId], target: InstanceId) {
        let anchor = self.selection_anchor.or(self.selected).unwrap_or(target);
        if let (Some(a), Some(b)) = (
            ordered_ids.iter().position(|&id| id == anchor),
            ordered_ids.iter().position(|&id| id == target),
        ) {
            let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
            self.selected_set.clear();
            for &id in &ordered_ids[lo..=hi] {
                self.selected_set.insert(id);
            }
            self.selected = Some(target);
            self.selection_anchor = Some(anchor);
            if let Some(inst) = self.job.instances.iter().find(|i| i.id == target) {
                self.euler_edit.insert(target, inst.euler_deg());
            }
            self.mark_dirty();
        } else {
            self.select_instance(Some(target));
        }
    }

    pub(crate) fn rotate_selected_90(&mut self, axis: usize) {
        self.rotate_selected_by(axis, 90.0);
    }

    pub(crate) fn rotate_selected_by(&mut self, axis: usize, deg: f32) {
        self.rotate_selected_by_world(axis, deg, true);
    }

    pub(crate) fn rotate_selected_by_world(&mut self, axis: usize, deg: f32, push_undo: bool) {
        let transform_set = self.effective_transform_ids();
        if transform_set.is_empty() {
            return;
        }
        let ids: Vec<InstanceId> = transform_set
            .iter()
            .copied()
            .filter(|id| {
                self.job.instance(*id).is_some_and(|i| {
                    !i.locked
                        && i.constraint != nestcraft_core::model::RotationConstraint::Fixed
                        && (i.constraint != nestcraft_core::model::RotationConstraint::ZOnly
                            || axis == 2)
                })
            })
            .collect();
        if ids.is_empty() {
            self.status = "Selected part(s) have Fixed rotation or locked placement".to_owned();
            return;
        }
        let rot_set: HashSet<InstanceId> = ids.iter().copied().collect();
        let Some([lo, hi]) = viewport::combined_world_bounds(&self.job, &rot_set) else {
            return;
        };
        // World-axis rotation about the shared group centerpoint (rigid for multi-selection).
        let pivot = [
            (lo[0] + hi[0]) * 0.5,
            (lo[1] + hi[1]) * 0.5,
            (lo[2] + hi[2]) * 0.5,
        ];
        let w_axis = world_axis(axis);
        let angle = deg.to_radians();
        if push_undo {
            self.push_undo();
        }
        for sel_id in &ids {
            if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == *sel_id) {
                inst.transform = rotate_transform_around_pivot(inst.transform, pivot, w_axis, angle);
                self.euler_edit.insert(*sel_id, inst.euler_deg());
            }
        }
        // Keep grouped/multi-selected parts rigid if lifting above the floor.
        let floor_z = self.job.min_z_mm.max(0.0);
        let min_z = ids
            .iter()
            .filter_map(|id| {
                let inst = self.job.instance(*id)?;
                let proto = self.job.part(inst.part_id)?;
                Some(inst.mesh_world_bounds(&proto.mesh)[0][2])
            })
            .fold(f32::INFINITY, f32::min);
        if min_z.is_finite() && min_z < floor_z {
            let dz = floor_z - min_z;
            for sel_id in &ids {
                if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == *sel_id) {
                    let mut tr = inst.translation();
                    tr[2] += dz;
                    inst.set_translation(tr);
                }
            }
        }
        self.mark_dirty();
    }

    pub(crate) fn open_move_dialog(&mut self) {
        if self.selected_set.is_empty() {
            return;
        }
        if self.move_dlg.mode_idx == 1
            && let Some(primary) = self.selected
            && let Some(inst) = self.job.instances.iter().find(|i| i.id == primary)
        {
            self.move_dlg.xyz = inst.translation();
        }
        self.move_dlg.open = true;
    }

    pub(crate) fn selected_primary_dims(&self) -> [f32; 3] {
        self.selected
            .or_else(|| self.selected_set.iter().copied().next())
            .and_then(|id| self.job.instances.iter().find(|i| i.id == id))
            .and_then(|inst| {
                self.job.part(inst.part_id).map(|p| {
                    let wb = inst.mesh_world_bounds(&p.mesh);
                    [
                        (wb[1][0] - wb[0][0]).max(0.01),
                        (wb[1][1] - wb[0][1]).max(0.01),
                        (wb[1][2] - wb[0][2]).max(0.01),
                    ]
                })
            })
            .unwrap_or([10.0, 10.0, 10.0])
    }

    pub(crate) fn open_scale_dialog(&mut self) {
        if self.selected_set.is_empty() {
            self.status = "Select part(s) to scale".to_owned();
            return;
        }
        let dims = self.selected_primary_dims();
        self.scale_dlg.pct = [100.0, 100.0, 100.0];
        self.scale_dlg.factor = [1.0, 1.0, 1.0];
        self.scale_dlg.abs_mm = dims;
        self.scale_dlg.base_dims = dims;
        self.scale_dlg.initial_dims = dims;
        self.scale_dlg.initial_snapshot = Some(self.snapshot());
        self.scale_dlg.applied_in_session = 0;
        self.scale_dlg.open = true;
    }

    pub(crate) fn reset_scale_in_dialog(&mut self) {
        if self.scale_dlg.applied_in_session > 0
            && let Some(initial) = self.scale_dlg.initial_snapshot.clone()
        {
            self.push_undo();
            self.restore_snapshot(initial);
            self.scale_dlg.applied_in_session = 0;
            self.status = "Reset scale to original dimensions".to_owned();
        }
        self.scale_dlg.pct = [100.0, 100.0, 100.0];
        self.scale_dlg.factor = [1.0, 1.0, 1.0];
        self.scale_dlg.abs_mm = self.scale_dlg.initial_dims;
        self.scale_dlg.base_dims = self.scale_dlg.initial_dims;
    }

    pub(crate) fn apply_scale_selection(&mut self, factors: [f32; 3]) {
        let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        if ids.is_empty() {
            return;
        }
        self.push_undo();
        let mut scaled = 0usize;
        for id in ids {
            match self.job.scale_instance(id, factors) {
                Ok(pid) => {
                    self.scene_cache.parts.remove(&pid);
                    self.manifold_cache.remove(&pid);
                    self.part_thumbs.remove(&pid);
                    scaled += 1;
                }
                Err(e) => {
                    if let Some(snap) = self.undo_stack.pop() {
                        self.restore_snapshot(snap);
                    }
                    self.status = format!("Scale failed: {e}");
                    return;
                }
            }
        }
        if scaled > 0 {
            self.mark_dirty();
            self.status = format!(
                "Scaled {scaled} part(s) by ({:.3}×, {:.3}×, {:.3}×)",
                factors[0], factors[1], factors[2]
            );
        }
    }

    pub(crate) fn apply_move_selection(&mut self, absolute: bool, xyz: [f32; 3]) {
        if self.selected_set.is_empty() {
            return;
        }
        let transform_set = self.effective_transform_ids();
        let ids: Vec<InstanceId> = transform_set
            .iter()
            .copied()
            .filter(|id| {
                self.job
                    .instances
                    .iter()
                    .find(|i| i.id == *id)
                    .is_some_and(|i| !i.locked)
            })
            .collect();
        if ids.is_empty() {
            self.status = "Selected part(s) are locked".to_owned();
            return;
        }
        let delta = if absolute {
            let Some(anchor_id) = self
                .selected
                .filter(|id| ids.contains(id))
                .or_else(|| ids.first().copied())
            else {
                return;
            };
            let Some(anchor) = self.job.instances.iter().find(|i| i.id == anchor_id) else {
                return;
            };
            let cur = anchor.translation();
            [xyz[0] - cur[0], xyz[1] - cur[1], xyz[2] - cur[2]]
        } else {
            xyz
        };
        self.push_undo();

        let mut moved = 0usize;
        for id in ids {
            if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == id) {
                let mut pos = inst.translation();
                pos[0] += delta[0];
                pos[1] += delta[1];
                pos[2] += delta[2];
                inst.set_translation(pos);
                self.job.clamp_instance_above_floor(id);
                moved += 1;
            }
        }
        if moved > 0 {
            self.mark_dirty();
            self.status = if absolute {
                format!("Moved {moved} part(s) to ({:.1}, {:.1}, {:.1})", xyz[0], xyz[1], xyz[2])
            } else {
                format!("Moved {moved} part(s) by ({:.1}, {:.1}, {:.1})", delta[0], delta[1], delta[2])
            };
        }
    }

    pub(crate) fn open_duplicate_dialog(&mut self) {
        if self.selected_set.is_empty() && self.selected.is_none() {
            return;
        }
        self.dup.gap_mm = [self.job.clearance_mm; 3];
        self.dup.open = true;
    }

    pub(crate) fn select_group_instances(&mut self, gid: GroupId) {
        let members: Vec<InstanceId> = self
            .job
            .instances
            .iter()
            .filter(|i| i.group_id == Some(gid))
            .map(|i| i.id)
            .collect();
        self.selected_set.clear();
        for &id in &members {
            self.selected_set.insert(id);
            if let Some(inst) = self.job.instances.iter().find(|i| i.id == id) {
                self.euler_edit.insert(id, inst.euler_deg());
            }
        }
        self.selected = members.first().copied();
        self.selection_anchor = self.selected;
        self.reveal_selection_in_tree();
        self.mark_dirty();
        self.status = format!("Selected {} part(s) in group", members.len());
    }

    pub(crate) fn open_sinterbox_dialog(&mut self) {
        if self.selected_set.is_empty() {
            self.status = "Select part(s) to create a Sinterbox".to_owned();
            return;
        }
        let mut ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        ids.sort_by_key(|id| id.0);
        match sinterbox::analyze_sinterbox_inputs(&self.job, &ids) {
            Ok((_bounds, min_dim, default_name)) => {
                let rec_win = sinterbox::recommended_window_size_mm(min_dim);
                let rec_bar = sinterbox::recommended_bar_thickness_mm(rec_win);
                self.sinterbox.inner_clearance = self.job.clearance_mm.max(0.5);
                self.sinterbox.window_mm = rec_win;
                self.sinterbox.window_auto = true;
                self.sinterbox.bar_mm = rec_bar;
                self.sinterbox.bar_auto = true;
                self.sinterbox.label_enabled = true;
                self.sinterbox.label_text = default_name.clone();
                self.sinterbox.label_panel_idx = 0;
                self.sinterbox.label_depth = 0.8;
                self.sinterbox.group_name = format!("Sinterbox: {default_name}");
                self.sinterbox.group_name_edited = false;
                self.sinterbox.transparent = true;
                self.sinterbox.single_copies = 1;
                self.sinterbox.single_gap = self.job.clearance_mm.max(0.0);
                self.sinterbox.open = true;
            }
            Err(e) => {
                self.status = format!("Sinterbox unavailable: {e}");
            }
        }
    }

    pub(crate) fn current_sinterbox_config(&self) -> SinterboxConfig {
        let shape = if self.sinterbox.shape_idx == 1 {
            CageShape::TightFit
        } else {
            CageShape::Box
        };
        let label_panel = match self.sinterbox.label_panel_idx {
            1 => LabelPanel::TopPosZ,
            2 => LabelPanel::FrontNegY,
            3 => LabelPanel::RightPosX,
            4 => LabelPanel::BackPosY,
            5 => LabelPanel::LeftNegX,
            6 => LabelPanel::BottomNegZ,
            _ => LabelPanel::AutoLargest,
        };
        SinterboxConfig {
            shape,
            inner_clearance_mm: self.sinterbox.inner_clearance,
            window_size_mm: self.sinterbox.window_mm,
            bar_thickness_mm: self.sinterbox.bar_mm,
            label_enabled: self.sinterbox.label_enabled,
            label_text: self.sinterbox.label_text.clone(),
            label_panel,
            label_depth_mm: self.sinterbox.label_depth,
            group_name: self.sinterbox.group_name.clone(),
            cage_transparent: self.sinterbox.transparent,
        }
    }

    pub(crate) fn apply_create_sinterbox(&mut self) {
        let mut target_ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        if target_ids.is_empty() {
            return;
        }
        self.push_undo();

        if target_ids.len() == 1 && self.sinterbox.single_copies > 1 {
            let primary = target_ids[0];
            let grid_counts = distribute_compact_grid(self.sinterbox.single_copies, [true, true, false]);
            let gap = [self.sinterbox.single_gap.max(0.0); 3];
            match self.job.duplicate_instance_grid(
                primary,
                grid_counts,
                gap,
                Some(self.sinterbox.single_copies.saturating_sub(1)),
            ) {
                Ok(extra) => target_ids.extend(extra),
                Err(e) => {
                    self.undo_stack.pop();
                    self.status = format!("Sinterbox multiply failed: {e}");
                    return;
                }
            }
        }

        let cfg = self.current_sinterbox_config();
        match sinterbox::create_sinterbox(
            &mut self.job,
            &target_ids,
            &cfg,
            Some(solidcraft_look::fonts::PLEX_SANS),
        ) {
            Ok(res) => {
                target_ids.push(res.cage_instance_id);
                self.select_instances(&target_ids);
                let shape_str = match cfg.shape {
                    CageShape::Box => "Box",
                    CageShape::TightFit => "Tight Fit",
                };
                self.status = format!(
                    "Created {shape_str} Sinterbox ({:.1}×{:.1}×{:.1} mm, window {:.1} mm, bar {:.2} mm)",
                    res.metrics.outer_size_mm[0],
                    res.metrics.outer_size_mm[1],
                    res.metrics.outer_size_mm[2],
                    cfg.window_size_mm,
                    cfg.bar_thickness_mm,
                );
            }
            Err(e) => {
                if let Some(snap) = self.undo_stack.pop() {
                    self.restore_snapshot(snap);
                }
                self.status = format!("Sinterbox failed: {e}");
            }
        }
    }

    pub(crate) fn open_firewall_dialog(&mut self) {
        if !self.job.machine.is_farsoon() {
            self.status = "Firewall is only available for Farsoon build platforms".to_owned();
            return;
        }
        self.firewall_ui.open = true;
        self.firewall_ui.hovered_candidate_id = None;
        let max_dist = (self.job.wall_margin_mm - 1.0).max(0.0);
        self.firewall_ui.wall_distances_mm = [max_dist; 4];
        self.rebuild_firewall_preview();
    }

    pub(crate) fn rebuild_firewall_preview(&mut self) {
        let cfg = nestcraft_core::firewall::FirewallConfig {
            edge_proximity_mm: self.firewall_ui.edge_proximity_mm,
            z_padding_mm: self.firewall_ui.z_padding_mm,
            wall_distances_mm: Some(self.firewall_ui.wall_distances_mm),
            group_name: self.firewall_ui.group_name.clone(),
            ..Default::default()
        };
        match nestcraft_core::firewall::generate_firewall_preview(&self.job, &cfg) {
            Ok(preview) => {
                self.firewall_ui.candidates = preview.candidates;
                self.firewall_ui.hovered_candidate_id = None;
                self.firewall_ui.error = None;
                self.status = format!(
                    "Firewall preview: {} wall(s) generated (click any preview wall to delete)",
                    self.firewall_ui.candidates.len()
                );
            }
            Err(e) => {
                self.firewall_ui.candidates.clear();
                self.firewall_ui.hovered_candidate_id = None;
                self.firewall_ui.error = Some(e.to_string());
                self.status = format!("Firewall preview failed: {e}");
            }
        }
        self.rebuild_analysis_overlay();
    }

    pub(crate) fn delete_firewall_candidate(&mut self, id: usize) {
        let before = self.firewall_ui.candidates.len();
        self.firewall_ui.candidates.retain(|c| c.id != id);
        if self.firewall_ui.hovered_candidate_id == Some(id) {
            self.firewall_ui.hovered_candidate_id = None;
        }
        if self.firewall_ui.candidates.len() < before {
            self.status = format!(
                "Removed firewall preview #{id} ({} remaining)",
                self.firewall_ui.candidates.len()
            );
            self.rebuild_analysis_overlay();
        }
    }

    pub(crate) fn apply_firewall(&mut self) {
        if self.firewall_ui.candidates.is_empty() {
            self.status = "No firewall walls remaining to add".to_owned();
            return;
        }
        self.push_undo();
        match nestcraft_core::firewall::apply_firewall_candidates(
            &mut self.job,
            &self.firewall_ui.candidates,
            &self.firewall_ui.group_name,
        ) {
            Ok(res) => {
                self.select_instances(&res.instance_ids);
                self.mark_dirty();
                self.status = format!(
                    "Added {} firewall instance(s) to group \"{}\"",
                    res.instance_ids.len(),
                    self.firewall_ui.group_name.trim()
                );
                self.close_firewall_dialog();
            }
            Err(e) => {
                if let Some(snap) = self.undo_stack.pop() {
                    self.restore_snapshot(snap);
                }
                self.firewall_ui.error = Some(e.to_string());
                self.status = format!("Firewall failed: {e}");
            }
        }
    }

    pub(crate) fn close_firewall_dialog(&mut self) {
        self.firewall_ui.open = false;
        self.firewall_ui.candidates.clear();
        self.firewall_ui.hovered_candidate_id = None;
        self.firewall_ui.error = None;
        self.rebuild_analysis_overlay();
    }

    pub(crate) fn snapshot(&self) -> UndoSnapshot {
        UndoSnapshot {
            job: self.job.clone(),
            selected: self.selected,
            selected_set: self.selected_set.clone(),
            selection_anchor: self.selection_anchor,
        }
    }

    const MAX_UNDO_STEPS: usize = 40;

    pub(crate) fn push_undo_snapshot(&mut self, snap: UndoSnapshot) {
        self.undo_stack.push(snap);
        if self.undo_stack.len() > Self::MAX_UNDO_STEPS {
            let excess = self.undo_stack.len() - Self::MAX_UNDO_STEPS;
            self.undo_stack.drain(..excess);
        }
        self.redo_stack.clear();
    }

    pub(crate) fn push_undo(&mut self) {
        let snap = self.snapshot();
        self.push_undo_snapshot(snap);
    }

    pub(crate) fn restore_snapshot(&mut self, snap: UndoSnapshot) {
        let prev_meshes: HashMap<PartId, Arc<nestcraft_core::model::TriMesh>> = self
            .job
            .parts
            .iter()
            .map(|p| (p.id, Arc::clone(&p.mesh)))
            .collect();
        self.job = snap.job;
        self.selected = snap.selected;
        self.selected_set = snap.selected_set;
        self.selection_anchor = snap.selection_anchor;
        self.euler_edit.clear();
        self.drag_state = None;
        self.rotate_drag = None;
        self.rotate_gizmo_open = false;
        self.drag_zone = None;
        self.box_select = None;
        self.zoom_rect = None;
        self.zoom_rect_mode = false;
        self.moving_target = None;
        self.color_picker.undo_pushed = false;
        self.clear_align_face_mode();
        self.below_zero_import_dialog.clear();
        self.thin_wall_warnings.clear();
        self.thin_wall_warning_since = None;
        let unchanged = |pid: &PartId| -> bool {
            let (Some(old), Some(cur)) = (prev_meshes.get(pid), self.job.part(*pid)) else {
                return false;
            };
            Arc::ptr_eq(old, &cur.mesh)
        };
        self.scene_cache.parts.retain(|pid, _| unchanged(pid));
        self.manifold_cache.retain(|pid, _| unchanged(pid));
        self.part_thumbs.retain(|pid, _| unchanged(pid));
        self.refresh_error_inspection();
        self.mark_dirty();
    }

    pub(crate) fn undo(&mut self) -> bool {
        let Some(prev) = self.undo_stack.pop() else {
            self.status = "Nothing to undo".to_owned();
            return false;
        };
        let cur = self.snapshot();
        self.redo_stack.push(cur);
        self.restore_snapshot(prev);
        self.status = format!("Undo ({} step(s) left)", self.undo_stack.len());
        true
    }

    pub(crate) fn redo(&mut self) -> bool {
        let Some(next) = self.redo_stack.pop() else {
            self.status = "Nothing to redo".to_owned();
            return false;
        };
        let cur = self.snapshot();
        self.undo_stack.push(cur);
        self.restore_snapshot(next);
        self.status = format!("Redo ({} step(s) left)", self.redo_stack.len());
        true
    }

    pub(crate) fn duplicate_selected(&mut self) {
        let mut sel_ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        if sel_ids.is_empty()
            && let Some(sel) = self.selected
        {
            sel_ids.push(sel);
        }
        if sel_ids.is_empty() {
            return;
        }
        sel_ids.sort_by_key(|id| id.0);
        self.push_undo();
        let counts = [
            if self.dup.axes[0] { self.dup.counts[0].max(1) } else { 1 },
            if self.dup.axes[1] { self.dup.counts[1].max(1) } else { 1 },
            if self.dup.axes[2] { self.dup.counts[2].max(1) } else { 1 },
        ];
        let max_new = self.dup.exact_total.then(|| self.dup.total.saturating_sub(1));
        if let Ok(ids) = self.job.duplicate_instances_grid(&sel_ids, counts, self.dup.gap_mm, max_new) {
            if !ids.is_empty() {
                let tail = &ids[ids.len().saturating_sub(sel_ids.len())..];
                self.select_instances(tail);
                for &id in tail {
                    if let Some(inst) = self.job.instance(id) {
                        self.euler_edit.insert(id, inst.euler_deg());
                    }
                }
            } else {
                self.mark_dirty();
            }
            let created = ids.len();
            self.status = format!("Duplicated {created} instance(s)");
        }
    }

    /// Move selected unlocked part(s) into a tidy strip outside the build bed (+X side),
    /// preserving each part's current rotation and avoiding existing off-bed parts.
    pub(crate) fn put_aside_selected(&mut self) {
        let mut sel_ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        if sel_ids.is_empty()
            && let Some(sel) = self.selected
        {
            sel_ids.push(sel);
        }
        if sel_ids.is_empty() {
            return;
        }
        sel_ids.sort_by_key(|id| id.0);
        let sel_lookup: HashSet<InstanceId> = sel_ids.iter().copied().collect();

        let movable_ids: Vec<InstanceId> = sel_ids
            .iter()
            .copied()
            .filter(|id| {
                self.job
                    .instances
                    .iter()
                    .find(|i| i.id == *id)
                    .is_some_and(|i| !i.locked)
            })
            .collect();
        if movable_ids.is_empty() {
            self.status = "Selected part(s) are locked".to_owned();
            return;
        }

        let ([_bx0, by0], [bx1, by1]) = self.job.bed_xy_bounds();
        let min_z = self.job.min_z_mm.max(0.0);
        let gap = self.job.clearance_mm.max(2.0);
        let max_row_y = by1.max(by0 + 100.0);

        let mut ox = bx1 + 15.0;
        for inst in &self.job.instances {
            if sel_lookup.contains(&inst.id) || !self.job.is_instance_visible(inst) {
                continue;
            }
            let Some(proto) = self.job.part(inst.part_id) else {
                continue;
            };
            let wb = inst.mesh_world_bounds(&proto.mesh);
            if wb[1][0] > bx1 && wb[0][1] < max_row_y && wb[1][1] > by0 {
                ox = ox.max(wb[1][0] + gap);
            }
        }

        let mut placements: Vec<(InstanceId, [f32; 3])> = Vec::with_capacity(movable_ids.len());
        let mut oy = by0;
        let mut col_w = 0.0_f32;
        for &id in &movable_ids {
            let Some(inst) = self.job.instances.iter().find(|i| i.id == id) else {
                continue;
            };
            let Some(proto) = self.job.part(inst.part_id) else {
                continue;
            };
            let wb = inst.mesh_world_bounds(&proto.mesh);
            let dx = (wb[1][0] - wb[0][0]).max(0.1);
            let dy = (wb[1][1] - wb[0][1]).max(0.1);
            if oy > by0 && oy + dy > max_row_y {
                oy = by0;
                ox += col_w + gap;
                col_w = 0.0;
            }
            let delta = [ox - wb[0][0], oy - wb[0][1], min_z - wb[0][2]];
            placements.push((id, delta));
            oy += dy + gap;
            col_w = col_w.max(dx);
        }

        if placements.is_empty() {
            return;
        }

        self.push_undo();
        let mut moved = 0_usize;
        for (id, delta) in placements {
            if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == id) {
                inst.transform[0][3] += delta[0];
                inst.transform[1][3] += delta[1];
                inst.transform[2][3] += delta[2];
                moved += 1;
            }
        }
        if moved > 0 {
            self.mark_dirty();
            self.status = if moved == 1 {
                "Put aside 1 part outside bed".to_owned()
            } else {
                format!("Put aside {moved} parts outside bed")
            };
        } else {
            self.undo_stack.pop();
        }
    }

    pub(crate) fn start_align_face_mode(&mut self, target: InstanceId) {
        self.clear_align_face_mode();
        self.align_face_target = Some(target);
        self.status = "Align mode: hover a face to highlight and click to snap it to -Z (Esc to cancel)".to_owned();
    }

    pub(crate) fn clear_align_face_mode(&mut self) {
        self.align_face_target = None;
        self.hovered_face = None;
        self.collision_overlay_nonempty = false;
        if let Ok(mut guard) = self.hl_slot.lock() {
            *guard = Some(GpuScene::default());
        }
        self.hl_key = self.hl_key.wrapping_add(1).max(1);
        self.rebuild_analysis_overlay();
    }

    pub(crate) fn purge_unused_part_caches(&mut self) {
        let active: HashSet<PartId> = self.job.parts.iter().map(|p| p.id).collect();
        self.scene_cache.parts.retain(|pid, _| active.contains(pid));
        self.manifold_cache.retain(|pid, _| active.contains(pid));
        self.part_thumbs.retain(|pid, _| active.contains(pid));
        self.expanded_parts.retain(|pid| active.contains(pid));
    }

    pub(crate) fn delete_selected(&mut self) {
        let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        if ids.is_empty() {
            return;
        }
        self.push_undo();
        let mut removed = 0usize;
        for id in ids {
            if self.job.remove_instance(id) {
                self.euler_edit.remove(&id);
                removed += 1;
            }
        }
        self.select_instances(&[]);
        if removed > 0 {
            self.purge_unused_part_caches();
            self.mark_dirty();
            self.status = if removed == 1 {
                "Removed selected instance".to_owned()
            } else {
                format!("Removed {removed} selected instances")
            };
        }
    }

    pub(crate) fn nudge_selected(&mut self, delta: [f32; 3]) {
        if self.selected_set.is_empty() {
            return;
        }
        let transform_set = self.effective_transform_ids();
        let ids: Vec<InstanceId> = transform_set
            .iter()
            .copied()
            .filter(|id| {
                self.job
                    .instances
                    .iter()
                    .find(|i| i.id == *id)
                    .is_some_and(|i| !i.locked)
            })
            .collect();
        if ids.is_empty() {
            self.status = "Selected part(s) are locked".to_owned();
            return;
        }
        self.push_undo();
        for sel_id in ids {
            if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == sel_id) {
                let mut pos = inst.translation();
                pos[0] += delta[0];
                pos[1] += delta[1];
                pos[2] += delta[2];
                inst.set_translation(pos);
                if delta[2] < 0.0 {
                    self.job.clamp_instance_above_floor(sel_id);
                }
            }
        }
        self.mark_dirty();
    }

    pub(crate) fn drop_selected_to_floor(&mut self) {
        if self.selected_set.is_empty() {
            return;
        }
        let transform_set = self.effective_transform_ids();
        let ids: Vec<InstanceId> = transform_set
            .iter()
            .copied()
            .filter(|id| {
                self.job
                    .instances
                    .iter()
                    .find(|i| i.id == *id)
                    .is_some_and(|i| !i.locked)
            })
            .collect();
        if ids.is_empty() {
            self.status = "Selected part(s) are locked".to_owned();
            return;
        }
        self.push_undo();
        if self.job.drop_instances_to_floor_as_group(&ids) {
            self.mark_dirty();
            self.status = "Dropped selection to Min Z".to_owned();
        } else {
            self.undo_stack.pop();
        }
    }

    fn toggle_selected_flag(
        &mut self,
        read: impl Fn(&nestcraft_core::model::PartInstance) -> bool,
        set: impl Fn(&mut nestcraft_core::model::BuildJob, InstanceId, bool) -> bool,
        on_msg: &str,
        off_msg: &str,
    ) {
        let Some(primary) = self.selected else {
            return;
        };
        self.push_undo();
        let next = !self
            .job
            .instances
            .iter()
            .find(|i| i.id == primary)
            .is_some_and(&read);
        let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        let mut changed = 0usize;
        for id in ids {
            if set(&mut self.job, id, next) {
                changed += 1;
            }
        }
        if changed > 0 {
            self.mark_dirty();
            self.status = format!("{} {changed} instance(s){}", if next { on_msg } else { off_msg }, "");
        }
    }

    pub(crate) fn toggle_selected_hidden(&mut self) {
        self.toggle_selected_flag(
            |i| i.hidden,
            |j, id, v| j.set_instance_hidden(id, v),
            "Hidden",
            "Shown",
        );
    }

    pub(crate) fn toggle_selected_transparent(&mut self) {
        let Some(primary) = self.selected else {
            return;
        };
        let next = !self
            .job
            .instances
            .iter()
            .find(|i| i.id == primary)
            .is_some_and(|i| i.transparent);
        self.toggle_selected_flag(
            |i| i.transparent,
            |j, id, v| j.set_instance_transparent(id, v),
            "Set",
            "Set",
        );
        if self.status.starts_with("Set ") {
            self.status.push_str(if next { " 50% transparent" } else { " opaque" });
        }
    }

    pub(crate) fn set_selected_color(&mut self, color: Option<[u8; 3]>) {
        if self.selected_set.is_empty() {
            return;
        }
        self.push_undo();
        let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        let mut changed = 0usize;
        for id in ids {
            if self.job.set_instance_color(id, color) {
                changed += 1;
            }
        }
        if changed > 0 {
            self.mark_dirty();
            self.status = match color {
                Some([r, g, b]) => format!("Set color #{r:02X}{g:02X}{b:02X} on {changed} instance(s)"),
                None => format!("Reset color on {changed} instance(s)"),
            };
        }
    }

    pub(crate) fn open_color_picker(&mut self) {
        let fallback = crate::viewport::DEFAULT_PART_RGB;
        let current = self
            .selected
            .and_then(|id| self.job.instances.iter().find(|i| i.id == id))
            .and_then(|i| i.color)
            .unwrap_or(fallback);
        self.color_picker.rgb = current;
        self.color_picker.undo_pushed = false;
        self.color_picker.open = true;
    }



    pub(crate) fn toggle_selected_locked(&mut self) {
        let Some(primary) = self.selected else {
            return;
        };
        self.push_undo();
        let target_locked = !self
            .job
            .instances
            .iter()
            .find(|i| i.id == primary)
            .is_some_and(|i| i.locked);
        let mut changed = 0usize;
        self.for_each_selected_mut(|inst| {
            inst.locked = target_locked;
            changed += 1;
        });
        if changed > 0 {
            self.status = if target_locked {
                format!("Locked {changed} instance(s)")
            } else {
                format!("Unlocked {changed} instance(s)")
            };
        }
    }

    pub(crate) fn current_standard_view(&self) -> Option<StandardView> {
        const TOL: f64 = 0.05;
        if let Some(v) = self.camera.aligned_standard_view(TOL) {
            return Some(v);
        }
        let (_, iso_pitch) = StandardView::Iso.angles();
        let iso_yaw = std::f64::consts::FRAC_PI_4;
        let dyaw = (self.camera.yaw - iso_yaw).rem_euclid(std::f64::consts::TAU);
        let dyaw = dyaw.min(std::f64::consts::TAU - dyaw);
        let dpitch = (self.camera.pitch - iso_pitch).abs();
        let droll = self.camera.roll.rem_euclid(std::f64::consts::TAU);
        let droll = droll.min(std::f64::consts::TAU - droll);
        if dyaw <= TOL && dpitch <= TOL && droll <= TOL {
            Some(StandardView::Iso)
        } else {
            None
        }
    }

    pub(crate) fn default_camera_for_job(&self) -> Camera {
        let mut cam = viewport::default_camera_with_origin(&self.job.machine, self.job.bed_origin);
        if self.orthographic_view {
            cam.distance *= (cam.fov * 0.5).tan() / 0.4;
            cam.fov = 0.0;
        }
        cam
    }

    pub(crate) fn toggle_projection(&mut self) {
        const PERSP_FOV: f64 = 0.65;
        if self.camera.fov > 0.0 {
            self.camera.distance *= (self.camera.fov * 0.5).tan() / 0.4;
            self.camera.fov = 0.0;
            self.orthographic_view = true;
            self.status = "Projection: Isometric (Orthographic)".to_owned();
        } else {
            self.camera.distance *= 0.4 / (PERSP_FOV * 0.5).tan();
            self.camera.fov = PERSP_FOV;
            self.orthographic_view = false;
            self.status = "Projection: Perspective".to_owned();
        }
    }

    pub(crate) fn set_standard_view(&mut self, view: StandardView) {
        self.camera.set_view(view);
        if view == StandardView::Iso {
            self.camera.yaw = std::f64::consts::FRAC_PI_4;
        }
        self.status = format!("View: {}", view_label(view));
    }

    pub(crate) fn cycle_standard_view(&mut self) {
        let next = match self.current_standard_view().and_then(|cur| VIEW_CYCLE.iter().position(|&v| v == cur)) {
            Some(idx) => VIEW_CYCLE[(idx + 1) % VIEW_CYCLE.len()],
            None => StandardView::Iso,
        };
        self.set_standard_view(next);
    }

    pub(crate) fn arrow_nudge_axes(&self) -> ([f32; 3], [f32; 3]) {
        match self.current_standard_view() {
            Some(StandardView::Front | StandardView::Back | StandardView::Left | StandardView::Right) => {
                let (right, _, _) = self.camera.basis();
                let horiz = if right.x.abs() >= right.y.abs() {
                    [right.x.signum() as f32, 0.0, 0.0]
                } else {
                    [0.0, right.y.signum() as f32, 0.0]
                };
                (horiz, [0.0, 0.0, 1.0])
            }
            _ => ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        }
    }

    pub(crate) fn any_blocking_modal_open(&self) -> bool {
        self.custom_machine.open
            || self.dup.open
            || self.move_dlg.open
            || self.scale_dlg.open
            || self.sinterbox.open
            || self.label_ui.open
            || self.sprue_ui.open
            || self.hanger_ui.open
            || self.measure_ui.open
            || self.boolean_ui.open
            || self.shell_ui.open
            || self.z_comp_ui.open
            || self.edit_mesh_ui.open
            || self.move_face_ui.open
            || self.split_ui.open
            || self.firewall_ui.open
            || self.library.open
            || self.color_picker.open
            || self.export_stl.open
            || self.report_dialog_open
            || self.quoting_db_dialog_open
            || self.quote_search.open
            || self.cleaning_sheet_dialog_open
            || self.failed_print.open
            || self.nest2d_dialog_open
            || self.nest3d_dialog_open
            || self.gravity_settle_dialog_open
            || !self.below_zero_import_dialog.is_empty()
            || self.pending_keep_delete.is_some()
            || self.load_task.is_some()
            || self.save_task.is_some()
            || self.calc_task.as_ref().is_some_and(|t| t.show_progress)
    }

    fn handle_camera_shortcuts(&mut self, i: &egui::InputState) -> bool {
        let cmd = i.modifiers.command;
        let alt = i.modifiers.alt;
        let shift = i.modifiers.shift;
        if cmd || alt {
            return false;
        }
        if !shift && i.key_pressed(egui::Key::Space) {
            self.cycle_standard_view();
            return true;
        }
        if i.key_pressed(egui::Key::F) || i.key_pressed(egui::Key::Num0) {
            self.camera = self.default_camera_for_job();
            return true;
        }
        if i.key_pressed(egui::Key::Num1) {
            self.camera = self.camera.looking_from([0.0, -1.0, 0.0].into());
            return true;
        }
        if i.key_pressed(egui::Key::Num3) {
            self.camera = self.camera.looking_from([1.0, 0.0, 0.0].into());
            return true;
        }
        if i.key_pressed(egui::Key::Num7) {
            self.camera = self.camera.looking_from([0.0, 0.0, 1.0].into());
            return true;
        }
        false
    }

    pub(crate) fn handle_shortcuts(&mut self, ctx: &egui::Context) {
        if ctx.text_edit_focused() || ctx.any_popup_open() || self.any_blocking_modal_open() {
            return;
        }
        if self.is_nest3d_running() {
            ctx.input(|i| {
                if !i.modifiers.command && !i.modifiers.alt && i.key_pressed(egui::Key::Escape) {
                    self.request_nest3d_cancel();
                    return;
                }
                let _ = self.handle_camera_shortcuts(i);
            });
            return;
        }
        ctx.input(|i| {
            let cmd = i.modifiers.command;
            let shift = i.modifiers.shift;
            let alt = i.modifiers.alt;

            if cmd && !shift && !alt && i.key_pressed(egui::Key::A) {
                self.select_all_visible();
                return;
            }
            if cmd && !shift && i.key_pressed(egui::Key::Z) {
                self.undo();
                return;
            }
            if (cmd && i.key_pressed(egui::Key::Y)) || (cmd && shift && i.key_pressed(egui::Key::Z)) {
                self.redo();
                return;
            }
            if cmd && shift && i.key_pressed(egui::Key::S) {
                self.trigger_save_bed(ctx);
                return;
            }
            if cmd && !shift && i.key_pressed(egui::Key::S) {
                self.open_scale_dialog();
                return;
            }
            if cmd && i.key_pressed(egui::Key::K) {
                self.toggle_collision_check();
                return;
            }
            if cmd && i.key_pressed(egui::Key::D) {
                self.open_duplicate_dialog();
                return;
            }
            if !cmd && !alt && !shift && i.key_pressed(egui::Key::M) {
                self.open_move_dialog();
                return;
            }
            if !cmd && !alt && i.key_pressed(egui::Key::Escape) {
                if self.error_inspect.is_some() {
                    self.close_error_inspection();
                    return;
                }
                if self.align_face_target.is_some() {
                    self.clear_align_face_mode();
                    self.status = "Cancelled face alignment".to_owned();
                    return;
                }
                if self.zoom_rect_mode || self.zoom_rect.is_some() {
                    self.zoom_rect_mode = false;
                    self.zoom_rect = None;
                    self.status = "Cancelled zoom to selection".to_owned();
                    return;
                }
            }
            if !cmd && !alt && (i.key_pressed(egui::Key::Delete) || i.key_pressed(egui::Key::Backspace)) {
                self.delete_selected();
            }
            if cmd && !shift && !alt && i.key_pressed(egui::Key::ArrowDown) {
                self.drop_selected_to_floor();
                return;
            }
            let rot_step_45 = if shift { -45.0 } else { 45.0 };
            if !cmd && !alt && i.key_pressed(egui::Key::X) {
                self.rotate_selected_by(0, rot_step_45);
            }
            if !cmd && !alt && i.key_pressed(egui::Key::Y) {
                self.rotate_selected_by(1, rot_step_45);
            }
            if !cmd && !alt && i.key_pressed(egui::Key::Z) {
                self.rotate_selected_by(2, rot_step_45);
            }
            if !cmd && !alt && i.key_pressed(egui::Key::C)
                && let Some(sel) = self.selected
            {
                if self.job.instances.iter().find(|i| i.id == sel).is_some_and(|i| i.locked) {
                    self.status = "Selected part(s) are locked".to_owned();
                } else {
                    self.push_undo();
                    if self.job.center_instance_xy(sel) {
                        self.mark_dirty();
                        self.status = "Centered part in XY".to_owned();
                    } else {
                        self.undo_stack.pop();
                    }
                }
            }
            if !cmd && i.key_pressed(egui::Key::R) {
                let axis = if shift {
                    0
                } else if alt {
                    1
                } else {
                    2
                };
                self.rotate_selected_90(axis);
            }
            if !cmd && !alt && i.key_pressed(egui::Key::H) {
                self.toggle_selected_hidden();
            }
            if !cmd && !alt && i.key_pressed(egui::Key::L) {
                self.toggle_selected_locked();
            }

            let step = if shift {
                10.0
            } else if cmd {
                0.1
            } else {
                1.0
            };
            let (horiz, vert) = self.arrow_nudge_axes();
            if i.key_pressed(egui::Key::ArrowLeft) {
                self.nudge_selected([-horiz[0] * step, -horiz[1] * step, -horiz[2] * step]);
            }
            if i.key_pressed(egui::Key::ArrowRight) {
                self.nudge_selected([horiz[0] * step, horiz[1] * step, horiz[2] * step]);
            }
            if i.key_pressed(egui::Key::ArrowUp) {
                self.nudge_selected([vert[0] * step, vert[1] * step, vert[2] * step]);
            }
            if i.key_pressed(egui::Key::ArrowDown) {
                self.nudge_selected([-vert[0] * step, -vert[1] * step, -vert[2] * step]);
            }
            if i.key_pressed(egui::Key::PageUp) {
                self.nudge_selected([0.0, 0.0, step]);
            }
            if i.key_pressed(egui::Key::PageDown) {
                self.nudge_selected([0.0, 0.0, -step]);
            }

            let _ = self.handle_camera_shortcuts(i);
        });
    }

    pub(crate) fn mark_dirty(&mut self) {
        self.scene_dirty = true;
        if self.slice_dist.open {
            self.slice_dist.dirty = true;
        }
        if self.collision_check_active {
            self.start_collision_check(false);
        }
        if self.thermal_map_open {
            if self.calc_task.is_none() {
                self.thermal_dirty = false;
                self.start_thermal_map();
            } else {
                self.thermal_dirty = true;
            }
        }
        if self.interlock_check_active {
            self.start_interlock_check(false);
        }
        if self.stair.open {
            self.refresh_stair_highlight();
        }
    }

    pub(crate) fn rebuild_analysis_overlay(&mut self) {
        let col = self
            .collision_check_active
            .then_some(self.collision_report.as_ref())
            .flatten();
        let il = self
            .interlock_check_active
            .then_some(self.interlock_report.as_ref())
            .flatten();
        let st = self
            .stair.open
            .then_some(self.stair.report.as_ref())
            .flatten();
        let split_preview = self.current_split_overlay_preview();
        let firewall_preview = self.firewall_ui.open.then_some((
            self.firewall_ui.candidates.as_slice(),
            self.firewall_ui.hovered_candidate_id,
        ));
        let col_empty = col.is_none_or(|rep| {
            rep.colliding_ids.is_empty()
                && rep.overlap_voxels.is_empty()
                && rep.overlap_quads.is_empty()
                && rep.intersection_segments.is_empty()
                && rep.contacts.is_empty()
        });
        let il_empty = il.is_none_or(|rep| rep.trapped_ids.is_empty());
        let st_empty = st.is_none_or(|rep| rep.faces.is_empty());
        let fw_empty = firewall_preview.is_none_or(|(cands, _)| cands.is_empty());
        let is_empty = col_empty && il_empty && st_empty && split_preview.is_none() && fw_empty;
        if is_empty && !self.collision_overlay_nonempty {
            return;
        }
        let hl = viewport::build_analysis_highlight_scene(
            &self.job,
            col,
            il,
            st,
            split_preview.as_ref(),
            firewall_preview,
        );
        if let Ok(mut guard) = self.hl_slot.lock() {
            *guard = Some(hl);
        }
        self.hl_key = self.hl_key.wrapping_add(1).max(1);
        self.collision_overlay_nonempty = !is_empty;
    }

    pub(crate) fn apply_collision_overlay(&mut self, rep: &nestcraft_core::collision::CollisionReport) {
        self.collision_report = Some(rep.clone());
        self.rebuild_analysis_overlay();
    }

    pub(crate) fn apply_collision_report(
        &mut self,
        rep: &nestcraft_core::collision::CollisionReport,
        update_status: bool,
    ) {
        if self.scene_cache.collision_ids != rep.colliding_ids {
            self.scene_cache.collision_ids = rep.colliding_ids.clone();
            self.scene_dirty = true;
        }
        self.apply_collision_overlay(rep);
        if update_status {
            self.status = if rep.pairs.is_empty() {
                format!("Collision Check: No collisions ({:.1} mm clearance)", rep.clearance_mm)
            } else {
                format!(
                    "Collision Check: {} colliding pair(s), {} overlap voxel(s)",
                    rep.pairs.len(),
                    rep.overlap_voxels.len()
                )
            };
        }
    }

    pub(crate) fn apply_interlock_report(
        &mut self,
        rep: &nestcraft_core::interlock::InterlockReport,
        update_status: bool,
    ) {
        self.interlock_report = Some(rep.clone());
        if self.scene_cache.interlock_ids != rep.trapped_ids {
            self.scene_cache.interlock_ids = rep.trapped_ids.clone();
            self.scene_dirty = true;
        }
        self.rebuild_analysis_overlay();
        if update_status {
            self.status = if rep.trapped_ids.is_empty() {
                format!(
                    "Interlock Check: No interlocking parts ({} component(s) checked)",
                    rep.checked_components
                )
            } else {
                format!(
                    "Interlock Check: {} trapped part(s) in {} cluster(s)",
                    rep.trapped_ids.len(),
                    rep.trapped_clusters.len()
                )
            };
        }
    }

    pub(crate) fn clear_collision_highlight(&mut self) {
        self.collision_report = None;
        if !self.scene_cache.collision_ids.is_empty() {
            self.scene_cache.collision_ids.clear();
            self.scene_dirty = true;
        }
        self.rebuild_analysis_overlay();
    }

    pub(crate) fn toggle_collision_check(&mut self) {
        if let Some(task) = &self.calc_task
            && task.title == "Collision Check"
        {
            task.cancel.store(true, Ordering::Relaxed);
            self.calc_task = None;
        }
        self.collision_check_active = !self.collision_check_active;
        if self.collision_check_active {
            self.collision_cache.clear();
            self.collision_report = None;
            self.start_collision_check(true);
        } else {
            self.collision_cache.clear();
            self.clear_collision_highlight();
            self.status = "Collision Check disabled".to_owned();
            self.scene_dirty = true;
        }
    }

    pub(crate) fn toggle_interlock_check(&mut self) {
        if let Some(task) = &self.calc_task
            && task.title == "Interlock Check"
        {
            task.cancel.store(true, Ordering::Relaxed);
            self.calc_task = None;
        }
        self.interlock_check_active = !self.interlock_check_active;
        if self.interlock_check_active {
            self.interlock_report = None;
            self.interlock_dirty = false;
            self.start_interlock_check(true);
        } else {
            self.interlock_dirty = false;
            self.interlock_report = None;
            if !self.scene_cache.interlock_ids.is_empty() {
                self.scene_cache.interlock_ids.clear();
                self.scene_dirty = true;
            }
            self.rebuild_analysis_overlay();
            self.status = "Interlock Check disabled".to_owned();
            self.scene_dirty = true;
        }
    }

    pub(crate) fn start_interlock_check(&mut self, show_progress: bool) {
        if !show_progress && self.calc_task.is_some() {
            self.interlock_dirty = true;
            return;
        }
        if self.job.instances.is_empty() {
            let empty = nestcraft_core::interlock::InterlockReport {
                trapped_ids: HashSet::new(),
                trapped_clusters: Vec::new(),
                peeling_order: Vec::new(),
                checked_components: 0,
            };
            self.apply_interlock_report(&empty, true);
            return;
        }
        self.interlock_dirty = false;
        let job = self.job.clone();
        self.spawn_calc_task_cancellable("Interlock Check", show_progress, move |c, t, cancel| {
            let cfg = nestcraft_core::interlock::InterlockConfig::default();
            let res = nestcraft_core::interlock::detect_interlocking_with_progress(
                &job,
                INTERLOCK_VOXEL_PITCH_MM,
                &cfg,
                None,
                Some(&cancel),
                Some(&|done, tot| {
                    c.store(done, Ordering::Relaxed);
                    t.store(tot.max(1), Ordering::Relaxed);
                }),
            );
            CalcOutcome::Interlock(res.map_err(|e| e.to_string()))
        });
    }

    pub(crate) fn spawn_calc_task(
        &mut self,
        title: &str,
        show_progress: bool,
        work: impl FnOnce(Arc<AtomicUsize>, Arc<AtomicUsize>) -> CalcOutcome + Send + 'static,
    ) {
        self.spawn_calc_task_cancellable(title, show_progress, move |c, t, _cancel| work(c, t));
    }

    pub(crate) fn spawn_calc_task_cancellable(
        &mut self,
        title: &str,
        show_progress: bool,
        work: impl FnOnce(Arc<AtomicUsize>, Arc<AtomicUsize>, Arc<AtomicBool>) -> CalcOutcome + Send + 'static,
    ) {
        if let Some(prev) = &self.calc_task {
            prev.cancel.store(true, Ordering::Relaxed);
        }
        let completed = Arc::new(AtomicUsize::new(0));
        let total = Arc::new(AtomicUsize::new(1));
        let cancel = Arc::new(AtomicBool::new(false));
        let c = completed.clone();
        let t = total.clone();
        let cancel_worker = cancel.clone();
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            let out = work(c, t, cancel_worker);
            let _ = tx.send(out);
        });
        self.calc_task = Some(BackgroundCalcTask {
            title: title.to_owned(),
            show_progress,
            completed,
            total,
            cancel,
            rx,
        });
    }

    pub(crate) fn start_collision_check(&mut self, show_progress: bool) {
        use nestcraft_core::collision::CollisionDiff;
        match self.collision_cache.diff(&self.job, COLLISION_VOXEL_PITCH_MM) {
            CollisionDiff::NoChange => return,
            CollisionDiff::RemovalsOnly { .. } => {
                let rep = self.collision_cache.sync(&self.job, COLLISION_VOXEL_PITCH_MM);
                self.apply_collision_report(&rep, true);
                return;
            }
            CollisionDiff::Incremental { ref dirty_ids, .. }
                if self.collision_cache.count_candidate_pairs(&self.job, dirty_ids) == 0 =>
            {
                let rep = self.collision_cache.sync(&self.job, COLLISION_VOXEL_PITCH_MM);
                self.apply_collision_report(&rep, true);
                return;
            }
            CollisionDiff::FullRebuild
                if !show_progress
                    && !self.collision_cache.is_initialized()
                    && self
                        .calc_task
                        .as_ref()
                        .is_some_and(|t| t.title == "Collision Check") =>
            {
                return;
            }
            CollisionDiff::Incremental { .. } | CollisionDiff::FullRebuild => {}
        }

        let job = self.job.clone();
        let mut cache = self.collision_cache.clone();
        self.spawn_calc_task("Collision Check", show_progress, move |c, t| {
            let rep = cache.sync_with_progress(
                &job,
                COLLISION_VOXEL_PITCH_MM,
                Some(&|done, tot| {
                    c.store(done, Ordering::Relaxed);
                    t.store(tot.max(1), Ordering::Relaxed);
                }),
            );
            CalcOutcome::Collision {
                report: rep,
                cache: Box::new(cache),
            }
        });
    }

    pub(crate) fn request_nest3d_stop_and_apply(&mut self) {
        if let Some(task) = &self.nest3d_task {
            task.stop_and_apply.store(true, Ordering::Relaxed);
            self.status = "Stopping 3D Nest and applying best layout...".to_owned();
        }
    }

    pub(crate) fn request_nest3d_cancel(&mut self) {
        if let Some(task) = &self.nest3d_task {
            task.cancel.store(true, Ordering::Relaxed);
            self.status = "Cancelling 3D Nest...".to_owned();
        }
    }

    fn spawn_nest3d_task(
        &mut self,
        ctx: &egui::Context,
        initial_progress: nestcraft_core::nest3d::Nest3dProgress,
        status: &str,
        work: impl FnOnce(
                nestcraft_core::model::BuildJob,
                HashSet<InstanceId>,
                Arc<AtomicBool>,
                Arc<AtomicBool>,
                mpsc::Sender<Nest3dMsg>,
                egui::Context,
                std::time::Instant,
            ) -> Nest3dMsg
            + Send
            + 'static,
    ) {
        self.drag_state = None;
        self.rotate_drag = None;
        self.drag_zone = None;
        self.moving_target = None;
        self.clear_align_face_mode();

        let pre_nest_snapshot = self.snapshot();
        let job = self.job.clone();
        let sel = self.selected_set.clone();
        let cancel = Arc::new(AtomicBool::new(false));
        let stop_and_apply = Arc::new(AtomicBool::new(false));
        let (tx, rx) = mpsc::channel();

        let cancel_bg = Arc::clone(&cancel);
        let stop_bg = Arc::clone(&stop_and_apply);
        let ctx_bg = ctx.clone();
        let started_at = std::time::Instant::now();
        std::thread::spawn(move || {
            let msg = work(job, sel, cancel_bg, stop_bg, tx.clone(), ctx_bg.clone(), started_at);
            let _ = tx.send(msg);
            ctx_bg.request_repaint();
        });

        self.nest3d_task = Some(ActiveNest3dTask {
            cancel,
            stop_and_apply,
            pre_nest_snapshot,
            started_at,
            latest: initial_progress,
            rx,
        });
        self.status = status.to_owned();
    }

    pub(crate) fn start_nest3d(&mut self, ctx: &egui::Context) {
        if self.is_nest3d_running() || self.calc_task.is_some() || self.job.instances.is_empty() {
            return;
        }
        self.nest3d_dialog_open = false;
        let cfg = self.nest3d_config.clone();
        let initial_progress = nestcraft_core::nest3d::Nest3dProgress {
            phase: nestcraft_core::nest3d::Nest3dPhase::Preprocessing,
            label: "Preparing 3D voxel masks...".to_owned(),
            done: 0,
            total: 1,
            best_max_z_mm: self.job.max_z_mm(),
            best_density_pct: self.job.packing_density_pct(),
            best_placed: 0,
            best_overflow: self.job.instances.len(),
            generation: 0,
            elapsed_ms: 0,
            live_transforms: None,
            catalog_snapshot: None,
            latest_instance_profile: None,
        };
        self.nest3d_profile = Some(nestcraft_core::nest3d::Nest3dProfile::default());
        self.spawn_nest3d_task(
            ctx,
            initial_progress,
            "3D Nesting running (camera orbit/zoom active; Esc to cancel)...",
            move |mut job, sel, cancel_bg, stop_bg, tx, ctx_bg, _| {
                let cb = |prog: nestcraft_core::nest3d::Nest3dProgress| {
                    let _ = tx.send(Nest3dMsg::Progress(prog));
                    ctx_bg.request_repaint();
                };
                match nestcraft_core::nest3d::nest_3d_with_callbacks(
                    &mut job,
                    &cfg,
                    Some(&sel),
                    Some(cancel_bg.as_ref()),
                    Some(stop_bg.as_ref()),
                    Some(&cb),
                ) {
                    Ok(_) if cancel_bg.load(Ordering::Relaxed) => Nest3dMsg::Cancelled,
                    Ok(result) => Nest3dMsg::Finished { job: Box::new(job), result },
                    Err(_) if cancel_bg.load(Ordering::Relaxed) => Nest3dMsg::Cancelled,
                    Err(e) => Nest3dMsg::Failed(e.to_string()),
                }
            },
        );
        self.sync_nest3d_ceiling_overlay();
    }

    pub(crate) fn start_gravity_settle(&mut self, ctx: &egui::Context) {
        if self.is_nest3d_running() || self.calc_task.is_some() || self.job.instances.is_empty() {
            return;
        }
        self.gravity_settle_dialog_open = false;
        let cfg = self.gravity_settle_config.clone();
        let total_vol: f64 = self
            .job
            .instances
            .iter()
            .filter(|i| self.job.is_instance_visible(i))
            .filter_map(|i| self.job.part(i.part_id).map(|p| p.mesh.volume_mm3))
            .sum();
        let [w, d, _] = self.job.machine.size_mm();
        let bed_area = f64::from(w) * f64::from(d);
        let initial_placed = self.job.instances.iter().filter(|i| self.job.is_instance_visible(i)).count();

        let initial_progress = nestcraft_core::nest3d::Nest3dProgress {
            phase: nestcraft_core::nest3d::Nest3dPhase::Compacting,
            label: "Building physics collision shapes (V-HACD)...".to_owned(),
            done: 0,
            total: cfg.max_steps.max(1) as usize,
            best_max_z_mm: self.job.max_z_mm(),
            best_density_pct: self.job.packing_density_pct(),
            best_placed: initial_placed,
            best_overflow: 0,
            generation: 0,
            elapsed_ms: 0,
            live_transforms: None,
            catalog_snapshot: None,
            latest_instance_profile: None,
        };
        self.spawn_nest3d_task(
            ctx,
            initial_progress,
            "Gravity Settle running (camera orbit/zoom active; Esc to cancel)...",
            move |mut job, sel, cancel_bg, stop_bg, tx, ctx_bg, started_bg| {
                let cb = |sp: nestcraft_core::compact::GravitySettleProgress| {
                    let density = if bed_area > 1e-4 && sp.max_z_mm > 1e-4 {
                        (total_vol / (bed_area * f64::from(sp.max_z_mm))) * 100.0
                    } else {
                        0.0
                    };
                    let prog = nestcraft_core::nest3d::Nest3dProgress {
                        phase: nestcraft_core::nest3d::Nest3dPhase::Compacting,
                        label: format!(
                            "Gravity Settle step {}/{} ({}/{} sleeping, -Z {:.1} mm)",
                            sp.step, sp.total_steps, sp.sleeping_count, sp.dynamic_count, sp.z_reduction_mm
                        ),
                        done: sp.step as usize,
                        total: sp.total_steps.max(1) as usize,
                        best_max_z_mm: sp.max_z_mm,
                        best_density_pct: density,
                        best_placed: initial_placed,
                        best_overflow: 0,
                        generation: 0,
                        elapsed_ms: started_bg.elapsed().as_millis() as u64,
                        live_transforms: sp.preview_transforms,
                        catalog_snapshot: None,
                        latest_instance_profile: None,
                    };
                    let _ = tx.send(Nest3dMsg::Progress(prog));
                    ctx_bg.request_repaint();
                };
                match nestcraft_core::compact::gravity_settle_with_callbacks(
                    &mut job,
                    &cfg,
                    Some(&sel),
                    None,
                    Some(cancel_bg.as_ref()),
                    Some(stop_bg.as_ref()),
                    Some(&cb),
                ) {
                    Ok(_) if cancel_bg.load(Ordering::Relaxed) => Nest3dMsg::Cancelled,
                    Ok(result) => Nest3dMsg::SettleFinished { job: Box::new(job), result },
                    Err(_) if cancel_bg.load(Ordering::Relaxed) => Nest3dMsg::Cancelled,
                    Err(e) => Nest3dMsg::Failed(e.to_string()),
                }
            },
        );
    }

    /// Deselect selected instances that have been nested (placed inside the build envelope,
    /// or all specified instances when `require_in_bounds` is `false` for in-place 2D nesting).
    /// Unplaced or overflowed instances stay selected so they remain visually distinct.
    pub(crate) fn deselect_nested_instances(
        &mut self,
        ids: impl IntoIterator<Item = InstanceId>,
        require_in_bounds: bool,
    ) {
        if self.selected_set.is_empty() {
            return;
        }
        let mut changed = false;
        for id in ids {
            if self.selected_set.contains(&id)
                && (!require_in_bounds || self.job.is_instance_in_bounds(id))
                && self.selected_set.remove(&id)
            {
                changed = true;
            }
        }
        if changed {
            if self.selected.is_some_and(|s| !self.selected_set.contains(&s)) {
                self.selected = self.selected_set.iter().copied().next();
            }
            if self.selection_anchor.is_some_and(|a| !self.selected_set.contains(&a)) {
                self.selection_anchor = self.selected;
            }
        }
    }

    pub(crate) fn poll_nest3d_task(&mut self, ctx: &egui::Context) {
        let Some(mut task) = self.nest3d_task.take() else {
            return;
        };
        let mut finished: Option<Nest3dMsg> = None;
        let mut latest_live: Option<Vec<(InstanceId, nestcraft_core::model::Transform3x4)>> = None;
        loop {
            match task.rx.try_recv() {
                Ok(Nest3dMsg::Progress(mut prog)) => {
                    if let Some(live) = prog.live_transforms.take() {
                        latest_live = Some(live);
                    }
                    if let Some(cat) = prog.catalog_snapshot.take() {
                        let buf = self
                            .nest3d_profile
                            .get_or_insert_with(nestcraft_core::nest3d::Nest3dProfile::default);
                        buf.catalog_parts = cat;
                        buf.phases.catalog_wall_ms = prog.elapsed_ms as f64;
                    }
                    if let Some(inst_prof) = prog.latest_instance_profile.take() {
                        let buf = self
                            .nest3d_profile
                            .get_or_insert_with(nestcraft_core::nest3d::Nest3dProfile::default);
                        buf.instances.push(inst_prof);
                        buf.phases.placement_wall_ms =
                            (prog.elapsed_ms as f64 - buf.phases.catalog_wall_ms).max(0.0);
                    }
                    if let Some(buf) = self.nest3d_profile.as_mut() {
                        buf.phases.total_wall_ms = prog.elapsed_ms as f64;
                    }
                    task.latest = prog;
                }
                Ok(msg) => {
                    finished = Some(msg);
                    break;
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    finished = Some(Nest3dMsg::Cancelled);
                    break;
                }
            }
        }
        if finished.is_none()
            && let Some(live) = latest_live
        {
            let mut updated_ids: Vec<InstanceId> = Vec::with_capacity(live.len());
            let by_id: HashMap<InstanceId, nestcraft_core::model::Transform3x4> =
                live.into_iter().collect();
            for inst in &mut self.job.instances {
                if let Some(&tf) = by_id.get(&inst.id) {
                    inst.transform = tf;
                    updated_ids.push(inst.id);
                }
            }
            if matches!(task.latest.phase, nestcraft_core::nest3d::Nest3dPhase::Constructive) {
                self.deselect_nested_instances(updated_ids, true);
            }
            self.scene_dirty = true;
        }

        if let Some(msg) = finished {
            match msg {
                Nest3dMsg::Finished { job, result } => {
                    self.push_undo_snapshot(task.pre_nest_snapshot);
                    self.job = *job;
                    let nested_candidates: Vec<InstanceId> = self
                        .job
                        .instances
                        .iter()
                        .filter(|i| !i.locked && self.job.is_instance_visible(i))
                        .map(|i| i.id)
                        .collect();
                    self.deselect_nested_instances(nested_candidates, true);
                    self.euler_edit.clear();
                    self.mark_dirty();
                    let stopped_note = if result.stopped_early { " (stopped early)" } else { "" };
                    self.status = format!(
                        "3D Nest{stopped_note}: {} placed, {} overflow | Max Z {:.1} mm | Density {:.2}% ({})",
                        result.placed_count,
                        result.overflow_count,
                        result.max_z_mm,
                        result.packing_density_pct,
                        format_elapsed_ms(result.elapsed_ms),
                    );
                    if let Some(ref prof) = result.profile {
                        self.nest3d_profile = Some(prof.clone());
                    }
                    self.nest3d_last_result = Some(result);
                }
                Nest3dMsg::SettleFinished { job, result } => {
                    self.push_undo_snapshot(task.pre_nest_snapshot);
                    self.job = *job;
                    self.euler_edit.clear();
                    self.mark_dirty();
                    let stopped_note = if result.stopped_early { " (stopped early)" } else { "" };
                    let rb_note = if result.rolled_back_count > 0 {
                        format!(", {} rolled back", result.rolled_back_count)
                    } else {
                        String::new()
                    };
                    self.status = format!(
                        "Gravity Settle{stopped_note}: {} moved{rb_note} | Max Z {:.1} -> {:.1} mm (-{:.1} mm, {} steps, {})",
                        result.moved_count,
                        result.max_z_before_mm,
                        result.max_z_after_mm,
                        result.z_reduction_mm,
                        result.steps_run,
                        format_elapsed_ms(result.elapsed_ms),
                    );
                    self.gravity_settle_last_result = Some(result);
                }
                Nest3dMsg::Cancelled => {
                    self.restore_snapshot(task.pre_nest_snapshot);
                    self.status = "3D Nesting cancelled — bed restored".to_owned();
                }
                Nest3dMsg::Failed(err) => {
                    self.restore_snapshot(task.pre_nest_snapshot);
                    self.status = format!("3D Nest error: {err}");
                }
                Nest3dMsg::Progress(_) => {}
            }
            self.sync_nest3d_ceiling_overlay();
        } else {
            ctx.request_repaint_after(std::time::Duration::from_millis(50));
            self.nest3d_task = Some(task);
        }
    }

    pub(crate) fn start_nest2d(&mut self) {
        let mut job = self.job.clone();
        let cfg = self.nest2d_config.clone();
        let sel = self.selected_set.clone();
        self.spawn_calc_task("2D Auto-Nest", true, move |c, t| {
            match nestcraft_core::nest2d::nest_2d_with_progress(
                &mut job,
                &cfg,
                Some(&sel),
                Some(&|done, tot| {
                    c.store(done, Ordering::Relaxed);
                    t.store(tot.max(1), Ordering::Relaxed);
                }),
            ) {
                Ok(result) => CalcOutcome::Nest2d {
                    job: Box::new(job),
                    result,
                },
                Err(e) => CalcOutcome::Nest2dFailed(e.to_string()),
            }
        });
    }

    pub(crate) fn start_thermal_map(&mut self) {
        let show_progress = self.thermal_report.is_none();
        let job = self.job.clone();
        self.spawn_calc_task("Thermal Map", show_progress, move |c, t| {
            let rep = nestcraft_core::thermal::ThermalMapReport::compute_with_progress(
                &job,
                Some(&|done, tot| {
                    c.store(done, Ordering::Relaxed);
                    t.store(tot.max(1), Ordering::Relaxed);
                }),
            );
            CalcOutcome::Thermal(rep)
        });
    }

    pub(crate) fn start_slice_distribution(&mut self) {
        let show_progress = self.slice_dist.cache.is_none();
        self.slice_dist.dirty = false;
        let job = self.job.clone();
        let step = self.slice_dist.step_mm;
        self.spawn_calc_task("Slice Distribution", show_progress, move |c, t| {
            let dist = nestcraft_core::slice::SliceDistribution::compute_with_progress(
                &job,
                step,
                Some(&|done, tot| {
                    c.store(done, Ordering::Relaxed);
                    t.store(tot.max(1), Ordering::Relaxed);
                }),
            );
            CalcOutcome::Slice(dist)
        });
    }

    pub(crate) fn poll_calc_task(&mut self, ctx: &egui::Context) {
        let Some(task) = &self.calc_task else {
            return;
        };
        ctx.request_repaint_after(std::time::Duration::from_millis(50));
        match task.rx.try_recv() {
            Ok(outcome) => {
                self.calc_task = None;
                match outcome {
                    CalcOutcome::Collision { report, cache } => {
                        if self.collision_check_active {
                            self.collision_cache = *cache;
                            self.apply_collision_report(&report, true);
                            if self.collision_cache.diff(&self.job, COLLISION_VOXEL_PITCH_MM)
                                != nestcraft_core::collision::CollisionDiff::NoChange
                            {
                                self.start_collision_check(false);
                            }
                        }
                    }
                    CalcOutcome::Interlock(res) => {
                        if self.interlock_check_active {
                            match res {
                                Ok(rep) => self.apply_interlock_report(&rep, true),
                                Err(e) => self.status = format!("Interlock Check error: {e}"),
                            }
                        }
                    }
                    CalcOutcome::Nest2d { job, result } => {
                        self.push_undo();
                        self.job = *job;
                        let nested_candidates: Vec<InstanceId> = self
                            .job
                            .instances
                            .iter()
                            .filter(|i| !i.locked && self.job.is_instance_visible(i))
                            .map(|i| i.id)
                            .collect();
                        let require_in_bounds =
                            self.nest2d_config.target == nestcraft_core::nest2d::Nest2dTarget::ToPlatform;
                        self.deselect_nested_instances(nested_candidates, require_in_bounds);
                        self.euler_edit.clear();
                        self.mark_dirty();
                        self.status = format!(
                            "2D Nest: {} placed, {} overflow ({:.1}% fill, {})",
                            result.placed_count,
                            result.overflow_count,
                            result.used_area_pct,
                            format_elapsed_ms(result.elapsed_ms),
                        );
                        self.nest2d_last_result = Some(result);
                    }
                    CalcOutcome::Nest2dFailed(e) => {
                        self.status = format!("2D Nest error: {e}");
                    }
                    CalcOutcome::Thermal(rep) => {
                        let mut colors = HashMap::with_capacity(rep.parts.len());
                        for p in &rep.parts {
                            colors.insert(p.instance_id, nestcraft_core::thermal::thermal_rgba(p.peak_density_pct));
                        }
                        self.scene_cache.thermal_colors = Some(colors);
                        self.scene_cache.thermal_cloud = self
                            .thermal_cloud_visible
                            .then(|| Arc::new(rep.cloud.clone()));
                        self.thermal_report = Some(rep);
                        self.scene_dirty = true;
                        self.status = "Thermal Map updated (volumetric 3D cloud + 20×20×20 mm density)".to_owned();
                    }
                    CalcOutcome::Slice(dist) => {
                        self.slice_dist.cache = Some(dist);
                        self.slice_dist.dirty = false;
                        self.status = "Slice Distribution updated".to_owned();
                    }
                    CalcOutcome::CleaningSheetReady {
                        html,
                        save_path,
                        item_count,
                        total_parts,
                    } => {
                        let path = save_path
                            .unwrap_or_else(|| std::env::temp_dir().join("nestcraft_cleaning_sheet.html"));
                        match std::fs::write(&path, html)
                            .and_then(|()| crate::ui_modals::open_file_in_default_app(&path))
                        {
                            Ok(()) => {
                                self.status = format!(
                                    "Opened cleaning sheet ({item_count} rows / {total_parts} parts): {}",
                                    path.display()
                                );
                            }
                            Err(e) => {
                                self.status = format!("Failed to open cleaning sheet: {e}");
                            }
                        }
                    }
                    CalcOutcome::BooleanReady {
                        mesh,
                        report,
                        repaired,
                        op,
                        target_id,
                        source_ids,
                        keep_originals,
                    } => {
                        let tri_count = mesh.indices.len();
                        let vol_cm3 = mesh.volume_mm3 / 1000.0;
                        self.push_undo();
                        match self.job.apply_boolean_result(
                            &source_ids,
                            target_id,
                            op.suffix(),
                            mesh,
                            keep_originals,
                        ) {
                            Ok(new_id) => {
                                if !keep_originals {
                                    for id in &source_ids {
                                        self.euler_edit.remove(id);
                                    }
                                    self.purge_unused_part_caches();
                                }
                                self.boolean_ui.open = false;
                                self.boolean_ui.last_error = None;
                                self.sync_boolean_role_colors();
                                self.select_instance(Some(new_id));
                                self.mark_dirty();
                                let quality = if report.is_watertight_manifold() {
                                    if repaired {
                                        "watertight, auto-repaired"
                                    } else {
                                        "watertight"
                                    }
                                } else {
                                    "non-manifold — run Repair Mesh if needed"
                                };
                                self.status = format!(
                                    "Boolean {} complete: #{} ({tri_count} tris, {vol_cm3:.2} cm³, {quality})",
                                    op.display_name(),
                                    new_id.0
                                );
                            }
                            Err(e) => {
                                self.undo_stack.pop();
                                let msg = format!("Boolean {} failed: {e}", op.display_name());
                                self.boolean_ui.last_error = Some(msg.clone());
                                self.status = msg;
                            }
                        }
                    }
                    CalcOutcome::BooleanFailed(err) => {
                        self.boolean_ui.last_error = Some(err.clone());
                        self.status = format!("Boolean failed: {err}");
                    }
                    CalcOutcome::ShellReady {
                        mesh,
                        target_id,
                        keep_original,
                    } => {
                        let tri_count = mesh.indices.len();
                        let vol_cm3 = mesh.volume_mm3 / 1000.0;
                        self.push_undo();
                        match self.job.apply_boolean_result(
                            &[target_id],
                            target_id,
                            "Shell",
                            mesh,
                            keep_original,
                        ) {
                            Ok(new_id) => {
                                if !keep_original {
                                    self.euler_edit.remove(&target_id);
                                    self.purge_unused_part_caches();
                                }
                                self.shell_ui.open = false;
                                self.shell_ui.last_error = None;
                                self.select_instance(Some(new_id));
                                self.mark_dirty();
                                self.status = format!(
                                    "Shell complete: #{} ({tri_count} tris, {vol_cm3:.2} cm³)",
                                    new_id.0
                                );
                            }
                            Err(e) => {
                                self.undo_stack.pop();
                                let msg = format!("Shell failed: {e}");
                                self.shell_ui.last_error = Some(msg.clone());
                                self.status = msg;
                            }
                        }
                    }
                    CalcOutcome::ShellFailed(err) => {
                        self.shell_ui.last_error = Some(err.clone());
                        self.status = format!("Shell failed: {err}");
                    }
                    CalcOutcome::ZCompReady {
                        results,
                        keep_originals,
                    } => {
                        let count = results.len();
                        let total_tris: usize =
                            results.iter().map(|(_, r)| r.report.compensated_triangles).sum();
                        let total_clamped: usize =
                            results.iter().map(|(_, r)| r.report.clamped_vertices).sum();
                        let max_shift: f32 = results
                            .iter()
                            .map(|(_, r)| r.report.max_shift_mm)
                            .fold(0.0_f32, f32::max);

                        self.push_undo();
                        let mut created_ids = Vec::with_capacity(count);
                        let mut failed: Option<String> = None;
                        for (source_id, res) in results {
                            match self.job.apply_boolean_result(
                                &[source_id],
                                source_id,
                                "Z-Comp",
                                res.mesh,
                                keep_originals,
                            ) {
                                Ok(new_id) => {
                                    if !keep_originals {
                                        self.euler_edit.remove(&source_id);
                                    }
                                    created_ids.push(new_id);
                                }
                                Err(e) => {
                                    failed = Some(format!("Z-Compensation failed: {e}"));
                                    break;
                                }
                            }
                        }

                        if let Some(msg) = failed {
                            if let Some(snap) = self.undo_stack.pop() {
                                self.restore_snapshot(snap);
                            }
                            self.z_comp_ui.last_error = Some(msg.clone());
                            self.status = msg;
                        } else {
                            if !keep_originals {
                                self.purge_unused_part_caches();
                            }
                            self.z_comp_ui.open = false;
                            self.z_comp_ui.last_error = None;
                            self.select_instances(&created_ids);
                            self.mark_dirty();
                            let clamp_note = if total_clamped > 0 {
                                format!(" ({total_clamped} thin-wall vertices protected)")
                            } else {
                                String::new()
                            };
                            self.status = format!(
                                "Z-Compensation applied to {count} part(s): {total_tris} down-facing tris, max shift {max_shift:.2} mm{clamp_note}"
                            );
                        }
                    }
                    CalcOutcome::ZCompFailed(err) => {
                        self.z_comp_ui.last_error = Some(err.clone());
                        self.status = format!("Z-Compensation failed: {err}");
                    }
                    CalcOutcome::SplitReady {
                        results,
                        keep_originals,
                    } => {
                        let total_pins: usize = results.iter().map(|r| r.placed_pins).sum();
                        let all_watertight = results.iter().all(|r| r.watertight_all);
                        let repaired_any = results.iter().any(|r| r.repaired_any);
                        let first_pin_note = results.iter().find_map(|r| r.pin_note.clone());
                        let source_ids: Vec<InstanceId> = results.iter().map(|r| r.source_id).collect();
                        let entries: Vec<_> = results
                            .into_iter()
                            .map(|r| (r.source_id, r.positive, r.negative))
                            .collect();

                        self.push_undo();
                        match self.job.apply_split_results(entries, keep_originals) {
                            Ok(created_ids) if !created_ids.is_empty() => {
                                if !keep_originals {
                                    for id in &source_ids {
                                        self.euler_edit.remove(id);
                                    }
                                    self.purge_unused_part_caches();
                                }
                                self.close_split_dialog();
                                self.select_instances(&created_ids);
                                let quality = if all_watertight {
                                    if repaired_any {
                                        "watertight, auto-repaired"
                                    } else {
                                        "watertight"
                                    }
                                } else {
                                    "non-manifold — run Repair Mesh if needed"
                                };
                                let pin_str = if total_pins > 0 {
                                    format!(", {total_pins} alignment pin(s)")
                                } else if let Some(note) = first_pin_note {
                                    format!(" ({note})")
                                } else {
                                    String::new()
                                };
                                self.status = format!(
                                    "Split complete: {} part(s) created ({quality}{pin_str})",
                                    created_ids.len()
                                );
                            }
                            Ok(_) => {
                                self.undo_stack.pop();
                                let msg = "Split produced no output parts (check Keep mode and plane position).".to_owned();
                                self.split_ui.last_error = Some(msg.clone());
                                self.status = msg;
                            }
                            Err(e) => {
                                self.undo_stack.pop();
                                let msg = format!("Split failed: {e}");
                                self.split_ui.last_error = Some(msg.clone());
                                self.status = msg;
                            }
                        }
                    }
                    CalcOutcome::SplitFailed(err) => {
                        self.split_ui.last_error = Some(err.clone());
                        self.status = format!("Split failed: {err}");
                    }
                }
                if self.thermal_map_open && self.thermal_dirty && self.calc_task.is_none() {
                    self.thermal_dirty = false;
                    self.start_thermal_map();
                } else if self.interlock_check_active && self.interlock_dirty && self.calc_task.is_none() {
                    self.interlock_dirty = false;
                    self.start_interlock_check(false);
                }
            }
            Err(TryRecvError::Empty) => {}
            Err(TryRecvError::Disconnected) => {
                self.calc_task = None;
                if self.thermal_map_open && self.thermal_dirty {
                    self.thermal_dirty = false;
                    self.start_thermal_map();
                } else if self.interlock_check_active && self.interlock_dirty {
                    self.interlock_dirty = false;
                    self.start_interlock_check(false);
                }
            }
        }
    }

    pub(crate) fn update_live_drag_collision(&mut self) {
        if !self.collision_check_active {
            return;
        }
        let mut active = HashSet::new();
        if let Some(ds) = &self.drag_state {
            for (id, _) in &ds.instances {
                active.insert(*id);
            }
        }
        if let Some(rd) = &self.rotate_drag {
            for (id, _) in &rd.instances {
                active.insert(*id);
            }
        }
        if active.len() != 1 {
            // Defer multi-part or empty live collision checks until drag release (`mark_dirty`).
            return;
        }
        if self.collision_cache.is_initialized()
            && !matches!(
                self.collision_cache.diff(&self.job, COLLISION_VOXEL_PITCH_MM),
                nestcraft_core::collision::CollisionDiff::FullRebuild
            )
        {
            let rep = self.collision_cache.sync(&self.job, COLLISION_VOXEL_PITCH_MM);
            self.apply_collision_report(&rep, false);
        }
    }

    pub(crate) fn toggle_thermal_map(&mut self) {
        self.thermal_map_open = !self.thermal_map_open;
        if self.thermal_map_open {
            self.start_thermal_map();
        } else {
            self.scene_cache.thermal_colors = None;
            self.scene_cache.thermal_cloud = None;
            self.thermal_report = None;
            self.status = "Thermal Map disabled".to_owned();
            self.scene_dirty = true;
        }
    }

    pub(crate) fn refresh_stair_highlight(&mut self) {
        let filter = self.stair.selected_only.then_some(&self.selected_set);
        let rep = nestcraft_core::stair::analyze_stair_stepping(&self.job, self.stair.config, filter);
        self.status = if rep.total_stair_tris == 0 {
            format!(
                "Stair Highlight: No shallow faces ({:.1}°–{:.0}°)",
                rep.config.min_angle_deg, rep.config.max_angle_deg
            )
        } else {
            format!(
                "Stair Highlight: {:.1}% area ({} part(s), max step {:.2} mm)",
                rep.stair_area_pct, rep.affected_part_count, rep.max_step_width_mm
            )
        };
        self.stair.report = Some(rep);
        self.rebuild_analysis_overlay();
    }

    pub(crate) fn active_machine_z_warning_threshold(&self) -> Option<f32> {
        self.machine_presets
            .get(self.active_machine_slot)
            .and_then(|p| p.z_warning_threshold_mm)
    }

    pub(crate) fn sync_z_warning_cache(&mut self) {
        self.scene_cache.z_warning_threshold_mm = if self.show_z_warning_zone {
            self.active_machine_z_warning_threshold()
        } else {
            None
        };
    }

    pub(crate) fn toggle_z_warning_zone(&mut self) {
        self.show_z_warning_zone = !self.show_z_warning_zone;
        self.sync_z_warning_cache();
        self.mark_dirty();
        self.status = if self.show_z_warning_zone {
            "Z-height risk zone overlay enabled".to_owned()
        } else {
            "Z-height risk zone overlay hidden".to_owned()
        };
    }

    pub(crate) fn toggle_stair_highlight(&mut self) {
        self.stair.open = !self.stair.open;
        if self.stair.open {
            self.refresh_stair_highlight();
        } else {
            self.stair.report = None;
            self.rebuild_analysis_overlay();
            self.status = "Stair Highlight disabled".to_owned();
        }
    }

    pub(crate) fn import_no_build_zone_stl(&mut self, path: &Path) {
        if !slot_supports_no_build_zone(self.active_machine_slot) {
            self.status = "Selected machine does not use a No-Build Zone".to_owned();
            return;
        }
        let bytes = match std::fs::read(path) {
            Ok(b) => b,
            Err(e) => {
                self.status = format!("Failed to read {}: {e}", path.display());
                return;
            }
        };
        let mesh = match stl::parse_stl(&bytes) {
            Ok(m) => Arc::new(m),
            Err(e) => {
                self.status = format!("No-Build Zone STL error: {e}");
                return;
            }
        };
        let name = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("No-Build Zone")
            .to_owned();
        let zone = NoBuildZone::new(name.clone(), mesh);
        if let Some(dir) = no_build_zone_dir_for_slot(self.active_machine_slot) {
            if let Err(e) = std::fs::create_dir_all(&dir) {
                self.status = format!("Failed to create {}: {e}", dir.display());
                return;
            }
            if let Err(e) = std::fs::write(dir.join("zone.stl"), &bytes) {
                self.status = format!("Failed to save {}: {e}", dir.display());
                return;
            }
            if let Err(e) = save_no_build_zone_config_to_dir(&dir, &zone) {
                self.status = e;
                return;
            }
        }
        self.job.no_build_zone = Some(zone);
        self.mark_dirty();
        self.status = format!("Saved No-Build Zone '{name}'");
    }

    pub(crate) fn persist_no_build_zone(&mut self) {
        if let (Some(dir), Some(zone)) = (no_build_zone_dir_for_slot(self.active_machine_slot), &self.job.no_build_zone)
            && let Err(e) = save_no_build_zone_config_to_dir(&dir, zone)
        {
            self.status = e;
        }
    }

    pub(crate) fn quick_save_target(&self) -> Option<PathBuf> {
        let path = self.current_bed_path.as_ref()?;
        let saved = self.last_saved_config.as_ref()?;
        let today = today_yyyymmdd();
        if let Some(stem_day) = yyyymmdd_from_filename(path)
            && stem_day != today
        {
            return None;
        }
        let file_day = std::fs::metadata(path)
            .and_then(|m| m.modified())
            .ok()
            .map(yyyymmdd_from_system_time);
        if saved == &SavedBedConfig::from_job(&self.job) && file_day.is_none_or(|d| d == today) {
            Some(path.clone())
        } else {
            None
        }
    }

    pub(crate) fn trigger_save_bed(&mut self, ctx: &egui::Context) {
        if self.save_task.is_some() {
            return;
        }
        if let Some(path) = self.quick_save_target() {
            self.start_save_bed(path, ctx);
            return;
        }
        let mut dialog = rfd::FileDialog::new()
            .add_filter("NestCraft Bed", &["nestc"])
            .set_file_name(self.default_save_filename("nestc"));
        if let Some(parent) = self.current_bed_path.as_deref().and_then(Path::parent) {
            dialog = dialog.set_directory(parent);
        }
        if let Some(path) = dialog.save_file() {
            self.start_save_bed(path, ctx);
        }
    }

    pub(crate) fn start_save_bed(&mut self, path: PathBuf, ctx: &egui::Context) {
        if self.save_task.is_some() {
            return;
        }
        let file_name = path
            .file_name()
            .and_then(|s| s.to_str())
            .filter(|s| !s.is_empty())
            .unwrap_or("bed.nestc")
            .to_owned();
        let path_display = path.display().to_string();
        let job = self.job.clone();
        let saved_config = SavedBedConfig::from_job(&job);
        let progress_permille = Arc::new(AtomicUsize::new(0));
        let stage = Arc::new(Mutex::new("Preparing parts...".to_owned()));
        let (tx, rx) = mpsc::channel();

        let p_bg = Arc::clone(&progress_permille);
        let s_bg = Arc::clone(&stage);
        let ctx_bg = ctx.clone();
        let fname_bg = file_name.clone();
        std::thread::spawn(move || {
            let res = nestc::write_nestc_with_progress(
                &job,
                Some(&|done, total, label| {
                    let permille = ((done.saturating_mul(950)) / total.max(1)).min(950);
                    p_bg.store(permille, Ordering::Relaxed);
                    if let Ok(mut guard) = s_bg.lock() {
                        *guard = label.to_owned();
                    }
                    ctx_bg.request_repaint();
                }),
            );
            let outcome = match res {
                Ok(bytes) => {
                    if let Ok(mut guard) = s_bg.lock() {
                        *guard = "Writing file...".to_owned();
                    }
                    p_bg.store(960, Ordering::Relaxed);
                    ctx_bg.request_repaint();
                    match write_bytes_atomic(&path, &bytes) {
                        Ok(()) => {
                            p_bg.store(1000, Ordering::Relaxed);
                            SaveOutcome::Saved {
                                path,
                                path_display,
                                file_name: fname_bg,
                                saved_config,
                            }
                        }
                        Err(e) => SaveOutcome::Failed(format!("Save bed failed: {e}")),
                    }
                }
                Err(e) => SaveOutcome::Failed(format!("Save bed error: {e}")),
            };
            let _ = tx.send(outcome);
            ctx_bg.request_repaint();
        });

        self.save_hint = None;
        self.status = format!("Saving {file_name}...");
        self.save_task = Some(ActiveSaveTask {
            file_name,
            progress_permille,
            stage,
            rx,
        });
    }

    pub(crate) fn poll_save_task(&mut self, ctx: &egui::Context) {
        if let Some((_, _, at)) = &self.save_hint
            && at.elapsed() >= std::time::Duration::from_millis(2500)
        {
            self.save_hint = None;
        }
        let Some(task) = &self.save_task else {
            return;
        };
        ctx.request_repaint_after(std::time::Duration::from_millis(50));
        match task.rx.try_recv() {
            Ok(SaveOutcome::Saved {
                path,
                path_display,
                file_name,
                saved_config,
            }) => {
                self.save_task = None;
                self.record_recent_job(&path);
                self.current_bed_path = Some(path);
                self.last_saved_config = Some(saved_config);
                self.status = format!("Saved bed to {path_display}");
                self.save_hint = Some((format!("Saved {file_name}"), false, std::time::Instant::now()));
            }
            Ok(SaveOutcome::Failed(msg)) => {
                self.save_task = None;
                self.status = msg.clone();
                self.save_hint = Some((msg, true, std::time::Instant::now()));
            }
            Err(TryRecvError::Empty) => {}
            Err(TryRecvError::Disconnected) => {
                self.save_task = None;
            }
        }
    }

    pub(crate) fn default_save_filename(&self, ext: &str) -> String {
        format_job_save_filename(
            &today_yyyymmdd(),
            self.job.machine.name(),
            &self.job.material_id,
            ext,
        )
    }

    pub(crate) fn record_recent_job(&mut self, path: &Path) {
        self.recent_jobs.retain(|p| p != path);
        self.recent_jobs.insert(0, path.to_path_buf());
        self.recent_jobs.truncate(MAX_RECENT_JOBS);
        if let Some(dir) = nestcraft_data_dir() {
            let _ = save_recent_jobs_to_dir(&dir, &self.recent_jobs);
        }
    }

    pub(crate) fn apply_loaded_bed(&mut self, job: BuildJob, path_display: &str, source_path: Option<PathBuf>) {
        self.job = job;
        match source_path {
            Some(path) => {
                self.record_recent_job(&path);
                self.last_saved_config = Some(SavedBedConfig::from_job(&self.job));
                self.current_bed_path = Some(path);
            }
            None => {
                self.current_bed_path = None;
                self.last_saved_config = None;
            }
        }
        self.select_instances(&[]);
        self.euler_edit.clear();
        self.scene_cache = viewport::SceneCache::default();
        self.sync_z_warning_cache();
        self.drag_state = None;
        self.drag_zone = None;
        self.moving_target = None;
        self.clear_align_face_mode();
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.manifold_cache.clear();
        self.post_import_check_task = None;
        self.part_thumbs.clear();
        self.expanded_parts.clear();
        self.collision_cache.clear();
        self.collision_report = None;
        self.interlock_report = None;
        self.interlock_dirty = false;
        self.slice_dist.cache = None;
        self.slice_dist.dirty = false;
        self.scene_cache.thermal_colors = None;
        self.scene_cache.thermal_cloud = None;
        self.thermal_report = None;
        self.stair.report = None;
        self.camera = self.default_camera_for_job();
        self.mark_dirty();
        self.status = format!("Opened bed {path_display}");
    }

    pub(crate) fn start_import_files(&mut self, paths: Vec<PathBuf>, ctx: &egui::Context) {
        if paths.is_empty() {
            return;
        }
        let total = paths.len();
        let avail = std::thread::available_parallelism().map_or(4, |n| n.get());
        let workers = avail.min(total).clamp(1, 16);
        let inner_parallelism = (avail / workers).max(1);
        let progress = Arc::new(ParallelBatchProgress::new(
            total,
            workers,
            format!("Preparing import ({total} file(s))..."),
        ));
        let (tx, rx) = mpsc::channel();
        let ctx_bg = ctx.clone();
        self.load_task = Some(ActiveLoadTask {
            rx,
            progress: Arc::clone(&progress),
            completed: 0,
            total,
            imported_files: 0,
            imported_items: 0,
            below_zero_instances: Vec::new(),
            imported_for_check: Vec::new(),
            pushed_undo: false,
            errors: Vec::new(),
        });

        let paths = Arc::new(paths);
        let next_idx = Arc::new(AtomicUsize::new(0));

        for worker_id in 0..workers {
            let paths = Arc::clone(&paths);
            let next_idx = Arc::clone(&next_idx);
            let progress = Arc::clone(&progress);
            let tx = tx.clone();
            let ctx_bg = ctx_bg.clone();
            std::thread::spawn(move || loop {
                let item_idx = next_idx.fetch_add(1, Ordering::Relaxed);
                let Some(path) = paths.get(item_idx) else {
                    break;
                };
                let file_name = path
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or("file")
                    .to_owned();
                let outcome = load_single_file_outcome_with_progress(
                    path,
                    inner_parallelism,
                    &|file_frac, stage| {
                        progress.set_item_progress(worker_id, item_idx, file_frac, || stage);
                    },
                );
                progress.finish_item(worker_id, item_idx, format!("Finished {file_name}"));
                let _ = tx.send(outcome);
                ctx_bg.request_repaint();
            });
        }
    }

    /// Right-most X of the staging anchor (at least the right edge of the build bed)
    /// when the bed already has parts, or `None` when empty so the first import lands
    /// at its original coordinates.
    fn staging_max_x(&self) -> Option<f32> {
        let existing_max_x = self
            .job
            .instances
            .iter()
            .filter_map(|inst| {
                let proto = self.job.part(inst.part_id)?;
                Some(inst.mesh_world_bounds(&proto.mesh)[1][0])
            })
            .reduce(f32::max)?;
        let bed_max_x = self.job.bed_xy_bounds().1[0];
        Some(existing_max_x.max(bed_max_x))
    }

    /// Shift a freshly imported instance in X so it sits clear of all existing parts.
    fn place_in_staging(&mut self, iid: InstanceId, max_x: f32) {
        const STAGING_GAP_MM: f32 = 20.0;
        let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == iid) else {
            return;
        };
        let Some(proto) = self.job.parts.iter().find(|p| p.id == inst.part_id) else {
            return;
        };
        let min_x = inst.mesh_world_bounds(&proto.mesh)[0][0];
        let mut t = inst.translation();
        t[0] += max_x + STAGING_GAP_MM - min_x;
        inst.set_translation(t);
    }

    pub(crate) fn poll_load_task(&mut self, ctx: &egui::Context) {
        let Some(mut task) = self.load_task.take() else {
            return;
        };
        let mut disconnected = false;
        let mut opened_bed = false;
        let mut last_imported_id = None;
        let mut any_imported = false;
        loop {
            match task.rx.try_recv() {
                Ok(outcome) => {
                    task.completed = task.completed.saturating_add(1).min(task.total);
                    match outcome {
                        BackgroundLoadOutcome::Imported { name, kind } => {
                            if !task.pushed_undo {
                                self.push_undo();
                                task.pushed_undo = true;
                            }
                            task.imported_files += 1;
                            match kind {
                                ImportedKind::Stl(mesh, shared_tris) => {
                                    let part_name = name.clone();
                                    let mesh_for_check = Arc::clone(&mesh);
                                    let (pid, created) = self.job.add_or_reuse_part(name, mesh);
                                    if created || !self.scene_cache.parts.contains_key(&pid) {
                                        self.scene_cache.parts.insert(pid, shared_tris);
                                    }
                                    let staging_x = self.staging_max_x();
                                    if let Ok(iid) = self.job.add_instance(pid, IDENTITY_TRANSFORM) {
                                        if let Some(max_x) = staging_x {
                                            self.place_in_staging(iid, max_x);
                                        }
                                        if let Some(min_z) = self.job.instance_min_z(iid)
                                            && min_z < -1e-4
                                        {
                                            task.below_zero_instances.push((iid, min_z));
                                        }
                                        task.imported_for_check.push((
                                            iid,
                                            pid,
                                            part_name,
                                            mesh_for_check,
                                            IDENTITY_TRANSFORM,
                                        ));
                                        last_imported_id = Some(iid);
                                        task.imported_items += 1;
                                        any_imported = true;
                                    }
                                }
                                ImportedKind::ThreeMf(items) => {
                                    let staging_dx = self.staging_max_x().and_then(|max_x| {
                                        let batch_min_x = items
                                            .iter()
                                            .map(|(item, _)| {
                                                item.mesh.world_bounds(&item.transform)[0][0]
                                            })
                                            .reduce(f32::min)?;
                                        Some(max_x + 20.0 - batch_min_x)
                                    });
                                    for (item, shared_tris) in items {
                                        let part_name = item.name.clone();
                                        let mesh_for_check = Arc::clone(&item.mesh);
                                        let (pid, created) = self.job.add_or_reuse_part(item.name, item.mesh);
                                        if created || !self.scene_cache.parts.contains_key(&pid) {
                                            self.scene_cache.parts.insert(pid, shared_tris);
                                        }
                                        let mut tf = item.transform;
                                        if let Some(dx) = staging_dx {
                                            tf[0][3] += dx;
                                        }
                                        if let Ok(iid) = self.job.add_instance(pid, tf) {
                                            if let Some(min_z) = self.job.instance_min_z(iid)
                                                && min_z < -1e-4
                                            {
                                                task.below_zero_instances.push((iid, min_z));
                                            }
                                            task.imported_for_check.push((
                                                iid,
                                                pid,
                                                part_name,
                                                mesh_for_check,
                                                tf,
                                            ));
                                            last_imported_id = Some(iid);
                                            task.imported_items += 1;
                                            any_imported = true;
                                        }
                                    }
                                }
                            }
                        }
                        BackgroundLoadOutcome::OpenedBed {
                            job,
                            path,
                            path_display,
                        } => {
                            self.apply_loaded_bed(*job, &path_display, path);
                            opened_bed = true;
                        }
                        BackgroundLoadOutcome::Failed(err) => {
                            task.errors.push(err);
                        }
                    }
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    disconnected = true;
                    break;
                }
            }
        }
        if let Some(iid) = last_imported_id {
            self.select_instance(Some(iid));
        } else if any_imported {
            self.mark_dirty();
        }

        if disconnected || task.completed >= task.total {
            if !opened_bed {
                if !task.below_zero_instances.is_empty() {
                    self.below_zero_import_dialog.extend(task.below_zero_instances);
                }
                if !task.imported_for_check.is_empty() {
                    self.start_post_import_checks(task.imported_for_check, ctx);
                }
                if task.imported_items > 0 {
                    self.status = if task.errors.is_empty() {
                        format!("Imported {} item(s) from {} file(s)", task.imported_items, task.imported_files)
                    } else {
                        format!(
                            "Imported {} item(s) from {} file(s); {} failed ({})",
                            task.imported_items,
                            task.imported_files,
                            task.errors.len(),
                            task.errors[0]
                        )
                    };
                } else if let Some(first_err) = task.errors.first() {
                    self.status = first_err.clone();
                }
            }
            self.load_task = None;
        } else {
            ctx.request_repaint_after(std::time::Duration::from_millis(50));
            self.load_task = Some(task);
        }
    }

    /// Run manifold analysis and fast thin-wall screening in a non-blocking
    /// background pass after imported parts are already visible in the viewport.
    pub(crate) fn start_post_import_checks(
        &mut self,
        items: Vec<PostImportCheckItem>,
        ctx: &egui::Context,
    ) {
        if items.is_empty() {
            return;
        }
        let already_cached: HashSet<PartId> = self.manifold_cache.keys().copied().collect();
        let (tx, rx) = mpsc::channel();
        let ctx_bg = ctx.clone();
        self.post_import_check_task = Some(ActivePostImportCheckTask { rx });

        std::thread::spawn(move || {
            // 1. Deduplicate manifold analysis per unique uncached PartId.
            let mut seen_manifold: HashSet<PartId> = already_cached;
            let mut unique_for_manifold: Vec<(PartId, Arc<TriMesh>)> = Vec::new();
            for (_, pid, _, mesh, _) in &items {
                if seen_manifold.insert(*pid) {
                    unique_for_manifold.push((*pid, Arc::clone(mesh)));
                }
            }
            for (pid, mesh) in unique_for_manifold {
                let report = manifold::analyze_mesh(&mesh);
                let _ = tx.send(PostImportCheckMsg::Manifold(pid, report));
                ctx_bg.request_repaint();
            }

            // 2. Deduplicate thin-wall screening per (PartId, quantized scale)
            //    so instanced parts only build a BVH and raycast once.
            let mut thin_cache: HashMap<(PartId, i32), Option<f32>> = HashMap::new();
            for (iid, pid, part_name, mesh, tf) in items {
                let sx = (tf[0][0] * tf[0][0] + tf[1][0] * tf[1][0] + tf[2][0] * tf[2][0]).sqrt();
                let sy = (tf[0][1] * tf[0][1] + tf[1][1] * tf[1][1] + tf[2][1] * tf[2][1]).sqrt();
                let sz = (tf[0][2] * tf[0][2] + tf[1][2] * tf[1][2] + tf[2][2] * tf[2][2]).sqrt();
                let scale_key = (((sx + sy + sz) / 3.0) * 1000.0).round() as i32;
                let thin_mm = *thin_cache.entry((pid, scale_key)).or_insert_with(|| {
                    nestcraft_core::measure::detect_thin_walls_below(
                        &mesh,
                        &tf,
                        nestcraft_core::measure::IMPORT_THIN_WALL_THRESHOLD_MM,
                    )
                });
                if let Some(min_mm) = thin_mm {
                    let _ = tx.send(PostImportCheckMsg::ThinWall(iid, part_name, min_mm));
                    ctx_bg.request_repaint();
                }
            }

            let _ = tx.send(PostImportCheckMsg::Done);
            ctx_bg.request_repaint();
        });
    }

    pub(crate) fn poll_post_import_checks(&mut self, ctx: &egui::Context) {
        if let Some(since) = self.thin_wall_warning_since
            && since.elapsed() >= THIN_WALL_WARNING_TTL
        {
            self.thin_wall_warnings.clear();
            self.thin_wall_warning_since = None;
        }
        let Some(task) = self.post_import_check_task.take() else {
            return;
        };
        let mut finished = false;
        loop {
            match task.rx.try_recv() {
                Ok(PostImportCheckMsg::Manifold(pid, report)) => {
                    if self.job.part(pid).is_some() {
                        self.manifold_cache.entry(pid).or_insert(report);
                    }
                }
                Ok(PostImportCheckMsg::ThinWall(iid, name, min_mm)) => {
                    if self.job.instances.iter().any(|i| i.id == iid)
                        && !self.thin_wall_warnings.iter().any(|(id, _, _)| *id == iid)
                    {
                        self.thin_wall_warnings.push((iid, name, min_mm));
                        self.thin_wall_warning_since = Some(std::time::Instant::now());
                    }
                }
                Ok(PostImportCheckMsg::Done) | Err(TryRecvError::Disconnected) => {
                    finished = true;
                    break;
                }
                Err(TryRecvError::Empty) => break,
            }
        }
        if !finished {
            ctx.request_repaint_after(std::time::Duration::from_millis(50));
            self.post_import_check_task = Some(task);
        }
    }

    /// Exact BVH hard-collision gate for STL job export.
    ///
    /// Returns `Err((message, colliding_ids))` if any exported visible parts on the build bed
    /// collide on exact mesh-to-mesh BVH intersection or containment.
    pub(crate) fn check_export_stl_bed_collisions(
        &self,
    ) -> Result<(), (String, HashSet<InstanceId>)> {
        let subset = self.export_stl.selected_only.then_some(&self.selected_set);
        let pairs = nestcraft_core::collision::detect_exact_bvh_bed_collisions(&self.job, subset);
        if pairs.is_empty() {
            return Ok(());
        }
        let mut colliding_ids = HashSet::with_capacity(pairs.len() * 2);
        let label_for = |id: InstanceId| -> String {
            self.job
                .instances
                .iter()
                .find(|inst| inst.id == id)
                .and_then(|inst| self.job.part(inst.part_id))
                .map_or_else(
                    || format!("#{}", id.0),
                    |proto| format!("{} #{}", proto.name, id.0),
                )
        };
        let mut preview = Vec::with_capacity(pairs.len().min(4));
        for (idx, pair) in pairs.iter().enumerate() {
            colliding_ids.insert(pair.a);
            colliding_ids.insert(pair.b);
            if idx < 4 {
                preview.push(format!("{} <-> {}", label_for(pair.a), label_for(pair.b)));
            }
        }
        let extra = if pairs.len() > 4 {
            format!(" (+{} more)", pairs.len() - 4)
        } else {
            String::new()
        };
        let msg = format!(
            "STL export blocked: {} colliding part pair(s) on bed (exact BVH): {}{}",
            pairs.len(),
            preview.join(", "),
            extra
        );
        Err((msg, colliding_ids))
    }

    /// Safe export filter: selected parts, or visible parts that touch the machine envelope
    /// (staging-area / off-bed parts are never exported implicitly).
    pub(crate) fn export_instance_included(&self, inst: &nestcraft_core::model::PartInstance, selected_only: bool) -> bool {
        if selected_only {
            return self.selected_set.contains(&inst.id);
        }
        if !self.job.is_instance_visible(inst) {
            return false;
        }
        self.job
            .part(inst.part_id)
            .is_some_and(|p| self.job.bounds_overlap_machine(inst.mesh_world_bounds(&p.mesh)))
    }

    #[cfg(test)]
    pub(crate) fn export_individual_stls(&self, dir: &Path) -> Result<usize, String> {
        self.check_export_stl_bed_collisions()
            .map_err(|(msg, _)| msg)?;
        self.export_individual_stls_verified(dir)
    }

    #[cfg(test)]
    pub(crate) fn export_individual_stls_verified(&self, dir: &Path) -> Result<usize, String> {
        let instances: Vec<&nestcraft_core::model::PartInstance> = self
            .job
            .instances
            .iter()
            .filter(|inst| {
                self.export_instance_included(inst, self.export_stl.selected_only)
            })
            .collect();
        if instances.is_empty() {
            return Err("No matching parts to export".to_owned());
        }
        std::fs::create_dir_all(dir).map_err(|e| format!("Failed to create {}: {e}", dir.display()))?;
        let mut used_names: HashSet<String> = HashSet::new();
        let mut count = 0usize;
        for inst in instances {
            let Some(proto) = self.job.part(inst.part_id) else {
                continue;
            };
            let mut stem = format_export_stl_stem(
                &self.export_stl.prefix,
                &proto.name,
                inst.id.0,
                self.export_stl.include_id,
                &self.export_stl.suffix,
            );
            if !used_names.insert(stem.to_ascii_lowercase()) {
                let mut n = 2usize;
                loop {
                    let candidate = format!("{stem}_{n}");
                    if used_names.insert(candidate.to_ascii_lowercase()) {
                        stem = candidate;
                        break;
                    }
                    n += 1;
                }
            }
            let tf = self.export_stl.apply_transform.then_some(&inst.transform);
            let bytes = stl::write_binary_stl(&proto.mesh, tf).map_err(|e| format!("STL write error: {e}"))?;
            let out_path = dir.join(format!("{stem}.stl"));
            std::fs::write(&out_path, bytes)
                .map_err(|e| format!("Failed to write {}: {e}", out_path.display()))?;
            count += 1;
        }
        Ok(count)
    }

    /// Launch asynchronous multi-file STL export with two-tier (Global + Per-File) progress reporting.
    pub(crate) fn start_export_individual_stls(
        &mut self,
        dir: PathBuf,
        ctx: &egui::Context,
    ) -> Result<(), String> {
        let mut plan: Vec<(
            Arc<nestcraft_core::model::TriMesh>,
            Option<nestcraft_core::model::Transform3x4>,
            String,
        )> = Vec::new();
        let mut used_names: HashSet<String> = HashSet::new();
        for inst in &self.job.instances {
            if !self.export_instance_included(inst, self.export_stl.selected_only) {
                continue;
            }
            let Some(proto) = self.job.part(inst.part_id) else {
                continue;
            };
            let mut stem = format_export_stl_stem(
                &self.export_stl.prefix,
                &proto.name,
                inst.id.0,
                self.export_stl.include_id,
                &self.export_stl.suffix,
            );
            if !used_names.insert(stem.to_ascii_lowercase()) {
                let mut n = 2usize;
                loop {
                    let candidate = format!("{stem}_{n}");
                    if used_names.insert(candidate.to_ascii_lowercase()) {
                        stem = candidate;
                        break;
                    }
                    n += 1;
                }
            }
            let tf = self.export_stl.apply_transform.then_some(inst.transform);
            plan.push((Arc::clone(&proto.mesh), tf, stem));
        }
        if plan.is_empty() {
            return Err("No matching parts to export".to_owned());
        }
        let total = plan.len();
        if let Err(e) = std::fs::create_dir_all(&dir) {
            return Err(format!("Failed to create {}: {e}", dir.display()));
        }
        let workers = std::thread::available_parallelism()
            .map_or(4, |n| n.get())
            .min(total)
            .clamp(1, 16);
        let progress = Arc::new(ParallelBatchProgress::new(
            total,
            workers,
            format!("Preparing export ({total} file(s))..."),
        ));
        let (tx, rx) = mpsc::channel();
        let ctx_bg = ctx.clone();
        let dir_bg = Arc::new(dir.clone());
        self.export_stl_task = Some(ActiveExportStlTask {
            rx,
            progress: Arc::clone(&progress),
            dir,
        });

        let plan = Arc::new(plan);
        let next_idx = Arc::new(AtomicUsize::new(0));
        let abort = Arc::new(AtomicBool::new(false));
        let remaining_workers = Arc::new(AtomicUsize::new(workers));

        for worker_id in 0..workers {
            let plan = Arc::clone(&plan);
            let next_idx = Arc::clone(&next_idx);
            let abort = Arc::clone(&abort);
            let remaining_workers = Arc::clone(&remaining_workers);
            let progress = Arc::clone(&progress);
            let dir_bg = Arc::clone(&dir_bg);
            let tx = tx.clone();
            let ctx_bg = ctx_bg.clone();
            std::thread::spawn(move || {
                loop {
                    if abort.load(Ordering::Acquire) {
                        break;
                    }
                    let item_idx = next_idx.fetch_add(1, Ordering::Relaxed);
                    let Some((mesh, tf, stem)) = plan.get(item_idx) else {
                        break;
                    };
                    let file_name = format!("{stem}.stl");
                    progress.set_item_progress(worker_id, item_idx, 0.20, || {
                        format!("Encoding {file_name}...")
                    });
                    let bytes = match stl::write_binary_stl(mesh, tf.as_ref()) {
                        Ok(b) => b,
                        Err(e) => {
                            if !abort.swap(true, Ordering::AcqRel) {
                                let _ = tx.send(Err(format!("STL write error ({file_name}): {e}")));
                                ctx_bg.request_repaint();
                            }
                            break;
                        }
                    };
                    if abort.load(Ordering::Acquire) {
                        break;
                    }
                    progress.set_item_progress(worker_id, item_idx, 0.75, || {
                        format!("Writing {file_name}...")
                    });
                    let out_path = dir_bg.join(&file_name);
                    if let Err(e) = std::fs::write(&out_path, bytes) {
                        if !abort.swap(true, Ordering::AcqRel) {
                            let _ = tx.send(Err(format!("Failed to write {}: {e}", out_path.display())));
                            ctx_bg.request_repaint();
                        }
                        break;
                    }
                    progress.finish_item(worker_id, item_idx, format!("Exported {file_name}"));
                    ctx_bg.request_repaint();
                }
                if remaining_workers.fetch_sub(1, Ordering::AcqRel) == 1 && !abort.load(Ordering::Acquire) {
                    let _ = tx.send(Ok(total));
                    ctx_bg.request_repaint();
                }
            });
        }
        Ok(())
    }

    pub(crate) fn poll_export_stl_task(&mut self, ctx: &egui::Context) {
        let Some(task) = self.export_stl_task.take() else {
            return;
        };
        let mut finished: Option<Result<usize, String>> = None;
        let mut disconnected = false;
        loop {
            match task.rx.try_recv() {
                Ok(res) => {
                    finished = Some(res);
                    break;
                }
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => {
                    disconnected = true;
                    break;
                }
            }
        }
        if let Some(res) = finished {
            match res {
                Ok(n) => {
                    let msg = format!("Exported {n} STL file(s) to {}", task.dir.display());
                    self.status = msg.clone();
                    self.save_hint = Some((msg, false, std::time::Instant::now()));
                }
                Err(e) => {
                    self.status = e.clone();
                    self.save_hint = Some((e, true, std::time::Instant::now()));
                }
            }
            ctx.request_repaint();
        } else if !disconnected {
            self.export_stl_task = Some(task);
            ctx.request_repaint_after(std::time::Duration::from_millis(32));
        }
    }

    pub(crate) fn clear_no_build_zone(&mut self) {
        self.job.no_build_zone = None;
        if let Some(dir) = no_build_zone_dir_for_slot(self.active_machine_slot) {
            let _ = std::fs::remove_file(dir.join("zone.stl"));
            let _ = std::fs::remove_file(dir.join("config.json"));
        }
        self.mark_dirty();
        self.status = "Cleared No-Build Zone".to_owned();
    }

    pub(crate) fn handle_dropped_files(&mut self, ctx: &egui::Context) {
        let dropped = ctx.input_mut(|i| std::mem::take(&mut i.raw.dropped_files));
        if dropped.is_empty() || self.is_nest3d_running() {
            return;
        }
        let paths: Vec<std::path::PathBuf> = dropped
            .into_iter()
            .map(|f| f.path().to_path_buf())
            .filter(|p| !p.as_os_str().is_empty())
            .collect();
        if !paths.is_empty() {
            self.start_import_files(paths, ctx);
        }
    }


    pub(crate) fn export_threemf_file(&mut self, path: &Path) {
        let selected_only = !self.selected_set.is_empty();
        let ids: HashSet<InstanceId> = self
            .job
            .instances
            .iter()
            .filter(|i| self.export_instance_included(i, selected_only))
            .map(|i| i.id)
            .collect();
        if ids.is_empty() {
            self.status = "No selected or on-bed parts to export".to_owned();
            return;
        }
        match threemf::write_threemf_subset(&self.job, Some(&ids)) {
            Ok(bytes) => match std::fs::write(path, bytes) {
                Ok(()) => self.status = format!("Exported {} part(s) ({}) to {}", ids.len(), if selected_only { "selected" } else { "inside machine" }, path.display()),
                Err(e) => self.status = format!("Write error: {e}"),
            },
            Err(e) => self.status = format!("3MF export error: {e}"),
        }
    }

    pub(crate) fn start_moving_layer(&mut self, target: viewport::DragExclude) {
        let tokens = Tokens::get();
        let scene = viewport::build_moving_scene(&self.job, &self.selected_set, &tokens, &mut self.scene_cache, &target);
        if let Ok(mut guard) = self.moving_slot.lock() {
            *guard = Some(scene);
        }
        self.moving_key = self.moving_key.wrapping_add(1).max(1);
        self.moving_target = Some(target);
        self.scene_dirty = true;
    }

    pub(crate) fn current_moving_layer(&self) -> Option<MovingLayer> {
        let target = self.moving_target.as_ref()?;
        if matches!(target, viewport::DragExclude::Instances(_))
            && let Some(rd) = &self.rotate_drag
        {
            return Some(MovingLayer {
                key: self.moving_key,
                slot: self.moving_slot.clone(),
                transform: rotation_matrix_4x4_col_major(rd.pivot, world_axis(rd.axis), rd.angle_rad),
            });
        }
        let delta = match target {
            viewport::DragExclude::Instances(_) => {
                let ds = self.drag_state.as_ref()?;
                let (_, start_tr) = ds.instances.iter().find(|(id, _)| *id == ds.anchor_id)?;
                let inst = self.job.instances.iter().find(|i| i.id == ds.anchor_id)?;
                let cur = inst.translation();
                [cur[0] - start_tr[0], cur[1] - start_tr[1], cur[2] - start_tr[2]]
            }
            viewport::DragExclude::NoBuildZone => {
                let dz = self.drag_zone?;
                let zone = self.job.no_build_zone.as_ref()?;
                [
                    zone.position[0] - dz.start_position[0],
                    zone.position[1] - dz.start_position[1],
                    zone.position[2] - dz.start_position[2],
                ]
            }
        };
        Some(MovingLayer {
            key: self.moving_key,
            slot: self.moving_slot.clone(),
            transform: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [delta[0], delta[1], delta[2], 1.0],
            ],
        })
    }

    pub(crate) fn sync_scene_if_dirty(&mut self) {
        if !self.scene_dirty {
            return;
        }
        if let Some(viewport::DragExclude::Instances(ids)) = &self.moving_target
            && !ids.iter().any(|id| self.job.instances.iter().any(|i| i.id == *id))
        {
            self.moving_target = None;
            self.drag_state = None;
        }
        let tokens = Tokens::get();
        let scene = if let Some(insp) = &self.error_inspect
            && let Some(proto) = self.job.part(insp.part_id)
        {
            viewport::build_mesh_error_scene(
                proto,
                insp.transform,
                &insp.errors,
                &tokens,
                &mut self.scene_cache,
                insp.xray_edges,
            )
        } else if (self.edit_mesh_ui.open || self.move_face_ui.open)
            && let Some(active_iid) = if self.edit_mesh_ui.open {
                self.edit_mesh_ui.target_instance_id
            } else {
                self.move_face_ui.target_instance_id
            }
            && let Some(inst) = self.job.instances.iter().find(|i| i.id == active_iid).cloned()
            && let Some(proto) = self.job.part(inst.part_id).cloned()
        {
            viewport::build_edit_mesh_studio_scene(
                &proto,
                inst.transform,
                inst.color,
                &tokens,
                &mut self.scene_cache,
            )
        } else if self.label_ui.open
            && let Some((active_iid, batch_idx)) = self.label_ui.active_target()
            && let Some(inst) = self.job.instances.iter().find(|i| i.id == active_iid).cloned()
            && let Some(proto) = self.job.part(inst.part_id).cloned()
        {
            let (font_bytes_owned, font_index) = {
                let (bytes, idx) = self.label_ui.active_font_bytes();
                (bytes.map(|b| b.to_vec()), idx)
            };
            let cfg = self.label_ui.build_config(font_index);
            let preview_mesh = if self.label_ui.show_preview {
                let resolved = cfg.template.resolve(batch_idx, &proto.name, active_iid);
                nestcraft_core::label::build_label_preview_mesh_world(
                    &self.job,
                    active_iid,
                    &resolved,
                    &cfg,
                    font_bytes_owned.as_deref(),
                )
            } else {
                None
            };
            let is_subtract = matches!(
                cfg.operation,
                nestcraft_core::label::LabelOperation::Subtract
            );
            viewport::build_label_studio_scene(
                &proto,
                inst.transform,
                inst.color,
                preview_mesh.as_ref(),
                is_subtract,
                &tokens,
                &mut self.scene_cache,
            )
        } else if self.sprue_ui.open
            && let Some(target_id) = self.sprue_ui.target_instance_id
            && let Some(inst) = self.job.instances.iter().find(|i| i.id == target_id).cloned()
            && let Some(proto) = self.job.part(inst.part_id).cloned()
        {
            let show_full_cluster = self.sprue_ui.view_mode_idx == 1;
            let single_preview = if self.sprue_ui.show_preview && !show_full_cluster {
                let mut cfg = self.sprue_ui.build_config();
                cfg.copies = 1;
                cfg.connect_spine = false;
                nestcraft_core::sprue::compute_sprue_preview(
                    &self.job,
                    target_id,
                    &cfg,
                    Some(solidcraft_look::fonts::PLEX_SANS),
                )
                .ok()
            } else {
                None
            };
            if self.sprue_ui.show_preview && show_full_cluster {
                self.ensure_sprue_preview();
            }
            let preview_ref = if !self.sprue_ui.show_preview {
                None
            } else if show_full_cluster {
                self.sprue_ui.cached_preview.as_ref()
            } else {
                single_preview.as_ref()
            };
            viewport::build_sprue_studio_scene(
                &proto,
                inst.transform,
                inst.color,
                preview_ref,
                show_full_cluster,
                &tokens,
                &mut self.scene_cache,
            )
        } else if self.hanger_ui.open
            && let Some(target_id) = self.hanger_ui.target_instance_id
            && let Some(inst) = self.job.instances.iter().find(|i| i.id == target_id).cloned()
            && let Some(proto) = self.job.part(inst.part_id).cloned()
        {
            if self.hanger_ui.show_preview {
                self.ensure_hanger_preview();
            }
            let preview_ref = self
                .hanger_ui
                .show_preview
                .then_some(self.hanger_ui.cached_preview.as_ref())
                .flatten();
            viewport::build_hanger_studio_scene(
                &proto,
                inst.transform,
                inst.color,
                preview_ref,
                &tokens,
                &mut self.scene_cache,
            )
        } else if self.measure_ui.open {
            viewport::build_measure_studio_scene(
                &self.job,
                &self.measure_ui,
                &tokens,
                &mut self.scene_cache,
            )
        } else {
            viewport::build_gpu_scene_with_exclude(
                &self.job,
                &self.selected_set,
                &tokens,
                &mut self.scene_cache,
                self.moving_target.as_ref(),
            )
        };
        if let Ok(mut guard) = self.scene_slot.lock() {
            *guard = Some(scene);
        }
        self.scene_key = self.scene_key.wrapping_add(1).max(1);
        self.scene_dirty = false;
    }


    pub(crate) fn reset_below_zero_imported_parts(&mut self) {
        let items = std::mem::take(&mut self.below_zero_import_dialog);
        if items.is_empty() {
            return;
        }
        self.push_undo();
        let mut adjusted = 0usize;
        for (id, _) in items {
            if self.job.reset_instance_z_to_zero(id) {
                adjusted += 1;
            }
        }
        if adjusted > 0 {
            self.mark_dirty();
            self.status = format!("Reset Z = 0 (kept XY) for {adjusted} imported part(s)");
        }
    }

}

pub(crate) fn civil_from_days(days_since_epoch: i64) -> (i64, u32, u32) {
    let z = days_since_epoch + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = y + i64::from(m <= 2);
    (year, m as u32, d as u32)
}

pub(crate) fn today_yyyymmdd() -> String {
    yyyymmdd_from_system_time(std::time::SystemTime::now())
}

pub(crate) fn yyyymmdd_from_system_time(t: std::time::SystemTime) -> String {
    let secs = t
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    let days = (secs / 86_400) as i64;
    let (year, month, day) = civil_from_days(days);
    format!("{year:04}{month:02}{day:02}")
}

/// Extract a leading `YYYYMMDD` or `YYYY-MM-DD` date prefix from a `.nestc` filename, if present.
pub(crate) fn yyyymmdd_from_filename(path: &Path) -> Option<String> {
    let stem = path.file_stem()?.to_str()?;
    let bytes = stem.as_bytes();
    if bytes.len() >= 8 && bytes[..8].iter().all(u8::is_ascii_digit) {
        let month: u32 = stem[4..6].parse().ok()?;
        let day: u32 = stem[6..8].parse().ok()?;
        if (1..=12).contains(&month) && (1..=31).contains(&day) {
            return Some(stem[..8].to_owned());
        }
    }
    if bytes.len() >= 10
        && bytes[4] == b'-'
        && bytes[7] == b'-'
        && bytes[..4].iter().all(u8::is_ascii_digit)
        && bytes[5..7].iter().all(u8::is_ascii_digit)
        && bytes[8..10].iter().all(u8::is_ascii_digit)
    {
        let month: u32 = stem[5..7].parse().ok()?;
        let day: u32 = stem[8..10].parse().ok()?;
        if (1..=12).contains(&month) && (1..=31).contains(&day) {
            return Some(format!("{}{}{}", &stem[..4], &stem[5..7], &stem[8..10]));
        }
    }
    None
}

fn sanitize_slug(s: &str, fallback: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut prev_underscore = false;
    for ch in s.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
            prev_underscore = false;
        } else if !out.is_empty() && !prev_underscore {
            out.push('_');
            prev_underscore = true;
        }
    }
    while out.ends_with('_') {
        out.pop();
    }
    if out.is_empty() {
        fallback.to_owned()
    } else {
        out
    }
}

fn short_bed_slug(machine_name: &str) -> String {
    let lower = machine_name.to_ascii_lowercase();
    if lower.contains("ht403") {
        "ht403".to_owned()
    } else if lower.contains("ss403") {
        "ss403".to_owned()
    } else if lower.contains("velocis") {
        "p110v".to_owned()
    } else if lower.contains("p100") {
        "p100".to_owned()
    } else if lower.contains("p110") || lower.contains("formiga") {
        "p110".to_owned()
    } else {
        sanitize_slug(machine_name, "bed")
    }
}

fn short_material_slug(material_id: &str) -> String {
    match material_id.trim().to_ascii_lowercase().as_str() {
        "pa2200" => "2200".to_owned(),
        "fs3300" => "3300".to_owned(),
        "pa2210fr" => "2210fr".to_owned(),
        "fs3401gb" => "3401gb".to_owned(),
        "pbt01" => "pbt01".to_owned(),
        "pa3200gb" => "3200gb".to_owned(),
        _ => sanitize_slug(material_id, "mat"),
    }
}

pub(crate) fn format_job_save_filename(
    date_yyyymmdd: &str,
    machine_name: &str,
    material_id: &str,
    ext: &str,
) -> String {
    let bed = short_bed_slug(machine_name);
    let mat = short_material_slug(material_id);
    format!("{date_yyyymmdd}_{bed}_{mat}.{ext}")
}

pub(crate) fn world_axis(axis: usize) -> [f32; 3] {
    match axis {
        0 => [1.0, 0.0, 0.0],
        1 => [0.0, 1.0, 0.0],
        _ => [0.0, 0.0, 1.0],
    }
}

fn rodrigues_3x3(axis: [f32; 3], angle_rad: f32) -> Option<[[f32; 3]; 3]> {
    let len = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
    if len < 1e-6 || angle_rad.abs() < 1e-6 {
        return None;
    }
    let (ux, uy, uz) = (axis[0] / len, axis[1] / len, axis[2] / len);
    let (s, c) = angle_rad.sin_cos();
    let t = 1.0 - c;
    Some([
        [t * ux * ux + c, t * ux * uy - s * uz, t * ux * uz + s * uy],
        [t * ux * uy + s * uz, t * uy * uy + c, t * uy * uz - s * ux],
        [t * ux * uz - s * uy, t * uy * uz + s * ux, t * uz * uz + c],
    ])
}

pub(crate) fn rotation_matrix_4x4_col_major(pivot: [f32; 3], axis: [f32; 3], angle_rad: f32) -> [[f32; 4]; 4] {
    let Some(r) = rodrigues_3x3(axis, angle_rad) else {
        return [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
    };
    let tx = pivot[0] - (r[0][0] * pivot[0] + r[0][1] * pivot[1] + r[0][2] * pivot[2]);
    let ty = pivot[1] - (r[1][0] * pivot[0] + r[1][1] * pivot[1] + r[1][2] * pivot[2]);
    let tz = pivot[2] - (r[2][0] * pivot[0] + r[2][1] * pivot[1] + r[2][2] * pivot[2]);
    [
        [r[0][0], r[1][0], r[2][0], 0.0],
        [r[0][1], r[1][1], r[2][1], 0.0],
        [r[0][2], r[1][2], r[2][2], 0.0],
        [tx, ty, tz, 1.0],
    ]
}

pub(crate) fn rotate_transform_around_pivot(
    orig: [[f32; 4]; 3],
    pivot: [f32; 3],
    axis: [f32; 3],
    angle_rad: f32,
) -> [[f32; 4]; 3] {
    let Some(r) = rodrigues_3x3(axis, angle_rad) else {
        return orig;
    };
    let mut out = [[0.0; 4]; 3];
    for row in 0..3 {
        for col in 0..3 {
            out[row][col] = r[row][0] * orig[0][col] + r[row][1] * orig[1][col] + r[row][2] * orig[2][col];
        }
        let dx = orig[0][3] - pivot[0];
        let dy = orig[1][3] - pivot[1];
        let dz = orig[2][3] - pivot[2];
        out[row][3] = pivot[row] + r[row][0] * dx + r[row][1] * dy + r[row][2] * dz;
    }
    out
}

