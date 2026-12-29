//! Dialog, drag, undo, and background task state types for NestCraft.

#[allow(unused_imports)]
use super::*;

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
    SlaAnalysis(nestcraft_core::sla_analysis::SlaAnalysisReport),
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
    ReduceMeshReady {
        results: Vec<crate::ui_modals::reduce_mesh::ReduceMeshOutput>,
        source_ids: Vec<InstanceId>,
        keep_originals: bool,
    },
    ReduceMeshFailed(String),
}

pub(crate) struct BackgroundCalcTask {
    pub(crate) title: String,
    pub(crate) show_progress: bool,
    pub(crate) completed: Arc<AtomicUsize>,
    pub(crate) total: Arc<AtomicUsize>,
    pub(crate) stage: Arc<Mutex<String>>,
    pub(crate) started_at: std::time::Instant,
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

#[derive(Default)]
pub(crate) struct RenamePartDialogState {
    pub(crate) open: bool,
    pub(crate) part_id: Option<PartId>,
    pub(crate) name: String,
    pub(crate) request_focus: bool,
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

/// SLA printability analysis sidebar & automatic overlay state.
pub(crate) struct SlaAnalysisPanelState {
    pub(crate) open: bool,
    pub(crate) config: nestcraft_core::sla_analysis::SlaAnalysisConfig,
    pub(crate) show_cavities: bool,
    pub(crate) show_overhangs: bool,
    pub(crate) show_shadow: bool,
    pub(crate) badges_dismissed: bool,
    pub(crate) report: Option<nestcraft_core::sla_analysis::SlaAnalysisReport>,
    pub(crate) dirty: bool,
    pub(crate) dirty_since: Option<std::time::Instant>,
}

impl Default for SlaAnalysisPanelState {
    fn default() -> Self {
        Self {
            open: false,
            config: nestcraft_core::sla_analysis::SlaAnalysisConfig::default(),
            show_cavities: true,
            show_overhangs: true,
            show_shadow: true,
            badges_dismissed: false,
            report: None,
            dirty: false,
            dirty_since: None,
        }
    }
}

/// Dialog state for logging completed print durations to train the online RL time estimator.
pub(crate) struct LogActualTimeDialogState {
    pub(crate) open: bool,
    pub(crate) actual_hours_int: u32,
    pub(crate) actual_minutes_int: u32,
    pub(crate) job_label: String,
    pub(crate) use_rl_in_report: bool,
    pub(crate) last_update: Option<nestcraft_core::time_model::TimeUpdateSummary>,
    pub(crate) error_msg: Option<String>,
}

impl Default for LogActualTimeDialogState {
    fn default() -> Self {
        Self {
            open: false,
            actual_hours_int: 4,
            actual_minutes_int: 0,
            job_label: String::new(),
            use_rl_in_report: true,
            last_update: None,
            error_msg: None,
        }
    }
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


/// Active isolated mesh-error inspection state in the 3D viewport.
#[derive(Clone)]
pub(crate) struct MeshErrorInspection {
    pub(crate) part_id: PartId,
    pub(crate) transform: nestcraft_core::model::Transform3x4,
    pub(crate) errors: manifold::MeshErrors,
    pub(crate) xray_edges: bool,
}

/// Top-level ribbon tabs for NestCraft's SolidCraft-style shell.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub(crate) enum NestCraftRibbonTab {
    #[default]
    Edit,
    Nest,
    Prepare,
    Analyze,
    Shop,
}

impl NestCraftRibbonTab {
    pub(crate) const SLS_TABS: &'static [Self] = &[
        Self::Edit,
        Self::Nest,
        Self::Prepare,
        Self::Analyze,
        Self::Shop,
    ];
    pub(crate) const SLA_TABS: &'static [Self] = &[
        Self::Edit,
        Self::Nest,
        Self::Analyze,
        Self::Shop,
    ];

    pub(crate) fn visible_for(studio: nestcraft_core::studio::ProcessStudio) -> &'static [Self] {
        match studio {
            nestcraft_core::studio::ProcessStudio::Sls => Self::SLS_TABS,
            nestcraft_core::studio::ProcessStudio::Sla => Self::SLA_TABS,
        }
    }

    pub(crate) fn id(self) -> &'static str {
        match self {
            Self::Edit => "edit",
            Self::Nest => "nest",
            Self::Prepare => "prepare",
            Self::Analyze => "analyze",
            Self::Shop => "shop",
        }
    }

    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Edit => "Edit",
            Self::Nest => "Nest",
            Self::Prepare => "Prepare",
            Self::Analyze => "Analyze",
            Self::Shop => "Shop & Export",
        }
    }
}

/// Transient UI state for NestCraft's App Bar, Workspace Switcher, and Ribbon.
#[derive(Default)]
pub(crate) struct RibbonUiState {
    pub(crate) active_tab: NestCraftRibbonTab,
    pub(crate) folded: bool,
    pub(crate) open_group: Option<(&'static str, egui::Rect)>,
    pub(crate) workspace_menu: Option<egui::Rect>,
    pub(crate) file_menu: Option<egui::Rect>,
    pub(crate) machine_menu: Option<egui::Rect>,
    pub(crate) help_menu: Option<egui::Rect>,
    pub(crate) search_query: String,
    pub(crate) search_focused: bool,
    pub(crate) search_rect: Option<egui::Rect>,
    pub(crate) popup_opened_pass: u64,
    pub(crate) brand_tex: Option<egui::TextureHandle>,
}

impl RibbonUiState {
    pub(crate) fn any_popup_open(&self) -> bool {
        self.open_group.is_some()
            || self.workspace_menu.is_some()
            || self.file_menu.is_some()
            || self.machine_menu.is_some()
            || self.help_menu.is_some()
    }

    pub(crate) fn close_all_popups(&mut self) {
        self.open_group = None;
        self.workspace_menu = None;
        self.file_menu = None;
        self.machine_menu = None;
        self.help_menu = None;
    }

    pub(crate) fn clear_search(&mut self) {
        self.search_query.clear();
        self.search_focused = false;
    }
}

