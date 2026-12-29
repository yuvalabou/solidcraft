//! NestCraft application state, I/O, and part-manipulation logic.

mod editing;
mod state;
mod storage;
mod studio_session;
mod tasks;

pub(crate) use state::*;
pub(crate) use storage::*;
pub(crate) use studio_session::*;
pub(crate) use tasks::load_external_mesh_items;

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::sync::{Arc, Mutex};

use nestcraft_core::io::threemf::ThreeMfLoadedItem;
use nestcraft_core::io::{nestc, stl, threemf};
use nestcraft_core::manifold::{self, ManifoldReport};
use nestcraft_core::model::{
    BedOrigin, BuildJob, GroupId, IDENTITY_TRANSFORM, InstanceId, MachineProfile, NoBuildZone,
    PartId, TriMesh,
};
use nestcraft_core::sinterbox::{self, CageShape, LabelPanel, SinterboxConfig};
use serde::{Deserialize, Serialize};
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::{Container, Surface};
use solidcraft_ui_kit::view_compass::Drag as CompassDrag;
use solidcraft_viewport::{Camera, StandardView};
use solidcraft_viewport_gpu::view::{GpuScene, MovingLayer, SceneSlot, SharedTris};

use crate::viewport;

pub(crate) struct NestCraftApp {
    pub(crate) active_studio: nestcraft_core::studio::ProcessStudio,
    pub(crate) inactive_studio: StudioWorkspaceSnapshot,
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
    pub(crate) compare_ui: crate::ui_modals::compare::CompareUiState,
    pub(crate) boolean_ui: crate::ui_modals::boolean::BooleanUiState,
    pub(crate) shell_ui: crate::ui_modals::shell::ShellUiState,
    pub(crate) z_comp_ui: crate::ui_modals::compensate::ZCompUiState,
    pub(crate) edit_mesh_ui: crate::ui_modals::edit_mesh::EditMeshUiState,
    pub(crate) move_face_ui: crate::ui_modals::move_face::MoveFaceUiState,
    pub(crate) reduce_mesh_ui: crate::ui_modals::reduce_mesh::ReduceMeshUiState,
    pub(crate) split_ui: crate::ui_modals::split::SplitUiState,
    pub(crate) firewall_ui: crate::ui_modals::firewall::FirewallDialogState,
    pub(crate) color_picker: ColorPickerState,
    pub(crate) rename_part_dlg: RenamePartDialogState,
    pub(crate) replace_part_dlg: crate::ui_modals::replace_part::ReplacePartDialogState,
    pub(crate) pending_keep_delete: Option<KeepOrDeleteAction>,
    pub(crate) export_stl: ExportStlDialogState,
    /// When true the No-Build Zone mesh can be picked and dragged in the viewport.
    pub(crate) nbz_editing: bool,
    pub(crate) report_dialog_open: bool,
    pub(crate) report_preview: Option<nestcraft_core::report::BuildReport>,
    pub(crate) report_quote_options: nestcraft_core::report::QuoteOptions,
    pub(crate) detail_image_ui: crate::ui_modals::detail_image::DetailImageUiState,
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
    pub(crate) sla_analysis: SlaAnalysisPanelState,
    pub(crate) time_store: nestcraft_core::time_model::TimeModelStore,
    pub(crate) log_time_dlg: LogActualTimeDialogState,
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
    pub(crate) detail_thumbs: HashMap<(PartId, u32), egui::TextureHandle>,
    pub(crate) expanded_parts: HashSet<PartId>,
    pub(crate) scroll_tree_to_selection: Option<InstanceId>,
    pub(crate) active_machine_slot: usize,
    pub(crate) machine_presets: Vec<MachinePresetConfig>,
    pub(crate) machine_ping: crate::machine_status::MachinePingMonitor,
    pub(crate) custom_machine: CustomMachineDialogState,
    pub(crate) orthographic_view: bool,
    pub(crate) new_group_name: String,
    pub(crate) viewport_rect: Option<egui::Rect>,
    pub(crate) view_bar_rect: Option<egui::Rect>,
    pub(crate) repair_badge_rect: Option<egui::Rect>,
    pub(crate) sla_badge_rect: Option<egui::Rect>,
    pub(crate) error_inspect: Option<MeshErrorInspection>,
    pub(crate) studio_prev_camera: Option<Camera>,
    pub(crate) studio_hud_rect: Option<egui::Rect>,
    pub(crate) workflow: Option<crate::workflow::WorkflowRunner>,
    pub(crate) ribbon: RibbonUiState,
    pub(crate) edit_revision: u64,
    pub(crate) saved_revision: u64,
}

impl NestCraftApp {
    pub(crate) fn new_with_capturer(
        capturer: Option<Arc<solidcraft_viewport_gpu::capture::Capturer>>,
    ) -> Self {
        let active_studio = nestcraft_core::studio::ProcessStudio::Sls;
        let data_dir = nestcraft_data_dir();
        let machine_presets = data_dir
            .as_deref()
            .and_then(|d| load_machine_presets_for_studio(d, active_studio))
            .unwrap_or_else(|| default_machine_presets_for_studio(active_studio));
        let p0 = &machine_presets[0];
        let mut job = BuildJob::new_in_studio(active_studio, MachineProfile::custom(&p0.name, p0.size_mm));
        job.wall_margin_mm = p0.wall_margin_mm;
        job.min_z_mm = p0.min_z_mm;
        job.clearance_mm = p0.clearance_mm;
        job.bed_origin = p0.bed_origin;
        job.material_id = p0.material_id.clone();
        job.no_build_zone = load_no_build_zone_for_studio_slot(active_studio, 0);
        let inactive_studio = StudioWorkspaceSnapshot::new_empty(
            nestcraft_core::studio::ProcessStudio::Sla,
            data_dir.as_deref(),
        );
        let time_store = data_dir
            .as_deref()
            .map(load_time_store_from_dir)
            .unwrap_or_default();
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
        let quote_index_load_rx = if !quote_search_dirs.is_empty()
            && let Some(data_dir) = nestcraft_data_dir()
        {
            let dirs_bg = quote_search_dirs.clone();
            let (tx, rx) = std::sync::mpsc::channel();
            let spawned = std::thread::Builder::new()
                .name("nestcraft-quote-index-load".into())
                .spawn(move || {
                    let loaded = crate::ui_modals::quote_search::load_quote_search_index_from_dir(
                        &data_dir, &dirs_bg,
                    );
                    let _ = tx.send(loaded);
                });
            spawned.ok().map(|_| rx)
        } else {
            None
        };
        let recent_jobs = nestcraft_data_dir()
            .map(|d| load_recent_jobs_from_dir(&d))
            .unwrap_or_default();
        let updater = crate::update::Updater::with_data_dir(nestcraft_data_dir());
        let scene_cache = viewport::SceneCache::default();
        Self {
            active_studio,
            inactive_studio,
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
            status: "Ready — import an STL/3MF/STEP or add a part from the Library.".to_owned(),
            euler_edit: HashMap::new(),
            dup: DupDialogState::default(),
            move_dlg: MoveDialogState::default(),
            scale_dlg: ScaleDialogState::default(),
            sinterbox: SinterboxDialogState::default(),
            label_ui: crate::ui_modals::labels::LabelUiState::default(),
            sprue_ui: crate::ui_modals::sprue::SprueUiState::default(),
            hanger_ui: crate::ui_modals::hanger::AmtHangerDialogState::default(),
            measure_ui: crate::ui_modals::measure::MeasureUiState::default(),
            compare_ui: crate::ui_modals::compare::CompareUiState::default(),
            boolean_ui: crate::ui_modals::boolean::BooleanUiState::default(),
            shell_ui: crate::ui_modals::shell::ShellUiState::default(),
            z_comp_ui: crate::ui_modals::compensate::ZCompUiState::default(),
            edit_mesh_ui: crate::ui_modals::edit_mesh::EditMeshUiState::default(),
            move_face_ui: crate::ui_modals::move_face::MoveFaceUiState::default(),
            reduce_mesh_ui: crate::ui_modals::reduce_mesh::ReduceMeshUiState::default(),
            split_ui: crate::ui_modals::split::SplitUiState::default(),
            firewall_ui: crate::ui_modals::firewall::FirewallDialogState::default(),
            color_picker: ColorPickerState::default(),
            rename_part_dlg: RenamePartDialogState::default(),
            replace_part_dlg: crate::ui_modals::replace_part::ReplacePartDialogState::default(),
            pending_keep_delete: None,
            export_stl: ExportStlDialogState::default(),
            nbz_editing: false,
            report_dialog_open: false,
            report_preview: None,
            report_quote_options: nestcraft_core::report::QuoteOptions::default(),
            detail_image_ui: crate::ui_modals::detail_image::DetailImageUiState::default(),
            quoting_db_dialog_open: false,
            quoting_db_ui: crate::ui_modals::quoting_db::QuotingDbUiState::default(),
            quoting_config,
            quote_search: crate::ui_modals::quote_search::QuoteSearchState {
                dirs: quote_search_dirs,
                index_load_rx: quote_index_load_rx,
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
            sla_analysis: SlaAnalysisPanelState::default(),
            time_store,
            log_time_dlg: LogActualTimeDialogState::default(),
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
            detail_thumbs: HashMap::new(),
            expanded_parts: HashSet::new(),
            scroll_tree_to_selection: None,
            active_machine_slot: 0,
            machine_presets,
            machine_ping: crate::machine_status::MachinePingMonitor::default(),
            custom_machine: CustomMachineDialogState::default(),
            orthographic_view: true,
            new_group_name: String::new(),
            viewport_rect: None,
            view_bar_rect: None,
            repair_badge_rect: None,
            sla_badge_rect: None,
            error_inspect: None,
            studio_prev_camera: None,
            studio_hud_rect: None,
            workflow: None,
            ribbon: RibbonUiState::default(),
            edit_revision: 0,
            saved_revision: 0,
        }
    }

    pub(crate) fn attach_workflow(&mut self, spec: crate::workflow::WorkflowSpec) {
        self.workflow = Some(crate::workflow::WorkflowRunner::new(spec));
    }

    pub(crate) fn tick_workflow(&mut self, ctx: &egui::Context) {
        if let Some(mut runner) = self.workflow.take() {
            runner.tick(self, ctx);
            self.workflow = Some(runner);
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

    pub(crate) fn caps(&self) -> nestcraft_core::studio::StudioCapabilities {
        self.active_studio.capabilities()
    }

    pub(crate) fn is_bed_dirty(&self) -> bool {
        self.edit_revision != self.saved_revision && !self.job.instances.is_empty()
    }

    pub(crate) fn custom_machine_slot(&self) -> usize {
        self.machine_presets.len().saturating_sub(1)
    }

    pub(crate) fn active_preset(&self) -> Option<&MachinePresetConfig> {
        let idx = self
            .active_machine_slot
            .min(self.machine_presets.len().saturating_sub(1));
        self.machine_presets.get(idx)
    }

    pub(crate) fn active_layer_height_mm(&self) -> f32 {
        self.active_preset()
            .map(|p| p.effective_layer_height_mm(self.active_studio))
            .unwrap_or_else(|| self.active_studio.default_layer_mm())
    }

    pub(crate) fn current_time_model_key(&self) -> nestcraft_core::time_model::TimeModelKey {
        nestcraft_core::time_model::TimeModelKey::new(
            self.active_studio,
            self.job.machine.name(),
            &self.job.material_id,
        )
    }

    pub(crate) fn extract_current_time_features(
        &self,
    ) -> nestcraft_core::time_model::BuildTimeFeatures {
        let key = self.current_time_model_key();
        let priors = self.time_store.priors_for(&key);
        let layer_mm = self.active_layer_height_mm();
        nestcraft_core::time_model::BuildTimeFeatures::extract(
            &self.job,
            layer_mm,
            priors,
            self.slice_dist.cache.as_ref(),
            if self.active_studio == nestcraft_core::studio::ProcessStudio::Sla {
                self.sla_analysis.report.as_ref()
            } else {
                None
            },
        )
    }

    pub(crate) fn estimate_current_build_time(
        &self,
    ) -> nestcraft_core::time_model::TimeEstimate {
        let key = self.current_time_model_key();
        let feats = self.extract_current_time_features();
        self.time_store.predict(&key, &feats)
    }

    pub(crate) fn persist_time_store(&mut self) {
        if let Some(dir) = nestcraft_data_dir()
            && let Err(e) = save_time_store_to_dir(&dir, &self.time_store)
        {
            self.status = format!("Warning: failed to save time model store: {e}");
        }
    }

    pub(crate) fn open_log_time_dialog(&mut self) {
        let est = self.estimate_current_build_time();
        let total_mins = (est.hours * 60.0).round().max(1.0) as u32;
        self.log_time_dlg.actual_hours_int = total_mins / 60;
        self.log_time_dlg.actual_minutes_int = total_mins % 60;
        if self.log_time_dlg.job_label.trim().is_empty() {
            self.log_time_dlg.job_label = self.cleaning_sheet_job_title();
        }
        self.log_time_dlg.error_msg = None;
        self.log_time_dlg.open = true;
    }

    pub(crate) fn mark_sla_dirty(&mut self) {
        if self.active_studio == nestcraft_core::studio::ProcessStudio::Sla {
            self.sla_analysis.dirty = true;
            self.sla_analysis.dirty_since = Some(std::time::Instant::now());
            self.sla_analysis.badges_dismissed = false;
        }
    }

    pub(crate) fn apply_machine_slot(&mut self, slot: usize) {
        if self.machine_presets.is_empty() {
            return;
        }
        let idx = slot.min(self.machine_presets.len() - 1);
        self.active_machine_slot = idx;
        let material_id = slot_fixed_material_id_for_studio(self.active_studio, idx)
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
        self.quoting_config
            .apply_machine_defaults_for_studio(self.active_studio, &self.job.machine);
        self.job.no_build_zone = load_no_build_zone_for_studio_slot(self.active_studio, idx);
        self.camera = self.default_camera_for_job();
        self.mark_dirty();
        if self.report_dialog_open {
            self.regenerate_report_preview();
        }
        self.status = format!("Active machine: {}", self.job.machine.name());
    }

    /// Match `self.job.machine` to the corresponding machine slot (or the custom
    /// slot when no predefined slot matches) and update quoting machine defaults
    /// without overwriting the loaded job's saved chamber settings or NBZ.
    pub(crate) fn sync_active_machine_slot_from_job(&mut self) {
        if self.machine_presets.is_empty() {
            return;
        }
        let custom_slot = self.custom_machine_slot();
        let name = self.job.machine.name().trim();
        let matched = self.machine_presets[..custom_slot]
            .iter()
            .position(|p| p.name.trim().eq_ignore_ascii_case(name))
            .or_else(|| {
                let lower = name.to_ascii_lowercase();
                if lower.is_empty() {
                    return None;
                }
                self.machine_presets[..custom_slot]
                    .iter()
                    .position(|p| {
                        let pn = p.name.trim().to_ascii_lowercase();
                        !pn.is_empty() && (lower.contains(&pn) || pn.contains(&lower))
                    })
            });

        if let Some(slot) = matched {
            self.active_machine_slot = slot;
        } else {
            self.active_machine_slot = custom_slot;
            let custom = &mut self.machine_presets[custom_slot];
            if !name.is_empty() {
                custom.name = name.to_owned();
            }
            custom.size_mm = self.job.machine.size_mm();
            custom.wall_margin_mm = self.job.wall_margin_mm;
            custom.min_z_mm = self.job.min_z_mm;
            custom.clearance_mm = self.job.clearance_mm;
            custom.bed_origin = self.job.bed_origin;
            custom.material_id = self.job.material_id.clone();
        }
        self.quoting_config
            .apply_machine_defaults_for_studio(self.active_studio, &self.job.machine);
    }

    pub(crate) fn regenerate_report_preview(&mut self) {
        self.report_quote_options
            .order_qty_overrides
            .retain(|id, _| self.job.instances.iter().any(|inst| inst.id.0 == *id));
        // Populate manifold cache once per unique prototype so scope toggles / Qty edits are instant.
        let part_ids: Vec<PartId> = self.job.parts.iter().map(|p| p.id).collect();
        let mut manifold_by_part = HashMap::with_capacity(part_ids.len());
        for pid in part_ids {
            if let Some(report) = self.manifold_report(pid) {
                manifold_by_part.insert(pid.0, report.is_watertight_manifold());
            }
        }
        self.report_quote_options.manifold_by_part = manifold_by_part;
        self.report_quote_options.sla_summary_by_part =
            if self.active_studio == nestcraft_core::studio::ProcessStudio::Sla {
                self.sla_analysis
                    .report
                    .as_ref()
                    .map(nestcraft_core::sla_analysis::SlaAnalysisReport::quote_metrics_by_part)
                    .unwrap_or_default()
            } else {
                HashMap::new()
            };
        self.report_quote_options.estimated_build_hours_override =
            if self.log_time_dlg.use_rl_in_report {
                let est = self.estimate_current_build_time();
                (est.hours > 0.0).then_some(est.hours)
            } else {
                None
            };
        let rep = nestcraft_core::report::BuildReport::generate_with_options(
            &self.job,
            &self.quoting_config,
            &self.report_quote_options,
        );
        self.report_preview = Some(rep);
    }

    pub(crate) fn build_export_report(&self) -> nestcraft_core::report::BuildReport {
        let mut opts = self.report_quote_options.clone();
        for (&pid, report) in &self.manifold_cache {
            opts.manifold_by_part
                .entry(pid.0)
                .or_insert_with(|| report.is_watertight_manifold());
        }
        if self.active_studio == nestcraft_core::studio::ProcessStudio::Sla
            && let Some(sla) = &self.sla_analysis.report
        {
            opts.sla_summary_by_part = sla.quote_metrics_by_part();
        }
        opts.estimated_build_hours_override = if self.log_time_dlg.use_rl_in_report {
            let est = self.estimate_current_build_time();
            (est.hours > 0.0).then_some(est.hours)
        } else {
            None
        };
        let mut rep = nestcraft_core::report::BuildReport::generate_with_options(
            &self.job,
            &self.quoting_config,
            &opts,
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

    pub(crate) fn persist_quoting_config(&mut self) {
        if let Some(dir) = nestcraft_data_dir()
            && let Err(e) = save_quoting_config_to_dir(&dir, &self.quoting_config)
        {
            self.status = format!("Warning: failed to save quoting.json: {e}");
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
        let mat_name = self
            .quoting_config
            .material_name_for_studio(job.studio, &job.material_id);
        let sla_report = if job.studio == nestcraft_core::studio::ProcessStudio::Sla {
            self.sla_analysis.report.clone()
        } else {
            None
        };
        let capturer = self.capturer.clone();
        let cam_angles = (self.camera.yaw, self.camera.pitch);
        self.spawn_calc_task("Generating Cleaning Sheet", true, move |c, t| {
            let mut sheet =
                nestcraft_core::cleaning_sheet::CleaningSheet::collect_with_sla_report(
                    &job,
                    &selected,
                    job_title,
                    cfg,
                    Some(&mat_name),
                    sla_report.as_ref(),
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

    pub(crate) fn nest3d_default_max_z_limit_mm(&self) -> f32 {
        let [_, _, machine_z] = self.job.machine.size_mm();
        let min_z_floor = self.nest3d_config.min_z_mm.max(0.0);
        let max_z_ceiling =
            (machine_z - self.job.wall_margin_mm.max(0.0)).max(min_z_floor + 1.0);
        let bed = self.job.bed_metrics();
        if bed.on_bed_count > 0 && bed.max_z_mm.is_finite() {
            bed.max_z_mm.clamp(min_z_floor + 1.0, max_z_ceiling)
        } else {
            max_z_ceiling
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
        self.gravity_settle_config.selected_only = !self.selected_set.is_empty();
        self.gravity_settle_dialog_open = true;
    }

    pub(crate) fn open_nest2d_dialog(&mut self) {
        self.nest2d_config.min_distance_mm = self.job.clearance_mm;
        self.nest2d_config.wall_margin_mm = self.job.wall_margin_mm;
        self.nest2d_config.selected_only = !self.selected_set.is_empty();
        self.nest2d_dialog_open = true;
    }

    pub(crate) fn open_custom_platform_dialog(&mut self) {
        let Some(p) = self.active_preset().cloned() else {
            return;
        };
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
        let ips: Vec<Option<String>> = self
            .machine_presets
            .iter()
            .map(|p| p.ip_address.clone())
            .collect();
        self.machine_ping.tick(ctx, &ips);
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

    pub(crate) fn toggle_show_edges(&mut self) {
        self.scene_cache.show_edges = !self.scene_cache.show_edges;
        self.scene_dirty = true;
        self.status = if self.scene_cache.show_edges {
            "Edges: Shown".to_owned()
        } else {
            "Edges: Hidden".to_owned()
        };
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
            || self.compare_ui.open
            || self.boolean_ui.open
            || self.shell_ui.open
            || self.z_comp_ui.open
            || self.edit_mesh_ui.open
            || self.move_face_ui.open
            || self.reduce_mesh_ui.open
            || self.split_ui.open
            || self.firewall_ui.open
            || self.library.open
            || self.color_picker.open
            || self.rename_part_dlg.open
            || self.replace_part_dlg.open
            || self.export_stl.open
            || self.report_dialog_open
            || self.quoting_db_dialog_open
            || self.log_time_dlg.open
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
        if self.detail_image_ui.is_capturing() {
            if ctx.input(|i| !i.modifiers.command && !i.modifiers.alt && i.key_pressed(egui::Key::Escape)) {
                self.cancel_detail_image_capture();
            }
            return;
        }
        if (self.ribbon.any_popup_open() || !self.ribbon.search_query.is_empty())
            && ctx.input(|i| !i.modifiers.command && !i.modifiers.alt && i.key_pressed(egui::Key::Escape))
        {
            self.ribbon.close_all_popups();
            self.ribbon.clear_search();
            return;
        }
        if !ctx.text_edit_focused()
            && !ctx.any_popup_open()
            && !self.detail_image_ui.modal_open
            && ctx.input_mut(|i| {
                i.consume_key(egui::Modifiers::NONE, egui::Key::PrintScreen)
                    || i.consume_key(
                        egui::Modifiers::COMMAND | egui::Modifiers::SHIFT,
                        egui::Key::P,
                    )
            })
        {
            let target_pid = self
                .selected
                .and_then(|sel| self.job.instance(sel))
                .map(|inst| inst.part_id)
                .or_else(|| self.job.parts.first().map(|p| p.id));
            if let Some(pid) = target_pid {
                let from_report = self.report_dialog_open;
                self.start_detail_image_capture(pid, from_report);
            } else {
                self.status = "Import a part before capturing a detail image.".to_owned();
            }
            return;
        }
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
            if cmd && !shift && !alt && i.key_pressed(egui::Key::I) {
                self.invert_selection();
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
            if !cmd && !alt && !shift && i.key_pressed(egui::Key::F2)
                && let Some(sel) = self.selected
                && let Some(inst) = self.job.instance(sel)
            {
                self.open_rename_part_dialog(inst.part_id);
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
        if self.active_studio == nestcraft_core::studio::ProcessStudio::Sla {
            if self.job.instances.is_empty() {
                self.sla_analysis.report = None;
                self.sla_analysis.dirty = false;
                self.sla_analysis.dirty_since = None;
                self.rebuild_analysis_overlay();
            } else {
                self.mark_sla_dirty();
            }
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
        } else if self.compare_ui.open
            && let Some(pair) = self.resolve_compare_pair()
        {
            viewport::build_compare_studio_scene(
                &pair.mesh_a,
                pair.part_id_a,
                pair.tf_a,
                &pair.mesh_b,
                pair.part_id_b,
                pair.tf_b,
                &self.compare_ui,
                &tokens,
                &mut self.scene_cache,
            )
        } else if let Some(preview_job) = self.build_replace_preview_job() {
            viewport::build_gpu_scene_with_exclude(
                &preview_job,
                &self.selected_set,
                &tokens,
                &mut self.scene_cache,
                self.moving_target.as_ref(),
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
