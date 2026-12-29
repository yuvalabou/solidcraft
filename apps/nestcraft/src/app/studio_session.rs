//! Independent per-studio workspace sessions (`SLS Studio` <-> `SLA Studio`).
//!
//! Switching studios swaps the full active build job, selection, camera, undo/redo stacks,
//! machine presets, caches, and analysis overlays with `inactive_studio` so neither bed is
//! ever disturbed.

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};

use nestcraft_core::manifold::ManifoldReport;
use nestcraft_core::model::{BuildJob, InstanceId, MachineProfile, PartId};
use nestcraft_core::studio::ProcessStudio;
use solidcraft_viewport::Camera;

use super::*;

pub(crate) struct StudioWorkspaceSnapshot {
    pub(crate) studio: ProcessStudio,
    pub(crate) job: BuildJob,
    pub(crate) selected: Option<InstanceId>,
    pub(crate) selected_set: HashSet<InstanceId>,
    pub(crate) selection_anchor: Option<InstanceId>,
    pub(crate) camera: Camera,
    pub(crate) orthographic_view: bool,
    pub(crate) undo_stack: Vec<UndoSnapshot>,
    pub(crate) redo_stack: Vec<UndoSnapshot>,
    pub(crate) current_bed_path: Option<PathBuf>,
    pub(crate) last_saved_config: Option<SavedBedConfig>,
    pub(crate) active_machine_slot: usize,
    pub(crate) machine_presets: Vec<MachinePresetConfig>,
    pub(crate) manifold_cache: HashMap<PartId, ManifoldReport>,
    pub(crate) part_thumbs: HashMap<PartId, egui::TextureHandle>,
    pub(crate) detail_thumbs: HashMap<(PartId, u32), egui::TextureHandle>,
    pub(crate) expanded_parts: HashSet<PartId>,
    pub(crate) euler_edit: HashMap<InstanceId, [f32; 3]>,
    pub(crate) slice_dist: SliceDistPanelState,
    pub(crate) thermal_map_open: bool,
    pub(crate) thermal_cloud_visible: bool,
    pub(crate) show_z_warning_zone: bool,
    pub(crate) thermal_report: Option<nestcraft_core::thermal::ThermalMapReport>,
    pub(crate) thermal_dirty: bool,
    pub(crate) collision_check_active: bool,
    pub(crate) collision_cache: nestcraft_core::collision::CollisionCache,
    pub(crate) collision_report: Option<nestcraft_core::collision::CollisionReport>,
    pub(crate) interlock_check_active: bool,
    pub(crate) interlock_report: Option<nestcraft_core::interlock::InterlockReport>,
    pub(crate) interlock_dirty: bool,
    pub(crate) stair: StairPanelState,
    pub(crate) sla_analysis: SlaAnalysisPanelState,
    pub(crate) report_preview: Option<nestcraft_core::report::BuildReport>,
    pub(crate) report_quote_options: nestcraft_core::report::QuoteOptions,
    pub(crate) thin_wall_warnings: Vec<(InstanceId, String, f32)>,
    pub(crate) error_inspect: Option<MeshErrorInspection>,
    pub(crate) status: String,
    pub(crate) ribbon_tab: NestCraftRibbonTab,
    pub(crate) edit_revision: u64,
    pub(crate) saved_revision: u64,
}

impl StudioWorkspaceSnapshot {
    /// Construct a fresh, empty workspace session for `studio`.
    pub(crate) fn new_empty(studio: ProcessStudio, data_dir: Option<&Path>) -> Self {
        let machine_presets = data_dir
            .and_then(|d| load_machine_presets_for_studio(d, studio))
            .unwrap_or_else(|| default_machine_presets_for_studio(studio));
        let p0 = machine_presets
            .first()
            .cloned()
            .unwrap_or_else(|| default_machine_presets_for_studio(studio)[0].clone());
        let mut job = BuildJob::new_in_studio(studio, MachineProfile::custom(&p0.name, p0.size_mm));
        job.wall_margin_mm = p0.wall_margin_mm;
        job.min_z_mm = p0.min_z_mm;
        job.clearance_mm = p0.clearance_mm;
        job.bed_origin = p0.bed_origin;
        job.material_id = p0.material_id.clone();
        job.no_build_zone = load_no_build_zone_for_studio_slot(studio, 0);

        let mut camera = viewport::default_camera_with_origin(&job.machine, job.bed_origin);
        camera.distance *= (camera.fov * 0.5).tan() / 0.4;
        camera.fov = 0.0;

        Self {
            studio,
            job,
            selected: None,
            selected_set: HashSet::new(),
            selection_anchor: None,
            camera,
            orthographic_view: true,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            current_bed_path: None,
            last_saved_config: None,
            active_machine_slot: 0,
            machine_presets,
            manifold_cache: HashMap::new(),
            part_thumbs: HashMap::new(),
            detail_thumbs: HashMap::new(),
            expanded_parts: HashSet::new(),
            euler_edit: HashMap::new(),
            slice_dist: SliceDistPanelState::default(),
            thermal_map_open: false,
            thermal_cloud_visible: true,
            show_z_warning_zone: false,
            thermal_report: None,
            thermal_dirty: false,
            collision_check_active: false,
            collision_cache: nestcraft_core::collision::CollisionCache::new(),
            collision_report: None,
            interlock_check_active: false,
            interlock_report: None,
            interlock_dirty: false,
            stair: StairPanelState::default(),
            sla_analysis: SlaAnalysisPanelState::default(),
            report_preview: None,
            report_quote_options: nestcraft_core::report::QuoteOptions::default(),
            thin_wall_warnings: Vec::new(),
            error_inspect: None,
            status: format!(
                "{} ready — import an STL/3MF/STEP or add a part from the Library.",
                studio.full_name()
            ),
            ribbon_tab: NestCraftRibbonTab::Edit,
            edit_revision: 0,
            saved_revision: 0,
        }
    }
}

impl NestCraftApp {
    /// Switch between `SLS Studio` and `SLA Studio`, preserving both workspace sessions in memory.
    pub(crate) fn switch_studio(&mut self, target: ProcessStudio) {
        if target == self.active_studio {
            return;
        }
        if self.is_nest3d_running()
            || self.load_task.is_some()
            || self.save_task.is_some()
            || self.calc_task.is_some()
        {
            self.status = "Wait for the current background operation to finish before switching studios.".to_owned();
            return;
        }

        // Close isolated tool sub-views and SLS-specific dialogs before swapping sessions.
        self.close_active_studio();
        self.nbz_editing = false;
        self.align_face_target = None;
        self.hovered_face = None;
        self.drag_state = None;
        self.rotate_drag = None;
        self.drag_zone = None;
        self.box_select = None;
        self.viewport_ctx_menu = None;
        self.custom_machine.open = false;
        self.firewall_ui.open = false;
        self.sinterbox.open = false;
        self.sprue_ui.open = false;
        self.hanger_ui.open = false;
        self.nest3d_dialog_open = false;
        self.gravity_settle_dialog_open = false;
        self.report_dialog_open = false;
        self.ribbon.close_all_popups();
        self.ribbon.clear_search();

        let inactive = &mut self.inactive_studio;
        std::mem::swap(&mut self.active_studio, &mut inactive.studio);
        std::mem::swap(&mut self.job, &mut inactive.job);
        std::mem::swap(&mut self.selected, &mut inactive.selected);
        std::mem::swap(&mut self.selected_set, &mut inactive.selected_set);
        std::mem::swap(&mut self.selection_anchor, &mut inactive.selection_anchor);
        std::mem::swap(&mut self.camera, &mut inactive.camera);
        std::mem::swap(&mut self.orthographic_view, &mut inactive.orthographic_view);
        std::mem::swap(&mut self.undo_stack, &mut inactive.undo_stack);
        std::mem::swap(&mut self.redo_stack, &mut inactive.redo_stack);
        std::mem::swap(&mut self.current_bed_path, &mut inactive.current_bed_path);
        std::mem::swap(&mut self.last_saved_config, &mut inactive.last_saved_config);
        std::mem::swap(&mut self.active_machine_slot, &mut inactive.active_machine_slot);
        std::mem::swap(&mut self.machine_presets, &mut inactive.machine_presets);
        std::mem::swap(&mut self.manifold_cache, &mut inactive.manifold_cache);
        std::mem::swap(&mut self.part_thumbs, &mut inactive.part_thumbs);
        std::mem::swap(&mut self.detail_thumbs, &mut inactive.detail_thumbs);
        std::mem::swap(&mut self.expanded_parts, &mut inactive.expanded_parts);
        std::mem::swap(&mut self.euler_edit, &mut inactive.euler_edit);
        std::mem::swap(&mut self.slice_dist, &mut inactive.slice_dist);
        std::mem::swap(&mut self.thermal_map_open, &mut inactive.thermal_map_open);
        std::mem::swap(&mut self.thermal_cloud_visible, &mut inactive.thermal_cloud_visible);
        std::mem::swap(&mut self.show_z_warning_zone, &mut inactive.show_z_warning_zone);
        std::mem::swap(&mut self.thermal_report, &mut inactive.thermal_report);
        std::mem::swap(&mut self.thermal_dirty, &mut inactive.thermal_dirty);
        std::mem::swap(&mut self.collision_check_active, &mut inactive.collision_check_active);
        std::mem::swap(&mut self.collision_cache, &mut inactive.collision_cache);
        std::mem::swap(&mut self.collision_report, &mut inactive.collision_report);
        std::mem::swap(&mut self.interlock_check_active, &mut inactive.interlock_check_active);
        std::mem::swap(&mut self.interlock_report, &mut inactive.interlock_report);
        std::mem::swap(&mut self.interlock_dirty, &mut inactive.interlock_dirty);
        std::mem::swap(&mut self.stair, &mut inactive.stair);
        std::mem::swap(&mut self.sla_analysis, &mut inactive.sla_analysis);
        std::mem::swap(&mut self.report_preview, &mut inactive.report_preview);
        std::mem::swap(&mut self.report_quote_options, &mut inactive.report_quote_options);
        std::mem::swap(&mut self.thin_wall_warnings, &mut inactive.thin_wall_warnings);
        std::mem::swap(&mut self.error_inspect, &mut inactive.error_inspect);
        std::mem::swap(&mut self.status, &mut inactive.status);
        std::mem::swap(&mut self.ribbon.active_tab, &mut inactive.ribbon_tab);
        std::mem::swap(&mut self.edit_revision, &mut inactive.edit_revision);
        std::mem::swap(&mut self.saved_revision, &mut inactive.saved_revision);
        if !NestCraftRibbonTab::visible_for(self.active_studio).contains(&self.ribbon.active_tab) {
            self.ribbon.active_tab = NestCraftRibbonTab::Edit;
        }

        // Keep job.studio synchronized with active_studio.
        self.job.studio = self.active_studio;
        self.quoting_config
            .apply_machine_defaults_for_studio(self.active_studio, &self.job.machine);
        self.quoting_db_ui.studio_scope = self.active_studio;
        self.sync_z_warning_cache();

        // Reset GPU scene caches so the new studio's bed, parts, and overlays rebuild cleanly.
        self.scene_cache.parts.clear();
        self.scene_cache.part_edges.clear();
        self.scene_cache.no_build_zone = None;
        self.scene_cache.max_z_limit_mm = None;
        self.rebuild_analysis_overlay();
        self.scene_dirty = true;
        self.scene_key = self.scene_key.wrapping_add(1).max(1);
        self.hl_key = 0;
        self.moving_key = self.moving_key.wrapping_add(1).max(1);
        self.machine_ping.force_refresh();

        // Auto-raise SLA printability checks when entering SLA with unanalyzed parts.
        if self.active_studio == ProcessStudio::Sla
            && !self.job.instances.is_empty()
            && (self.sla_analysis.report.is_none() || self.sla_analysis.dirty)
        {
            self.mark_sla_dirty();
        }
        self.status = format!("Switched to {} ({})", self.active_studio.full_name(), self.job.machine.name());
    }
}
