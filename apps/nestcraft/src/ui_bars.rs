//! Top, Edit, Nest, Analyze, and Status bars.

use crate::app::*;
use crate::machine_status::{PingState, tooltip_text as machine_status_tooltip};

use nestcraft_core::model::InstanceId;
use solidcraft_theme::{TabAccent, Tokens};
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Edge, Surface};
use solidcraft_ui_kit::{
    Button, StageBar, button,
    icon_label_button, scope,
};
use solidcraft_viewport::vec::Bounds;

const MACHINE_SLOT_LABELS: [&str; MACHINE_SLOT_COUNT] = [
    "P110",
    "P110 Velocis",
    "P100",
    "HT403P",
    "SS403P",
    "Custom",
];


pub(crate) fn show_edge_panel(
    ui: &mut egui::Ui,
    surface: Surface,
    id: &str,
    edge: Edge,
    fill: egui::Color32,
    configure: impl FnOnce(egui::Panel, egui::Frame) -> (egui::Panel, egui::Frame),
    body: impl FnOnce(&mut egui::Ui),
) {
    let container = Container::new(ui.ctx(), surface);
    let (panel, frame) = configure(container.edge(id, edge), container.edge_frame(fill));
    container.show_edge(ui, panel, frame, |ui| {
        scope(ui, body);
    });
}

fn draw_toolbar_strip(
    ui: &mut egui::Ui,
    t: &Tokens,
    panel_id: &str,
    scroll_id: &str,
    height: f32,
    title: &str,
    body: impl FnOnce(&mut egui::Ui),
) {
    show_edge_panel(
        ui,
        Surface::Chrome,
        panel_id,
        Edge::Top,
        t.toolbar,
        |p, f| (p.exact_size(height).resizable(false), f),
        |ui| {
            egui::ScrollArea::horizontal()
                .id_salt(scroll_id)
                .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::VisibleWhenNeeded)
                .show(ui, |ui| {
                    ui.horizontal_centered(|ui| {
                        ui.label(egui::RichText::new(title).strong().color(t.text));
                        StageBar::separator(ui);
                        body(ui);
                    });
                });
        },
    );
}

impl NestCraftApp {
    fn draw_machine_selector(
        &mut self,
        ui: &mut egui::Ui,
        t: &Tokens,
        running_3d: bool,
    ) -> (Option<usize>, bool) {
        let active = self.active_machine_slot.min(MACHINE_SLOT_COUNT - 1);
        let accent = TabAccent::current(ui.ctx());
        let font_size = t.font_label;
        let dot_radius = 3.5_f32;
        let dot_gap = 5.0_f32;
        let pad_x = t.space_8;
        let height = (t.control_height - t.space_2).max(20.0);

        let mut seg_widths = [0.0_f32; MACHINE_SLOT_COUNT];
        let mut total_w = 0.0_f32;
        for (i, label) in MACHINE_SLOT_LABELS.iter().enumerate() {
            let has_dot = !matches!(self.machine_ping.state(i), PingState::Unconfigured);
            let dot_w = if has_dot { dot_radius * 2.0 + dot_gap } else { 0.0 };
            let text_w = ui
                .painter()
                .layout_no_wrap((*label).to_owned(), egui::FontId::proportional(font_size), t.form_ink)
                .size()
                .x;
            seg_widths[i] = (pad_x * 2.0 + dot_w + text_w).ceil();
            total_w += seg_widths[i];
        }

        let (rect, _) = ui.allocate_exact_size(egui::vec2(total_w, height), egui::Sense::hover());
        ui.painter().rect_filled(rect, t.control_radius, t.control_fill);

        let mut selected_slot = None;
        let mut refresh_requested = false;
        let mut x = rect.left();

        for (i, label) in MACHINE_SLOT_LABELS.iter().enumerate() {
            let w = seg_widths[i];
            let seg = egui::Rect::from_min_size(egui::pos2(x, rect.top()), egui::vec2(w, rect.height()));
            x += w;

            let id = ui.make_persistent_id(("machine_seg_slot", i));
            let resp = ui.interact(seg, id, egui::Sense::click());
            let on = active == i;
            let rounding = egui::CornerRadius {
                nw: if i == 0 { t.control_radius } else { 0 },
                sw: if i == 0 { t.control_radius } else { 0 },
                ne: if i + 1 == MACHINE_SLOT_COUNT { t.control_radius } else { 0 },
                se: if i + 1 == MACHINE_SLOT_COUNT { t.control_radius } else { 0 },
            };

            if on || (resp.hovered() && !running_3d) {
                let bg = if on { accent.soft } else { t.hover };
                ui.painter().rect_filled(seg, rounding, bg);
            }
            if i > 0 {
                ui.painter().vline(seg.left(), seg.y_range(), t.control_border_stroke(t.control_border));
            }

            let state = self.machine_ping.state(i);
            let dot_color = match state {
                PingState::Online { .. } => Some(t.agent_ok),
                PingState::Offline => Some(t.error),
                PingState::Checking => Some(t.form_dim),
                PingState::Unconfigured => None,
            };

            let ink = if running_3d {
                t.form_dim
            } else if on {
                accent.ink
            } else {
                t.form_ink
            };

            let font = egui::FontId::proportional(font_size);
            let galley = ui.painter().layout_no_wrap((*label).to_owned(), font, ink);
            let dot_w = if dot_color.is_some() { dot_radius * 2.0 + dot_gap } else { 0.0 };
            let content_w = dot_w + galley.size().x;
            let start_x = seg.center().x - content_w * 0.5;

            if let Some(color) = dot_color {
                let dot_center = egui::pos2(start_x + dot_radius, seg.center().y);
                ui.painter().circle_filled(dot_center, dot_radius, color);
            }
            let text_pos = egui::pos2(start_x + dot_w, seg.center().y - galley.size().y * 0.5);
            ui.painter().galley(text_pos, galley, ink);

            t.button_bevel_with_radius(ui, &resp, on, rounding);

            let preset = &self.machine_presets[i];
            let tip = machine_status_tooltip(&preset.name, preset.ip_address.as_deref(), state);
            let resp = resp.backing_on_hover_text(&tip);
            if resp.clicked() && !running_3d && (i != active || i == CUSTOM_MACHINE_SLOT) {
                selected_slot = Some(i);
            }
            if resp.secondary_clicked() {
                refresh_requested = true;
            }
        }

        (selected_slot, refresh_requested)
    }

    pub(crate) fn draw_top_bar(&mut self, ui: &mut egui::Ui, ctx: &egui::Context, t: &Tokens) {
        let running_3d = self.is_nest3d_running();
        show_edge_panel(
            ui,
            Surface::Chrome,
            "sls_top_bar",
            Edge::Top,
            t.toolbar,
            |p, f| (p.exact_size(44.0).resizable(false), f),
            |ui| {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    // Always-visible update button pinned to the right edge of the top banner.
                    let current_ver = crate::update::current_version();
                    if let Some(rel) = self.updater.offered() {
                        let label = format!("Update to {}", rel.version);
                        if button(ui, &label, Button::Primary)
                            .backing_on_hover_text(format!(
                                "NestCraft {} is available (installed: v{current_ver}) — click to view release notes and update",
                                rel.version
                            ))
                            .clicked()
                        {
                            self.updater.open = !self.updater.open;
                        }
                    } else if matches!(self.updater.status, crate::update::Status::Checking) {
                        if button(ui, "Checking...", Button::Small)
                            .backing_on_hover_text(format!(
                                "Checking for NestCraft updates (installed: v{current_ver})"
                            ))
                            .clicked()
                        {
                            self.updater.open = true;
                        }
                    } else if button(ui, "Check for Updates", Button::Small)
                        .backing_on_hover_text(format!(
                            "Check for NestCraft updates and configure update settings (installed: v{current_ver})"
                        ))
                        .clicked()
                    {
                        self.updater.check_now(ctx);
                    }
                    StageBar::separator(ui);

                    let avail_w = ui.available_width().max(0.0);
                    ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                        egui::ScrollArea::horizontal()
                            .id_salt("sls_top_scroll")
                            .max_width(avail_w)
                            .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::VisibleWhenNeeded)
                            .show(ui, |ui| {
                                ui.horizontal_centered(|ui| {
                                    ui.label(egui::RichText::new("NestCraft").strong().color(t.text));
                                    StageBar::separator(ui);
                            let (selected_slot, refresh_ping) = self.draw_machine_selector(ui, t, running_3d);
                            if refresh_ping {
                                self.machine_ping.force_refresh();
                            }
                            if let Some(machine_idx) = selected_slot {
                                self.apply_machine_slot(machine_idx);
                                if machine_idx == CUSTOM_MACHINE_SLOT {
                                    self.open_custom_platform_dialog();
                                }
                            }
                            if ui
                                .add_enabled_ui(!running_3d, |ui| {
                                    button(ui, "Configure...", Button::Small).backing_on_hover_text(
                                        "Configure dimensions, wall distance, Min Z, and clearance for the active machine",
                                    )
                                })
                                .inner
                                .clicked()
                            {
                                self.open_custom_platform_dialog();
                            }

                            StageBar::separator(ui);
                            if icon_label_button(ui, "Open Bed", "nc_open_bed", self.load_task.is_none() && !running_3d, false)
                                .backing_on_hover_text("Open a saved .nestc bed project")
                                .clicked()
                                && let Some(path) = rfd::FileDialog::new()
                                    .add_filter("NestCraft Bed", &["nestc"])
                                    .pick_file()
                            {
                                self.start_import_files(vec![path], ctx);
                            }
                            let mut open_recent: Option<std::path::PathBuf> = None;
                            let mut clear_recent = false;
                            ui.add_enabled_ui(
                                self.load_task.is_none() && !running_3d && !self.recent_jobs.is_empty(),
                                |ui| {
                                    ui.menu_button("Recent", |ui| {
                                        for p in &self.recent_jobs {
                                            let label = p
                                                .file_name()
                                                .and_then(|s| s.to_str())
                                                .unwrap_or("bed.nestc");
                                            if ui
                                                .button(label)
                                                .on_hover_text(p.display().to_string())
                                                .clicked()
                                            {
                                                open_recent = Some(p.clone());
                                                ui.close();
                                            }
                                        }
                                        ui.separator();
                                        if ui.button("Clear Recent").clicked() {
                                            clear_recent = true;
                                            ui.close();
                                        }
                                    });
                                },
                            );
                            if let Some(path) = open_recent {
                                self.start_import_files(vec![path], ctx);
                            } else if clear_recent {
                                self.recent_jobs.clear();
                                if let Some(dir) = nestcraft_data_dir() {
                                    let _ = save_recent_jobs_to_dir(&dir, &self.recent_jobs);
                                }
                            }
                            if icon_label_button(ui, "Save Bed", "nc_save_bed", self.save_task.is_none() && !running_3d, false)
                                .backing_on_hover_text(
                                    "Save current bed, parts, and settings as .nestc (Ctrl+Shift+S). Quick-saves directly if machine and chamber settings are unchanged.",
                                )
                                .clicked()
                            {
                                self.trigger_save_bed(ctx);
                            }
                            if icon_label_button(ui, "Generate Report", "nc_report", true, self.report_dialog_open)
                                .backing_on_hover_text(
                                    "Generate build report mockup for parts inside the selected machine & material",
                                )
                                .clicked()
                            {
                                self.open_report_dialog();
                            }
                            if icon_label_button(ui, "Quoting DB", "nc_quoting_db", true, self.quoting_db_dialog_open)
                                .backing_on_hover_text(
                                    "Configure persistent quoting rates, inserts, materials, machines, formulas & quantity decay",
                                )
                                .clicked()
                            {
                                self.open_quoting_db_dialog();
                            }
                            if icon_label_button(ui, "Find Quote", "nc_find_quote", true, self.quote_search.open)
                                .backing_on_hover_text(
                                    "Search configured directories for quote/order folders and open matching jobs",
                                )
                                .clicked()
                            {
                                self.open_quote_search_dialog();
                            }
                            if icon_label_button(
                                ui,
                                "Cleaning Sheet",
                                "nc_cleaning_sheet",
                                !self.job.instances.is_empty() && !running_3d && self.calc_task.is_none(),
                                self.cleaning_sheet_dialog_open,
                            )
                            .backing_on_hover_text(
                                "Generate a printable A4 HTML cleaning sheet with crisp 3D part thumbnails",
                            )
                            .clicked()
                            {
                                self.open_cleaning_sheet_dialog(false);
                            }
                            if icon_label_button(ui, "Import", "nc_import_mesh", self.load_task.is_none() && !running_3d, false)
                                .backing_on_hover_text("Import STL, 3MF, STEP, or Parasolid XT files into the build chamber")
                                .clicked()
                                && let Some(paths) = rfd::FileDialog::new()
                                    .add_filter(
                                        "3D Part / Project",
                                        &["stl", "STL", "3mf", "3MF", "step", "STEP", "stp", "STP", "x_t", "X_T", "p_t", "P_T", "nestc"],
                                    )
                                    .pick_files()
                            {
                                self.start_import_files(paths, ctx);
                            }
                            if icon_label_button(
                                ui,
                                "Failed Print?",
                                "nc_failed_print",
                                !running_3d,
                                self.failed_print.open,
                            )
                            .backing_on_hover_text(
                                "Inspect a failed/aborted build by Z height to see completed vs reprint parts",
                            )
                            .clicked()
                            {
                                self.open_failed_print_dialog();
                            }
                            if icon_label_button(
                                ui,
                                "Library",
                                "nc_library",
                                !running_3d,
                                self.library.open,
                            )
                            .backing_on_hover_text(
                                "Open the Parts Library to build parametric shapes or insert saved STLs",
                            )
                            .clicked()
                            {
                                self.open_library_dialog();
                            }
                            if icon_label_button(ui, "Export 3MF", "nc_export_3mf", !self.job.instances.is_empty(), false)
                                .backing_on_hover_text("Export build job to Production 3MF")
                                .clicked()
                                && let Some(path) = rfd::FileDialog::new()
                                    .add_filter("3MF", &["3mf"])
                                    .set_file_name(self.default_save_filename("3mf"))
                                    .save_file()
                            {
                                self.export_threemf_file(&path);
                            }
                            if icon_label_button(ui, "Export STLs", "nc_export_stls", !self.job.instances.is_empty(), false)
                                .backing_on_hover_text(
                                    "Export parts as individual STL files with configurable prefix/suffix",
                                )
                                .clicked()
                            {
                                self.export_stl.selected_only = !self.selected_set.is_empty();
                                self.export_stl.collision_error = None;
                                self.export_stl.open = true;
                            }

                            StageBar::separator(ui);
                            if icon_label_button(ui, "Fit View", "fit", true, false)
                                .backing_on_hover_text("Reset camera to default isometric build view")
                                .clicked()
                            {
                                self.camera = self.default_camera_for_job();
                            }
                            let dark = solidcraft_theme::is_dark();
                            if icon_label_button(
                                ui,
                                if dark { "Light" } else { "Dark" },
                                if dark { "render_sun" } else { "moon" },
                                true,
                                false,
                            )
                            .backing_on_hover_text("Toggle Dark / Light SolidCraft theme")
                            .clicked()
                            {
                                solidcraft_theme::set_dark(!dark);
                                solidcraft_theme::apply(ctx);
                                self.mark_dirty();
                            }
                            let _ = button(ui, "?", Button::Small).backing_on_hover_text(
                                "Shortcuts:\n\
                                 Ctrl+A: Select All   |   Ctrl+I: Invert Selection   |   Ctrl+D: Duplicate   |   Ctrl+Z / Ctrl+Y: Undo / Redo   |   Del: Delete\n\
                                 X / Y / Z: Rotate +45° X / Y / Z (Shift: -45°)   |   R: +90° Z\n\
                                 Ctrl+Down: Drop Z=0   |   C: Center XY   |   H: Hide   |   L: Lock\n\
                                 Arrows / PgUp/PgDn: Nudge 1 mm (Shift: 10 mm, Ctrl: 0.1 mm)\n\
                                 1 / 3 / 7 / 0 / F: Front / Right / Top / Iso / Fit View",
                            );
                                });
                            });
                    });
                });
            },
        );
    }

    pub(crate) fn add_aabb_to_bounds(bounds: &mut Bounds, aabb: [[f32; 3]; 2]) {
        bounds.add([f64::from(aabb[0][0]), f64::from(aabb[0][1]), f64::from(aabb[0][2])].into());
        bounds.add([f64::from(aabb[1][0]), f64::from(aabb[1][1]), f64::from(aabb[1][2])].into());
    }

    pub(crate) fn platform_bounds(&self) -> Bounds {
        let ([x0, y0], [x1, y1]) = self.job.bed_xy_bounds();
        let [_, _, h] = self.job.machine.size_mm();
        let mut bounds = Bounds::EMPTY;
        Self::add_aabb_to_bounds(&mut bounds, [[x0, y0, 0.0], [x1, y1, h.max(1.0)]]);
        bounds
    }

    pub(crate) fn all_parts_bounds(&self) -> Bounds {
        let mut bounds = Bounds::EMPTY;
        for inst in &self.job.instances {
            if !self.job.is_instance_visible(inst) {
                continue;
            }
            if let Some(proto) = self.job.part(inst.part_id) {
                Self::add_aabb_to_bounds(&mut bounds, inst.mesh_world_bounds(&proto.mesh));
            }
        }
        bounds
    }

    pub(crate) fn selected_parts_bounds(&self) -> Bounds {
        let mut bounds = Bounds::EMPTY;
        if let Some(aabb) = crate::viewport::combined_world_bounds(&self.job, &self.selected_set) {
            Self::add_aabb_to_bounds(&mut bounds, aabb);
        }
        bounds
    }

    fn fit_and_status(&mut self, bounds: &Bounds, msg: &str) {
        if self.camera.fit_aspect(bounds, self.viewport_aspect) {
            self.status = msg.to_owned();
        }
    }

    pub(crate) fn zoom_to_all_parts(&mut self) {
        let bounds = self.all_parts_bounds();
        self.fit_and_status(&bounds, "Zoomed to all parts");
    }

    pub(crate) fn zoom_to_selected(&mut self) {
        let bounds = self.selected_parts_bounds();
        self.fit_and_status(&bounds, "Zoomed to selected part(s)");
    }

    pub(crate) fn zoom_to_platform(&mut self) {
        let bounds = self.platform_bounds();
        self.fit_and_status(&bounds, "Zoomed to platform");
    }

    pub(crate) fn zoom_to_all(&mut self) {
        let mut bounds = self.platform_bounds();
        let parts = self.all_parts_bounds();
        if !parts.is_empty() {
            bounds.add(parts.min);
            bounds.add(parts.max);
        }
        if let Some(zone) = &self.job.no_build_zone
            && zone.visible
        {
            Self::add_aabb_to_bounds(&mut bounds, zone.world_bounds());
        }
        if self.camera.fit_aspect(&bounds, self.viewport_aspect) {
            self.status = "Zoomed to all".to_owned();
        }
    }

    pub(crate) fn zoom_to_screen_rect(&mut self, viewport_rect: egui::Rect, sel_rect: egui::Rect) {
        let w = f64::from(viewport_rect.width().max(1.0));
        let h = f64::from(viewport_rect.height().max(1.0));
        let half_h = self.camera.half_height();
        let half_w = half_h * (w / h);
        let dx_ndc = f64::from(sel_rect.center().x - viewport_rect.center().x) / (w * 0.5);
        let dy_ndc = -f64::from(sel_rect.center().y - viewport_rect.center().y) / (h * 0.5);
        let (right, up, _) = self.camera.basis();
        self.camera.target = self.camera.target + right * (dx_ndc * half_w) + up * (dy_ndc * half_h);
        let scale = f64::from(sel_rect.width() / viewport_rect.width().max(1.0))
            .max(f64::from(sel_rect.height() / viewport_rect.height().max(1.0)))
            .clamp(0.02, 1.0);
        self.camera.distance = (self.camera.distance * scale).clamp(15.0, 5000.0);
        self.status = "Zoomed to selection rectangle".to_owned();
    }

    pub(crate) fn draw_edit_bar(&mut self, ui: &mut egui::Ui, _ctx: &egui::Context, t: &Tokens) {
        let running_3d = self.is_nest3d_running();
        draw_toolbar_strip(ui, t, "sls_edit_bar", "sls_edit_scroll", 36.0, "Edit", |ui| {
            ui.add_enabled_ui(!running_3d, |ui| {
                                if icon_label_button(ui, "Move", "move", !self.selected_set.is_empty(), false)
                                    .backing_on_hover_text("Move selected part(s) by relative offset or absolute position (M)")
                                    .clicked()
                                {
                                    self.open_move_dialog();
                                }
                                if icon_label_button(ui, "Scale", "nc_scale", !self.selected_set.is_empty(), false)
                                    .backing_on_hover_text("Scale selected part(s) uniformly or per-axis (Ctrl+S)")
                                    .clicked()
                                {
                                    self.open_scale_dialog();
                                }
                                if icon_label_button(
                                    ui,
                                    "Duplicate",
                                    "nc_duplicate",
                                    !self.selected_set.is_empty() || self.selected.is_some(),
                                    false,
                                )
                                    .backing_on_hover_text("Duplicate selected part(s) in X/Y/Z grid (Ctrl+D)")
                                    .clicked()
                                {
                                    self.open_duplicate_dialog();
                                }
                                if icon_label_button(ui, "Drop Z=0", "nc_drop_floor", self.selected.is_some(), false)
                                    .backing_on_hover_text("Drop selected part to the build floor (Ctrl+Down)")
                                    .clicked()
                                {
                                    self.drop_selected_to_floor();
                                }
                                if icon_label_button(ui, "Delete", "delete", self.selected.is_some(), true)
                                    .backing_on_hover_text("Remove selected instance from build (Del)")
                                    .clicked()
                                {
                                    self.delete_selected();
                                }
                                if icon_label_button(
                                    ui,
                                    "Align",
                                    "nc_align_face",
                                    self.selected.is_some(),
                                    self.align_face_target.is_some(),
                                )
                                .backing_on_hover_text("Select a face on the part to snap its normal to -Z (build floor)")
                                .clicked()
                                    && let Some(sel) = self.selected
                                {
                                    if self.align_face_target.is_some() {
                                        self.clear_align_face_mode();
                                    } else {
                                        self.start_align_face_mode(sel);
                                    }
                                }
                                if icon_label_button(ui, "Shells to Parts", "nc_shells_to_parts", !self.selected_set.is_empty(), false)
                                    .backing_on_hover_text("Split disconnected STL shells in selected part(s) into separate parts")
                                    .clicked()
                                {
                                    let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
                                    self.request_shells_to_parts(ids);
                                }
                                if icon_label_button(ui, "Merge Parts", "nc_merge_parts", self.selected_set.len() >= 2, false)
                                    .backing_on_hover_text("Combine selected parts into a single merged mesh part")
                                    .clicked()
                                {
                                    self.request_merge_selected_parts();
                                }
                                if icon_label_button(ui, "Repair Mesh", "nc_repair_mesh", !self.selected_set.is_empty(), false)
                                    .backing_on_hover_text("Auto-fix non-manifold edges, holes, and inverted normals on selected part(s)")
                                    .clicked()
                                {
                                    self.repair_selected_parts();
                                }
                                if icon_label_button(ui, "Labels", "nc_labels", !self.selected_set.is_empty(), self.label_ui.open)
                                    .backing_on_hover_text("Add extruded or subtracted 3D text labels & running serial numbers")
                                    .clicked()
                                {
                                    self.open_labels_dialog();
                                }
                                if icon_label_button(
                                    ui,
                                    "Boolean",
                                    "nc_boolean",
                                    self.job.instances.len() >= 2 && self.calc_task.is_none(),
                                    self.boolean_ui.open,
                                )
                                .backing_on_hover_text(
                                    "Boolean Union, Subtract (A - B), or Intersect between parts on the build bed",
                                )
                                .clicked()
                                {
                                    self.open_boolean_dialog();
                                }
                                if icon_label_button(
                                    ui,
                                    "Shell",
                                    "nc_shell_lattice",
                                    self.selected_set.len() == 1 && self.calc_task.is_none(),
                                    self.shell_ui.open,
                                )
                                .backing_on_hover_text(
                                    "Hollow the selected part to a uniform wall, or fill it with a gyroid / TPMS lattice",
                                )
                                .clicked()
                                {
                                    self.open_shell_dialog();
                                }
                                if icon_label_button(
                                    ui,
                                    "Z-Comp",
                                    "nc_z_comp",
                                    !self.job.instances.is_empty() && self.calc_task.is_none(),
                                    self.z_comp_ui.open,
                                )
                                .backing_on_hover_text(
                                    "Apply SLS Z-Compensation to trim downward-facing surfaces upward (+Z)",
                                )
                                .clicked()
                                {
                                    if self.z_comp_ui.open {
                                        self.z_comp_ui.open = false;
                                    } else {
                                        self.open_z_comp_dialog();
                                    }
                                }
                                if icon_label_button(
                                    ui,
                                    "Edit Mesh",
                                    "nc_edit_mesh",
                                    !self.job.instances.is_empty() && self.calc_task.is_none(),
                                    self.edit_mesh_ui.open,
                                )
                                .backing_on_hover_text(
                                    "Isolate part, select customer letters/marks, and delete + heal the face",
                                )
                                .clicked()
                                {
                                    if self.edit_mesh_ui.open {
                                        self.close_active_studio();
                                    } else {
                                        self.open_edit_mesh_dialog();
                                    }
                                }
                                if icon_label_button(
                                    ui,
                                    "Move Face",
                                    "nc_move_face",
                                    !self.job.instances.is_empty() && self.calc_task.is_none(),
                                    self.move_face_ui.open,
                                )
                                .backing_on_hover_text(
                                    "Isolate part and resize bores/bosses (insert presets) or offset planar faces",
                                )
                                .clicked()
                                {
                                    if self.move_face_ui.open {
                                        self.close_active_studio();
                                    } else {
                                        self.open_move_face_dialog();
                                    }
                                }
                                if icon_label_button(
                                    ui,
                                    "Reduce",
                                    "nc_repair_mesh",
                                    !self.job.instances.is_empty() && self.calc_task.is_none(),
                                    self.reduce_mesh_ui.open,
                                )
                                .backing_on_hover_text(
                                    "Reduce triangle count of closed mesh(es) using SolidCraft's QEM reducer",
                                )
                                .clicked()
                                {
                                    if self.reduce_mesh_ui.open {
                                        self.reduce_mesh_ui.open = false;
                                    } else {
                                        self.open_reduce_mesh_dialog();
                                    }
                                }
                                if icon_label_button(
                                    ui,
                                    "Cut / Split",
                                    "nc_split_part",
                                    !self.job.instances.is_empty() && self.calc_task.is_none(),
                                    self.split_ui.open,
                                )
                                .backing_on_hover_text(
                                    "Split selected part(s) along World/Local X/Y/Z or a picked Part Plane with optional alignment pins",
                                )
                                .clicked()
                                {
                                    if self.split_ui.open {
                                        self.close_split_dialog();
                                    } else {
                                        self.open_split_dialog();
                                    }
                                }

                                let is_farsoon = self.job.machine.is_farsoon();
                                if icon_label_button(
                                    ui,
                                    "Firewall",
                                    "nc_firewall",
                                    is_farsoon && !self.job.instances.is_empty() && self.calc_task.is_none(),
                                    self.firewall_ui.open,
                                )
                                .backing_on_hover_text(if is_farsoon {
                                    "Generate 1 mm thermal-protection firewall walls along Farsoon bed edges near parts (click preview to delete)"
                                } else {
                                    "Firewall is only available for Farsoon build platforms"
                                })
                                .clicked()
                                {
                                    if self.firewall_ui.open {
                                        self.close_firewall_dialog();
                                    } else {
                                        self.open_firewall_dialog();
                                    }
                                }

            });
        });
    }

    pub(crate) fn draw_analyze_bar(&mut self, ui: &mut egui::Ui, _ctx: &egui::Context, t: &Tokens) {
        draw_toolbar_strip(ui, t, "sls_analyze_bar", "sls_analyze_scroll", 36.0, "Analyze", |ui| {
                            if icon_label_button(
                                ui,
                                "Slice Distribution",
                                "nc_slice_dist",
                                true,
                                self.slice_dist.open,
                            )
                            .backing_on_hover_text(
                                "Toggle collapsible Slice Layer Distribution sidebar (sintered XY area vs Z height)",
                            )
                            .clicked()
                            {
                                self.slice_dist.open = !self.slice_dist.open;
                                if self.slice_dist.open {
                                    self.start_slice_distribution();
                                }
                            }

                            if icon_label_button(
                                ui,
                                "Thermal Map",
                                "nc_thermal_map",
                                true,
                                self.thermal_map_open,
                            )
                            .backing_on_hover_text(
                                "Toggle 3D sintered powder-bed thermal density map (20×20×20 mm local density)",
                            )
                            .clicked()
                            {
                                self.toggle_thermal_map();
                            }

                            if icon_label_button(
                                ui,
                                "Collision Check",
                                "nc_collision",
                                true,
                                self.collision_check_active,
                            )
                            .backing_on_hover_text(
                                "Detect part-to-part collisions & clearance violations with 3D voxel highlight (Ctrl+K)",
                            )
                            .clicked()
                            {
                                self.toggle_collision_check();
                            }

                            if icon_label_button(
                                ui,
                                "Interlock Check",
                                "nc_interlock",
                                true,
                                self.interlock_check_active,
                            )
                            .backing_on_hover_text(
                                "Detect topologically trapped or interlocking parts that cannot separate without colliding",
                            )
                            .clicked()
                            {
                                self.toggle_interlock_check();
                            }

                            if icon_label_button(
                                ui,
                                "Stair Highlight",
                                "nc_stair_highlight",
                                true,
                                self.stair.open,
                            )
                            .backing_on_hover_text(
                                "Highlight shallow-angle faces prone to SLS layer stair-stepping",
                            )
                            .clicked()
                            {
                                self.toggle_stair_highlight();
                            }

                            let z_warn_configured = self.active_machine_z_warning_threshold().is_some();
                            if icon_label_button(
                                ui,
                                "Z Risk Zone",
                                "nc_z_risk_zone",
                                z_warn_configured,
                                z_warn_configured && self.show_z_warning_zone,
                            )
                            .backing_on_hover_text(
                                "Toggle the red hatched Z-height risk zone shadow in the 3D viewport",
                            )
                            .clicked()
                            {
                                self.toggle_z_warning_zone();
                            }

                            let has_sel = !self.selected_set.is_empty();
                            let measure_active = self.measure_ui.open
                                && self.measure_ui.mode
                                    != crate::ui_modals::measure::MeasureToolMode::ThicknessHeatmap;
                            if icon_label_button(
                                ui,
                                "Measure",
                                "nc_measure",
                                has_sel || self.measure_ui.open,
                                measure_active,
                            )
                            .backing_on_hover_text(
                                "Open isolated Measure Studio for point-to-point, edge-to-edge, circular, face-to-face, and wall thickness measurements",
                            )
                            .clicked()
                            {
                                if self.measure_ui.open && measure_active {
                                    self.close_measure_studio();
                                } else {
                                    self.open_measure_studio(None);
                                }
                            }

                            let heatmap_active = self.measure_ui.open
                                && self.measure_ui.mode
                                    == crate::ui_modals::measure::MeasureToolMode::ThicknessHeatmap;
                            if icon_label_button(
                                ui,
                                "Wall Thickness",
                                "nc_wall_thickness",
                                has_sel || self.measure_ui.open,
                                heatmap_active,
                            )
                            .backing_on_hover_text(
                                "Inspect thin walls below critical SLS threshold in Measure Studio",
                            )
                            .clicked()
                            {
                                if self.measure_ui.open && heatmap_active {
                                    self.close_measure_studio();
                                } else {
                                    self.open_measure_studio(Some(
                                        crate::ui_modals::measure::MeasureToolMode::ThicknessHeatmap,
                                    ));
                                }
                            }

                            if icon_label_button(
                                ui,
                                "Compare",
                                "nc_compare",
                                !self.job.instances.is_empty() || self.compare_ui.open,
                                self.compare_ui.open,
                            )
                            .backing_on_hover_text(
                                "Open isolated Compare Meshes Studio (origin-to-origin default, face alignment, deviation heatmap)",
                            )
                            .clicked()
                            {
                                if self.compare_ui.open {
                                    self.close_compare_studio();
                                } else {
                                    self.open_compare_studio();
                                }
                            }

        });
    }

    pub(crate) fn draw_nest_bar(&mut self, ui: &mut egui::Ui, _ctx: &egui::Context, t: &Tokens) {
        let running_3d = self.is_nest3d_running();
        let can_run = !self.job.instances.is_empty() && !running_3d && self.calc_task.is_none();
        draw_toolbar_strip(ui, t, "sls_nest_bar", "sls_nest_scroll", 36.0, "Nest", |ui| {
                            if icon_label_button(
                                ui,
                                "2D Nesting",
                                "nc_nest_2d",
                                can_run,
                                self.nest2d_dialog_open,
                            )
                            .backing_on_hover_text(
                                "Configure and run 2D auto-nesting (To Platform or In Place outside platform)",
                            )
                            .clicked()
                            {
                                self.open_nest2d_dialog();
                            }
                            if icon_label_button(
                                ui,
                                "3D Nesting",
                                "nc_nest_3d",
                                can_run,
                                self.nest3d_dialog_open || running_3d,
                            )
                            .backing_on_hover_text(
                                "3D EDT volumetric packing across the build chamber with interlocking protection",
                            )
                            .clicked()
                            {
                                self.open_nest3d_dialog();
                            }
                            if icon_label_button(
                                ui,
                                "Gravity Settle",
                                "nc_gravity_settle",
                                can_run,
                                self.gravity_settle_dialog_open,
                            )
                            .backing_on_hover_text(
                                "Compact parts downward under physics gravity (V-HACD) preserving clearance and avoiding interlocking",
                            )
                            .clicked()
                            {
                                self.open_gravity_settle_dialog();
                            }
                            StageBar::separator(ui);
                            ui.label(egui::RichText::new("Prepare").strong().color(t.text));
                            if icon_label_button(ui, "Sinterbox", "nc_sinterbox", !self.selected_set.is_empty(), self.sinterbox.open)
                                .backing_on_hover_text("Wrap selected part(s) in a perforated Sinterbox cage with optional 3D label")
                                .clicked()
                            {
                                self.open_sinterbox_dialog();
                            }
                            if icon_label_button(ui, "Sprue Tree", "nc_sprue_tree", !self.selected_set.is_empty(), self.sprue_ui.open)
                                .backing_on_hover_text("Attach tapered breakaway branches and link parts into a radial Wheel or Tree sprue group")
                                .clicked()
                            {
                                self.open_sprue_studio();
                            }
                            if icon_label_button(ui, "AMT Hanger", "nc_amt_hanger", !self.selected_set.is_empty(), self.hanger_ui.open)
                                .backing_on_hover_text("Attach an AMT blast hanger eyelet/hook or multi-part rack bar above selected part(s)")
                                .clicked()
                            {
                                self.open_amt_hanger_dialog();
                            }
        });
    }

    pub(crate) fn draw_nest3d_progress_bar(&mut self, ui: &mut egui::Ui, _ctx: &egui::Context, t: &Tokens) {
        let Some(task) = &self.nest3d_task else {
            return;
        };
        let total = task.latest.total.max(1);
        let done = task.latest.done.min(total);
        let frac = (done as f32 / total as f32).clamp(0.0, 1.0);
        let elapsed = crate::app::format_elapsed_ms(task.started_at.elapsed().as_millis() as u64);
        let label = task.latest.label.clone();
        let best_max_z = task.latest.best_max_z_mm;
        let best_density = task.latest.best_density_pct;
        let best_placed = task.latest.best_placed;
        let best_overflow = task.latest.best_overflow;
        let stopping = task.stop_and_apply.load(std::sync::atomic::Ordering::Relaxed)
            || task.cancel.load(std::sync::atomic::Ordering::Relaxed);

        let mut stop_apply_clicked = false;
        let mut cancel_clicked = false;
        let mut toggle_profiler_clicked = false;
        let profiler_open = self.nest3d_profiler_open;
        show_edge_panel(
            ui,
            Surface::Chrome,
            "sls_nest3d_progress",
            Edge::Bottom,
            t.toolbar,
            |p, f| (p.exact_size(36.0).resizable(false), f),
            |ui| {
                ui.horizontal_centered(|ui| {
                    ui.add(
                        egui::ProgressBar::new(frac)
                            .desired_width(180.0)
                            .animate(true)
                            .text(label),
                    );
                    StageBar::separator(ui);
                    ui.label(
                        egui::RichText::new(format!(
                            "Max Z: {best_max_z:.1} mm   |   Density: {best_density:.2}%   |   Placed: {best_placed}   |   Overflow: {best_overflow}   |   {elapsed}"
                        ))
                        .size(t.font_small)
                        .color(t.text),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.add_enabled_ui(!stopping, |ui| {
                            if button(ui, "Cancel", Button::Small)
                                .backing_on_hover_text("Abort 3D nesting and restore original bed (Esc)")
                                .clicked()
                            {
                                cancel_clicked = true;
                            }
                            if button(ui, "Stop & Apply Best", Button::Primary)
                                .backing_on_hover_text("Stop search early, verify clearance, and commit best layout found")
                                .clicked()
                            {
                                stop_apply_clicked = true;
                            }
                        });
                        let prof_label = if profiler_open {
                            "Hide Profiler"
                        } else {
                            "Show Profiler"
                        };
                        if button(ui, prof_label, Button::Small)
                            .backing_on_hover_text("Toggle live 3D nesting profiler sidebar")
                            .clicked()
                        {
                            toggle_profiler_clicked = true;
                        }
                    });
                });
            },
        );

        if toggle_profiler_clicked {
            self.nest3d_profiler_open = !self.nest3d_profiler_open;
        }
        if cancel_clicked {
            self.request_nest3d_cancel();
        } else if stop_apply_clicked {
            self.request_nest3d_stop_and_apply();
        }
    }

    pub(crate) fn draw_bottom_bar(&self, ui: &mut egui::Ui, _ctx: &egui::Context, t: &Tokens) {
        show_edge_panel(
            ui,
            Surface::Chrome,
            "sls_status_bar",
            Edge::Bottom,
            t.dialog_footer,
            |p, f| (p.exact_size(30.0).resizable(false), f),
            |ui| {
                ui.horizontal_centered(|ui| {
                    if let Some(task) = &self.load_task {
                        let (completed, total, global_frac, _, stage, _) = task.progress.snapshot();
                        ui.add(
                            egui::ProgressBar::new(global_frac)
                                .desired_width(170.0)
                                .text(format!("{completed}/{total} — {stage}")),
                        );
                    } else {
                        ui.label(egui::RichText::new(&self.status).size(t.font_small).color(t.text_dim));
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let [_, _, wz] = self.job.machine.size_mm();
                        let bed = self.job.bed_metrics();
                        let layers = (bed.max_z_mm / 0.1).ceil() as u32;
                        let est_hours = nestcraft_core::report::estimate_build_hours(
                            f64::from(bed.max_z_mm),
                            &self.quoting_config,
                        );
                        let est_time_str = if est_hours <= 0.0 {
                            "—".to_owned()
                        } else {
                            let mins = (est_hours * 60.0).round() as u32;
                            let h = mins / 60;
                            let m = mins % 60;
                            if h > 0 {
                                format!("~{h}h {m:02}m")
                            } else {
                                format!("~{m}m")
                            }
                        };
                        let metrics = format!(
                            "Bed: {} nested ({} unique), {} outside   |   Vol: {:.2} cm³   |   Max Z: {:.1} / {:.0} mm ({layers} layers @ 0.10 mm)   |   Est. Time: {est_time_str}   |   Density: {:.2}%",
                            bed.on_bed_count,
                            bed.on_bed_unique,
                            bed.outside_count,
                            bed.volume_mm3 / 1000.0,
                            bed.max_z_mm,
                            wz,
                            bed.packing_density_pct,
                        );
                        let tooltip = if bed.hidden_count > 0 {
                            format!(
                                "On-bed build summary (visible instances inside machine envelope): nested instances (unique parts) and outside count | sintered volume on bed (cm³) | max Z on bed vs platform height (0.10 mm layers) | estimated build time (Z / {:.1} mm/hr + {:.1} hr setup) | occupied cake density on bed = volume / (W × D × max Z)\n({} hidden instance(s) excluded)",
                                self.quoting_config.build_rate_mm_per_hr,
                                self.quoting_config.setup_hrs,
                                bed.hidden_count
                            )
                        } else {
                            format!(
                                "On-bed build summary (visible instances inside machine envelope): nested instances (unique parts) and outside count | sintered volume on bed (cm³) | max Z on bed vs platform height (0.10 mm layers) | estimated build time (Z / {:.1} mm/hr + {:.1} hr setup) | occupied cake density on bed = volume / (W × D × max Z)",
                                self.quoting_config.build_rate_mm_per_hr,
                                self.quoting_config.setup_hrs,
                            )
                        };
                        ui.label(egui::RichText::new(metrics).size(t.font_small).color(t.text))
                            .backing_on_hover_text(tooltip);
                    });
                });
            },
        );
    }

}
