use super::{centered_modal_window, centered_progress_window, segmented_enum};
use crate::app::*;
use nestcraft_core::model::{BedOrigin, MachineProfile};
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::toast::{self, Extras as ToastExtras, Lead as ToastLead, Place as ToastPlace};
use solidcraft_ui_kit::{
    Action as KitAction, BackingTooltipExt as _, Button, Confirm, Segments, StatusTone,
    Tone as ConfirmTone, button, checkbox_row, row, status_line, value_row,
};

impl NestCraftApp {
    pub(crate) fn draw_drop_overlay(&self, ctx: &egui::Context, rect: egui::Rect, t: &Tokens) {
        let hovered = ctx.input(|i| i.raw.hovered_files.len());
        if hovered == 0 {
            return;
        }
        let painter = ctx.layer_painter(egui::LayerId::new(
            egui::Order::Foreground,
            egui::Id::unique("nestcraft_drop_overlay"),
        ));
        let fill = egui::Color32::from_rgba_unmultiplied(t.panel.r(), t.panel.g(), t.panel.b(), 210);
        painter.rect_filled(rect, 0.0, fill);
        painter.rect_stroke(
            rect.shrink(12.0),
            8.0,
            egui::Stroke::new(2.0, t.form_ink),
            egui::StrokeKind::Inside,
        );
        let label = if hovered == 1 {
            "Drop STL, 3MF, STEP, or XT file to import".to_owned()
        } else {
            format!("Drop {hovered} STL, 3MF, STEP, or XT files to import")
        };
        painter.text(
            rect.center(),
            egui::Align2::CENTER_CENTER,
            label,
            egui::FontId::proportional(t.font_heading + 4.0),
            t.form_ink,
        );
    }

    pub(crate) fn draw_custom_platform_modal(&mut self, ctx: &egui::Context) {
        if !self.custom_machine.open {
            return;
        }
        let mut open = self.custom_machine.open;
        let mut apply = false;
        let mut reset_default = false;
        let mut cancel = false;
        if self.machine_presets.is_empty() {
            return;
        }
        let custom_slot = self.custom_machine_slot();
        let slot = self.active_machine_slot.min(custom_slot);
        let studio = self.active_studio;
        centered_modal_window(ctx, "Configure Machine Platform", &mut open).show(ctx, |ui| {
            row(ui, "Profile Name", |ui| {
                ui.add(egui::TextEdit::singleline(&mut self.custom_machine.name).desired_width(180.0));
            });
            row(ui, "Width X", |ui| {
                ui.add(
                    egui::DragValue::new(&mut self.custom_machine.size_mm[0])
                        .range(10.0..=2000.0)
                        .speed(1.0)
                        .suffix(" mm"),
                );
            });
            row(ui, "Depth Y", |ui| {
                ui.add(
                    egui::DragValue::new(&mut self.custom_machine.size_mm[1])
                        .range(10.0..=2000.0)
                        .speed(1.0)
                        .suffix(" mm"),
                );
            });
            row(ui, "Height Z", |ui| {
                ui.add(
                    egui::DragValue::new(&mut self.custom_machine.size_mm[2])
                        .range(10.0..=2000.0)
                        .speed(1.0)
                        .suffix(" mm"),
                );
            });
            row(ui, "Wall Distance", |ui| {
                ui.add(
                    egui::DragValue::new(&mut self.custom_machine.wall_margin)
                        .range(0.0..=50.0)
                        .speed(0.5)
                        .suffix(" mm"),
                );
            });
            row(ui, "Min Z Floor", |ui| {
                ui.add(
                    egui::DragValue::new(&mut self.custom_machine.min_z)
                        .range(0.0..=100.0)
                        .speed(0.5)
                        .suffix(" mm"),
                );
            });
            row(ui, "Clearance", |ui| {
                ui.add(
                    egui::DragValue::new(&mut self.custom_machine.clearance)
                        .range(0.5..=50.0)
                        .speed(0.25)
                        .suffix(" mm"),
                );
            });
            row(ui, "Origin (0,0,0)", |ui| {
                ui.push_id("cfg_origin_seg", |ui| {
                    segmented_enum(
                        ui,
                        &mut self.custom_machine.bed_origin,
                        &[
                            (BedOrigin::FrontLeft, "Front-Left"),
                            (BedOrigin::Center, "Center"),
                        ],
                        Segments {
                            dense: true,
                            ..Default::default()
                        },
                    )
                });
            });
            if let Some(fixed_id) = slot_fixed_material_id_for_studio(studio, slot) {
                let cur = self.quoting_config.material_name_for_studio(studio, fixed_id);
                value_row(ui, "Material", &cur)
                    .backing_on_hover_text("Fixed material for this machine");
            } else {
                let mat_lbl = match studio {
                    nestcraft_core::studio::ProcessStudio::Sls => "Default Material",
                    nestcraft_core::studio::ProcessStudio::Sla => "Default Resin",
                };
                row(ui, mat_lbl, |ui| {
                    let cur_name = self
                        .quoting_config
                        .material_name_for_studio(studio, &self.custom_machine.material_id);
                    egui::ComboBox::from_id_salt(("cfg_material_combo", studio))
                        .selected_text(&cur_name)
                        .width(180.0)
                        .show_ui(ui, |ui| match studio {
                            nestcraft_core::studio::ProcessStudio::Sls => {
                                for mat in self.quoting_config.materials.iter().filter(|m| m.enabled) {
                                    if ui
                                        .selectable_label(self.custom_machine.material_id == mat.id, &mat.name)
                                        .clicked()
                                    {
                                        self.custom_machine.material_id = mat.id.clone();
                                    }
                                }
                            }
                            nestcraft_core::studio::ProcessStudio::Sla => {
                                for mat in self.quoting_config.sla_materials.iter().filter(|m| m.enabled) {
                                    if ui
                                        .selectable_label(self.custom_machine.material_id == mat.id, &mat.name)
                                        .clicked()
                                    {
                                        self.custom_machine.material_id = mat.id.clone();
                                    }
                                }
                            }
                        });
                });
            }
            if studio.capabilities().z_risk_zone {
                row(ui, "Z Risk Warning", |ui| {
                    ui.checkbox(&mut self.custom_machine.z_warning_enabled, "Enabled");
                    if self.custom_machine.z_warning_enabled {
                        ui.add(
                            egui::DragValue::new(&mut self.custom_machine.z_warning_threshold_mm)
                                .range(10.0..=2000.0)
                                .speed(1.0)
                                .suffix(" mm"),
                        );
                    }
                });
            }
            let trimmed_ip = self.custom_machine.ip_address.trim();
            let ip_valid = trimmed_ip.is_empty() || crate::machine_status::validate_ip(trimmed_ip).is_some();
            row(ui, "IP Address", |ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut self.custom_machine.ip_address)
                        .desired_width(180.0)
                        .hint_text("e.g. 192.115.0.101 (empty = off)"),
                );
            });
            if !ip_valid {
                status_line(ui, "Enter a valid IPv4 or IPv6 address (or leave empty)", StatusTone::Error);
            }
            ui.separator();
            ui.horizontal(|ui| {
                if ui
                    .add_enabled_ui(ip_valid, |ui| button(ui, "Apply", Button::Primary))
                    .inner
                    .clicked()
                {
                    apply = true;
                }
                if slot < custom_slot && button(ui, "Reset Default", Button::Small).clicked() {
                    reset_default = true;
                }
                if button(ui, "Cancel", Button::Small).clicked() {
                    cancel = true;
                }
            });
        });
        if reset_default {
            let defaults = default_machine_presets_for_studio(studio);
            if let Some(d) = defaults.get(slot) {
                self.custom_machine.name = d.name.clone();
                self.custom_machine.size_mm = d.size_mm;
                self.custom_machine.wall_margin = d.wall_margin_mm;
                self.custom_machine.min_z = d.min_z_mm;
                self.custom_machine.clearance = d.clearance_mm;
                self.custom_machine.bed_origin = d.bed_origin;
                self.custom_machine.material_id = d.material_id.clone();
                self.custom_machine.z_warning_enabled = d.z_warning_threshold_mm.is_some();
                self.custom_machine.z_warning_threshold_mm = d.z_warning_threshold_mm.unwrap_or(520.0);
                self.custom_machine.ip_address = d.ip_address.clone().unwrap_or_default();
            }
        } else if apply {
            let clean_machine = MachineProfile::custom(&self.custom_machine.name, self.custom_machine.size_mm);
            let trimmed_ip = self.custom_machine.ip_address.trim();
            let ip_address = if trimmed_ip.is_empty() {
                None
            } else {
                crate::machine_status::validate_ip(trimmed_ip).map(|addr| addr.to_string())
            };
            let prev = self.machine_presets[slot].clone();
            self.machine_presets[slot] = MachinePresetConfig {
                name: clean_machine.name().to_owned(),
                size_mm: clean_machine.size_mm(),
                wall_margin_mm: self.custom_machine.wall_margin,
                min_z_mm: self.custom_machine.min_z,
                clearance_mm: self.custom_machine.clearance,
                bed_origin: self.custom_machine.bed_origin,
                material_id: slot_fixed_material_id_for_studio(studio, slot)
                    .map(str::to_owned)
                    .unwrap_or_else(|| self.custom_machine.material_id.clone()),
                z_warning_threshold_mm: self
                    .custom_machine
                    .z_warning_enabled
                    .then_some(self.custom_machine.z_warning_threshold_mm),
                ip_address,
                layer_height_mm: prev.layer_height_mm,
                supported_layer_heights_mm: prev.supported_layer_heights_mm,
                version: match studio {
                    nestcraft_core::studio::ProcessStudio::Sls => CURRENT_MACHINE_PRESET_VERSION,
                    nestcraft_core::studio::ProcessStudio::Sla => CURRENT_SLA_MACHINE_PRESET_VERSION,
                },
            };
            if let Some(dir) = nestcraft_data_dir()
                && let Err(e) = save_machine_presets_for_studio(&dir, studio, &self.machine_presets)
            {
                self.status = e;
            }
            self.machine_ping.force_refresh();
            self.apply_machine_slot(slot);
            self.custom_machine.open = false;
        } else if cancel || !open {
            self.custom_machine.open = false;
        }
    }

    pub(crate) fn draw_export_stl_modal(&mut self, ctx: &egui::Context) {
        if !self.export_stl.open {
            return;
        }
        let mut open = self.export_stl.open;
        let mut do_export = false;
        let mut cancel = false;

        centered_modal_window(ctx, "Export Individual STLs", &mut open).show(ctx, |ui| {
            let mut scope_changed = false;
            row(ui, "Scope", |ui| {
                scope_changed = ui
                    .push_id("export_stl_scope", |ui| {
                        segmented_enum(
                            ui,
                            &mut self.export_stl.selected_only,
                            &[(false, "Inside Machine"), (true, "Selected Only")],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    })
                    .inner;
            });
            if scope_changed {
                self.export_stl.collision_error = None;
            }

            row(ui, "Prefix (ASCII)", |ui| {
                if ui
                    .add(
                        egui::TextEdit::singleline(&mut self.export_stl.prefix)
                            .desired_width(180.0)
                            .hint_text("e.g. batch1_"),
                    )
                    .changed()
                {
                    self.export_stl.prefix = sanitize_ascii_filename_part(&self.export_stl.prefix);
                }
            });
            row(ui, "Suffix (ASCII)", |ui| {
                if ui
                    .add(
                        egui::TextEdit::singleline(&mut self.export_stl.suffix)
                            .desired_width(180.0)
                            .hint_text("e.g. _placed"),
                    )
                    .changed()
                {
                    self.export_stl.suffix = sanitize_ascii_filename_part(&self.export_stl.suffix);
                }
            });
            if checkbox_row(ui, "exp_stl_id", "Include Instance #ID", self.export_stl.include_id) {
                self.export_stl.include_id = !self.export_stl.include_id;
            }
            if checkbox_row(
                ui,
                "exp_stl_tf",
                "Apply Bed Transform",
                self.export_stl.apply_transform,
            ) {
                self.export_stl.apply_transform = !self.export_stl.apply_transform;
            }

            let sample_name = self
                .job
                .parts
                .first()
                .map(|p| p.name.as_str())
                .unwrap_or("part");
            let sample_id = self.job.instances.first().map(|i| i.id.0).unwrap_or(1);
            let preview_stem = format_export_stl_stem(
                &self.export_stl.prefix,
                sample_name,
                sample_id,
                self.export_stl.include_id,
                &self.export_stl.suffix,
            );
            status_line(ui, &format!("Preview: {preview_stem}.stl"), StatusTone::Dim);
            if let Some(err) = &self.export_stl.collision_error {
                ui.add_space(4.0);
                status_line(ui, err, StatusTone::Error);
            }

            let (p, c) = super::modal_action_footer(ui, "Export to Folder...", true, "Cancel");
            do_export = p;
            cancel = c;
        });

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            cancel = true;
        }

        if do_export {
            match self.check_export_stl_bed_collisions() {
                Err((msg, colliding_ids)) => {
                    self.export_stl.collision_error = Some(msg.clone());
                    self.status = msg;
                    if self.scene_cache.collision_ids != colliding_ids {
                        self.scene_cache.collision_ids = colliding_ids;
                        self.mark_dirty();
                    }
                }
                Ok(()) => {
                    self.export_stl.collision_error = None;
                    if let Some(dir) = rfd::FileDialog::new().pick_folder() {
                        match self.start_export_individual_stls(dir, ctx) {
                            Ok(()) => {
                                self.export_stl.open = false;
                            }
                            Err(e) => {
                                self.export_stl.collision_error = Some(e.clone());
                                self.status = e;
                            }
                        }
                    }
                }
            }
        } else if cancel || !open {
            self.export_stl.open = false;
            self.export_stl.collision_error = None;
        }
    }

    pub(crate) fn draw_below_zero_import_modal(&mut self, ctx: &egui::Context) {
        if self.below_zero_import_dialog.is_empty() {
            return;
        }
        let count = self.below_zero_import_dialog.len();
        let lowest_z = self
            .below_zero_import_dialog
            .iter()
            .map(|(_, z)| *z)
            .fold(f32::INFINITY, f32::min);

        let (closed, action) = Confirm::new(
            egui::Id::unique("sls_below_zero_import_confirm"),
            "warning",
            "Imported Part(s) Below Z = 0",
        )
        .tone(ConfirmTone::Warning)
        .actions("Reset Z = 0 (Keep XY)", "Keep Model Location", None)
        .show(ctx, true, |ui| {
            status_line(
                ui,
                &format!("{count} imported part(s) extend below Z = 0 (lowest Z: {lowest_z:.2} mm)."),
                StatusTone::Error,
            );
            ui.add_space(4.0);
            ui.label("Keep the imported model location, or reset Z = 0 while keeping XY?");
        });

        match action {
            KitAction::Ok => self.reset_below_zero_imported_parts(),
            KitAction::Cancel => {
                self.below_zero_import_dialog.clear();
                self.status = format!("Kept imported model location for {count} part(s) below Z = 0");
            }
            _ if closed => {
                self.below_zero_import_dialog.clear();
                self.status = format!("Kept imported model location for {count} part(s) below Z = 0");
            }
            _ => {}
        }
    }

    pub(crate) fn draw_thin_wall_warning_banner(&mut self, ctx: &egui::Context, t: &Tokens) {
        if self.thin_wall_warnings.is_empty() {
            self.thin_wall_warning_since = None;
            return;
        }
        let ttl = crate::app::THIN_WALL_WARNING_TTL;
        let since = *self
            .thin_wall_warning_since
            .get_or_insert_with(std::time::Instant::now);
        let elapsed = since.elapsed();
        if elapsed >= ttl {
            self.thin_wall_warnings.clear();
            self.thin_wall_warning_since = None;
            return;
        }
        ctx.request_repaint_after(ttl - elapsed);
        let count = self.thin_wall_warnings.len();
        let min_mm = self
            .thin_wall_warnings
            .iter()
            .map(|(_, _, mm)| *mm)
            .fold(f32::INFINITY, f32::min);
        let first_name = self.thin_wall_warnings[0].1.as_str();
        let summary = if count == 1 {
            format!(
                "Thin wall (< {:.1} mm) detected in '{}' (min {:.2} mm)",
                nestcraft_core::measure::IMPORT_THIN_WALL_THRESHOLD_MM,
                first_name,
                min_mm,
            )
        } else {
            format!(
                "Thin walls (< {:.1} mm) detected in {count} imported parts (min {:.2} mm)",
                nestcraft_core::measure::IMPORT_THIN_WALL_THRESHOLD_MM,
                min_mm,
            )
        };

        let mut open_heatmap = false;
        let mut dismiss = false;

        egui::Area::new(egui::Id::NULL.with("sls_thin_wall_import_banner"))
            .anchor(egui::Align2::CENTER_TOP, [0.0, 52.0])
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                egui::Frame::NONE
                    .fill(t.dialog_footer)
                    .stroke(egui::Stroke::new(1.5, t.warning))
                    .corner_radius(6.0)
                    .inner_margin(egui::Margin::symmetric(12, 8))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(
                                egui::RichText::new(summary)
                                    .size(t.font_small)
                                    .color(t.warning)
                                    .strong(),
                            );
                            ui.add_space(6.0);
                            if button(ui, "Wall Heatmap", Button::Primary).clicked() {
                                open_heatmap = true;
                            }
                            if button(ui, "Dismiss", Button::Small).clicked() {
                                dismiss = true;
                            }
                        });
                    });
            });

        if open_heatmap {
            let ids: Vec<nestcraft_core::model::InstanceId> = self
                .thin_wall_warnings
                .iter()
                .map(|(id, _, _)| *id)
                .filter(|id| self.job.instances.iter().any(|i| i.id == *id))
                .collect();
            self.thin_wall_warnings.clear();
            self.thin_wall_warning_since = None;
            if !ids.is_empty() {
                self.select_instances(&ids);
                self.open_measure_studio(Some(
                    crate::ui_modals::measure::MeasureToolMode::ThicknessHeatmap,
                ));
            }
        } else if dismiss {
            self.thin_wall_warnings.clear();
            self.thin_wall_warning_since = None;
        }
    }

    pub(crate) fn draw_load_progress_modal(&self, ctx: &egui::Context) {
        let Some(task) = &self.load_task else {
            return;
        };
        let (completed, total, global_frac, file_frac, file_stage, workers) =
            task.progress.snapshot();
        let global_label = if workers > 1 && total > 1 {
            format!("Overall: {completed} of {total} file(s) ({workers} threads)")
        } else {
            format!("Overall: {completed} of {total} file(s)")
        };
        draw_two_tier_progress_modal(
            ctx,
            "Importing Parts",
            &global_label,
            global_frac,
            &file_stage,
            file_frac,
        );
    }

    pub(crate) fn draw_export_stl_progress_modal(&self, ctx: &egui::Context) {
        let Some(task) = &self.export_stl_task else {
            return;
        };
        let (completed, total, global_frac, file_frac, file_stage, workers) =
            task.progress.snapshot();
        let global_label = if workers > 1 && total > 1 {
            format!("Overall: {completed} of {total} file(s) ({workers} threads)")
        } else {
            format!("Overall: {completed} of {total} file(s)")
        };
        draw_two_tier_progress_modal(
            ctx,
            "Exporting STLs",
            &global_label,
            global_frac,
            &file_stage,
            file_frac,
        );
    }

    pub(crate) fn draw_save_progress_modal(&self, ctx: &egui::Context, _t: &Tokens) {
        if let Some(task) = &self.save_task {
            let permille = task
                .progress_permille
                .load(std::sync::atomic::Ordering::Relaxed)
                .min(1000);
            let frac = (permille as f32 / 1000.0).clamp(0.0, 1.0);
            let stage = task
                .stage
                .lock()
                .ok()
                .map(|s| s.clone())
                .unwrap_or_else(|| "Saving...".to_owned());
            draw_progress_modal(ctx, "Saving Job", &stage, frac, true, Some(&task.file_name));
        } else if let Some((msg, is_error, at)) = &self.save_hint {
            let ttl = std::time::Duration::from_millis(2500);
            let elapsed = at.elapsed();
            if elapsed < ttl {
                ctx.request_repaint_after(ttl - elapsed);
                let screen = ctx.content_rect();
                let free = egui::Rect::from_min_max(
                    screen.min,
                    egui::pos2(screen.max.x, (screen.max.y - 40.0).max(screen.min.y)),
                );
                egui::Area::new(egui::Id::unique("sls_save_hint"))
                    .fixed_pos(free.min)
                    .interactable(false)
                    .order(egui::Order::Foreground)
                    .show(ctx, |ui| {
                        let _ = toast::show(
                            ui,
                            free,
                            ToastPlace::Centre,
                            msg.clone(),
                            ToastLead::Dot(*is_error),
                            &[],
                            ToastExtras::default(),
                        );
                    });
            }
        }
    }

    pub(crate) fn draw_keep_delete_modal(&mut self, ctx: &egui::Context) {
        let Some(action) = self.pending_keep_delete.clone() else {
            return;
        };
        let (title, summary) = match &action {
            KeepOrDeleteAction::SplitShells(ids) => (
                "Split Shells",
                format!(
                    "Split {} selected part(s) into separate shell parts.\nKeep or delete the original part(s)?",
                    ids.len()
                ),
            ),
            KeepOrDeleteAction::MergeSelected(ids) => (
                "Merge Parts",
                format!(
                    "Merge {} selected parts into a single combined part.\nKeep or delete the original parts?",
                    ids.len()
                ),
            ),
        };
        let (closed, kit_action) = Confirm::new(
            egui::Id::unique("sls_keep_delete_confirm"),
            "mesh_body",
            title,
        )
        .tone(ConfirmTone::Info)
        .actions("Keep Original", "Cancel", Some("Delete Original"))
        .secondary_left()
        .show(ctx, true, |ui| {
            ui.label(summary);
        });
        match kit_action {
            KitAction::Ok => {
                self.pending_keep_delete = None;
                match action {
                    KeepOrDeleteAction::SplitShells(ids) => self.shells_to_parts_for_with_keep(ids, true),
                    KeepOrDeleteAction::MergeSelected(ids) => self.merge_selected_parts_with_keep(&ids, true),
                }
            }
            KitAction::Apply => {
                self.pending_keep_delete = None;
                match action {
                    KeepOrDeleteAction::SplitShells(ids) => self.shells_to_parts_for_with_keep(ids, false),
                    KeepOrDeleteAction::MergeSelected(ids) => self.merge_selected_parts_with_keep(&ids, false),
                }
            }
            KitAction::Cancel => self.pending_keep_delete = None,
            _ if closed => self.pending_keep_delete = None,
            _ => {}
        }
    }

    pub(crate) fn draw_calc_progress_modal(&self, ctx: &egui::Context) {
        let Some(task) = &self.calc_task else {
            return;
        };
        if !task.show_progress {
            return;
        }
        let total = task.total.load(std::sync::atomic::Ordering::Relaxed).max(1);
        let done = task.completed.load(std::sync::atomic::Ordering::Relaxed).min(total);
        let frac = (done as f32 / total as f32).clamp(0.0, 1.0);
        let elapsed = crate::app::format_elapsed_ms(task.started_at.elapsed().as_millis() as u64);
        let stage = task
            .stage
            .try_lock()
            .ok()
            .filter(|s| !s.is_empty())
            .map(|s| s.clone());
        let (label, show_percentage, subtitle) = match stage {
            Some(stage_text) => {
                let sub = if total > 1 {
                    format!("{done}/{total} complete ({:.0}%) · {elapsed} elapsed", frac * 100.0)
                } else {
                    format!("{elapsed} elapsed")
                };
                (stage_text, total > 1, sub)
            }
            None => (
                format!("Calculating... {done}/{total} ({:.0}%)", frac * 100.0),
                false,
                format!("{elapsed} elapsed"),
            ),
        };
        draw_progress_modal(ctx, &task.title, &label, frac, show_percentage, Some(&subtitle));
    }
}

fn draw_two_tier_progress_modal(
    ctx: &egui::Context,
    title: &str,
    global_label: &str,
    global_frac: f32,
    file_label: &str,
    file_frac: f32,
) {
    let width = 340.0;
    centered_progress_window(ctx, title)
        .id(egui::Id::unique(format!("nestcraft_progress_modal:{title}")))
        .show(ctx, |ui| {
        ui.set_min_width(width);
        ui.label(global_label);
        ui.add_space(4.0);
        ui.add(
            egui::ProgressBar::new(global_frac)
                .show_percentage()
                .animate(true)
                .desired_width(width),
        );
        ui.add_space(8.0);
        status_line(ui, file_label, StatusTone::Dim);
        ui.add_space(4.0);
        ui.add(
            egui::ProgressBar::new(file_frac)
                .show_percentage()
                .animate(true)
                .desired_width(width),
        );
    });
}

fn draw_progress_modal(
    ctx: &egui::Context,
    title: &str,
    label: &str,
    frac: f32,
    show_percentage: bool,
    subtitle: Option<&str>,
) {
    let width = if subtitle.is_some() { 340.0 } else { 280.0 };
    centered_progress_window(ctx, title)
        .id(egui::Id::unique(format!("nestcraft_progress_modal:{title}")))
        .show(ctx, |ui| {
        ui.set_min_width(width);
        ui.label(label);
        ui.add_space(6.0);
        let mut bar = egui::ProgressBar::new(frac)
            .animate(true)
            .desired_width(width);
        if show_percentage {
            bar = bar.show_percentage();
        }
        ui.add(bar);
        if let Some(sub) = subtitle {
            ui.add_space(4.0);
            status_line(ui, sub, StatusTone::Dim);
        }
    });
}
