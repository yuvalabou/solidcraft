use super::{centered_modal_window, centered_progress_window, segmented_enum};
use crate::app::*;
use nestcraft_core::model::{BedOrigin, MachineProfile};
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Surface};
use solidcraft_ui_kit::{
    Button, Segments, StatusTone, button, checkbox_row, row, status_line, value_row,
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
            "Drop STL or 3MF file to import".to_owned()
        } else {
            format!("Drop {hovered} STL or 3MF files to import")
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
        let slot = self.active_machine_slot.min(MACHINE_SLOT_COUNT - 1);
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
            if let Some(fixed_id) = slot_fixed_material_id(slot) {
                let cur = self.quoting_config.material_entry_by_id(fixed_id);
                value_row(ui, "Material", &cur.name)
                    .backing_on_hover_text("Fixed material for this machine");
            } else {
                row(ui, "Default Material", |ui| {
                    let cur = self.quoting_config.material_entry_by_id(&self.custom_machine.material_id);
                    egui::ComboBox::from_id_salt("cfg_material_combo")
                        .selected_text(&cur.name)
                        .width(180.0)
                        .show_ui(ui, |ui| {
                            for mat in self.quoting_config.materials.iter().filter(|m| m.enabled) {
                                if ui
                                    .selectable_label(self.custom_machine.material_id == mat.id, &mat.name)
                                    .clicked()
                                {
                                    self.custom_machine.material_id = mat.id.clone();
                                }
                            }
                        });
                });
            }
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
            ui.separator();
            ui.horizontal(|ui| {
                if button(ui, "Apply", Button::Primary).clicked() {
                    apply = true;
                }
                if slot < CUSTOM_MACHINE_SLOT && button(ui, "Reset Default", Button::Small).clicked() {
                    reset_default = true;
                }
                if button(ui, "Cancel", Button::Small).clicked() {
                    cancel = true;
                }
            });
        });
        if reset_default {
            let defaults = default_machine_presets();
            let d = &defaults[slot];
            self.custom_machine.name = d.name.clone();
            self.custom_machine.size_mm = d.size_mm;
            self.custom_machine.wall_margin = d.wall_margin_mm;
            self.custom_machine.min_z = d.min_z_mm;
            self.custom_machine.clearance = d.clearance_mm;
            self.custom_machine.bed_origin = d.bed_origin;
            self.custom_machine.material_id = d.material_id.clone();
            self.custom_machine.z_warning_enabled = d.z_warning_threshold_mm.is_some();
            self.custom_machine.z_warning_threshold_mm = d.z_warning_threshold_mm.unwrap_or(520.0);
        } else if apply {
            let clean_machine = MachineProfile::custom(&self.custom_machine.name, self.custom_machine.size_mm);
            self.machine_presets[slot] = MachinePresetConfig {
                name: clean_machine.name().to_owned(),
                size_mm: clean_machine.size_mm(),
                wall_margin_mm: self.custom_machine.wall_margin,
                min_z_mm: self.custom_machine.min_z,
                clearance_mm: self.custom_machine.clearance,
                bed_origin: self.custom_machine.bed_origin,
                material_id: slot_fixed_material_id(slot)
                    .map(str::to_owned)
                    .unwrap_or_else(|| self.custom_machine.material_id.clone()),
                z_warning_threshold_mm: self
                    .custom_machine
                    .z_warning_enabled
                    .then_some(self.custom_machine.z_warning_threshold_mm),
                version: CURRENT_MACHINE_PRESET_VERSION,
            };
            if let Some(dir) = nestcraft_data_dir()
                && let Err(e) = save_machine_presets_to_dir(&dir, &self.machine_presets)
            {
                self.status = e;
            }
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
            ui.separator();
            ui.horizontal(|ui| {
                if button(ui, "Export to Folder...", Button::Primary).clicked() {
                    do_export = true;
                }
                if button(ui, "Cancel", Button::Small).clicked() {
                    cancel = true;
                }
            });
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
                        match self.export_individual_stls(&dir) {
                            Ok(n) => {
                                self.status = format!("Exported {n} STL file(s) to {}", dir.display());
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

        let mut open = true;
        let mut reset_zero = false;
        let mut keep_location = false;

        centered_modal_window(ctx, "Imported Part(s) Below Z = 0", &mut open).show(ctx, |ui| {
            status_line(
                ui,
                &format!("{count} imported part(s) extend below Z = 0 (lowest Z: {lowest_z:.2} mm)."),
                StatusTone::Error,
            );
            ui.add_space(4.0);
            ui.label("Keep the imported model location, or reset Z = 0 while keeping XY?");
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
            ui.separator();
            ui.horizontal(|ui| {
                if button(ui, "Reset Z = 0 (Keep XY)", Button::Primary).clicked() {
                    reset_zero = true;
                }
                if button(ui, "Keep Model Location", Button::Small).clicked() {
                    keep_location = true;
                }
            });
        });

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            keep_location = true;
        }

        if reset_zero {
            self.reset_below_zero_imported_parts();
        } else if keep_location || !open {
            self.below_zero_import_dialog.clear();
            self.status = format!("Kept imported model location for {count} part(s) below Z = 0");
        }
    }

    pub(crate) fn draw_thin_wall_warning_banner(&mut self, ctx: &egui::Context, t: &Tokens) {
        if self.thin_wall_warnings.is_empty() {
            return;
        }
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
            if !ids.is_empty() {
                self.select_instances(&ids);
                self.open_measure_studio(Some(
                    crate::ui_modals::measure::MeasureToolMode::ThicknessHeatmap,
                ));
            }
        } else if dismiss {
            self.thin_wall_warnings.clear();
        }
    }

    pub(crate) fn draw_load_progress_modal(&self, ctx: &egui::Context) {
        let Some(task) = &self.load_task else {
            return;
        };
        let frac = if task.total > 0 {
            (task.completed as f32 / task.total as f32).clamp(0.0, 1.0)
        } else {
            0.0
        };
        centered_progress_window(ctx, "Loading").show(ctx, |ui| {
            ui.set_min_width(320.0);
            ui.label(&task.current_label);
            ui.add_space(6.0);
            ui.add(
                egui::ProgressBar::new(frac)
                    .show_percentage()
                    .animate(true)
                    .desired_width(320.0),
            );
            ui.add_space(4.0);
            status_line(
                ui,
                &format!("{} of {} file(s) processed", task.completed, task.total),
                StatusTone::Dim,
            );
        });
    }

    pub(crate) fn draw_save_progress_modal(&self, ctx: &egui::Context, t: &Tokens) {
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
            centered_progress_window(ctx, "Saving Job").show(ctx, |ui| {
                ui.set_min_width(320.0);
                ui.label(&stage);
                ui.add_space(6.0);
                ui.add(
                    egui::ProgressBar::new(frac)
                        .show_percentage()
                        .animate(true)
                        .desired_width(320.0),
                );
                ui.add_space(4.0);
                status_line(ui, &task.file_name, StatusTone::Dim);
            });
        } else if let Some((msg, is_error, at)) = &self.save_hint {
            let ttl = std::time::Duration::from_millis(2500);
            let elapsed = at.elapsed();
            if elapsed < ttl {
                ctx.request_repaint_after(ttl - elapsed);
                let stroke_color = if *is_error { t.form_error } else { t.accent };
                Container::new(ctx, Surface::Toast)
                    .area(egui::Id::unique("sls_save_hint"))
                    .anchor(egui::Align2::CENTER_BOTTOM, egui::vec2(0.0, -40.0))
                    .interactable(false)
                    .order(egui::Order::Foreground)
                    .show(ctx, |ui| {
                        let frame = Container::new(ctx, Surface::Toast)
                            .edge_frame(t.panel)
                            .stroke(egui::Stroke::new(1.0, stroke_color))
                            .corner_radius(t.radius_md)
                            .inner_margin(egui::Margin::symmetric(14, 8));
                        Container::show_backing(ui, frame, |ui| {
                            ui.label(egui::RichText::new(msg).color(t.text).strong());
                        });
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
        let mut open = true;
        let mut choice: Option<bool> = None;
        let mut cancel = false;
        centered_modal_window(ctx, title, &mut open).show(ctx, |ui| {
            ui.label(summary);
            ui.add_space(10.0);
            ui.horizontal(|ui| {
                if button(ui, "Keep Original", Button::Primary).clicked() {
                    choice = Some(true);
                }
                if button(ui, "Delete Original", Button::Small).clicked() {
                    choice = Some(false);
                }
                if button(ui, "Cancel", Button::Small).clicked() {
                    cancel = true;
                }
            });
        });
        if let Some(keep) = choice {
            self.pending_keep_delete = None;
            match action {
                KeepOrDeleteAction::SplitShells(ids) => self.shells_to_parts_for_with_keep(ids, keep),
                KeepOrDeleteAction::MergeSelected(ids) => self.merge_selected_parts_with_keep(&ids, keep),
            }
        } else if cancel || !open {
            self.pending_keep_delete = None;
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
        centered_progress_window(ctx, &task.title).show(ctx, |ui| {
            ui.label(format!("Calculating... {done}/{total} ({:.0}%)", frac * 100.0));
            ui.add(egui::ProgressBar::new(frac).animate(true).desired_width(280.0));
        });
    }
}
