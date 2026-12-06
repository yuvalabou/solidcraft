use super::centered_modal_window;
use crate::app::*;
use nestcraft_core::model::InstanceId;
use nestcraft_core::sinterbox;
use solidcraft_ui_kit::container::BackingTooltipExt as _;
use solidcraft_ui_kit::{
    Button, Segments, StatusTone, button, checkbox_row, row, segmented, status_line,
};

impl NestCraftApp {
    pub(crate) fn draw_sinterbox_modal(&mut self, ctx: &egui::Context) {
        if !self.sinterbox.open {
            return;
        }
        if self.selected_set.is_empty() {
            self.sinterbox.open = false;
            return;
        }

        let mut open = self.sinterbox.open;
        let mut apply = false;
        let mut cancel = false;
        let mut switch_to_dup = false;
        let selected_ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        let single_selected = selected_ids.len() == 1;

        centered_modal_window(ctx, "Create Sinterbox", &mut open).show(ctx, |ui| {
            if single_selected {
                status_line(
                    ui,
                    "Only 1 part is selected. Multiply into a batch before boxing?",
                    StatusTone::Warning,
                );
                row(ui, "Copies", |ui| {
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut self.sinterbox.single_copies)
                                .range(1..=200)
                                .speed(0.2)
                                .prefix("×"),
                        );
                        for preset in [1usize, 4, 6, 9, 12] {
                            let lbl = if preset == 1 {
                                "1".to_owned()
                            } else {
                                format!("×{preset}")
                            };
                            let tone = if self.sinterbox.single_copies == preset {
                                Button::Primary
                            } else {
                                Button::Small
                            };
                            if button(ui, &lbl, tone).clicked() {
                                self.sinterbox.single_copies = preset;
                            }
                        }
                    });
                });
                if self.sinterbox.single_copies > 1 {
                    let grid = distribute_compact_grid(self.sinterbox.single_copies, [true, true, false]);
                    row(ui, "Part Gap", |ui| {
                        ui.horizontal(|ui| {
                            ui.add(
                                egui::DragValue::new(&mut self.sinterbox.single_gap)
                                    .range(0.0..=50.0)
                                    .speed(0.25)
                                    .suffix(" mm"),
                            );
                            status_line(
                                ui,
                                &format!("Grid: {} × {} × {}", grid[0], grid[1], grid[2]),
                                StatusTone::Dim,
                            );
                        });
                    });
                }
                row(ui, "Custom Grid", |ui| {
                    if button(ui, "Open Duplicate Dialog...", Button::Small).clicked() {
                        switch_to_dup = true;
                    }
                });
                ui.separator();
            }

            row(ui, "Cage Shape", |ui| {
                ui.push_id("sinterbox_shape_seg", |ui| {
                    segmented(
                        ui,
                        &mut self.sinterbox.shape_idx,
                        &["Box", "Tight Fit"],
                        Segments {
                            dense: true,
                            ..Default::default()
                        },
                    )
                })
                .inner
            });

            row(ui, "Inner Distance", |ui| {
                ui.add(
                    egui::DragValue::new(&mut self.sinterbox.inner_clearance)
                        .range(0.2..=50.0)
                        .speed(0.25)
                        .suffix(" mm"),
                )
                .backing_on_hover_text("Clearance between enclosed parts and inner cage walls");
            });

            let sim_grid = (single_selected && self.sinterbox.single_copies > 1).then(|| {
                (
                    distribute_compact_grid(self.sinterbox.single_copies, [true, true, false]),
                    self.sinterbox.single_gap,
                )
            });
            let cfg_preview = self.current_sinterbox_config();
            let metrics = sinterbox::preview_sinterbox_metrics(
                &self.job,
                &selected_ids,
                &cfg_preview,
                sim_grid,
            )
            .ok();

            row(ui, "Window Size", |ui| {
                ui.horizontal(|ui| {
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.sinterbox.window_mm)
                                .range(1.0..=100.0)
                                .speed(0.25)
                                .suffix(" mm"),
                        )
                        .changed()
                    {
                        self.sinterbox.window_auto = false;
                        if self.sinterbox.bar_auto {
                            self.sinterbox.bar_mm =
                                sinterbox::recommended_bar_thickness_mm(self.sinterbox.window_mm);
                        }
                    }
                    if let Some(ref m) = metrics
                        && button(ui, "Auto", Button::Small)
                            .backing_on_hover_text("Set diagonal-safe window size from smallest part XYZ")
                            .clicked()
                    {
                        self.sinterbox.window_mm = m.recommended_window_mm;
                        self.sinterbox.window_auto = true;
                        if self.sinterbox.bar_auto {
                            self.sinterbox.bar_mm =
                                sinterbox::recommended_bar_thickness_mm(self.sinterbox.window_mm);
                        }
                    }
                });
            });

            if let Some(ref m) = metrics {
                if m.window_exceeds_safe_limit {
                    status_line(
                        ui,
                        &format!(
                            "Warning: {:.1} mm window diagonal ({:.1} mm) >= smallest part dim ({:.1} mm); part may slip out!",
                            self.sinterbox.window_mm,
                            self.sinterbox.window_mm * std::f32::consts::SQRT_2,
                            m.min_part_dim_mm
                        ),
                        StatusTone::Warning,
                    );
                } else {
                    status_line(
                        ui,
                        &format!(
                            "Smallest part XYZ: {:.1} mm → Safe window: {:.1} mm",
                            m.min_part_dim_mm, m.recommended_window_mm
                        ),
                        StatusTone::Dim,
                    );
                }
            }

            row(ui, "Bar Thickness", |ui| {
                ui.horizontal(|ui| {
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.sinterbox.bar_mm)
                                .range(0.5..=5.0)
                                .speed(0.05)
                                .suffix(" mm"),
                        )
                        .changed()
                    {
                        self.sinterbox.bar_auto = false;
                    }
                    if button(ui, "Auto (0.8–1.0)", Button::Small)
                        .backing_on_hover_text("0.80 mm for small windows (prevents sintering shut) up to 1.00 mm")
                        .clicked()
                    {
                        self.sinterbox.bar_mm =
                            sinterbox::recommended_bar_thickness_mm(self.sinterbox.window_mm);
                        self.sinterbox.bar_auto = true;
                    }
                });
            });

            ui.separator();
            if checkbox_row(ui, "sinterbox_label_en", "Add 3D Label", self.sinterbox.label_enabled) {
                self.sinterbox.label_enabled = !self.sinterbox.label_enabled;
            }
            if self.sinterbox.label_enabled {
                row(ui, "Label Text", |ui| {
                    if ui
                        .add(egui::TextEdit::singleline(&mut self.sinterbox.label_text).desired_width(180.0))
                        .changed()
                        && !self.sinterbox.group_name_edited
                    {
                        let trimmed = self.sinterbox.label_text.trim();
                        self.sinterbox.group_name = if trimmed.is_empty() {
                            format!("Sinterbox #{}", self.job.groups.len() + 1)
                        } else {
                            format!("Sinterbox: {trimmed}")
                        };
                    }
                });
                row(ui, "Label Panel", |ui| {
                    let options = [
                        "Auto (Largest)",
                        "Top (+Z)",
                        "Front (-Y)",
                        "Right (+X)",
                        "Back (+Y)",
                        "Left (-X)",
                        "Bottom (-Z)",
                    ];
                    let selected_lbl = options[self.sinterbox.label_panel_idx.min(options.len() - 1)];
                    egui::ComboBox::from_id_salt("sinterbox_panel_combo")
                        .selected_text(selected_lbl)
                        .show_ui(ui, |ui| {
                            for (idx, opt) in options.iter().enumerate() {
                                ui.selectable_value(&mut self.sinterbox.label_panel_idx, idx, *opt);
                            }
                        });
                });
                row(ui, "Emboss Depth", |ui| {
                    ui.add(
                        egui::DragValue::new(&mut self.sinterbox.label_depth)
                            .range(0.2..=3.0)
                            .speed(0.05)
                            .suffix(" mm"),
                    );
                });
            }

            ui.separator();
            row(ui, "Group Name", |ui| {
                if ui
                    .add(egui::TextEdit::singleline(&mut self.sinterbox.group_name).desired_width(180.0))
                    .changed()
                {
                    self.sinterbox.group_name_edited = true;
                }
            });
            if checkbox_row(ui, "sinterbox_transp", "50% Transparent Cage", self.sinterbox.transparent) {
                self.sinterbox.transparent = !self.sinterbox.transparent;
            }

            if let Some(ref m) = metrics {
                status_line(
                    ui,
                    &format!(
                        "Cage: {:.1}×{:.1}×{:.1} mm · Panel: {} ({:.1}×{:.1} mm)",
                        m.outer_size_mm[0],
                        m.outer_size_mm[1],
                        m.outer_size_mm[2],
                        m.chosen_panel.display_name(),
                        m.chosen_panel_size_mm[0],
                        m.chosen_panel_size_mm[1],
                    ),
                    StatusTone::Dim,
                );
            }

            ui.separator();
            ui.horizontal(|ui| {
                if button(ui, "Create Sinterbox", Button::Primary).clicked() {
                    apply = true;
                }
                if button(ui, "Cancel", Button::Small).clicked() {
                    cancel = true;
                }
            });
        });

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            cancel = true;
        } else if !ctx.text_edit_focused() && ctx.input(|i| i.key_pressed(egui::Key::Enter)) {
            apply = true;
        }

        if switch_to_dup {
            self.sinterbox.open = false;
            self.open_duplicate_dialog();
        } else if apply {
            self.apply_create_sinterbox();
            self.sinterbox.open = false;
        } else if cancel || !open {
            self.sinterbox.open = false;
        }
    }
}
