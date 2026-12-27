use super::centered_modal_window;
use crate::app::*;
use nestcraft_core::model::InstanceId;
use solidcraft_ui_kit::container::BackingTooltipExt as _;
use solidcraft_ui_kit::{
    Button, Segments, StatusTone, button, checkbox_row, row, segmented, status_line,
};

impl NestCraftApp {
    pub(crate) fn draw_color_picker_modal(&mut self, ctx: &egui::Context) {
        if !self.color_picker.open {
            return;
        }
        let mut open = self.color_picker.open;
        let mut close_now = false;
        let mut reset_now = false;
        let mut new_rgb = None;

        centered_modal_window(ctx, "Part Color", &mut open).show(ctx, |ui| {
            let mut c = egui::Color32::from_rgb(
                self.color_picker.rgb[0],
                self.color_picker.rgb[1],
                self.color_picker.rgb[2],
            );
            if egui::color_picker::color_picker_color32(
                ui,
                &mut c,
                egui::color_picker::Alpha::Opaque,
            ) {
                new_rgb = Some([c.r(), c.g(), c.b()]);
            }
            ui.separator();
            ui.horizontal(|ui| {
                if button(ui, "Done", Button::Primary).clicked() {
                    close_now = true;
                }
                if button(ui, "Reset Default", Button::Small).clicked() {
                    reset_now = true;
                }
            });
        });

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            close_now = true;
        }

        if let Some(rgb) = new_rgb {
            self.color_picker.rgb = rgb;
            if !self.color_picker.undo_pushed {
                self.push_undo();
                self.color_picker.undo_pushed = true;
            }
            let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
            for id in ids {
                self.job.set_instance_color(id, Some(rgb));
            }
            self.mark_dirty();
            self.status = format!("Set color #{:02X}{:02X}{:02X}", rgb[0], rgb[1], rgb[2]);
        }

        if reset_now {
            self.set_selected_color(None);
            self.color_picker.open = false;
            self.color_picker.undo_pushed = false;
        } else if close_now || !open {
            self.color_picker.open = false;
            self.color_picker.undo_pushed = false;
        }
    }

    pub(crate) fn draw_rename_part_modal(&mut self, ctx: &egui::Context) {
        if !self.rename_part_dlg.open {
            return;
        }
        let Some(part_id) = self.rename_part_dlg.part_id else {
            self.rename_part_dlg.open = false;
            return;
        };
        if self.job.part(part_id).is_none() {
            self.rename_part_dlg.open = false;
            self.rename_part_dlg.part_id = None;
            return;
        }
        let shared_count = self
            .job
            .instances
            .iter()
            .filter(|i| i.part_id == part_id)
            .count();

        let mut open = self.rename_part_dlg.open;
        let mut apply = false;
        let mut cancel = false;
        let can_apply = !self.rename_part_dlg.name.trim().is_empty();

        super::centered_modal_window(ctx, "Rename Part", &mut open).show(ctx, |ui| {
            let resp = row(ui, "Part Name", |ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut self.rename_part_dlg.name)
                        .desired_width(240.0)
                        .hint_text("Enter part name..."),
                )
            });
            if self.rename_part_dlg.request_focus {
                self.rename_part_dlg.request_focus = false;
                resp.request_focus();
                if let Some(mut state) = egui::TextEdit::load_state(ctx, resp.id) {
                    let len = self.rename_part_dlg.name.chars().count();
                    state.cursor.set_char_range(Some(egui::text::CCursorRange::two(
                        egui::text::CCursor::new(0),
                        egui::text::CCursor::new(len),
                    )));
                    state.store(ctx, resp.id);
                }
            }
            if can_apply && resp.lost_focus() && ctx.input(|i| i.key_pressed(egui::Key::Enter)) {
                apply = true;
            }
            if shared_count > 1 {
                status_line(
                    ui,
                    &format!("Updates all {shared_count} instances of this part."),
                    StatusTone::Dim,
                );
            }
            if !can_apply {
                status_line(ui, "Part name cannot be empty.", StatusTone::Error);
            }

            let (p, c) = super::modal_action_footer(ui, "Rename", can_apply, "Cancel");
            apply |= p;
            cancel |= c;
        });

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            cancel = true;
        }

        if apply {
            let new_name = self.rename_part_dlg.name.clone();
            if self.apply_rename_part(part_id, &new_name) {
                self.rename_part_dlg.open = false;
                self.rename_part_dlg.part_id = None;
            }
        } else if cancel || !open {
            self.rename_part_dlg.open = false;
            self.rename_part_dlg.part_id = None;
        }
    }

    pub(crate) fn draw_duplicate_modal(&mut self, ctx: &egui::Context) {
        let dup_open_id = egui::Id::unique("sls_dup_modal_was_open");
        let dup_buf_id = egui::Id::unique("sls_dup_total_buf");
        if !self.dup.open {
            ctx.data_mut(|d| d.insert_temp(dup_open_id, false));
            return;
        }
        if self.selected_set.is_empty() && self.selected.is_none() {
            self.dup.open = false;
            ctx.data_mut(|d| d.insert_temp(dup_open_id, false));
            return;
        }
        let mut open = self.dup.open;
        let mut apply = false;
        let mut cancel = false;

        let just_opened = ctx.data_mut(|d| {
            let was = d.get_temp::<bool>(dup_open_id).unwrap_or(false);
            d.insert_temp(dup_open_id, true);
            !was
        });

        centered_modal_window(ctx, "Duplicate Parts", &mut open).show(ctx, |ui| {
            let mut buf = if just_opened {
                self.dup.total.max(1).to_string()
            } else {
                ctx.data_mut(|d| d.get_temp::<String>(dup_buf_id).unwrap_or_default())
            };
            let resp = row(ui, "Total Count", |ui| {
                ui.add(egui::TextEdit::singleline(&mut buf).desired_width(64.0))
            });
            if just_opened {
                resp.request_focus();
                if let Some(mut state) = egui::TextEdit::load_state(ctx, resp.id) {
                    let len = buf.chars().count();
                    state.cursor.set_char_range(Some(egui::text::CCursorRange::two(
                        egui::text::CCursor::new(0),
                        egui::text::CCursor::new(len),
                    )));
                    state.store(ctx, resp.id);
                }
            }
            if resp.changed() {
                if let Ok(parsed) = buf.trim().parse::<usize>() {
                    self.dup.total = parsed.clamp(1, 500);
                    self.dup.exact_total = true;
                    self.dup.counts = distribute_compact_grid(self.dup.total, self.dup.axes);
                }
            } else if !resp.has_focus() {
                buf = self.dup.total.max(1).to_string();
            }
            ctx.data_mut(|d| d.insert_temp(dup_buf_id, buf));

            ui.separator();
            let mut axis_changed = false;
            let mut count_changed = false;
            let labels = ["X Axis", "Y Axis", "Z Axis"];
            for (k, label) in labels.iter().enumerate() {
                row(ui, label, |ui| {
                    ui.horizontal(|ui| {
                        if ui.checkbox(&mut self.dup.axes[k], "").changed() {
                            axis_changed = true;
                        }
                        ui.add_enabled_ui(self.dup.axes[k], |ui| {
                            if ui
                                .add(
                                    egui::DragValue::new(&mut self.dup.counts[k])
                                        .range(1..=100)
                                        .prefix("×"),
                                )
                                .changed()
                            {
                                count_changed = true;
                            }
                            ui.add(
                                egui::DragValue::new(&mut self.dup.gap_mm[k])
                                    .range(0.0..=100.0)
                                    .speed(0.25)
                                    .prefix("gap ")
                                    .suffix(" mm"),
                            );
                        });
                    });
                });
            }

            if axis_changed {
                if !self.dup.axes.iter().any(|&a| a) {
                    self.dup.axes[0] = true;
                }
                self.dup.counts = distribute_compact_grid(self.dup.total, self.dup.axes);
            } else if count_changed {
                self.dup.exact_total = false;
                let nx = if self.dup.axes[0] { self.dup.counts[0].max(1) } else { 1 };
                let ny = if self.dup.axes[1] { self.dup.counts[1].max(1) } else { 1 };
                let nz = if self.dup.axes[2] { self.dup.counts[2].max(1) } else { 1 };
                self.dup.total = nx * ny * nz;
            }

            let nx = if self.dup.axes[0] { self.dup.counts[0].max(1) } else { 1 };
            let ny = if self.dup.axes[1] { self.dup.counts[1].max(1) } else { 1 };
            let nz = if self.dup.axes[2] { self.dup.counts[2].max(1) } else { 1 };
            let final_total = if self.dup.exact_total { self.dup.total } else { nx * ny * nz };
            let new_copies = final_total.saturating_sub(1);
            let sel_count = self.selected_set.len().max(usize::from(self.selected.is_some()));
            let summary = if sel_count > 1 {
                format!(
                    "Grid: {nx} × {ny} × {nz} for {sel_count} selected parts — creates {} new instance(s)",
                    new_copies.saturating_mul(sel_count)
                )
            } else {
                format!("Grid: {nx} × {ny} × {nz} — creates {new_copies} new copy(s)")
            };
            status_line(ui, &summary, StatusTone::Dim);

            ui.separator();
            ui.horizontal(|ui| {
                if button(ui, "Duplicate", Button::Primary).clicked() {
                    apply = true;
                }
                if button(ui, "Cancel", Button::Small).clicked() {
                    cancel = true;
                }
            });
        });

        if ctx.input(|i| i.key_pressed(egui::Key::Enter)) {
            apply = true;
        } else if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            cancel = true;
        }

        if apply {
            self.duplicate_selected();
            self.dup.open = false;
        } else if cancel || !open {
            self.dup.open = false;
        }
    }

    pub(crate) fn draw_move_modal(&mut self, ctx: &egui::Context) {
        if !self.move_dlg.open {
            return;
        }
        if self.selected_set.is_empty() {
            self.move_dlg.open = false;
            return;
        }
        let mut open = self.move_dlg.open;
        let mut apply = false;
        let mut cancel = false;

        centered_modal_window(ctx, "Move Selection", &mut open).show(ctx, |ui| {
            let mode_changed = row(ui, "Mode", |ui| {
                ui.push_id("move_mode_seg", |ui| {
                    segmented(
                        ui,
                        &mut self.move_dlg.mode_idx,
                        &["Relative", "Absolute"],
                        Segments {
                            dense: true,
                            ..Default::default()
                        },
                    )
                })
                .inner
            });
            if mode_changed {
                if self.move_dlg.mode_idx == 1 {
                    if let Some(primary) = self.selected
                        && let Some(inst) = self.job.instances.iter().find(|i| i.id == primary)
                    {
                        self.move_dlg.xyz = inst.translation();
                    }
                } else {
                    self.move_dlg.xyz = [0.0, 0.0, 0.0];
                }
            }

            let is_abs = self.move_dlg.mode_idx == 1;
            let (lx, ly, lz) = if is_abs { ("X", "Y", "Z") } else { ("ΔX", "ΔY", "ΔZ") };
            row(ui, lx, |ui| {
                ui.add(egui::DragValue::new(&mut self.move_dlg.xyz[0]).speed(0.5).suffix(" mm"));
            });
            row(ui, ly, |ui| {
                ui.add(egui::DragValue::new(&mut self.move_dlg.xyz[1]).speed(0.5).suffix(" mm"));
            });
            row(ui, lz, |ui| {
                ui.add(egui::DragValue::new(&mut self.move_dlg.xyz[2]).speed(0.5).suffix(" mm"));
            });

            let count = self.selected_set.len();
            let note = if is_abs && count > 1 {
                format!("Moves {count} parts together (anchor to target; Z >= Min Z)")
            } else if is_abs {
                "Moves selected part to target coordinates (Z >= Min Z)".to_owned()
            } else {
                format!("Offsets {count} selected part(s) by delta (Z >= Min Z)")
            };
            status_line(ui, &note, StatusTone::Dim);

            ui.separator();
            ui.horizontal(|ui| {
                if button(ui, "Move", Button::Primary).clicked() {
                    apply = true;
                }
                if button(ui, "Cancel", Button::Small).clicked() {
                    cancel = true;
                }
            });
        });

        if ctx.input(|i| i.key_pressed(egui::Key::Enter)) {
            apply = true;
        } else if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            cancel = true;
        }

        if apply {
            self.apply_move_selection(self.move_dlg.mode_idx == 1, self.move_dlg.xyz);
            self.move_dlg.open = false;
        } else if cancel || !open {
            self.move_dlg.open = false;
        }
    }

    pub(crate) fn draw_scale_modal(&mut self, ctx: &egui::Context) {
        if !self.scale_dlg.open {
            return;
        }
        let mut open = self.scale_dlg.open;
        let mut apply_factors: Option<[f32; 3]> = None;
        let mut reset_scale = false;
        let mut undo_scale = false;
        let mut cancel = false;

        centered_modal_window(ctx, "Scale Part(s)", &mut open).show(ctx, |ui| {
            let mut axis_mode = usize::from(!self.scale_dlg.uniform);
            row(ui, "Axis Mode", |ui| {
                ui.push_id("scale_axis_mode", |ui| {
                    segmented(
                        ui,
                        &mut axis_mode,
                        &["Uniform", "Per-Axis"],
                        Segments {
                            dense: true,
                            ..Default::default()
                        },
                    )
                })
                .inner
            });
            self.scale_dlg.uniform = axis_mode == 0;

            row(ui, "Input Mode", |ui| {
                ui.push_id("scale_input_mode", |ui| {
                    segmented(
                        ui,
                        &mut self.scale_dlg.mode_idx,
                        &["Percent (%)", "Absolute (mm)", "Factor (×)"],
                        Segments {
                            dense: true,
                            ..Default::default()
                        },
                    )
                })
                .inner
            });

            let base = self.scale_dlg.base_dims;
            match self.scale_dlg.mode_idx {
                0 => {
                    if self.scale_dlg.uniform {
                        row(ui, "Scale", |ui| {
                            if ui
                                .add(
                                    egui::DragValue::new(&mut self.scale_dlg.pct[0])
                                        .range(0.1..=10000.0)
                                        .speed(1.0)
                                        .suffix(" %"),
                                )
                                .changed()
                            {
                                let pct = self.scale_dlg.pct[0];
                                let ratio = pct / 100.0;
                                for j in 0..3 {
                                    if j != 0 {
                                        self.scale_dlg.pct[j] = pct;
                                    }
                                    self.scale_dlg.factor[j] = ratio;
                                    self.scale_dlg.abs_mm[j] = (base[j] * ratio).max(0.01);
                                }
                            }
                        });
                    } else {
                        for (k, lbl) in [(0, "X"), (1, "Y"), (2, "Z")] {
                            row(ui, lbl, |ui| {
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut self.scale_dlg.pct[k])
                                            .range(0.1..=10000.0)
                                            .speed(1.0)
                                            .suffix(" %"),
                                    )
                                    .changed()
                                {
                                    let ratio = self.scale_dlg.pct[k] / 100.0;
                                    self.scale_dlg.factor[k] = ratio;
                                    self.scale_dlg.abs_mm[k] = (base[k] * ratio).max(0.01);
                                }
                            });
                        }
                    }
                }
                1 => {
                    for (k, lbl) in [(0, "Size X"), (1, "Size Y"), (2, "Size Z")] {
                        row(ui, lbl, |ui| {
                            if ui
                                .add(
                                    egui::DragValue::new(&mut self.scale_dlg.abs_mm[k])
                                        .range(0.01..=5000.0)
                                        .speed(0.5)
                                        .suffix(" mm"),
                                )
                                .changed()
                            {
                                let ratio = self.scale_dlg.abs_mm[k] / base[k].max(1e-4);
                                if self.scale_dlg.uniform {
                                    for j in 0..3 {
                                        if j != k {
                                            self.scale_dlg.abs_mm[j] = (base[j] * ratio).max(0.01);
                                        }
                                        self.scale_dlg.factor[j] = ratio;
                                        self.scale_dlg.pct[j] = ratio * 100.0;
                                    }
                                    if k > 0 {
                                        ctx.request_repaint();
                                    }
                                } else {
                                    self.scale_dlg.factor[k] = ratio;
                                    self.scale_dlg.pct[k] = ratio * 100.0;
                                }
                            }
                        });
                    }
                }
                _ => {
                    if self.scale_dlg.uniform {
                        row(ui, "Factor", |ui| {
                            if ui
                                .add(
                                    egui::DragValue::new(&mut self.scale_dlg.factor[0])
                                        .range(0.001..=1000.0)
                                        .speed(0.05)
                                        .suffix(" ×"),
                                )
                                .changed()
                            {
                                let ratio = self.scale_dlg.factor[0];
                                for j in 0..3 {
                                    if j != 0 {
                                        self.scale_dlg.factor[j] = ratio;
                                    }
                                    self.scale_dlg.pct[j] = ratio * 100.0;
                                    self.scale_dlg.abs_mm[j] = (base[j] * ratio).max(0.01);
                                }
                            }
                        });
                    } else {
                        for (k, lbl) in [(0, "Factor X"), (1, "Factor Y"), (2, "Factor Z")] {
                            row(ui, lbl, |ui| {
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut self.scale_dlg.factor[k])
                                            .range(0.001..=1000.0)
                                            .speed(0.05)
                                            .suffix(" ×"),
                                    )
                                    .changed()
                                {
                                    let ratio = self.scale_dlg.factor[k];
                                    self.scale_dlg.pct[k] = ratio * 100.0;
                                    self.scale_dlg.abs_mm[k] = (base[k] * ratio).max(0.01);
                                }
                            });
                        }
                    }
                }
            }

            row(ui, "Units Quick", |ui| {
                ui.horizontal(|ui| {
                    if button(ui, "in → mm (×25.4)", Button::Small)
                        .backing_on_hover_text("Convert imperial inches to millimetres (× 25.4)")
                        .clicked()
                    {
                        apply_factors = Some([25.4, 25.4, 25.4]);
                    }
                    if button(ui, "mm → in (÷25.4)", Button::Small)
                        .backing_on_hover_text("Convert millimetres to imperial inches (× 1/25.4)")
                        .clicked()
                    {
                        let inv = 1.0_f32 / 25.4;
                        apply_factors = Some([inv, inv, inv]);
                    }
                });
            });

            if checkbox_row(ui, "scale_keep_open", "Keep Open (Test Final Dim)", self.scale_dlg.keep_open) {
                self.scale_dlg.keep_open = !self.scale_dlg.keep_open;
            }
            let cur_dims = self.selected_primary_dims();
            status_line(
                ui,
                &format!("Current: {:.2} × {:.2} × {:.2} mm", cur_dims[0], cur_dims[1], cur_dims[2]),
                StatusTone::Dim,
            );

            ui.separator();
            ui.horizontal(|ui| {
                if button(ui, "Apply", Button::Primary).clicked() {
                    let f = match self.scale_dlg.mode_idx {
                        0 => [
                            self.scale_dlg.pct[0] / 100.0,
                            self.scale_dlg.pct[1] / 100.0,
                            self.scale_dlg.pct[2] / 100.0,
                        ],
                        1 => [
                            self.scale_dlg.abs_mm[0] / self.scale_dlg.base_dims[0].max(1e-4),
                            self.scale_dlg.abs_mm[1] / self.scale_dlg.base_dims[1].max(1e-4),
                            self.scale_dlg.abs_mm[2] / self.scale_dlg.base_dims[2].max(1e-4),
                        ],
                        _ => self.scale_dlg.factor,
                    };
                    apply_factors = Some(if self.scale_dlg.uniform { [f[0]; 3] } else { f });
                }
                if button(ui, "Reset Scale", Button::Small)
                    .backing_on_hover_text("Reset scale inputs and restore original dimensions")
                    .clicked()
                {
                    reset_scale = true;
                }
                if button(ui, "Close", Button::Small).clicked() {
                    cancel = true;
                }
            });
        });

        if ctx.input(|i| i.modifiers.command && !i.modifiers.shift && i.key_pressed(egui::Key::Z)) {
            undo_scale = true;
        } else if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            cancel = true;
        }

        let reset_scale_inputs = |dlg: &mut ScaleDialogState, dims: [f32; 3]| {
            dlg.pct = [100.0, 100.0, 100.0];
            dlg.factor = [1.0, 1.0, 1.0];
            dlg.abs_mm = dims;
            dlg.base_dims = dims;
        };
        let close_scale = |dlg: &mut ScaleDialogState| {
            dlg.open = false;
            dlg.initial_snapshot = None;
            dlg.applied_in_session = 0;
        };
        if undo_scale {
            if self.scale_dlg.applied_in_session > 0 && self.undo() {
                self.scale_dlg.applied_in_session -= 1;
                let dims = self.selected_primary_dims();
                reset_scale_inputs(&mut self.scale_dlg, dims);
            } else {
                close_scale(&mut self.scale_dlg);
            }
        } else if reset_scale {
            self.reset_scale_in_dialog();
        } else if let Some(factors) = apply_factors {
            self.apply_scale_selection(factors);
            self.scale_dlg.applied_in_session += 1;
            if self.scale_dlg.keep_open {
                let dims = self.selected_primary_dims();
                reset_scale_inputs(&mut self.scale_dlg, dims);
            } else {
                close_scale(&mut self.scale_dlg);
            }
        } else if cancel || !open {
            close_scale(&mut self.scale_dlg);
        }
    }
}
