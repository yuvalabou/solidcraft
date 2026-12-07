use super::centered_modal_window;
use crate::app::*;
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::{Button, button, checkbox_row, row};

impl NestCraftApp {
    pub(crate) fn draw_gravity_settle_modal(&mut self, ctx: &egui::Context) {
        if !self.gravity_settle_dialog_open {
            return;
        }
        use nestcraft_core::compact::SettleDirection;
        use nestcraft_core::nest3d::ClearanceMode;

        let mut open = self.gravity_settle_dialog_open;
        let mut run_now = false;
        let mut close_now = false;
        let t = Tokens::get();

        let [_, _, machine_z] = self.job.machine.size_mm();
        let min_z_floor = self.gravity_settle_config.min_z_mm.max(0.0);
        let max_z_ceiling =
            (machine_z - self.job.wall_margin_mm.max(0.0)).max(min_z_floor + 1.0);
        let has_selection = !self.selected_set.is_empty();

        let max_body_h = (ctx.content_rect().height() - 190.0).clamp(240.0, 520.0);

        centered_modal_window(ctx, "Gravity Settle / Compact", &mut open)
            .default_width(400.0)
            .max_width(400.0)
            .show(ctx, |ui| {
                ui.set_width(400.0);
                egui::ScrollArea::vertical()
                    .id_salt("gravity_settle_body_scroll")
                    .max_height(max_body_h)
                    .auto_shrink([false, true])
                    .show(ui, |ui| {
                        super::dense_segmented_enum_row(
                            ui,
                            "gravity_settle_dir_seg",
                            "Direction",
                            &mut self.gravity_settle_config.direction,
                            &[
                                (SettleDirection::DownZ, "Down -Z"),
                                (SettleDirection::DownZPlusInwardXY, "Down -Z + Inward XY"),
                            ],
                        );
                        super::scope_segmented_row(
                            ui,
                            "gravity_settle_scope_seg",
                            &mut self.gravity_settle_config.selected_only,
                            has_selection,
                        );
                        if solidcraft_ui_kit::with_row_label_tooltip(
                            ui,
                            "Never move or rotate parts already inside the raw machine build envelope",
                            |ui| {
                                checkbox_row(
                                    ui,
                                    "gravity_settle_keep_in_bounds",
                                    "Keep Parts Inside Build Volume Fixed",
                                    self.gravity_settle_config.keep_in_bounds_fixed,
                                )
                            },
                        ) {
                            self.gravity_settle_config.keep_in_bounds_fixed =
                                !self.gravity_settle_config.keep_in_bounds_fixed;
                        }

                        super::dense_segmented_enum_row(
                            ui,
                            "gravity_settle_cm_seg",
                            "Clearance Mode",
                            &mut self.gravity_settle_config.clearance_mode,
                            &[
                                (ClearanceMode::Fixed, "Fixed"),
                                (ClearanceMode::AdaptiveByPartMass, "Adaptive by Part Mass"),
                            ],
                        );

                        row(ui, "Min Distance", |ui| {
                            ui.horizontal(|ui| {
                                let min_drag = ui.add(
                                    egui::DragValue::new(
                                        &mut self.gravity_settle_config.min_distance_mm,
                                    )
                                    .range(0.0..=25.0)
                                    .speed(0.25)
                                    .suffix(" mm"),
                                );
                                if min_drag.changed()
                                    && self.gravity_settle_config.adaptive_max_distance_mm
                                        < self.gravity_settle_config.min_distance_mm
                                {
                                    self.gravity_settle_config.adaptive_max_distance_mm =
                                        self.gravity_settle_config.min_distance_mm;
                                }
                                if self.gravity_settle_config.clearance_mode
                                    == ClearanceMode::AdaptiveByPartMass
                                {
                                    ui.label("↔ Max");
                                    let min_d = self.gravity_settle_config.min_distance_mm;
                                    ui.add(
                                        egui::DragValue::new(
                                            &mut self
                                                .gravity_settle_config
                                                .adaptive_max_distance_mm,
                                        )
                                        .range(min_d..=25.0)
                                        .speed(0.25)
                                        .suffix(" mm"),
                                    );
                                }
                            });
                        });

                        super::optional_drag_row(
                            ui,
                            "Z Distance",
                            "Separate Z",
                            &mut self.gravity_settle_config.separate_z_distance,
                            &mut self.gravity_settle_config.min_z_distance_mm,
                            0.0..=25.0,
                            0.25,
                            " mm",
                        );

                        row(ui, "Min Z", |ui| {
                            ui.add(
                                egui::DragValue::new(&mut self.gravity_settle_config.min_z_mm)
                                    .range(0.0..=max_z_ceiling)
                                    .speed(0.5)
                                    .suffix(" mm"),
                            );
                        });

                        row(ui, "Z Ceiling", |ui| {
                            ui.horizontal(|ui| {
                                let mut has_cap =
                                    self.gravity_settle_config.max_z_limit_mm.is_some();
                                if ui.checkbox(&mut has_cap, "Limit Max Z").changed() {
                                    self.gravity_settle_config.max_z_limit_mm = if has_cap {
                                        Some(max_z_ceiling)
                                    } else {
                                        None
                                    };
                                }
                                if let Some(ref mut cap) = self.gravity_settle_config.max_z_limit_mm
                                {
                                    ui.add(
                                        egui::DragValue::new(cap)
                                            .range((min_z_floor + 1.0)..=max_z_ceiling)
                                            .speed(1.0)
                                            .suffix(" mm"),
                                    );
                                }
                            });
                        });

                        super::optional_drag_row(
                            ui,
                            "Micro-Tilt",
                            "Allow Micro-Rotations",
                            &mut self.gravity_settle_config.allow_micro_rotations,
                            &mut self.gravity_settle_config.max_tilt_deg,
                            0.5..=25.0,
                            0.5,
                            "°",
                        );
                        super::toggle_row(
                            ui,
                            "gravity_settle_prevent_interlock",
                            "Prevent Interlocking (verify escape path after settle)",
                            &mut self.gravity_settle_config.prevent_interlocking,
                        );
                        super::toggle_row(
                            ui,
                            "gravity_settle_avoid_nbz",
                            "Avoid enabled No-Build Zone",
                            &mut self.gravity_settle_config.avoid_no_build_zone,
                        );

                        row(ui, "Budget", |ui| {
                            ui.horizontal(|ui| {
                                ui.label("Steps");
                                ui.add(
                                    egui::DragValue::new(&mut self.gravity_settle_config.max_steps)
                                        .range(30..=1000)
                                        .speed(10.0),
                                );
                                ui.label("Time");
                                ui.add(
                                    egui::DragValue::new(
                                        &mut self.gravity_settle_config.time_limit_secs,
                                    )
                                    .range(0.5..=60.0)
                                    .speed(0.5)
                                    .suffix(" s"),
                                );
                            });
                        });
                    });

                if let Some(res) = &self.gravity_settle_last_result {
                    ui.add_space(4.0);
                    ui.label(
                        egui::RichText::new(format!(
                            "Last settle: {} moved, {} rolled back | Max Z {:.1} -> {:.1} mm (-{:.1} mm, {} ms)",
                            res.moved_count,
                            res.rolled_back_count,
                            res.max_z_before_mm,
                            res.max_z_after_mm,
                            res.z_reduction_mm,
                            res.elapsed_ms
                        ))
                        .small()
                        .color(if res.rolled_back_count > 0 {
                            t.text_dim
                        } else {
                            t.accent
                        }),
                    );
                }

                ui.separator();
                ui.horizontal(|ui| {
                    if !self.is_nest3d_running()
                        && self.calc_task.is_none()
                        && button(ui, "Run Gravity Settle", Button::Primary).clicked()
                    {
                        run_now = true;
                    }
                    if button(ui, "Close", Button::Small).clicked() {
                        close_now = true;
                    }
                });
            });

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            close_now = true;
        }

        if run_now {
            self.start_gravity_settle(ctx);
        } else if close_now || !open {
            self.gravity_settle_dialog_open = false;
        }
    }
}
