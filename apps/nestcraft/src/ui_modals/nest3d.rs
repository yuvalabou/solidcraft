use super::centered_modal_window;
use crate::app::*;
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::BackingTooltipExt as _;
use solidcraft_ui_kit::{Button, button, checkbox_row, row};

impl NestCraftApp {
    pub(crate) fn draw_nest3d_modal(&mut self, ctx: &egui::Context) {
        if !self.nest3d_dialog_open {
            return;
        }
        use nestcraft_core::nest3d::{
            ClearanceMode, Nest3dPreset, auto_fit_nest3d_resolution, estimate_nest3d_memory,
        };
        use nestcraft_core::voxel::{CpuBudget, XyRotationStep, ZRotationStep};

        let mut open = self.nest3d_dialog_open;
        let mut run_now = false;
        let mut close_now = false;
        let t = Tokens::get();

        let [_, _, machine_z] = self.job.machine.size_mm();
        let min_z_floor = self.nest3d_config.min_z_mm.max(0.0);
        let max_z_ceiling =
            (machine_z - self.job.wall_margin_mm.max(0.0)).max(min_z_floor + 1.0);
        let has_selection = !self.selected_set.is_empty();

        let max_body_h = (ctx.content_rect().height() - 190.0).clamp(240.0, 560.0);

        centered_modal_window(ctx, "3D Auto-Nest Configuration", &mut open)
            .default_width(420.0)
            .max_width(420.0)
            .show(ctx, |ui| {
                ui.set_width(420.0);
                egui::ScrollArea::vertical()
                    .id_salt("nest3d_body_scroll")
                    .max_height(max_body_h)
                    .auto_shrink([false, true])
                    .show(ui, |ui| {
                        // Primary controls (compact tier)
                        let mut preset = self.nest3d_config.preset;
                        if super::dense_segmented_enum_row(
                            ui,
                            "nest3d_preset_seg",
                            "Preset",
                            &mut preset,
                            &[
                                (Nest3dPreset::Fast, "Fast"),
                                (Nest3dPreset::Balanced, "Balanced"),
                                (Nest3dPreset::Refined, "Refined"),
                                (Nest3dPreset::Custom, "Custom"),
                            ],
                        ) {
                            self.nest3d_config.apply_preset(preset);
                        }
                        super::scope_segmented_row(
                            ui,
                            "nest3d_scope_seg",
                            &mut self.nest3d_config.selected_only,
                            has_selection,
                        );
                        super::tooltip_toggle_row(
                            ui,
                            "nest3d_keep_in_bounds",
                            "Keep Parts Inside Build Volume Fixed",
                            "Never move, rotate, or re-pack parts already inside the raw machine build envelope",
                            &mut self.nest3d_config.keep_in_bounds_fixed,
                        );

                        if super::adaptive_clearance_row(
                            ui,
                            self.nest3d_config.clearance_mode,
                            &mut self.nest3d_config.min_distance_mm,
                            &mut self.nest3d_config.adaptive_max_distance_mm,
                        ) {
                            self.nest3d_config.preset = Nest3dPreset::Custom;
                        }

                        row(ui, "Resolution", |ui| {
                            ui.horizontal(|ui| {
                                ui.label(egui::RichText::new("Fine").small().color(t.text_dim));
                                if ui
                                    .add(
                                        egui::Slider::new(
                                            &mut self.nest3d_config.resolution_mm,
                                            2.0..=5.0,
                                        )
                                        .step_by(0.5)
                                        .suffix(" mm"),
                                    )
                                    .changed()
                                {
                                    self.nest3d_config.preset = Nest3dPreset::Custom;
                                }
                                ui.label(egui::RichText::new("Fast").small().color(t.text_dim));
                            });
                        });
                        row(ui, "Quick Snap", |ui| {
                            ui.horizontal(|ui| {
                                for (lbl, val) in
                                    [("Fine 2.0", 2.0_f32), ("Balanced 2.5", 2.5), ("Fast 4.0", 4.0)]
                                {
                                    if ui
                                        .selectable_label(
                                            (self.nest3d_config.resolution_mm - val).abs() < 0.05,
                                            lbl,
                                        )
                                        .clicked()
                                    {
                                        self.nest3d_config.resolution_mm = val;
                                        self.nest3d_config.preset = Nest3dPreset::Custom;
                                    }
                                }
                            });
                        });

                        let default_max_z = self.nest3d_default_max_z_limit_mm();
                        if super::optional_some_drag_row(
                            ui,
                            "Z Ceiling",
                            "Limit Max Z",
                            &mut self.nest3d_config.max_z_limit_mm,
                            default_max_z,
                            (min_z_floor + 1.0)..=max_z_ceiling,
                            1.0,
                            " mm",
                        ) {
                            self.sync_nest3d_ceiling_overlay();
                        }

                        if solidcraft_ui_kit::with_row_label_tooltip(
                            ui,
                            "Allows nesting inside open cavities while rejecting trapped interlocking parts",
                            |ui| {
                                checkbox_row(
                                    ui,
                                    "nest3d_prevent_interlock",
                                    "Prevent Interlocking (verify escape path)",
                                    self.nest3d_config.prevent_interlocking,
                                )
                            },
                        ) {
                            self.nest3d_config.prevent_interlocking =
                                !self.nest3d_config.prevent_interlocking;
                        }

                        // Live memory estimate + sysinfo guardrail
                        let est = estimate_nest3d_memory(
                            &self.job,
                            &self.nest3d_config,
                            Some(&self.selected_set),
                        );
                        let half_avail =
                            (self.nest3d_sys_avail_ram_bytes / 2).max(256 * 1024 * 1024) as usize;
                        let soft_cap = self
                            .nest3d_config
                            .max_memory_bytes
                            .map_or(half_avail, |u| u.min(half_avail));
                        let est_mb = est.total_bytes as f64 / (1024.0 * 1024.0);
                        let cap_mb = soft_cap as f64 / (1024.0 * 1024.0);
                        let ram_warn = est.total_bytes > soft_cap;
                        row(ui, "Est. RAM", |ui| {
                            ui.horizontal(|ui| {
                                ui.label(
                                    egui::RichText::new(format!(
                                        "~{est_mb:.1} MB (budget {cap_mb:.0} MB)"
                                    ))
                                    .small()
                                    .color(if ram_warn { t.error } else { t.text_dim }),
                                );
                                if ram_warn
                                    && button(ui, "Auto-Fit Resolution", Button::Small)
                                        .backing_on_hover_text(
                                            "Coarsen voxel resolution to stay within safe RAM budget",
                                        )
                                        .clicked()
                                {
                                    self.nest3d_config.resolution_mm = auto_fit_nest3d_resolution(
                                        &self.job,
                                        &self.nest3d_config,
                                        Some(&self.selected_set),
                                        soft_cap,
                                    );
                                    self.nest3d_config.preset = Nest3dPreset::Custom;
                                }
                            });
                        });

                        row(ui, "Time Budget", |ui| {
                            ui.horizontal(|ui| {
                                let mut limited = self.nest3d_config.time_limit_secs > 0.0;
                                if ui.checkbox(&mut limited, "Limit").changed() {
                                    self.nest3d_config.time_limit_secs =
                                        if limited { 45.0 } else { 0.0 };
                                    self.nest3d_config.preset = Nest3dPreset::Custom;
                                }
                                if limited {
                                    if ui
                                        .add(
                                            egui::DragValue::new(
                                                &mut self.nest3d_config.time_limit_secs,
                                            )
                                            .range(1.0..=3600.0)
                                            .speed(1.0)
                                            .suffix(" s"),
                                        )
                                        .changed()
                                    {
                                        self.nest3d_config.preset = Nest3dPreset::Custom;
                                    }
                                } else {
                                    ui.label(
                                        egui::RichText::new("Unlimited (Stop/Esc to cancel)")
                                            .small()
                                            .color(t.text_dim),
                                    );
                                }
                            });
                        });

                        solidcraft_ui_kit::with_row_label_tooltip(
                            ui,
                            "Max seconds to place a single part in BLBF before setting it aside into overflow",
                            |ui| {
                                row(ui, "Per-Part Timeout", |ui| {
                                    ui.horizontal(|ui| {
                                        let mut limited =
                                            self.nest3d_config.part_time_limit_secs > 0.0;
                                        if ui.checkbox(&mut limited, "Limit").changed() {
                                            self.nest3d_config.part_time_limit_secs =
                                                if limited { 20.0 } else { 0.0 };
                                        }
                                        if limited {
                                            ui.add(
                                                egui::DragValue::new(
                                                    &mut self.nest3d_config.part_time_limit_secs,
                                                )
                                                .range(1.0..=3600.0)
                                                .speed(1.0)
                                                .suffix(" s"),
                                            );
                                        } else {
                                            ui.label(
                                                egui::RichText::new("Unlimited")
                                                    .small()
                                                    .color(t.text_dim),
                                            );
                                        }
                                    });
                                });
                            },
                        );

                        ui.add_space(4.0);
                        let adv = egui::CollapsingHeader::new("Advanced Options")
                            .id_salt("nest3d_adv_hdr")
                            .default_open(self.nest3d_advanced_open)
                            .show(ui, |ui| {
                                super::dense_segmented_enum_row(
                                    ui,
                                    "nest3d_cl_mode",
                                    "Clearance Mode",
                                    &mut self.nest3d_config.clearance_mode,
                                    &[
                                        (ClearanceMode::Fixed, "Fixed"),
                                        (ClearanceMode::AdaptiveByPartMass, "Adaptive (Mass)"),
                                    ],
                                );
                                super::optional_drag_row(
                                    ui,
                                    "Separate Z Gap",
                                    "Enable",
                                    &mut self.nest3d_config.separate_z_distance,
                                    &mut self.nest3d_config.min_z_distance_mm,
                                    0.0..=25.0,
                                    0.25,
                                    " mm",
                                );

                                row(ui, "Min Z", |ui| {
                                    ui.add(
                                        egui::DragValue::new(&mut self.nest3d_config.min_z_mm)
                                            .range(0.0..=100.0)
                                            .speed(0.5)
                                            .suffix(" mm"),
                                    );
                                });

                                solidcraft_ui_kit::with_row_label_tooltip(
                                    ui,
                                    "Per-Part respects each part's rotation lock (capped by the XY/Z sliders); Override All applies the XY/Z sliders to all movable parts",
                                    |ui| {
                                        super::dense_segmented_enum_row(
                                            ui,
                                            "nest3d_orient_free",
                                            "Orientation",
                                            &mut self.nest3d_config.respect_part_constraints,
                                            &[(true, "Per-Part"), (false, "Override All")],
                                        );
                                    },
                                );

                                row(ui, "XY Rotation", |ui| {
                                    ui.horizontal(|ui| {
                                        let mut xy_idx =
                                            self.nest3d_config.xy_rotation_step.slider_index();
                                        let label = self.nest3d_config.xy_rotation_step.label();
                                        if ui
                                            .add(
                                                egui::Slider::new(&mut xy_idx, 0..=4)
                                                    .show_value(false),
                                            )
                                            .backing_on_hover_text(
                                                "XY tilt step (0° locks X/Y tilt; 90° = 6 faces; 45°/30° = tilted orientations)",
                                            )
                                            .changed()
                                        {
                                            self.nest3d_config.xy_rotation_step =
                                                XyRotationStep::from_slider_index(xy_idx);
                                            self.nest3d_config.preset = Nest3dPreset::Custom;
                                        }
                                        ui.label(
                                            egui::RichText::new(label).small().color(t.text_dim),
                                        );
                                    });
                                });

                                row(ui, "Z Rotation", |ui| {
                                    ui.horizontal(|ui| {
                                        let mut z_idx =
                                            self.nest3d_config.z_rotation_step.slider_index();
                                        let label = self.nest3d_config.z_rotation_step.label();
                                        if ui
                                            .add(
                                                egui::Slider::new(&mut z_idx, 0..=5)
                                                    .show_value(false),
                                            )
                                            .backing_on_hover_text(
                                                "Z-axis yaw step (0° locks Z rotation; 180° -> 15° increases yaw density)",
                                            )
                                            .changed()
                                        {
                                            self.nest3d_config.z_rotation_step =
                                                ZRotationStep::from_slider_index(z_idx);
                                            self.nest3d_config.preset = Nest3dPreset::Custom;
                                        }
                                        ui.label(
                                            egui::RichText::new(label).small().color(t.text_dim),
                                        );
                                    });
                                });

                                if self.nest3d_config.xy_rotation_step != XyRotationStep::Locked0 {
                                    super::toggle_row(
                                        ui,
                                        "nest3d_pca_align",
                                        "PCA / OBB Pre-Alignment",
                                        &mut self.nest3d_config.use_pca_prealign,
                                    );
                                }
                                super::toggle_row(
                                    ui,
                                    "nest3d_open_cavities",
                                    "Allow Open-Cavity Nesting",
                                    &mut self.nest3d_config.allow_open_cavities,
                                );
                                super::toggle_row(
                                    ui,
                                    "nest3d_avoid_nbz",
                                    "Avoid enabled No-Build Zone",
                                    &mut self.nest3d_config.avoid_no_build_zone,
                                );
                                super::toggle_row(
                                    ui,
                                    "nest3d_gravity_after",
                                    "Gravity Settle After Nest",
                                    &mut self.nest3d_config.gravity_settle_after,
                                );
                                if self.nest3d_config.gravity_settle_after {
                                    let xy_tilt_locked = matches!(
                                        self.nest3d_config.xy_rotation_step,
                                        XyRotationStep::Locked0 | XyRotationStep::Deg180
                                    );
                                    let z_locked = self.nest3d_config.z_rotation_step
                                        == ZRotationStep::Locked0;
                                    let (micro_label, micro_tip) = if xy_tilt_locked && z_locked {
                                        (
                                            "Micro-Tilt",
                                            "Rotation is locked by both XY and Z sliders (0°/180° XY, 0° Z)",
                                        )
                                    } else if xy_tilt_locked {
                                        (
                                            "Micro-Yaw (Z)",
                                            "X/Y tilt is locked to avoid stair-stepping (XY is 0° or 180°); micro-rotation applies to Z-axis yaw only",
                                        )
                                    } else {
                                        (
                                            "Micro-Tilt",
                                            "Allow small X/Y/Z micro-rotations during gravity settling",
                                        )
                                    };
                                    ui.add_enabled_ui(!(xy_tilt_locked && z_locked), |ui| {
                                        solidcraft_ui_kit::with_row_label_tooltip(
                                            ui,
                                            micro_tip,
                                            |ui| {
                                                super::optional_drag_row(
                                                    ui,
                                                    micro_label,
                                                    "Enable",
                                                    &mut self.nest3d_config.allow_micro_rotations,
                                                    &mut self.nest3d_config.max_tilt_deg,
                                                    0.0..=15.0,
                                                    0.5,
                                                    "°",
                                                );
                                            },
                                        );
                                    });
                                }
                                super::dense_segmented_enum_row(
                                    ui,
                                    "nest3d_cpu_seg",
                                    "CPU Threads",
                                    &mut self.nest3d_config.cpu_budget,
                                    &[
                                        (CpuBudget::Quiet, "Quiet 50%"),
                                        (CpuBudget::Balanced, "Balanced 75%"),
                                        (CpuBudget::Max, "Max All-1"),
                                    ],
                                );
                            });
                        self.nest3d_advanced_open = adv.body_returned.is_some();
                    });

                if let Some(res) = &self.nest3d_last_result {
                    ui.add_space(4.0);
                    ui.label(
                        egui::RichText::new(format!(
                            "Last run: {} placed, {} overflow | Max Z {:.1} mm | {:.2}% density ({})",
                            res.placed_count,
                            res.overflow_count,
                            res.max_z_mm,
                            res.packing_density_pct,
                            crate::app::format_elapsed_ms(res.elapsed_ms)
                        ))
                        .small()
                        .color(if res.overflow_count > 0 {
                            t.error
                        } else {
                            t.accent
                        }),
                    );
                }

                if let Some(profile) = &self.nest3d_profile {
                    ui.add_space(4.0);
                    let part_names: std::collections::HashMap<nestcraft_core::model::PartId, String> = self
                        .job
                        .parts
                        .iter()
                        .map(|p| (p.id, p.name.clone()))
                        .collect();
                    egui::CollapsingHeader::new("Profiler & Timing Graph")
                        .id_salt("nest3d_profiler_hdr")
                        .default_open(false)
                        .show(ui, |ui| {
                            super::nest3d_profiler::draw_nest3d_profiler(
                                ui,
                                profile,
                                &part_names,
                                &mut self.nest3d_profiler_ui,
                            );
                        });
                }

                ui.separator();
                ui.horizontal(|ui| {
                    if !self.is_nest3d_running()
                        && self.calc_task.is_none()
                        && button(ui, "Run 3D Nest", Button::Primary).clicked()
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
            self.start_nest3d(ctx);
        } else if close_now || !open {
            self.nest3d_dialog_open = false;
            self.sync_nest3d_ceiling_overlay();
        }
    }
}
