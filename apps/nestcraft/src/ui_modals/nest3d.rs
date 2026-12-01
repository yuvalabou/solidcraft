use super::centered_modal_window;
use crate::app::*;
use nestcraft_core::nest3d::MAX_BLBF_PORTFOLIOS;
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::BackingTooltipExt as _;
use solidcraft_ui_kit::{Button, Segments, button, checkbox_row, row, segmented};

impl NestCraftApp {
    pub(crate) fn draw_nest3d_modal(&mut self, ctx: &egui::Context) {
        if !self.nest3d_dialog_open {
            return;
        }
        use nestcraft_core::nest3d::{
            ClearanceMode, Nest3dOptimizerMode, Nest3dPreset, auto_fit_nest3d_resolution,
            estimate_nest3d_memory,
        };
        use nestcraft_core::voxel::{CpuBudget, XyRotationStep, ZRotationStep};

        let mut open = self.nest3d_dialog_open;
        let mut run_now = false;
        let mut close_now = false;
        let t = Tokens::get();

        let [_, _, machine_z] = self.job.machine.size_mm();
        let min_z_floor = self.nest3d_config.min_z_mm.max(0.0);
        let max_z_ceiling =
            (machine_z - self.nest3d_config.wall_margin_mm.max(0.0)).max(min_z_floor + 1.0);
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
                        row(ui, "Preset", |ui| {
                            let mut p_idx = match self.nest3d_config.preset {
                                Nest3dPreset::Fast => 0,
                                Nest3dPreset::Balanced => 1,
                                Nest3dPreset::Refined => 2,
                                Nest3dPreset::Custom => 3,
                            };
                            if ui
                                .push_id("nest3d_preset_seg", |ui| {
                                    segmented(
                                        ui,
                                        &mut p_idx,
                                        &["Fast", "Balanced", "Refined", "Custom"],
                                        Segments {
                                            dense: true,
                                            ..Default::default()
                                        },
                                    )
                                })
                                .inner
                            {
                                let preset = match p_idx {
                                    0 => Nest3dPreset::Fast,
                                    1 => Nest3dPreset::Balanced,
                                    2 => Nest3dPreset::Refined,
                                    _ => Nest3dPreset::Custom,
                                };
                                self.nest3d_config.apply_preset(preset);
                            }
                        });

                        row(ui, "Scope", |ui| {
                            let mut scope_idx =
                                usize::from(self.nest3d_config.selected_only && has_selection);
                            let labels = if has_selection {
                                ["All Visible", "Selected Only"]
                            } else {
                                ["All Visible", "Selected (None)"]
                            };
                            if ui
                                .push_id("nest3d_scope_seg", |ui| {
                                    segmented(
                                        ui,
                                        &mut scope_idx,
                                        &labels,
                                        Segments {
                                            dense: true,
                                            ..Default::default()
                                        },
                                    )
                                })
                                .inner
                            {
                                self.nest3d_config.selected_only = scope_idx == 1 && has_selection;
                            }
                        });
                        if solidcraft_ui_kit::with_row_label_tooltip(
                            ui,
                            "Never move, rotate, or re-pack parts already inside the raw machine build envelope",
                            |ui| {
                                checkbox_row(
                                    ui,
                                    "nest3d_keep_in_bounds",
                                    "Keep Parts Inside Build Volume Fixed",
                                    self.nest3d_config.keep_in_bounds_fixed,
                                )
                            },
                        ) {
                            self.nest3d_config.keep_in_bounds_fixed =
                                !self.nest3d_config.keep_in_bounds_fixed;
                        }

                        row(ui, "Min Distance", |ui| {
                            ui.horizontal(|ui| {
                                let min_drag = ui.add(
                                    egui::DragValue::new(&mut self.nest3d_config.min_distance_mm)
                                        .range(0.0..=25.0)
                                        .speed(0.25)
                                        .suffix(" mm"),
                                );
                                if min_drag.changed() {
                                    self.nest3d_config.preset = Nest3dPreset::Custom;
                                    if self.nest3d_config.adaptive_max_distance_mm
                                        < self.nest3d_config.min_distance_mm
                                    {
                                        self.nest3d_config.adaptive_max_distance_mm =
                                            self.nest3d_config.min_distance_mm;
                                    }
                                }
                                if self.nest3d_config.clearance_mode
                                    == ClearanceMode::AdaptiveByPartMass
                                {
                                    ui.label("↔ Max");
                                    let min_d = self.nest3d_config.min_distance_mm;
                                    if ui
                                        .add(
                                            egui::DragValue::new(
                                                &mut self.nest3d_config.adaptive_max_distance_mm,
                                            )
                                            .range(min_d..=25.0)
                                            .speed(0.25)
                                            .suffix(" mm"),
                                        )
                                        .changed()
                                    {
                                        self.nest3d_config.preset = Nest3dPreset::Custom;
                                    }
                                }
                            });
                        });

                        row(ui, "Resolution", |ui| {
                            ui.horizontal(|ui| {
                                ui.label(egui::RichText::new("Fine").small().color(t.text_dim));
                                if ui
                                    .add(
                                        egui::Slider::new(
                                            &mut self.nest3d_config.resolution_mm,
                                            0.5..=2.0,
                                        )
                                        .step_by(0.1)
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
                                    [("Fine 0.5", 0.5_f32), ("Balanced 1.0", 1.0), ("Fast 2.0", 2.0)]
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

                        row(ui, "Z Ceiling", |ui| {
                            ui.horizontal(|ui| {
                                let mut has_cap = self.nest3d_config.max_z_limit_mm.is_some();
                                if ui.checkbox(&mut has_cap, "Limit Max Z").changed() {
                                    self.nest3d_config.max_z_limit_mm = if has_cap {
                                        Some(max_z_ceiling)
                                    } else {
                                        None
                                    };
                                    self.sync_nest3d_ceiling_overlay();
                                }
                                if let Some(ref mut cap) = self.nest3d_config.max_z_limit_mm
                                    && ui
                                        .add(
                                            egui::DragValue::new(cap)
                                                .range((min_z_floor + 1.0)..=max_z_ceiling)
                                                .speed(1.0)
                                                .suffix(" mm"),
                                        )
                                        .changed()
                                {
                                    self.sync_nest3d_ceiling_overlay();
                                }
                            });
                        });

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

                        ui.add_space(4.0);
                        let adv = egui::CollapsingHeader::new("Advanced Options")
                            .id_salt("nest3d_adv_hdr")
                            .default_open(self.nest3d_advanced_open)
                            .show(ui, |ui| {
                                row(ui, "Optimizer", |ui| {
                                    let mut opt_idx = match self.nest3d_config.optimizer_mode {
                                        Nest3dOptimizerMode::ConstructiveOnly => 0,
                                        Nest3dOptimizerMode::RuinAndRecreate => 1,
                                        Nest3dOptimizerMode::Genetic => 2,
                                        Nest3dOptimizerMode::HybridGaRuin => 3,
                                    };
                                    if ui
                                        .push_id("nest3d_opt_seg", |ui| {
                                            segmented(
                                                ui,
                                                &mut opt_idx,
                                                &["BLBF Only", "Ruin", "GA", "Hybrid"],
                                                Segments {
                                                    dense: true,
                                                    ..Default::default()
                                                },
                                            )
                                        })
                                        .inner
                                    {
                                        self.nest3d_config.optimizer_mode = match opt_idx {
                                            0 => Nest3dOptimizerMode::ConstructiveOnly,
                                            1 => Nest3dOptimizerMode::RuinAndRecreate,
                                            2 => Nest3dOptimizerMode::Genetic,
                                            _ => Nest3dOptimizerMode::HybridGaRuin,
                                        };
                                        self.nest3d_config.preset = Nest3dPreset::Custom;
                                    }
                                });

                                row(ui, "BLBF Portfolios", |ui| {
                                    let mut count = self.nest3d_config.effective_blbf_portfolios();
                                    if ui
                                        .add(
                                            egui::Slider::new(&mut count, 1..=MAX_BLBF_PORTFOLIOS)
                                                .show_value(true),
                                        )
                                        .backing_on_hover_text(
                                            "Number of Stage 1 BLBF part-ordering portfolios to evaluate (1–6; 1 = fastest volume-first ordering)",
                                        )
                                        .changed()
                                    {
                                        self.nest3d_config.blbf_portfolios = count;
                                    }
                                });

                                row(ui, "Clearance Mode", |ui| {
                                    let mut c_idx = match self.nest3d_config.clearance_mode {
                                        ClearanceMode::Fixed => 0,
                                        ClearanceMode::AdaptiveByPartMass => 1,
                                    };
                                    if ui
                                        .push_id("nest3d_cl_mode", |ui| {
                                            segmented(
                                                ui,
                                                &mut c_idx,
                                                &["Fixed", "Adaptive (Mass)"],
                                                Segments {
                                                    dense: true,
                                                    ..Default::default()
                                                },
                                            )
                                        })
                                        .inner
                                    {
                                        self.nest3d_config.clearance_mode = if c_idx == 1 {
                                            ClearanceMode::AdaptiveByPartMass
                                        } else {
                                            ClearanceMode::Fixed
                                        };
                                    }
                                });

                                row(ui, "Separate Z Gap", |ui| {
                                    ui.horizontal(|ui| {
                                        ui.checkbox(
                                            &mut self.nest3d_config.separate_z_distance,
                                            "Enable",
                                        );
                                        if self.nest3d_config.separate_z_distance {
                                            ui.add(
                                                egui::DragValue::new(
                                                    &mut self.nest3d_config.min_z_distance_mm,
                                                )
                                                .range(0.0..=25.0)
                                                .speed(0.25)
                                                .suffix(" mm"),
                                            );
                                        }
                                    });
                                });

                                row(ui, "Margins", |ui| {
                                    ui.horizontal(|ui| {
                                        ui.label("Wall");
                                        ui.add(
                                            egui::DragValue::new(
                                                &mut self.nest3d_config.wall_margin_mm,
                                            )
                                            .range(0.0..=50.0)
                                            .speed(0.5)
                                            .suffix(" mm"),
                                        );
                                        ui.label("Min Z");
                                        ui.add(
                                            egui::DragValue::new(&mut self.nest3d_config.min_z_mm)
                                                .range(0.0..=100.0)
                                                .speed(0.5)
                                                .suffix(" mm"),
                                        );
                                    });
                                });

                                solidcraft_ui_kit::with_row_label_tooltip(
                                    ui,
                                    "Per-Part respects each part's rotation lock (capped by the XY/Z sliders); Override All applies the XY/Z sliders to all movable parts",
                                    |ui| {
                                        row(ui, "Orientation", |ui| {
                                            let mut o_idx = usize::from(
                                                !self.nest3d_config.respect_part_constraints,
                                            );
                                            if ui
                                                .push_id("nest3d_orient_free", |ui| {
                                                    segmented(
                                                        ui,
                                                        &mut o_idx,
                                                        &["Per-Part", "Override All"],
                                                        Segments {
                                                            dense: true,
                                                            ..Default::default()
                                                        },
                                                    )
                                                })
                                                .inner
                                            {
                                                self.nest3d_config.respect_part_constraints =
                                                    o_idx == 0;
                                            }
                                        });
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

                                if self.nest3d_config.xy_rotation_step != XyRotationStep::Locked0
                                    && checkbox_row(
                                        ui,
                                        "nest3d_pca_align",
                                        "PCA / OBB Pre-Alignment",
                                        self.nest3d_config.use_pca_prealign,
                                    )
                                {
                                    self.nest3d_config.use_pca_prealign =
                                        !self.nest3d_config.use_pca_prealign;
                                }

                                if checkbox_row(
                                    ui,
                                    "nest3d_open_cavities",
                                    "Allow Open-Cavity Nesting",
                                    self.nest3d_config.allow_open_cavities,
                                ) {
                                    self.nest3d_config.allow_open_cavities =
                                        !self.nest3d_config.allow_open_cavities;
                                }
                                if checkbox_row(
                                    ui,
                                    "nest3d_avoid_nbz",
                                    "Avoid enabled No-Build Zone",
                                    self.nest3d_config.avoid_no_build_zone,
                                ) {
                                    self.nest3d_config.avoid_no_build_zone =
                                        !self.nest3d_config.avoid_no_build_zone;
                                }

                                row(ui, "Thermal Weight", |ui| {
                                    if ui
                                        .add(
                                            egui::Slider::new(
                                                &mut self.nest3d_config.thermal_weight,
                                                0.0..=1.0,
                                            )
                                            .show_value(true),
                                        )
                                        .backing_on_hover_text(
                                            "Applied in Stage 2 refined optimization",
                                        )
                                        .changed()
                                    {
                                        self.nest3d_config.preset = Nest3dPreset::Custom;
                                    }
                                });
                                if self.nest3d_config.thermal_weight > 0.0 {
                                    row(ui, "Target Density", |ui| {
                                        if ui
                                            .add(
                                                egui::DragValue::new(
                                                    &mut self.nest3d_config.target_density_pct,
                                                )
                                                .range(15.0..=40.0)
                                                .speed(0.5)
                                                .suffix("%"),
                                            )
                                            .changed()
                                        {
                                            self.nest3d_config.preset = Nest3dPreset::Custom;
                                        }
                                    });
                                }
                                row(ui, "Slice Smoothness", |ui| {
                                    if ui
                                        .add(
                                            egui::Slider::new(
                                                &mut self.nest3d_config.slice_smoothness_weight,
                                                0.0..=1.0,
                                            )
                                            .show_value(true),
                                        )
                                        .backing_on_hover_text(
                                            "Applied in Stage 2 refined optimization",
                                        )
                                        .changed()
                                    {
                                        self.nest3d_config.preset = Nest3dPreset::Custom;
                                    }
                                });

                                row(ui, "Time Limit", |ui| {
                                    if ui
                                        .add(
                                            egui::DragValue::new(
                                                &mut self.nest3d_config.time_limit_secs,
                                            )
                                            .range(5.0..=300.0)
                                            .speed(1.0)
                                            .suffix(" s"),
                                        )
                                        .changed()
                                    {
                                        self.nest3d_config.preset = Nest3dPreset::Custom;
                                    }
                                });

                                if checkbox_row(
                                    ui,
                                    "nest3d_gravity_after",
                                    "Gravity Settle After Nest",
                                    self.nest3d_config.gravity_settle_after,
                                ) {
                                    self.nest3d_config.gravity_settle_after =
                                        !self.nest3d_config.gravity_settle_after;
                                }
                                if self.nest3d_config.gravity_settle_after {
                                    row(ui, "Micro-Tilt", |ui| {
                                        ui.horizontal(|ui| {
                                            ui.checkbox(
                                                &mut self.nest3d_config.allow_micro_rotations,
                                                "Enable",
                                            );
                                            if self.nest3d_config.allow_micro_rotations {
                                                ui.add(
                                                    egui::DragValue::new(
                                                        &mut self.nest3d_config.max_tilt_deg,
                                                    )
                                                    .range(0.0..=15.0)
                                                    .speed(0.5)
                                                    .suffix("°"),
                                                );
                                            }
                                        });
                                    });
                                }

                                row(ui, "CPU Threads", |ui| {
                                    let mut cpu_idx = match self.nest3d_config.cpu_budget {
                                        CpuBudget::Quiet => 0,
                                        CpuBudget::Balanced => 1,
                                        CpuBudget::Max => 2,
                                        CpuBudget::Custom(_) => 3,
                                    };
                                    if ui
                                        .push_id("nest3d_cpu_seg", |ui| {
                                            segmented(
                                                ui,
                                                &mut cpu_idx,
                                                &["Quiet 50%", "Balanced 75%", "Max All-1"],
                                                Segments {
                                                    dense: true,
                                                    ..Default::default()
                                                },
                                            )
                                        })
                                        .inner
                                    {
                                        self.nest3d_config.cpu_budget = match cpu_idx {
                                            0 => CpuBudget::Quiet,
                                            2 => CpuBudget::Max,
                                            _ => CpuBudget::Balanced,
                                        };
                                    }
                                });
                            });
                        self.nest3d_advanced_open = adv.body_returned.is_some();
                    });

                if let Some(res) = &self.nest3d_last_result {
                    ui.add_space(4.0);
                    ui.label(
                        egui::RichText::new(format!(
                            "Last run: {} placed, {} overflow | Max Z {:.1} mm | {:.2}% density ({} ms)",
                            res.placed_count,
                            res.overflow_count,
                            res.max_z_mm,
                            res.packing_density_pct,
                            res.elapsed_ms
                        ))
                        .small()
                        .color(if res.overflow_count > 0 {
                            t.error
                        } else {
                            t.accent
                        }),
                    );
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
