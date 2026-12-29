//! Online reinforcement-learning build-time modal: inspect per-parameter hour contributions
//! (including scan time, contour time, hatch time, and minimum layer time), log actual print
//! durations, and manage history / retrain / reset.

use super::centered_modal_window;
use crate::app::*;
use nestcraft_core::time_model::{TIME_FEATURE_LABELS, TimeModelKey};
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::{Button, StatusTone, button, row, status_line, value_row};

fn fmt_hours_hm(hours: f64) -> String {
    if !hours.is_finite() || hours <= 0.0 {
        return "0m".to_owned();
    }
    let mins = (hours * 60.0).round() as u32;
    let h = mins / 60;
    let m = mins % 60;
    if h > 0 {
        format!("{h}h {m:02}m")
    } else {
        format!("{m}m")
    }
}

impl NestCraftApp {
    pub(crate) fn draw_log_time_modal(&mut self, ctx: &egui::Context, t: &Tokens) {
        if !self.log_time_dlg.open {
            return;
        }
        let mut open = self.log_time_dlg.open;
        let key: TimeModelKey = self.current_time_model_key();
        let features = self.extract_current_time_features();
        let estimate = self.time_store.predict(&key, &features);
        let model_snapshot = self.time_store.models.get(&key.storage_id()).cloned();

        let mut log_now = false;
        let mut retrain_now = false;
        let mut reset_now = false;
        let mut close_now = false;
        let mut toggle_exclude: Option<(u64, bool)> = None;
        let mut delete_id: Option<u64> = None;
        let mut open_quoting_time_tab = false;

        centered_modal_window(ctx, "Build-Time Estimator & Online RL Calibration", &mut open)
            .resizable(false)
            .fixed_size([640.0, 540.0])
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new(format!(
                            "{}  ·  {}  ·  {}",
                            self.active_studio.full_name(),
                            self.job.machine.name(),
                            self.quoting_config
                                .material_name_for_studio(self.active_studio, &self.job.material_id)
                        ))
                        .strong()
                        .color(t.text),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if button(ui, "Edit Laser Priors...", Button::Small).clicked() {
                            open_quoting_time_tab = true;
                        }
                    });
                });
                ui.separator();

                // Prediction summary & per-parameter hour breakdown.
                ui.columns(2, |cols| {
                    cols[0].label(egui::RichText::new("Current Bed Prediction").strong());
                    value_row(
                        &mut cols[0],
                        "Estimated Time",
                        &format!(
                            "{} (±{})",
                            fmt_hours_hm(estimate.hours),
                            fmt_hours_hm(estimate.uncertainty_hours)
                        ),
                    );
                    value_row(&mut cols[0], "Confidence", &estimate.confidence.badge());
                    value_row(
                        &mut cols[0],
                        "Z / Layers",
                        &format!(
                            "{:.1} mm · {:.0} layers @ {:.2} mm",
                            features.max_z_mm,
                            features.layers,
                            self.active_layer_height_mm()
                        ),
                    );
                    value_row(
                        &mut cols[0],
                        "Laser Scan Total",
                        &fmt_hours_hm(features.total_laser_scan_hr()),
                    );
                    if let Some(m) = &model_snapshot {
                        value_row(
                            &mut cols[0],
                            "Model MAE / MAPE",
                            &format!(
                                "{} / {:.1}% ({} runs)",
                                fmt_hours_hm(m.mae_hours),
                                m.mape_pct,
                                m.sample_count
                            ),
                        );
                    }
                    cols[0].checkbox(
                        &mut self.log_time_dlg.use_rl_in_report,
                        "Use RL estimate in Quote Reports",
                    );

                    cols[1].label(egui::RichText::new("Parameter Breakdown").strong());
                    egui::Grid::new("rl_time_breakdown_grid")
                        .num_columns(2)
                        .spacing([12.0, 2.0])
                        .show(&mut cols[1], |ui| {
                            for (i, &c) in estimate.contributions.iter().enumerate() {
                                if c > 0.002 || matches!(i, 0 | 2 | 3 | 4 | 5 | 6) {
                                    ui.label(
                                        egui::RichText::new(TIME_FEATURE_LABELS[i])
                                            .small()
                                            .color(t.text_dim),
                                    );
                                    ui.label(
                                        egui::RichText::new(fmt_hours_hm(c))
                                            .small()
                                            .strong()
                                            .color(t.text),
                                    );
                                    ui.end_row();
                                }
                            }
                        });
                });

                ui.add_space(6.0);
                ui.separator();

                // Log actual completed print time form.
                ui.label(egui::RichText::new("Log Completed Print Duration").strong());
                row(ui, "Actual Duration", |ui| {
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut self.log_time_dlg.actual_hours_int)
                                .range(0..=240)
                                .suffix(" h"),
                        );
                        ui.add(
                            egui::DragValue::new(&mut self.log_time_dlg.actual_minutes_int)
                                .range(0..=59)
                                .suffix(" m"),
                        );
                        ui.add(
                            egui::TextEdit::singleline(&mut self.log_time_dlg.job_label)
                                .hint_text("Job / build label (optional)")
                                .desired_width(180.0),
                        );
                        let can_log = !self.job.instances.is_empty()
                            && (self.log_time_dlg.actual_hours_int > 0
                                || self.log_time_dlg.actual_minutes_int > 0);
                        if ui
                            .add_enabled_ui(can_log, |ui| {
                                button(ui, "Record & Learn", Button::Primary)
                            })
                            .inner
                            .clicked()
                        {
                            log_now = true;
                        }
                    });
                });

                if let Some(err) = &self.log_time_dlg.error_msg {
                    status_line(ui, err, StatusTone::Error);
                } else if let Some(upd) = &self.log_time_dlg.last_update {
                    ui.label(
                        egui::RichText::new(format!(
                            "Updated model (n={}): predicted {} -> {} vs actual {} (reward {:.3})",
                            upd.sample_count,
                            fmt_hours_hm(upd.predicted_before_hr),
                            fmt_hours_hm(upd.predicted_after_hr),
                            fmt_hours_hm(upd.actual_hr),
                            upd.reward
                        ))
                        .small()
                        .color(t.agent_ok),
                    );
                }

                ui.add_space(6.0);
                ui.separator();

                // History replay table for this studio/machine/material.
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("Logged Print History (this machine & material)").strong());
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if button(ui, "Reset to Prior", Button::Small).clicked() {
                            reset_now = true;
                        }
                        if button(ui, "Retrain from History", Button::Small).clicked() {
                            retrain_now = true;
                        }
                    });
                });

                let matching: Vec<_> = self
                    .time_store
                    .history
                    .iter()
                    .rev()
                    .filter(|r| r.key == key)
                    .cloned()
                    .collect();

                if matching.is_empty() {
                    status_line(
                        ui,
                        "No completed prints logged for this machine & material yet. Using laser/layer parametric prior.",
                        StatusTone::Dim,
                    );
                } else {
                    egui::ScrollArea::vertical()
                        .id_salt("rl_time_history_scroll")
                        .max_height(155.0)
                        .show(ui, |ui| {
                            egui::Grid::new("rl_time_history_grid")
                                .num_columns(7)
                                .striped(true)
                                .spacing([8.0, 3.0])
                                .show(ui, |ui| {
                                    ui.strong("Job");
                                    ui.strong("Pred");
                                    ui.strong("Actual");
                                    ui.strong("Error");
                                    ui.strong("Reward");
                                    ui.strong("Use");
                                    ui.strong("");
                                    ui.end_row();

                                    for rec in &matching {
                                        let lbl = if rec.label.is_empty() {
                                            format!("Run #{}", rec.id)
                                        } else {
                                            rec.label.clone()
                                        };
                                        ui.label(egui::RichText::new(lbl).small());
                                        ui.label(egui::RichText::new(fmt_hours_hm(rec.predicted_hours)).small());
                                        ui.label(egui::RichText::new(fmt_hours_hm(rec.actual_hours)).small());
                                        let diff = rec.actual_hours - rec.predicted_hours;
                                        let sign = if diff >= 0.0 { "+" } else { "-" };
                                        ui.label(
                                            egui::RichText::new(format!("{sign}{}", fmt_hours_hm(diff.abs())))
                                                .small(),
                                        );
                                        ui.label(egui::RichText::new(format!("{:.2}", rec.reward)).small());
                                        let mut include = !rec.excluded;
                                        if ui.checkbox(&mut include, "").changed() {
                                            toggle_exclude = Some((rec.id, !include));
                                        }
                                        if button(ui, "×", Button::Small).clicked() {
                                            delete_id = Some(rec.id);
                                        }
                                        ui.end_row();
                                    }
                                });
                        });
                }

                ui.add_space(6.0);
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if button(ui, "Close", Button::Small).clicked() {
                        close_now = true;
                    }
                });
            });

        if log_now {
            let actual_hr = f64::from(self.log_time_dlg.actual_hours_int)
                + f64::from(self.log_time_dlg.actual_minutes_int) / 60.0;
            let ts = today_yyyymmdd();
            if let Some(upd) = self.time_store.record_actual(
                &key,
                features,
                actual_hr,
                self.log_time_dlg.job_label.clone(),
                ts,
            ) {
                self.log_time_dlg.last_update = Some(upd);
                self.log_time_dlg.error_msg = None;
                self.persist_time_store();
                if self.report_dialog_open {
                    self.regenerate_report_preview();
                }
                self.status = format!("Logged actual print time ({}) and updated RL model.", fmt_hours_hm(actual_hr));
            } else {
                self.log_time_dlg.error_msg = Some("Enter a positive actual print duration.".to_owned());
            }
        } else if retrain_now {
            self.time_store.retrain_from_history(&key);
            self.persist_time_store();
            self.status = "Retrained build-time RL model from logged history.".to_owned();
        } else if reset_now {
            self.time_store.reset_model(&key);
            self.log_time_dlg.last_update = None;
            self.persist_time_store();
            self.status = "Reset build-time model weights to parametric prior.".to_owned();
        } else if let Some((id, excl)) = toggle_exclude {
            self.time_store.set_record_excluded(id, excl);
            self.persist_time_store();
        } else if let Some(id) = delete_id {
            self.time_store.delete_record(id);
            self.persist_time_store();
        }

        if close_now {
            open = false;
        }
        if open_quoting_time_tab {
            open = false;
            self.quoting_db_ui.studio_scope = self.active_studio;
            self.quoting_db_ui.tab = crate::ui_modals::quoting_db::QuotingDbTab::TimeModel;
            self.open_quoting_db_dialog();
        }

        self.log_time_dlg.open = open;
    }
}
