use super::{centered_modal_window, open_file_in_default_app};
use crate::app::*;
use nestcraft_core::report::{QuoteLineKind, format_money_1dp};
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::{Button, StatusTone, button, status_line};

impl NestCraftApp {
    pub(crate) fn draw_report_modal(&mut self, ctx: &egui::Context) {
        if !self.report_dialog_open {
            return;
        }
        if self.report_preview.is_none() {
            self.regenerate_report_preview();
        }

        let mut open = self.report_dialog_open;
        let mut config_changed = false;
        let mut metadata_changed = false;
        let mut reset_preset = false;
        let mut choose_logo = false;
        let mut clear_logo = false;
        let mut refresh = false;
        let mut export_pdf = false;
        let mut open_html_now = false;
        let mut export_html = false;
        let mut export_csv = false;
        let mut close_now = false;
        let t = Tokens::get();

        if let Some(rep) = self.report_preview.clone() {
            let cur = rep.config.currency_code.clone();
            centered_modal_window(ctx, "SLS Quote & Build Report", &mut open)
                .resizable(true)
                .default_width(760.0)
                .show(ctx, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(egui::RichText::new("Machine:").strong());
                        ui.label(format!(
                            "{} ({:.0}×{:.0}×{:.0} mm)",
                            rep.machine_name,
                            rep.machine_size_mm[0],
                            rep.machine_size_mm[1],
                            rep.machine_size_mm[2],
                        ));
                        ui.separator();
                        ui.label(egui::RichText::new("Material:").strong());
                        ui.label(&rep.material.name);
                        ui.separator();
                        ui.label(egui::RichText::new(&rep.created_at).small().color(t.text_dim));
                    });

                    if rep.excluded_oob_count > 0 || rep.hidden_excluded_count > 0 {
                        status_line(
                            ui,
                            &format!(
                                "Excluded {} out-of-bounds part(s) outside machine & {} hidden part(s).",
                                rep.excluded_oob_count, rep.hidden_excluded_count
                            ),
                            StatusTone::Warning,
                        );
                    }

                    ui.add_space(6.0);
                    ui.columns(2, |cols| {
                        egui::Grid::new("quote_bed_meta_left")
                            .num_columns(2)
                            .spacing([10.0, 5.0])
                            .show(&mut cols[0], |ui| {
                                ui.label("Bed Name:");
                                if ui
                                    .add(
                                        egui::TextEdit::singleline(&mut self.job.metadata.bed_name)
                                            .hint_text("e.g. Bed-04 / PA2200")
                                            .desired_width(220.0),
                                    )
                                    .changed()
                                {
                                    metadata_changed = true;
                                }
                                ui.end_row();

                                ui.label("Customer:");
                                if ui
                                    .add(
                                        egui::TextEdit::singleline(&mut self.job.metadata.customer)
                                            .hint_text("Customer or project")
                                            .desired_width(220.0),
                                    )
                                    .changed()
                                {
                                    metadata_changed = true;
                                }
                                ui.end_row();

                                ui.label("Notes:");
                                if ui
                                    .add(
                                        egui::TextEdit::singleline(&mut self.job.metadata.notes)
                                            .hint_text("Optional build or quote note")
                                            .desired_width(220.0),
                                    )
                                    .changed()
                                {
                                    metadata_changed = true;
                                }
                                ui.end_row();
                            });

                        egui::Grid::new("quote_bed_meta_right")
                            .num_columns(2)
                            .spacing([10.0, 5.0])
                            .show(&mut cols[1], |ui| {
                                ui.label("Quote #:");
                                if ui
                                    .add(
                                        egui::TextEdit::singleline(&mut self.job.metadata.quote_number)
                                            .hint_text("e.g. Q-2026-0142")
                                            .desired_width(200.0),
                                    )
                                    .changed()
                                {
                                    metadata_changed = true;
                                }
                                ui.end_row();

                                ui.label("Prepared By:");
                                if ui
                                    .add(
                                        egui::TextEdit::singleline(&mut self.job.metadata.prepared_by)
                                            .hint_text("Operator / estimator")
                                            .desired_width(200.0),
                                    )
                                    .changed()
                                {
                                    metadata_changed = true;
                                }
                                ui.end_row();
                            });
                    });

                    ui.add_space(6.0);
                    ui.separator();

                    // Dual-column Pentaho-style quote summary (Metadata | Build vs. Parts).
                    ui.columns(2, |cols| {
                        cols[0].label(egui::RichText::new("Platform Summary").strong());
                        cols[0].add_space(4.0);
                        egui::Grid::new("quote_left_meta_grid")
                            .num_columns(4)
                            .spacing([10.0, 5.0])
                            .show(&mut cols[0], |ui| {
                                ui.label("");
                                ui.label(egui::RichText::new("X").small().color(t.text_dim));
                                ui.label(egui::RichText::new("Y").small().color(t.text_dim));
                                ui.label(egui::RichText::new("Z").small().color(t.text_dim));
                                ui.end_row();

                                ui.label("Outbox Size:");
                                ui.label(format!("{:.1}", rep.outbox_mm[0]));
                                ui.label(format!("{:.1}", rep.outbox_mm[1]));
                                ui.label(format!("{:.3}", rep.outbox_mm[2]));
                                ui.end_row();

                                ui.label("Parts on Platform:");
                                ui.label("");
                                ui.label("");
                                ui.label(egui::RichText::new(format!("{}", rep.included_parts.len())).strong());
                                ui.end_row();

                                ui.label("Platform Density:");
                                ui.label("");
                                ui.label("");
                                ui.label(format!("{:.2}%", rep.platform_density_pct));
                                ui.end_row();

                                ui.label("Platform Weight:");
                                ui.label(&rep.material.short_code);
                                ui.label(format!("{:.2}", rep.platform_weight_kg));
                                ui.label("Kg");
                                ui.end_row();

                                ui.label("Est. Build Time:");
                                ui.label("");
                                ui.label("");
                                ui.label(format!("{:.1} h", rep.est_build_hours));
                                ui.end_row();

                                if rep.total_inserts > 0 {
                                    ui.label("Total Inserts:");
                                    ui.label("");
                                    ui.label("");
                                    ui.label(
                                        egui::RichText::new(format!("{}", rep.total_inserts)).strong(),
                                    );
                                    ui.end_row();
                                }
                            });

                        cols[1].label(egui::RichText::new("Quote Breakdown").strong());
                        cols[1].add_space(4.0);
                        egui::Grid::new("quote_right_cost_grid")
                            .num_columns(4)
                            .spacing([12.0, 5.0])
                            .show(&mut cols[1], |ui| {
                                ui.label("");
                                ui.label(egui::RichText::new("Build:").small().color(t.text_dim));
                                ui.label(egui::RichText::new("Parts:").small().color(t.text_dim));
                                ui.label("");
                                ui.end_row();

                                ui.label("Handling:");
                                ui.label(format_money_1dp(rep.handling_cost));
                                ui.label(format_money_1dp(rep.handling_cost));
                                ui.label(&cur);
                                ui.end_row();

                                ui.label("Printing:");
                                ui.label(format_money_1dp(rep.printing_build_cost));
                                ui.label(format_money_1dp(rep.printing_parts_cost));
                                ui.label(&cur);
                                ui.end_row();

                                ui.label("Material:");
                                ui.label(format_money_1dp(rep.material_build_cost));
                                ui.label(format_money_1dp(rep.material_parts_cost));
                                ui.label(&cur);
                                ui.end_row();

                                if rep.addons_total_cost > 0.005 {
                                    ui.label("Add-ons:");
                                    ui.label(format_money_1dp(rep.addons_total_cost));
                                    ui.label(format_money_1dp(rep.addons_total_cost));
                                    ui.label(&cur);
                                    ui.end_row();
                                }

                                ui.label(egui::RichText::new("Total:").strong());
                                ui.label(egui::RichText::new(format_money_1dp(rep.total_build_cost)).strong());
                                ui.label(egui::RichText::new(format_money_1dp(rep.total_parts_cost)).strong());
                                ui.label(&cur);
                                ui.end_row();

                                ui.label(
                                    egui::RichText::new(format!(
                                        "Margin ({:.2}× / {:.2}×):",
                                        rep.config.build_margin, rep.config.part_margin
                                    ))
                                    .strong(),
                                );
                                ui.label(
                                    egui::RichText::new(format_money_1dp(rep.margin_build_price))
                                        .strong()
                                        .color(t.accent),
                                );
                                ui.label(
                                    egui::RichText::new(format_money_1dp(rep.margin_parts_price))
                                        .strong()
                                        .color(t.accent),
                                );
                                ui.label(&cur);
                                ui.end_row();

                                ui.label(egui::RichText::new("Part:").strong());
                                ui.label("");
                                ui.label(
                                    egui::RichText::new(format_money_1dp(rep.per_part_price))
                                        .strong()
                                        .color(t.accent),
                                );
                                ui.label(&cur);
                                ui.end_row();
                            });
                    });

                    ui.add_space(6.0);
                    egui::CollapsingHeader::new("Quoting Parameters & Branding")
                        .default_open(false)
                        .show(ui, |ui| {
                            egui::Grid::new("quote_params_edit_grid")
                                .num_columns(4)
                                .spacing([10.0, 5.0])
                                .show(ui, |ui| {
                                    ui.label("Machine Rate:");
                                    if ui
                                        .add(
                                            egui::DragValue::new(&mut self.quoting_config.machine_cost_per_hr)
                                                .speed(1.0)
                                                .range(0.0..=10_000.0)
                                                .suffix(format!(" {cur}/h")),
                                        )
                                        .changed()
                                    {
                                        config_changed = true;
                                    }
                                    ui.label("Build Rate:");
                                    if ui
                                        .add(
                                            egui::DragValue::new(&mut self.quoting_config.build_rate_mm_per_hr)
                                                .speed(0.5)
                                                .range(1.0..=200.0)
                                                .suffix(" mm/h"),
                                        )
                                        .changed()
                                    {
                                        config_changed = true;
                                    }
                                    ui.end_row();

                                    ui.label("Setup Hours:");
                                    if ui
                                        .add(
                                            egui::DragValue::new(&mut self.quoting_config.setup_hrs)
                                                .speed(0.1)
                                                .range(0.0..=24.0)
                                                .suffix(" h"),
                                        )
                                        .changed()
                                    {
                                        config_changed = true;
                                    }
                                    ui.label("Pillow Z:");
                                    if ui
                                        .add(
                                            egui::DragValue::new(&mut self.quoting_config.pillow_z_mm)
                                                .speed(0.5)
                                                .range(0.0..=100.0)
                                                .suffix(" mm"),
                                        )
                                        .changed()
                                    {
                                        config_changed = true;
                                    }
                                    ui.end_row();

                                    ui.label("Build Margin:");
                                    if ui
                                        .add(
                                            egui::DragValue::new(&mut self.quoting_config.build_margin)
                                                .speed(0.05)
                                                .range(1.0..=10.0)
                                                .suffix("×"),
                                        )
                                        .changed()
                                    {
                                        config_changed = true;
                                    }
                                    ui.label("Parts Margin:");
                                    if ui
                                        .add(
                                            egui::DragValue::new(&mut self.quoting_config.part_margin)
                                                .speed(0.05)
                                                .range(1.0..=10.0)
                                                .suffix("×"),
                                        )
                                        .changed()
                                    {
                                        config_changed = true;
                                    }
                                    ui.end_row();

                                    ui.label("Min Part Price:");
                                    if ui
                                        .add(
                                            egui::DragValue::new(&mut self.quoting_config.part_min_price)
                                                .speed(1.0)
                                                .range(0.0..=5_000.0)
                                                .suffix(format!(" {cur}")),
                                        )
                                        .changed()
                                    {
                                        config_changed = true;
                                    }
                                    ui.label("Currency:");
                                    if ui
                                        .add(
                                            egui::TextEdit::singleline(&mut self.quoting_config.currency_code)
                                                .desired_width(64.0),
                                        )
                                        .changed()
                                    {
                                        config_changed = true;
                                    }
                                    ui.end_row();

                                    ui.label("Header Title:");
                                    if ui
                                        .add(
                                            egui::TextEdit::singleline(&mut self.quoting_config.company_name)
                                                .desired_width(140.0),
                                        )
                                        .changed()
                                    {
                                        config_changed = true;
                                    }
                                    ui.label("Logo PNG:");
                                    ui.horizontal(|ui| {
                                        if button(ui, "Choose...", Button::Small).clicked() {
                                            choose_logo = true;
                                        }
                                        if self.quoting_config.logo_png_path.is_some()
                                            && button(ui, "Clear", Button::Small).clicked()
                                        {
                                            clear_logo = true;
                                        }
                                    });
                                    ui.end_row();

                                    ui.label("Laser Marking:");
                                    if ui
                                        .add(
                                            egui::DragValue::new(&mut self.quoting_config.laser_base_fee)
                                                .speed(1.0)
                                                .range(0.0..=5_000.0)
                                                .suffix(format!(" {cur}/part")),
                                        )
                                        .changed()
                                    {
                                        config_changed = true;
                                    }
                                    ui.label("");
                                    ui.label("");
                                    ui.end_row();
                                });

                            if let Some(p) = &self.quoting_config.logo_png_path {
                                ui.label(
                                    egui::RichText::new(format!("Logo: {p}"))
                                        .small()
                                        .color(t.text_dim),
                                );
                            }
                            ui.add_space(4.0);
                            ui.horizontal(|ui| {
                                if button(ui, "Reset Rates to Machine Preset", Button::Small).clicked() {
                                    reset_preset = true;
                                }
                                if button(ui, "Open Quoting Database...", Button::Small).clicked() {
                                    self.open_quoting_db_dialog();
                                }
                            });
                        });

                    if !rep.insert_procurement.is_empty() {
                        let summary: Vec<String> = rep
                            .insert_procurement
                            .iter()
                            .map(|(thread, qty)| format!("{qty}× {thread}"))
                            .collect();
                        ui.add_space(4.0);
                        status_line(
                            ui,
                            &format!(
                                "Hardware Procurement ({} total inserts): {}",
                                rep.total_inserts,
                                summary.join("  |  ")
                            ),
                            StatusTone::Dim,
                        );
                    }

                    ui.add_space(6.0);
                    ui.separator();
                    egui::ScrollArea::vertical()
                        .id_salt("report_parts_table_scroll")
                        .max_height(180.0)
                        .show(ui, |ui| {
                            egui::Grid::new("report_parts_table")
                                .striped(true)
                                .num_columns(8)
                                .spacing([10.0, 4.0])
                                .show(ui, |ui| {
                                    ui.label(egui::RichText::new("Qty").strong());
                                    ui.label(egui::RichText::new("Part").strong());
                                    ui.label(egui::RichText::new("Size (mm)").strong());
                                    ui.label(egui::RichText::new("Vol (cm³)").strong());
                                    ui.label(egui::RichText::new("Finishing / Inserts").strong());
                                    ui.label(egui::RichText::new(format!("Unit ({cur})")).strong());
                                    ui.label(egui::RichText::new(format!("Total ({cur})")).strong());
                                    ui.label(egui::RichText::new("Mesh").strong());
                                    ui.end_row();

                                    for line in &rep.quote_lines {
                                        match line.kind {
                                            QuoteLineKind::Part => {
                                                ui.label(format!("{}", line.qty));
                                                ui.label(&line.name);
                                                ui.label(format!(
                                                    "{:.1}×{:.1}×{:.1}",
                                                    line.size_mm[0], line.size_mm[1], line.size_mm[2]
                                                ));
                                                ui.label(format!("{:.2}", line.volume_cm3));
                                                if line.finishing_label.is_empty() {
                                                    ui.label(egui::RichText::new("-").color(t.text_dim));
                                                } else {
                                                    ui.label(&line.finishing_label);
                                                }
                                                ui.label(format_money_1dp(line.unit_price));
                                                ui.label(format_money_1dp(line.line_total));
                                                if line.is_manifold {
                                                    ui.label("OK");
                                                } else {
                                                    ui.label(egui::RichText::new("Error").color(t.error));
                                                }
                                            }
                                            QuoteLineKind::Addon => {
                                                ui.label(
                                                    egui::RichText::new(format!("{}", line.qty))
                                                        .color(t.text_dim),
                                                );
                                                ui.label(
                                                    egui::RichText::new(format!("  ↳ {}", line.name))
                                                        .color(t.text_dim),
                                                );
                                                ui.label("");
                                                ui.label("");
                                                ui.label(&line.finishing_label);
                                                ui.label(format_money_1dp(line.unit_price));
                                                ui.label(format_money_1dp(line.line_total));
                                                ui.label("");
                                            }
                                            QuoteLineKind::PartTotal => {
                                                ui.label(
                                                    egui::RichText::new(format!("{}", line.qty)).strong(),
                                                );
                                                ui.label(
                                                    egui::RichText::new(format!(
                                                        "  ↳ {} (Total)",
                                                        line.name
                                                    ))
                                                    .strong(),
                                                );
                                                ui.label("");
                                                ui.label("");
                                                ui.label(
                                                    egui::RichText::new(&line.finishing_label).strong(),
                                                );
                                                ui.label(
                                                    egui::RichText::new(format_money_1dp(line.unit_price))
                                                        .strong()
                                                        .color(t.accent),
                                                );
                                                ui.label(
                                                    egui::RichText::new(format_money_1dp(line.line_total))
                                                        .strong()
                                                        .color(t.accent),
                                                );
                                                ui.label("");
                                            }
                                        }
                                        ui.end_row();
                                    }
                                });
                        });

                    if !rep.post_process_breakdown.is_empty() {
                        ui.add_space(6.0);
                        ui.label(egui::RichText::new("Post-Processing Price Breakdown").strong());
                        ui.add_space(2.0);
                        egui::Grid::new("report_pp_breakdown_grid")
                            .striped(true)
                            .num_columns(4)
                            .spacing([14.0, 3.0])
                            .show(ui, |ui| {
                                ui.label(egui::RichText::new("Post-Process").small().color(t.text_dim));
                                ui.label(egui::RichText::new("Parts").small().color(t.text_dim));
                                ui.label(
                                    egui::RichText::new(format!("Base Cost ({cur})"))
                                        .small()
                                        .color(t.text_dim),
                                );
                                ui.label(
                                    egui::RichText::new(format!("Quoted ({cur})"))
                                        .small()
                                        .color(t.text_dim),
                                );
                                ui.end_row();

                                let mut cost_sum = 0.0_f64;
                                let mut quoted_sum = 0.0_f64;
                                for row in &rep.post_process_breakdown {
                                    cost_sum += row.cost;
                                    quoted_sum += row.quoted_price;
                                    ui.label(&row.label);
                                    ui.label(format!("{}", row.part_qty));
                                    ui.label(format_money_1dp(row.cost));
                                    ui.label(format_money_1dp(row.quoted_price));
                                    ui.end_row();
                                }
                                ui.label(egui::RichText::new("Total Post-Processing").strong());
                                ui.label("");
                                ui.label(egui::RichText::new(format_money_1dp(cost_sum)).strong());
                                ui.label(
                                    egui::RichText::new(format!(
                                        "{} {cur}",
                                        format_money_1dp(quoted_sum)
                                    ))
                                    .strong()
                                    .color(t.accent),
                                );
                                ui.end_row();
                            });
                    }

                    ui.separator();
                    if ui
                        .checkbox(
                            &mut self.quoting_config.include_parts_table,
                            "Include Parts Table in Quote (HTML/PDF)",
                        )
                        .changed()
                    {
                        config_changed = true;
                    }
                    ui.add_space(4.0);
                    ui.horizontal(|ui| {
                        if button(ui, "Export PDF...", Button::Primary).clicked() {
                            export_pdf = true;
                        }
                        if button(ui, "Open A4 HTML", Button::Small).clicked() {
                            open_html_now = true;
                        }
                        if button(ui, "Export HTML...", Button::Small).clicked() {
                            export_html = true;
                        }
                        if button(ui, "Export CSV...", Button::Small).clicked() {
                            export_csv = true;
                        }
                        if button(ui, "Refresh", Button::Small).clicked() {
                            refresh = true;
                        }
                        if button(ui, "Close", Button::Small).clicked() {
                            close_now = true;
                        }
                    });
                });
        }

        if reset_preset {
            self.quoting_config.apply_machine_defaults(&self.job.machine);
            self.persist_quoting_config();
            self.regenerate_report_preview();
        } else if choose_logo {
            if let Some(path) = rfd::FileDialog::new()
                .add_filter("PNG Logo", &["png"])
                .pick_file()
            {
                self.quoting_config.logo_png_path = Some(path.display().to_string());
                self.persist_quoting_config();
                self.regenerate_report_preview();
            }
        } else if clear_logo {
            self.quoting_config.logo_png_path = None;
            self.persist_quoting_config();
            self.regenerate_report_preview();
        } else if metadata_changed {
            self.regenerate_report_preview();
        } else if config_changed {
            self.persist_quoting_config();
            self.regenerate_report_preview();
        } else if refresh {
            self.regenerate_report_preview();
        } else if export_pdf {
            let default_name = format!(
                "{}.pdf",
                self.report_preview
                    .as_ref()
                    .map_or_else(|| "sls_quote".to_owned(), |r| r.default_export_stem())
            );
            if let Some(path) = rfd::FileDialog::new()
                .add_filter("PDF Quote Sheet", &["pdf"])
                .set_file_name(&default_name)
                .save_file()
            {
                let rep = self.build_export_report();
                match rep
                    .to_pdf()
                    .map_err(|e| std::io::Error::other(e.to_string()))
                    .and_then(|bytes| std::fs::write(&path, bytes))
                    .and_then(|()| open_file_in_default_app(&path))
                {
                    Ok(()) => self.status = format!("Exported and opened PDF quote {}", path.display()),
                    Err(e) => self.status = format!("PDF quote export failed: {e}"),
                }
            }
        } else if open_html_now {
            let rep = self.build_export_report();
            let path = std::env::temp_dir().join("nestcraft_quote_report.html");
            match std::fs::write(&path, rep.to_html()).and_then(|()| open_file_in_default_app(&path)) {
                Ok(()) => self.status = format!("Opened A4 HTML quote {}", path.display()),
                Err(e) => self.status = format!("Failed to open HTML quote: {e}"),
            }
        } else if export_html {
            let default_name = format!(
                "{}.html",
                self.report_preview
                    .as_ref()
                    .map_or_else(|| "sls_quote".to_owned(), |r| r.default_export_stem())
            );
            if let Some(path) = rfd::FileDialog::new()
                .add_filter("HTML Quote Sheet", &["html"])
                .set_file_name(&default_name)
                .save_file()
            {
                let rep = self.build_export_report();
                match std::fs::write(&path, rep.to_html()).and_then(|()| open_file_in_default_app(&path)) {
                    Ok(()) => self.status = format!("Exported and opened HTML quote {}", path.display()),
                    Err(e) => self.status = format!("HTML quote export failed: {e}"),
                }
            }
        } else if export_csv
            && let Some(rep) = &self.report_preview
            && let Some(path) = rfd::FileDialog::new()
                .add_filter("CSV Report", &["csv"])
                .set_file_name(format!("{}.csv", rep.default_export_stem()))
                .save_file()
        {
            match std::fs::write(&path, rep.to_csv()).and_then(|()| open_file_in_default_app(&path)) {
                Ok(()) => self.status = format!("Exported and opened CSV report {}", path.display()),
                Err(e) => self.status = format!("CSV report export failed: {e}"),
            }
        }

        if close_now || !open {
            self.report_dialog_open = false;
        }
    }
}
