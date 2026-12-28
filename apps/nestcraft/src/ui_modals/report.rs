use super::{centered_modal_window, open_file_in_default_app};
use crate::app::*;
use nestcraft_core::report::{QuoteLanguage, QuoteScope, format_money_1dp};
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
        let mut scope_changed = false;
        let mut reset_qty_overrides = false;
        let mut qty_edit: Option<(u32, usize, usize)> = None;
        let mut note_edit: Option<(usize, Vec<u32>, String)> = None;
        let mut capture_detail_for: Option<nestcraft_core::model::PartId> = None;
        let mut edit_detail_for: Option<(nestcraft_core::model::PartId, u32)> = None;
        let t = Tokens::get();

        if let Some(rep) = self.report_preview.clone() {
            let cur = rep.config.currency_code.clone();
            let pp_margin = rep.config.effective_post_process_margin();
            let recon = rep.reconciliation();
            let show_internal = self.quoting_config.include_calculation_sheet;
            centered_modal_window(ctx, "SLS Quote & Build Report", &mut open)
                .resizable(true)
                .default_width(820.0)
                .show(ctx, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(egui::RichText::new("Machine:").small().color(t.text_dim));
                        ui.label(
                            egui::RichText::new(format!(
                                "{} ({:.0}×{:.0}×{:.0} mm)",
                                rep.machine_name,
                                rep.machine_size_mm[0],
                                rep.machine_size_mm[1],
                                rep.machine_size_mm[2],
                            ))
                            .strong()
                            .size(t.font_subtitle),
                        );
                        ui.separator();
                        ui.label(egui::RichText::new("Material:").small().color(t.text_dim));
                        ui.label(
                            egui::RichText::new(&rep.material.name)
                                .strong()
                                .size(t.font_subtitle),
                        );
                        ui.separator();
                        ui.label(egui::RichText::new(&rep.created_at).small().color(t.text_dim));
                    });

                    ui.add_space(4.0);
                    ui.horizontal_wrapped(|ui| {
                        egui::Frame::new()
                            .fill(t.panel)
                            .stroke(egui::Stroke::new(1.0, t.accent))
                            .corner_radius(4.0)
                            .inner_margin(egui::Margin::symmetric(8, 4))
                            .show(ui, |ui| {
                                ui.label(egui::RichText::new("QUOTED PARTS TOTAL").small().color(t.accent));
                                ui.label(
                                    egui::RichText::new(format!(
                                        "{} {cur}",
                                        format_money_1dp(recon.page2_grand_total)
                                    ))
                                    .strong()
                                    .color(t.accent),
                                );
                            });
                        ui.separator();
                        ui.label(format!(
                            "Full Build: {} {cur} (×{:.2})",
                            format_money_1dp(rep.margin_build_price),
                            rep.config.build_margin
                        ));
                        ui.separator();
                        let display_h = if rep.is_multi_bed_order() {
                            rep.order_est_build_hours
                        } else {
                            rep.est_build_hours
                        };
                        ui.label(format!("Time: {display_h:.1} h"));
                        ui.separator();
                        ui.label(format!(
                            "{} parts · {} unique · {:.2}% density",
                            rep.order_part_count,
                            rep.part_rows.len(),
                            rep.platform_density_pct
                        ));
                    });

                    ui.add_space(4.0);
                    ui.horizontal_wrapped(|ui| {
                        ui.label(egui::RichText::new("Quote Scope:").strong());
                        let scope = &mut self.report_quote_options.scope;
                        if ui
                            .selectable_value(scope, QuoteScope::OnBedOnly, "On Build Plate")
                            .on_hover_text("Quote only visible parts currently inside the machine envelope (1 bed).")
                            .changed()
                        {
                            scope_changed = true;
                        }
                        if ui
                            .selectable_value(
                                scope,
                                QuoteScope::FullOrderShared,
                                "Full Order (Shared)",
                            )
                            .on_hover_text(
                                "Quote full order (on-bed + overflow or edited Qty) scaling beds linearly, assuming remainder shares a mixed bed.",
                            )
                            .changed()
                        {
                            scope_changed = true;
                        }
                        if ui
                            .selectable_value(
                                scope,
                                QuoteScope::FullOrderDedicated,
                                "Full Order (Dedicated)",
                            )
                            .on_hover_text(
                                "Quote full order as dedicated builds: whole full beds + 1 partial bed with its own warm-up/setup time and powder pillow.",
                            )
                            .changed()
                        {
                            scope_changed = true;
                        }
                        if !self.report_quote_options.order_qty_overrides.is_empty()
                            && button(ui, "Reset Qtys", Button::Small).clicked()
                        {
                            reset_qty_overrides = true;
                        }
                    });

                    if rep.excluded_oob_count > 0 || rep.hidden_excluded_count > 0 {
                        let msg = if rep.quote_scope == QuoteScope::OnBedOnly {
                            format!(
                                "Excluded {} out-of-bounds part(s) outside machine & {} hidden part(s). Switch Quote Scope to Full Order to include overflow.",
                                rep.excluded_oob_count, rep.hidden_excluded_count
                            )
                        } else if rep.hidden_excluded_count > 0 {
                            format!(
                                "Included {} overflow part(s) in Full Order estimate ({}); {} hidden part(s) excluded.",
                                rep.excluded_oob_count,
                                rep.order_scope_summary(),
                                rep.hidden_excluded_count
                            )
                        } else {
                            format!(
                                "Included {} overflow part(s) in Full Order estimate: {}.",
                                rep.excluded_oob_count,
                                rep.order_scope_summary()
                            )
                        };
                        let tone = if rep.quote_scope == QuoteScope::OnBedOnly {
                            StatusTone::Warning
                        } else {
                            StatusTone::Dim
                        };
                        status_line(ui, &msg, tone);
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

                    // Dual-column quote summary (Build Specifications | Cost Comparison).
                    ui.columns(2, |cols| {
                        cols[0].label(egui::RichText::new("Build Specifications").strong());
                        cols[0].add_space(4.0);
                        egui::Grid::new("quote_left_meta_grid")
                            .num_columns(2)
                            .spacing([14.0, 5.0])
                            .show(&mut cols[0], |ui| {
                                ui.label("Outbox (X × Y × Z):");
                                ui.label(format!(
                                    "{:.1} × {:.1} × {:.1} mm",
                                    rep.outbox_mm[0], rep.outbox_mm[1], rep.outbox_mm[2]
                                ));
                                ui.end_row();

                                ui.label("Platform Density:");
                                ui.label(format!("{:.2}%", rep.platform_density_pct));
                                ui.end_row();

                                ui.label("Platform Cake Weight:");
                                ui.label(format!(
                                    "{:.2} kg ({} · {:.1} mm pillow)",
                                    rep.platform_weight_kg,
                                    rep.material.short_code,
                                    rep.config.pillow_z_mm
                                ));
                                ui.end_row();

                                ui.label("Footprint Ratio:");
                                ui.label(format!("{:.1}% of bed XY", rep.footprint_ratio * 100.0));
                                ui.end_row();

                                ui.label("Est. Build Time:");
                                if rep.is_multi_bed_order() {
                                    ui.label(
                                        egui::RichText::new(format!(
                                            "{:.1} h/bed ({:.1} h total)",
                                            rep.est_build_hours, rep.order_est_build_hours
                                        ))
                                        .strong(),
                                    );
                                } else {
                                    ui.label(format!("{:.1} h", rep.est_build_hours));
                                }
                                ui.end_row();

                                if rep.is_multi_bed_order() {
                                    ui.label(egui::RichText::new("Order Scope:").strong());
                                    ui.label(
                                        egui::RichText::new(rep.order_scope_summary())
                                            .strong()
                                            .color(t.accent),
                                    );
                                    ui.end_row();
                                }
                            });

                        cols[1].label(egui::RichText::new("Cost Comparison (Build vs. Parts)").strong());
                        cols[1].add_space(4.0);
                        egui::Grid::new("quote_right_cost_grid")
                            .num_columns(4)
                            .spacing([12.0, 5.0])
                            .show(&mut cols[1], |ui| {
                                ui.label(egui::RichText::new("Component").small().color(t.text_dim));
                                ui.label(egui::RichText::new("Build").small().color(t.text_dim));
                                ui.label(egui::RichText::new("Parts").small().color(t.text_dim));
                                ui.label("");
                                ui.end_row();

                                ui.label("Handling (shared):");
                                ui.label(egui::RichText::new(format_money_1dp(rep.handling_cost)).strong());
                                ui.label(egui::RichText::new("—").color(t.text_dim));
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

                                if show_internal {
                                    ui.label(egui::RichText::new("Direct Cost (pre-margin):").strong());
                                    ui.label(egui::RichText::new(format_money_1dp(rep.total_build_cost)).strong());
                                    ui.label(egui::RichText::new(format_money_1dp(rep.total_parts_cost)).strong());
                                    ui.label(&cur);
                                    ui.end_row();

                                    ui.label("Markup Multiplier:");
                                    ui.label(format!("×{:.2}", rep.config.build_margin));
                                    ui.label(format!("×{:.2}", rep.config.part_margin));
                                    ui.label("");
                                    ui.end_row();
                                }

                                ui.label(egui::RichText::new("Quoted Print Price:").strong());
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

                                ui.label(egui::RichText::new("Avg. / Part (print only):").strong());
                                ui.label(format_money_1dp(rep.per_part_build_price()));
                                ui.label(format_money_1dp(rep.per_part_price));
                                ui.label(&cur);
                                ui.end_row();
                            });
                    });

                    ui.add_space(6.0);
                    egui::CollapsingHeader::new("Quoting Parameters & Branding")
                        .default_open(false)
                        .show(ui, |ui| {
                            config_changed |= super::draw_active_machine_quoting_grid(
                                ui,
                                "quote_params_edit_grid",
                                &mut self.quoting_config,
                                &cur,
                                true,
                            );
                            egui::Grid::new("quote_branding_edit_grid")
                                .num_columns(4)
                                .spacing([10.0, 5.0])
                                .show(ui, |ui| {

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

                    ui.add_space(6.0);
                    egui::CollapsingHeader::new("Calculation Basis — Legacy 2022 Model (Supervisor Review)")
                        .default_open(false)
                        .show(ui, |ui| {
                            ui.label(
                                egui::RichText::new(format!(
                                    "1. Handling ({:.1}% of Parts): MAX({:.1}, ROUND({:.1} × {}^{:.3}, 1)) × {} = {} {cur} (floor {})",
                                    rep.handling_share_of_parts_pct(),
                                    rep.config.handling_min_per_part,
                                    rep.config.handling_coeff,
                                    rep.order_part_count.min(rep.config.handling_cap_qty.max(1)),
                                    rep.config.handling_exp,
                                    rep.order_part_count,
                                    format_money_1dp(rep.handling_cost),
                                    if rep.handling_floor_hit { "active" } else { "not hit" },
                                ))
                                .small(),
                            );
                            ui.label(
                                egui::RichText::new(format!(
                                    "2. Build Time & Print: ROUND({:.1}/{:.1}, 1) + {:.1} = {:.1} h × {:.0}/h = {} {cur} (Parts ×{:.1}% XY = {})",
                                    rep.outbox_mm[2],
                                    rep.config.build_rate_mm_per_hr,
                                    rep.config.setup_hrs,
                                    rep.est_build_hours,
                                    rep.config.machine_cost_per_hr,
                                    format_money_1dp(rep.printing_build_cost),
                                    rep.footprint_ratio * 100.0,
                                    format_money_1dp(rep.printing_parts_cost),
                                ))
                                .small(),
                            );
                            ui.label(
                                egui::RichText::new(format!(
                                    "3. Material ({:.0}% virgin, {:.1} mm pillow, {:.1}/kg): Cake {:.3} kg → {} | Parts {:.3} kg → {} {cur}",
                                    rep.material.recovery_rate * 100.0,
                                    rep.config.pillow_z_mm,
                                    rep.material.powder_price_per_kg,
                                    rep.platform_weight_kg,
                                    format_money_1dp(rep.material_build_cost),
                                    rep.parts_bbox_weight_kg,
                                    format_money_1dp(rep.material_parts_cost),
                                ))
                                .small(),
                            );
                            ui.label(
                                egui::RichText::new(format!(
                                    "4. Markups & Alloc: Build ×{:.2} | Parts ×{:.2} | Post-Process ×{pp_margin:.2} | Min Part {:.1} | H=1/N, M=eff. wt, P=bbox vol",
                                    rep.config.build_margin,
                                    rep.config.part_margin,
                                    rep.config.part_min_price,
                                ))
                                .small(),
                            );
                            let addon_note = if recon.min_order_shortfall_quoted > 1e-6 {
                                format!(" (incl. +{} min order)", format_money_1dp(recon.min_order_shortfall_quoted))
                            } else {
                                String::new()
                            };
                            status_line(
                                ui,
                                &format!(
                                    "P.1 → P.2 Reconciliation: P.1 Print {} + Decay {} + Min Floor {} + Add-ons {}{addon_note} = P.2 Total {} {cur}",
                                    format_money_1dp(recon.page1_print_parts),
                                    format_money_1dp(recon.qty_decay_delta),
                                    format_money_1dp(recon.min_floor_delta),
                                    format_money_1dp(recon.addons_quoted_total),
                                    format_money_1dp(recon.page2_grand_total),
                                ),
                                if recon.min_order_shortfall_quoted > 1e-6 {
                                    StatusTone::Warning
                                } else {
                                    StatusTone::Dim
                                },
                            );
                        });

                    ui.add_space(6.0);
                    ui.separator();
                    egui::ScrollArea::vertical()
                        .id_salt("report_parts_table_scroll")
                        .max_height(210.0)
                        .show(ui, |ui| {
                            egui::Grid::new("report_parts_table")
                                .striped(true)
                                .num_columns(6)
                                .spacing([10.0, 4.0])
                                .show(ui, |ui| {
                                    ui.label(egui::RichText::new("Qty").strong());
                                    ui.label(egui::RichText::new("Part").strong());
                                    ui.label(egui::RichText::new("Finish Summary").strong());
                                    ui.label(egui::RichText::new(format!("Unit ({cur})")).strong());
                                    ui.label(egui::RichText::new(format!("Total ({cur})")).strong());
                                    ui.label(egui::RichText::new("Notes").strong());
                                    ui.end_row();

                                    for (row_idx, row) in rep.part_rows.iter().enumerate() {
                                        ui.vertical(|ui| {
                                            let mut q = row.qty;
                                            if ui
                                                .add(
                                                    egui::DragValue::new(&mut q)
                                                        .range(1..=100_000)
                                                        .speed(0.25),
                                                )
                                                .on_hover_text(
                                                    "Order quantity (edit to quote a different batch size without duplicating meshes)",
                                                )
                                                .changed()
                                            {
                                                if let Some(&rep_id) = row.instance_ids.first() {
                                                    qty_edit = Some((
                                                        rep_id,
                                                        q,
                                                        row.on_bed_qty + row.overflow_qty,
                                                    ));
                                                }
                                            }
                                            if rep.is_multi_bed_order() && row.qty != row.on_bed_qty {
                                                ui.label(
                                                    egui::RichText::new(format!(
                                                        "{}/bed",
                                                        row.on_bed_qty
                                                    ))
                                                    .small()
                                                    .color(t.text_dim),
                                                );
                                            }
                                        });
                                        ui.vertical(|ui| {
                                            ui.label(egui::RichText::new(&row.name).strong());
                                            ui.horizontal(|ui| {
                                                ui.label(
                                                    egui::RichText::new(format!(
                                                        "{:.1}×{:.1}×{:.1} mm · {:.1} cm³",
                                                        row.size_mm[0],
                                                        row.size_mm[1],
                                                        row.size_mm[2],
                                                        row.volume_cm3
                                                    ))
                                                    .small()
                                                    .color(t.text_dim),
                                                );
                                                if !row.is_manifold {
                                                    ui.label(
                                                        egui::RichText::new("Mesh Err")
                                                            .small()
                                                            .color(t.error),
                                                    );
                                                }
                                            });
                                        });
                                        if row.finish_summary.is_empty() {
                                            ui.label(egui::RichText::new("-").color(t.text_dim));
                                        } else {
                                            ui.label(&row.finish_summary);
                                        }
                                        ui.vertical(|ui| {
                                            ui.label(egui::RichText::new(format_money_1dp(row.unit_price)).strong());
                                            if row.addons_unit_price > 1e-6 {
                                                ui.label(
                                                    egui::RichText::new(format!(
                                                        "{} + {}",
                                                        format_money_1dp(row.base_unit_price),
                                                        format_money_1dp(row.addons_unit_price)
                                                    ))
                                                    .small()
                                                    .color(t.text_dim),
                                                );
                                            }
                                            if show_internal {
                                                ui.label(
                                                    egui::RichText::new(format!(
                                                        "Handl {} · Mat {} · Print {}",
                                                        format_money_1dp(row.allocation.handling_per_part),
                                                        format_money_1dp(row.allocation.material_per_part),
                                                        format_money_1dp(row.allocation.printing_per_part),
                                                    ))
                                                    .small()
                                                    .color(t.text_dim),
                                                );
                                            }
                                        });
                                        ui.label(
                                            egui::RichText::new(format_money_1dp(row.line_total))
                                                .strong(),
                                        );
                                        ui.vertical(|ui| {
                                            let mut note_buf = row.notes.clone();
                                            if ui
                                                .add(
                                                    egui::TextEdit::singleline(&mut note_buf)
                                                        .id_salt(("quote_part_note", row_idx))
                                                        .hint_text("Add note...")
                                                        .desired_width(150.0),
                                                )
                                                .changed()
                                            {
                                                note_edit = Some((
                                                    row_idx,
                                                    row.instance_ids.clone(),
                                                    note_buf,
                                                ));
                                            }
                                            ui.horizontal_wrapped(|ui| {
                                                let pid =
                                                    nestcraft_core::model::PartId(row.part_id);
                                                if button(ui, "+ Detail", Button::Small)
                                                    .on_hover_text(
                                                        "Capture a screen region as a detail image & note for this part (Quote Page 3 & Cleaning Sheet)",
                                                    )
                                                    .clicked()
                                                {
                                                    capture_detail_for = Some(pid);
                                                }
                                                if let Some(imgs) =
                                                    rep.part_detail_images.get(&row.part_id)
                                                {
                                                    for d in imgs {
                                                        let lbl = format!("#{}", d.id);
                                                        if button(ui, &lbl, Button::Small)
                                                            .on_hover_text(if d.note.trim().is_empty() {
                                                                "View/edit detail image"
                                                            } else {
                                                                d.note.trim()
                                                            })
                                                            .clicked()
                                                        {
                                                            edit_detail_for = Some((pid, d.id));
                                                        }
                                                    }
                                                }
                                            });
                                        });
                                        ui.end_row();
                                    }

                                    if !rep.part_rows.is_empty() {
                                        ui.label(
                                            egui::RichText::new(format!(
                                                "{}",
                                                rep.order_part_count
                                            ))
                                            .strong(),
                                        );
                                        ui.label(
                                            egui::RichText::new("Parts & Post-Processing Total")
                                                .strong(),
                                        );
                                        if rep.total_inserts > 0 {
                                            ui.label(
                                                egui::RichText::new(format!(
                                                    "{} total inserts",
                                                    rep.total_inserts
                                                ))
                                                .strong(),
                                            );
                                        } else {
                                            ui.label("");
                                        }
                                        ui.label("");
                                        ui.label(
                                            egui::RichText::new(format!(
                                                "{} {cur}",
                                                format_money_1dp(rep.parts_table_total())
                                            ))
                                            .strong()
                                            .color(t.accent),
                                        );
                                        ui.label("");
                                        ui.end_row();
                                    }
                                });
                        });

                    if !rep.post_process_breakdown.is_empty() {
                        ui.add_space(6.0);
                        ui.label(
                            egui::RichText::new(
                                "Post-Processing & Hardware Summary (already included above — breakdown only, not added)",
                            )
                            .strong(),
                        );
                        ui.add_space(2.0);
                        let pp_cols = if show_internal { 6 } else { 5 };
                        egui::Grid::new("report_pp_breakdown_grid")
                            .striped(true)
                            .num_columns(pp_cols)
                            .spacing([12.0, 3.0])
                            .show(ui, |ui| {
                                ui.label(egui::RichText::new("Process / Hardware").small().color(t.text_dim));
                                ui.label(egui::RichText::new("Parts").small().color(t.text_dim));
                                ui.label(egui::RichText::new("Total Qty").small().color(t.text_dim));
                                ui.label(egui::RichText::new("Active Rule (pre-markup)").small().color(t.text_dim));
                                if show_internal {
                                    ui.label(
                                        egui::RichText::new(format!("Cost (pre-markup, {cur})"))
                                            .small()
                                            .color(t.text_dim),
                                    );
                                }
                                ui.label(
                                    egui::RichText::new(format!("Price (×{pp_margin:.2}, {cur})"))
                                        .small()
                                        .color(t.text_dim),
                                );
                                ui.end_row();

                                let mut cost_sum = 0.0_f64;
                                let mut quoted_sum = 0.0_f64;
                                let mut inserts_sum = 0u32;
                                for row in &rep.post_process_breakdown {
                                    cost_sum += row.cost;
                                    quoted_sum += row.quoted_price;
                                    if let Some(ins_qty) = row.insert_qty {
                                        inserts_sum = inserts_sum.saturating_add(ins_qty);
                                    }
                                    ui.label(&row.label);
                                    ui.label(format!("{}", row.part_qty));
                                    if let Some(ins_qty) = row.insert_qty {
                                        ui.label(ins_qty.to_string());
                                    } else {
                                        ui.label(egui::RichText::new("-").color(t.text_dim));
                                    }
                                    let rule_col = if row.shortfall_pre_markup > 1e-6 {
                                        t.warning
                                    } else {
                                        t.text_dim
                                    };
                                    ui.label(egui::RichText::new(&row.rule_summary).small().color(rule_col));
                                    if show_internal {
                                        ui.label(format_money_1dp(row.cost));
                                    }
                                    ui.label(format_money_1dp(row.quoted_price));
                                    ui.end_row();
                                }
                                ui.label(egui::RichText::new("Total Post-Processing & Hardware").strong());
                                ui.label("");
                                if inserts_sum > 0 {
                                    ui.label(egui::RichText::new(format!("{inserts_sum} inserts")).strong());
                                } else {
                                    ui.label("");
                                }
                                ui.label(
                                    egui::RichText::new(format!(
                                        "Markup ×{pp_margin:.2} (configured in Quoting DB)"
                                    ))
                                    .small()
                                    .color(t.text_dim),
                                );
                                if show_internal {
                                    ui.label(egui::RichText::new(format_money_1dp(cost_sum)).strong());
                                }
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
                    ui.horizontal_wrapped(|ui| {
                        if ui
                            .checkbox(
                                &mut self.quoting_config.include_parts_table,
                                "Include Parts Table (HTML/PDF)",
                            )
                            .changed()
                        {
                            config_changed = true;
                        }
                        if ui
                            .checkbox(
                                &mut self.quoting_config.include_calculation_sheet,
                                "Include Calculation Basis in Quote (HTML/PDF)",
                            )
                            .changed()
                        {
                            config_changed = true;
                        }
                        ui.separator();
                        ui.label("HTML Language:");
                        for lang in QuoteLanguage::ALL {
                            if ui
                                .selectable_value(
                                    &mut self.quoting_config.quote_language,
                                    lang,
                                    lang.label(),
                                )
                                .changed()
                            {
                                config_changed = true;
                            }
                        }
                    });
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

        if let Some((row_idx, inst_ids, new_note)) = note_edit {
            let proto_quotings: std::collections::HashMap<
                nestcraft_core::model::PartId,
                nestcraft_core::model::PartQuotingParams,
            > = self
                .job
                .parts
                .iter()
                .map(|p| (p.id, p.quoting.clone()))
                .collect();
            for inst in &mut self.job.instances {
                if inst_ids.contains(&inst.id.0) {
                    let seed = proto_quotings.get(&inst.part_id).cloned().unwrap_or_default();
                    let q = inst.quoting.get_or_insert(seed);
                    q.shop_notes.clone_from(&new_note);
                }
            }
            if let Some(prev) = self.report_preview.as_mut()
                && let Some(row) = prev.part_rows.get_mut(row_idx)
            {
                row.notes = new_note;
            }
            self.mark_dirty();
        }

        if let Some((rep_inst_id, new_qty, default_qty)) = qty_edit {
            if self.report_quote_options.scope == QuoteScope::OnBedOnly {
                self.report_quote_options.scope = QuoteScope::FullOrderShared;
            }
            if new_qty == default_qty && default_qty > 0 {
                self.report_quote_options
                    .order_qty_overrides
                    .remove(&rep_inst_id);
            } else {
                self.report_quote_options
                    .order_qty_overrides
                    .insert(rep_inst_id, new_qty.clamp(1, 100_000));
            }
            scope_changed = true;
        }
        if reset_qty_overrides {
            self.report_quote_options.order_qty_overrides.clear();
            scope_changed = true;
        }

        if reset_preset {
            self.quoting_config.apply_machine_defaults(&self.job.machine);
            self.persist_quoting_config();
            self.regenerate_report_preview();
        } else if scope_changed {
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
        } else if export_pdf || export_html || export_csv {
            let stem = self
                .report_preview
                .as_ref()
                .map_or_else(|| "sls_quote".to_owned(), |r| r.default_export_stem());
            let (filter_name, ext, kind) = if export_pdf {
                ("PDF Quote Sheet", "pdf", "PDF quote")
            } else if export_html {
                ("HTML Quote Sheet", "html", "HTML quote")
            } else {
                ("CSV Report", "csv", "CSV report")
            };
            if let Some(path) = rfd::FileDialog::new()
                .add_filter(filter_name, &[ext])
                .set_file_name(format!("{stem}.{ext}"))
                .save_file()
            {
                let mut pdf_lost_unicode = false;
                let res = if export_pdf {
                    let rep = self.build_export_report();
                    pdf_lost_unicode = rep.has_non_ascii_pdf_text();
                    rep.to_pdf()
                        .map_err(|e| std::io::Error::other(e.to_string()))
                } else if export_html {
                    Ok(self.build_export_report().to_html().into_bytes())
                } else {
                    Ok(self
                        .report_preview
                        .as_ref()
                        .map(|r| r.to_csv().into_bytes())
                        .unwrap_or_default())
                };
                match res
                    .and_then(|bytes| std::fs::write(&path, bytes))
                    .and_then(|()| open_file_in_default_app(&path))
                {
                    Ok(()) if pdf_lost_unicode => {
                        self.status = format!(
                            "Exported PDF {} (some non-ASCII characters replaced with '?'; use HTML export for full Unicode/Hebrew)",
                            path.display()
                        );
                    }
                    Ok(()) => self.status = format!("Exported and opened {kind} {}", path.display()),
                    Err(e) => self.status = format!("{kind} export failed: {e}"),
                }
            }
        } else if open_html_now {
            let rep = self.build_export_report();
            let path = std::env::temp_dir().join("nestcraft_quote_report.html");
            match std::fs::write(&path, rep.to_html()).and_then(|()| open_file_in_default_app(&path)) {
                Ok(()) => self.status = format!("Opened A4 HTML quote {}", path.display()),
                Err(e) => self.status = format!("Failed to open HTML quote: {e}"),
            }
        }

        if let Some(pid) = capture_detail_for {
            self.start_detail_image_capture(pid, true);
            return;
        }
        if let Some((pid, did)) = edit_detail_for {
            self.open_edit_detail_image_modal(ctx, pid, did, true);
            return;
        }

        if close_now || !open {
            self.report_dialog_open = false;
        }
    }
}
