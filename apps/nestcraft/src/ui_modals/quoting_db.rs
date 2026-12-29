use super::centered_modal_window;
use crate::app::*;
use nestcraft_core::formula::{FormulaTemplate, validate_formula};
use nestcraft_core::model::{InsertCatalogItem, PartQuotingParams, ThreadedInsertSpec, default_insert_catalog};
use nestcraft_core::report::{
    MachinePricingEntry, MaterialEntry, QtyDecayConfig, QtyDecayMode, QtyDecayTier,
    SamplePartQuoteInput, SlaMachinePricingEntry, SlaMaterialEntry, compute_sample_part_quote,
    default_machine_pricings, default_materials, default_post_processes,
    default_sla_machine_pricings, default_sla_materials, default_sla_post_processes,
    format_money_1dp,
};
use nestcraft_core::studio::ProcessStudio;
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::{Button, Segments, StatusTone, button, segmented, status_line};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum QuotingDbTab {
    #[default]
    PostProcessing,
    Inserts,
    Materials,
    Machines,
    DecayAndFormulas,
    TimeModel,
    General,
}

impl QuotingDbTab {
    const ALL: [Self; 7] = [
        Self::PostProcessing,
        Self::Inserts,
        Self::Materials,
        Self::Machines,
        Self::DecayAndFormulas,
        Self::TimeModel,
        Self::General,
    ];

    const fn label(self) -> &'static str {
        match self {
            Self::PostProcessing => "Post-Processing",
            Self::Inserts => "Inserts",
            Self::Materials => "Materials",
            Self::Machines => "Machines",
            Self::DecayAndFormulas => "Qty Decay & Formulas",
            Self::TimeModel => "Time Model (RL)",
            Self::General => "General",
        }
    }
}

#[derive(Debug, Clone)]
pub(crate) struct QuotingDbUiState {
    pub studio_scope: ProcessStudio,
    pub tab: QuotingDbTab,
    pub insert_filter: String,
    pub sample_part_id: Option<u32>,
    pub sample_qty: usize,
    pub sample_override_quoting: Option<PartQuotingParams>,
    pub sample_test_insert_key: String,
    pub sample_test_insert_qty: u32,
}

impl Default for QuotingDbUiState {
    fn default() -> Self {
        Self {
            studio_scope: ProcessStudio::Sls,
            tab: QuotingDbTab::PostProcessing,
            insert_filter: String::new(),
            sample_part_id: None,
            sample_qty: 1,
            sample_override_quoting: None,
            sample_test_insert_key: "m3".to_owned(),
            sample_test_insert_qty: 0,
        }
    }
}

fn remove_row_button(ui: &mut egui::Ui, can_remove: bool, idx: usize, remove_idx: &mut Option<usize>) {
    if can_remove && button(ui, "×", Button::Small).clicked() {
        *remove_idx = Some(idx);
    } else if !can_remove {
        ui.label("");
    }
}

fn remove_if_set<T>(items: &mut Vec<T>, remove_idx: Option<usize>) -> bool {
    if let Some(idx) = remove_idx
        && idx < items.len()
    {
        items.remove(idx);
        true
    } else {
        false
    }
}

impl NestCraftApp {
    pub(crate) fn open_quoting_db_dialog(&mut self) {
        self.quoting_db_ui.studio_scope = self.active_studio;
        // Sync sample preview to currently selected part if available.
        if let Some(sel_id) = self.selected
            && let Some(inst) = self.job.instance(sel_id)
        {
            self.quoting_db_ui.sample_part_id = Some(inst.part_id.0);
            self.quoting_db_ui.sample_override_quoting = None;
            let count = self
                .job
                .instances
                .iter()
                .filter(|i| i.part_id == inst.part_id)
                .count()
                .max(1);
            self.quoting_db_ui.sample_qty = count;
        } else if let Some(first) = self.job.parts.first() {
            self.quoting_db_ui.sample_part_id = Some(first.id.0);
            self.quoting_db_ui.sample_override_quoting = None;
            let count = self
                .job
                .instances
                .iter()
                .filter(|i| i.part_id == first.id)
                .count()
                .max(1);
            self.quoting_db_ui.sample_qty = count;
        }
        self.quoting_db_dialog_open = true;
    }

    pub(crate) fn draw_quoting_db_modal(&mut self, ctx: &egui::Context) {
        if !self.quoting_db_dialog_open {
            return;
        }

        let mut open = self.quoting_db_dialog_open;
        let mut changed = false;
        let mut close_now = false;
        let t = Tokens::get();
        let cur = self.quoting_config.currency_code.clone();

        centered_modal_window(ctx, "Quoting Database & Pricing Rules", &mut open)
            .resizable(false)
            .fixed_size([1100.0, 640.0])
            .show(ctx, |ui| {
                // Top tab bar + SLS | SLA scope switcher
                ui.horizontal(|ui| {
                    let mut scope_idx = usize::from(self.quoting_db_ui.studio_scope == ProcessStudio::Sla);
                    if segmented(
                        ui,
                        &mut scope_idx,
                        &["SLS", "SLA"],
                        Segments {
                            dense: true,
                            ..Default::default()
                        },
                    ) {
                        self.quoting_db_ui.studio_scope = if scope_idx == 1 {
                            ProcessStudio::Sla
                        } else {
                            ProcessStudio::Sls
                        };
                    }
                    ui.separator();
                    let mut tab_idx = QuotingDbTab::ALL
                        .iter()
                        .position(|&x| x == self.quoting_db_ui.tab)
                        .unwrap_or(0);
                    let tab_labels: Vec<&str> = QuotingDbTab::ALL.iter().map(|t| t.label()).collect();
                    if segmented(ui, &mut tab_idx, &tab_labels, Segments::default())
                        && let Some(&next) = QuotingDbTab::ALL.get(tab_idx)
                    {
                        self.quoting_db_ui.tab = next;
                    }
                });
                ui.add_space(6.0);
                ui.separator();

                // Fixed asymmetric split: 750px tables on the left, 310px live preview on the right.
                ui.horizontal_top(|ui| {
                    ui.allocate_ui_with_layout(
                        egui::vec2(750.0, 500.0),
                        egui::Layout::top_down(egui::Align::Min),
                        |ui| {
                            egui::ScrollArea::both()
                                .id_salt("quoting_db_left_scroll")
                                .max_width(750.0)
                                .max_height(500.0)
                                .show(ui, |ui| {
                                    match self.quoting_db_ui.tab {
                                        QuotingDbTab::PostProcessing => {
                                            changed |= self.draw_quoting_db_post_processing(ui, &cur);
                                        }
                                        QuotingDbTab::Inserts => {
                                            changed |= self.draw_quoting_db_inserts(ui, &cur);
                                        }
                                        QuotingDbTab::Materials => {
                                            changed |= self.draw_quoting_db_materials(ui, &cur);
                                        }
                                        QuotingDbTab::Machines => {
                                            changed |= self.draw_quoting_db_machines(ui, &cur);
                                        }
                                        QuotingDbTab::DecayAndFormulas => {
                                            changed |= self.draw_quoting_db_decay(ui, &cur);
                                        }
                                        QuotingDbTab::TimeModel => {
                                            self.draw_quoting_db_time_model(ui);
                                        }
                                        QuotingDbTab::General => {
                                            changed |= self.draw_quoting_db_general(ui);
                                        }
                                    }
                                });
                        },
                    );

                    ui.separator();

                    ui.allocate_ui_with_layout(
                        egui::vec2(310.0, 500.0),
                        egui::Layout::top_down(egui::Align::Min),
                        |ui| {
                            egui::ScrollArea::vertical()
                                .id_salt("quoting_db_preview_scroll")
                                .max_width(310.0)
                                .max_height(500.0)
                                .show(ui, |ui| {
                                    self.draw_quoting_db_live_preview(ui, &cur, &t);
                                });
                        },
                    );
                });

                ui.add_space(6.0);
                ui.separator();
                ui.horizontal(|ui| {
                    status_line(
                        ui,
                        "All changes save automatically to quoting.json and update live quotes.",
                        StatusTone::Dim,
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if button(ui, "Close", Button::Primary).clicked() {
                            close_now = true;
                        }
                    });
                });
            });

        let pointer_down = ctx.input(|i| i.pointer.any_down());
        if changed {
            self.quoting_config.sync_flat_fees_from_post_processes();
            self.quoting_config = self.quoting_config.sanitized();
            if !pointer_down {
                self.persist_quoting_config();
            }
            if self.report_dialog_open {
                self.regenerate_report_preview();
            }
        }
        if close_now {
            open = false;
        }
        if !open {
            self.persist_quoting_config();
        }
        self.quoting_db_dialog_open = open;
    }

    fn draw_quoting_db_post_processing(&mut self, ui: &mut egui::Ui, cur: &str) -> bool {
        if self.quoting_db_ui.studio_scope == ProcessStudio::Sla {
            return self.draw_quoting_db_sla_post_processing(ui, cur);
        }
        let mut changed = false;
        let t = Tokens::get();
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("SLS Post-Processing & Finishing Options").strong());
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if button(ui, "Reset Defaults", Button::Small).clicked() {
                    let defaults = nestcraft_core::report::QuotingConfig::default();
                    self.quoting_config.post_processes = default_post_processes();
                    self.quoting_config.dye_other_color_surcharge =
                        defaults.dye_other_color_surcharge;
                    self.quoting_config.paint_finish_surcharges = Default::default();
                    changed = true;
                }
            });
        });
        ui.add_space(4.0);

        egui::Grid::new("quoting_db_pp_grid")
            .striped(true)
            .num_columns(9)
            .spacing([8.0, 6.0])
            .show(ui, |ui| {
                ui.label(egui::RichText::new("On").small().color(t.text_dim));
                ui.label(egui::RichText::new("Option").small().color(t.text_dim));
                ui.label(egui::RichText::new(format!("Base ({cur})")).small().color(t.text_dim));
                ui.label(egui::RichText::new(format!("Area ({cur}/cm²)"))
                    .small()
                    .color(t.text_dim));
                ui.label(egui::RichText::new(format!("Vol ({cur}/cm³)"))
                    .small()
                    .color(t.text_dim));
                ui.label(egui::RichText::new(format!("Min ({cur})")).small().color(t.text_dim));
                ui.label(egui::RichText::new(format!("Min Order ({cur})"))
                    .small()
                    .color(t.text_dim));
                ui.label(egui::RichText::new("Decay").small().color(t.text_dim));
                ui.label(egui::RichText::new("Formula Template").small().color(t.text_dim));
                ui.end_row();

                for (idx, pp) in self.quoting_config.post_processes.iter_mut().enumerate() {
                    if ui.checkbox(&mut pp.enabled, "").changed() {
                        changed = true;
                    }
                    if ui
                        .add_sized(
                            [165.0, 22.0],
                            egui::TextEdit::singleline(&mut pp.label).desired_width(165.0),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if pp.id == "paint_coating" {
                        ui.label(
                            egui::RichText::new("Manual quote (excluded)")
                                .small()
                                .italics()
                                .color(t.text_dim),
                        );
                        ui.label("");
                        ui.label("");
                        ui.label("");
                        ui.label("");
                        ui.label("");
                        ui.label("");
                        ui.end_row();
                        continue;
                    }
                    if ui
                        .add(
                            egui::DragValue::new(&mut pp.base_fee)
                                .speed(0.5)
                                .range(0.0..=10_000.0),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(
                            egui::DragValue::new(&mut pp.area_rate)
                                .speed(0.01)
                                .range(0.0..=1_000.0)
                                .max_decimals(3),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(
                            egui::DragValue::new(&mut pp.volume_rate)
                                .speed(0.01)
                                .range(0.0..=1_000.0)
                                .max_decimals(3),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(
                            egui::DragValue::new(&mut pp.min_fee)
                                .speed(0.5)
                                .range(0.0..=10_000.0),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(
                            egui::DragValue::new(&mut pp.min_order_price)
                                .speed(1.0)
                                .range(0.0..=100_000.0),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui.checkbox(&mut pp.qty_decay_enabled, "").changed() {
                        changed = true;
                    }
                    ui.horizontal(|ui| {
                        egui::ComboBox::from_id_salt(("pp_formula", idx))
                            .selected_text(pp.formula.label())
                            .width(195.0)
                            .show_ui(ui, |ui| {
                                for preset in FormulaTemplate::all_presets() {
                                    let selected = std::mem::discriminant(&pp.formula)
                                        == std::mem::discriminant(&preset);
                                    if ui.selectable_label(selected, preset.label()).clicked() {
                                        pp.formula = preset;
                                        changed = true;
                                    }
                                }
                            });
                        if button(ui, "Reset", Button::Small)
                            .on_hover_text("Reset this option's formula to its default")
                            .clicked()
                        {
                            pp.formula = default_post_processes()
                                .into_iter()
                                .find(|d| d.id == pp.id)
                                .map(|d| d.formula)
                                .unwrap_or(FormulaTemplate::Standard);
                            changed = true;
                        }
                    });
                    ui.end_row();

                    if let FormulaTemplate::Custom(expr) = &mut pp.formula {
                        ui.label("");
                        ui.label(egui::RichText::new("Expr:").small().color(t.text_dim));
                        if ui
                            .add(
                                egui::TextEdit::singleline(expr)
                                    .hint_text("e.g. base + area * rate")
                                    .desired_width(180.0),
                            )
                            .changed()
                        {
                            changed = true;
                        }
                        match validate_formula(expr) {
                            Ok(()) => {
                                ui.label(egui::RichText::new("Valid").small().color(t.accent));
                            }
                            Err(err) => {
                                ui.label(egui::RichText::new(err).small().color(t.error));
                            }
                        }
                        ui.label("");
                        ui.label("");
                        ui.label("");
                        ui.end_row();
                    }
                }
            });

        ui.add_space(8.0);
        ui.separator();
        ui.label(egui::RichText::new("Post-Processing & Inserts Markup").strong());
        ui.horizontal_wrapped(|ui| {
            let mut inherit = self.quoting_config.post_process_margin.is_none();
            if ui
                .checkbox(
                    &mut inherit,
                    format!(
                        "Inherit Parts Markup (×{:.2})",
                        self.quoting_config.part_margin
                    ),
                )
                .changed()
            {
                self.quoting_config.post_process_margin = if inherit {
                    None
                } else {
                    Some(self.quoting_config.part_margin)
                };
                changed = true;
            }
            if let Some(m) = self.quoting_config.post_process_margin.as_mut() {
                if ui
                    .add(
                        egui::DragValue::new(m)
                            .speed(0.05)
                            .range(1.0..=20.0)
                            .prefix("×"),
                    )
                    .changed()
                {
                    changed = true;
                }
                if button(ui, "No Markup (×1.00)", Button::Small).clicked() {
                    *m = 1.0;
                    changed = true;
                }
            }
        });
        ui.add_space(8.0);
        ui.separator();
        ui.label(egui::RichText::new("Dye Color Surcharge").strong());
        ui.horizontal(|ui| {
            ui.label("Dye Other Color (non-Black):");
            if ui
                .add(
                    egui::DragValue::new(&mut self.quoting_config.dye_other_color_surcharge)
                        .speed(0.5)
                        .range(0.0..=5_000.0)
                        .suffix(format!(" {cur}")),
                )
                .changed()
            {
                changed = true;
            }
        });
        ui.label(
            egui::RichText::new(
                "Spray Paint / UV Coat is listed in quote breakdowns but excluded from automated pricing.",
            )
            .small()
            .color(t.text_dim),
        );

        changed
    }

    fn draw_quoting_db_inserts(&mut self, ui: &mut egui::Ui, cur: &str) -> bool {
        let mut changed = false;
        let t = Tokens::get();

        ui.horizontal(|ui| {
            ui.label("Filter:");
            ui.add(
                egui::TextEdit::singleline(&mut self.quoting_db_ui.insert_filter)
                    .hint_text("M3, UNC...")
                    .desired_width(130.0),
            );
            if button(ui, "+ Add Insert", Button::Small).clicked() {
                let n = self.quoting_config.inserts.len() + 1;
                self.quoting_config.inserts.push(InsertCatalogItem {
                    id: format!("custom_{n}"),
                    thread: format!("Custom {n}"),
                    name: format!("Custom Insert {n}"),
                    unit_hw_cost: 2.0,
                    unit_labor_cost: 3.0,
                    enabled: true,
                    qty_decay_enabled: false,
                });
                changed = true;
            }
            if button(ui, "Reset Defaults", Button::Small).clicked() {
                self.quoting_config.inserts = default_insert_catalog();
                changed = true;
            }
        });
        ui.add_space(4.0);

        let filter = self.quoting_db_ui.insert_filter.trim().to_ascii_lowercase();
        let can_remove = self.quoting_config.inserts.len() > 1;
        let mut remove_idx: Option<usize> = None;

        egui::Grid::new("quoting_db_inserts_grid")
            .striped(true)
            .num_columns(8)
            .spacing([8.0, 5.0])
            .show(ui, |ui| {
                ui.label(egui::RichText::new("On").small().color(t.text_dim));
                ui.label(egui::RichText::new("Thread").small().color(t.text_dim));
                ui.label(egui::RichText::new("Display Name").small().color(t.text_dim));
                ui.label(egui::RichText::new(format!("HW ({cur})")).small().color(t.text_dim));
                ui.label(egui::RichText::new(format!("Labor ({cur})")).small().color(t.text_dim));
                ui.label(egui::RichText::new("Total").small().color(t.text_dim));
                ui.label(egui::RichText::new("Decay").small().color(t.text_dim));
                ui.label("");
                ui.end_row();

                for (idx, item) in self.quoting_config.inserts.iter_mut().enumerate() {
                    if !filter.is_empty()
                        && !item.thread.to_ascii_lowercase().contains(&filter)
                        && !item.name.to_ascii_lowercase().contains(&filter)
                    {
                        continue;
                    }
                    if ui.checkbox(&mut item.enabled, "").changed() {
                        changed = true;
                    }
                    if ui
                        .add_sized(
                            [92.0, 22.0],
                            egui::TextEdit::singleline(&mut item.thread).desired_width(92.0),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add_sized(
                            [195.0, 22.0],
                            egui::TextEdit::singleline(&mut item.name).desired_width(195.0),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(
                            egui::DragValue::new(&mut item.unit_hw_cost)
                                .speed(0.1)
                                .range(0.0..=5_000.0),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(
                            egui::DragValue::new(&mut item.unit_labor_cost)
                                .speed(0.1)
                                .range(0.0..=5_000.0),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    ui.label(format_money_1dp(item.unit_hw_cost + item.unit_labor_cost));
                    if ui.checkbox(&mut item.qty_decay_enabled, "").changed() {
                        changed = true;
                    }
                    remove_row_button(ui, can_remove, idx, &mut remove_idx);
                    ui.end_row();
                }
            });

        changed |= remove_if_set(&mut self.quoting_config.inserts, remove_idx);
        changed
    }

    fn draw_quoting_db_materials(&mut self, ui: &mut egui::Ui, cur: &str) -> bool {
        if self.quoting_db_ui.studio_scope == ProcessStudio::Sla {
            return self.draw_quoting_db_sla_materials(ui, cur);
        }
        let mut changed = false;
        let t = Tokens::get();
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("SLS Powder Materials").strong());
            if button(ui, "+ Add Material", Button::Small).clicked() {
                let n = self.quoting_config.materials.len() + 1;
                self.quoting_config.materials.push(MaterialEntry {
                    id: format!("mat_{n}"),
                    short_code: format!("MAT{n}"),
                    name: format!("Custom Material {n}"),
                    bulk_density_g_cm3: 0.45,
                    sintered_density_g_cm3: 0.93,
                    powder_price_per_kg: 220.0,
                    recovery_rate: 0.50,
                    enabled: true,
                });
                changed = true;
            }
            if button(ui, "Reset Defaults", Button::Small).clicked() {
                self.quoting_config.materials = default_materials();
                changed = true;
            }
        });
        ui.add_space(4.0);

        let can_remove = self.quoting_config.materials.len() > 1;
        let mut remove_idx: Option<usize> = None;
        egui::Grid::new("quoting_db_materials_grid")
            .striped(true)
            .num_columns(8)
            .spacing([8.0, 5.0])
            .show(ui, |ui| {
                ui.label(egui::RichText::new("On").small().color(t.text_dim));
                ui.label(egui::RichText::new("Code").small().color(t.text_dim));
                ui.label(egui::RichText::new("Name").small().color(t.text_dim));
                ui.label(egui::RichText::new("Bulk g/cm³").small().color(t.text_dim));
                ui.label(egui::RichText::new("Sint g/cm³").small().color(t.text_dim));
                ui.label(egui::RichText::new(format!("{cur}/kg")).small().color(t.text_dim));
                ui.label(egui::RichText::new("Virgin fraction").small().color(t.text_dim))
                    .on_hover_text(REFRESH_HELP);
                ui.label("");
                ui.end_row();

                for (idx, mat) in self.quoting_config.materials.iter_mut().enumerate() {
                    if ui.checkbox(&mut mat.enabled, "").changed() {
                        changed = true;
                    }
                    if ui
                        .add_sized(
                            [76.0, 22.0],
                            egui::TextEdit::singleline(&mut mat.short_code).desired_width(76.0),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add_sized(
                            [185.0, 22.0],
                            egui::TextEdit::singleline(&mut mat.name).desired_width(185.0),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(
                            egui::DragValue::new(&mut mat.bulk_density_g_cm3)
                                .speed(0.01)
                                .range(0.05..=10.0),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(
                            egui::DragValue::new(&mut mat.sintered_density_g_cm3)
                                .speed(0.01)
                                .range(0.05..=25.0),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(
                            egui::DragValue::new(&mut mat.powder_price_per_kg)
                                .speed(1.0)
                                .range(0.0..=50_000.0),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(
                            egui::DragValue::new(&mut mat.recovery_rate)
                                .speed(0.01)
                                .range(0.0..=1.0),
                        )
                        .on_hover_text(REFRESH_HELP)
                        .changed()
                    {
                        changed = true;
                    }
                    remove_row_button(ui, can_remove, idx, &mut remove_idx);
                    ui.end_row();
                }
            });

        changed |= remove_if_set(&mut self.quoting_config.materials, remove_idx);
        changed
    }

    fn draw_quoting_db_machines(&mut self, ui: &mut egui::Ui, cur: &str) -> bool {
        if self.quoting_db_ui.studio_scope == ProcessStudio::Sla {
            return self.draw_quoting_db_sla_machines(ui, cur);
        }
        let mut changed = false;
        let t = Tokens::get();
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("Machine Rate & Margin Presets").strong());
            if button(ui, "+ Add Machine", Button::Small).clicked() {
                let n = self.quoting_config.machines.len() + 1;
                self.quoting_config.machines.push(MachinePricingEntry {
                    name: format!("Custom Machine {n}"),
                    ..Default::default()
                });
                changed = true;
            }
            if button(ui, "Reset Defaults", Button::Small).clicked() {
                self.quoting_config.machines = default_machine_pricings();
                changed = true;
            }
        });
        ui.add_space(4.0);

        let can_remove = self.quoting_config.machines.len() > 1;
        let mut apply_idx: Option<usize> = None;
        let mut remove_idx: Option<usize> = None;

        egui::Grid::new("quoting_db_machines_grid")
            .striped(true)
            .num_columns(10)
            .spacing([6.0, 5.0])
            .show(ui, |ui| {
                ui.label(egui::RichText::new("Machine").small().color(t.text_dim));
                ui.label(egui::RichText::new(format!("{cur}/h")).small().color(t.text_dim));
                ui.label(egui::RichText::new("mm/h").small().color(t.text_dim));
                ui.label(egui::RichText::new("Setup h").small().color(t.text_dim));
                ui.label(egui::RichText::new("Pillow").small().color(t.text_dim));
                ui.label(egui::RichText::new("Build ×").small().color(t.text_dim));
                ui.label(egui::RichText::new("Part ×").small().color(t.text_dim));
                ui.label(egui::RichText::new("Min").small().color(t.text_dim));
                ui.label("");
                ui.label("");
                ui.end_row();

                for (idx, m) in self.quoting_config.machines.iter_mut().enumerate() {
                    if ui
                        .add_sized(
                            [145.0, 22.0],
                            egui::TextEdit::singleline(&mut m.name).desired_width(145.0),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(egui::DragValue::new(&mut m.machine_cost_per_hr).speed(1.0).range(0.0..=50_000.0))
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(egui::DragValue::new(&mut m.build_rate_mm_per_hr).speed(0.5).range(0.5..=500.0))
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(egui::DragValue::new(&mut m.setup_hrs).speed(0.1).range(0.0..=48.0))
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(egui::DragValue::new(&mut m.pillow_z_mm).speed(0.5).range(0.0..=200.0))
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(egui::DragValue::new(&mut m.build_margin).speed(0.05).range(1.0..=20.0))
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(egui::DragValue::new(&mut m.part_margin).speed(0.05).range(1.0..=20.0))
                        .changed()
                    {
                        changed = true;
                    }
                    if ui
                        .add(egui::DragValue::new(&mut m.part_min_price).speed(1.0).range(0.0..=10_000.0))
                        .changed()
                    {
                        changed = true;
                    }
                    if button(ui, "Apply", Button::Small).clicked() {
                        apply_idx = Some(idx);
                    }
                    remove_row_button(ui, can_remove, idx, &mut remove_idx);
                    ui.end_row();
                }
            });

        if let Some(idx) = apply_idx
            && let Some(m) = self.quoting_config.machines.get(idx).cloned()
        {
            self.quoting_config.machine_cost_per_hr = m.machine_cost_per_hr;
            self.quoting_config.build_rate_mm_per_hr = m.build_rate_mm_per_hr;
            self.quoting_config.setup_hrs = m.setup_hrs;
            self.quoting_config.pillow_z_mm = m.pillow_z_mm;
            self.quoting_config.build_margin = m.build_margin;
            self.quoting_config.part_margin = m.part_margin;
            self.quoting_config.part_min_price = m.part_min_price;
            changed = true;
        }
        changed |= remove_if_set(&mut self.quoting_config.machines, remove_idx);

        ui.add_space(8.0);
        ui.separator();
        ui.label(egui::RichText::new("Active Machine Override").strong());
        changed |= super::draw_active_machine_quoting_grid(
            ui,
            "quoting_db_active_machine",
            &mut self.quoting_config,
            cur,
            false,
        );

        changed
    }

    fn draw_quoting_db_decay(&mut self, ui: &mut egui::Ui, cur: &str) -> bool {
        let mut changed = false;
        let t = Tokens::get();

        ui.label(egui::RichText::new("Handling Power-Law Curve").strong());
        egui::Grid::new("quoting_db_handling_grid")
            .num_columns(4)
            .spacing([10.0, 5.0])
            .show(ui, |ui| {
                ui.label("Coefficient:");
                changed |= ui
                    .add(egui::DragValue::new(&mut self.quoting_config.handling_coeff).speed(1.0).range(0.0..=100_000.0))
                    .changed();
                ui.label("Exponent:");
                changed |= ui
                    .add(egui::DragValue::new(&mut self.quoting_config.handling_exp).speed(0.01).range(-5.0..=5.0))
                    .changed();
                ui.end_row();

                ui.label("Min / Part:");
                changed |= ui
                    .add(
                        egui::DragValue::new(&mut self.quoting_config.handling_min_per_part)
                            .speed(0.5)
                            .range(0.0..=10_000.0)
                            .suffix(format!(" {cur}")),
                    )
                    .changed();
                ui.label("Cap Qty:");
                changed |= ui
                    .add(egui::DragValue::new(&mut self.quoting_config.handling_cap_qty).speed(5.0).range(1..=100_000))
                    .changed();
                ui.end_row();
            });

        ui.add_space(8.0);
        ui.separator();
        changed |= draw_qty_decay_editor(
            ui,
            "part_qty_decay",
            "Part Base Price Gradual Qty Decay",
            &mut self.quoting_config.part_qty_decay,
        );

        ui.add_space(8.0);
        ui.separator();
        changed |= draw_qty_decay_editor(
            ui,
            "addon_qty_decay",
            "Post-Processing & Inserts Gradual Qty Decay",
            &mut self.quoting_config.addon_qty_decay,
        );

        ui.add_space(8.0);
        ui.separator();
        ui.label(egui::RichText::new("Custom Formula Variables & Functions").strong());
        ui.label(
            egui::RichText::new(
                "Variables: base, rate, min_fee, area (cm²), volume (cm³), bbox_vol (cm³), x, y, z (mm), qty, build_qty, hw, labor, dims, support_area (cm²), support_vol (cm³), shadow_area (cm²)\n\
                 Functions: min(a,b), max(a,b), round(x), ceil(x), floor(x), abs(x), clamp(x,lo,hi)",
            )
            .small()
            .color(t.text_dim),
        );

        if self.quoting_db_ui.studio_scope == ProcessStudio::Sla {
            ui.add_space(8.0);
            ui.separator();
            ui.label(
                egui::RichText::new("SLA Quoting Formula Templates (Editable — Pricing TBD)")
                    .strong(),
            );
            status_line(
                ui,
                "Hollowed parts incur no extra quoting fee (flagged via 'Hollow Part' warning pill).",
                StatusTone::Dim,
            );
            let tpl = &mut self.quoting_config.sla_quote_templates;
            let mut draw_expr_row = |ui: &mut egui::Ui, label: &str, f: &mut FormulaTemplate| {
                let mut expr = match f {
                    FormulaTemplate::Custom(s) => s.clone(),
                    _ => "volume * rate".to_owned(),
                };
                ui.horizontal(|ui| {
                    ui.label(label);
                    if ui
                        .add(egui::TextEdit::singleline(&mut expr).desired_width(280.0))
                        .changed()
                    {
                        *f = FormulaTemplate::Custom(expr.clone());
                        changed = true;
                    }
                    match validate_formula(&expr) {
                        Ok(()) => {
                            ui.label(egui::RichText::new("OK").small().color(t.agent_ok));
                        }
                        Err(err) => {
                            ui.label(egui::RichText::new(err).small().color(t.error));
                        }
                    }
                });
            };
            draw_expr_row(ui, "Part Resin:", &mut tpl.part_resin_formula);
            draw_expr_row(ui, "Support Resin:", &mut tpl.support_resin_formula);
            draw_expr_row(ui, "Build Time (fallback):", &mut tpl.build_time_formula);
            ui.horizontal(|ui| {
                ui.label("Notes:");
                changed |= ui
                    .add(egui::TextEdit::singleline(&mut tpl.unit_notes).desired_width(480.0))
                    .changed();
            });
        }

        changed
    }

    fn draw_quoting_db_sla_post_processing(&mut self, ui: &mut egui::Ui, cur: &str) -> bool {
        let mut changed = false;
        let t = Tokens::get();
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("SLA Post-Processing & Finishing Options (Pricing TBD)").strong());
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if button(ui, "Reset SLA Defaults", Button::Small).clicked() {
                    self.quoting_config.sla_post_processes = default_sla_post_processes();
                    changed = true;
                }
            });
        });
        status_line(
            ui,
            "SLA includes Support Removal, IPA Wash & UV Cure, Wet Sand / Polish, Clear Coat & Laser Marking (no AMT BLAST or Dye Dipping).",
            StatusTone::Dim,
        );
        ui.add_space(4.0);
        egui::Grid::new("quoting_db_sla_pp_grid")
            .striped(true)
            .num_columns(7)
            .spacing([8.0, 5.0])
            .show(ui, |ui| {
                ui.label(egui::RichText::new("On").small().color(t.text_dim));
                ui.label(egui::RichText::new("Process").small().color(t.text_dim));
                ui.label(egui::RichText::new(format!("Base ({cur})")).small().color(t.text_dim));
                ui.label(egui::RichText::new("Rate (/cm²)").small().color(t.text_dim));
                ui.label(egui::RichText::new("Vol (/cm³)").small().color(t.text_dim));
                ui.label(egui::RichText::new("Formula").small().color(t.text_dim));
                ui.label(egui::RichText::new("Decay").small().color(t.text_dim));
                ui.end_row();

                for pp in &mut self.quoting_config.sla_post_processes {
                    changed |= ui.checkbox(&mut pp.enabled, "").changed();
                    ui.label(&pp.label);
                    changed |= ui
                        .add(egui::DragValue::new(&mut pp.base_fee).speed(0.5).range(0.0..=10_000.0))
                        .changed();
                    changed |= ui
                        .add(egui::DragValue::new(&mut pp.area_rate).speed(0.01).range(0.0..=1_000.0))
                        .changed();
                    changed |= ui
                        .add(egui::DragValue::new(&mut pp.volume_rate).speed(0.01).range(0.0..=1_000.0))
                        .changed();
                    let mut expr = match &pp.formula {
                        FormulaTemplate::Custom(s) => s.clone(),
                        other => other.label().to_owned(),
                    };
                    if matches!(pp.formula, FormulaTemplate::Custom(_)) {
                        if ui
                            .add(egui::TextEdit::singleline(&mut expr).desired_width(175.0))
                            .changed()
                        {
                            pp.formula = FormulaTemplate::Custom(expr);
                            changed = true;
                        }
                    } else {
                        ui.label(egui::RichText::new(pp.formula.label()).small().color(t.text_dim));
                    }
                    changed |= ui.checkbox(&mut pp.qty_decay_enabled, "").changed();
                    ui.end_row();
                }
            });
        changed
    }

    fn draw_quoting_db_sla_materials(&mut self, ui: &mut egui::Ui, cur: &str) -> bool {
        let mut changed = false;
        let t = Tokens::get();
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("SLA Department Resins (from SLA DEP MACHINES.xlsx)").strong());
            if button(ui, "+ Add Resin", Button::Small).clicked() {
                let n = self.quoting_config.sla_materials.len() + 1;
                self.quoting_config.sla_materials.push(SlaMaterialEntry {
                    id: format!("sla_resin_{n}"),
                    short_code: format!("RESIN{n}"),
                    name: format!("Custom Resin {n}"),
                    ..Default::default()
                });
                changed = true;
            }
            if button(ui, "Reset Defaults", Button::Small).clicked() {
                self.quoting_config.sla_materials = default_sla_materials();
                changed = true;
            }
        });
        ui.add_space(4.0);
        let can_remove = self.quoting_config.sla_materials.len() > 1;
        let mut remove_idx: Option<usize> = None;
        egui::Grid::new("quoting_db_sla_materials_grid")
            .striped(true)
            .num_columns(8)
            .spacing([8.0, 5.0])
            .show(ui, |ui| {
                ui.label(egui::RichText::new("On").small().color(t.text_dim));
                ui.label(egui::RichText::new("Name").small().color(t.text_dim));
                ui.label(egui::RichText::new("Density g/cm³").small().color(t.text_dim));
                ui.label(egui::RichText::new(format!("Price ({cur})")).small().color(t.text_dim));
                ui.label(egui::RichText::new("Unit").small().color(t.text_dim));
                ui.label(egui::RichText::new("Waste ×").small().color(t.text_dim));
                ui.label(egui::RichText::new("Layer mm").small().color(t.text_dim));
                ui.label("");
                ui.end_row();

                for (idx, mat) in self.quoting_config.sla_materials.iter_mut().enumerate() {
                    changed |= ui.checkbox(&mut mat.enabled, "").changed();
                    changed |= ui
                        .add(egui::TextEdit::singleline(&mut mat.name).desired_width(130.0))
                        .changed();
                    changed |= ui
                        .add(egui::DragValue::new(&mut mat.density_g_cm3).speed(0.01).range(0.5..=3.0))
                        .changed();
                    changed |= ui
                        .add(egui::DragValue::new(&mut mat.resin_price_per_unit).speed(5.0).range(0.0..=50_000.0))
                        .changed();
                    let is_kg = mat.price_unit.eq_ignore_ascii_case("kg");
                    let mut u_idx = usize::from(is_kg);
                    if ui.push_id(("sla_unit", idx), |ui| {
                        segmented(ui, &mut u_idx, &["L", "kg"], Segments { dense: true, ..Default::default() })
                    }).inner {
                        mat.price_unit = if u_idx == 1 { "kg".to_owned() } else { "L".to_owned() };
                        changed = true;
                    }
                    changed |= ui
                        .add(egui::DragValue::new(&mut mat.waste_factor).speed(0.01).range(1.0..=3.0))
                        .changed();
                    changed |= ui
                        .add(egui::DragValue::new(&mut mat.layer_height_mm).speed(0.01).range(0.02..=0.30))
                        .changed();
                    remove_row_button(ui, can_remove, idx, &mut remove_idx);
                    ui.end_row();
                }
            });
        changed |= remove_if_set(&mut self.quoting_config.sla_materials, remove_idx);
        changed
    }

    fn draw_quoting_db_sla_machines(&mut self, ui: &mut egui::Ui, cur: &str) -> bool {
        let mut changed = false;
        let t = Tokens::get();
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("SLA Machine Rate & Support Presets (Pricing TBD)").strong());
            if button(ui, "+ Add Machine", Button::Small).clicked() {
                let n = self.quoting_config.sla_machines.len() + 1;
                self.quoting_config.sla_machines.push(SlaMachinePricingEntry {
                    name: format!("Custom SLA {n}"),
                    ..Default::default()
                });
                changed = true;
            }
            if button(ui, "Reset Defaults", Button::Small).clicked() {
                self.quoting_config.sla_machines = default_sla_machine_pricings();
                changed = true;
            }
        });
        ui.add_space(4.0);
        let can_remove = self.quoting_config.sla_machines.len() > 1;
        let mut remove_idx: Option<usize> = None;
        egui::Grid::new("quoting_db_sla_machines_grid")
            .striped(true)
            .num_columns(8)
            .spacing([8.0, 5.0])
            .show(ui, |ui| {
                ui.label(egui::RichText::new("Machine").small().color(t.text_dim));
                ui.label(egui::RichText::new(format!("{cur}/h")).small().color(t.text_dim));
                ui.label(egui::RichText::new("mm/h").small().color(t.text_dim));
                ui.label(egui::RichText::new("Setup h").small().color(t.text_dim));
                ui.label(egui::RichText::new("Support Fill").small().color(t.text_dim));
                ui.label(egui::RichText::new("Part Margin").small().color(t.text_dim));
                ui.label(egui::RichText::new(format!("Min ({cur})")).small().color(t.text_dim));
                ui.label("");
                ui.end_row();

                for (idx, m) in self.quoting_config.sla_machines.iter_mut().enumerate() {
                    changed |= ui
                        .add(egui::TextEdit::singleline(&mut m.name).desired_width(115.0))
                        .changed();
                    changed |= ui
                        .add(egui::DragValue::new(&mut m.machine_cost_per_hr).speed(5.0).range(0.0..=50_000.0))
                        .changed();
                    changed |= ui
                        .add(egui::DragValue::new(&mut m.build_rate_mm_per_hr).speed(0.5).range(0.5..=500.0))
                        .changed();
                    changed |= ui
                        .add(egui::DragValue::new(&mut m.setup_hrs).speed(0.1).range(0.0..=24.0))
                        .changed();
                    changed |= ui
                        .add(egui::DragValue::new(&mut m.support_fill_fraction).speed(0.01).range(0.01..=1.0))
                        .changed();
                    changed |= ui
                        .add(egui::DragValue::new(&mut m.part_margin).speed(0.05).range(1.0..=20.0))
                        .changed();
                    changed |= ui
                        .add(egui::DragValue::new(&mut m.part_min_price).speed(1.0).range(0.0..=10_000.0))
                        .changed();
                    remove_row_button(ui, can_remove, idx, &mut remove_idx);
                    ui.end_row();
                }
            });
        changed |= remove_if_set(&mut self.quoting_config.sla_machines, remove_idx);
        changed
    }

    fn draw_quoting_db_time_model(&mut self, ui: &mut egui::Ui) {
        let key = nestcraft_core::time_model::TimeModelKey::new(
            self.quoting_db_ui.studio_scope,
            self.job.machine.name(),
            &self.job.material_id,
        );
        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new(format!(
                    "Laser Build-Time Priors & Online RL ({} · {})",
                    self.quoting_db_ui.studio_scope.full_name(),
                    key.machine_name
                ))
                .strong(),
            );
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if button(ui, "Open Log Actual Time...", Button::Primary).clicked() {
                    self.open_log_time_dialog();
                }
            });
        });
        status_line(
            ui,
            "Edit physical laser scan, contour, hatch & minimum layer time priors. Logging actual print durations trains per-machine RL weights automatically.",
            StatusTone::Dim,
        );
        ui.add_space(6.0);

        let mut priors = self.time_store.priors_for(&key);
        let mut use_learned = self
            .time_store
            .models
            .get(&key.storage_id())
            .map_or(true, |m| m.use_learned_weights);
        let (samples, mae, mape, reward) = self
            .time_store
            .models
            .get(&key.storage_id())
            .map_or((0, 0.0, 0.0, 0.0), |m| {
                (m.sample_count, m.mae_hours, m.mape_pct, m.cumulative_reward)
            });

        let mut priors_changed = false;
        let mut toggle_changed = false;
        egui::Grid::new("quoting_db_time_priors_grid")
            .num_columns(4)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Setup / Warm-up:");
                priors_changed |= ui
                    .add(egui::DragValue::new(&mut priors.setup_hrs).speed(0.1).range(0.0..=24.0).suffix(" h"))
                    .changed();
                ui.label("Min Layer Time:");
                priors_changed |= ui
                    .add(egui::DragValue::new(&mut priors.min_layer_time_s).speed(0.5).range(0.0..=600.0).suffix(" s"))
                    .changed();
                ui.end_row();

                ui.label("Contour Speed:");
                priors_changed |= ui
                    .add(egui::DragValue::new(&mut priors.contour_speed_mm_s).speed(25.0).range(10.0..=50_000.0).suffix(" mm/s"))
                    .changed();
                ui.label("Hatch Speed:");
                priors_changed |= ui
                    .add(egui::DragValue::new(&mut priors.hatch_speed_mm_s).speed(50.0).range(10.0..=50_000.0).suffix(" mm/s"))
                    .changed();
                ui.end_row();

                ui.label("Hatch Spacing:");
                priors_changed |= ui
                    .add(egui::DragValue::new(&mut priors.hatch_spacing_mm).speed(0.005).range(0.01..=5.0).suffix(" mm"))
                    .changed();
                ui.label("Recoat / Layer:");
                priors_changed |= ui
                    .add(egui::DragValue::new(&mut priors.recoat_time_s).speed(0.5).range(0.0..=600.0).suffix(" s"))
                    .changed();
                ui.end_row();

                ui.label("Scan Jump / Part:");
                priors_changed |= ui
                    .add(egui::DragValue::new(&mut priors.jump_overhead_s_per_part).speed(0.01).range(0.0..=30.0).suffix(" s"))
                    .changed();
                toggle_changed = ui
                    .checkbox(&mut use_learned, "Use Learned RL Weights")
                    .changed();
                ui.label("");
                ui.end_row();
            });

        if priors_changed || toggle_changed {
            let model = self.time_store.model_mut(&key);
            if priors_changed {
                model.apply_priors(priors);
            }
            model.use_learned_weights = use_learned;
            self.persist_time_store();
        }

        ui.add_space(8.0);
        ui.separator();
        ui.horizontal(|ui| {
            ui.label(format!(
                "Logged runs: {samples}   |   MAE: {:.2} h   |   MAPE: {:.1}%   |   Cumulative Reward: {:.2}",
                mae, mape, reward
            ));
        });
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            if button(ui, "Retrain from History", Button::Small).clicked() {
                self.time_store.retrain_from_history(&key);
                self.persist_time_store();
            }
            if button(ui, "Reset to Prior", Button::Small).clicked() {
                self.time_store.reset_model(&key);
                self.persist_time_store();
            }
            if button(ui, "Restore Studio Default Priors", Button::Small).clicked() {
                let def = nestcraft_core::time_model::LaserTimePriors::for_studio(
                    self.quoting_db_ui.studio_scope,
                );
                self.time_store.model_mut(&key).apply_priors(def);
                self.persist_time_store();
            }
        });
    }

    fn draw_quoting_db_general(&mut self, ui: &mut egui::Ui) -> bool {
        let mut changed = false;
        egui::Grid::new("quoting_db_general_grid")
            .num_columns(2)
            .spacing([10.0, 6.0])
            .show(ui, |ui| {
                ui.label("Currency Code:");
                changed |= ui
                    .add(egui::TextEdit::singleline(&mut self.quoting_config.currency_code).desired_width(90.0))
                    .changed();
                ui.end_row();

                ui.label("Company / Header:");
                changed |= ui
                    .add(egui::TextEdit::singleline(&mut self.quoting_config.company_name).desired_width(220.0))
                    .changed();
                ui.end_row();

                ui.label("Logo PNG:");
                ui.horizontal(|ui| {
                    if button(ui, "Choose...", Button::Small).clicked()
                        && let Some(path) = rfd::FileDialog::new()
                            .add_filter("PNG Image", &["png", "PNG"])
                            .pick_file()
                    {
                        self.quoting_config.logo_png_path = Some(path.display().to_string());
                        changed = true;
                    }
                    if self.quoting_config.logo_png_path.is_some()
                        && button(ui, "Clear", Button::Small).clicked()
                    {
                        self.quoting_config.logo_png_path = None;
                        changed = true;
                    }
                });
                ui.end_row();

                ui.label("Parts Table:");
                changed |= ui
                    .checkbox(
                        &mut self.quoting_config.include_parts_table,
                        "Include itemized parts table in HTML/PDF quotes",
                    )
                    .changed();
                ui.end_row();

                ui.label("Calc Basis:");
                changed |= ui
                    .checkbox(
                        &mut self.quoting_config.include_calculation_sheet,
                        "Include Calculation Basis & 2022 formulas in HTML/PDF quotes",
                    )
                    .changed();
                ui.end_row();

                ui.label("HTML Language:");
                ui.horizontal(|ui| {
                    for lang in nestcraft_core::report::QuoteLanguage::ALL {
                        if ui
                            .selectable_value(
                                &mut self.quoting_config.quote_language,
                                lang,
                                lang.label(),
                            )
                            .changed()
                        {
                            changed = true;
                        }
                    }
                });
                ui.end_row();
            });

        ui.add_space(10.0);
        ui.separator();
        ui.horizontal(|ui| {
            if button(ui, "Export Quoting DB (JSON)...", Button::Small).clicked()
                && let Some(path) = rfd::FileDialog::new()
                    .add_filter("Quoting DB JSON", &["json"])
                    .set_file_name("quoting.json")
                    .save_file()
            {
                match serde_json::to_string_pretty(&self.quoting_config)
                    .map_err(std::io::Error::other)
                    .and_then(|json| std::fs::write(&path, json))
                {
                    Ok(()) => self.status = format!("Exported Quoting DB to {}", path.display()),
                    Err(e) => self.status = format!("Export Quoting DB failed: {e}"),
                }
            }
            if button(ui, "Import Quoting DB (JSON)...", Button::Small).clicked()
                && let Some(path) = rfd::FileDialog::new()
                    .add_filter("Quoting DB JSON", &["json"])
                    .pick_file()
            {
                match std::fs::read(&path).and_then(|bytes| {
                    serde_json::from_slice::<nestcraft_core::report::QuotingConfig>(&bytes)
                        .map_err(std::io::Error::other)
                }) {
                    Ok(loaded) => {
                        self.quoting_config = loaded.sanitized();
                        changed = true;
                        self.status = format!("Imported Quoting DB from {}", path.display());
                    }
                    Err(e) => self.status = format!("Import Quoting DB failed: {e}"),
                }
            }
            if button(ui, "Reset Everything to Defaults", Button::Small).clicked() {
                self.quoting_config = nestcraft_core::report::QuotingConfig::for_job(&self.job);
                changed = true;
            }
        });

        changed
    }

    fn draw_quoting_db_live_preview(&mut self, ui: &mut egui::Ui, cur: &str, t: &Tokens) {
        ui.label(egui::RichText::new("Live Sample Part Preview").strong());
        ui.add_space(4.0);

        // Build source selector: any imported part prototype or built-in sample.
        let selected_label = self
            .quoting_db_ui
            .sample_part_id
            .and_then(|pid| self.job.parts.iter().find(|p| p.id.0 == pid))
            .map(|p| format!("Imported: {}", p.name))
            .unwrap_or_else(|| "Built-in Sample (50×40×30 mm)".to_owned());

        egui::ComboBox::from_id_salt("quoting_db_sample_part_select")
            .selected_text(selected_label)
            .width(260.0)
            .show_ui(ui, |ui| {
                if ui
                    .selectable_label(
                        self.quoting_db_ui.sample_part_id.is_none(),
                        "Built-in Sample (50×40×30 mm)",
                    )
                    .clicked()
                {
                    self.quoting_db_ui.sample_part_id = None;
                    self.quoting_db_ui.sample_override_quoting = None;
                }
                for p in &self.job.parts {
                    let is_sel = self.quoting_db_ui.sample_part_id == Some(p.id.0);
                    if ui
                        .selectable_label(is_sel, format!("Imported: {}", p.name))
                        .clicked()
                    {
                        self.quoting_db_ui.sample_part_id = Some(p.id.0);
                        self.quoting_db_ui.sample_override_quoting = None;
                    }
                }
            });

        let base_input = if let Some(pid) = self.quoting_db_ui.sample_part_id
            && let Some(proto) = self.job.parts.iter().find(|p| p.id.0 == pid)
        {
            let lb = proto.mesh.bounds;
            SamplePartQuoteInput {
                name: proto.name.clone(),
                size_mm: [
                    (lb[1][0] - lb[0][0]).max(0.1),
                    (lb[1][1] - lb[0][1]).max(0.1),
                    (lb[1][2] - lb[0][2]).max(0.1),
                ],
                volume_cm3: proto.mesh.volume_mm3 / 1_000.0,
                area_cm2: proto.mesh.surface_area_mm2 / 100.0,
                qty: self.quoting_db_ui.sample_qty.max(1),
                quoting: self
                    .quoting_db_ui
                    .sample_override_quoting
                    .clone()
                    .unwrap_or_else(|| proto.quoting.clone()),
            }
        } else {
            SamplePartQuoteInput {
                qty: self.quoting_db_ui.sample_qty.max(1),
                quoting: self
                    .quoting_db_ui
                    .sample_override_quoting
                    .clone()
                    .unwrap_or_default(),
                ..Default::default()
            }
        };

        ui.label(
            egui::RichText::new(format!(
                "{:.1}×{:.1}×{:.1} mm  |  {:.2} cm³  |  {:.1} cm²",
                base_input.size_mm[0],
                base_input.size_mm[1],
                base_input.size_mm[2],
                base_input.volume_cm3,
                base_input.area_cm2
            ))
            .small()
            .color(t.text_dim),
        );

        ui.add_space(4.0);
        ui.horizontal(|ui| {
            ui.label("Test Qty:");
            let mut q = self.quoting_db_ui.sample_qty.max(1);
            if ui
                .add(egui::Slider::new(&mut q, 1..=500).logarithmic(true))
                .changed()
            {
                self.quoting_db_ui.sample_qty = q;
            }
        });

        // Quick option toggles in preview (stored in sample_override_quoting so we don't mutate the bed part).
        let mut q_params = base_input.quoting.clone();
        let mut q_edited = false;
        ui.horizontal_wrapped(|ui| {
            q_edited |= ui.checkbox(&mut q_params.amt_blast, "AMT").changed();
            q_edited |= ui.checkbox(&mut q_params.dye_dipping, "Dye").changed();
            if q_params.dye_dipping {
                let mut is_other_color = {
                    let c = q_params.dye_color.trim();
                    !c.is_empty()
                        && !c.eq_ignore_ascii_case("black")
                        && !c.eq_ignore_ascii_case("ral 9005")
                        && !c.eq_ignore_ascii_case("ral9005")
                };
                if ui.checkbox(&mut is_other_color, "Non-Black").changed() {
                    q_params.dye_color = if is_other_color {
                        "Blue".to_owned()
                    } else {
                        "Black".to_owned()
                    };
                    q_edited = true;
                }
            }
            q_edited |= ui.checkbox(&mut q_params.paint_coating, "Paint").changed();
            q_edited |= ui.checkbox(&mut q_params.laser_marking, "Laser").changed();
            q_edited |= ui
                .checkbox(&mut q_params.serviceability_tag, "Serviceability Tag")
                .changed();
            q_edited |= ui.checkbox(&mut q_params.inspections, "Inspections").changed();
            if q_params.inspections {
                let mut dims = q_params.inspection_dims.max(1);
                if ui
                    .add(egui::DragValue::new(&mut dims).range(1..=1000).suffix(" dims"))
                    .changed()
                {
                    q_params.inspection_dims = dims;
                    q_edited = true;
                }
            }
            q_edited |= ui
                .checkbox(&mut q_params.cut_and_glued, "Cut & Glued")
                .changed();
        });
        ui.horizontal(|ui| {
            ui.label("Test Insert:");
            egui::ComboBox::from_id_salt("quoting_db_sample_ins")
                .selected_text(&self.quoting_db_ui.sample_test_insert_key)
                .width(90.0)
                .show_ui(ui, |ui| {
                    for item in self.quoting_config.inserts.iter().filter(|i| i.enabled) {
                        if ui
                            .selectable_label(
                                self.quoting_db_ui.sample_test_insert_key == item.thread,
                                &item.thread,
                            )
                            .clicked()
                        {
                            self.quoting_db_ui.sample_test_insert_key = item.thread.clone();
                            q_edited = true;
                        }
                    }
                });
            ui.label("×");
            if ui
                .add(
                    egui::DragValue::new(&mut self.quoting_db_ui.sample_test_insert_qty)
                        .speed(0.2)
                        .range(0..=100),
                )
                .changed()
            {
                q_edited = true;
            }
        });

        if q_edited {
            if self.quoting_db_ui.sample_test_insert_qty > 0 {
                let mut spec = ThreadedInsertSpec::from_catalog(
                    &self.quoting_db_ui.sample_test_insert_key,
                    self.quoting_db_ui.sample_test_insert_qty,
                );
                spec.thread = self.quoting_db_ui.sample_test_insert_key.clone();
                q_params.inserts = vec![spec];
            } else if self.quoting_db_ui.sample_override_quoting.is_some() {
                q_params.inserts.clear();
            }
            self.quoting_db_ui.sample_override_quoting = Some(q_params.clone());
        }

        let input = SamplePartQuoteInput {
            qty: self.quoting_db_ui.sample_qty.max(1),
            quoting: q_params,
            ..base_input
        };
        let m_size = self.job.machine.size_mm();
        let preview = compute_sample_part_quote(
            &input,
            [f64::from(m_size[0]), f64::from(m_size[1])],
            &self.job.material_id,
            &self.quoting_config,
        );

        ui.add_space(6.0);
        ui.separator();
        egui::Grid::new("quoting_db_live_breakdown")
            .num_columns(2)
            .spacing([12.0, 4.0])
            .show(ui, |ui| {
                ui.label("Handling / part:");
                ui.label(format!("{} {cur}", format_money_1dp(preview.handling_per_part)));
                ui.end_row();

                ui.label("Material / part:");
                ui.label(format!("{} {cur}", format_money_1dp(preview.material_per_part)));
                ui.end_row();

                ui.label("Printing / part:");
                ui.label(format!("{} {cur}", format_money_1dp(preview.printing_per_part)));
                ui.end_row();

                ui.label("Qty Decay Mult:");
                ui.label(format!("{:.3}×", preview.part_qty_decay_multiplier));
                ui.end_row();

                ui.label(egui::RichText::new("Base Print (Quoted):").strong());
                ui.label(egui::RichText::new(format!("{} {cur}", format_money_1dp(preview.base_print_quoted))).strong());
                ui.end_row();

                for (label, cost, _) in &preview.addon_items {
                    let quoted = cost * self.quoting_config.effective_post_process_margin();
                    ui.label(format!("  + {label}:"));
                    ui.label(format!("{} {cur}", format_money_1dp(quoted)));
                    ui.end_row();
                }

                ui.label(egui::RichText::new("Quoted Unit Price:").strong());
                ui.label(
                    egui::RichText::new(format!("{} {cur}", format_money_1dp(preview.unit_price)))
                        .strong()
                        .color(t.accent),
                );
                ui.end_row();

                ui.label(egui::RichText::new(format!("Line Total ({}×):", input.qty)).strong());
                ui.label(
                    egui::RichText::new(format!("{} {cur}", format_money_1dp(preview.line_total)))
                        .strong()
                        .color(t.accent),
                );
                ui.end_row();
            });
    }
}

const REFRESH_HELP: &str = "Share of the powder consumed that is charged as VIRGIN powder \
(0.50 = 50% virgin, 50% reused/overflow powder at no cost). Cost = powder weight x this \
fraction x virgin price per kg.";

fn draw_decay_graph(ui: &mut egui::Ui, cfg: &QtyDecayConfig) {
    let t = Tokens::get();
    let max_qty = match cfg.mode {
        QtyDecayMode::SteppedTiers => cfg.tiers.iter().map(|x| x.min_qty).max().unwrap_or(1) * 2,
        _ => cfg.cap_qty,
    }
    .clamp(10, 1000);
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(300.0, 110.0), egui::Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 2.0, ui.visuals().extreme_bg_color);
    let plot = rect.shrink2(egui::vec2(8.0, 10.0));
    let to_pos = |q: usize, m: f64| {
        egui::pos2(
            plot.left() + plot.width() * (q as f32 - 1.0) / (max_qty as f32 - 1.0),
            plot.bottom() - plot.height() * m.clamp(0.0, 1.0) as f32,
        )
    };
    let grid = egui::Stroke::new(1.0, t.text_dim.gamma_multiply(0.3));
    for m in [0.0, 0.5, 1.0] {
        let y = to_pos(1, m).y;
        p.line_segment([egui::pos2(plot.left(), y), egui::pos2(plot.right(), y)], grid);
        p.text(
            egui::pos2(plot.left() + 2.0, y - 1.0),
            egui::Align2::LEFT_BOTTOM,
            format!("{:.0}%", m * 100.0),
            egui::FontId::proportional(9.0),
            t.text_dim,
        );
    }
    p.text(
        plot.right_bottom(),
        egui::Align2::RIGHT_BOTTOM,
        format!("qty {max_qty}"),
        egui::FontId::proportional(9.0),
        t.text_dim,
    );
    let pts: Vec<egui::Pos2> = (1..=max_qty)
        .map(|q| to_pos(q, cfg.multiplier_for_qty(q)))
        .collect();
    p.add(egui::Shape::line(pts, egui::Stroke::new(1.5, t.accent)));
    if let Some(h) = resp.hover_pos() {
        let q = (1.0 + (h.x - plot.left()) / plot.width() * (max_qty as f32 - 1.0))
            .round()
            .clamp(1.0, max_qty as f32) as usize;
        resp.on_hover_text(format!("Qty {q}: {:.1}%", cfg.multiplier_for_qty(q) * 100.0));
    }
}

fn draw_qty_decay_editor(
    ui: &mut egui::Ui,
    id_salt: &str,
    title: &str,
    cfg: &mut QtyDecayConfig,
) -> bool {
    let mut changed = false;
    let t = Tokens::get();
    ui.label(egui::RichText::new(title).strong());
    ui.horizontal(|ui| {
        ui.label("Mode:");
        egui::ComboBox::from_id_salt((id_salt, "mode"))
            .selected_text(cfg.mode.label())
            .width(170.0)
            .show_ui(ui, |ui| {
                for mode in QtyDecayMode::ALL {
                    if ui.selectable_label(cfg.mode == mode, mode.label()).clicked() {
                        cfg.mode = mode;
                        changed = true;
                    }
                }
            });
    });

    match cfg.mode {
        QtyDecayMode::None => {}
        QtyDecayMode::PowerLaw => {
            ui.horizontal(|ui| {
                ui.label("Exponent:");
                changed |= ui
                    .add(egui::DragValue::new(&mut cfg.power_exp).speed(0.01).range(-2.0..=0.0))
                    .changed();
                ui.label("Min Floor:");
                changed |= ui
                    .add(egui::DragValue::new(&mut cfg.min_multiplier).speed(0.01).range(0.05..=1.0))
                    .changed();
                ui.label("Cap Qty:");
                changed |= ui
                    .add(egui::DragValue::new(&mut cfg.cap_qty).speed(5.0).range(1..=100_000))
                    .changed();
            });
        }
        QtyDecayMode::Exponential => {
            ui.horizontal(|ui| {
                ui.label("Rate k:");
                changed |= ui
                    .add(egui::DragValue::new(&mut cfg.exp_rate).speed(0.005).range(0.0..=2.0))
                    .changed();
                ui.label("Min Floor:");
                changed |= ui
                    .add(egui::DragValue::new(&mut cfg.min_multiplier).speed(0.01).range(0.05..=1.0))
                    .changed();
                ui.label("Cap Qty:");
                changed |= ui
                    .add(egui::DragValue::new(&mut cfg.cap_qty).speed(5.0).range(1..=100_000))
                    .changed();
            });
        }
        QtyDecayMode::SteppedTiers => {
            let can_remove = cfg.tiers.len() > 1;
            let mut rem_idx: Option<usize> = None;
            for (i, tier) in cfg.tiers.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.label("Qty ≥");
                    changed |= ui
                        .add(egui::DragValue::new(&mut tier.min_qty).speed(1.0).range(1..=100_000))
                        .changed();
                    ui.label("Mult:");
                    changed |= ui
                        .add(egui::DragValue::new(&mut tier.multiplier).speed(0.01).range(0.05..=1.0))
                        .changed();
                    if can_remove && button(ui, "×", Button::Small).clicked() {
                        rem_idx = Some(i);
                    }
                });
            }
            if let Some(i) = rem_idx {
                cfg.tiers.remove(i);
                changed = true;
            }
            if button(ui, "+ Add Tier", Button::Small).clicked() {
                cfg.tiers.push(QtyDecayTier::default());
                changed = true;
            }
        }
    }

    if cfg.mode != QtyDecayMode::None {
        let samples = [1usize, 5, 10, 25, 50, 100];
        let preview_str: Vec<String> = samples
            .iter()
            .map(|&q| format!("{q}×:{:.0}%", cfg.multiplier_for_qty(q) * 100.0))
            .collect();
        ui.label(
            egui::RichText::new(format!("Curve: {}", preview_str.join("  ")))
                .small()
                .color(t.text_dim),
        );
        draw_decay_graph(ui, cfg);
    }

    changed
}
