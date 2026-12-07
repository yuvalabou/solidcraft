use super::{centered_modal_window, segmented_enum};
use crate::app::*;
use solidcraft_ui_kit::{
    Button, Segments, StatusTone, button, checkbox_row, row, status_line,
};

impl NestCraftApp {
    pub(crate) fn draw_cleaning_sheet_modal(&mut self, ctx: &egui::Context) {
        use nestcraft_core::cleaning_sheet::{
            CleaningSheet, CleaningSheetLayout, CleaningSheetOrientation, CleaningSheetScope,
            CleaningSheetSort, CleaningSheetViewMode,
        };

        if !self.cleaning_sheet_dialog_open {
            return;
        }
        let mut open = self.cleaning_sheet_dialog_open;
        let mut open_now = false;
        let mut save_now = false;
        let mut close_now = false;

        let preview_sheet = CleaningSheet::collect(
            &self.job,
            &self.selected_set,
            self.cleaning_sheet_job_title(),
            self.cleaning_sheet_config.clone(),
        );
        let row_count = preview_sheet.items.len();
        let total_parts = preview_sheet.total_instances;
        let sel_count = self.selected_set.len();

        centered_modal_window(ctx, "Printable A4 Cleaning Sheet", &mut open).show(ctx, |ui| {
            let dense = || Segments {
                dense: true,
                ..Default::default()
            };
            row(ui, "Scope", |ui| {
                let sel_label = format!("Selected ({sel_count})");
                ui.push_id("cs_scope_seg", |ui| {
                    segmented_enum(
                        ui,
                        &mut self.cleaning_sheet_config.scope,
                        &[
                            (CleaningSheetScope::Selected, sel_label.as_str()),
                            (CleaningSheetScope::AllVisible, "All Visible"),
                            (CleaningSheetScope::InsideMachine, "Inside Machine"),
                        ],
                        dense(),
                    )
                });
            });

            if checkbox_row(
                ui,
                "cs_group_identical",
                "Group identical parts (show ×Qty)",
                self.cleaning_sheet_config.group_identical,
            ) {
                self.cleaning_sheet_config.group_identical =
                    !self.cleaning_sheet_config.group_identical;
            }

            row(ui, "Sort By", |ui| {
                ui.push_id("cs_sort_seg", |ui| {
                    segmented_enum(
                        ui,
                        &mut self.cleaning_sheet_config.sort,
                        &[
                            (CleaningSheetSort::SizeDesc, "Size"),
                            (CleaningSheetSort::NameAsc, "Name"),
                            (CleaningSheetSort::QtyDesc, "Qty"),
                            (CleaningSheetSort::GroupThenName, "Group"),
                        ],
                        dense(),
                    )
                });
            });

            row(ui, "Default Layout", |ui| {
                ui.push_id("cs_layout_seg", |ui| {
                    segmented_enum(
                        ui,
                        &mut self.cleaning_sheet_config.default_layout,
                        &[
                            (CleaningSheetLayout::Table, "Table View"),
                            (CleaningSheetLayout::Grid3, "Card Grid (3-col)"),
                        ],
                        dense(),
                    )
                });
            });

            row(ui, "Page", |ui| {
                ui.push_id("cs_orient_seg", |ui| {
                    segmented_enum(
                        ui,
                        &mut self.cleaning_sheet_config.page_orientation,
                        &[
                            (CleaningSheetOrientation::Portrait, "A4 Portrait"),
                            (CleaningSheetOrientation::Landscape, "A4 Landscape"),
                        ],
                        dense(),
                    )
                });
            });

            row(ui, "View Angle", |ui| {
                ui.push_id("cs_view_seg", |ui| {
                    segmented_enum(
                        ui,
                        &mut self.cleaning_sheet_config.view_mode,
                        &[
                            (CleaningSheetViewMode::Isometric, "Isometric"),
                            (
                                CleaningSheetViewMode::DualIsoAndOpposite,
                                "Dual (Front + Back)",
                            ),
                            (CleaningSheetViewMode::CurrentCamera, "Current View"),
                        ],
                        dense(),
                    )
                });
            });

            row(ui, "Shading", |ui| {
                ui.push_id("cs_shade_seg", |ui| {
                    segmented_enum(
                        ui,
                        &mut self.cleaning_sheet_config.keep_part_colors,
                        &[(false, "Print Grey"), (true, "Part Colors")],
                        dense(),
                    )
                });
            });

            if checkbox_row(
                ui,
                "cs_show_dims",
                "Show Dimensions (mm)",
                self.cleaning_sheet_config.show_dimensions,
            ) {
                self.cleaning_sheet_config.show_dimensions =
                    !self.cleaning_sheet_config.show_dimensions;
            }
            if checkbox_row(
                ui,
                "cs_show_check",
                "Show Check-off Box (☐)",
                self.cleaning_sheet_config.show_checkbox,
            ) {
                self.cleaning_sheet_config.show_checkbox =
                    !self.cleaning_sheet_config.show_checkbox;
            }
            if checkbox_row(
                ui,
                "cs_show_vol",
                "Show Volume (cm³)",
                self.cleaning_sheet_config.show_volume,
            ) {
                self.cleaning_sheet_config.show_volume =
                    !self.cleaning_sheet_config.show_volume;
            }

            ui.add_space(4.0);
            egui::CollapsingHeader::new("Bed & Quote Info")
                .default_open(false)
                .show(ui, |ui| {
                    egui::Grid::new("cs_bed_metadata_grid")
                        .num_columns(2)
                        .spacing([8.0, 4.0])
                        .show(ui, |ui| {
                            ui.label("Bed Name:");
                            ui.add(
                                egui::TextEdit::singleline(&mut self.job.metadata.bed_name)
                                    .hint_text("e.g. Bed-04 / PA2200")
                                    .desired_width(180.0),
                            );
                            ui.end_row();
                            ui.label("Order #:");
                            ui.add(
                                egui::TextEdit::singleline(&mut self.job.metadata.order_number)
                                    .hint_text("e.g. ORD-1042")
                                    .desired_width(180.0),
                            );
                            ui.end_row();
                            ui.label("Customer:");
                            ui.add(
                                egui::TextEdit::singleline(&mut self.job.metadata.customer)
                                    .hint_text("Customer or project")
                                    .desired_width(180.0),
                            );
                            ui.end_row();
                            ui.label("Operator / By:");
                            ui.add(
                                egui::TextEdit::singleline(&mut self.job.metadata.prepared_by)
                                    .hint_text("Operator / estimator")
                                    .desired_width(180.0),
                            );
                            ui.end_row();
                            ui.label("Notes:");
                            ui.add(
                                egui::TextEdit::singleline(&mut self.job.metadata.notes)
                                    .hint_text("Optional note")
                                    .desired_width(180.0),
                            );
                            ui.end_row();
                        });
                });

            ui.add_space(4.0);
            if row_count == 0 {
                status_line(
                    ui,
                    "No parts match the selected scope.",
                    StatusTone::Warning,
                );
            } else if self.cleaning_sheet_config.group_identical {
                status_line(
                    ui,
                    &format!(
                        "Will render {row_count} unique part(s) covering {total_parts} instance(s) in printing orientation."
                    ),
                    StatusTone::Dim,
                );
            } else {
                status_line(
                    ui,
                    &format!(
                        "Will render {row_count} individual part(s) in printing orientation."
                    ),
                    StatusTone::Dim,
                );
            }

            ui.separator();
            ui.horizontal(|ui| {
                ui.add_enabled_ui(row_count > 0 && self.calc_task.is_none(), |ui| {
                    if button(ui, "Open Printable Sheet", Button::Primary).clicked() {
                        open_now = true;
                    }
                    if button(ui, "Save HTML...", Button::Small).clicked() {
                        save_now = true;
                    }
                });
                if button(ui, "Close", Button::Small).clicked() {
                    close_now = true;
                }
            });
        });

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            close_now = true;
        }

        if open_now {
            self.cleaning_sheet_dialog_open = false;
            self.start_cleaning_sheet_generation(None);
        } else if save_now {
            let default_name = format!(
                "{}_cleaning_sheet.html",
                sanitize_ascii_filename_part(&self.cleaning_sheet_job_title())
            );
            if let Some(path) = rfd::FileDialog::new()
                .add_filter("HTML Cleaning Sheet", &["html"])
                .set_file_name(default_name)
                .save_file()
            {
                self.cleaning_sheet_dialog_open = false;
                self.start_cleaning_sheet_generation(Some(path));
            }
        } else if close_now || !open {
            self.cleaning_sheet_dialog_open = false;
        }
    }
}
