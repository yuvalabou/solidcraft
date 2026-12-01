use super::centered_modal_window;
use crate::app::*;
use solidcraft_ui_kit::{
    Button, Segments, StatusTone, button, checkbox_row, row, segmented, status_line,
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
            row(ui, "Scope", |ui| {
                let mut scope_idx = match self.cleaning_sheet_config.scope {
                    CleaningSheetScope::Selected => 0,
                    CleaningSheetScope::AllVisible => 1,
                    CleaningSheetScope::InsideMachine => 2,
                };
                let sel_label = format!("Selected ({sel_count})");
                let labels = [sel_label.as_str(), "All Visible", "Inside Machine"];
                if ui
                    .push_id("cs_scope_seg", |ui| {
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
                    self.cleaning_sheet_config.scope = match scope_idx {
                        0 => CleaningSheetScope::Selected,
                        1 => CleaningSheetScope::AllVisible,
                        _ => CleaningSheetScope::InsideMachine,
                    };
                }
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
                let mut sort_idx = match self.cleaning_sheet_config.sort {
                    CleaningSheetSort::SizeDesc => 0,
                    CleaningSheetSort::NameAsc => 1,
                    CleaningSheetSort::QtyDesc => 2,
                    CleaningSheetSort::GroupThenName => 3,
                };
                if ui
                    .push_id("cs_sort_seg", |ui| {
                        segmented(
                            ui,
                            &mut sort_idx,
                            &["Size", "Name", "Qty", "Group"],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    })
                    .inner
                {
                    self.cleaning_sheet_config.sort = match sort_idx {
                        0 => CleaningSheetSort::SizeDesc,
                        1 => CleaningSheetSort::NameAsc,
                        2 => CleaningSheetSort::QtyDesc,
                        _ => CleaningSheetSort::GroupThenName,
                    };
                }
            });

            row(ui, "Default Layout", |ui| {
                let mut layout_idx = match self.cleaning_sheet_config.default_layout {
                    CleaningSheetLayout::Table => 0,
                    CleaningSheetLayout::Grid3 => 1,
                };
                if ui
                    .push_id("cs_layout_seg", |ui| {
                        segmented(
                            ui,
                            &mut layout_idx,
                            &["Table View", "Card Grid (3-col)"],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    })
                    .inner
                {
                    self.cleaning_sheet_config.default_layout = if layout_idx == 1 {
                        CleaningSheetLayout::Grid3
                    } else {
                        CleaningSheetLayout::Table
                    };
                }
            });

            row(ui, "Page", |ui| {
                let mut orient_idx = match self.cleaning_sheet_config.page_orientation {
                    CleaningSheetOrientation::Portrait => 0,
                    CleaningSheetOrientation::Landscape => 1,
                };
                if ui
                    .push_id("cs_orient_seg", |ui| {
                        segmented(
                            ui,
                            &mut orient_idx,
                            &["A4 Portrait", "A4 Landscape"],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    })
                    .inner
                {
                    self.cleaning_sheet_config.page_orientation = if orient_idx == 1 {
                        CleaningSheetOrientation::Landscape
                    } else {
                        CleaningSheetOrientation::Portrait
                    };
                }
            });

            row(ui, "View Angle", |ui| {
                let mut view_idx = match self.cleaning_sheet_config.view_mode {
                    CleaningSheetViewMode::Isometric => 0,
                    CleaningSheetViewMode::DualIsoAndOpposite => 1,
                    CleaningSheetViewMode::CurrentCamera => 2,
                };
                if ui
                    .push_id("cs_view_seg", |ui| {
                        segmented(
                            ui,
                            &mut view_idx,
                            &["Isometric", "Dual (Front + Back)", "Current View"],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    })
                    .inner
                {
                    self.cleaning_sheet_config.view_mode = match view_idx {
                        1 => CleaningSheetViewMode::DualIsoAndOpposite,
                        2 => CleaningSheetViewMode::CurrentCamera,
                        _ => CleaningSheetViewMode::Isometric,
                    };
                }
            });

            row(ui, "Shading", |ui| {
                let mut shade_idx = usize::from(self.cleaning_sheet_config.keep_part_colors);
                if ui
                    .push_id("cs_shade_seg", |ui| {
                        segmented(
                            ui,
                            &mut shade_idx,
                            &["Print Grey", "Part Colors"],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    })
                    .inner
                {
                    self.cleaning_sheet_config.keep_part_colors = shade_idx == 1;
                }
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
