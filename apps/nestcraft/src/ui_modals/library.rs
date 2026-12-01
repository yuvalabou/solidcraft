use super::centered_modal_window;
use crate::app::*;
use solidcraft_ui_kit::container::BackingTooltipExt as _;
use solidcraft_ui_kit::{Button, Segments, StatusTone, button, row, segmented, status_line};

impl NestCraftApp {
    pub(crate) fn draw_library_modal(&mut self, ctx: &egui::Context) {
        if !self.library.open {
            return;
        }

        let mut open = self.library.open;
        let mut close_now = false;
        let mut add_parametric = false;
        let mut save_parametric = false;
        let mut import_stls: Vec<std::path::PathBuf> = Vec::new();
        let mut save_selected = false;
        let mut refresh_list = false;
        let mut insert_idx: Option<usize> = None;
        let mut delete_idx: Option<usize> = None;

        centered_modal_window(ctx, "Parts Library", &mut open)
            .default_width(450.0)
            .max_width(450.0)
            .show(ctx, |ui| {
                ui.set_width(450.0);

                ui.push_id("library_tab_seg", |ui| {
                    segmented(
                        ui,
                        &mut self.library.tab_idx,
                        &["Parametric", "Saved STLs"],
                        Segments::default(),
                    );
                });
                ui.add_space(6.0);

                if let Some(err) = &self.library.last_error {
                    status_line(ui, err, StatusTone::Error);
                    ui.add_space(4.0);
                }

                if self.library.tab_idx == 0 {
                    row(ui, "Shape", |ui| {
                        ui.push_id("library_shape_seg", |ui| {
                            segmented(
                                ui,
                                &mut self.library.shape_idx,
                                &["Box", "Cylinder", "Polygon", "Tube", "Sphere"],
                                Segments {
                                    dense: true,
                                    ..Default::default()
                                },
                            );
                        });
                    });

                    match self.library.shape_idx {
                        0 => {
                            row(ui, "Width (X)", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.library.box_w)
                                        .range(0.1..=2000.0)
                                        .speed(0.5)
                                        .suffix(" mm"),
                                );
                            });
                            row(ui, "Depth (Y)", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.library.box_d)
                                        .range(0.1..=2000.0)
                                        .speed(0.5)
                                        .suffix(" mm"),
                                );
                            });
                            row(ui, "Height (Z)", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.library.box_h)
                                        .range(0.1..=2000.0)
                                        .speed(0.5)
                                        .suffix(" mm"),
                                );
                            });
                        }
                        1 => {
                            row(ui, "Diameter", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.library.cyl_d)
                                        .range(0.1..=2000.0)
                                        .speed(0.5)
                                        .suffix(" mm"),
                                );
                            });
                            row(ui, "Height (Z)", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.library.cyl_h)
                                        .range(0.1..=2000.0)
                                        .speed(0.5)
                                        .suffix(" mm"),
                                );
                            });
                            row(ui, "Segments", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.library.cyl_segments)
                                        .range(6..=256)
                                        .speed(1.0),
                                );
                            });
                        }
                        2 => {
                            row(ui, "Sides", |ui| {
                                ui.horizontal(|ui| {
                                    ui.add(
                                        egui::DragValue::new(&mut self.library.poly_sides)
                                            .range(3..=64)
                                            .speed(0.2),
                                    );
                                    for sides in [3u32, 4, 5, 6, 8] {
                                        let tone = if self.library.poly_sides == sides {
                                            Button::Primary
                                        } else {
                                            Button::Small
                                        };
                                        if button(ui, &sides.to_string(), tone).clicked() {
                                            self.library.poly_sides = sides;
                                        }
                                    }
                                });
                            });
                            row(ui, "Diameter", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.library.poly_d)
                                        .range(0.1..=2000.0)
                                        .speed(0.5)
                                        .suffix(" mm"),
                                );
                            });
                            row(ui, "Height (Z)", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.library.poly_h)
                                        .range(0.1..=2000.0)
                                        .speed(0.5)
                                        .suffix(" mm"),
                                );
                            });
                        }
                        3 => {
                            row(ui, "Outer Ø", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.library.tube_outer_d)
                                        .range(0.2..=2000.0)
                                        .speed(0.5)
                                        .suffix(" mm"),
                                );
                            });
                            row(ui, "Inner Ø", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.library.tube_inner_d)
                                        .range(0.1..=1999.0)
                                        .speed(0.5)
                                        .suffix(" mm"),
                                );
                            });
                            row(ui, "Height (Z)", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.library.tube_h)
                                        .range(0.1..=2000.0)
                                        .speed(0.5)
                                        .suffix(" mm"),
                                );
                            });
                            row(ui, "Segments", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.library.tube_segments)
                                        .range(6..=256)
                                        .speed(1.0),
                                );
                            });
                        }
                        _ => {
                            row(ui, "Diameter", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.library.sphere_d)
                                        .range(0.1..=2000.0)
                                        .speed(0.5)
                                        .suffix(" mm"),
                                );
                            });
                            row(ui, "Segments", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.library.sphere_segments)
                                        .range(6..=128)
                                        .speed(1.0),
                                );
                            });
                        }
                    }

                    let default_name = self.library.current_shape().default_name();
                    row(ui, "Part Name", |ui| {
                        ui.add(
                            egui::TextEdit::singleline(&mut self.library.custom_name)
                                .hint_text(&default_name)
                                .desired_width(240.0),
                        );
                    });

                    ui.separator();
                    ui.horizontal(|ui| {
                        if button(ui, "Add to Chamber", Button::Primary).clicked() {
                            add_parametric = true;
                        }
                        if button(ui, "Save to Library", Button::Small)
                            .backing_on_hover_text(
                                "Save this parametric part permanently as a library STL",
                            )
                            .clicked()
                        {
                            save_parametric = true;
                        }
                        if button(ui, "Close", Button::Small).clicked() {
                            close_now = true;
                        }
                    });
                } else {
                    ui.horizontal(|ui| {
                        if button(ui, "Import STL...", Button::Primary)
                            .backing_on_hover_text(
                                "Import one or more STL files into permanent library storage",
                            )
                            .clicked()
                            && let Some(paths) = rfd::FileDialog::new()
                                .add_filter("STL Mesh", &["stl", "STL"])
                                .pick_files()
                        {
                            import_stls = paths;
                        }
                        if self.selected.is_some()
                            && button(ui, "Save Selected", Button::Small)
                                .backing_on_hover_text(
                                    "Save the currently selected chamber part into the permanent library",
                                )
                                .clicked()
                        {
                            save_selected = true;
                        }
                        if button(ui, "Refresh", Button::Small).clicked() {
                            refresh_list = true;
                        }
                    });
                    ui.add_space(6.0);

                    if self.library.entries.is_empty() {
                        status_line(
                            ui,
                            "No saved library STLs yet. Import an STL or save a part for permanent reuse.",
                            StatusTone::Dim,
                        );
                    } else {
                        egui::ScrollArea::vertical()
                            .id_salt("library_saved_stls_scroll")
                            .max_height(260.0)
                            .auto_shrink([false, true])
                            .show(ui, |ui| {
                                for (idx, entry) in self.library.entries.iter().enumerate() {
                                    ui.horizontal(|ui| {
                                        ui.vertical(|ui| {
                                            ui.label(&entry.name);
                                            ui.small(format!(
                                                "{:.1} × {:.1} × {:.1} mm • {} tris",
                                                entry.dims_mm[0],
                                                entry.dims_mm[1],
                                                entry.dims_mm[2],
                                                entry.triangle_count
                                            ));
                                        });
                                        ui.with_layout(
                                            egui::Layout::right_to_left(egui::Align::Center),
                                            |ui| {
                                                if button(ui, "Delete", Button::Small).clicked() {
                                                    delete_idx = Some(idx);
                                                }
                                                if button(ui, "Insert", Button::Primary).clicked() {
                                                    insert_idx = Some(idx);
                                                }
                                            },
                                        );
                                    });
                                    ui.separator();
                                }
                            });
                    }

                    ui.add_space(4.0);
                    ui.horizontal(|ui| {
                        if button(ui, "Close", Button::Small).clicked() {
                            close_now = true;
                        }
                    });
                }
            });

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            close_now = true;
        }

        if add_parametric {
            self.add_current_parametric_part();
            if self.library.last_error.is_none() {
                close_now = true;
            }
        }
        if save_parametric {
            self.save_current_parametric_to_library();
            if self.library.last_error.is_none() {
                self.library.tab_idx = 1;
            }
        }
        for path in import_stls {
            self.import_stl_to_library(&path);
        }
        if save_selected {
            self.save_selected_part_to_library();
        }
        if refresh_list {
            self.refresh_library_entries();
        }
        if let Some(idx) = insert_idx
            && let Some(entry) = self.library.entries.get(idx).cloned()
        {
            self.insert_library_entry(&entry);
            if self.library.last_error.is_none() {
                close_now = true;
            }
        }
        if let Some(idx) = delete_idx
            && let Some(entry) = self.library.entries.get(idx).cloned()
        {
            match crate::library::delete_library_entry(&entry) {
                Ok(()) => {
                    self.library.last_error = None;
                    self.status = format!("Removed {} from Library", entry.name);
                    self.refresh_library_entries();
                }
                Err(err) => {
                    self.library.last_error = Some(err);
                }
            }
        }

        if close_now || !open {
            self.library.open = false;
        }
    }
}
