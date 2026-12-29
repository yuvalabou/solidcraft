//! Right sidebar: Build Summary, Build Chamber, and No-Build Zone.

use crate::app::*;
use crate::ui_bars::show_edge_panel;
use crate::ui_modals::segmented_enum;

use nestcraft_core::model::BedOrigin;
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Edge, Surface};
use solidcraft_ui_kit::{
    Button, Segments, StatusTone, button, checkbox_row, row, section, segmented, status_line, value_row,
};

fn color_swatch(ui: &mut egui::Ui, color: egui::Color32) {
    let (dot, _) = ui.allocate_exact_size(egui::vec2(10.0, 10.0), egui::Sense::hover());
    ui.painter().rect_filled(dot, 2.0, color);
}

fn draw_gradient_legend(
    ui: &mut egui::Ui,
    t: &Tokens,
    labels: &[&str],
    sample: impl Fn(f32) -> [u8; 4],
) {
    const SEGMENTS: usize = 32;
    let width = ui.available_width().clamp(120.0, 260.0);
    let (rect, _) = ui.allocate_exact_size(egui::vec2(width, 10.0), egui::Sense::hover());
    let mut mesh = egui::Mesh::default();
    for i in 0..=SEGMENTS {
        let u = i as f32 / SEGMENTS as f32;
        let x = rect.left() + rect.width() * u;
        let [r, g, b, _] = sample(u);
        let col = egui::Color32::from_rgb(r, g, b);
        mesh.colored_vertex(egui::pos2(x, rect.top()), col);
        mesh.colored_vertex(egui::pos2(x, rect.bottom()), col);
        if i < SEGMENTS {
            let base = (i * 2) as u32;
            mesh.add_triangle(base, base + 1, base + 2);
            mesh.add_triangle(base + 1, base + 3, base + 2);
        }
    }
    ui.painter().add(egui::Shape::mesh(mesh));
    ui.painter().rect_stroke(
        rect,
        t.radius_sm,
        egui::Stroke::new(1.0, t.border),
        egui::StrokeKind::Inside,
    );
    if !labels.is_empty() {
        let (label_rect, _) = ui.allocate_exact_size(egui::vec2(width, 14.0), egui::Sense::hover());
        let font = egui::FontId::proportional(t.font_small);
        let n = labels.len();
        for (idx, lbl) in labels.iter().enumerate() {
            let (x, align) = if n == 1 {
                (label_rect.center().x, egui::Align2::CENTER_CENTER)
            } else if idx == 0 {
                (label_rect.left(), egui::Align2::LEFT_CENTER)
            } else if idx + 1 == n {
                (label_rect.right(), egui::Align2::RIGHT_CENTER)
            } else {
                (
                    label_rect.left() + label_rect.width() * (idx as f32 / (n - 1) as f32),
                    egui::Align2::CENTER_CENTER,
                )
            };
            ui.painter()
                .text(egui::pos2(x, label_rect.center().y), align, *lbl, font.clone(), t.text_dim);
        }
    }
}

fn draw_analysis_sidebar(
    ui: &mut egui::Ui,
    t: &Tokens,
    id: &str,
    title: &str,
    widths: [f32; 3],
    header_extra: impl FnOnce(&mut egui::Ui),
    body: impl FnOnce(&mut egui::Ui),
) -> bool {
    let mut close_now = false;
    show_edge_panel(
        ui,
        Surface::Panel,
        id,
        Edge::Right,
        t.panel,
        |p, f| {
            (
                p.default_size(widths[0])
                    .min_size(widths[1])
                    .max_size(widths[2])
                    .resizable(true),
                f.inner_margin(egui::Margin::symmetric(t.space_10 as i8, t.space_10 as i8)),
            )
        },
        |ui| {
            ui.spacing_mut().item_spacing = egui::vec2(t.space_6, t.space_6);
            ui.horizontal(|ui| {
                ui.label(egui::RichText::new(title).strong().color(t.text));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if button(ui, "×", Button::Small)
                        .backing_on_hover_text(format!("Close {title}"))
                        .clicked()
                    {
                        close_now = true;
                    }
                    header_extra(ui);
                });
            });
            body(ui);
        },
    );
    close_now
}

impl NestCraftApp {
    pub(crate) fn draw_inspector(&mut self, ui: &mut egui::Ui, _ctx: &egui::Context, t: &Tokens) {
        show_edge_panel(
            ui,
            Surface::Panel,
            "sls_inspector",
            Edge::Right,
            t.panel,
            |p, f| {
                (
                    p.default_size(310.0),
                    f.inner_margin(egui::Margin::symmetric(t.space_10 as i8, t.space_10 as i8)),
                )
            },
            |ui| {
                ui.spacing_mut().item_spacing = egui::vec2(t.space_6, t.space_6);
                egui::ScrollArea::vertical().show(ui, |ui| {
                    let [wx, wy, wz] = self.job.machine.size_mm();
                    let max_z = self.job.max_z_mm();
                    let layers = (max_z / 0.1).ceil() as u32;
                    let total_vol_cm3 = self.job.total_part_volume_mm3() / 1000.0;
                    let total_area_cm2: f64 = self
                        .job
                        .instances
                        .iter()
                        .filter_map(|inst| self.job.part(inst.part_id).map(|p| p.mesh.surface_area_mm2))
                        .sum::<f64>()
                        / 100.0;
                    let occupied_density = self.job.packing_density_pct();
                    let full_chamber_vol_cm3 = self.job.machine.volume_mm3() / 1000.0;
                    let full_chamber_density = if full_chamber_vol_cm3 > 1e-6 {
                        (total_vol_cm3 / full_chamber_vol_cm3) * 100.0
                    } else {
                        0.0
                    };
                    let below_floor_count = self
                        .job
                        .instances
                        .iter()
                        .filter(|inst| !self.job.is_instance_above_floor(inst.id))
                        .count();
                    let in_nbz_count = self
                        .job
                        .instances
                        .iter()
                        .filter(|inst| self.job.is_instance_in_no_build_zone(inst.id))
                        .count();

                    section(ui, "build_summary_sec", "Build Summary", true, |ui| {
                        value_row(
                            ui,
                            "Instances",
                            &format!("{} ({} unique)", self.job.instances.len(), self.job.parts.len()),
                        )
                        .backing_on_hover_text("Placed part instances and unique part geometries");
                        value_row(ui, "Part Volume", &format!("{total_vol_cm3:.2} cm³"))
                            .backing_on_hover_text("Total sintered volume across all placed instances");
                        value_row(ui, "Surface Area", &format!("{total_area_cm2:.2} cm²"))
                            .backing_on_hover_text("Total triangle surface area across all placed instances");
                        value_row(ui, "Z Height", &format!("{max_z:.2} / {wz:.0} mm ({layers} layers)"))
                            .backing_on_hover_text(
                                "Highest Z across all parts vs platform height (layer count at 0.10 mm recoater step)",
                            );
                        value_row(ui, "Density", &format!("{occupied_density:.2}%"))
                            .backing_on_hover_text(format!(
                                "Occupied cake density = total volume / (W × D × max Z).\nFull-chamber density (at H = {wz:.0} mm): {full_chamber_density:.2}%.\nTypical PA12 SLS target: 8–15%."
                            ));
                        if below_floor_count > 0 {
                            status_line(
                                ui,
                                &format!("{below_floor_count} instance(s) below Z = 0 floor!"),
                                StatusTone::Error,
                            );
                        }
                        if in_nbz_count > 0 {
                            status_line(
                                ui,
                                &format!("{in_nbz_count} instance(s) in No-Build Zone!"),
                                StatusTone::Error,
                            );
                        }
                    });

                    ui.add_space(t.space_12);
                    section(ui, "chamber_sec", "Build Chamber", true, |ui| {
                        value_row(ui, "Machine", self.job.machine.name())
                            .backing_on_hover_text("Reference SLS machine profile");
                        value_row(ui, "Envelope", &format!("{wx:.0} × {wy:.0} × {wz:.0} mm"))
                            .backing_on_hover_text(format!(
                                "Reference platform W × D × H ({full_chamber_vol_cm3:.0} cm³ total chamber volume)"
                            ));
                        row(ui, "Origin (0,0,0)", |ui| {
                            if ui
                                .push_id("insp_origin_seg", |ui| {
                                    segmented_enum(
                                        ui,
                                        &mut self.job.bed_origin,
                                        &[
                                            (BedOrigin::FrontLeft, "Front-Left"),
                                            (BedOrigin::Center, "Center"),
                                        ],
                                        Segments {
                                            dense: true,
                                            ..Default::default()
                                        },
                                    )
                                })
                                .inner
                            {
                                self.camera = self.default_camera_for_job();
                                self.mark_dirty();
                            }
                        });
                        row(ui, "Wall Distance", |ui| {
                            if ui
                                .add(
                                    egui::DragValue::new(&mut self.job.wall_margin_mm)
                                        .range(0.0..=50.0)
                                        .speed(0.5)
                                        .suffix(" mm"),
                                )
                                .backing_on_hover_text("Reference clearance from X/Y platform walls")
                                .changed()
                            {
                                self.mark_dirty();
                            }
                        });
                        row(ui, "Min Z", |ui| {
                            if ui
                                .add(
                                    egui::DragValue::new(&mut self.job.min_z_mm)
                                        .range(0.0..=100.0)
                                        .speed(0.5)
                                        .suffix(" mm"),
                                )
                                .backing_on_hover_text("Minimum allowed Z floor height (default 0.0 mm)")
                                .changed()
                            {
                                self.mark_dirty();
                            }
                        });
                        row(ui, "Clearance", |ui| {
                            if ui
                                .add(
                                    egui::DragValue::new(&mut self.job.clearance_mm)
                                        .range(0.5..=25.0)
                                        .speed(0.25)
                                        .suffix(" mm"),
                                )
                                .backing_on_hover_text("Default part-to-part gap for placement & grid duplication")
                                .changed()
                                && self.collision_check_active
                            {
                                self.start_collision_check(false);
                            }
                        });
                        if let Some(fixed_id) = slot_fixed_material_id_for_studio(
                            self.active_studio,
                            self.active_machine_slot,
                        ) {
                            let cur = self
                                .quoting_config
                                .material_name_for_studio(self.active_studio, fixed_id);
                            value_row(ui, "Material", &cur)
                                .backing_on_hover_text("Fixed material for this machine");
                        } else {
                            let mat_label = match self.active_studio {
                                nestcraft_core::studio::ProcessStudio::Sls => "Material",
                                nestcraft_core::studio::ProcessStudio::Sla => "Resin",
                            };
                            row(ui, mat_label, |ui| {
                                let cur_name = self
                                    .quoting_config
                                    .material_name_for_studio(self.active_studio, &self.job.material_id);
                                let mut picked_mat: Option<(String, String)> = None;
                                egui::ComboBox::from_id_salt(("studio_material_combo", self.active_studio))
                                    .selected_text(&cur_name)
                                    .width(150.0)
                                    .show_ui(ui, |ui| match self.active_studio {
                                        nestcraft_core::studio::ProcessStudio::Sls => {
                                            for mat in self.quoting_config.materials.iter().filter(|m| m.enabled) {
                                                if ui
                                                    .selectable_label(self.job.material_id == mat.id, &mat.name)
                                                    .clicked()
                                                {
                                                    picked_mat = Some((mat.id.clone(), mat.name.clone()));
                                                }
                                            }
                                        }
                                        nestcraft_core::studio::ProcessStudio::Sla => {
                                            for mat in self.quoting_config.sla_materials.iter().filter(|m| m.enabled) {
                                                let lbl = format!("{} ({:.2} g/cm³)", mat.name, mat.density_g_cm3);
                                                if ui
                                                    .selectable_label(self.job.material_id == mat.id, lbl)
                                                    .clicked()
                                                {
                                                    picked_mat = Some((mat.id.clone(), mat.name.clone()));
                                                }
                                            }
                                        }
                                    });
                                if let Some((mat_id, mat_name)) = picked_mat {
                                    self.job.material_id = mat_id.clone();
                                    let slot = self
                                        .active_machine_slot
                                        .min(self.machine_presets.len().saturating_sub(1));
                                    if let Some(p) = self.machine_presets.get_mut(slot) {
                                        p.material_id = mat_id;
                                    }
                                    if let Some(dir) = nestcraft_data_dir() {
                                        let _ = save_machine_presets_for_studio(
                                            &dir,
                                            self.active_studio,
                                            &self.machine_presets,
                                        );
                                    }
                                    if self.report_dialog_open {
                                        self.regenerate_report_preview();
                                    }
                                    self.status = format!("{mat_label}: {mat_name}");
                                }
                            });
                        }

                        // Per-machine Layer Height selector (fixed on VIPER 1–3, selectable on NEO E/S & RAPLASS 700).
                        if self.active_studio == nestcraft_core::studio::ProcessStudio::Sla {
                            let cur_lh = self.active_layer_height_mm();
                            let supported: Vec<f32> = self
                                .active_preset()
                                .map(|p| p.supported_layer_heights_mm.clone())
                                .unwrap_or_else(|| vec![0.10]);
                            if supported.len() <= 1 {
                                value_row(ui, "Layer Height", &format!("{cur_lh:.2} mm"))
                                    .backing_on_hover_text("Fixed layer height for this SLA machine");
                            } else {
                                row(ui, "Layer Height", |ui| {
                                    let mut picked_lh: Option<f32> = None;
                                    egui::ComboBox::from_id_salt(("sla_layer_combo", self.active_machine_slot))
                                        .selected_text(format!("{cur_lh:.2} mm"))
                                        .width(100.0)
                                        .show_ui(ui, |ui| {
                                            for &h in &supported {
                                                let sel = (cur_lh - h).abs() < 1e-4;
                                                if ui
                                                    .selectable_label(sel, format!("{h:.2} mm"))
                                                    .clicked()
                                                {
                                                    picked_lh = Some(h);
                                                }
                                            }
                                        });
                                    if let Some(new_lh) = picked_lh {
                                        let slot = self
                                            .active_machine_slot
                                            .min(self.machine_presets.len().saturating_sub(1));
                                        if let Some(p) = self.machine_presets.get_mut(slot) {
                                            p.layer_height_mm = Some(new_lh);
                                        }
                                        if let Some(dir) = nestcraft_data_dir() {
                                            let _ = save_machine_presets_for_studio(
                                                &dir,
                                                self.active_studio,
                                                &self.machine_presets,
                                            );
                                        }
                                        self.status = format!("Layer height: {new_lh:.2} mm");
                                    }
                                });
                            }
                        }

                        // Learned RL build-time readout + quick Log Actual button.
                        let time_est = self.estimate_current_build_time();
                        let time_str = if time_est.hours <= 0.0 {
                            "—".to_owned()
                        } else {
                            let m = (time_est.hours * 60.0).round() as u32;
                            format!("~{}h {:02}m [{}]", m / 60, m % 60, time_est.confidence.badge())
                        };
                        row(ui, "Est. Time", |ui| {
                            ui.horizontal(|ui| {
                                ui.label(egui::RichText::new(&time_str).small().color(t.text));
                                if button(ui, "Log...", Button::Small)
                                    .backing_on_hover_text("Log actual completed print duration to train the RL estimator")
                                    .clicked()
                                {
                                    self.open_log_time_dialog();
                                }
                            });
                        });
                    });

                    ui.add_space(t.space_12);
                    section(ui, "nbz_sec", "No-Build Zone", false, |ui| {
                        if !slot_supports_no_build_zone_for_studio(
                            self.active_studio,
                            self.active_machine_slot,
                        ) {
                            status_line(ui, "This machine (P100) has no No-Build Zone.", StatusTone::Dim);
                            return;
                        }
                        let mut pick_stl = false;
                        let mut clear_zone = false;
                        let mut zone_changed = false;
                        row(ui, "Zone STL", |ui| {
                            ui.horizontal(|ui| {
                                if button(ui, "Import STL...", Button::Small)
                                    .backing_on_hover_text(
                                        "Import an STL mesh and save it permanently as the machine No-Build Zone",
                                    )
                                    .clicked()
                                {
                                    pick_stl = true;
                                }
                                if self.job.no_build_zone.is_some()
                                    && button(ui, "Clear", Button::Small)
                                        .backing_on_hover_text("Remove the saved No-Build Zone")
                                        .clicked()
                                {
                                    clear_zone = true;
                                }
                            });
                        });

                        if let Some(zone) = &mut self.job.no_build_zone {
                            let [lo, hi] = zone.mesh.bounds;
                            value_row(ui, "Name", &zone.name);
                            value_row(
                                ui,
                                "Size",
                                &format!("{:.1} × {:.1} × {:.1} mm", hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]),
                            );
                            if checkbox_row(ui, "nbz_enabled", "Enable Keep-Out", zone.enabled) {
                                zone.enabled = !zone.enabled;
                                zone_changed = true;
                            }
                            if checkbox_row(ui, "nbz_visible", "Show in Viewport", zone.visible) {
                                zone.visible = !zone.visible;
                                zone_changed = true;
                            }
                            if checkbox_row(ui, "nbz_locked", "Lock Dragging", zone.locked) {
                                zone.locked = !zone.locked;
                                zone_changed = true;
                            }
                            if checkbox_row(ui, "nbz_edit_viewport", "Edit in Viewport", self.nbz_editing) {
                                self.nbz_editing = !self.nbz_editing;
                            }
                            row(ui, "Quick Place", |ui| {
                                ui.horizontal(|ui| {
                                    if button(ui, "Drop Min Z", Button::Small)
                                        .backing_on_hover_text("Align lowest Z of No-Build Zone to Min Z floor")
                                        .clicked()
                                    {
                                        let wb = zone.world_bounds();
                                        zone.position[2] += self.job.min_z_mm.max(0.0) - wb[0][2];
                                        zone_changed = true;
                                    }
                                    if button(ui, "Center XY", Button::Small)
                                        .backing_on_hover_text("Center No-Build Zone horizontally in platform")
                                        .clicked()
                                    {
                                        let wb = zone.world_bounds();
                                        let [bcx, bcy] = match self.job.bed_origin {
                                            BedOrigin::FrontLeft => [wx * 0.5, wy * 0.5],
                                            BedOrigin::Center => [0.0, 0.0],
                                        };
                                        zone.position[0] += bcx - (wb[0][0] + wb[1][0]) * 0.5;
                                        zone.position[1] += bcy - (wb[0][1] + wb[1][1]) * 0.5;
                                        zone_changed = true;
                                    }
                                });
                            });
                            row(ui, "Position", |ui| {
                                ui.horizontal(|ui| {
                                    zone_changed |= ui
                                        .add(egui::DragValue::new(&mut zone.position[0]).speed(0.5).prefix("X "))
                                        .changed();
                                    zone_changed |= ui
                                        .add(egui::DragValue::new(&mut zone.position[1]).speed(0.5).prefix("Y "))
                                        .changed();
                                    zone_changed |= ui
                                        .add(egui::DragValue::new(&mut zone.position[2]).speed(0.5).prefix("Z "))
                                        .changed();
                                });
                            });
                            row(ui, "Rotation", |ui| {
                                ui.horizontal(|ui| {
                                    zone_changed |= ui
                                        .add(egui::DragValue::new(&mut zone.rotation_deg[0]).speed(1.0).suffix("°"))
                                        .changed();
                                    zone_changed |= ui
                                        .add(egui::DragValue::new(&mut zone.rotation_deg[1]).speed(1.0).suffix("°"))
                                        .changed();
                                    zone_changed |= ui
                                        .add(egui::DragValue::new(&mut zone.rotation_deg[2]).speed(1.0).suffix("°"))
                                        .changed();
                                });
                            });
                            row(ui, "Clearance", |ui| {
                                zone_changed |= ui
                                    .add(
                                        egui::DragValue::new(&mut zone.clearance_mm)
                                            .range(0.0..=50.0)
                                            .speed(0.25)
                                            .suffix(" mm"),
                                    )
                                    .backing_on_hover_text("Extra keep-out margin around the No-Build Zone STL")
                                    .changed();
                            });
                        } else {
                            status_line(ui, "No keep-out STL configured.", StatusTone::Dim);
                        }

                        if pick_stl
                            && let Some(path) = rfd::FileDialog::new()
                                .add_filter("STL Mesh", &["stl", "STL"])
                                .pick_file()
                        {
                            self.import_no_build_zone_stl(&path);
                        }
                        if clear_zone {
                            self.clear_no_build_zone();
                        } else if zone_changed {
                            self.mark_dirty();
                            self.persist_no_build_zone();
                        }
                    });
                });
            },
        );
    }

    pub(crate) fn draw_slice_distribution_panel(&mut self, ui: &mut egui::Ui, _ctx: &egui::Context, t: &Tokens) {
        if !self.slice_dist.open {
            return;
        }
        if (self.slice_dist.cache.is_none() || self.slice_dist.dirty) && self.calc_task.is_none() {
            self.start_slice_distribution();
        }

        let mut recompute = false;
        let close_now = draw_analysis_sidebar(
            ui,
            t,
            "sls_slice_dist_panel",
            "Slice Distribution",
            [220.0, 180.0, 560.0],
            |_| {},
            |ui| {
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("Step").small().color(t.text_dim));
                    egui::ComboBox::from_id_salt("sls_slice_step_combo")
                        .selected_text(format!("{:.1} mm", self.slice_dist.step_mm))
                        .width(72.0)
                        .show_ui(ui, |ui| {
                            for step in [0.1_f32, 0.5, 1.0, 2.0, 5.0] {
                                if ui
                                    .selectable_label(
                                        (self.slice_dist.step_mm - step).abs() < 0.01,
                                        format!("{step:.1} mm"),
                                    )
                                    .clicked()
                                {
                                    self.slice_dist.step_mm = step;
                                    recompute = true;
                                }
                            }
                        });
                    if button(ui, "Refresh", Button::Small).clicked() {
                        recompute = true;
                    }
                });

                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("Scale").small().color(t.text_dim));
                    ui.push_id("sls_slice_scale_seg", |ui| {
                        segmented_enum(
                            ui,
                            &mut self.slice_dist.bed_scale,
                            &[(false, "Peak"), (true, "Bed %")],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    });
                });

                if let Some(dist) = &self.slice_dist.cache {
                    if dist.excluded_oob_count > 0 {
                        status_line(
                            ui,
                            &format!("{} out-of-bounds part(s) excluded", dist.excluded_oob_count),
                            StatusTone::Warning,
                        );
                    }
                    value_row(
                        ui,
                        "Peak Area",
                        &format!("{:.1} mm² @ Z={:.1}", dist.peak_area_mm2, dist.peak_z_mm),
                    );
                    value_row(ui, "Mean Area", &format!("{:.1} mm²", dist.mean_area_mm2));
                    value_row(
                        ui,
                        "Z Span",
                        &format!("{:.1}..{:.1} mm ({} slices)", dist.z_min_mm, dist.z_max_mm, dist.layers.len()),
                    );

                    ui.separator();
                    if dist.layers.is_empty() {
                        status_line(ui, "No parts inside machine to slice.", StatusTone::Dim);
                    } else {
                        let avail = ui.available_size();
                        let chart_h = (avail.y - 36.0).max(160.0);
                        let chart_w = ui.available_width().max(120.0);
                        let (rect, resp) = ui.allocate_exact_size(
                            egui::vec2(chart_w, chart_h),
                            egui::Sense::hover(),
                        );
                        let p = ui.painter_at(rect);
                        p.rect_filled(rect, 4.0, t.panel.gamma_multiply(0.6));
                        p.rect_stroke(
                            rect,
                            4.0,
                            egui::Stroke::new(1.0, t.border),
                            egui::StrokeKind::Inside,
                        );

                        let pad = 6.0_f32;
                        let inner = rect.shrink(pad);
                        for tick in [0.25_f32, 0.5, 0.75, 1.0] {
                            let gx = inner.left() + inner.width() * tick;
                            p.line_segment(
                                [egui::pos2(gx, inner.top()), egui::pos2(gx, inner.bottom())],
                                egui::Stroke::new(1.0, t.border.gamma_multiply(0.45)),
                            );
                        }
                        let n = dist.layers.len().max(1);
                        let row_h = (inner.height() / n as f32).max(1.0);
                        let max_ref = if self.slice_dist.bed_scale {
                            dist.bed_area_mm2.max(1e-6)
                        } else {
                            dist.peak_area_mm2.max(1e-6)
                        };

                        let hovered_idx = resp.hover_pos().and_then(|hp| {
                            if !inner.contains(hp) {
                                return None;
                            }
                            let frac_from_top = ((hp.y - inner.top()) / inner.height()).clamp(0.0, 0.9999);
                            let rev = (frac_from_top * n as f32).floor() as usize;
                            Some(n.saturating_sub(1).saturating_sub(rev))
                        });

                        for (idx, layer) in dist.layers.iter().enumerate() {
                            // Draw bottom (z_min) at bottom of chart, top (z_max) at top.
                            let rev = n - 1 - idx;
                            let y0 = inner.top() + rev as f32 * row_h;
                            let y1 = (y0 + row_h - 0.5).max(y0 + 1.0);
                            let frac = (layer.area_mm2 / max_ref).clamp(0.0, 1.0) as f32;
                            let bar_w = (inner.width() * frac).max(if layer.area_mm2 > 0.0 { 2.0 } else { 0.0 });
                            let bar_rect = egui::Rect::from_min_max(
                                egui::pos2(inner.left(), y0),
                                egui::pos2(inner.left() + bar_w, y1),
                            );
                            let is_hov = hovered_idx == Some(idx);
                            let col = if is_hov { t.accent } else { t.accent.gamma_multiply(0.75) };
                            p.rect_filled(bar_rect, 1.0, col);
                        }

                        if let Some(idx) = hovered_idx
                            && let Some(l) = dist.layers.get(idx)
                        {
                            ui.label(
                                egui::RichText::new(format!(
                                    "Z={:.1} mm | {:.1} mm² ({:.1}%) | {} part(s)",
                                    l.z_mm, l.area_mm2, l.fill_pct, l.part_count
                                ))
                                .small()
                                .strong()
                                .color(t.accent),
                            );
                        } else {
                            status_line(ui, "Hover chart to inspect Z layer; drag left edge to widen.", StatusTone::Dim);
                        }
                    }
                }
            },
        );

        if close_now {
            self.slice_dist.open = false;
        } else if recompute {
            self.start_slice_distribution();
        }
    }

    pub(crate) fn draw_thermal_map_panel(&mut self, ui: &mut egui::Ui, _ctx: &egui::Context, t: &Tokens) {
        if !self.thermal_map_open {
            return;
        }
        if self.thermal_report.is_none() && self.calc_task.is_none() {
            self.start_thermal_map();
        }

        let mut recompute = false;
        let mut toggle_cloud = false;
        let mut select_part: Option<nestcraft_core::model::InstanceId> = None;

        let close_now = draw_analysis_sidebar(
            ui,
            t,
            "sls_thermal_map_panel",
            "Thermal Map",
            [230.0, 190.0, 520.0],
            |ui| {
                if button(ui, "Refresh", Button::Small).clicked() {
                    recompute = true;
                }
            },
            |ui| {
                if let Some(rep) = &self.thermal_report {
                    if rep.excluded_oob_count > 0 {
                        status_line(
                            ui,
                            &format!("{} out-of-bounds part(s) excluded", rep.excluded_oob_count),
                            StatusTone::Warning,
                        );
                    }
                    value_row(ui, "Kernel", &format!("{:.0}×{:.0}×{:.0} mm ({:.1} mm pitch)", rep.kernel_mm, rep.kernel_mm, rep.kernel_mm, rep.pitch_mm));
                    value_row(
                        ui,
                        "Cloud Voxels",
                        &format!(
                            "{} ({:.1}×{:.1} mm)",
                            rep.cloud.voxels.len(),
                            rep.cloud.render_size_mm,
                            rep.cloud.render_size_mm
                        ),
                    );
                    if ui
                        .checkbox(&mut self.thermal_cloud_visible, "Volumetric 3D Cloud")
                        .changed()
                    {
                        toggle_cloud = true;
                    }
                    value_row(ui, "Peak Density", &format!("{:.1}%", rep.peak_density_pct));
                    value_row(
                        ui,
                        "Hotspot XYZ",
                        &format!(
                            "({:.0}, {:.0}, {:.0}) mm",
                            rep.hotspot_xyz[0], rep.hotspot_xyz[1], rep.hotspot_xyz[2]
                        ),
                    );
                    if rep.hotspot_part_count > 0 {
                        status_line(
                            ui,
                            &format!("{} part(s) >= 30% local density (curl / cake risk)", rep.hotspot_part_count),
                            StatusTone::Warning,
                        );
                    }

                    // Smooth continuous thermal gradient legend
                    draw_gradient_legend(
                        ui,
                        t,
                        &["Cool", "15%", "25%", "35%+"],
                        |u| nestcraft_core::thermal::thermal_rgba(u * 35.0),
                    );

                    ui.separator();
                    if rep.parts.is_empty() {
                        status_line(ui, "No parts inside machine to analyze.", StatusTone::Dim);
                    } else {
                        egui::ScrollArea::vertical()
                            .id_salt("sls_thermal_parts_scroll")
                            .show(ui, |ui| {
                                for p in &rep.parts {
                                    let [r, g, b, _] = nestcraft_core::thermal::thermal_rgba(p.peak_density_pct);
                                    let resp = ui.horizontal(|ui| {
                                        color_swatch(ui, egui::Color32::from_rgb(r, g, b));
                                        let is_sel = self.selected_set.contains(&p.instance_id);
                                        let lbl = format!("{} — {:.1}% (avg {:.1}%)", p.name, p.peak_density_pct, p.mean_density_pct);
                                        ui.selectable_label(is_sel, lbl)
                                    });
                                    if resp.inner.clicked() {
                                        select_part = Some(p.instance_id);
                                    }
                                }
                            });
                    }
                }
            },
        );

        if close_now {
            self.toggle_thermal_map();
        } else if toggle_cloud {
            self.scene_cache.thermal_cloud = if self.thermal_cloud_visible {
                self.thermal_report
                    .as_ref()
                    .map(|rep| std::sync::Arc::new(rep.cloud.clone()))
            } else {
                None
            };
            self.scene_dirty = true;
        } else if recompute {
            self.start_thermal_map();
            self.scene_dirty = true;
        } else if let Some(iid) = select_part {
            self.select_instance(Some(iid));
        }
    }

    pub(crate) fn draw_stair_highlight_panel(&mut self, ui: &mut egui::Ui, _ctx: &egui::Context, t: &Tokens) {
        if !self.stair.open {
            return;
        }
        if self.stair.report.is_none() {
            self.refresh_stair_highlight();
        }

        let mut config_changed = false;
        let mut select_part: Option<nestcraft_core::model::InstanceId> = None;

        let close_now = draw_analysis_sidebar(
            ui,
            t,
            "sls_stair_highlight_panel",
            "Stair Highlight",
            [250.0, 210.0, 520.0],
            |_| {},
            |ui| {
                row(ui, "Max Angle", |ui| {
                    let min_allowed = (self.stair.config.min_angle_deg + 0.5).max(5.0);
                    let resp = ui.add(
                        egui::Slider::new(&mut self.stair.config.max_angle_deg, min_allowed..=45.0)
                            .step_by(0.5)
                            .suffix("°"),
                    );
                    if resp.changed() {
                        config_changed = true;
                    }
                });

                row(ui, "Flat Cutoff", |ui| {
                    let max_allowed = (self.stair.config.max_angle_deg - 0.5).clamp(0.5, 5.0);
                    let resp = ui.add(
                        egui::Slider::new(&mut self.stair.config.min_angle_deg, 0.2..=max_allowed)
                            .step_by(0.1)
                            .suffix("°"),
                    );
                    if resp.changed() {
                        config_changed = true;
                    }
                });

                const LAYER_PRESETS: [f32; 4] = [0.06, 0.10, 0.12, 0.15];
                const LAYER_LABELS: [&str; 4] = ["0.06", "0.10", "0.12", "0.15"];
                let mut layer_idx = LAYER_PRESETS
                    .iter()
                    .enumerate()
                    .min_by(|(_, a), (_, b)| {
                        (*a - self.stair.config.layer_thickness_mm)
                            .abs()
                            .total_cmp(&(*b - self.stair.config.layer_thickness_mm).abs())
                    })
                    .map_or(1, |(i, _)| i);
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("Layer (mm)").small().color(t.text_dim));
                    if ui
                        .push_id("sls_stair_layer_seg", |ui| {
                            segmented(
                                ui,
                                &mut layer_idx,
                                &LAYER_LABELS,
                                Segments {
                                    dense: true,
                                    ..Default::default()
                                },
                            )
                        })
                        .inner
                    {
                        self.stair.config.layer_thickness_mm = LAYER_PRESETS[layer_idx];
                        config_changed = true;
                    }
                });

                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("Surfaces").small().color(t.text_dim));
                    if ui
                        .push_id("sls_stair_dir_seg", |ui| {
                            segmented_enum(
                                ui,
                                &mut self.stair.config.direction,
                                &[
                                    (nestcraft_core::stair::StairDirection::Both, "Both"),
                                    (nestcraft_core::stair::StairDirection::Upskin, "Upskin"),
                                    (nestcraft_core::stair::StairDirection::Downskin, "Downskin"),
                                ],
                                Segments {
                                    dense: true,
                                    ..Default::default()
                                },
                            )
                        })
                        .inner
                    {
                        config_changed = true;
                    }
                });

                if checkbox_row(
                    ui,
                    "sls_stair_selected_only",
                    "Selected parts only",
                    self.stair.selected_only,
                ) {
                    self.stair.selected_only = !self.stair.selected_only;
                    config_changed = true;
                }

                ui.separator();

                if let Some(rep) = &self.stair.report {
                    value_row(
                        ui,
                        "Affected Area",
                        &format!("{:.1} mm² ({:.1}%)", rep.total_stair_area_mm2, rep.stair_area_pct),
                    );
                    if let Some(worst) = rep.worst_angle_deg {
                        value_row(ui, "Shallowest", &format!("{worst:.1}°"));
                        value_row(ui, "Max Step Width", &format!("{:.2} mm", rep.max_step_width_mm));
                    } else {
                        value_row(ui, "Shallowest", "—");
                        value_row(ui, "Max Step Width", "0.00 mm");
                    }

                    if rep.max_step_width_mm >= 0.50 {
                        status_line(
                            ui,
                            &format!(
                                "{} part(s) with pronounced stair-stepping (>= 0.50 mm step)",
                                rep.affected_part_count
                            ),
                            StatusTone::Warning,
                        );
                    }

                    // Smooth continuous severity gradient legend
                    draw_gradient_legend(
                        ui,
                        t,
                        &["Mild", "Moderate", "Severe"],
                        nestcraft_core::stair::stair_rgba,
                    );

                    ui.separator();
                    if rep.parts.is_empty() {
                        status_line(ui, "No visible parts to analyze.", StatusTone::Dim);
                    } else {
                        egui::ScrollArea::vertical()
                            .id_salt("sls_stair_parts_scroll")
                            .show(ui, |ui| {
                                for p in &rep.parts {
                                    let sev = p.worst_angle_deg.map_or(0.0, |a| {
                                        let span = (rep.config.max_angle_deg - rep.config.min_angle_deg).max(1e-3);
                                        ((rep.config.max_angle_deg - a) / span).clamp(0.0, 1.0)
                                    });
                                    let swatch = if p.stair_tri_count == 0 {
                                        t.text_dim
                                    } else {
                                        let [r, g, b, _] = nestcraft_core::stair::stair_rgba(sev);
                                        egui::Color32::from_rgb(r, g, b)
                                    };
                                    let resp = ui.horizontal(|ui| {
                                        color_swatch(ui, swatch);
                                        let is_sel = self.selected_set.contains(&p.instance_id);
                                        let lbl = if let Some(wa) = p.worst_angle_deg {
                                            format!("{} — {:.1}% (min {:.1}°)", p.name, p.stair_area_pct, wa)
                                        } else {
                                            format!("{} — clean", p.name)
                                        };
                                        ui.selectable_label(is_sel, lbl)
                                    });
                                    if resp.inner.clicked() {
                                        select_part = Some(p.instance_id);
                                    }
                                }
                            });
                    }
                }
            },
        );

        if close_now {
            self.toggle_stair_highlight();
        } else if config_changed {
            self.stair.config = self.stair.config.sanitized();
            self.refresh_stair_highlight();
        } else if let Some(iid) = select_part {
            self.select_instance(Some(iid));
            if self.stair.selected_only {
                self.refresh_stair_highlight();
            }
        }
    }

    pub(crate) fn draw_sla_analysis_panel(&mut self, ui: &mut egui::Ui, t: &Tokens) {
        if self.active_studio != nestcraft_core::studio::ProcessStudio::Sla || !self.sla_analysis.open {
            return;
        }
        let mut close_now = false;
        let mut config_changed = false;
        let mut overlay_changed = false;
        let mut re_run_now = false;
        let mut select_part: Option<nestcraft_core::model::InstanceId> = None;

        show_edge_panel(
            ui,
            Surface::Panel,
            "sla_analysis_panel",
            Edge::Right,
            t.panel,
            |p, f| (p.default_size(305.0).size_range(260.0..=440.0).resizable(true), f),
            |ui| {
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("SLA Printability Analysis").strong().color(t.text));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if button(ui, "×", Button::Small).clicked() {
                            close_now = true;
                        }
                        if button(ui, "Refresh", Button::Small)
                            .backing_on_hover_text("Re-run SLA cavity, overhang, and shadow analysis")
                            .clicked()
                        {
                            re_run_now = true;
                        }
                    });
                });
                ui.separator();

                row(ui, "Overhang Angle", |ui| {
                    config_changed |= ui
                        .add(
                            egui::Slider::new(&mut self.sla_analysis.config.overhang_angle_deg, 15.0..=80.0)
                                .step_by(1.0)
                                .suffix("°"),
                        )
                        .backing_on_hover_text("Downward faces shallower than this angle from horizontal (default 60°)")
                        .changed();
                });
                row(ui, "Min Cavity Vol", |ui| {
                    config_changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.sla_analysis.config.min_cavity_volume_mm3)
                                .range(0.5..=10_000.0)
                                .speed(1.0)
                                .suffix(" mm³"),
                        )
                        .changed();
                });
                row(ui, "Shadow Grid", |ui| {
                    config_changed |= ui
                        .add(
                            egui::DragValue::new(&mut self.sla_analysis.config.shadow_grid_pitch_mm)
                                .range(0.5..=5.0)
                                .speed(0.25)
                                .suffix(" mm"),
                        )
                        .changed();
                });
                row(ui, "Support Fill", |ui| {
                    let mut pct = self.sla_analysis.config.support_fill_fraction * 100.0;
                    if ui
                        .add(
                            egui::DragValue::new(&mut pct)
                                .range(2.0..=80.0)
                                .speed(1.0)
                                .suffix("%"),
                        )
                        .changed()
                    {
                        self.sla_analysis.config.support_fill_fraction = pct / 100.0;
                        config_changed = true;
                    }
                });

                ui.separator();
                if checkbox_row(
                    ui,
                    "sla_ov_cavities",
                    "Highlight Sealed Cavities (Cyan)",
                    self.sla_analysis.show_cavities,
                ) {
                    self.sla_analysis.show_cavities = !self.sla_analysis.show_cavities;
                    overlay_changed = true;
                }
                if checkbox_row(
                    ui,
                    "sla_ov_overhangs",
                    "Highlight Overhangs (Amber / Crimson)",
                    self.sla_analysis.show_overhangs,
                ) {
                    self.sla_analysis.show_overhangs = !self.sla_analysis.show_overhangs;
                    overlay_changed = true;
                }
                if checkbox_row(
                    ui,
                    "sla_ov_shadow",
                    "Show Support Shadow Footprint",
                    self.sla_analysis.show_shadow,
                ) {
                    self.sla_analysis.show_shadow = !self.sla_analysis.show_shadow;
                    overlay_changed = true;
                }

                ui.separator();
                if let Some(rep) = &self.sla_analysis.report {
                    let s = rep.summary;
                    value_row(
                        ui,
                        "Sealed Cavities",
                        &format!("{} ({:.2} cm³)", s.total_cavities, s.total_cavity_volume_cm3),
                    );
                    value_row(
                        ui,
                        "External Overhangs",
                        &format!(
                            "{} part(s) · {:.1} cm²",
                            s.external_overhang_part_count, s.total_external_overhang_area_cm2
                        ),
                    );
                    value_row(
                        ui,
                        "Inside Overhangs",
                        &format!(
                            "{} part(s) · {:.1} cm²",
                            s.inside_overhang_part_count, s.total_inside_overhang_area_cm2
                        ),
                    );
                    value_row(
                        ui,
                        "Support Shadow",
                        &format!(
                            "{:.1} cm² (~{:.1} cm³)",
                            s.total_shadow_area_cm2, s.total_support_volume_cm3
                        ),
                    );

                    ui.separator();
                    if rep.parts.is_empty() {
                        status_line(ui, "No visible parts on the build plate.", StatusTone::Dim);
                    } else {
                        egui::ScrollArea::vertical()
                            .id_salt("sla_parts_scroll")
                            .show(ui, |ui| {
                                for p in &rep.parts {
                                    let is_sel = self.selected_set.contains(&p.instance_id);
                                    let swatch = if p.cavity_count > 0 {
                                        egui::Color32::from_rgb(32, 210, 245)
                                    } else if p.inside_overhang_tris > 0 {
                                        egui::Color32::from_rgb(232, 32, 128)
                                    } else if p.external_overhang_tris > 0 {
                                        egui::Color32::from_rgb(255, 160, 35)
                                    } else {
                                        t.text_dim
                                    };
                                    let resp = ui.horizontal(|ui| {
                                        color_swatch(ui, swatch);
                                        let detail = if !p.has_any_issue() {
                                            format!("{} — clean", p.name)
                                        } else {
                                            format!(
                                                "{} — cav:{} in:{} sh:{:.1}cm²",
                                                p.name,
                                                p.cavity_count,
                                                p.inside_overhang_tris,
                                                p.shadow.total_shadow_area_mm2 / 100.0
                                            )
                                        };
                                        ui.selectable_label(is_sel, detail)
                                    });
                                    if resp.inner.clicked() {
                                        select_part = Some(p.instance_id);
                                    }
                                }
                            });
                    }
                } else {
                    status_line(ui, "Import parts to run SLA printability analysis.", StatusTone::Dim);
                }
            },
        );

        if close_now {
            self.sla_analysis.open = false;
        } else if re_run_now {
            self.start_sla_analysis(false);
        } else if config_changed {
            self.sla_analysis.config = self.sla_analysis.config.sanitized();
            self.mark_sla_dirty();
        } else if overlay_changed {
            self.rebuild_analysis_overlay();
        }
        if let Some(iid) = select_part {
            self.select_instance(Some(iid));
        }
    }
}
