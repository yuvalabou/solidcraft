//! Selected Part inspector section with cached world-bounds and volume metrics.

use std::collections::HashSet;
use std::hash::{Hash, Hasher};

use crate::app::NestCraftApp;
use nestcraft_core::model::{BuildJob, InstanceId, RotationConstraint};
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::BackingTooltipExt as _;
use solidcraft_ui_kit::{Button, Segments, StatusTone, button, checkbox_row, row, section, segmented, status_line, value_row};

#[derive(Clone, Default)]
struct CachedInspectorMetrics {
    fingerprint: u64,
    selected_count: usize,
    total_vol_cm3: f64,
    dims: Option<[f32; 3]>,
    min_z: f32,
    max_z: f32,
    vol_cm3: f64,
    area_cm2: f64,
    above_floor: bool,
    in_nbz: bool,
}

impl CachedInspectorMetrics {
    fn sync(&mut self, job: &BuildJob, sel_id: InstanceId, selected_set: &HashSet<InstanceId>) {
        let fp = compute_inspector_fingerprint(job, sel_id, selected_set);
        if fp == self.fingerprint && self.selected_count == selected_set.len() {
            return;
        }
        self.fingerprint = fp;
        self.selected_count = selected_set.len();
        self.total_vol_cm3 = if selected_set.len() > 1 {
            job.instances
                .iter()
                .filter(|i| selected_set.contains(&i.id))
                .filter_map(|i| job.part(i.part_id).map(|p| p.mesh.volume_mm3))
                .sum::<f64>()
                / 1000.0
        } else {
            0.0
        };
        self.above_floor = job.is_instance_above_floor(sel_id);
        self.in_nbz = job.is_instance_in_no_build_zone(sel_id);

        if let Some(inst) = job.instances.iter().find(|i| i.id == sel_id)
            && let Some(p) = job.part(inst.part_id)
        {
            let wb = inst.mesh_world_bounds(&p.mesh);
            self.dims = Some([
                wb[1][0] - wb[0][0],
                wb[1][1] - wb[0][1],
                wb[1][2] - wb[0][2],
            ]);
            self.min_z = wb[0][2];
            self.max_z = wb[1][2];
            self.vol_cm3 = p.mesh.volume_mm3 / 1000.0;
            self.area_cm2 = p.mesh.surface_area_mm2 / 100.0;
        } else {
            self.dims = None;
        }
    }
}

fn compute_inspector_fingerprint(
    job: &BuildJob,
    sel_id: InstanceId,
    selected_set: &HashSet<InstanceId>,
) -> u64 {
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    sel_id.0.hash(&mut hasher);
    selected_set.len().hash(&mut hasher);
    if selected_set.len() > 1 {
        let mut sel_xor = 0u64;
        for id in selected_set {
            sel_xor ^= u64::from(id.0).wrapping_mul(0x9e37_79b9_7f4a_7c15);
        }
        sel_xor.hash(&mut hasher);
    }
    if let Some(inst) = job.instances.iter().find(|i| i.id == sel_id) {
        inst.part_id.0.hash(&mut hasher);
        for v in inst.translation() {
            v.to_bits().hash(&mut hasher);
        }
        for v in inst.euler_deg() {
            v.to_bits().hash(&mut hasher);
        }
        if let Some(p) = job.part(inst.part_id) {
            p.mesh.indices.len().hash(&mut hasher);
            p.mesh.volume_mm3.to_bits().hash(&mut hasher);
            p.mesh.surface_area_mm2.to_bits().hash(&mut hasher);
        }
    }
    if let Some(zone) = &job.no_build_zone {
        true.hash(&mut hasher);
        zone.enabled.hash(&mut hasher);
        zone.clearance_mm.to_bits().hash(&mut hasher);
        for v in zone.position {
            v.to_bits().hash(&mut hasher);
        }
        for v in zone.rotation_deg {
            v.to_bits().hash(&mut hasher);
        }
        zone.mesh.indices.len().hash(&mut hasher);
        zone.mesh.volume_mm3.to_bits().hash(&mut hasher);
    } else {
        false.hash(&mut hasher);
    }
    hasher.finish()
}

impl NestCraftApp {
    pub(crate) fn draw_selected_part_section(&mut self, ui: &mut egui::Ui, t: &Tokens) {
        ui.spacing_mut().item_spacing = egui::vec2(t.space_6, t.space_6);
        section(ui, "inst_sec", "Selected Part", true, |ui| {
            let Some(sel_id) = self.selected else {
                status_line(ui, "Select a part in the 3D view or Parts Browser.", StatusTone::Dim);
                return;
            };

            let cache_id = egui::Id::unique("sls_inspector_metrics_cache");
            let mut metrics = ui
                .ctx()
                .data_mut(|d| std::mem::take(d.get_temp_mut_or_default::<CachedInspectorMetrics>(cache_id)));
            metrics.sync(&self.job, sel_id, &self.selected_set);

            if metrics.selected_count > 1 {
                status_line(
                    ui,
                    &format!("{} selected ({:.2} cm³ total)", metrics.selected_count, metrics.total_vol_cm3),
                    StatusTone::Dim,
                );
            }

            let above_floor = metrics.above_floor;
            let in_nbz = metrics.in_nbz;

            if let Some(dims) = metrics.dims {
                value_row(
                    ui,
                    "Dimensions",
                    &format!("{:.1} × {:.1} × {:.1} mm", dims[0], dims[1], dims[2]),
                )
                .backing_on_hover_text("World-space bounding box size (X × Y × Z)");
                value_row(ui, "Volume", &format!("{:.2} cm³", metrics.vol_cm3))
                    .backing_on_hover_text("Part mesh volume in cubic centimetres");
                value_row(ui, "Surface Area", &format!("{:.2} cm²", metrics.area_cm2))
                    .backing_on_hover_text("Part mesh surface area in square centimetres");
                value_row(ui, "Z Span", &format!("{:.2} .. {:.2} mm", metrics.min_z, metrics.max_z))
                    .backing_on_hover_text("Lowest to highest Z coordinate (Z = 0 is the floor)");
                ui.add_space(t.space_4);
            }

            ui.ctx()
                .data_mut(|d| *d.get_temp_mut_or_default::<CachedInspectorMetrics>(cache_id) = metrics);

            let current_euler = self
                .job
                .instances
                .iter()
                .find(|i| i.id == sel_id)
                .map(|i| i.euler_deg());

            let mut drop_floor = false;
            let mut clamp_floor = false;
            let mut center_xy = false;
            let mut rot_step: Option<usize> = None;

            let part_color_opt = self
                .job
                .instances
                .iter()
                .find(|i| i.id == sel_id)
                .and_then(|i| i.color);
            let mut color_action: Option<Option<[u8; 3]>> = None;
            row(ui, "Color", |ui| {
                ui.horizontal(|ui| {
                    let mut rgb = part_color_opt.unwrap_or([t.text.r(), t.text.g(), t.text.b()]);
                    if ui.color_edit_button_srgb(&mut rgb).changed() {
                        color_action = Some(Some(rgb));
                    }
                    if part_color_opt.is_some()
                        && button(ui, "Reset", Button::Small)
                            .backing_on_hover_text("Reset part color to theme default")
                            .clicked()
                    {
                        color_action = Some(None);
                    }
                });
            });
            if let Some(new_color) = color_action {
                self.set_selected_color(new_color);
            }

            let mut applied_euler = None;
            let mut inspector_dirty = false;
            if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == sel_id) {
                let mut pos = inst.translation();
                let mut changed = false;
                row(ui, "Position", |ui| {
                    ui.horizontal(|ui| {
                        changed |= ui
                            .add(egui::DragValue::new(&mut pos[0]).speed(0.5).prefix("X "))
                            .changed();
                        changed |= ui
                            .add(egui::DragValue::new(&mut pos[1]).speed(0.5).prefix("Y "))
                            .changed();
                        changed |= ui
                            .add(egui::DragValue::new(&mut pos[2]).speed(0.5).prefix("Z "))
                            .changed();
                    });
                });

                row(ui, "Quick Place", |ui| {
                    ui.horizontal(|ui| {
                        if button(ui, "Drop Z=0", Button::Small)
                            .backing_on_hover_text("Align lowest vertex to build floor (Z = 0)")
                            .clicked()
                        {
                            drop_floor = true;
                        }
                        if button(ui, "Center XY", Button::Small)
                            .backing_on_hover_text("Center instance horizontally in chamber")
                            .clicked()
                        {
                            center_xy = true;
                        }
                    });
                });

                let euler = self
                    .euler_edit
                    .entry(sel_id)
                    .or_insert_with(|| current_euler.unwrap_or([0.0, 0.0, 0.0]));
                let mut rot_changed = false;
                row(ui, "Rotation", |ui| {
                    ui.horizontal(|ui| {
                        rot_changed |= ui
                            .add(egui::DragValue::new(&mut euler[0]).speed(1.0).suffix("°"))
                            .changed();
                        rot_changed |= ui
                            .add(egui::DragValue::new(&mut euler[1]).speed(1.0).suffix("°"))
                            .changed();
                        rot_changed |= ui
                            .add(egui::DragValue::new(&mut euler[2]).speed(1.0).suffix("°"))
                            .changed();
                    });
                });

                row(ui, "Step +90°", |ui| {
                    ui.horizontal(|ui| {
                        if button(ui, "+90° X", Button::Small).clicked() {
                            rot_step = Some(0);
                        }
                        if button(ui, "+90° Y", Button::Small).clicked() {
                            rot_step = Some(1);
                        }
                        if button(ui, "+90° Z", Button::Small).clicked() {
                            rot_step = Some(2);
                        }
                    });
                });

                if rot_changed {
                    applied_euler = Some(*euler);
                    clamp_floor = true;
                    changed = true;
                } else if changed {
                    inst.set_translation(pos);
                }

                let mut orient_idx = match inst.constraint {
                    RotationConstraint::Free => 0,
                    RotationConstraint::ZOnly => 1,
                    RotationConstraint::Fixed => 2,
                };
                let orient_changed = row(ui, "Orientation", |ui| {
                    ui.push_id("orient_seg", |ui| {
                        segmented(
                            ui,
                            &mut orient_idx,
                            &["Free", "Z-Only", "Fixed"],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    })
                    .inner
                });
                if orient_changed {
                    inst.constraint = match orient_idx {
                        1 => RotationConstraint::ZOnly,
                        2 => RotationConstraint::Fixed,
                        _ => RotationConstraint::Free,
                    };
                }

                if checkbox_row(ui, "lock_inst", "Lock Placement", inst.locked) {
                    inst.locked = !inst.locked;
                }

                status_line(
                    ui,
                    if !above_floor {
                        "Below Z = 0 floor!"
                    } else if in_nbz {
                        "Intersects No-Build Zone!"
                    } else {
                        "On or above Z = 0 floor"
                    },
                    if above_floor && !in_nbz {
                        StatusTone::Dim
                    } else {
                        StatusTone::Error
                    },
                );

                inspector_dirty = changed;
            }

            if let Some(new_euler) = applied_euler {
                inspector_dirty |= self.job.set_instance_euler_around_center(sel_id, new_euler);
            }
            if drop_floor {
                inspector_dirty |= self.job.drop_instance_to_floor(sel_id);
            }
            if clamp_floor {
                inspector_dirty |= self.job.clamp_instance_above_floor(sel_id);
            }
            if center_xy {
                inspector_dirty |= self.job.center_instance_xy(sel_id);
            }
            if inspector_dirty {
                self.mark_dirty();
            }
            if let Some(axis) = rot_step {
                self.rotate_selected_90(axis);
            }
        });
    }
}
