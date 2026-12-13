//! Selected Part inspector section with cached world-bounds and volume metrics.

use std::collections::HashSet;
use std::hash::{Hash, Hasher};

use crate::app::NestCraftApp;
use nestcraft_core::model::{
    BuildJob, InstanceId, PartId, RotationConstraint, ThreadedInsertSpec,
};
use nestcraft_core::report::{compute_part_addon_items_with_context, format_money_1dp};
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::BackingTooltipExt as _;
use solidcraft_ui_kit::{Button, Segments, StatusTone, button, checkbox_row, row, section, status_line, value_row};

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
    super::hash_no_build_zone(job, &mut hasher);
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
                    let mut rgb = part_color_opt.unwrap_or(crate::viewport::DEFAULT_PART_RGB);
                    if solidcraft_ui_kit::color_field(ui, &mut rgb).changed() {
                        color_action = Some(Some(rgb));
                    }
                    if part_color_opt.is_some()
                        && button(ui, "Reset", Button::Small)
                            .backing_on_hover_text("Reset part color to default")
                            .clicked()
                    {
                        color_action = Some(None);
                    }
                });
            });
            if let Some(new_color) = color_action {
                let dragging = ui.ctx().input(|i| i.pointer.any_down());
                if !dragging || !self.color_picker.undo_pushed {
                    self.set_selected_color(new_color);
                    if dragging {
                        self.color_picker.undo_pushed = true;
                    }
                } else {
                    for id in self.selected_set.iter().copied() {
                        if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == id) {
                            inst.color = new_color;
                        }
                    }
                    self.mark_dirty();
                }
            } else if !ui.ctx().input(|i| i.pointer.any_down()) && !self.color_picker.open {
                self.color_picker.undo_pushed = false;
            }

            let mut rot_world_delta: Option<(usize, f32, bool)> = None;
            let mut inspector_dirty = false;
            if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == sel_id) {
                let locked = inst.locked;
                let mut pos = inst.translation();
                let mut changed = false;
                ui.add_enabled_ui(!locked, |ui| {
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
                });

                let euler = self
                    .euler_edit
                    .entry(sel_id)
                    .or_insert_with(|| current_euler.unwrap_or([0.0, 0.0, 0.0]));
                ui.add_enabled_ui(!locked, |ui| {
                    row(ui, "Rotation", |ui| {
                        ui.horizontal(|ui| {
                            for axis in 0..3 {
                                let prev = euler[axis];
                                let r = ui.add(
                                    egui::DragValue::new(&mut euler[axis])
                                        .speed(1.0)
                                        .suffix("°"),
                                );
                                if r.changed() {
                                    let delta = euler[axis] - prev;
                                    if delta.abs() > 1e-4 {
                                        rot_world_delta =
                                            Some((axis, delta, !r.dragged() || r.drag_started()));
                                    }
                                }
                            }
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
                });

                if !locked && changed {
                    inst.set_translation(pos);
                }

                row(ui, "Orientation", |ui| {
                    ui.push_id("orient_seg", |ui| {
                        crate::ui_modals::segmented_enum(
                            ui,
                            &mut inst.constraint,
                            &[
                                (RotationConstraint::Free, "Free"),
                                (RotationConstraint::ZOnly, "Z-Only"),
                                (RotationConstraint::Fixed, "Fixed"),
                            ],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    })
                    .inner
                });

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

            if let Some((axis, delta_deg, push_undo)) = rot_world_delta {
                self.rotate_selected_by_world(axis, delta_deg, push_undo);
            }
            if drop_floor {
                inspector_dirty |= self.job.drop_instance_to_floor(sel_id);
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

            // Per-part post-processing, threaded inserts, and shop notes.
            let selected_part_id = self
                .job
                .instances
                .iter()
                .find(|i| i.id == sel_id)
                .map(|i| i.part_id);
            if let Some(part_id) = selected_part_id {
                let target_inst_ids = self.ordered_selected_ids();
                let cur = self.quoting_config.currency_code.clone();
                let cfg_snapshot = self.quoting_config.clone();
                let mut edits: Vec<PostProcessEdit> = Vec::new();

                ui.add_space(t.space_6);
                ui.separator();
                egui::CollapsingHeader::new("Finishing & Hardware")
                    .id_salt("part_finishing_hardware_sec")
                    .default_open(false)
                    .show(ui, |ui| {
                        if target_inst_ids.len() > 1 {
                            status_line(
                                ui,
                                &format!("Applies to {} selected instances", target_inst_ids.len()),
                                StatusTone::Dim,
                            );
                        }
                        if let Some(proto) = self.job.part(part_id) {
                            let area_cm2 = proto.mesh.surface_area_mm2 / 100.0;
                            let eff_q = self
                                .job
                                .instances
                                .iter()
                                .find(|i| i.id == sel_id)
                                .and_then(|i| self.job.effective_instance_quoting(i))
                                .unwrap_or(&proto.quoting);
                            let mut q = eff_q.clone();

                            if checkbox_row(ui, "part_amt_blast", "AMT BLAST Vapor Smooth", q.amt_blast) {
                                edits.push(PostProcessEdit::SetAmtBlast(!q.amt_blast));
                            }
                            if checkbox_row(ui, "part_dye_dip", "Dye Dipping", q.dye_dipping) {
                                edits.push(PostProcessEdit::SetDyeDipping(!q.dye_dipping));
                            }
                            if q.dye_dipping {
                                row(ui, "Dye Color", |ui| {
                                    if ui
                                        .add(
                                            egui::TextEdit::singleline(&mut q.dye_color)
                                                .hint_text("e.g. Black")
                                                .desired_width(130.0),
                                        )
                                        .changed()
                                    {
                                        edits.push(PostProcessEdit::SetDyeColor(q.dye_color.clone()));
                                    }
                                });
                            }

                            if checkbox_row(ui, "part_paint_uv", "Spray Paint / UV Coat", q.paint_coating) {
                                edits.push(PostProcessEdit::SetPaintCoating(!q.paint_coating));
                            }
                            if q.paint_coating {
                                row(ui, "Finish", |ui| {
                                    ui.horizontal_wrapped(|ui| {
                                        for finish in nestcraft_core::model::PaintFinish::ALL {
                                            let mut checked = q.paint_finishes.contains(&finish);
                                            if ui.checkbox(&mut checked, finish.label()).changed() {
                                                edits.push(PostProcessEdit::TogglePaintFinish(finish));
                                            }
                                        }
                                    });
                                });
                                ui.horizontal(|ui| {
                                    ui.label(egui::RichText::new("Paint Colors").small().color(t.text_dim));
                                    if button(ui, "+ Add Color", Button::Small).clicked() {
                                        edits.push(PostProcessEdit::AddPaintColor("Black".to_owned()));
                                    }
                                });
                                for (idx, color) in q.paint_colors.iter_mut().enumerate() {
                                    ui.horizontal(|ui| {
                                        if ui
                                            .add(
                                                egui::TextEdit::singleline(color)
                                                    .hint_text("e.g. Black, Red")
                                                    .desired_width(130.0),
                                            )
                                            .changed()
                                        {
                                            edits.push(PostProcessEdit::UpdatePaintColor {
                                                index: idx,
                                                color: color.clone(),
                                            });
                                        }
                                        if button(ui, "×", Button::Small).clicked() {
                                            edits.push(PostProcessEdit::RemovePaintColor(idx));
                                        }
                                    });
                                }
                                row(ui, "Paint Spec", |ui| {
                                    if ui
                                        .add(
                                            egui::TextEdit::singleline(&mut q.paint_spec)
                                                .hint_text("Optional note / RAL")
                                                .desired_width(130.0),
                                        )
                                        .changed()
                                    {
                                        edits.push(PostProcessEdit::SetPaintSpec(q.paint_spec.clone()));
                                    }
                                });
                            }

                            if checkbox_row(ui, "part_laser_marking", "Laser Marking", q.laser_marking) {
                                edits.push(PostProcessEdit::SetLaserMarking(!q.laser_marking));
                            }
                            if q.laser_marking {
                                row(ui, "Laser Spec", |ui| {
                                    if ui
                                        .add(
                                            egui::TextEdit::singleline(&mut q.laser_spec)
                                                .hint_text("e.g. Logo + S/N")
                                                .desired_width(130.0),
                                        )
                                        .changed()
                                    {
                                        edits.push(PostProcessEdit::SetLaserSpec(q.laser_spec.clone()));
                                    }
                                });
                            }

                            if checkbox_row(
                                ui,
                                "part_serviceability_tag",
                                "Serviceability Tag",
                                q.serviceability_tag,
                            ) {
                                edits.push(PostProcessEdit::SetServiceabilityTag(
                                    !q.serviceability_tag,
                                ));
                            }
                            if checkbox_row(ui, "part_inspections", "Inspections", q.inspections) {
                                edits.push(PostProcessEdit::SetInspections(!q.inspections));
                            }

                            ui.add_space(4.0);
                            ui.horizontal(|ui| {
                                ui.label(egui::RichText::new("Threaded Inserts").strong());
                                if button(ui, "+ Add", Button::Small).clicked() {
                                    let default_ins = cfg_snapshot
                                        .inserts
                                        .iter()
                                        .find(|i| i.enabled && i.id.eq_ignore_ascii_case("m3"))
                                        .or_else(|| cfg_snapshot.inserts.iter().find(|i| i.enabled))
                                        .map(|i| ThreadedInsertSpec {
                                            thread: i.thread.clone(),
                                            qty_per_part: 2,
                                            unit_hw_cost: i.unit_hw_cost,
                                            unit_labor_cost: i.unit_labor_cost,
                                            use_db_pricing: true,
                                        })
                                        .unwrap_or_else(|| ThreadedInsertSpec::from_catalog("m3", 2));
                                    edits.push(PostProcessEdit::AddInsert(default_ins));
                                }
                            });

                            for (idx, ins) in q.inserts.iter_mut().enumerate() {
                                let mut ins_changed = false;
                                ui.horizontal(|ui| {
                                    egui::ComboBox::from_id_salt(("part_ins_thread", part_id.0, idx))
                                        .selected_text(&ins.thread)
                                        .width(96.0)
                                        .show_ui(ui, |ui| {
                                            for entry in cfg_snapshot.inserts.iter().filter(|i| i.enabled) {
                                                if ui
                                                    .selectable_label(ins.thread == entry.thread, &entry.name)
                                                    .clicked()
                                                {
                                                    ins.thread = entry.thread.clone();
                                                    ins.unit_hw_cost = entry.unit_hw_cost;
                                                    ins.unit_labor_cost = entry.unit_labor_cost;
                                                    ins.use_db_pricing = true;
                                                    ins_changed = true;
                                                }
                                            }
                                        });
                                    if ui
                                        .add(
                                            egui::DragValue::new(&mut ins.qty_per_part)
                                                .speed(0.2)
                                                .range(0..=500)
                                                .prefix("×"),
                                        )
                                        .changed()
                                    {
                                        ins_changed = true;
                                    }
                                    if button(ui, "✕", Button::Small).clicked() {
                                        edits.push(PostProcessEdit::RemoveInsert(idx));
                                    }
                                });
                                if ins_changed {
                                    edits.push(PostProcessEdit::UpdateInsert {
                                        index: idx,
                                        spec: ins.clone(),
                                    });
                                }
                            }

                            ui.add_space(4.0);
                            row(ui, "Shop Notes", |ui| {
                                if ui
                                    .add(
                                        egui::TextEdit::singleline(&mut q.shop_notes)
                                            .hint_text("Printed on Cleaning Sheet")
                                            .desired_width(130.0),
                                    )
                                    .changed()
                                {
                                    edits.push(PostProcessEdit::SetShopNotes(q.shop_notes.clone()));
                                }
                            });

                            let vol_cm3 = proto.mesh.volume_mm3 / 1000.0;
                            let b = proto.mesh.bounds;
                            let size_mm = [
                                (b[1][0] - b[0][0]).max(0.0),
                                (b[1][1] - b[0][1]).max(0.0),
                                (b[1][2] - b[0][2]).max(0.0),
                            ];
                            let build_qty = self
                                .job
                                .instances
                                .iter()
                                .filter(|i| self.job.is_instance_visible(i))
                                .count()
                                .max(1);
                            let part_qty = self
                                .job
                                .instances
                                .iter()
                                .filter(|i| {
                                    self.job.is_instance_visible(i)
                                        && i.part_id == part_id
                                        && self.job.effective_instance_quoting(i) == Some(eff_q)
                                })
                                .count()
                                .max(1);
                            let addon_items = compute_part_addon_items_with_context(
                                area_cm2,
                                vol_cm3,
                                size_mm,
                                part_qty,
                                build_qty,
                                eff_q,
                                &cfg_snapshot,
                            );
                            let total_addon: f64 =
                                addon_items.iter().map(|(_, cost, _)| *cost).sum();
                            if total_addon > 0.005 {
                                value_row(
                                    ui,
                                    "Add-on / Part",
                                    &format!("+{} {cur}", format_money_1dp(total_addon)),
                                );
                            }
                        }
                    });

                if !edits.is_empty() {
                    for edit in &edits {
                        self.apply_post_process_to_selected(edit);
                    }
                    if self.report_dialog_open {
                        self.regenerate_report_preview();
                    }
                }
            }
        });
    }

    /// Collect all unique `PartId`s for the currently selected instances.
    #[cfg(test)]
    pub(crate) fn selected_part_ids(&self) -> Vec<PartId> {
        let mut ids = Vec::new();
        for inst in &self.job.instances {
            if self.selected_set.contains(&inst.id) && !ids.contains(&inst.part_id) {
                ids.push(inst.part_id);
            }
        }
        if ids.is_empty()
            && let Some(sel_id) = self.selected
            && let Some(inst) = self.job.instances.iter().find(|i| i.id == sel_id)
        {
            ids.push(inst.part_id);
        }
        ids
    }

    /// Apply a single post-processing / hardware edit individually to every selected instance.
    pub(crate) fn apply_post_process_to_selected(&mut self, edit: &PostProcessEdit) {
        let target_ids = self.ordered_selected_ids();
        let proto_quotings: std::collections::HashMap<PartId, nestcraft_core::model::PartQuotingParams> =
            self.job
                .parts
                .iter()
                .map(|p| (p.id, p.quoting.clone()))
                .collect();
        for inst in &mut self.job.instances {
            if !target_ids.contains(&inst.id) {
                continue;
            }
            let seed = proto_quotings.get(&inst.part_id).cloned().unwrap_or_default();
            let q = inst.quoting.get_or_insert(seed);
            match edit {
                PostProcessEdit::SetAmtBlast(v) => q.amt_blast = *v,
                PostProcessEdit::SetDyeDipping(v) => {
                    q.dye_dipping = *v;
                    if q.dye_dipping && q.dye_color.trim().is_empty() {
                        q.dye_color = "Black".to_owned();
                    }
                }
                PostProcessEdit::SetDyeColor(c) => q.dye_color.clone_from(c),
                PostProcessEdit::SetPaintCoating(v) => q.paint_coating = *v,
                PostProcessEdit::TogglePaintFinish(finish) => {
                    if let Some(pos) = q.paint_finishes.iter().position(|f| f == finish) {
                        q.paint_finishes.remove(pos);
                    } else {
                        q.paint_finishes.push(*finish);
                    }
                }
                PostProcessEdit::AddPaintColor(color) => q.paint_colors.push(color.clone()),
                PostProcessEdit::UpdatePaintColor { index, color } => {
                    if let Some(existing) = q.paint_colors.get_mut(*index) {
                        existing.clone_from(color);
                    }
                }
                PostProcessEdit::RemovePaintColor(index) => {
                    if *index < q.paint_colors.len() {
                        q.paint_colors.remove(*index);
                    }
                }
                PostProcessEdit::SetPaintSpec(s) => q.paint_spec.clone_from(s),
                PostProcessEdit::SetLaserMarking(v) => q.laser_marking = *v,
                PostProcessEdit::SetLaserSpec(s) => q.laser_spec.clone_from(s),
                PostProcessEdit::SetServiceabilityTag(v) => q.serviceability_tag = *v,
                PostProcessEdit::SetInspections(v) => q.inspections = *v,
                PostProcessEdit::AddInsert(spec) => q.inserts.push(spec.clone()),
                PostProcessEdit::UpdateInsert { index, spec } => {
                    if let Some(existing) = q.inserts.get_mut(*index) {
                        *existing = spec.clone();
                    }
                }
                PostProcessEdit::RemoveInsert(index) => {
                    if *index < q.inserts.len() {
                        q.inserts.remove(*index);
                    }
                }
                PostProcessEdit::SetShopNotes(notes) => q.shop_notes.clone_from(notes),
            }
        }
    }
}

/// An individual post-processing or hardware edit to apply to all selected parts.
#[derive(Debug, Clone)]
pub(crate) enum PostProcessEdit {
    SetAmtBlast(bool),
    SetDyeDipping(bool),
    SetDyeColor(String),
    SetPaintCoating(bool),
    TogglePaintFinish(nestcraft_core::model::PaintFinish),
    AddPaintColor(String),
    UpdatePaintColor {
        index: usize,
        color: String,
    },
    RemovePaintColor(usize),
    SetPaintSpec(String),
    SetLaserMarking(bool),
    SetLaserSpec(String),
    SetServiceabilityTag(bool),
    SetInspections(bool),
    AddInsert(ThreadedInsertSpec),
    UpdateInsert {
        index: usize,
        spec: ThreadedInsertSpec,
    },
    RemoveInsert(usize),
    SetShopNotes(String),
}
