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
        self.above_floor = selected_set.iter().all(|&id| job.is_instance_above_floor(id));
        self.in_nbz = selected_set.iter().any(|&id| job.is_instance_in_no_build_zone(id));

        let mut lo = [f32::INFINITY; 3];
        let mut hi = [f32::NEG_INFINITY; 3];
        let mut vol_mm3 = 0.0_f64;
        let mut area_mm2 = 0.0_f64;
        let mut any = false;
        let target_ids: Vec<InstanceId> = if selected_set.len() > 1 {
            selected_set.iter().copied().collect()
        } else {
            vec![sel_id]
        };
        for id in target_ids {
            if let Some(inst) = job.instances.iter().find(|i| i.id == id)
                && let Some(p) = job.part(inst.part_id)
            {
                let wb = inst.mesh_world_bounds(&p.mesh);
                for k in 0..3 {
                    lo[k] = lo[k].min(wb[0][k]);
                    hi[k] = hi[k].max(wb[1][k]);
                }
                vol_mm3 += p.mesh.volume_mm3;
                area_mm2 += p.mesh.surface_area_mm2;
                any = true;
            }
        }
        if any {
            self.dims = Some([hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]]);
            self.min_z = lo[2];
            self.max_z = hi[2];
            self.vol_cm3 = vol_mm3 / 1000.0;
            self.area_cm2 = area_mm2 / 100.0;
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
    for inst in &job.instances {
        if inst.id == sel_id || selected_set.contains(&inst.id) {
            inst.id.0.hash(&mut hasher);
            inst.part_id.0.hash(&mut hasher);
            for v in inst.translation() {
                v.to_bits().hash(&mut hasher);
            }
            for v in inst.euler_deg() {
                v.to_bits().hash(&mut hasher);
            }
            if let Some(p) = job.part(inst.part_id) {
                std::sync::Arc::as_ptr(&p.mesh).hash(&mut hasher);
                p.mesh.indices.len().hash(&mut hasher);
                p.mesh.volume_mm3.to_bits().hash(&mut hasher);
                p.mesh.surface_area_mm2.to_bits().hash(&mut hasher);
            }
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

            if let Some((part_id, part_name)) = self
                .job
                .instance(sel_id)
                .and_then(|i| self.job.part(i.part_id).map(|p| (p.id, p.name.clone())))
            {
                let mut open_rename = false;
                let mut open_replace = false;
                row(ui, "Name", |ui| {
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if button(ui, "Replace...", Button::Small)
                            .backing_on_hover_text(
                                "Replace this part file in place (keeps transforms & settings)",
                            )
                            .clicked()
                        {
                            open_replace = true;
                        }
                        if button(ui, "Rename", Button::Small)
                            .backing_on_hover_text("Rename this part (F2)")
                            .clicked()
                        {
                            open_rename = true;
                        }
                        ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                            ui.add(
                                egui::Label::new(egui::RichText::new(&part_name).strong())
                                    .truncate(),
                            )
                            .backing_on_hover_text(&part_name);
                        });
                    });
                });
                if open_rename {
                    self.open_rename_part_dialog(part_id);
                }
                if open_replace {
                    self.open_replace_part_dialog(part_id, Some(sel_id));
                }
            }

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

            let mut pos_delta: Option<[f32; 3]> = None;
            let mut new_constraint: Option<RotationConstraint> = None;
            let mut new_locked: Option<bool> = None;
            if let Some(inst) = self.job.instances.iter().find(|i| i.id == sel_id) {
                let locked = inst.locked;
                let orig_pos = inst.translation();
                let mut pos = orig_pos;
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
                });
                if !locked && changed {
                    pos_delta = Some([
                        pos[0] - orig_pos[0],
                        pos[1] - orig_pos[1],
                        pos[2] - orig_pos[2],
                    ]);
                }

                let mut constraint = inst.constraint;
                let orient_changed = row(ui, "Orientation", |ui| {
                    ui.push_id("orient_seg", |ui| {
                        crate::ui_modals::segmented_enum(
                            ui,
                            &mut constraint,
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
                if orient_changed {
                    new_constraint = Some(constraint);
                }

                if checkbox_row(ui, "lock_inst", "Lock Placement", locked) {
                    new_locked = Some(!locked);
                }

                ui.horizontal(|ui| {
                    if button(ui, "Edit Mesh...", Button::Small).clicked() {
                        self.open_edit_mesh_dialog();
                    }
                    if button(ui, "Move Face...", Button::Small).clicked() {
                        self.open_move_face_dialog();
                    }
                });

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
            }

            let mut inspector_dirty = false;
            if let Some(delta) = pos_delta {
                let move_ids = self.effective_transform_ids();
                for inst in &mut self.job.instances {
                    if move_ids.contains(&inst.id) && !inst.locked {
                        let mut p = inst.translation();
                        p[0] += delta[0];
                        p[1] += delta[1];
                        p[2] += delta[2];
                        inst.set_translation(p);
                        inspector_dirty = true;
                    }
                }
            }
            if let Some(c) = new_constraint {
                for id in self.selected_set.iter().copied() {
                    if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == id) {
                        inst.constraint = c;
                    }
                }
                inspector_dirty = true;
            }
            if let Some(l) = new_locked {
                for id in self.selected_set.iter().copied() {
                    if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == id) {
                        inst.locked = l;
                    }
                }
                inspector_dirty = true;
            }
            if inspector_dirty {
                self.mark_dirty();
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

                            let caps = self.caps();
                            if caps.amt_blast
                                && checkbox_row(ui, "part_amt_blast", "AMT BLAST Vapor Smooth", q.amt_blast)
                            {
                                edits.push(PostProcessEdit::SetAmtBlast(!q.amt_blast));
                            }
                            if caps.dye_dipping {
                                if checkbox_row(ui, "part_dye_dip", "Dye Dipping", q.dye_dipping) {
                                    edits.push(PostProcessEdit::SetDyeDipping(!q.dye_dipping));
                                }
                                if q.dye_dipping {
                                    row(ui, "Dye Color", |ui| {
                                        ui.horizontal(|ui| {
                                            if ui
                                                .add(
                                                    egui::TextEdit::singleline(&mut q.dye_color)
                                                        .hint_text("e.g. Black, RAL 5015")
                                                        .desired_width(116.0),
                                                )
                                                .changed()
                                            {
                                                edits.push(PostProcessEdit::SetDyeColor(q.dye_color.clone()));
                                            }
                                            if let Some(rgb) = resolve_color_preview(&q.dye_color) {
                                                draw_inline_color_swatch(ui, rgb, t);
                                            }
                                        });
                                    });
                                }
                            }
                            if caps.sla_finishing {
                                if checkbox_row(ui, "part_sla_support_rem", "Support Removal", q.support_removal) {
                                    edits.push(PostProcessEdit::SetSupportRemoval(!q.support_removal));
                                }
                                if checkbox_row(ui, "part_sla_wash_cure", "IPA Wash & UV Cure", q.wash_and_cure) {
                                    edits.push(PostProcessEdit::SetWashAndCure(!q.wash_and_cure));
                                }
                                if checkbox_row(ui, "part_sla_wet_sand", "Wet Sand / Polish", q.wet_sand_polish) {
                                    edits.push(PostProcessEdit::SetWetSandPolish(!q.wet_sand_polish));
                                }
                                if checkbox_row(ui, "part_sla_clear_coat", "Clear Coat", q.clear_coat) {
                                    edits.push(PostProcessEdit::SetClearCoat(!q.clear_coat));
                                }
                            }
                            if caps.sla_warning_pills {
                                ui.add_space(4.0);
                                ui.label(
                                    egui::RichText::new("Cleaning Sheet Warning Pills")
                                        .small()
                                        .strong()
                                        .color(t.warning),
                                );
                                ui.horizontal_wrapped(|ui| {
                                    let mut d = q.warn_delicate;
                                    if ui.checkbox(&mut d, "Delicate").changed() {
                                        edits.push(PostProcessEdit::SetWarnDelicate(d));
                                    }
                                    let mut dh = q.warn_drain_holes;
                                    if ui.checkbox(&mut dh, "Drain Holes").changed() {
                                        edits.push(PostProcessEdit::SetWarnDrainHoles(dh));
                                    }
                                    let mut isup = q.warn_internal_supports;
                                    if ui.checkbox(&mut isup, "Internal Supports").changed() {
                                        edits.push(PostProcessEdit::SetWarnInternalSupports(isup));
                                    }
                                    let mut hp = q.warn_hollow_part;
                                    if ui
                                        .checkbox(&mut hp, "Hollow Part")
                                        .on_hover_text("Warning pill only (no extra quoting fee)")
                                        .changed()
                                    {
                                        edits.push(PostProcessEdit::SetWarnHollowPart(hp));
                                    }
                                });
                            }

                            if checkbox_row(ui, "part_paint_uv", "Spray Paint / UV Coat", q.paint_coating) {
                                edits.push(PostProcessEdit::SetPaintCoating(!q.paint_coating));
                            }
                            if q.paint_coating {
                                ui.label(egui::RichText::new("Finish").small().color(t.text_dim));
                                ui.horizontal_wrapped(|ui| {
                                    for finish in nestcraft_core::model::PaintFinish::ALL {
                                        let mut checked = q.paint_finishes.contains(&finish);
                                        if ui.checkbox(&mut checked, finish.label()).changed() {
                                            edits.push(PostProcessEdit::TogglePaintFinish(finish));
                                        }
                                    }
                                });
                                ui.horizontal(|ui| {
                                    ui.label(egui::RichText::new("Paint Colors").small().color(t.text_dim));
                                    if button(ui, "+ Add Color", Button::Small).clicked() {
                                        edits.push(PostProcessEdit::AddPaintColor(String::new()));
                                    }
                                });
                                for (idx, color) in q.paint_colors.iter_mut().enumerate() {
                                    ui.push_id(("paint_color", part_id.0, idx), |ui| {
                                        ui.horizontal(|ui| {
                                            if ui
                                                .add(
                                                    egui::TextEdit::singleline(color)
                                                        .hint_text("e.g. Black, RAL 3020")
                                                        .desired_width(130.0),
                                                )
                                                .changed()
                                            {
                                                edits.push(PostProcessEdit::UpdatePaintColor {
                                                    index: idx,
                                                    color: color.clone(),
                                                });
                                            }
                                            if let Some(rgb) = resolve_color_preview(color) {
                                                draw_inline_color_swatch(ui, rgb, t);
                                            }
                                            if button(ui, "×", Button::Small).clicked() {
                                                edits.push(PostProcessEdit::RemovePaintColor(idx));
                                            }
                                        });
                                    });
                                }
                                row(ui, "Paint Spec", |ui| {
                                    ui.horizontal(|ui| {
                                        if ui
                                            .add(
                                                egui::TextEdit::singleline(&mut q.paint_spec)
                                                    .hint_text("Optional note / RAL")
                                                    .desired_width(116.0),
                                            )
                                            .changed()
                                        {
                                            edits.push(PostProcessEdit::SetPaintSpec(q.paint_spec.clone()));
                                        }
                                        if let Some(rgb) = resolve_color_preview(&q.paint_spec) {
                                            draw_inline_color_swatch(ui, rgb, t);
                                        }
                                    });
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
                            if q.inspections {
                                row(ui, "Dims to check", |ui| {
                                    let mut dims = q.inspection_dims.max(1);
                                    if ui
                                        .add(egui::DragValue::new(&mut dims).range(1..=1000))
                                        .changed()
                                    {
                                        edits.push(PostProcessEdit::SetInspectionDims(dims));
                                    }
                                });
                            }
                            if checkbox_row(
                                ui,
                                "part_cut_and_glued",
                                "Cut & Glued",
                                q.cut_and_glued,
                            ) {
                                edits.push(PostProcessEdit::SetCutAndGlued(!q.cut_and_glued));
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

                let detail_items: Vec<(u32, String)> = self
                    .job
                    .part(part_id)
                    .map(|p| {
                        p.detail_images
                            .iter()
                            .map(|d| (d.id, d.note.clone()))
                            .collect()
                    })
                    .unwrap_or_default();
                let mut capture_detail = false;
                let mut edit_detail: Option<u32> = None;
                let mut delete_detail: Option<u32> = None;
                ui.add_space(t.space_4);
                egui::CollapsingHeader::new(format!("Detail Images ({})", detail_items.len()))
                    .id_salt("part_detail_images_sec")
                    .default_open(!detail_items.is_empty())
                    .show(ui, |ui| {
                        if button(ui, "+ Capture Detail...", Button::Small)
                            .backing_on_hover_text(
                                "Drag a rectangle on screen to save a detail image & note under this part (PrintScreen / Ctrl+Shift+P)",
                            )
                            .clicked()
                        {
                            capture_detail = true;
                        }
                        for (did, note) in &detail_items {
                            ui.horizontal(|ui| {
                                if let Some(tex) = self.detail_thumbs.get(&(part_id, *did)) {
                                    ui.add(
                                        egui::Image::new(tex)
                                            .fit_to_exact_size(egui::vec2(28.0, 28.0)),
                                    );
                                }
                                let snippet = if note.trim().is_empty() {
                                    format!("Detail #{did}")
                                } else {
                                    format!("#{did}: {}", note.trim())
                                };
                                if ui
                                    .add(
                                        egui::Label::new(
                                            egui::RichText::new(snippet).size(t.font_small),
                                        )
                                        .truncate()
                                        .sense(egui::Sense::click()),
                                    )
                                    .backing_on_hover_text(if note.trim().is_empty() {
                                        "Click to view/edit note"
                                    } else {
                                        note.trim()
                                    })
                                    .clicked()
                                {
                                    edit_detail = Some(*did);
                                }
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        if button(ui, "×", Button::Small).clicked() {
                                            delete_detail = Some(*did);
                                        }
                                        if button(ui, "Edit", Button::Small).clicked() {
                                            edit_detail = Some(*did);
                                        }
                                    },
                                );
                            });
                        }
                    });
                if capture_detail {
                    self.start_detail_image_capture(part_id, false);
                } else if let Some(did) = edit_detail {
                    let ctx = ui.ctx().clone();
                    self.open_edit_detail_image_modal(&ctx, part_id, did, false);
                } else if let Some(did) = delete_detail {
                    self.push_undo();
                    if self.job.remove_part_detail_image(part_id, did) {
                        self.detail_thumbs.remove(&(part_id, did));
                        self.mark_dirty();
                        if self.report_preview.is_some() {
                            self.regenerate_report_preview();
                        }
                        self.status =
                            format!("Deleted detail image #{did} from part #{}", part_id.0);
                    } else {
                        self.undo_stack.pop();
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
                PostProcessEdit::SetInspectionDims(n) => q.inspection_dims = (*n).clamp(1, 1000),
                PostProcessEdit::SetCutAndGlued(v) => q.cut_and_glued = *v,
                PostProcessEdit::SetSupportRemoval(v) => q.support_removal = *v,
                PostProcessEdit::SetWashAndCure(v) => q.wash_and_cure = *v,
                PostProcessEdit::SetWetSandPolish(v) => q.wet_sand_polish = *v,
                PostProcessEdit::SetClearCoat(v) => q.clear_coat = *v,
                PostProcessEdit::SetWarnDelicate(v) => q.warn_delicate = *v,
                PostProcessEdit::SetWarnDrainHoles(v) => q.warn_drain_holes = *v,
                PostProcessEdit::SetWarnInternalSupports(v) => q.warn_internal_supports = *v,
                PostProcessEdit::SetWarnHollowPart(v) => q.warn_hollow_part = *v,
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
    SetInspectionDims(u32),
    SetCutAndGlued(bool),
    SetSupportRemoval(bool),
    SetWashAndCure(bool),
    SetWetSandPolish(bool),
    SetClearCoat(bool),
    SetWarnDelicate(bool),
    SetWarnDrainHoles(bool),
    SetWarnInternalSupports(bool),
    SetWarnHollowPart(bool),
    AddInsert(ThreadedInsertSpec),
    UpdateInsert {
        index: usize,
        spec: ThreadedInsertSpec,
    },
    RemoveInsert(usize),
    SetShopNotes(String),
}

fn draw_inline_color_swatch(ui: &mut egui::Ui, rgb: [u8; 3], t: &Tokens) {
    let size = egui::vec2(18.0, 18.0);
    let (rect, resp) = ui.allocate_exact_size(size, egui::Sense::hover());
    let fill = egui::Color32::from_rgb(rgb[0], rgb[1], rgb[2]);
    ui.painter().rect(
        rect,
        t.radius_sm,
        fill,
        egui::Stroke::new(1.0, t.border),
        egui::StrokeKind::Inside,
    );
    resp.backing_on_hover_text(format!("#{:02X}{:02X}{:02X}", rgb[0], rgb[1], rgb[2]));
}

/// Resolve a RAL Classic code (e.g. `"RAL 9005"`, `"ral5015"`, `"3020"`), hex code
/// (`"#1e40af"`), or plain-English color name (`"black"`, `"forest green"`, `"navy"`)
/// into an sRGB triplet. Returns `None` when unrecognized so no swatch is shown.
pub(crate) fn resolve_color_preview(input: &str) -> Option<[u8; 3]> {
    let trimmed = input.trim();
    if trimmed.is_empty() {
        return None;
    }
    // 1. Hex (#RGB or #RRGGBB) anywhere in the text
    for token in trimmed.split_whitespace() {
        let token = token.trim_matches(|c: char| matches!(c, ',' | ';' | '(' | ')' | '.'));
        if let Some(hex) = token.strip_prefix('#') {
            if hex.len() == 6 && hex.bytes().all(|b| b.is_ascii_hexdigit()) {
                let r = u8::from_str_radix(&hex[0..2], 16).ok()?;
                let g = u8::from_str_radix(&hex[2..4], 16).ok()?;
                let b = u8::from_str_radix(&hex[4..6], 16).ok()?;
                return Some([r, g, b]);
            }
            if hex.len() == 3 && hex.bytes().all(|b| b.is_ascii_hexdigit()) {
                let r = u8::from_str_radix(&hex[0..1], 16).ok()?;
                let g = u8::from_str_radix(&hex[1..2], 16).ok()?;
                let b = u8::from_str_radix(&hex[2..3], 16).ok()?;
                return Some([r * 17, g * 17, b * 17]);
            }
        }
    }
    // 2. RAL Classic 4-digit code ("RAL 9005", "ral-5015", "ral5015", "Matte RAL 3020", or bare "9005")
    let lower = trimmed.to_ascii_lowercase();
    let tokens: Vec<&str> = lower
        .split(|c: char| c.is_ascii_whitespace() || matches!(c, ',' | ';' | '/' | '(' | ')'))
        .filter(|s| !s.is_empty())
        .collect();
    for (i, &tok) in tokens.iter().enumerate() {
        let candidate = if tok == "ral" {
            tokens.get(i + 1).copied()
        } else if let Some(rest) = tok.strip_prefix("ral") {
            Some(rest.trim_start_matches(['-', '_']))
        } else if tok.len() == 4 && tok.bytes().all(|b| b.is_ascii_digit()) {
            Some(tok)
        } else {
            None
        };
        if let Some(digits) = candidate
            && digits.len() == 4
            && digits.bytes().all(|b| b.is_ascii_digit())
            && let Ok(code) = digits.parse::<u16>()
            && let Some(rgb) = lookup_ral_classic(code)
        {
            return Some(rgb);
        }
    }
    // 3. Plain-English color names (normalized spaces/hyphens/underscores)
    let norm: String = lower
        .chars()
        .map(|c| if c == '-' || c == '_' { ' ' } else { c })
        .collect::<String>()
        .split_whitespace()
        .collect::<Vec<_>>()
        .join(" ");
    if let Some(rgb) = lookup_plain_color_name(&norm) {
        return Some(rgb);
    }
    // Retry after stripping common paint/finish modifiers (e.g. "Matte Grey", "Glossy Red", "UV Black").
    let stripped: String = norm
        .split_whitespace()
        .filter(|w| {
            !matches!(
                *w,
                "matte"
                    | "matt"
                    | "silk"
                    | "gloss"
                    | "glossy"
                    | "shiny"
                    | "satin"
                    | "semi"
                    | "uv"
                    | "spray"
                    | "paint"
                    | "coat"
                    | "coating"
                    | "finish"
            )
        })
        .collect::<Vec<_>>()
        .join(" ");
    if !stripped.is_empty() && stripped != norm {
        return lookup_plain_color_name(&stripped);
    }
    None
}

fn lookup_plain_color_name(name: &str) -> Option<[u8; 3]> {
    match name {
        "black" | "jet black" | "matte black" | "onyx" => Some([20, 20, 22]),
        "white" | "pure white" | "signal white" => Some([244, 244, 242]),
        "natural" | "raw" | "off white" | "cream" | "ivory" => Some([232, 227, 214]),
        "grey" | "gray" | "medium grey" | "medium gray" => Some([128, 132, 136]),
        "light grey" | "light gray" | "silver" => Some([192, 196, 200]),
        "dark grey" | "dark gray" | "charcoal" | "anthracite" | "graphite" => Some([64, 68, 72]),
        "red" | "signal red" | "bright red" => Some([204, 34, 34]),
        "dark red" | "crimson" | "maroon" | "burgundy" | "wine" => Some([128, 22, 32]),
        "light red" | "coral" | "salmon" => Some([235, 108, 96]),
        "orange" | "safety orange" | "signal orange" => Some([232, 106, 23]),
        "dark orange" | "burnt orange" | "rust" => Some([186, 74, 18]),
        "yellow" | "signal yellow" | "bright yellow" => Some([240, 198, 24]),
        "gold" | "golden" | "amber" | "ochre" | "mustard" => Some([214, 162, 32]),
        "green" | "signal green" => Some([38, 138, 62]),
        "dark green" | "forest green" | "hunter green" | "british racing green" => Some([22, 78, 44]),
        "light green" | "lime" | "lime green" | "neon green" => Some([116, 198, 56]),
        "olive" | "olive green" | "olive drab" | "army green" | "khaki" => Some([104, 114, 58]),
        "mint" | "mint green" | "sage" => Some([140, 206, 168]),
        "teal" | "petrol" | "blue green" => Some([18, 128, 128]),
        "cyan" | "aqua" | "turquoise" => Some([36, 184, 198]),
        "blue" | "signal blue" | "cobalt" | "cobalt blue" => Some([28, 96, 186]),
        "dark blue" | "navy" | "navy blue" | "midnight blue" => Some([22, 44, 92]),
        "royal blue" => Some([42, 82, 190]),
        "light blue" | "sky blue" | "baby blue" | "azure" => Some([96, 168, 228]),
        "indigo" => Some([64, 48, 148]),
        "purple" | "violet" => Some([118, 54, 164]),
        "dark purple" | "plum" | "eggplant" => Some([78, 30, 96]),
        "lavender" | "lilac" => Some([182, 148, 214]),
        "magenta" | "fuchsia" => Some([204, 38, 138]),
        "pink" | "hot pink" | "rose" => Some([232, 114, 164]),
        "light pink" => Some([244, 182, 202]),
        "brown" | "chocolate" | "mahogany" => Some([112, 66, 38]),
        "dark brown" | "espresso" => Some([68, 40, 24]),
        "tan" | "beige" | "sand" | "desert tan" | "coyote" | "fde" => Some([198, 174, 134]),
        "copper" | "bronze" => Some([176, 110, 66]),
        _ => None,
    }
}

/// Standard RAL Classic industrial color table (approximate sRGB).
fn lookup_ral_classic(code: u16) -> Option<[u8; 3]> {
    match code {
        // 1xxx Yellows & Beiges
        1000 => Some([205, 186, 136]),
        1001 => Some([208, 176, 132]),
        1002 => Some([210, 170, 109]),
        1003 => Some([249, 168, 0]),
        1004 => Some([228, 158, 0]),
        1005 => Some([203, 142, 0]),
        1006 => Some([226, 144, 0]),
        1007 => Some([232, 140, 0]),
        1011 => Some([175, 128, 79]),
        1012 => Some([221, 175, 39]),
        1013 => Some([227, 217, 198]),
        1014 => Some([221, 196, 154]),
        1015 => Some([230, 210, 181]),
        1016 => Some([241, 221, 56]),
        1017 => Some([246, 169, 80]),
        1018 => Some([248, 243, 43]),
        1019 => Some([158, 151, 100]),
        1020 => Some([153, 153, 80]),
        1021 => Some([243, 218, 11]),
        1023 => Some([250, 210, 1]),
        1024 => Some([174, 160, 75]),
        1026 => Some([255, 255, 0]),
        1027 => Some([157, 145, 1]),
        1028 => Some([244, 169, 0]),
        1032 => Some([214, 174, 1]),
        1033 => Some([243, 165, 5]),
        1034 => Some([239, 169, 74]),
        1035 => Some([106, 93, 77]),
        1036 => Some([112, 83, 53]),
        1037 => Some([243, 159, 24]),
        // 2xxx Oranges
        2000 => Some([237, 118, 14]),
        2001 => Some([201, 60, 32]),
        2002 => Some([203, 40, 33]),
        2003 => Some([255, 117, 20]),
        2004 => Some([244, 70, 17]),
        2005 => Some([255, 35, 1]),
        2007 => Some([255, 164, 32]),
        2008 => Some([247, 94, 37]),
        2009 => Some([245, 64, 33]),
        2010 => Some([216, 75, 32]),
        2011 => Some([236, 124, 38]),
        2012 => Some([229, 81, 55]),
        2013 => Some([195, 88, 49]),
        // 3xxx Reds
        3000 => Some([175, 43, 30]),
        3001 => Some([165, 32, 25]),
        3002 => Some([162, 35, 29]),
        3003 => Some([155, 17, 30]),
        3004 => Some([117, 21, 30]),
        3005 => Some([94, 33, 41]),
        3007 => Some([65, 34, 39]),
        3009 => Some([100, 36, 36]),
        3011 => Some([120, 31, 25]),
        3012 => Some([193, 135, 107]),
        3013 => Some([161, 35, 18]),
        3014 => Some([211, 110, 112]),
        3015 => Some([234, 137, 154]),
        3016 => Some([179, 40, 33]),
        3017 => Some([230, 50, 68]),
        3018 => Some([213, 48, 50]),
        3020 => Some([204, 6, 5]),
        3022 => Some([217, 80, 48]),
        3024 => Some([248, 0, 0]),
        3026 => Some([254, 0, 0]),
        3027 => Some([197, 29, 52]),
        3028 => Some([203, 50, 52]),
        3031 => Some([179, 36, 40]),
        3032 => Some([114, 20, 34]),
        3033 => Some([180, 76, 67]),
        // 4xxx Violets
        4001 => Some([109, 63, 91]),
        4002 => Some([146, 43, 62]),
        4003 => Some([222, 76, 138]),
        4004 => Some([110, 28, 52]),
        4005 => Some([108, 70, 117]),
        4006 => Some([160, 52, 114]),
        4007 => Some([74, 25, 44]),
        4008 => Some([146, 78, 125]),
        4009 => Some([161, 133, 148]),
        4010 => Some([207, 52, 118]),
        4011 => Some([134, 115, 161]),
        4012 => Some([108, 104, 129]),
        // 5xxx Blues
        5000 => Some([53, 77, 115]),
        5001 => Some([31, 52, 56]),
        5002 => Some([32, 33, 79]),
        5003 => Some([29, 30, 51]),
        5004 => Some([24, 23, 28]),
        5005 => Some([30, 45, 110]),
        5007 => Some([62, 95, 138]),
        5008 => Some([38, 37, 45]),
        5009 => Some([2, 86, 105]),
        5010 => Some([14, 41, 75]),
        5011 => Some([35, 26, 36]),
        5012 => Some([59, 131, 189]),
        5013 => Some([30, 33, 61]),
        5014 => Some([96, 110, 140]),
        5015 => Some([34, 113, 179]),
        5017 => Some([6, 57, 113]),
        5018 => Some([63, 136, 143]),
        5019 => Some([27, 85, 131]),
        5020 => Some([29, 51, 74]),
        5021 => Some([37, 109, 123]),
        5022 => Some([37, 40, 80]),
        5023 => Some([73, 103, 141]),
        5024 => Some([93, 155, 155]),
        5025 => Some([42, 100, 120]),
        5026 => Some([16, 44, 84]),
        // 6xxx Greens
        6000 => Some([49, 102, 80]),
        6001 => Some([40, 114, 51]),
        6002 => Some([45, 87, 44]),
        6003 => Some([66, 70, 50]),
        6004 => Some([31, 58, 61]),
        6005 => Some([47, 69, 56]),
        6006 => Some([62, 59, 50]),
        6007 => Some([52, 59, 41]),
        6008 => Some([57, 53, 42]),
        6009 => Some([49, 55, 43]),
        6010 => Some([53, 104, 45]),
        6011 => Some([88, 114, 70]),
        6012 => Some([52, 62, 64]),
        6013 => Some([108, 113, 86]),
        6014 => Some([71, 64, 46]),
        6015 => Some([59, 60, 54]),
        6016 => Some([30, 89, 69]),
        6017 => Some([76, 145, 65]),
        6018 => Some([87, 166, 57]),
        6019 => Some([189, 236, 182]),
        6020 => Some([46, 58, 35]),
        6021 => Some([137, 172, 118]),
        6022 => Some([37, 34, 27]),
        6024 => Some([48, 132, 70]),
        6025 => Some([61, 100, 45]),
        6026 => Some([1, 93, 82]),
        6027 => Some([132, 195, 190]),
        6028 => Some([44, 85, 69]),
        6029 => Some([32, 96, 61]),
        6032 => Some([49, 127, 67]),
        6033 => Some([73, 126, 118]),
        6034 => Some([127, 181, 181]),
        6035 => Some([28, 84, 45]),
        6036 => Some([25, 55, 55]),
        6037 => Some([0, 143, 57]),
        6038 => Some([0, 187, 45]),
        // 7xxx Greys
        7000 => Some([120, 133, 139]),
        7001 => Some([138, 149, 151]),
        7002 => Some([126, 123, 82]),
        7003 => Some([108, 112, 89]),
        7004 => Some([150, 153, 146]),
        7005 => Some([100, 107, 99]),
        7006 => Some([109, 101, 82]),
        7008 => Some([106, 95, 49]),
        7009 => Some([77, 86, 69]),
        7010 => Some([76, 81, 74]),
        7011 => Some([67, 75, 77]),
        7012 => Some([78, 87, 84]),
        7013 => Some([70, 69, 49]),
        7015 => Some([67, 71, 80]),
        7016 => Some([41, 49, 51]),
        7021 => Some([35, 40, 43]),
        7022 => Some([51, 47, 44]),
        7023 => Some([104, 108, 94]),
        7024 => Some([71, 74, 81]),
        7026 => Some([47, 53, 59]),
        7030 => Some([139, 140, 122]),
        7031 => Some([71, 75, 78]),
        7032 => Some([184, 183, 153]),
        7033 => Some([125, 132, 113]),
        7034 => Some([143, 139, 102]),
        7035 => Some([215, 215, 215]),
        7036 => Some([127, 118, 121]),
        7037 => Some([125, 127, 125]),
        7038 => Some([181, 184, 177]),
        7039 => Some([108, 105, 96]),
        7040 => Some([157, 161, 170]),
        7042 => Some([141, 148, 141]),
        7043 => Some([78, 84, 82]),
        7044 => Some([202, 196, 176]),
        7045 => Some([144, 144, 144]),
        7046 => Some([130, 137, 143]),
        7047 => Some([208, 208, 208]),
        7048 => Some([137, 129, 118]),
        // 8xxx Browns
        8000 => Some([130, 108, 52]),
        8001 => Some([149, 95, 32]),
        8002 => Some([108, 59, 42]),
        8003 => Some([115, 66, 34]),
        8004 => Some([142, 64, 42]),
        8007 => Some([89, 53, 31]),
        8008 => Some([111, 79, 40]),
        8011 => Some([91, 58, 41]),
        8012 => Some([89, 35, 33]),
        8014 => Some([56, 44, 30]),
        8015 => Some([99, 58, 52]),
        8016 => Some([76, 47, 39]),
        8017 => Some([69, 50, 46]),
        8019 => Some([64, 58, 58]),
        8022 => Some([33, 33, 33]),
        8023 => Some([166, 94, 46]),
        8024 => Some([121, 85, 61]),
        8025 => Some([117, 92, 72]),
        8028 => Some([78, 59, 49]),
        8029 => Some([118, 60, 40]),
        // 9xxx Whites & Blacks
        9001 => Some([253, 244, 227]),
        9002 => Some([231, 235, 218]),
        9003 => Some([244, 244, 244]),
        9004 => Some([40, 40, 40]),
        9005 => Some([10, 10, 10]),
        9006 => Some([165, 165, 165]),
        9007 => Some([143, 143, 143]),
        9010 => Some([255, 255, 255]),
        9011 => Some([28, 28, 28]),
        9016 => Some([246, 246, 246]),
        9017 => Some([30, 30, 30]),
        9018 => Some([215, 215, 215]),
        9022 => Some([156, 156, 156]),
        9023 => Some([130, 130, 130]),
        _ => None,
    }
}
