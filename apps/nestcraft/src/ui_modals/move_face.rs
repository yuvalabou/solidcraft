//! Floating Move Face studio + isolated 3D viewport mode for multi-hole bore/boss
//! resizing (with threaded-insert pilot-hole presets) and planar face offsetting.

use std::collections::HashSet;
use std::sync::Arc;

use nestcraft_core::model::{InstanceId, PartId};
use nestcraft_core::move_face::{
    CylinderFeature, CylinderResizeMode, INSERT_PILOT_PRESETS, MoveFaceReport, PlanarFeature,
    apply_move_cylinders, apply_move_planar_face, detect_cylinder_feature_at,
    detect_planar_face_at, find_matching_cylinders,
};
use solidcraft_ui_kit::{Button, Segments, StatusTone, button, row, segmented, status_line};

use super::{floating_tool_window, modal_action_footer, toggle_row};
use crate::app::NestCraftApp;
use crate::viewport;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum MoveFaceToolMode {
    #[default]
    Cylinder,
    Planar,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum CylinderTargetKind {
    #[default]
    InsertPreset,
    CustomDiameter,
    RadialOffset,
}

#[derive(Debug, Clone)]
pub(crate) struct MoveFaceUiState {
    pub(crate) open: bool,
    pub(crate) target_instance_id: Option<InstanceId>,
    pub(crate) mode: MoveFaceToolMode,
    pub(crate) cyl_target_kind: CylinderTargetKind,
    pub(crate) preset_idx: usize,
    pub(crate) custom_diameter_mm: f32,
    pub(crate) radial_offset_mm: f32,
    pub(crate) planar_offset_mm: f32,
    pub(crate) make_unique: bool,
    pub(crate) selected_cyls: Vec<CylinderFeature>,
    pub(crate) selected_planar: Option<PlanarFeature>,
    pub(crate) hovered_tri: Option<usize>,
    pub(crate) hovered_tris: HashSet<usize>,
    pub(crate) last_report: Option<MoveFaceReport>,
    pub(crate) last_error: Option<String>,
}

impl Default for MoveFaceUiState {
    fn default() -> Self {
        Self {
            open: false,
            target_instance_id: None,
            mode: MoveFaceToolMode::Cylinder,
            cyl_target_kind: CylinderTargetKind::InsertPreset,
            preset_idx: 3, // M3 (Ø4.0 mm)
            custom_diameter_mm: 4.0,
            radial_offset_mm: 0.10,
            planar_offset_mm: 0.50,
            make_unique: false,
            selected_cyls: Vec::new(),
            selected_planar: None,
            hovered_tri: None,
            hovered_tris: HashSet::new(),
            last_report: None,
            last_error: None,
        }
    }
}

impl NestCraftApp {
    /// Open Move Face studio for the primary selected instance (or first visible instance).
    pub(crate) fn open_move_face_dialog(&mut self) {
        let target_id = self
            .ordered_selected_ids()
            .into_iter()
            .next()
            .or_else(|| {
                self.job
                    .instances
                    .iter()
                    .find(|i| self.job.is_instance_visible(i))
                    .map(|i| i.id)
            });
        let Some(iid) = target_id else {
            self.status = "Select or import a part before opening Move Face.".to_owned();
            return;
        };
        let Some(inst) = self.job.instance(iid).cloned() else {
            return;
        };
        let Some(proto) = self.job.part(inst.part_id).cloned() else {
            return;
        };

        self.enter_isolated_studio();
        let wb = proto.mesh.world_bounds(&inst.transform);
        viewport::frame_camera_on_bounds(&mut self.camera, wb, 1.35);

        self.move_face_ui.open = true;
        self.move_face_ui.target_instance_id = Some(iid);
        self.move_face_ui.selected_cyls.clear();
        self.move_face_ui.selected_planar = None;
        self.move_face_ui.hovered_tri = None;
        self.move_face_ui.hovered_tris.clear();
        self.move_face_ui.last_report = None;
        self.move_face_ui.last_error = None;
        self.refresh_move_face_highlight();
        self.mark_dirty();
        self.status = format!(
            "Move Face: '{}' — click bores/bosses (Shift+Click for multi-hole) or planar faces (Esc to exit).",
            proto.name
        );
    }

    pub(crate) fn refresh_move_face_highlight(&mut self) {
        if !self.move_face_ui.open {
            return;
        }
        let Some(iid) = self.move_face_ui.target_instance_id else {
            return;
        };
        let Some(inst) = self.job.instance(iid) else {
            return;
        };
        let Some(proto) = self.job.part(inst.part_id) else {
            return;
        };

        let mut selected = HashSet::new();
        match self.move_face_ui.mode {
            MoveFaceToolMode::Cylinder => {
                for c in &self.move_face_ui.selected_cyls {
                    selected.extend(c.tri_indices.iter().copied());
                }
            }
            MoveFaceToolMode::Planar => {
                if let Some(p) = &self.move_face_ui.selected_planar {
                    selected.extend(p.tri_indices.iter().copied());
                }
            }
        }

        let hl = viewport::build_move_face_highlight_scene(
            &inst.transform,
            &proto.mesh,
            &selected,
            &self.move_face_ui.hovered_tris,
            &solidcraft_theme::Tokens::get(),
        );
        if let Ok(mut guard) = self.hl_slot.lock() {
            *guard = Some(hl);
        }
        self.hl_key = self.hl_key.wrapping_add(1).max(1);
    }

    pub(crate) fn on_move_face_hover(&mut self, tri_index: Option<usize>, world_hit: Option<[f32; 3]>) {
        if self.move_face_ui.hovered_tri == tri_index {
            return;
        }
        self.move_face_ui.hovered_tri = tri_index;
        self.move_face_ui.hovered_tris.clear();

        if let (Some(ti), Some(iid)) = (tri_index, self.move_face_ui.target_instance_id)
            && let Some(inst) = self.job.instance(iid)
            && let Some(proto) = self.job.part(inst.part_id)
        {
            match self.move_face_ui.mode {
                MoveFaceToolMode::Cylinder => {
                    let local_hit = world_hit
                        .map(|wp| viewport::inverse_transform_point(&inst.transform, wp))
                        .unwrap_or([0.0; 3]);
                    if let Some(feat) = detect_cylinder_feature_at(&proto.mesh, ti, local_hit) {
                        self.move_face_ui
                            .hovered_tris
                            .extend(feat.tri_indices.into_iter());
                    }
                }
                MoveFaceToolMode::Planar => {
                    if let Some(face) = detect_planar_face_at(&proto.mesh, ti) {
                        self.move_face_ui
                            .hovered_tris
                            .extend(face.tri_indices.into_iter());
                    }
                }
            }
        }
        self.refresh_move_face_highlight();
    }

    pub(crate) fn on_move_face_click(
        &mut self,
        tri_index: usize,
        world_hit: [f32; 3],
        add: bool,
        subtract: bool,
    ) {
        let Some(iid) = self.move_face_ui.target_instance_id else {
            return;
        };
        let Some(inst) = self.job.instance(iid) else {
            return;
        };
        let Some(proto) = self.job.part(inst.part_id) else {
            return;
        };

        self.move_face_ui.last_error = None;
        match self.move_face_ui.mode {
            MoveFaceToolMode::Cylinder => {
                let local_hit = viewport::inverse_transform_point(&inst.transform, world_hit);
                let Some(feat) = detect_cylinder_feature_at(&proto.mesh, tri_index, local_hit) else {
                    self.status =
                        "No cylindrical bore or boss detected there — click a hole wall or rim."
                            .to_owned();
                    return;
                };
                let existing_idx = self.move_face_ui.selected_cyls.iter().position(|c| {
                    c.tri_indices.iter().any(|t| feat.tri_indices.contains(t))
                });
                if subtract {
                    if let Some(idx) = existing_idx {
                        self.move_face_ui.selected_cyls.remove(idx);
                    }
                } else if add {
                    if let Some(idx) = existing_idx {
                        self.move_face_ui.selected_cyls.remove(idx);
                    } else {
                        self.move_face_ui.selected_cyls.push(feat);
                    }
                } else {
                    self.move_face_ui.custom_diameter_mm =
                        (feat.diameter_mm() * 100.0).round() / 100.0;
                    self.move_face_ui.selected_cyls = vec![feat];
                }
            }
            MoveFaceToolMode::Planar => {
                if let Some(face) = detect_planar_face_at(&proto.mesh, tri_index) {
                    self.move_face_ui.selected_planar = Some(face);
                }
            }
        }
        self.refresh_move_face_highlight();
    }

    pub(crate) fn apply_move_face(&mut self) {
        let Some(iid) = self.move_face_ui.target_instance_id else {
            return;
        };
        let Some(inst) = self.job.instance(iid).cloned() else {
            return;
        };
        let Some(proto) = self.job.part(inst.part_id).cloned() else {
            return;
        };

        let result = match self.move_face_ui.mode {
            MoveFaceToolMode::Cylinder => {
                let resize_mode = match self.move_face_ui.cyl_target_kind {
                    CylinderTargetKind::InsertPreset => {
                        let d = INSERT_PILOT_PRESETS
                            .get(self.move_face_ui.preset_idx)
                            .map(|p| p.pilot_diameter_mm)
                            .unwrap_or(4.0);
                        CylinderResizeMode::TargetDiameterMm(d)
                    }
                    CylinderTargetKind::CustomDiameter => {
                        CylinderResizeMode::TargetDiameterMm(self.move_face_ui.custom_diameter_mm)
                    }
                    CylinderTargetKind::RadialOffset => {
                        CylinderResizeMode::RadialOffsetMm(self.move_face_ui.radial_offset_mm)
                    }
                };
                apply_move_cylinders(&proto.mesh, &self.move_face_ui.selected_cyls, resize_mode)
            }
            MoveFaceToolMode::Planar => {
                let Some(face) = &self.move_face_ui.selected_planar else {
                    return;
                };
                apply_move_planar_face(&proto.mesh, face, self.move_face_ui.planar_offset_mm)
            }
        };

        match result {
            Ok((updated, rep)) => {
                self.push_undo();
                let shared_count = self
                    .job
                    .instances
                    .iter()
                    .filter(|i| i.part_id == inst.part_id)
                    .count();
                let target_pid: PartId = if self.move_face_ui.make_unique && shared_count > 1 {
                    let new_pid = self
                        .job
                        .add_part(format!("{} (moved face)", proto.name), Arc::new(updated));
                    if let Some(target_inst) =
                        self.job.instances.iter_mut().find(|i| i.id == iid)
                    {
                        target_inst.part_id = new_pid;
                    }
                    new_pid
                } else {
                    self.job.replace_part_mesh(inst.part_id, Arc::new(updated));
                    inst.part_id
                };
                self.scene_cache.parts.remove(&target_pid);

                self.move_face_ui.selected_cyls.clear();
                self.move_face_ui.selected_planar = None;
                self.move_face_ui.hovered_tri = None;
                self.move_face_ui.hovered_tris.clear();
                self.move_face_ui.last_report = Some(rep);
                self.move_face_ui.last_error = None;
                self.refresh_move_face_highlight();
                self.mark_dirty();
                self.status = format!(
                    "Move Face applied: {} feature(s), {} vertices moved.",
                    rep.features_modified, rep.vertices_moved
                );
            }
            Err(e) => {
                self.move_face_ui.last_error = Some(e.to_string());
                self.status = format!("Move Face failed: {e}");
            }
        }
    }

    pub(crate) fn draw_move_face_modal(&mut self, ctx: &egui::Context) {
        if !self.move_face_ui.open {
            return;
        }
        let Some(iid) = self.move_face_ui.target_instance_id else {
            self.close_active_studio();
            return;
        };
        let Some(inst) = self.job.instance(iid).cloned() else {
            self.close_active_studio();
            return;
        };
        let Some(proto) = self.job.part(inst.part_id).cloned() else {
            self.close_active_studio();
            return;
        };
        let shared_count = self
            .job
            .instances
            .iter()
            .filter(|i| i.part_id == inst.part_id)
            .count();

        let mut open = self.move_face_ui.open;
        let mut do_apply = false;
        let mut do_close = false;
        let mut do_zoom = false;
        let mut do_undo = false;
        let mut do_clear = false;
        let mut do_select_matching = false;

        floating_tool_window(ctx, "Move Face", &mut open, 64.0)
            .default_width(340.0)
            .show(ctx, |ui| {
                ui.strong(&proto.name);
                ui.add_space(4.0);

                let mut mode_idx = match self.move_face_ui.mode {
                    MoveFaceToolMode::Cylinder => 0,
                    MoveFaceToolMode::Planar => 1,
                };
                let mode_changed = ui
                    .push_id("move_face_mode_seg", |ui| {
                        segmented(
                            ui,
                            &mut mode_idx,
                            &["Bore / Boss", "Planar Face"],
                            Segments::default(),
                        )
                    })
                    .inner;
                if mode_changed {
                    self.move_face_ui.mode = if mode_idx == 0 {
                        MoveFaceToolMode::Cylinder
                    } else {
                        MoveFaceToolMode::Planar
                    };
                    self.move_face_ui.hovered_tri = None;
                    self.move_face_ui.hovered_tris.clear();
                    self.refresh_move_face_highlight();
                }

                ui.add_space(4.0);
                match self.move_face_ui.mode {
                    MoveFaceToolMode::Cylinder => {
                        ui.small("Click bore/boss wall or rim (Shift+Click to multi-select).");
                        ui.horizontal(|ui| {
                            ui.label(format!(
                                "Selected: {} hole(s)/boss(es)",
                                self.move_face_ui.selected_cyls.len()
                            ));
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    if button(ui, "Clear", Button::Ghost).clicked() {
                                        do_clear = true;
                                    }
                                    if !self.move_face_ui.selected_cyls.is_empty()
                                        && button(ui, "Select Same Ø", Button::Ghost)
                                            .on_hover_text("Select all bores/bosses with matching diameter")
                                            .clicked()
                                    {
                                        do_select_matching = true;
                                    }
                                },
                            );
                        });

                        if !self.move_face_ui.selected_cyls.is_empty() {
                            let summary: Vec<String> = self
                                .move_face_ui
                                .selected_cyls
                                .iter()
                                .take(4)
                                .map(|c| {
                                    format!(
                                        "{} Ø{:.2}",
                                        if c.is_bore { "Bore" } else { "Boss" },
                                        c.diameter_mm()
                                    )
                                })
                                .collect();
                            let extra = if self.move_face_ui.selected_cyls.len() > 4 {
                                format!(" (+{} more)", self.move_face_ui.selected_cyls.len() - 4)
                            } else {
                                String::new()
                            };
                            ui.small(format!("{}{}", summary.join(", "), extra));
                        }

                        ui.separator();
                        let mut kind_idx = match self.move_face_ui.cyl_target_kind {
                            CylinderTargetKind::InsertPreset => 0,
                            CylinderTargetKind::CustomDiameter => 1,
                            CylinderTargetKind::RadialOffset => 2,
                        };
                        let kind_changed = ui
                            .push_id("move_face_target_seg", |ui| {
                                segmented(
                                    ui,
                                    &mut kind_idx,
                                    &["Insert Table", "Exact Ø", "Offset Δ"],
                                    Segments::default(),
                                )
                            })
                            .inner;
                        if kind_changed {
                            self.move_face_ui.cyl_target_kind = match kind_idx {
                                0 => CylinderTargetKind::InsertPreset,
                                1 => CylinderTargetKind::CustomDiameter,
                                _ => CylinderTargetKind::RadialOffset,
                            };
                        }

                        match self.move_face_ui.cyl_target_kind {
                            CylinderTargetKind::InsertPreset => {
                                let cur_label = INSERT_PILOT_PRESETS
                                    .get(self.move_face_ui.preset_idx)
                                    .map(|p| p.label)
                                    .unwrap_or("Select insert");
                                row(ui, "Insert", |ui| {
                                    egui::ComboBox::from_id_salt("move_face_insert_preset")
                                        .selected_text(cur_label)
                                        .show_ui(ui, |ui| {
                                            for (idx, preset) in
                                                INSERT_PILOT_PRESETS.iter().enumerate()
                                            {
                                                ui.selectable_value(
                                                    &mut self.move_face_ui.preset_idx,
                                                    idx,
                                                    preset.label,
                                                );
                                            }
                                        });
                                });
                            }
                            CylinderTargetKind::CustomDiameter => {
                                row(ui, "Target Ø", |ui| {
                                    ui.add(
                                        egui::DragValue::new(
                                            &mut self.move_face_ui.custom_diameter_mm,
                                        )
                                        .range(0.5..=200.0)
                                        .speed(0.05)
                                        .fixed_decimals(2)
                                        .suffix(" mm"),
                                    );
                                });
                            }
                            CylinderTargetKind::RadialOffset => {
                                row(ui, "Radial Δ", |ui| {
                                    ui.add(
                                        egui::DragValue::new(
                                            &mut self.move_face_ui.radial_offset_mm,
                                        )
                                        .range(-20.0..=20.0)
                                        .speed(0.02)
                                        .fixed_decimals(2)
                                        .suffix(" mm"),
                                    );
                                });
                            }
                        }
                    }
                    MoveFaceToolMode::Planar => {
                        ui.small("Click a flat face to offset it along its normal.");
                        if let Some(face) = &self.move_face_ui.selected_planar {
                            ui.small(format!(
                                "Selected face: {} tris, normal ({:.2}, {:.2}, {:.2})",
                                face.tri_indices.len(),
                                face.normal[0],
                                face.normal[1],
                                face.normal[2]
                            ));
                        } else {
                            ui.small("No planar face selected.");
                        }
                        row(ui, "Offset", |ui| {
                            ui.add(
                                egui::DragValue::new(&mut self.move_face_ui.planar_offset_mm)
                                    .range(-100.0..=100.0)
                                    .speed(0.05)
                                    .fixed_decimals(2)
                                    .suffix(" mm"),
                            );
                        });
                    }
                }

                if shared_count > 1 {
                    ui.separator();
                    toggle_row(
                        ui,
                        "move_face_unique",
                        "Make unique (this instance only)",
                        &mut self.move_face_ui.make_unique,
                    );
                }

                ui.horizontal(|ui| {
                    if button(ui, "Zoom to Part", Button::Small).clicked() {
                        do_zoom = true;
                    }
                    if button(ui, "Undo", Button::Small).clicked() {
                        do_undo = true;
                    }
                });

                if let Some(err) = &self.move_face_ui.last_error {
                    status_line(ui, err, StatusTone::Error);
                } else if let Some(rep) = &self.move_face_ui.last_report {
                    status_line(
                        ui,
                        &format!(
                            "Resized {} feature(s), {} vertices moved.",
                            rep.features_modified, rep.vertices_moved
                        ),
                        StatusTone::Dim,
                    );
                }

                let can_apply = match self.move_face_ui.mode {
                    MoveFaceToolMode::Cylinder => !self.move_face_ui.selected_cyls.is_empty(),
                    MoveFaceToolMode::Planar => self.move_face_ui.selected_planar.is_some(),
                };
                let (prim, canc) = modal_action_footer(ui, "Apply", can_apply, "Close");
                do_apply = prim;
                do_close = canc;
            });

        if do_zoom {
            let wb = proto.mesh.world_bounds(&inst.transform);
            viewport::frame_camera_on_bounds(&mut self.camera, wb, 1.35);
            self.mark_dirty();
        }
        if do_clear {
            self.move_face_ui.selected_cyls.clear();
            self.move_face_ui.selected_planar = None;
            self.refresh_move_face_highlight();
        }
        if do_select_matching && let Some(template) = self.move_face_ui.selected_cyls.first().cloned()
        {
            let matches = find_matching_cylinders(&proto.mesh, &template, 0.15);
            for m in matches {
                let exists = self.move_face_ui.selected_cyls.iter().any(|c| {
                    c.tri_indices.iter().any(|t| m.tri_indices.contains(t))
                });
                if !exists {
                    self.move_face_ui.selected_cyls.push(m);
                }
            }
            self.refresh_move_face_highlight();
        }
        if do_undo {
            self.undo();
            self.move_face_ui.selected_cyls.clear();
            self.move_face_ui.selected_planar = None;
            self.refresh_move_face_highlight();
        }
        if do_apply {
            self.apply_move_face();
        }
        if !open || do_close {
            self.close_active_studio();
        }
    }
}
