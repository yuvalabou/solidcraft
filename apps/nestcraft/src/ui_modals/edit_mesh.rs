//! Floating Edit Mesh dialog + isolated 3D viewport mode for deleting customer
//! letters/marks and healing the underlying face into a watertight manifold.

use std::collections::HashSet;
use std::sync::Arc;

use nestcraft_core::manifold::analyze_mesh;
use nestcraft_core::mesh_edit::{
    EditMeshReport, HealOptions, MeshAdjacency, delete_and_heal, expand_selection_ring,
    select_by_crease_flood, select_marks_on_face, select_relief_feature, shrink_selection_ring,
};
use nestcraft_core::model::{InstanceId, PartId};
use solidcraft_ui_kit::{Button, Segments, StatusTone, button, row, segmented, status_line};

use super::{floating_tool_window, modal_action_footer, toggle_row};
use crate::app::NestCraftApp;
use crate::viewport;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum EditMeshSelectMode {
    #[default]
    Relief,
    MarksOnFace,
    CreaseFlood,
    Brush,
    Box,
    Triangle,
}

#[derive(Debug, Clone)]
pub(crate) struct EditMeshUiState {
    pub(crate) open: bool,
    pub(crate) target_instance_id: Option<InstanceId>,
    pub(crate) mode: EditMeshSelectMode,
    pub(crate) crease_angle_deg: f32,
    pub(crate) brush_radius_px: f32,
    pub(crate) heal_opts: HealOptions,
    pub(crate) make_unique: bool,
    pub(crate) selected_tris: HashSet<usize>,
    pub(crate) hovered_tri: Option<usize>,
    pub(crate) box_drag_start: Option<egui::Pos2>,
    pub(crate) box_drag_current: Option<egui::Pos2>,
    pub(crate) cached_part_id: Option<PartId>,
    pub(crate) cached_tri_count: usize,
    pub(crate) adjacency: Option<MeshAdjacency>,
    pub(crate) last_report: Option<EditMeshReport>,
    pub(crate) last_error: Option<String>,
}

impl Default for EditMeshUiState {
    fn default() -> Self {
        Self {
            open: false,
            target_instance_id: None,
            mode: EditMeshSelectMode::Relief,
            crease_angle_deg: 25.0,
            brush_radius_px: 18.0,
            heal_opts: HealOptions::default(),
            make_unique: false,
            selected_tris: HashSet::new(),
            hovered_tri: None,
            box_drag_start: None,
            box_drag_current: None,
            cached_part_id: None,
            cached_tri_count: 0,
            adjacency: None,
            last_report: None,
            last_error: None,
        }
    }
}

impl NestCraftApp {
    /// Open Edit Mesh studio for the primary selected instance (or first visible instance).
    pub(crate) fn open_edit_mesh_dialog(&mut self) {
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
            self.status = "Select or import a part before opening Edit Mesh.".to_owned();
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

        self.edit_mesh_ui.open = true;
        self.edit_mesh_ui.target_instance_id = Some(iid);
        self.edit_mesh_ui.selected_tris.clear();
        self.edit_mesh_ui.hovered_tri = None;
        self.edit_mesh_ui.box_drag_start = None;
        self.edit_mesh_ui.box_drag_current = None;
        self.edit_mesh_ui.last_report = None;
        self.edit_mesh_ui.last_error = None;
        self.edit_mesh_ui.cached_part_id = None;
        self.edit_mesh_ui.adjacency = None;
        self.edit_mesh_ensure_adjacency();
        self.refresh_edit_mesh_highlight();
        self.mark_dirty();
        self.status = format!(
            "Edit Mesh: '{}' — click letters/marks to select, then Delete & Heal (Esc to exit).",
            proto.name
        );
    }

    pub(crate) fn edit_mesh_ensure_adjacency(&mut self) {
        let Some(iid) = self.edit_mesh_ui.target_instance_id else {
            return;
        };
        let Some(inst) = self.job.instance(iid) else {
            return;
        };
        let Some(proto) = self.job.part(inst.part_id) else {
            return;
        };
        let tri_count = proto.mesh.indices.len();
        if self.edit_mesh_ui.adjacency.is_none()
            || self.edit_mesh_ui.cached_part_id != Some(proto.id)
            || self.edit_mesh_ui.cached_tri_count != tri_count
        {
            self.edit_mesh_ui.adjacency = Some(MeshAdjacency::build(&proto.mesh));
            self.edit_mesh_ui.cached_part_id = Some(proto.id);
            self.edit_mesh_ui.cached_tri_count = tri_count;
        }
    }

    pub(crate) fn refresh_edit_mesh_highlight(&mut self) {
        if !self.edit_mesh_ui.open {
            return;
        }
        let Some(iid) = self.edit_mesh_ui.target_instance_id else {
            return;
        };
        let Some(inst) = self.job.instance(iid) else {
            return;
        };
        let Some(proto) = self.job.part(inst.part_id) else {
            return;
        };
        let hl = viewport::build_edit_mesh_highlight_scene(
            &inst.transform,
            &proto.mesh,
            &self.edit_mesh_ui.selected_tris,
            self.edit_mesh_ui.hovered_tri,
            &solidcraft_theme::Tokens::get(),
        );
        if let Ok(mut guard) = self.hl_slot.lock() {
            *guard = Some(hl);
        }
        self.hl_key = self.hl_key.wrapping_add(1).max(1);
    }

    pub(crate) fn on_edit_mesh_click(&mut self, tri_index: usize, add: bool, subtract: bool) {
        self.edit_mesh_ensure_adjacency();
        let Some(iid) = self.edit_mesh_ui.target_instance_id else {
            return;
        };
        let Some(inst) = self.job.instance(iid) else {
            return;
        };
        let Some(proto) = self.job.part(inst.part_id) else {
            return;
        };
        let Some(adj) = self.edit_mesh_ui.adjacency.as_ref() else {
            return;
        };

        let picked = match self.edit_mesh_ui.mode {
            EditMeshSelectMode::Relief => {
                select_relief_feature(adj, tri_index, self.edit_mesh_ui.crease_angle_deg)
            }
            EditMeshSelectMode::MarksOnFace => {
                select_marks_on_face(&proto.mesh, adj, tri_index, 0.05, 10.0)
            }
            EditMeshSelectMode::CreaseFlood => {
                select_by_crease_flood(adj, tri_index, self.edit_mesh_ui.crease_angle_deg)
            }
            EditMeshSelectMode::Triangle | EditMeshSelectMode::Brush | EditMeshSelectMode::Box => {
                HashSet::from([tri_index])
            }
        };

        self.apply_edit_mesh_picked_set(&picked, add, subtract);
    }

    pub(crate) fn apply_edit_mesh_picked_set(
        &mut self,
        picked: &HashSet<usize>,
        add: bool,
        subtract: bool,
    ) {
        if subtract {
            for ti in picked {
                self.edit_mesh_ui.selected_tris.remove(ti);
            }
        } else if add {
            self.edit_mesh_ui.selected_tris.extend(picked.iter().copied());
        } else if self.edit_mesh_ui.mode == EditMeshSelectMode::Triangle
            && picked.len() == 1
            && let Some(&only) = picked.iter().next()
            && self.edit_mesh_ui.selected_tris.contains(&only)
        {
            self.edit_mesh_ui.selected_tris.remove(&only);
        } else {
            self.edit_mesh_ui.selected_tris = picked.clone();
        }
        self.edit_mesh_ui.last_error = None;
        self.refresh_edit_mesh_highlight();
    }

    pub(crate) fn apply_edit_mesh_delete_and_heal(&mut self) {
        let Some(iid) = self.edit_mesh_ui.target_instance_id else {
            return;
        };
        let Some(inst) = self.job.instance(iid).cloned() else {
            return;
        };
        let Some(proto) = self.job.part(inst.part_id).cloned() else {
            return;
        };

        let opts = self.edit_mesh_ui.heal_opts;
        match delete_and_heal(&proto.mesh, &self.edit_mesh_ui.selected_tris, &opts) {
            Ok((healed, rep)) => {
                self.push_undo();
                let shared_count = self
                    .job
                    .instances
                    .iter()
                    .filter(|i| i.part_id == inst.part_id)
                    .count();
                if self.edit_mesh_ui.make_unique && shared_count > 1 {
                    let unique_name = format!("{} (edited)", proto.name);
                    let new_pid = self.job.add_part(unique_name, Arc::new(healed));
                    if let Some(target_inst) =
                        self.job.instances.iter_mut().find(|i| i.id == iid)
                    {
                        target_inst.part_id = new_pid;
                    }
                    self.scene_cache.parts.remove(&new_pid);
                } else {
                    self.job.replace_part_mesh(inst.part_id, Arc::new(healed));
                    self.scene_cache.parts.remove(&inst.part_id);
                }

                self.edit_mesh_ui.selected_tris.clear();
                self.edit_mesh_ui.hovered_tri = None;
                self.edit_mesh_ui.adjacency = None;
                self.edit_mesh_ui.last_report = Some(rep);
                self.edit_mesh_ui.last_error = None;
                self.edit_mesh_ensure_adjacency();
                self.refresh_edit_mesh_highlight();
                self.mark_dirty();
                self.status = format!(
                    "Deleted {} tris (+{} island tris), healed with {} tris ({}).",
                    rep.removed_tris,
                    rep.removed_island_tris,
                    rep.added_tris,
                    if rep.is_watertight {
                        "watertight"
                    } else {
                        "open boundary"
                    }
                );
            }
            Err(e) => {
                self.edit_mesh_ui.last_error = Some(e.to_string());
                self.status = format!("Edit Mesh failed: {e}");
            }
        }
    }

    pub(crate) fn draw_edit_mesh_modal(&mut self, ctx: &egui::Context) {
        if !self.edit_mesh_ui.open {
            return;
        }
        let Some(iid) = self.edit_mesh_ui.target_instance_id else {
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
        let manifold_rep = analyze_mesh(&proto.mesh);

        let mut open = self.edit_mesh_ui.open;
        let mut do_heal = false;
        let mut do_close = false;
        let mut do_zoom = false;
        let mut do_expand = false;
        let mut do_shrink = false;
        let mut do_clear = false;
        let mut do_undo = false;

        floating_tool_window(ctx, "Edit Mesh", &mut open, 64.0)
            .default_width(340.0)
            .show(ctx, |ui| {
                ui.strong(&proto.name);
                ui.label(format!(
                    "{} triangles  •  {}",
                    proto.mesh.indices.len(),
                    if manifold_rep.is_watertight_manifold() {
                        "Watertight manifold".to_owned()
                    } else {
                        format!("{} boundary edges", manifold_rep.boundary_edge_count)
                    }
                ));
                ui.add_space(4.0);

                // Selection Mode
                let mut mode_idx = match self.edit_mesh_ui.mode {
                    EditMeshSelectMode::Relief => 0,
                    EditMeshSelectMode::MarksOnFace => 1,
                    EditMeshSelectMode::CreaseFlood => 2,
                    EditMeshSelectMode::Brush => 3,
                    EditMeshSelectMode::Box => 4,
                    EditMeshSelectMode::Triangle => 5,
                };
                if segmented(
                    ui,
                    &mut mode_idx,
                    &["Relief", "Face Marks", "Crease", "Brush", "Box", "Tri"],
                    Segments::default(),
                ) {
                    self.edit_mesh_ui.mode = match mode_idx {
                        0 => EditMeshSelectMode::Relief,
                        1 => EditMeshSelectMode::MarksOnFace,
                        2 => EditMeshSelectMode::CreaseFlood,
                        3 => EditMeshSelectMode::Brush,
                        4 => EditMeshSelectMode::Box,
                        _ => EditMeshSelectMode::Triangle,
                    };
                }

                ui.add_space(4.0);
                let hint = match self.edit_mesh_ui.mode {
                    EditMeshSelectMode::Relief => {
                        "Click a letter or mark to select the raised/recessed feature."
                    }
                    EditMeshSelectMode::MarksOnFace => {
                        "Click the flat base face surrounding letters to select all marks on it."
                    }
                    EditMeshSelectMode::CreaseFlood => {
                        "Click a triangle to flood-select across smooth edges."
                    }
                    EditMeshSelectMode::Brush => {
                        "Drag across triangles to paint selection (Ctrl+drag removes)."
                    }
                    EditMeshSelectMode::Box => {
                        "Drag a box to select front-facing triangles (Shift adds, Ctrl removes)."
                    }
                    EditMeshSelectMode::Triangle => {
                        "Click individual triangles to toggle selection."
                    }
                };
                ui.small(hint);

                if matches!(
                    self.edit_mesh_ui.mode,
                    EditMeshSelectMode::Relief | EditMeshSelectMode::CreaseFlood
                ) {
                    row(ui, "Crease angle", |ui| {
                        ui.add(
                            egui::Slider::new(&mut self.edit_mesh_ui.crease_angle_deg, 5.0..=75.0)
                                .suffix("°"),
                        );
                    });
                } else if self.edit_mesh_ui.mode == EditMeshSelectMode::Brush {
                    row(ui, "Brush radius", |ui| {
                        ui.add(
                            egui::Slider::new(&mut self.edit_mesh_ui.brush_radius_px, 6.0..=64.0)
                                .suffix(" px"),
                        );
                    });
                }

                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    ui.label(format!(
                        "Selected: {} tris",
                        self.edit_mesh_ui.selected_tris.len()
                    ));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if button(ui, "Clear", Button::Ghost)
                            .on_hover_text("Clear triangle selection")
                            .clicked()
                        {
                            do_clear = true;
                        }
                        if button(ui, "-Ring", Button::Ghost)
                            .on_hover_text("Shrink selection by 1 triangle ring")
                            .clicked()
                        {
                            do_shrink = true;
                        }
                        if button(ui, "+Ring", Button::Ghost)
                            .on_hover_text("Expand selection by 1 triangle ring")
                            .clicked()
                        {
                            do_expand = true;
                        }
                    });
                });

                ui.separator();
                toggle_row(
                    ui,
                    "edit_mesh_islands",
                    "Remove enclosed islands",
                    &mut self.edit_mesh_ui.heal_opts.remove_enclosed_islands,
                );
                if shared_count > 1 {
                    toggle_row(
                        ui,
                        "edit_mesh_unique",
                        "Make unique (this instance only)",
                        &mut self.edit_mesh_ui.make_unique,
                    );
                }

                ui.horizontal(|ui| {
                    if button(ui, "Zoom to Part", Button::Small).clicked() {
                        do_zoom = true;
                    }
                    if button(ui, "Undo", Button::Small)
                        .on_hover_text("Undo last mesh edit")
                        .clicked()
                    {
                        do_undo = true;
                    }
                });

                if let Some(err) = &self.edit_mesh_ui.last_error {
                    status_line(ui, err, StatusTone::Error);
                } else if let Some(rep) = &self.edit_mesh_ui.last_report {
                    let tone = if rep.is_watertight {
                        StatusTone::Dim
                    } else {
                        StatusTone::Warning
                    };
                    status_line(
                        ui,
                        &format!(
                            "Removed {} tris (+{} islands), added {} patch tris ({} boundary edges).",
                            rep.removed_tris,
                            rep.removed_island_tris,
                            rep.added_tris,
                            rep.remaining_boundary_edges
                        ),
                        tone,
                    );
                }

                let can_heal = !self.edit_mesh_ui.selected_tris.is_empty();
                let (prim, canc) = modal_action_footer(ui, "Delete & Heal", can_heal, "Close");
                do_heal = prim;
                do_close = canc;
            });

        if do_zoom {
            let wb = proto.mesh.world_bounds(&inst.transform);
            viewport::frame_camera_on_bounds(&mut self.camera, wb, 1.35);
            self.mark_dirty();
        }
        if do_expand {
            self.edit_mesh_ensure_adjacency();
            if let Some(adj) = self.edit_mesh_ui.adjacency.as_ref() {
                expand_selection_ring(adj, &mut self.edit_mesh_ui.selected_tris);
                self.refresh_edit_mesh_highlight();
            }
        }
        if do_shrink {
            self.edit_mesh_ensure_adjacency();
            if let Some(adj) = self.edit_mesh_ui.adjacency.as_ref() {
                shrink_selection_ring(adj, &mut self.edit_mesh_ui.selected_tris);
                self.refresh_edit_mesh_highlight();
            }
        }
        if do_clear {
            self.edit_mesh_ui.selected_tris.clear();
            self.refresh_edit_mesh_highlight();
        }
        if do_undo {
            self.undo();
            self.edit_mesh_ui.selected_tris.clear();
            self.edit_mesh_ui.adjacency = None;
            self.edit_mesh_ensure_adjacency();
            self.refresh_edit_mesh_highlight();
        }
        if do_heal {
            self.apply_edit_mesh_delete_and_heal();
        }
        if !open || do_close {
            self.close_active_studio();
        }
    }
}
