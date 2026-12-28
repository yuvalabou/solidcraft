//! Compare Meshes Studio: isolated dual-mesh comparison viewport with Origin-to-Origin
//! (default), BBox Center, Bed Position, and 1/2/3-face alignment, plus signed surface
//! deviation heatmap and summary metrics.

use std::sync::Arc;

use nestcraft_core::compare::{
    CompareAlignmentMode, CompareConfig, CompareReport, DEVIATION_BANDS, FacePair, PickedFace,
    aligned_bed_transform_b, compare_meshes, deviation_band_rgba, picked_face_from_planar,
    resolve_compare_transforms,
};
use nestcraft_core::manifold;
use nestcraft_core::model::{
    IDENTITY_TRANSFORM, InstanceId, PartId, RotationConstraint, Transform3x4, TriMesh,
};
use nestcraft_core::move_face::detect_planar_face_at;
use nestcraft_core::voxel::MeshBvh;
use solidcraft_ui_kit::container::BackingTooltipExt as _;
use solidcraft_ui_kit::{Button, Segments, StatusTone, button, row, status_line};

use super::{floating_tool_window, segmented_enum};
use crate::app::NestCraftApp;
use crate::viewport;

/// Which mesh is currently being hovered/clicked during face-pair picking.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum ComparePickSide {
    #[default]
    RefA,
    CmpB,
}

impl ComparePickSide {
    pub(crate) const fn label(self) -> &'static str {
        match self {
            Self::RefA => "Reference A",
            Self::CmpB => "Compared B",
        }
    }
}

/// Visual rendering mode in Compare Meshes Studio.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum CompareViewMode {
    #[default]
    DeviationHeatmap,
    Overlay,
    ReferenceOnly,
    ComparedOnly,
}

/// Resolved mesh pair data for rendering, picking, and deviation calculation.
pub(crate) struct ResolvedComparePair {
    pub(crate) part_id_a: PartId,
    pub(crate) mesh_a: Arc<TriMesh>,
    pub(crate) bed_tf_a: Transform3x4,
    pub(crate) part_id_b: Option<PartId>,
    pub(crate) name_b: String,
    pub(crate) mesh_b: Arc<TriMesh>,
    pub(crate) tf_a: Transform3x4,
    pub(crate) tf_b: Transform3x4,
}

/// Full UI & cached geometry state for Compare Meshes Studio.
#[derive(Debug, Clone)]
pub(crate) struct CompareUiState {
    pub(crate) open: bool,
    pub(crate) ref_instance_id: Option<InstanceId>,
    pub(crate) cmp_instance_id: Option<InstanceId>,
    pub(crate) external_b: Option<(String, Arc<TriMesh>)>,
    pub(crate) alignment: CompareAlignmentMode,
    pub(crate) view_mode: CompareViewMode,
    pub(crate) config: CompareConfig,
    pub(crate) ref_xray: bool,
    pub(crate) show_origin_cross: bool,
    pub(crate) picking_faces: bool,
    pub(crate) pending_pick_side: ComparePickSide,
    pub(crate) pending_face_a: Option<PickedFace>,
    pub(crate) face_pairs: Vec<FacePair>,
    pub(crate) hovered_pick: Option<(ComparePickSide, Vec<usize>)>,
    pub(crate) hovered_tri: Option<(ComparePickSide, usize)>,
    pub(crate) bvh_a_cache: Option<(PartId, MeshBvh, bool)>,
    pub(crate) report: Option<CompareReport>,
    pub(crate) last_error: Option<String>,
    pub(crate) return_to_replace_part: bool,
}

impl Default for CompareUiState {
    fn default() -> Self {
        Self {
            open: false,
            ref_instance_id: None,
            cmp_instance_id: None,
            external_b: None,
            alignment: CompareAlignmentMode::OriginToOrigin,
            view_mode: CompareViewMode::DeviationHeatmap,
            config: CompareConfig::default(),
            ref_xray: true,
            show_origin_cross: true,
            picking_faces: false,
            pending_pick_side: ComparePickSide::RefA,
            pending_face_a: None,
            face_pairs: Vec::new(),
            hovered_pick: None,
            hovered_tri: None,
            bvh_a_cache: None,
            report: None,
            last_error: None,
            return_to_replace_part: false,
        }
    }
}

impl CompareUiState {
    pub(crate) fn clear_transient(&mut self) {
        self.picking_faces = false;
        self.pending_pick_side = ComparePickSide::RefA;
        self.pending_face_a = None;
        self.hovered_pick = None;
        self.hovered_tri = None;
        self.bvh_a_cache = None;
        self.report = None;
        self.last_error = None;
    }

    pub(crate) fn active_pick_side(&self) -> ComparePickSide {
        self.pending_pick_side
    }
}

impl NestCraftApp {
    /// Resolve the active Compare Studio mesh pair and their current display transforms.
    pub(crate) fn resolve_compare_pair(&self) -> Option<ResolvedComparePair> {
        let ref_id = self.compare_ui.ref_instance_id?;
        let inst_a = self.job.instance(ref_id)?;
        let proto_a = self.job.part(inst_a.part_id)?;

        let (part_id_b, name_b, mesh_b, bed_tf_b) =
            if let Some((ext_name, ext_mesh)) = &self.compare_ui.external_b {
                (None, ext_name.clone(), ext_mesh.clone(), IDENTITY_TRANSFORM)
            } else {
                let cmp_id = self.compare_ui.cmp_instance_id?;
                let inst_b = self.job.instance(cmp_id)?;
                let proto_b = self.job.part(inst_b.part_id)?;
                (
                    Some(proto_b.id),
                    proto_b.name.clone(),
                    proto_b.mesh.clone(),
                    inst_b.transform,
                )
            };

        let (tf_a, tf_b) = resolve_compare_transforms(
            self.compare_ui.alignment,
            &proto_a.mesh,
            &inst_a.transform,
            &mesh_b,
            &bed_tf_b,
            &self.compare_ui.face_pairs,
        );

        Some(ResolvedComparePair {
            part_id_a: proto_a.id,
            mesh_a: proto_a.mesh.clone(),
            bed_tf_a: inst_a.transform,
            part_id_b,
            name_b,
            mesh_b,
            tf_a,
            tf_b,
        })
    }

    /// Open Compare Meshes Studio (origin-to-origin by default) for the selected parts.
    pub(crate) fn open_compare_studio(&mut self) {
        let selected = self.ordered_selected_ids();
        let ref_id = selected.first().copied().or_else(|| {
            self.job
                .instances
                .iter()
                .find(|i| self.job.is_instance_visible(i))
                .map(|i| i.id)
        });
        let Some(ref_id) = ref_id else {
            self.status = "Select or import a part to open Compare Meshes.".to_owned();
            return;
        };
        let cmp_id = selected
            .get(1)
            .copied()
            .filter(|&id| id != ref_id)
            .or_else(|| {
                self.job
                    .instances
                    .iter()
                    .find(|i| i.id != ref_id && self.job.is_instance_visible(i))
                    .map(|i| i.id)
            })
            .or_else(|| self.job.instances.iter().find(|i| i.id != ref_id).map(|i| i.id));

        self.enter_isolated_studio();

        self.compare_ui.open = true;
        self.compare_ui.ref_instance_id = Some(ref_id);
        self.compare_ui.cmp_instance_id = cmp_id;
        self.compare_ui.external_b = None;
        self.compare_ui.alignment = CompareAlignmentMode::OriginToOrigin;
        self.compare_ui.view_mode = CompareViewMode::DeviationHeatmap;
        self.compare_ui.face_pairs.clear();
        self.compare_ui.clear_transient();

        if cmp_id.is_some() {
            self.recompute_compare_report();
        } else {
            self.status =
                "Compare Meshes opened — load an external Mesh B file to compare (Esc to exit)."
                    .to_owned();
        }
        self.refresh_compare_highlight();
        self.frame_compare_studio();
        self.mark_dirty();
    }

    /// Exit Compare Meshes Studio and restore the build-chamber viewport and camera.
    pub(crate) fn close_compare_studio(&mut self) {
        if !self.compare_ui.open {
            return;
        }
        let return_to_replace = self.compare_ui.return_to_replace_part;
        self.close_active_studio();
        if return_to_replace {
            self.replace_part_dlg.open = true;
            self.replace_part_dlg.suppress_esc_once = true;
            self.status = "Returned to Replace Part.".to_owned();
        } else {
            self.status = "Exited Compare Meshes.".to_owned();
        }
    }

    /// Frame camera cleanly onto the combined bounds of both compared meshes.
    pub(crate) fn frame_compare_studio(&mut self) {
        let Some(pair) = self.resolve_compare_pair() else {
            if let Some(ref_id) = self.compare_ui.ref_instance_id
                && let Some(inst) = self.job.instance(ref_id)
                && let Some(proto) = self.job.part(inst.part_id)
            {
                let wb = proto.mesh.world_bounds(&IDENTITY_TRANSFORM);
                viewport::frame_camera_on_bounds(&mut self.camera, wb, 1.45);
            }
            return;
        };
        let wb_a = pair.mesh_a.world_bounds(&pair.tf_a);
        let wb_b = pair.mesh_b.world_bounds(&pair.tf_b);
        let wb = [
            [
                wb_a[0][0].min(wb_b[0][0]),
                wb_a[0][1].min(wb_b[0][1]),
                wb_a[0][2].min(wb_b[0][2]),
            ],
            [
                wb_a[1][0].max(wb_b[1][0]),
                wb_a[1][1].max(wb_b[1][1]),
                wb_a[1][2].max(wb_b[1][2]),
            ],
        ];
        viewport::frame_camera_on_bounds(&mut self.camera, wb, 1.45);
    }

    /// Compute or refresh the signed surface deviation report between Reference A and Compared B.
    pub(crate) fn recompute_compare_report(&mut self) {
        let Some(pair) = self.resolve_compare_pair() else {
            self.compare_ui.report = None;
            return;
        };
        let need_rebuild = self
            .compare_ui
            .bvh_a_cache
            .as_ref()
            .is_none_or(|(pid, _, _)| *pid != pair.part_id_a);
        if need_rebuild {
            let bvh = MeshBvh::build(&pair.mesh_a);
            let is_closed = self
                .manifold_cache
                .get(&pair.part_id_a)
                .map_or_else(
                    || manifold::analyze_mesh(&pair.mesh_a).is_watertight_manifold(),
                    |r| r.is_watertight_manifold(),
                );
            self.compare_ui.bvh_a_cache = Some((pair.part_id_a, bvh, is_closed));
        }
        let Some((_, bvh_a, mesh_a_closed)) = &self.compare_ui.bvh_a_cache else {
            return;
        };
        let rep = compare_meshes(
            &pair.mesh_a,
            bvh_a,
            pair.tf_a,
            &pair.mesh_b,
            pair.tf_b,
            *mesh_a_closed,
            self.compare_ui.alignment,
            self.compare_ui.config,
        );
        self.status = format!(
            "Compare ({}): max {:.2} mm, RMS {:.2} mm, {:.1}% within ±{:.2} mm",
            self.compare_ui.alignment.label(),
            rep.stats.max_abs_mm,
            rep.stats.rms_mm,
            rep.stats.within_tol_pct,
            rep.config.tolerance_mm,
        );
        self.compare_ui.report = Some(rep);
        self.compare_ui.last_error = None;
        self.mark_dirty();
    }

    pub(crate) fn refresh_compare_highlight(&mut self) {
        if !self.compare_ui.open {
            return;
        }
        let Some(pair) = self.resolve_compare_pair() else {
            if let Ok(mut guard) = self.hl_slot.lock() {
                *guard = None;
            }
            self.hl_key = self.hl_key.wrapping_add(1).max(1);
            return;
        };
        let hl = viewport::build_compare_highlight_scene(
            &pair.mesh_a,
            &pair.tf_a,
            &pair.mesh_b,
            &pair.tf_b,
            &self.compare_ui,
            &solidcraft_theme::Tokens::get(),
        );
        if let Ok(mut guard) = self.hl_slot.lock() {
            *guard = Some(hl);
        }
        self.hl_key = self.hl_key.wrapping_add(1).max(1);
    }

    pub(crate) fn on_compare_hover(&mut self, tri: Option<(ComparePickSide, usize)>) {
        if self.compare_ui.hovered_tri == tri {
            return;
        }
        self.compare_ui.hovered_tri = tri;
        self.compare_ui.hovered_pick = None;
        if let (Some((side, ti)), Some(pair)) = (tri, self.resolve_compare_pair()) {
            let mesh = match side {
                ComparePickSide::RefA => &pair.mesh_a,
                ComparePickSide::CmpB => &pair.mesh_b,
            };
            if let Some(face) = detect_planar_face_at(mesh, ti) {
                self.compare_ui.hovered_pick = Some((side, face.tri_indices));
            }
        }
        self.refresh_compare_highlight();
    }

    pub(crate) fn on_compare_click(&mut self, side: ComparePickSide, tri_index: usize) {
        let Some(pair) = self.resolve_compare_pair() else {
            return;
        };
        let mesh = match side {
            ComparePickSide::RefA => &pair.mesh_a,
            ComparePickSide::CmpB => &pair.mesh_b,
        };
        let Some(planar) = detect_planar_face_at(mesh, tri_index) else {
            self.status = "No planar face detected at click — try a flat face.".to_owned();
            return;
        };
        let picked = picked_face_from_planar(&planar);
        match side {
            ComparePickSide::RefA => {
                self.compare_ui.pending_face_a = Some(picked);
                self.compare_ui.pending_pick_side = ComparePickSide::CmpB;
                self.compare_ui.hovered_tri = None;
                self.compare_ui.hovered_pick = None;
                self.status = format!(
                    "Reference face A picked — now click matching face on '{}' (B).",
                    pair.name_b
                );
            }
            ComparePickSide::CmpB => {
                if let Some(face_a) = self.compare_ui.pending_face_a.take() {
                    if self.compare_ui.face_pairs.len() >= 3 {
                        self.compare_ui.face_pairs.remove(0);
                    }
                    self.compare_ui.face_pairs.push(FacePair {
                        face_a,
                        face_b: picked,
                        flip_normal: false,
                    });
                    self.compare_ui.alignment = CompareAlignmentMode::AlignFaces;
                    self.compare_ui.pending_pick_side = ComparePickSide::RefA;
                    self.compare_ui.hovered_tri = None;
                    self.compare_ui.hovered_pick = None;
                    if self.compare_ui.face_pairs.len() >= 3 {
                        self.compare_ui.picking_faces = false;
                    }
                    self.recompute_compare_report();
                } else {
                    self.compare_ui.pending_pick_side = ComparePickSide::RefA;
                    self.status = "Pick a face on Reference A first.".to_owned();
                }
            }
        }
        self.refresh_compare_highlight();
        self.mark_dirty();
    }

    pub(crate) fn swap_compare_meshes(&mut self) {
        if self.compare_ui.external_b.is_some() {
            return;
        }
        let (a, b) = (
            self.compare_ui.ref_instance_id,
            self.compare_ui.cmp_instance_id,
        );
        self.compare_ui.ref_instance_id = b;
        self.compare_ui.cmp_instance_id = a;
        self.compare_ui.bvh_a_cache = None;
        self.compare_ui.pending_face_a = None;
        self.compare_ui.pending_pick_side = ComparePickSide::RefA;
        self.compare_ui.hovered_tri = None;
        self.compare_ui.hovered_pick = None;
        for pair in &mut self.compare_ui.face_pairs {
            std::mem::swap(&mut pair.face_a, &mut pair.face_b);
        }
        self.recompute_compare_report();
        self.refresh_compare_highlight();
    }

    pub(crate) fn apply_compare_alignment_to_bed(&mut self) {
        if self.compare_ui.external_b.is_some() {
            return;
        }
        let Some(cmp_id) = self.compare_ui.cmp_instance_id else {
            return;
        };
        let Some(pair) = self.resolve_compare_pair() else {
            return;
        };
        let can_edit = self
            .job
            .instance(cmp_id)
            .is_some_and(|i| !i.locked && i.constraint != RotationConstraint::Fixed);
        if !can_edit {
            self.status = "Compared part B is locked or has Fixed rotation.".to_owned();
            return;
        }
        let Some(new_tf) = aligned_bed_transform_b(&pair.bed_tf_a, &pair.tf_a, &pair.tf_b) else {
            self.status = "Could not invert reference display transform.".to_owned();
            return;
        };
        self.push_undo();
        if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == cmp_id) {
            inst.transform = new_tf;
        }
        self.euler_edit.remove(&cmp_id);
        self.mark_dirty();
        self.status = format!(
            "Applied '{}' alignment to '{}' on the build bed.",
            self.compare_ui.alignment.label(),
            pair.name_b
        );
    }

    pub(crate) fn draw_compare_modal(&mut self, ctx: &egui::Context) {
        if !self.compare_ui.open {
            return;
        }
        if self
            .compare_ui
            .ref_instance_id
            .is_none_or(|id| self.job.instance(id).is_none())
        {
            self.close_compare_studio();
            return;
        }

        let mut open = self.compare_ui.open;
        let mut recompute = false;
        let mut refresh_hl = false;
        let mut do_swap = false;
        let mut do_frame = false;
        let mut do_load_ext = false;
        let mut do_clear_ext = false;
        let mut do_apply_bed = false;
        let mut do_replace_a = false;
        let mut do_copy = false;
        let mut remove_pair: Option<usize> = None;

        let instances: Vec<(InstanceId, String)> = self
            .job
            .instances
            .iter()
            .filter_map(|i| {
                let name = self.job.part(i.part_id)?.name.clone();
                Some((i.id, format!("#{} {}", i.id.0, name)))
            })
            .collect();

        let ref_label = self
            .compare_ui
            .ref_instance_id
            .and_then(|id| instances.iter().find(|(iid, _)| *iid == id))
            .map(|(_, l)| l.clone())
            .unwrap_or_else(|| "Select A...".to_owned());

        let cmp_label = if let Some((name, _)) = &self.compare_ui.external_b {
            format!("[File] {name}")
        } else {
            self.compare_ui
                .cmp_instance_id
                .and_then(|id| instances.iter().find(|(iid, _)| *iid == id))
                .map(|(_, l)| l.clone())
                .unwrap_or_else(|| "Select B...".to_owned())
        };

        let has_pair = self.compare_ui.external_b.is_some()
            || self.compare_ui.cmp_instance_id.is_some();
        let can_swap = self.compare_ui.external_b.is_none()
            && self.compare_ui.ref_instance_id.is_some()
            && self.compare_ui.cmp_instance_id.is_some();
        let can_apply_bed = self.compare_ui.external_b.is_none()
            && self.compare_ui.cmp_instance_id.is_some()
            && self.compare_ui.alignment != CompareAlignmentMode::BedPosition;

        const PANEL_W: f32 = 360.0;
        const CONTENT_W: f32 = 332.0;
        floating_tool_window(ctx, "Compare Meshes", &mut open, 86.0)
            .default_width(PANEL_W)
            .max_width(PANEL_W)
            .show(ctx, |ui| {
                ui.set_width(CONTENT_W);
                // --- 1. Meshes A / B ---
                ui.label(egui::RichText::new("Meshes").strong());
                ui.add_space(2.0);
                row(ui, "Reference A", |ui| {
                    egui::ComboBox::from_id_salt("compare_ref_combo")
                        .selected_text(&ref_label)
                        .width(190.0)
                        .truncate()
                        .show_ui(ui, |ui| {
                            for (iid, lbl) in &instances {
                                if ui
                                    .selectable_label(
                                        self.compare_ui.ref_instance_id == Some(*iid),
                                        lbl,
                                    )
                                    .clicked()
                                {
                                    self.compare_ui.ref_instance_id = Some(*iid);
                                    self.compare_ui.bvh_a_cache = None;
                                    self.compare_ui.face_pairs.clear();
                                    self.compare_ui.pending_face_a = None;
                                    self.compare_ui.pending_pick_side = ComparePickSide::RefA;
                                    recompute = true;
                                    refresh_hl = true;
                                    do_frame = true;
                                }
                            }
                        });
                });
                row(ui, "Compared B", |ui| {
                    egui::ComboBox::from_id_salt("compare_cmp_combo")
                        .selected_text(&cmp_label)
                        .width(190.0)
                        .truncate()
                        .show_ui(ui, |ui| {
                            for (iid, lbl) in &instances {
                                let selected = self.compare_ui.external_b.is_none()
                                    && self.compare_ui.cmp_instance_id == Some(*iid);
                                if ui.selectable_label(selected, lbl).clicked() {
                                    self.compare_ui.external_b = None;
                                    self.compare_ui.cmp_instance_id = Some(*iid);
                                    self.compare_ui.face_pairs.clear();
                                    self.compare_ui.pending_face_a = None;
                                    self.compare_ui.pending_pick_side = ComparePickSide::RefA;
                                    recompute = true;
                                    refresh_hl = true;
                                    do_frame = true;
                                }
                            }
                        });
                });
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled_ui(can_swap, |ui| button(ui, "Swap A ↔ B", Button::Small))
                        .inner
                        .clicked()
                    {
                        do_swap = true;
                    }
                    if button(ui, "Load B File...", Button::Small)
                        .backing_on_hover_text("Load an external STL, 3MF, or STEP file as Compared B")
                        .clicked()
                    {
                        do_load_ext = true;
                    }
                    if self.compare_ui.external_b.is_some()
                        && button(ui, "Use Bed Part", Button::Small).clicked()
                    {
                        do_clear_ext = true;
                    }
                });

                ui.separator();

                // --- 2. Alignment ---
                ui.label(egui::RichText::new("Alignment").strong());
                ui.add_space(2.0);
                if ui
                    .push_id("compare_align_seg", |ui| {
                        segmented_enum(
                            ui,
                            &mut self.compare_ui.alignment,
                            &[
                                (CompareAlignmentMode::OriginToOrigin, "Origin"),
                                (CompareAlignmentMode::BBoxCenter, "BBox"),
                                (CompareAlignmentMode::BedPosition, "Bed"),
                                (CompareAlignmentMode::AlignFaces, "Face(s)"),
                            ],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    })
                    .inner
                {
                    if self.compare_ui.alignment == CompareAlignmentMode::AlignFaces
                        && self.compare_ui.face_pairs.is_empty()
                    {
                        self.compare_ui.picking_faces = true;
                        self.compare_ui.pending_pick_side = ComparePickSide::RefA;
                        self.compare_ui.pending_face_a = None;
                    } else if self.compare_ui.alignment != CompareAlignmentMode::AlignFaces {
                        self.compare_ui.picking_faces = false;
                        self.compare_ui.hovered_tri = None;
                        self.compare_ui.hovered_pick = None;
                    }
                    recompute = true;
                    refresh_hl = true;
                    do_frame = true;
                }

                if self.compare_ui.alignment == CompareAlignmentMode::AlignFaces
                    || !self.compare_ui.face_pairs.is_empty()
                {
                    ui.add_space(4.0);
                    let pick_lbl = if self.compare_ui.picking_faces {
                        format!(
                            "Picking: {} (Click Face)",
                            self.compare_ui.active_pick_side().label()
                        )
                    } else {
                        "Pick Face Pair".to_owned()
                    };
                    ui.horizontal(|ui| {
                        let tone = if self.compare_ui.picking_faces {
                            Button::Primary
                        } else {
                            Button::Small
                        };
                        if ui
                            .add_enabled_ui(has_pair, |ui| button(ui, &pick_lbl, tone))
                            .inner
                            .clicked()
                        {
                            self.compare_ui.picking_faces = !self.compare_ui.picking_faces;
                            if self.compare_ui.picking_faces {
                                self.compare_ui.alignment = CompareAlignmentMode::AlignFaces;
                                if self.compare_ui.pending_face_a.is_none() {
                                    self.compare_ui.pending_pick_side = ComparePickSide::RefA;
                                }
                            } else {
                                self.compare_ui.hovered_tri = None;
                                self.compare_ui.hovered_pick = None;
                            }
                            refresh_hl = true;
                        }
                        if !self.compare_ui.face_pairs.is_empty()
                            && button(ui, "Clear Pairs", Button::Small).clicked()
                        {
                            self.compare_ui.face_pairs.clear();
                            self.compare_ui.pending_face_a = None;
                            self.compare_ui.pending_pick_side = ComparePickSide::RefA;
                            recompute = true;
                            refresh_hl = true;
                        }
                    });
                    status_line(
                        ui,
                        if self.compare_ui.pending_face_a.is_some() {
                            "Step 2/2: Click the matching planar face on Compared B."
                        } else if self.compare_ui.picking_faces {
                            "Step 1/2: Click a planar face on Reference A (1–3 pairs)."
                        } else {
                            "1 pair = plane + center; 2 pairs = yaw; 3 pairs = corner lock."
                        },
                        StatusTone::Dim,
                    );

                    let pair_colors = [
                        egui::Color32::from_rgb(36, 184, 245),
                        egui::Color32::from_rgb(232, 72, 210),
                        egui::Color32::from_rgb(72, 218, 108),
                    ];
                    for (idx, pair) in self.compare_ui.face_pairs.iter_mut().enumerate() {
                        ui.horizontal(|ui| {
                            let col = pair_colors[idx % pair_colors.len()];
                            ui.label(
                                egui::RichText::new(format!("● Pair #{}", idx + 1))
                                    .small()
                                    .strong()
                                    .color(col),
                            );
                            if ui
                                .checkbox(&mut pair.flip_normal, "Flip N")
                                .backing_on_hover_text(
                                    "Off: align same outward normals (revision diff). On: align opposite mating faces.",
                                )
                                .changed()
                            {
                                recompute = true;
                                refresh_hl = true;
                            }
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    if ui.small_button("×").clicked() {
                                        remove_pair = Some(idx);
                                    }
                                },
                            );
                        });
                    }
                }

                if can_apply_bed {
                    ui.add_space(3.0);
                    if button(ui, "Apply B Alignment to Bed", Button::Small)
                        .backing_on_hover_text(
                            "Transform instance B on the build bed to match the current alignment",
                        )
                        .clicked()
                    {
                        do_apply_bed = true;
                    }
                }
                if self.compare_ui.external_b.is_some() {
                    ui.add_space(3.0);
                    if button(ui, "Replace A with B...", Button::Small)
                        .backing_on_hover_text(
                            "Replace Reference A in the build with this external file using the current alignment",
                        )
                        .clicked()
                    {
                        do_replace_a = true;
                    }
                }

                ui.separator();

                // --- 3. View & Heatmap ---
                ui.label(egui::RichText::new("View & Deviation").strong());
                ui.add_space(2.0);
                if ui
                    .push_id("compare_view_seg", |ui| {
                        segmented_enum(
                            ui,
                            &mut self.compare_ui.view_mode,
                            &[
                                (CompareViewMode::DeviationHeatmap, "Heatmap"),
                                (CompareViewMode::Overlay, "Overlay"),
                                (CompareViewMode::ReferenceOnly, "Only A"),
                                (CompareViewMode::ComparedOnly, "Only B"),
                            ],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    })
                    .inner
                {
                    self.mark_dirty();
                }
                ui.horizontal_wrapped(|ui| {
                    if ui.checkbox(&mut self.compare_ui.ref_xray, "X-Ray A").changed() {
                        self.mark_dirty();
                    }
                    if ui
                        .checkbox(&mut self.compare_ui.show_origin_cross, "Origin Triad")
                        .changed()
                    {
                        self.mark_dirty();
                    }
                    if ui
                        .checkbox(&mut self.compare_ui.config.signed, "Signed")
                        .backing_on_hover_text("Inside A = negative (blue), outside A = positive (red)")
                        .changed()
                    {
                        recompute = true;
                    }
                });
                row(ui, "Tolerance", |ui| {
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.compare_ui.config.tolerance_mm)
                                .speed(0.02)
                                .range(0.005..=50.0)
                                .prefix("±")
                                .suffix(" mm"),
                        )
                        .changed()
                    {
                        recompute = true;
                    }
                });
                row(ui, "Scale Range", |ui| {
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.compare_ui.config.color_range_mm)
                                .speed(0.05)
                                .range(0.05..=200.0)
                                .prefix("±")
                                .suffix(" mm"),
                        )
                        .changed()
                    {
                        recompute = true;
                    }
                });

                // Diverging color legend bar (fixed width + painted labels to avoid egui window expansion loop)
                let (legend_rect, _) = ui.allocate_exact_size(
                    egui::vec2(CONTENT_W, 28.0),
                    egui::Sense::hover(),
                );
                let bar_rect = egui::Rect::from_min_size(
                    legend_rect.min,
                    egui::vec2(CONTENT_W, 12.0),
                );
                let step_w = bar_rect.width() / DEVIATION_BANDS as f32;
                for idx in 0..DEVIATION_BANDS {
                    let [r, g, b, _] = deviation_band_rgba(idx);
                    let seg = egui::Rect::from_min_max(
                        egui::pos2(bar_rect.left() + step_w * idx as f32, bar_rect.top()),
                        egui::pos2(bar_rect.left() + step_w * (idx + 1) as f32, bar_rect.bottom()),
                    );
                    ui.painter()
                        .rect_filled(seg, 0.0, egui::Color32::from_rgb(r, g, b));
                }
                let r_mm = self.compare_ui.config.color_range_mm;
                let t_mm = self.compare_ui.config.tolerance_mm;
                let label_y = bar_rect.bottom() + 2.0;
                let label_font = egui::FontId::proportional(11.0);
                let label_col = ui.visuals().weak_text_color();
                ui.painter().text(
                    egui::pos2(bar_rect.left(), label_y),
                    egui::Align2::LEFT_TOP,
                    format!("-{r_mm:.2}"),
                    label_font.clone(),
                    label_col,
                );
                ui.painter().text(
                    egui::pos2(bar_rect.center().x, label_y),
                    egui::Align2::CENTER_TOP,
                    format!("±{t_mm:.2} mm"),
                    label_font.clone(),
                    label_col,
                );
                ui.painter().text(
                    egui::pos2(bar_rect.right(), label_y),
                    egui::Align2::RIGHT_TOP,
                    format!("+{r_mm:.2}"),
                    label_font,
                    label_col,
                );

                ui.horizontal(|ui| {
                    if ui
                        .add_enabled_ui(has_pair, |ui| button(ui, "Recompute", Button::Primary))
                        .inner
                        .clicked()
                    {
                        recompute = true;
                    }
                    if self.compare_ui.report.is_some()
                        && button(ui, "Copy Report", Button::Small).clicked()
                    {
                        do_copy = true;
                    }
                });

                if let Some(err) = &self.compare_ui.last_error {
                    status_line(ui, err, StatusTone::Error);
                }

                // --- 4. Summary Metrics ---
                if let Some(rep) = &self.compare_ui.report {
                    ui.separator();
                    let s = &rep.stats;
                    ui.label(egui::RichText::new("Summary").strong());
                    let vol_a = s.volume_a_mm3 / 1000.0;
                    let vol_b = s.volume_b_mm3 / 1000.0;
                    let area_a = s.area_a_mm2 / 100.0;
                    let area_b = s.area_b_mm2 / 100.0;
                    egui::Grid::new("compare_stats_grid")
                        .num_columns(4)
                        .spacing([8.0, 3.0])
                        .show(ui, |ui| {
                            ui.label(egui::RichText::new("").small());
                            ui.label(egui::RichText::new("A").small().strong());
                            ui.label(egui::RichText::new("B").small().strong());
                            ui.label(egui::RichText::new("Δ (B-A)").small().strong());
                            ui.end_row();

                            ui.label(egui::RichText::new("Vol (cm³)").small().weak());
                            ui.label(egui::RichText::new(format!("{vol_a:.2}")).small());
                            ui.label(egui::RichText::new(format!("{vol_b:.2}")).small());
                            ui.label(egui::RichText::new(format!("{:+.2}", vol_b - vol_a)).small());
                            ui.end_row();

                            ui.label(egui::RichText::new("Area (cm²)").small().weak());
                            ui.label(egui::RichText::new(format!("{area_a:.1}")).small());
                            ui.label(egui::RichText::new(format!("{area_b:.1}")).small());
                            ui.label(egui::RichText::new(format!("{:+.1}", area_b - area_a)).small());
                            ui.end_row();

                            ui.label(egui::RichText::new("Tris").small().weak());
                            ui.label(egui::RichText::new(format!("{}", s.tris_a)).small());
                            ui.label(egui::RichText::new(format!("{}", s.tris_b)).small());
                            let dt = s.tris_b as i64 - s.tris_a as i64;
                            ui.label(egui::RichText::new(format!("{dt:+}")).small());
                            ui.end_row();

                            ui.label(egui::RichText::new("X / Y / Z").small().weak());
                            ui.label(
                                egui::RichText::new(format!(
                                    "{:.1}×{:.1}×{:.1}",
                                    s.dims_a[0], s.dims_a[1], s.dims_a[2]
                                ))
                                .small(),
                            );
                            ui.label(
                                egui::RichText::new(format!(
                                    "{:.1}×{:.1}×{:.1}",
                                    s.dims_b[0], s.dims_b[1], s.dims_b[2]
                                ))
                                .small(),
                            );
                            ui.label(
                                egui::RichText::new(format!(
                                    "{:+.1},{:+.1},{:+.1}",
                                    s.dims_b[0] - s.dims_a[0],
                                    s.dims_b[1] - s.dims_a[1],
                                    s.dims_b[2] - s.dims_a[2],
                                ))
                                .small(),
                            );
                            ui.end_row();
                        });
                    ui.add_space(4.0);
                    status_line(
                        ui,
                        &format!(
                            "Min {:+.2} mm  •  Max {:+.2} mm  •  Mean {:.2} mm  •  RMS {:.2} mm",
                            s.min_signed_mm, s.max_signed_mm, s.mean_abs_mm, s.rms_mm
                        ),
                        StatusTone::Dim,
                    );
                    let tol_tone = if s.within_tol_pct >= 95.0 {
                        StatusTone::Dim
                    } else {
                        StatusTone::Warning
                    };
                    status_line(
                        ui,
                        &format!(
                            "Within ±{:.2} mm: {:.1}% of surface area",
                            rep.config.tolerance_mm, s.within_tol_pct
                        ),
                        tol_tone,
                    );
                }
            });

        if let Some(idx) = remove_pair {
            if idx < self.compare_ui.face_pairs.len() {
                self.compare_ui.face_pairs.remove(idx);
            }
            recompute = true;
            refresh_hl = true;
        }
        if do_swap {
            self.swap_compare_meshes();
        }
        if do_load_ext
            && let Some(path) = rfd::FileDialog::new()
                .add_filter(
                    "3D Mesh / CAD",
                    &["stl", "STL", "3mf", "3MF", "step", "STEP", "stp", "STP", "x_t", "X_T", "p_t", "P_T"],
                )
                .pick_file()
        {
            match crate::app::load_external_mesh_items(&path) {
                Ok(items) => {
                    let Some((name, mesh)) = items.into_iter().next() else {
                        self.compare_ui.last_error = Some("File contained no meshes.".to_owned());
                        return;
                    };
                    self.compare_ui.external_b = Some((name.clone(), mesh));
                    self.compare_ui.face_pairs.clear();
                    self.compare_ui.pending_face_a = None;
                    self.compare_ui.pending_pick_side = ComparePickSide::RefA;
                    self.compare_ui.last_error = None;
                    self.recompute_compare_report();
                    self.refresh_compare_highlight();
                    self.frame_compare_studio();
                    self.status = format!("Loaded external Compared B: {name}");
                }
                Err(e) => {
                    self.compare_ui.last_error = Some(e.clone());
                    self.status = e;
                }
            }
        }
        if do_clear_ext {
            self.compare_ui.external_b = None;
            self.compare_ui.face_pairs.clear();
            self.compare_ui.pending_face_a = None;
            self.compare_ui.pending_pick_side = ComparePickSide::RefA;
            recompute = true;
            refresh_hl = true;
            do_frame = true;
        }
        if do_apply_bed {
            self.apply_compare_alignment_to_bed();
        }
        if do_replace_a
            && let Some(ref_id) = self.compare_ui.ref_instance_id
            && let Some((ext_name, ext_mesh)) = self.compare_ui.external_b.clone()
            && let Some(pair) = self.resolve_compare_pair()
        {
            let align = match self.compare_ui.alignment {
                CompareAlignmentMode::OriginToOrigin => {
                    nestcraft_core::model::ReplaceAlignment::OriginToOrigin
                }
                CompareAlignmentMode::BBoxCenter => {
                    nestcraft_core::model::ReplaceAlignment::BBoxCenter
                }
                CompareAlignmentMode::BedPosition | CompareAlignmentMode::AlignFaces => {
                    aligned_bed_transform_b(&IDENTITY_TRANSFORM, &pair.tf_a, &pair.tf_b)
                        .map_or(
                            nestcraft_core::model::ReplaceAlignment::OriginToOrigin,
                            nestcraft_core::model::ReplaceAlignment::RelativeTransform,
                        )
                }
            };
            self.close_compare_studio();
            self.open_replace_part_with_mesh(ref_id, ext_name, ext_mesh, align);
            return;
        }
        if do_copy && let Some(rep) = &self.compare_ui.report {
            let s = &rep.stats;
            let text = format!(
                "Compare Meshes ({})\n\
                 Vol A: {:.2} cm³, Vol B: {:.2} cm³ (Δ {:+.2} cm³)\n\
                 Area A: {:.1} cm², Area B: {:.1} cm² (Δ {:+.1} cm²)\n\
                 Tris A: {}, Tris B: {}\n\
                 Min: {:+.3} mm, Max: {:+.3} mm, Max |d|: {:.3} mm\n\
                 Mean |d|: {:.3} mm, RMS: {:.3} mm\n\
                 Within ±{:.3} mm: {:.1}%\n",
                rep.alignment.label(),
                s.volume_a_mm3 / 1000.0,
                s.volume_b_mm3 / 1000.0,
                (s.volume_b_mm3 - s.volume_a_mm3) / 1000.0,
                s.area_a_mm2 / 100.0,
                s.area_b_mm2 / 100.0,
                (s.area_b_mm2 - s.area_a_mm2) / 100.0,
                s.tris_a,
                s.tris_b,
                s.min_signed_mm,
                s.max_signed_mm,
                s.max_abs_mm,
                s.mean_abs_mm,
                s.rms_mm,
                rep.config.tolerance_mm,
                s.within_tol_pct,
            );
            ctx.copy_text(text);
            self.status = "Copied mesh comparison report to clipboard.".to_owned();
        }
        if recompute {
            self.recompute_compare_report();
        }
        if refresh_hl {
            self.refresh_compare_highlight();
        }
        if do_frame {
            self.frame_compare_studio();
        }
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            if self.compare_ui.picking_faces || self.compare_ui.pending_face_a.is_some() {
                self.compare_ui.picking_faces = false;
                self.compare_ui.pending_face_a = None;
                self.compare_ui.pending_pick_side = ComparePickSide::RefA;
                self.compare_ui.hovered_tri = None;
                self.compare_ui.hovered_pick = None;
                self.refresh_compare_highlight();
                self.status = "Cancelled face picking.".to_owned();
            } else {
                open = false;
            }
        }
        if !open {
            self.close_compare_studio();
        }
    }
}
