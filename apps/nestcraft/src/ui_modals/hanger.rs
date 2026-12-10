//! AMT Blast Hanger Studio: isolated part viewport, interactive surface picking,
//! Closed Eyelet vs. Open Hook style, tapered breakaway stem sizing, and multi-copy rack preview.

use super::{copies_preset_row, dense_segmented_row, floating_tool_window, global_side_picker};
use crate::app::NestCraftApp;
use crate::viewport;
use nestcraft_core::hanger::{
    AmtHangerConfig, HangerAnchor, HangerPreview, HangerStyle, compute_hanger_preview,
    create_amt_hanger,
};
use nestcraft_core::label::GlobalAxisSide;
use nestcraft_core::model::InstanceId;
use solidcraft_ui_kit::container::BackingTooltipExt as _;
use solidcraft_ui_kit::{Button, StatusTone, button, checkbox_row, row, status_line};

#[derive(Debug, Clone)]
pub(crate) struct AmtHangerDialogState {
    pub(crate) open: bool,
    pub(crate) target_instance_id: Option<InstanceId>,
    pub(crate) cached_preview: Option<HangerPreview>,
    cached_for_pick: (Option<[f32; 3]>, Option<[f32; 3]>),
    pub(crate) show_preview: bool,
    /// `0` = Pick on Part, `1` = Global XYZ Side.
    pub(crate) placement_mode_idx: usize,
    pub(crate) global_side: GlobalAxisSide,
    pub(crate) picked_world_point: Option<[f32; 3]>,
    pub(crate) picked_world_normal: Option<[f32; 3]>,
    pub(crate) snap_to_global_xyz: bool,
    pub(crate) style: HangerStyle,
    pub(crate) hook_inner_diameter_mm: f32,
    pub(crate) ring_thickness_mm: f32,
    pub(crate) depth_mm: f32,
    pub(crate) stem_diameter_mm: f32,
    pub(crate) tip_diameter_mm: f32,
    pub(crate) stem_length_mm: f32,
    pub(crate) copies: usize,
    pub(crate) part_gap_mm: f32,
    pub(crate) group_name: String,
    pub(crate) last_error: Option<String>,
}

impl Default for AmtHangerDialogState {
    fn default() -> Self {
        let d = AmtHangerConfig::default();
        Self {
            open: false,
            target_instance_id: None,
            cached_preview: None,
            cached_for_pick: (None, None),
            show_preview: true,
            placement_mode_idx: 0,
            global_side: GlobalAxisSide::PosZ,
            picked_world_point: None,
            picked_world_normal: None,
            snap_to_global_xyz: false,
            style: d.style,
            hook_inner_diameter_mm: d.hook_inner_diameter_mm,
            ring_thickness_mm: d.ring_thickness_mm,
            depth_mm: d.depth_mm,
            stem_diameter_mm: d.stem_diameter_mm,
            tip_diameter_mm: d.tip_diameter_mm,
            stem_length_mm: d.stem_length_mm,
            copies: d.copies,
            part_gap_mm: d.part_gap_mm,
            group_name: String::new(),
            last_error: None,
        }
    }
}

impl AmtHangerDialogState {
    pub(crate) fn build_config(&self) -> AmtHangerConfig {
        let anchor = if self.placement_mode_idx == 0
            && let (Some(pt), Some(n)) = (self.picked_world_point, self.picked_world_normal)
        {
            HangerAnchor::PickedSurface {
                world_point: pt,
                world_normal: n,
                snap_to_global_xyz: self.snap_to_global_xyz,
            }
        } else {
            HangerAnchor::GlobalSide(self.global_side)
        };
        AmtHangerConfig {
            style: self.style,
            anchor,
            hook_inner_diameter_mm: self.hook_inner_diameter_mm,
            ring_thickness_mm: self.ring_thickness_mm,
            depth_mm: self.depth_mm,
            stem_diameter_mm: self.stem_diameter_mm,
            tip_diameter_mm: self.tip_diameter_mm,
            stem_length_mm: self.stem_length_mm,
            copies: self.copies.clamp(1, 50),
            part_gap_mm: self.part_gap_mm,
            group_name: self.group_name.clone(),
        }
    }
}

impl NestCraftApp {
    pub(crate) fn refresh_hanger_preview(&mut self) {
        let Some(target_id) = self.hanger_ui.target_instance_id else {
            self.hanger_ui.cached_preview = None;
            return;
        };
        let cfg = self.hanger_ui.build_config();
        self.hanger_ui.cached_preview = compute_hanger_preview(&self.job, target_id, &cfg).ok();
        self.hanger_ui.cached_for_pick = (
            self.hanger_ui.picked_world_point,
            self.hanger_ui.picked_world_normal,
        );
    }

    pub(crate) fn ensure_hanger_preview(&mut self) {
        let pick = (
            self.hanger_ui.picked_world_point,
            self.hanger_ui.picked_world_normal,
        );
        if self.hanger_ui.cached_preview.is_none() || self.hanger_ui.cached_for_pick != pick {
            self.refresh_hanger_preview();
        }
    }

    pub(crate) fn open_amt_hanger_dialog(&mut self) {
        let Some(target_id) = self.ordered_selected_ids().into_iter().next() else {
            self.status = "Select one or more parts to create an AMT blast hanger.".to_owned();
            return;
        };
        self.enter_isolated_studio();
        self.hanger_ui.target_instance_id = Some(target_id);
        self.hanger_ui.picked_world_point = None;
        self.hanger_ui.picked_world_normal = None;
        self.hanger_ui.show_preview = true;
        self.hanger_ui.last_error = None;
        self.hanger_ui.open = true;

        self.refresh_hanger_preview();
        self.frame_hanger_studio();
        self.mark_dirty();
        self.status = "AMT Blast Hanger Studio opened — click on the part to pick attachment surface (Esc to exit).".to_owned();
    }

    pub(crate) fn close_hanger_studio(&mut self) {
        if !self.hanger_ui.open {
            return;
        }
        self.close_active_studio();
        self.status = "Exited AMT Blast Hanger Studio.".to_owned();
    }

    pub(crate) fn frame_hanger_studio(&mut self) {
        self.ensure_hanger_preview();
        if let Some(prev) = &self.hanger_ui.cached_preview {
            viewport::frame_camera_on_bounds(&mut self.camera, prev.bounds, 1.35);
        } else if let Some(target_id) = self.hanger_ui.target_instance_id
            && let Some(inst) = self.job.instance(target_id)
            && let Some(proto) = self.job.part(inst.part_id)
        {
            let wb = proto.mesh.world_bounds(&inst.transform);
            viewport::frame_camera_on_bounds(&mut self.camera, wb, 1.5);
        }
    }

    pub(crate) fn apply_amt_hanger(&mut self) -> bool {
        let ids = if let Some(tid) = self.hanger_ui.target_instance_id {
            if self.selected_set.len() > 1 {
                self.ordered_selected_ids()
            } else {
                vec![tid]
            }
        } else {
            self.ordered_selected_ids()
        };
        if ids.is_empty() {
            self.hanger_ui.last_error = Some("No parts selected.".to_owned());
            return false;
        }
        let cfg = self.hanger_ui.build_config();
        self.push_undo();
        match create_amt_hanger(&mut self.job, &ids, &cfg) {
            Ok(res) => {
                self.close_active_studio();
                self.select_instances(&res.created_instance_ids);
                self.mark_dirty();
                self.hanger_ui.last_error = None;
                self.status = format!(
                    "Created AMT blast hanger with {} instance(s)",
                    res.created_instance_ids.len()
                );
                true
            }
            Err(e) => {
                self.undo_stack.pop();
                self.hanger_ui.last_error = Some(e.to_string());
                false
            }
        }
    }

    pub(crate) fn draw_amt_hanger_modal(&mut self, ctx: &egui::Context) {
        if !self.hanger_ui.open {
            return;
        }
        self.ensure_hanger_preview();

        let mut open = self.hanger_ui.open;
        let mut create_now = false;
        let mut close_now = false;
        let mut params_changed = false;
        let sel_count = self.selected_set.len();

        floating_tool_window(ctx, "AMT Blast Hanger Studio", &mut open, 92.0)
            .default_width(340.0)
            .show(ctx, |ui| {
                if let Some(err) = &self.hanger_ui.last_error {
                    status_line(ui, err, StatusTone::Error);
                    ui.add_space(4.0);
                }

                // ── Placement / Surface Selection ──────────────────────────
                ui.label(egui::RichText::new("Attachment Surface").strong());
                params_changed |= dense_segmented_row(
                    ui,
                    "hanger_place_mode",
                    "Placement",
                    &mut self.hanger_ui.placement_mode_idx,
                    &["Pick on Part", "Global XYZ Side"],
                );
                if self.hanger_ui.placement_mode_idx == 0 {
                    if let Some(pt) = self.hanger_ui.picked_world_point {
                        status_line(
                            ui,
                            &format!("Anchor: ({:.1}, {:.1}, {:.1}) mm", pt[0], pt[1], pt[2]),
                            StatusTone::Dim,
                        );
                    } else {
                        status_line(
                            ui,
                            "Click anywhere on the part in the 3D view (using +Z Top until picked)",
                            StatusTone::Dim,
                        );
                    }
                    if checkbox_row(
                        ui,
                        "hanger_snap_xyz",
                        "Snap stem to nearest XYZ axis",
                        self.hanger_ui.snap_to_global_xyz,
                    ) {
                        self.hanger_ui.snap_to_global_xyz = !self.hanger_ui.snap_to_global_xyz;
                        params_changed = true;
                    }
                } else {
                    params_changed |= global_side_picker(
                        ui,
                        &mut self.hanger_ui.global_side,
                        &[
                            [GlobalAxisSide::NegX, GlobalAxisSide::PosX, GlobalAxisSide::NegY],
                            [GlobalAxisSide::PosY, GlobalAxisSide::PosZ, GlobalAxisSide::NegZ],
                        ],
                    );
                }

                ui.separator();

                // ── Hanger Type & Dimensions ───────────────────────────────
                ui.label(egui::RichText::new("Hanger Type & Dimensions").strong());
                let mut style_idx = match self.hanger_ui.style {
                    HangerStyle::ClosedEyelet => 0,
                    HangerStyle::OpenHook => 1,
                };
                if dense_segmented_row(
                    ui,
                    "hanger_style_seg",
                    "Type",
                    &mut style_idx,
                    &["Closed Eyelet", "Open Hook"],
                ) {
                    self.hanger_ui.style = if style_idx == 1 {
                        HangerStyle::OpenHook
                    } else {
                        HangerStyle::ClosedEyelet
                    };
                    params_changed = true;
                }

                let mm_row = |ui: &mut egui::Ui, label: &str, val: &mut f32, min: f32, max: f32| {
                    let mut changed = false;
                    row(ui, label, |ui| {
                        if ui
                            .add(
                                egui::DragValue::new(val)
                                    .range(min..=max)
                                    .speed(0.2)
                                    .suffix(" mm"),
                            )
                            .changed()
                        {
                            changed = true;
                        }
                    });
                    changed
                };
                params_changed |= mm_row(ui, "Hook Inner Ø", &mut self.hanger_ui.hook_inner_diameter_mm, 2.0, 50.0);
                params_changed |= mm_row(ui, "Ring Thickness", &mut self.hanger_ui.ring_thickness_mm, 0.8, 20.0);
                params_changed |= mm_row(ui, "Ring Depth", &mut self.hanger_ui.depth_mm, 0.8, 20.0);
                params_changed |= mm_row(ui, "Stem Ø (hanger)", &mut self.hanger_ui.stem_diameter_mm, 0.6, 15.0);
                params_changed |= mm_row(ui, "Tip Ø (part)", &mut self.hanger_ui.tip_diameter_mm, 0.4, 15.0);
                params_changed |= mm_row(ui, "Stem Length", &mut self.hanger_ui.stem_length_mm, 1.0, 100.0);

                if sel_count <= 1 {
                    ui.separator();
                    ui.label(egui::RichText::new("Rack & Batch").strong());
                    params_changed |= copies_preset_row(
                        ui,
                        &mut self.hanger_ui.copies,
                        &[1, 2, 4, 6, 8, 12],
                    );
                    if self.hanger_ui.copies > 1 {
                        params_changed |= mm_row(ui, "Part Gap", &mut self.hanger_ui.part_gap_mm, 0.0, 100.0);
                    }
                }

                row(ui, "Group Name", |ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.hanger_ui.group_name)
                            .hint_text("Auto (AMT Hanger #...)")
                            .desired_width(160.0),
                    );
                });

                if checkbox_row(
                    ui,
                    "hanger_show_preview",
                    "Show Live Preview",
                    self.hanger_ui.show_preview,
                ) {
                    self.hanger_ui.show_preview = !self.hanger_ui.show_preview;
                    self.mark_dirty();
                }

                ui.separator();
                ui.horizontal(|ui| {
                    let lbl = if sel_count <= 1 && self.hanger_ui.copies > 1 {
                        format!("Create Rack (×{})", self.hanger_ui.copies)
                    } else {
                        "Create Hanger".to_owned()
                    };
                    if button(ui, &lbl, Button::Primary)
                        .backing_on_hover_text("Attach hanger and group with selected part(s)")
                        .clicked()
                    {
                        create_now = true;
                    }
                    if button(ui, "Cancel", Button::Small).clicked() {
                        close_now = true;
                    }
                });
            });

        if params_changed {
            self.refresh_hanger_preview();
            self.mark_dirty();
        }
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            close_now = true;
        }
        if create_now {
            self.apply_amt_hanger();
        } else if close_now || !open {
            self.close_hanger_studio();
        }
    }
}
