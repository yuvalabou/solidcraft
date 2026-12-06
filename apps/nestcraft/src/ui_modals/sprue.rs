//! SLS Sprue Studio: isolated part/cluster viewport, interactive surface point picking,
//! live tapered breakaway branch ("splinter") sizing, Wheel & Tree runner layouts,
//! auto-clearance spacing, optional 3D ID tag, and automatic `PartGroup` creation.

use crate::app::NestCraftApp;
use crate::viewport;
use nestcraft_core::label::GlobalAxisSide;
use nestcraft_core::model::InstanceId;
use nestcraft_core::sprue::{
    SprueAnchor, SprueConfig, SprueLayout, TreePattern, WheelHubStyle, compute_sprue_preview,
    create_sprue_cluster,
};
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Surface};
use solidcraft_ui_kit::{
    Button, Segments, StatusTone, button, checkbox_row, row, segmented, status_line,
};
use solidcraft_viewport::Camera;

#[derive(Debug, Clone)]
pub(crate) struct SprueUiState {
    pub(crate) open: bool,
    pub(crate) target_instance_id: Option<InstanceId>,
    pub(crate) prev_camera: Option<Camera>,
    pub(crate) hud_rect: Option<egui::Rect>,
    /// `0` = Part & Anchor focus, `1` = Full Cluster preview.
    pub(crate) view_mode_idx: usize,
    pub(crate) show_preview: bool,
    /// `0` = Pick on Part, `1` = Global XYZ Side.
    pub(crate) placement_mode_idx: usize,
    pub(crate) global_side: GlobalAxisSide,
    pub(crate) picked_world_point: Option<[f32; 3]>,
    pub(crate) picked_world_normal: Option<[f32; 3]>,
    pub(crate) snap_to_global_xyz: bool,
    pub(crate) connection_diameter_mm: f32,
    pub(crate) ending_diameter_mm: f32,
    pub(crate) branch_length_mm: f32,
    pub(crate) embed_mm: f32,
    pub(crate) connect_spine: bool,
    /// `0` = Wheel, `1` = Tree.
    pub(crate) layout_idx: usize,
    /// `0` = Solid Post, `1` = Open Ring.
    pub(crate) wheel_hub_idx: usize,
    pub(crate) wheel_tiers: usize,
    /// `0` = 1-Sided, `1` = 2-Sided, `2` = 4-Way.
    pub(crate) tree_pattern_idx: usize,
    pub(crate) copies: usize,
    pub(crate) spine_diameter_mm: f32,
    pub(crate) auto_spacing: bool,
    pub(crate) part_gap_mm: f32,
    pub(crate) manual_spacing_mm: f32,
    pub(crate) label_enabled: bool,
    pub(crate) label_text: String,
    pub(crate) label_depth_mm: f32,
    pub(crate) group_name: String,
    pub(crate) group_name_edited: bool,
}

impl Default for SprueUiState {
    fn default() -> Self {
        Self {
            open: false,
            target_instance_id: None,
            prev_camera: None,
            hud_rect: None,
            view_mode_idx: 1,
            show_preview: true,
            placement_mode_idx: 0,
            global_side: GlobalAxisSide::NegX,
            picked_world_point: None,
            picked_world_normal: None,
            snap_to_global_xyz: false,
            connection_diameter_mm: 1.2,
            ending_diameter_mm: 2.5,
            branch_length_mm: 6.0,
            embed_mm: 0.6,
            connect_spine: true,
            layout_idx: 0,
            wheel_hub_idx: 0,
            wheel_tiers: 1,
            tree_pattern_idx: 1,
            copies: 6,
            spine_diameter_mm: 4.0,
            auto_spacing: true,
            part_gap_mm: 2.5,
            manual_spacing_mm: 12.0,
            label_enabled: true,
            label_text: String::new(),
            label_depth_mm: 0.6,
            group_name: String::new(),
            group_name_edited: false,
        }
    }
}

impl SprueUiState {
    /// Build a [`SprueConfig`] reflecting current UI controls.
    pub(crate) fn build_config(&self) -> SprueConfig {
        let anchor = if self.placement_mode_idx == 0
            && let (Some(pt), Some(n)) = (self.picked_world_point, self.picked_world_normal)
        {
            SprueAnchor::PickedSurface {
                world_point: pt,
                world_normal: n,
                snap_to_global_xyz: self.snap_to_global_xyz,
            }
        } else {
            SprueAnchor::GlobalSide(self.global_side)
        };

        let layout = if self.layout_idx == 0 {
            let hub_style = if self.wheel_hub_idx == 1 {
                WheelHubStyle::OpenRing
            } else {
                WheelHubStyle::SolidPost
            };
            SprueLayout::Wheel {
                hub_style,
                tiers: self.wheel_tiers.clamp(1, 10),
            }
        } else {
            let pattern = match self.tree_pattern_idx {
                0 => TreePattern::OneSided,
                2 => TreePattern::FourWay,
                _ => TreePattern::TwoSided,
            };
            SprueLayout::Tree { pattern }
        };

        SprueConfig {
            anchor,
            connection_diameter_mm: self.connection_diameter_mm,
            ending_diameter_mm: self.ending_diameter_mm,
            branch_length_mm: self.branch_length_mm,
            embed_mm: self.embed_mm,
            connect_spine: self.connect_spine,
            spine_diameter_mm: self.spine_diameter_mm,
            layout,
            copies: self.copies.clamp(1, 200),
            part_gap_mm: self.part_gap_mm,
            auto_spacing: self.auto_spacing,
            manual_spacing_mm: self.manual_spacing_mm,
            label_enabled: self.label_enabled,
            label_text: self.label_text.clone(),
            label_depth_mm: self.label_depth_mm,
            group_name: self.group_name.clone(),
        }
    }
}

impl NestCraftApp {
    pub(crate) fn open_sprue_studio(&mut self) {
        let primary_id = self
            .selected
            .filter(|id| self.selected_set.contains(id))
            .or_else(|| {
                self.job
                    .instances
                    .iter()
                    .find(|i| self.selected_set.contains(&i.id))
                    .map(|i| i.id)
            });
        let Some(target_id) = primary_id else {
            self.status = "Select a part to open Sprue Studio.".to_owned();
            return;
        };

        if self.error_inspect.is_some() {
            self.close_error_inspection();
        }
        if self.label_ui.open {
            self.close_labels_studio();
        }
        if self.measure_ui.open {
            self.close_measure_studio();
        }
        self.rotate_gizmo_open = false;
        self.drag_state = None;
        self.rotate_drag = None;
        self.clear_align_face_mode();
        self.zoom_rect_mode = false;
        self.zoom_rect = None;

        if !self.sprue_ui.open {
            self.sprue_ui.prev_camera = Some(self.camera);
        }
        let part_name = self
            .job
            .instances
            .iter()
            .find(|i| i.id == target_id)
            .and_then(|i| self.job.part(i.part_id))
            .map(|p| p.name.clone())
            .unwrap_or_else(|| "Part".to_owned());

        self.sprue_ui.target_instance_id = Some(target_id);
        self.sprue_ui.picked_world_point = None;
        self.sprue_ui.picked_world_normal = None;
        self.sprue_ui.show_preview = true;
        self.sprue_ui.label_text = part_name.chars().take(12).collect();
        self.sprue_ui.group_name_edited = false;
        self.sprue_ui.group_name = String::new();
        self.sprue_ui.open = true;

        self.frame_sprue_studio();
        self.mark_dirty();
        self.status = "Sprue Studio opened — click on the part to place the branch (Esc to exit).".to_owned();
    }

    pub(crate) fn close_sprue_studio(&mut self) {
        if !self.sprue_ui.open {
            return;
        }
        if let Some(prev_cam) = self.sprue_ui.prev_camera.take() {
            self.camera = prev_cam;
        }
        self.sprue_ui.open = false;
        self.sprue_ui.hud_rect = None;
        self.clear_align_face_mode();
        self.mark_dirty();
        self.status = "Exited Sprue Studio.".to_owned();
    }

    pub(crate) fn frame_sprue_studio(&mut self) {
        let Some(target_id) = self.sprue_ui.target_instance_id else {
            return;
        };
        if self.sprue_ui.view_mode_idx == 1 {
            let cfg = self.sprue_ui.build_config();
            if let Ok(prev) = compute_sprue_preview(
                &self.job,
                target_id,
                &cfg,
                Some(solidcraft_look::fonts::PLEX_SANS),
            ) {
                viewport::frame_camera_on_bounds(&mut self.camera, prev.bounds, 1.35);
                return;
            }
        }
        if let Some(inst) = self.job.instances.iter().find(|i| i.id == target_id)
            && let Some(proto) = self.job.part(inst.part_id)
        {
            let wb = proto.mesh.world_bounds(&inst.transform);
            viewport::frame_camera_on_bounds(&mut self.camera, wb, 1.5);
        }
    }

    pub(crate) fn draw_sprue_modal(&mut self, ctx: &egui::Context) {
        if !self.sprue_ui.open {
            return;
        }
        let Some(target_id) = self.sprue_ui.target_instance_id else {
            self.close_sprue_studio();
            return;
        };
        if !self.job.instances.iter().any(|i| i.id == target_id) {
            self.close_sprue_studio();
            return;
        }

        let mut open = self.sprue_ui.open;
        let mut apply = false;
        let mut exit = false;
        let mut preview_changed = false;
        let mut reframe = false;

        let content = ctx.content_rect();
        let anchor_pos = egui::pos2(content.right() - 16.0, content.top() + 92.0);

        let cfg_snapshot = self.sprue_ui.build_config();
        let metrics_opt = compute_sprue_preview(
            &self.job,
            target_id,
            &cfg_snapshot,
            Some(solidcraft_look::fonts::PLEX_SANS),
        )
        .ok()
        .map(|p| p.metrics);

        Container::new(ctx, Surface::Window)
            .window("Sprue Tree Studio")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .movable(true)
            .pivot(egui::Align2::RIGHT_TOP)
            .default_pos(anchor_pos)
            .show(ctx, |ui| {
                ui.set_min_width(340.0);

                // --- Anchor Point & Direction ---
                let prev_place = self.sprue_ui.placement_mode_idx;
                row(ui, "Anchor", |ui| {
                    ui.push_id("sprue_place_seg", |ui| {
                        segmented(
                            ui,
                            &mut self.sprue_ui.placement_mode_idx,
                            &["Pick on Part", "Global XYZ Side"],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    })
                    .inner
                });
                if self.sprue_ui.placement_mode_idx != prev_place {
                    preview_changed = true;
                }

                if self.sprue_ui.placement_mode_idx == 0 {
                    if let Some(pt) = self.sprue_ui.picked_world_point {
                        status_line(
                            ui,
                            &format!(
                                "Picked: X {:.1}, Y {:.1}, Z {:.1} mm (click part to move)",
                                pt[0], pt[1], pt[2]
                            ),
                            StatusTone::Dim,
                        );
                    } else {
                        status_line(
                            ui,
                            "Click anywhere on the part to set the branch point.",
                            StatusTone::Warning,
                        );
                    }
                    if checkbox_row(
                        ui,
                        "sprue_snap_xyz",
                        "Snap branch direction to Global XYZ",
                        self.sprue_ui.snap_to_global_xyz,
                    ) {
                        self.sprue_ui.snap_to_global_xyz = !self.sprue_ui.snap_to_global_xyz;
                        preview_changed = true;
                    }
                } else {
                    row(ui, "Global Side", |ui| {
                        ui.vertical(|ui| {
                            ui.horizontal(|ui| {
                                for side in [
                                    GlobalAxisSide::NegX,
                                    GlobalAxisSide::PosX,
                                    GlobalAxisSide::NegY,
                                ] {
                                    let tone = if self.sprue_ui.global_side == side {
                                        Button::Primary
                                    } else {
                                        Button::Small
                                    };
                                    if button(ui, side.label(), tone).clicked() {
                                        self.sprue_ui.global_side = side;
                                        preview_changed = true;
                                    }
                                }
                            });
                            ui.horizontal(|ui| {
                                for side in [
                                    GlobalAxisSide::PosY,
                                    GlobalAxisSide::PosZ,
                                    GlobalAxisSide::NegZ,
                                ] {
                                    let tone = if self.sprue_ui.global_side == side {
                                        Button::Primary
                                    } else {
                                        Button::Small
                                    };
                                    if button(ui, side.label(), tone).clicked() {
                                        self.sprue_ui.global_side = side;
                                        preview_changed = true;
                                    }
                                }
                            });
                        });
                    });
                }

                ui.separator();

                // --- Branch ("Splinter") Dimensions ---
                row(ui, "Connection Ø", |ui| {
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.sprue_ui.connection_diameter_mm)
                                .range(0.4..=15.0)
                                .speed(0.05)
                                .suffix(" mm"),
                        )
                        .backing_on_hover_text("Thin breakaway gate diameter right at the part surface")
                        .changed()
                    {
                        preview_changed = true;
                    }
                });
                row(ui, "Ending Ø", |ui| {
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.sprue_ui.ending_diameter_mm)
                                .range(0.4..=20.0)
                                .speed(0.05)
                                .suffix(" mm"),
                        )
                        .backing_on_hover_text("Branch diameter at the spine / far end")
                        .changed()
                    {
                        preview_changed = true;
                    }
                });
                row(ui, "Branch Length", |ui| {
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.sprue_ui.branch_length_mm)
                                .range(1.0..=100.0)
                                .speed(0.2)
                                .suffix(" mm"),
                        )
                        .backing_on_hover_text("Exposed splinter length from the part surface to the spine/tip")
                        .changed()
                    {
                        preview_changed = true;
                    }
                });
                row(ui, "Part Embed", |ui| {
                    if ui
                        .add(
                            egui::DragValue::new(&mut self.sprue_ui.embed_mm)
                                .range(0.0..=5.0)
                                .speed(0.05)
                                .suffix(" mm"),
                        )
                        .backing_on_hover_text("Penetration depth into the part surface for clean sintering fusion")
                        .changed()
                    {
                        preview_changed = true;
                    }
                });

                ui.separator();

                // --- Multiplication & Spine Layout ---
                row(ui, "Copies", |ui| {
                    ui.horizontal(|ui| {
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.sprue_ui.copies)
                                    .range(1..=200)
                                    .speed(0.2)
                                    .prefix("×"),
                            )
                            .changed()
                        {
                            preview_changed = true;
                        }
                        for preset in [1usize, 4, 6, 8, 12] {
                            let lbl = if preset == 1 {
                                "1".to_owned()
                            } else {
                                format!("×{preset}")
                            };
                            let tone = if self.sprue_ui.copies == preset {
                                Button::Primary
                            } else {
                                Button::Small
                            };
                            if button(ui, &lbl, tone).clicked() {
                                self.sprue_ui.copies = preset;
                                preview_changed = true;
                            }
                        }
                    });
                });

                if checkbox_row(
                    ui,
                    "sprue_connect_spine",
                    "Connect all with Spine / Hub",
                    self.sprue_ui.connect_spine,
                ) {
                    self.sprue_ui.connect_spine = !self.sprue_ui.connect_spine;
                    preview_changed = true;
                }

                if self.sprue_ui.connect_spine {
                    let prev_layout = self.sprue_ui.layout_idx;
                    row(ui, "Cluster Layout", |ui| {
                        ui.push_id("sprue_layout_seg", |ui| {
                            segmented(
                                ui,
                                &mut self.sprue_ui.layout_idx,
                                &["Wheel (Radial)", "Tree (Spine)"],
                                Segments {
                                    dense: true,
                                    ..Default::default()
                                },
                            )
                        })
                        .inner
                    });
                    if self.sprue_ui.layout_idx != prev_layout {
                        preview_changed = true;
                        reframe = true;
                    }

                    if self.sprue_ui.layout_idx == 0 {
                        let prev_hub = self.sprue_ui.wheel_hub_idx;
                        row(ui, "Hub Style", |ui| {
                            ui.push_id("sprue_hub_seg", |ui| {
                                segmented(
                                    ui,
                                    &mut self.sprue_ui.wheel_hub_idx,
                                    &["Solid Post", "Open Ring"],
                                    Segments {
                                        dense: true,
                                        ..Default::default()
                                    },
                                )
                            })
                            .inner
                        });
                        if self.sprue_ui.wheel_hub_idx != prev_hub {
                            preview_changed = true;
                        }

                        row(ui, "Wheel Tiers", |ui| {
                            if ui
                                .add(
                                    egui::DragValue::new(&mut self.sprue_ui.wheel_tiers)
                                        .range(1..=10)
                                        .speed(0.1),
                                )
                                .backing_on_hover_text("Number of stacked radial wheel layers")
                                .changed()
                            {
                                preview_changed = true;
                            }
                        });
                    } else {
                        let prev_pat = self.sprue_ui.tree_pattern_idx;
                        row(ui, "Tree Pattern", |ui| {
                            ui.push_id("sprue_tree_pat_seg", |ui| {
                                segmented(
                                    ui,
                                    &mut self.sprue_ui.tree_pattern_idx,
                                    &["1-Sided", "2-Sided", "4-Way"],
                                    Segments {
                                        dense: true,
                                        ..Default::default()
                                    },
                                )
                            })
                            .inner
                        });
                        if self.sprue_ui.tree_pattern_idx != prev_pat {
                            preview_changed = true;
                        }
                    }

                    row(ui, "Spine Ø", |ui| {
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.sprue_ui.spine_diameter_mm)
                                    .range(1.0..=25.0)
                                    .speed(0.1)
                                    .suffix(" mm"),
                            )
                            .backing_on_hover_text("Diameter of the central spine post or open ring tube")
                            .changed()
                        {
                            preview_changed = true;
                        }
                    });
                }

                // --- Spacing / Auto-Clearance ---
                if self.sprue_ui.connect_spine
                    && checkbox_row(
                        ui,
                        "sprue_auto_space",
                        "Auto-Clearance Spacing",
                        self.sprue_ui.auto_spacing,
                    )
                {
                    self.sprue_ui.auto_spacing = !self.sprue_ui.auto_spacing;
                    if !self.sprue_ui.auto_spacing
                        && let Some(m) = metrics_opt
                    {
                        self.sprue_ui.manual_spacing_mm = m.effective_spacing_mm;
                    }
                    preview_changed = true;
                }

                if self.sprue_ui.auto_spacing || !self.sprue_ui.connect_spine {
                    row(ui, "Part Gap", |ui| {
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.sprue_ui.part_gap_mm)
                                    .range(0.2..=100.0)
                                    .speed(0.2)
                                    .suffix(" mm"),
                            )
                            .backing_on_hover_text("Minimum powder-removal gap between neighboring parts")
                            .changed()
                        {
                            preview_changed = true;
                        }
                    });
                } else {
                    let lbl = if self.sprue_ui.layout_idx == 0 {
                        "Hub Radius"
                    } else {
                        "Row Pitch"
                    };
                    row(ui, lbl, |ui| {
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.sprue_ui.manual_spacing_mm)
                                    .range(1.0..=500.0)
                                    .speed(0.25)
                                    .suffix(" mm"),
                            )
                            .changed()
                        {
                            preview_changed = true;
                        }
                    });
                }

                // --- Optional 3D Label Tag on Spine/Hub ---
                if self.sprue_ui.connect_spine {
                    ui.separator();
                    if checkbox_row(
                        ui,
                        "sprue_label_en",
                        "Add 3D ID Tag on Spine",
                        self.sprue_ui.label_enabled,
                    ) {
                        self.sprue_ui.label_enabled = !self.sprue_ui.label_enabled;
                        preview_changed = true;
                    }
                    if self.sprue_ui.label_enabled {
                        row(ui, "Tag Text", |ui| {
                            if ui
                                .add(
                                    egui::TextEdit::singleline(&mut self.sprue_ui.label_text)
                                        .desired_width(180.0),
                                )
                                .changed()
                            {
                                preview_changed = true;
                            }
                        });
                        row(ui, "Emboss Depth", |ui| {
                            if ui
                                .add(
                                    egui::DragValue::new(&mut self.sprue_ui.label_depth_mm)
                                        .range(0.2..=3.0)
                                        .speed(0.05)
                                        .suffix(" mm"),
                                )
                                .changed()
                            {
                                preview_changed = true;
                            }
                        });
                    }
                }

                ui.separator();
                row(ui, "Group Name", |ui| {
                    if ui
                        .add(
                            egui::TextEdit::singleline(&mut self.sprue_ui.group_name)
                                .hint_text("Auto (e.g. Sprue Wheel: Part ×6)")
                                .desired_width(190.0),
                        )
                        .changed()
                    {
                        self.sprue_ui.group_name_edited = true;
                    }
                });

                if let Some(m) = metrics_opt {
                    status_line(
                        ui,
                        &format!(
                            "Cluster: {:.1}×{:.1}×{:.1} mm · ×{} · Branch {:.1} mm",
                            m.cluster_size_mm[0],
                            m.cluster_size_mm[1],
                            m.cluster_size_mm[2],
                            m.part_count,
                            m.effective_branch_length_mm,
                        ),
                        StatusTone::Dim,
                    );
                }

                ui.separator();
                ui.horizontal(|ui| {
                    let apply_lbl = if self.sprue_ui.connect_spine {
                        if self.sprue_ui.layout_idx == 0 {
                            format!("Create Wheel (×{})", self.sprue_ui.copies)
                        } else {
                            format!("Create Tree (×{})", self.sprue_ui.copies)
                        }
                    } else if self.sprue_ui.copies > 1 {
                        format!("Create ×{} Splinters", self.sprue_ui.copies)
                    } else {
                        "Create Splinter".to_owned()
                    };
                    if button(ui, &apply_lbl, Button::Primary).clicked() {
                        apply = true;
                    }
                    if button(ui, "Cancel (Esc)", Button::Small).clicked() {
                        exit = true;
                    }
                });
            });

        if preview_changed {
            self.mark_dirty();
        }
        if reframe {
            self.frame_sprue_studio();
        }

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            exit = true;
        }

        if apply {
            self.apply_sprue_cluster();
        } else if exit || !open {
            self.close_sprue_studio();
        }
    }

    pub(crate) fn apply_sprue_cluster(&mut self) {
        let Some(target_id) = self.sprue_ui.target_instance_id else {
            return;
        };
        self.push_undo();
        let cfg = self.sprue_ui.build_config();
        match create_sprue_cluster(
            &mut self.job,
            target_id,
            &cfg,
            Some(solidcraft_look::fonts::PLEX_SANS),
        ) {
            Ok(res) => {
                self.selected_set.clear();
                for &id in &res.part_instance_ids {
                    self.selected_set.insert(id);
                }
                self.selected_set.insert(res.sprue_instance_id);
                self.selected = Some(res.sprue_instance_id);
                self.selection_anchor = Some(res.sprue_instance_id);
                self.close_sprue_studio();
                self.status = format!(
                    "Created Sprue Group (×{} parts, {:.1}×{:.1}×{:.1} mm)",
                    res.metrics.part_count,
                    res.metrics.cluster_size_mm[0],
                    res.metrics.cluster_size_mm[1],
                    res.metrics.cluster_size_mm[2],
                );
            }
            Err(e) => {
                if let Some(snap) = self.undo_stack.pop() {
                    self.restore_snapshot(snap);
                }
                self.status = format!("Sprue creation failed: {e}");
            }
        }
    }
}
