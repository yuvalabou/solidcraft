use std::collections::HashSet;

use super::floating_tool_window;
use crate::app::*;
use nestcraft_core::firewall::{FirewallCandidate, FirewallConfig, FirewallWall, FirewallWallGrid};
use solidcraft_ui_kit::container::BackingTooltipExt as _;
use solidcraft_ui_kit::{Button, Segments, StatusTone, button, row, segmented, status_line};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum FirewallEditMode {
    #[default]
    DeleteWall,
    EraseVoxels,
    AddVoxels,
}

pub(crate) struct FirewallDialogState {
    pub(crate) open: bool,
    pub(crate) edit_mode: FirewallEditMode,
    pub(crate) brush_size_px: f32,
    pub(crate) add_target_wall: Option<FirewallWall>,
    pub(crate) active_add_stroke_wall: Option<FirewallWall>,
    pub(crate) edge_proximity_mm: f32,
    pub(crate) z_padding_mm: f32,
    pub(crate) wall_distances_mm: [f32; 4],
    pub(crate) group_name: String,
    pub(crate) candidates: Vec<FirewallCandidate>,
    pub(crate) wall_grids: [Option<FirewallWallGrid>; 4],
    pub(crate) next_candidate_id: usize,
    pub(crate) hovered_candidate_id: Option<usize>,
    pub(crate) hovered_voxels: HashSet<(FirewallWall, usize, usize)>,
    pub(crate) hovered_add_mode: bool,
    pub(crate) brush_undo: Vec<[Option<FirewallWallGrid>; 4]>,
    pub(crate) brush_stroke_snapshot: Option<[Option<FirewallWallGrid>; 4]>,
    pub(crate) error: Option<String>,
}

impl Default for FirewallDialogState {
    fn default() -> Self {
        let cfg = FirewallConfig::default();
        Self {
            open: false,
            edit_mode: FirewallEditMode::DeleteWall,
            brush_size_px: 36.0,
            add_target_wall: None,
            active_add_stroke_wall: None,
            edge_proximity_mm: cfg.edge_proximity_mm,
            z_padding_mm: cfg.z_padding_mm,
            wall_distances_mm: [4.0; 4],
            group_name: cfg.group_name,
            candidates: Vec::new(),
            wall_grids: [None, None, None, None],
            next_candidate_id: 1,
            hovered_candidate_id: None,
            hovered_voxels: HashSet::new(),
            hovered_add_mode: false,
            brush_undo: Vec::new(),
            brush_stroke_snapshot: None,
            error: None,
        }
    }
}

impl FirewallDialogState {
    pub(crate) fn total_voxel_count(&self) -> usize {
        self.wall_grids
            .iter()
            .flatten()
            .map(FirewallWallGrid::occupied_count)
            .sum()
    }
}

impl NestCraftApp {
    pub(crate) fn draw_firewall_modal(&mut self, ctx: &egui::Context) {
        if !self.firewall_ui.open {
            return;
        }

        let mut open = self.firewall_ui.open;
        let mut rebuild = false;
        let mut apply = false;
        let mut cancel = false;
        let mut do_undo = false;
        let mut mode_changed = false;
        let mut delete_id: Option<usize> = None;

        floating_tool_window(ctx, "Farsoon Firewall", &mut open, 120.0)
            .fixed_size(egui::vec2(330.0, 0.0))
            .show(ctx, |ui| {
                let mut mode_idx = match self.firewall_ui.edit_mode {
                    FirewallEditMode::DeleteWall => 0,
                    FirewallEditMode::EraseVoxels => 1,
                    FirewallEditMode::AddVoxels => 2,
                };
                if segmented(
                    ui,
                    &mut mode_idx,
                    &["Delete Wall", "Erase Voxels", "Add Voxels"],
                    Segments::default(),
                ) {
                    self.firewall_ui.edit_mode = match mode_idx {
                        1 => FirewallEditMode::EraseVoxels,
                        2 => FirewallEditMode::AddVoxels,
                        _ => FirewallEditMode::DeleteWall,
                    };
                    mode_changed = true;
                }

                let hint = match self.firewall_ui.edit_mode {
                    FirewallEditMode::DeleteWall => {
                        "Click any firewall wall in the 3D preview to delete it."
                    }
                    FirewallEditMode::EraseVoxels => {
                        "Click/drag square brush to erase 10×10 mm voxels (Ctrl/Alt adds)."
                    }
                    FirewallEditMode::AddVoxels => {
                        "Click/drag on a wall to add 10×10 mm voxels (Ctrl/Alt erases)."
                    }
                };
                status_line(ui, hint, StatusTone::Dim);

                if self.firewall_ui.edit_mode != FirewallEditMode::DeleteWall {
                    row(ui, "Brush size", |ui| {
                        ui.add(
                            egui::Slider::new(&mut self.firewall_ui.brush_size_px, 12.0..=128.0)
                                .suffix(" px"),
                        )
                        .backing_on_hover_text("Side length of the square voxel brush cursor");
                    });
                }

                if self.firewall_ui.edit_mode == FirewallEditMode::AddVoxels {
                    row(ui, "Target wall", |ui| {
                        let selected_label = match self.firewall_ui.add_target_wall {
                            None => "Auto (inward-facing)",
                            Some(w) => w.display_name(),
                        };
                        egui::ComboBox::from_id_salt("fw_add_target_wall")
                            .selected_text(selected_label)
                            .width(170.0)
                            .show_ui(ui, |ui| {
                                ui.selectable_value(
                                    &mut self.firewall_ui.add_target_wall,
                                    None,
                                    "Auto (inward-facing)",
                                );
                                for w in FirewallWall::ALL {
                                    ui.selectable_value(
                                        &mut self.firewall_ui.add_target_wall,
                                        Some(w),
                                        w.display_name(),
                                    );
                                }
                            });
                    });
                }

                row(ui, "Edge Proximity", |ui| {
                    let resp = ui
                        .add(
                            egui::DragValue::new(&mut self.firewall_ui.edge_proximity_mm)
                                .range(1.0..=150.0)
                                .speed(0.5)
                                .suffix(" mm"),
                        )
                        .backing_on_hover_text(
                            "Maximum distance from the allowed build area edge that triggers a firewall",
                        );
                    if resp.changed() {
                        rebuild = true;
                    }
                });

                row(ui, "Voxel Size", |ui| {
                    ui.label("10 × 10 mm");
                });

                row(ui, "Z Padding", |ui| {
                    let resp = ui
                        .add(
                            egui::DragValue::new(&mut self.firewall_ui.z_padding_mm)
                                .range(0.0..=25.0)
                                .speed(0.5)
                                .suffix(" mm"),
                        )
                        .backing_on_hover_text("Extra vertical padding around nearby part heights");
                    if resp.changed() {
                        rebuild = true;
                    }
                });

                row(ui, "Group Name", |ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.firewall_ui.group_name)
                            .desired_width(170.0),
                    );
                });

                let max_wall_dist = (self.job.wall_margin_mm - 1.0).max(0.0);
                ui.separator();
                ui.label(egui::RichText::new("Wall Distances (from allowed area)").small());
                for (idx, label) in [
                    (0, "Left (-X)"),
                    (1, "Right (+X)"),
                    (2, "Front (-Y)"),
                    (3, "Back (+Y)"),
                ] {
                    row(ui, label, |ui| {
                        let resp = ui
                            .add(
                                egui::DragValue::new(&mut self.firewall_ui.wall_distances_mm[idx])
                                    .range(0.0..=max_wall_dist)
                                    .speed(0.2)
                                    .suffix(" mm"),
                            )
                            .backing_on_hover_text(
                                "Outward distance from the allowed build area toward the chamber wall (further out = further from parts, less wall needed)",
                            );
                        if resp.changed() {
                            rebuild = true;
                        }
                    });
                }

                if let Some(err) = &self.firewall_ui.error {
                    status_line(ui, err, StatusTone::Error);
                } else if self.firewall_ui.candidates.is_empty() {
                    status_line(
                        ui,
                        "No parts within edge proximity (use Add Voxels or adjust proximity).",
                        StatusTone::Warning,
                    );
                } else {
                    status_line(
                        ui,
                        &format!(
                            "{} firewall instance(s) ready ({} voxels · 1.0 mm thick)",
                            self.firewall_ui.candidates.len(),
                            self.firewall_ui.total_voxel_count()
                        ),
                        StatusTone::Dim,
                    );
                }

                if !self.firewall_ui.candidates.is_empty() {
                    ui.separator();
                    egui::ScrollArea::vertical()
                        .max_height(150.0)
                        .show(ui, |ui| {
                            for cand in &self.firewall_ui.candidates {
                                let [bmin, bmax] = cand.bounds;
                                let dx = bmax[0] - bmin[0];
                                let dy = bmax[1] - bmin[1];
                                let dz = bmax[2] - bmin[2];
                                let w = dx.max(dy);
                                let area_cm2 = cand.area_mm2 / 100.0;
                                let hovered = self.firewall_ui.hovered_candidate_id == Some(cand.id);
                                ui.horizontal(|ui| {
                                    let label = format!(
                                        "#{} {} ({:.0}×{:.0} mm · {:.0} cm²)",
                                        cand.id,
                                        cand.wall.display_name(),
                                        w,
                                        dz,
                                        area_cm2
                                    );
                                    if hovered {
                                        ui.strong(label);
                                    } else {
                                        ui.label(label);
                                    }
                                    ui.with_layout(
                                        egui::Layout::right_to_left(egui::Align::Center),
                                        |ui| {
                                            if button(ui, "×", Button::Small)
                                                .backing_on_hover_text("Delete this firewall instance from preview")
                                                .clicked()
                                            {
                                                delete_id = Some(cand.id);
                                            }
                                        },
                                    );
                                });
                            }
                        });
                }

                ui.separator();
                ui.horizontal(|ui| {
                    ui.add_enabled_ui(!self.firewall_ui.candidates.is_empty(), |ui| {
                        if button(ui, "Create Firewall", Button::Primary).clicked() {
                            apply = true;
                        }
                    });
                    ui.add_enabled_ui(!self.firewall_ui.brush_undo.is_empty(), |ui| {
                        if button(ui, "Undo", Button::Small)
                            .backing_on_hover_text("Undo last firewall edit (Ctrl+Z)")
                            .clicked()
                        {
                            do_undo = true;
                        }
                    });
                    if button(ui, "Regenerate", Button::Small)
                        .backing_on_hover_text("Regenerate all firewall preview walls")
                        .clicked()
                    {
                        rebuild = true;
                    }
                    if button(ui, "Cancel", Button::Small).clicked() {
                        cancel = true;
                    }
                });
            });

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            cancel = true;
        } else if !ctx.text_edit_focused()
            && ctx.input(|i| i.modifiers.command && !i.modifiers.shift && i.key_pressed(egui::Key::Z))
        {
            do_undo = true;
        } else if !ctx.text_edit_focused()
            && !self.firewall_ui.candidates.is_empty()
            && ctx.input(|i| i.key_pressed(egui::Key::Enter))
        {
            apply = true;
        }

        if mode_changed {
            self.firewall_ui.hovered_candidate_id = None;
            self.firewall_ui.hovered_voxels.clear();
            self.firewall_ui.active_add_stroke_wall = None;
            self.firewall_ui.hovered_add_mode =
                self.firewall_ui.edit_mode == FirewallEditMode::AddVoxels;
            self.rebuild_analysis_overlay();
        }
        if let Some(id) = delete_id {
            self.delete_firewall_candidate(id);
        } else if do_undo {
            self.undo_firewall_edit();
        } else if rebuild {
            self.rebuild_firewall_preview();
        } else if apply {
            self.apply_firewall();
        } else if cancel || !open {
            self.close_firewall_dialog();
        }
    }
}
