use super::floating_tool_window;
use crate::app::*;
use nestcraft_core::firewall::{FirewallCandidate, FirewallConfig};
use solidcraft_ui_kit::container::BackingTooltipExt as _;
use solidcraft_ui_kit::{Button, StatusTone, button, row, status_line};

pub(crate) struct FirewallDialogState {
    pub(crate) open: bool,
    pub(crate) edge_proximity_mm: f32,
    pub(crate) voxel_size_mm: f32,
    pub(crate) z_padding_mm: f32,
    pub(crate) wall_distances_mm: [f32; 4],
    pub(crate) group_name: String,
    pub(crate) candidates: Vec<FirewallCandidate>,
    pub(crate) hovered_candidate_id: Option<usize>,
    pub(crate) error: Option<String>,
}

impl Default for FirewallDialogState {
    fn default() -> Self {
        let cfg = FirewallConfig::default();
        Self {
            open: false,
            edge_proximity_mm: cfg.edge_proximity_mm,
            voxel_size_mm: cfg.voxel_size_mm,
            z_padding_mm: cfg.z_padding_mm,
            wall_distances_mm: [4.0; 4],
            group_name: cfg.group_name,
            candidates: Vec::new(),
            hovered_candidate_id: None,
            error: None,
        }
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
        let mut delete_id: Option<usize> = None;

        floating_tool_window(ctx, "Farsoon Firewall", &mut open, 120.0)
            .fixed_size(egui::vec2(330.0, 0.0))
            .show(ctx, |ui| {
                status_line(
                    ui,
                    "Click any firewall wall in the 3D preview to delete it.",
                    StatusTone::Dim,
                );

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
                        "No parts within edge proximity (or all preview walls deleted).",
                        StatusTone::Warning,
                    );
                } else {
                    status_line(
                        ui,
                        &format!(
                            "{} firewall instance(s) ready (1.0 mm thick, ≥50×50 mm)",
                            self.firewall_ui.candidates.len()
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
            && !self.firewall_ui.candidates.is_empty()
            && ctx.input(|i| i.key_pressed(egui::Key::Enter))
        {
            apply = true;
        }

        if let Some(id) = delete_id {
            self.delete_firewall_candidate(id);
        } else if rebuild {
            self.rebuild_firewall_preview();
        } else if apply {
            self.apply_firewall();
        } else if cancel || !open {
            self.close_firewall_dialog();
        }
    }
}
