//! Floating live-viewport Cut / Split modal supporting:
//! - World `X / Y / Z` plane cuts across a single part or multi-part selection
//! - Part-Local `X / Y / Z` plane cuts aligned to the primary selected part
//! - Arbitrary `Part Plane` cuts picked from any planar face in the 3D viewport (+ normal offset)
//! - Direct conformal watertight capping + optional cylindrical alignment pins & recessed sockets
//!   with configurable clearance tolerance (mm) and live 3D plane/pin preview.

use std::sync::atomic::Ordering;

use nestcraft_core::cut::{
    AlignmentPinOptions, CutAxis, CutKeep, CutOptions, CutPlane, PinSide, PlacedPin,
    preview_cut_pins, split_mesh_by_plane,
};
use nestcraft_core::model::{Aabb, InstanceId, TriMesh};
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Surface};
use solidcraft_ui_kit::{
    Button, Segments, StatusTone, button, checkbox_row, row, segmented, status_line,
};

use crate::app::{CalcOutcome, NestCraftApp};
use crate::viewport::{FacePick, SplitOverlayPreview};

/// Coordinate frame / definition mode for the cutting plane.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum SplitPlaneMode {
    /// Axis-aligned cutting plane in world coordinates (`X`, `Y`, `Z`).
    #[default]
    WorldAxis,
    /// Axis-aligned cutting plane in the primary selected part's rotated local frame.
    LocalAxis,
    /// Arbitrary cutting plane picked from a planar face on any part in the viewport.
    PartPlane,
}

/// Result of splitting a single instance on the background worker.
#[derive(Debug, Clone)]
pub(crate) struct SplitInstanceOutput {
    pub(crate) source_id: InstanceId,
    pub(crate) positive: Option<TriMesh>,
    pub(crate) negative: Option<TriMesh>,
    pub(crate) watertight_all: bool,
    pub(crate) repaired_any: bool,
    pub(crate) placed_pins: usize,
    pub(crate) pin_note: Option<String>,
}

#[derive(Debug, Clone)]
pub(crate) struct SplitUiState {
    pub(crate) open: bool,
    pub(crate) mode: SplitPlaneMode,
    pub(crate) axis: CutAxis,
    pub(crate) position_mm: f32,
    pub(crate) picking_face: bool,
    pub(crate) picked_origin: Option<[f32; 3]>,
    pub(crate) picked_normal: Option<[f32; 3]>,
    pub(crate) picked_source_label: Option<String>,
    pub(crate) plane_offset_mm: f32,
    pub(crate) flip_normal: bool,
    pub(crate) keep: CutKeep,
    pub(crate) keep_originals: bool,
    pub(crate) auto_repair: bool,
    pub(crate) pins: AlignmentPinOptions,
    pub(crate) preview_pins: Vec<PlacedPin>,
    pub(crate) preview_pin_note: Option<String>,
    pub(crate) last_error: Option<String>,
    preview_cache_key: u64,
    overlay_cache_key: u64,
}

impl Default for SplitUiState {
    fn default() -> Self {
        Self {
            open: false,
            mode: SplitPlaneMode::WorldAxis,
            axis: CutAxis::Z,
            position_mm: 0.0,
            picking_face: false,
            picked_origin: None,
            picked_normal: None,
            picked_source_label: None,
            plane_offset_mm: 0.0,
            flip_normal: false,
            keep: CutKeep::Both,
            keep_originals: false,
            auto_repair: true,
            pins: AlignmentPinOptions::default(),
            preview_pins: Vec::new(),
            preview_pin_note: None,
            last_error: None,
            preview_cache_key: 0,
            overlay_cache_key: 0,
        }
    }
}

impl NestCraftApp {
    /// Open the floating Cut / Split modal, centering the plane on the active selection.
    pub(crate) fn open_split_dialog(&mut self) {
        self.clear_align_face_mode();
        self.split_ui.last_error = None;
        self.split_ui.picking_face = false;

        // If nothing is selected, auto-select the first visible instance so the user
        // immediately sees a live cut plane.
        if self.selected_set.is_empty()
            && let Some(first_vis) = self
                .job
                .instances
                .iter()
                .find(|i| self.job.is_instance_visible(i))
                .map(|i| i.id)
        {
            self.select_instance(Some(first_vis));
        }

        self.split_ui.open = true;
        self.center_split_position_for_current_mode();
        self.split_ui.preview_cache_key = 0;
        self.split_ui.overlay_cache_key = 0;
        self.refresh_split_preview();
        self.rebuild_analysis_overlay();
    }

    /// Close the Cut / Split modal and clear its viewport overlay & face-picking state.
    pub(crate) fn close_split_dialog(&mut self) {
        self.split_ui.open = false;
        self.split_ui.picking_face = false;
        self.split_ui.preview_pins.clear();
        self.split_ui.preview_pin_note = None;
        self.split_ui.overlay_cache_key = 0;
        self.collision_overlay_nonempty = true;
        self.rebuild_analysis_overlay();
    }

    /// Handle a viewport face click while `Part Plane` picking is active.
    pub(crate) fn on_split_face_picked(&mut self, pick: &FacePick) {
        let part_name = self
            .job
            .instance(pick.instance_id)
            .and_then(|inst| self.job.part(inst.part_id))
            .map(|p| p.name.clone())
            .unwrap_or_else(|| "Part".to_owned());
        self.split_ui.mode = SplitPlaneMode::PartPlane;
        self.split_ui.picked_origin = Some(pick.face_center);
        self.split_ui.picked_normal = Some(pick.world_normal);
        self.split_ui.picked_source_label = Some(format!("#{} {part_name}", pick.instance_id.0));
        self.split_ui.plane_offset_mm = 0.0;
        self.split_ui.flip_normal = false;
        self.split_ui.picking_face = false;
        self.split_ui.last_error = None;
        self.split_ui.preview_cache_key = 0;
        self.split_ui.overlay_cache_key = 0;
        self.hovered_face = None;
        self.refresh_split_preview();
        self.collision_overlay_nonempty = true;
        self.rebuild_analysis_overlay();
        self.status = format!(
            "Picked split plane from #{} {part_name} (normal [{:.2}, {:.2}, {:.2}])",
            pick.instance_id.0, pick.world_normal[0], pick.world_normal[1], pick.world_normal[2]
        );
    }

    /// Ordered list of currently targeted instance IDs (primary selection first).
    pub(crate) fn split_target_ids(&self) -> Vec<InstanceId> {
        let mut out = Vec::new();
        if let Some(primary) = self.selected
            && self.job.instance(primary).is_some()
        {
            out.push(primary);
        }
        for inst in &self.job.instances {
            if self.selected_set.contains(&inst.id) && !out.contains(&inst.id) {
                out.push(inst.id);
            }
        }
        out
    }

    /// Combined world AABB across `ids`, or `None` if empty.
    fn split_combined_world_bounds(&self, ids: &[InstanceId]) -> Option<Aabb> {
        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        let mut any = false;
        for &id in ids {
            let Some(inst) = self.job.instance(id) else {
                continue;
            };
            let Some(proto) = self.job.part(inst.part_id) else {
                continue;
            };
            let wb = inst.mesh_world_bounds(&proto.mesh);
            for k in 0..3 {
                min[k] = min[k].min(wb[0][k]);
                max[k] = max[k].max(wb[1][k]);
            }
            any = true;
        }
        any.then_some([min, max])
    }

    /// Valid slider `[min, max]` range along the active axis in World or Local mode.
    fn split_axis_range(&self, ids: &[InstanceId]) -> Option<(f32, f32)> {
        let ax = self.split_ui.axis.index();
        match self.split_ui.mode {
            SplitPlaneMode::WorldAxis => {
                let wb = self.split_combined_world_bounds(ids)?;
                Some((wb[0][ax], wb[1][ax]))
            }
            SplitPlaneMode::LocalAxis => {
                let primary = *ids.first()?;
                let inst = self.job.instance(primary)?;
                let proto = self.job.part(inst.part_id)?;
                Some((proto.mesh.bounds[0][ax], proto.mesh.bounds[1][ax]))
            }
            SplitPlaneMode::PartPlane => None,
        }
    }

    fn center_split_position_for_current_mode(&mut self) {
        let ids = self.split_target_ids();
        if let Some((lo, hi)) = self.split_axis_range(&ids) {
            self.split_ui.position_mm = 0.5 * (lo + hi);
        }
    }

    /// Compute the active world-space [`CutPlane`] from the current modal state.
    pub(crate) fn active_split_plane(&self) -> Option<CutPlane> {
        let ids = self.split_target_ids();
        let base = match self.split_ui.mode {
            SplitPlaneMode::WorldAxis => {
                if ids.is_empty() {
                    return None;
                }
                CutPlane::from_world_axis(self.split_ui.axis, self.split_ui.position_mm)
            }
            SplitPlaneMode::LocalAxis => {
                let primary = *ids.first()?;
                let inst = self.job.instance(primary)?;
                let proto = self.job.part(inst.part_id)?;
                CutPlane::from_local_axis(
                    &inst.transform,
                    proto.mesh.bounds,
                    self.split_ui.axis,
                    self.split_ui.position_mm,
                )
            }
            SplitPlaneMode::PartPlane => {
                let origin = self.split_ui.picked_origin?;
                let normal = self.split_ui.picked_normal?;
                CutPlane::from_point_normal(origin, normal, self.split_ui.plane_offset_mm).ok()?
            }
        };
        Some(if self.split_ui.flip_normal {
            base.flipped()
        } else {
            base
        })
    }

    /// Build the live 3D viewport overlay preview if the Split modal is open and has a valid plane.
    pub(crate) fn current_split_overlay_preview(&self) -> Option<SplitOverlayPreview> {
        if !self.split_ui.open {
            return None;
        }
        let ids = self.split_target_ids();
        let bounds = self.split_combined_world_bounds(&ids)?;
        let plane = self.active_split_plane()?;
        Some(SplitOverlayPreview {
            plane,
            bounds,
            pins: if self.split_ui.pins.enabled {
                self.split_ui.preview_pins.clone()
            } else {
                Vec::new()
            },
            pin_side: self.split_ui.pins.pin_side,
            keep: self.split_ui.keep,
        })
    }

    fn compute_split_preview_key(&self, ids: &[InstanceId], plane: Option<&CutPlane>) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        ids.hash(&mut h);
        if let Some(p) = plane {
            for v in p.origin {
                v.to_bits().hash(&mut h);
            }
            for v in p.normal {
                v.to_bits().hash(&mut h);
            }
        }
        self.split_ui.pins.enabled.hash(&mut h);
        self.split_ui.pins.count.hash(&mut h);
        self.split_ui.pins.diameter_mm.to_bits().hash(&mut h);
        self.split_ui.pins.height_mm.to_bits().hash(&mut h);
        self.split_ui.pins.tolerance_mm.to_bits().hash(&mut h);
        (self.split_ui.pins.pin_side as u8).hash(&mut h);
        (self.split_ui.keep as u8).hash(&mut h);
        h.finish()
    }

    /// Recompute alignment pin preview locations on the primary target part when parameters change.
    pub(crate) fn refresh_split_preview(&mut self) {
        if !self.split_ui.open {
            return;
        }
        let ids = self.split_target_ids();
        let plane = self.active_split_plane();
        let key = self.compute_split_preview_key(&ids, plane.as_ref());
        if key == self.split_ui.preview_cache_key {
            return;
        }
        self.split_ui.preview_cache_key = key;

        if !self.split_ui.pins.enabled {
            self.split_ui.preview_pins.clear();
            self.split_ui.preview_pin_note = None;
            return;
        }
        let Some(plane) = plane else {
            self.split_ui.preview_pins.clear();
            self.split_ui.preview_pin_note = None;
            return;
        };
        let Some(&primary_id) = ids.first() else {
            self.split_ui.preview_pins.clear();
            self.split_ui.preview_pin_note = None;
            return;
        };
        let Some(inst) = self.job.instance(primary_id) else {
            return;
        };
        let Some(proto) = self.job.part(inst.part_id) else {
            return;
        };
        if let Ok(world_mesh) = proto.mesh.transformed(&inst.transform) {
            let (pins, note) = preview_cut_pins(&world_mesh, &plane, &self.split_ui.pins);
            self.split_ui.preview_pins = pins;
            self.split_ui.preview_pin_note = note;
        } else {
            self.split_ui.preview_pins.clear();
            self.split_ui.preview_pin_note = None;
        }
    }

    /// Draw the floating Cut / Split modal over the live 3D viewport.
    pub(crate) fn draw_split_modal(&mut self, ctx: &egui::Context) {
        if !self.split_ui.open {
            return;
        }

        let target_ids = self.split_target_ids();
        let target_label = if target_ids.is_empty() {
            "No part selected".to_owned()
        } else if target_ids.len() == 1 {
            let id = target_ids[0];
            let name = self
                .job
                .instance(id)
                .and_then(|i| self.job.part(i.part_id))
                .map(|p| p.name.as_str())
                .unwrap_or("Part");
            format!("#{id} {name}", id = id.0)
        } else {
            format!("{} selected parts", target_ids.len())
        };

        let axis_range = self.split_axis_range(&target_ids);
        let world_bounds = self.split_combined_world_bounds(&target_ids);
        let max_offset = world_bounds
            .map(|[mn, mx]| {
                let dx = mx[0] - mn[0];
                let dy = mx[1] - mn[1];
                let dz = mx[2] - mn[2];
                (dx * dx + dy * dy + dz * dz).sqrt().max(10.0)
            })
            .unwrap_or(100.0);

        let mut open = self.split_ui.open;
        let mut trigger_apply = false;
        let mut close_clicked = false;
        let mut recenter_needed = false;
        let busy = self.calc_task.is_some() || self.is_nest3d_running();

        let default_pos = egui::pos2(
            (ctx.content_rect().right() - 372.0).max(24.0),
            ctx.content_rect().top() + 130.0,
        );

        Container::new(ctx, Surface::Window)
            .window("Cut / Split Part")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .movable(true)
            .default_width(344.0)
            .max_width(344.0)
            .default_pos(default_pos)
            .show(ctx, |ui| {
                // 1. Target summary
                row(ui, "Target", |ui| {
                    ui.label(egui::RichText::new(&target_label).strong());
                });

                // 2. Plane definition mode
                let mut mode_idx = match self.split_ui.mode {
                    SplitPlaneMode::WorldAxis => 0,
                    SplitPlaneMode::LocalAxis => 1,
                    SplitPlaneMode::PartPlane => 2,
                };
                row(ui, "Plane", |ui| {
                    if segmented(
                        ui,
                        &mut mode_idx,
                        &["World", "Part Local", "Part Plane"],
                        Segments {
                            dense: true,
                            workspace_accent: true,
                            ..Default::default()
                        },
                    ) {
                        self.split_ui.mode = match mode_idx {
                            0 => SplitPlaneMode::WorldAxis,
                            1 => SplitPlaneMode::LocalAxis,
                            _ => SplitPlaneMode::PartPlane,
                        };
                        self.split_ui.last_error = None;
                        if self.split_ui.mode == SplitPlaneMode::PartPlane {
                            if self.split_ui.picked_origin.is_none() {
                                self.split_ui.picking_face = true;
                            }
                        } else {
                            self.split_ui.picking_face = false;
                            recenter_needed = true;
                        }
                    }
                });

                ui.separator();

                // 3. Plane-specific controls
                match self.split_ui.mode {
                    SplitPlaneMode::WorldAxis | SplitPlaneMode::LocalAxis => {
                        let mut ax_idx = self.split_ui.axis.index();
                        row(ui, "Axis", |ui| {
                            if segmented(
                                ui,
                                &mut ax_idx,
                                &["X", "Y", "Z"],
                                Segments {
                                    dense: true,
                                    workspace_accent: true,
                                    ..Default::default()
                                },
                            ) {
                                self.split_ui.axis = match ax_idx {
                                    0 => CutAxis::X,
                                    1 => CutAxis::Y,
                                    _ => CutAxis::Z,
                                };
                                recenter_needed = true;
                            }
                        });

                        let (lo, hi) = axis_range.unwrap_or((-50.0, 50.0));
                        let span = (hi - lo).max(0.1);
                        let pct = ((self.split_ui.position_mm - lo) / span * 100.0).clamp(0.0, 100.0);

                        row(ui, "Position", |ui| {
                            ui.add(
                                egui::DragValue::new(&mut self.split_ui.position_mm)
                                    .speed(0.25)
                                    .suffix(" mm")
                                    .max_decimals(2),
                            );
                            if button(ui, "Mid", Button::Small)
                                .backing_on_hover_text("Center cut plane at 50% of target bounds")
                                .clicked()
                            {
                                self.split_ui.position_mm = 0.5 * (lo + hi);
                            }
                            ui.weak(format!("{pct:.0}%"));
                        });

                        ui.add(
                            egui::Slider::new(&mut self.split_ui.position_mm, lo..=hi)
                                .show_value(false),
                        );

                        if self.split_ui.mode == SplitPlaneMode::LocalAxis && target_ids.len() > 1 {
                            ui.weak("Local axis uses the primary selected part's orientation");
                        }
                    }
                    SplitPlaneMode::PartPlane => {
                        ui.horizontal(|ui| {
                            let pick_label = if self.split_ui.picking_face {
                                "Picking Face... (click part)"
                            } else if self.split_ui.picked_origin.is_some() {
                                "Re-pick Face in Viewport"
                            } else {
                                "Pick Face in Viewport"
                            };
                            let style = if self.split_ui.picking_face {
                                Button::Primary
                            } else {
                                Button::Small
                            };
                            if button(ui, pick_label, style).clicked() {
                                self.split_ui.picking_face = !self.split_ui.picking_face;
                            }
                        });

                        if let (Some(src), Some(n)) = (
                            &self.split_ui.picked_source_label,
                            self.split_ui.picked_normal,
                        ) {
                            ui.weak(format!("{src} · normal ({:.2}, {:.2}, {:.2})", n[0], n[1], n[2]));
                            row(ui, "Offset", |ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.split_ui.plane_offset_mm)
                                        .speed(0.2)
                                        .range(-max_offset..=max_offset)
                                        .suffix(" mm")
                                        .max_decimals(2),
                                );
                                if button(ui, "0", Button::Small)
                                    .backing_on_hover_text("Reset normal offset to 0 mm")
                                    .clicked()
                                {
                                    self.split_ui.plane_offset_mm = 0.0;
                                }
                            });
                            ui.add(
                                egui::Slider::new(
                                    &mut self.split_ui.plane_offset_mm,
                                    -max_offset..=max_offset,
                                )
                                .show_value(false),
                            );
                        } else {
                            status_line(
                                ui,
                                "Click any planar face on a part in the 3D viewport",
                                StatusTone::Warning,
                            );
                        }
                    }
                }

                // Normal flip (useful for choosing which side is + vs -)
                row(ui, "Direction", |ui| {
                    if button(ui, "Flip + / - Normal", Button::Small)
                        .backing_on_hover_text("Invert the plane normal to swap + and - halves")
                        .clicked()
                    {
                        self.split_ui.flip_normal = !self.split_ui.flip_normal;
                    }
                });

                ui.separator();

                // 4. Output keep mode & checkboxes
                let mut keep_idx = match self.split_ui.keep {
                    CutKeep::Both => 0,
                    CutKeep::Positive => 1,
                    CutKeep::Negative => 2,
                };
                row(ui, "Keep", |ui| {
                    if segmented(
                        ui,
                        &mut keep_idx,
                        &["Both", "+ Side", "- Side"],
                        Segments {
                            dense: true,
                            workspace_accent: true,
                            ..Default::default()
                        },
                    ) {
                        self.split_ui.keep = match keep_idx {
                            0 => CutKeep::Both,
                            1 => CutKeep::Positive,
                            _ => CutKeep::Negative,
                        };
                    }
                });

                if checkbox_row(
                    ui,
                    "split_keep_originals",
                    "Keep original part(s)",
                    self.split_ui.keep_originals,
                ) {
                    self.split_ui.keep_originals = !self.split_ui.keep_originals;
                }
                if checkbox_row(
                    ui,
                    "split_auto_repair",
                    "Auto-repair if non-manifold",
                    self.split_ui.auto_repair,
                ) {
                    self.split_ui.auto_repair = !self.split_ui.auto_repair;
                }

                ui.separator();

                // 5. Alignment pins & sockets with configurable tolerance
                if checkbox_row(
                    ui,
                    "split_enable_pins",
                    "Add cylindrical alignment pins & sockets",
                    self.split_ui.pins.enabled,
                ) {
                    self.split_ui.pins.enabled = !self.split_ui.pins.enabled;
                }

                if self.split_ui.pins.enabled {
                    row(ui, "Pin count", |ui| {
                        let mut cnt = self.split_ui.pins.count as u32;
                        if ui
                            .add(egui::DragValue::new(&mut cnt).range(1..=6).speed(0.1))
                            .changed()
                        {
                            self.split_ui.pins.count = cnt.clamp(1, 6) as usize;
                        }
                    });
                    row(ui, "Diameter", |ui| {
                        ui.add(
                            egui::DragValue::new(&mut self.split_ui.pins.diameter_mm)
                                .range(1.0..=30.0)
                                .speed(0.1)
                                .suffix(" mm")
                                .max_decimals(2),
                        );
                    });
                    row(ui, "Height", |ui| {
                        ui.add(
                            egui::DragValue::new(&mut self.split_ui.pins.height_mm)
                                .range(1.0..=30.0)
                                .speed(0.1)
                                .suffix(" mm")
                                .max_decimals(2),
                        );
                    });
                    row(ui, "Tolerance", |ui| {
                        ui.add(
                            egui::DragValue::new(&mut self.split_ui.pins.tolerance_mm)
                                .range(0.0..=2.0)
                                .speed(0.01)
                                .suffix(" mm")
                                .max_decimals(2),
                        )
                        .backing_on_hover_text(
                            "Radial and depth clearance added to female sockets (0.20–0.30 mm typical for SLS PA12)",
                        );
                    });
                    let mut side_idx = match self.split_ui.pins.pin_side {
                        PinSide::Negative => 0,
                        PinSide::Positive => 1,
                    };
                    row(ui, "Pins on", |ui| {
                        if segmented(
                            ui,
                            &mut side_idx,
                            &["- Side", "+ Side"],
                            Segments {
                                dense: true,
                                workspace_accent: true,
                                ..Default::default()
                            },
                        ) {
                            self.split_ui.pins.pin_side = if side_idx == 0 {
                                PinSide::Negative
                            } else {
                                PinSide::Positive
                            };
                        }
                    });

                    if let Some(note) = &self.split_ui.preview_pin_note {
                        if self.split_ui.preview_pins.is_empty() {
                            status_line(ui, note, StatusTone::Warning);
                        } else {
                            ui.weak(note);
                        }
                    } else if !self.split_ui.preview_pins.is_empty() {
                        status_line(
                            ui,
                            &format!(
                                "{} alignment pin(s) ready (socket Ø{:.2} mm × {:.2} mm deep)",
                                self.split_ui.preview_pins.len(),
                                self.split_ui.pins.diameter_mm + 2.0 * self.split_ui.pins.tolerance_mm,
                                self.split_ui.pins.height_mm + self.split_ui.pins.tolerance_mm,
                            ),
                            StatusTone::Dim,
                        );
                    }
                }

                if let Some(err) = &self.split_ui.last_error {
                    status_line(ui, err, StatusTone::Error);
                }

                ui.separator();

                // 6. Footer buttons
                let plane_ready = self.active_split_plane().is_some();
                let can_apply = !busy && !target_ids.is_empty() && plane_ready;
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled_ui(can_apply, |ui| {
                            button(ui, "Apply Split", Button::Primary)
                        })
                        .inner
                        .clicked()
                    {
                        trigger_apply = true;
                    }
                    if button(ui, "Close", Button::Small).clicked() {
                        close_clicked = true;
                    }
                });
            });

        if recenter_needed {
            self.center_split_position_for_current_mode();
        }

        if close_clicked || !open {
            self.close_split_dialog();
            return;
        }

        // Refresh pin preview & 3D cut-plane overlay if any parameter or selection changed.
        self.refresh_split_preview();
        let next_overlay_key = self.split_ui.preview_cache_key;
        if next_overlay_key != self.split_ui.overlay_cache_key {
            self.split_ui.overlay_cache_key = next_overlay_key;
            self.collision_overlay_nonempty = true;
            self.rebuild_analysis_overlay();
        }

        if trigger_apply {
            self.start_split_operation();
        }
    }

    /// Snapshot target world meshes and execute [`split_mesh_by_plane`] on a background worker.
    pub(crate) fn start_split_operation(&mut self) {
        let target_ids = self.split_target_ids();
        if target_ids.is_empty() {
            self.split_ui.last_error = Some("Select at least one part to split.".to_owned());
            return;
        }
        let Some(plane) = self.active_split_plane() else {
            self.split_ui.last_error =
                Some("Pick a face or specify a valid cutting plane first.".to_owned());
            return;
        };

        let mut snapshots: Vec<(InstanceId, TriMesh)> = Vec::with_capacity(target_ids.len());
        for id in target_ids {
            let Some(inst) = self.job.instance(id) else {
                continue;
            };
            let Some(proto) = self.job.part(inst.part_id) else {
                continue;
            };
            match proto.mesh.transformed(&inst.transform) {
                Ok(m) => snapshots.push((id, m)),
                Err(e) => {
                    self.split_ui.last_error = Some(format!("Failed to transform #{}: {e}", id.0));
                    return;
                }
            }
        }
        if snapshots.is_empty() {
            self.split_ui.last_error = Some("No valid target meshes to split.".to_owned());
            return;
        }

        let options = CutOptions {
            keep: self.split_ui.keep,
            pins: self.split_ui.pins.sanitized(),
            auto_repair: self.split_ui.auto_repair,
        };
        let keep_originals = self.split_ui.keep_originals;
        self.split_ui.last_error = None;

        self.spawn_calc_task_cancellable("Split Part", true, move |completed, total, cancel| {
            total.store(snapshots.len().max(1), Ordering::Relaxed);
            let mut results: Vec<SplitInstanceOutput> = Vec::with_capacity(snapshots.len());
            for (idx, (id, mesh)) in snapshots.into_iter().enumerate() {
                if cancel.load(Ordering::Relaxed) {
                    return CalcOutcome::SplitFailed("Split cancelled".to_owned());
                }
                match split_mesh_by_plane(&mesh, &plane, &options) {
                    Ok(res) => {
                        let watertight_all = res
                            .positive
                            .as_ref()
                            .is_none_or(|s| s.report.is_watertight_manifold())
                            && res
                                .negative
                                .as_ref()
                                .is_none_or(|s| s.report.is_watertight_manifold());
                        let repaired_any = res.positive.as_ref().is_some_and(|s| s.repaired)
                            || res.negative.as_ref().is_some_and(|s| s.repaired);
                        results.push(SplitInstanceOutput {
                            source_id: id,
                            positive: res.positive.map(|s| s.mesh),
                            negative: res.negative.map(|s| s.mesh),
                            watertight_all,
                            repaired_any,
                            placed_pins: res.placed_pins.len(),
                            pin_note: res.skipped_pins_reason,
                        });
                    }
                    Err(e) => {
                        return CalcOutcome::SplitFailed(format!("Split failed on #{}: {e}", id.0));
                    }
                }
                completed.store(idx + 1, Ordering::Relaxed);
            }
            CalcOutcome::SplitReady {
                results,
                keep_originals,
            }
        });
    }
}
