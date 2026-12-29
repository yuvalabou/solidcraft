//! Interactive 3D viewport rendering and pointer/handle interactions.

use crate::app::*;
use crate::ui_parts_panel::{InstanceContextMenuInfo, draw_shared_instance_context_menu};
use crate::viewport;

use nestcraft_core::model::{InstanceId, RotationConstraint};
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Surface};
use solidcraft_ui_kit::view_compass::{self, Compass, ViewAction, ViewAxes};
use solidcraft_ui_kit::StageBar;
use solidcraft_viewport::vec::Vec3Ops as _;
use solidcraft_viewport_egui::{ViewportCallback, paint_background};
use solidcraft_viewport_gpu::view::Frame;


impl NestCraftApp {
    pub(crate) fn start_instance_drag(
        &mut self,
        anchor_id: InstanceId,
        rect: egui::Rect,
        pos: egui::Pos2,
        anchor_pos: [f32; 3],
    ) {
        let floor_z = self.job.min_z_mm.max(0.0);
        let mut min_allowed_dz = f32::NEG_INFINITY;
        let transform_set = self.effective_transform_ids();
        let mut drag_instances = Vec::new();
        for i in &self.job.instances {
            if transform_set.contains(&i.id) && !i.locked {
                drag_instances.push((i.id, i.translation()));
                if let Some(proto) = self.job.part(i.part_id) {
                    let cur_min_z = i.mesh_world_bounds(&proto.mesh)[0][2];
                    min_allowed_dz = min_allowed_dz.max(floor_z - cur_min_z);
                }
            }
        }
        if !drag_instances.is_empty()
            && let Some(hit_pt) = viewport::intersect_camera_plane(&self.camera, rect, pos, anchor_pos)
        {
            self.push_undo();
            let drag_ids: Vec<InstanceId> = drag_instances.iter().map(|(id, _)| *id).collect();
            self.drag_state = Some(DragState {
                anchor_id,
                instances: drag_instances,
                start_hit: hit_pt,
                plane_z: anchor_pos[2],
                min_allowed_dz,
            });
            self.start_moving_layer(viewport::DragExclude::Instances(drag_ids));
        }
    }

    pub(crate) fn draw_viewport(&mut self, ui: &mut egui::Ui, ctx: &egui::Context, t: &Tokens) {
        let central = Container::new(ctx, Surface::Viewport).central();
        central.show(ui, |ui| {
            let rect = ui.available_rect_before_wrap();
            self.viewport_rect = Some(rect);
            self.viewport_aspect = f64::from(rect.width() / rect.height().max(1.0));
            let resp = ui.allocate_rect(rect, egui::Sense::click_and_drag());

            let compass_centre = egui::pos2(rect.right() - 62.0, rect.top() + 62.0);
            let home_centre = egui::pos2(compass_centre.x - 37.0, compass_centre.y - 37.0);
            let over_compass = resp
                .hover_pos()
                .is_some_and(|p| p.distance(compass_centre) <= 52.0 || p.distance(home_centre) <= 14.0);
            let over_studio_hud = resp
                .hover_pos()
                .is_some_and(|p| self.studio_hud_rect.is_some_and(|r| r.contains(p)));
            let over_view_bar = resp.hover_pos().is_some_and(|p| {
                self.view_bar_rect.is_some_and(|r| r.contains(p))
                    || self.repair_badge_rect.is_some_and(|r| r.contains(p))
                    || self.sla_badge_rect.is_some_and(|r| r.contains(p))
            }) || over_studio_hud;

            if self.selected_set.is_empty() || ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                self.rotate_gizmo_open = false;
            }
            let z_only_gizmo = !self.selected_set.is_empty()
                && self
                    .job
                    .instances
                    .iter()
                    .filter(|i| {
                        self.selected_set.contains(&i.id)
                            && !i.locked
                            && i.constraint != RotationConstraint::Fixed
                    })
                    .all(|i| i.constraint == RotationConstraint::ZOnly);
            let inspecting_errors = self.error_inspect.is_some();
            let label_studio = self.label_ui.open;
            let sprue_studio = self.sprue_ui.open;
            let hanger_studio = self.hanger_ui.open;
            let measure_studio = self.measure_ui.open;
            let compare_studio = self.compare_ui.open;
            let edit_mesh_studio = self.edit_mesh_ui.open;
            let move_face_studio = self.move_face_ui.open;
            let isolated_view = inspecting_errors
                || label_studio
                || sprue_studio
                || hanger_studio
                || measure_studio
                || compare_studio
                || edit_mesh_studio
                || move_face_studio;
            let gizmo = if !isolated_view && self.rotate_gizmo_open && self.align_face_target.is_none() && !self.zoom_rect_mode {
                viewport::project_rotation_gizmo(&self.job, &self.selected_set, &self.camera, rect, z_only_gizmo)
            } else {
                None
            };
            let centerpoints = if isolated_view {
                Vec::new()
            } else {
                viewport::selected_centerpoints(&self.job, &self.selected_set, &self.camera, rect)
            };
            let rot_handle = if isolated_view {
                None
            } else {
                viewport::selected_rotation_handle(&self.job, &self.selected_set, &self.camera, rect)
            };
            let pointer_hover = resp.hover_pos().filter(|_| {
                !isolated_view && !over_compass && !over_view_bar && self.align_face_target.is_none() && !self.zoom_rect_mode
            });
            let hovered_rot = rot_handle.filter(|(p, _)| pointer_hover.is_some_and(|hp| hp.distance(*p) <= 14.0));
            let hovered_ring_axis: Option<usize> = if hovered_rot.is_none()
                && let (Some(g), Some(hp)) = (&gizmo, pointer_hover)
            {
                pick_gizmo_ring(g, hp, 12.0)
            } else {
                None
            };
            let hovered_center = if hovered_rot.is_none() && hovered_ring_axis.is_none() {
                centerpoints
                    .iter()
                    .find(|c| pointer_hover.is_some_and(|hp| hp.distance(c.screen_pos) <= 11.0))
                    .copied()
            } else {
                None
            };
            if self.drag_state.is_some() || self.rotate_drag.is_some() {
                ctx.set_cursor_icon(egui::CursorIcon::Grabbing);
            } else if hovered_rot.is_some() || hovered_ring_axis.is_some() || hovered_center.is_some() {
                ctx.set_cursor_icon(egui::CursorIcon::Grab);
            }

            if !over_compass
                && !over_view_bar
                && self.compass_drag.at.is_none()
                && self.zoom_rect_mode
                && resp.drag_started_by(egui::PointerButton::Secondary)
                && let Some(pos) = resp.interact_pointer_pos()
            {
                self.viewport_ctx_menu = None;
                self.zoom_rect = Some((pos, pos));
            }

            if resp.dragged_by(egui::PointerButton::Middle) {
                let delta = resp.drag_delta();
                self.camera.pan(f64::from(delta.x), f64::from(delta.y), f64::from(rect.height().max(1.0)));
            } else if resp.dragged_by(egui::PointerButton::Secondary) {
                self.viewport_ctx_menu = None;
                if let Some((_, cur)) = &mut self.zoom_rect {
                    if let Some(pos) = resp.interact_pointer_pos() {
                        *cur = pos;
                    }
                } else if !self.zoom_rect_mode {
                    let delta = resp.drag_delta();
                    if ui.input(|i| i.modifiers.shift) {
                        self.camera.pan(f64::from(delta.x), f64::from(delta.y), f64::from(rect.height().max(1.0)));
                    } else {
                        self.camera.orbit_unlimited_through_roll(f64::from(-delta.x) * 0.75, f64::from(delta.y) * 0.75);
                    }
                }
            }

            if resp.hovered() {
                let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                if scroll.abs() > 0.01 {
                    let factor = (1.0 - f64::from(scroll) * 0.0015).clamp(0.5, 1.5);
                    self.camera.zoom_at(factor, None);
                    self.camera.distance = self.camera.distance.clamp(15.0, 5000.0);
                }
            }

            let editing_locked = self.is_nest3d_running();
            let firewall_brush = self.firewall_ui.open
                && self.firewall_ui.edit_mode != crate::ui_modals::firewall::FirewallEditMode::DeleteWall;
            let firewall_flip = ui.input(|i| i.modifiers.command || i.modifiers.alt);
            let firewall_add = firewall_brush
                && ((self.firewall_ui.edit_mode == crate::ui_modals::firewall::FirewallEditMode::AddVoxels)
                    ^ firewall_flip);
            if !editing_locked
                && !isolated_view
                && !firewall_brush
                && !over_compass
                && !over_view_bar
                && self.compass_drag.at.is_none()
                && resp.drag_started_by(egui::PointerButton::Primary)
                && let Some(pos) = resp.interact_pointer_pos()
            {
                let start_pos = ui.input(|i| i.pointer.press_origin()).unwrap_or(pos);
                let drag_over_rot = rot_handle.is_some_and(|(p, _)| start_pos.distance(p) <= 14.0);
                let drag_ring_axis = if !drag_over_rot {
                    gizmo
                        .as_ref()
                        .and_then(|g| pick_gizmo_ring(g, start_pos, 12.0).or_else(|| pick_gizmo_ring(g, pos, 12.0)))
                } else {
                    None
                };
                let drag_center = if !drag_over_rot && drag_ring_axis.is_none() {
                    centerpoints
                        .iter()
                        .find(|c| start_pos.distance(c.screen_pos) <= 11.0)
                        .copied()
                } else {
                    None
                };
                if let (Some(axis), Some(g)) = (drag_ring_axis, &gizmo) {
                    let transform_set = self.effective_transform_ids();
                    let rot_instances: Vec<(InstanceId, [[f32; 4]; 3])> = self
                        .job
                        .instances
                        .iter()
                        .filter(|i| {
                            transform_set.contains(&i.id)
                                && !i.locked
                                && i.constraint != RotationConstraint::Fixed
                                && (i.constraint != RotationConstraint::ZOnly || axis == 2)
                        })
                        .map(|i| (i.id, i.transform))
                        .collect();
                    if !rot_instances.is_empty() {
                        self.push_undo();
                        let rot_ids: Vec<InstanceId> = rot_instances.iter().map(|(id, _)| *id).collect();
                        let edge_tangent = g
                            .rings
                            .iter()
                            .find(|r| r.axis == axis)
                            .and_then(|r| {
                                let mut best = None;
                                let mut best_d = f32::INFINITY;
                                for w in r.screen_points.windows(2) {
                                    let mid = egui::pos2((w[0].x + w[1].x) * 0.5, (w[0].y + w[1].y) * 0.5);
                                    let d = start_pos.distance(mid);
                                    if d < best_d {
                                        best_d = d;
                                        let v = w[1] - w[0];
                                        let len = v.length();
                                        if len > 1e-4 {
                                            best = Some(v / len);
                                        }
                                    }
                                }
                                best
                            })
                            .unwrap_or(egui::vec2(1.0, 0.0));
                        self.rotate_drag = Some(RotateDragState {
                            pivot: g.pivot,
                            pivot_screen: g.pivot_screen,
                            axis,
                            angle_rad: 0.0,
                            prev_pos: start_pos,
                            edge_tangent,
                            instances: rot_instances,
                        });
                        self.start_moving_layer(viewport::DragExclude::Instances(rot_ids));
                    }
                } else if drag_over_rot {
                    // Clicking the rotation toggle handle is handled on click, not drag.
                } else if let Some(ch) = drag_center {
                    self.start_instance_drag(ch.id, rect, start_pos, ch.world_pos);
                } else {
                    let hit = viewport::pick_instance(&self.job, &self.camera, rect, start_pos).or_else(|| {
                        (start_pos != pos)
                            .then(|| viewport::pick_instance(&self.job, &self.camera, rect, pos))
                            .flatten()
                    });
                    // Only already-selected parts may be dragged; dragging from an unselected part
                    // starts a marquee selection instead.
                    let hit = hit.filter(|iid| self.selected_set.contains(iid));
                    if let Some(iid) = hit {
                        if let Some(inst) = self.job.instances.iter().find(|i| i.id == iid)
                            && !inst.locked
                        {
                            let anchor = self
                                .job
                                .part(inst.part_id)
                                .map(|proto| {
                                    let wb = inst.mesh_world_bounds(&proto.mesh);
                                    [
                                        (wb[0][0] + wb[1][0]) * 0.5,
                                        (wb[0][1] + wb[1][1]) * 0.5,
                                        (wb[0][2] + wb[1][2]) * 0.5,
                                    ]
                                })
                                .unwrap_or_else(|| inst.translation());
                            self.start_instance_drag(iid, rect, start_pos, anchor);
                        }
                    } else if self.nbz_editing
                        && viewport::pick_no_build_zone(&self.job, &self.camera, rect, start_pos)
                    {
                        if let Some(zone) = &self.job.no_build_zone
                            && !zone.locked
                        {
                            let zone_pos = zone.position;
                            let plane_z = zone_pos[2];
                            if let Some(hit_pt) = viewport::intersect_camera_plane(&self.camera, rect, start_pos, zone_pos) {
                                self.push_undo();
                                self.drag_zone = Some(DragZoneState {
                                    start_position: zone_pos,
                                    start_hit: hit_pt,
                                    plane_z,
                                });
                                self.start_moving_layer(viewport::DragExclude::NoBuildZone);
                            }
                        }
                    } else {
                        self.box_select = Some(BoxSelectState {
                            start: start_pos,
                            current: pos,
                            additive: ui.input(|i| i.modifiers.command),
                        });
                    }
                }
            }

            if resp.dragged_by(egui::PointerButton::Primary)
                && let Some(pos) = resp.interact_pointer_pos()
            {
                if let Some(rd) = &mut self.rotate_drag {
                    let w_axis = world_axis(rd.axis);
                    let (_, _, cam_back) = self.camera.basis();
                    let cb = cam_back.to_f32();
                    let view_dot = cb[0] * w_axis[0] + cb[1] * w_axis[1] + cb[2] * w_axis[2];
                    let d_angle = if view_dot.abs() < 0.15 {
                        let delta = pos - rd.prev_pos;
                        delta.dot(rd.edge_tangent) * 0.012
                    } else {
                        let v0 = rd.prev_pos - rd.pivot_screen;
                        let v1 = pos - rd.pivot_screen;
                        if v0.length_sq() > 16.0 && v1.length_sq() > 16.0 {
                            let a0 = v0.y.atan2(v0.x);
                            let a1 = v1.y.atan2(v1.x);
                            let mut da = a1 - a0;
                            while da > std::f32::consts::PI {
                                da -= std::f32::consts::TAU;
                            }
                            while da < -std::f32::consts::PI {
                                da += std::f32::consts::TAU;
                            }
                            if view_dot > 0.0 { -da } else { da }
                        } else {
                            0.0
                        }
                    };
                    rd.prev_pos = pos;
                    rd.angle_rad += d_angle;
                    let pivot = rd.pivot;
                    let angle_rad = rd.angle_rad;
                    let by_id: std::collections::HashMap<InstanceId, [[f32; 4]; 3]> =
                        rd.instances.iter().copied().collect();
                    for inst in &mut self.job.instances {
                        if let Some(orig) = by_id.get(&inst.id) {
                            inst.transform = rotate_transform_around_pivot(*orig, pivot, w_axis, angle_rad);
                        }
                    }
                    for id in by_id.keys() {
                        self.euler_edit.remove(id);
                    }
                    if self.collision_check_active && d_angle.abs() > 1e-5 {
                        self.update_live_drag_collision();
                    }
                    if self.stair.open && d_angle.abs() > 1e-5 {
                        self.refresh_stair_highlight();
                    }
                } else if let Some(bs) = &mut self.box_select {
                    bs.current = pos;
                } else if let Some(dz) = self.drag_zone {
                    let shift = ui.input(|i| i.modifiers.shift);
                    if shift {
                        if let Some(z_now) = viewport::intersect_vertical_plane(&self.camera, rect, pos, dz.start_hit)
                            && let Some(zone) = &mut self.job.no_build_zone
                        {
                            zone.position[2] = dz.start_position[2] + (z_now - dz.plane_z);
                        }
                    } else if let Some(hit_now) = viewport::intersect_camera_plane(&self.camera, rect, pos, dz.start_hit)
                        && let Some(zone) = &mut self.job.no_build_zone
                    {
                        zone.position[0] = dz.start_position[0] + (hit_now[0] - dz.start_hit[0]);
                        zone.position[1] = dz.start_position[1] + (hit_now[1] - dz.start_hit[1]);
                        zone.position[2] = dz.start_position[2] + (hit_now[2] - dz.start_hit[2]);
                    }
                } else if let Some(ds) = &self.drag_state {
                    let shift = ui.input(|i| i.modifiers.shift);
                    let raw_delta = if shift {
                        viewport::intersect_vertical_plane(&self.camera, rect, pos, ds.start_hit)
                            .map(|z_now| [0.0, 0.0, z_now - ds.plane_z])
                    } else {
                        viewport::intersect_camera_plane(&self.camera, rect, pos, ds.start_hit).map(|hit_now| {
                            [
                                hit_now[0] - ds.start_hit[0],
                                hit_now[1] - ds.start_hit[1],
                                hit_now[2] - ds.start_hit[2],
                            ]
                        })
                    };
                    if let Some(mut delta) = raw_delta {
                        if ds.min_allowed_dz.is_finite() {
                            delta[2] = delta[2].max(ds.min_allowed_dz);
                        }
                        let by_id: std::collections::HashMap<InstanceId, [f32; 3]> =
                            ds.instances.iter().copied().collect();
                        for inst in &mut self.job.instances {
                            if let Some(start_tr) = by_id.get(&inst.id) {
                                inst.set_translation([
                                    start_tr[0] + delta[0],
                                    start_tr[1] + delta[1],
                                    start_tr[2] + delta[2],
                                ]);
                            }
                        }
                        if self.collision_check_active && resp.drag_delta().length_sq() > 0.01 {
                            self.update_live_drag_collision();
                        }
                        if self.stair.open && resp.drag_delta().length_sq() > 0.01 {
                            self.refresh_stair_highlight();
                        }
                    }
                }
            }

            if resp.drag_stopped() {
                let had_part_drag = self.drag_state.is_some() || self.rotate_drag.is_some();
                if self.rotate_drag.take().is_some() {
                    self.mark_dirty();
                    self.status = "Rotated selected part(s)".to_owned();
                }
                if let Some(bs) = self.box_select.take() {
                    let sel_rect = egui::Rect::from_two_pos(bs.start, bs.current);
                    if sel_rect.width() > 3.0 || sel_rect.height() > 3.0 {
                        let hits = viewport::instances_in_screen_rect(&self.job, &self.camera, rect, sel_rect);
                        if !bs.additive {
                            self.select_instances(&hits);
                        } else if !hits.is_empty() {
                            let mut ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
                            ids.extend_from_slice(&hits);
                            self.select_instances(&ids);
                        }
                    }
                }
                if let Some((start, end)) = self.zoom_rect.take() {
                    let sel_rect = egui::Rect::from_two_pos(start, end);
                    if sel_rect.width() > 4.0 && sel_rect.height() > 4.0 {
                        self.zoom_to_screen_rect(rect, sel_rect);
                        self.zoom_rect_mode = false;
                    }
                }
                if self.drag_zone.take().is_some() {
                    self.persist_no_build_zone();
                }
                self.drag_state = None;
                let had_moving = self.moving_target.take().is_some();
                if had_moving {
                    self.mark_dirty();
                }
                if had_part_drag {
                    if self.collision_check_active {
                        if self.collision_cache.is_initialized()
                            && self.collision_cache.diff(&self.job, COLLISION_VOXEL_PITCH_MM)
                                == nestcraft_core::collision::CollisionDiff::NoChange
                        {
                            let rep = self.collision_cache.report();
                            self.apply_collision_report(&rep, true);
                        } else if !had_moving {
                            self.start_collision_check(false);
                        }
                    } else {
                        self.clear_collision_highlight();
                    }
                    if self.interlock_check_active && !had_moving {
                        self.start_interlock_check(false);
                    }
                }
            }

            let label_cyl_picking = self.label_ui.open && self.label_ui.picking_arc_cylinder;
            let label_picking = self.label_ui.open
                && (self.label_ui.placement_mode_idx == 1 || label_cyl_picking);
            let label_active_iid = self.label_ui.active_target().map(|(id, _)| id);
            let sprue_picking = self.sprue_ui.open && self.sprue_ui.placement_mode_idx == 0;
            let sprue_active_iid = self.sprue_ui.target_instance_id;
            let hanger_picking = self.hanger_ui.open && self.hanger_ui.placement_mode_idx == 0;
            let hanger_active_iid = self.hanger_ui.target_instance_id;
            let split_picking = self.split_ui.open && self.split_ui.picking_face;
            let studio_picking = label_picking || sprue_picking || hanger_picking || split_picking;
            let compare_picking = compare_studio && self.compare_ui.picking_faces;
            if (studio_picking || measure_studio || compare_picking || edit_mesh_studio || move_face_studio)
                && !over_compass
                && !over_view_bar
                && !over_studio_hud
                && resp.hovered()
            {
                ctx.set_cursor_icon(egui::CursorIcon::Crosshair);
            }
            if move_face_studio
                && !over_compass
                && !over_view_bar
                && !over_studio_hud
                && self.compass_drag.at.is_none()
            {
                if let Some(pos) = resp.hover_pos() {
                    let hit = viewport::pick_triangle(
                        &self.job,
                        &self.camera,
                        rect,
                        pos,
                        self.move_face_ui.target_instance_id,
                    );
                    self.on_move_face_hover(
                        hit.map(|(_, tri, _)| tri),
                        hit.map(|(_, _, wp)| wp),
                    );
                } else {
                    self.on_move_face_hover(None, None);
                }
            }
            if compare_picking
                && !over_compass
                && !over_view_bar
                && !over_studio_hud
                && self.compass_drag.at.is_none()
            {
                if let Some(pos) = resp.hover_pos()
                    && let Some(pair) = self.resolve_compare_pair()
                {
                    let side = self.compare_ui.active_pick_side();
                    let hit = viewport::pick_compare_triangle(
                        &pair.mesh_a,
                        &pair.tf_a,
                        &pair.mesh_b,
                        &pair.tf_b,
                        &self.camera,
                        rect,
                        pos,
                        side,
                    );
                    self.on_compare_hover(hit.map(|ti| (side, ti)));
                } else {
                    self.on_compare_hover(None);
                }
            }
            if edit_mesh_studio
                && !over_compass
                && !over_view_bar
                && !over_studio_hud
                && self.compass_drag.at.is_none()
            {
                use crate::ui_modals::edit_mesh::EditMeshSelectMode;
                let (shift, ctrl) = ui.input(|i| (i.modifiers.shift, i.modifiers.command || i.modifiers.alt));
                if let Some(pos) = resp.hover_pos() {
                    if self.edit_mesh_ui.mode == EditMeshSelectMode::Brush {
                        ui.painter().circle_stroke(
                            pos,
                            self.edit_mesh_ui.brush_radius_px,
                            egui::Stroke::new(1.5, t.accent),
                        );
                    }
                    let new_hov = viewport::pick_triangle(
                        &self.job,
                        &self.camera,
                        rect,
                        pos,
                        self.edit_mesh_ui.target_instance_id,
                    )
                    .map(|(_, tri, _)| tri);
                    if self.edit_mesh_ui.hovered_tri != new_hov {
                        self.edit_mesh_ui.hovered_tri = new_hov;
                        self.refresh_edit_mesh_highlight();
                    }
                } else if self.edit_mesh_ui.hovered_tri.is_some() {
                    self.edit_mesh_ui.hovered_tri = None;
                    self.refresh_edit_mesh_highlight();
                }

                if self.edit_mesh_ui.mode == EditMeshSelectMode::Brush
                    && resp.dragged_by(egui::PointerButton::Primary)
                    && let Some(pos) = resp.interact_pointer_pos()
                    && let Some(iid) = self.edit_mesh_ui.target_instance_id
                {
                    let tris = viewport::select_triangles_in_brush(
                        &self.job,
                        &self.camera,
                        rect,
                        pos,
                        self.edit_mesh_ui.brush_radius_px,
                        iid,
                    );
                    if !tris.is_empty() {
                        let set: std::collections::HashSet<usize> = tris.into_iter().collect();
                        self.apply_edit_mesh_picked_set(&set, !ctrl, ctrl);
                    }
                } else if self.edit_mesh_ui.mode == EditMeshSelectMode::Box {
                    if resp.drag_started_by(egui::PointerButton::Primary)
                        && let Some(pos) = resp.interact_pointer_pos()
                    {
                        self.edit_mesh_ui.box_drag_start = Some(pos);
                        self.edit_mesh_ui.box_drag_current = Some(pos);
                    }
                    if resp.dragged_by(egui::PointerButton::Primary)
                        && let Some(pos) = resp.interact_pointer_pos()
                    {
                        self.edit_mesh_ui.box_drag_current = Some(pos);
                    }
                    if let (Some(a), Some(b)) =
                        (self.edit_mesh_ui.box_drag_start, self.edit_mesh_ui.box_drag_current)
                    {
                        let box_rect = egui::Rect::from_two_pos(a, b);
                        ui.painter().rect_filled(
                            box_rect,
                            0.0,
                            egui::Color32::from_rgba_unmultiplied(
                                t.accent.r(),
                                t.accent.g(),
                                t.accent.b(),
                                32,
                            ),
                        );
                        ui.painter().rect_stroke(
                            box_rect,
                            0.0,
                            egui::Stroke::new(1.5, t.accent),
                            egui::StrokeKind::Inside,
                        );
                    }
                    if resp.drag_stopped_by(egui::PointerButton::Primary) {
                        if let (Some(a), Some(b), Some(iid)) = (
                            self.edit_mesh_ui.box_drag_start.take(),
                            self.edit_mesh_ui.box_drag_current.take(),
                            self.edit_mesh_ui.target_instance_id,
                        ) {
                            let box_rect = egui::Rect::from_two_pos(a, b);
                            if box_rect.width() >= 4.0 || box_rect.height() >= 4.0 {
                                let tris = viewport::select_triangles_in_screen_rect(
                                    &self.job,
                                    &self.camera,
                                    rect,
                                    box_rect,
                                    iid,
                                );
                                let set: std::collections::HashSet<usize> = tris.into_iter().collect();
                                self.apply_edit_mesh_picked_set(&set, shift, ctrl);
                            }
                        }
                    }
                }
            }
            if measure_studio
                && !over_compass
                && !over_view_bar
                && !over_studio_hud
                && self.compass_drag.at.is_none()
                && let Some(pos) = resp.hover_pos()
            {
                self.measure_ui.hovered_snap =
                    viewport::pick_measure_snap(&self.job, &self.camera, rect, pos, &self.measure_ui);
            } else if measure_studio {
                self.measure_ui.hovered_snap = None;
            }
            if !over_compass
                && !over_view_bar
                && !over_studio_hud
                && self.compass_drag.at.is_none()
                && (self.align_face_target.is_some() || studio_picking)
                && let Some(pos) = resp.hover_pos()
            {
                let filter = if label_picking {
                    label_active_iid
                } else if sprue_picking {
                    sprue_active_iid
                } else if split_picking {
                    None
                } else {
                    self.align_face_target
                };
                if let Some(pick) = viewport::pick_face(&self.job, &self.camera, rect, pos, filter) {
                    if self.hovered_face != Some((pick.instance_id, pick.tri_index)) {
                        let hl = viewport::build_face_highlight_scene(&pick, t);
                        if let Ok(mut guard) = self.hl_slot.lock() {
                            *guard = Some(hl);
                        }
                        self.hl_key = self.hl_key.wrapping_add(1).max(1);
                        self.hovered_face = Some((pick.instance_id, pick.tri_index));
                    }
                } else if self.hovered_face.is_some() {
                    self.hovered_face = None;
                    self.collision_overlay_nonempty = true;
                    self.rebuild_analysis_overlay();
                }
            } else if firewall_brush
                && !over_compass
                && !over_view_bar
                && self.compass_drag.at.is_none()
            {
                if resp.hovered() {
                    ctx.set_cursor_icon(egui::CursorIcon::Crosshair);
                }
                let mut picked_at_hover: Option<(egui::Pos2, Vec<_>)> = None;
                if let Some(pos) = resp.hover_pos() {
                    let brush_rect = egui::Rect::from_center_size(
                        pos,
                        egui::vec2(self.firewall_ui.brush_size_px, self.firewall_ui.brush_size_px),
                    );
                    let stroke_col = if firewall_add {
                        egui::Color32::from_rgb(34, 197, 94)
                    } else {
                        egui::Color32::from_rgb(239, 68, 68)
                    };
                    ui.painter().rect_stroke(
                        brush_rect,
                        0.0,
                        egui::Stroke::new(1.5, stroke_col),
                        egui::StrokeKind::Inside,
                    );
                    let target_wall = self
                        .firewall_ui
                        .active_add_stroke_wall
                        .or(self.firewall_ui.add_target_wall);
                    let hits = if firewall_add {
                        viewport::pick_firewall_add_voxels_in_brush(
                            &self.job,
                            &self.firewall_ui.wall_grids,
                            &self.camera,
                            rect,
                            pos,
                            self.firewall_ui.brush_size_px,
                            target_wall,
                        )
                    } else {
                        viewport::pick_firewall_voxels_in_brush(
                            &self.job,
                            &self.firewall_ui.wall_grids,
                            &self.camera,
                            rect,
                            pos,
                            self.firewall_ui.brush_size_px,
                        )
                    };
                    let new_hovered: std::collections::HashSet<_> = hits.iter().copied().collect();
                    if new_hovered != self.firewall_ui.hovered_voxels
                        || self.firewall_ui.hovered_add_mode != firewall_add
                    {
                        self.firewall_ui.hovered_voxels = new_hovered;
                        self.firewall_ui.hovered_add_mode = firewall_add;
                        self.rebuild_analysis_overlay();
                    }
                    picked_at_hover = Some((pos, hits));
                } else if !self.firewall_ui.hovered_voxels.is_empty() {
                    self.firewall_ui.hovered_voxels.clear();
                    self.rebuild_analysis_overlay();
                }

                let dragging = resp.dragged_by(egui::PointerButton::Primary);
                let clicked = resp.clicked_by(egui::PointerButton::Primary);
                if (dragging || clicked)
                    && let Some(pos) = resp.interact_pointer_pos()
                {
                    let hits = match picked_at_hover {
                        Some((hp, h)) if hp == pos => h,
                        _ => {
                            let target_wall = self
                                .firewall_ui
                                .active_add_stroke_wall
                                .or(self.firewall_ui.add_target_wall);
                            if firewall_add {
                                viewport::pick_firewall_add_voxels_in_brush(
                                    &self.job,
                                    &self.firewall_ui.wall_grids,
                                    &self.camera,
                                    rect,
                                    pos,
                                    self.firewall_ui.brush_size_px,
                                    target_wall,
                                )
                            } else {
                                viewport::pick_firewall_voxels_in_brush(
                                    &self.job,
                                    &self.firewall_ui.wall_grids,
                                    &self.camera,
                                    rect,
                                    pos,
                                    self.firewall_ui.brush_size_px,
                                )
                            }
                        }
                    };
                    if firewall_add && self.firewall_ui.active_add_stroke_wall.is_none() {
                        self.firewall_ui.active_add_stroke_wall = hits.first().map(|&(w, _, _)| w);
                    }
                    self.apply_firewall_voxel_brush(&hits, firewall_add);
                }
                if resp.drag_stopped_by(egui::PointerButton::Primary)
                    || (clicked && !dragging)
                    || ui.input(|i| i.pointer.primary_released())
                {
                    self.commit_firewall_brush_stroke();
                    self.firewall_ui.active_add_stroke_wall = None;
                }
            } else if self.firewall_ui.open
                && !firewall_brush
                && !self.firewall_ui.candidates.is_empty()
                && let Some(pos) = resp.hover_pos()
                && !over_compass
                && !over_view_bar
            {
                let hovered = viewport::pick_firewall_candidate(
                    &self.firewall_ui.candidates,
                    &self.camera,
                    rect,
                    pos,
                );
                if self.firewall_ui.hovered_candidate_id != hovered {
                    self.firewall_ui.hovered_candidate_id = hovered;
                    self.rebuild_analysis_overlay();
                }
            } else if self.hovered_face.is_some() && self.align_face_target.is_none() && !studio_picking {
                self.hovered_face = None;
                self.collision_overlay_nonempty = true;
                self.rebuild_analysis_overlay();
            }

            let primary_click = resp.clicked_by(egui::PointerButton::Primary)
                || ((studio_picking || measure_studio || compare_picking)
                    && resp.drag_stopped_by(egui::PointerButton::Primary));
            if !editing_locked
                && !over_compass
                && !over_view_bar
                && !over_studio_hud
                && self.compass_drag.at.is_none()
                && primary_click
                && let Some(pos) = resp.interact_pointer_pos()
            {
                self.viewport_ctx_menu = None;
                if label_cyl_picking {
                    if let Some(cyl) = viewport::pick_cylinder(
                        &self.job,
                        &self.camera,
                        rect,
                        pos,
                        label_active_iid,
                    ) {
                        self.label_ui.cylinder_radius_mm = cyl.radius_mm.clamp(1.0, 5000.0);
                        if self.label_ui.conform_mode_idx == 1 {
                            self.label_ui.arc_cylinder_center_world = Some(cyl.world_center);
                            self.label_ui.arc_cylinder_radius_mm = Some(cyl.radius_mm);
                            self.label_ui.arc_center_at_anchor = true;
                            self.label_ui.offset_uv_mm = [0.0, 0.0];
                        }
                        self.label_ui.picking_arc_cylinder = false;
                        self.label_ui.show_preview = true;
                        self.mark_dirty();
                        self.status = format!(
                            "Picked cylinder R = {:.2} mm at ({:.1}, {:.1}, {:.1}) mm",
                            cyl.radius_mm,
                            cyl.world_center[0],
                            cyl.world_center[1],
                            cyl.world_center[2]
                        );
                    } else {
                        self.status =
                            "No cylinder or circular rim detected there — click a cylindrical wall or circular edge."
                                .to_owned();
                    }
                } else if label_picking {
                    if let Some(pick) = viewport::pick_face(&self.job, &self.camera, rect, pos, label_active_iid) {
                        self.label_ui.picked_world_point = Some(pick.world_point);
                        self.label_ui.picked_world_normal = Some(pick.world_normal);
                        self.label_ui.picked_face_center = Some(pick.face_center);
                        self.label_ui.offset_uv_mm = [0.0, 0.0];
                        self.label_ui.show_preview = true;
                        self.mark_dirty();
                        self.status = format!(
                            "Picked label surface at ({:.1}, {:.1}, {:.1}) mm",
                            pick.world_point[0], pick.world_point[1], pick.world_point[2]
                        );
                    }
                } else if sprue_picking {
                    if let Some(pick) = viewport::pick_face(&self.job, &self.camera, rect, pos, sprue_active_iid) {
                        self.sprue_ui.picked_world_point = Some(pick.world_point);
                        self.sprue_ui.picked_world_normal = Some(pick.world_normal);
                        self.sprue_ui.show_preview = true;
                        self.mark_dirty();
                        self.status = format!(
                            "Picked sprue branch anchor at ({:.1}, {:.1}, {:.1}) mm",
                            pick.world_point[0], pick.world_point[1], pick.world_point[2]
                        );
                    }
                } else if hanger_picking {
                    if let Some(pick) = viewport::pick_face(&self.job, &self.camera, rect, pos, hanger_active_iid) {
                        self.hanger_ui.picked_world_point = Some(pick.world_point);
                        self.hanger_ui.picked_world_normal = Some(pick.world_normal);
                        self.hanger_ui.show_preview = true;
                        self.mark_dirty();
                        self.status = format!(
                            "Picked AMT hanger surface at ({:.1}, {:.1}, {:.1}) mm",
                            pick.world_point[0], pick.world_point[1], pick.world_point[2]
                        );
                    }
                } else if split_picking {
                    if let Some(pick) = viewport::pick_face(&self.job, &self.camera, rect, pos, None) {
                        self.on_split_face_picked(&pick);
                    }
                } else if measure_studio {
                    if let Some(snap) =
                        viewport::pick_measure_snap(&self.job, &self.camera, rect, pos, &self.measure_ui)
                    {
                        self.on_measure_click(snap);
                    }
                } else if compare_picking {
                    if let Some(pair) = self.resolve_compare_pair() {
                        let side = self.compare_ui.active_pick_side();
                        if let Some(tri_idx) = viewport::pick_compare_triangle(
                            &pair.mesh_a,
                            &pair.tf_a,
                            &pair.mesh_b,
                            &pair.tf_b,
                            &self.camera,
                            rect,
                            pos,
                            side,
                        ) {
                            self.on_compare_click(side, tri_idx);
                        }
                    }
                } else if edit_mesh_studio {
                    let (shift, ctrl) =
                        ui.input(|i| (i.modifiers.shift, i.modifiers.command || i.modifiers.alt));
                    if let Some((_, tri_idx, _)) = viewport::pick_triangle(
                        &self.job,
                        &self.camera,
                        rect,
                        pos,
                        self.edit_mesh_ui.target_instance_id,
                    ) {
                        self.on_edit_mesh_click(tri_idx, shift, ctrl);
                    }
                } else if move_face_studio {
                    let (shift, ctrl) =
                        ui.input(|i| (i.modifiers.shift, i.modifiers.command || i.modifiers.alt));
                    if let Some((_, tri_idx, wp)) = viewport::pick_triangle(
                        &self.job,
                        &self.camera,
                        rect,
                        pos,
                        self.move_face_ui.target_instance_id,
                    ) {
                        self.on_move_face_click(tri_idx, wp, shift, ctrl);
                    }
                } else if self.firewall_ui.open && !firewall_brush {
                    if let Some(cand_id) = viewport::pick_firewall_candidate(
                        &self.firewall_ui.candidates,
                        &self.camera,
                        rect,
                        pos,
                    ) {
                        self.delete_firewall_candidate(cand_id);
                    }
                } else if firewall_brush {
                    // Handled by the square voxel brush interaction block above.
                } else if isolated_view {
                    // Isolated viewport (Part Repair / Label Studio): ignore build-chamber part selection clicks.
                } else if let Some(target_id) = self.align_face_target {
                    if let Some(pick) = viewport::pick_face(&self.job, &self.camera, rect, pos, Some(target_id)) {
                        let can_rotate = self.job.instance(pick.instance_id).is_some_and(|i| {
                            !i.locked && i.constraint != RotationConstraint::Fixed
                        });
                        if can_rotate {
                            self.push_undo();
                            self.job.align_instance_face_to_neg_z(pick.instance_id, pick.local_normal);
                            self.job.clamp_instance_above_floor(pick.instance_id);
                            self.euler_edit.remove(&pick.instance_id);
                            self.mark_dirty();
                            self.status = "Aligned selected face to -Z".to_owned();
                        } else {
                            self.status = "Part has Fixed rotation or locked placement".to_owned();
                        }
                        self.clear_align_face_mode();
                    }
                } else if rot_handle.is_some_and(|(p, _)| pos.distance(p) <= 14.0) {
                    self.rotate_gizmo_open = !self.rotate_gizmo_open;
                    self.status = if self.rotate_gizmo_open {
                        "Rotation gizmo opened (drag X/Y/Z ring, Esc or click handle to close)".to_owned()
                    } else {
                        "Rotation gizmo closed".to_owned()
                    };
                } else if gizmo
                    .as_ref()
                    .and_then(|g| pick_gizmo_ring(g, pos, 12.0))
                    .is_some()
                {
                    // Keep the rotation gizmo open when clicking directly on a ring without dragging.
                } else {
                    let hit = viewport::pick_instance(&self.job, &self.camera, rect, pos);
                    if ui.input(|i| i.modifiers.command) {
                        if let Some(iid) = hit {
                            self.toggle_select_instance(iid);
                        }
                    } else {
                        self.select_instance_or_group(hit);
                    }
                }
            }

            if !editing_locked
                && !isolated_view
                && !over_compass
                && !over_view_bar
                && self.compass_drag.at.is_none()
                && resp.secondary_clicked()
                && let Some(pos) = resp.interact_pointer_pos()
            {
                let hit = viewport::pick_instance(&self.job, &self.camera, rect, pos);
                if let Some(iid) = hit {
                    if !self.selected_set.contains(&iid) {
                        self.select_instance(Some(iid));
                    }
                    self.viewport_ctx_menu =
                        Some(crate::app::ViewportContextTarget::Part(iid));
                } else if viewport::pick_no_build_zone(&self.job, &self.camera, rect, pos) {
                    self.viewport_ctx_menu =
                        Some(crate::app::ViewportContextTarget::NoBuildZone);
                } else {
                    self.viewport_ctx_menu =
                        Some(crate::app::ViewportContextTarget::EmptySpace);
                }
            }

            if let Some(ctx_target) = self.viewport_ctx_menu {
                match ctx_target {
                    crate::app::ViewportContextTarget::Part(ctx_id) => {
                        let target_inst = self
                            .job
                            .instances
                            .iter()
                            .find(|i| i.id == ctx_id)
                            .or_else(|| {
                                self.selected
                                    .and_then(|id| self.job.instances.iter().find(|i| i.id == id))
                            });
                        if let Some(inst) = target_inst {
                            let info = InstanceContextMenuInfo {
                                studio: self.active_studio,
                                id: inst.id,
                                part_id: inst.part_id,
                                hidden: inst.hidden,
                                transparent: inst.transparent,
                                locked: inst.locked,
                                in_group: self.job.instances.iter().any(|i| {
                                    self.selected_set.contains(&i.id) && i.group_id.is_some()
                                }),
                                is_selected: true,
                                selected_count: self.selected_set.len(),
                            };
                            if let Some(action) =
                                draw_shared_instance_context_menu(ctx, &resp, info, &self.job.groups)
                            {
                                self.viewport_ctx_menu = None;
                                self.apply_instance_context_action(action);
                            }
                        }
                    }
                    crate::app::ViewportContextTarget::NoBuildZone => {
                        enum NbzMenuAction {
                            ToggleEdit,
                            ToggleVisible,
                            ToggleEnabled,
                            ToggleLocked,
                            Clear,
                            ZoomAll,
                            Import,
                        }
                        let mut nbz_act: Option<NbzMenuAction> = None;
                        let nbz_meta = self
                            .job
                            .no_build_zone
                            .as_ref()
                            .map(|z| (z.visible, z.enabled, z.locked));
                        let nbz_editing = self.nbz_editing;
                        egui::Popup::context_menu(&resp).show(|ui| {
                            ui.label(egui::RichText::new("No-Build Zone").strong());
                            ui.separator();
                            if let Some((vis, en, locked)) = nbz_meta {
                                let edit_lbl = if nbz_editing {
                                    "Finish Editing in Viewport"
                                } else {
                                    "Edit in Viewport"
                                };
                                if ui.button(edit_lbl).clicked() {
                                    nbz_act = Some(NbzMenuAction::ToggleEdit);
                                    ui.close();
                                }
                                if ui
                                    .button(if vis {
                                        "Hide No-Build Zone"
                                    } else {
                                        "Show No-Build Zone"
                                    })
                                    .clicked()
                                {
                                    nbz_act = Some(NbzMenuAction::ToggleVisible);
                                    ui.close();
                                }
                                if ui
                                    .button(if en {
                                        "Disable Keep-Out"
                                    } else {
                                        "Enable Keep-Out"
                                    })
                                    .clicked()
                                {
                                    nbz_act = Some(NbzMenuAction::ToggleEnabled);
                                    ui.close();
                                }
                                if ui
                                    .button(if locked {
                                        "Unlock Dragging"
                                    } else {
                                        "Lock Dragging"
                                    })
                                    .clicked()
                                {
                                    nbz_act = Some(NbzMenuAction::ToggleLocked);
                                    ui.close();
                                }
                                if ui.button("Clear No-Build Zone").clicked() {
                                    nbz_act = Some(NbzMenuAction::Clear);
                                    ui.close();
                                }
                                ui.separator();
                            }
                            if ui.button("Import Parts...").clicked() {
                                nbz_act = Some(NbzMenuAction::Import);
                                ui.close();
                            }
                            if ui.button("Zoom All").clicked() {
                                nbz_act = Some(NbzMenuAction::ZoomAll);
                                ui.close();
                            }
                        });
                        if let Some(act) = nbz_act {
                            self.viewport_ctx_menu = None;
                            match act {
                                NbzMenuAction::ToggleEdit => {
                                    self.nbz_editing = !self.nbz_editing;
                                }
                                NbzMenuAction::ToggleVisible => {
                                    if let Some(z) = &mut self.job.no_build_zone {
                                        z.visible = !z.visible;
                                    }
                                    self.persist_no_build_zone();
                                    self.mark_dirty();
                                }
                                NbzMenuAction::ToggleEnabled => {
                                    if let Some(z) = &mut self.job.no_build_zone {
                                        z.enabled = !z.enabled;
                                    }
                                    self.persist_no_build_zone();
                                    self.mark_dirty();
                                }
                                NbzMenuAction::ToggleLocked => {
                                    if let Some(z) = &mut self.job.no_build_zone {
                                        z.locked = !z.locked;
                                    }
                                    self.persist_no_build_zone();
                                }
                                NbzMenuAction::Clear => {
                                    self.clear_no_build_zone();
                                    self.nbz_editing = false;
                                }
                                NbzMenuAction::ZoomAll => self.zoom_to_all(),
                                NbzMenuAction::Import => {
                                    if let Some(paths) = rfd::FileDialog::new()
                                        .add_filter(
                                        "3D Part / Project",
                                        &["stl", "STL", "3mf", "3MF", "step", "STEP", "stp", "STP", "x_t", "X_T", "p_t", "P_T", "nestc"],
                                    )
                                        .pick_files()
                                    {
                                        self.start_import_files(paths, ctx);
                                    }
                                }
                            }
                        }
                    }
                    crate::app::ViewportContextTarget::EmptySpace => {
                        enum EmptyMenuAction {
                            Import,
                            SelectAll,
                            InvertSelection,
                            ClearSelection,
                            Nest2d,
                            Nest3d,
                            ZoomAll,
                            ZoomPlatform,
                            ViewIso,
                            ViewTop,
                            ViewFront,
                            ToggleNbzVisible,
                            Undo,
                            Redo,
                        }
                        let mut empty_act: Option<EmptyMenuAction> = None;
                        let has_parts = !self.job.instances.is_empty();
                        let has_sel = !self.selected_set.is_empty();
                        let nbz_vis = self.job.no_build_zone.as_ref().map(|z| z.visible);
                        let can_undo = !self.undo_stack.is_empty();
                        let can_redo = !self.redo_stack.is_empty();
                        egui::Popup::context_menu(&resp).show(|ui| {
                            if ui.button("Import Parts...").clicked() {
                                empty_act = Some(EmptyMenuAction::Import);
                                ui.close();
                            }
                            if has_parts && ui.button("Select All (Ctrl+A)").clicked() {
                                empty_act = Some(EmptyMenuAction::SelectAll);
                                ui.close();
                            }
                            if has_parts && ui.button("Invert Selection (Ctrl+I)").clicked() {
                                empty_act = Some(EmptyMenuAction::InvertSelection);
                                ui.close();
                            }
                            if has_sel && ui.button("Clear Selection (Esc)").clicked() {
                                empty_act = Some(EmptyMenuAction::ClearSelection);
                                ui.close();
                            }
                            if has_parts {
                                ui.separator();
                                if ui.button("Auto-Nest 2D...").clicked() {
                                    empty_act = Some(EmptyMenuAction::Nest2d);
                                    ui.close();
                                }
                                if ui.button("Auto-Nest 3D...").clicked() {
                                    empty_act = Some(EmptyMenuAction::Nest3d);
                                    ui.close();
                                }
                            }
                            ui.separator();
                            ui.menu_button("Camera", |ui| {
                                if ui.button("Zoom All").clicked() {
                                    empty_act = Some(EmptyMenuAction::ZoomAll);
                                    ui.close();
                                }
                                if ui.button("Zoom Platform").clicked() {
                                    empty_act = Some(EmptyMenuAction::ZoomPlatform);
                                    ui.close();
                                }
                                ui.separator();
                                if ui.button("Isometric").clicked() {
                                    empty_act = Some(EmptyMenuAction::ViewIso);
                                    ui.close();
                                }
                                if ui.button("Top (+Z)").clicked() {
                                    empty_act = Some(EmptyMenuAction::ViewTop);
                                    ui.close();
                                }
                                if ui.button("Front").clicked() {
                                    empty_act = Some(EmptyMenuAction::ViewFront);
                                    ui.close();
                                }
                            });
                            if let Some(vis) = nbz_vis {
                                if ui
                                    .button(if vis {
                                        "Hide No-Build Zone"
                                    } else {
                                        "Show No-Build Zone"
                                    })
                                    .clicked()
                                {
                                    empty_act = Some(EmptyMenuAction::ToggleNbzVisible);
                                    ui.close();
                                }
                            }
                            if can_undo || can_redo {
                                ui.separator();
                                if ui
                                    .add_enabled(can_undo, egui::Button::new("Undo (Ctrl+Z)"))
                                    .clicked()
                                {
                                    empty_act = Some(EmptyMenuAction::Undo);
                                    ui.close();
                                }
                                if ui
                                    .add_enabled(can_redo, egui::Button::new("Redo (Ctrl+Y)"))
                                    .clicked()
                                {
                                    empty_act = Some(EmptyMenuAction::Redo);
                                    ui.close();
                                }
                            }
                        });
                        if let Some(act) = empty_act {
                            self.viewport_ctx_menu = None;
                            match act {
                                EmptyMenuAction::Import => {
                                    if let Some(paths) = rfd::FileDialog::new()
                                        .add_filter(
                                        "3D Part / Project",
                                        &["stl", "STL", "3mf", "3MF", "step", "STEP", "stp", "STP", "x_t", "X_T", "p_t", "P_T", "nestc"],
                                    )
                                        .pick_files()
                                    {
                                        self.start_import_files(paths, ctx);
                                    }
                                }
                                EmptyMenuAction::SelectAll => self.select_all_visible(),
                                EmptyMenuAction::InvertSelection => self.invert_selection(),
                                EmptyMenuAction::ClearSelection => self.select_instance(None),
                                EmptyMenuAction::Nest2d => self.open_nest2d_dialog(),
                                EmptyMenuAction::Nest3d => self.open_nest3d_dialog(),
                                EmptyMenuAction::ZoomAll => self.zoom_to_all(),
                                EmptyMenuAction::ZoomPlatform => self.zoom_to_platform(),
                                EmptyMenuAction::ViewIso => {
                                    self.camera.set_view(solidcraft_viewport::StandardView::Iso);
                                    self.zoom_to_platform();
                                }
                                EmptyMenuAction::ViewTop => {
                                    self.camera.set_view(solidcraft_viewport::StandardView::Top);
                                    self.zoom_to_platform();
                                }
                                EmptyMenuAction::ViewFront => {
                                    self.camera.set_view(solidcraft_viewport::StandardView::Front);
                                    self.zoom_to_platform();
                                }
                                EmptyMenuAction::ToggleNbzVisible => {
                                    if let Some(z) = &mut self.job.no_build_zone {
                                        z.visible = !z.visible;
                                    }
                                    self.persist_no_build_zone();
                                    self.mark_dirty();
                                }
                                EmptyMenuAction::Undo => {
                                    self.undo();
                                }
                                EmptyMenuAction::Redo => {
                                    self.redo();
                                }
                            }
                        }
                    }
                }
            }

            self.sync_scene_if_dirty();

            let painter = ui.painter_at(rect);
            paint_background(&painter, rect, t.viewport_top, t.viewport_middle, t.viewport_bottom);

            let ppp = ctx.pixels_per_point();
            let size_px = [(rect.width() * ppp).max(1.0), (rect.height() * ppp).max(1.0)];
            let aspect = f64::from(rect.width() / rect.height().max(1.0));
            let [w, d, h] = self.job.machine.size_mm();
            let radius = f64::from((w * w + d * d + h * h).sqrt()) * 2.0;
            let vp = self.camera.view_proj(aspect, radius);
            let e = self.camera.eye().to_f32();
            let back = self.camera.back().to_f32();

            let cb = ViewportCallback(Frame {
                product_lights: Some(viewport::viewport_lights()),
                product: false,
                upload_error: None,
                key: self.scene_key,
                slot: self.scene_slot.clone(),
                sketch_key: 0,
                sketch_slot: self.empty_slot.clone(),
                hl_key: self.hl_key,
                hl_slot: self.hl_slot.clone(),
                hover_body: None,
                pv_key: 0,
                pv_slot: self.empty_slot.clone(),
                pv_hide: true,
                preview_bounds: None,
                view_proj: vp.to_f32(),
                turned_depth: Some(vp.turned_depth_f32()),
                back,
                size_px,
                clip: Default::default(),
                clip_hatch: Default::default(),
                selection_all: false,
                cap: [0.0; 4],
                images: Vec::new(),
                clouds: Vec::new(),
                analysis: [0.0; 8],
                analysis_colors: [0.0; 44],
                access: None,
                outline: true,
                eye: [e[0], e[1], e[2], if self.camera.fov > 0.0 { 1.0 } else { 0.0 }],
                ao_radius: 12.0,
                ao_samples: 8,
                coarse_lod_px: None,
                edge_px: solidcraft_viewport_gpu::view::EDGE_PX,
                occlusion: false,
                ssaa: 1.0,
                hover_tint: [0.08, 0.08, 0.08],
                selection_tint: [0.93, 0.70, 0.22],
                hatch: [[0.5, 0.5, 0.5]; solidcraft_viewport::hatch::HATCH_COLOURS],
                sky: [0.0, 0.0, 1.0, 1.0],
                moving: self.current_moving_layer(),
                motions: Default::default(),
                ground: None,
            });
            painter.add(egui_wgpu::Callback::new_paint_callback(rect, cb));

            if let Some(bs) = self.box_select {
                let sel_rect = egui::Rect::from_two_pos(bs.start, bs.current);
                painter.rect(
                    sel_rect,
                    0.0,
                    t.accent.gamma_multiply(0.16),
                    egui::Stroke::new(1.5, t.accent),
                    egui::StrokeKind::Inside,
                );
            }
            if let Some((start, end)) = self.zoom_rect {
                let sel_rect = egui::Rect::from_two_pos(start, end);
                painter.rect(
                    sel_rect,
                    0.0,
                    t.accent.gamma_multiply(0.14),
                    egui::Stroke::new(1.5, t.accent),
                    egui::StrokeKind::Inside,
                );
            }

            if let Some(g) = &gizmo {
                let p = ui.painter_at(rect);
                let axis_colors = [t.axis_x, t.axis_y, t.axis_z];
                let axis_names = ["X", "Y", "Z"];
                for ring in &g.rings {
                    let color = axis_colors[ring.axis.min(2)];
                    let is_active = self.rotate_drag.as_ref().is_some_and(|rd| rd.axis == ring.axis)
                        || hovered_ring_axis == Some(ring.axis);
                    let stroke_w = if is_active { 3.2 } else { 1.8 };
                    let stroke_col = if is_active { color } else { color.gamma_multiply(0.85) };
                    if ring.screen_points.len() >= 2 {
                        p.add(egui::Shape::line(
                            ring.screen_points.clone(),
                            egui::Stroke::new(stroke_w, stroke_col),
                        ));
                    }
                    if let Some(tip) = ring.axis_tip {
                        p.line_segment([g.pivot_screen, tip], egui::Stroke::new(1.5, color.gamma_multiply(0.8)));
                        p.text(
                            tip + egui::vec2(5.0, -5.0),
                            egui::Align2::LEFT_BOTTOM,
                            axis_names[ring.axis.min(2)],
                            egui::FontId::proportional(11.5),
                            color,
                        );
                    }
                }
                if let Some(rd) = &self.rotate_drag {
                    draw_viewport_pill(
                        &p,
                        rd.pivot_screen + egui::vec2(0.0, -24.0),
                        format!("{:+.1}° {}", rd.angle_rad.to_degrees(), axis_names[rd.axis.min(2)]),
                        egui::FontId::monospace(12.0),
                        t.panel.gamma_multiply(0.92),
                        Some(egui::Stroke::new(1.0, axis_colors[rd.axis.min(2)])),
                        t.text,
                        egui::vec2(6.0, 3.0),
                        4.0,
                    );
                }
            }

            if measure_studio {
                let p = ui.painter_at(rect);

                // 1. Live rubber-band preview & snap reticle
                if let Some(snap) = self.measure_ui.hovered_snap
                    && let Some(sp) =
                        viewport::project_world_to_screen(&self.job, &self.camera, rect, snap.world_point)
                {
                    // Live rubber-band line from last pending pick to hovered snap
                    if let Some(last) = self.measure_ui.pending_picks.last()
                        && matches!(
                            self.measure_ui.mode,
                            crate::ui_modals::measure::MeasureToolMode::PointToPoint
                                | crate::ui_modals::measure::MeasureToolMode::Circular3Pt
                        )
                        && let Some(p0_sp) = viewport::project_world_to_screen(
                            &self.job,
                            &self.camera,
                            rect,
                            last.snap.world_point,
                        )
                    {
                        p.line_segment([p0_sp, sp], egui::Stroke::new(1.5, t.accent));
                        let live_m = nestcraft_core::measure::measure_point_to_point(
                            last.snap.world_point,
                            snap.world_point,
                        );
                        let mid = egui::pos2(0.5 * (p0_sp.x + sp.x), 0.5 * (p0_sp.y + sp.y) - 14.0);
                        draw_viewport_pill(
                            &p,
                            mid,
                            format!("{:.2} mm", live_m.distance_mm),
                            egui::FontId::monospace(11.0),
                            t.panel.gamma_multiply(0.90),
                            Some(egui::Stroke::new(1.0, t.accent)),
                            t.text,
                            egui::vec2(5.0, 2.0),
                            3.0,
                        );
                    }

                    // Snap reticle shape by SnapKind
                    let snap_col = match snap.kind {
                        nestcraft_core::measure::SnapKind::Vertex => egui::Color32::from_rgb(250, 204, 21),
                        nestcraft_core::measure::SnapKind::EdgeMidpoint => egui::Color32::from_rgb(52, 211, 153),
                        nestcraft_core::measure::SnapKind::EdgePoint => egui::Color32::from_rgb(245, 176, 44),
                        nestcraft_core::measure::SnapKind::FaceCenter => egui::Color32::from_rgb(192, 132, 252),
                        nestcraft_core::measure::SnapKind::Surface => t.accent,
                    };
                    match snap.kind {
                        nestcraft_core::measure::SnapKind::Vertex => {
                            let r = egui::Rect::from_center_size(sp, egui::vec2(10.0, 10.0));
                            p.rect_stroke(r, 0.0, egui::Stroke::new(2.0, snap_col), egui::StrokeKind::Outside);
                        }
                        nestcraft_core::measure::SnapKind::EdgeMidpoint => {
                            let r = 6.5;
                            let pts = vec![
                                egui::pos2(sp.x, sp.y - r),
                                egui::pos2(sp.x + r, sp.y),
                                egui::pos2(sp.x, sp.y + r),
                                egui::pos2(sp.x - r, sp.y),
                                egui::pos2(sp.x, sp.y - r),
                            ];
                            p.add(egui::Shape::line(pts, egui::Stroke::new(2.0, snap_col)));
                        }
                        nestcraft_core::measure::SnapKind::FaceCenter => {
                            let r = 6.5;
                            let pts = vec![
                                egui::pos2(sp.x, sp.y - r),
                                egui::pos2(sp.x + r, sp.y + r * 0.8),
                                egui::pos2(sp.x - r, sp.y + r * 0.8),
                                egui::pos2(sp.x, sp.y - r),
                            ];
                            p.add(egui::Shape::line(pts, egui::Stroke::new(2.0, snap_col)));
                        }
                        nestcraft_core::measure::SnapKind::EdgePoint
                        | nestcraft_core::measure::SnapKind::Surface => {
                            p.circle_stroke(sp, 5.5, egui::Stroke::new(2.0, snap_col));
                        }
                    }
                    let tag_galley = p.layout_no_wrap(
                        snap.kind.label().to_owned(),
                        egui::FontId::proportional(10.5),
                        snap_col,
                    );
                    let tag_center = sp + egui::vec2(10.0, -14.0) + tag_galley.size() * 0.5;
                    draw_viewport_pill(
                        &p,
                        tag_center,
                        snap.kind.label().to_owned(),
                        egui::FontId::proportional(10.5),
                        t.panel.gamma_multiply(0.86),
                        None,
                        snap_col,
                        egui::vec2(3.0, 1.0),
                        3.0,
                    );
                }

                // 2. Projected 2D dimension callout pills for all visible measurements
                for entry in &self.measure_ui.measurements {
                    if !entry.visible {
                        continue;
                    }
                    let anchor = entry.data.badge_anchor();
                    let Some(sp) =
                        viewport::project_world_to_screen(&self.job, &self.camera, rect, anchor)
                    else {
                        continue;
                    };
                    let accent = entry.data.accent_color();
                    let is_sel = self.measure_ui.selected_measurement == Some(entry.id);
                    let badge_rect = draw_viewport_pill(
                        &p,
                        sp + egui::vec2(0.0, -16.0),
                        format!("#{} {}", entry.id, entry.data.badge_label()),
                        egui::FontId::monospace(11.5),
                        t.panel.gamma_multiply(0.94),
                        Some(egui::Stroke::new(if is_sel { 1.8 } else { 1.1 }, accent)),
                        t.text,
                        egui::vec2(6.0, 3.0),
                        4.0,
                    );
                    p.line_segment([sp, badge_rect.center_bottom()], egui::Stroke::new(1.0, accent.gamma_multiply(0.75)));
                }
            }

            if !centerpoints.is_empty() || rot_handle.is_some() {
                let p = ui.painter_at(rect);
                for ch in &centerpoints {
                    let is_hovered = hovered_center.is_some_and(|h| h.id == ch.id);
                    let fill = if ch.valid { t.accent } else { t.error };
                    let size = if is_hovered { 9.0 } else { 7.0 };
                    p.rect(
                        egui::Rect::from_center_size(ch.screen_pos, egui::vec2(size, size)),
                        1.0,
                        fill,
                        egui::Stroke::new(1.5, t.panel),
                        egui::StrokeKind::Outside,
                    );
                }
                if let Some((rot_pos, _)) = rot_handle {
                    let active = self.rotate_gizmo_open || self.rotate_drag.is_some() || hovered_rot.is_some();
                    let r = if active { 10.5 } else { 9.0 };
                    let bg = if active { t.accent } else { t.panel.gamma_multiply(0.92) };
                    let fg = if active { t.selected_ink } else { t.accent };
                    p.circle(rot_pos, r, bg, egui::Stroke::new(1.5, t.accent));
                    // Draw a curved rotation arc + arrowhead inside the handle.
                    let arc_r = r * 0.54;
                    let steps = 12usize;
                    let start_a = -0.35_f32;
                    let end_a = 4.05_f32;
                    let pts: Vec<egui::Pos2> = (0..=steps)
                        .map(|i| {
                            let a = start_a + (end_a - start_a) * (i as f32 / steps as f32);
                            egui::pos2(rot_pos.x + arc_r * a.cos(), rot_pos.y + arc_r * a.sin())
                        })
                        .collect();
                    p.add(egui::Shape::line(pts, egui::Stroke::new(1.6, fg)));
                    let tip = egui::pos2(rot_pos.x + arc_r * end_a.cos(), rot_pos.y + arc_r * end_a.sin());
                    let tang = egui::vec2(-end_a.sin(), end_a.cos());
                    let rad = egui::vec2(end_a.cos(), end_a.sin());
                    p.add(egui::Shape::convex_polygon(
                        vec![tip + tang * 2.5, tip - tang * 1.8 + rad * 2.6, tip - tang * 1.8 - rad * 2.4],
                        fg,
                        egui::Stroke::NONE,
                    ));
                }
            }

            if rect.width() >= 140.0 && rect.height() >= 140.0 {
                let nav = view_compass::orbit(ui, &mut self.compass_drag, ui.rect_contains_pointer(rect), |p| {
                    p.distance(compass_centre) <= 49.5
                });
                if let Some(step) = nav.step {
                    self.camera.orbit_unlimited_through_roll(-step.dx, step.dy);
                }
                let (right, up, back_v) = self.camera.basis();
                let compass = Compass {
                    clip: rect,
                    centre: compass_centre,
                    axes: ViewAxes {
                        right: right.into(),
                        up: up.into(),
                        back: back_v.into(),
                    },
                    hover: ui.input(|i| i.pointer.hover_pos()).filter(|p| rect.contains(*p)),
                    orbiting: nav.orbiting,
                    snap_hint: false,
                    home_label: "Reset isometric view".to_owned(),
                    turn_around_label: None,
                };
                match view_compass::show(ui, &compass) {
                    Some(ViewAction::Snap { direction, .. }) => {
                        let dir = if self.camera.back().dot(direction.into()) > 0.9999 {
                            [-direction[0], -direction[1], -direction[2]]
                        } else {
                            direction
                        };
                        self.camera = self.camera.looking_from(dir.into());
                    }
                    Some(ViewAction::Home) => {
                        self.camera = self.default_camera_for_job();
                    }
                    Some(ViewAction::TurnAround) | None => {}
                }
            }

            if !isolated_view && rect.width() >= 260.0 && rect.height() >= 80.0 {
                let current_view = self.current_standard_view();
                let has_visible_parts = self.job.instances.iter().any(|i| self.job.is_instance_visible(i));
                let has_selected = !self.selected_set.is_empty();
                let is_ortho = self.camera.fov <= 0.0;
                let show_edges = self.scene_cache.show_edges;
                let bar_max_rect = egui::Rect::from_min_max(
                    rect.left_top() + egui::vec2(10.0, 10.0),
                    egui::pos2((rect.right() - 120.0).max(rect.left() + 220.0), rect.top() + 80.0),
                );
                let mut do_zoom_parts = false;
                let mut do_zoom_selected = false;
                let mut do_zoom_platform = false;
                let mut do_zoom_all = false;
                let mut do_toggle_zoom_rect = false;
                let mut do_toggle_proj = false;
                let mut do_toggle_edges = false;

                let bar_resp = ui.scope_builder(egui::UiBuilder::new().max_rect(bar_max_rect), |ui| {
                    egui::Frame::new()
                        .fill(t.panel.gamma_multiply(0.92))
                        .stroke(egui::Stroke::new(1.0, t.border))
                        .corner_radius(t.radius_sm)
                        .inner_margin(egui::Margin::symmetric(8, 4))
                        .show(ui, |ui| {
                            ui.horizontal_wrapped(|ui| {
                                ui.spacing_mut().item_spacing.x = t.space_4;
                                for &v in &VIEW_CYCLE {
                                    let active = current_view == Some(v);
                                    let text = egui::RichText::new(view_label(v)).small().color(if active {
                                        t.accent
                                    } else {
                                        t.text_dim
                                    });
                                    if ui
                                        .selectable_label(active, text)
                                        .backing_on_hover_text(format!("Switch to {} view (Space cycles)", view_label(v)))
                                        .clicked()
                                    {
                                        self.set_standard_view(v);
                                    }
                                }
                                StageBar::separator(ui);
                                if ui
                                    .add_enabled_ui(has_visible_parts, |ui| {
                                        StageBar::icon_action(ui, "nc_zoom_parts", "Zoom to All Parts")
                                            .backing_on_hover_text("Zoom to All Parts — frame all visible parts")
                                    })
                                    .inner
                                    .clicked()
                                {
                                    do_zoom_parts = true;
                                }
                                if ui
                                    .add_enabled_ui(has_selected, |ui| {
                                        StageBar::icon_action(ui, "nc_zoom_selected", "Zoom to Selected")
                                            .backing_on_hover_text("Zoom to Selected — frame selected part(s)")
                                    })
                                    .inner
                                    .clicked()
                                {
                                    do_zoom_selected = true;
                                }
                                if StageBar::icon_action(ui, "nc_zoom_platform", "Zoom to Platform")
                                    .backing_on_hover_text("Zoom to Platform — frame the machine build platform")
                                    .clicked()
                                {
                                    do_zoom_platform = true;
                                }
                                if StageBar::icon_action(ui, "nc_zoom_all", "Zoom to All")
                                    .backing_on_hover_text("Zoom to All — frame the platform and all visible parts")
                                    .clicked()
                                {
                                    do_zoom_all = true;
                                }
                                let zoom_sel_resp = StageBar::icon_action(ui, "nc_zoom_selection", "Zoom to Selection")
                                    .backing_on_hover_text(
                                        "Zoom to Selection — right-drag a rectangle in the viewport to zoom (Esc to cancel)",
                                    );
                                if self.zoom_rect_mode {
                                    ui.painter().rect_stroke(
                                        zoom_sel_resp.rect,
                                        t.control_radius,
                                        egui::Stroke::new(1.5, t.accent),
                                        egui::StrokeKind::Inside,
                                    );
                                }
                                if zoom_sel_resp.clicked() {
                                    do_toggle_zoom_rect = true;
                                }
                                StageBar::separator(ui);
                                let proj_text = egui::RichText::new(if is_ortho { "Ortho" } else { "Persp" })
                                    .small()
                                    .color(if is_ortho { t.accent } else { t.text_dim });
                                if ui
                                    .selectable_label(is_ortho, proj_text)
                                    .backing_on_hover_text(
                                        "Toggle camera projection between Perspective and Isometric (Orthographic)",
                                    )
                                    .clicked()
                                {
                                    do_toggle_proj = true;
                                }
                                let edges_text = egui::RichText::new("Show Edges")
                                    .small()
                                    .color(if show_edges { t.accent } else { t.text_dim });
                                if ui
                                    .selectable_label(show_edges, edges_text)
                                    .backing_on_hover_text("Toggle sharp feature edges on parts")
                                    .clicked()
                                {
                                    do_toggle_edges = true;
                                }
                            });
                        })
                        .response
                });
                self.view_bar_rect = Some(bar_resp.inner.rect);

                if do_zoom_parts {
                    self.zoom_to_all_parts();
                } else if do_zoom_selected {
                    self.zoom_to_selected();
                } else if do_zoom_platform {
                    self.zoom_to_platform();
                } else if do_zoom_all {
                    self.zoom_to_all();
                } else if do_toggle_zoom_rect {
                    self.zoom_rect_mode = !self.zoom_rect_mode;
                    self.zoom_rect = None;
                    self.status = if self.zoom_rect_mode {
                        "Right-drag a rectangle in the viewport to zoom (Esc to cancel)".to_owned()
                    } else {
                        "Cancelled zoom to selection".to_owned()
                    };
                } else if do_toggle_proj {
                    self.toggle_projection();
                } else if do_toggle_edges {
                    self.toggle_show_edges();
                }
            } else {
                self.view_bar_rect = None;
            }

            let faulty_ids = self.faulty_placed_instance_ids_cached();
            if !isolated_view && !faulty_ids.is_empty() && rect.width() >= 180.0 && rect.height() >= 120.0 {
                let badge_max_rect = egui::Rect::from_min_max(
                    rect.right_bottom() - egui::vec2(220.0, 52.0),
                    rect.right_bottom() - egui::vec2(12.0, 12.0),
                );
                let badge_resp = ui.scope_builder(
                    egui::UiBuilder::new()
                        .max_rect(badge_max_rect)
                        .layout(egui::Layout::right_to_left(egui::Align::Max)),
                    |ui| {
                        let frame_resp = egui::Frame::new()
                            .fill(t.panel.gamma_multiply(0.94))
                            .stroke(egui::Stroke::new(1.25, t.error))
                            .corner_radius(t.radius_sm)
                            .inner_margin(egui::Margin::symmetric(10, 6))
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    let (icon_rect, _) =
                                        ui.allocate_exact_size(egui::vec2(18.0, 16.0), egui::Sense::hover());
                                    let p = ui.painter();
                                    let tri = vec![
                                        egui::pos2(icon_rect.center().x, icon_rect.top() + 1.0),
                                        egui::pos2(icon_rect.right() - 1.0, icon_rect.bottom() - 1.0),
                                        egui::pos2(icon_rect.left() + 1.0, icon_rect.bottom() - 1.0),
                                    ];
                                    p.add(egui::Shape::convex_polygon(
                                        tri,
                                        t.error,
                                        egui::Stroke::new(1.0, t.error),
                                    ));
                                    p.text(
                                        icon_rect.center() + egui::vec2(0.0, 1.5),
                                        egui::Align2::CENTER_CENTER,
                                        "!",
                                        egui::FontId::proportional(11.0),
                                        t.selected_ink,
                                    );
                                    ui.label(
                                        egui::RichText::new(format!("{} mesh error(s)", faulty_ids.len()))
                                            .small()
                                            .strong()
                                            .color(t.error),
                                    );
                                });
                            });
                        let click_resp = ui.interact(
                            frame_resp.response.rect,
                            ui.scope_id().with("sls_repair_gate_badge"),
                            egui::Sense::click(),
                        );
                        let tip = format!(
                            "{} placed part(s) have non-manifold, open-edge, or winding errors. Click to select faulty part(s).",
                            faulty_ids.len()
                        );
                        if click_resp.backing_on_hover_text(tip).clicked() {
                            self.select_instances(&faulty_ids);
                            self.status = format!("Selected {} part(s) with mesh errors", faulty_ids.len());
                        }
                        frame_resp.response
                    },
                );
                self.repair_badge_rect = Some(badge_resp.inner.rect);
            } else {
                self.repair_badge_rect = None;
            }

            // Default-raised SLA printability alert badges (stacked above repair badge, bottom-right).
            self.sla_badge_rect = None;
            if self.active_studio == nestcraft_core::studio::ProcessStudio::Sla
                && !self.sla_analysis.badges_dismissed
                && !isolated_view
                && let Some(rep) = self.sla_analysis.report.clone()
                && rep.summary.has_alerts()
            {
                let s = rep.summary;
                let anchor_y = self
                    .repair_badge_rect
                    .map_or(rect.bottom() - 12.0, |r| r.top() - 8.0);
                let mut open_sla_panel = false;
                let mut dismiss_sla_badges = false;
                let mut select_ids: Option<Vec<InstanceId>> = None;

                let badge_resp = ui.scope_builder(
                    egui::UiBuilder::new().max_rect(egui::Rect::from_min_max(
                        egui::pos2(rect.right() - 340.0, (anchor_y - 120.0).max(rect.top() + 12.0)),
                        egui::pos2(rect.right() - 12.0, anchor_y),
                    )),
                    |ui| {
                        ui.with_layout(egui::Layout::bottom_up(egui::Align::Max), |ui| {
                            let frame_resp = egui::Frame::new()
                                .fill(t.panel.gamma_multiply(0.95))
                                .stroke(egui::Stroke::new(1.2, t.warning))
                                .corner_radius(t.radius_sm)
                                .inner_margin(egui::Margin::symmetric(10, 6))
                                .show(ui, |ui| {
                                    ui.vertical(|ui| {
                                        ui.horizontal(|ui| {
                                            ui.label(
                                                egui::RichText::new("SLA Printability Alerts")
                                                    .small()
                                                    .strong()
                                                    .color(t.warning),
                                            );
                                            if ui
                                                .small_button("×")
                                                .on_hover_text("Dismiss until next geometry/orientation change")
                                                .clicked()
                                            {
                                                dismiss_sla_badges = true;
                                            }
                                        });
                                        if s.total_cavities > 0
                                            && ui
                                                .link(
                                                    egui::RichText::new(format!(
                                                        "● {} sealed cavity(ies) ({:.1} cm³)",
                                                        s.total_cavities, s.total_cavity_volume_cm3
                                                    ))
                                                    .small()
                                                    .color(egui::Color32::from_rgb(32, 210, 245)),
                                                )
                                                .clicked()
                                        {
                                            select_ids = Some(
                                                rep.parts
                                                    .iter()
                                                    .filter(|p| p.cavity_count > 0)
                                                    .map(|p| p.instance_id)
                                                    .collect(),
                                            );
                                            open_sla_panel = true;
                                        }
                                        if s.inside_overhang_part_count > 0
                                            && ui
                                                .link(
                                                    egui::RichText::new(format!(
                                                        "● {} part(s) with inside overhangs (<= {:.0}°)",
                                                        s.inside_overhang_part_count,
                                                        rep.config.overhang_angle_deg
                                                    ))
                                                    .small()
                                                    .color(egui::Color32::from_rgb(235, 64, 145)),
                                                )
                                                .clicked()
                                        {
                                            select_ids = Some(
                                                rep.parts
                                                    .iter()
                                                    .filter(|p| p.inside_overhang_tris > 0)
                                                    .map(|p| p.instance_id)
                                                    .collect(),
                                            );
                                            open_sla_panel = true;
                                        }
                                        if s.total_shadow_area_cm2 > 0.05
                                            && ui
                                                .link(
                                                    egui::RichText::new(format!(
                                                        "● Shadow: {:.1} cm² (~{:.1} cm³ support)",
                                                        s.total_shadow_area_cm2, s.total_support_volume_cm3
                                                    ))
                                                    .small()
                                                    .color(t.text),
                                                )
                                                .clicked()
                                        {
                                            open_sla_panel = true;
                                        }
                                    });
                                });
                            frame_resp.response
                        })
                        .inner
                    },
                );
                self.sla_badge_rect = Some(badge_resp.inner.rect);
                if dismiss_sla_badges {
                    self.sla_analysis.badges_dismissed = true;
                }
                if let Some(ids) = select_ids
                    && !ids.is_empty()
                {
                    self.select_instances(&ids);
                }
                if open_sla_panel {
                    self.sla_analysis.open = true;
                }
            }

            self.studio_hud_rect = None;
            let show_edges_now = self.scene_cache.show_edges;
            let mut studio_toggle_edges = false;

            if let Some(insp) = self.error_inspect.clone() {
                let part_name = self
                    .job
                    .part(insp.part_id)
                    .map(|p| p.name.clone())
                    .unwrap_or_else(|| "Part".to_owned());
                let open_n = insp.errors.boundary_edges.len();
                let flip_n = insp.errors.flipped_edges.len();
                let nm_n = insp.errors.non_manifold_edges.len();
                let degen_n = insp.errors.degenerate_tris.len();
                let has_errors = !insp.errors.is_empty();
                let mut do_zoom_errors = false;
                let mut do_frame_part = false;
                let mut do_toggle_xray = false;
                let mut do_repair = false;

                let hud = draw_studio_hud(
                    ui,
                    rect,
                    t,
                    if has_errors { t.error } else { t.accent },
                    &format!("Mesh Errors: {part_name}"),
                    220.0,
                    show_edges_now,
                    |ui| {
                        ui.separator();
                        if !has_errors {
                            ui.label(
                                egui::RichText::new("Watertight — no errors")
                                    .small()
                                    .strong()
                                    .color(t.accent),
                            );
                        } else {
                            ui.label(
                                egui::RichText::new(format!("● {open_n} open"))
                                    .small()
                                    .color(egui::Color32::from_rgb(255, 72, 72)),
                            );
                            ui.label(
                                egui::RichText::new(format!("● {flip_n} flipped"))
                                    .small()
                                    .color(egui::Color32::from_rgb(255, 196, 36)),
                            );
                            ui.label(
                                egui::RichText::new(format!("● {nm_n} non-manifold"))
                                    .small()
                                    .color(egui::Color32::from_rgb(232, 64, 255)),
                            );
                            ui.label(
                                egui::RichText::new(format!("● {degen_n} degen"))
                                    .small()
                                    .color(egui::Color32::from_rgb(48, 224, 255)),
                            );
                        }
                    },
                    |ui| {
                        if ui
                            .add_enabled(has_errors, egui::Button::new("Zoom to Errors").small())
                            .backing_on_hover_text("Frame camera tightly onto the error edges")
                            .clicked()
                        {
                            do_zoom_errors = true;
                        }
                        if ui
                            .small_button("Frame Part")
                            .backing_on_hover_text("Frame camera on the entire isolated part")
                            .clicked()
                        {
                            do_frame_part = true;
                        }
                        let xray_lbl = if insp.xray_edges { "X-Ray: On" } else { "X-Ray: Off" };
                        if ui
                            .small_button(xray_lbl)
                            .backing_on_hover_text("Draw error edges through the mesh")
                            .clicked()
                        {
                            do_toggle_xray = true;
                        }
                        if has_errors
                            && ui
                                .small_button("Fix")
                                .backing_on_hover_text("Run auto-repair on this part")
                                .clicked()
                        {
                            do_repair = true;
                        }
                    },
                );
                self.studio_hud_rect = Some(hud.rect);
                studio_toggle_edges |= hud.toggle_edges;

                if do_zoom_errors {
                    self.zoom_camera_to_mesh_errors();
                }
                if do_frame_part
                    && let Some(proto) = self.job.part(insp.part_id)
                {
                    let wb = proto.mesh.world_bounds(&insp.transform);
                    viewport::frame_camera_on_bounds(&mut self.camera, wb, 1.35);
                }
                if do_toggle_xray {
                    if let Some(cur) = &mut self.error_inspect {
                        cur.xray_edges = !cur.xray_edges;
                    }
                    self.mark_dirty();
                }
                if do_repair {
                    self.push_undo();
                    self.repair_part_mesh(insp.part_id);
                }
                if hud.exit {
                    self.close_error_inspection();
                }
            } else if self.edit_mesh_ui.open
                && let Some(active_iid) = self.edit_mesh_ui.target_instance_id
            {
                let part_name = instance_part_name(&self.job, active_iid);
                let sel_n = self.edit_mesh_ui.selected_tris.len();
                let mut do_frame = false;

                let hud = draw_studio_hud(
                    ui,
                    rect,
                    t,
                    t.accent,
                    &format!("Edit Mesh: {part_name}"),
                    240.0,
                    show_edges_now,
                    |ui| {
                        ui.separator();
                        ui.label(
                            egui::RichText::new(format!("● {sel_n} tri(s) selected"))
                                .small()
                                .color(t.accent),
                        );
                    },
                    |ui| {
                        if ui
                            .small_button("Frame Part")
                            .backing_on_hover_text("Frame camera on the isolated part")
                            .clicked()
                        {
                            do_frame = true;
                        }
                    },
                );
                self.studio_hud_rect = Some(hud.rect);
                studio_toggle_edges |= hud.toggle_edges;

                if do_frame
                    && let Some(inst) = self.job.instances.iter().find(|i| i.id == active_iid)
                    && let Some(proto) = self.job.part(inst.part_id)
                {
                    let wb = proto.mesh.world_bounds(&inst.transform);
                    viewport::frame_camera_on_bounds(&mut self.camera, wb, 1.35);
                }
                if hud.exit {
                    self.close_active_studio();
                }
            } else if self.move_face_ui.open
                && let Some(active_iid) = self.move_face_ui.target_instance_id
            {
                let part_name = instance_part_name(&self.job, active_iid);
                let mode_txt = match self.move_face_ui.mode {
                    crate::ui_modals::move_face::MoveFaceToolMode::Cylinder => "● Bore / Boss",
                    crate::ui_modals::move_face::MoveFaceToolMode::Planar => "● Planar Face",
                };
                let mut do_frame = false;

                let hud = draw_studio_hud(
                    ui,
                    rect,
                    t,
                    t.accent,
                    &format!("Move Face: {part_name}"),
                    240.0,
                    show_edges_now,
                    |ui| {
                        ui.separator();
                        ui.label(egui::RichText::new(mode_txt).small().color(t.accent));
                    },
                    |ui| {
                        if ui
                            .small_button("Frame Part")
                            .backing_on_hover_text("Frame camera on the isolated part")
                            .clicked()
                        {
                            do_frame = true;
                        }
                    },
                );
                self.studio_hud_rect = Some(hud.rect);
                studio_toggle_edges |= hud.toggle_edges;

                if do_frame
                    && let Some(inst) = self.job.instances.iter().find(|i| i.id == active_iid)
                    && let Some(proto) = self.job.part(inst.part_id)
                {
                    let wb = proto.mesh.world_bounds(&inst.transform);
                    viewport::frame_camera_on_bounds(&mut self.camera, wb, 1.35);
                }
                if hud.exit {
                    self.close_active_studio();
                }
            } else if self.label_ui.open
                && let Some((active_iid, batch_idx)) = self.label_ui.active_target()
            {
                let total = self.label_ui.target_instance_ids.len();
                let part_name = instance_part_name(&self.job, active_iid);
                let is_subtract = self.label_ui.operation_idx != 0;
                let mut do_frame = false;
                let mut do_prev = false;
                let mut do_next = false;

                let hud = draw_studio_hud(
                    ui,
                    rect,
                    t,
                    if is_subtract { t.error } else { t.accent },
                    &format!("Part Labels: {part_name}"),
                    240.0,
                    show_edges_now,
                    |ui| {
                        if total > 1 {
                            ui.separator();
                            ui.label(
                                egui::RichText::new(format!("Part {}/{}", batch_idx + 1, total))
                                    .small()
                                    .color(t.text_dim),
                            );
                        }
                        ui.separator();
                        let mode_txt = if is_subtract {
                            "● Subtract (Engrave)"
                        } else {
                            "● Extrude (Emboss)"
                        };
                        ui.label(
                            egui::RichText::new(mode_txt)
                                .small()
                                .color(if is_subtract { t.error } else { t.accent }),
                        );
                    },
                    |ui| {
                        if ui
                            .small_button("Frame Part")
                            .backing_on_hover_text("Frame camera on the isolated part")
                            .clicked()
                        {
                            do_frame = true;
                        }
                        if total > 1 {
                            if ui
                                .small_button("◀ Prev")
                                .backing_on_hover_text("Preview previous part in batch")
                                .clicked()
                            {
                                do_prev = true;
                            }
                            if ui
                                .small_button("Next ▶")
                                .backing_on_hover_text("Preview next part in batch")
                                .clicked()
                            {
                                do_next = true;
                            }
                        }
                    },
                );
                self.studio_hud_rect = Some(hud.rect);
                studio_toggle_edges |= hud.toggle_edges;

                if do_frame {
                    self.frame_active_label_part();
                }
                if do_prev && total > 1 {
                    self.label_ui.active_preview_idx = (batch_idx + total - 1) % total;
                    self.frame_active_label_part();
                    self.mark_dirty();
                }
                if do_next && total > 1 {
                    self.label_ui.active_preview_idx = (batch_idx + 1) % total;
                    self.frame_active_label_part();
                    self.mark_dirty();
                }
                if hud.exit {
                    self.close_labels_studio();
                }
            } else if self.sprue_ui.open
                && let Some(target_id) = self.sprue_ui.target_instance_id
            {
                let part_name = instance_part_name(&self.job, target_id);
                let show_full = self.sprue_ui.view_mode_idx == 1;
                let mode_txt = if !self.sprue_ui.connect_spine {
                    format!("● Splinter ×{}", self.sprue_ui.copies)
                } else if self.sprue_ui.layout_idx == 0 {
                    format!("● Wheel ×{}", self.sprue_ui.copies)
                } else {
                    format!("● Tree ×{}", self.sprue_ui.copies)
                };
                let mut do_frame = false;
                let mut do_toggle_view = false;

                let hud = draw_studio_hud(
                    ui,
                    rect,
                    t,
                    t.accent,
                    &format!("Sprue Studio: {part_name}"),
                    260.0,
                    show_edges_now,
                    |ui| {
                        ui.separator();
                        ui.label(egui::RichText::new(&mode_txt).small().color(t.accent));
                    },
                    |ui| {
                        let view_btn_lbl = if show_full {
                            "Focus Part & Anchor"
                        } else {
                            "Show Full Cluster"
                        };
                        if ui
                            .small_button(view_btn_lbl)
                            .backing_on_hover_text(
                                "Toggle between close-up anchor picking and full cluster preview",
                            )
                            .clicked()
                        {
                            do_toggle_view = true;
                        }
                        if ui
                            .small_button("Frame")
                            .backing_on_hover_text("Frame camera on current studio view")
                            .clicked()
                        {
                            do_frame = true;
                        }
                    },
                );
                self.studio_hud_rect = Some(hud.rect);
                studio_toggle_edges |= hud.toggle_edges;

                if do_toggle_view {
                    self.sprue_ui.view_mode_idx = if show_full { 0 } else { 1 };
                    self.frame_sprue_studio();
                    self.mark_dirty();
                }
                if do_frame {
                    self.frame_sprue_studio();
                }
                if hud.exit {
                    self.close_sprue_studio();
                }
            } else if self.hanger_ui.open
                && let Some(target_id) = self.hanger_ui.target_instance_id
            {
                let part_name = instance_part_name(&self.job, target_id);
                let style_txt = match self.hanger_ui.style {
                    nestcraft_core::hanger::HangerStyle::ClosedEyelet => {
                        format!("● Eyelet ×{}", self.hanger_ui.copies)
                    }
                    nestcraft_core::hanger::HangerStyle::OpenHook => {
                        format!("● Hook ×{}", self.hanger_ui.copies)
                    }
                };
                let mut do_frame = false;
                let hud = draw_studio_hud(
                    ui,
                    rect,
                    t,
                    t.accent,
                    &format!("AMT Hanger Studio: {part_name}"),
                    260.0,
                    show_edges_now,
                    |ui| {
                        ui.separator();
                        ui.label(egui::RichText::new(&style_txt).small().color(t.accent));
                    },
                    |ui| {
                        if ui
                            .small_button("Frame")
                            .backing_on_hover_text("Frame camera on AMT hanger preview")
                            .clicked()
                        {
                            do_frame = true;
                        }
                    },
                );
                self.studio_hud_rect = Some(hud.rect);
                studio_toggle_edges |= hud.toggle_edges;
                if do_frame {
                    self.frame_hanger_studio();
                }
                if hud.exit {
                    self.close_hanger_studio();
                }
            } else if self.measure_ui.open && !self.measure_ui.target_instance_ids.is_empty() {
                let target_title = if self.measure_ui.target_instance_ids.len() == 1 {
                    instance_part_name(&self.job, self.measure_ui.target_instance_ids[0])
                } else {
                    format!("{} selected parts", self.measure_ui.target_instance_ids.len())
                };
                let mode_lbl = self.measure_ui.mode.label();
                let xray_now = self.measure_ui.xray_parts;
                let has_measurements = !self.measure_ui.measurements.is_empty();
                let mut do_frame = false;
                let mut do_toggle_xray = false;
                let mut do_clear = false;

                let hud = draw_studio_hud(
                    ui,
                    rect,
                    t,
                    t.accent,
                    &format!("Measure Studio: {target_title}"),
                    280.0,
                    show_edges_now,
                    |ui| {
                        ui.separator();
                        ui.label(
                            egui::RichText::new(format!("● {mode_lbl}"))
                                .small()
                                .color(t.accent),
                        );
                    },
                    |ui| {
                        if ui
                            .small_button("Frame")
                            .backing_on_hover_text("Frame camera on isolated part(s)")
                            .clicked()
                        {
                            do_frame = true;
                        }
                        if ui
                            .small_button(if xray_now { "Solid" } else { "X-Ray" })
                            .backing_on_hover_text("Toggle translucent X-Ray part view")
                            .clicked()
                        {
                            do_toggle_xray = true;
                        }
                        if has_measurements
                            && ui
                                .small_button("Clear")
                                .backing_on_hover_text("Remove all measurements")
                                .clicked()
                        {
                            do_clear = true;
                        }
                    },
                );
                self.studio_hud_rect = Some(hud.rect);
                studio_toggle_edges |= hud.toggle_edges;

                if do_frame {
                    self.frame_measure_studio();
                }
                if do_toggle_xray {
                    self.measure_ui.xray_parts = !xray_now;
                    self.mark_dirty();
                }
                if do_clear {
                    self.measure_ui.measurements.clear();
                    self.measure_ui.pending_picks.clear();
                    self.measure_ui.selected_measurement = None;
                    self.mark_dirty();
                }
                if hud.exit {
                    self.close_measure_studio();
                }
            } else if self.compare_ui.open
                && let Some(ref_id) = self.compare_ui.ref_instance_id
            {
                let name_a = instance_part_name(&self.job, ref_id);
                let name_b = if let Some((ext_name, _)) = &self.compare_ui.external_b {
                    ext_name.clone()
                } else if let Some(cmp_id) = self.compare_ui.cmp_instance_id {
                    instance_part_name(&self.job, cmp_id)
                } else {
                    "No Mesh B".to_owned()
                };
                let align_txt = if self.compare_ui.alignment
                    == nestcraft_core::compare::CompareAlignmentMode::AlignFaces
                {
                    format!("● Align Face(s) ({}/3)", self.compare_ui.face_pairs.len())
                } else {
                    format!("● {}", self.compare_ui.alignment.label())
                };
                let can_swap = self.compare_ui.external_b.is_none()
                    && self.compare_ui.cmp_instance_id.is_some();
                let has_pair = self.compare_ui.external_b.is_some()
                    || self.compare_ui.cmp_instance_id.is_some();
                let picking_now = self.compare_ui.picking_faces;
                let mut do_frame = false;
                let mut do_toggle_pick = false;
                let mut do_swap = false;

                let hud = draw_studio_hud(
                    ui,
                    rect,
                    t,
                    t.accent,
                    &format!("Compare: {name_a} vs {name_b}"),
                    300.0,
                    show_edges_now,
                    |ui| {
                        ui.separator();
                        ui.label(egui::RichText::new(&align_txt).small().color(t.accent));
                        if picking_now {
                            ui.separator();
                            let side_txt = if self.compare_ui.pending_face_a.is_some() {
                                "Pick face on B"
                            } else {
                                "Pick face on A"
                            };
                            ui.label(egui::RichText::new(side_txt).small().strong().color(t.warning));
                        }
                    },
                    |ui| {
                        if ui
                            .small_button("Frame")
                            .backing_on_hover_text("Frame camera on both meshes")
                            .clicked()
                        {
                            do_frame = true;
                        }
                        if ui
                            .add_enabled(
                                has_pair,
                                egui::Button::new(if picking_now {
                                    "Stop Picking"
                                } else {
                                    "Align Face(s)"
                                })
                                .small(),
                            )
                            .backing_on_hover_text("Pick corresponding planar face pairs on A and B")
                            .clicked()
                        {
                            do_toggle_pick = true;
                        }
                        if ui
                            .add_enabled(can_swap, egui::Button::new("Swap A↔B").small())
                            .backing_on_hover_text("Swap Reference A and Compared B")
                            .clicked()
                        {
                            do_swap = true;
                        }
                    },
                );
                self.studio_hud_rect = Some(hud.rect);
                studio_toggle_edges |= hud.toggle_edges;

                if do_frame {
                    self.frame_compare_studio();
                }
                if do_toggle_pick {
                    self.compare_ui.picking_faces = !picking_now;
                    if self.compare_ui.picking_faces {
                        self.compare_ui.alignment =
                            nestcraft_core::compare::CompareAlignmentMode::AlignFaces;
                        if self.compare_ui.pending_face_a.is_none() {
                            self.compare_ui.pending_pick_side =
                                crate::ui_modals::compare::ComparePickSide::RefA;
                        }
                    } else {
                        self.compare_ui.hovered_tri = None;
                        self.compare_ui.hovered_pick = None;
                    }
                    self.refresh_compare_highlight();
                    self.mark_dirty();
                }
                if do_swap {
                    self.swap_compare_meshes();
                }
                if hud.exit {
                    self.close_compare_studio();
                }
            }

            if studio_toggle_edges {
                self.toggle_show_edges();
            }
        });
    }
}

fn instance_part_name(job: &nestcraft_core::model::BuildJob, id: InstanceId) -> String {
    job.instances
        .iter()
        .find(|i| i.id == id)
        .and_then(|i| job.part(i.part_id))
        .map(|p| p.name.clone())
        .unwrap_or_else(|| "Part".to_owned())
}

struct StudioHudResponse {
    rect: egui::Rect,
    toggle_edges: bool,
    exit: bool,
}

/// Draw a top-left floating Studio HUD overlay for isolated studios.
#[allow(clippy::too_many_arguments)]
fn draw_studio_hud(
    ui: &mut egui::Ui,
    viewport_rect: egui::Rect,
    t: &Tokens,
    border_color: egui::Color32,
    title: &str,
    min_width: f32,
    show_edges: bool,
    add_header_status: impl FnOnce(&mut egui::Ui),
    add_buttons: impl FnOnce(&mut egui::Ui),
) -> StudioHudResponse {
    let hud_max_rect = egui::Rect::from_min_max(
        egui::pos2(viewport_rect.left() + 12.0, viewport_rect.top() + 12.0),
        egui::pos2(
            (viewport_rect.right() - 120.0).max(viewport_rect.left() + min_width),
            viewport_rect.top() + 112.0,
        ),
    );
    let mut toggle_edges = false;
    let mut exit = false;
    let hud_resp = ui.scope_builder(
        egui::UiBuilder::new()
            .max_rect(hud_max_rect)
            .layout(egui::Layout::left_to_right(egui::Align::Min)),
        |ui| {
            egui::Frame::new()
                .fill(t.panel.gamma_multiply(0.95))
                .stroke(egui::Stroke::new(1.25, border_color))
                .corner_radius(t.radius_sm)
                .inner_margin(egui::Margin::symmetric(10, 6))
                .show(ui, |ui| {
                    ui.vertical(|ui| {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(
                                egui::RichText::new(title)
                                    .small()
                                    .strong()
                                    .color(t.form_ink),
                            );
                            add_header_status(ui);
                        });
                        ui.add_space(4.0);
                        ui.horizontal_wrapped(|ui| {
                            add_buttons(ui);
                            let edges_text = egui::RichText::new("Show Edges")
                                .small()
                                .color(if show_edges { t.accent } else { t.text_dim });
                            if ui
                                .selectable_label(show_edges, edges_text)
                                .backing_on_hover_text("Toggle sharp feature edges on parts")
                                .clicked()
                            {
                                toggle_edges = true;
                            }
                            if ui
                                .small_button("Exit (Esc)")
                                .backing_on_hover_text("Return to build chamber view")
                                .clicked()
                            {
                                exit = true;
                            }
                        });
                    });
                })
                .response
        },
    );
    StudioHudResponse {
        rect: hud_resp.inner.rect,
        toggle_edges,
        exit,
    }
}

/// Hit-test `pos` against projected rotation gizmo rings (and axis tips) within `tol` pixels.
pub(crate) fn pick_gizmo_ring(
    gizmo: &viewport::RotationGizmo,
    pos: egui::Pos2,
    tol: f32,
) -> Option<usize> {
    gizmo
        .rings
        .iter()
        .filter_map(|ring| {
            let seg_d = ring
                .screen_points
                .windows(2)
                .map(|w| point_segment_distance(pos, w[0], w[1]))
                .fold(f32::INFINITY, f32::min);
            let tip_d = ring
                .axis_tip
                .map_or(f32::INFINITY, |tip| pos.distance(tip));
            let min_d = seg_d.min(tip_d);
            (min_d <= tol).then_some((ring.axis, min_d))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(axis, _)| axis)
}

/// Shortest Euclidean distance from point `p` to 2D line segment `a`–`b`.
fn point_segment_distance(p: egui::Pos2, a: egui::Pos2, b: egui::Pos2) -> f32 {
    let ab = b - a;
    let len_sq = ab.length_sq();
    if len_sq <= 1e-6 {
        return p.distance(a);
    }
    let t = ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0);
    p.distance(a + ab * t)
}

#[allow(clippy::too_many_arguments)]
fn draw_viewport_pill(
    p: &egui::Painter,
    center: egui::Pos2,
    text: String,
    font: egui::FontId,
    fill: egui::Color32,
    border: Option<egui::Stroke>,
    text_color: egui::Color32,
    pad: egui::Vec2,
    rounding: f32,
) -> egui::Rect {
    let galley = p.layout_no_wrap(text, font, text_color);
    let rect = egui::Rect::from_center_size(center, galley.size() + pad * 2.0);
    p.rect_filled(rect, rounding, fill);
    if let Some(stroke) = border {
        p.rect_stroke(rect, rounding, stroke, egui::StrokeKind::Inside);
    }
    p.galley(rect.min + pad, galley, text_color);
    rect
}
