//! Part selection, transform, grouping, repair, studio, sinterbox, firewall, and undo logic.

#[allow(unused_imports)]
use super::*;

impl NestCraftApp {
    fn reorient_selected(
        &mut self,
        status_msg: impl FnOnce(usize) -> String,
        rot_for: impl Fn(&nestcraft_core::model::PartInstance, &nestcraft_core::model::PartPrototype) -> [[f32; 3]; 3],
    ) {
        let ids: Vec<InstanceId> = self
            .ordered_selected_ids()
            .into_iter()
            .filter(|&iid| {
                self.job.instance(iid).is_some_and(|i| {
                    !i.locked && i.constraint != nestcraft_core::model::RotationConstraint::Fixed
                })
            })
            .collect();
        if ids.is_empty() {
            if !self.selected_set.is_empty() {
                self.status = "Selected part(s) have Fixed rotation or locked placement".to_owned();
            }
            return;
        }
        self.push_undo();
        let mut changed = 0usize;
        for iid in ids {
            let Some(inst) = self.job.instance(iid) else {
                continue;
            };
            let Some(proto) = self.job.part(inst.part_id).cloned() else {
                continue;
            };
            let old_wb = inst.mesh_world_bounds(&proto.mesh);
            let old_cx = 0.5 * (old_wb[0][0] + old_wb[1][0]);
            let old_cy = 0.5 * (old_wb[0][1] + old_wb[1][1]);
            let old_min_z = old_wb[0][2];

            let rot = rot_for(inst, &proto);
            let mut tf = [
                [rot[0][0], rot[0][1], rot[0][2], 0.0],
                [rot[1][0], rot[1][1], rot[1][2], 0.0],
                [rot[2][0], rot[2][1], rot[2][2], 0.0],
            ];
            let mut dummy = inst.clone();
            dummy.transform = tf;
            let new_wb = dummy.mesh_world_bounds(&proto.mesh);
            let new_cx = 0.5 * (new_wb[0][0] + new_wb[1][0]);
            let new_cy = 0.5 * (new_wb[0][1] + new_wb[1][1]);
            tf[0][3] = old_cx - new_cx;
            tf[1][3] = old_cy - new_cy;
            tf[2][3] = old_min_z - new_wb[0][2];

            if let Some(inst_mut) = self.job.instances.iter_mut().find(|i| i.id == iid) {
                inst_mut.transform = tf;
                self.euler_edit.insert(iid, inst_mut.euler_deg());
                changed += 1;
            }
        }
        if changed > 0 {
            self.mark_dirty();
            self.status = status_msg(changed);
        }
    }

    pub(crate) fn orient_selected_to_min_bbox(&mut self) {
        self.reorient_selected(
            |n| format!("Oriented {n} part(s) to minimum bounding box"),
            |_inst, proto| nestcraft_core::voxel::min_bbox_orientation(&proto.mesh),
        );
    }

    pub(crate) fn reset_selected_orientation(&mut self) {
        self.reorient_selected(
            |n| format!("Reset orientation for {n} part(s)"),
            |inst, _proto| {
                let col_len = |c: usize| -> f32 {
                    let len = (inst.transform[0][c].powi(2)
                        + inst.transform[1][c].powi(2)
                        + inst.transform[2][c].powi(2))
                    .sqrt();
                    if len.is_finite() && len > 1e-6 { len } else { 1.0 }
                };
                [
                    [col_len(0), 0.0, 0.0],
                    [0.0, col_len(1), 0.0],
                    [0.0, 0.0, col_len(2)],
                ]
            },
        );
    }

    pub(crate) fn open_rename_part_dialog(&mut self, part_id: PartId) {
        let Some(proto) = self.job.part(part_id) else {
            return;
        };
        self.rename_part_dlg.part_id = Some(part_id);
        self.rename_part_dlg.name = proto.name.clone();
        self.rename_part_dlg.request_focus = true;
        self.rename_part_dlg.open = true;
    }

    pub(crate) fn apply_rename_part(&mut self, part_id: PartId, new_name: &str) -> bool {
        let trimmed = new_name.trim();
        if trimmed.is_empty() {
            self.status = "Part name cannot be empty".to_owned();
            return false;
        }
        let Some(old_name) = self.job.part(part_id).map(|p| p.name.clone()) else {
            return false;
        };
        if old_name == trimmed {
            return true;
        }
        self.push_undo();
        if self.job.rename_part(part_id, trimmed) {
            self.mark_dirty();
            if self.report_dialog_open {
                self.regenerate_report_preview();
            }
            self.status = format!("Renamed '{old_name}' to '{trimmed}'");
            true
        } else {
            self.undo_stack.pop();
            false
        }
    }

    pub(crate) fn split_part_shells(&mut self, part_id: PartId) {
        let Some(proto) = self.job.part(part_id).cloned() else {
            return;
        };
        let Ok(shells) = manifold::split_shells(&proto.mesh) else {
            self.status = format!("Failed to split shells for '{}'", proto.name);
            return;
        };
        if shells.len() <= 1 {
            self.status = format!("'{}' has only 1 shell.", proto.name);
            return;
        }
        let count = shells.len();
        for (idx, shell_mesh) in shells.into_iter().enumerate() {
            let name = format!("{} [Shell {}]", proto.name, idx + 1);
            let pid = self.job.add_part(name, Arc::new(shell_mesh));
            if let Ok(iid) = self.job.add_instance_on_floor_next(pid) {
                self.select_instance(Some(iid));
            }
        }
        self.mark_dirty();
        self.status = format!("Split '{}' into {count} shell parts.", proto.name);
    }

    pub(crate) fn repair_part_mesh(&mut self, part_id: PartId) -> bool {
        let Some(proto) = self.job.part(part_id).cloned() else {
            return false;
        };
        let (repaired, summary) = match manifold::repair_mesh(&proto.mesh) {
            Ok(res) => res,
            Err(e) => {
                self.status = format!("Failed to repair '{}': {e}", proto.name);
                return false;
            }
        };
        if !self.job.replace_part_mesh(part_id, Arc::new(repaired)) {
            return false;
        }
        self.scene_cache.parts.remove(&part_id);
        self.manifold_cache.insert(part_id, summary.after.clone());
        self.part_thumbs.remove(&part_id);
        self.refresh_error_inspection();
        self.mark_dirty();

        let mut details = Vec::new();
        if summary.welded_vertices > 0 {
            details.push(format!("welded {} verts", summary.welded_vertices));
        }
        let dropped = summary.removed_degenerate_tris
            + summary.removed_duplicate_tris
            + summary.removed_non_manifold_tris;
        if dropped > 0 {
            details.push(format!("removed {dropped} bad tris"));
        }
        if summary.filled_hole_tris > 0 {
            details.push(format!("filled {} hole tris", summary.filled_hole_tris));
        }
        if summary.flipped_tris > 0 {
            details.push(format!("flipped {} tris", summary.flipped_tris));
        }
        let detail_str = if details.is_empty() {
            String::new()
        } else {
            format!(" ({})", details.join(", "))
        };

        if summary.after.is_watertight_manifold() {
            self.status = format!("Repaired '{}' — now watertight{detail_str}.", proto.name);
        } else {
            self.status = format!(
                "Partially repaired '{}' ({} open · {} flipped · {} non-manifold remaining){detail_str}.",
                proto.name,
                summary.after.boundary_edge_count,
                summary.after.flipped_edge_count,
                summary.after.non_manifold_edge_count,
            );
        }
        true
    }

    pub(crate) fn repair_selected_parts(&mut self) {
        let mut part_ids: Vec<PartId> = Vec::new();
        for &iid in &self.selected_set {
            if let Some(inst) = self.job.instances.iter().find(|i| i.id == iid)
                && !part_ids.contains(&inst.part_id)
            {
                part_ids.push(inst.part_id);
            }
        }
        if part_ids.is_empty() {
            return;
        }
        part_ids.sort_by_key(|pid| pid.0);

        self.push_undo();
        let mut repaired_count = 0_usize;
        let mut watertight_count = 0_usize;
        for &pid in &part_ids {
            if self.repair_part_mesh(pid) {
                repaired_count += 1;
                if self
                    .manifold_cache
                    .get(&pid)
                    .is_some_and(ManifoldReport::is_watertight_manifold)
                {
                    watertight_count += 1;
                }
            }
        }

        if repaired_count == 0 {
            self.undo_stack.pop();
        } else if part_ids.len() > 1 {
            self.status = format!(
                "Repaired {repaired_count} part(s) ({watertight_count} watertight)."
            );
        }
    }

    /// Save the build-chamber camera (if not already in an isolated studio),
    /// close any active isolated studio without restoring the camera, and clear
    /// transient viewport interaction modes.
    pub(crate) fn enter_isolated_studio(&mut self) {
        if self.studio_prev_camera.is_none() {
            self.studio_prev_camera = Some(self.camera);
        }
        self.clear_active_studio_state();
        self.rotate_gizmo_open = false;
        self.drag_state = None;
        self.rotate_drag = None;
        self.clear_align_face_mode();
        self.zoom_rect_mode = false;
        self.zoom_rect = None;
    }

    fn clear_active_studio_state(&mut self) {
        self.error_inspect = None;
        self.label_ui.open = false;
        self.edit_mesh_ui.open = false;
        self.edit_mesh_ui.selected_tris.clear();
        self.edit_mesh_ui.hovered_tri = None;
        self.edit_mesh_ui.box_drag_start = None;
        self.edit_mesh_ui.box_drag_current = None;
        self.edit_mesh_ui.adjacency = None;
        self.move_face_ui.open = false;
        self.move_face_ui.selected_cyls.clear();
        self.move_face_ui.selected_planar = None;
        self.move_face_ui.hovered_tri = None;
        self.move_face_ui.hovered_tris.clear();
        self.sprue_ui.open = false;
        self.sprue_ui.cached_preview = None;
        self.hanger_ui.open = false;
        self.hanger_ui.cached_preview = None;
        self.measure_ui.open = false;
        self.measure_ui.pending_picks.clear();
        self.measure_ui.hovered_snap = None;
        self.measure_ui.feature_index = None;
        self.measure_ui.bvh_cache.clear();
        self.measure_ui.heatmap_report = None;
        self.measure_ui.heatmap_visible = false;
        self.compare_ui.open = false;
        self.compare_ui.clear_transient();
        self.compare_ui.external_b = None;
        self.compare_ui.face_pairs.clear();
        self.compare_ui.return_to_replace_part = false;
        self.studio_hud_rect = None;
    }

    /// Exit whichever isolated studio is currently active, restoring the saved camera.
    pub(crate) fn close_active_studio(&mut self) {
        let was_open = self.error_inspect.is_some()
            || self.label_ui.open
            || self.edit_mesh_ui.open
            || self.move_face_ui.open
            || self.sprue_ui.open
            || self.hanger_ui.open
            || self.measure_ui.open
            || self.compare_ui.open;
        if !was_open {
            return;
        }
        self.clear_active_studio_state();
        if let Some(prev_cam) = self.studio_prev_camera.take() {
            self.camera = prev_cam;
        }
        self.clear_align_face_mode();
        self.mark_dirty();
    }

    pub(crate) fn pick_studio_target(
        &mut self,
        tool_name: &str,
    ) -> Option<(nestcraft_core::model::PartInstance, nestcraft_core::model::PartPrototype)> {
        let target_id = self.ordered_selected_ids().into_iter().next().or_else(|| {
            self.job
                .instances
                .iter()
                .find(|i| self.job.is_instance_visible(i))
                .map(|i| i.id)
        });
        let Some(iid) = target_id else {
            self.status = format!("Select or import a part before opening {tool_name}.");
            return None;
        };
        let inst = self.job.instance(iid).cloned()?;
        let proto = self.job.part(inst.part_id).cloned()?;
        Some((inst, proto))
    }

    pub(crate) fn active_studio_target(
        &mut self,
        target_id: Option<InstanceId>,
    ) -> Option<(nestcraft_core::model::PartInstance, nestcraft_core::model::PartPrototype, usize)> {
        let Some(iid) = target_id else {
            self.close_active_studio();
            return None;
        };
        let Some(inst) = self.job.instance(iid).cloned() else {
            self.close_active_studio();
            return None;
        };
        let Some(proto) = self.job.part(inst.part_id).cloned() else {
            self.close_active_studio();
            return None;
        };
        let shared_count = self
            .job
            .instances
            .iter()
            .filter(|i| i.part_id == inst.part_id)
            .count();
        Some((inst, proto, shared_count))
    }

    pub(crate) fn open_error_inspection(&mut self, part_id: PartId, instance_id: Option<InstanceId>) {
        let Some(proto) = self.job.part(part_id).cloned() else {
            return;
        };
        let transform = instance_id
            .and_then(|iid| self.job.instances.iter().find(|i| i.id == iid))
            .or_else(|| self.job.instances.iter().find(|i| i.part_id == part_id))
            .map(|inst| inst.transform)
            .unwrap_or(viewport::INSPECT_DEFAULT_TRANSFORM);
        let errors = manifold::collect_mesh_errors(&proto.mesh);
        let xray_edges = self.error_inspect.as_ref().is_none_or(|prev| prev.xray_edges);

        self.enter_isolated_studio();

        let wb = proto.mesh.world_bounds(&transform);
        viewport::frame_camera_on_bounds(&mut self.camera, wb, 1.35);

        self.error_inspect = Some(MeshErrorInspection {
            part_id,
            transform,
            errors,
            xray_edges,
        });
        self.mark_dirty();
        self.status = format!("Inspecting mesh errors for '{}' (Esc to exit).", proto.name);
    }

    pub(crate) fn close_error_inspection(&mut self) {
        if self.error_inspect.is_some() {
            self.close_active_studio();
            self.status = "Exited mesh error inspection.".to_owned();
        }
    }

    pub(crate) fn zoom_camera_to_mesh_errors(&mut self) {
        let Some(insp) = &self.error_inspect else {
            return;
        };
        let Some(local_bounds) = insp.errors.bounds() else {
            return;
        };
        let world_bounds = nestcraft_core::model::transform_aabb(local_bounds, &insp.transform);
        viewport::frame_camera_on_bounds(&mut self.camera, world_bounds, 2.2);
    }

    pub(crate) fn refresh_error_inspection(&mut self) {
        let Some(part_id) = self.error_inspect.as_ref().map(|i| i.part_id) else {
            return;
        };
        if let Some(proto) = self.job.part(part_id) {
            let errors = manifold::collect_mesh_errors(&proto.mesh);
            if let Some(insp) = &mut self.error_inspect {
                insp.errors = errors;
            }
        } else {
            self.close_error_inspection();
        }
    }

    pub(crate) fn request_shells_to_parts(&mut self, ids: Vec<InstanceId>) {
        if ids.is_empty() {
            return;
        }
        let any_multi_shell = ids.iter().any(|id| {
            self.job
                .instances
                .iter()
                .find(|i| i.id == *id)
                .and_then(|inst| self.job.part(inst.part_id))
                .and_then(|proto| manifold::split_shells(&proto.mesh).ok())
                .is_some_and(|shells| shells.len() > 1)
        });
        if !any_multi_shell {
            self.status = "Selected part(s) have only 1 shell.".to_owned();
            return;
        }
        self.pending_keep_delete = Some(KeepOrDeleteAction::SplitShells(ids));
    }

    pub(crate) fn shells_to_parts_for_with_keep(&mut self, ids: Vec<InstanceId>, keep_source: bool) {
        if ids.is_empty() {
            return;
        }
        self.push_undo();
        let mut split_sources = 0usize;
        let mut created_all = Vec::new();
        for id in ids {
            if let Ok(created) = self.job.split_instance_shells_with_options(id, keep_source)
                && !created.is_empty()
            {
                split_sources += 1;
                if !keep_source {
                    self.euler_edit.remove(&id);
                    self.selected_set.remove(&id);
                }
                created_all.extend(created);
            }
        }
        if created_all.is_empty() {
            self.undo_stack.pop();
            self.status = "Selected part(s) have only 1 shell.".to_owned();
            return;
        }
        if !keep_source {
            self.purge_unused_part_caches();
        }
        self.select_instances(&created_all);
        self.status = format!(
            "Split {split_sources} part(s) into {} shell parts{}.",
            created_all.len(),
            if keep_source { " (kept original)" } else { "" }
        );
    }

    pub(crate) fn request_merge_selected_parts(&mut self) {
        if self.selected_set.len() < 2 {
            self.status = "Select at least 2 parts to merge.".to_owned();
            return;
        }
        let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        self.pending_keep_delete = Some(KeepOrDeleteAction::MergeSelected(ids));
    }

    pub(crate) fn merge_selected_parts_with_keep(&mut self, ids: &[InstanceId], keep_sources: bool) {
        if ids.len() < 2 {
            self.status = "Select at least 2 parts to merge.".to_owned();
            return;
        }
        self.push_undo();
        match self.job.merge_instances_with_options(ids, keep_sources) {
            Ok(merged_id) => {
                if !keep_sources {
                    for id in ids {
                        self.euler_edit.remove(id);
                    }
                    self.purge_unused_part_caches();
                }
                self.select_instance(Some(merged_id));
                self.mark_dirty();
                self.status = format!(
                    "Merged {} parts into #{}{}",
                    ids.len(),
                    merged_id.0,
                    if keep_sources { " (kept originals)" } else { "" }
                );
            }
            Err(e) => {
                self.undo_stack.pop();
                self.status = format!("Merge failed: {e}");
            }
        }
    }

    pub(crate) fn group_selected_parts(&mut self, name: String) {
        if self.selected_set.is_empty() {
            return;
        }
        self.push_undo();
        let gid = self.job.create_group(name);
        let sel_ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        let mut assigned = 0usize;
        for sel in sel_ids {
            if self.job.set_instance_group(sel, Some(gid)) {
                assigned += 1;
            }
        }
        self.mark_dirty();
        self.status = format!("Grouped {assigned} part(s)");
    }

    pub(crate) fn ungroup_selected_parts(&mut self) {
        let grouped_ids: Vec<InstanceId> = self
            .job
            .instances
            .iter()
            .filter(|i| self.selected_set.contains(&i.id) && i.group_id.is_some())
            .map(|i| i.id)
            .collect();
        if grouped_ids.is_empty() {
            return;
        }
        self.push_undo();
        let mut changed = 0usize;
        for id in grouped_ids {
            if self.job.set_instance_group(id, None) {
                changed += 1;
            }
        }
        if changed > 0 {
            self.mark_dirty();
            self.status = format!("Ungrouped {changed} part(s)");
        }
    }

    /// Ordered selected instance IDs (primary selection first, then remaining in job order).
    pub(crate) fn ordered_selected_ids(&self) -> Vec<InstanceId> {
        let mut out = Vec::with_capacity(self.selected_set.len().max(1));
        if let Some(primary) = self.selected
            && self.job.instance(primary).is_some()
        {
            out.push(primary);
        }
        for inst in &self.job.instances {
            if self.selected_set.contains(&inst.id) && Some(inst.id) != self.selected {
                out.push(inst.id);
            }
        }
        out
    }

    /// Human-readable `"#<id> <name>"` label for an instance, or `"#<id>"` if missing.
    pub(crate) fn instance_label(&self, id: InstanceId) -> String {
        if let Some(inst) = self.job.instance(id)
            && let Some(proto) = self.job.part(inst.part_id)
        {
            return format!("#{} {}", id.0, proto.name);
        }
        format!("#{}", id.0)
    }

    /// Build a world-space transformed copy of an instance's mesh.
    pub(crate) fn snapshot_world_mesh(&self, id: InstanceId) -> Option<TriMesh> {
        let inst = self.job.instance(id)?;
        let proto = self.job.part(inst.part_id)?;
        proto.mesh.transformed(&inst.transform).ok()
    }

    /// Expand any collapsed prototype headers for the current selection and queue tree scroll-to.
    pub(crate) fn reveal_selection_in_tree(&mut self) {
        for inst in &self.job.instances {
            if self.selected_set.contains(&inst.id) || self.selected == Some(inst.id) {
                self.expanded_parts.insert(inst.part_id);
            }
        }
        self.scroll_tree_to_selection = self
            .selected
            .or_else(|| self.selected_set.iter().copied().next());
    }

    /// Replace the active selection with `ids`, setting primary & anchor to `ids.last()`.
    pub(crate) fn select_instances(&mut self, ids: &[InstanceId]) {
        self.selected_set.clear();
        for &id in ids {
            self.selected_set.insert(id);
        }
        let primary = ids.last().copied();
        self.selected = primary;
        self.selection_anchor = primary;
        if let Some(iid) = primary
            && let Some(inst) = self.job.instance(iid)
        {
            self.euler_edit.insert(iid, inst.euler_deg());
        }
        self.reveal_selection_in_tree();
        self.mark_dirty();
    }

    /// Visit every currently selected instance mutably in job order.
    pub(crate) fn for_each_selected_mut(
        &mut self,
        mut f: impl FnMut(&mut nestcraft_core::model::PartInstance),
    ) {
        for inst in &mut self.job.instances {
            if self.selected_set.contains(&inst.id) {
                f(inst);
            }
        }
    }

    pub(crate) fn select_instance(&mut self, id: Option<InstanceId>) {
        match id {
            Some(iid) => self.select_instances(&[iid]),
            None => self.select_instances(&[]),
        }
    }

    /// Select `id` and, if it belongs to a group (e.g. Sinterbox, AMT Hanger, Sprue),
    /// select all members of that group together.
    pub(crate) fn select_instance_or_group(&mut self, id: Option<InstanceId>) {
        let Some(iid) = id else {
            self.select_instances(&[]);
            return;
        };
        if let Some(gid) = self.job.instance(iid).and_then(|i| i.group_id) {
            let mut group_ids: Vec<InstanceId> = self
                .job
                .instances
                .iter()
                .filter(|i| i.group_id == Some(gid))
                .map(|i| i.id)
                .collect();
            // Keep the clicked instance as primary (`last()`).
            if let Some(pos) = group_ids.iter().position(|&x| x == iid) {
                group_ids.remove(pos);
                group_ids.push(iid);
            }
            self.select_instances(&group_ids);
        } else {
            self.select_instances(&[iid]);
        }
    }

    /// Return the active selection expanded to include all siblings of any selected group member
    /// so grouped assemblies (Sinterbox, AMT Hanger, Sprue, Firewall) transform as a rigid unit.
    pub(crate) fn effective_transform_ids(&self) -> HashSet<InstanceId> {
        let mut out = self.selected_set.clone();
        let group_ids: HashSet<GroupId> = self
            .job
            .instances
            .iter()
            .filter(|i| self.selected_set.contains(&i.id))
            .filter_map(|i| i.group_id)
            .collect();
        if !group_ids.is_empty() {
            for inst in &self.job.instances {
                if inst.group_id.is_some_and(|g| group_ids.contains(&g)) {
                    out.insert(inst.id);
                }
            }
        }
        out
    }

    pub(crate) fn select_all_visible(&mut self) {
        let visible_ids: Vec<InstanceId> = self
            .job
            .instances
            .iter()
            .filter(|inst| self.job.is_instance_visible(inst))
            .map(|inst| inst.id)
            .collect();
        self.select_instances(&visible_ids);
        let count = visible_ids.len();
        self.status = if count == 0 {
            "No visible parts to select".to_owned()
        } else {
            format!("Selected all {count} visible part(s)")
        };
    }

    pub(crate) fn invert_selection(&mut self) {
        let inverted_ids: Vec<InstanceId> = self
            .job
            .instances
            .iter()
            .filter(|inst| {
                self.job.is_instance_visible(inst) && !self.selected_set.contains(&inst.id)
            })
            .map(|inst| inst.id)
            .collect();
        self.select_instances(&inverted_ids);
        let count = inverted_ids.len();
        self.status = if count == 0 {
            "Selection cleared (no unselected visible parts)".to_owned()
        } else {
            format!("Inverted selection ({count} visible part(s))")
        };
    }

    pub(crate) fn toggle_select_instance(&mut self, id: InstanceId) {
        if self.selected_set.contains(&id) {
            self.selected_set.remove(&id);
            if self.selected == Some(id) {
                self.selected = self.selected_set.iter().copied().next();
            }
        } else {
            self.selected_set.insert(id);
            self.selected = Some(id);
            if let Some(inst) = self.job.instances.iter().find(|i| i.id == id) {
                self.euler_edit.insert(id, inst.euler_deg());
            }
        }
        self.selection_anchor = Some(id);
        self.reveal_selection_in_tree();
        self.mark_dirty();
    }

    pub(crate) fn select_tree_range(&mut self, ordered_ids: &[InstanceId], target: InstanceId) {
        let anchor = self.selection_anchor.or(self.selected).unwrap_or(target);
        if let (Some(a), Some(b)) = (
            ordered_ids.iter().position(|&id| id == anchor),
            ordered_ids.iter().position(|&id| id == target),
        ) {
            let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
            self.selected_set.clear();
            for &id in &ordered_ids[lo..=hi] {
                self.selected_set.insert(id);
            }
            self.selected = Some(target);
            self.selection_anchor = Some(anchor);
            if let Some(inst) = self.job.instances.iter().find(|i| i.id == target) {
                self.euler_edit.insert(target, inst.euler_deg());
            }
            self.mark_dirty();
        } else {
            self.select_instance(Some(target));
        }
    }

    pub(crate) fn rotate_selected_90(&mut self, axis: usize) {
        self.rotate_selected_by(axis, 90.0);
    }

    pub(crate) fn rotate_selected_by(&mut self, axis: usize, deg: f32) {
        self.rotate_selected_by_world(axis, deg, true);
    }

    pub(crate) fn rotate_selected_by_world(&mut self, axis: usize, deg: f32, push_undo: bool) {
        let transform_set = self.effective_transform_ids();
        if transform_set.is_empty() {
            return;
        }
        let ids: Vec<InstanceId> = transform_set
            .iter()
            .copied()
            .filter(|id| {
                self.job.instance(*id).is_some_and(|i| {
                    !i.locked
                        && i.constraint != nestcraft_core::model::RotationConstraint::Fixed
                        && (i.constraint != nestcraft_core::model::RotationConstraint::ZOnly
                            || axis == 2)
                })
            })
            .collect();
        if ids.is_empty() {
            self.status = "Selected part(s) have Fixed rotation or locked placement".to_owned();
            return;
        }
        let rot_set: HashSet<InstanceId> = ids.iter().copied().collect();
        let Some([lo, hi]) = viewport::combined_world_bounds(&self.job, &rot_set) else {
            return;
        };
        // World-axis rotation about the shared group centerpoint (rigid for multi-selection).
        let pivot = [
            (lo[0] + hi[0]) * 0.5,
            (lo[1] + hi[1]) * 0.5,
            (lo[2] + hi[2]) * 0.5,
        ];
        let w_axis = world_axis(axis);
        let angle = deg.to_radians();
        if push_undo {
            self.push_undo();
        }
        for sel_id in &ids {
            if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == *sel_id) {
                inst.transform = rotate_transform_around_pivot(inst.transform, pivot, w_axis, angle);
                self.euler_edit.insert(*sel_id, inst.euler_deg());
            }
        }
        // Keep grouped/multi-selected parts rigid if lifting above the floor.
        let floor_z = self.job.min_z_mm.max(0.0);
        let min_z = ids
            .iter()
            .filter_map(|id| {
                let inst = self.job.instance(*id)?;
                let proto = self.job.part(inst.part_id)?;
                Some(inst.mesh_world_bounds(&proto.mesh)[0][2])
            })
            .fold(f32::INFINITY, f32::min);
        if min_z.is_finite() && min_z < floor_z {
            let dz = floor_z - min_z;
            for sel_id in &ids {
                if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == *sel_id) {
                    let mut tr = inst.translation();
                    tr[2] += dz;
                    inst.set_translation(tr);
                }
            }
        }
        self.mark_dirty();
    }

    pub(crate) fn open_move_dialog(&mut self) {
        if self.selected_set.is_empty() {
            return;
        }
        if self.move_dlg.mode_idx == 1
            && let Some(primary) = self.selected
            && let Some(inst) = self.job.instances.iter().find(|i| i.id == primary)
        {
            self.move_dlg.xyz = inst.translation();
        }
        self.move_dlg.open = true;
    }

    pub(crate) fn selected_primary_dims(&self) -> [f32; 3] {
        self.selected
            .or_else(|| self.selected_set.iter().copied().next())
            .and_then(|id| self.job.instances.iter().find(|i| i.id == id))
            .and_then(|inst| {
                self.job.part(inst.part_id).map(|p| {
                    let wb = inst.mesh_world_bounds(&p.mesh);
                    [
                        (wb[1][0] - wb[0][0]).max(0.01),
                        (wb[1][1] - wb[0][1]).max(0.01),
                        (wb[1][2] - wb[0][2]).max(0.01),
                    ]
                })
            })
            .unwrap_or([10.0, 10.0, 10.0])
    }

    pub(crate) fn open_scale_dialog(&mut self) {
        if self.selected_set.is_empty() {
            self.status = "Select part(s) to scale".to_owned();
            return;
        }
        let dims = self.selected_primary_dims();
        self.scale_dlg.pct = [100.0, 100.0, 100.0];
        self.scale_dlg.factor = [1.0, 1.0, 1.0];
        self.scale_dlg.abs_mm = dims;
        self.scale_dlg.base_dims = dims;
        self.scale_dlg.initial_dims = dims;
        self.scale_dlg.initial_snapshot = Some(self.snapshot());
        self.scale_dlg.applied_in_session = 0;
        self.scale_dlg.open = true;
    }

    pub(crate) fn reset_scale_in_dialog(&mut self) {
        if self.scale_dlg.applied_in_session > 0
            && let Some(initial) = self.scale_dlg.initial_snapshot.clone()
        {
            self.push_undo();
            self.restore_snapshot(initial);
            self.scale_dlg.applied_in_session = 0;
            self.status = "Reset scale to original dimensions".to_owned();
        }
        self.scale_dlg.pct = [100.0, 100.0, 100.0];
        self.scale_dlg.factor = [1.0, 1.0, 1.0];
        self.scale_dlg.abs_mm = self.scale_dlg.initial_dims;
        self.scale_dlg.base_dims = self.scale_dlg.initial_dims;
    }

    pub(crate) fn apply_scale_selection(&mut self, factors: [f32; 3]) {
        let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        if ids.is_empty() {
            return;
        }
        self.push_undo();
        let mut scaled = 0usize;
        for id in ids {
            match self.job.scale_instance(id, factors) {
                Ok(pid) => {
                    self.scene_cache.parts.remove(&pid);
                    self.manifold_cache.remove(&pid);
                    self.part_thumbs.remove(&pid);
                    scaled += 1;
                }
                Err(e) => {
                    if let Some(snap) = self.undo_stack.pop() {
                        self.restore_snapshot(snap);
                    }
                    self.status = format!("Scale failed: {e}");
                    return;
                }
            }
        }
        if scaled > 0 {
            self.mark_dirty();
            self.status = format!(
                "Scaled {scaled} part(s) by ({:.3}×, {:.3}×, {:.3}×)",
                factors[0], factors[1], factors[2]
            );
        }
    }

    fn unlocked_transform_ids(&mut self) -> Vec<InstanceId> {
        if self.selected_set.is_empty() {
            return Vec::new();
        }
        let ids: Vec<InstanceId> = self
            .effective_transform_ids()
            .iter()
            .copied()
            .filter(|id| {
                self.job
                    .instances
                    .iter()
                    .find(|i| i.id == *id)
                    .is_some_and(|i| !i.locked)
            })
            .collect();
        if ids.is_empty() {
            self.status = "Selected part(s) are locked".to_owned();
        }
        ids
    }

    pub(crate) fn apply_move_selection(&mut self, absolute: bool, xyz: [f32; 3]) {
        let ids = self.unlocked_transform_ids();
        if ids.is_empty() {
            return;
        }
        let delta = if absolute {
            let Some(anchor_id) = self
                .selected
                .filter(|id| ids.contains(id))
                .or_else(|| ids.first().copied())
            else {
                return;
            };
            let Some(anchor) = self.job.instances.iter().find(|i| i.id == anchor_id) else {
                return;
            };
            let cur = anchor.translation();
            [xyz[0] - cur[0], xyz[1] - cur[1], xyz[2] - cur[2]]
        } else {
            xyz
        };
        self.push_undo();

        let mut moved = 0usize;
        for id in ids {
            if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == id) {
                let mut pos = inst.translation();
                pos[0] += delta[0];
                pos[1] += delta[1];
                pos[2] += delta[2];
                inst.set_translation(pos);
                self.job.clamp_instance_above_floor(id);
                moved += 1;
            }
        }
        if moved > 0 {
            self.mark_dirty();
            self.status = if absolute {
                format!("Moved {moved} part(s) to ({:.1}, {:.1}, {:.1})", xyz[0], xyz[1], xyz[2])
            } else {
                format!("Moved {moved} part(s) by ({:.1}, {:.1}, {:.1})", delta[0], delta[1], delta[2])
            };
        }
    }

    pub(crate) fn open_duplicate_dialog(&mut self) {
        if self.selected_set.is_empty() && self.selected.is_none() {
            return;
        }
        self.dup.gap_mm = [self.job.clearance_mm; 3];
        self.dup.open = true;
    }

    pub(crate) fn select_group_instances(&mut self, gid: GroupId) {
        let members: Vec<InstanceId> = self
            .job
            .instances
            .iter()
            .filter(|i| i.group_id == Some(gid))
            .map(|i| i.id)
            .collect();
        self.selected_set.clear();
        for &id in &members {
            self.selected_set.insert(id);
            if let Some(inst) = self.job.instances.iter().find(|i| i.id == id) {
                self.euler_edit.insert(id, inst.euler_deg());
            }
        }
        self.selected = members.first().copied();
        self.selection_anchor = self.selected;
        self.reveal_selection_in_tree();
        self.mark_dirty();
        self.status = format!("Selected {} part(s) in group", members.len());
    }

    pub(crate) fn open_sinterbox_dialog(&mut self) {
        if self.selected_set.is_empty() {
            self.status = "Select part(s) to create a Sinterbox".to_owned();
            return;
        }
        let mut ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        ids.sort_by_key(|id| id.0);
        match sinterbox::analyze_sinterbox_inputs(&self.job, &ids) {
            Ok((_bounds, min_dim, default_name)) => {
                let rec_win = sinterbox::recommended_window_size_mm(min_dim);
                let rec_bar = sinterbox::recommended_bar_thickness_mm(rec_win);
                self.sinterbox.inner_clearance = self.job.clearance_mm.max(0.5);
                self.sinterbox.window_mm = rec_win;
                self.sinterbox.window_auto = true;
                self.sinterbox.bar_mm = rec_bar;
                self.sinterbox.bar_auto = true;
                self.sinterbox.label_enabled = true;
                self.sinterbox.label_text = default_name.clone();
                self.sinterbox.label_panel_idx = 0;
                self.sinterbox.label_depth = 0.8;
                self.sinterbox.group_name = format!("Sinterbox: {default_name}");
                self.sinterbox.group_name_edited = false;
                self.sinterbox.transparent = true;
                self.sinterbox.single_copies = 1;
                self.sinterbox.single_gap = self.job.clearance_mm.max(0.0);
                self.sinterbox.open = true;
            }
            Err(e) => {
                self.status = format!("Sinterbox unavailable: {e}");
            }
        }
    }

    pub(crate) fn current_sinterbox_config(&self) -> SinterboxConfig {
        let shape = if self.sinterbox.shape_idx == 1 {
            CageShape::TightFit
        } else {
            CageShape::Box
        };
        let label_panel = match self.sinterbox.label_panel_idx {
            1 => LabelPanel::TopPosZ,
            2 => LabelPanel::FrontNegY,
            3 => LabelPanel::RightPosX,
            4 => LabelPanel::BackPosY,
            5 => LabelPanel::LeftNegX,
            6 => LabelPanel::BottomNegZ,
            _ => LabelPanel::AutoLargest,
        };
        SinterboxConfig {
            shape,
            inner_clearance_mm: self.sinterbox.inner_clearance,
            window_size_mm: self.sinterbox.window_mm,
            bar_thickness_mm: self.sinterbox.bar_mm,
            label_enabled: self.sinterbox.label_enabled,
            label_text: self.sinterbox.label_text.clone(),
            label_panel,
            label_depth_mm: self.sinterbox.label_depth,
            group_name: self.sinterbox.group_name.clone(),
            cage_transparent: self.sinterbox.transparent,
        }
    }

    pub(crate) fn apply_create_sinterbox(&mut self) {
        let mut target_ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        if target_ids.is_empty() {
            return;
        }
        self.push_undo();

        if target_ids.len() == 1 && self.sinterbox.single_copies > 1 {
            let primary = target_ids[0];
            let grid_counts = distribute_compact_grid(self.sinterbox.single_copies, [true, true, false]);
            let gap = [self.sinterbox.single_gap.max(0.0); 3];
            match self.job.duplicate_instance_grid(
                primary,
                grid_counts,
                gap,
                Some(self.sinterbox.single_copies.saturating_sub(1)),
            ) {
                Ok(extra) => target_ids.extend(extra),
                Err(e) => {
                    self.undo_stack.pop();
                    self.status = format!("Sinterbox multiply failed: {e}");
                    return;
                }
            }
        }

        let cfg = self.current_sinterbox_config();
        match sinterbox::create_sinterbox(
            &mut self.job,
            &target_ids,
            &cfg,
            Some(solidcraft_look::fonts::PLEX_SANS),
        ) {
            Ok(res) => {
                target_ids.push(res.cage_instance_id);
                self.select_instances(&target_ids);
                let shape_str = match cfg.shape {
                    CageShape::Box => "Box",
                    CageShape::TightFit => "Tight Fit",
                };
                self.status = format!(
                    "Created {shape_str} Sinterbox ({:.1}×{:.1}×{:.1} mm, window {:.1} mm, bar {:.2} mm)",
                    res.metrics.outer_size_mm[0],
                    res.metrics.outer_size_mm[1],
                    res.metrics.outer_size_mm[2],
                    cfg.window_size_mm,
                    cfg.bar_thickness_mm,
                );
            }
            Err(e) => {
                if let Some(snap) = self.undo_stack.pop() {
                    self.restore_snapshot(snap);
                }
                self.status = format!("Sinterbox failed: {e}");
            }
        }
    }

    pub(crate) fn open_firewall_dialog(&mut self) {
        if !self.job.machine.is_farsoon() {
            self.status = "Firewall is only available for Farsoon build platforms".to_owned();
            return;
        }
        self.firewall_ui.open = true;
        self.firewall_ui.edit_mode = crate::ui_modals::firewall::FirewallEditMode::DeleteWall;
        self.firewall_ui.hovered_candidate_id = None;
        self.firewall_ui.hovered_voxels.clear();
        self.firewall_ui.active_add_stroke_wall = None;
        let max_dist = (self.job.wall_margin_mm - 1.0).max(0.0);
        self.firewall_ui.wall_distances_mm = [max_dist; 4];
        self.rebuild_firewall_preview();
    }

    pub(crate) fn rebuild_firewall_preview(&mut self) {
        let cfg = nestcraft_core::firewall::FirewallConfig {
            edge_proximity_mm: self.firewall_ui.edge_proximity_mm,
            z_padding_mm: self.firewall_ui.z_padding_mm,
            wall_distances_mm: Some(self.firewall_ui.wall_distances_mm),
            group_name: self.firewall_ui.group_name.clone(),
            ..Default::default()
        };
        self.firewall_ui.brush_undo.clear();
        self.firewall_ui.brush_stroke_snapshot = None;
        self.firewall_ui.hovered_voxels.clear();
        self.firewall_ui.active_add_stroke_wall = None;
        match nestcraft_core::firewall::generate_firewall_preview(&self.job, &cfg) {
            Ok(preview) => {
                let next_id = preview
                    .candidates
                    .iter()
                    .map(|c| c.id)
                    .max()
                    .unwrap_or(0)
                    .saturating_add(1);
                self.firewall_ui.candidates = preview.candidates;
                self.firewall_ui.wall_grids = preview.wall_grids;
                self.firewall_ui.next_candidate_id = next_id;
                self.firewall_ui.hovered_candidate_id = None;
                self.firewall_ui.error = None;
                self.status = format!(
                    "Firewall preview: {} wall(s) generated ({} voxels)",
                    self.firewall_ui.candidates.len(),
                    self.firewall_ui.total_voxel_count()
                );
            }
            Err(e) => {
                self.firewall_ui.candidates.clear();
                self.firewall_ui.wall_grids = [None, None, None, None];
                self.firewall_ui.next_candidate_id = 1;
                self.firewall_ui.hovered_candidate_id = None;
                self.firewall_ui.error = Some(e.to_string());
                self.status = format!("Firewall preview failed: {e}");
            }
        }
        self.rebuild_analysis_overlay();
    }

    fn push_firewall_undo_snapshot(&mut self, snap: [Option<nestcraft_core::firewall::FirewallWallGrid>; 4]) {
        const MAX_FW_UNDO: usize = 30;
        self.firewall_ui.brush_undo.push(snap);
        if self.firewall_ui.brush_undo.len() > MAX_FW_UNDO {
            let excess = self.firewall_ui.brush_undo.len() - MAX_FW_UNDO;
            self.firewall_ui.brush_undo.drain(..excess);
        }
    }

    fn rebuild_single_firewall_wall(&mut self, wall: nestcraft_core::firewall::FirewallWall) {
        let Some(grid) = self.firewall_ui.wall_grids[wall.index()].as_ref() else {
            return;
        };
        let mut next_id = self.firewall_ui.next_candidate_id;
        match nestcraft_core::firewall::rebuild_wall_candidates(grid, &mut next_id) {
            Ok(new_cands) => {
                self.firewall_ui.next_candidate_id = next_id;
                self.firewall_ui.candidates.retain(|c| c.wall != wall);
                self.firewall_ui.candidates.extend(new_cands);
                self.firewall_ui.candidates.sort_by_key(|c| (c.wall.index(), c.id));
                self.firewall_ui.error = None;
            }
            Err(e) => {
                self.firewall_ui.error = Some(e.to_string());
                self.status = format!("Firewall rebuild failed: {e}");
            }
        }
    }

    pub(crate) fn apply_firewall_voxel_brush(
        &mut self,
        voxels: &[(nestcraft_core::firewall::FirewallWall, usize, usize)],
        add: bool,
    ) -> bool {
        if voxels.is_empty() {
            return false;
        }
        let mut dirty_walls = [false; 4];
        let mut snapshot: Option<[Option<nestcraft_core::firewall::FirewallWallGrid>; 4]> = None;

        for &(wall, iu, iz) in voxels {
            let widx = wall.index();
            let would_change = self.firewall_ui.wall_grids[widx]
                .as_ref()
                .is_some_and(|g| {
                    if add {
                        !g.is_occupied(iu, iz) && !g.is_blocked(iu, iz)
                    } else {
                        g.is_occupied(iu, iz)
                    }
                });
            if !would_change {
                continue;
            }
            if self.firewall_ui.brush_stroke_snapshot.is_none() && snapshot.is_none() {
                snapshot = Some(self.firewall_ui.wall_grids.clone());
            }
            if let Some(grid) = self.firewall_ui.wall_grids[widx].as_mut()
                && grid.set_occupied(iu, iz, add)
            {
                dirty_walls[widx] = true;
            }
        }

        if let Some(snap) = snapshot {
            self.firewall_ui.brush_stroke_snapshot = Some(snap);
        }

        let mut changed_any = false;
        for wall in nestcraft_core::firewall::FirewallWall::ALL {
            if dirty_walls[wall.index()] {
                self.rebuild_single_firewall_wall(wall);
                changed_any = true;
            }
        }
        if changed_any {
            let action = if add { "Added" } else { "Erased" };
            self.status = format!(
                "{action} firewall voxel(s) — {} instance(s), {} voxels total",
                self.firewall_ui.candidates.len(),
                self.firewall_ui.total_voxel_count()
            );
            self.rebuild_analysis_overlay();
        }
        changed_any
    }

    pub(crate) fn commit_firewall_brush_stroke(&mut self) {
        if let Some(snap) = self.firewall_ui.brush_stroke_snapshot.take() {
            self.push_firewall_undo_snapshot(snap);
        }
    }

    pub(crate) fn undo_firewall_edit(&mut self) -> bool {
        let Some(prev) = self.firewall_ui.brush_undo.pop() else {
            return false;
        };
        self.firewall_ui.brush_stroke_snapshot = None;
        self.firewall_ui.wall_grids = prev;
        self.firewall_ui.hovered_candidate_id = None;
        self.firewall_ui.hovered_voxels.clear();
        let mut next_id = 1usize;
        let mut all_cands = Vec::new();
        for grid in self.firewall_ui.wall_grids.iter().flatten() {
            match nestcraft_core::firewall::rebuild_wall_candidates(grid, &mut next_id) {
                Ok(cands) => all_cands.extend(cands),
                Err(e) => {
                    self.firewall_ui.error = Some(e.to_string());
                    break;
                }
            }
        }
        self.firewall_ui.candidates = all_cands;
        self.firewall_ui.next_candidate_id = next_id;
        self.status = format!(
            "Undid firewall edit ({} instance(s), {} voxels)",
            self.firewall_ui.candidates.len(),
            self.firewall_ui.total_voxel_count()
        );
        self.rebuild_analysis_overlay();
        true
    }

    pub(crate) fn delete_firewall_candidate(&mut self, id: usize) {
        let Some(pos) = self.firewall_ui.candidates.iter().position(|c| c.id == id) else {
            return;
        };
        let snap = self.firewall_ui.wall_grids.clone();
        self.push_firewall_undo_snapshot(snap);
        let removed = self.firewall_ui.candidates.remove(pos);
        if let Some(grid) = self.firewall_ui.wall_grids[removed.wall.index()].as_mut() {
            for (iu, iz) in removed.cells {
                grid.set_occupied(iu, iz, false);
            }
        }
        if self.firewall_ui.hovered_candidate_id == Some(id) {
            self.firewall_ui.hovered_candidate_id = None;
        }
        self.status = format!(
            "Removed firewall preview #{id} ({} remaining)",
            self.firewall_ui.candidates.len()
        );
        self.rebuild_analysis_overlay();
    }

    pub(crate) fn apply_firewall(&mut self) {
        if self.firewall_ui.candidates.is_empty() {
            self.status = "No firewall walls remaining to add".to_owned();
            return;
        }
        self.push_undo();
        match nestcraft_core::firewall::apply_firewall_candidates(
            &mut self.job,
            &self.firewall_ui.candidates,
            &self.firewall_ui.group_name,
        ) {
            Ok(res) => {
                self.select_instances(&res.instance_ids);
                self.mark_dirty();
                self.status = format!(
                    "Added {} firewall instance(s) to group \"{}\"",
                    res.instance_ids.len(),
                    self.firewall_ui.group_name.trim()
                );
                self.close_firewall_dialog();
            }
            Err(e) => {
                if let Some(snap) = self.undo_stack.pop() {
                    self.restore_snapshot(snap);
                }
                self.firewall_ui.error = Some(e.to_string());
                self.status = format!("Firewall failed: {e}");
            }
        }
    }

    pub(crate) fn close_firewall_dialog(&mut self) {
        self.firewall_ui.open = false;
        self.firewall_ui.candidates.clear();
        self.firewall_ui.wall_grids = [None, None, None, None];
        self.firewall_ui.next_candidate_id = 1;
        self.firewall_ui.hovered_candidate_id = None;
        self.firewall_ui.hovered_voxels.clear();
        self.firewall_ui.active_add_stroke_wall = None;
        self.firewall_ui.brush_undo.clear();
        self.firewall_ui.brush_stroke_snapshot = None;
        self.firewall_ui.error = None;
        self.rebuild_analysis_overlay();
    }

    pub(crate) fn snapshot(&self) -> UndoSnapshot {
        UndoSnapshot {
            job: self.job.clone(),
            selected: self.selected,
            selected_set: self.selected_set.clone(),
            selection_anchor: self.selection_anchor,
        }
    }

    const MAX_UNDO_STEPS: usize = 40;

    pub(crate) fn push_undo_snapshot(&mut self, snap: UndoSnapshot) {
        self.undo_stack.push(snap);
        if self.undo_stack.len() > Self::MAX_UNDO_STEPS {
            let excess = self.undo_stack.len() - Self::MAX_UNDO_STEPS;
            self.undo_stack.drain(..excess);
        }
        self.redo_stack.clear();
        self.edit_revision = self.edit_revision.wrapping_add(1);
    }

    pub(crate) fn push_undo(&mut self) {
        let snap = self.snapshot();
        self.push_undo_snapshot(snap);
    }

    pub(crate) fn restore_snapshot(&mut self, snap: UndoSnapshot) {
        let prev_meshes: HashMap<PartId, Arc<nestcraft_core::model::TriMesh>> = self
            .job
            .parts
            .iter()
            .map(|p| (p.id, Arc::clone(&p.mesh)))
            .collect();
        self.job = snap.job;
        self.selected = snap.selected;
        self.selected_set = snap.selected_set;
        self.selection_anchor = snap.selection_anchor;
        self.euler_edit.clear();
        self.drag_state = None;
        self.rotate_drag = None;
        self.rotate_gizmo_open = false;
        self.drag_zone = None;
        self.box_select = None;
        self.zoom_rect = None;
        self.zoom_rect_mode = false;
        self.moving_target = None;
        self.color_picker.undo_pushed = false;
        self.clear_align_face_mode();
        self.below_zero_import_dialog.clear();
        self.thin_wall_warnings.clear();
        self.thin_wall_warning_since = None;
        let unchanged = |pid: &PartId| -> bool {
            let (Some(old), Some(cur)) = (prev_meshes.get(pid), self.job.part(*pid)) else {
                return false;
            };
            Arc::ptr_eq(old, &cur.mesh)
        };
        self.scene_cache.parts.retain(|pid, _| unchanged(pid));
        self.scene_cache.part_edges.retain(|pid, _| unchanged(pid));
        self.manifold_cache.retain(|pid, _| unchanged(pid));
        self.part_thumbs.retain(|pid, _| unchanged(pid));
        self.refresh_error_inspection();
        self.mark_dirty();
    }

    pub(crate) fn undo(&mut self) -> bool {
        let Some(prev) = self.undo_stack.pop() else {
            self.status = "Nothing to undo".to_owned();
            return false;
        };
        let cur = self.snapshot();
        self.redo_stack.push(cur);
        self.restore_snapshot(prev);
        self.status = format!("Undo ({} step(s) left)", self.undo_stack.len());
        true
    }

    pub(crate) fn redo(&mut self) -> bool {
        let Some(next) = self.redo_stack.pop() else {
            self.status = "Nothing to redo".to_owned();
            return false;
        };
        let cur = self.snapshot();
        self.undo_stack.push(cur);
        self.restore_snapshot(next);
        self.status = format!("Redo ({} step(s) left)", self.redo_stack.len());
        true
    }

    fn sorted_selected_ids(&self) -> Vec<InstanceId> {
        let mut sel_ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        if sel_ids.is_empty()
            && let Some(sel) = self.selected
        {
            sel_ids.push(sel);
        }
        sel_ids.sort_by_key(|id| id.0);
        sel_ids
    }

    pub(crate) fn duplicate_selected(&mut self) {
        let sel_ids = self.sorted_selected_ids();
        if sel_ids.is_empty() {
            return;
        }
        self.push_undo();
        let counts = [
            if self.dup.axes[0] { self.dup.counts[0].max(1) } else { 1 },
            if self.dup.axes[1] { self.dup.counts[1].max(1) } else { 1 },
            if self.dup.axes[2] { self.dup.counts[2].max(1) } else { 1 },
        ];
        let max_new = self.dup.exact_total.then(|| self.dup.total.saturating_sub(1));
        if let Ok(ids) = self.job.duplicate_instances_grid(&sel_ids, counts, self.dup.gap_mm, max_new) {
            if !ids.is_empty() {
                let tail = &ids[ids.len().saturating_sub(sel_ids.len())..];
                self.select_instances(tail);
                for &id in tail {
                    if let Some(inst) = self.job.instance(id) {
                        self.euler_edit.insert(id, inst.euler_deg());
                    }
                }
            } else {
                self.mark_dirty();
            }
            let created = ids.len();
            self.status = format!("Duplicated {created} instance(s)");
        }
    }

    /// Move selected unlocked part(s) into a tidy strip outside the build bed (+X side),
    /// preserving each part's current rotation and avoiding existing off-bed parts.
    pub(crate) fn put_aside_selected(&mut self) {
        let sel_ids = self.sorted_selected_ids();
        if sel_ids.is_empty() {
            return;
        }
        let sel_lookup: HashSet<InstanceId> = sel_ids.iter().copied().collect();

        let movable_ids: Vec<InstanceId> = sel_ids
            .iter()
            .copied()
            .filter(|id| {
                self.job
                    .instances
                    .iter()
                    .find(|i| i.id == *id)
                    .is_some_and(|i| !i.locked)
            })
            .collect();
        if movable_ids.is_empty() {
            self.status = "Selected part(s) are locked".to_owned();
            return;
        }

        let ([_bx0, by0], [bx1, by1]) = self.job.bed_xy_bounds();
        let min_z = self.job.min_z_mm.max(0.0);
        let gap = self.job.clearance_mm.max(2.0);
        let max_row_y = by1.max(by0 + 100.0);

        let mut ox = bx1 + 15.0;
        for inst in &self.job.instances {
            if sel_lookup.contains(&inst.id) || !self.job.is_instance_visible(inst) {
                continue;
            }
            let Some(proto) = self.job.part(inst.part_id) else {
                continue;
            };
            let wb = inst.mesh_world_bounds(&proto.mesh);
            if wb[1][0] > bx1 && wb[0][1] < max_row_y && wb[1][1] > by0 {
                ox = ox.max(wb[1][0] + gap);
            }
        }

        let mut placements: Vec<(InstanceId, [f32; 3])> = Vec::with_capacity(movable_ids.len());
        let mut oy = by0;
        let mut col_w = 0.0_f32;
        for &id in &movable_ids {
            let Some(inst) = self.job.instances.iter().find(|i| i.id == id) else {
                continue;
            };
            let Some(proto) = self.job.part(inst.part_id) else {
                continue;
            };
            let wb = inst.mesh_world_bounds(&proto.mesh);
            let dx = (wb[1][0] - wb[0][0]).max(0.1);
            let dy = (wb[1][1] - wb[0][1]).max(0.1);
            if oy > by0 && oy + dy > max_row_y {
                oy = by0;
                ox += col_w + gap;
                col_w = 0.0;
            }
            let delta = [ox - wb[0][0], oy - wb[0][1], min_z - wb[0][2]];
            placements.push((id, delta));
            oy += dy + gap;
            col_w = col_w.max(dx);
        }

        if placements.is_empty() {
            return;
        }

        self.push_undo();
        let mut moved = 0_usize;
        for (id, delta) in placements {
            if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == id) {
                inst.transform[0][3] += delta[0];
                inst.transform[1][3] += delta[1];
                inst.transform[2][3] += delta[2];
                moved += 1;
            }
        }
        if moved > 0 {
            self.mark_dirty();
            self.status = if moved == 1 {
                "Put aside 1 part outside bed".to_owned()
            } else {
                format!("Put aside {moved} parts outside bed")
            };
        } else {
            self.undo_stack.pop();
        }
    }

    pub(crate) fn start_align_face_mode(&mut self, target: InstanceId) {
        self.clear_align_face_mode();
        self.align_face_target = Some(target);
        self.status = "Align mode: hover a face to highlight and click to snap it to -Z (Esc to cancel)".to_owned();
    }

    pub(crate) fn clear_align_face_mode(&mut self) {
        self.align_face_target = None;
        self.hovered_face = None;
        self.collision_overlay_nonempty = false;
        if let Ok(mut guard) = self.hl_slot.lock() {
            *guard = Some(GpuScene::default());
        }
        self.hl_key = self.hl_key.wrapping_add(1).max(1);
        self.rebuild_analysis_overlay();
    }

    pub(crate) fn invalidate_part_caches(&mut self, part_id: PartId) {
        self.scene_cache.parts.remove(&part_id);
        self.manifold_cache.remove(&part_id);
        self.part_thumbs.remove(&part_id);
    }

    pub(crate) fn apply_replace_part(
        &mut self,
        source_part_id: PartId,
        new_mesh: Arc<TriMesh>,
        opts: nestcraft_core::model::ReplacePartOptions,
        remove_instance_id: Option<InstanceId>,
    ) -> Result<nestcraft_core::model::ReplacePartResult, String> {
        let old_name = self
            .job
            .part(source_part_id)
            .map(|p| p.name.clone())
            .ok_or_else(|| "Target part no longer exists.".to_owned())?;
        let new_name_label = opts
            .new_name
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .unwrap_or(&old_name)
            .to_owned();

        self.push_undo();
        let res = match self
            .job
            .replace_part_geometry(source_part_id, new_mesh, opts)
        {
            Ok(r) => r,
            Err(e) => {
                self.undo_stack.pop();
                return Err(e.to_string());
            }
        };

        let mut removed_source = false;
        if let Some(rm_id) = remove_instance_id
            && !res.replaced_instance_ids.contains(&rm_id)
            && self.job.remove_instance(rm_id)
        {
            self.euler_edit.remove(&rm_id);
            self.selected_set.remove(&rm_id);
            if self.selected == Some(rm_id) {
                self.selected = res.replaced_instance_ids.first().copied();
            }
            removed_source = true;
        }

        self.invalidate_part_caches(source_part_id);
        if res.part_id != source_part_id {
            self.invalidate_part_caches(res.part_id);
        }
        self.purge_unused_part_caches();

        for &iid in &res.replaced_instance_ids {
            if let Some(inst) = self.job.instance(iid) {
                self.euler_edit.insert(iid, inst.euler_deg());
            } else {
                self.euler_edit.remove(&iid);
            }
        }
        self.refresh_error_inspection();
        if self.report_dialog_open {
            self.regenerate_report_preview();
        }
        self.mark_dirty();

        let count = res.replaced_instance_ids.len();
        let mut warnings = Vec::new();
        if !res.out_of_bounds_ids.is_empty() {
            warnings.push(format!("{} out of bounds", res.out_of_bounds_ids.len()));
        }
        if !res.below_floor_ids.is_empty() {
            warnings.push(format!("{} below Z=0", res.below_floor_ids.len()));
        }
        if !res.in_nbz_ids.is_empty() {
            warnings.push(format!("{} in NBZ", res.in_nbz_ids.len()));
        }
        let warn_suffix = if warnings.is_empty() {
            String::new()
        } else {
            format!(" — warning: {}", warnings.join(", "))
        };
        let label = if old_name == new_name_label {
            format!("'{old_name}'")
        } else {
            format!("'{old_name}' → '{new_name_label}'")
        };
        let rm_note = if removed_source {
            ", removed source bed part"
        } else {
            ""
        };
        self.status =
            format!("Replaced {label} ({count} instance(s) kept in place{rm_note}){warn_suffix}");
        Ok(res)
    }

    pub(crate) fn purge_unused_part_caches(&mut self) {
        let active: HashSet<PartId> = self.job.parts.iter().map(|p| p.id).collect();
        self.scene_cache.parts.retain(|pid, _| active.contains(pid));
        self.scene_cache
            .part_edges
            .retain(|pid, _| active.contains(pid));
        self.manifold_cache.retain(|pid, _| active.contains(pid));
        self.part_thumbs.retain(|pid, _| active.contains(pid));
        self.detail_thumbs.retain(|(pid, did), _| {
            self.job
                .part(*pid)
                .is_some_and(|p| p.detail_images.iter().any(|d| d.id == *did))
        });
        self.expanded_parts.retain(|pid| active.contains(pid));
    }

    pub(crate) fn delete_selected(&mut self) {
        let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        if ids.is_empty() {
            return;
        }
        self.push_undo();
        let mut removed = 0usize;
        for id in ids {
            if self.job.remove_instance(id) {
                self.euler_edit.remove(&id);
                removed += 1;
            }
        }
        self.select_instances(&[]);
        if removed > 0 {
            self.purge_unused_part_caches();
            self.mark_dirty();
            self.status = if removed == 1 {
                "Removed selected instance".to_owned()
            } else {
                format!("Removed {removed} selected instances")
            };
        }
    }

    pub(crate) fn nudge_selected(&mut self, delta: [f32; 3]) {
        let ids = self.unlocked_transform_ids();
        if ids.is_empty() {
            return;
        }
        self.push_undo();
        for sel_id in ids {
            if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == sel_id) {
                let mut pos = inst.translation();
                pos[0] += delta[0];
                pos[1] += delta[1];
                pos[2] += delta[2];
                inst.set_translation(pos);
                if delta[2] < 0.0 {
                    self.job.clamp_instance_above_floor(sel_id);
                }
            }
        }
        self.mark_dirty();
    }

    pub(crate) fn drop_selected_to_floor(&mut self) {
        let ids = self.unlocked_transform_ids();
        if ids.is_empty() {
            return;
        }
        self.push_undo();
        if self.job.drop_instances_to_floor_as_group(&ids) {
            self.mark_dirty();
            self.status = "Dropped selection to Min Z".to_owned();
        } else {
            self.undo_stack.pop();
        }
    }

    fn toggle_selected_flag(
        &mut self,
        read: impl Fn(&nestcraft_core::model::PartInstance) -> bool,
        set: impl Fn(&mut nestcraft_core::model::BuildJob, InstanceId, bool) -> bool,
        on_msg: &str,
        off_msg: &str,
    ) {
        let Some(primary) = self.selected else {
            return;
        };
        self.push_undo();
        let next = !self
            .job
            .instances
            .iter()
            .find(|i| i.id == primary)
            .is_some_and(&read);
        let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        let mut changed = 0usize;
        for id in ids {
            if set(&mut self.job, id, next) {
                changed += 1;
            }
        }
        if changed > 0 {
            self.mark_dirty();
            self.status = format!("{} {changed} instance(s){}", if next { on_msg } else { off_msg }, "");
        }
    }

    pub(crate) fn toggle_selected_hidden(&mut self) {
        self.toggle_selected_flag(
            |i| i.hidden,
            |j, id, v| j.set_instance_hidden(id, v),
            "Hidden",
            "Shown",
        );
    }

    pub(crate) fn toggle_selected_transparent(&mut self) {
        let Some(primary) = self.selected else {
            return;
        };
        let next = !self
            .job
            .instances
            .iter()
            .find(|i| i.id == primary)
            .is_some_and(|i| i.transparent);
        self.toggle_selected_flag(
            |i| i.transparent,
            |j, id, v| j.set_instance_transparent(id, v),
            "Set",
            "Set",
        );
        if self.status.starts_with("Set ") {
            self.status.push_str(if next { " 50% transparent" } else { " opaque" });
        }
    }

    pub(crate) fn set_selected_color(&mut self, color: Option<[u8; 3]>) {
        if self.selected_set.is_empty() {
            return;
        }
        self.push_undo();
        let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
        let mut changed = 0usize;
        for id in ids {
            if self.job.set_instance_color(id, color) {
                changed += 1;
            }
        }
        if changed > 0 {
            self.mark_dirty();
            self.status = match color {
                Some([r, g, b]) => format!("Set color #{r:02X}{g:02X}{b:02X} on {changed} instance(s)"),
                None => format!("Reset color on {changed} instance(s)"),
            };
        }
    }

    pub(crate) fn assign_unique_colors_to_selected(&mut self) {
        let ids = self.ordered_selected_ids();
        if ids.is_empty() {
            return;
        }
        self.push_undo();
        let mut used: HashSet<[u8; 3]> = HashSet::new();
        let mut changed = 0usize;
        for id in ids {
            let color = crate::viewport::next_distinct_color(&used);
            used.insert(color);
            if self.job.set_instance_color(id, Some(color)) {
                changed += 1;
            }
        }
        if changed > 0 {
            self.mark_dirty();
            self.status = format!("Assigned unique colors to {changed} selected part(s)");
        } else {
            self.undo_stack.pop();
        }
    }

    pub(crate) fn open_color_picker(&mut self) {
        let fallback = crate::viewport::DEFAULT_PART_RGB;
        let current = self
            .selected
            .and_then(|id| self.job.instances.iter().find(|i| i.id == id))
            .and_then(|i| i.color)
            .unwrap_or(fallback);
        self.color_picker.rgb = current;
        self.color_picker.undo_pushed = false;
        self.color_picker.open = true;
    }



    pub(crate) fn toggle_selected_locked(&mut self) {
        let Some(primary) = self.selected else {
            return;
        };
        self.push_undo();
        let target_locked = !self
            .job
            .instances
            .iter()
            .find(|i| i.id == primary)
            .is_some_and(|i| i.locked);
        let mut changed = 0usize;
        self.for_each_selected_mut(|inst| {
            inst.locked = target_locked;
            changed += 1;
        });
        if changed > 0 {
            self.status = if target_locked {
                format!("Locked {changed} instance(s)")
            } else {
                format!("Unlocked {changed} instance(s)")
            };
        }
    }

}
