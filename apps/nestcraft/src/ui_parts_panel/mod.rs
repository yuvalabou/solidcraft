//! Left sidebar: Build Parts Browser and Selected Part configuration.

pub(crate) mod inspector;
mod tree;

use std::hash::{Hash, Hasher};

use crate::app::{
    ColorMenuChoice, NestCraftApp, export_part_menu_label, render_part_thumbnail,
    show_color_submenu, show_submenu,
};
use nestcraft_core::model::{BuildJob, GroupId, InstanceId, PartGroup, PartId};
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Edge, Surface};
use solidcraft_ui_kit::{Button, button, catalog_footer_with_tip};
use tree::{PartsPanelCache, TreeAction, TreeRenderCtx, draw_parts_tree};

/// Hash the job's no-build zone state into a fingerprint hasher.
pub(super) fn hash_no_build_zone(job: &BuildJob, hasher: &mut impl Hasher) {
    if let Some(zone) = &job.no_build_zone {
        true.hash(hasher);
        zone.enabled.hash(hasher);
        zone.clearance_mm.to_bits().hash(hasher);
        for v in zone.position {
            v.to_bits().hash(hasher);
        }
        for v in zone.rotation_deg {
            v.to_bits().hash(hasher);
        }
        zone.mesh.indices.len().hash(hasher);
        zone.mesh.volume_mm3.to_bits().hash(hasher);
    } else {
        false.hash(hasher);
    }
}

/// Metadata describing the target instance when rendering the shared context menu.
#[derive(Clone, Copy)]
pub(crate) struct InstanceContextMenuInfo {
    pub(crate) studio: nestcraft_core::studio::ProcessStudio,
    pub(crate) id: InstanceId,
    pub(crate) part_id: PartId,
    pub(crate) hidden: bool,
    pub(crate) transparent: bool,
    pub(crate) locked: bool,
    pub(crate) in_group: bool,
    pub(crate) is_selected: bool,
    pub(crate) selected_count: usize,
}

/// Unified action emitted by the shared instance context menu (used by both 3D viewport and Parts Browser).
#[derive(Clone, Copy)]
pub(crate) enum InstanceContextAction {
    OpenMove(InstanceId),
    OpenScale(InstanceId),
    OpenDuplicate(InstanceId),
    DropToFloor(InstanceId),
    CenterXy(InstanceId),
    PutAside(InstanceId),
    RotateZ90(InstanceId),
    ToggleHidden(InstanceId, bool),
    ToggleTransparent(InstanceId, bool),
    ToggleLock(InstanceId, bool),
    RenamePart(PartId),
    ReplacePart(PartId, InstanceId),
    SetColor(InstanceId, Option<[u8; 3]>),
    AssignUniqueColors(InstanceId),
    PickColor(InstanceId),
    SelectAllInstances(PartId),
    InvertSelection,
    GroupSelected(InstanceId),
    UngroupSelected(InstanceId),
    SetGroup(InstanceId, Option<GroupId>),
    RemoveEmptyGroups,
    AlignFace(InstanceId),
    MinBboxOrientation(InstanceId),
    ResetOrientation(InstanceId),
    OpenSplit(InstanceId),
    OpenEditMesh(InstanceId),
    OpenMoveFace(InstanceId),
    OpenMeasure(InstanceId),
    OpenCompare(InstanceId),
    ShellsToParts(InstanceId),
    RepairMesh(PartId),
    OpenReduceMesh(InstanceId),
    InspectErrors(PartId, Option<InstanceId>),
    MergeSelected,
    OpenBoolean,
    OpenSinterbox(InstanceId),
    OpenSprue(InstanceId),
    OpenAmtHanger(InstanceId),
    ExportParts(InstanceId),
    CleaningSheet(InstanceId),
    CaptureDetailImage(PartId),
    Delete(InstanceId),
}

/// Render the shared instance context menu attached to `resp` and return any chosen action.
pub(crate) fn draw_shared_instance_context_menu(
    ctx: &egui::Context,
    resp: &egui::Response,
    info: InstanceContextMenuInfo,
    groups: &[PartGroup],
) -> Option<InstanceContextAction> {
    let mut action = None;
    Container::new(ctx, Surface::Popup).context_menu(resp).show(|ui| {
        let mut emit = |ui: &mut egui::Ui, a: InstanceContextAction| {
            action = Some(a);
            ui.close();
        };

        if ui.button("Duplicate... (Ctrl+D)").clicked() {
            emit(ui, InstanceContextAction::OpenDuplicate(info.id));
        }
        if ui.button("Drop to Min Z (Ctrl+Down)").clicked() {
            emit(ui, InstanceContextAction::DropToFloor(info.id));
        }
        if ui.button("Center XY (C)").clicked() {
            emit(ui, InstanceContextAction::CenterXy(info.id));
        }
        if ui.button("Put Aside").clicked() {
            emit(ui, InstanceContextAction::PutAside(info.id));
        }
        if ui.button(if info.hidden { "Show (H)" } else { "Hide (H)" }).clicked() {
            emit(ui, InstanceContextAction::ToggleHidden(info.id, !info.hidden));
        }
        if ui.button(if info.locked { "Unlock (L)" } else { "Lock (L)" }).clicked() {
            emit(ui, InstanceContextAction::ToggleLock(info.id, !info.locked));
        }
        if ui.button("Rename Part... (F2)").clicked() {
            emit(ui, InstanceContextAction::RenamePart(info.part_id));
        }
        if ui.button("Replace Part...").clicked() {
            emit(
                ui,
                InstanceContextAction::ReplacePart(info.part_id, info.id),
            );
        }
        if info.selected_count > 1 && ui.button("Assign Colors").clicked() {
            emit(ui, InstanceContextAction::AssignUniqueColors(info.id));
        }

        ui.separator();

        show_submenu(ui, "Transform", |ui| {
            if ui.button("Move... (M)").clicked() {
                emit(ui, InstanceContextAction::OpenMove(info.id));
            }
            if ui.button("Scale... (Ctrl+S)").clicked() {
                emit(ui, InstanceContextAction::OpenScale(info.id));
            }
            if ui.button("Rotate +90° Z (R)").clicked() {
                emit(ui, InstanceContextAction::RotateZ90(info.id));
            }
            ui.separator();
            if ui.button("Align Face to Z").clicked() {
                emit(ui, InstanceContextAction::AlignFace(info.id));
            }
            if ui.button("Min Bounding-Box Orientation").clicked() {
                emit(ui, InstanceContextAction::MinBboxOrientation(info.id));
            }
            if ui.button("Reset Orientation").clicked() {
                emit(ui, InstanceContextAction::ResetOrientation(info.id));
            }
        });

        show_submenu(ui, "Mesh & Inspect", |ui| {
            if ui.button("Edit Mesh...").clicked() {
                emit(ui, InstanceContextAction::OpenEditMesh(info.id));
            }
            if ui.button("Move Face...").clicked() {
                emit(ui, InstanceContextAction::OpenMoveFace(info.id));
            }
            if ui.button("Cut / Split...").clicked() {
                emit(ui, InstanceContextAction::OpenSplit(info.id));
            }
            if ui.button("Shells to Parts").clicked() {
                emit(ui, InstanceContextAction::ShellsToParts(info.id));
            }
            ui.separator();
            if ui
                .add_enabled(
                    info.selected_count >= 2,
                    egui::Button::new("Merge Selected Parts"),
                )
                .clicked()
            {
                emit(ui, InstanceContextAction::MergeSelected);
            }
            if ui
                .add_enabled(info.selected_count >= 2, egui::Button::new("Boolean..."))
                .clicked()
            {
                emit(ui, InstanceContextAction::OpenBoolean);
            }
            ui.separator();
            if ui.button("Repair Mesh").clicked() {
                emit(ui, InstanceContextAction::RepairMesh(info.part_id));
            }
            if ui.button("Reduce Mesh...").clicked() {
                emit(ui, InstanceContextAction::OpenReduceMesh(info.id));
            }
            if ui.button("Show Mesh Errors").clicked() {
                emit(
                    ui,
                    InstanceContextAction::InspectErrors(info.part_id, Some(info.id)),
                );
            }
            if ui.button("Measure...").clicked() {
                emit(ui, InstanceContextAction::OpenMeasure(info.id));
            }
            if ui.button("Compare Meshes...").clicked() {
                emit(ui, InstanceContextAction::OpenCompare(info.id));
            }
        });

        show_submenu(ui, "Appearance & Group", |ui| {
            let trans_lbl = if info.transparent {
                "Opaque"
            } else {
                "Transparent (50%)"
            };
            if ui.button(trans_lbl).clicked() {
                emit(
                    ui,
                    InstanceContextAction::ToggleTransparent(info.id, !info.transparent),
                );
            }
            if let Some(choice) = show_color_submenu(ui) {
                emit(
                    ui,
                    match choice {
                        ColorMenuChoice::OpenPicker => InstanceContextAction::PickColor(info.id),
                        ColorMenuChoice::AssignUnique => {
                            InstanceContextAction::AssignUniqueColors(info.id)
                        }
                        ColorMenuChoice::Set(c) => InstanceContextAction::SetColor(info.id, c),
                    },
                );
            }
            ui.separator();
            if ui.button("Select All Instances").clicked() {
                emit(ui, InstanceContextAction::SelectAllInstances(info.part_id));
            }
            if ui.button("Invert Selection (Ctrl+I)").clicked() {
                emit(ui, InstanceContextAction::InvertSelection);
            }
            if ui.button("Group Selected").clicked() {
                emit(ui, InstanceContextAction::GroupSelected(info.id));
            }
            if info.in_group && ui.button("Ungroup").clicked() {
                emit(ui, InstanceContextAction::UngroupSelected(info.id));
            }
            if !groups.is_empty() {
                show_submenu(ui, "Assign to Group", |ui| {
                    for g in groups {
                        if ui.button(&g.name).clicked() {
                            emit(ui, InstanceContextAction::SetGroup(info.id, Some(g.id)));
                        }
                    }
                    if info.in_group && ui.button("None (Ungroup)").clicked() {
                        emit(ui, InstanceContextAction::SetGroup(info.id, None));
                    }
                });
                if ui.button("Remove Empty Groups").clicked() {
                    emit(ui, InstanceContextAction::RemoveEmptyGroups);
                }
            }
        });

        let caps = info.studio.capabilities();
        show_submenu(ui, "Prepare & Export", |ui| {
            if caps.sinterbox && ui.button("Create Sinterbox...").clicked() {
                emit(ui, InstanceContextAction::OpenSinterbox(info.id));
            }
            if caps.sprue_tree && ui.button("Create Sprue Tree...").clicked() {
                emit(ui, InstanceContextAction::OpenSprue(info.id));
            }
            if caps.amt_hanger && ui.button("AMT Blast Hanger...").clicked() {
                emit(ui, InstanceContextAction::OpenAmtHanger(info.id));
            }
            if caps.sinterbox || caps.sprue_tree || caps.amt_hanger {
                ui.separator();
            }
            let export_count = if info.is_selected {
                info.selected_count
            } else {
                1
            };
            if ui.button(export_part_menu_label(export_count)).clicked() {
                emit(ui, InstanceContextAction::ExportParts(info.id));
            }
            if ui.button("Cleaning Sheet (Selected)...").clicked() {
                emit(ui, InstanceContextAction::CleaningSheet(info.id));
            }
            if ui.button("Capture Detail Image...").clicked() {
                emit(ui, InstanceContextAction::CaptureDetailImage(info.part_id));
            }
        });

        ui.separator();

        if ui.button("Delete (Del)").clicked() {
            emit(ui, InstanceContextAction::Delete(info.id));
        }
    });
    action
}

impl NestCraftApp {
    fn remove_empty_groups(&mut self) {
        self.push_undo();
        let removed = self.job.remove_empty_groups();
        if removed > 0 {
            self.mark_dirty();
            self.status = format!("Removed {removed} empty group(s)");
        } else {
            self.undo_stack.pop();
            self.status = "No empty groups to remove".to_owned();
        }
    }

    pub(crate) fn ensure_part_thumbnails(&mut self, ctx: &egui::Context) {
        let mut generated = 0usize;
        for proto in &self.job.parts {
            if self.part_thumbs.contains_key(&proto.id) {
                continue;
            }
            let img = render_part_thumbnail(&proto.mesh);
            let tex = ctx.load_texture(
                format!("part_thumb_{}", proto.id.0),
                img,
                egui::TextureOptions::LINEAR,
            );
            self.part_thumbs.insert(proto.id, tex);
            generated += 1;
            if generated >= 16 {
                ctx.request_repaint();
                break;
            }
        }
    }

    pub(crate) fn ensure_manifold_reports(&mut self, ctx: &egui::Context) {
        let mut generated = 0usize;
        for idx in 0..self.job.parts.len() {
            let pid = self.job.parts[idx].id;
            if self.manifold_cache.contains_key(&pid) {
                continue;
            }
            let _ = self.manifold_report(pid);
            generated += 1;
            if generated >= 2 {
                ctx.request_repaint();
                break;
            }
        }
    }

    pub(crate) fn ensure_detail_thumbnails(&mut self, ctx: &egui::Context) {
        let mut generated = 0usize;
        for proto in &self.job.parts {
            for detail in &proto.detail_images {
                let key = (proto.id, detail.id);
                if self.detail_thumbs.contains_key(&key) {
                    continue;
                }
                if let Some(img) =
                    crate::ui_modals::detail_image::png_bytes_to_color_image(&detail.png_bytes)
                {
                    let tex = ctx.load_texture(
                        format!("detail_thumb_{}_{}", proto.id.0, detail.id),
                        img,
                        egui::TextureOptions::LINEAR,
                    );
                    self.detail_thumbs.insert(key, tex);
                    generated += 1;
                    if generated >= 8 {
                        ctx.request_repaint();
                        return;
                    }
                }
            }
        }
    }

    pub(crate) fn draw_parts_browser(&mut self, ui: &mut egui::Ui, ctx: &egui::Context, t: &Tokens) {
        // Pre-populate manifold reports (budgeted) and part thumbnails so the render pass reads them cleanly.
        self.ensure_manifold_reports(ctx);
        self.ensure_part_thumbnails(ctx);
        self.ensure_detail_thumbnails(ctx);

        let cache_id = egui::Id::unique("sls_parts_tree_cache");
        let mut cache = ctx.data_mut(|d| std::mem::take(d.get_temp_mut_or_default::<PartsPanelCache>(cache_id)));
        cache.sync(&self.job, &self.expanded_parts, &self.manifold_cache);

        crate::ui_bars::show_edge_panel(
            ui,
            Surface::Panel,
            "sls_parts_tree",
            Edge::Left,
            t.panel,
            |p, f| {
                (
                    p.default_size(300.0),
                    f.inner_margin(egui::Margin::symmetric(t.space_10 as i8, t.space_10 as i8)),
                )
            },
            |ui| {
                ui.label(
                    egui::RichText::new("Build Parts Browser")
                        .strong()
                        .size(t.font_heading)
                        .color(t.form_ink),
                );
                ui.add_space(t.space_4);
                ui.horizontal(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.new_group_name)
                            .desired_width(140.0)
                            .hint_text("New group name..."),
                    );
                    if button(ui, "+ Group", Button::Small)
                        .backing_on_hover_text("Create a project tree group (assigns selected part if any)")
                        .clicked()
                    {
                        let name = std::mem::take(&mut self.new_group_name);
                        if self.selected_set.is_empty() {
                            self.push_undo();
                            self.job.create_group(name);
                            self.status = "Created project group".to_owned();
                        } else {
                            self.group_selected_parts(name);
                        }
                    }
                    if cache.has_empty_groups
                        && button(ui, "Remove Empty Groups", Button::Small)
                            .backing_on_hover_text("Remove all empty project groups")
                            .clicked()
                    {
                        self.remove_empty_groups();
                    }
                });
                ui.add_space(t.space_4);
                ui.separator();
                ui.add_space(t.space_4);

                let mut actions: Vec<TreeAction> = Vec::new();
                let mut toggle_expand = None;
                let footer_h = solidcraft_ui_kit::catalog_footer_height(ui) + t.space_12;
                let avail_h = (ui.available_height() - footer_h).max(120.0);
                let details_h = if self.selected.is_some() {
                    (avail_h * 0.54).clamp(180.0, 420.0)
                } else {
                    76.0
                };
                let scroll_h = (avail_h - details_h - t.space_12).max(60.0);
                ui.spacing_mut().item_spacing.y = t.space_4;

                let scroll_to_id = self.scroll_tree_to_selection.take();
                let rc = TreeRenderCtx {
                    ctx,
                    t,
                    studio: self.active_studio,
                    selected_set: &self.selected_set,
                    part_thumbs: &self.part_thumbs,
                    detail_thumbs: &self.detail_thumbs,
                    groups: &self.job.groups,
                    scroll_to_id,
                };
                draw_parts_tree(ui, scroll_h, &cache, &rc, &mut actions, &mut toggle_expand);

                if let Some(pid) = toggle_expand
                    && !self.expanded_parts.remove(&pid)
                {
                    self.expanded_parts.insert(pid);
                }

                self.apply_tree_actions(ctx, actions, &cache.tree_order);

                ui.add_space(t.space_6);
                ui.separator();
                ui.add_space(t.space_6);
                egui::ScrollArea::vertical()
                    .id_salt("sls_part_details_scroll")
                    .max_height(details_h)
                    .show(ui, |ui| {
                        let unlocked = !self.is_nest3d_running();
                        ui.add_enabled_ui(unlocked, |ui| {
                            self.draw_selected_part_section(ui, t);
                        });
                    });
                ui.add_space(t.space_4);

                catalog_footer_with_tip(
                    ui,
                    &format!("{} instance(s) in chamber", self.job.instances.len()),
                    "Right-click an instance for actions; Shift+drag in viewport for Z.",
                );
            },
        );

        ctx.data_mut(|d| *d.get_temp_mut_or_default::<PartsPanelCache>(cache_id) = cache);
    }

    fn ensure_instance_selected(&mut self, id: InstanceId) {
        if !self.selected_set.contains(&id) {
            self.select_instance(Some(id));
        }
    }

    pub(crate) fn apply_instance_context_action(&mut self, action: InstanceContextAction) {
        match action {
            InstanceContextAction::OpenMove(id) => {
                self.ensure_instance_selected(id);
                self.open_move_dialog();
            }
            InstanceContextAction::OpenScale(id) => {
                self.ensure_instance_selected(id);
                self.open_scale_dialog();
            }
            InstanceContextAction::OpenDuplicate(id) => {
                self.ensure_instance_selected(id);
                self.open_duplicate_dialog();
            }
            InstanceContextAction::DropToFloor(id) => {
                self.push_undo();
                if self.selected_set.contains(&id) && self.selected_set.len() > 1 {
                    let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
                    if self.job.drop_instances_to_floor_as_group(&ids) {
                        self.mark_dirty();
                        self.status = "Dropped selection to Min Z".to_owned();
                    } else {
                        self.undo_stack.pop();
                    }
                } else if self.job.drop_instance_to_floor(id) {
                    self.mark_dirty();
                    self.status = format!("Dropped #{} to Z = 0", id.0);
                } else {
                    self.undo_stack.pop();
                }
            }
            InstanceContextAction::CenterXy(id) => {
                self.push_undo();
                if self.job.center_instance_xy(id) {
                    self.mark_dirty();
                    self.status = format!("Centered #{} in XY", id.0);
                } else {
                    self.undo_stack.pop();
                }
            }
            InstanceContextAction::PutAside(id) => {
                self.ensure_instance_selected(id);
                self.put_aside_selected();
            }
            InstanceContextAction::RotateZ90(id) => {
                self.ensure_instance_selected(id);
                self.rotate_selected_90(2);
            }
            InstanceContextAction::ToggleHidden(id, hidden) => {
                if self.selected_set.contains(&id) && self.selected_set.len() > 1 {
                    self.toggle_selected_hidden();
                } else {
                    self.push_undo();
                    if self.job.set_instance_hidden(id, hidden) {
                        self.mark_dirty();
                        self.status = if hidden {
                            format!("Hidden instance #{}", id.0)
                        } else {
                            format!("Shown instance #{}", id.0)
                        };
                    }
                }
            }
            InstanceContextAction::ToggleTransparent(id, transparent) => {
                if self.selected_set.contains(&id) && self.selected_set.len() > 1 {
                    self.toggle_selected_transparent();
                } else {
                    self.push_undo();
                    if self.job.set_instance_transparent(id, transparent) {
                        self.mark_dirty();
                        self.status = if transparent {
                            format!("Set instance #{} 50% transparent", id.0)
                        } else {
                            format!("Set instance #{} opaque", id.0)
                        };
                    }
                }
            }
            InstanceContextAction::ToggleLock(id, locked) => {
                if self.selected_set.contains(&id) && self.selected_set.len() > 1 {
                    self.toggle_selected_locked();
                } else {
                    self.push_undo();
                    if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == id) {
                        inst.locked = locked;
                    }
                }
            }
            InstanceContextAction::RenamePart(pid) => {
                self.open_rename_part_dialog(pid);
            }
            InstanceContextAction::ReplacePart(pid, iid) => {
                self.open_replace_part_dialog(pid, Some(iid));
            }
            InstanceContextAction::SetColor(id, color) => {
                self.ensure_instance_selected(id);
                self.set_selected_color(color);
            }
            InstanceContextAction::AssignUniqueColors(id) => {
                self.ensure_instance_selected(id);
                self.assign_unique_colors_to_selected();
            }
            InstanceContextAction::PickColor(id) => {
                self.ensure_instance_selected(id);
                self.open_color_picker();
            }
            InstanceContextAction::SelectAllInstances(pid) => {
                let ids: Vec<InstanceId> = self
                    .job
                    .instances
                    .iter()
                    .filter(|i| i.part_id == pid)
                    .map(|i| i.id)
                    .collect();
                let count = ids.len();
                self.select_instances(&ids);
                self.status = format!("Selected all {count} instance(s) of part");
            }
            InstanceContextAction::InvertSelection => {
                self.invert_selection();
            }
            InstanceContextAction::GroupSelected(id) => {
                self.ensure_instance_selected(id);
                self.group_selected_parts(String::new());
            }
            InstanceContextAction::UngroupSelected(id) => {
                self.ensure_instance_selected(id);
                self.ungroup_selected_parts();
            }
            InstanceContextAction::SetGroup(id, gid) => {
                self.push_undo();
                if self.selected_set.contains(&id) && self.selected_set.len() > 1 {
                    let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
                    for sel_id in ids {
                        let _ = self.job.set_instance_group(sel_id, gid);
                    }
                } else {
                    let _ = self.job.set_instance_group(id, gid);
                }
                self.mark_dirty();
            }
            InstanceContextAction::RemoveEmptyGroups => {
                self.remove_empty_groups();
            }
            InstanceContextAction::AlignFace(id) => {
                self.select_instance(Some(id));
                self.start_align_face_mode(id);
            }
            InstanceContextAction::MinBboxOrientation(id) => {
                self.ensure_instance_selected(id);
                self.orient_selected_to_min_bbox();
            }
            InstanceContextAction::ResetOrientation(id) => {
                self.ensure_instance_selected(id);
                self.reset_selected_orientation();
            }
            InstanceContextAction::OpenSplit(id) => {
                self.ensure_instance_selected(id);
                self.open_split_dialog();
            }
            InstanceContextAction::OpenEditMesh(id) => {
                self.ensure_instance_selected(id);
                self.open_edit_mesh_dialog();
            }
            InstanceContextAction::OpenMoveFace(id) => {
                self.ensure_instance_selected(id);
                self.open_move_face_dialog();
            }
            InstanceContextAction::OpenReduceMesh(id) => {
                self.ensure_instance_selected(id);
                self.open_reduce_mesh_dialog();
            }
            InstanceContextAction::OpenMeasure(id) => {
                self.ensure_instance_selected(id);
                self.open_measure_studio(None);
            }
            InstanceContextAction::OpenCompare(id) => {
                self.ensure_instance_selected(id);
                self.open_compare_studio();
            }
            InstanceContextAction::ShellsToParts(id) => {
                let ids = if self.selected_set.contains(&id) {
                    self.selected_set.iter().copied().collect()
                } else {
                    vec![id]
                };
                self.request_shells_to_parts(ids);
            }
            InstanceContextAction::RepairMesh(pid) => {
                self.push_undo();
                self.repair_part_mesh(pid);
            }
            InstanceContextAction::InspectErrors(pid, iid) => {
                self.open_error_inspection(pid, iid);
            }
            InstanceContextAction::MergeSelected => {
                self.request_merge_selected_parts();
            }
            InstanceContextAction::OpenBoolean => {
                self.open_boolean_dialog();
            }
            InstanceContextAction::OpenSinterbox(id) => {
                self.ensure_instance_selected(id);
                self.open_sinterbox_dialog();
            }
            InstanceContextAction::OpenSprue(id) => {
                self.ensure_instance_selected(id);
                self.open_sprue_studio();
            }
            InstanceContextAction::OpenAmtHanger(id) => {
                self.ensure_instance_selected(id);
                self.open_amt_hanger_dialog();
            }
            InstanceContextAction::ExportParts(id) => {
                self.ensure_instance_selected(id);
                self.export_stl.selected_only = true;
                self.export_stl.open = true;
            }
            InstanceContextAction::CleaningSheet(id) => {
                self.ensure_instance_selected(id);
                self.open_cleaning_sheet_dialog(true);
            }
            InstanceContextAction::CaptureDetailImage(pid) => {
                self.start_detail_image_capture(pid, false);
            }
            InstanceContextAction::Delete(id) => {
                if self.selected_set.contains(&id) {
                    self.delete_selected();
                } else {
                    self.push_undo();
                    if self.job.remove_instance(id) {
                        self.euler_edit.remove(&id);
                        self.purge_unused_part_caches();
                        self.mark_dirty();
                        self.status = format!("Deleted instance #{}", id.0);
                    }
                }
            }
        }
    }

    fn apply_tree_actions(
        &mut self,
        ctx: &egui::Context,
        actions: Vec<TreeAction>,
        tree_order: &[InstanceId],
    ) {
        for action in actions {
            match action {
                TreeAction::Select(id) => self.select_instance(Some(id)),
                TreeAction::ToggleSelect(id) => self.toggle_select_instance(id),
                TreeAction::SelectRange(id) => self.select_tree_range(tree_order, id),
                TreeAction::ToggleInstanceHidden(id, hidden) => {
                    self.push_undo();
                    if self.job.set_instance_hidden(id, hidden) {
                        self.mark_dirty();
                        self.status = if hidden {
                            format!("Hidden instance #{}", id.0)
                        } else {
                            format!("Shown instance #{}", id.0)
                        };
                    }
                }
                TreeAction::Instance(ctx_action) => {
                    self.apply_instance_context_action(ctx_action);
                }
                TreeAction::ToggleGroupHidden(gid, hidden) => {
                    self.push_undo();
                    if self.job.set_group_hidden(gid, hidden) {
                        self.mark_dirty();
                    }
                }
                TreeAction::DeleteGroup(gid) => {
                    self.push_undo();
                    if self.job.remove_group(gid) {
                        self.mark_dirty();
                        self.status = "Removed project group".to_owned();
                    }
                }
                TreeAction::RemoveEmptyGroups => {
                    self.remove_empty_groups();
                }
                TreeAction::SplitShells(pid) => {
                    self.push_undo();
                    self.split_part_shells(pid);
                }
                TreeAction::ReplacePart(pid) => {
                    self.open_replace_part_dialog(pid, None);
                }
                TreeAction::OpenSinterboxGroup(gid) => {
                    self.select_group_instances(gid);
                    self.open_sinterbox_dialog();
                }
                TreeAction::CleaningSheetGroup(gid) => {
                    self.select_group_instances(gid);
                    self.open_cleaning_sheet_dialog(true);
                }
                TreeAction::SelectGroup(gid) => {
                    self.select_group_instances(gid);
                }
                TreeAction::TogglePartHidden(pid, hidden) => {
                    let ids: Vec<InstanceId> = self
                        .job
                        .instances
                        .iter()
                        .filter(|i| i.part_id == pid && i.group_id.is_none())
                        .map(|i| i.id)
                        .collect();
                    if !ids.is_empty() {
                        self.push_undo();
                        let mut changed = 0usize;
                        for id in ids {
                            if self.job.set_instance_hidden(id, hidden) {
                                changed += 1;
                            }
                        }
                        if changed > 0 {
                            self.mark_dirty();
                            self.status = if hidden {
                                format!("Hidden {changed} instance(s)")
                            } else {
                                format!("Shown {changed} instance(s)")
                            };
                        } else {
                            self.undo_stack.pop();
                        }
                    }
                }
                TreeAction::TogglePartLocked(pid, locked) => {
                    let mut changed = 0usize;
                    let any_change = self
                        .job
                        .instances
                        .iter()
                        .any(|i| i.part_id == pid && i.group_id.is_none() && i.locked != locked);
                    if any_change {
                        self.push_undo();
                        for inst in &mut self.job.instances {
                            if inst.part_id == pid && inst.group_id.is_none() && inst.locked != locked
                            {
                                inst.locked = locked;
                                changed += 1;
                            }
                        }
                        self.mark_dirty();
                        self.status = if locked {
                            format!("Locked {changed} instance(s)")
                        } else {
                            format!("Unlocked {changed} instance(s)")
                        };
                    }
                }
                TreeAction::DeletePartInstances(pid) => {
                    let ids: Vec<InstanceId> = self
                        .job
                        .instances
                        .iter()
                        .filter(|i| i.part_id == pid && i.group_id.is_none())
                        .map(|i| i.id)
                        .collect();
                    if !ids.is_empty() {
                        self.push_undo();
                        let mut removed = 0usize;
                        for id in ids {
                            if self.job.remove_instance(id) {
                                self.euler_edit.remove(&id);
                                self.selected_set.remove(&id);
                                if self.selected == Some(id) {
                                    self.selected = None;
                                }
                                removed += 1;
                            }
                        }
                        if self.selected.is_none() {
                            self.selected = self.selected_set.iter().copied().next();
                        }
                        if removed > 0 {
                            self.purge_unused_part_caches();
                            self.mark_dirty();
                            self.status = format!("Deleted {removed} instance(s)");
                        } else {
                            self.undo_stack.pop();
                        }
                    }
                }
                TreeAction::EditDetailImage(pid, did) => {
                    self.open_edit_detail_image_modal(ctx, pid, did, false);
                }
                TreeAction::DeleteDetailImage(pid, did) => {
                    self.push_undo();
                    if self.job.remove_part_detail_image(pid, did) {
                        self.detail_thumbs.remove(&(pid, did));
                        self.mark_dirty();
                        if self.report_preview.is_some() {
                            self.regenerate_report_preview();
                        }
                        self.status = format!("Deleted detail image #{did} from part #{}", pid.0);
                    } else {
                        self.undo_stack.pop();
                    }
                }
            }
        }
    }
}
