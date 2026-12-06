//! Left sidebar: Build Parts Browser and Selected Part configuration.

pub(crate) mod inspector;
mod tree;

use crate::app::{NestCraftApp, render_part_thumbnail};
use nestcraft_core::model::InstanceId;
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Edge, Surface};
use solidcraft_ui_kit::{Button, button, catalog_footer_with_tip, scope};
use tree::{PartsPanelCache, TreeAction, TreeRenderCtx, draw_parts_tree};

impl NestCraftApp {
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

    pub(crate) fn draw_parts_browser(&mut self, ui: &mut egui::Ui, ctx: &egui::Context, t: &Tokens) {
        // Pre-populate manifold reports (budgeted) and tiny 20x20 thumbnails so the render pass reads them cleanly.
        self.ensure_manifold_reports(ctx);
        self.ensure_part_thumbnails(ctx);

        let cache_id = egui::Id::unique("sls_parts_tree_cache");
        let mut cache = ctx.data_mut(|d| std::mem::take(d.get_temp_mut_or_default::<PartsPanelCache>(cache_id)));
        cache.sync(&self.job, &self.expanded_parts, &self.manifold_cache);

        let side_c = Container::new(ctx, Surface::Panel);
        let left_panel = side_c.edge("sls_parts_tree", Edge::Left).default_size(300.0);
        let left_frame = side_c
            .edge_frame(t.panel)
            .inner_margin(egui::Margin::symmetric(t.space_10 as i8, t.space_10 as i8));
        side_c.show_edge(ui, left_panel, left_frame, |ui| {
            scope(ui, |ui| {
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
                        && button(ui, "Clean", Button::Small)
                            .backing_on_hover_text("Remove empty groups")
                            .clicked()
                    {
                        self.push_undo();
                        let removed = self.job.remove_empty_groups();
                        self.status = format!("Removed {removed} empty group(s)");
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

                let rc = TreeRenderCtx {
                    ctx,
                    t,
                    selected_set: &self.selected_set,
                    part_thumbs: &self.part_thumbs,
                    groups: &self.job.groups,
                };
                draw_parts_tree(ui, scroll_h, &cache, &rc, &mut actions, &mut toggle_expand);

                if let Some(pid) = toggle_expand
                    && !self.expanded_parts.remove(&pid)
                {
                    self.expanded_parts.insert(pid);
                }

                self.apply_tree_actions(actions, &cache.tree_order);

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
            });
        });

        ctx.data_mut(|d| *d.get_temp_mut_or_default::<PartsPanelCache>(cache_id) = cache);
    }

    fn apply_tree_actions(&mut self, actions: Vec<TreeAction>, tree_order: &[InstanceId]) {
        for action in actions {
            if !matches!(
                action,
                TreeAction::Select(_)
                    | TreeAction::ToggleSelect(_)
                    | TreeAction::SelectRange(_)
                    | TreeAction::ExportParts(_)
                    | TreeAction::SetColor(_, _)
                    | TreeAction::PickColor(_)
                    | TreeAction::ShellsToParts(_)
                    | TreeAction::InspectErrors(_, _)
                    | TreeAction::AlignFace(_)
                    | TreeAction::OpenScale(_)
                    | TreeAction::OpenSinterbox(_)
                    | TreeAction::OpenSinterboxGroup(_)
                    | TreeAction::CleaningSheet(_)
                    | TreeAction::CleaningSheetGroup(_)
                    | TreeAction::SelectGroup(_)
                    | TreeAction::MergeSelected
                    | TreeAction::GroupSelected(_)
                    | TreeAction::UngroupSelected(_)
                    | TreeAction::PutAside(_)
            ) {
                self.push_undo();
            }
            match action {
                TreeAction::Select(id) => self.select_instance(Some(id)),
                TreeAction::ToggleSelect(id) => self.toggle_select_instance(id),
                TreeAction::SelectRange(id) => self.select_tree_range(tree_order, id),
                TreeAction::ToggleInstanceHidden(id, hidden) => {
                    if self.job.set_instance_hidden(id, hidden) {
                        self.mark_dirty();
                        self.status = if hidden {
                            format!("Hidden instance #{}", id.0)
                        } else {
                            format!("Shown instance #{}", id.0)
                        };
                    }
                }
                TreeAction::ToggleInstanceTransparent(id, transparent) => {
                    if self.job.set_instance_transparent(id, transparent) {
                        self.mark_dirty();
                        self.status = if transparent {
                            format!("Set instance #{} 50% transparent", id.0)
                        } else {
                            format!("Set instance #{} opaque", id.0)
                        };
                    }
                }
                TreeAction::ToggleInstanceLock(id, locked) => {
                    if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == id) {
                        inst.locked = locked;
                    }
                }
                TreeAction::SetColor(id, color) => {
                    if !self.selected_set.contains(&id) {
                        self.select_instance(Some(id));
                    }
                    self.set_selected_color(color);
                }
                TreeAction::PickColor(id) => {
                    if !self.selected_set.contains(&id) {
                        self.select_instance(Some(id));
                    }
                    self.open_color_picker();
                }
                TreeAction::Duplicate(id) => {
                    if self.selected_set.contains(&id) && self.selected_set.len() > 1 {
                        let mut sel_ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
                        sel_ids.sort_by_key(|inst_id| inst_id.0);
                        let gap = [self.job.clearance_mm; 3];
                        if let Ok(ids) = self.job.duplicate_instances_grid(&sel_ids, [2, 1, 1], gap, None) {
                            if !ids.is_empty() {
                                self.selected_set = ids.iter().copied().collect();
                                self.selected = ids.last().copied();
                                self.selection_anchor = self.selected;
                                for &new_id in &ids {
                                    if let Some(inst) = self.job.instances.iter().find(|i| i.id == new_id) {
                                        self.euler_edit.insert(new_id, inst.euler_deg());
                                    }
                                }
                            }
                            self.mark_dirty();
                            self.status = format!("Duplicated {} instance(s)", ids.len());
                        }
                    } else if let Ok(ids) = self.job.duplicate_instance(id, 1) {
                        self.select_instance(ids.last().copied());
                        self.mark_dirty();
                        self.status = format!("Duplicated #{}", id.0);
                    }
                }
                TreeAction::DropToFloor(id) => {
                    if self.job.drop_instance_to_floor(id) {
                        self.mark_dirty();
                        self.status = format!("Dropped #{} to Z = 0", id.0);
                    }
                }
                TreeAction::CenterXy(id) => {
                    if self.job.center_instance_xy(id) {
                        self.mark_dirty();
                        self.status = format!("Centered #{} in XY", id.0);
                    }
                }
                TreeAction::PutAside(id) => {
                    if !self.selected_set.contains(&id) {
                        self.select_instance(Some(id));
                    }
                    self.put_aside_selected();
                }
                TreeAction::ExportParts(id) => {
                    if !self.selected_set.contains(&id) {
                        self.select_instance(Some(id));
                    }
                    self.export_stl_selected_only = true;
                    self.export_stl_dialog_open = true;
                }
                TreeAction::DeleteInstance(id) => {
                    if self.job.remove_instance(id) {
                        self.euler_edit.remove(&id);
                        self.selected_set.remove(&id);
                        if self.selected == Some(id) {
                            self.selected = self.selected_set.iter().copied().next();
                        }
                        self.purge_unused_part_caches();
                        self.mark_dirty();
                        self.status = format!("Deleted instance #{}", id.0);
                    }
                }
                TreeAction::SetInstanceGroup(id, gid) => {
                    let _ = self.job.set_instance_group(id, gid);
                    self.mark_dirty();
                }
                TreeAction::GroupSelected(id) => {
                    if !self.selected_set.contains(&id) {
                        self.select_instance(Some(id));
                    }
                    self.group_selected_parts(String::new());
                }
                TreeAction::UngroupSelected(id) => {
                    if !self.selected_set.contains(&id) {
                        self.select_instance(Some(id));
                    }
                    self.ungroup_selected_parts();
                }
                TreeAction::ToggleGroupHidden(gid, hidden) => {
                    if self.job.set_group_hidden(gid, hidden) {
                        self.mark_dirty();
                    }
                }
                TreeAction::DeleteGroup(gid) => {
                    if self.job.remove_group(gid) {
                        self.mark_dirty();
                        self.status = "Removed project group".to_owned();
                    }
                }
                TreeAction::RemoveEmptyGroups => {
                    let removed = self.job.remove_empty_groups();
                    if removed > 0 {
                        self.status = format!("Removed {removed} empty group(s)");
                    } else {
                        self.undo_stack.pop();
                    }
                }
                TreeAction::SplitShells(pid) => {
                    self.split_part_shells(pid);
                }
                TreeAction::RepairMesh(pid) => {
                    self.repair_part_mesh(pid);
                }
                TreeAction::InspectErrors(pid, iid) => {
                    self.open_error_inspection(pid, iid);
                }
                TreeAction::ShellsToParts(id) => {
                    let ids = if self.selected_set.contains(&id) {
                        self.selected_set.iter().copied().collect()
                    } else {
                        vec![id]
                    };
                    self.request_shells_to_parts(ids);
                }
                TreeAction::AlignFace(id) => {
                    self.select_instance(Some(id));
                    self.start_align_face_mode(id);
                }
                TreeAction::OpenScale(id) => {
                    if !self.selected_set.contains(&id) {
                        self.select_instance(Some(id));
                    }
                    self.open_scale_dialog();
                }
                TreeAction::OpenSinterbox(id) => {
                    if !self.selected_set.contains(&id) {
                        self.select_instance(Some(id));
                    }
                    self.open_sinterbox_dialog();
                }
                TreeAction::OpenSinterboxGroup(gid) => {
                    self.select_group_instances(gid);
                    self.open_sinterbox_dialog();
                }
                TreeAction::CleaningSheet(id) => {
                    if !self.selected_set.contains(&id) {
                        self.select_instance(Some(id));
                    }
                    self.open_cleaning_sheet_dialog(true);
                }
                TreeAction::CleaningSheetGroup(gid) => {
                    self.select_group_instances(gid);
                    self.open_cleaning_sheet_dialog(true);
                }
                TreeAction::SelectGroup(gid) => {
                    self.select_group_instances(gid);
                }
                TreeAction::MergeSelected => {
                    self.request_merge_selected_parts();
                }
                TreeAction::OpenBoolean => {
                    self.open_boolean_dialog();
                }
                TreeAction::OpenSplit(id) => {
                    if !self.selected_set.contains(&id) {
                        self.select_instance(Some(id));
                    }
                    self.open_split_dialog();
                }
            }
        }
    }
}
