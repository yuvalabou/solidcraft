//! Flat cached parts-tree model, virtualized rendering, and unified context menu.

use std::collections::{HashMap, HashSet};
use std::hash::{Hash, Hasher};

use super::{
    InstanceContextAction, InstanceContextMenuInfo, draw_shared_instance_context_menu,
    hash_no_build_zone,
};
use nestcraft_core::manifold::ManifoldReport;
use nestcraft_core::model::{BuildJob, GroupId, InstanceId, PartGroup, PartId, PartInstance};
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Surface};
use solidcraft_ui_kit::{StatusTone, status_line};

const TREE_THUMB_SIZE: f32 = 28.0;

pub(super) enum TreeAction {
    Select(InstanceId),
    ToggleSelect(InstanceId),
    SelectRange(InstanceId),
    ToggleInstanceHidden(InstanceId, bool),
    Instance(InstanceContextAction),
    ToggleGroupHidden(GroupId, bool),
    DeleteGroup(GroupId),
    RemoveEmptyGroups,
    SplitShells(PartId),
    ReplacePart(PartId),
    TogglePartHidden(PartId, bool),
    TogglePartLocked(PartId, bool),
    DeletePartInstances(PartId),
    OpenSinterboxGroup(GroupId),
    CleaningSheetGroup(GroupId),
    SelectGroup(GroupId),
    EditDetailImage(PartId, u32),
    DeleteDetailImage(PartId, u32),
}

#[derive(Clone)]
pub(super) struct CachedInstanceRow {
    pub id: InstanceId,
    pub part_id: PartId,
    pub group_id: Option<GroupId>,
    pub label: String,
    pub color: Option<[u8; 3]>,
    pub hidden: bool,
    pub visible: bool,
    pub transparent: bool,
    pub locked: bool,
    pub above_floor: bool,
    pub in_nbz: bool,
    pub group_hidden: bool,
    pub non_manifold: bool,
    pub tooltip: Option<String>,
}

impl CachedInstanceRow {
    #[allow(clippy::too_many_arguments)]
    fn build(
        job: &BuildJob,
        inst: &PartInstance,
        base_label: String,
        group_hidden: bool,
        non_manifold: bool,
        verbose_tags: bool,
        show_non_manifold_tag: bool,
        tooltip: Option<String>,
    ) -> Self {
        let above_floor = job.is_instance_above_floor(inst.id);
        let in_nbz = job.is_instance_in_no_build_zone(inst.id);
        let visible = job.is_instance_visible(inst);
        let mut label = base_label;
        if inst.hidden {
            label.push_str(if verbose_tags { " [HIDDEN]" } else { " [H]" });
        }
        if inst.transparent {
            label.push_str(" [50%]");
        }
        if inst.locked {
            label.push_str(if verbose_tags { " [LOCK]" } else { " [L]" });
        }
        if !above_floor {
            label.push_str(" [Z<0]");
        }
        if in_nbz {
            label.push_str(" [NBZ]");
        }
        if show_non_manifold_tag && non_manifold {
            label.push_str(" [!]");
        }
        Self {
            id: inst.id,
            part_id: inst.part_id,
            group_id: inst.group_id,
            label,
            color: inst.color,
            hidden: inst.hidden,
            visible,
            transparent: inst.transparent,
            locked: inst.locked,
            above_floor,
            in_nbz,
            group_hidden,
            non_manifold,
            tooltip,
        }
    }
}

#[derive(Clone)]
pub(super) enum TreeRow {
    GroupHeader {
        group_id: GroupId,
        name: String,
        count: usize,
        hidden: bool,
    },
    GroupEmptyHint,
    GroupMember(CachedInstanceRow),
    Separator,
    SinglePart(CachedInstanceRow),
    ProtoHeader {
        part_id: PartId,
        name: String,
        count: usize,
        expanded: bool,
        all_hidden: bool,
        all_locked: bool,
        non_manifold: bool,
        multi_shell: bool,
        tooltip: String,
    },
    ProtoInstance(CachedInstanceRow),
    DetailImage {
        part_id: PartId,
        detail_id: u32,
        note: String,
    },
}

#[derive(Clone, Default)]
pub(super) struct PartsPanelCache {
    pub fingerprint: u64,
    pub rows: Vec<TreeRow>,
    pub tree_order: Vec<InstanceId>,
    pub has_empty_groups: bool,
}

impl PartsPanelCache {
    pub fn sync(
        &mut self,
        job: &BuildJob,
        expanded_parts: &HashSet<PartId>,
        manifold_cache: &HashMap<PartId, ManifoldReport>,
    ) {
        let fp = compute_tree_fingerprint(job, expanded_parts, manifold_cache);
        if fp == self.fingerprint && (!self.rows.is_empty() || (job.parts.is_empty() && job.groups.is_empty())) {
            return;
        }
        self.fingerprint = fp;
        self.rebuild(job, expanded_parts, manifold_cache);
    }

    fn rebuild(
        &mut self,
        job: &BuildJob,
        expanded_parts: &HashSet<PartId>,
        manifold_cache: &HashMap<PartId, ManifoldReport>,
    ) {
        self.rows.clear();
        self.tree_order.clear();

        let mut group_buckets: HashMap<GroupId, Vec<&PartInstance>> = HashMap::with_capacity(job.groups.len());
        let mut ungrouped_by_part: HashMap<PartId, Vec<&PartInstance>> = HashMap::with_capacity(job.parts.len());

        for inst in &job.instances {
            if let Some(gid) = inst.group_id {
                group_buckets.entry(gid).or_default().push(inst);
            } else {
                ungrouped_by_part.entry(inst.part_id).or_default().push(inst);
            }
        }

        self.has_empty_groups = job
            .groups
            .iter()
            .any(|g| group_buckets.get(&g.id).is_none_or(Vec::is_empty));

        if !job.groups.is_empty() {
            for group in &job.groups {
                let members = group_buckets.get(&group.id).map(Vec::as_slice).unwrap_or(&[]);
                self.rows.push(TreeRow::GroupHeader {
                    group_id: group.id,
                    name: group.name.clone(),
                    count: members.len(),
                    hidden: group.hidden,
                });
                if members.is_empty() {
                    self.rows.push(TreeRow::GroupEmptyHint);
                } else {
                    for &inst in members {
                        self.tree_order.push(inst.id);
                        let part_name = job.part(inst.part_id).map(|p| p.name.as_str()).unwrap_or("Part");
                        let non_manifold = manifold_cache
                            .get(&inst.part_id)
                            .is_some_and(|r| !r.is_watertight_manifold());
                        self.rows.push(TreeRow::GroupMember(CachedInstanceRow::build(
                            job,
                            inst,
                            format!("#{} {part_name}", inst.id.0),
                            group.hidden,
                            non_manifold,
                            true,
                            true,
                            None,
                        )));
                    }
                }
            }
            self.rows.push(TreeRow::Separator);
        }

        for proto in &job.parts {
            let instances = ungrouped_by_part.get(&proto.id).map(Vec::as_slice).unwrap_or(&[]);
            if instances.is_empty() {
                continue;
            }
            let count = instances.len();
            let [dx, dy, dz] = proto.mesh.dimensions();
            let tris = proto.mesh.indices.len();
            let vol_cm3 = proto.mesh.volume_mm3 / 1000.0;
            let report_info = manifold_cache.get(&proto.id).map(|report| {
                let ok = report.is_watertight_manifold();
                let line = if ok {
                    format!("Watertight ({} shell)", report.shell_count)
                } else {
                    format!(
                        "{} open · {} flipped · {} shells",
                        report.boundary_edge_count, report.flipped_edge_count, report.shell_count
                    )
                };
                (ok, report.shell_count > 1, line)
            });
            let tooltip = match &report_info {
                Some((_, _, summary)) => format!(
                    "{}\n{tris} tris · {dx:.1}×{dy:.1}×{dz:.1} mm · {vol_cm3:.2} cm³\n{summary}",
                    proto.name
                ),
                None => format!(
                    "{}\n{tris} tris · {dx:.1}×{dy:.1}×{dz:.1} mm · {vol_cm3:.2} cm³",
                    proto.name
                ),
            };
            let non_manifold = report_info.as_ref().is_some_and(|(ok, _, _)| !ok);
            let multi_shell = report_info.as_ref().is_some_and(|(_, ms, _)| *ms);

            if count == 1 {
                let inst = instances[0];
                self.tree_order.push(inst.id);
                self.rows.push(TreeRow::SinglePart(CachedInstanceRow::build(
                    job,
                    inst,
                    format!("#{} {}", inst.id.0, proto.name),
                    false,
                    non_manifold,
                    false,
                    true,
                    Some(tooltip),
                )));
                for d in &proto.detail_images {
                    self.rows.push(TreeRow::DetailImage {
                        part_id: proto.id,
                        detail_id: d.id,
                        note: d.note.clone(),
                    });
                }
                continue;
            }

            let expanded = expanded_parts.contains(&proto.id);
            let all_hidden = instances.iter().all(|i| i.hidden);
            let all_locked = instances.iter().all(|i| i.locked);
            self.rows.push(TreeRow::ProtoHeader {
                part_id: proto.id,
                name: proto.name.clone(),
                count,
                expanded,
                all_hidden,
                all_locked,
                non_manifold,
                multi_shell,
                tooltip,
            });

            if expanded {
                for &inst in instances {
                    self.tree_order.push(inst.id);
                    let pos = inst.translation();
                    self.rows.push(TreeRow::ProtoInstance(CachedInstanceRow::build(
                        job,
                        inst,
                        format!("#{} ({:.0}, {:.0}, {:.0})", inst.id.0, pos[0], pos[1], pos[2]),
                        false,
                        non_manifold,
                        false,
                        false,
                        None,
                    )));
                }
                for d in &proto.detail_images {
                    self.rows.push(TreeRow::DetailImage {
                        part_id: proto.id,
                        detail_id: d.id,
                        note: d.note.clone(),
                    });
                }
            }
        }
    }
}

fn compute_tree_fingerprint(
    job: &BuildJob,
    expanded_parts: &HashSet<PartId>,
    manifold_cache: &HashMap<PartId, ManifoldReport>,
) -> u64 {
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    job.groups.len().hash(&mut hasher);
    for g in &job.groups {
        g.id.0.hash(&mut hasher);
        g.name.hash(&mut hasher);
        g.hidden.hash(&mut hasher);
    }

    job.parts.len().hash(&mut hasher);
    for p in &job.parts {
        p.id.0.hash(&mut hasher);
        p.name.hash(&mut hasher);
        std::sync::Arc::as_ptr(&p.mesh).hash(&mut hasher);
        p.mesh.indices.len().hash(&mut hasher);
        p.mesh.volume_mm3.to_bits().hash(&mut hasher);
        expanded_parts.contains(&p.id).hash(&mut hasher);
        p.detail_images.len().hash(&mut hasher);
        for d in &p.detail_images {
            d.id.hash(&mut hasher);
            d.note.hash(&mut hasher);
            std::sync::Arc::as_ptr(&d.png_bytes).hash(&mut hasher);
        }
        if let Some(r) = manifold_cache.get(&p.id) {
            true.hash(&mut hasher);
            r.is_watertight_manifold().hash(&mut hasher);
            r.shell_count.hash(&mut hasher);
            r.boundary_edge_count.hash(&mut hasher);
            r.non_manifold_edge_count.hash(&mut hasher);
            r.flipped_edge_count.hash(&mut hasher);
            r.degenerate_triangle_count.hash(&mut hasher);
        } else {
            false.hash(&mut hasher);
        }
    }

    job.instances.len().hash(&mut hasher);
    for inst in &job.instances {
        inst.id.0.hash(&mut hasher);
        inst.part_id.0.hash(&mut hasher);
        inst.group_id.map(|g| g.0).hash(&mut hasher);
        inst.hidden.hash(&mut hasher);
        inst.transparent.hash(&mut hasher);
        inst.locked.hash(&mut hasher);
        inst.color.hash(&mut hasher);
        for v in inst.translation() {
            v.to_bits().hash(&mut hasher);
        }
        for v in inst.euler_deg() {
            v.to_bits().hash(&mut hasher);
        }
    }

    hash_no_build_zone(job, &mut hasher);
    hasher.finish()
}

pub(super) struct TreeRenderCtx<'a> {
    pub ctx: &'a egui::Context,
    pub t: &'a Tokens,
    pub studio: nestcraft_core::studio::ProcessStudio,
    pub selected_set: &'a HashSet<InstanceId>,
    pub part_thumbs: &'a HashMap<PartId, egui::TextureHandle>,
    pub detail_thumbs: &'a HashMap<(PartId, u32), egui::TextureHandle>,
    pub groups: &'a [PartGroup],
    pub scroll_to_id: Option<InstanceId>,
}

pub(super) fn draw_parts_tree(
    ui: &mut egui::Ui,
    scroll_h: f32,
    cache: &PartsPanelCache,
    rc: &TreeRenderCtx<'_>,
    actions: &mut Vec<TreeAction>,
    toggle_expand: &mut Option<PartId>,
) {
    if cache.rows.is_empty() {
        egui::ScrollArea::vertical()
            .id_salt("sls_parts_tree_scroll")
            .max_height(scroll_h)
            .show(ui, |ui| {
                status_line(
                    ui,
                    "No parts loaded yet. Import an STL/3MF/STEP/XT or add from the Library.",
                    StatusTone::Dim,
                );
            });
        return;
    }

    let row_height = ui.spacing().interact_size.y.max(TREE_THUMB_SIZE + 2.0);
    let mut scroll_area = egui::ScrollArea::vertical()
        .id_salt("sls_parts_tree_scroll")
        .max_height(scroll_h);
    if let Some(target_id) = rc.scroll_to_id
        && let Some(row_idx) = cache.rows.iter().position(|row| {
            matches!(
                row,
                TreeRow::GroupMember(r) | TreeRow::SinglePart(r) | TreeRow::ProtoInstance(r)
                    if r.id == target_id
            )
        })
    {
        let row_stride = row_height + ui.spacing().item_spacing.y;
        let target_y = (row_idx as f32) * row_stride;
        let offset = (target_y - (scroll_h - row_height) * 0.5).max(0.0);
        scroll_area = scroll_area.vertical_scroll_offset(offset);
    }
    scroll_area.show_rows(ui, row_height, cache.rows.len(), |ui, row_range| {
            let Some(visible_rows) = cache.rows.get(row_range) else {
                return;
            };
            for row in visible_rows {
                match row {
                    TreeRow::GroupHeader {
                        group_id,
                        name,
                        count,
                        hidden,
                    } => {
                        let label_resp = ui
                            .horizontal(|ui| {
                                let vis_label = if *hidden { "○" } else { "●" };
                                if ui
                                    .small_button(vis_label)
                                    .backing_on_hover_text(if *hidden { "Show group" } else { "Hide group" })
                                    .clicked()
                                {
                                    actions.push(TreeAction::ToggleGroupHidden(*group_id, !*hidden));
                                }
                                ui.add(
                                    egui::Label::new(
                                        egui::RichText::new(format!("{name} ({count})"))
                                            .strong()
                                            .color(if *hidden { rc.t.form_dim } else { rc.t.form_ink }),
                                    )
                                    .sense(egui::Sense::click()),
                                )
                            })
                            .inner;
                        Container::new(rc.ctx, Surface::Popup)
                            .context_menu(&label_resp)
                            .show(|ui| {
                                if ui.button("Select Group").clicked() {
                                    actions.push(TreeAction::SelectGroup(*group_id));
                                    ui.close();
                                }
                                if rc.studio.capabilities().sinterbox
                                    && ui
                                        .add_enabled(*count > 0, egui::Button::new("Create Sinterbox for Group..."))
                                        .clicked()
                                {
                                    actions.push(TreeAction::OpenSinterboxGroup(*group_id));
                                    ui.close();
                                }
                                if ui
                                    .add_enabled(*count > 0, egui::Button::new("Cleaning Sheet for Group..."))
                                    .clicked()
                                {
                                    actions.push(TreeAction::CleaningSheetGroup(*group_id));
                                    ui.close();
                                }
                                ui.separator();
                                if ui.button(if *hidden { "Show Group" } else { "Hide Group" }).clicked() {
                                    actions.push(TreeAction::ToggleGroupHidden(*group_id, !*hidden));
                                    ui.close();
                                }
                                if ui.button("Ungroup & Delete").clicked() {
                                    actions.push(TreeAction::DeleteGroup(*group_id));
                                    ui.close();
                                }
                                if ui.button("Remove Empty Groups").clicked() {
                                    actions.push(TreeAction::RemoveEmptyGroups);
                                    ui.close();
                                }
                            });
                    }
                    TreeRow::GroupEmptyHint => {
                        ui.horizontal(|ui| {
                            ui.add_space(ui.spacing().indent);
                            status_line(ui, "Empty group (right-click a part to assign)", StatusTone::Dim);
                        });
                    }
                    TreeRow::GroupMember(inst) => {
                        let is_sel = rc.selected_set.contains(&inst.id);
                        let rich = instance_label_text(inst, rc.t, false);
                        let resp = ui
                            .horizontal(|ui| {
                                ui.add_space(ui.spacing().indent);
                                let lbl = ui.selectable_label(is_sel, rich);
                                if inst.non_manifold {
                                    draw_manifold_buttons(ui, inst.part_id, Some(inst.id), actions);
                                }
                                lbl
                            })
                            .inner;
                        if rc.scroll_to_id == Some(inst.id) {
                            resp.scroll_to_me(Some(egui::Align::Center));
                        }
                        handle_instance_click(&resp, ui, inst.id, actions);
                        draw_instance_context_menu(&resp, rc, inst, is_sel, actions);
                    }
                    TreeRow::Separator => {
                        ui.separator();
                    }
                    TreeRow::SinglePart(inst) => {
                        let is_sel = rc.selected_set.contains(&inst.id);
                        let rich = instance_label_text(inst, rc.t, true);
                        let thumb_tint = if let Some([r, g, b]) = inst.color {
                            egui::Color32::from_rgb(r, g, b)
                        } else if !inst.visible {
                            rc.t.form_dim
                        } else {
                            let [r, g, b] = crate::viewport::DEFAULT_PART_RGB;
                            egui::Color32::from_rgb(r, g, b)
                        };
                        let mut resp = ui
                            .horizontal(|ui| {
                                if ui
                                    .small_button(if inst.hidden { "○" } else { "●" })
                                    .backing_on_hover_text(if inst.hidden { "Show" } else { "Hide" })
                                    .clicked()
                                {
                                    actions.push(TreeAction::ToggleInstanceHidden(inst.id, !inst.hidden));
                                }
                                let thumb_resp = rc.part_thumbs.get(&inst.part_id).map(|tex| {
                                    ui.add(
                                        egui::Image::new(tex)
                                            .fit_to_exact_size(egui::vec2(TREE_THUMB_SIZE, TREE_THUMB_SIZE))
                                            .tint(thumb_tint)
                                            .sense(egui::Sense::click()),
                                    )
                                });
                                let lbl = ui.selectable_label(is_sel, rich);
                                if inst.non_manifold {
                                    draw_manifold_buttons(ui, inst.part_id, Some(inst.id), actions);
                                }
                                match thumb_resp {
                                    Some(tr) => lbl.union(tr),
                                    None => lbl,
                                }
                            })
                            .inner;
                        if let Some(tip) = &inst.tooltip {
                            resp = resp.backing_on_hover_text(tip);
                        }
                        if rc.scroll_to_id == Some(inst.id) {
                            resp.scroll_to_me(Some(egui::Align::Center));
                        }
                        handle_instance_click(&resp, ui, inst.id, actions);
                        draw_instance_context_menu(&resp, rc, inst, is_sel, actions);
                    }
                    TreeRow::ProtoHeader {
                        part_id,
                        name,
                        count,
                        expanded,
                        all_hidden,
                        all_locked,
                        non_manifold,
                        multi_shell,
                        tooltip,
                    } => {
                        let header_resp = ui
                            .horizontal(|ui| {
                                let arrow = if *expanded { "▾" } else { "▸" };
                                if ui.small_button(arrow).clicked() {
                                    *toggle_expand = Some(*part_id);
                                }
                                let thumb_resp = rc.part_thumbs.get(part_id).map(|tex| {
                                    ui.add(
                                        egui::Image::new(tex)
                                            .fit_to_exact_size(egui::vec2(TREE_THUMB_SIZE, TREE_THUMB_SIZE))
                                            .tint(rc.t.form_ink)
                                            .sense(egui::Sense::click()),
                                    )
                                });
                                let title = format!("{name} (×{count})");
                                let mut text = egui::RichText::new(title).strong().size(rc.t.font_small);
                                if *non_manifold {
                                    text = text.color(rc.t.form_error);
                                } else {
                                    text = text.color(rc.t.form_ink);
                                }
                                let title_resp = ui.selectable_label(false, text).backing_on_hover_text(tooltip);
                                let combined = match thumb_resp {
                                    Some(tr) => title_resp.union(tr),
                                    None => title_resp,
                                };
                                if combined.clicked() {
                                    *toggle_expand = Some(*part_id);
                                }
                                if *multi_shell
                                    && ui
                                        .small_button("Split")
                                        .backing_on_hover_text("Split shells into parts")
                                        .clicked()
                                {
                                    actions.push(TreeAction::SplitShells(*part_id));
                                }
                                if *non_manifold {
                                    draw_manifold_buttons(ui, *part_id, None, actions);
                                }
                                combined
                            })
                            .inner;
                        Container::new(rc.ctx, Surface::Popup)
                            .context_menu(&header_resp)
                            .show(|ui| {
                                if ui.button(if *expanded { "Collapse" } else { "Expand" }).clicked() {
                                    *toggle_expand = Some(*part_id);
                                    ui.close();
                                }
                                if ui.button("Select All Instances").clicked() {
                                    actions.push(TreeAction::Instance(
                                        InstanceContextAction::SelectAllInstances(*part_id),
                                    ));
                                    ui.close();
                                }
                                if ui.button("Rename Part...").clicked() {
                                    actions.push(TreeAction::Instance(
                                        InstanceContextAction::RenamePart(*part_id),
                                    ));
                                    ui.close();
                                }
                                if ui.button("Replace Part...").clicked() {
                                    actions.push(TreeAction::ReplacePart(*part_id));
                                    ui.close();
                                }
                                if ui.button("Capture Detail Image...").clicked() {
                                    actions.push(TreeAction::Instance(
                                        InstanceContextAction::CaptureDetailImage(*part_id),
                                    ));
                                    ui.close();
                                }
                                ui.separator();
                                if ui
                                    .button(if *all_hidden { "Show All" } else { "Hide All" })
                                    .clicked()
                                {
                                    actions.push(TreeAction::TogglePartHidden(*part_id, !*all_hidden));
                                    ui.close();
                                }
                                if ui
                                    .button(if *all_locked { "Unlock All" } else { "Lock All" })
                                    .clicked()
                                {
                                    actions.push(TreeAction::TogglePartLocked(*part_id, !*all_locked));
                                    ui.close();
                                }
                                ui.separator();
                                if *multi_shell
                                    && ui.button("Split Shells into Parts").clicked()
                                {
                                    actions.push(TreeAction::SplitShells(*part_id));
                                    ui.close();
                                }
                                if ui.button("Repair Mesh").clicked() {
                                    actions.push(TreeAction::Instance(
                                        InstanceContextAction::RepairMesh(*part_id),
                                    ));
                                    ui.close();
                                }
                                if ui.button("Show Mesh Errors").clicked() {
                                    actions.push(TreeAction::Instance(
                                        InstanceContextAction::InspectErrors(*part_id, None),
                                    ));
                                    ui.close();
                                }
                                ui.separator();
                                if ui.button(format!("Delete All Instances (×{count})")).clicked() {
                                    actions.push(TreeAction::DeletePartInstances(*part_id));
                                    ui.close();
                                }
                            });
                    }
                    TreeRow::ProtoInstance(inst) => {
                        let is_sel = rc.selected_set.contains(&inst.id);
                        let rich = instance_label_text(inst, rc.t, true);
                        let resp = ui
                            .horizontal(|ui| {
                                ui.add_space(ui.spacing().indent);
                                if ui
                                    .small_button(if inst.hidden { "○" } else { "●" })
                                    .backing_on_hover_text(if inst.hidden { "Show" } else { "Hide" })
                                    .clicked()
                                {
                                    actions.push(TreeAction::ToggleInstanceHidden(inst.id, !inst.hidden));
                                }
                                ui.selectable_label(is_sel, rich)
                            })
                            .inner;
                        if rc.scroll_to_id == Some(inst.id) {
                            resp.scroll_to_me(Some(egui::Align::Center));
                        }
                        handle_instance_click(&resp, ui, inst.id, actions);
                        draw_instance_context_menu(&resp, rc, inst, is_sel, actions);
                    }
                    TreeRow::DetailImage {
                        part_id,
                        detail_id,
                        note,
                    } => {
                        let snippet: String = note.trim().chars().take(26).collect();
                        let label = if snippet.is_empty() {
                            format!("Detail #{detail_id}")
                        } else if note.trim().chars().count() > 26 {
                            format!("Detail #{detail_id}: {snippet}...")
                        } else {
                            format!("Detail #{detail_id}: {snippet}")
                        };
                        let resp = ui
                            .horizontal(|ui| {
                                ui.add_space(ui.spacing().indent);
                                let thumb_resp = rc.detail_thumbs.get(&(*part_id, *detail_id)).map(|tex| {
                                    ui.add(
                                        egui::Image::new(tex)
                                            .fit_to_exact_size(egui::vec2(TREE_THUMB_SIZE - 4.0, TREE_THUMB_SIZE - 4.0))
                                            .sense(egui::Sense::click()),
                                    )
                                });
                                let lbl = ui.selectable_label(
                                    false,
                                    egui::RichText::new(label)
                                        .size(rc.t.font_small)
                                        .color(rc.t.accent),
                                );
                                match thumb_resp {
                                    Some(tr) => lbl.union(tr),
                                    None => lbl,
                                }
                            })
                            .inner;
                        let resp = if note.trim().is_empty() {
                            resp.backing_on_hover_text("Click to view/annotate detail image")
                        } else {
                            resp.backing_on_hover_text(note.trim())
                        };
                        if resp.clicked() {
                            actions.push(TreeAction::EditDetailImage(*part_id, *detail_id));
                        }
                        Container::new(rc.ctx, Surface::Popup)
                            .context_menu(&resp)
                            .show(|ui| {
                                if ui.button("View / Edit Note...").clicked() {
                                    actions.push(TreeAction::EditDetailImage(*part_id, *detail_id));
                                    ui.close();
                                }
                                if ui.button("Delete Detail Image").clicked() {
                                    actions.push(TreeAction::DeleteDetailImage(*part_id, *detail_id));
                                    ui.close();
                                }
                            });
                    }
                }
            }
        });
}

fn handle_instance_click(
    resp: &egui::Response,
    ui: &egui::Ui,
    id: InstanceId,
    actions: &mut Vec<TreeAction>,
) {
    if resp.clicked() {
        let mods = ui.input(|i| i.modifiers);
        if mods.shift {
            actions.push(TreeAction::SelectRange(id));
        } else if mods.command {
            actions.push(TreeAction::ToggleSelect(id));
        } else {
            actions.push(TreeAction::Select(id));
        }
    }
}

fn instance_label_text(inst: &CachedInstanceRow, t: &Tokens, small: bool) -> egui::RichText {
    let mut text = egui::RichText::new(&inst.label);
    if small {
        text = text.size(t.font_small);
    }
    if !inst.above_floor || inst.in_nbz {
        text.color(t.form_error)
    } else if !inst.visible || inst.hidden || inst.group_hidden {
        text.color(t.form_dim)
    } else {
        text
    }
}

fn draw_manifold_buttons(
    ui: &mut egui::Ui,
    part_id: PartId,
    instance_id: Option<InstanceId>,
    actions: &mut Vec<TreeAction>,
) {
    if ui
        .small_button("Fix")
        .backing_on_hover_text("Auto-repair mesh (weld, fix winding, fill holes)")
        .clicked()
    {
        actions.push(TreeAction::Instance(InstanceContextAction::RepairMesh(part_id)));
    }
    if ui
        .small_button("Errors")
        .backing_on_hover_text("Isolate part and highlight mesh errors in 3D")
        .clicked()
    {
        actions.push(TreeAction::Instance(InstanceContextAction::InspectErrors(
            part_id,
            instance_id,
        )));
    }
}

fn draw_instance_context_menu(
    resp: &egui::Response,
    rc: &TreeRenderCtx<'_>,
    inst: &CachedInstanceRow,
    is_sel: bool,
    actions: &mut Vec<TreeAction>,
) {
    let info = InstanceContextMenuInfo {
        studio: rc.studio,
        id: inst.id,
        part_id: inst.part_id,
        hidden: inst.hidden,
        transparent: inst.transparent,
        locked: inst.locked,
        in_group: inst.group_id.is_some(),
        is_selected: is_sel,
        selected_count: rc.selected_set.len(),
    };
    if let Some(action) = draw_shared_instance_context_menu(rc.ctx, resp, info, rc.groups) {
        actions.push(TreeAction::Instance(action));
    }
}
