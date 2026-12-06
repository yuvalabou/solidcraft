//! Flat cached parts-tree model, virtualized rendering, and unified context menu.

use std::collections::{HashMap, HashSet};
use std::hash::{Hash, Hasher};

use crate::app::{ColorMenuChoice, export_part_menu_label, show_color_submenu, show_submenu};
use nestcraft_core::manifold::ManifoldReport;
use nestcraft_core::model::{BuildJob, GroupId, InstanceId, PartGroup, PartId, PartInstance};
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Surface};
use solidcraft_ui_kit::{StatusTone, icon_label_button, status_line};

pub(super) enum TreeAction {
    Select(InstanceId),
    ToggleSelect(InstanceId),
    SelectRange(InstanceId),
    ToggleInstanceHidden(InstanceId, bool),
    ToggleInstanceTransparent(InstanceId, bool),
    ToggleInstanceLock(InstanceId, bool),
    SetColor(InstanceId, Option<[u8; 3]>),
    PickColor(InstanceId),
    Duplicate(InstanceId),
    DropToFloor(InstanceId),
    CenterXy(InstanceId),
    PutAside(InstanceId),
    ExportParts(InstanceId),
    DeleteInstance(InstanceId),
    SetInstanceGroup(InstanceId, Option<GroupId>),
    GroupSelected(InstanceId),
    UngroupSelected(InstanceId),
    ToggleGroupHidden(GroupId, bool),
    DeleteGroup(GroupId),
    RemoveEmptyGroups,
    SplitShells(PartId),
    RepairMesh(PartId),
    InspectErrors(PartId, Option<InstanceId>),
    ShellsToParts(InstanceId),
    AlignFace(InstanceId),
    OpenScale(InstanceId),
    OpenSinterbox(InstanceId),
    OpenSinterboxGroup(GroupId),
    CleaningSheet(InstanceId),
    CleaningSheetGroup(GroupId),
    SelectGroup(GroupId),
    MergeSelected,
    OpenBoolean,
    OpenSplit(InstanceId),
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
        non_manifold: bool,
        multi_shell: bool,
        tooltip: String,
    },
    ProtoInstance(CachedInstanceRow),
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
                        let above_floor = job.is_instance_above_floor(inst.id);
                        let in_nbz = job.is_instance_in_no_build_zone(inst.id);
                        let visible = job.is_instance_visible(inst);
                        let non_manifold = manifold_cache
                            .get(&inst.part_id)
                            .is_some_and(|r| !r.is_watertight_manifold());
                        let mut tag = String::new();
                        if inst.hidden {
                            tag.push_str(" [HIDDEN]");
                        }
                        if inst.transparent {
                            tag.push_str(" [50%]");
                        }
                        if inst.locked {
                            tag.push_str(" [LOCK]");
                        }
                        if !above_floor {
                            tag.push_str(" [Z<0]");
                        }
                        if in_nbz {
                            tag.push_str(" [NBZ]");
                        }
                        if non_manifold {
                            tag.push_str(" [!]");
                        }
                        let label = format!("#{} {part_name}{tag}", inst.id.0);
                        self.rows.push(TreeRow::GroupMember(CachedInstanceRow {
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
                            group_hidden: group.hidden,
                            non_manifold,
                            tooltip: None,
                        }));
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
                let above_floor = job.is_instance_above_floor(inst.id);
                let in_nbz = job.is_instance_in_no_build_zone(inst.id);
                let visible = job.is_instance_visible(inst);
                let mut tag = String::new();
                if inst.hidden {
                    tag.push_str(" [H]");
                }
                if inst.transparent {
                    tag.push_str(" [50%]");
                }
                if inst.locked {
                    tag.push_str(" [L]");
                }
                if !above_floor {
                    tag.push_str(" [Z<0]");
                }
                if in_nbz {
                    tag.push_str(" [NBZ]");
                }
                if non_manifold {
                    tag.push_str(" [!]");
                }
                let label = format!("#{} {}{tag}", inst.id.0, proto.name);
                self.rows.push(TreeRow::SinglePart(CachedInstanceRow {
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
                    group_hidden: false,
                    non_manifold,
                    tooltip: Some(tooltip),
                }));
                continue;
            }

            let expanded = expanded_parts.contains(&proto.id);
            self.rows.push(TreeRow::ProtoHeader {
                part_id: proto.id,
                name: proto.name.clone(),
                count,
                expanded,
                non_manifold,
                multi_shell,
                tooltip,
            });

            if expanded {
                for &inst in instances {
                    self.tree_order.push(inst.id);
                    let above_floor = job.is_instance_above_floor(inst.id);
                    let in_nbz = job.is_instance_in_no_build_zone(inst.id);
                    let visible = job.is_instance_visible(inst);
                    let pos = inst.translation();
                    let mut tag = String::new();
                    if inst.hidden {
                        tag.push_str(" [H]");
                    }
                    if inst.transparent {
                        tag.push_str(" [50%]");
                    }
                    if inst.locked {
                        tag.push_str(" [L]");
                    }
                    if !above_floor {
                        tag.push_str(" [Z<0]");
                    }
                    if in_nbz {
                        tag.push_str(" [NBZ]");
                    }
                    let label = format!("#{} ({:.0}, {:.0}, {:.0}){tag}", inst.id.0, pos[0], pos[1], pos[2]);
                    self.rows.push(TreeRow::ProtoInstance(CachedInstanceRow {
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
                        group_hidden: false,
                        non_manifold,
                        tooltip: None,
                    }));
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
        p.mesh.indices.len().hash(&mut hasher);
        p.mesh.volume_mm3.to_bits().hash(&mut hasher);
        expanded_parts.contains(&p.id).hash(&mut hasher);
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

    if let Some(zone) = &job.no_build_zone {
        true.hash(&mut hasher);
        zone.enabled.hash(&mut hasher);
        zone.clearance_mm.to_bits().hash(&mut hasher);
        for v in zone.position {
            v.to_bits().hash(&mut hasher);
        }
        for v in zone.rotation_deg {
            v.to_bits().hash(&mut hasher);
        }
        zone.mesh.indices.len().hash(&mut hasher);
        zone.mesh.volume_mm3.to_bits().hash(&mut hasher);
    } else {
        false.hash(&mut hasher);
    }
    hasher.finish()
}

pub(super) struct TreeRenderCtx<'a> {
    pub ctx: &'a egui::Context,
    pub t: &'a Tokens,
    pub selected_set: &'a HashSet<InstanceId>,
    pub part_thumbs: &'a HashMap<PartId, egui::TextureHandle>,
    pub groups: &'a [PartGroup],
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
                    "No parts loaded yet. Import an STL/3MF or add from the Library.",
                    StatusTone::Dim,
                );
            });
        return;
    }

    let row_height = ui.spacing().interact_size.y.max(20.0);
    egui::ScrollArea::vertical()
        .id_salt("sls_parts_tree_scroll")
        .max_height(scroll_h)
        .show_rows(ui, row_height, cache.rows.len(), |ui, row_range| {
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
                        let header_resp = ui.horizontal(|ui| {
                            let vis_label = if *hidden { "○" } else { "●" };
                            if ui
                                .small_button(vis_label)
                                .backing_on_hover_text(if *hidden { "Show group" } else { "Hide group" })
                                .clicked()
                            {
                                actions.push(TreeAction::ToggleGroupHidden(*group_id, !*hidden));
                            }
                            ui.label(
                                egui::RichText::new(format!("{name} ({count})"))
                                    .strong()
                                    .color(if *hidden { rc.t.form_dim } else { rc.t.form_ink }),
                            );
                        });
                        Container::new(rc.ctx, Surface::Popup)
                            .context_menu(&header_resp.response)
                            .show(|ui| {
                                if ui.button("Select Group").clicked() {
                                    actions.push(TreeAction::SelectGroup(*group_id));
                                    ui.close();
                                }
                                if icon_label_button(
                                    ui,
                                    "Create Sinterbox for Group...",
                                    "sls_sinterbox",
                                    *count > 0,
                                    false,
                                )
                                .clicked()
                                {
                                    actions.push(TreeAction::OpenSinterboxGroup(*group_id));
                                    ui.close();
                                }
                                if icon_label_button(
                                    ui,
                                    "Cleaning Sheet for Group...",
                                    "sls_cleaning_sheet",
                                    *count > 0,
                                    false,
                                )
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
                        let rich = if !inst.above_floor || inst.in_nbz {
                            egui::RichText::new(&inst.label).color(rc.t.form_error)
                        } else if inst.hidden || inst.group_hidden {
                            egui::RichText::new(&inst.label).color(rc.t.form_dim)
                        } else {
                            egui::RichText::new(&inst.label)
                        };
                        let resp = ui
                            .horizontal(|ui| {
                                ui.add_space(ui.spacing().indent);
                                let lbl = ui.selectable_label(is_sel, rich);
                                if inst.non_manifold {
                                    if ui
                                        .small_button("Fix")
                                        .backing_on_hover_text("Auto-repair mesh (weld, fix winding, fill holes)")
                                        .clicked()
                                    {
                                        actions.push(TreeAction::RepairMesh(inst.part_id));
                                    }
                                    if ui
                                        .small_button("Errors")
                                        .backing_on_hover_text("Isolate part and highlight mesh errors in 3D")
                                        .clicked()
                                    {
                                        actions.push(TreeAction::InspectErrors(inst.part_id, Some(inst.id)));
                                    }
                                }
                                lbl
                            })
                            .inner;
                        handle_instance_click(&resp, ui, inst.id, actions);
                        draw_instance_context_menu(&resp, rc, inst, is_sel, actions);
                    }
                    TreeRow::Separator => {
                        ui.separator();
                    }
                    TreeRow::SinglePart(inst) => {
                        let is_sel = rc.selected_set.contains(&inst.id);
                        let rich = if !inst.above_floor || inst.in_nbz {
                            egui::RichText::new(&inst.label)
                                .size(rc.t.font_small)
                                .color(rc.t.form_error)
                        } else if !inst.visible {
                            egui::RichText::new(&inst.label)
                                .size(rc.t.font_small)
                                .color(rc.t.form_dim)
                        } else {
                            egui::RichText::new(&inst.label).size(rc.t.font_small)
                        };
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
                                if let Some(tex) = rc.part_thumbs.get(&inst.part_id) {
                                    ui.add(
                                        egui::Image::new(tex)
                                            .fit_to_exact_size(egui::vec2(18.0, 18.0))
                                            .tint(thumb_tint),
                                    );
                                }
                                let lbl = ui.selectable_label(is_sel, rich);
                                if inst.non_manifold {
                                    if ui
                                        .small_button("Fix")
                                        .backing_on_hover_text("Auto-repair mesh (weld, fix winding, fill holes)")
                                        .clicked()
                                    {
                                        actions.push(TreeAction::RepairMesh(inst.part_id));
                                    }
                                    if ui
                                        .small_button("Errors")
                                        .backing_on_hover_text("Isolate part and highlight mesh errors in 3D")
                                        .clicked()
                                    {
                                        actions.push(TreeAction::InspectErrors(inst.part_id, Some(inst.id)));
                                    }
                                }
                                lbl
                            })
                            .inner;
                        if let Some(tip) = &inst.tooltip {
                            resp = resp.backing_on_hover_text(tip);
                        }
                        handle_instance_click(&resp, ui, inst.id, actions);
                        draw_instance_context_menu(&resp, rc, inst, is_sel, actions);
                    }
                    TreeRow::ProtoHeader {
                        part_id,
                        name,
                        count,
                        expanded,
                        non_manifold,
                        multi_shell,
                        tooltip,
                    } => {
                        ui.horizontal(|ui| {
                            let arrow = if *expanded { "▾" } else { "▸" };
                            if ui.small_button(arrow).clicked() {
                                *toggle_expand = Some(*part_id);
                            }
                            if let Some(tex) = rc.part_thumbs.get(part_id) {
                                ui.add(
                                    egui::Image::new(tex)
                                        .fit_to_exact_size(egui::vec2(18.0, 18.0))
                                        .tint(rc.t.form_ink),
                                );
                            }
                            let title = format!("{name} (×{count})");
                            let mut text = egui::RichText::new(title).strong().size(rc.t.font_small);
                            if *non_manifold {
                                text = text.color(rc.t.form_error);
                            } else {
                                text = text.color(rc.t.form_ink);
                            }
                            if ui.selectable_label(false, text).backing_on_hover_text(tooltip).clicked() {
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
                                if ui
                                    .small_button("Fix")
                                    .backing_on_hover_text("Auto-repair mesh (weld, fix winding, fill holes)")
                                    .clicked()
                                {
                                    actions.push(TreeAction::RepairMesh(*part_id));
                                }
                                if ui
                                    .small_button("Errors")
                                    .backing_on_hover_text("Isolate part and highlight mesh errors in 3D")
                                    .clicked()
                                {
                                    actions.push(TreeAction::InspectErrors(*part_id, None));
                                }
                            }
                        });
                    }
                    TreeRow::ProtoInstance(inst) => {
                        let is_sel = rc.selected_set.contains(&inst.id);
                        let rich = if !inst.above_floor || inst.in_nbz {
                            egui::RichText::new(&inst.label)
                                .size(rc.t.font_small)
                                .color(rc.t.form_error)
                        } else if !inst.visible {
                            egui::RichText::new(&inst.label)
                                .size(rc.t.font_small)
                                .color(rc.t.form_dim)
                        } else {
                            egui::RichText::new(&inst.label).size(rc.t.font_small)
                        };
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
                        handle_instance_click(&resp, ui, inst.id, actions);
                        draw_instance_context_menu(&resp, rc, inst, is_sel, actions);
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

fn draw_instance_context_menu(
    resp: &egui::Response,
    rc: &TreeRenderCtx<'_>,
    inst: &CachedInstanceRow,
    is_sel: bool,
    actions: &mut Vec<TreeAction>,
) {
    Container::new(rc.ctx, Surface::Popup).context_menu(resp).show(|ui| {
        if ui.button("Duplicate").clicked() {
            actions.push(TreeAction::Duplicate(inst.id));
            ui.close();
        }
        if ui.button("Drop to Z = 0").clicked() {
            actions.push(TreeAction::DropToFloor(inst.id));
            ui.close();
        }
        if ui.button("Center XY").clicked() {
            actions.push(TreeAction::CenterXy(inst.id));
            ui.close();
        }
        if ui.button("Put Aside").clicked() {
            actions.push(TreeAction::PutAside(inst.id));
            ui.close();
        }
        ui.separator();
        if ui.button(if inst.hidden { "Show" } else { "Hide" }).clicked() {
            actions.push(TreeAction::ToggleInstanceHidden(inst.id, !inst.hidden));
            ui.close();
        }
        if ui
            .button(if inst.transparent {
                "Opaque"
            } else {
                "Transparent (50%)"
            })
            .clicked()
        {
            actions.push(TreeAction::ToggleInstanceTransparent(inst.id, !inst.transparent));
            ui.close();
        }
        if ui.button(if inst.locked { "Unlock" } else { "Lock" }).clicked() {
            actions.push(TreeAction::ToggleInstanceLock(inst.id, !inst.locked));
            ui.close();
        }
        if let Some(choice) = show_color_submenu(ui) {
            match choice {
                ColorMenuChoice::OpenPicker => {
                    actions.push(TreeAction::PickColor(inst.id));
                }
                ColorMenuChoice::Set(c) => {
                    actions.push(TreeAction::SetColor(inst.id, c));
                }
            }
        }
        if ui.button("Group Selected").clicked() {
            actions.push(TreeAction::GroupSelected(inst.id));
            ui.close();
        }
        if inst.group_id.is_some() && ui.button("Ungroup").clicked() {
            actions.push(TreeAction::UngroupSelected(inst.id));
            ui.close();
        }
        if !rc.groups.is_empty() {
            show_submenu(ui, "Assign to Group", |ui| {
                for g in rc.groups {
                    if ui.button(&g.name).clicked() {
                        actions.push(TreeAction::SetInstanceGroup(inst.id, Some(g.id)));
                        ui.close();
                    }
                }
                if inst.group_id.is_some() && ui.button("None (Ungroup)").clicked() {
                    actions.push(TreeAction::SetInstanceGroup(inst.id, None));
                    ui.close();
                }
            });
        }
        ui.separator();
        if icon_label_button(ui, "Align Face to Z", "sls_orient_lock", true, false).clicked() {
            actions.push(TreeAction::AlignFace(inst.id));
            ui.close();
        }
        if ui.button("Scale... (Ctrl+S)").clicked() {
            actions.push(TreeAction::OpenScale(inst.id));
            ui.close();
        }
        if ui.button("Shells to Parts").clicked() {
            actions.push(TreeAction::ShellsToParts(inst.id));
            ui.close();
        }
        if ui.button("Repair Mesh").clicked() {
            actions.push(TreeAction::RepairMesh(inst.part_id));
            ui.close();
        }
        if ui.button("Show Mesh Errors").clicked() {
            actions.push(TreeAction::InspectErrors(inst.part_id, Some(inst.id)));
            ui.close();
        }
        if ui
            .add_enabled(
                rc.selected_set.len() >= 2,
                egui::Button::new("Merge Selected Parts"),
            )
            .clicked()
        {
            actions.push(TreeAction::MergeSelected);
            ui.close();
        }
        if ui
            .add_enabled(
                rc.selected_set.len() >= 2,
                egui::Button::new("Boolean..."),
            )
            .clicked()
        {
            actions.push(TreeAction::OpenBoolean);
            ui.close();
        }
        if icon_label_button(ui, "Cut / Split...", "resize", true, false).clicked() {
            actions.push(TreeAction::OpenSplit(inst.id));
            ui.close();
        }
        if icon_label_button(ui, "Create Sinterbox...", "sls_sinterbox", true, false).clicked() {
            actions.push(TreeAction::OpenSinterbox(inst.id));
            ui.close();
        }
        let export_count = if is_sel { rc.selected_set.len() } else { 1 };
        if ui.button(export_part_menu_label(export_count)).clicked() {
            actions.push(TreeAction::ExportParts(inst.id));
            ui.close();
        }
        if icon_label_button(ui, "Cleaning Sheet (Selected)...", "sls_cleaning_sheet", true, false).clicked() {
            actions.push(TreeAction::CleaningSheet(inst.id));
            ui.close();
        }
        if ui.button("Delete").clicked() {
            actions.push(TreeAction::DeleteInstance(inst.id));
            ui.close();
        }
    });
}
