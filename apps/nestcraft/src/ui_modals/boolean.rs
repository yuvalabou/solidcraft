//! Floating live-viewport Mesh Boolean Operations modal (Union, Subtract, Intersect)
//! with multi-part support, Target (A) / Tool (B) viewport color highlights, Swap A ↔ B,
//! AABB overlap diagnostics, and non-blocking background execution.

use std::collections::HashMap;
use std::sync::atomic::Ordering;

use nestcraft_core::boolean::{BooleanOp, BooleanOptions, mesh_boolean_multi};
use nestcraft_core::model::{Aabb, InstanceId, TriMesh};
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Surface};
use solidcraft_ui_kit::{
    Button, Segments, StatusTone, button, checkbox_row, row, segmented, status_line,
};

use crate::app::{CalcOutcome, NestCraftApp};

/// Viewport RGBA highlight for Target (A) while the Boolean dialog is open.
pub(crate) const TARGET_ROLE_RGBA: [u8; 4] = [52, 178, 228, 235];
/// Viewport RGBA highlight for Tool(s) (B) while the Boolean dialog is open.
pub(crate) const TOOL_ROLE_RGBA: [u8; 4] = [240, 120, 56, 235];

#[derive(Debug, Clone)]
pub(crate) struct BooleanUiState {
    pub(crate) open: bool,
    pub(crate) op: BooleanOp,
    pub(crate) target_id: Option<InstanceId>,
    pub(crate) tool_ids: Vec<InstanceId>,
    pub(crate) keep_originals: bool,
    pub(crate) auto_repair: bool,
    pub(crate) last_error: Option<String>,
}

impl Default for BooleanUiState {
    fn default() -> Self {
        Self {
            open: false,
            op: BooleanOp::Difference,
            target_id: None,
            tool_ids: Vec::new(),
            keep_originals: false,
            auto_repair: true,
            last_error: None,
        }
    }
}

impl BooleanUiState {
    /// Swap Target (A) and Tool (B) when exactly one tool is assigned.
    pub(crate) fn swap_target_and_tool(&mut self) -> bool {
        if let (Some(target), Some(&tool)) = (self.target_id, self.tool_ids.first())
            && self.tool_ids.len() == 1
        {
            self.target_id = Some(tool);
            self.tool_ids[0] = target;
            self.last_error = None;
            return true;
        }
        false
    }
}

impl NestCraftApp {
    /// Open the floating Boolean Operations modal, pre-populating Target (A) and Tool(s) (B)
    /// from the current selection when possible.
    pub(crate) fn open_boolean_dialog(&mut self) {
        self.boolean_ui.last_error = None;

        // Gather ordered selected instance IDs (primary selection first).
        let mut ordered_sel: Vec<InstanceId> = Vec::new();
        if let Some(primary) = self.selected
            && self.job.instance(primary).is_some()
        {
            ordered_sel.push(primary);
        }
        for inst in &self.job.instances {
            if self.selected_set.contains(&inst.id) && !ordered_sel.contains(&inst.id) {
                ordered_sel.push(inst.id);
            }
        }

        if ordered_sel.len() >= 2 {
            self.boolean_ui.target_id = Some(ordered_sel[0]);
            self.boolean_ui.tool_ids = ordered_sel[1..].to_vec();
        } else if ordered_sel.len() == 1 {
            let target = ordered_sel[0];
            self.boolean_ui.target_id = Some(target);
            self.boolean_ui.tool_ids.clear();
            if let Some(other) = self.find_best_boolean_partner(target) {
                self.boolean_ui.tool_ids.push(other);
            }
        } else {
            let visible: Vec<InstanceId> = self
                .job
                .instances
                .iter()
                .filter(|i| self.job.is_instance_visible(i))
                .map(|i| i.id)
                .collect();
            self.boolean_ui.target_id = visible.first().copied();
            self.boolean_ui.tool_ids = visible.get(1).copied().into_iter().collect();
        }

        self.boolean_ui.open = true;
        self.sync_boolean_role_colors();
    }

    fn find_best_boolean_partner(&self, target_id: InstanceId) -> Option<InstanceId> {
        let target_aabb = self.instance_world_aabb(target_id)?;
        let mut best_overlap: Option<InstanceId> = None;
        let mut fallback: Option<InstanceId> = None;
        for inst in &self.job.instances {
            if inst.id == target_id || !self.job.is_instance_visible(inst) {
                continue;
            }
            if fallback.is_none() {
                fallback = Some(inst.id);
            }
            if let Some(wb) = self.instance_world_aabb(inst.id)
                && aabb_overlaps(target_aabb, wb)
            {
                best_overlap = Some(inst.id);
                break;
            }
        }
        best_overlap.or(fallback)
    }

    fn instance_world_aabb(&self, id: InstanceId) -> Option<Aabb> {
        let inst = self.job.instance(id)?;
        let proto = self.job.part(inst.part_id)?;
        Some(inst.mesh_world_bounds(&proto.mesh))
    }

    fn instance_display_label(&self, id: InstanceId) -> String {
        if let Some(inst) = self.job.instance(id)
            && let Some(proto) = self.job.part(inst.part_id)
        {
            return format!("#{} {}", id.0, proto.name);
        }
        format!("#{}", id.0)
    }

    /// Keep `scene_cache.boolean_role_colors` synchronized with the Boolean dialog state.
    pub(crate) fn sync_boolean_role_colors(&mut self) {
        let next = if self.boolean_ui.open {
            let mut map = HashMap::new();
            if let Some(tid) = self.boolean_ui.target_id {
                map.insert(tid, TARGET_ROLE_RGBA);
            }
            for &tool_id in &self.boolean_ui.tool_ids {
                map.insert(tool_id, TOOL_ROLE_RGBA);
            }
            if map.is_empty() { None } else { Some(map) }
        } else {
            None
        };
        if self.scene_cache.boolean_role_colors != next {
            self.scene_cache.boolean_role_colors = next;
            self.scene_dirty = true;
        }
    }

    /// Draw the floating Boolean Operations modal over the live 3D viewport.
    pub(crate) fn draw_boolean_modal(&mut self, ctx: &egui::Context) {
        if !self.boolean_ui.open {
            if self.scene_cache.boolean_role_colors.is_some() {
                self.sync_boolean_role_colors();
            }
            return;
        }

        // Prune stale IDs if instances were deleted while modal was open.
        if let Some(tid) = self.boolean_ui.target_id
            && self.job.instance(tid).is_none()
        {
            self.boolean_ui.target_id = None;
        }
        let target_opt = self.boolean_ui.target_id;
        self.boolean_ui
            .tool_ids
            .retain(|&id| self.job.instance(id).is_some() && Some(id) != target_opt);

        let all_instances: Vec<(InstanceId, String)> = self
            .job
            .instances
            .iter()
            .map(|inst| {
                let name = self
                    .job
                    .part(inst.part_id)
                    .map(|p| p.name.as_str())
                    .unwrap_or("Part");
                (inst.id, format!("#{} {name}", inst.id.0))
            })
            .collect();

        let mut open = self.boolean_ui.open;
        let mut trigger_apply = false;
        let mut close_clicked = false;
        let busy = self.calc_task.is_some() || self.is_nest3d_running();

        let default_pos = egui::pos2(
            (ctx.content_rect().right() - 370.0).max(24.0),
            ctx.content_rect().top() + 130.0,
        );

        Container::new(ctx, Surface::Window)
            .window("Boolean Operations")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .movable(true)
            .default_width(340.0)
            .max_width(340.0)
            .default_pos(default_pos)
            .show(ctx, |ui| {
                // 1. Operation selector
                let mut op_idx = match self.boolean_ui.op {
                    BooleanOp::Union => 0,
                    BooleanOp::Difference => 1,
                    BooleanOp::Intersection => 2,
                };
                row(ui, "Operation", |ui| {
                    if segmented(
                        ui,
                        &mut op_idx,
                        &["Union", "Subtract", "Intersect"],
                        Segments {
                            dense: true,
                            workspace_accent: true,
                            ..Default::default()
                        },
                    ) {
                        self.boolean_ui.op = match op_idx {
                            0 => BooleanOp::Union,
                            2 => BooleanOp::Intersection,
                            _ => BooleanOp::Difference,
                        };
                        self.boolean_ui.last_error = None;
                    }
                });

                let op_desc = match self.boolean_ui.op {
                    BooleanOp::Union => "A ∪ B — combine overlapping meshes into a single clean solid",
                    BooleanOp::Difference => "A \\ B — carve Tool(s) B out of Target A",
                    BooleanOp::Intersection => "A ∩ B — keep only the shared volume inside both A and B",
                };
                ui.weak(op_desc);
                ui.separator();

                // 2. Target (A)
                ui.horizontal(|ui| {
                    draw_role_dot(ui, TARGET_ROLE_RGBA);
                    ui.strong("Target (A)");
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let can_pick = self.selected.is_some_and(|s| self.job.instance(s).is_some());
                        if ui
                            .add_enabled_ui(can_pick, |ui| {
                                button(ui, "Use Selected", Button::Small)
                                    .backing_on_hover_text("Assign currently selected part as Target (A)")
                            })
                            .inner
                            .clicked()
                            && let Some(sel) = self.selected
                        {
                            self.boolean_ui.target_id = Some(sel);
                            self.boolean_ui.tool_ids.retain(|&id| id != sel);
                            self.boolean_ui.last_error = None;
                        }
                    });
                });

                let target_label = self
                    .boolean_ui
                    .target_id
                    .map(|id| self.instance_display_label(id))
                    .unwrap_or_else(|| "Select Target (A)...".to_owned());
                egui::ComboBox::from_id_salt("boolean_target_combo")
                    .width(ui.available_width())
                    .selected_text(target_label)
                    .show_ui(ui, |ui| {
                        for (id, label) in &all_instances {
                            let selected = self.boolean_ui.target_id == Some(*id);
                            if ui.selectable_label(selected, label).clicked() {
                                self.boolean_ui.target_id = Some(*id);
                                self.boolean_ui.tool_ids.retain(|&tid| tid != *id);
                                self.boolean_ui.last_error = None;
                            }
                        }
                    });

                ui.add_space(4.0);

                // Swap button (when 1 Target + 1 Tool)
                let can_swap = self.boolean_ui.target_id.is_some()
                    && self.boolean_ui.tool_ids.len() == 1;
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled_ui(can_swap, |ui| {
                            button(ui, "Swap A ↔ B", Button::Small)
                                .backing_on_hover_text("Swap Target (A) and Tool (B)")
                        })
                        .inner
                        .clicked()
                    {
                        self.boolean_ui.swap_target_and_tool();
                    }
                });

                ui.add_space(4.0);

                // 3. Tool(s) (B)
                ui.horizontal(|ui| {
                    draw_role_dot(ui, TOOL_ROLE_RGBA);
                    ui.strong(format!("Tool(s) (B) — {}", self.boolean_ui.tool_ids.len()));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let addable_sel: Vec<InstanceId> = self
                            .selected_set
                            .iter()
                            .copied()
                            .filter(|&id| {
                                Some(id) != self.boolean_ui.target_id
                                    && !self.boolean_ui.tool_ids.contains(&id)
                                    && self.job.instance(id).is_some()
                            })
                            .collect();
                        if ui
                            .add_enabled_ui(!addable_sel.is_empty(), |ui| {
                                button(ui, "Add Selected", Button::Small)
                                    .backing_on_hover_text("Add selected part(s) as Tool(s) (B)")
                            })
                            .inner
                            .clicked()
                        {
                            for id in addable_sel {
                                self.boolean_ui.tool_ids.push(id);
                            }
                            self.boolean_ui.last_error = None;
                        }
                    });
                });

                let mut remove_tool: Option<InstanceId> = None;
                if self.boolean_ui.tool_ids.is_empty() {
                    ui.weak("No tool parts assigned.");
                } else {
                    egui::ScrollArea::vertical()
                        .id_salt("boolean_tools_list")
                        .max_height(110.0)
                        .show(ui, |ui| {
                            let tool_ids_copy = self.boolean_ui.tool_ids.clone();
                            for tid in tool_ids_copy {
                                ui.horizontal(|ui| {
                                    ui.label(self.instance_display_label(tid));
                                    ui.with_layout(
                                        egui::Layout::right_to_left(egui::Align::Center),
                                        |ui| {
                                            if button(ui, "×", Button::Small)
                                                .backing_on_hover_text("Remove tool")
                                                .clicked()
                                            {
                                                remove_tool = Some(tid);
                                            }
                                        },
                                    );
                                });
                            }
                        });
                }
                if let Some(rem) = remove_tool {
                    self.boolean_ui.tool_ids.retain(|&id| id != rem);
                    self.boolean_ui.last_error = None;
                }

                // Add tool dropdown
                let available_tools: Vec<(InstanceId, String)> = all_instances
                    .iter()
                    .filter(|(id, _)| {
                        Some(*id) != self.boolean_ui.target_id
                            && !self.boolean_ui.tool_ids.contains(id)
                    })
                    .cloned()
                    .collect();
                if !available_tools.is_empty() {
                    egui::ComboBox::from_id_salt("boolean_add_tool_combo")
                        .width(ui.available_width())
                        .selected_text("Add Tool (B)...")
                        .show_ui(ui, |ui| {
                            for (id, label) in &available_tools {
                                if ui.selectable_label(false, label).clicked() {
                                    self.boolean_ui.tool_ids.push(*id);
                                    self.boolean_ui.last_error = None;
                                }
                            }
                        });
                }

                ui.separator();

                // 4. Overlap diagnostic
                if let Some(target_id) = self.boolean_ui.target_id
                    && !self.boolean_ui.tool_ids.is_empty()
                    && let Some(target_aabb) = self.instance_world_aabb(target_id)
                {
                    let non_overlapping = self
                        .boolean_ui
                        .tool_ids
                        .iter()
                        .filter(|&&tid| {
                            self.instance_world_aabb(tid)
                                .is_none_or(|b| !aabb_overlaps(target_aabb, b))
                        })
                        .count();
                    if non_overlapping > 0 {
                        let msg = match self.boolean_ui.op {
                            BooleanOp::Union => format!(
                                "{non_overlapping} tool(s) do not overlap A (will be combined as separate shells)"
                            ),
                            BooleanOp::Difference => format!(
                                "{non_overlapping} tool(s) do not overlap Target A"
                            ),
                            BooleanOp::Intersection => format!(
                                "{non_overlapping} tool(s) do not overlap Target A (result will be empty)"
                            ),
                        };
                        status_line(ui, &msg, StatusTone::Warning);
                    }
                }

                // 5. Options
                if checkbox_row(
                    ui,
                    "boolean_keep_originals",
                    "Keep original parts",
                    self.boolean_ui.keep_originals,
                ) {
                    self.boolean_ui.keep_originals = !self.boolean_ui.keep_originals;
                }
                if checkbox_row(
                    ui,
                    "boolean_auto_repair",
                    "Auto-repair result if non-manifold",
                    self.boolean_ui.auto_repair,
                ) {
                    self.boolean_ui.auto_repair = !self.boolean_ui.auto_repair;
                }

                if let Some(err) = &self.boolean_ui.last_error {
                    status_line(ui, err, StatusTone::Error);
                }

                ui.separator();

                // 6. Footer buttons
                let can_apply = !busy
                    && self.boolean_ui.target_id.is_some()
                    && !self.boolean_ui.tool_ids.is_empty();
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled_ui(can_apply, |ui| {
                            button(ui, "Apply Boolean", Button::Primary)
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

        if close_clicked {
            open = false;
        }
        self.boolean_ui.open = open;
        self.sync_boolean_role_colors();

        if trigger_apply {
            self.start_boolean_operation();
        }
    }

    /// Snapshot transformed world meshes and launch [`mesh_boolean_multi`] on a background worker.
    pub(crate) fn start_boolean_operation(&mut self) {
        let Some(target_id) = self.boolean_ui.target_id else {
            self.boolean_ui.last_error = Some("Select a Target (A) part first.".to_owned());
            return;
        };
        if self.boolean_ui.tool_ids.is_empty() {
            self.boolean_ui.last_error = Some("Assign at least one Tool (B) part.".to_owned());
            return;
        }

        let target_mesh = match self.snapshot_world_mesh(target_id) {
            Ok(m) => m,
            Err(e) => {
                self.boolean_ui.last_error = Some(e);
                return;
            }
        };

        let mut tool_meshes: Vec<TriMesh> = Vec::with_capacity(self.boolean_ui.tool_ids.len());
        for &tid in &self.boolean_ui.tool_ids {
            match self.snapshot_world_mesh(tid) {
                Ok(m) => tool_meshes.push(m),
                Err(e) => {
                    self.boolean_ui.last_error = Some(e);
                    return;
                }
            }
        }

        let op = self.boolean_ui.op;
        let options = BooleanOptions {
            auto_repair: self.boolean_ui.auto_repair,
        };
        let keep_originals = self.boolean_ui.keep_originals;
        let mut source_ids = Vec::with_capacity(1 + self.boolean_ui.tool_ids.len());
        source_ids.push(target_id);
        source_ids.extend_from_slice(&self.boolean_ui.tool_ids);

        self.boolean_ui.last_error = None;
        let title = format!("Boolean {}", op.display_name());
        self.spawn_calc_task_cancellable(&title, true, move |completed, total, cancel| {
            total.store(tool_meshes.len().max(1), Ordering::Relaxed);
            let tool_refs: Vec<&TriMesh> = tool_meshes.iter().collect();
            match mesh_boolean_multi(
                &target_mesh,
                &tool_refs,
                op,
                options,
                Some(&|done, tot| {
                    completed.store(done, Ordering::Relaxed);
                    total.store(tot.max(1), Ordering::Relaxed);
                }),
                Some(&cancel),
            ) {
                Ok(res) => CalcOutcome::BooleanReady {
                    mesh: res.mesh,
                    report: res.report,
                    repaired: res.repaired,
                    op,
                    target_id,
                    source_ids,
                    keep_originals,
                },
                Err(e) => CalcOutcome::BooleanFailed(e.to_string()),
            }
        });
    }

    fn snapshot_world_mesh(&self, id: InstanceId) -> Result<TriMesh, String> {
        let inst = self
            .job
            .instance(id)
            .ok_or_else(|| format!("Instance #{} no longer exists", id.0))?;
        let proto = self
            .job
            .part(inst.part_id)
            .ok_or_else(|| format!("Part prototype missing for #{}", id.0))?;
        proto
            .mesh
            .transformed(&inst.transform)
            .map_err(|e| format!("Failed to transform #{}: {e}", id.0))
    }
}

fn draw_role_dot(ui: &mut egui::Ui, rgba: [u8; 4]) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(10.0, 10.0), egui::Sense::hover());
    ui.painter().circle_filled(
        rect.center(),
        4.5,
        egui::Color32::from_rgba_unmultiplied(rgba[0], rgba[1], rgba[2], rgba[3]),
    );
}

fn aabb_overlaps(a: Aabb, b: Aabb) -> bool {
    a[0][0] <= b[1][0]
        && a[1][0] >= b[0][0]
        && a[0][1] <= b[1][1]
        && a[1][1] >= b[0][1]
        && a[0][2] <= b[1][2]
        && a[1][2] >= b[0][2]
}
