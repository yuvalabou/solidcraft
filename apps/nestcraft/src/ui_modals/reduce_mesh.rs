//! Floating Reduce Mesh modal: simplifies closed part meshes using SolidCraft's
//! checked QEM reducer (`solidcraft_kernel::mesh_body` + `reduce_mesh_with_cleanup`),
//! running on a background worker.

use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex};
use std::sync::atomic::Ordering;

use cad_values::Vec3;
use nestcraft_core::model::{InstanceId, PartId, TriMesh};
use solidcraft_ui_kit::{Button, StatusTone, button, row, status_line};

use super::{
    dense_segmented_enum_row, floating_tool_window, modal_action_footer, scope_segmented_row,
    toggle_row,
};
use crate::app::{CalcOutcome, NestCraftApp};

const PCT_PRESETS: [f32; 4] = [75.0, 50.0, 25.0, 10.0];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ReduceMode {
    Percentage,
    TriangleCount,
}

#[derive(Debug, Clone)]
pub(crate) struct ReduceMeshUiState {
    pub(crate) open: bool,
    pub(crate) selected_only: bool,
    pub(crate) mode: ReduceMode,
    pub(crate) percentage: f32,
    pub(crate) target_triangles: usize,
    pub(crate) keep_originals: bool,
    pub(crate) last_error: Option<String>,
}

impl Default for ReduceMeshUiState {
    fn default() -> Self {
        Self {
            open: false,
            selected_only: true,
            mode: ReduceMode::Percentage,
            percentage: 50.0,
            target_triangles: 5000,
            keep_originals: false,
            last_error: None,
        }
    }
}

pub(crate) struct ReduceMeshOutput {
    pub(crate) part_id: PartId,
    pub(crate) mesh: TriMesh,
    pub(crate) original_tris: usize,
    pub(crate) target_tris: usize,
    pub(crate) achieved_tris: usize,
    pub(crate) removed_degenerate: usize,
}

/// Compute the target triangle count for a single mesh of `original_tris` triangles.
pub(crate) fn compute_target_triangles(
    mode: ReduceMode,
    percentage: f32,
    target_triangles: usize,
    original_tris: usize,
) -> usize {
    match mode {
        ReduceMode::Percentage => {
            let pct = f64::from(percentage).clamp(0.1, 99.9);
            ((original_tris as f64 * pct / 100.0).floor() as usize).max(4)
        }
        ReduceMode::TriangleCount => target_triangles.max(4),
    }
}

fn fmt_count(n: usize) -> String {
    let s = n.to_string();
    let mut out = String::with_capacity(s.len() + s.len() / 3);
    for (i, ch) in s.chars().enumerate() {
        if i > 0 && (s.len() - i) % 3 == 0 {
            out.push(',');
        }
        out.push(ch);
    }
    out
}

fn set_stage(stage: &Mutex<String>, msg: String) {
    if let Ok(mut g) = stage.lock() {
        *g = msg;
    }
}

/// Simplify a NestCraft [`TriMesh`] using SolidCraft's kernel mesh reducer.
#[cfg(test)]
pub(crate) fn reduce_trimesh(
    part_id: PartId,
    mesh: &TriMesh,
    target_tris: usize,
) -> Result<ReduceMeshOutput, String> {
    reduce_trimesh_with_stage(part_id, mesh, target_tris, &mut |_| {})
}

fn reduce_trimesh_with_stage(
    part_id: PartId,
    mesh: &TriMesh,
    target_tris: usize,
    on_stage: &mut impl FnMut(&str),
) -> Result<ReduceMeshOutput, String> {
    let original_tris = mesh.indices.len();
    if original_tris == 0 {
        return Err("Mesh has no triangles".to_owned());
    }
    if target_tris >= original_tris {
        return Err(format!(
            "Target ({target_tris}) must be less than original ({original_tris}) triangles"
        ));
    }
    on_stage("Preparing");
    let points: Vec<Vec3> = mesh
        .positions
        .iter()
        .map(|p| Vec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2])))
        .collect();
    let body = solidcraft_kernel::mesh_body(&points, &mesh.indices)
        .map_err(|e| format!("Failed to prepare mesh: {e}"))?;
    on_stage("Reducing");
    let (reduced, achieved_tris, removed_degenerate) =
        solidcraft_kernel::reduce_mesh_with_cleanup(&body, target_tris)
            .map_err(|e| e.to_string())?;
    on_stage("Finalizing");
    let (out_pos, out_tris) = reduced
        .triangle_mesh()
        .ok_or_else(|| "Reducer did not return a triangle mesh".to_owned())?;
    let positions: Vec<[f32; 3]> = out_pos
        .iter()
        .map(|p| [p.x as f32, p.y as f32, p.z as f32])
        .collect();
    let indices: Vec<[u32; 3]> = out_tris.to_vec();
    let out_mesh = TriMesh::from_indexed(positions, indices)
        .map_err(|e| format!("Invalid reduced mesh: {e}"))?;
    Ok(ReduceMeshOutput {
        part_id,
        mesh: out_mesh,
        original_tris,
        target_tris,
        achieved_tris,
        removed_degenerate,
    })
}

impl NestCraftApp {
    /// Open the Reduce Mesh modal for the current selection (or all visible parts).
    pub(crate) fn open_reduce_mesh_dialog(&mut self) {
        self.reduce_mesh_ui.last_error = None;
        self.reduce_mesh_ui.selected_only = !self.selected_set.is_empty();
        let targets = self.reduce_mesh_target_ids();
        if let Some(first_tris) = targets
            .first()
            .and_then(|id| self.job.instance(*id))
            .and_then(|inst| self.job.part(inst.part_id))
            .map(|p| p.mesh.indices.len())
            .filter(|&n| n > 4)
        {
            self.reduce_mesh_ui.target_triangles = (first_tris / 2).max(4);
        }
        self.reduce_mesh_ui.open = true;
    }

    /// Resolve the ordered list of instance IDs targeted by Reduce Mesh.
    pub(crate) fn reduce_mesh_target_ids(&self) -> Vec<InstanceId> {
        if self.reduce_mesh_ui.selected_only && !self.selected_set.is_empty() {
            self.ordered_selected_ids()
        } else {
            self.job
                .instances
                .iter()
                .filter(|inst| self.job.is_instance_visible(inst))
                .map(|inst| inst.id)
                .collect()
        }
    }

    /// Collect unique `(PartId, triangle_count)` entries for `targets` in stable order.
    fn unique_reduce_parts(&self, targets: &[InstanceId]) -> Vec<(PartId, usize)> {
        let mut seen = HashSet::new();
        let mut out = Vec::new();
        for &id in targets {
            if let Some(inst) = self.job.instance(id)
                && seen.insert(inst.part_id)
                && let Some(proto) = self.job.part(inst.part_id)
            {
                out.push((inst.part_id, proto.mesh.indices.len()));
            }
        }
        out
    }

    /// Draw the floating Reduce Mesh dialog.
    pub(crate) fn draw_reduce_mesh_modal(&mut self, ctx: &egui::Context) {
        if !self.reduce_mesh_ui.open {
            return;
        }
        let has_selection = !self.selected_set.is_empty();
        let busy = self.calc_task.is_some() || self.is_nest3d_running();
        let targets = self.reduce_mesh_target_ids();
        let unique_parts = self.unique_reduce_parts(&targets);

        let part_count = unique_parts.len();
        let total_orig: usize = unique_parts.iter().map(|(_, n)| *n).sum();
        let reducible_count = unique_parts
            .iter()
            .filter(|(_, orig)| {
                compute_target_triangles(
                    self.reduce_mesh_ui.mode,
                    self.reduce_mesh_ui.percentage,
                    self.reduce_mesh_ui.target_triangles,
                    *orig,
                ) < *orig
            })
            .count();
        let total_est: usize = unique_parts
            .iter()
            .map(|(_, orig)| {
                let target = compute_target_triangles(
                    self.reduce_mesh_ui.mode,
                    self.reduce_mesh_ui.percentage,
                    self.reduce_mesh_ui.target_triangles,
                    *orig,
                );
                target.min(*orig)
            })
            .sum();
        let max_part_tris = unique_parts
            .iter()
            .map(|(_, n)| *n)
            .max()
            .unwrap_or(10_000)
            .max(5);

        let mut open = self.reduce_mesh_ui.open;
        let mut apply = false;
        let mut close = false;

        floating_tool_window(ctx, "Reduce Mesh", &mut open, 130.0)
            .default_width(340.0)
            .max_width(340.0)
            .show(ctx, |ui| {
                let st = &mut self.reduce_mesh_ui;
                ui.weak("Simplify closed meshes with SolidCraft's QEM reducer while preserving topology.");
                ui.add_space(4.0);

                scope_segmented_row(ui, "reduce_mesh_scope", &mut st.selected_only, has_selection);

                dense_segmented_enum_row(
                    ui,
                    "reduce_mesh_mode",
                    "Target",
                    &mut st.mode,
                    &[
                        (ReduceMode::Percentage, "Percent (%)"),
                        (ReduceMode::TriangleCount, "Triangles"),
                    ],
                );

                match st.mode {
                    ReduceMode::Percentage => {
                        row(ui, "Keep", |ui| {
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::DragValue::new(&mut st.percentage)
                                        .range(1.0..=99.0)
                                        .speed(1.0)
                                        .fixed_decimals(0)
                                        .suffix(" %"),
                                );
                                for preset in PCT_PRESETS {
                                    let active = (st.percentage - preset).abs() < 0.5;
                                    let tone = if active { Button::Primary } else { Button::Small };
                                    if button(ui, &format!("{preset:.0}%"), tone).clicked() {
                                        st.percentage = preset;
                                    }
                                }
                            });
                        });
                    }
                    ReduceMode::TriangleCount => {
                        row(ui, "Max Tris", |ui| {
                            ui.add(
                                egui::DragValue::new(&mut st.target_triangles)
                                    .range(4..=max_part_tris.saturating_sub(1).max(4))
                                    .speed(50.0)
                                    .suffix(" tris"),
                            );
                        });
                    }
                }

                toggle_row(
                    ui,
                    "reduce_mesh_keep_orig",
                    "Keep original part(s)",
                    &mut st.keep_originals,
                );

                ui.separator();

                if part_count == 0 {
                    status_line(ui, "No visible parts to reduce.", StatusTone::Warning);
                } else if reducible_count == 0 {
                    status_line(
                        ui,
                        "Target triangle count is not smaller than the selected mesh(es).",
                        StatusTone::Warning,
                    );
                } else {
                    status_line(
                        ui,
                        &format!(
                            "{part_count} unique part(s) · {total_orig} → ~{total_est} tris"
                        ),
                        StatusTone::Dim,
                    );
                    if reducible_count < part_count {
                        status_line(
                            ui,
                            &format!(
                                "{} part(s) already at or below target and will be skipped.",
                                part_count - reducible_count
                            ),
                            StatusTone::Dim,
                        );
                    }
                }

                if let Some(err) = &st.last_error {
                    status_line(ui, err, StatusTone::Error);
                }

                let can_apply = !busy && reducible_count > 0;
                let (p, c) = modal_action_footer(ui, "Reduce", can_apply, "Close");
                apply = p;
                close = c;
            });

        self.reduce_mesh_ui.open = open && !close;
        if apply {
            self.start_reduce_mesh_operation();
        }
    }

    /// Snapshot targeted unique part prototypes and run SolidCraft's mesh reducer in the background.
    pub(crate) fn start_reduce_mesh_operation(&mut self) {
        let source_ids = self.reduce_mesh_target_ids();
        let unique_parts = self.unique_reduce_parts(&source_ids);
        let mode = self.reduce_mesh_ui.mode;
        let pct = self.reduce_mesh_ui.percentage;
        let target_count = self.reduce_mesh_ui.target_triangles;

        let mut work: Vec<(PartId, String, Arc<TriMesh>, usize)> = Vec::new();
        for (pid, orig) in unique_parts {
            let target = compute_target_triangles(mode, pct, target_count, orig);
            if target >= orig {
                continue;
            }
            if let Some(proto) = self.job.part(pid) {
                work.push((pid, proto.name.clone(), Arc::clone(&proto.mesh), target));
            }
        }
        if work.is_empty() {
            self.reduce_mesh_ui.last_error =
                Some("No parts need reduction at this target.".to_owned());
            return;
        }

        let keep_originals = self.reduce_mesh_ui.keep_originals;
        let count = work.len();
        self.reduce_mesh_ui.last_error = None;

        let initial_stage = if let Some((_, first_name, first_mesh, first_target)) = work.first() {
            let prefix = if count > 1 {
                format!("Part 1/{count}: ")
            } else {
                String::new()
            };
            let orig = first_mesh.indices.len();
            let pct_kept = (*first_target as f64 / orig.max(1) as f64) * 100.0;
            format!(
                "{prefix}Preparing '{first_name}' ({} → {} tris, {pct_kept:.0}%)...",
                fmt_count(orig),
                fmt_count(*first_target),
            )
        } else {
            "Preparing mesh reduction...".to_owned()
        };

        self.spawn_calc_task_with_stage(
            "Reduce Mesh",
            true,
            initial_stage,
            move |completed, total, cancel, stage| {
                total.store(count, Ordering::Relaxed);
                let mut results = Vec::with_capacity(count);
                for (idx, (pid, name, mesh, target)) in work.into_iter().enumerate() {
                    if cancel.load(Ordering::Relaxed) {
                        return CalcOutcome::ReduceMeshFailed(
                            "Mesh reduction cancelled".to_owned(),
                        );
                    }
                    let orig = mesh.indices.len();
                    let pct_kept = (target as f64 / orig.max(1) as f64) * 100.0;
                    let prefix = if count > 1 {
                        format!("Part {}/{count}: ", idx + 1)
                    } else {
                        String::new()
                    };
                    let mut on_stage = |phase: &str| {
                        let msg = match phase {
                            "Preparing" => format!(
                                "{prefix}Preparing '{name}' ({} → {} tris, {pct_kept:.0}%)...",
                                fmt_count(orig),
                                fmt_count(target),
                            ),
                            "Reducing" => format!(
                                "{prefix}Reducing '{name}' ({} → {} tris, {pct_kept:.0}%)...",
                                fmt_count(orig),
                                fmt_count(target),
                            ),
                            "Finalizing" => format!("{prefix}Finalizing '{name}'..."),
                            _ => format!("{prefix}{phase} '{name}'..."),
                        };
                        set_stage(&stage, msg);
                    };
                    match reduce_trimesh_with_stage(pid, &mesh, target, &mut on_stage) {
                        Ok(out) => results.push(out),
                        Err(e) => {
                            return CalcOutcome::ReduceMeshFailed(format!("'{name}': {e}"));
                        }
                    }
                    completed.store(idx + 1, Ordering::Relaxed);
                }
                CalcOutcome::ReduceMeshReady {
                    results,
                    source_ids,
                    keep_originals,
                }
            },
        );
    }

    /// Commit completed mesh reductions to the build job with a single undo step.
    pub(crate) fn apply_reduce_mesh_results(
        &mut self,
        results: Vec<ReduceMeshOutput>,
        source_ids: &[InstanceId],
        keep_originals: bool,
    ) {
        let part_count = results.len();
        let total_orig: usize = results.iter().map(|r| r.original_tris).sum();
        let total_target: usize = results.iter().map(|r| r.target_tris).sum();
        let total_achieved: usize = results.iter().map(|r| r.achieved_tris).sum();
        let total_degen: usize = results.iter().map(|r| r.removed_degenerate).sum();
        let shortfall = results.iter().any(|r| r.achieved_tris > r.target_tris);

        self.push_undo();
        if keep_originals {
            let mut new_proto_by_old: HashMap<PartId, PartId> = HashMap::new();
            for res in results {
                let name = self
                    .job
                    .part(res.part_id)
                    .map(|p| format!("{} (Reduced)", p.name))
                    .unwrap_or_else(|| "Part (Reduced)".to_owned());
                let new_pid = self.job.add_part(name, Arc::new(res.mesh));
                new_proto_by_old.insert(res.part_id, new_pid);
            }
            let mut created_ids = Vec::new();
            for &src_id in source_ids {
                let Some(src_inst) = self.job.instance(src_id).cloned() else {
                    continue;
                };
                let Some(&new_pid) = new_proto_by_old.get(&src_inst.part_id) else {
                    continue;
                };
                match self.job.add_instance(new_pid, src_inst.transform) {
                    Ok(new_id) => {
                        if let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == new_id) {
                            inst.group_id = src_inst.group_id;
                            inst.color = src_inst.color;
                            inst.transparent = src_inst.transparent;
                        }
                        created_ids.push(new_id);
                    }
                    Err(e) => {
                        if let Some(snap) = self.undo_stack.pop() {
                            self.restore_snapshot(snap);
                        }
                        let msg = format!("Mesh reduction failed: {e}");
                        self.reduce_mesh_ui.last_error = Some(msg.clone());
                        self.status = msg;
                        return;
                    }
                }
            }
            if !created_ids.is_empty() {
                self.select_instances(&created_ids);
            }
        } else {
            for res in results {
                if self.job.replace_part_mesh(res.part_id, Arc::new(res.mesh)) {
                    self.scene_cache.parts.remove(&res.part_id);
                    self.manifold_cache.remove(&res.part_id);
                    self.part_thumbs.remove(&res.part_id);
                }
            }
            self.refresh_error_inspection();
        }

        self.reduce_mesh_ui.open = false;
        self.reduce_mesh_ui.last_error = None;
        self.mark_dirty();

        let degen_note = if total_degen > 0 {
            format!(", dropped {total_degen} zero-area")
        } else {
            String::new()
        };
        let shortfall_note = if shortfall {
            " — stopped early to preserve topology"
        } else {
            ""
        };
        self.status = format!(
            "Reduced {part_count} part(s): {total_orig} → {total_achieved} tris (target {total_target}{degen_note}){shortfall_note}"
        );
    }
}
