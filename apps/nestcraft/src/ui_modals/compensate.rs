//! Floating Z-Compensation modal: trims downward-facing surfaces upward (`+Z`)
//! to compensate for SLS bottom-layer laser penetration / cure-through growth.

use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};
use std::sync::atomic::Ordering;

use nestcraft_core::compensate::{
    ZCompFalloff, ZCompOptions, ZCompResult, ZCompScope, apply_z_compensation,
    preview_z_compensation_stats, validate_z_compensation,
};
use nestcraft_core::model::InstanceId;
use solidcraft_ui_kit::{Button, StatusTone, button, row, status_line};

use super::{
    dense_segmented_enum_row, floating_tool_window, modal_action_footer, scope_segmented_row,
    toggle_row, tooltip_toggle_row,
};
use crate::app::{CalcOutcome, NestCraftApp};

const AMOUNT_PRESETS_MM: [f32; 4] = [0.15, 0.20, 0.25, 0.30];

#[derive(Debug, Clone)]
pub(crate) struct ZCompUiState {
    pub(crate) open: bool,
    pub(crate) selected_only: bool,
    pub(crate) opts: ZCompOptions,
    pub(crate) keep_originals: bool,
    pub(crate) last_error: Option<String>,
    cached_preview_key: u64,
    cached_preview: Option<(usize, usize, f64)>,
}

impl Default for ZCompUiState {
    fn default() -> Self {
        Self {
            open: false,
            selected_only: true,
            opts: ZCompOptions::default(),
            keep_originals: false,
            last_error: None,
            cached_preview_key: 0,
            cached_preview: None,
        }
    }
}

impl NestCraftApp {
    /// Open the Z-Compensation modal for the current selection (or all visible parts).
    pub(crate) fn open_z_comp_dialog(&mut self) {
        self.z_comp_ui.last_error = None;
        self.z_comp_ui.selected_only = !self.selected_set.is_empty();
        self.z_comp_ui.cached_preview = None;
        self.z_comp_ui.open = true;
    }

    /// Resolve the ordered list of instance IDs targeted by Z-Compensation.
    pub(crate) fn z_comp_target_ids(&self) -> Vec<InstanceId> {
        if self.z_comp_ui.selected_only && !self.selected_set.is_empty() {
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

    fn z_comp_preview_summary(&mut self, targets: &[InstanceId]) -> (usize, usize, f64) {
        let mut h = DefaultHasher::new();
        targets.len().hash(&mut h);
        for &id in targets {
            id.0.hash(&mut h);
            if let Some(inst) = self.job.instance(id) {
                inst.part_id.0.hash(&mut h);
                for row_vals in inst.transform {
                    for v in row_vals {
                        v.to_bits().hash(&mut h);
                    }
                }
            }
        }
        (self.z_comp_ui.opts.scope as u8).hash(&mut h);
        self.z_comp_ui.opts.max_angle_deg.to_bits().hash(&mut h);
        let key = h.finish();

        if self.z_comp_ui.cached_preview_key == key
            && let Some(cached) = self.z_comp_ui.cached_preview
        {
            return cached;
        }

        let opts = self.z_comp_ui.opts;
        let mut total_tris = 0_usize;
        let mut total_area = 0.0_f64;
        for &id in targets {
            if let Some(world_mesh) = self.snapshot_world_mesh(id) {
                let rep = preview_z_compensation_stats(&world_mesh, &opts);
                total_tris += rep.compensated_triangles;
                total_area += rep.compensated_area_mm2;
            }
        }
        let summary = (targets.len(), total_tris, total_area);
        self.z_comp_ui.cached_preview_key = key;
        self.z_comp_ui.cached_preview = Some(summary);
        summary
    }

    /// Draw the floating Z-Compensation dialog.
    pub(crate) fn draw_z_comp_modal(&mut self, ctx: &egui::Context) {
        if !self.z_comp_ui.open {
            return;
        }
        let has_selection = !self.selected_set.is_empty();
        let busy = self.calc_task.is_some() || self.is_nest3d_running();
        let targets = self.z_comp_target_ids();
        let (target_count, down_tris, down_area_mm2) = self.z_comp_preview_summary(&targets);

        let mut open = self.z_comp_ui.open;
        let mut apply = false;
        let mut close = false;

        floating_tool_window(ctx, "Z-Compensation", &mut open, 130.0)
            .default_width(340.0)
            .max_width(340.0)
            .show(ctx, |ui| {
                let st = &mut self.z_comp_ui;
                ui.weak("Trim downward-facing surfaces upward (+Z) to counter SLS bottom-layer laser cure-through.");
                ui.add_space(4.0);

                scope_segmented_row(ui, "z_comp_scope", &mut st.selected_only, has_selection);

                dense_segmented_enum_row(
                    ui,
                    "z_comp_surfaces",
                    "Surfaces",
                    &mut st.opts.scope,
                    &[
                        (ZCompScope::AllDownFacing, "All Down-Facing"),
                        (ZCompScope::BottomOnly, "Bottom Only"),
                    ],
                );

                row(ui, "Z Trim", |ui| {
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut st.opts.amount_mm)
                                .range(0.01..=5.0)
                                .speed(0.01)
                                .fixed_decimals(2)
                                .suffix(" mm"),
                        );
                        for preset in AMOUNT_PRESETS_MM {
                            let active = (st.opts.amount_mm - preset).abs() < 1e-3;
                            let tone = if active { Button::Primary } else { Button::Small };
                            if button(ui, &format!("{preset:.2}"), tone).clicked() {
                                st.opts.amount_mm = preset;
                            }
                        }
                    });
                });

                row(ui, "Max Angle", |ui| {
                    ui.add(
                        egui::Slider::new(&mut st.opts.max_angle_deg, 0.0..=85.0)
                            .fixed_decimals(0)
                            .suffix("°"),
                    );
                });

                dense_segmented_enum_row(
                    ui,
                    "z_comp_falloff",
                    "Falloff",
                    &mut st.opts.falloff,
                    &[
                        (ZCompFalloff::Smooth, "Smooth"),
                        (ZCompFalloff::Uniform, "Uniform"),
                    ],
                );

                ui.separator();

                toggle_row(
                    ui,
                    "z_comp_thin_wall",
                    "Protect thin walls",
                    &mut st.opts.preserve_thin_walls,
                );
                if st.opts.preserve_thin_walls {
                    row(ui, "Min Wall", |ui| {
                        ui.add(
                            egui::DragValue::new(&mut st.opts.min_wall_mm)
                                .range(0.05..=5.0)
                                .speed(0.05)
                                .fixed_decimals(2)
                                .suffix(" mm"),
                        );
                    });
                }

                tooltip_toggle_row(
                    ui,
                    "z_comp_keep_floor",
                    "Keep original min Z",
                    "Drop each compensated part back down to its original minimum Z after trimming",
                    &mut st.opts.keep_bottom_z,
                );

                toggle_row(
                    ui,
                    "z_comp_keep_orig",
                    "Keep original part(s)",
                    &mut st.keep_originals,
                );

                ui.separator();

                if target_count == 0 {
                    status_line(ui, "No visible parts to compensate.", StatusTone::Warning);
                } else if down_tris == 0 {
                    status_line(
                        ui,
                        "No down-facing surfaces match the current angle/scope.",
                        StatusTone::Warning,
                    );
                } else {
                    let area_str = if down_area_mm2 >= 100.0 {
                        format!("{:.2} cm²", down_area_mm2 / 100.0)
                    } else {
                        format!("{down_area_mm2:.1} mm²")
                    };
                    status_line(
                        ui,
                        &format!(
                            "{target_count} part(s) · {down_tris} down-facing tris ({area_str})"
                        ),
                        StatusTone::Dim,
                    );
                }

                if let Some(err) = &st.last_error {
                    status_line(ui, err, StatusTone::Error);
                }

                let can_apply = !busy && target_count > 0 && down_tris > 0;
                let (p, c) = modal_action_footer(ui, "Apply Z-Comp", can_apply, "Close");
                apply = p;
                close = c;
            });

        self.z_comp_ui.open = open && !close;
        if apply {
            self.start_z_comp_operation();
        }
    }

    /// Snapshot targeted world-space meshes and run Z-Compensation on a background worker.
    pub(crate) fn start_z_comp_operation(&mut self) {
        let target_ids = self.z_comp_target_ids();
        if target_ids.is_empty() {
            self.z_comp_ui.last_error = Some("No visible parts to compensate.".to_owned());
            return;
        }

        let opts = self.z_comp_ui.opts;
        let mut snapshots = Vec::with_capacity(target_ids.len());
        for id in target_ids {
            let Some(mesh) = self.snapshot_world_mesh(id) else {
                self.z_comp_ui.last_error =
                    Some(format!("Failed to snapshot mesh for #{}", id.0));
                return;
            };
            if let Err(e) = validate_z_compensation(&mesh, &opts) {
                self.z_comp_ui.last_error = Some(e.to_string());
                return;
            }
            snapshots.push((id, mesh));
        }

        let keep_originals = self.z_comp_ui.keep_originals;
        let count = snapshots.len();
        self.z_comp_ui.last_error = None;

        self.spawn_calc_task_cancellable("Z-Compensation", true, move |completed, total, cancel| {
            total.store(count, Ordering::Relaxed);
            let mut results: Vec<(InstanceId, ZCompResult)> = Vec::with_capacity(count);
            for (idx, (id, mesh)) in snapshots.into_iter().enumerate() {
                if cancel.load(Ordering::Relaxed) {
                    return CalcOutcome::ZCompFailed("Z-compensation cancelled".to_owned());
                }
                match apply_z_compensation(&mesh, &opts, Some(&cancel)) {
                    Ok(res) => results.push((id, res)),
                    Err(e) => return CalcOutcome::ZCompFailed(e.to_string()),
                }
                completed.store(idx + 1, Ordering::Relaxed);
            }
            CalcOutcome::ZCompReady {
                results,
                keep_originals,
            }
        });
    }
}
