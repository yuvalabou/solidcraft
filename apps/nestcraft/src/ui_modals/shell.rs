//! Floating Shell modal: hollow shell or TPMS (gyroid, diamond, ...) shell of one part,
//! running on a background worker.

use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};
use std::sync::atomic::Ordering;

use nestcraft_core::model::InstanceId;
use nestcraft_core::shell::{
    GradingMode, ShellKind, ShellOptions, TpmsType, shell_mesh, validate_shell, voxel_pitch,
};
use solidcraft_ui_kit::{Segments, StatusTone, checkbox_row, row, status_line};

use super::preview::{MeshPreviewState, draw_preview_box, render_shell_cutaway_preview};
use super::{floating_tool_window, segmented_enum};
use crate::app::{CalcOutcome, NestCraftApp};

/// Dialog choice: what fills the interior.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ShellMode {
    Hollow,
    Tpms,
    Fill,
}

const TPMS_CHOICES: [(TpmsType, &str); 6] = [
    (TpmsType::Gyroid, "Gyroid"),
    (TpmsType::Diamond, "Diamond"),
    (TpmsType::Primitive, "Primitive"),
    (TpmsType::IWP, "I-WP"),
    (TpmsType::FischerKochS, "Fischer-Koch S"),
    (TpmsType::Neovius, "Neovius"),
];

const GRADING_CHOICES: [(GradingMode, &str); 6] = [
    (GradingMode::None, "None"),
    (GradingMode::ShellToCore, "Shell to core"),
    (GradingMode::AxialX, "Axial X"),
    (GradingMode::AxialY, "Axial Y"),
    (GradingMode::AxialZ, "Axial Z"),
    (GradingMode::Radial, "Radial"),
];

#[derive(Debug, Clone)]
pub(crate) struct ShellUiState {
    pub(crate) open: bool,
    pub(crate) mode: ShellMode,
    pub(crate) tpms: TpmsType,
    pub(crate) opts: ShellOptions,
    pub(crate) use_infill_percent: bool,
    pub(crate) infill_percent: f32,
    pub(crate) grade_wall_end: f32,
    pub(crate) grade_cell_end: f32,
    pub(crate) keep_original: bool,
    pub(crate) last_error: Option<String>,
    pub(crate) preview: MeshPreviewState,
}

impl Default for ShellUiState {
    fn default() -> Self {
        Self {
            open: false,
            mode: ShellMode::Tpms,
            tpms: TpmsType::Gyroid,
            opts: ShellOptions::default(),
            use_infill_percent: false,
            infill_percent: 30.0,
            grade_wall_end: 0.8,
            grade_cell_end: 12.0,
            keep_original: false,
            last_error: None,
            preview: MeshPreviewState::default(),
        }
    }
}

impl ShellUiState {
    /// Build the core options from the dialog state.
    fn to_options(&self) -> ShellOptions {
        let mut o = self.opts.clone();
        o.kind = match self.mode {
            ShellMode::Hollow => ShellKind::Hollow,
            ShellMode::Tpms => ShellKind::Tpms(self.tpms),
            ShellMode::Fill => ShellKind::FillCavities,
        };
        o.infill_percent = self.use_infill_percent.then_some(self.infill_percent);
        if o.grading.mode != GradingMode::None {
            o.grading.wall_thickness_end = Some(f64::from(self.grade_wall_end));
            o.grading.cell_size_end = Some(f64::from(self.grade_cell_end));
        } else {
            o.grading.wall_thickness_end = None;
            o.grading.cell_size_end = None;
        }
        o
    }
}

fn mm_row(ui: &mut egui::Ui, label: &str, value: &mut f32, range: std::ops::RangeInclusive<f32>) {
    row(ui, label, |ui| {
        ui.add(egui::DragValue::new(value).range(range).speed(0.1).suffix(" mm"));
    });
}

impl NestCraftApp {
    /// Open the Shell modal for the current selection.
    pub(crate) fn open_shell_dialog(&mut self) {
        self.shell_ui.last_error = None;
        self.shell_ui.open = true;
    }

    fn shell_target(&self) -> Option<InstanceId> {
        let ids = self.ordered_selected_ids();
        (ids.len() == 1).then(|| ids[0])
    }

    /// Draw the Shell modal.
    pub(crate) fn draw_shell_modal(&mut self, ctx: &egui::Context) {
        if !self.shell_ui.open {
            return;
        }
        let target = self.shell_target();
        let busy = self.calc_task.is_some() || self.is_nest3d_running();
        let mut open = self.shell_ui.open;
        let mut apply = false;
        let mut close = false;

        floating_tool_window(ctx, "Shell", &mut open, 130.0)
            .default_width(340.0)
            .max_width(340.0)
            .show(ctx, |ui| {
                let st = &mut self.shell_ui;
                row(ui, "Type", |ui| {
                    segmented_enum(
                        ui,
                        &mut st.mode,
                        &[
                            (ShellMode::Hollow, "Hollow"),
                            (ShellMode::Tpms, "Lattice"),
                            (ShellMode::Fill, "Fill cavities"),
                        ],
                        Segments { dense: true, workspace_accent: true, ..Default::default() },
                    );
                });
                ui.weak(match st.mode {
                    ShellMode::Hollow => "Uniform skin, empty interior",
                    ShellMode::Tpms => "Uniform skin, interior filled with a TPMS lattice",
                    ShellMode::Fill => {
                        "Keep the external geometry; remove sealed internal cavities (mesh based, lossless)"
                    }
                });
                ui.add_space(4.0);
                {
                    let mut h = DefaultHasher::new();
                    (st.mode as u8).hash(&mut h);
                    (st.tpms as u8).hash(&mut h);
                    st.opts.wall_mm.to_bits().hash(&mut h);
                    st.opts.cell_mm.to_bits().hash(&mut h);
                    st.opts.strut_mm.to_bits().hash(&mut h);
                    st.opts.bias.to_bits().hash(&mut h);
                    st.opts.skeletal.hash(&mut h);
                    let content_key = h.finish();
                    let mode = st.mode;
                    let tpms = st.tpms;
                    let wall_mm = st.opts.wall_mm;
                    let cell_mm = st.opts.cell_mm;
                    let strut_mm = st.opts.strut_mm;
                    let bias = st.opts.bias;
                    let skeletal = st.opts.skeletal;
                    let preview_w = ui.available_width().clamp(160.0, 316.0);
                    draw_preview_box(
                        ui,
                        "nestcraft_shell_preview",
                        egui::vec2(preview_w, 132.0),
                        &mut st.preview,
                        content_key,
                        "3D cutaway preview — drag to orbit",
                        |w, h, yaw, pitch, bg| {
                            render_shell_cutaway_preview(
                                mode, tpms, wall_mm, cell_mm, strut_mm, bias, skeletal, w, h, yaw,
                                pitch, bg,
                            )
                        },
                    );
                }
                ui.separator();
                if st.mode != ShellMode::Fill {
                    mm_row(ui, "Wall", &mut st.opts.wall_mm, 0.2..=50.0);
                    row(ui, "Resolution", |ui| {
                        ui.add(egui::DragValue::new(&mut st.opts.resolution).range(10..=400));
                    });
                }

                if st.mode == ShellMode::Tpms {
                    row(ui, "Lattice", |ui| {
                        egui::ComboBox::from_id_salt("shell_tpms")
                            .selected_text(
                                TPMS_CHOICES
                                    .iter()
                                    .find(|(t, _)| *t == st.tpms)
                                    .map_or("Gyroid", |(_, n)| *n),
                            )
                            .show_ui(ui, |ui| {
                                for (t, n) in TPMS_CHOICES {
                                    ui.selectable_value(&mut st.tpms, t, n);
                                }
                            });
                    });
                    mm_row(ui, "Cell size", &mut st.opts.cell_mm, 0.5..=100.0);
                    if checkbox_row(ui, "shell_infill_pct", "Target infill %", st.use_infill_percent) {
                        st.use_infill_percent = !st.use_infill_percent;
                    }
                    if st.use_infill_percent {
                        row(ui, "Infill", |ui| {
                            ui.add(
                                egui::DragValue::new(&mut st.infill_percent)
                                    .range(1.0..=99.0)
                                    .suffix(" %"),
                            );
                        });
                    } else {
                        mm_row(ui, "Strut", &mut st.opts.strut_mm, 0.2..=20.0);
                    }
                    if checkbox_row(ui, "shell_skeletal", "Skeletal (solid network)", st.opts.skeletal) {
                        st.opts.skeletal = !st.opts.skeletal;
                    }
                    row(ui, "Bias", |ui| {
                        ui.add(egui::DragValue::new(&mut st.opts.bias).range(-1.4..=1.4).speed(0.01));
                    });
                    ui.collapsing("Grading", |ui| {
                        row(ui, "Profile", |ui| {
                            egui::ComboBox::from_id_salt("shell_grading")
                                .selected_text(
                                    GRADING_CHOICES
                                        .iter()
                                        .find(|(m, _)| *m == st.opts.grading.mode)
                                        .map_or("None", |(_, n)| *n),
                                )
                                .show_ui(ui, |ui| {
                                    for (m, n) in GRADING_CHOICES {
                                        ui.selectable_value(&mut st.opts.grading.mode, m, n);
                                    }
                                });
                        });
                        if st.opts.grading.mode != GradingMode::None {
                            mm_row(ui, "End strut", &mut st.grade_wall_end, 0.2..=20.0);
                            mm_row(ui, "End cell", &mut st.grade_cell_end, 0.5..=100.0);
                        }
                    });
                } else if st.mode == ShellMode::Hollow {
                    status_line(
                        ui,
                        "A sealed hollow part traps powder in SLS; add drain holes before printing.",
                        StatusTone::Warning,
                    );
                }

                ui.separator();
                if let Some(id) = target
                    && let Some(inst) = self.job.instance(id)
                    && let Some(proto) = self.job.part(inst.part_id)
                {
                    if self.shell_ui.mode != ShellMode::Fill {
                        let pitch = voxel_pitch(&proto.mesh, self.shell_ui.opts.resolution);
                        ui.weak(format!("Voxel pitch {pitch:.2} mm"));
                    }
                    if let Err(e) = validate_shell(&proto.mesh, &self.shell_ui.to_options()) {
                        status_line(ui, &e.to_string(), StatusTone::Warning);
                    }
                } else {
                    status_line(ui, "Select exactly one part.", StatusTone::Warning);
                }
                if checkbox_row(ui, "shell_keep", "Keep original part", self.shell_ui.keep_original) {
                    self.shell_ui.keep_original = !self.shell_ui.keep_original;
                }
                if let Some(err) = &self.shell_ui.last_error {
                    status_line(ui, err, StatusTone::Error);
                }
                let can = !busy && target.is_some();
                let (p, c) = super::modal_action_footer(ui, "Apply Shell", can, "Close");
                apply = p;
                close = c;
            });

        self.shell_ui.open = open && !close;
        if apply {
            self.start_shell_operation();
        }
    }

    /// Snapshot the selected part's world mesh and shell it on a background worker.
    pub(crate) fn start_shell_operation(&mut self) {
        let Some(target_id) = self.shell_target() else {
            self.shell_ui.last_error = Some("Select exactly one part.".to_owned());
            return;
        };
        let Some(mesh) = self.snapshot_world_mesh(target_id) else {
            self.shell_ui.last_error = Some(format!("Failed to snapshot mesh for #{}", target_id.0));
            return;
        };
        let opts = self.shell_ui.to_options();
        if let Err(e) = validate_shell(&mesh, &opts) {
            self.shell_ui.last_error = Some(e.to_string());
            return;
        }
        let keep_original = self.shell_ui.keep_original;
        let label = match opts.kind {
            ShellKind::Hollow => "Hollow shell".to_owned(),
            ShellKind::Tpms(t) => format!("{} shell", t.display_name()),
            ShellKind::FillCavities => "Fill cavities".to_owned(),
        };
        self.shell_ui.last_error = None;
        self.spawn_calc_task_cancellable(&label, true, move |completed, total, cancel| {
            total.store(100, Ordering::Relaxed);
            match shell_mesh(&mesh, &opts, &cancel, |pct, _| {
                completed.store(usize::try_from(pct).unwrap_or(0), Ordering::Relaxed);
            }) {
                Ok(mesh) => CalcOutcome::ShellReady { mesh, target_id, keep_original },
                Err(e) => CalcOutcome::ShellFailed(e.to_string()),
            }
        });
    }
}
