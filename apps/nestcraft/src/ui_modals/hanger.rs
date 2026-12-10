use super::{centered_modal_window, segmented_enum};
use crate::app::*;
use nestcraft_core::hanger::{AmtHangerConfig, HangerStyle, create_amt_hanger};
use solidcraft_ui_kit::{Button, Segments, StatusTone, button, row, status_line};

#[derive(Debug, Clone)]
pub(crate) struct AmtHangerDialogState {
    pub(crate) open: bool,
    pub(crate) style: HangerStyle,
    pub(crate) hook_inner_diameter_mm: f32,
    pub(crate) ring_thickness_mm: f32,
    pub(crate) depth_mm: f32,
    pub(crate) stem_diameter_mm: f32,
    pub(crate) tip_diameter_mm: f32,
    pub(crate) stem_length_mm: f32,
    pub(crate) copies: usize,
    pub(crate) part_gap_mm: f32,
    pub(crate) group_name: String,
    pub(crate) last_error: Option<String>,
}

impl Default for AmtHangerDialogState {
    fn default() -> Self {
        let d = AmtHangerConfig::default();
        Self {
            open: false,
            style: d.style,
            hook_inner_diameter_mm: d.hook_inner_diameter_mm,
            ring_thickness_mm: d.ring_thickness_mm,
            depth_mm: d.depth_mm,
            stem_diameter_mm: d.stem_diameter_mm,
            tip_diameter_mm: d.tip_diameter_mm,
            stem_length_mm: d.stem_length_mm,
            copies: d.copies,
            part_gap_mm: d.part_gap_mm,
            group_name: String::new(),
            last_error: None,
        }
    }
}

impl AmtHangerDialogState {
    pub(crate) fn build_config(&self) -> AmtHangerConfig {
        AmtHangerConfig {
            style: self.style,
            hook_inner_diameter_mm: self.hook_inner_diameter_mm,
            ring_thickness_mm: self.ring_thickness_mm,
            depth_mm: self.depth_mm,
            stem_diameter_mm: self.stem_diameter_mm,
            tip_diameter_mm: self.tip_diameter_mm,
            stem_length_mm: self.stem_length_mm,
            copies: self.copies,
            part_gap_mm: self.part_gap_mm,
            group_name: self.group_name.clone(),
        }
    }
}

impl NestCraftApp {
    pub(crate) fn open_amt_hanger_dialog(&mut self) {
        if self.selected_set.is_empty() {
            self.status = "Select one or more parts to create an AMT blast hanger.".to_owned();
            return;
        }
        self.hanger_ui.last_error = None;
        self.hanger_ui.open = true;
    }

    pub(crate) fn apply_amt_hanger(&mut self) -> bool {
        let ids = self.ordered_selected_ids();
        if ids.is_empty() {
            self.hanger_ui.last_error = Some("No parts selected.".to_owned());
            return false;
        }
        let cfg = self.hanger_ui.build_config();
        self.push_undo();
        match create_amt_hanger(&mut self.job, &ids, &cfg) {
            Ok(res) => {
                self.select_instances(&res.created_instance_ids);
                self.mark_dirty();
                self.hanger_ui.open = false;
                self.hanger_ui.last_error = None;
                self.status = format!(
                    "Created AMT blast hanger with {} instance(s)",
                    res.created_instance_ids.len()
                );
                true
            }
            Err(e) => {
                self.undo_stack.pop();
                self.hanger_ui.last_error = Some(e.to_string());
                false
            }
        }
    }

    pub(crate) fn draw_amt_hanger_modal(&mut self, ctx: &egui::Context) {
        if !self.hanger_ui.open {
            return;
        }
        let mut open = self.hanger_ui.open;
        let mut create_now = false;
        let mut close_now = false;
        let sel_count = self.selected_set.len();

        centered_modal_window(ctx, "AMT Blast Hanger", &mut open)
            .default_width(390.0)
            .show(ctx, |ui| {
                if let Some(err) = &self.hanger_ui.last_error {
                    status_line(ui, err, StatusTone::Error);
                    ui.add_space(4.0);
                }
                row(ui, "Style", |ui| {
                    ui.push_id("hanger_style_seg", |ui| {
                        segmented_enum(
                            ui,
                            &mut self.hanger_ui.style,
                            &[
                                (HangerStyle::ClosedEyelet, "Closed Eyelet"),
                                (HangerStyle::OpenHook, "Open Hook"),
                            ],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        );
                    });
                });
                let mm_row = |ui: &mut egui::Ui, label: &str, val: &mut f32, min: f32, max: f32| {
                    row(ui, label, |ui| {
                        ui.add(
                            egui::DragValue::new(val)
                                .range(min..=max)
                                .speed(0.2)
                                .suffix(" mm"),
                        );
                    });
                };
                mm_row(ui, "Hook Inner Ø", &mut self.hanger_ui.hook_inner_diameter_mm, 2.0, 50.0);
                mm_row(ui, "Ring Thickness", &mut self.hanger_ui.ring_thickness_mm, 0.8, 20.0);
                mm_row(ui, "Ring Depth (Y)", &mut self.hanger_ui.depth_mm, 0.8, 20.0);
                mm_row(ui, "Stem Ø", &mut self.hanger_ui.stem_diameter_mm, 0.6, 15.0);
                mm_row(ui, "Tip Ø", &mut self.hanger_ui.tip_diameter_mm, 0.4, 15.0);
                mm_row(ui, "Stem Length", &mut self.hanger_ui.stem_length_mm, 1.0, 100.0);
                if sel_count == 1 {
                    row(ui, "Rack Copies", |ui| {
                        ui.add(
                            egui::DragValue::new(&mut self.hanger_ui.copies)
                                .range(1..=50)
                                .speed(0.2),
                        );
                    });
                    if self.hanger_ui.copies > 1 {
                        mm_row(ui, "Part Gap", &mut self.hanger_ui.part_gap_mm, 0.0, 100.0);
                    }
                }
                row(ui, "Group Name", |ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.hanger_ui.group_name)
                            .hint_text("Auto (AMT Hanger #...)")
                            .desired_width(180.0),
                    );
                });

                ui.separator();
                ui.horizontal(|ui| {
                    if button(ui, "Create AMT Hanger", Button::Primary).clicked() {
                        create_now = true;
                    }
                    if button(ui, "Close", Button::Small).clicked() {
                        close_now = true;
                    }
                });
            });

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            close_now = true;
        }
        if create_now {
            self.apply_amt_hanger();
        } else if close_now || !open {
            self.hanger_ui.open = false;
        }
    }
}
