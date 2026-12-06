//! 3D Part Text Labeling Studio: isolated part viewport, multiline template & running serials,
//! font catalog (bundled IBM Plex + system fonts + custom TTF/OTF), global XYZ snap, and Extrude/Subtract.

use std::collections::HashSet;
use std::path::PathBuf;

use crate::app::{NestCraftApp, distribute_compact_grid};
use crate::viewport;
use nestcraft_core::label::{
    GlobalAxisSide, LabelConfig, LabelOperation, LabelPlacement, LabelTemplate, PickedAnchor,
    apply_labels_to_instances,
};
use nestcraft_core::model::InstanceId;
use nestcraft_core::text_mesh::TextAlign;
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Surface};
use solidcraft_ui_kit::{
    Button, Segments, StatusTone, button, checkbox_row, row, segmented, status_line,
};
use solidcraft_viewport::Camera;

#[derive(Debug, Clone)]
pub(crate) enum FontSource {
    BundledPlexSans,
    BundledPlexMono,
    File { path: PathBuf, index: u32 },
}

#[derive(Debug, Clone)]
pub(crate) struct FontEntry {
    pub(crate) display_name: String,
    pub(crate) source: FontSource,
}

#[derive(Debug, Clone)]
pub(crate) struct LabelUiState {
    pub(crate) open: bool,
    pub(crate) target_instance_ids: Vec<InstanceId>,
    pub(crate) active_preview_idx: usize,
    pub(crate) prev_camera: Option<Camera>,
    pub(crate) hud_rect: Option<egui::Rect>,
    pub(crate) show_preview: bool,
    pub(crate) single_copies: usize,
    pub(crate) single_gap_mm: f32,
    pub(crate) template_pattern: String,
    pub(crate) serial_start: i64,
    pub(crate) serial_step: i64,
    pub(crate) serial_padding: usize,
    pub(crate) operation_idx: usize,
    pub(crate) fast_shell_merge: bool,
    pub(crate) height_mm: f32,
    pub(crate) depth_mm: f32,
    pub(crate) letter_spacing: f32,
    pub(crate) line_spacing: f32,
    pub(crate) align_idx: usize,
    pub(crate) font_weight: f32,
    pub(crate) placement_mode_idx: usize,
    pub(crate) global_side: GlobalAxisSide,
    pub(crate) picked_world_point: Option<[f32; 3]>,
    pub(crate) picked_world_normal: Option<[f32; 3]>,
    pub(crate) picked_face_center: Option<[f32; 3]>,
    pub(crate) picked_instance_id: Option<InstanceId>,
    pub(crate) snap_to_global_xyz: bool,
    pub(crate) picked_anchor_idx: usize,
    pub(crate) rotation_deg: f32,
    pub(crate) offset_uv_mm: [f32; 2],
    pub(crate) fonts_loaded: bool,
    pub(crate) font_entries: Vec<FontEntry>,
    pub(crate) selected_font_idx: usize,
    pub(crate) font_search: String,
    cached_font_idx: Option<usize>,
    cached_font_bytes: Option<Vec<u8>>,
}

impl Default for LabelUiState {
    fn default() -> Self {
        Self {
            open: false,
            target_instance_ids: Vec::new(),
            active_preview_idx: 0,
            prev_camera: None,
            hud_rect: None,
            show_preview: true,
            single_copies: 1,
            single_gap_mm: 4.0,
            template_pattern: "SN-{serial:03}".to_owned(),
            serial_start: 1,
            serial_step: 1,
            serial_padding: 3,
            operation_idx: 0,
            fast_shell_merge: false,
            height_mm: 5.0,
            depth_mm: 0.6,
            letter_spacing: 1.0,
            line_spacing: 1.25,
            align_idx: 1,
            font_weight: 600.0,
            placement_mode_idx: 0,
            global_side: GlobalAxisSide::PosZ,
            picked_world_point: None,
            picked_world_normal: None,
            picked_face_center: None,
            picked_instance_id: None,
            snap_to_global_xyz: true,
            picked_anchor_idx: 0,
            rotation_deg: 0.0,
            offset_uv_mm: [0.0, 0.0],
            fonts_loaded: false,
            font_entries: vec![
                FontEntry {
                    display_name: "IBM Plex Sans (Bundled)".to_owned(),
                    source: FontSource::BundledPlexSans,
                },
                FontEntry {
                    display_name: "IBM Plex Mono (Bundled)".to_owned(),
                    source: FontSource::BundledPlexMono,
                },
            ],
            selected_font_idx: 0,
            font_search: String::new(),
            cached_font_idx: None,
            cached_font_bytes: None,
        }
    }
}

impl LabelUiState {
    /// Currently isolated `(InstanceId, batch_index)` in the Label Studio viewport.
    pub(crate) fn active_target(&self) -> Option<(InstanceId, usize)> {
        if self.target_instance_ids.is_empty() {
            return None;
        }
        let idx = self
            .active_preview_idx
            .min(self.target_instance_ids.len().saturating_sub(1));
        Some((self.target_instance_ids[idx], idx))
    }

    /// Lazily enumerate installed system fonts via `fontdb` once when the studio first opens.
    pub(crate) fn ensure_fonts_loaded(&mut self) {
        if self.fonts_loaded {
            return;
        }
        self.fonts_loaded = true;

        let mut db = fontdb::Database::new();
        db.load_system_fonts();

        let mut seen: HashSet<String> = HashSet::new();
        let mut system_entries: Vec<FontEntry> = Vec::new();
        for face in db.faces() {
            let fontdb::Source::File(ref path) = face.source else {
                continue;
            };
            let Some((family, _)) = face.families.first() else {
                continue;
            };
            let style_suffix = match (face.weight.0 >= 600, face.style) {
                (true, fontdb::Style::Italic | fontdb::Style::Oblique) => " Bold Italic",
                (true, fontdb::Style::Normal) => " Bold",
                (false, fontdb::Style::Italic | fontdb::Style::Oblique) => " Italic",
                (false, fontdb::Style::Normal) => "",
            };
            let display_name = format!("{family}{style_suffix}");
            if seen.insert(display_name.to_ascii_lowercase()) {
                system_entries.push(FontEntry {
                    display_name,
                    source: FontSource::File {
                        path: path.clone(),
                        index: face.index,
                    },
                });
            }
        }
        system_entries.sort_by_key(|a| a.display_name.to_ascii_lowercase());
        self.font_entries.extend(system_entries);
    }

    /// Resolve the active font's `(bytes, face_index)`.
    pub(crate) fn active_font_bytes(&mut self) -> (Option<&[u8]>, u32) {
        let idx = self
            .selected_font_idx
            .min(self.font_entries.len().saturating_sub(1));
        let Some(entry) = self.font_entries.get(idx) else {
            return (Some(solidcraft_look::fonts::PLEX_SANS), 0);
        };
        match &entry.source {
            FontSource::BundledPlexSans => (Some(solidcraft_look::fonts::PLEX_SANS), 0),
            FontSource::BundledPlexMono => (Some(solidcraft_look::fonts::PLEX_MONO), 0),
            FontSource::File { path, index } => {
                let face_index = *index;
                if self.cached_font_idx != Some(idx) {
                    self.cached_font_bytes = std::fs::read(path).ok();
                    self.cached_font_idx = Some(idx);
                }
                (self.cached_font_bytes.as_deref(), face_index)
            }
        }
    }

    /// Build a [`LabelConfig`] reflecting current UI controls.
    pub(crate) fn build_config(&self, font_index: u32) -> LabelConfig {
        let template = LabelTemplate {
            pattern: self.template_pattern.clone(),
            serial_start: self.serial_start,
            serial_step: self.serial_step,
            serial_padding: self.serial_padding,
        };
        let operation = if self.operation_idx == 0 {
            LabelOperation::Extrude {
                fast_shell_merge: self.fast_shell_merge,
            }
        } else {
            LabelOperation::Subtract
        };
        let align = match self.align_idx {
            0 => TextAlign::Left,
            2 => TextAlign::Right,
            _ => TextAlign::Center,
        };
        let placement = if self.placement_mode_idx == 1
            && let (Some(pt), Some(n), Some(fc)) = (
                self.picked_world_point,
                self.picked_world_normal,
                self.picked_face_center,
            ) {
            LabelPlacement::PickedSurface {
                world_point: pt,
                world_normal: n,
                face_center: fc,
                snap_to_global_xyz: self.snap_to_global_xyz,
                anchor: if self.picked_anchor_idx == 1 {
                    PickedAnchor::FaceCenter
                } else {
                    PickedAnchor::ClickPosition
                },
            }
        } else {
            LabelPlacement::GlobalSide(self.global_side)
        };

        LabelConfig {
            template,
            operation,
            height_mm: self.height_mm,
            depth_mm: self.depth_mm,
            letter_spacing: self.letter_spacing,
            line_spacing: self.line_spacing,
            align,
            font_weight: self.font_weight,
            font_index,
            rotation_deg: self.rotation_deg,
            offset_uv_mm: self.offset_uv_mm,
            placement,
        }
    }
}

impl NestCraftApp {
    pub(crate) fn open_labels_dialog(&mut self) {
        let selected_ids: Vec<InstanceId> = self
            .job
            .instances
            .iter()
            .filter(|i| self.selected_set.contains(&i.id))
            .map(|i| i.id)
            .collect();
        if selected_ids.is_empty() {
            self.status = "Select at least one part to label.".to_owned();
            return;
        }
        if self.error_inspect.is_some() {
            self.close_error_inspection();
        }
        if self.sprue_ui.open {
            self.close_sprue_studio();
        }
        if self.measure_ui.open {
            self.close_measure_studio();
        }
        self.rotate_gizmo_open = false;
        self.drag_state = None;
        self.rotate_drag = None;
        self.clear_align_face_mode();
        self.zoom_rect_mode = false;
        self.zoom_rect = None;

        if !self.label_ui.open {
            self.label_ui.prev_camera = Some(self.camera);
        }
        self.label_ui.ensure_fonts_loaded();
        self.label_ui.target_instance_ids = selected_ids;
        self.label_ui.active_preview_idx = 0;
        self.label_ui.show_preview = true;
        self.label_ui.single_copies = 1;
        self.label_ui.open = true;
        self.frame_active_label_part();
        self.mark_dirty();
        self.status = "Part Label Studio opened (Esc to exit).".to_owned();
    }

    pub(crate) fn close_labels_studio(&mut self) {
        if !self.label_ui.open {
            return;
        }
        if let Some(prev_cam) = self.label_ui.prev_camera.take() {
            self.camera = prev_cam;
        }
        self.label_ui.open = false;
        self.label_ui.hud_rect = None;
        self.clear_align_face_mode();
        self.mark_dirty();
        self.status = "Exited Part Label Studio.".to_owned();
    }

    pub(crate) fn frame_active_label_part(&mut self) {
        let Some((active_iid, _)) = self.label_ui.active_target() else {
            return;
        };
        if let Some(inst) = self.job.instances.iter().find(|i| i.id == active_iid)
            && let Some(proto) = self.job.part(inst.part_id)
        {
            let wb = proto.mesh.world_bounds(&inst.transform);
            viewport::frame_camera_on_bounds(&mut self.camera, wb, 1.35);
        }
    }

    pub(crate) fn draw_labels_modal(&mut self, ctx: &egui::Context) {
        if !self.label_ui.open {
            return;
        }
        // Keep only instances that still exist in the job.
        self.label_ui
            .target_instance_ids
            .retain(|id| self.job.instances.iter().any(|i| i.id == *id));
        if self.label_ui.target_instance_ids.is_empty() {
            self.close_labels_studio();
            return;
        }

        let selected_ids = self.label_ui.target_instance_ids.clone();
        let mut open = self.label_ui.open;
        let mut apply = false;
        let mut exit = false;
        let mut browse_font = false;
        let mut preview_changed = false;

        let content = ctx.content_rect();
        let anchor_pos = egui::pos2(content.right() - 16.0, content.top() + 92.0);

        Container::new(ctx, Surface::Window)
            .window("Part Text Labels")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .movable(true)
            .pivot(egui::Align2::RIGHT_TOP)
            .default_pos(anchor_pos)
            .show(ctx, |ui| {
                // --- Multiline Text & Serial Template ---
                row(ui, "Text / Template", |ui| {
                    let resp = ui
                        .add(
                            egui::TextEdit::multiline(&mut self.label_ui.template_pattern)
                                .desired_rows(3)
                                .desired_width(220.0)
                                .hint_text("Line 1\nSN-{serial:03}"),
                        )
                        .backing_on_hover_text(
                            "Press Enter for new lines. Tokens: {serial}, {serial:03}, {n}, {part}, {id}",
                        );
                    if resp.changed() {
                        preview_changed = true;
                    }
                });

                row(ui, "Insert Token", |ui| {
                    ui.horizontal(|ui| {
                        for (lbl, tok) in [
                            ("+ {serial:03}", "{serial:03}"),
                            ("+ {n}", "{n}"),
                            ("+ {part}", "{part}"),
                            ("+ {id}", "{id}"),
                        ] {
                            if button(ui, lbl, Button::Small).clicked() {
                                self.label_ui.template_pattern.push_str(tok);
                                preview_changed = true;
                            }
                        }
                    });
                });

                let tpl = LabelTemplate {
                    pattern: self.label_ui.template_pattern.clone(),
                    serial_start: self.label_ui.serial_start,
                    serial_step: self.label_ui.serial_step,
                    serial_padding: self.label_ui.serial_padding,
                };
                if tpl.has_serial_token() {
                    row(ui, "Serial", |ui| {
                        ui.horizontal(|ui| {
                            ui.label("Start");
                            if ui
                                .add(
                                    egui::DragValue::new(&mut self.label_ui.serial_start)
                                        .range(-999_999..=999_999)
                                        .speed(1.0),
                                )
                                .changed()
                            {
                                preview_changed = true;
                            }
                            ui.label("Step");
                            if ui
                                .add(
                                    egui::DragValue::new(&mut self.label_ui.serial_step)
                                        .range(-1000..=1000)
                                        .speed(1.0),
                                )
                                .changed()
                            {
                                preview_changed = true;
                            }
                            ui.label("Pad");
                            if ui
                                .add(
                                    egui::DragValue::new(&mut self.label_ui.serial_padding)
                                        .range(1..=8)
                                        .speed(0.2),
                                )
                                .changed()
                            {
                                preview_changed = true;
                            }
                        });
                    });
                }

                // Live resolved preview summary (single-line compact representation using ↵ for newlines)
                let single_selected = selected_ids.len() == 1;
                let effective_total = if single_selected {
                    self.label_ui.single_copies.max(1)
                } else {
                    selected_ids.len()
                };
                if single_selected {
                    row(ui, "Copies", |ui| {
                        ui.horizontal(|ui| {
                            ui.add(
                                egui::DragValue::new(&mut self.label_ui.single_copies)
                                    .range(1..=200)
                                    .speed(0.2)
                                    .prefix("×"),
                            );
                            for preset in [1usize, 4, 6, 9, 12] {
                                let lbl = if preset == 1 {
                                    "1".to_owned()
                                } else {
                                    format!("×{preset}")
                                };
                                let tone = if self.label_ui.single_copies == preset {
                                    Button::Primary
                                } else {
                                    Button::Small
                                };
                                if button(ui, lbl, tone).clicked() {
                                    self.label_ui.single_copies = preset;
                                }
                            }
                        });
                    });
                    if self.label_ui.single_copies > 1 {
                        let grid = distribute_compact_grid(
                            self.label_ui.single_copies,
                            [true, true, false],
                        );
                        row(ui, "Part Gap", |ui| {
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.label_ui.single_gap_mm)
                                        .range(0.0..=50.0)
                                        .speed(0.25)
                                        .suffix(" mm"),
                                );
                                status_line(
                                    ui,
                                    &format!("Grid: {} × {} × {}", grid[0], grid[1], grid[2]),
                                    StatusTone::Dim,
                                );
                            });
                        });
                    }
                }

                let preview_parts: Vec<String> = (0..effective_total.min(3))
                    .map(|idx| {
                        let iid = selected_ids
                            .get(idx)
                            .copied()
                            .unwrap_or(selected_ids[0]);
                        let pname = self
                            .job
                            .instances
                            .iter()
                            .find(|i| i.id == iid)
                            .and_then(|i| self.job.part(i.part_id))
                            .map(|p| p.name.as_str())
                            .unwrap_or("Part");
                        let resolved = tpl.resolve(idx, pname, iid).replace('\n', " ↵ ");
                        format!("\"{resolved}\"")
                    })
                    .collect();
                let more = if effective_total > 3 {
                    format!(" … ({effective_total} total)")
                } else {
                    String::new()
                };
                status_line(
                    ui,
                    &format!("Preview: {}{more}", preview_parts.join(", ")),
                    StatusTone::Dim,
                );

                ui.separator();

                // --- Font & Size ---
                let current_font_name = self
                    .label_ui
                    .font_entries
                    .get(self.label_ui.selected_font_idx)
                    .map(|e| e.display_name.clone())
                    .unwrap_or_else(|| "IBM Plex Sans (Bundled)".to_owned());

                row(ui, "Font", |ui| {
                    ui.horizontal(|ui| {
                        egui::ComboBox::from_id_salt("nestcraft_label_font_combo")
                            .width(185.0)
                            .selected_text(&current_font_name)
                            .show_ui(ui, |ui| {
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.label_ui.font_search)
                                        .hint_text("Filter fonts...")
                                        .desired_width(175.0),
                                );
                                ui.separator();
                                let needle = self.label_ui.font_search.trim().to_ascii_lowercase();
                                egui::ScrollArea::vertical().max_height(220.0).show(ui, |ui| {
                                    for (idx, entry) in self.label_ui.font_entries.iter().enumerate() {
                                        if !needle.is_empty()
                                            && !entry
                                                .display_name
                                                .to_ascii_lowercase()
                                                .contains(&needle)
                                        {
                                            continue;
                                        }
                                        if ui
                                            .selectable_label(
                                                self.label_ui.selected_font_idx == idx,
                                                &entry.display_name,
                                            )
                                            .clicked()
                                        {
                                            self.label_ui.selected_font_idx = idx;
                                            self.label_ui.cached_font_idx = None;
                                            preview_changed = true;
                                        }
                                    }
                                });
                            });
                        if button(ui, "Load...", Button::Small)
                            .backing_on_hover_text("Load a custom .ttf or .otf font file")
                            .clicked()
                        {
                            browse_font = true;
                        }
                    });
                });

                row(ui, "Size / Depth", |ui| {
                    ui.horizontal(|ui| {
                        ui.label("Height");
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.label_ui.height_mm)
                                    .range(1.0..=200.0)
                                    .speed(0.2)
                                    .suffix(" mm"),
                            )
                            .changed()
                        {
                            preview_changed = true;
                        }
                        ui.label("Depth");
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.label_ui.depth_mm)
                                    .range(0.1..=20.0)
                                    .speed(0.05)
                                    .suffix(" mm"),
                            )
                            .changed()
                        {
                            preview_changed = true;
                        }
                    });
                });

                row(ui, "Spacing", |ui| {
                    ui.horizontal(|ui| {
                        ui.label("Char");
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.label_ui.letter_spacing)
                                    .range(0.7..=2.5)
                                    .speed(0.02)
                                    .suffix("×"),
                            )
                            .changed()
                        {
                            preview_changed = true;
                        }
                        ui.label("Line");
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.label_ui.line_spacing)
                                    .range(0.9..=2.5)
                                    .speed(0.02)
                                    .suffix("×"),
                            )
                            .changed()
                        {
                            preview_changed = true;
                        }
                    });
                });

                if self.label_ui.template_pattern.contains('\n') {
                    let prev_align = self.label_ui.align_idx;
                    row(ui, "Align", |ui| {
                        ui.push_id("label_align_seg", |ui| {
                            segmented(
                                ui,
                                &mut self.label_ui.align_idx,
                                &["Left", "Center", "Right"],
                                Segments {
                                    dense: true,
                                    ..Default::default()
                                },
                            )
                        })
                        .inner
                    });
                    if self.label_ui.align_idx != prev_align {
                        preview_changed = true;
                    }
                }

                ui.separator();

                // --- Operation (Extrude vs Subtract) ---
                let prev_op = self.label_ui.operation_idx;
                row(ui, "Operation", |ui| {
                    ui.push_id("label_op_seg", |ui| {
                        segmented(
                            ui,
                            &mut self.label_ui.operation_idx,
                            &["Extrude (Emboss)", "Subtract (Engrave)"],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    })
                    .inner
                });
                if self.label_ui.operation_idx != prev_op {
                    preview_changed = true;
                }

                if self.label_ui.operation_idx == 0
                    && checkbox_row(
                        ui,
                        "label_fast_merge",
                        "Fast Shell Merge (skip boolean union)",
                        self.label_ui.fast_shell_merge,
                    )
                {
                    self.label_ui.fast_shell_merge = !self.label_ui.fast_shell_merge;
                }

                ui.separator();

                // --- Placement & Global XYZ Snap ---
                let prev_place = self.label_ui.placement_mode_idx;
                row(ui, "Placement", |ui| {
                    ui.push_id("label_place_seg", |ui| {
                        segmented(
                            ui,
                            &mut self.label_ui.placement_mode_idx,
                            &["Global XYZ Side", "Pick on Part"],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    })
                    .inner
                });
                if self.label_ui.placement_mode_idx != prev_place {
                    preview_changed = true;
                }

                if self.label_ui.placement_mode_idx == 0 {
                    row(ui, "Global Side", |ui| {
                        ui.vertical(|ui| {
                            ui.horizontal(|ui| {
                                for side in [
                                    GlobalAxisSide::PosZ,
                                    GlobalAxisSide::NegZ,
                                    GlobalAxisSide::NegY,
                                ] {
                                    let tone = if self.label_ui.global_side == side {
                                        Button::Primary
                                    } else {
                                        Button::Small
                                    };
                                    if button(ui, side.label(), tone).clicked() {
                                        self.label_ui.global_side = side;
                                        preview_changed = true;
                                    }
                                }
                            });
                            ui.horizontal(|ui| {
                                for side in [
                                    GlobalAxisSide::PosY,
                                    GlobalAxisSide::PosX,
                                    GlobalAxisSide::NegX,
                                ] {
                                    let tone = if self.label_ui.global_side == side {
                                        Button::Primary
                                    } else {
                                        Button::Small
                                    };
                                    if button(ui, side.label(), tone).clicked() {
                                        self.label_ui.global_side = side;
                                        preview_changed = true;
                                    }
                                }
                            });
                        });
                    });
                } else {
                    if let Some(pt) = self.label_ui.picked_world_point {
                        status_line(
                            ui,
                            &format!(
                                "Picked: X {:.1}, Y {:.1}, Z {:.1} mm (click part to move)",
                                pt[0], pt[1], pt[2]
                            ),
                            StatusTone::Dim,
                        );
                    } else {
                        status_line(
                            ui,
                            "Click anywhere on the isolated part to place the label.",
                            StatusTone::Warning,
                        );
                    }

                    if checkbox_row(
                        ui,
                        "label_snap_xyz",
                        "Snap orientation to Global XYZ",
                        self.label_ui.snap_to_global_xyz,
                    ) {
                        self.label_ui.snap_to_global_xyz = !self.label_ui.snap_to_global_xyz;
                        preview_changed = true;
                    }

                    let prev_anchor = self.label_ui.picked_anchor_idx;
                    row(ui, "Anchor", |ui| {
                        ui.push_id("label_anchor_seg", |ui| {
                            segmented(
                                ui,
                                &mut self.label_ui.picked_anchor_idx,
                                &["Click Position", "Center on Face"],
                                Segments {
                                    dense: true,
                                    ..Default::default()
                                },
                            )
                        })
                        .inner
                    });
                    if self.label_ui.picked_anchor_idx != prev_anchor {
                        preview_changed = true;
                    }
                }

                row(ui, "Rotation", |ui| {
                    ui.horizontal(|ui| {
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.label_ui.rotation_deg)
                                    .range(-360.0..=360.0)
                                    .speed(1.0)
                                    .suffix("°"),
                            )
                            .changed()
                        {
                            preview_changed = true;
                        }
                        for deg in [0.0_f32, 90.0, 180.0, 270.0] {
                            let tone = if (self.label_ui.rotation_deg - deg).abs() < 0.5 {
                                Button::Primary
                            } else {
                                Button::Small
                            };
                            if button(ui, format!("{deg:.0}°"), tone).clicked() {
                                self.label_ui.rotation_deg = deg;
                                preview_changed = true;
                            }
                        }
                    });
                });

                row(ui, "Offset U / V", |ui| {
                    ui.horizontal(|ui| {
                        ui.label("U");
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.label_ui.offset_uv_mm[0])
                                    .range(-500.0..=500.0)
                                    .speed(0.25)
                                    .suffix(" mm"),
                            )
                            .changed()
                        {
                            preview_changed = true;
                        }
                        ui.label("V");
                        if ui
                            .add(
                                egui::DragValue::new(&mut self.label_ui.offset_uv_mm[1])
                                    .range(-500.0..=500.0)
                                    .speed(0.25)
                                    .suffix(" mm"),
                            )
                            .changed()
                        {
                            preview_changed = true;
                        }
                        if (self.label_ui.offset_uv_mm[0].abs() > 1e-3
                            || self.label_ui.offset_uv_mm[1].abs() > 1e-3)
                            && button(ui, "Reset", Button::Small).clicked()
                        {
                            self.label_ui.offset_uv_mm = [0.0, 0.0];
                            preview_changed = true;
                        }
                    });
                });

                if checkbox_row(
                    ui,
                    "label_show_preview",
                    "Show 3D Label Preview",
                    self.label_ui.show_preview,
                ) {
                    self.label_ui.show_preview = !self.label_ui.show_preview;
                    self.mark_dirty();
                }

                ui.separator();
                ui.horizontal(|ui| {
                    let apply_lbl = if effective_total > 1 {
                        if single_selected {
                            format!("Multiply ×{effective_total} & Apply")
                        } else {
                            format!("Apply to {effective_total} Parts")
                        }
                    } else {
                        "Apply Label".to_owned()
                    };
                    if button(ui, &apply_lbl, Button::Primary).clicked() {
                        apply = true;
                    }
                    if button(ui, "Done (Esc)", Button::Small).clicked() {
                        exit = true;
                    }
                });
            });

        if browse_font
            && let Some(path) = rfd::FileDialog::new()
                .add_filter("Font Files", &["ttf", "otf", "ttc"])
                .pick_file()
        {
            let name = path
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("Custom Font")
                .to_owned();
            let new_idx = self.label_ui.font_entries.len();
            self.label_ui.font_entries.push(FontEntry {
                display_name: format!("{name} (Custom)"),
                source: FontSource::File { path, index: 0 },
            });
            self.label_ui.selected_font_idx = new_idx;
            self.label_ui.cached_font_idx = None;
            preview_changed = true;
        }

        if preview_changed {
            self.label_ui.show_preview = true;
            self.mark_dirty();
        }

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            exit = true;
        }

        if apply {
            self.apply_labels_to_selected(&selected_ids);
        } else if exit || !open {
            self.close_labels_studio();
        }
    }

    pub(crate) fn apply_labels_to_selected(&mut self, selected_ids: &[InstanceId]) {
        if selected_ids.is_empty() {
            return;
        }
        let (font_bytes_owned, font_index) = {
            let (bytes, idx) = self.label_ui.active_font_bytes();
            (bytes.map(|b| b.to_vec()), idx)
        };
        let cfg = self.label_ui.build_config(font_index);

        self.push_undo();

        let mut target_ids = selected_ids.to_vec();
        if target_ids.len() == 1 && self.label_ui.single_copies > 1 {
            let primary = target_ids[0];
            let copies = self.label_ui.single_copies;
            let grid_counts = distribute_compact_grid(copies, [true, true, false]);
            let gap = [self.label_ui.single_gap_mm.max(0.0); 3];
            match self.job.duplicate_instance_grid(
                primary,
                grid_counts,
                gap,
                Some(copies.saturating_sub(1)),
            ) {
                Ok(extra) => target_ids.extend(extra),
                Err(e) => {
                    self.undo_stack.pop();
                    self.status = format!("Multiply failed: {e}");
                    return;
                }
            }
        }

        match apply_labels_to_instances(
            &mut self.job,
            &target_ids,
            &cfg,
            font_bytes_owned.as_deref(),
        ) {
            Ok(summary) => {
                for pid in &summary.touched_part_ids {
                    self.scene_cache.parts.remove(pid);
                    self.manifold_cache.remove(pid);
                    self.part_thumbs.remove(pid);
                }
                if target_ids.len() > selected_ids.len() {
                    self.selected_set.clear();
                    for &id in &target_ids {
                        self.selected_set.insert(id);
                    }
                    self.selected = target_ids.first().copied();
                    self.label_ui.target_instance_ids = target_ids;
                    self.label_ui.active_preview_idx = 0;
                    self.label_ui.single_copies = 1;
                }
                // Hide the overlay preview so the real engraved/extruded geometry is immediately visible.
                self.label_ui.show_preview = false;
                self.mark_dirty();
                let op_word = match cfg.operation {
                    LabelOperation::Extrude { .. } => "Extruded",
                    LabelOperation::Subtract => "Subtracted",
                };
                let fb = if summary.fallback_merge_count > 0 {
                    format!(" ({} fast-merged)", summary.fallback_merge_count)
                } else {
                    String::new()
                };
                self.status = format!(
                    "{op_word} label on {} part(s){fb}: {}",
                    summary.labeled_count,
                    summary
                        .applied_texts
                        .iter()
                        .take(3)
                        .map(|s| s.replace('\n', " ↵ "))
                        .collect::<Vec<_>>()
                        .join(", ")
                );
            }
            Err(e) => {
                self.undo_stack.pop();
                self.status = format!("Labeling failed: {e}");
            }
        }
    }
}
