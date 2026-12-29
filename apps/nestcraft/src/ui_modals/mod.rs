//! Draggable modal dialogs and drag-and-drop overlay.

pub(crate) mod boolean;
mod cleaning_sheet;
pub(crate) mod compare;
pub(crate) mod compensate;
pub(crate) mod detail_image;
pub(crate) mod edit_mesh;
mod failed_print;
pub(crate) mod firewall;
mod gravity_settle;
pub(crate) mod hanger;
pub(crate) mod labels;
mod library;
pub(crate) mod measure;
pub(crate) mod move_face;
mod nest2d;
mod nest3d;
pub(crate) mod nest3d_profiler;
mod overlays;
pub(crate) mod preview;
pub(crate) mod quote_search;
pub(crate) mod quoting_db;
pub(crate) mod reduce_mesh;
pub(crate) mod replace_part;
mod report;
pub(crate) mod shell;
mod sinterbox;
pub(crate) mod split;
pub(crate) mod sprue;
pub(crate) mod time_learning;
mod transform;
mod update;

use nestcraft_core::label::GlobalAxisSide;
use crate::app::distribute_compact_grid;
use solidcraft_ui_kit::container::{Container, Surface};
use solidcraft_ui_kit::{Button, Segments, StatusTone, button, checkbox_row, row, segmented, status_line};

fn unified_popup_frame(ctx: &egui::Context) -> egui::Frame {
    let t = solidcraft_theme::Tokens::get();
    Container::new(ctx, Surface::Window)
        .edge_frame(t.panel)
        .stroke(egui::Stroke::new(1.0, t.border))
        .corner_radius(t.radius_xl)
        .inner_margin(egui::Margin::symmetric(14, 12))
}

fn unified_popup_title(title: impl Into<egui::WidgetText>) -> egui::WidgetText {
    let t = solidcraft_theme::Tokens::get();
    match title.into() {
        egui::WidgetText::RichText(rt) => egui::WidgetText::RichText(rt),
        other => egui::RichText::new(other.text())
            .strong()
            .size(t.font_subtitle)
            .color(t.form_ink)
            .into(),
    }
}

pub(super) fn centered_modal_window<'a>(
    ctx: &egui::Context,
    title: impl Into<egui::WidgetText>,
    open: &'a mut bool,
) -> egui::Window<'a> {
    centered_progress_window(ctx, title).open(open)
}

pub(crate) fn floating_tool_window<'a>(
    ctx: &egui::Context,
    title: impl Into<egui::WidgetText>,
    open: &'a mut bool,
    top_offset: f32,
) -> egui::Window<'a> {
    let content = ctx.content_rect();
    Container::new(ctx, Surface::Window)
        .window(unified_popup_title(title))
        .frame(unified_popup_frame(ctx))
        .open(open)
        .collapsible(false)
        .resizable(false)
        .title_bar(true)
        .movable(true)
        .pivot(egui::Align2::RIGHT_TOP)
        .default_pos(egui::pos2(content.right() - 16.0, content.top() + top_offset))
}

/// Standardized dialog button bar: separator + right-aligned Primary action and secondary Cancel/Close.
pub(super) fn modal_action_footer(
    ui: &mut egui::Ui,
    primary_label: &str,
    primary_enabled: bool,
    cancel_label: &str,
) -> (bool, bool) {
    let mut primary = false;
    let mut cancel = false;
    ui.add_space(6.0);
    ui.separator();
    ui.add_space(4.0);
    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
        if ui
            .add_enabled_ui(primary_enabled, |ui| button(ui, primary_label, Button::Primary))
            .inner
            .clicked()
        {
            primary = true;
        }
        if button(ui, cancel_label, Button::Small).clicked() {
            cancel = true;
        }
    });
    (primary, cancel)
}

/// Standardized single-button Close footer for read-only or list modals.
pub(super) fn modal_close_footer(ui: &mut egui::Ui, label: &str) -> bool {
    let mut closed = false;
    ui.add_space(6.0);
    ui.separator();
    ui.add_space(4.0);
    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
        if button(ui, label, Button::Small).clicked() {
            closed = true;
        }
    });
    closed
}

pub(crate) fn dense_segmented_row(
    ui: &mut egui::Ui,
    id_salt: &str,
    label: &str,
    idx: &mut usize,
    labels: &[&str],
) -> bool {
    let prev = *idx;
    row(ui, label, |ui| {
        ui.push_id(id_salt, |ui| {
            segmented(
                ui,
                idx,
                labels,
                Segments {
                    dense: true,
                    ..Default::default()
                },
            )
        })
        .inner
    });
    *idx != prev
}

pub(crate) fn segmented_enum<T: Copy + PartialEq>(
    ui: &mut egui::Ui,
    value: &mut T,
    options: &[(T, &str)],
    style: Segments,
) -> bool {
    let mut idx = options
        .iter()
        .position(|(v, _)| *v == *value)
        .unwrap_or(0);
    let labels: Vec<&str> = options.iter().map(|(_, lbl)| *lbl).collect();
    if segmented(ui, &mut idx, &labels, style)
        && let Some((chosen, _)) = options.get(idx)
    {
        *value = *chosen;
        return true;
    }
    false
}

pub(crate) fn global_side_picker(
    ui: &mut egui::Ui,
    current: &mut GlobalAxisSide,
    rows: &[[GlobalAxisSide; 3]; 2],
) -> bool {
    let mut changed = false;
    row(ui, "Global Side", |ui| {
        ui.vertical(|ui| {
            for side_row in rows {
                ui.horizontal(|ui| {
                    for &side in side_row {
                        let tone = if *current == side {
                            Button::Primary
                        } else {
                            Button::Small
                        };
                        if button(ui, side.label(), tone).clicked() {
                            *current = side;
                            changed = true;
                        }
                    }
                });
            }
        });
    });
    changed
}

pub(crate) fn copies_preset_row(
    ui: &mut egui::Ui,
    copies: &mut usize,
    presets: &[usize],
) -> bool {
    let mut changed = false;
    row(ui, "Copies", |ui| {
        ui.horizontal(|ui| {
            if ui
                .add(
                    egui::DragValue::new(copies)
                        .range(1..=200)
                        .speed(0.2)
                        .prefix("×"),
                )
                .changed()
            {
                changed = true;
            }
            for &preset in presets {
                let lbl = if preset == 1 {
                    "1".to_owned()
                } else {
                    format!("×{preset}")
                };
                let tone = if *copies == preset {
                    Button::Primary
                } else {
                    Button::Small
                };
                if button(ui, &lbl, tone).clicked() {
                    *copies = preset;
                    changed = true;
                }
            }
        });
    });
    changed
}

pub(super) fn dense_segmented_enum_row<T: Copy + PartialEq>(
    ui: &mut egui::Ui,
    id_salt: &str,
    label: &str,
    value: &mut T,
    options: &[(T, &str)],
) -> bool {
    let mut changed = false;
    row(ui, label, |ui| {
        ui.push_id(id_salt, |ui| {
            changed = segmented_enum(
                ui,
                value,
                options,
                Segments {
                    dense: true,
                    ..Default::default()
                },
            );
        });
    });
    changed
}

pub(super) fn toggle_row(ui: &mut egui::Ui, id: &str, label: &str, val: &mut bool) -> bool {
    if checkbox_row(ui, id, label, *val) {
        *val = !*val;
        true
    } else {
        false
    }
}

pub(super) fn tooltip_toggle_row(
    ui: &mut egui::Ui,
    id: &str,
    label: &str,
    tooltip: &str,
    val: &mut bool,
) -> bool {
    if solidcraft_ui_kit::with_row_label_tooltip(ui, tooltip, |ui| checkbox_row(ui, id, label, *val))
    {
        *val = !*val;
        true
    } else {
        false
    }
}

/// Shared Min Distance / Adaptive Max Distance row used by 3D nesting and gravity settle.
pub(super) fn adaptive_clearance_row(
    ui: &mut egui::Ui,
    clearance_mode: nestcraft_core::nest3d::ClearanceMode,
    min_distance_mm: &mut f32,
    adaptive_max_distance_mm: &mut f32,
) -> bool {
    let mut changed = false;
    row(ui, "Min Distance", |ui| {
        ui.horizontal(|ui| {
            let min_drag = ui.add(
                egui::DragValue::new(min_distance_mm)
                    .range(0.0..=25.0)
                    .speed(0.25)
                    .suffix(" mm"),
            );
            if min_drag.changed() {
                changed = true;
                if *adaptive_max_distance_mm < *min_distance_mm {
                    *adaptive_max_distance_mm = *min_distance_mm;
                }
            }
            if clearance_mode == nestcraft_core::nest3d::ClearanceMode::AdaptiveByPartMass {
                ui.label("↔ Max");
                let min_d = *min_distance_mm;
                if ui
                    .add(
                        egui::DragValue::new(adaptive_max_distance_mm)
                            .range(min_d..=25.0)
                            .speed(0.25)
                            .suffix(" mm"),
                    )
                    .changed()
                {
                    changed = true;
                }
            }
        });
    });
    changed
}

/// Checkbox + `DragValue` row backed by `Option<f32>`. Returns `true` if toggled or edited.
pub(super) fn optional_some_drag_row(
    ui: &mut egui::Ui,
    row_label: &str,
    check_label: &str,
    value: &mut Option<f32>,
    default_when_enabled: f32,
    range: std::ops::RangeInclusive<f32>,
    speed: f64,
    suffix: &str,
) -> bool {
    let mut changed = false;
    row(ui, row_label, |ui| {
        ui.horizontal(|ui| {
            let mut enabled = value.is_some();
            if ui.checkbox(&mut enabled, check_label).changed() {
                *value = enabled.then_some(default_when_enabled);
                changed = true;
            }
            if let Some(v) = value.as_mut()
                && ui
                    .add(
                        egui::DragValue::new(v)
                            .range(range)
                            .speed(speed)
                            .suffix(suffix),
                    )
                    .changed()
            {
                changed = true;
            }
        });
    });
    changed
}

pub(super) fn scope_segmented_row(
    ui: &mut egui::Ui,
    id_salt: &str,
    selected_only: &mut bool,
    has_selection: bool,
) {
    let mut scope_idx = usize::from(*selected_only && has_selection);
    let labels = if has_selection {
        ["All Visible", "Selected Only"]
    } else {
        ["All Visible", "Selected (None)"]
    };
    row(ui, "Scope", |ui| {
        ui.push_id(id_salt, |ui| {
            segmented(ui, &mut scope_idx, &labels, Segments::default());
        });
    });
    if has_selection {
        *selected_only = scope_idx == 1;
    } else {
        *selected_only = false;
    }
}

pub(super) fn single_copies_batch_controls(
    ui: &mut egui::Ui,
    copies: &mut usize,
    gap_mm: &mut f32,
    presets: &[usize],
) {
    let _ = copies_preset_row(ui, copies, presets);
    if *copies > 1 {
        let grid = distribute_compact_grid(*copies, [true, true, false]);
        row(ui, "Part Gap", |ui| {
            ui.horizontal(|ui| {
                ui.add(
                    egui::DragValue::new(gap_mm)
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

pub(super) fn optional_drag_row(
    ui: &mut egui::Ui,
    row_label: &str,
    check_label: &str,
    enabled: &mut bool,
    val: &mut f32,
    range: std::ops::RangeInclusive<f32>,
    speed: f64,
    suffix: &str,
) {
    row(ui, row_label, |ui| {
        ui.horizontal(|ui| {
            ui.checkbox(enabled, check_label);
            if *enabled {
                ui.add(
                    egui::DragValue::new(val)
                        .range(range)
                        .speed(speed)
                        .suffix(suffix),
                );
            }
        });
    });
}

pub(super) fn draw_active_machine_quoting_grid(
    ui: &mut egui::Ui,
    id_salt: &str,
    cfg: &mut nestcraft_core::report::QuotingConfig,
    cur: &str,
    show_currency: bool,
) -> bool {
    let mut changed = false;
    egui::Grid::new(id_salt)
        .num_columns(4)
        .spacing([10.0, 5.0])
        .show(ui, |ui| {
            ui.label("Machine Rate:");
            changed |= ui
                .add(
                    egui::DragValue::new(&mut cfg.machine_cost_per_hr)
                        .speed(1.0)
                        .range(0.0..=50_000.0)
                        .suffix(format!(" {cur}/h")),
                )
                .changed();
            ui.label("Build Rate:");
            changed |= ui
                .add(
                    egui::DragValue::new(&mut cfg.build_rate_mm_per_hr)
                        .speed(0.5)
                        .range(0.5..=500.0)
                        .suffix(" mm/h"),
                )
                .changed();
            ui.end_row();

            ui.label("Setup Hours:");
            changed |= ui
                .add(
                    egui::DragValue::new(&mut cfg.setup_hrs)
                        .speed(0.1)
                        .range(0.0..=48.0)
                        .suffix(" h"),
                )
                .changed();
            ui.label("Pillow Z:");
            changed |= ui
                .add(
                    egui::DragValue::new(&mut cfg.pillow_z_mm)
                        .speed(0.5)
                        .range(0.0..=200.0)
                        .suffix(" mm"),
                )
                .changed();
            ui.end_row();

            ui.label("Build Margin:");
            changed |= ui
                .add(
                    egui::DragValue::new(&mut cfg.build_margin)
                        .speed(0.05)
                        .range(1.0..=20.0)
                        .suffix("×"),
                )
                .changed();
            ui.label("Parts Margin:");
            changed |= ui
                .add(
                    egui::DragValue::new(&mut cfg.part_margin)
                        .speed(0.05)
                        .range(1.0..=20.0)
                        .suffix("×"),
                )
                .changed();
            ui.end_row();

            ui.label("Min Part Price:");
            changed |= ui
                .add(
                    egui::DragValue::new(&mut cfg.part_min_price)
                        .speed(1.0)
                        .range(0.0..=10_000.0)
                        .suffix(format!(" {cur}")),
                )
                .changed();
            if show_currency {
                ui.label("Currency:");
                changed |= ui
                    .add(egui::TextEdit::singleline(&mut cfg.currency_code).desired_width(64.0))
                    .changed();
            } else {
                ui.label("");
                ui.label("");
            }
            ui.end_row();
        });
    changed
}

pub(super) fn centered_progress_window(
    ctx: &egui::Context,
    title: impl Into<egui::WidgetText>,
) -> egui::Window<'static> {
    Container::new(ctx, Surface::Window)
        .window(unified_popup_title(title))
        .frame(unified_popup_frame(ctx))
        .collapsible(false)
        .resizable(false)
        .title_bar(true)
        .movable(true)
        .pivot(egui::Align2::CENTER_CENTER)
        .default_pos(ctx.content_rect().center())
}

pub(crate) fn open_file_in_default_app(path: &std::path::Path) -> std::io::Result<()> {
    #[cfg(target_os = "windows")]
    {
        use std::os::windows::process::CommandExt as _;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        std::process::Command::new("explorer")
            .arg(path)
            .creation_flags(CREATE_NO_WINDOW)
            .spawn()?;
        Ok(())
    }
    #[cfg(target_os = "macos")]
    {
        std::process::Command::new("open").arg(path).spawn()?;
        return Ok(());
    }
    #[cfg(all(unix, not(target_os = "macos")))]
    {
        std::process::Command::new("xdg-open").arg(path).spawn()?;
        return Ok(());
    }
    #[cfg(not(any(target_os = "windows", unix)))]
    {
        let _ = path;
        Ok(())
    }
}
