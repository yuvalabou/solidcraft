//! Draggable modal dialogs and drag-and-drop overlay.

pub(crate) mod boolean;
mod cleaning_sheet;
mod failed_print;
pub(crate) mod firewall;
mod gravity_settle;
pub(crate) mod labels;
mod library;
pub(crate) mod measure;
mod nest2d;
mod nest3d;
pub(crate) mod nest3d_profiler;
mod overlays;
pub(crate) mod quoting_db;
mod report;
mod sinterbox;
pub(crate) mod split;
pub(crate) mod sprue;
mod transform;

use nestcraft_core::label::GlobalAxisSide;
use solidcraft_ui_kit::container::{Container, Surface};
use solidcraft_ui_kit::{Button, Segments, button, row, segmented};

pub(super) fn centered_modal_window<'a>(
    ctx: &egui::Context,
    title: impl Into<egui::WidgetText>,
    open: &'a mut bool,
) -> egui::Window<'a> {
    Container::new(ctx, Surface::Window)
        .window(title)
        .open(open)
        .collapsible(false)
        .resizable(false)
        .movable(true)
        .pivot(egui::Align2::CENTER_CENTER)
        .default_pos(ctx.content_rect().center())
}

pub(crate) fn floating_tool_window<'a>(
    ctx: &egui::Context,
    title: impl Into<egui::WidgetText>,
    open: &'a mut bool,
    top_offset: f32,
) -> egui::Window<'a> {
    let content = ctx.content_rect();
    Container::new(ctx, Surface::Window)
        .window(title)
        .open(open)
        .collapsible(false)
        .resizable(false)
        .movable(true)
        .pivot(egui::Align2::RIGHT_TOP)
        .default_pos(egui::pos2(content.right() - 16.0, content.top() + top_offset))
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

pub(super) fn centered_progress_window(
    ctx: &egui::Context,
    title: impl Into<egui::WidgetText>,
) -> egui::Window<'static> {
    Container::new(ctx, Surface::Window)
        .window(title)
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
