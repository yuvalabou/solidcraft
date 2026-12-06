//! Draggable modal dialogs and drag-and-drop overlay.

pub(crate) mod boolean;
mod cleaning_sheet;
mod failed_print;
mod gravity_settle;
pub(crate) mod labels;
mod library;
pub(crate) mod measure;
mod nest2d;
mod nest3d;
pub(crate) mod nest3d_profiler;
mod overlays;
mod report;
mod sinterbox;
pub(crate) mod split;
pub(crate) mod sprue;
mod transform;

use solidcraft_ui_kit::container::{Container, Surface};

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
