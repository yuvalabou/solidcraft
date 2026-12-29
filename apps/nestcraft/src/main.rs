//! NestCraft 3D nesting desktop application.

#![cfg_attr(all(target_os = "windows", not(test)), windows_subsystem = "windows")]
#![deny(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::unimplemented,
    clippy::todo,
    clippy::unreachable
)]


mod app;
mod app_icon;
mod cleaning_sheet;
mod icons;
mod library;
mod machine_status;
mod mcp;
mod report_views;
mod step_import;
#[cfg(test)]
#[path = "tests/app.rs"]
mod tests;
mod ui_bars;
mod ui_build_panel;
mod ui_modals;
mod ui_parts_panel;
mod ui_ribbon;
mod ui_viewport;
mod update;
mod viewport;
mod workflow;

use std::io::Write as _;

use app::NestCraftApp;
use solidcraft_theme::Tokens;
use solidcraft_viewport_gpu::view::GpuTarget;

fn main() -> eframe::Result<()> {
    let raw_args: Vec<String> = std::env::args().skip(1).collect();
    if let Some(cfg) = mcp::parse_cli_args(&raw_args) {
        match cfg {
            Ok(mcp_cfg) => {
                if let Err(err) = mcp::run_stdio(mcp_cfg) {
                    let _ = writeln!(std::io::stderr(), "nestcraft --mcp error: {err}");
                    std::process::exit(1);
                }
                return Ok(());
            }
            Err(msg) => {
                let _ = writeln!(std::io::stderr(), "{msg}");
                std::process::exit(2);
            }
        }
    }

    let startup_workflow: Option<workflow::WorkflowSpec> =
        if let Some(res) = workflow::parse_cli_args(&raw_args) {
            match res {
                Ok(spec_path) => match std::fs::read(&spec_path)
                    .map_err(|e| format!("failed to read workflow spec `{}`: {e}", spec_path.display()))
                    .and_then(|bytes| {
                        serde_json::from_slice::<workflow::WorkflowSpec>(&bytes).map_err(|e| {
                            format!("failed to parse workflow spec `{}`: {e}", spec_path.display())
                        })
                    }) {
                    Ok(spec) => Some(spec),
                    Err(msg) => {
                        let _ = writeln!(std::io::stderr(), "{msg}");
                        std::process::exit(2);
                    }
                },
                Err(msg) => {
                    let _ = writeln!(std::io::stderr(), "{msg}");
                    std::process::exit(2);
                }
            }
        } else {
            None
        };

    let window_title = startup_workflow
        .as_ref()
        .map(|s| format!("NestCraft — {}", s.quote_name))
        .unwrap_or_else(|| "NestCraft".to_owned());

    let mut viewport = solidcraft_ui_kit::window_chrome::viewport(
        &window_title,
        "com.solidcraft.nestcraft",
        true,
    )
    .with_inner_size([1280.0, 820.0]);
    if let Some(icon) = app_icon::window_icon() {
        viewport = viewport.with_icon(icon);
    }
    let native_options = eframe::NativeOptions {
        viewport,
        renderer: eframe::Renderer::Wgpu,
        depth_buffer: 0,
        stencil_buffer: 0,
        multisampling: 1,
        ..Default::default()
    };

    eframe::run_native(
        &window_title,
        native_options,
        Box::new(move |cc| {
            icons::install_look_and_icons(&cc.egui_ctx);
            solidcraft_theme::set_dark(false);
            solidcraft_theme::apply(&cc.egui_ctx);
            let capturer = if let Some(rs) = &cc.wgpu_render_state {
                let window = GpuTarget {
                    format: rs.target_format,
                    depth: None,
                    samples: 1,
                    tess: false,
                    oit: false,
                    edges: false,
                };
                let scene = GpuTarget {
                    depth: Some(solidcraft_viewport_gpu::depth_format(&rs.device, true)),
                    ..window
                };
                let _ = solidcraft_viewport_egui::watch_window(rs, 1);
                let _ = solidcraft_viewport_egui::install(rs, scene, window, false, false, |err| {
                    let _ = writeln!(std::io::stderr(), "nestcraft wgpu error: {err}");
                });
                solidcraft_viewport_gpu::capture::Capturer::new(
                    &rs.adapter,
                    rs.device.clone(),
                    rs.queue.clone(),
                )
                .ok()
                .map(|c| {
                    std::sync::Arc::new(
                        c.watching(solidcraft_viewport_egui::window_device(rs).lost.flag()),
                    )
                })
            } else {
                None
            };
            let mut app = NestCraftApp::new_with_capturer(capturer);
            if let Some(spec) = startup_workflow {
                app.attach_workflow(spec);
            }
            Ok(Box::new(app))
        }),
    )
}

impl eframe::App for NestCraftApp {
    fn raw_input_hook(&mut self, ctx: &egui::Context, raw: &mut egui::RawInput) {
        solidcraft_ui_kit::window_chrome::release_press_taken_by_os(ctx, raw);
        solidcraft_ui_kit::window_chrome::release_stale_input(ctx, raw);
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        let window_rect = ui.max_rect();
        solidcraft_theme::apply(&ctx);
        let t = Tokens::get();

        self.poll_load_task(&ctx);
        self.poll_post_import_checks(&ctx);
        self.poll_export_stl_task(&ctx);
        self.poll_save_task(&ctx);
        self.poll_calc_task(&ctx);
        self.poll_sla_auto_analysis(&ctx);
        self.poll_nest3d_task(&ctx);
        self.tick_workflow(&ctx);
        self.poll_machine_pings(&ctx);
        self.tick_detail_image_capture(&ctx);
        self.updater.tick(&ctx);
        self.handle_shortcuts(&ctx);
        self.handle_dropped_files(&ctx);
        self.draw_app_bar(ui, &ctx, &t);
        self.draw_workspace_and_ribbon(ui, &ctx, &t);
        self.draw_bottom_bar(ui, &ctx, &t);
        self.draw_nest3d_progress_bar(ui, &ctx, &t);
        self.draw_parts_browser(ui, &ctx, &t);
        self.draw_inspector(ui, &ctx, &t);
        self.draw_thermal_map_panel(ui, &ctx, &t);
        self.draw_stair_highlight_panel(ui, &ctx, &t);
        self.draw_sla_analysis_panel(ui, &t);
        self.draw_slice_distribution_panel(ui, &ctx, &t);
        self.draw_nest3d_profiler_panel(ui, &ctx, &t);
        self.draw_viewport(ui, &ctx, &t);
        self.draw_custom_platform_modal(&ctx);
        self.draw_library_modal(&ctx);
        self.draw_duplicate_modal(&ctx);
        self.draw_move_modal(&ctx);
        self.draw_scale_modal(&ctx);
        self.draw_sinterbox_modal(&ctx);
        self.draw_labels_modal(&ctx);
        self.draw_sprue_modal(&ctx);
        self.draw_amt_hanger_modal(&ctx);
        self.draw_measure_modal(&ctx);
        self.draw_compare_modal(&ctx);
        self.draw_boolean_modal(&ctx);
        self.draw_shell_modal(&ctx);
        self.draw_z_comp_modal(&ctx);
        self.draw_edit_mesh_modal(&ctx);
        self.draw_move_face_modal(&ctx);
        self.draw_reduce_mesh_modal(&ctx);
        self.draw_split_modal(&ctx);
        self.draw_firewall_modal(&ctx);
        self.draw_color_picker_modal(&ctx);
        self.draw_rename_part_modal(&ctx);
        self.draw_replace_part_modal(&ctx);
        self.draw_export_stl_modal(&ctx);
        self.draw_report_modal(&ctx);
        self.draw_detail_image_modal(&ctx);
        self.draw_detail_image_capture_overlay(&ctx);
        self.draw_quoting_db_modal(&ctx);
        self.draw_log_time_modal(&ctx, &t);
        self.draw_quote_search_modal(&ctx);
        self.draw_cleaning_sheet_modal(&ctx);
        self.draw_failed_print_modal(&ctx);
        self.draw_nest2d_modal(&ctx);
        self.draw_nest3d_modal(&ctx);
        self.draw_gravity_settle_modal(&ctx);
        self.draw_below_zero_import_modal(&ctx);
        self.draw_thin_wall_warning_banner(&ctx, &t);
        self.draw_keep_delete_modal(&ctx);
        self.draw_load_progress_modal(&ctx);
        self.draw_export_stl_progress_modal(&ctx);
        self.draw_save_progress_modal(&ctx, &t);
        self.draw_calc_progress_modal(&ctx);
        self.draw_update_modal(&ctx);
        self.draw_drop_overlay(&ctx, window_rect, &t);
        solidcraft_ui_kit::window_chrome::resize_zones(ui);
    }

    fn on_exit(&mut self) {
        if let Some(program) = self.updater.take_relaunch() {
            let _ = std::process::Command::new(program).spawn();
        }
    }
}

