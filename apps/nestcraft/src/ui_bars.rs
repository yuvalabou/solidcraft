//! Progress and bottom status bars, plus viewport zoom helpers.

use crate::app::*;

use nestcraft_core::studio::ProcessStudio;
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Edge, Surface};
use solidcraft_ui_kit::{Button, StageBar, button, scope};
use solidcraft_viewport::vec::Bounds;


pub(crate) fn show_edge_panel(
    ui: &mut egui::Ui,
    surface: Surface,
    id: &str,
    edge: Edge,
    fill: egui::Color32,
    configure: impl FnOnce(egui::Panel, egui::Frame) -> (egui::Panel, egui::Frame),
    body: impl FnOnce(&mut egui::Ui),
) {
    let container = Container::new(ui.ctx(), surface);
    let (panel, frame) = configure(container.edge(id, edge), container.edge_frame(fill));
    container.show_edge(ui, panel, frame, |ui| {
        scope(ui, body);
    });
}

impl NestCraftApp {

    pub(crate) fn add_aabb_to_bounds(bounds: &mut Bounds, aabb: [[f32; 3]; 2]) {
        bounds.add([f64::from(aabb[0][0]), f64::from(aabb[0][1]), f64::from(aabb[0][2])].into());
        bounds.add([f64::from(aabb[1][0]), f64::from(aabb[1][1]), f64::from(aabb[1][2])].into());
    }

    pub(crate) fn platform_bounds(&self) -> Bounds {
        let ([x0, y0], [x1, y1]) = self.job.bed_xy_bounds();
        let [_, _, h] = self.job.machine.size_mm();
        let mut bounds = Bounds::EMPTY;
        Self::add_aabb_to_bounds(&mut bounds, [[x0, y0, 0.0], [x1, y1, h.max(1.0)]]);
        bounds
    }

    pub(crate) fn all_parts_bounds(&self) -> Bounds {
        let mut bounds = Bounds::EMPTY;
        for inst in &self.job.instances {
            if !self.job.is_instance_visible(inst) {
                continue;
            }
            if let Some(proto) = self.job.part(inst.part_id) {
                Self::add_aabb_to_bounds(&mut bounds, inst.mesh_world_bounds(&proto.mesh));
            }
        }
        bounds
    }

    pub(crate) fn selected_parts_bounds(&self) -> Bounds {
        let mut bounds = Bounds::EMPTY;
        if let Some(aabb) = crate::viewport::combined_world_bounds(&self.job, &self.selected_set) {
            Self::add_aabb_to_bounds(&mut bounds, aabb);
        }
        bounds
    }

    fn fit_and_status(&mut self, bounds: &Bounds, msg: &str) {
        if self.camera.fit_aspect(bounds, self.viewport_aspect) {
            self.status = msg.to_owned();
        }
    }

    pub(crate) fn zoom_to_all_parts(&mut self) {
        let bounds = self.all_parts_bounds();
        self.fit_and_status(&bounds, "Zoomed to all parts");
    }

    pub(crate) fn zoom_to_selected(&mut self) {
        let bounds = self.selected_parts_bounds();
        self.fit_and_status(&bounds, "Zoomed to selected part(s)");
    }

    pub(crate) fn zoom_to_platform(&mut self) {
        let bounds = self.platform_bounds();
        self.fit_and_status(&bounds, "Zoomed to platform");
    }

    pub(crate) fn zoom_to_all(&mut self) {
        let mut bounds = self.platform_bounds();
        let parts = self.all_parts_bounds();
        if !parts.is_empty() {
            bounds.add(parts.min);
            bounds.add(parts.max);
        }
        if let Some(zone) = &self.job.no_build_zone
            && zone.visible
        {
            Self::add_aabb_to_bounds(&mut bounds, zone.world_bounds());
        }
        if self.camera.fit_aspect(&bounds, self.viewport_aspect) {
            self.status = "Zoomed to all".to_owned();
        }
    }

    pub(crate) fn zoom_to_screen_rect(&mut self, viewport_rect: egui::Rect, sel_rect: egui::Rect) {
        let w = f64::from(viewport_rect.width().max(1.0));
        let h = f64::from(viewport_rect.height().max(1.0));
        let half_h = self.camera.half_height();
        let half_w = half_h * (w / h);
        let dx_ndc = f64::from(sel_rect.center().x - viewport_rect.center().x) / (w * 0.5);
        let dy_ndc = -f64::from(sel_rect.center().y - viewport_rect.center().y) / (h * 0.5);
        let (right, up, _) = self.camera.basis();
        self.camera.target = self.camera.target + right * (dx_ndc * half_w) + up * (dy_ndc * half_h);
        let scale = f64::from(sel_rect.width() / viewport_rect.width().max(1.0))
            .max(f64::from(sel_rect.height() / viewport_rect.height().max(1.0)))
            .clamp(0.02, 1.0);
        self.camera.distance = (self.camera.distance * scale).clamp(15.0, 5000.0);
        self.status = "Zoomed to selection rectangle".to_owned();
    }

    pub(crate) fn draw_nest3d_progress_bar(&mut self, ui: &mut egui::Ui, _ctx: &egui::Context, t: &Tokens) {
        let Some(task) = &self.nest3d_task else {
            return;
        };
        let total = task.latest.total.max(1);
        let done = task.latest.done.min(total);
        let frac = (done as f32 / total as f32).clamp(0.0, 1.0);
        let elapsed = crate::app::format_elapsed_ms(task.started_at.elapsed().as_millis() as u64);
        let label = task.latest.label.clone();
        let best_max_z = task.latest.best_max_z_mm;
        let best_density = task.latest.best_density_pct;
        let best_placed = task.latest.best_placed;
        let best_overflow = task.latest.best_overflow;
        let stopping = task.stop_and_apply.load(std::sync::atomic::Ordering::Relaxed)
            || task.cancel.load(std::sync::atomic::Ordering::Relaxed);

        let mut stop_apply_clicked = false;
        let mut cancel_clicked = false;
        let mut toggle_profiler_clicked = false;
        let profiler_open = self.nest3d_profiler_open;
        show_edge_panel(
            ui,
            Surface::Chrome,
            "sls_nest3d_progress",
            Edge::Bottom,
            t.toolbar,
            |p, f| (p.exact_size(36.0).resizable(false), f),
            |ui| {
                ui.horizontal_centered(|ui| {
                    ui.add(
                        egui::ProgressBar::new(frac)
                            .desired_width(180.0)
                            .animate(true)
                            .text(label),
                    );
                    StageBar::separator(ui);
                    ui.label(
                        egui::RichText::new(format!(
                            "Max Z: {best_max_z:.1} mm   |   Density: {best_density:.2}%   |   Placed: {best_placed}   |   Overflow: {best_overflow}   |   {elapsed}"
                        ))
                        .size(t.font_small)
                        .color(t.text),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.add_enabled_ui(!stopping, |ui| {
                            if button(ui, "Cancel", Button::Small)
                                .backing_on_hover_text("Abort 3D nesting and restore original bed (Esc)")
                                .clicked()
                            {
                                cancel_clicked = true;
                            }
                            if button(ui, "Stop & Apply Best", Button::Primary)
                                .backing_on_hover_text("Stop search early, verify clearance, and commit best layout found")
                                .clicked()
                            {
                                stop_apply_clicked = true;
                            }
                        });
                        let prof_label = if profiler_open {
                            "Hide Profiler"
                        } else {
                            "Show Profiler"
                        };
                        if button(ui, prof_label, Button::Small)
                            .backing_on_hover_text("Toggle live 3D nesting profiler sidebar")
                            .clicked()
                        {
                            toggle_profiler_clicked = true;
                        }
                    });
                });
            },
        );

        if toggle_profiler_clicked {
            self.nest3d_profiler_open = !self.nest3d_profiler_open;
        }
        if cancel_clicked {
            self.request_nest3d_cancel();
        } else if stop_apply_clicked {
            self.request_nest3d_stop_and_apply();
        }
    }

    pub(crate) fn draw_bottom_bar(&mut self, ui: &mut egui::Ui, _ctx: &egui::Context, t: &Tokens) {
        let mut open_time_dlg = false;
        show_edge_panel(
            ui,
            Surface::Chrome,
            "sls_status_bar",
            Edge::Bottom,
            t.dialog_footer,
            |p, f| (p.exact_size(30.0).resizable(false), f),
            |ui| {
                ui.horizontal_centered(|ui| {
                    if let Some(task) = &self.load_task {
                        let (completed, total, global_frac, _, stage, _) = task.progress.snapshot();
                        ui.add(
                            egui::ProgressBar::new(global_frac)
                                .desired_width(170.0)
                                .text(format!("{completed}/{total} — {stage}")),
                        );
                    } else {
                        ui.label(egui::RichText::new(&self.status).size(t.font_small).color(t.text_dim));
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let [wx, wy, wz] = self.job.machine.size_mm();
                        let bed = self.job.bed_metrics();
                        let layer_mm = self.active_layer_height_mm();
                        let layers = (bed.max_z_mm / layer_mm.max(0.01)).ceil() as u32;
                        let time_est = self.estimate_current_build_time();
                        let fmt_hm = |hrs: f64| -> String {
                            let mins = (hrs * 60.0).round() as u32;
                            let h = mins / 60;
                            let m = mins % 60;
                            if h > 0 {
                                format!("{h}h {m:02}m")
                            } else {
                                format!("{m}m")
                            }
                        };
                        let est_label = if time_est.hours <= 0.0 {
                            "Est. Time: —".to_owned()
                        } else {
                            let unc_mins = (time_est.uncertainty_hours * 60.0).round() as u32;
                            format!(
                                "Est. Time: ~{} (±{}m) [{}]",
                                fmt_hm(time_est.hours),
                                unc_mins.max(1),
                                time_est.confidence.badge()
                            )
                        };
                        let mut time_tip = String::from(
                            "Click to log actual print duration and train the online RL build-time model.\n\nBreakdown:",
                        );
                        for (idx, &val) in time_est.contributions.iter().enumerate() {
                            if val > 0.005 {
                                let lbl = nestcraft_core::time_model::TIME_FEATURE_LABELS[idx];
                                time_tip.push_str(&format!("\n  • {lbl}: {}", fmt_hm(val)));
                            }
                        }
                        if button(ui, &est_label, Button::Small)
                            .backing_on_hover_text(time_tip)
                            .clicked()
                        {
                            open_time_dlg = true;
                        }

                        StageBar::separator(ui);

                        let metrics = match self.active_studio {
                            ProcessStudio::Sls => format!(
                                "Bed: {} nested ({} unique), {} outside   |   Vol: {:.2} cm³   |   Max Z: {:.1} / {:.0} mm ({layers} layers @ {layer_mm:.2} mm)   |   Density: {:.2}%",
                                bed.on_bed_count,
                                bed.on_bed_unique,
                                bed.outside_count,
                                bed.volume_mm3 / 1000.0,
                                bed.max_z_mm,
                                wz,
                                bed.packing_density_pct,
                            ),
                            ProcessStudio::Sla => {
                                let (shadow_cm2, support_cm3) = self
                                    .sla_analysis
                                    .report
                                    .as_ref()
                                    .map_or((0.0, 0.0), |r| {
                                        (
                                            r.summary.total_shadow_area_cm2,
                                            r.summary.total_support_volume_cm3,
                                        )
                                    });
                                let plate_area_cm2 =
                                    (f64::from(wx) * f64::from(wy) / 100.0).max(1.0);
                                let shadow_pct = (shadow_cm2 / plate_area_cm2 * 100.0).min(100.0);
                                format!(
                                    "Plate: {} parts ({} unique), {} outside   |   Vol: {:.2} cm³   |   Max Z: {:.1} / {:.0} mm ({layers} layers @ {layer_mm:.2} mm)   |   Shadow: {:.1} cm² ({shadow_pct:.1}%) · Est. Support: ~{:.1} cm³",
                                    bed.on_bed_count,
                                    bed.on_bed_unique,
                                    bed.outside_count,
                                    bed.volume_mm3 / 1000.0,
                                    bed.max_z_mm,
                                    wz,
                                    shadow_cm2,
                                    support_cm3,
                                )
                            }
                        };
                        let tooltip = if bed.hidden_count > 0 {
                            format!(
                                "{} build summary ({} hidden instance(s) excluded)",
                                self.active_studio.full_name(),
                                bed.hidden_count
                            )
                        } else {
                            format!("{} build summary", self.active_studio.full_name())
                        };
                        ui.label(egui::RichText::new(metrics).size(t.font_small).color(t.text))
                            .backing_on_hover_text(tooltip);
                    });
                });
            },
        );
        if open_time_dlg {
            self.open_log_time_dialog();
        }
    }

}
