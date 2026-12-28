//! Software update notification, download progress, and settings modal.

use std::sync::atomic::Ordering;

use solidcraft_theme::Tokens;
use solidcraft_ui_kit::{Button, StatusTone, button, checkbox_row, status_line};

use super::centered_modal_window;
use crate::app::NestCraftApp;
use crate::update::{self, Status};

impl NestCraftApp {
    pub(crate) fn draw_update_modal(&mut self, ctx: &egui::Context) {
        if !self.updater.open {
            return;
        }
        let mut open = self.updater.open;
        let t = Tokens::get();
        let current = update::current_version();

        centered_modal_window(ctx, "NestCraft Updates", &mut open)
            .default_width(440.0)
            .show(ctx, |ui| {
                ui.label(
                    egui::RichText::new(format!("Installed version: v{current}"))
                        .size(t.font_small)
                        .color(t.text_dim),
                );
                ui.add_space(4.0);

                let downloading = self.updater.is_downloading();
                let installed_ok = matches!(&self.updater.installed, Some(Ok(_)));

                if downloading {
                    if let Some(progress) = self.updater.progress().cloned() {
                        let done = progress.done.load(Ordering::Relaxed);
                        let total = progress.total.load(Ordering::Relaxed).max(1);
                        let frac = (done as f32 / total as f32).clamp(0.0, 1.0);
                        let mb = |b: u64| format!("{:.1}", b as f64 / 1_048_576.0);
                        status_line(
                            ui,
                            &format!("Downloading update: {} / {} MB", mb(done), mb(total)),
                            StatusTone::Dim,
                        );
                        ui.add(egui::ProgressBar::new(frac).show_percentage());
                        ui.ctx().request_repaint_after(std::time::Duration::from_millis(250));
                        ui.add_space(6.0);
                        if button(ui, "Cancel", Button::Small).clicked() {
                            self.updater.cancel_install();
                        }
                    }
                } else if installed_ok {
                    let ver = self
                        .updater
                        .release
                        .as_ref()
                        .map_or("new version", |r| r.version.as_str());
                    status_line(
                        ui,
                        &format!("NestCraft {ver} is installed and ready."),
                        StatusTone::Dim,
                    );
                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        if button(ui, "Restart now", Button::Primary).clicked() {
                            self.updater.restart_now(ctx);
                        }
                        if button(ui, "Restart later", Button::Small).clicked() {
                            self.updater.open = false;
                        }
                    });
                } else {
                    match &self.updater.status {
                        Status::Checking => {
                            ui.horizontal(|ui| {
                                ui.spinner();
                                ui.label("Checking for updates...");
                            });
                        }
                        Status::UpToDate => {
                            status_line(
                                ui,
                                &format!("You're up to date (v{current})."),
                                StatusTone::Dim,
                            );
                        }
                        Status::Failed(err) => {
                            status_line(ui, &format!("Update check failed: {err}"), StatusTone::Error);
                        }
                        Status::Idle => {}
                    }

                    if let Some(Err(err)) = &self.updater.installed {
                        ui.add_space(4.0);
                        status_line(ui, &format!("Install failed: {err}"), StatusTone::Error);
                    }

                    if let Some(release) = self.updater.release.clone()
                        && update::is_newer(&release.tag, current)
                    {
                        ui.add_space(4.0);
                        ui.label(
                            egui::RichText::new(format!("NestCraft {} is available", release.version))
                                .strong()
                                .color(t.text),
                        );
                        ui.add_space(4.0);
                        egui::Frame::group(ui.style()).show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            egui::ScrollArea::vertical()
                                .max_height(220.0)
                                .auto_shrink([false, true])
                                .show(ui, |ui| {
                                    if release.notes.trim().is_empty() {
                                        ui.label(
                                            egui::RichText::new("No release notes provided.")
                                                .color(t.text_dim),
                                        );
                                    } else {
                                        ui.label(&release.notes);
                                    }
                                });
                        });
                        ui.add_space(6.0);

                        let can_one_click = self.updater.install_method().is_some();
                        ui.horizontal_wrapped(|ui| {
                            if can_one_click {
                                if button(ui, "Update now", Button::Primary).clicked() {
                                    self.updater.start_install(ctx);
                                }
                            } else if button(ui, "Open Release Page", Button::Primary).clicked() {
                                ctx.open_url(egui::OpenUrl::new_tab(&release.html_url));
                            }
                            if button(ui, "Remind me later", Button::Small).clicked() {
                                self.updater.remind_later();
                            }
                            if button(ui, "Skip this version", Button::Small).clicked() {
                                self.updater.skip_offered();
                            }
                        });
                    } else if !matches!(self.updater.status, Status::Checking) {
                        ui.add_space(6.0);
                        if button(ui, "Check now", Button::Primary).clicked() {
                            self.updater.check_now(ctx);
                        }
                    }
                }

                ui.add_space(8.0);
                ui.separator();
                egui::CollapsingHeader::new("Update Settings")
                    .default_open(true)
                    .show(ui, |ui| {
                        let check_on_startup = self.updater.memo.check_on_startup;
                        if checkbox_row(
                            ui,
                            "nestcraft_check_on_startup",
                            "Check for updates on start-up",
                            check_on_startup,
                        ) {
                            self.updater.memo.check_on_startup = !check_on_startup;
                            self.updater.save_memo();
                        }
                        let auto_check = self.updater.memo.auto_check;
                        if checkbox_row(
                            ui,
                            "nestcraft_auto_update",
                            "Automatically check for updates daily",
                            auto_check,
                        ) {
                            self.updater.memo.auto_check = !auto_check;
                            self.updater.save_memo();
                        }
                        ui.add_space(4.0);
                        ui.label(
                            egui::RichText::new("Custom Feed URL (optional, for local shop-floor server):")
                                .size(t.font_small)
                                .color(t.text_dim),
                        );
                        ui.horizontal(|ui| {
                            let resp = ui.add(
                                egui::TextEdit::singleline(&mut self.updater.feed_input)
                                    .hint_text("https://... or leave empty for GitHub Releases")
                                    .desired_width(290.0),
                            );
                            if resp.lost_focus() || button(ui, "Save", Button::Small).clicked() {
                                let trimmed = self.updater.feed_input.trim().to_owned();
                                self.updater.memo.custom_feed_url =
                                    (!trimmed.is_empty()).then_some(trimmed);
                                self.updater.save_memo();
                            }
                        });
                    });
            });

        self.updater.open &= open;
    }
}
