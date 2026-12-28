//! Screen-region detail image capture overlay and pop-up editor modal.

use std::sync::Arc;
use std::sync::mpsc::Receiver;
use std::time::{Duration, Instant};

use nestcraft_core::model::PartId;
use nestcraft_core::report_pdf::decode_png_rgba;
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::{Button, StatusTone, button, status_line};

use super::{centered_modal_window, modal_action_footer};
use crate::app::NestCraftApp;

const MIN_SELECT_PTS: f32 = 8.0;
const MIN_CROP_PX: usize = 4;
const SCREENSHOT_TIMEOUT: Duration = Duration::from_secs(8);
const MAX_PREVIEW_W: f32 = 520.0;
const MAX_PREVIEW_H: f32 = 320.0;

#[derive(Debug, Default)]
pub(crate) enum CapturePhase {
    #[default]
    Idle,
    /// Full-window drag overlay is active.
    Selecting {
        start: Option<egui::Pos2>,
        current: Option<egui::Pos2>,
    },
    /// Overlay and modals are hidden for a couple of frames before sending `request_screenshot`.
    PendingShot {
        rect_pts: egui::Rect,
        frames_waited: u8,
    },
    /// Waiting for `egui` to deliver the captured frame on `shot_rx`.
    WaitingResult {
        rect_pts: egui::Rect,
        deadline: Instant,
    },
}

#[derive(Default)]
pub(crate) struct DetailImageUiState {
    pub(crate) modal_open: bool,
    pub(crate) target_part_id: Option<PartId>,
    /// `Some(detail_id)` when editing an existing detail image; `None` for a new capture.
    pub(crate) editing_detail_id: Option<u32>,
    pub(crate) draft_png: Option<Arc<[u8]>>,
    pub(crate) draft_dims: Option<(u32, u32)>,
    pub(crate) draft_note: String,
    pub(crate) draft_texture: Option<egui::TextureHandle>,
    pub(crate) capture_phase: CapturePhase,
    pub(crate) shot_rx: Option<Receiver<Arc<egui::ColorImage>>>,
    /// When capture was launched from the Quote modal, reopen it after finishing/cancelling.
    pub(crate) reopen_report_modal: bool,
    pub(crate) error: Option<String>,
}

impl DetailImageUiState {
    pub(crate) fn is_capturing(&self) -> bool {
        !matches!(self.capture_phase, CapturePhase::Idle)
    }

    fn reset_draft(&mut self) {
        self.modal_open = false;
        self.editing_detail_id = None;
        self.draft_png = None;
        self.draft_dims = None;
        self.draft_note.clear();
        self.draft_texture = None;
        self.error = None;
    }
}

/// Crop `img` to `rect_pts` scaled by `pixels_per_point` and encode as an 8-bit RGB PNG.
///
/// Transparent pixels are composited over white so quote & cleaning-sheet previews stay crisp.
pub(crate) fn crop_color_image_to_png(
    img: &egui::ColorImage,
    rect_pts: egui::Rect,
    pixels_per_point: f32,
) -> Result<(u32, u32, Vec<u8>), String> {
    let img_w = img.resolution()[0];
    let img_h = img.resolution()[1];
    if img_w == 0 || img_h == 0 || img.pixels().len() < img_w.saturating_mul(img_h) {
        return Err("Screenshot buffer is empty.".to_owned());
    }
    let scale = if pixels_per_point.is_finite() && pixels_per_point > 0.0 {
        pixels_per_point
    } else {
        1.0
    };
    let norm = egui::Rect::from_two_pos(rect_pts.min, rect_pts.max);
    let x0 = (norm.min.x * scale).floor().clamp(0.0, img_w as f32) as usize;
    let y0 = (norm.min.y * scale).floor().clamp(0.0, img_h as f32) as usize;
    let x1 = (norm.max.x * scale).ceil().clamp(0.0, img_w as f32) as usize;
    let y1 = (norm.max.y * scale).ceil().clamp(0.0, img_h as f32) as usize;

    let crop_w = x1.saturating_sub(x0);
    let crop_h = y1.saturating_sub(y0);
    if crop_w < MIN_CROP_PX || crop_h < MIN_CROP_PX {
        return Err("Selected capture region is too small.".to_owned());
    }

    let mut rgba = Vec::with_capacity(crop_w.saturating_mul(crop_h).saturating_mul(4));
    for y in y0..y1 {
        let row_off = y.saturating_mul(img_w);
        for x in x0..x1 {
            let Some(&px) = img.pixels().get(row_off + x) else {
                return Err("Screenshot pixel index out of bounds.".to_owned());
            };
            let a = u16::from(px.a());
            let inv = 255 - a;
            rgba.push(((u16::from(px.r()) * a + 255 * inv + 127) / 255) as u8);
            rgba.push(((u16::from(px.g()) * a + 255 * inv + 127) / 255) as u8);
            rgba.push(((u16::from(px.b()) * a + 255 * inv + 127) / 255) as u8);
            rgba.push(255);
        }
    }

    let png_bytes = solidcraft_viewport::png(crop_w, crop_h, rgba)
        .ok_or_else(|| "Failed to encode captured region as PNG.".to_owned())?;
    Ok((crop_w as u32, crop_h as u32, png_bytes))
}

/// Decode raw PNG bytes into an [`egui::ColorImage`] for thumbnail/preview textures.
pub(crate) fn png_bytes_to_color_image(bytes: &[u8]) -> Option<egui::ColorImage> {
    let (w, h, rgba) = decode_png_rgba(bytes)?;
    Some(egui::ColorImage::from_rgba_unmultiplied(
        [w as usize, h as usize],
        &rgba,
    ))
}

impl NestCraftApp {
    /// Enter full-window region capture mode for a new detail image on `part_id`.
    pub(crate) fn start_detail_image_capture(&mut self, part_id: PartId, from_report_modal: bool) {
        if self.job.part(part_id).is_none() {
            self.status = "Select a valid part before capturing a detail image.".to_owned();
            return;
        }
        self.detail_image_ui.target_part_id = Some(part_id);
        self.detail_image_ui.editing_detail_id = None;
        self.detail_image_ui.draft_png = None;
        self.detail_image_ui.draft_dims = None;
        self.detail_image_ui.draft_note.clear();
        self.detail_image_ui.draft_texture = None;
        self.detail_image_ui.error = None;
        self.detail_image_ui.reopen_report_modal = from_report_modal || self.report_dialog_open;
        self.detail_image_ui.modal_open = false;
        self.detail_image_ui.shot_rx = None;
        self.report_dialog_open = false;
        self.detail_image_ui.capture_phase = CapturePhase::Selecting {
            start: None,
            current: None,
        };
        self.status = "Drag a rectangle on screen to capture a detail image (Esc to cancel)".to_owned();
    }

    /// Re-enter region capture while preserving the current note and edit target.
    fn restart_detail_image_capture(&mut self) {
        self.detail_image_ui.modal_open = false;
        self.detail_image_ui.error = None;
        self.detail_image_ui.shot_rx = None;
        self.detail_image_ui.capture_phase = CapturePhase::Selecting {
            start: None,
            current: None,
        };
        self.status = "Drag a rectangle on screen to re-capture (Esc to cancel)".to_owned();
    }

    /// Open the pop-up modal to view/edit an existing detail image under `part_id`.
    pub(crate) fn open_edit_detail_image_modal(
        &mut self,
        ctx: &egui::Context,
        part_id: PartId,
        detail_id: u32,
        from_report_modal: bool,
    ) {
        let Some(detail) = self
            .job
            .part(part_id)
            .and_then(|p| p.detail_images.iter().find(|d| d.id == detail_id))
            .cloned()
        else {
            self.status = "Detail image not found.".to_owned();
            return;
        };
        let texture = png_bytes_to_color_image(&detail.png_bytes).map(|img| {
            let dims = (img.resolution()[0] as u32, img.resolution()[1] as u32);
            self.detail_image_ui.draft_dims = Some(dims);
            ctx.load_texture(
                format!("detail_draft_{}_{}", part_id.0, detail_id),
                img,
                egui::TextureOptions::LINEAR,
            )
        });
        if texture.is_none() {
            self.detail_image_ui.draft_dims = None;
        }
        self.detail_image_ui.target_part_id = Some(part_id);
        self.detail_image_ui.editing_detail_id = Some(detail_id);
        self.detail_image_ui.draft_png = Some(detail.png_bytes);
        self.detail_image_ui.draft_note = detail.note;
        self.detail_image_ui.draft_texture = texture;
        self.detail_image_ui.error = None;
        self.detail_image_ui.capture_phase = CapturePhase::Idle;
        self.detail_image_ui.shot_rx = None;
        self.detail_image_ui.reopen_report_modal = from_report_modal || self.report_dialog_open;
        self.report_dialog_open = false;
        self.detail_image_ui.modal_open = true;
    }

    /// Cancel an active region capture and restore the Quote modal if launched from there.
    pub(crate) fn cancel_detail_image_capture(&mut self) {
        let had_draft = self.detail_image_ui.draft_png.is_some();
        self.detail_image_ui.capture_phase = CapturePhase::Idle;
        self.detail_image_ui.shot_rx = None;
        if had_draft {
            // Re-capture cancelled: return to the existing draft modal.
            self.detail_image_ui.modal_open = true;
        } else {
            let reopen = std::mem::take(&mut self.detail_image_ui.reopen_report_modal);
            self.detail_image_ui.reset_draft();
            if reopen {
                self.report_dialog_open = true;
            }
        }
        self.status = "Cancelled detail image capture".to_owned();
    }

    /// Advance the hidden-frame screenshot request and receive completed crops.
    pub(crate) fn tick_detail_image_capture(&mut self, ctx: &egui::Context) {
        match &mut self.detail_image_ui.capture_phase {
            CapturePhase::Idle | CapturePhase::Selecting { .. } => {}
            CapturePhase::PendingShot {
                rect_pts,
                frames_waited,
            } => {
                let rect = *rect_pts;
                if *frames_waited >= 2 {
                    let (tx, rx) = std::sync::mpsc::channel();
                    let ctx_wake = ctx.clone();
                    ctx.request_screenshot(move |image| {
                        let _ = tx.send(image);
                        ctx_wake.request_repaint();
                    });
                    self.detail_image_ui.shot_rx = Some(rx);
                    self.detail_image_ui.capture_phase = CapturePhase::WaitingResult {
                        rect_pts: rect,
                        deadline: Instant::now() + SCREENSHOT_TIMEOUT,
                    };
                } else {
                    *frames_waited = frames_waited.saturating_add(1);
                }
                ctx.request_repaint();
            }
            CapturePhase::WaitingResult { rect_pts, deadline } => {
                let rect = *rect_pts;
                let timed_out = Instant::now() >= *deadline;
                let received = self
                    .detail_image_ui
                    .shot_rx
                    .as_ref()
                    .map(Receiver::try_recv);
                match received {
                    Some(Ok(image)) => {
                        self.detail_image_ui.shot_rx = None;
                        self.detail_image_ui.capture_phase = CapturePhase::Idle;
                        let ppp = ctx.pixels_per_point();
                        match crop_color_image_to_png(&image, rect, ppp) {
                            Ok((w, h, png_bytes)) => {
                                let tex = png_bytes_to_color_image(&png_bytes).map(|ci| {
                                    ctx.load_texture(
                                        "detail_draft_capture",
                                        ci,
                                        egui::TextureOptions::LINEAR,
                                    )
                                });
                                self.detail_image_ui.draft_png = Some(Arc::from(png_bytes));
                                self.detail_image_ui.draft_dims = Some((w, h));
                                self.detail_image_ui.draft_texture = tex;
                                self.detail_image_ui.error = None;
                                self.detail_image_ui.modal_open = true;
                                self.status = format!("Captured detail image ({w}×{h} px)");
                            }
                            Err(err) => {
                                let reopen =
                                    std::mem::take(&mut self.detail_image_ui.reopen_report_modal);
                                self.detail_image_ui.error = Some(err.clone());
                                self.status = format!("Detail capture failed: {err}");
                                if self.detail_image_ui.draft_png.is_some() {
                                    self.detail_image_ui.modal_open = true;
                                } else if reopen {
                                    self.report_dialog_open = true;
                                }
                            }
                        }
                    }
                    Some(Err(std::sync::mpsc::TryRecvError::Empty)) if !timed_out => {
                        ctx.request_repaint_after(Duration::from_millis(16));
                    }
                    _ => {
                        self.detail_image_ui.shot_rx = None;
                        self.detail_image_ui.capture_phase = CapturePhase::Idle;
                        self.status = "Detail image capture timed out (window presented no frame)."
                            .to_owned();
                        if self.detail_image_ui.draft_png.is_some() {
                            self.detail_image_ui.modal_open = true;
                        } else if std::mem::take(&mut self.detail_image_ui.reopen_report_modal) {
                            self.report_dialog_open = true;
                        }
                    }
                }
            }
        }
    }

    /// Draw the full-window crosshair selection overlay while in `CapturePhase::Selecting`.
    pub(crate) fn draw_detail_image_capture_overlay(&mut self, ctx: &egui::Context) {
        let (mut start, mut current) = match self.detail_image_ui.capture_phase {
            CapturePhase::Selecting { start, current } => (start, current),
            _ => return,
        };

        let t = Tokens::get();
        let screen = ctx.content_rect();
        ctx.set_cursor_icon(egui::CursorIcon::Crosshair);

        let mut finish_rect: Option<egui::Rect> = None;
        let mut cancel_now = false;

        egui::Area::new(egui::Id::unique("nc_detail_capture_overlay"))
            .order(egui::Order::Foreground)
            .fixed_pos(screen.min)
            .show(ctx, |ui| {
                let (rect, resp) = ui.allocate_exact_size(screen.size(), egui::Sense::click_and_drag());
                let painter = ui.painter_at(rect);
                let scrim = egui::Color32::from_black_alpha(95);

                if resp.drag_started_by(egui::PointerButton::Primary)
                    && let Some(pos) = resp.interact_pointer_pos()
                {
                    start = Some(pos);
                    current = Some(pos);
                }
                if resp.dragged_by(egui::PointerButton::Primary)
                    && let Some(pos) = resp.interact_pointer_pos()
                {
                    current = Some(pos);
                }
                if resp.drag_stopped_by(egui::PointerButton::Primary) {
                    if let (Some(a), Some(b)) = (start, current) {
                        let sel = egui::Rect::from_two_pos(a, b).intersect(screen);
                        if sel.width() >= MIN_SELECT_PTS && sel.height() >= MIN_SELECT_PTS {
                            finish_rect = Some(sel);
                        } else {
                            cancel_now = true;
                        }
                    }
                    start = None;
                    current = None;
                }
                if resp.secondary_clicked() {
                    cancel_now = true;
                }

                if let (Some(a), Some(b)) = (start, current) {
                    let sel = egui::Rect::from_two_pos(a, b).intersect(screen);
                    // Four dimmed strips around the bright cutout.
                    painter.rect_filled(
                        egui::Rect::from_min_max(screen.min, egui::pos2(screen.max.x, sel.min.y)),
                        0.0,
                        scrim,
                    );
                    painter.rect_filled(
                        egui::Rect::from_min_max(egui::pos2(screen.min.x, sel.max.y), screen.max),
                        0.0,
                        scrim,
                    );
                    painter.rect_filled(
                        egui::Rect::from_min_max(
                            egui::pos2(screen.min.x, sel.min.y),
                            egui::pos2(sel.min.x, sel.max.y),
                        ),
                        0.0,
                        scrim,
                    );
                    painter.rect_filled(
                        egui::Rect::from_min_max(
                            egui::pos2(sel.max.x, sel.min.y),
                            egui::pos2(screen.max.x, sel.max.y),
                        ),
                        0.0,
                        scrim,
                    );
                    painter.rect_stroke(
                        sel,
                        0.0,
                        egui::Stroke::new(2.0, t.accent),
                        egui::StrokeKind::Outside,
                    );
                    let ppp = ctx.pixels_per_point();
                    let px_w = (sel.width() * ppp).round() as u32;
                    let px_h = (sel.height() * ppp).round() as u32;
                    let badge = format!("{px_w} × {px_h} px");
                    let badge_pos = egui::pos2(sel.min.x + 6.0, (sel.min.y - 20.0).max(screen.min.y + 8.0));
                    let galley = painter.layout_no_wrap(
                        badge,
                        egui::FontId::proportional(t.font_small),
                        egui::Color32::WHITE,
                    );
                    let badge_rect = egui::Rect::from_min_size(
                        badge_pos - egui::vec2(4.0, 2.0),
                        galley.size() + egui::vec2(8.0, 4.0),
                    );
                    painter.rect_filled(badge_rect, 3.0, egui::Color32::from_black_alpha(185));
                    painter.galley(badge_pos, galley, egui::Color32::WHITE);
                } else {
                    painter.rect_filled(screen, 0.0, scrim);
                }

                // Centered hint pill at top of window.
                let hint = "Drag a rectangle to capture detail image  ·  Right-click or Esc to cancel  (PrintScreen / Ctrl+Shift+P)";
                let galley = painter.layout_no_wrap(
                    hint.to_owned(),
                    egui::FontId::proportional(t.font_subtitle),
                    egui::Color32::WHITE,
                );
                let pill_size = galley.size() + egui::vec2(24.0, 12.0);
                let pill_rect = egui::Rect::from_center_size(
                    egui::pos2(screen.center().x, screen.min.y + 32.0),
                    pill_size,
                );
                painter.rect_filled(pill_rect, 6.0, egui::Color32::from_black_alpha(200));
                painter.rect_stroke(
                    pill_rect,
                    6.0,
                    egui::Stroke::new(1.0, t.accent),
                    egui::StrokeKind::Inside,
                );
                painter.galley(
                    pill_rect.min + egui::vec2(12.0, 6.0),
                    galley,
                    egui::Color32::WHITE,
                );
            });

        if cancel_now {
            self.cancel_detail_image_capture();
        } else if let Some(rect_pts) = finish_rect {
            self.detail_image_ui.capture_phase = CapturePhase::PendingShot {
                rect_pts,
                frames_waited: 0,
            };
            ctx.request_repaint();
        } else {
            self.detail_image_ui.capture_phase = CapturePhase::Selecting { start, current };
        }
    }

    /// Render the pop-up modal to preview, annotate, re-capture, delete, or save a part detail image.
    pub(crate) fn draw_detail_image_modal(&mut self, ctx: &egui::Context) {
        if !self.detail_image_ui.modal_open {
            return;
        }
        let mut open = self.detail_image_ui.modal_open;
        let mut do_save = false;
        let mut do_cancel = false;
        let mut do_recapture = false;
        let mut do_delete = false;
        let t = Tokens::get();

        let editing_id = self.detail_image_ui.editing_detail_id;
        let is_editing = editing_id.is_some();
        let can_save =
            self.detail_image_ui.draft_png.is_some() && self.detail_image_ui.target_part_id.is_some();

        let part_options: Vec<(PartId, String)> = self
            .job
            .parts
            .iter()
            .map(|p| (p.id, format!("#{} {}", p.id.0, p.name)))
            .collect();
        let current_part_label = self
            .detail_image_ui
            .target_part_id
            .and_then(|pid| part_options.iter().find(|(id, _)| *id == pid))
            .map_or_else(|| "Select part...".to_owned(), |(_, lbl)| lbl.clone());

        let title = if let Some(did) = editing_id {
            format!("Part Detail Image #{did}")
        } else {
            "Save Part Detail Image".to_owned()
        };

        centered_modal_window(ctx, title, &mut open)
            .resizable(false)
            .default_width(560.0)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("Part:").strong());
                    ui.add_enabled_ui(!is_editing, |ui| {
                        egui::ComboBox::from_id_salt("detail_img_part_combo")
                            .selected_text(current_part_label)
                            .width(340.0)
                            .show_ui(ui, |ui| {
                                for (pid, lbl) in &part_options {
                                    ui.selectable_value(
                                        &mut self.detail_image_ui.target_part_id,
                                        Some(*pid),
                                        lbl,
                                    );
                                }
                            });
                    });
                });
                ui.add_space(6.0);

                egui::Frame::new()
                    .fill(egui::Color32::WHITE)
                    .stroke(egui::Stroke::new(1.0, t.border))
                    .corner_radius(t.radius_sm)
                    .inner_margin(egui::Margin::same(6))
                    .show(ui, |ui| {
                        ui.set_min_size(egui::vec2(MAX_PREVIEW_W, 140.0));
                        ui.vertical_centered(|ui| {
                            if let Some(tex) = &self.detail_image_ui.draft_texture {
                                let raw = tex.resolution_vec2();
                                let scale = (MAX_PREVIEW_W / raw.x.max(1.0))
                                    .min(MAX_PREVIEW_H / raw.y.max(1.0))
                                    .min(2.0);
                                let size = raw * scale;
                                ui.add(egui::Image::new(tex).fit_to_exact_size(size));
                            } else {
                                ui.add_space(40.0);
                                status_line(ui, "Preview unavailable.", StatusTone::Warning);
                            }
                        });
                    });

                if let Some((w, h)) = self.detail_image_ui.draft_dims {
                    ui.label(
                        egui::RichText::new(format!(
                            "{w} × {h} px · Included on Quote Page 3 & Cleaning Sheet"
                        ))
                        .small()
                        .color(t.text_dim),
                    );
                }

                if let Some(err) = &self.detail_image_ui.error {
                    status_line(ui, err, StatusTone::Error);
                }

                ui.add_space(6.0);
                ui.label(egui::RichText::new("Note:").strong());
                ui.add(
                    egui::TextEdit::multiline(&mut self.detail_image_ui.draft_note)
                        .id_salt("detail_img_note_input")
                        .desired_rows(3)
                        .desired_width(f32::INFINITY)
                        .hint_text("Describe the detail, tolerance, finish note, or inspection callout..."),
                );

                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    if button(ui, "Re-capture...", Button::Small).clicked() {
                        do_recapture = true;
                    }
                    if is_editing && button(ui, "Delete", Button::Small).clicked() {
                        do_delete = true;
                    }
                });

                let (save_clicked, cancel_clicked) =
                    modal_action_footer(ui, "Save to Part", can_save, "Cancel");
                if save_clicked {
                    do_save = true;
                }
                if cancel_clicked {
                    do_cancel = true;
                }
            });

        if do_recapture {
            self.restart_detail_image_capture();
        } else if do_delete {
            if let (Some(pid), Some(did)) =
                (self.detail_image_ui.target_part_id, self.detail_image_ui.editing_detail_id)
            {
                self.push_undo();
                if self.job.remove_part_detail_image(pid, did) {
                    self.detail_thumbs.remove(&(pid, did));
                    self.mark_dirty();
                    if self.report_preview.is_some() {
                        self.regenerate_report_preview();
                    }
                    self.status = format!("Deleted detail image #{did} from part #{}", pid.0);
                } else {
                    self.undo_stack.pop();
                }
            }
            let reopen = std::mem::take(&mut self.detail_image_ui.reopen_report_modal);
            self.detail_image_ui.reset_draft();
            if reopen {
                self.report_dialog_open = true;
            }
        } else if do_save {
            let note = self.detail_image_ui.draft_note.clone();
            if let (Some(pid), Some(png_arc)) = (
                self.detail_image_ui.target_part_id,
                self.detail_image_ui.draft_png.clone(),
            ) {
                self.push_undo();
                let saved_id = if let Some(did) = self.detail_image_ui.editing_detail_id {
                    self.job
                        .update_part_detail_image(pid, did, Some(png_arc.to_vec()), note)
                        .then_some(did)
                } else {
                    self.job.add_part_detail_image(pid, png_arc.to_vec(), note)
                };
                if let Some(did) = saved_id {
                    self.detail_thumbs.remove(&(pid, did));
                    self.expanded_parts.insert(pid);
                    self.mark_dirty();
                    if self.report_preview.is_some() {
                        self.regenerate_report_preview();
                    }
                    self.status = format!("Saved detail image #{did} under part #{}", pid.0);
                } else {
                    self.undo_stack.pop();
                }
            }
            let reopen = std::mem::take(&mut self.detail_image_ui.reopen_report_modal);
            self.detail_image_ui.reset_draft();
            if reopen {
                self.report_dialog_open = true;
            }
        } else if do_cancel || !open {
            let reopen = std::mem::take(&mut self.detail_image_ui.reopen_report_modal);
            self.detail_image_ui.reset_draft();
            if reopen {
                self.report_dialog_open = true;
            }
        }
    }
}
