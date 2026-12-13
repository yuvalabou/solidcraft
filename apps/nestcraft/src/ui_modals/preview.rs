//! Interactive 3D preview widgets for the Parts Library / Primitives and Shell / TPMS modals.
//!
//! Renders crisp, drag-to-orbit orthographic 3D previews into cached `egui::TextureHandle`s
//! without touching the main GPU viewport or blocking the UI thread.

use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};

use nestcraft_core::model::TriMesh;
use nestcraft_core::shell::TpmsType;
use solidcraft_theme::Tokens;

use super::shell::ShellMode;

/// Cached orbit camera and texture state for an interactive 3D modal preview.
#[derive(Clone)]
pub(crate) struct MeshPreviewState {
    pub(crate) yaw: f32,
    pub(crate) pitch: f32,
    cache_key: u64,
    texture: Option<egui::TextureHandle>,
}

impl std::fmt::Debug for MeshPreviewState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MeshPreviewState")
            .field("yaw", &self.yaw)
            .field("pitch", &self.pitch)
            .field("has_texture", &self.texture.is_some())
            .finish()
    }
}

impl Default for MeshPreviewState {
    fn default() -> Self {
        Self {
            yaw: 0.65,
            pitch: 0.48,
            cache_key: 0,
            texture: None,
        }
    }
}

impl MeshPreviewState {
    pub(crate) fn reset_view(&mut self) {
        self.yaw = 0.65;
        self.pitch = 0.48;
    }
}

/// Draw a bordered, drag-to-orbit 3D preview box backed by a cached texture.
pub(crate) fn draw_preview_box(
    ui: &mut egui::Ui,
    id: &str,
    size: egui::Vec2,
    state: &mut MeshPreviewState,
    content_key: u64,
    caption: &str,
    render: impl FnOnce(usize, usize, f32, f32, [u8; 3]) -> egui::ColorImage,
) {
    let t = Tokens::get();
    let bg = [t.panel.r(), t.panel.g(), t.panel.b()];
    let (rect, resp) = ui.allocate_exact_size(size, egui::Sense::click_and_drag());
    if resp.dragged() {
        let delta = resp.drag_delta();
        state.yaw += delta.x * 0.015;
        state.pitch = (state.pitch + delta.y * 0.015).clamp(-1.35, 1.35);
    }
    if resp.double_clicked() {
        state.reset_view();
    }

    let mut hasher = DefaultHasher::new();
    content_key.hash(&mut hasher);
    (state.yaw * 200.0).round().to_bits().hash(&mut hasher);
    (state.pitch * 200.0).round().to_bits().hash(&mut hasher);
    bg.hash(&mut hasher);
    let key = hasher.finish();

    let w = (size.x.round() as usize).clamp(64, 320);
    let h = (size.y.round() as usize).clamp(64, 240);

    if state.texture.is_none() || state.cache_key != key {
        let img = render(w, h, state.yaw, state.pitch, bg);
        let tex = ui
            .ctx()
            .load_texture(id, img, egui::TextureOptions::LINEAR);
        state.texture = Some(tex);
        state.cache_key = key;
    }

    ui.painter().rect_filled(rect, t.radius_md, t.panel);
    if let Some(tex) = &state.texture {
        ui.painter().image(
            tex.id(),
            rect.shrink(1.0),
            egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
            egui::Color32::WHITE,
        );
    }
    ui.painter().rect_stroke(
        rect,
        t.radius_md,
        egui::Stroke::new(1.0, t.border),
        egui::StrokeKind::Inside,
    );
    if !caption.is_empty() {
        let pos = egui::pos2(rect.left() + 6.0, rect.bottom() - 14.0);
        ui.painter().text(
            pos,
            egui::Align2::LEFT_CENTER,
            caption,
            egui::FontId::proportional(t.font_small),
            t.text_dim,
        );
    }
    if resp.hovered() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
    }
}

/// Render an orthographic z-buffered 3D preview of `mesh` at `(yaw, pitch)`.
pub(crate) fn render_mesh_preview(
    mesh: &TriMesh,
    width: usize,
    height: usize,
    yaw: f32,
    pitch: f32,
    bg: [u8; 3],
    base_rgb: [u8; 3],
) -> egui::ColorImage {
    let w = width.max(1);
    let h = height.max(1);
    let mut pixels = vec![egui::Color32::from_rgb(bg[0], bg[1], bg[2]); w * h];
    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        return egui::ColorImage::new([w, h], pixels);
    }
    let [lo, hi] = mesh.bounds;
    let center = [
        0.5 * (lo[0] + hi[0]),
        0.5 * (lo[1] + hi[1]),
        0.5 * (lo[2] + hi[2]),
    ];
    let dx = hi[0] - lo[0];
    let dy = hi[1] - lo[1];
    let dz = hi[2] - lo[2];
    let radius = 0.5 * (dx * dx + dy * dy + dz * dz).sqrt().max(1e-3);

    let (sy, cy) = yaw.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let right = [cy, -sy, 0.0];
    let up = [-sp * sy, -sp * cy, cp];
    let fwd = [cp * sy, cp * cy, sp];

    let scale = (w.min(h) as f32 * 0.42) / radius;
    let cx_px = w as f32 * 0.5;
    let cy_px = h as f32 * 0.5;

    let project = |p: [f32; 3]| -> [f32; 3] {
        let v = [p[0] - center[0], p[1] - center[1], p[2] - center[2]];
        let px = v[0] * right[0] + v[1] * right[1] + v[2] * right[2];
        let py = v[0] * up[0] + v[1] * up[1] + v[2] * up[2];
        let pz = v[0] * fwd[0] + v[1] * fwd[1] + v[2] * fwd[2];
        [cx_px + px * scale, cy_px - py * scale, pz]
    };

    let mut zbuf = vec![f32::NEG_INFINITY; w * h];
    let key_light = [0.45_f32, -0.35, 0.82];
    let rim_light = [-0.60_f32, 0.55, 0.35];
    let stride = (mesh.indices.len() / 24_000).max(1);

    for tri in mesh.indices.iter().step_by(stride) {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.positions.get(tri[0] as usize),
            mesh.positions.get(tri[1] as usize),
            mesh.positions.get(tri[2] as usize),
        ) else {
            continue;
        };
        let pa = project(a);
        let pb = project(b);
        let pc = project(c);

        let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let n = [
            e1[1] * e2[2] - e1[2] * e2[1],
            e1[2] * e2[0] - e1[0] * e2[2],
            e1[0] * e2[1] - e1[1] * e2[0],
        ];
        let nlen = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if nlen <= 1e-12 {
            continue;
        }
        let nn = [n[0] / nlen, n[1] / nlen, n[2] / nlen];
        let ndl = (nn[0] * key_light[0] + nn[1] * key_light[1] + nn[2] * key_light[2]).abs();
        let ndr = (nn[0] * rim_light[0] + nn[1] * rim_light[1] + nn[2] * rim_light[2]).max(0.0);
        let shade = (0.28 + 0.62 * ndl + 0.16 * ndr).clamp(0.0, 1.0);
        let col = egui::Color32::from_rgb(
            (f32::from(base_rgb[0]) * shade).round().clamp(0.0, 255.0) as u8,
            (f32::from(base_rgb[1]) * shade).round().clamp(0.0, 255.0) as u8,
            (f32::from(base_rgb[2]) * shade).round().clamp(0.0, 255.0) as u8,
        );

        let area = (pb[0] - pa[0]) * (pc[1] - pa[1]) - (pb[1] - pa[1]) * (pc[0] - pa[0]);
        if area.abs() < 1e-4 {
            continue;
        }
        let inv_area = 1.0 / area;
        let x0 = pa[0].min(pb[0]).min(pc[0]).floor().max(0.0) as usize;
        let x1 = (pa[0].max(pb[0]).max(pc[0]).ceil() as usize).min(w.saturating_sub(1));
        let y0 = pa[1].min(pb[1]).min(pc[1]).floor().max(0.0) as usize;
        let y1 = (pa[1].max(pb[1]).max(pc[1]).ceil() as usize).min(h.saturating_sub(1));
        if x0 > x1 || y0 > y1 {
            continue;
        }

        for y in y0..=y1 {
            let py = y as f32 + 0.5;
            for x in x0..=x1 {
                let px = x as f32 + 0.5;
                let w0 = ((pb[0] - px) * (pc[1] - py) - (pb[1] - py) * (pc[0] - px)) * inv_area;
                let w1 = ((pc[0] - px) * (pa[1] - py) - (pc[1] - py) * (pa[0] - px)) * inv_area;
                let w2 = 1.0 - w0 - w1;
                if w0 >= -1e-4 && w1 >= -1e-4 && w2 >= -1e-4 {
                    let z = w0 * pa[2] + w1 * pb[2] + w2 * pc[2];
                    let idx = y * w + x;
                    if z > zbuf[idx] {
                        zbuf[idx] = z;
                        pixels[idx] = col;
                    }
                }
            }
        }
    }

    egui::ColorImage::new([w, h], pixels)
}

/// Render an interactive 3D raymarched cutaway cube preview of the active Shell / TPMS settings.
#[allow(clippy::too_many_arguments)]
pub(crate) fn render_shell_cutaway_preview(
    mode: ShellMode,
    tpms: TpmsType,
    wall_mm: f32,
    cell_mm: f32,
    strut_mm: f32,
    bias: f32,
    skeletal: bool,
    width: usize,
    height: usize,
    yaw: f32,
    pitch: f32,
    bg: [u8; 3],
) -> egui::ColorImage {
    let w = width.max(1);
    let h = height.max(1);
    let mut pixels = vec![egui::Color32::from_rgb(bg[0], bg[1], bg[2]); w * h];

    // Preview sample block: 32 × 32 × 32 mm centered at origin (`half = 16 mm`).
    const HALF: f32 = 16.0;
    let wall = wall_mm.clamp(0.4, HALF * 0.75);
    let cell = cell_mm.clamp(1.5, 40.0);
    let freq = std::f32::consts::TAU / cell;
    let half_band = (strut_mm.clamp(0.2, cell * 0.45) / cell * 2.4).clamp(0.08, 1.25);

    let (sy, cy) = yaw.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let right = [cy, -sy, 0.0];
    let up = [-sp * sy, -sp * cy, cp];
    let fwd = [cp * sy, cp * cy, sp];
    let view_dir = [-fwd[0], -fwd[1], -fwd[2]];

    let eval_tpms = |p: [f32; 3]| -> f32 {
        let (x, y, z) = (p[0] * freq, p[1] * freq, p[2] * freq);
        match tpms {
            TpmsType::Gyroid => x.sin() * y.cos() + y.sin() * z.cos() + z.sin() * x.cos(),
            TpmsType::Diamond => {
                x.sin() * y.sin() * z.sin()
                    + x.sin() * y.cos() * z.cos()
                    + x.cos() * y.sin() * z.cos()
                    + x.cos() * y.cos() * z.sin()
            }
            TpmsType::Primitive => x.cos() + y.cos() + z.cos(),
            TpmsType::IWP => {
                2.0 * (x.cos() * y.cos() + y.cos() * z.cos() + z.cos() * x.cos())
                    - ((2.0 * x).cos() + (2.0 * y).cos() + (2.0 * z).cos())
            }
            TpmsType::FischerKochS => {
                (2.0 * x).cos() * y.sin() * z.cos()
                    + x.cos() * (2.0 * y).cos() * z.sin()
                    + x.sin() * y.cos() * (2.0 * z).cos()
            }
            TpmsType::Neovius => {
                3.0 * (x.cos() + y.cos() + z.cos()) + 4.0 * x.cos() * y.cos() * z.cos()
            }
        }
    };

    // Returns (signed_distance, is_lattice_interior)
    let eval_sdf = |p: [f32; 3]| -> (f32, bool) {
        let box_d = (p[0].abs() - HALF)
            .max(p[1].abs() - HALF)
            .max(p[2].abs() - HALF);
        // Front-upper-right octant cutaway (`x > 0 && y > 0 && z > 0`) reveals the interior.
        let cut_d = (-p[0]).max(-p[1]).max(-p[2]);
        let cut_box = box_d.max(-cut_d);
        match mode {
            ShellMode::Fill => (cut_box, false),
            ShellMode::Hollow => {
                let inner = (p[0].abs() - (HALF - wall))
                    .max(p[1].abs() - (HALF - wall))
                    .max(p[2].abs() - (HALF - wall));
                (cut_box.max(-inner), false)
            }
            ShellMode::Tpms => {
                let inner = (p[0].abs() - (HALF - wall))
                    .max(p[1].abs() - (HALF - wall))
                    .max(p[2].abs() - (HALF - wall));
                let shell_d = cut_box.max(-inner);
                let f = eval_tpms(p) - bias;
                let lattice_raw = if skeletal { f } else { f.abs() - half_band };
                // Convert implicit value to approximate mm distance.
                let lattice_mm = lattice_raw / (freq * 1.4);
                let core_d = cut_box.max(inner).max(lattice_mm);
                if core_d < shell_d {
                    (core_d, true)
                } else {
                    (shell_d, false)
                }
            }
        }
    };

    let scale = (HALF * 3.2) / (w.min(h) as f32);
    let key_light = [0.48_f32, -0.35, 0.80];

    for py in 0..h {
        let ny = (h as f32 * 0.5 - (py as f32 + 0.5)) * scale;
        for px in 0..w {
            let nx = ((px as f32 + 0.5) - w as f32 * 0.5) * scale;
            let ro = [
                right[0] * nx + up[0] * ny + fwd[0] * (HALF * 2.8),
                right[1] * nx + up[1] * ny + fwd[1] * (HALF * 2.8),
                right[2] * nx + up[2] * ny + fwd[2] * (HALF * 2.8),
            ];

            // Fast bounding-sphere rejection
            let b_dot = ro[0] * view_dir[0] + ro[1] * view_dir[1] + ro[2] * view_dir[2];
            let r2 = HALF * HALF * 3.1;
            let ro2 = ro[0] * ro[0] + ro[1] * ro[1] + ro[2] * ro[2];
            let disc = b_dot * b_dot - (ro2 - r2);
            if disc < 0.0 {
                continue;
            }
            let sqrt_d = disc.sqrt();
            let mut t_ray = (-b_dot - sqrt_d).max(0.0);
            let t_max = -b_dot + sqrt_d;

            let mut hit_info: Option<([f32; 3], bool)> = None;
            for _ in 0..48 {
                if t_ray > t_max {
                    break;
                }
                let p = [
                    ro[0] + view_dir[0] * t_ray,
                    ro[1] + view_dir[1] * t_ray,
                    ro[2] + view_dir[2] * t_ray,
                ];
                let (d, is_lat) = eval_sdf(p);
                if d < 0.08 {
                    hit_info = Some((p, is_lat));
                    break;
                }
                t_ray += d.max(0.15);
            }

            if let Some((p, is_lat)) = hit_info {
                let eps = 0.12;
                let gx = eval_sdf([p[0] + eps, p[1], p[2]]).0 - eval_sdf([p[0] - eps, p[1], p[2]]).0;
                let gy = eval_sdf([p[0], p[1] + eps, p[2]]).0 - eval_sdf([p[0], p[1] - eps, p[2]]).0;
                let gz = eval_sdf([p[0], p[1], p[2] + eps]).0 - eval_sdf([p[0], p[1], p[2] - eps]).0;
                let glen = (gx * gx + gy * gy + gz * gz).sqrt().max(1e-6);
                let n = [gx / glen, gy / glen, gz / glen];
                let ndl = (n[0] * key_light[0] + n[1] * key_light[1] + n[2] * key_light[2]).max(0.0);
                let shade = (0.30 + 0.70 * ndl).clamp(0.0, 1.0);
                let base = if is_lat {
                    [92.0_f32, 168.0, 224.0]
                } else {
                    [204.0_f32, 208.0, 214.0]
                };
                pixels[py * w + px] = egui::Color32::from_rgb(
                    (base[0] * shade).round().clamp(0.0, 255.0) as u8,
                    (base[1] * shade).round().clamp(0.0, 255.0) as u8,
                    (base[2] * shade).round().clamp(0.0, 255.0) as u8,
                );
            }
        }
    }

    egui::ColorImage::new([w, h], pixels)
}
