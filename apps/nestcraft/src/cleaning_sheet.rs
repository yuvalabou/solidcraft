//! Offscreen high-clarity 3D part thumbnail rendering for printable A4 cleaning sheets.

use std::collections::HashMap;
use std::sync::Arc;

use nestcraft_core::cleaning_sheet::{CleaningSheet, CleaningSheetViewMode};
use nestcraft_core::model::{BuildJob, Transform3x4, TriMesh};
use solidcraft_viewport::vec::{Bounds, Vec3Ops};
use solidcraft_viewport::{Camera, Mesh as TessMesh, Rgb, Scene, SceneLine, SceneMesh, UpAxis, Vec3, png};
use solidcraft_viewport_gpu::capture::Capturer;

/// Output resolution (square) of each part thumbnail in pixels.
pub(crate) const THUMB_SIZE_PX: u32 = 512;

/// Default neutral light-mid cool grey for high-contrast B&W and color printing on white paper.
pub(crate) const PRINT_NEUTRAL_RGB: Rgb = Rgb(206, 214, 224);

/// Default 3/4 isometric angles matching NestCraft's front-right-top view.
pub(crate) const ISO_YAW_RAD: f64 = std::f64::consts::FRAC_PI_4;
pub(crate) const ISO_PITCH_RAD: f64 = 0.615_479_708_670_387_4;

const CREASE_COS_THRESHOLD: f64 = 0.848_048_1; // cos(32 deg)
const SMOOTH_NORMAL_COS_THRESHOLD: f64 = 0.866_025_4; // cos(30 deg)
const MAX_SMOOTH_TRIS: usize = 150_000;
const MAX_CREASE_TRIS: usize = 250_000;

pub(crate) fn transform_linear_point(m: &Transform3x4, p: [f32; 3]) -> Vec3 {
    Vec3::new(
        f64::from(m[0][0]) * f64::from(p[0])
            + f64::from(m[0][1]) * f64::from(p[1])
            + f64::from(m[0][2]) * f64::from(p[2]),
        f64::from(m[1][0]) * f64::from(p[0])
            + f64::from(m[1][1]) * f64::from(p[1])
            + f64::from(m[1][2]) * f64::from(p[2]),
        f64::from(m[2][0]) * f64::from(p[0])
            + f64::from(m[2][1]) * f64::from(p[1])
            + f64::from(m[2][2]) * f64::from(p[2]),
    )
}

pub(crate) fn transform_world_point(m: &Transform3x4, p: [f32; 3]) -> Vec3 {
    transform_linear_point(m, p)
        + Vec3::new(f64::from(m[0][3]), f64::from(m[1][3]), f64::from(m[2][3]))
}

pub(crate) fn linear_det3(m: &Transform3x4) -> f64 {
    let a = f64::from(m[0][0]);
    let b = f64::from(m[0][1]);
    let c = f64::from(m[0][2]);
    let d = f64::from(m[1][0]);
    let e = f64::from(m[1][1]);
    let f = f64::from(m[1][2]);
    let g = f64::from(m[2][0]);
    let h = f64::from(m[2][1]);
    let i = f64::from(m[2][2]);
    a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
}

fn quantize_pos(p: Vec3) -> [i64; 3] {
    [
        (p.x * 1000.0).round() as i64,
        (p.y * 1000.0).round() as i64,
        (p.z * 1000.0).round() as i64,
    ]
}

/// Convert a [`TriMesh`] transformed into its printing orientation (`transform`'s linear 3×3)
/// into a white-background [`Scene`] centered at the origin with crease edge lines.
pub(crate) fn trimesh_to_scene(mesh: &TriMesh, transform: &Transform3x4, color: Rgb) -> (Scene, Bounds) {
    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        let scene = Scene {
            background: Some((Rgb(255, 255, 255), Rgb(255, 255, 255))),
            radius: 1.0,
            ..Default::default()
        };
        return (scene, Bounds::EMPTY);
    }

    let mut bounds = Bounds::EMPTY;
    let mut world_verts: Vec<Vec3> = Vec::with_capacity(mesh.positions.len());
    for p in &mesh.positions {
        let v = transform_linear_point(transform, *p);
        bounds.add(v);
        world_verts.push(v);
    }
    let center = if bounds.is_empty() { Vec3::ZERO } else { bounds.center() };
    for v in &mut world_verts {
        *v -= center;
    }
    let centered_bounds = if bounds.is_empty() {
        Bounds::EMPTY
    } else {
        Bounds {
            min: bounds.min - center,
            max: bounds.max - center,
        }
    };

    let flip_winding = linear_det3(transform) < 0.0;
    let tri_count = mesh.indices.len();
    let mut tri_verts: Vec<[Vec3; 3]> = Vec::with_capacity(tri_count);
    let mut tri_normals: Vec<Vec3> = Vec::with_capacity(tri_count);

    for tri in &mesh.indices {
        let Some(&p0) = world_verts.get(tri[0] as usize) else {
            continue;
        };
        let Some(&p1) = world_verts.get(tri[1] as usize) else {
            continue;
        };
        let Some(&p2) = world_verts.get(tri[2] as usize) else {
            continue;
        };
        let (a, b, c) = if flip_winding { (p0, p2, p1) } else { (p0, p1, p2) };
        let n = (b - a).cross(c - a).normalized().unwrap_or(Vec3::Z);
        tri_verts.push([a, b, c]);
        tri_normals.push(n);
    }

    let valid_tris = tri_verts.len();
    let mut out_positions: Vec<Vec3> = Vec::with_capacity(valid_tris * 3);
    let mut out_normals: Vec<Vec3> = Vec::with_capacity(valid_tris * 3);
    let mut out_triangles: Vec<[u32; 3]> = Vec::with_capacity(valid_tris);
    let mut tri_face: Vec<u32> = Vec::with_capacity(valid_tris);

    if valid_tris <= MAX_SMOOTH_TRIS {
        let mut incident: HashMap<[i64; 3], Vec<usize>> = HashMap::with_capacity(world_verts.len());
        for (ti, verts) in tri_verts.iter().enumerate() {
            for &v in verts {
                incident.entry(quantize_pos(v)).or_default().push(ti);
            }
        }
        for (ti, (&verts, &fnorm)) in tri_verts.iter().zip(&tri_normals).enumerate() {
            let base = out_positions.len() as u32;
            for &v in &verts {
                let q = quantize_pos(v);
                let mut sum = Vec3::ZERO;
                if let Some(nbrs) = incident.get(&q) {
                    for &nj in nbrs {
                        let nn = tri_normals[nj];
                        if nn.dot(fnorm) >= SMOOTH_NORMAL_COS_THRESHOLD {
                            sum += nn;
                        }
                    }
                }
                let smooth_n = sum.normalized().unwrap_or(fnorm);
                out_positions.push(v);
                out_normals.push(smooth_n);
            }
            out_triangles.push([base, base + 1, base + 2]);
            tri_face.push(ti as u32);
        }
    } else {
        for (ti, (&verts, &fnorm)) in tri_verts.iter().zip(&tri_normals).enumerate() {
            let base = out_positions.len() as u32;
            out_positions.extend_from_slice(&verts);
            out_normals.extend_from_slice(&[fnorm, fnorm, fnorm]);
            out_triangles.push([base, base + 1, base + 2]);
            tri_face.push(ti as u32);
        }
    }

    let mut lines = Vec::new();
    if valid_tris <= MAX_CREASE_TRIS && !world_verts.is_empty() {
        #[derive(Clone, Copy)]
        struct EdgeInfo {
            a: Vec3,
            b: Vec3,
            n0: Vec3,
            n1: Option<Vec3>,
            count: u32,
        }
        let mut edges: HashMap<([i64; 3], [i64; 3]), EdgeInfo> = HashMap::with_capacity(valid_tris * 2);
        for (&verts, &fnorm) in tri_verts.iter().zip(&tri_normals) {
            for e in 0..3 {
                let va = verts[e];
                let vb = verts[(e + 1) % 3];
                let qa = quantize_pos(va);
                let qb = quantize_pos(vb);
                if qa == qb {
                    continue;
                }
                let key = if qa < qb { (qa, qb) } else { (qb, qa) };
                edges
                    .entry(key)
                    .and_modify(|info| {
                        info.count += 1;
                        if info.n1.is_none() {
                            info.n1 = Some(fnorm);
                        }
                    })
                    .or_insert(EdgeInfo {
                        a: va,
                        b: vb,
                        n0: fnorm,
                        n1: None,
                        count: 1,
                    });
            }
        }
        for info in edges.into_values() {
            let is_crease = match (info.count, info.n1) {
                (1, _) => true,
                (2, Some(n1)) => info.n0.dot(n1) < CREASE_COS_THRESHOLD,
                _ => false,
            };
            if is_crease {
                lines.push(SceneLine {
                    points: vec![info.a, info.b],
                    color: Rgb(50, 58, 68),
                    alpha: 0.55,
                    width: 1.1,
                    on_top: false,
                    motion_slot: 0,
                });
            }
        }
    }

    let tess = TessMesh {
        positions: out_positions,
        normals: out_normals,
        triangles: out_triangles,
        tri_face,
        ..Default::default()
    };

    let radius = if centered_bounds.is_empty() {
        1.0
    } else {
        (centered_bounds.diagonal() * 0.5).max(1.0)
    };

    let scene = Scene {
        meshes: vec![SceneMesh::solid(Arc::new(tess), color)],
        lines,
        background: Some((Rgb(255, 255, 255), Rgb(255, 255, 255))),
        radius,
        ..Default::default()
    };
    (scene, centered_bounds)
}

/// Fit an orthographic camera tightly around the projected 2D silhouette of `positions`
/// (or `bounds` when `positions` is empty) for a `width × height` viewport.
pub(crate) fn fit_ortho_camera_with_aspect(
    positions: &[Vec3],
    bounds: &Bounds,
    yaw: f64,
    pitch: f64,
    width: u32,
    height: u32,
    min_half_span: f64,
) -> Camera {
    let mut cam = Camera {
        target: Vec3::ZERO,
        yaw,
        pitch,
        roll: 0.0,
        distance: 100.0,
        fov: 0.0,
        up: UpAxis::Z,
        frame: None,
    };
    if positions.is_empty() && bounds.is_empty() {
        return cam;
    }

    let (right, up, _) = cam.basis();
    let mut min_u = f64::INFINITY;
    let mut max_u = f64::NEG_INFINITY;
    let mut min_v = f64::INFINITY;
    let mut max_v = f64::NEG_INFINITY;

    if !positions.is_empty() {
        let step = (positions.len() / 20_000).max(1);
        for p in positions.iter().step_by(step) {
            let u = p.dot(right);
            let v = p.dot(up);
            min_u = min_u.min(u);
            max_u = max_u.max(u);
            min_v = min_v.min(v);
            max_v = max_v.max(v);
        }
    } else {
        for x in [bounds.min.x, bounds.max.x] {
            for y in [bounds.min.y, bounds.max.y] {
                for z in [bounds.min.z, bounds.max.z] {
                    let p = Vec3::new(x, y, z);
                    let u = p.dot(right);
                    let v = p.dot(up);
                    min_u = min_u.min(u);
                    max_u = max_u.max(u);
                    min_v = min_v.min(v);
                    max_v = max_v.max(v);
                }
            }
        }
    }

    if min_u.is_finite() && max_u.is_finite() && min_v.is_finite() && max_v.is_finite() {
        let cu = (min_u + max_u) * 0.5;
        let cv = (min_v + max_v) * 0.5;
        cam.target = right * cu + up * cv;
        let aspect = f64::from(width.max(1)) / f64::from(height.max(1));
        let half_w = (max_u - min_u) * 0.5;
        let half_h = (max_v - min_v) * 0.5;
        let half_span = half_h.max(half_w / aspect).max(min_half_span) * 1.12;
        cam.distance = (half_span / 0.4).max(1.0);
    } else {
        cam.fit(bounds);
    }
    cam
}

/// Fit a square orthographic camera tightly around the projected 2D silhouette of `positions`.
pub(crate) fn fit_ortho_camera(positions: &[Vec3], bounds: &Bounds, yaw: f64, pitch: f64) -> Camera {
    fit_ortho_camera_with_aspect(positions, bounds, yaw, pitch, 1, 1, 0.5)
}

/// Render `scene` from `cam` at `width × height` into PNG bytes, using GPU AO capture when available.
pub(crate) fn render_scene_png(
    capturer: Option<&Capturer>,
    scene: &Scene,
    cam: &Camera,
    width: u32,
    height: u32,
    ao_radius: f32,
) -> Vec<u8> {
    let rgba = capturer
        .and_then(|c| c.rgba_occluded(scene, cam, width, height, ao_radius).ok())
        .unwrap_or_else(|| {
            solidcraft_viewport::render(scene, cam, width as usize, height as usize).rgba
        });
    png(width as usize, height as usize, rgba).unwrap_or_default()
}

/// Render a crisp white-background PNG thumbnail of `mesh` in `transform`'s printing orientation.
pub(crate) fn render_part_png(
    capturer: Option<&Capturer>,
    mesh: &TriMesh,
    transform: &Transform3x4,
    color: Rgb,
    yaw: f64,
    pitch: f64,
    size_px: u32,
) -> Vec<u8> {
    let (scene, bounds) = trimesh_to_scene(mesh, transform, color);
    let positions = scene
        .meshes
        .first()
        .map(|sm| sm.mesh.positions.as_slice())
        .unwrap_or(&[]);
    let cam = fit_ortho_camera(positions, &bounds, yaw, pitch);
    let ao_radius = (scene.radius as f32 * 0.08).clamp(0.5, 40.0);
    render_scene_png(capturer, &scene, &cam, size_px, size_px, ao_radius)
}

/// Populate all primary (and optional opposite-angle secondary) PNG thumbnails on `sheet`.
pub(crate) fn render_cleaning_sheet_thumbnails(
    sheet: &mut CleaningSheet,
    job: &BuildJob,
    capturer: Option<&Capturer>,
    current_cam_angles: (f64, f64),
    progress: Option<&dyn Fn(usize, usize)>,
) {
    let (primary_yaw, primary_pitch) = match sheet.config.view_mode {
        CleaningSheetViewMode::CurrentCamera => current_cam_angles,
        CleaningSheetViewMode::Isometric | CleaningSheetViewMode::DualIsoAndOpposite => {
            (ISO_YAW_RAD, ISO_PITCH_RAD)
        }
    };
    let dual = sheet.config.view_mode == CleaningSheetViewMode::DualIsoAndOpposite;
    let keep_colors = sheet.config.keep_part_colors;
    let total = sheet.items.len().max(1);

    if let Some(cb) = progress {
        cb(0, total);
    }

    for (idx, item) in sheet.items.iter_mut().enumerate() {
        if let Some(proto) = job.part(item.part_id) {
            let color = if keep_colors {
                item.color_rgb
                    .map_or(PRINT_NEUTRAL_RGB, |[r, g, b]| Rgb(r, g, b))
            } else {
                PRINT_NEUTRAL_RGB
            };
            item.thumb_primary_png = render_part_png(
                capturer,
                &proto.mesh,
                &item.representative_transform,
                color,
                primary_yaw,
                primary_pitch,
                THUMB_SIZE_PX,
            );
            if dual {
                item.thumb_secondary_png = Some(render_part_png(
                    capturer,
                    &proto.mesh,
                    &item.representative_transform,
                    color,
                    primary_yaw + std::f64::consts::PI,
                    ISO_PITCH_RAD,
                    THUMB_SIZE_PX,
                ));
            }
        }
        if let Some(cb) = progress {
            cb(idx + 1, total);
        }
    }
}
