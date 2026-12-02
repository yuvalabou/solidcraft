//! Offscreen 4-view platform renderer (Isometric + Front / Top / Side) for A4 quote sheets.

use std::sync::Arc;

use nestcraft_core::model::{BuildJob, Transform3x4, TriMesh};
use nestcraft_core::report::{ReportViews, is_bounds_inside_machine};
use solidcraft_viewport::vec::{Bounds, Vec3Ops};
use solidcraft_viewport::{
    Camera, Mesh as TessMesh, Rgb, Scene, SceneLine, SceneMesh, UpAxis, Vec3, png,
};
use solidcraft_viewport_gpu::capture::Capturer;

use crate::cleaning_sheet::{ISO_PITCH_RAD, ISO_YAW_RAD};

const ISO_W: u32 = 960;
const ISO_H: u32 = 720;
const ORTHO_ELEV_W: u32 = 640;
const ORTHO_ELEV_H: u32 = 300;
const TOP_SIZE: u32 = 640;

/// Print-friendly distinct part palette used when an instance has no custom RGB color.
const PART_PALETTE: &[Rgb] = &[
    Rgb(72, 114, 184),  // steel blue
    Rgb(138, 168, 134), // sage green
    Rgb(218, 132, 42),  // warm amber
    Rgb(156, 56, 152),  // plum
    Rgb(64, 156, 168),  // teal
    Rgb(198, 86, 86),   // terracotta
    Rgb(120, 126, 140), // slate
    Rgb(176, 152, 68),  // ochre
];

fn transform_world_point(m: &Transform3x4, p: [f32; 3]) -> Vec3 {
    Vec3::new(
        f64::from(m[0][0]) * f64::from(p[0])
            + f64::from(m[0][1]) * f64::from(p[1])
            + f64::from(m[0][2]) * f64::from(p[2])
            + f64::from(m[0][3]),
        f64::from(m[1][0]) * f64::from(p[0])
            + f64::from(m[1][1]) * f64::from(p[1])
            + f64::from(m[1][2]) * f64::from(p[2])
            + f64::from(m[1][3]),
        f64::from(m[2][0]) * f64::from(p[0])
            + f64::from(m[2][1]) * f64::from(p[1])
            + f64::from(m[2][2]) * f64::from(p[2])
            + f64::from(m[2][3]),
    )
}

fn linear_det3(m: &Transform3x4) -> f64 {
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

fn instance_to_tess(mesh: &TriMesh, transform: &Transform3x4, out_bounds: &mut Bounds) -> TessMesh {
    let flip = linear_det3(transform) < 0.0;
    let mut positions = Vec::with_capacity(mesh.indices.len() * 3);
    let mut normals = Vec::with_capacity(mesh.indices.len() * 3);
    let mut triangles = Vec::with_capacity(mesh.indices.len());
    let mut tri_face = Vec::with_capacity(mesh.indices.len());

    for (ti, tri) in mesh.indices.iter().enumerate() {
        let Some(&raw0) = mesh.positions.get(tri[0] as usize) else {
            continue;
        };
        let Some(&raw1) = mesh.positions.get(tri[1] as usize) else {
            continue;
        };
        let Some(&raw2) = mesh.positions.get(tri[2] as usize) else {
            continue;
        };
        let p0 = transform_world_point(transform, raw0);
        let p1 = transform_world_point(transform, raw1);
        let p2 = transform_world_point(transform, raw2);
        let (a, b, c) = if flip { (p0, p2, p1) } else { (p0, p1, p2) };
        let n = (b - a).cross(c - a).normalized().unwrap_or(Vec3::Z);
        out_bounds.add(a);
        out_bounds.add(b);
        out_bounds.add(c);
        let base = positions.len() as u32;
        positions.extend_from_slice(&[a, b, c]);
        normals.extend_from_slice(&[n, n, n]);
        triangles.push([base, base + 1, base + 2]);
        tri_face.push(ti as u32);
    }

    TessMesh {
        positions,
        normals,
        triangles,
        tri_face,
        ..Default::default()
    }
}

fn build_bed_grid_lines(
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    z_guide_height: f64,
    include_z_guides: bool,
) -> Vec<SceneLine> {
    let mut lines = Vec::new();
    let step = 20.0;
    let minor = Rgb(212, 216, 222);
    let border = Rgb(155, 162, 172);

    // Outer bed rectangle on Z = 0.
    let corners = [
        Vec3::new(min_x, min_y, 0.0),
        Vec3::new(max_x, min_y, 0.0),
        Vec3::new(max_x, max_y, 0.0),
        Vec3::new(min_x, max_y, 0.0),
        Vec3::new(min_x, min_y, 0.0),
    ];
    lines.push(SceneLine {
        points: corners.to_vec(),
        color: border,
        alpha: 0.9,
        width: 1.2,
        on_top: false,
        motion_slot: 0,
    });

    let mut x = min_x + step;
    while x < max_x - 0.5 {
        lines.push(SceneLine {
            points: vec![Vec3::new(x, min_y, 0.0), Vec3::new(x, max_y, 0.0)],
            color: minor,
            alpha: 0.75,
            width: 0.7,
            on_top: false,
            motion_slot: 0,
        });
        x += step;
    }

    let mut y = min_y + step;
    while y < max_y - 0.5 {
        lines.push(SceneLine {
            points: vec![Vec3::new(min_x, y, 0.0), Vec3::new(max_x, y, 0.0)],
            color: minor,
            alpha: 0.75,
            width: 0.7,
            on_top: false,
            motion_slot: 0,
        });
        y += step;
    }

    if include_z_guides && z_guide_height > 1.0 {
        for &(cx, cy) in &[(min_x, min_y), (max_x, min_y), (min_x, max_y)] {
            lines.push(SceneLine {
                points: vec![Vec3::new(cx, cy, 0.0), Vec3::new(cx, cy, z_guide_height)],
                color: border,
                alpha: 0.55,
                width: 0.9,
                on_top: false,
                motion_slot: 0,
            });
        }
    }

    lines
}

fn fit_ortho_camera_aspect(bounds: &Bounds, yaw: f64, pitch: f64, width: u32, height: u32) -> Camera {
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
    if bounds.is_empty() {
        return cam;
    }

    let (right, up, _) = cam.basis();
    let mut min_u = f64::INFINITY;
    let mut max_u = f64::NEG_INFINITY;
    let mut min_v = f64::INFINITY;
    let mut max_v = f64::NEG_INFINITY;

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

    if min_u.is_finite() && max_u.is_finite() && min_v.is_finite() && max_v.is_finite() {
        let cu = (min_u + max_u) * 0.5;
        let cv = (min_v + max_v) * 0.5;
        cam.target = right * cu + up * cv;
        let aspect = (f64::from(width.max(1))) / (f64::from(height.max(1)));
        let half_w = (max_u - min_u) * 0.5;
        let half_h = (max_v - min_v) * 0.5;
        let half_v = half_h.max(half_w / aspect).max(1.0) * 1.12;
        cam.distance = (half_v / 0.4).max(1.0);
    } else {
        cam.fit(bounds);
    }
    cam
}

fn render_scene_png(
    capturer: Option<&Capturer>,
    scene: &Scene,
    cam: &Camera,
    width: u32,
    height: u32,
) -> Vec<u8> {
    let ao_radius = (scene.radius as f32 * 0.06).clamp(0.5, 35.0);
    let rgba = capturer
        .and_then(|c| c.rgba_occluded(scene, cam, width, height, ao_radius).ok())
        .unwrap_or_else(|| {
            solidcraft_viewport::render(scene, cam, width as usize, height as usize).rgba
        });
    png(width as usize, height as usize, rgba).unwrap_or_default()
}

/// Render all 4 platform views (Isometric, Front, Top, Side) for visible inside-machine parts.
pub(crate) fn render_platform_views(job: &BuildJob, capturer: Option<&Capturer>) -> ReportViews {
    let mut part_meshes: Vec<SceneMesh> = Vec::new();
    let mut parts_bounds = Bounds::EMPTY;

    for inst in &job.instances {
        if !job.is_instance_visible(inst) {
            continue;
        }
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let wb = inst.mesh_world_bounds(&proto.mesh);
        if !is_bounds_inside_machine(job, wb) {
            continue;
        }
        let color = inst.color.map_or_else(
            || PART_PALETTE[(inst.part_id.0 as usize) % PART_PALETTE.len()],
            |[r, g, b]| Rgb(r, g, b),
        );
        let tess = instance_to_tess(&proto.mesh, &inst.transform, &mut parts_bounds);
        if !tess.triangles.is_empty() {
            part_meshes.push(SceneMesh::solid(Arc::new(tess), color));
        }
    }

    if part_meshes.is_empty() || parts_bounds.is_empty() {
        return ReportViews::default();
    }

    let ([min_x, min_y], [max_x, max_y]) = job.bed_xy_bounds();
    let (bx0, bx1) = (f64::from(min_x), f64::from(max_x));
    let (by0, by1) = (f64::from(min_y), f64::from(max_y));
    let z_guide = (parts_bounds.max.z * 1.4).max(30.0);

    let mut bed_and_parts_bounds = parts_bounds;
    bed_and_parts_bounds.add(Vec3::new(bx0, by0, 0.0));
    bed_and_parts_bounds.add(Vec3::new(bx1, by1, 0.0));

    let radius = (bed_and_parts_bounds.diagonal() * 0.5).max(1.0);

    let mut scene = Scene {
        meshes: part_meshes,
        lines: build_bed_grid_lines(bx0, bx1, by0, by1, z_guide, true),
        background: Some((Rgb(255, 255, 255), Rgb(255, 255, 255))),
        radius,
        ..Default::default()
    };

    let iso_cam = fit_ortho_camera_aspect(
        &bed_and_parts_bounds,
        ISO_YAW_RAD,
        ISO_PITCH_RAD,
        ISO_W,
        ISO_H,
    );
    let iso_png = render_scene_png(capturer, &scene, &iso_cam, ISO_W, ISO_H);

    // Top view: bed grid without Z guides.
    scene.lines = build_bed_grid_lines(bx0, bx1, by0, by1, 0.0, false);
    let top_cam = fit_ortho_camera_aspect(
        &bed_and_parts_bounds,
        -std::f64::consts::FRAC_PI_2,
        std::f64::consts::FRAC_PI_2 - 1e-4,
        TOP_SIZE,
        TOP_SIZE,
    );
    let top_png = render_scene_png(capturer, &scene, &top_cam, TOP_SIZE, TOP_SIZE);

    // Clean orthographic elevation views (parts only, pure white background).
    scene.lines.clear();
    scene.radius = (parts_bounds.diagonal() * 0.5).max(1.0);
    let front_cam = fit_ortho_camera_aspect(
        &parts_bounds,
        -std::f64::consts::FRAC_PI_2,
        0.0,
        ORTHO_ELEV_W,
        ORTHO_ELEV_H,
    );
    let front_png = render_scene_png(capturer, &scene, &front_cam, ORTHO_ELEV_W, ORTHO_ELEV_H);

    let side_cam = fit_ortho_camera_aspect(&parts_bounds, 0.0, 0.0, ORTHO_ELEV_W, ORTHO_ELEV_H);
    let side_png = render_scene_png(capturer, &scene, &side_cam, ORTHO_ELEV_W, ORTHO_ELEV_H);

    ReportViews {
        iso_png,
        front_png,
        top_png,
        side_png,
    }
}
