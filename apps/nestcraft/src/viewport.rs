//! 3D viewport scene builder, hardware instancing, camera controls, and ray picking.

use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use nestcraft_core::manifold::MeshErrors;
use nestcraft_core::model::{
    Aabb, BedOrigin, BuildJob, IDENTITY_TRANSFORM, InstanceId, MachineProfile, PartId, PartPrototype,
    Transform3x4, TriMesh, transform_point,
};
use solidcraft_theme::Tokens;
use solidcraft_viewport::{Camera, StandardView, UpAxis};
use solidcraft_viewport_gpu::view::{
    EDGE_SEG_SIZE, GpuScene, InstanceLook, InstancedMesh, Material, Palette, PaletteIndex,
    SharedEdges, SharedTris,
};

/// Convert a pure-Rust [`TriMesh`] into GPU-ready flat-shaded [`SharedTris`].
pub fn mesh_to_shared_tris(mesh: &TriMesh) -> Arc<SharedTris> {
    let mut vertices = Vec::with_capacity(mesh.indices.len() * 3 * 24);
    let mut indices = Vec::with_capacity(mesh.indices.len() * 3);
    let mut next_idx = 0_u32;

    for (tri_i, tri) in mesh.indices.iter().enumerate() {
        let n = mesh.tri_normals.get(tri_i).copied().unwrap_or([0.0, 0.0, 1.0]);
        for &vi in tri {
            let p = mesh.positions.get(vi as usize).copied().unwrap_or([0.0, 0.0, 0.0]);
            for f in p.into_iter().chain(n) {
                vertices.extend_from_slice(&f.to_le_bytes());
            }
            indices.push(next_idx);
            next_idx += 1;
        }
    }

    Arc::new(SharedTris {
        vertices,
        indices,
        // Vertices are emitted unshared with exact precomputed face normals; keep `flat: false`
        // so the shader uses those normals directly instead of noisy `dpdx`/`dpdy` derivatives.
        flat: false,
        bounds: mesh.bounds,
    })
}

/// Cosine of the 28-degree crease threshold matching Measure Studio's sharp-edge extraction.
const FEATURE_EDGE_CREASE_COS: f32 = 0.882_947_6;

fn quantize_edge_pos(p: [f32; 3]) -> Option<[i64; 3]> {
    if !p.iter().all(|v| v.is_finite()) {
        return None;
    }
    const LIMIT: f64 = 1.0e12;
    let q = |v: f32| (f64::from(v) * 1000.0).clamp(-LIMIT, LIMIT).round() as i64;
    Some([q(p[0]), q(p[1]), q(p[2])])
}

/// Extract sharp crease and open/non-manifold edges from a [`TriMesh`] into GPU-ready
/// instanced [`SharedEdges`]. Returns `None` when the mesh has no feature edges.
pub fn mesh_to_shared_edges(mesh: &TriMesh) -> Option<Arc<SharedEdges>> {
    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        return None;
    }
    let cos_thresh = FEATURE_EDGE_CREASE_COS;

    let mut weld_map: HashMap<[i64; 3], usize> = HashMap::with_capacity(mesh.positions.len());
    let mut welded_pos: Vec<[f32; 3]> = Vec::with_capacity(mesh.positions.len());
    let mut local_to_weld: Vec<Option<usize>> = Vec::with_capacity(mesh.positions.len());

    for &p in &mesh.positions {
        let Some(key) = quantize_edge_pos(p) else {
            local_to_weld.push(None);
            continue;
        };
        let wid = *weld_map.entry(key).or_insert_with(|| {
            let id = welded_pos.len();
            welded_pos.push(p);
            id
        });
        local_to_weld.push(Some(wid));
    }

    let mut edge_adj: HashMap<(usize, usize), ([f32; 3], Option<[f32; 3]>, u32)> =
        HashMap::with_capacity(mesh.indices.len() * 2);

    for (tri_i, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
        let (Some(Some(w0)), Some(Some(w1)), Some(Some(w2))) = (
            local_to_weld.get(i0 as usize).copied(),
            local_to_weld.get(i1 as usize).copied(),
            local_to_weld.get(i2 as usize).copied(),
        ) else {
            continue;
        };
        if w0 == w1 || w1 == w2 || w2 == w0 {
            continue;
        }
        let n = mesh.tri_normals.get(tri_i).copied().unwrap_or([0.0, 0.0, 1.0]);
        let len_sq = n[0] * n[0] + n[1] * n[1] + n[2] * n[2];
        if !len_sq.is_finite() || len_sq < 1e-10 {
            continue;
        }
        let inv_len = len_sq.sqrt().recip();
        let n = [n[0] * inv_len, n[1] * inv_len, n[2] * inv_len];

        for (a, b) in [(w0, w1), (w1, w2), (w2, w0)] {
            let key = if a < b { (a, b) } else { (b, a) };
            edge_adj
                .entry(key)
                .and_modify(|e| {
                    if e.1.is_none() {
                        e.1 = Some(n);
                    }
                    e.2 = e.2.saturating_add(1);
                })
                .or_insert((n, None, 1));
        }
    }

    let mut records = Vec::new();
    let mut seg_idx: u32 = 0;
    for ((wa, wb), (n0, n1_opt, count)) in edge_adj {
        let keep = match n1_opt {
            None => true,
            Some(n1) => {
                let dot = (n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2]).clamp(-1.0, 1.0);
                count != 2 || dot <= cos_thresh
            }
        };
        if !keep {
            continue;
        }
        let (Some(&a), Some(&b)) = (welded_pos.get(wa), welded_pos.get(wb)) else {
            continue;
        };
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let dz = b[2] - a[2];
        if dx * dx + dy * dy + dz * dz < 1e-8 {
            continue;
        }
        let words = [
            a[0].to_bits(),
            a[1].to_bits(),
            a[2].to_bits(),
            0_u32,
            b[0].to_bits(),
            b[1].to_bits(),
            b[2].to_bits(),
            seg_idx,
        ];
        records.reserve(EDGE_SEG_SIZE);
        for w in words {
            records.extend_from_slice(&w.to_le_bytes());
        }
        seg_idx = seg_idx.saturating_add(1);
    }

    if records.is_empty() {
        return None;
    }

    Some(Arc::new(SharedEdges {
        levels: vec![(records, 0.0)],
    }))
}

/// Cached GPU triangle meshes for parts and the optional no-build zone.
#[derive(Default)]
pub struct SceneCache {
    pub parts: HashMap<PartId, Arc<SharedTris>>,
    pub part_edges: HashMap<PartId, (Arc<TriMesh>, Option<Arc<SharedEdges>>)>,
    pub show_edges: bool,
    pub no_build_zone: Option<(Arc<TriMesh>, Arc<SharedTris>)>,
    pub unit_cube: Option<Arc<SharedTris>>,
    pub thermal_colors: Option<HashMap<InstanceId, [u8; 4]>>,
    pub thermal_cloud: Option<Arc<nestcraft_core::thermal::ThermalCloud>>,
    pub boolean_role_colors: Option<HashMap<InstanceId, [u8; 4]>>,
    pub collision_ids: HashSet<InstanceId>,
    pub interlock_ids: HashSet<InstanceId>,
    pub max_z_limit_mm: Option<f32>,
    pub z_warning_threshold_mm: Option<f32>,
}

impl SceneCache {
    fn part_tris(&mut self, part_id: PartId, mesh: &TriMesh) -> Arc<SharedTris> {
        self.parts
            .entry(part_id)
            .or_insert_with(|| mesh_to_shared_tris(mesh))
            .clone()
    }

    fn part_edges(&mut self, part_id: PartId, mesh: &Arc<TriMesh>) -> Option<Arc<SharedEdges>> {
        if let Some((cached_mesh, cached_edges)) = self.part_edges.get(&part_id)
            && Arc::ptr_eq(cached_mesh, mesh)
        {
            return cached_edges.clone();
        }
        let edges = mesh_to_shared_edges(mesh);
        self.part_edges
            .insert(part_id, (mesh.clone(), edges.clone()));
        edges
    }

    fn unit_cube_tris(&mut self) -> Arc<SharedTris> {
        if let Some(tris) = &self.unit_cube {
            return tris.clone();
        }
        let p = [
            [-0.5_f32, -0.5, -0.5],
            [0.5, -0.5, -0.5],
            [0.5, 0.5, -0.5],
            [-0.5, 0.5, -0.5],
            [-0.5, -0.5, 0.5],
            [0.5, -0.5, 0.5],
            [0.5, 0.5, 0.5],
            [-0.5, 0.5, 0.5],
        ];
        let tris_idx: [([usize; 3], [f32; 3]); 12] = [
            ([0, 2, 1], [0.0, 0.0, -1.0]),
            ([0, 3, 2], [0.0, 0.0, -1.0]),
            ([4, 5, 6], [0.0, 0.0, 1.0]),
            ([4, 6, 7], [0.0, 0.0, 1.0]),
            ([0, 1, 5], [0.0, -1.0, 0.0]),
            ([0, 5, 4], [0.0, -1.0, 0.0]),
            ([1, 2, 6], [1.0, 0.0, 0.0]),
            ([1, 6, 5], [1.0, 0.0, 0.0]),
            ([2, 3, 7], [0.0, 1.0, 0.0]),
            ([2, 7, 6], [0.0, 1.0, 0.0]),
            ([3, 0, 4], [-1.0, 0.0, 0.0]),
            ([3, 4, 7], [-1.0, 0.0, 0.0]),
        ];
        let mut vertices = Vec::with_capacity(12 * 3 * 24);
        let mut indices = Vec::with_capacity(12 * 3);
        let mut next_idx = 0_u32;
        for (idx, n) in tris_idx {
            for vi in idx {
                for f in p[vi].into_iter().chain(n) {
                    vertices.extend_from_slice(&f.to_le_bytes());
                }
                indices.push(next_idx);
                next_idx += 1;
            }
        }
        let tris = Arc::new(SharedTris {
            vertices,
            indices,
            flat: false,
            bounds: [[-0.5, -0.5, -0.5], [0.5, 0.5, 0.5]],
        });
        self.unit_cube = Some(tris.clone());
        tris
    }

    fn no_build_zone_tris(&mut self, mesh: &Arc<TriMesh>) -> Arc<SharedTris> {
        if let Some((cached_mesh, tris)) = &self.no_build_zone
            && Arc::ptr_eq(cached_mesh, mesh)
        {
            return tris.clone();
        }
        let tris = mesh_to_shared_tris(mesh);
        self.no_build_zone = Some((mesh.clone(), tris.clone()));
        tris
    }
}

enum IdLookup<'a> {
    Slice(&'a [InstanceId]),
    Set(HashSet<InstanceId>),
}

impl<'a> IdLookup<'a> {
    fn from_slice(ids: &'a [InstanceId]) -> Self {
        if ids.len() > 8 {
            Self::Set(ids.iter().copied().collect())
        } else {
            Self::Slice(ids)
        }
    }

    fn contains(&self, id: InstanceId) -> bool {
        match self {
            Self::Slice(ids) => ids.contains(&id),
            Self::Set(set) => set.contains(&id),
        }
    }
}

/// Default RGB color for parts that do not have a custom per-instance color.
pub const DEFAULT_PART_RGB: [u8; 3] = [170, 200, 255];

/// Curated matte-friendly distinct colors assigned to imported parts in order.
/// Avoids bright orange/amber (selection highlight) and saturated red (collision/error).
pub const IMPORT_PART_PALETTE: &[[u8; 3]] = &[
    [96, 152, 224],  // Steel Blue
    [88, 186, 134],  // Sage Green
    [164, 120, 222], // Soft Violet
    [66, 186, 200],  // Teal Cyan
    [186, 184, 92],  // Olive Gold
    [206, 126, 178], // Dusty Rose
    [118, 198, 102], // Meadow Green
    [112, 136, 224], // Periwinkle
    [198, 148, 104], // Warm Sand
    [92, 170, 178],  // Slate Teal
    [152, 176, 118], // Moss
    [146, 138, 204], // Lavender
];

fn hsv_to_rgb_u8(h_deg: f32, s: f32, v: f32) -> [u8; 3] {
    let h = h_deg.rem_euclid(360.0) / 60.0;
    let c = v * s;
    let x = c * (1.0 - (h % 2.0 - 1.0).abs());
    let m = v - c;
    let (r, g, b) = if h < 1.0 {
        (c, x, 0.0)
    } else if h < 2.0 {
        (x, c, 0.0)
    } else if h < 3.0 {
        (0.0, c, x)
    } else if h < 4.0 {
        (0.0, x, c)
    } else if h < 5.0 {
        (x, 0.0, c)
    } else {
        (c, 0.0, x)
    };
    [
        ((r + m) * 255.0).round().clamp(0.0, 255.0) as u8,
        ((g + m) * 255.0).round().clamp(0.0, 255.0) as u8,
        ((b + m) * 255.0).round().clamp(0.0, 255.0) as u8,
    ]
}

/// Pick the next distinct RGB color not present in `used`, trying
/// [`IMPORT_PART_PALETTE`] first and then a golden-angle HSV sequence.
pub fn next_distinct_color(used: &HashSet<[u8; 3]>) -> [u8; 3] {
    if let Some(&rgb) = IMPORT_PART_PALETTE.iter().find(|c| !used.contains(*c)) {
        return rgb;
    }
    for offset in 0..512 {
        let step = used.len() + offset;
        let hue = (step as f32 * 137.508 + 195.0).rem_euclid(360.0);
        if !(45.0..=340.0).contains(&hue) {
            continue;
        }
        let candidate = hsv_to_rgb_u8(hue, 0.48, 0.84);
        if !used.contains(&candidate) {
            return candidate;
        }
    }
    hsv_to_rgb_u8(
        (used.len() as f32 * 137.508 + 195.0).rem_euclid(360.0),
        0.48,
        0.84,
    )
}

/// Choose a distinct RGB color for an imported `part_id`.
///
/// Reuses the color of an existing instance of `part_id` when present so duplicate
/// geometry shares one color. Otherwise picks the first unused color from
/// [`IMPORT_PART_PALETTE`], falling back to a golden-angle HSV sequence.
pub fn next_import_color(job: &BuildJob, part_id: PartId) -> [u8; 3] {
    if let Some(existing) = job
        .instances
        .iter()
        .find(|i| i.part_id == part_id)
        .and_then(|i| i.color)
    {
        return existing;
    }
    let used: HashSet<[u8; 3]> = job.instances.iter().filter_map(|i| i.color).collect();
    next_distinct_color(&used)
}

fn directional_light(dir: [f32; 3], intensity: f32) -> [f32; 16] {
    [
        dir[0], dir[1], dir[2], 0.0,
        intensity, intensity, intensity, 0.0,
        0.0, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.0, 0.0,
    ]
}

fn ambient_light(intensity: f32) -> [f32; 16] {
    [
        0.0, 0.0, 0.0, 4.0,
        intensity, intensity, intensity, 0.0,
        0.0, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.0, 0.0,
    ]
}

/// Viewport lighting rig for [`solidcraft_viewport_gpu::view::Frame::product_lights`].
///
/// Preserves the three upper studio lights and adds balanced lower fill lights plus subtle
/// ambient illumination so undersides and overhangs remain clearly readable from below.
pub fn viewport_lights() -> Vec<[f32; 16]> {
    vec![
        // Upper studio lights (matching `crates/viewport-gpu/src/pbr.rs`).
        directional_light([0.6, 0.0, 0.8], 3.0),
        directional_light([-0.8, 0.0, 0.6], 1.0),
        directional_light([0.0, -0.6, 0.8], 1.5),
        // Bottom fill lights so undersides are clearly lit when orbiting underneath.
        directional_light([-0.4, 0.45, -0.8], 2.2),
        directional_light([0.55, -0.45, -0.7], 1.3),
        // Subtle ambient fill to keep deep creases readable.
        ambient_light(0.30),
    ]
}

/// Item(s) currently being dragged in a separate [`solidcraft_viewport_gpu::view::MovingLayer`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DragExclude {
    Instances(Vec<InstanceId>),
    NoBuildZone,
}

fn new_instanced_mesh(
    key: u64,
    tris: Arc<SharedTris>,
    look: InstanceLook,
    closed: bool,
) -> InstancedMesh {
    InstancedMesh {
        key,
        tris,
        instances: Vec::new(),
        look,
        levels: Vec::new(),
        closed,
        edges: None,
    }
}

fn single_instance_mesh(
    key: u64,
    tris: Arc<SharedTris>,
    look: InstanceLook,
    closed: bool,
    transform: Transform3x4,
    color: PaletteIndex,
) -> InstancedMesh {
    let mut mesh = new_instanced_mesh(key, tris, look, closed);
    mesh.place(transform, color);
    mesh
}

#[allow(clippy::too_many_arguments)]
fn single_instance_mesh_edged(
    key: u64,
    tris: Arc<SharedTris>,
    look: InstanceLook,
    closed: bool,
    transform: Transform3x4,
    color: PaletteIndex,
    edges: Option<Arc<SharedEdges>>,
    edge_color: PaletteIndex,
) -> InstancedMesh {
    let mut mesh = new_instanced_mesh(key, tris, look, closed);
    if let Some(e) = edges {
        mesh.edges = Some(e);
        mesh.place_edged(transform, color, edge_color, edge_color);
    } else {
        mesh.place(transform, color);
    }
    mesh
}

fn studio_edge_colors(scene: &mut GpuScene, tokens: &Tokens) -> (PaletteIndex, PaletteIndex) {
    let rgba = tokens.body_edge.to_array();
    (
        scene.color(rgba),
        scene.color([rgba[0], rgba[1], rgba[2], 120]),
    )
}

fn srgb_u8_to_linear(c: u8) -> f32 {
    let u = f32::from(c) / 255.0;
    if u <= 0.04045 {
        u / 12.92
    } else {
        ((u + 0.055) / 1.055).powf(2.4)
    }
}

/// Intern an opaque part colour with a matte SLS nylon PBR material (high roughness, low glare).
fn pbr_part_color(scene: &mut GpuScene, rgba: [u8; 4]) -> PaletteIndex {
    let idx = scene.color(rgba);
    let base = [
        srgb_u8_to_linear(rgba[0]),
        srgb_u8_to_linear(rgba[1]),
        srgb_u8_to_linear(rgba[2]),
    ];
    Arc::make_mut(&mut scene.palette).set_material(
        idx,
        Material {
            base,
            metallic: 0.0,
            roughness: 0.90,
            ior: 1.25,
            pbr: true,
            two_sided: false,
            turn: None,
            sphere: false,
        },
    );
    idx
}

struct ScenePalette {
    part: PaletteIndex,
    part_faded: PaletteIndex,
    selected: PaletteIndex,
    selected_faded: PaletteIndex,
    oob: PaletteIndex,
    oob_faded: PaletteIndex,
    edge: PaletteIndex,
    edge_faded: PaletteIndex,
}

impl ScenePalette {
    fn new(scene: &mut GpuScene, tokens: &Tokens) -> Self {
        let edge_rgba = tokens.body_edge.to_array();
        Self {
            part: pbr_part_color(
                scene,
                [
                    DEFAULT_PART_RGB[0],
                    DEFAULT_PART_RGB[1],
                    DEFAULT_PART_RGB[2],
                    255,
                ],
            ),
            part_faded: scene.color([
                DEFAULT_PART_RGB[0],
                DEFAULT_PART_RGB[1],
                DEFAULT_PART_RGB[2],
                128,
            ]),
            selected: pbr_part_color(scene, tokens.accent.to_array()),
            selected_faded: scene.color([
                tokens.accent.r(),
                tokens.accent.g(),
                tokens.accent.b(),
                128,
            ]),
            oob: pbr_part_color(scene, tokens.form_error.to_array()),
            oob_faded: scene.color([
                tokens.form_error.r(),
                tokens.form_error.g(),
                tokens.form_error.b(),
                128,
            ]),
            edge: scene.color(edge_rgba),
            edge_faded: scene.color([edge_rgba[0], edge_rgba[1], edge_rgba[2], 120]),
        }
    }

    fn instance_color(
        &self,
        scene: &mut GpuScene,
        custom_rgb: Option<[u8; 3]>,
        valid: bool,
        is_selected: bool,
        transparent: bool,
    ) -> PaletteIndex {
        if !valid {
            return if transparent { self.oob_faded } else { self.oob };
        }
        if let Some([r, g, b]) = custom_rgb {
            if transparent {
                return scene.color([r, g, b, 128]);
            }
            return pbr_part_color(scene, [r, g, b, 255]);
        }
        match (is_selected, transparent) {
            (true, true) => self.selected_faded,
            (true, false) => self.selected,
            (false, true) => self.part_faded,
            (false, false) => self.part,
        }
    }
}

fn append_no_build_zone(
    scene: &mut GpuScene,
    job: &BuildJob,
    tokens: &Tokens,
    cache: &mut SceneCache,
    oob_color: PaletteIndex,
) {
    if let Some(zone) = &job.no_build_zone
        && zone.visible
    {
        let zone_color = scene.color([
            tokens.form_error.r(),
            tokens.form_error.g(),
            tokens.form_error.b(),
            110,
        ]);
        let tris = cache.no_build_zone_tris(&zone.mesh);
        scene.instanced.push(single_instance_mesh(
            u64::MAX,
            tris,
            InstanceLook::Faded,
            true,
            zone.transform(),
            zone_color,
        ));
        let [lo, hi] = zone.world_bounds();
        draw_box_wireframe(scene, lo, hi, oob_color, 1.2);
    }
}

/// Build the [`GpuScene`] for `job`, including build-chamber wireframe, floor grid, and instanced parts.
#[cfg(test)]
pub fn build_gpu_scene(
    job: &BuildJob,
    selected: &HashSet<InstanceId>,
    tokens: &Tokens,
    cache: &mut SceneCache,
) -> GpuScene {
    build_gpu_scene_with_exclude(job, selected, tokens, cache, None)
}

/// Build the static [`GpuScene`] for `job`, optionally excluding an item rendered in `MovingLayer`.
pub fn build_gpu_scene_with_exclude(
    job: &BuildJob,
    selected: &HashSet<InstanceId>,
    tokens: &Tokens,
    cache: &mut SceneCache,
    exclude: Option<&DragExclude>,
) -> GpuScene {
    let mut scene = GpuScene::with_palette(Palette::default());
    let pal = ScenePalette::new(&mut scene, tokens);
    let box_color = scene.color(tokens.grid_major.to_array());
    let grid_color = scene.color(tokens.grid.to_array());
    let margin_color = scene.color(tokens.text_dim.gamma_multiply(0.75).to_array());
    let ceiling_color = scene.color(tokens.accent.gamma_multiply(0.8).to_array());
    let axis_x = scene.color(tokens.axis_x.to_array());
    let axis_y = scene.color(tokens.axis_y.to_array());
    let axis_z = scene.color(tokens.axis_z.to_array());

    draw_free_floor_and_bed(
        &mut scene,
        job,
        box_color,
        grid_color,
        margin_color,
        ceiling_color,
        [axis_x, axis_y, axis_z],
        cache.max_z_limit_mm,
    );

    let exclude_lookup = match exclude {
        Some(DragExclude::Instances(ids)) => Some(IdLookup::from_slice(ids)),
        _ => None,
    };
    let mut per_part: HashMap<(PartId, bool), InstancedMesh> = HashMap::new();
    for inst in &job.instances {
        if exclude_lookup.as_ref().is_some_and(|l| l.contains(inst.id)) || !job.is_instance_visible(inst) {
            continue;
        }
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let tris = cache.part_tris(proto.id, &proto.mesh);
        let edges = if cache.show_edges {
            cache.part_edges(proto.id, &proto.mesh)
        } else {
            None
        };
        let look = if inst.transparent {
            InstanceLook::Faded
        } else {
            InstanceLook::Pbr
        };
        let entry = per_part
            .entry((proto.id, inst.transparent))
            .or_insert_with(|| {
                let mut m = new_instanced_mesh(u64::from(proto.id.0), tris, look, true);
                m.edges = edges;
                m
            });

        let wb = inst.mesh_world_bounds(&proto.mesh);
        let above_floor = job.world_bounds_above_floor(wb);
        let in_nbz = job.instance_in_no_build_zone(inst);
        let in_collision = cache.collision_ids.contains(&inst.id);
        let in_interlock = cache.interlock_ids.contains(&inst.id);
        let valid = above_floor && !in_nbz && !in_collision && !in_interlock;
        let is_selected = selected.contains(&inst.id);
        let color = if let Some(role_rgba) = cache
            .boolean_role_colors
            .as_ref()
            .and_then(|m| m.get(&inst.id))
        {
            let mut rgba = *role_rgba;
            if inst.transparent {
                rgba[3] = 128;
                scene.color(rgba)
            } else {
                pbr_part_color(&mut scene, rgba)
            }
        } else if let Some(t_rgba) = cache.thermal_colors.as_ref().and_then(|m| m.get(&inst.id)) {
            let mut rgba = *t_rgba;
            if inst.transparent {
                rgba[3] = 128;
                scene.color(rgba)
            } else {
                pbr_part_color(&mut scene, rgba)
            }
        } else {
            pal.instance_color(&mut scene, inst.color, valid, is_selected, inst.transparent)
        };
        if cache.show_edges {
            let edge_col = if inst.transparent {
                pal.edge_faded
            } else {
                pal.edge
            };
            entry.place_edged(inst.transform, color, edge_col, edge_col);
        } else {
            entry.place(inst.transform, color);
        }

        if is_selected && selected.len() == 1 {
            draw_box_wireframe(&mut scene, wb[0], wb[1], if valid { pal.selected } else { pal.oob }, 1.6);
        }
    }

    if selected.len() > 1
        && let Some([lo, hi]) = combined_world_bounds(job, selected)
    {
        let all_valid = job.instances.iter().filter(|i| selected.contains(&i.id) && job.is_instance_visible(i)).all(|i| {
            job.part(i.part_id).is_some_and(|p| {
                let wb = i.mesh_world_bounds(&p.mesh);
                job.world_bounds_above_floor(wb) && !job.instance_in_no_build_zone(i)
            })
        });
        draw_box_wireframe(&mut scene, lo, hi, if all_valid { pal.selected } else { pal.oob }, 1.6);
    }

    scene.instanced = per_part.into_values().collect();

    if exclude != Some(&DragExclude::NoBuildZone) {
        append_no_build_zone(&mut scene, job, tokens, cache, pal.oob);
    }

    if let Some(z_warn) = cache.z_warning_threshold_mm {
        let [_, _, h] = job.machine.size_mm();
        if z_warn.is_finite() && z_warn >= 0.0 && h > z_warn + 0.5 {
            let cube_tris = cache.unit_cube_tris();
            append_z_warning_zone(&mut scene, job, z_warn, h, cube_tris);
        }
    }

    if let Some(cloud) = cache.thermal_cloud.clone()
        && !cloud.voxels.is_empty()
    {
        let cube_tris = cache.unit_cube_tris();
        append_thermal_cloud(&mut scene, &cloud, cube_tris);
    }

    scene
}

/// Render a red hatched shadow across the upper Z risk zone `[z_warn, h]`.
fn append_z_warning_zone(
    scene: &mut GpuScene,
    job: &BuildJob,
    z_warn: f32,
    h: f32,
    cube_tris: Arc<SharedTris>,
) {
    let ([x0, y0], [x1, y1]) = job.bed_xy_bounds();
    let dx = (x1 - x0).max(0.0);
    let dy = (y1 - y0).max(0.0);
    let dz = (h - z_warn).max(0.0);
    if dx <= 0.1 || dy <= 0.1 || dz <= 0.5 {
        return;
    }

    let fill_color = scene.color([220, 48, 48, 38]);
    let mut box_mesh = new_instanced_mesh(
        0x5a57_4152_4e01,
        cube_tris,
        InstanceLook::Faded,
        true,
    );
    let cx = 0.5 * (x0 + x1);
    let cy = 0.5 * (y0 + y1);
    let cz = 0.5 * (z_warn + h);
    box_mesh.place(
        [[dx, 0.0, 0.0, cx], [0.0, dy, 0.0, cy], [0.0, 0.0, dz, cz]],
        fill_color,
    );
    scene.instanced.push(box_mesh);

    let line_col = scene.color([220, 48, 48, 220]);
    draw_rect_z(scene, x0, y0, x1, y1, z_warn, line_col, 1.5);
    draw_rect_z(scene, x0, y0, x1, y1, h, line_col, 1.2);
    for (x, y) in [(x0, y0), (x1, y0), (x1, y1), (x0, y1)] {
        scene.line([x, y, z_warn], [x, y, h], line_col, 1.2, false);
    }

    // 45-degree diagonal hatching across all 4 vertical faces of the risk zone.
    const HATCH_STEP: f32 = 25.0;
    let draw_hatched_u_z = |scene: &mut GpuScene, u0: f32, u1: f32, fixed: f32, is_x: bool| {
        let mut k = u0 - h;
        let k_max = u1 - z_warn;
        while k <= k_max + 0.1 {
            let v0 = z_warn.max(u0 - k);
            let v1 = h.min(u1 - k);
            if v1 > v0 + 0.5 {
                let p0 = if is_x { [v0 + k, fixed, v0] } else { [fixed, v0 + k, v0] };
                let p1 = if is_x { [v1 + k, fixed, v1] } else { [fixed, v1 + k, v1] };
                scene.line(p0, p1, line_col, 1.0, false);
            }
            k += HATCH_STEP;
        }
    };
    draw_hatched_u_z(scene, x0, x1, y0, true);
    draw_hatched_u_z(scene, x0, x1, y1, true);
    draw_hatched_u_z(scene, y0, y1, x0, false);
    draw_hatched_u_z(scene, y0, y1, x1, false);
}

/// Append a near-transparent volumetric 3D thermal cloud of voxel cubes into `scene`.
fn append_thermal_cloud(
    scene: &mut GpuScene,
    cloud: &nestcraft_core::thermal::ThermalCloud,
    cube_tris: Arc<SharedTris>,
) {
    const BUCKETS: usize = 64;
    const MAX_ALPHA: u8 = 48;
    let mut palette = [PaletteIndex(0); BUCKETS];
    for (i, slot) in palette.iter_mut().enumerate() {
        let heat = i as f32 / (BUCKETS - 1) as f32;
        *slot = scene.color(nestcraft_core::thermal::thermal_cloud_rgba(heat, MAX_ALPHA));
    }

    let mut mesh = new_instanced_mesh(
        0x5448_4552_4d41_4c01,
        cube_tris,
        InstanceLook::Faded,
        true,
    );
    mesh.instances.reserve(cloud.voxels.len() * 64);
    for v in &cloud.voxels {
        let s = v.size_mm;
        let [cx, cy, cz] = v.center_mm;
        let rows = [[s, 0.0, 0.0, cx], [0.0, s, 0.0, cy], [0.0, 0.0, s, cz]];
        let bucket = ((v.heat.clamp(0.0, 1.0) * (BUCKETS - 1) as f32).round() as usize).min(BUCKETS - 1);
        mesh.place(rows, palette[bucket]);
    }
    scene.instanced.push(mesh);
}

/// Build a [`GpuScene`] containing only `target` at its current transform for [`solidcraft_viewport_gpu::view::MovingLayer`].
pub fn build_moving_scene(
    job: &BuildJob,
    selected: &HashSet<InstanceId>,
    tokens: &Tokens,
    cache: &mut SceneCache,
    target: &DragExclude,
) -> GpuScene {
    let mut scene = GpuScene::with_palette(Palette::default());
    let pal = ScenePalette::new(&mut scene, tokens);

    match target {
        DragExclude::Instances(ids) => {
            let include_lookup = IdLookup::from_slice(ids);
            let mut per_part: HashMap<(PartId, bool), InstancedMesh> = HashMap::new();
            for inst in &job.instances {
                if !include_lookup.contains(inst.id) || !job.is_instance_visible(inst) {
                    continue;
                }
                let Some(proto) = job.part(inst.part_id) else {
                    continue;
                };
                let tris = cache.part_tris(proto.id, &proto.mesh);
                let edges = if cache.show_edges {
                    cache.part_edges(proto.id, &proto.mesh)
                } else {
                    None
                };
                let look = if inst.transparent {
                    InstanceLook::Faded
                } else {
                    InstanceLook::Pbr
                };
                let entry = per_part
                    .entry((proto.id, inst.transparent))
                    .or_insert_with(|| {
                        let mut m = new_instanced_mesh(u64::from(proto.id.0), tris, look, true);
                        m.edges = edges;
                        m
                    });
                let wb = inst.mesh_world_bounds(&proto.mesh);
                let valid = job.world_bounds_above_floor(wb) && !job.instance_in_no_build_zone(inst);
                let is_selected = selected.contains(&inst.id);
                let color = pal.instance_color(&mut scene, inst.color, valid, is_selected, inst.transparent);
                if cache.show_edges {
                    let edge_col = if inst.transparent {
                        pal.edge_faded
                    } else {
                        pal.edge
                    };
                    entry.place_edged(inst.transform, color, edge_col, edge_col);
                } else {
                    entry.place(inst.transform, color);
                }
                if is_selected && selected.len() == 1 {
                    draw_box_wireframe(&mut scene, wb[0], wb[1], if valid { pal.selected } else { pal.oob }, 1.6);
                }
            }
            if selected.len() > 1
                && let Some([lo, hi]) = combined_world_bounds(job, selected)
            {
                let all_valid = job.instances.iter().filter(|i| selected.contains(&i.id) && job.is_instance_visible(i)).all(|i| {
                    job.part(i.part_id).is_some_and(|p| {
                        let wb = i.mesh_world_bounds(&p.mesh);
                        job.world_bounds_above_floor(wb) && !job.instance_in_no_build_zone(i)
                    })
                });
                draw_box_wireframe(&mut scene, lo, hi, if all_valid { pal.selected } else { pal.oob }, 1.6);
            }
            scene.instanced = per_part.into_values().collect();
        }
        DragExclude::NoBuildZone => {
            append_no_build_zone(&mut scene, job, tokens, cache, pal.oob);
        }
    }

    scene
}

/// Build an isolated [`GpuScene`] showing only `proto` (translucent neutral gray)
/// overlaid with color-coded 3D error edges (open = red, flipped = amber, non-manifold = magenta,
/// degenerate = cyan) and a locator box when defects are tiny relative to the part.
pub fn build_mesh_error_scene(
    proto: &PartPrototype,
    transform: Transform3x4,
    errors: &MeshErrors,
    tokens: &Tokens,
    cache: &mut SceneCache,
    xray_edges: bool,
) -> GpuScene {
    let mut scene = GpuScene::with_palette(Palette::default());

    let part_ghost = scene.color([148, 156, 168, 115]);
    let box_color = scene.color(tokens.grid_major.to_array());
    let open_color = scene.color([255, 56, 56, 255]);
    let flipped_color = scene.color([255, 196, 36, 255]);
    let non_manifold_color = scene.color([232, 64, 255, 255]);
    let degen_color = scene.color([48, 224, 255, 255]);
    let locator_color = scene.color([255, 96, 96, 220]);

    let tris = cache.part_tris(proto.id, &proto.mesh);
    let (_, edge_faded) = studio_edge_colors(&mut scene, tokens);
    let edges = cache
        .show_edges
        .then(|| cache.part_edges(proto.id, &proto.mesh))
        .flatten();
    scene.instanced.push(single_instance_mesh_edged(
        u64::from(proto.id.0),
        tris,
        InstanceLook::Faded,
        false,
        transform,
        part_ghost,
        edges,
        edge_faded,
    ));

    let wb = proto.mesh.world_bounds(&transform);
    draw_box_wireframe(&mut scene, wb[0], wb[1], box_color, 1.0);

    for &[a, b] in &errors.boundary_edges {
        scene.line(
            transform_point(&transform, a),
            transform_point(&transform, b),
            open_color,
            3.8,
            xray_edges,
        );
    }
    for &[a, b] in &errors.flipped_edges {
        scene.line(
            transform_point(&transform, a),
            transform_point(&transform, b),
            flipped_color,
            3.5,
            xray_edges,
        );
    }
    for &[a, b] in &errors.non_manifold_edges {
        scene.line(
            transform_point(&transform, a),
            transform_point(&transform, b),
            non_manifold_color,
            3.8,
            xray_edges,
        );
    }
    for &[a, b, c] in &errors.degenerate_tris {
        let pa = transform_point(&transform, a);
        let pb = transform_point(&transform, b);
        let pc = transform_point(&transform, c);
        scene.line(pa, pb, degen_color, 3.2, xray_edges);
        scene.line(pb, pc, degen_color, 3.2, xray_edges);
        scene.line(pc, pa, degen_color, 3.2, xray_edges);
    }

    // If defects occupy a tiny region compared to the part, draw a locator box around them
    // so micro-cracks or 4-edge slits are immediately visible from full-part view.
    if let Some([elo, ehi]) = errors.bounds() {
        let [wlo, whi] = nestcraft_core::model::transform_aabb([elo, ehi], &transform);
        let part_diag = aabb_diag(wb);
        let err_diag = aabb_diag([wlo, whi]);
        if err_diag < part_diag * 0.25 {
            let pad = (part_diag * 0.025).clamp(0.5, 4.0);
            let lo = [wlo[0] - pad, wlo[1] - pad, wlo[2] - pad];
            let hi = [whi[0] + pad, whi[1] + pad, whi[2] + pad];
            draw_box_wireframe_on_top(&mut scene, lo, hi, locator_color, 1.6, true);
        }
    }

    scene
}

fn aabb_diag([lo, hi]: Aabb) -> f32 {
    let dx = hi[0] - lo[0];
    let dy = hi[1] - lo[1];
    let dz = hi[2] - lo[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn draw_studio_bounds_and_triad(
    scene: &mut GpuScene,
    wb: Aabb,
    tokens: &Tokens,
    axis_scale: f32,
    axis_clamp: (f32, f32),
    axis_width: f32,
) -> [PaletteIndex; 3] {
    let box_col = scene.color(tokens.grid_major.to_array());
    draw_box_wireframe(scene, wb[0], wb[1], box_col, 1.0);

    let diag = aabb_diag(wb).max(10.0);
    let axis_len = (diag * axis_scale).clamp(axis_clamp.0, axis_clamp.1);
    let o = wb[0];
    let ax_x = scene.color(tokens.axis_x.to_array());
    let ax_y = scene.color(tokens.axis_y.to_array());
    let ax_z = scene.color(tokens.axis_z.to_array());
    scene.line(o, [o[0] + axis_len, o[1], o[2]], ax_x, axis_width, false);
    scene.line(o, [o[0], o[1] + axis_len, o[2]], ax_y, axis_width, false);
    scene.line(o, [o[0], o[1], o[2] + axis_len], ax_z, axis_width, false);
    [ax_x, ax_y, ax_z]
}

/// Build an isolated 3D scene for the Part Text Labeling viewport (similar to Part Repair):
/// shows only the active target part, its bounding wireframe, a global XYZ triad, and the live
/// 3D multiline text preview mesh right on the part surface.
pub fn build_label_studio_scene(
    proto: &PartPrototype,
    transform: Transform3x4,
    part_color: Option<[u8; 3]>,
    preview_text_mesh: Option<&TriMesh>,
    is_subtract: bool,
    tokens: &Tokens,
    cache: &mut SceneCache,
) -> GpuScene {
    let mut scene = GpuScene::with_palette(Palette::default());

    let fill_rgba = part_color
        .map(|[r, g, b]| [r, g, b, 255])
        .unwrap_or([186, 196, 210, 255]);
    let part_col = pbr_part_color(&mut scene, fill_rgba);

    let (edge_col, _) = studio_edge_colors(&mut scene, tokens);
    let tris = cache.part_tris(proto.id, &proto.mesh);
    let part_edges = cache
        .show_edges
        .then(|| cache.part_edges(proto.id, &proto.mesh))
        .flatten();
    scene.instanced.push(single_instance_mesh_edged(
        u64::from(proto.id.0),
        tris,
        InstanceLook::Pbr,
        false,
        transform,
        part_col,
        part_edges,
        edge_col,
    ));

    let wb = proto.mesh.world_bounds(&transform);
    draw_studio_bounds_and_triad(&mut scene, wb, tokens, 0.22, (6.0, 45.0), 2.5);

    // Render live 3D multiline text preview mesh right on the part surface.
    if let Some(text_mesh) = preview_text_mesh {
        let preview_rgba = if is_subtract {
            [238, 72, 72, 255]
        } else {
            tokens.accent.to_array()
        };
        let preview_col = pbr_part_color(&mut scene, preview_rgba);
        let text_tris = mesh_to_shared_tris(text_mesh);
        let text_edges = cache
            .show_edges
            .then(|| mesh_to_shared_edges(text_mesh))
            .flatten();
        scene.instanced.push(single_instance_mesh_edged(
            0x4C41_4245_4C50_5256,
            text_tris,
            InstanceLook::Pbr,
            false,
            IDENTITY_TRANSFORM,
            preview_col,
            text_edges,
            edge_col,
        ));
    }

    scene
}

/// Build an isolated-part studio scene for Edit Mesh mode (same framing/triad as Label Studio).
pub fn build_edit_mesh_studio_scene(
    proto: &PartPrototype,
    transform: Transform3x4,
    part_color: Option<[u8; 3]>,
    tokens: &Tokens,
    cache: &mut SceneCache,
) -> GpuScene {
    let mut scene = GpuScene::with_palette(Palette::default());
    let fill_rgba = part_color
        .map(|[r, g, b]| [r, g, b, 255])
        .unwrap_or([186, 196, 210, 255]);
    let part_col = pbr_part_color(&mut scene, fill_rgba);
    let (edge_col, _) = studio_edge_colors(&mut scene, tokens);

    let tris = cache.part_tris(proto.id, &proto.mesh);
    let part_edges = cache
        .show_edges
        .then(|| cache.part_edges(proto.id, &proto.mesh))
        .flatten();
    scene.instanced.push(single_instance_mesh_edged(
        u64::from(proto.id.0),
        tris,
        InstanceLook::Pbr,
        false,
        transform,
        part_col,
        part_edges,
        edge_col,
    ));

    let wb = proto.mesh.world_bounds(&transform);
    draw_studio_bounds_and_triad(&mut scene, wb, tokens, 0.22, (6.0, 45.0), 2.5);
    scene
}

pub fn build_sprue_studio_scene(
    proto: &PartPrototype,
    primary_transform: Transform3x4,
    part_color: Option<[u8; 3]>,
    preview: Option<&nestcraft_core::sprue::SpruePreview>,
    show_full_cluster: bool,
    tokens: &Tokens,
    cache: &mut SceneCache,
) -> GpuScene {
    let mut scene = GpuScene::with_palette(Palette::default());

    let fill_rgba = part_color
        .map(|[r, g, b]| [r, g, b, 255])
        .unwrap_or([186, 196, 210, 255]);
    let copy_rgba = [
        fill_rgba[0].saturating_sub(14),
        fill_rgba[1].saturating_sub(14),
        fill_rgba[2].saturating_sub(10),
        255,
    ];
    let primary_col = pbr_part_color(&mut scene, fill_rgba);
    let copy_col = pbr_part_color(&mut scene, copy_rgba);
    let (edge_col, _) = studio_edge_colors(&mut scene, tokens);

    let tris = cache.part_tris(proto.id, &proto.mesh);
    let mut part_mesh = new_instanced_mesh(u64::from(proto.id.0), tris, InstanceLook::Pbr, false);
    if cache.show_edges {
        part_mesh.edges = cache.part_edges(proto.id, &proto.mesh);
    }

    let place_part = |mesh: &mut InstancedMesh, tf: Transform3x4, col: PaletteIndex| {
        if cache.show_edges {
            mesh.place_edged(tf, col, edge_col, edge_col);
        } else {
            mesh.place(tf, col);
        }
    };
    if let Some(prev) = preview
        && show_full_cluster
    {
        for (idx, &tf) in prev.part_transforms.iter().enumerate() {
            place_part(&mut part_mesh, tf, if idx == 0 { primary_col } else { copy_col });
        }
    } else {
        place_part(&mut part_mesh, primary_transform, primary_col);
    }
    scene.instanced.push(part_mesh);

    let wb = if let Some(prev) = preview
        && show_full_cluster
    {
        prev.bounds
    } else {
        proto.mesh.world_bounds(&primary_transform)
    };
    draw_studio_bounds_and_triad(&mut scene, wb, tokens, 0.22, (6.0, 45.0), 2.5);

    // Render live 3D sprue branches / spine / hub / label tag mesh.
    if let Some(prev) = preview {
        let sprue_col = pbr_part_color(&mut scene, tokens.accent.to_array());
        let sprue_tris = mesh_to_shared_tris(&prev.sprue_mesh);
        let sprue_edges = cache
            .show_edges
            .then(|| mesh_to_shared_edges(&prev.sprue_mesh))
            .flatten();
        scene.instanced.push(single_instance_mesh_edged(
            0x5350_5255_4550_5256,
            sprue_tris,
            InstanceLook::Pbr,
            false,
            IDENTITY_TRANSFORM,
            sprue_col,
            sprue_edges,
            edge_col,
        ));
    }

    scene
}

pub fn build_hanger_studio_scene(
    proto: &PartPrototype,
    primary_transform: Transform3x4,
    part_color: Option<[u8; 3]>,
    preview: Option<&nestcraft_core::hanger::HangerPreview>,
    tokens: &Tokens,
    cache: &mut SceneCache,
) -> GpuScene {
    let mut scene = GpuScene::with_palette(Palette::default());

    let fill_rgba = part_color
        .map(|[r, g, b]| [r, g, b, 255])
        .unwrap_or([186, 196, 210, 255]);
    let copy_rgba = [
        fill_rgba[0].saturating_sub(14),
        fill_rgba[1].saturating_sub(14),
        fill_rgba[2].saturating_sub(10),
        255,
    ];
    let primary_col = pbr_part_color(&mut scene, fill_rgba);
    let copy_col = pbr_part_color(&mut scene, copy_rgba);
    let (edge_col, _) = studio_edge_colors(&mut scene, tokens);

    let tris = cache.part_tris(proto.id, &proto.mesh);
    let mut part_mesh = new_instanced_mesh(u64::from(proto.id.0), tris, InstanceLook::Pbr, false);
    if cache.show_edges {
        part_mesh.edges = cache.part_edges(proto.id, &proto.mesh);
        part_mesh.place_edged(primary_transform, primary_col, edge_col, edge_col);
        if let Some(prev) = preview {
            for &tf in &prev.extra_part_transforms {
                part_mesh.place_edged(tf, copy_col, edge_col, edge_col);
            }
        }
    } else {
        part_mesh.place(primary_transform, primary_col);
        if let Some(prev) = preview {
            for &tf in &prev.extra_part_transforms {
                part_mesh.place(tf, copy_col);
            }
        }
    }
    scene.instanced.push(part_mesh);

    let wb = preview
        .map(|p| p.bounds)
        .unwrap_or_else(|| proto.mesh.world_bounds(&primary_transform));
    draw_studio_bounds_and_triad(&mut scene, wb, tokens, 0.22, (6.0, 45.0), 2.5);

    if let Some(prev) = preview {
        let hanger_col = pbr_part_color(&mut scene, tokens.accent.to_array());
        let hanger_tris = mesh_to_shared_tris(&prev.hanger_mesh);
        let hanger_edges = cache
            .show_edges
            .then(|| mesh_to_shared_edges(&prev.hanger_mesh))
            .flatten();
        scene.instanced.push(single_instance_mesh_edged(
            0x4841_4E47_4552_5052,
            hanger_tris,
            InstanceLook::Pbr,
            false,
            IDENTITY_TRANSFORM,
            hanger_col,
            hanger_edges,
            edge_col,
        ));
    }

    scene
}

/// Draw a 3D crosshair marker centered at `p` with half-size `r`.
fn draw_crosshair_3d(
    scene: &mut GpuScene,
    p: [f32; 3],
    r: f32,
    col: PaletteIndex,
    width: f32,
    on_top: bool,
) {
    scene.line([p[0] - r, p[1], p[2]], [p[0] + r, p[1], p[2]], col, width, on_top);
    scene.line([p[0], p[1] - r, p[2]], [p[0], p[1] + r, p[2]], col, width, on_top);
    scene.line([p[0], p[1], p[2] - r], [p[0], p[1], p[2] + r], col, width, on_top);
}

/// Draw a 3D circle ring centered at `center` with unit `normal` and `radius`.
fn draw_circle_3d(
    scene: &mut GpuScene,
    center: [f32; 3],
    normal: [f32; 3],
    radius: f32,
    col: PaletteIndex,
    width: f32,
    on_top: bool,
) {
    let ref_v = if normal[0].abs() < 0.9 {
        [1.0_f32, 0.0, 0.0]
    } else {
        [0.0_f32, 1.0, 0.0]
    };
    let ux = normal[1] * ref_v[2] - normal[2] * ref_v[1];
    let uy = normal[2] * ref_v[0] - normal[0] * ref_v[2];
    let uz = normal[0] * ref_v[1] - normal[1] * ref_v[0];
    let ulen = (ux * ux + uy * uy + uz * uz).sqrt();
    if ulen < 1e-6 {
        return;
    }
    let u = [ux / ulen, uy / ulen, uz / ulen];
    let v = [
        normal[1] * u[2] - normal[2] * u[1],
        normal[2] * u[0] - normal[0] * u[2],
        normal[0] * u[1] - normal[1] * u[0],
    ];
    const SEGS: usize = 48;
    let mut prev = [
        center[0] + radius * u[0],
        center[1] + radius * u[1],
        center[2] + radius * u[2],
    ];
    for i in 1..=SEGS {
        let a = (i as f32 / SEGS as f32) * std::f32::consts::TAU;
        let (s, c) = a.sin_cos();
        let cur = [
            center[0] + radius * (c * u[0] + s * v[0]),
            center[1] + radius * (c * u[1] + s * v[1]),
            center[2] + radius * (c * u[2] + s * v[2]),
        ];
        scene.line(prev, cur, col, width, on_top);
        prev = cur;
    }
    // Draw a diameter chord through the center.
    let d0 = [
        center[0] - radius * u[0],
        center[1] - radius * u[1],
        center[2] - radius * u[2],
    ];
    let d1 = [
        center[0] + radius * u[0],
        center[1] + radius * u[1],
        center[2] + radius * u[2],
    ];
    scene.line(d0, d1, col, (width * 0.75).max(1.2), on_top);
}

fn append_banded_faces<const N: usize>(
    scene: &mut GpuScene,
    band_rgba: impl Fn(usize) -> [u8; 4],
    faces: impl IntoIterator<Item = (usize, [[f32; 3]; 3], [f32; 3])>,
) {
    let mut palette = [PaletteIndex(0); N];
    for (idx, slot) in palette.iter_mut().enumerate() {
        *slot = scene.color(band_rgba(idx));
    }
    for (band, verts, normal) in faces {
        let col = palette[band.min(N - 1)];
        for v in verts {
            scene.tri(v, normal, col);
        }
    }
}

/// Append wall-thickness heatmap faces into `scene`.
pub fn append_thickness_heatmap(
    scene: &mut GpuScene,
    rep: &nestcraft_core::measure::WallThicknessReport,
) {
    if rep.faces.is_empty() {
        return;
    }
    append_banded_faces::<{ nestcraft_core::measure::THICKNESS_BANDS }>(
        scene,
        |idx| nestcraft_core::measure::thickness_rgba(nestcraft_core::measure::band_severity(idx)),
        rep.faces.iter().map(|f| (f.band as usize, f.verts, f.normal)),
    );
}

/// Append signed-deviation comparison heatmap faces into `scene`.
pub fn append_deviation_heatmap(
    scene: &mut GpuScene,
    rep: &nestcraft_core::compare::CompareReport,
) {
    if rep.faces.is_empty() {
        return;
    }
    append_banded_faces::<{ nestcraft_core::compare::DEVIATION_BANDS }>(
        scene,
        nestcraft_core::compare::deviation_band_rgba,
        rep.faces.iter().map(|f| (f.band as usize, f.verts, f.normal)),
    );
}

fn emit_highlight_tri(
    scene: &mut GpuScene,
    m: &Transform3x4,
    mesh: &TriMesh,
    ti: usize,
    col: PaletteIndex,
) {
    let Some(&[i0, i1, i2]) = mesh.indices.get(ti) else {
        return;
    };
    let (Some(&a), Some(&b), Some(&c)) = (
        mesh.positions.get(i0 as usize),
        mesh.positions.get(i1 as usize),
        mesh.positions.get(i2 as usize),
    ) else {
        return;
    };
    let ln = mesh.tri_normals.get(ti).copied().unwrap_or([0.0, 0.0, 1.0]);
    let wn = [
        m[0][0] * ln[0] + m[0][1] * ln[1] + m[0][2] * ln[2],
        m[1][0] * ln[0] + m[1][1] * ln[1] + m[1][2] * ln[2],
        m[2][0] * ln[0] + m[2][1] * ln[1] + m[2][2] * ln[2],
    ];
    scene.hover_face_tri(transform_point(m, a), wn, col);
    scene.hover_face_tri(transform_point(m, b), wn, col);
    scene.hover_face_tri(transform_point(m, c), wn, col);
}

fn emit_tri_subset_highlight(
    scene: &mut GpuScene,
    transform: &Transform3x4,
    mesh: &TriMesh,
    tris: &[usize],
    col: PaletteIndex,
) {
    for &ti in tris {
        emit_highlight_tri(scene, transform, mesh, ti, col);
    }
}

/// Build an isolated 3D scene for the Compare Meshes Studio viewport.
#[allow(clippy::too_many_arguments)]
pub fn build_compare_studio_scene(
    mesh_a: &Arc<TriMesh>,
    part_id_a: PartId,
    tf_a: Transform3x4,
    mesh_b: &Arc<TriMesh>,
    part_id_b: Option<PartId>,
    tf_b: Transform3x4,
    state: &crate::ui_modals::compare::CompareUiState,
    tokens: &Tokens,
    cache: &mut SceneCache,
) -> GpuScene {
    use crate::ui_modals::compare::CompareViewMode;

    let mut scene = GpuScene::with_palette(Palette::default());
    let (edge_col, edge_faded) = studio_edge_colors(&mut scene, tokens);
    let tris_a = cache.part_tris(part_id_a, mesh_a);
    let tris_b = match part_id_b {
        Some(pid_b) => cache.part_tris(pid_b, mesh_b),
        None => mesh_to_shared_tris(mesh_b),
    };
    let edges_a = cache
        .show_edges
        .then(|| cache.part_edges(part_id_a, mesh_a))
        .flatten();
    let edges_b = if cache.show_edges {
        match part_id_b {
            Some(pid_b) => cache.part_edges(pid_b, mesh_b),
            None => mesh_to_shared_edges(mesh_b),
        }
    } else {
        None
    };

    match state.view_mode {
        CompareViewMode::DeviationHeatmap => {
            if state.ref_xray {
                let col_a = scene.color([120, 152, 198, 92]);
                scene.instanced.push(single_instance_mesh_edged(
                    0x434D_5041_0000_0001,
                    tris_a,
                    InstanceLook::Faded,
                    false,
                    tf_a,
                    col_a,
                    edges_a,
                    edge_faded,
                ));
            } else {
                let col_a = pbr_part_color(&mut scene, [168, 178, 192, 255]);
                scene.instanced.push(single_instance_mesh_edged(
                    0x434D_5041_0000_0001,
                    tris_a,
                    InstanceLook::Pbr,
                    false,
                    tf_a,
                    col_a,
                    edges_a,
                    edge_col,
                ));
            }
            if let Some(rep) = &state.report {
                append_deviation_heatmap(&mut scene, rep);
            } else {
                let col_b = pbr_part_color(&mut scene, [242, 156, 56, 255]);
                scene.instanced.push(single_instance_mesh_edged(
                    0x434D_5042_0000_0002,
                    tris_b,
                    InstanceLook::Pbr,
                    false,
                    tf_b,
                    col_b,
                    edges_b,
                    edge_col,
                ));
            }
        }
        CompareViewMode::Overlay => {
            let col_a = if state.ref_xray {
                scene.color([58, 148, 240, 165])
            } else {
                pbr_part_color(&mut scene, [58, 148, 240, 255])
            };
            let col_b = scene.color([248, 140, 42, 165]);
            scene.instanced.push(single_instance_mesh_edged(
                0x434D_5041_0000_0001,
                tris_a,
                if state.ref_xray {
                    InstanceLook::Faded
                } else {
                    InstanceLook::Pbr
                },
                false,
                tf_a,
                col_a,
                edges_a,
                if state.ref_xray { edge_faded } else { edge_col },
            ));
            scene.instanced.push(single_instance_mesh_edged(
                0x434D_5042_0000_0002,
                tris_b,
                InstanceLook::Faded,
                false,
                tf_b,
                col_b,
                edges_b,
                edge_faded,
            ));
        }
        CompareViewMode::ReferenceOnly => {
            let col_a = pbr_part_color(&mut scene, [58, 148, 240, 255]);
            scene.instanced.push(single_instance_mesh_edged(
                0x434D_5041_0000_0001,
                tris_a,
                InstanceLook::Pbr,
                false,
                tf_a,
                col_a,
                edges_a,
                edge_col,
            ));
        }
        CompareViewMode::ComparedOnly => {
            let col_b = pbr_part_color(&mut scene, [248, 140, 42, 255]);
            scene.instanced.push(single_instance_mesh_edged(
                0x434D_5042_0000_0002,
                tris_b,
                InstanceLook::Pbr,
                false,
                tf_b,
                col_b,
                edges_b,
                edge_col,
            ));
        }
    }

    let wb_a = mesh_a.world_bounds(&tf_a);
    let wb_b = mesh_b.world_bounds(&tf_b);
    let wb = [
        [
            wb_a[0][0].min(wb_b[0][0]),
            wb_a[0][1].min(wb_b[0][1]),
            wb_a[0][2].min(wb_b[0][2]),
        ],
        [
            wb_a[1][0].max(wb_b[1][0]),
            wb_a[1][1].max(wb_b[1][1]),
            wb_a[1][2].max(wb_b[1][2]),
        ],
    ];
    let [ax_x, ax_y, ax_z] =
        draw_studio_bounds_and_triad(&mut scene, wb, tokens, 0.20, (6.0, 45.0), 2.2);

    if state.show_origin_cross {
        let diag = aabb_diag(wb).max(10.0);
        let arm = (diag * 0.10).clamp(4.0, 32.0);
        scene.line([0.0, 0.0, 0.0], [arm, 0.0, 0.0], ax_x, 2.2, true);
        scene.line([0.0, 0.0, 0.0], [0.0, arm, 0.0], ax_y, 2.2, true);
        scene.line([0.0, 0.0, 0.0], [0.0, 0.0, arm], ax_z, 2.2, true);
    }

    scene
}

/// Build an overlay [`GpuScene`] highlighting picked face pairs, pending face A, and hovered face
/// in Compare Meshes Studio.
pub fn build_compare_highlight_scene(
    mesh_a: &TriMesh,
    tf_a: &Transform3x4,
    mesh_b: &TriMesh,
    tf_b: &Transform3x4,
    state: &crate::ui_modals::compare::CompareUiState,
    tokens: &Tokens,
) -> GpuScene {
    use crate::ui_modals::compare::ComparePickSide;

    let mut scene = GpuScene::with_palette(Palette::default());
    let pair_palette: [[u8; 4]; 3] = [
        [36, 184, 245, 195],
        [232, 72, 210, 195],
        [72, 218, 108, 195],
    ];
    for (idx, pair) in state.face_pairs.iter().enumerate() {
        let col = scene.color(pair_palette[idx % pair_palette.len()]);
        emit_tri_subset_highlight(&mut scene, tf_a, mesh_a, &pair.face_a.tri_indices, col);
        emit_tri_subset_highlight(&mut scene, tf_b, mesh_b, &pair.face_b.tri_indices, col);
    }
    if let Some(pending) = &state.pending_face_a {
        let col = scene.color([tokens.accent.r(), tokens.accent.g(), tokens.accent.b(), 200]);
        emit_tri_subset_highlight(&mut scene, tf_a, mesh_a, &pending.tri_indices, col);
    }
    if let Some((side, tris)) = &state.hovered_pick {
        let col = scene.color([tokens.accent.r(), tokens.accent.g(), tokens.accent.b(), 145]);
        match side {
            ComparePickSide::RefA => {
                emit_tri_subset_highlight(&mut scene, tf_a, mesh_a, tris, col);
            }
            ComparePickSide::CmpB => {
                emit_tri_subset_highlight(&mut scene, tf_b, mesh_b, tris, col);
            }
        }
    }
    scene
}

/// Raycast against the active Compare Studio mesh (`RefA` or `CmpB`) in its display transform.
pub fn pick_compare_triangle(
    mesh_a: &TriMesh,
    tf_a: &Transform3x4,
    mesh_b: &TriMesh,
    tf_b: &Transform3x4,
    cam: &Camera,
    rect: egui::Rect,
    pointer: egui::Pos2,
    side: crate::ui_modals::compare::ComparePickSide,
) -> Option<usize> {
    use crate::ui_modals::compare::ComparePickSide;

    let (ray_origin, ray_dir) = screen_ray(cam, rect, pointer)?;
    let (mesh, tf) = match side {
        ComparePickSide::RefA => (mesh_a, tf_a),
        ComparePickSide::CmpB => (mesh_b, tf_b),
    };
    let wb = mesh.world_bounds(tf);
    ray_aabb_intersect(ray_origin, ray_dir, wb)?;
    let (local_origin, local_dir) = inverse_transform_ray(tf, ray_origin, ray_dir);
    ray_pick_mesh(local_origin, local_dir, mesh).map(|(_, tri_i)| tri_i)
}

/// Build an isolated 3D scene for the Measure Studio viewport showing only the selected
/// target part(s), optional sharp edges, optional wall-thickness heatmap, and all active
/// 3D measurement graphics.
pub fn build_measure_studio_scene(
    job: &BuildJob,
    state: &crate::ui_modals::measure::MeasureUiState,
    tokens: &Tokens,
    cache: &mut SceneCache,
) -> GpuScene {
    let mut scene = GpuScene::with_palette(Palette::default());
    let (edge_col, edge_faded) = studio_edge_colors(&mut scene, tokens);
    let part_edge_col = if state.xray_parts {
        edge_faded
    } else {
        edge_col
    };
    let look = if state.xray_parts {
        InstanceLook::Faded
    } else {
        InstanceLook::Pbr
    };

    let mut lo = [f32::INFINITY; 3];
    let mut hi = [f32::NEG_INFINITY; 3];
    let mut any = false;

    for &iid in &state.target_instance_ids {
        let Some(inst) = job.instances.iter().find(|i| i.id == iid) else {
            continue;
        };
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let fill_rgba = inst
            .color
            .map(|[r, g, b]| [r, g, b, if state.xray_parts { 115 } else { 255 }])
            .unwrap_or([186, 196, 210, if state.xray_parts { 115 } else { 255 }]);
        let part_col = if state.xray_parts {
            scene.color(fill_rgba)
        } else {
            pbr_part_color(&mut scene, fill_rgba)
        };
        let tris = cache.part_tris(proto.id, &proto.mesh);
        let part_edges = cache
            .show_edges
            .then(|| cache.part_edges(proto.id, &proto.mesh))
            .flatten();
        scene.instanced.push(single_instance_mesh_edged(
            u64::from(proto.id.0) ^ (u64::from(iid.0) << 32),
            tris,
            look,
            false,
            inst.transform,
            part_col,
            part_edges,
            part_edge_col,
        ));

        let wb = inst.mesh_world_bounds(&proto.mesh);
        for k in 0..3 {
            lo[k] = lo[k].min(wb[0][k]);
            hi[k] = hi[k].max(wb[1][k]);
        }
        any = true;
    }

    if !any {
        return scene;
    }

    let wb = [lo, hi];
    let [ax_x, ax_y, ax_z] =
        draw_studio_bounds_and_triad(&mut scene, wb, tokens, 0.20, (5.0, 40.0), 2.2);
    let cross_r = (aabb_diag(wb).max(10.0) * 0.015).clamp(0.4, 3.0);

    // Optional sharp feature edges overlay (skip duplicate lines when global Show Edges is on)
    if state.show_sharp_edges
        && !cache.show_edges
        && let Some(index) = &state.feature_index
    {
        let edge_col = scene.color([72, 92, 114, 195]);
        for e in &index.edges {
            scene.line(e.a, e.b, edge_col, 1.15, false);
        }
    }

    // Optional full-part wall thickness heatmap overlay
    if state.heatmap_visible
        && let Some(rep) = &state.heatmap_report
    {
        append_thickness_heatmap(&mut scene, rep);
    }

    // Palette colors for active measurements
    let col_pt = scene.color([36, 184, 245, 255]);
    let col_edge = scene.color([245, 176, 44, 255]);
    let col_circ = scene.color([52, 211, 153, 255]);
    let col_thick_ok = scene.color([34, 197, 94, 255]);
    let col_thick_warn = scene.color([239, 68, 68, 255]);
    let col_face = scene.color([192, 132, 252, 255]);
    let col_face_fill = scene.color([192, 132, 252, 120]);
    let col_pending = scene.color(tokens.accent.to_array());

    for entry in &state.measurements {
        if !entry.visible {
            continue;
        }
        let line_w = if state.selected_measurement == Some(entry.id) {
            3.2
        } else {
            2.2
        };
        match &entry.data {
            crate::ui_modals::measure::MeasurementData::PointToPoint(m) => {
                scene.line(m.p0, m.p1, col_pt, line_w, true);
                draw_crosshair_3d(&mut scene, m.p0, cross_r, col_pt, 1.8, true);
                draw_crosshair_3d(&mut scene, m.p1, cross_r, col_pt, 1.8, true);
                if state.show_delta_legs {
                    let px = [m.p1[0], m.p0[1], m.p0[2]];
                    let pxy = [m.p1[0], m.p1[1], m.p0[2]];
                    scene.line(m.p0, px, ax_x, 1.2, true);
                    scene.line(px, pxy, ax_y, 1.2, true);
                    scene.line(pxy, m.p1, ax_z, 1.2, true);
                }
            }
            crate::ui_modals::measure::MeasurementData::EdgeToEdge(m) => {
                scene.line(m.edge_a.0, m.edge_a.1, col_edge, line_w + 0.6, true);
                scene.line(m.edge_b.0, m.edge_b.1, col_edge, line_w + 0.6, true);
                scene.line(m.closest_a, m.closest_b, col_pt, line_w, true);
                draw_crosshair_3d(&mut scene, m.closest_a, cross_r * 0.85, col_pt, 1.6, true);
                draw_crosshair_3d(&mut scene, m.closest_b, cross_r * 0.85, col_pt, 1.6, true);
            }
            crate::ui_modals::measure::MeasurementData::Circular(m) => {
                draw_circle_3d(&mut scene, m.center, m.normal, m.radius_mm, col_circ, line_w, true);
                draw_crosshair_3d(&mut scene, m.center, cross_r, col_circ, 1.8, true);
            }
            crate::ui_modals::measure::MeasurementData::WallThickness(m) => {
                let col = if m.below_threshold {
                    col_thick_warn
                } else {
                    col_thick_ok
                };
                scene.line(m.entry_point, m.exit_point, col, line_w + 0.6, true);
                draw_crosshair_3d(&mut scene, m.entry_point, cross_r * 0.9, col, 1.8, true);
                draw_crosshair_3d(&mut scene, m.exit_point, cross_r * 0.9, col, 1.8, true);
            }
            crate::ui_modals::measure::MeasurementData::FaceToFace(m) => {
                for &[a, b, c] in &m.face_a_tris {
                    scene.hover_face_tri(a, m.normal_a, col_face_fill);
                    scene.hover_face_tri(b, m.normal_a, col_face_fill);
                    scene.hover_face_tri(c, m.normal_a, col_face_fill);
                }
                for &[a, b, c] in &m.face_b_tris {
                    scene.hover_face_tri(a, m.normal_b, col_face_fill);
                    scene.hover_face_tri(b, m.normal_b, col_face_fill);
                    scene.hover_face_tri(c, m.normal_b, col_face_fill);
                }
                scene.line(m.closest_a, m.closest_b, col_face, line_w + 0.4, true);
                draw_crosshair_3d(&mut scene, m.closest_a, cross_r * 0.9, col_face, 1.8, true);
                draw_crosshair_3d(&mut scene, m.closest_b, cross_r * 0.9, col_face, 1.8, true);
            }
        }
    }

    // Pending in-progress picks
    for pick in &state.pending_picks {
        draw_crosshair_3d(&mut scene, pick.snap.world_point, cross_r * 1.1, col_pending, 2.2, true);
        if let Some((ea, eb)) = pick.edge_segment {
            scene.line(ea, eb, col_pending, 3.0, true);
        }
        if let Some((tris, n)) = &pick.face_region {
            for &[a, b, c] in tris {
                scene.hover_face_tri(a, *n, col_face_fill);
                scene.hover_face_tri(b, *n, col_face_fill);
                scene.hover_face_tri(c, *n, col_face_fill);
            }
        }
    }

    scene
}

fn project_pt_to_screen(
    cam: &Camera,
    rect: egui::Rect,
    radius: f64,
    pt: [f32; 3],
) -> Option<egui::Pos2> {
    let w = f64::from(rect.width().max(1.0));
    let h = f64::from(rect.height().max(1.0));
    let (px, py, _) = cam.to_screen(
        [f64::from(pt[0]), f64::from(pt[1]), f64::from(pt[2])].into(),
        w,
        h,
        radius,
    )?;
    Some(egui::pos2(rect.left() + px as f32, rect.top() + py as f32))
}

/// Project a single 3D world-space point into egui viewport coordinates.
pub fn project_world_to_screen(
    job: &BuildJob,
    cam: &Camera,
    rect: egui::Rect,
    pt: [f32; 3],
) -> Option<egui::Pos2> {
    let [mw, md, mh] = job.machine.size_mm();
    let radius = f64::from((mw * mw + md * md + mh * mh).sqrt()) * 2.0;
    project_pt_to_screen(cam, rect, radius, pt)
}

/// Pick the best snapped point on the isolated Measure Studio target instances under `pointer`.
pub fn pick_measure_snap(
    job: &BuildJob,
    cam: &Camera,
    rect: egui::Rect,
    pointer: egui::Pos2,
    state: &crate::ui_modals::measure::MeasureUiState,
) -> Option<nestcraft_core::measure::SnapCandidate> {
    use nestcraft_core::measure::{SnapCandidate, SnapKind};

    let prefer_edges = matches!(
        state.mode,
        crate::ui_modals::measure::MeasureToolMode::EdgeToEdge
            | crate::ui_modals::measure::MeasureToolMode::CircularAuto
    );
    let surface_only = matches!(
        state.mode,
        crate::ui_modals::measure::MeasureToolMode::WallThickness
            | crate::ui_modals::measure::MeasureToolMode::FaceToFace
    );

    // 1. Ray-mesh hit restricted to isolated target instances.
    let mut best_face: Option<(f32, FacePick)> = None;
    let (ray_origin, ray_dir) = screen_ray(cam, rect, pointer)?;
    for &iid in &state.target_instance_ids {
        if let Some(pick) = pick_face(job, cam, rect, pointer, Some(iid)) {
            let d2 = (pick.world_point[0] - ray_origin[0]).powi(2)
                + (pick.world_point[1] - ray_origin[1]).powi(2)
                + (pick.world_point[2] - ray_origin[2]).powi(2);
            if best_face.as_ref().is_none_or(|(bd2, _)| d2 < *bd2) {
                best_face = Some((d2, pick));
            }
        }
    }
    let face_hit = best_face.map(|(_, p)| p);

    if surface_only {
        let hit = face_hit?;
        return Some(SnapCandidate {
            world_point: hit.world_point,
            world_normal: hit.world_normal,
            instance_id: hit.instance_id,
            tri_index: hit.tri_index,
            edge_index: None,
            kind: SnapKind::Surface,
        });
    }

    let snap_px: f32 = if prefer_edges { 16.0 } else { 12.0 };
    let max_depth_from_hit = face_hit.as_ref().map(|h| {
        let d = ((h.world_point[0] - ray_origin[0]).powi(2)
            + (h.world_point[1] - ray_origin[1]).powi(2)
            + (h.world_point[2] - ray_origin[2]).powi(2))
        .sqrt();
        d + 3.0
    });

    let point_depth = |p: [f32; 3]| -> f32 {
        (p[0] - ray_origin[0]) * ray_dir[0]
            + (p[1] - ray_origin[1]) * ray_dir[1]
            + (p[2] - ray_origin[2]) * ray_dir[2]
    };

    if let Some(index) = &state.feature_index {
        // 2. Sharp feature edge snap (priority for EdgeToEdge / CircularAuto, or when edge/midpoint snap enabled).
        if prefer_edges || state.snaps.vertex || state.snaps.midpoint || state.snaps.edge {
            // Vertex snap (when not strictly edge-only mode).
            if !prefer_edges && state.snaps.vertex {
                let mut best_v: Option<(f32, usize)> = None;
                for (vi, v) in index.vertices.iter().enumerate() {
                    if let Some(max_d) = max_depth_from_hit
                        && point_depth(v.pos) > max_d
                    {
                        continue;
                    }
                    let Some(sp) = project_world_to_screen(job, cam, rect, v.pos) else {
                        continue;
                    };
                    let d_px = sp.distance(pointer);
                    if d_px <= snap_px && best_v.is_none_or(|(bd, _)| d_px < bd) {
                        best_v = Some((d_px, vi));
                    }
                }
                if let Some((_, vi)) = best_v {
                    let v = &index.vertices[vi];
                    let (wn, tri_i) = face_hit
                        .as_ref()
                        .map_or(([0.0, 0.0, 1.0], 0), |h| (h.world_normal, h.tri_index));
                    return Some(SnapCandidate {
                        world_point: v.pos,
                        world_normal: wn,
                        instance_id: v.instance_id,
                        tri_index: tri_i,
                        edge_index: v.edges.first().copied(),
                        kind: SnapKind::Vertex,
                    });
                }
            }

            // Edge midpoint snap (when not strictly edge-only mode).
            if !prefer_edges && state.snaps.midpoint {
                let mut best_m: Option<(f32, usize)> = None;
                for (ei, e) in index.edges.iter().enumerate() {
                    if let Some(max_d) = max_depth_from_hit
                        && point_depth(e.midpoint) > max_d
                    {
                        continue;
                    }
                    let Some(sp) = project_world_to_screen(job, cam, rect, e.midpoint) else {
                        continue;
                    };
                    let d_px = sp.distance(pointer);
                    if d_px <= snap_px * 0.9 && best_m.is_none_or(|(bd, _)| d_px < bd) {
                        best_m = Some((d_px, ei));
                    }
                }
                if let Some((_, ei)) = best_m {
                    let e = index.edges[ei];
                    let (wn, tri_i) = face_hit
                        .as_ref()
                        .map_or(([0.0, 0.0, 1.0], 0), |h| (h.world_normal, h.tri_index));
                    return Some(SnapCandidate {
                        world_point: e.midpoint,
                        world_normal: wn,
                        instance_id: e.instance_id,
                        tri_index: tri_i,
                        edge_index: Some(ei),
                        kind: SnapKind::EdgeMidpoint,
                    });
                }
            }

            // Closest point on sharp feature edge.
            if prefer_edges || state.snaps.edge {
                let mut best_e: Option<(f32, f32, usize, [f32; 3])> = None;
                for (ei, e) in index.edges.iter().enumerate() {
                    let (Some(sa), Some(sb)) = (
                        project_world_to_screen(job, cam, rect, e.a),
                        project_world_to_screen(job, cam, rect, e.b),
                    ) else {
                        continue;
                    };
                    let ab = sb - sa;
                    let len_sq = ab.length_sq();
                    let t = if len_sq > 1e-4 {
                        ((pointer - sa).dot(ab) / len_sq).clamp(0.0, 1.0)
                    } else {
                        0.5
                    };
                    let proj = sa + ab * t;
                    let d_px = proj.distance(pointer);
                    if d_px > snap_px {
                        continue;
                    }
                    let wp = [
                        e.a[0] + (e.b[0] - e.a[0]) * t,
                        e.a[1] + (e.b[1] - e.a[1]) * t,
                        e.a[2] + (e.b[2] - e.a[2]) * t,
                    ];
                    let depth = point_depth(wp);
                    if let Some(max_d) = max_depth_from_hit
                        && depth > max_d + 2.0
                    {
                        continue;
                    }
                    // Prefer closest in screen space; tie-break by nearer depth.
                    let better = match best_e {
                        None => true,
                        Some((bd_px, bd_depth, _, _)) => {
                            d_px < bd_px - 1.5 || ((d_px - bd_px).abs() <= 1.5 && depth < bd_depth)
                        }
                    };
                    if better {
                        best_e = Some((d_px, depth, ei, wp));
                    }
                }
                if let Some((_, _, ei, wp)) = best_e {
                    let e = index.edges[ei];
                    let (wn, tri_i) = face_hit
                        .as_ref()
                        .map_or(([0.0, 0.0, 1.0], 0), |h| (h.world_normal, h.tri_index));
                    return Some(SnapCandidate {
                        world_point: wp,
                        world_normal: wn,
                        instance_id: e.instance_id,
                        tri_index: tri_i,
                        edge_index: Some(ei),
                        kind: SnapKind::EdgePoint,
                    });
                }
            }
        }
    }

    // If EdgeToEdge or CircularAuto didn't find a sharp edge near cursor, don't fall back to arbitrary surface.
    if prefer_edges {
        return None;
    }

    let hit = face_hit?;
    // Face center snap
    if state.snaps.face_center
        && let Some(fc_sp) = project_world_to_screen(job, cam, rect, hit.face_center)
        && fc_sp.distance(pointer) <= snap_px
    {
        return Some(SnapCandidate {
            world_point: hit.face_center,
            world_normal: hit.world_normal,
            instance_id: hit.instance_id,
            tri_index: hit.tri_index,
            edge_index: None,
            kind: SnapKind::FaceCenter,
        });
    }

    Some(SnapCandidate {
        world_point: hit.world_point,
        world_normal: hit.world_normal,
        instance_id: hit.instance_id,
        tri_index: hit.tri_index,
        edge_index: None,
        kind: SnapKind::Surface,
    })
}

pub fn frame_camera_on_bounds(camera: &mut Camera, [lo, hi]: Aabb, margin: f64) {
    let center = [
        f64::from(lo[0] + hi[0]) * 0.5,
        f64::from(lo[1] + hi[1]) * 0.5,
        f64::from(lo[2] + hi[2]) * 0.5,
    ];
    let diag = f64::from(aabb_diag([lo, hi])).max(1.0);
    camera.target = center.into();
    camera.distance = (diag * margin).max(4.0);
}

/// Default transform for inspecting a part prototype that has no placed instance.
pub const INSPECT_DEFAULT_TRANSFORM: Transform3x4 = IDENTITY_TRANSFORM;

fn draw_box_wireframe_on_top(
    scene: &mut GpuScene,
    lo: [f32; 3],
    hi: [f32; 3],
    color: PaletteIndex,
    width: f32,
    on_top: bool,
) {
    let [x0, y0, z0] = lo;
    let [x1, y1, z1] = hi;
    let edges = [
        ([x0, y0, z0], [x1, y0, z0]),
        ([x1, y0, z0], [x1, y1, z0]),
        ([x1, y1, z0], [x0, y1, z0]),
        ([x0, y1, z0], [x0, y0, z0]),
        ([x0, y0, z1], [x1, y0, z1]),
        ([x1, y0, z1], [x1, y1, z1]),
        ([x1, y1, z1], [x0, y1, z1]),
        ([x0, y1, z1], [x0, y0, z1]),
        ([x0, y0, z0], [x0, y0, z1]),
        ([x1, y0, z0], [x1, y0, z1]),
        ([x1, y1, z0], [x1, y1, z1]),
        ([x0, y1, z0], [x0, y1, z1]),
    ];
    for (a, b) in edges {
        scene.line(a, b, color, width, on_top);
    }
}

fn draw_box_wireframe(
    scene: &mut GpuScene,
    lo: [f32; 3],
    hi: [f32; 3],
    color: PaletteIndex,
    width: f32,
) {
    draw_box_wireframe_on_top(scene, lo, hi, color, width, false);
}

fn draw_rect_z(
    scene: &mut GpuScene,
    x0: f32,
    y0: f32,
    x1: f32,
    y1: f32,
    z: f32,
    color: PaletteIndex,
    width: f32,
) {
    scene.line([x0, y0, z], [x1, y0, z], color, width, false);
    scene.line([x1, y0, z], [x1, y1, z], color, width, false);
    scene.line([x1, y1, z], [x0, y1, z], color, width, false);
    scene.line([x0, y1, z], [x0, y0, z], color, width, false);
}

fn draw_dashed_rect_z(
    scene: &mut GpuScene,
    x0: f32,
    y0: f32,
    x1: f32,
    y1: f32,
    z: f32,
    color: PaletteIndex,
    width: f32,
) {
    let draw_dashed_edge = |scene: &mut GpuScene, a: [f32; 3], b: [f32; 3]| {
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let dz = b[2] - a[2];
        let len = (dx * dx + dy * dy + dz * dz).sqrt();
        if len < 1.0 {
            return;
        }
        let dash = 8.0_f32;
        let step = 14.0_f32;
        let mut t = 0.0_f32;
        while t < len {
            let t0 = t / len;
            let t1 = ((t + dash).min(len)) / len;
            scene.line(
                [a[0] + dx * t0, a[1] + dy * t0, a[2] + dz * t0],
                [a[0] + dx * t1, a[1] + dy * t1, a[2] + dz * t1],
                color,
                width,
                false,
            );
            t += step;
        }
    };
    draw_dashed_edge(scene, [x0, y0, z], [x1, y0, z]);
    draw_dashed_edge(scene, [x1, y0, z], [x1, y1, z]);
    draw_dashed_edge(scene, [x1, y1, z], [x0, y1, z]);
    draw_dashed_edge(scene, [x0, y1, z], [x0, y0, z]);
}

#[allow(clippy::too_many_arguments)]
fn draw_free_floor_and_bed(
    scene: &mut GpuScene,
    job: &BuildJob,
    major_grid_color: PaletteIndex,
    minor_grid_color: PaletteIndex,
    margin_color: PaletteIndex,
    bed_outline_color: PaletteIndex,
    axes: [PaletteIndex; 3],
    max_z_limit_mm: Option<f32>,
) {
    let [w, d, h] = job.machine.size_mm();
    let ([x0, y0], [x1, y1]) = job.bed_xy_bounds();

    // Compute extended Z = 0 floor grid bounds covering the bed + all placed parts.
    let mut min_x = x0 - 300.0_f32;
    let mut min_y = y0 - 300.0_f32;
    let mut max_x = x1 + 300.0;
    let mut max_y = y1 + 300.0;
    for inst in &job.instances {
        if let Some(proto) = job.part(inst.part_id) {
            let wb = inst.mesh_world_bounds(&proto.mesh);
            min_x = min_x.min(wb[0][0] - 200.0);
            min_y = min_y.min(wb[0][1] - 200.0);
            max_x = max_x.max(wb[1][0] + 200.0);
            max_y = max_y.max(wb[1][1] + 200.0);
        }
    }

    let snap_down = |v: f32| (v / 100.0).floor() * 100.0;
    let snap_up = |v: f32| (v / 100.0).ceil() * 100.0;
    let gx0 = snap_down(min_x).max(-5000.0);
    let gy0 = snap_down(min_y).max(-5000.0);
    let gx1 = snap_up(max_x).min(5000.0);
    let gy1 = snap_up(max_y).min(5000.0);

    // 20 mm minor floor grid & 100 mm major floor grid at Z = 0
    let span = (gx1 - gx0).max(gy1 - gy0);
    let minor_step = if span > 3000.0 { 100.0_f32 } else { 20.0_f32 };
    let mut x = gx0;
    while x <= gx1 + 0.5 {
        let is_major = (x / 100.0).round() * 100.0 - x;
        let (col, width) = if is_major.abs() < 0.1 {
            (major_grid_color, 1.05)
        } else {
            (minor_grid_color, 0.75)
        };
        scene.line([x, gy0, 0.0], [x, gy1, 0.0], col, width, false);
        x += minor_step;
    }
    let mut y = gy0;
    while y <= gy1 + 0.5 {
        let is_major = (y / 100.0).round() * 100.0 - y;
        let (col, width) = if is_major.abs() < 0.1 {
            (major_grid_color, 1.05)
        } else {
            (minor_grid_color, 0.75)
        };
        scene.line([gx0, y, 0.0], [gx1, y, 0.0], col, width, false);
        y += minor_step;
    }

    // Subtle reference bed footprint on Z = 0 and platform height envelope at Z = h
    draw_rect_z(scene, x0, y0, x1, y1, 0.05, bed_outline_color, 1.6);
    let min_z = job.min_z_mm.max(0.0);
    if min_z > 0.01 {
        draw_rect_z(scene, x0, y0, x1, y1, min_z, bed_outline_color, 1.2);
    }
    if h > 0.1 {
        draw_rect_z(scene, x0, y0, x1, y1, h, margin_color, 1.1);
        scene.line([x0, y0, 0.0], [x0, y0, h], margin_color, 1.0, false);
        scene.line([x1, y0, 0.0], [x1, y0, h], margin_color, 1.0, false);
        scene.line([x1, y1, 0.0], [x1, y1, h], margin_color, 1.0, false);
        scene.line([x0, y1, 0.0], [x0, y1, h], margin_color, 1.0, false);
    }

    // Wall-margin reference zone inside bed footprint at Z = min_z
    let m = job.wall_margin_mm.max(0.0);
    if m > 0.0 && w > 2.0 * m && d > 2.0 * m {
        draw_rect_z(scene, x0 + m, y0 + m, x1 - m, y1 - m, min_z + 0.05, margin_color, 1.1);
    }

    if let Some(z_lim) = max_z_limit_mm {
        let z_clamped = z_lim.clamp(min_z + 1.0, h.max(min_z + 1.0));
        let cx0 = if w > 2.0 * m { x0 + m } else { x0 };
        let cx1 = if w > 2.0 * m { x1 - m } else { x1 };
        let cy0 = if d > 2.0 * m { y0 + m } else { y0 };
        let cy1 = if d > 2.0 * m { y1 - m } else { y1 };
        draw_dashed_rect_z(scene, cx0, cy0, cx1, cy1, z_clamped, bed_outline_color, 1.6);
    }

    // Origin triad (25 mm)
    scene.line([0.0, 0.0, 0.0], [25.0, 0.0, 0.0], axes[0], 2.2, false);
    scene.line([0.0, 0.0, 0.0], [0.0, 25.0, 0.0], axes[1], 2.2, false);
    scene.line([0.0, 0.0, 0.0], [0.0, 0.0, 25.0], axes[2], 2.2, false);
}

/// Create a default isometric camera framed around `machine` and `origin` (+X right, +Y far).
pub fn default_camera_with_origin(machine: &MachineProfile, origin: BedOrigin) -> Camera {
    let [w, d, h] = machine.size_mm();
    let diag = (w * w + d * d + h * h).sqrt();
    let (_, pitch) = StandardView::Iso.angles();
    let yaw = std::f64::consts::FRAC_PI_4;
    let (tx, ty) = match origin {
        BedOrigin::FrontLeft => (f64::from(w) * 0.5, f64::from(d) * 0.5),
        BedOrigin::Center => (0.0, 0.0),
    };
    Camera {
        target: [tx, ty, f64::from(h) * 0.35].into(),
        yaw,
        pitch,
        roll: 0.0,
        distance: f64::from(diag) * 1.15,
        fov: 0.65,
        up: UpAxis::Z,
        frame: None,
    }
}

/// Create a default isometric camera framed around `machine` (front-left origin).
#[cfg(test)]
pub fn default_camera(machine: &MachineProfile) -> Camera {
    default_camera_with_origin(machine, BedOrigin::FrontLeft)
}

/// Compute world-space `(origin, unit_dir)` ray from `cam` through `pointer` inside `rect`.
pub fn screen_ray(
    cam: &Camera,
    rect: egui::Rect,
    pointer: egui::Pos2,
) -> Option<([f32; 3], [f32; 3])> {
    if !rect.contains(pointer) || rect.width() <= 1.0 || rect.height() <= 1.0 {
        return None;
    }
    let px = f64::from(pointer.x - rect.left());
    let py = f64::from(pointer.y - rect.top());
    let (origin, dir) = cam.ray(px, py, f64::from(rect.width()), f64::from(rect.height()));
    Some((origin.to_f32(), dir.to_f32()))
}

/// Intersect a screen ray with the camera-facing plane passing through `anchor`.
pub fn intersect_camera_plane(
    cam: &Camera,
    rect: egui::Rect,
    pointer: egui::Pos2,
    anchor: [f32; 3],
) -> Option<[f32; 3]> {
    let (origin, dir) = screen_ray(cam, rect, pointer)?;
    let n = cam.back().to_f32();
    let denom = dir[0] * n[0] + dir[1] * n[1] + dir[2] * n[2];
    if denom.abs() < 1e-6 {
        return None;
    }
    let t = ((anchor[0] - origin[0]) * n[0]
        + (anchor[1] - origin[1]) * n[1]
        + (anchor[2] - origin[2]) * n[2])
        / denom;
    if t < 0.0 || !t.is_finite() {
        return None;
    }
    Some([origin[0] + dir[0] * t, origin[1] + dir[1] * t, origin[2] + dir[2] * t])
}

/// Intersect a screen ray with a vertical camera-facing plane through `anchor` (for Z dragging).
pub fn intersect_vertical_plane(
    cam: &Camera,
    rect: egui::Rect,
    pointer: egui::Pos2,
    anchor: [f32; 3],
) -> Option<f32> {
    let (origin, dir) = screen_ray(cam, rect, pointer)?;
    let back = cam.back().to_f32();
    let nx = back[0];
    let ny = back[1];
    let len = (nx * nx + ny * ny).sqrt();
    if len < 1e-6 {
        return None;
    }
    let (nx, ny) = (nx / len, ny / len);
    let denom = dir[0] * nx + dir[1] * ny;
    if denom.abs() < 1e-6 {
        return None;
    }
    let t = ((anchor[0] - origin[0]) * nx + (anchor[1] - origin[1]) * ny) / denom;
    if t < 0.0 || !t.is_finite() {
        return None;
    }
    Some(origin[2] + dir[2] * t)
}

fn ray_pick_mesh(origin: [f32; 3], dir: [f32; 3], mesh: &TriMesh) -> Option<(f32, usize)> {
    let mut best: Option<(f32, usize)> = None;
    for (tri_i, tri) in mesh.indices.iter().enumerate() {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.positions.get(tri[0] as usize),
            mesh.positions.get(tri[1] as usize),
            mesh.positions.get(tri[2] as usize),
        ) else {
            continue;
        };
        if let Some(t) = ray_triangle_intersect(origin, dir, a, b, c)
            && best.is_none_or(|(best_t, _)| t < best_t)
        {
            best = Some((t, tri_i));
        }
    }
    best
}

fn ray_pick_instance_tri(
    job: &BuildJob,
    ray_origin: [f32; 3],
    ray_dir: [f32; 3],
    filter_instance: Option<InstanceId>,
) -> Option<(f32, InstanceId, usize)> {
    let mut best: Option<(f32, InstanceId, usize)> = None;
    for inst in &job.instances {
        if filter_instance.is_some_and(|id| id != inst.id) || !job.is_instance_visible(inst) {
            continue;
        }
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let wb = inst.mesh_world_bounds(&proto.mesh);
        if ray_aabb_intersect(ray_origin, ray_dir, wb).is_none() {
            continue;
        }
        let (local_origin, local_dir) = inverse_transform_ray(&inst.transform, ray_origin, ray_dir);
        if let Some((t, tri_i)) = ray_pick_mesh(local_origin, local_dir, &proto.mesh)
            && best.is_none_or(|(best_t, _, _)| t < best_t)
        {
            best = Some((t, inst.id, tri_i));
        }
    }
    best
}

/// Pick the closest instance whose world AABB and triangles are hit by a screen-space pointer ray.
pub fn pick_instance(
    job: &BuildJob,
    cam: &Camera,
    rect: egui::Rect,
    pointer: egui::Pos2,
) -> Option<InstanceId> {
    let (ray_origin, ray_dir) = screen_ray(cam, rect, pointer)?;
    ray_pick_instance_tri(job, ray_origin, ray_dir, None).map(|(_, id, _)| id)
}

/// Result of picking a face (triangle + coplanar face) on a part instance.
#[derive(Debug, Clone)]
pub struct FacePick {
    pub instance_id: InstanceId,
    pub tri_index: usize,
    pub local_normal: [f32; 3],
    pub world_tris: Vec<[[f32; 3]; 3]>,
    pub world_normal: [f32; 3],
    pub world_point: [f32; 3],
    pub face_center: [f32; 3],
}

/// Pick the closest triangle under `pointer` (optionally restricted to `filter_instance`)
/// and collect coplanar triangles on that face for highlighting.
pub fn pick_face(
    job: &BuildJob,
    cam: &Camera,
    rect: egui::Rect,
    pointer: egui::Pos2,
    filter_instance: Option<InstanceId>,
) -> Option<FacePick> {
    let (ray_origin, ray_dir) = screen_ray(cam, rect, pointer)?;
    let (hit_t, inst_id, hit_tri) =
        ray_pick_instance_tri(job, ray_origin, ray_dir, filter_instance)?;
    let inst = job.instances.iter().find(|i| i.id == inst_id)?;
    let proto = job.part(inst.part_id)?;
    let (local_origin, local_dir) = inverse_transform_ray(&inst.transform, ray_origin, ray_dir);
    let local_hit = [
        local_origin[0] + local_dir[0] * hit_t,
        local_origin[1] + local_dir[1] * hit_t,
        local_origin[2] + local_dir[2] * hit_t,
    ];
    let world_point = transform_point(&inst.transform, local_hit);
    let local_n = proto.mesh.tri_normals.get(hit_tri).copied().unwrap_or([0.0, 0.0, 1.0]);
    let hit_tri_idx = *proto.mesh.indices.get(hit_tri)?;
    let hit_v0 = *proto.mesh.positions.get(hit_tri_idx[0] as usize)?;
    let hit_d = local_n[0] * hit_v0[0] + local_n[1] * hit_v0[1] + local_n[2] * hit_v0[2];

    let mut world_tris = Vec::new();
    for (tri_i, tri) in proto.mesh.indices.iter().enumerate() {
        let n = proto.mesh.tri_normals.get(tri_i).copied().unwrap_or([0.0, 0.0, 1.0]);
        let dot = n[0] * local_n[0] + n[1] * local_n[1] + n[2] * local_n[2];
        if dot < 0.998 {
            continue;
        }
        let (Some(&v0), Some(&v1), Some(&v2)) = (
            proto.mesh.positions.get(tri[0] as usize),
            proto.mesh.positions.get(tri[1] as usize),
            proto.mesh.positions.get(tri[2] as usize),
        ) else {
            continue;
        };
        let d = local_n[0] * v0[0] + local_n[1] * v0[1] + local_n[2] * v0[2];
        if (d - hit_d).abs() > 0.05 {
            continue;
        }
        world_tris.push([
            transform_point(&inst.transform, v0),
            transform_point(&inst.transform, v1),
            transform_point(&inst.transform, v2),
        ]);
    }
    if world_tris.is_empty() {
        let (Some(&v0), Some(&v1), Some(&v2)) = (
            proto.mesh.positions.get(hit_tri_idx[0] as usize),
            proto.mesh.positions.get(hit_tri_idx[1] as usize),
            proto.mesh.positions.get(hit_tri_idx[2] as usize),
        ) else {
            return None;
        };
        world_tris.push([
            transform_point(&inst.transform, v0),
            transform_point(&inst.transform, v1),
            transform_point(&inst.transform, v2),
        ]);
    }
    let m = &inst.transform;
    let wn = [
        m[0][0] * local_n[0] + m[0][1] * local_n[1] + m[0][2] * local_n[2],
        m[1][0] * local_n[0] + m[1][1] * local_n[1] + m[1][2] * local_n[2],
        m[2][0] * local_n[0] + m[2][1] * local_n[1] + m[2][2] * local_n[2],
    ];
    let mut sum_area = 0.0_f64;
    let mut sum_pos = [0.0_f64; 3];
    for &[a, b, c] in &world_tris {
        let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let cx = f64::from(e1[1] * e2[2] - e1[2] * e2[1]);
        let cy = f64::from(e1[2] * e2[0] - e1[0] * e2[2]);
        let cz = f64::from(e1[0] * e2[1] - e1[1] * e2[0]);
        let area = 0.5 * (cx * cx + cy * cy + cz * cz).sqrt();
        sum_area += area;
        sum_pos[0] += area * f64::from(a[0] + b[0] + c[0]) / 3.0;
        sum_pos[1] += area * f64::from(a[1] + b[1] + c[1]) / 3.0;
        sum_pos[2] += area * f64::from(a[2] + b[2] + c[2]) / 3.0;
    }
    let face_center = if sum_area > 1e-9 {
        [
            (sum_pos[0] / sum_area) as f32,
            (sum_pos[1] / sum_area) as f32,
            (sum_pos[2] / sum_area) as f32,
        ]
    } else {
        world_point
    };

    Some(FacePick {
        instance_id: inst_id,
        tri_index: hit_tri,
        local_normal: local_n,
        world_tris,
        world_normal: wn,
        world_point,
        face_center,
    })
}

/// World-space cylinder detected by clicking a cylindrical wall or circular end-cap/rim.
#[derive(Debug, Clone, Copy)]
pub struct CylinderPick {
    pub world_center: [f32; 3],
    pub radius_mm: f32,
}

/// Pick a cylindrical wall or circular rim/cap under `pointer` and return its world-space axis
/// center and fitted radius.
pub fn pick_cylinder(
    job: &BuildJob,
    cam: &Camera,
    rect: egui::Rect,
    pointer: egui::Pos2,
    filter_instance: Option<InstanceId>,
) -> Option<CylinderPick> {
    let (ray_origin, ray_dir) = screen_ray(cam, rect, pointer)?;
    let (hit_t, inst_id, hit_tri) =
        ray_pick_instance_tri(job, ray_origin, ray_dir, filter_instance)?;
    let inst = job.instances.iter().find(|i| i.id == inst_id)?;
    let proto = job.part(inst.part_id)?;
    let (local_origin, local_dir) = inverse_transform_ray(&inst.transform, ray_origin, ray_dir);
    let local_hit = [
        local_origin[0] + local_dir[0] * hit_t,
        local_origin[1] + local_dir[1] * hit_t,
        local_origin[2] + local_dir[2] * hit_t,
    ];
    let det = nestcraft_core::measure::detect_cylinder_at_triangle(&proto.mesh, hit_tri, local_hit)?;
    let world_center = transform_point(&inst.transform, det.center);
    Some(CylinderPick {
        world_center,
        radius_mm: det.radius_mm,
    })
}

/// Build a highlight [`GpuScene`] for `pick`'s coplanar triangles.
pub fn build_face_highlight_scene(pick: &FacePick, tokens: &Tokens) -> GpuScene {
    let mut scene = GpuScene::with_palette(Palette::default());
    let col = scene.color([tokens.accent.r(), tokens.accent.g(), tokens.accent.b(), 180]);
    for &[a, b, c] in &pick.world_tris {
        scene.hover_face_tri(a, pick.world_normal, col);
        scene.hover_face_tri(b, pick.world_normal, col);
        scene.hover_face_tri(c, pick.world_normal, col);
    }
    scene
}

/// Pick the closest triangle index on `filter_instance` under `pointer`.
pub fn pick_triangle(
    job: &BuildJob,
    cam: &Camera,
    rect: egui::Rect,
    pointer: egui::Pos2,
    filter_instance: Option<InstanceId>,
) -> Option<(InstanceId, usize, [f32; 3])> {
    let (ray_origin, ray_dir) = screen_ray(cam, rect, pointer)?;
    let (hit_t, inst_id, hit_tri) =
        ray_pick_instance_tri(job, ray_origin, ray_dir, filter_instance)?;
    let inst = job.instances.iter().find(|i| i.id == inst_id)?;
    let (local_origin, local_dir) = inverse_transform_ray(&inst.transform, ray_origin, ray_dir);
    let local_hit = [
        local_origin[0] + local_dir[0] * hit_t,
        local_origin[1] + local_dir[1] * hit_t,
        local_origin[2] + local_dir[2] * hit_t,
    ];
    Some((inst_id, hit_tri, transform_point(&inst.transform, local_hit)))
}

/// Collect front-facing triangles of `inst_id` whose projected centroids lie inside `sel_rect`.
pub fn select_triangles_in_screen_rect(
    job: &BuildJob,
    cam: &Camera,
    rect: egui::Rect,
    sel_rect: egui::Rect,
    inst_id: InstanceId,
) -> Vec<usize> {
    let Some(inst) = job.instances.iter().find(|i| i.id == inst_id) else {
        return Vec::new();
    };
    let Some(proto) = job.part(inst.part_id) else {
        return Vec::new();
    };
    let eye = cam.eye();
    let eye_pos = [eye.x as f32, eye.y as f32, eye.z as f32];
    let m = &inst.transform;
    let mut out = Vec::new();
    for (ti, &[i0, i1, i2]) in proto.mesh.indices.iter().enumerate() {
        let (Some(&a), Some(&b), Some(&c)) = (
            proto.mesh.positions.get(i0 as usize),
            proto.mesh.positions.get(i1 as usize),
            proto.mesh.positions.get(i2 as usize),
        ) else {
            continue;
        };
        let wa = transform_point(m, a);
        let wb = transform_point(m, b);
        let wc = transform_point(m, c);
        let center = [
            (wa[0] + wb[0] + wc[0]) / 3.0,
            (wa[1] + wb[1] + wc[1]) / 3.0,
            (wa[2] + wb[2] + wc[2]) / 3.0,
        ];
        let ln = proto.mesh.tri_normals.get(ti).copied().unwrap_or([0.0, 0.0, 1.0]);
        let wn = [
            m[0][0] * ln[0] + m[0][1] * ln[1] + m[0][2] * ln[2],
            m[1][0] * ln[0] + m[1][1] * ln[1] + m[1][2] * ln[2],
            m[2][0] * ln[0] + m[2][1] * ln[1] + m[2][2] * ln[2],
        ];
        let to_eye = [
            eye_pos[0] - center[0],
            eye_pos[1] - center[1],
            eye_pos[2] - center[2],
        ];
        if wn[0] * to_eye[0] + wn[1] * to_eye[1] + wn[2] * to_eye[2] <= 0.0 {
            continue;
        }
        if let Some(sp) = project_world_to_screen(job, cam, rect, center)
            && sel_rect.contains(sp)
        {
            out.push(ti);
        }
    }
    out
}

/// Collect front-facing triangles of `inst_id` whose projected centroids are within `radius_px`
/// of `pointer`.
pub fn select_triangles_in_brush(
    job: &BuildJob,
    cam: &Camera,
    rect: egui::Rect,
    pointer: egui::Pos2,
    radius_px: f32,
    inst_id: InstanceId,
) -> Vec<usize> {
    let Some(inst) = job.instances.iter().find(|i| i.id == inst_id) else {
        return Vec::new();
    };
    let Some(proto) = job.part(inst.part_id) else {
        return Vec::new();
    };
    let eye = cam.eye();
    let eye_pos = [eye.x as f32, eye.y as f32, eye.z as f32];
    let m = &inst.transform;
    let r_sq = radius_px * radius_px;
    let mut out = Vec::new();
    for (ti, &[i0, i1, i2]) in proto.mesh.indices.iter().enumerate() {
        let (Some(&a), Some(&b), Some(&c)) = (
            proto.mesh.positions.get(i0 as usize),
            proto.mesh.positions.get(i1 as usize),
            proto.mesh.positions.get(i2 as usize),
        ) else {
            continue;
        };
        let wa = transform_point(m, a);
        let wb = transform_point(m, b);
        let wc = transform_point(m, c);
        let center = [
            (wa[0] + wb[0] + wc[0]) / 3.0,
            (wa[1] + wb[1] + wc[1]) / 3.0,
            (wa[2] + wb[2] + wc[2]) / 3.0,
        ];
        let ln = proto.mesh.tri_normals.get(ti).copied().unwrap_or([0.0, 0.0, 1.0]);
        let wn = [
            m[0][0] * ln[0] + m[0][1] * ln[1] + m[0][2] * ln[2],
            m[1][0] * ln[0] + m[1][1] * ln[1] + m[1][2] * ln[2],
            m[2][0] * ln[0] + m[2][1] * ln[1] + m[2][2] * ln[2],
        ];
        let to_eye = [
            eye_pos[0] - center[0],
            eye_pos[1] - center[1],
            eye_pos[2] - center[2],
        ];
        if wn[0] * to_eye[0] + wn[1] * to_eye[1] + wn[2] * to_eye[2] <= 0.0 {
            continue;
        }
        if let Some(sp) = project_world_to_screen(job, cam, rect, center)
            && sp.distance_sq(pointer) <= r_sq
        {
            out.push(ti);
        }
    }
    out
}

/// Build an overlay [`GpuScene`] highlighting selected (red-orange) and hovered (accent)
/// triangles for Edit Mesh mode.
pub fn build_edit_mesh_highlight_scene(
    transform: &Transform3x4,
    mesh: &TriMesh,
    selected: &std::collections::HashSet<usize>,
    hovered: Option<usize>,
    tokens: &Tokens,
) -> GpuScene {
    let mut scene = GpuScene::with_palette(Palette::default());
    let sel_col = scene.color([238, 72, 72, 190]);
    let hov_col = scene.color([tokens.accent.r(), tokens.accent.g(), tokens.accent.b(), 150]);

    for &ti in selected {
        emit_highlight_tri(&mut scene, transform, mesh, ti, sel_col);
    }
    if let Some(hti) = hovered
        && !selected.contains(&hti)
    {
        emit_highlight_tri(&mut scene, transform, mesh, hti, hov_col);
    }
    scene
}

/// Build an overlay [`GpuScene`] highlighting selected bores/bosses/faces in Move Face studio.
pub fn build_move_face_highlight_scene(
    transform: &Transform3x4,
    mesh: &TriMesh,
    selected: &std::collections::HashSet<usize>,
    hovered: &std::collections::HashSet<usize>,
    tokens: &Tokens,
) -> GpuScene {
    let mut scene = GpuScene::with_palette(Palette::default());
    let sel_col = scene.color([52, 199, 120, 185]);
    let hov_col = scene.color([tokens.accent.r(), tokens.accent.g(), tokens.accent.b(), 140]);

    for &ti in selected {
        emit_highlight_tri(&mut scene, transform, mesh, ti, sel_col);
    }
    for &ti in hovered {
        if !selected.contains(&ti) {
            emit_highlight_tri(&mut scene, transform, mesh, ti, hov_col);
        }
    }
    scene
}

/// Draw a 3-axis lifted crosshair marker centered at `p` with half-arm `arm`.
fn draw_lifted_crosshair(
    scene: &mut GpuScene,
    p: [f32; 3],
    arm: f32,
    col: PaletteIndex,
    width: f32,
) {
    scene.lifted_line([p[0] - arm, p[1], p[2]], [p[0] + arm, p[1], p[2]], col, width, [[0.0; 3]; 2]);
    scene.lifted_line([p[0], p[1] - arm, p[2]], [p[0], p[1] + arm, p[2]], col, width, [[0.0; 3]; 2]);
    scene.lifted_line([p[0], p[1], p[2] - arm], [p[0], p[1], p[2] + arm], col, width, [[0.0; 3]; 2]);
}

/// Append collision volumes, intersection seams, and contacts into an existing highlight [`GpuScene`].
pub fn append_collision_highlight(scene: &mut GpuScene, rep: &nestcraft_core::collision::CollisionReport) {
    if rep.colliding_ids.is_empty()
        && rep.overlap_voxels.is_empty()
        && rep.overlap_quads.is_empty()
        && rep.intersection_segments.is_empty()
        && rep.contacts.is_empty()
    {
        return;
    }

    let hard_fill = scene.color([255, 220, 0, 210]);
    let clear_fill = scene.color([255, 160, 0, 175]);
    for q in &rep.overlap_quads {
        let col = if q.is_hard { hard_fill } else { clear_fill };
        let [v0, v1, v2, v3] = q.verts;
        for v in [v0, v1, v2, v0, v2, v3] {
            scene.trans_tri(v, q.normal, col);
        }
    }

    let seam_col = scene.color([255, 250, 110, 255]);
    for &(p0, p1) in &rep.intersection_segments {
        scene.lifted_line(p0, p1, seam_col, 3.0, [[0.0; 3]; 2]);
    }

    let contact_hard = scene.color([255, 245, 60, 255]);
    let contact_clear = scene.color([255, 180, 0, 255]);
    let draw_octa = rep.overlap_quads.is_empty() && rep.intersection_segments.is_empty();
    for c in &rep.contacts {
        let col = if c.is_hard { contact_hard } else { contact_clear };
        let dx = c.point_b[0] - c.point_a[0];
        let dy = c.point_b[1] - c.point_a[1];
        let dz = c.point_b[2] - c.point_a[2];
        if dx * dx + dy * dy + dz * dz > 1e-6 {
            scene.lifted_line(c.point_a, c.point_b, col, 3.2, [[0.0; 3]; 2]);
        }
        let mid = [
            (c.point_a[0] + c.point_b[0]) * 0.5,
            (c.point_a[1] + c.point_b[1]) * 0.5,
            (c.point_a[2] + c.point_b[2]) * 0.5,
        ];
        draw_lifted_crosshair(scene, mid, 2.0, col, 2.4);

        if draw_octa {
            let fill = if c.is_hard { hard_fill } else { clear_fill };
            const R: f32 = 1.5;
            let px = [mid[0] + R, mid[1], mid[2]];
            let nx = [mid[0] - R, mid[1], mid[2]];
            let py = [mid[0], mid[1] + R, mid[2]];
            let ny = [mid[0], mid[1] - R, mid[2]];
            let pz = [mid[0], mid[1], mid[2] + R];
            let nz = [mid[0], mid[1], mid[2] - R];
            let tris = [
                (px, py, pz),
                (py, nx, pz),
                (nx, ny, pz),
                (ny, px, pz),
                (py, px, nz),
                (nx, py, nz),
                (ny, nx, nz),
                (px, ny, nz),
            ];
            for (a, b, d) in tris {
                let n = [0.0, 0.0, 1.0];
                scene.trans_tri(a, n, fill);
                scene.trans_tri(b, n, fill);
                scene.trans_tri(d, n, fill);
            }
        }
    }
}

/// Append depth-tested magenta highlights and cluster links for topologically trapped instances.
pub fn append_interlock_highlight(
    scene: &mut GpuScene,
    job: &BuildJob,
    rep: &nestcraft_core::interlock::InterlockReport,
) {
    if rep.trapped_ids.is_empty() {
        return;
    }
    let lock_col = scene.color([255, 75, 165, 255]);
    for cluster in &rep.trapped_clusters {
        let mut centers = Vec::with_capacity(cluster.len());
        for &tid in cluster {
            let Some(inst) = job.instances.iter().find(|i| i.id == tid) else {
                continue;
            };
            let Some(proto) = job.part(inst.part_id) else {
                continue;
            };
            let wb = inst.mesh_world_bounds(&proto.mesh);
            draw_box_wireframe(scene, wb[0], wb[1], lock_col, 2.2);
            let c = [
                (wb[0][0] + wb[1][0]) * 0.5,
                (wb[0][1] + wb[1][1]) * 0.5,
                (wb[0][2] + wb[1][2]) * 0.5,
            ];
            draw_lifted_crosshair(scene, c, 3.0, lock_col, 2.4);
            centers.push(c);
        }
        for pair in centers.windows(2) {
            scene.lifted_line(pair[0], pair[1], lock_col, 2.8, [[0.0; 3]; 2]);
        }
    }
}

/// Append depth-tested shallow-angle stair-stepping face highlights into an existing highlight [`GpuScene`].
pub fn append_stair_highlight(scene: &mut GpuScene, rep: &nestcraft_core::stair::StairReport) {
    if rep.faces.is_empty() {
        return;
    }
    append_banded_faces::<{ nestcraft_core::stair::STAIR_BANDS }>(
        scene,
        |idx| nestcraft_core::stair::stair_rgba(nestcraft_core::stair::band_severity(idx)),
        rep.faces.iter().map(|f| (f.band as usize, f.verts, f.normal)),
    );
}

/// Live 3D viewport preview parameters for the Cut / Split modal.
#[derive(Debug, Clone)]
pub struct SplitOverlayPreview {
    /// Active cutting plane in world space.
    pub plane: nestcraft_core::cut::CutPlane,
    /// Combined world AABB of the target part(s) being split.
    pub bounds: Aabb,
    /// Planned alignment pin positions on the cut plane.
    pub pins: Vec<nestcraft_core::cut::PlacedPin>,
    /// Which half receives protruding male pins.
    pub pin_side: nestcraft_core::cut::PinSide,
    /// Which side(s) will be kept.
    pub keep: nestcraft_core::cut::CutKeep,
    /// Optional preview geometry for Lip & Groove or Castellated joints.
    pub joint_preview: Option<nestcraft_core::cut::JointPreview>,
}

/// Append a translucent cutting plane quad, border, `+` normal arrow, and optional
/// alignment pin markers into `scene`.
pub fn append_split_preview(scene: &mut GpuScene, preview: &SplitOverlayPreview) {
    let (u, v, n) = preview.plane.basis();
    let [bmin, bmax] = preview.bounds;

    // Project all 8 corners of the target AABB into plane `(u, v)` space so the preview
    // plane cleanly spans the target regardless of plane angle.
    let mut min_u = f32::INFINITY;
    let mut max_u = f32::NEG_INFINITY;
    let mut min_v = f32::INFINITY;
    let mut max_v = f32::NEG_INFINITY;
    for &x in &[bmin[0], bmax[0]] {
        for &y in &[bmin[1], bmax[1]] {
            for &z in &[bmin[2], bmax[2]] {
                let uv = preview.plane.project_2d([x, y, z], u, v);
                min_u = min_u.min(uv[0]);
                max_u = max_u.max(uv[0]);
                min_v = min_v.min(uv[1]);
                max_v = max_v.max(uv[1]);
            }
        }
    }
    if !min_u.is_finite() || !min_v.is_finite() {
        return;
    }

    let pad = 10.0_f32;
    let u0 = min_u - pad;
    let u1 = max_u + pad;
    let v0 = min_v - pad;
    let v1 = max_v + pad;

    let c00 = preview.plane.lift_3d([u0, v0], 0.0, u, v, n);
    let c10 = preview.plane.lift_3d([u1, v0], 0.0, u, v, n);
    let c11 = preview.plane.lift_3d([u1, v1], 0.0, u, v, n);
    let c01 = preview.plane.lift_3d([u0, v1], 0.0, u, v, n);

    let fill_col = scene.color([38, 198, 218, 72]);
    let neg_n = [-n[0], -n[1], -n[2]];
    // Double-sided translucent quad so the plane is visible from both sides.
    for pt in [c00, c10, c11, c00, c11, c01] {
        scene.trans_tri(pt, n, fill_col);
    }
    for pt in [c00, c11, c10, c00, c01, c11] {
        scene.trans_tri(pt, neg_n, fill_col);
    }

    let edge_col = scene.color([56, 224, 245, 245]);
    scene.lifted_line(c00, c10, edge_col, 2.2, [[0.0; 3]; 2]);
    scene.lifted_line(c10, c11, edge_col, 2.2, [[0.0; 3]; 2]);
    scene.lifted_line(c11, c01, edge_col, 2.2, [[0.0; 3]; 2]);
    scene.lifted_line(c01, c00, edge_col, 2.2, [[0.0; 3]; 2]);

    // `+` normal direction arrow at the center of the plane quad.
    let center = preview
        .plane
        .lift_3d([0.5 * (u0 + u1), 0.5 * (v0 + v1)], 0.0, u, v, n);
    let arrow_len = ((u1 - u0).max(v1 - v0) * 0.18).clamp(8.0, 28.0);
    let tip = [
        center[0] + n[0] * arrow_len,
        center[1] + n[1] * arrow_len,
        center[2] + n[2] * arrow_len,
    ];
    let head = arrow_len * 0.25;
    let arrow_col = match preview.keep {
        nestcraft_core::cut::CutKeep::Negative => scene.color([180, 190, 200, 180]),
        _ => scene.color([255, 224, 90, 255]),
    };
    scene.lifted_line(center, tip, arrow_col, 2.8, [[0.0; 3]; 2]);
    let head_u1 = [
        tip[0] - n[0] * head + u[0] * (head * 0.5),
        tip[1] - n[1] * head + u[1] * (head * 0.5),
        tip[2] - n[2] * head + u[2] * (head * 0.5),
    ];
    let head_u2 = [
        tip[0] - n[0] * head - u[0] * (head * 0.5),
        tip[1] - n[1] * head - u[1] * (head * 0.5),
        tip[2] - n[2] * head - u[2] * (head * 0.5),
    ];
    scene.lifted_line(tip, head_u1, arrow_col, 2.4, [[0.0; 3]; 2]);
    scene.lifted_line(tip, head_u2, arrow_col, 2.4, [[0.0; 3]; 2]);

    // Alignment pin / socket preview markers.
    if !preview.pins.is_empty() {
        let pin_dir = match preview.pin_side {
            nestcraft_core::cut::PinSide::Negative => n,
            nestcraft_core::cut::PinSide::Positive => neg_n,
        };
        let pin_col = scene.color([255, 165, 50, 255]);
        let segs = 16usize;
        for pin in &preview.pins {
            let mut prev_base: Option<[f32; 3]> = None;
            let mut prev_top: Option<[f32; 3]> = None;
            for k in 0..=segs {
                let ang = (k as f32) * (std::f32::consts::TAU / segs as f32);
                let (sa, ca) = ang.sin_cos();
                let b_pt = [
                    pin.center_world[0] + u[0] * (ca * pin.radius_mm) + v[0] * (sa * pin.radius_mm),
                    pin.center_world[1] + u[1] * (ca * pin.radius_mm) + v[1] * (sa * pin.radius_mm),
                    pin.center_world[2] + u[2] * (ca * pin.radius_mm) + v[2] * (sa * pin.radius_mm),
                ];
                let t_pt = [
                    pin.center_world[0]
                        + u[0] * (ca * pin.tip_radius_mm)
                        + v[0] * (sa * pin.tip_radius_mm)
                        + pin_dir[0] * pin.height_mm,
                    pin.center_world[1]
                        + u[1] * (ca * pin.tip_radius_mm)
                        + v[1] * (sa * pin.tip_radius_mm)
                        + pin_dir[1] * pin.height_mm,
                    pin.center_world[2]
                        + u[2] * (ca * pin.tip_radius_mm)
                        + v[2] * (sa * pin.tip_radius_mm)
                        + pin_dir[2] * pin.height_mm,
                ];
                if let (Some(pb), Some(pt)) = (prev_base, prev_top) {
                    scene.line(pb, b_pt, pin_col, 2.2, true);
                    scene.line(pt, t_pt, pin_col, 2.0, true);
                }
                if k.is_multiple_of(4) && k < segs {
                    scene.line(b_pt, t_pt, pin_col, 1.8, true);
                }
                prev_base = Some(b_pt);
                prev_top = Some(t_pt);
            }
        }
    }

    // Lip & Groove or Castellated preview markers.
    if let Some(jp) = &preview.joint_preview {
        let joint_col = scene.color([255, 165, 50, 255]);
        let faint_col = scene.color([255, 165, 50, 150]);
        match jp {
            nestcraft_core::cut::JointPreview::LipAndGroove {
                loops,
                height_mm,
                side,
            } => {
                let dir = match side {
                    nestcraft_core::cut::PinSide::Negative => n,
                    nestcraft_core::cut::PinSide::Positive => neg_n,
                };
                for ring in loops {
                    let len = ring.len();
                    if len < 2 {
                        continue;
                    }
                    let tick_step = (len / 8).max(1);
                    for i in 0..len {
                        let a = ring[i];
                        let b = ring[(i + 1) % len];
                        let a_top = [
                            a[0] + dir[0] * *height_mm,
                            a[1] + dir[1] * *height_mm,
                            a[2] + dir[2] * *height_mm,
                        ];
                        let b_top = [
                            b[0] + dir[0] * *height_mm,
                            b[1] + dir[1] * *height_mm,
                            b[2] + dir[2] * *height_mm,
                        ];
                        scene.line(a, b, faint_col, 1.8, true);
                        scene.line(a_top, b_top, joint_col, 2.2, true);
                        if i % tick_step == 0 {
                            scene.line(a, a_top, faint_col, 1.4, true);
                        }
                    }
                }
            }
            nestcraft_core::cut::JointPreview::Castellated {
                flank_segments,
                wave_points,
                ..
            } => {
                for &(a, b) in flank_segments {
                    scene.line(a, b, faint_col, 1.6, true);
                }
                for pair in wave_points.windows(2) {
                    scene.line(pair[0], pair[1], joint_col, 2.6, true);
                }
            }
        }
    }
}

/// Borrowed overlay state for rendering the live Farsoon firewall preview and voxel brush.
pub struct FirewallOverlay<'a> {
    /// Current surviving wall candidates.
    pub candidates: &'a [nestcraft_core::firewall::FirewallCandidate],
    /// Hovered candidate ID in Delete Wall mode.
    pub hovered_candidate_id: Option<usize>,
    /// Retained per-wall voxel grids.
    pub wall_grids: &'a [Option<nestcraft_core::firewall::FirewallWallGrid>; 4],
    /// `true` when Erase Voxels or Add Voxels brush mode is active.
    pub voxel_brush_mode: bool,
    /// `true` when the active brush action creates voxels (vs erases).
    pub add_mode: bool,
    /// Voxels currently under the square brush cursor.
    pub hovered_voxels: &'a HashSet<(nestcraft_core::firewall::FirewallWall, usize, usize)>,
}

fn push_voxel_quad(
    scene: &mut GpuScene,
    corners: [[f32; 3]; 4],
    normal: [f32; 3],
    color: PaletteIndex,
) {
    scene.trans_tri(corners[0], normal, color);
    scene.trans_tri(corners[1], normal, color);
    scene.trans_tri(corners[2], normal, color);
    scene.trans_tri(corners[0], normal, color);
    scene.trans_tri(corners[2], normal, color);
    scene.trans_tri(corners[3], normal, color);
}

fn draw_cell_outline(
    scene: &mut GpuScene,
    corners: [[f32; 3]; 4],
    color: PaletteIndex,
    width: f32,
) {
    for k in 0..4 {
        scene.lifted_line(corners[k], corners[(k + 1) % 4], color, width, [[0.0; 3]; 2]);
    }
}

/// Render live 3D preview meshes for candidate Farsoon firewall walls and optional voxel brush overlay.
pub fn append_firewall_preview(scene: &mut GpuScene, overlay: &FirewallOverlay<'_>) {
    for cand in overlay.candidates {
        let hovered = !overlay.voxel_brush_mode && overlay.hovered_candidate_id == Some(cand.id);
        let fill_col = if hovered {
            scene.color([239, 68, 68, 165])
        } else {
            scene.color([245, 158, 11, 130])
        };
        let edge_col = if hovered {
            scene.color([254, 202, 202, 255])
        } else {
            scene.color([253, 224, 71, 240])
        };

        let pos = &cand.mesh.positions;
        let norms = &cand.mesh.tri_normals;
        for (ti, &[ia, ib, ic]) in cand.mesh.indices.iter().enumerate() {
            let (Some(&pa), Some(&pb), Some(&pc)) = (
                pos.get(ia as usize),
                pos.get(ib as usize),
                pos.get(ic as usize),
            ) else {
                continue;
            };
            let n = norms.get(ti).copied().unwrap_or([0.0, 0.0, 1.0]);
            scene.trans_tri(pa, n, fill_col);
            scene.trans_tri(pb, n, fill_col);
            scene.trans_tri(pc, n, fill_col);
        }

        let [bmin, bmax] = cand.bounds;
        let corners = [
            [bmin[0], bmin[1], bmin[2]],
            [bmax[0], bmin[1], bmin[2]],
            [bmax[0], bmax[1], bmin[2]],
            [bmin[0], bmax[1], bmin[2]],
            [bmin[0], bmin[1], bmax[2]],
            [bmax[0], bmin[1], bmax[2]],
            [bmax[0], bmax[1], bmax[2]],
            [bmin[0], bmax[1], bmax[2]],
        ];
        let edges = [
            (0, 1), (1, 2), (2, 3), (3, 0),
            (4, 5), (5, 6), (6, 7), (7, 4),
            (0, 4), (1, 5), (2, 6), (3, 7),
        ];
        for (a, b) in edges {
            scene.lifted_line(corners[a], corners[b], edge_col, 1.6, [[0.0; 3]; 2]);
        }
    }

    if !overlay.voxel_brush_mode {
        return;
    }

    let grid_col = scene.color([255, 255, 255, 115]);
    for grid in overlay.wall_grids.iter().flatten() {
        let pt = |t: f32, u: f32, z: f32| -> [f32; 3] {
            if grid.axis_is_x { [t, u, z] } else { [u, t, z] }
        };
        for iz in 0..grid.nz {
            let z0 = grid.z_min + iz as f32 * grid.dz;
            let z1 = z0 + grid.dz;
            for iu in 0..grid.nu {
                if !grid.is_occupied(iu, iz) {
                    continue;
                }
                let u0 = grid.u_min + iu as f32 * grid.du;
                let u1 = u0 + grid.du;
                // Draw each internal voxel boundary once per face (0 = t0, 1 = t1).
                if iu + 1 < grid.nu && grid.is_occupied(iu + 1, iz) {
                    for t in [grid.t0, grid.t1] {
                        scene.lifted_line(pt(t, u1, z0), pt(t, u1, z1), grid_col, 1.0, [[0.0; 3]; 2]);
                    }
                }
                if iz + 1 < grid.nz && grid.is_occupied(iu, iz + 1) {
                    for t in [grid.t0, grid.t1] {
                        scene.lifted_line(pt(t, u0, z1), pt(t, u1, z1), grid_col, 1.0, [[0.0; 3]; 2]);
                    }
                }
            }
        }
    }

    let (hov_fill, hov_edge) = if overlay.add_mode {
        (
            scene.color([34, 197, 94, 150]),
            scene.color([187, 247, 208, 255]),
        )
    } else {
        (
            scene.color([239, 68, 68, 190]),
            scene.color([254, 202, 202, 255]),
        )
    };
    let local_grid_col = scene.color([134, 239, 172, 90]);
    let blocked_col = scene.color([239, 68, 68, 70]);

    // In Add mode, show a subtle 5x5 local grid patch around hovered cells.
    if overlay.add_mode && !overlay.hovered_voxels.is_empty() {
        let mut drawn: HashSet<(nestcraft_core::firewall::FirewallWall, usize, usize)> = HashSet::new();
        for &(wall, hu, hz) in overlay.hovered_voxels {
            let Some(grid) = overlay.wall_grids[wall.index()].as_ref() else {
                continue;
            };
            let u_lo = hu.saturating_sub(2);
            let u_hi = (hu + 2).min(grid.nu.saturating_sub(1));
            let z_lo = hz.saturating_sub(2);
            let z_hi = (hz + 2).min(grid.nz.saturating_sub(1));
            let layer = match wall {
                nestcraft_core::firewall::FirewallWall::LeftNegX
                | nestcraft_core::firewall::FirewallWall::FrontNegY => 1,
                nestcraft_core::firewall::FirewallWall::RightPosX
                | nestcraft_core::firewall::FirewallWall::BackPosY => 0,
            };
            for iz in z_lo..=z_hi {
                for iu in u_lo..=u_hi {
                    if !drawn.insert((wall, iu, iz)) {
                        continue;
                    }
                    let corners = grid.cell_face_corners(iu, iz, layer);
                    let col = if grid.is_blocked(iu, iz) {
                        blocked_col
                    } else {
                        local_grid_col
                    };
                    draw_cell_outline(scene, corners, col, 1.0);
                }
            }
        }
    }

    for &(wall, iu, iz) in overlay.hovered_voxels {
        let Some(grid) = overlay.wall_grids[wall.index()].as_ref() else {
            continue;
        };
        let n_neg = if grid.axis_is_x { [-1.0, 0.0, 0.0] } else { [0.0, -1.0, 0.0] };
        let n_pos = if grid.axis_is_x { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
        let c0 = grid.cell_face_corners(iu, iz, 0);
        let c1 = grid.cell_face_corners(iu, iz, 1);
        push_voxel_quad(scene, c0, n_neg, hov_fill);
        push_voxel_quad(scene, c1, n_pos, hov_fill);
        draw_cell_outline(scene, c0, hov_edge, 1.6);
        draw_cell_outline(scene, c1, hov_edge, 1.6);
    }
}

fn cell_screen_rect(
    grid: &nestcraft_core::firewall::FirewallWallGrid,
    iu: usize,
    iz: usize,
    cam: &Camera,
    rect: egui::Rect,
    radius: f64,
) -> Option<egui::Rect> {
    let mut min_x = f32::INFINITY;
    let mut min_y = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut max_y = f32::NEG_INFINITY;
    for layer in 0..2u8 {
        for corner in grid.cell_face_corners(iu, iz, layer) {
            let p = project_pt_to_screen(cam, rect, radius, corner)?;
            min_x = min_x.min(p.x);
            min_y = min_y.min(p.y);
            max_x = max_x.max(p.x);
            max_y = max_y.max(p.y);
        }
    }
    Some(egui::Rect::from_min_max(
        egui::pos2(min_x, min_y),
        egui::pos2(max_x, max_y),
    ))
}

fn is_occluded_by_other_wall(
    wall_grids: &[Option<nestcraft_core::firewall::FirewallWallGrid>; 4],
    skip_wall: nestcraft_core::firewall::FirewallWall,
    eye: [f32; 3],
    target: [f32; 3],
    tol_mm: f32,
) -> bool {
    let d = [target[0] - eye[0], target[1] - eye[1], target[2] - eye[2]];
    let dist = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    if dist < 1e-4 {
        return false;
    }
    let dir = [d[0] / dist, d[1] / dist, d[2] / dist];
    let max_t = (dist - tol_mm).max(0.0);
    for grid in wall_grids.iter().flatten() {
        if grid.wall == skip_wall {
            continue;
        }
        // Quick skip if wall has no occupied cells.
        if !grid.occupied.iter().any(|&v| v) {
            continue;
        }
        for iz in 0..grid.nz {
            for iu in 0..grid.nu {
                if !grid.is_occupied(iu, iz) {
                    continue;
                }
                if let Some(t) = ray_aabb_intersect(eye, dir, grid.cell_bounds(iu, iz))
                    && t < max_t
                {
                    return true;
                }
            }
        }
    }
    false
}

/// Pick occupied firewall voxels whose projected screen bounds intersect the square brush cursor,
/// rejecting voxels occluded by occupied cells on a closer wall.
pub fn pick_firewall_voxels_in_brush(
    job: &BuildJob,
    wall_grids: &[Option<nestcraft_core::firewall::FirewallWallGrid>; 4],
    cam: &Camera,
    rect: egui::Rect,
    pointer: egui::Pos2,
    brush_size_px: f32,
) -> Vec<(nestcraft_core::firewall::FirewallWall, usize, usize)> {
    let [mw, md, mh] = job.machine.size_mm();
    let radius = f64::from((mw * mw + md * md + mh * mh).sqrt()) * 2.0;
    let brush_rect = egui::Rect::from_center_size(pointer, egui::vec2(brush_size_px, brush_size_px));
    let eye = cam.eye().to_f32();
    let mut hits = Vec::new();
    for grid in wall_grids.iter().flatten() {
        if !grid.occupied.iter().any(|&v| v) {
            continue;
        }
        for iz in 0..grid.nz {
            for iu in 0..grid.nu {
                if !grid.is_occupied(iu, iz) {
                    continue;
                }
                let Some(cell_rect) = cell_screen_rect(grid, iu, iz, cam, rect, radius) else {
                    continue;
                };
                if !cell_rect.intersects(brush_rect) && !cell_rect.contains(pointer) {
                    continue;
                }
                let center = grid.cell_center(iu, iz);
                if is_occluded_by_other_wall(wall_grids, grid.wall, eye, center, 2.0) {
                    continue;
                }
                hits.push((grid.wall, iu, iz));
            }
        }
    }
    hits
}

/// Pick unoccupied, non-blocked firewall voxels to create with the square brush cursor.
///
/// When `target_wall` is `None` (Auto mode), only inward-facing walls (whose inner face points
/// toward the camera) are considered so invisible near walls never capture the brush.
pub fn pick_firewall_add_voxels_in_brush(
    job: &BuildJob,
    wall_grids: &[Option<nestcraft_core::firewall::FirewallWallGrid>; 4],
    cam: &Camera,
    rect: egui::Rect,
    pointer: egui::Pos2,
    brush_size_px: f32,
    target_wall: Option<nestcraft_core::firewall::FirewallWall>,
) -> Vec<(nestcraft_core::firewall::FirewallWall, usize, usize)> {
    let Some((ray_origin, ray_dir)) = screen_ray(cam, rect, pointer) else {
        return Vec::new();
    };
    let [mw, md, mh] = job.machine.size_mm();
    let radius = f64::from((mw * mw + md * md + mh * mh).sqrt()) * 2.0;
    let brush_rect = egui::Rect::from_center_size(pointer, egui::vec2(brush_size_px, brush_size_px));

    let mut best_wall: Option<(f32, nestcraft_core::firewall::FirewallWall, (usize, usize))> = None;
    for grid in wall_grids.iter().flatten() {
        if let Some(forced) = target_wall
            && grid.wall != forced
        {
            continue;
        }
        let plane_t = grid.plane_t();
        let axis = usize::from(!grid.axis_is_x);
        if target_wall.is_none() {
            let inward = grid.inward_normal();
            // Require camera to be on the inside side of the wall plane (looking at its inner face).
            if (ray_origin[axis] - plane_t) * inward[axis] <= 0.0 {
                continue;
            }
        }
        let denom = ray_dir[axis];
        if denom.abs() < 1e-6 {
            continue;
        }
        let t = (plane_t - ray_origin[axis]) / denom;
        if t <= 0.0 || !t.is_finite() {
            continue;
        }
        let hit_pt = [
            ray_origin[0] + ray_dir[0] * t,
            ray_origin[1] + ray_dir[1] * t,
            ray_origin[2] + ray_dir[2] * t,
        ];
        let Some(cell) = grid.point_to_cell(hit_pt) else {
            continue;
        };
        if target_wall.is_none()
            && is_occluded_by_other_wall(wall_grids, grid.wall, ray_origin, hit_pt, 2.0)
        {
            continue;
        }
        if best_wall.is_none_or(|(bt, _, _)| t < bt) {
            best_wall = Some((t, grid.wall, cell));
        }
    }

    let Some((_, chosen_wall, hit_cell)) = best_wall else {
        return Vec::new();
    };
    let Some(grid) = wall_grids[chosen_wall.index()].as_ref() else {
        return Vec::new();
    };

    let mut out = Vec::new();
    for iz in 0..grid.nz {
        for iu in 0..grid.nu {
            if grid.is_occupied(iu, iz) || grid.is_blocked(iu, iz) {
                continue;
            }
            let Some(cell_rect) = cell_screen_rect(grid, iu, iz, cam, rect, radius) else {
                continue;
            };
            if cell_rect.intersects(brush_rect) || cell_rect.contains(pointer) {
                out.push((chosen_wall, iu, iz));
            }
        }
    }
    if out.is_empty() && !grid.is_occupied(hit_cell.0, hit_cell.1) && !grid.is_blocked(hit_cell.0, hit_cell.1) {
        out.push((chosen_wall, hit_cell.0, hit_cell.1));
    }
    out
}

/// Pick the closest firewall preview candidate hit by a screen-space pointer ray.
pub fn pick_firewall_candidate(
    candidates: &[nestcraft_core::firewall::FirewallCandidate],
    cam: &Camera,
    rect: egui::Rect,
    pointer: egui::Pos2,
) -> Option<usize> {
    if candidates.is_empty() {
        return None;
    }
    let (ray_origin, ray_dir) = screen_ray(cam, rect, pointer)?;
    let mut best: Option<(f32, usize)> = None;
    for cand in candidates {
        if ray_aabb_intersect(ray_origin, ray_dir, cand.bounds).is_none() {
            continue;
        }
        if let Some((t, _)) = ray_pick_mesh(ray_origin, ray_dir, &cand.mesh)
            && best.is_none_or(|(bt, _)| t < bt)
        {
            best = Some((t, cand.id));
        }
    }
    best.map(|(_, id)| id)
}

/// Borrowed overlay state for rendering SLA printability overlays (sealed cavities,
/// external & inside overhangs, and build-plate support shadow footprint).
pub struct SlaOverlayOptions<'a> {
    pub report: &'a nestcraft_core::sla_analysis::SlaAnalysisReport,
    pub show_cavities: bool,
    pub show_overhangs: bool,
    pub show_shadow: bool,
}

/// Append translucent SLA printability overlays (cavities, overhangs, shadow quads) into `scene`.
pub fn append_sla_overlay(scene: &mut GpuScene, ov: &SlaOverlayOptions<'_>) {
    if ov.show_cavities && !ov.report.cavities.is_empty() {
        let cav_col = scene.color([32, 210, 245, 165]);
        let box_col = scene.color([0, 225, 255, 235]);
        for cav in &ov.report.cavities {
            draw_box_wireframe(scene, cav.bounds[0], cav.bounds[1], box_col, 1.8);
            for &[a, b, c] in &cav.triangles {
                let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
                let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
                let nx = ab[1] * ac[2] - ab[2] * ac[1];
                let ny = ab[2] * ac[0] - ab[0] * ac[2];
                let nz = ab[0] * ac[1] - ab[1] * ac[0];
                let len = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-6);
                let n = [nx / len, ny / len, nz / len];
                scene.tri(a, n, cav_col);
                scene.tri(b, n, cav_col);
                scene.tri(c, n, cav_col);
            }
        }
    }

    if ov.show_overhangs && !ov.report.overhang_faces.is_empty() {
        let ext_mild = scene.color([255, 185, 45, 230]);
        let ext_sev = scene.color([255, 105, 20, 240]);
        let inside_col = scene.color([232, 32, 128, 245]);
        for face in &ov.report.overhang_faces {
            let (col, lift) = match face.kind {
                nestcraft_core::sla_analysis::OverhangKind::External => {
                    if face.severity > 0.5 {
                        (ext_sev, 0.025_f32)
                    } else {
                        (ext_mild, 0.020_f32)
                    }
                }
                nestcraft_core::sla_analysis::OverhangKind::Inside => (inside_col, 0.030_f32),
            };
            let n = face.normal;
            for v in face.verts {
                let p = [v[0] + n[0] * lift, v[1] + n[1] * lift, v[2] + n[2] * lift];
                scene.tri(p, n, col);
            }
        }
    }

    if ov.show_shadow && !ov.report.shadow_quads.is_empty() {
        let ext_shadow = scene.color([58, 148, 255, 115]);
        let int_shadow = scene.color([224, 52, 138, 135]);
        let up = [0.0, 0.0, 1.0];
        for q in &ov.report.shadow_quads {
            let col = if q.is_internal { int_shadow } else { ext_shadow };
            let v0 = [q.min_x, q.min_y, q.z_mm];
            let v1 = [q.max_x, q.min_y, q.z_mm];
            let v2 = [q.max_x, q.max_y, q.z_mm];
            let v3 = [q.min_x, q.max_y, q.z_mm];
            scene.tri(v0, up, col);
            scene.tri(v1, up, col);
            scene.tri(v2, up, col);
            scene.tri(v0, up, col);
            scene.tri(v2, up, col);
            scene.tri(v3, up, col);
        }
    }
}

/// Build a combined depth-tested highlight [`GpuScene`] for active stair, collision, interlock, split, firewall, and SLA overlays.
pub fn build_analysis_highlight_scene(
    job: &BuildJob,
    collision_rep: Option<&nestcraft_core::collision::CollisionReport>,
    interlock_rep: Option<&nestcraft_core::interlock::InterlockReport>,
    stair_rep: Option<&nestcraft_core::stair::StairReport>,
    split_preview: Option<&SplitOverlayPreview>,
    firewall_preview: Option<FirewallOverlay<'_>>,
    sla_overlay: Option<SlaOverlayOptions<'_>>,
) -> GpuScene {
    let mut scene = GpuScene::with_palette(Palette::default());
    if let Some(ov) = sla_overlay {
        append_sla_overlay(&mut scene, &ov);
    }
    if let Some(rep) = stair_rep {
        append_stair_highlight(&mut scene, rep);
    }
    if let Some(rep) = collision_rep {
        append_collision_highlight(&mut scene, rep);
    }
    if let Some(rep) = interlock_rep {
        append_interlock_highlight(&mut scene, job, rep);
    }
    if let Some(preview) = split_preview {
        append_split_preview(&mut scene, preview);
    }
    if let Some(overlay) = firewall_preview {
        append_firewall_preview(&mut scene, &overlay);
    }
    scene
}

/// Return `true` when the screen-space pointer ray hits the visible [`NoBuildZone`] mesh.
pub fn pick_no_build_zone(
    job: &BuildJob,
    cam: &Camera,
    rect: egui::Rect,
    pointer: egui::Pos2,
) -> bool {
    let Some(zone) = &job.no_build_zone else {
        return false;
    };
    if !zone.visible {
        return false;
    }
    let Some((ray_origin, ray_dir)) = screen_ray(cam, rect, pointer) else {
        return false;
    };
    if ray_aabb_intersect(ray_origin, ray_dir, zone.world_bounds()).is_none() {
        return false;
    }
    let (local_origin, local_dir) = inverse_transform_ray(&zone.transform(), ray_origin, ray_dir);
    ray_pick_mesh(local_origin, local_dir, &zone.mesh).is_some()
}

/// Return all visible instances whose projected world AABB is fully enclosed by `sel_rect`.
pub fn instances_in_screen_rect(
    job: &BuildJob,
    cam: &Camera,
    rect: egui::Rect,
    sel_rect: egui::Rect,
) -> Vec<InstanceId> {
    let mut hits = Vec::new();
    for inst in &job.instances {
        if !job.is_instance_visible(inst) {
            continue;
        }
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let [lo, hi] = inst.mesh_world_bounds(&proto.mesh);
        let mut min_x = f32::INFINITY;
        let mut min_y = f32::INFINITY;
        let mut max_x = f32::NEG_INFINITY;
        let mut max_y = f32::NEG_INFINITY;
        let mut all_projected = true;
        for sx in [lo[0], hi[0]] {
            for sy in [lo[1], hi[1]] {
                for sz in [lo[2], hi[2]] {
                    if let Some(sp) = project_world_to_screen(job, cam, rect, [sx, sy, sz]) {
                        min_x = min_x.min(sp.x);
                        min_y = min_y.min(sp.y);
                        max_x = max_x.max(sp.x);
                        max_y = max_y.max(sp.y);
                    } else {
                        all_projected = false;
                    }
                }
            }
        }
        if all_projected {
            let proj_rect = egui::Rect::from_min_max(egui::pos2(min_x, min_y), egui::pos2(max_x, max_y));
            if sel_rect.contains_rect(proj_rect) {
                hits.push(inst.id);
            }
        }
    }
    hits
}

/// Projected screen-space centerpoint handle for a visible selected instance.
#[derive(Debug, Clone, Copy)]
pub struct CenterpointHandle {
    pub id: InstanceId,
    pub screen_pos: egui::Pos2,
    pub world_pos: [f32; 3],
    pub valid: bool,
}

/// Compute the combined world-space AABB of all visible instances matching `selected`.
pub(crate) fn combined_world_bounds(
    job: &BuildJob,
    selected: &HashSet<InstanceId>,
) -> Option<Aabb> {
    if selected.is_empty() {
        return None;
    }
    let mut lo = [f32::INFINITY; 3];
    let mut hi = [f32::NEG_INFINITY; 3];
    let mut any = false;
    for inst in &job.instances {
        if !selected.contains(&inst.id) || !job.is_instance_visible(inst) {
            continue;
        }
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let wb = inst.mesh_world_bounds(&proto.mesh);
        for k in 0..3 {
            lo[k] = lo[k].min(wb[0][k]);
            hi[k] = hi[k].max(wb[1][k]);
        }
        any = true;
    }
    any.then_some([lo, hi])
}

/// Project the world-space bounding-box centers of visible selected instances to viewport coordinates.
pub fn selected_centerpoints(
    job: &BuildJob,
    selected: &HashSet<InstanceId>,
    cam: &Camera,
    rect: egui::Rect,
) -> Vec<CenterpointHandle> {
    if selected.is_empty() {
        return Vec::new();
    }

    let mut centers = Vec::new();
    for inst in &job.instances {
        if !selected.contains(&inst.id) || !job.is_instance_visible(inst) {
            continue;
        }
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let wb = inst.mesh_world_bounds(&proto.mesh);
        let world_pos = [
            (wb[0][0] + wb[1][0]) * 0.5,
            (wb[0][1] + wb[1][1]) * 0.5,
            (wb[0][2] + wb[1][2]) * 0.5,
        ];
        if let Some(screen_pos) = project_world_to_screen(job, cam, rect, world_pos)
            && rect.contains(screen_pos)
        {
            let valid = job.world_bounds_above_floor(wb) && !job.instance_in_no_build_zone(inst);
            centers.push(CenterpointHandle {
                id: inst.id,
                screen_pos,
                world_pos,
                valid,
            });
        }
    }
    centers
}

/// Project the top-left-front corner of the combined bounding box of visible selected instances
/// for the free-rotation handle, returning `(screen_pos, combined_center_pivot)`.
pub fn selected_rotation_handle(
    job: &BuildJob,
    selected: &HashSet<InstanceId>,
    cam: &Camera,
    rect: egui::Rect,
) -> Option<(egui::Pos2, [f32; 3])> {
    let [lo, hi] = combined_world_bounds(job, selected)?;
    let corner = [lo[0], lo[1], hi[2]];
    let pivot = [
        (lo[0] + hi[0]) * 0.5,
        (lo[1] + hi[1]) * 0.5,
        (lo[2] + hi[2]) * 0.5,
    ];
    let screen_pos = project_world_to_screen(job, cam, rect, corner)?;
    rect.contains(screen_pos).then_some((screen_pos, pivot))
}

/// Projected 3D world-axis ring for the interactive rotation gizmo.
#[derive(Debug, Clone)]
pub struct RotationGizmoRing {
    pub axis: usize,
    pub screen_points: Vec<egui::Pos2>,
    pub axis_tip: Option<egui::Pos2>,
}

/// Projected world-axis rotation gizmo centered on the combined bounds of visible selected instances.
#[derive(Debug, Clone)]
pub struct RotationGizmo {
    pub pivot: [f32; 3],
    pub pivot_screen: egui::Pos2,
    pub rings: Vec<RotationGizmoRing>,
}

/// Project 3D world-axis rotation rings (`X`, `Y`, `Z`, or `Z` only when `z_only` is true)
/// centered on the combined bounding box of visible selected instances.
pub fn project_rotation_gizmo(
    job: &BuildJob,
    selected: &HashSet<InstanceId>,
    cam: &Camera,
    rect: egui::Rect,
    z_only: bool,
) -> Option<RotationGizmo> {
    let [lo, hi] = combined_world_bounds(job, selected)?;
    let pivot = [
        (lo[0] + hi[0]) * 0.5,
        (lo[1] + hi[1]) * 0.5,
        (lo[2] + hi[2]) * 0.5,
    ];
    let diag = aabb_diag([lo, hi]);
    let gizmo_r = (diag * 0.65).clamp(18.0, 220.0);

    let project_pt = |pt: [f32; 3]| project_world_to_screen(job, cam, rect, pt);

    let pivot_screen = project_pt(pivot)?;
    let axes: &[(usize, [f32; 3], [f32; 3], [f32; 3])] = if z_only {
        &[(2, [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0])]
    } else {
        &[
            (0, [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
            (1, [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
            (2, [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        ]
    };

    const SEGMENTS: usize = 48;
    let mut rings = Vec::with_capacity(axes.len());
    for &(axis, dir, u, v) in axes {
        let mut screen_points = Vec::with_capacity(SEGMENTS + 1);
        for i in 0..=SEGMENTS {
            let a = (i as f32 / SEGMENTS as f32) * std::f32::consts::TAU;
            let (s, c) = a.sin_cos();
            let pt = [
                pivot[0] + gizmo_r * (c * u[0] + s * v[0]),
                pivot[1] + gizmo_r * (c * u[1] + s * v[1]),
                pivot[2] + gizmo_r * (c * u[2] + s * v[2]),
            ];
            if let Some(sp) = project_pt(pt) {
                screen_points.push(sp);
            }
        }
        let tip = [
            pivot[0] + dir[0] * gizmo_r * 1.18,
            pivot[1] + dir[1] * gizmo_r * 1.18,
            pivot[2] + dir[2] * gizmo_r * 1.18,
        ];
        rings.push(RotationGizmoRing {
            axis,
            screen_points,
            axis_tip: project_pt(tip),
        });
    }

    Some(RotationGizmo {
        pivot,
        pivot_screen,
        rings,
    })
}

pub(crate) fn inverse_transform_point(m: &Transform3x4, p: [f32; 3]) -> [f32; 3] {
    let dx = p[0] - m[0][3];
    let dy = p[1] - m[1][3];
    let dz = p[2] - m[2][3];
    [
        m[0][0] * dx + m[1][0] * dy + m[2][0] * dz,
        m[0][1] * dx + m[1][1] * dy + m[2][1] * dz,
        m[0][2] * dx + m[1][2] * dy + m[2][2] * dz,
    ]
}

fn inverse_transform_ray(
    m: &Transform3x4,
    origin: [f32; 3],
    dir: [f32; 3],
) -> ([f32; 3], [f32; 3]) {
    let local_o = inverse_transform_point(m, origin);
    let local_d = [
        m[0][0] * dir[0] + m[1][0] * dir[1] + m[2][0] * dir[2],
        m[0][1] * dir[0] + m[1][1] * dir[1] + m[2][1] * dir[2],
        m[0][2] * dir[0] + m[1][2] * dir[1] + m[2][2] * dir[2],
    ];
    (local_o, local_d)
}

fn ray_triangle_intersect(
    origin: [f32; 3],
    dir: [f32; 3],
    v0: [f32; 3],
    v1: [f32; 3],
    v2: [f32; 3],
) -> Option<f32> {
    let e1 = [v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]];
    let e2 = [v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]];
    let h = [
        dir[1] * e2[2] - dir[2] * e2[1],
        dir[2] * e2[0] - dir[0] * e2[2],
        dir[0] * e2[1] - dir[1] * e2[0],
    ];
    let a = e1[0] * h[0] + e1[1] * h[1] + e1[2] * h[2];
    if a.abs() < 1e-8 {
        return None;
    }
    let f = 1.0 / a;
    let s = [origin[0] - v0[0], origin[1] - v0[1], origin[2] - v0[2]];
    let u = f * (s[0] * h[0] + s[1] * h[1] + s[2] * h[2]);
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = [
        s[1] * e1[2] - s[2] * e1[1],
        s[2] * e1[0] - s[0] * e1[2],
        s[0] * e1[1] - s[1] * e1[0],
    ];
    let v = f * (dir[0] * q[0] + dir[1] * q[1] + dir[2] * q[2]);
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = f * (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]);
    (t > 1e-5).then_some(t)
}

fn ray_aabb_intersect(origin: [f32; 3], dir: [f32; 3], aabb: Aabb) -> Option<f32> {
    let mut tmin = 0.0_f32;
    let mut tmax = f32::INFINITY;
    for k in 0..3 {
        let inv = if dir[k].abs() > 1e-8 { 1.0 / dir[k] } else { f32::INFINITY * dir[k].signum() };
        let mut t0 = (aabb[0][k] - origin[k]) * inv;
        let mut t1 = (aabb[1][k] - origin[k]) * inv;
        if t0 > t1 {
            std::mem::swap(&mut t0, &mut t1);
        }
        tmin = tmin.max(t0);
        tmax = tmax.min(t1);
        if tmax < tmin {
            return None;
        }
    }
    Some(tmin)
}

#[cfg(test)]
#[path = "tests/viewport.rs"]
mod tests;
