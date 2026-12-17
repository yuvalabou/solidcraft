//! Move Face: cylindrical bore/boss resizing (with threaded-insert pilot-hole presets)
//! and planar face normal offsetting on `TriMesh`.

use std::collections::{HashMap, HashSet, VecDeque};

use rapier3d::glamx::Vec3;

use crate::measure::{DetectedCylinder, detect_cylinder_at_triangle, fit_cylinder_to_patch};
use crate::model::TriMesh;
use crate::{NestCraftError, Result};

/// Standard SLS PA12 heat-set threaded insert pilot-hole entry.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InsertPilotPreset {
    pub id: &'static str,
    pub label: &'static str,
    pub pilot_diameter_mm: f32,
}

/// Built-in pilot-hole diameters (mm) matching `THREADED_INSERT_CATALOG`.
pub const INSERT_PILOT_PRESETS: &[InsertPilotPreset] = &[
    InsertPilotPreset { id: "m1.6", label: "M1.6 (Ø2.2 mm)", pilot_diameter_mm: 2.2 },
    InsertPilotPreset { id: "m2", label: "M2 (Ø3.2 mm)", pilot_diameter_mm: 3.2 },
    InsertPilotPreset { id: "m2.5", label: "M2.5 (Ø3.6 mm)", pilot_diameter_mm: 3.6 },
    InsertPilotPreset { id: "m3", label: "M3 (Ø4.0 mm)", pilot_diameter_mm: 4.0 },
    InsertPilotPreset { id: "m4", label: "M4 (Ø5.6 mm)", pilot_diameter_mm: 5.6 },
    InsertPilotPreset { id: "m5", label: "M5 (Ø6.4 mm)", pilot_diameter_mm: 6.4 },
    InsertPilotPreset { id: "m6", label: "M6 (Ø8.0 mm)", pilot_diameter_mm: 8.0 },
    InsertPilotPreset { id: "m8", label: "M8 (Ø10.0 mm)", pilot_diameter_mm: 10.0 },
    InsertPilotPreset { id: "unc_2_56", label: "#2-56 UNC (Ø3.2 mm)", pilot_diameter_mm: 3.2 },
    InsertPilotPreset { id: "unc_4_40", label: "#4-40 UNC (Ø4.0 mm)", pilot_diameter_mm: 4.0 },
    InsertPilotPreset { id: "unc_6_32", label: "#6-32 UNC (Ø4.8 mm)", pilot_diameter_mm: 4.8 },
    InsertPilotPreset { id: "unc_8_32", label: "#8-32 UNC (Ø5.6 mm)", pilot_diameter_mm: 5.6 },
    InsertPilotPreset { id: "unc_10_24", label: "#10-24/32 (Ø6.4 mm)", pilot_diameter_mm: 6.4 },
    InsertPilotPreset { id: "unc_1_4_20", label: "1/4\"-20 UNC (Ø8.0 mm)", pilot_diameter_mm: 8.0 },
    InsertPilotPreset { id: "unc_5_16_18", label: "5/16\"-18 UNC (Ø10.0 mm)", pilot_diameter_mm: 10.0 },
    InsertPilotPreset { id: "unc_3_8_16", label: "3/8\"-16 UNC (Ø11.5 mm)", pilot_diameter_mm: 11.5 },
];

/// A detected cylindrical bore or boss feature on a [`TriMesh`].
#[derive(Debug, Clone)]
pub struct CylinderFeature {
    pub center: [f32; 3],
    pub axis: [f32; 3],
    pub radius_mm: f32,
    /// `true` if normals point inward toward the axis (hole/bore); `false` if outward (boss/pin).
    pub is_bore: bool,
    pub tri_indices: Vec<usize>,
    pub vert_indices: Vec<u32>,
}

impl CylinderFeature {
    pub fn diameter_mm(&self) -> f32 {
        self.radius_mm * 2.0
    }
}

/// A detected planar face feature on a [`TriMesh`].
#[derive(Debug, Clone)]
pub struct PlanarFeature {
    pub normal: [f32; 3],
    pub center: [f32; 3],
    pub tri_indices: Vec<usize>,
    pub vert_indices: Vec<u32>,
}

/// How selected cylindrical bores/bosses are resized.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CylinderResizeMode {
    /// Set diameter to an exact value in millimetres (e.g. `4.0` for M3).
    TargetDiameterMm(f32),
    /// Add/subtract a radial offset in millimetres (positive expands radius, negative shrinks).
    RadialOffsetMm(f32),
}

/// Summary of a Move Face operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MoveFaceReport {
    pub features_modified: usize,
    pub vertices_moved: usize,
}

fn quant_key(p: [f32; 3]) -> [i64; 3] {
    [
        (f64::from(p[0]) * 1000.0).round() as i64,
        (f64::from(p[1]) * 1000.0).round() as i64,
        (f64::from(p[2]) * 1000.0).round() as i64,
    ]
}

fn build_welded_adjacency(mesh: &TriMesh) -> (Vec<u32>, HashMap<u32, Vec<usize>>, Vec<Vec<usize>>) {
    let mut key_to_id: HashMap<[i64; 3], u32> = HashMap::with_capacity(mesh.positions.len());
    let mut vert_to_weld: Vec<u32> = Vec::with_capacity(mesh.positions.len());
    let mut weld_to_tris: HashMap<u32, Vec<usize>> = HashMap::with_capacity(mesh.positions.len());
    let mut edge_to_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(mesh.indices.len() * 2);

    for &p in &mesh.positions {
        let k = quant_key(p);
        let next = key_to_id.len() as u32;
        let id = *key_to_id.entry(k).or_insert(next);
        vert_to_weld.push(id);
    }

    for (ti, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
        let (Some(&w0), Some(&w1), Some(&w2)) = (
            vert_to_weld.get(i0 as usize),
            vert_to_weld.get(i1 as usize),
            vert_to_weld.get(i2 as usize),
        ) else {
            continue;
        };
        weld_to_tris.entry(w0).or_default().push(ti);
        weld_to_tris.entry(w1).or_default().push(ti);
        weld_to_tris.entry(w2).or_default().push(ti);
        for (a, b) in [(w0, w1), (w1, w2), (w2, w0)] {
            if a == b {
                continue;
            }
            let key = if a < b { (a, b) } else { (b, a) };
            edge_to_tris.entry(key).or_default().push(ti);
        }
    }

    let mut tri_neighbors = vec![Vec::new(); mesh.indices.len()];
    for tris in edge_to_tris.values() {
        if tris.len() < 2 {
            continue;
        }
        for &t1 in tris {
            for &t2 in tris {
                if t1 != t2 && !tri_neighbors[t1].contains(&t2) {
                    tri_neighbors[t1].push(t2);
                }
            }
        }
    }

    (vert_to_weld, weld_to_tris, tri_neighbors)
}

/// Detect a cylindrical bore/boss at `hit_tri` (or its adjacent rim) and collect all wall
/// triangles and vertices belonging to that cylinder.
pub fn detect_cylinder_feature_at(
    mesh: &TriMesh,
    hit_tri: usize,
    local_hit: [f32; 3],
) -> Option<CylinderFeature> {
    let det = detect_cylinder_at_triangle(mesh, hit_tri, local_hit)?;
    collect_cylinder_feature(mesh, &det, Some(hit_tri))
}

fn collect_cylinder_feature(
    mesh: &TriMesh,
    det: &DetectedCylinder,
    seed_hint: Option<usize>,
) -> Option<CylinderFeature> {
    let axis = Vec3::from_array(det.axis).normalize_or_zero();
    if axis.length_squared() < 0.5 || det.radius_mm <= 1e-4 {
        return None;
    }
    let center = Vec3::from_array(det.center);
    let radial_tol = (det.radius_mm * 0.12).clamp(0.08, 0.6);

    let is_wall_tri = |ti: usize| -> bool {
        let Some(&[i0, i1, i2]) = mesh.indices.get(ti) else {
            return false;
        };
        let n = Vec3::from_array(mesh.tri_normals.get(ti).copied().unwrap_or([0.0; 3]))
            .normalize_or_zero();
        if n.dot(axis).abs() > 0.35 {
            return false;
        }
        for vi in [i0, i1, i2] {
            let Some(&p) = mesh.positions.get(vi as usize) else {
                return false;
            };
            let v = Vec3::from_array(p) - center;
            let perp = v - axis * v.dot(axis);
            if (perp.length() - det.radius_mm).abs() > radial_tol {
                return false;
            }
        }
        true
    };

    let (_, _, tri_neighbors) = build_welded_adjacency(mesh);

    // Find a starting wall triangle: either `seed_hint` itself or the closest wall triangle.
    let start_tri = if let Some(st) = seed_hint
        && is_wall_tri(st)
    {
        st
    } else {
        (0..mesh.indices.len())
            .filter(|&ti| is_wall_tri(ti))
            .min_by(|&a, &b| {
                let ca = tri_centroid(mesh, a);
                let cb = tri_centroid(mesh, b);
                let da = (ca - center).length_squared();
                let db = (cb - center).length_squared();
                da.total_cmp(&db)
            })?
    };

    // Flood-fill connected wall triangles around the cylinder.
    let mut visited = HashSet::new();
    let mut queue = VecDeque::new();
    visited.insert(start_tri);
    queue.push_back(start_tri);

    while let Some(curr) = queue.pop_front() {
        for &nb in &tri_neighbors[curr] {
            if !visited.contains(&nb) && is_wall_tri(nb) {
                visited.insert(nb);
                queue.push_back(nb);
            }
        }
    }

    if visited.is_empty() {
        return None;
    }

    let mut tri_indices: Vec<usize> = visited.into_iter().collect();
    tri_indices.sort_unstable();

    let mut vert_set = HashSet::new();
    let mut radial_dot_sum = 0.0_f32;
    for &ti in &tri_indices {
        let [i0, i1, i2] = mesh.indices[ti];
        vert_set.insert(i0);
        vert_set.insert(i1);
        vert_set.insert(i2);
        let c = tri_centroid(mesh, ti) - center;
        let perp = c - axis * c.dot(axis);
        let n = Vec3::from_array(mesh.tri_normals.get(ti).copied().unwrap_or([0.0; 3]));
        radial_dot_sum += n.dot(perp);
    }

    let mut vert_indices: Vec<u32> = vert_set.into_iter().collect();
    vert_indices.sort_unstable();

    Some(CylinderFeature {
        center: det.center,
        axis: axis.to_array(),
        radius_mm: det.radius_mm,
        is_bore: radial_dot_sum < 0.0,
        tri_indices,
        vert_indices,
    })
}

/// Find all cylindrical bores or bosses in `mesh` whose diameter matches `template` within `tol_mm`.
///
/// Runs in `O(N)` time by building welded adjacency once and partitioning smooth patches once.
pub fn find_matching_cylinders(
    mesh: &TriMesh,
    template: &CylinderFeature,
    tol_mm: f32,
) -> Vec<CylinderFeature> {
    let n_tris = mesh.indices.len();
    if n_tris == 0 {
        return Vec::new();
    }

    let (welded_ids, _, tri_neighbors) = build_welded_adjacency(mesh);
    let mut visited = vec![false; n_tris];
    for &t in &template.tri_indices {
        if let Some(slot) = visited.get_mut(t) {
            *slot = true;
        }
    }

    let cos_thresh = 32.0_f32.to_radians().cos();
    let target_diam = template.diameter_mm();
    let mut out = Vec::new();

    for start_ti in 0..n_tris {
        if visited[start_ti] {
            continue;
        }
        let seed_n = Vec3::from_array(mesh.tri_normals.get(start_ti).copied().unwrap_or([0.0; 3]))
            .normalize_or_zero();
        if seed_n.length_squared() < 0.5 {
            visited[start_ti] = true;
            continue;
        }

        // Flood-fill smooth patch once; every triangle is visited at most once.
        let mut patch_tris = Vec::new();
        let mut queue = VecDeque::new();
        visited[start_ti] = true;
        queue.push_back(start_ti);
        let mut min_dot = 1.0_f32;

        while let Some(curr) = queue.pop_front() {
            patch_tris.push(curr);
            let nc = Vec3::from_array(mesh.tri_normals.get(curr).copied().unwrap_or([0.0; 3]))
                .normalize_or_zero();
            for &nb in &tri_neighbors[curr] {
                if visited[nb] {
                    continue;
                }
                let nn = Vec3::from_array(mesh.tri_normals.get(nb).copied().unwrap_or([0.0; 3]))
                    .normalize_or_zero();
                if nn.dot(nc) >= cos_thresh {
                    visited[nb] = true;
                    min_dot = min_dot.min(nn.dot(seed_n));
                    queue.push_back(nb);
                }
            }
        }

        // Skip flat faces and tiny fragments before fitting.
        if patch_tris.len() < 4 || min_dot > 0.995 {
            continue;
        }

        let Some(det) = fit_cylinder_to_patch(mesh, &welded_ids, &patch_tris, seed_n) else {
            continue;
        };
        if (det.radius_mm * 2.0 - target_diam).abs() > tol_mm {
            continue;
        }

        let axis = Vec3::from_array(det.axis).normalize_or_zero();
        let center = Vec3::from_array(det.center);
        let mut vert_set = HashSet::new();
        let mut radial_dot_sum = 0.0_f32;
        for &ti in &patch_tris {
            let [i0, i1, i2] = mesh.indices[ti];
            vert_set.insert(i0);
            vert_set.insert(i1);
            vert_set.insert(i2);
            let c = tri_centroid(mesh, ti) - center;
            let perp = c - axis * c.dot(axis);
            let n = Vec3::from_array(mesh.tri_normals.get(ti).copied().unwrap_or([0.0; 3]));
            radial_dot_sum += n.dot(perp);
        }
        let is_bore = radial_dot_sum < 0.0;
        if is_bore != template.is_bore {
            continue;
        }

        patch_tris.sort_unstable();
        let mut vert_indices: Vec<u32> = vert_set.into_iter().collect();
        vert_indices.sort_unstable();

        out.push(CylinderFeature {
            center: det.center,
            axis: axis.to_array(),
            radius_mm: det.radius_mm,
            is_bore,
            tri_indices: patch_tris,
            vert_indices,
        });
    }

    out
}

/// Detect a connected planar face starting at `hit_tri`.
pub fn detect_planar_face_at(mesh: &TriMesh, hit_tri: usize) -> Option<PlanarFeature> {
    if hit_tri >= mesh.indices.len() {
        return None;
    }
    let seed_n = Vec3::from_array(*mesh.tri_normals.get(hit_tri)?).normalize_or_zero();
    if seed_n.length_squared() < 0.5 {
        return None;
    }
    let seed_c = tri_centroid(mesh, hit_tri);
    let seed_d = seed_n.dot(seed_c);
    let cos_thresh = 10.0_f32.to_radians().cos();
    let (_, _, tri_neighbors) = build_welded_adjacency(mesh);

    let mut visited = HashSet::new();
    let mut queue = VecDeque::new();
    visited.insert(hit_tri);
    queue.push_back(hit_tri);

    while let Some(curr) = queue.pop_front() {
        for &nb in &tri_neighbors[curr] {
            if visited.contains(&nb) {
                continue;
            }
            let nn = Vec3::from_array(mesh.tri_normals.get(nb).copied().unwrap_or([0.0; 3]))
                .normalize_or_zero();
            if nn.dot(seed_n) < cos_thresh {
                continue;
            }
            let nc = tri_centroid(mesh, nb);
            if (seed_n.dot(nc) - seed_d).abs() <= 0.05 {
                visited.insert(nb);
                queue.push_back(nb);
            }
        }
    }

    let mut tri_indices: Vec<usize> = visited.into_iter().collect();
    tri_indices.sort_unstable();

    let mut vert_set = HashSet::new();
    let mut sum_c = Vec3::ZERO;
    for &ti in &tri_indices {
        let [i0, i1, i2] = mesh.indices[ti];
        vert_set.insert(i0);
        vert_set.insert(i1);
        vert_set.insert(i2);
        sum_c += tri_centroid(mesh, ti);
    }
    let center = (sum_c / tri_indices.len().max(1) as f32).to_array();
    let mut vert_indices: Vec<u32> = vert_set.into_iter().collect();
    vert_indices.sort_unstable();

    Some(PlanarFeature {
        normal: seed_n.to_array(),
        center,
        tri_indices,
        vert_indices,
    })
}

/// Resize one or more cylindrical bores/bosses in `mesh`.
pub fn apply_move_cylinders(
    mesh: &TriMesh,
    features: &[CylinderFeature],
    mode: CylinderResizeMode,
) -> Result<(TriMesh, MoveFaceReport)> {
    if mesh.indices.is_empty() {
        return Err(NestCraftError::InvalidInput("cannot edit an empty mesh".to_owned()));
    }
    if features.is_empty() {
        return Err(NestCraftError::InvalidInput("no cylindrical features selected".to_owned()));
    }

    let mut positions = mesh.positions.clone();
    let mut weld_groups: HashMap<[i64; 3], Vec<usize>> = HashMap::with_capacity(positions.len());
    for (vi, &p) in positions.iter().enumerate() {
        weld_groups.entry(quant_key(p)).or_default().push(vi);
    }

    let mut moved_verts: HashSet<usize> = HashSet::new();

    for feat in features {
        let target_r = match mode {
            CylinderResizeMode::TargetDiameterMm(d) => {
                if !d.is_finite() || d <= 0.1 {
                    return Err(NestCraftError::InvalidInput(format!(
                        "invalid target diameter {d} mm"
                    )));
                }
                d * 0.5
            }
            CylinderResizeMode::RadialOffsetMm(delta) => {
                if !delta.is_finite() {
                    return Err(NestCraftError::InvalidInput("non-finite radial offset".to_owned()));
                }
                let r = feat.radius_mm + delta;
                if r <= 0.05 {
                    return Err(NestCraftError::InvalidInput(format!(
                        "radial offset {delta:.2} mm collapses bore/boss below 0.10 mm diameter"
                    )));
                }
                r
            }
        };

        let center = Vec3::from_array(feat.center);
        let axis = Vec3::from_array(feat.axis).normalize_or_zero();
        if axis.length_squared() < 0.5 {
            continue;
        }

        // Expand vertex set to all coincident vertices so unwelded STLs stay watertight.
        let mut group_keys = HashSet::new();
        for &vi in &feat.vert_indices {
            if let Some(&p) = mesh.positions.get(vi as usize) {
                group_keys.insert(quant_key(p));
            }
        }
        for key in group_keys {
            if let Some(indices) = weld_groups.get(&key) {
                for &vi in indices {
                    if !moved_verts.insert(vi) {
                        continue;
                    }
                    let p = Vec3::from_array(positions[vi]);
                    let v = p - center;
                    let axial = axis * v.dot(axis);
                    let radial = v - axial;
                    let r_dir = radial.normalize_or_zero();
                    if r_dir.length_squared() > 0.5 {
                        let new_p = center + axial + r_dir * target_r;
                        positions[vi] = new_p.to_array();
                    }
                }
            }
        }
    }

    let updated = TriMesh::from_indexed(positions, mesh.indices.clone())?;
    Ok((
        updated,
        MoveFaceReport {
            features_modified: features.len(),
            vertices_moved: moved_verts.len(),
        },
    ))
}

/// Offset a planar face along its unit normal by `offset_mm`.
pub fn apply_move_planar_face(
    mesh: &TriMesh,
    face: &PlanarFeature,
    offset_mm: f32,
) -> Result<(TriMesh, MoveFaceReport)> {
    if mesh.indices.is_empty() {
        return Err(NestCraftError::InvalidInput("cannot edit an empty mesh".to_owned()));
    }
    if !offset_mm.is_finite() || offset_mm.abs() < 1e-5 {
        return Err(NestCraftError::InvalidInput(
            "planar offset must be a non-zero finite distance".to_owned(),
        ));
    }

    let mut positions = mesh.positions.clone();
    let mut weld_groups: HashMap<[i64; 3], Vec<usize>> = HashMap::with_capacity(positions.len());
    for (vi, &p) in positions.iter().enumerate() {
        weld_groups.entry(quant_key(p)).or_default().push(vi);
    }

    let n = Vec3::from_array(face.normal).normalize_or_zero();
    let delta = n * offset_mm;

    let mut group_keys = HashSet::new();
    for &vi in &face.vert_indices {
        if let Some(&p) = mesh.positions.get(vi as usize) {
            group_keys.insert(quant_key(p));
        }
    }

    let mut moved = HashSet::new();
    for key in group_keys {
        if let Some(indices) = weld_groups.get(&key) {
            for &vi in indices {
                if moved.insert(vi) {
                    let p = Vec3::from_array(positions[vi]) + delta;
                    positions[vi] = p.to_array();
                }
            }
        }
    }

    let updated = TriMesh::from_indexed(positions, mesh.indices.clone())?;
    Ok((
        updated,
        MoveFaceReport {
            features_modified: 1,
            vertices_moved: moved.len(),
        },
    ))
}

fn tri_centroid(mesh: &TriMesh, ti: usize) -> Vec3 {
    let [i0, i1, i2] = mesh.indices[ti];
    let a = Vec3::from_array(mesh.positions.get(i0 as usize).copied().unwrap_or([0.0; 3]));
    let b = Vec3::from_array(mesh.positions.get(i1 as usize).copied().unwrap_or([0.0; 3]));
    let c = Vec3::from_array(mesh.positions.get(i2 as usize).copied().unwrap_or([0.0; 3]));
    (a + b + c) / 3.0
}

#[cfg(test)]
#[path = "tests/move_face.rs"]
mod tests;
