//! Interactive mesh editing: feature/mark selection, triangle deletion, and hole healing.

use std::collections::{HashMap, HashSet, VecDeque};

use crate::manifold::{analyze_mesh, compact_mesh, fill_holes_with_limit, weld_vertices};
use crate::model::{TriMesh, compute_face_normal, triangle_area};
use crate::{NestCraftError, Result};

/// Precomputed triangle-adjacency and geometric metadata for fast interactive selection.
#[derive(Debug, Clone)]
pub struct MeshAdjacency {
    /// Edge-adjacent neighbor triangle indices for each triangle.
    pub neighbors: Vec<Vec<usize>>,
    /// Unit face normal for each triangle.
    pub tri_normals: Vec<[f32; 3]>,
    /// Surface area (mm²) for each triangle.
    pub tri_areas: Vec<f64>,
    /// Centroid (mm) for each triangle.
    pub tri_centroids: Vec<[f32; 3]>,
}

/// Build deduplicated per-triangle neighbor lists from an undirected edge-to-triangles map.
pub(crate) fn build_tri_neighbors(
    n_tris: usize,
    edge_map: HashMap<(u32, u32), Vec<usize>>,
) -> Vec<Vec<usize>> {
    let mut neighbors = vec![Vec::new(); n_tris];
    for tris in edge_map.values() {
        if tris.len() < 2 {
            continue;
        }
        for &t1 in tris {
            for &t2 in tris {
                if t1 != t2 {
                    neighbors[t1].push(t2);
                }
            }
        }
    }
    for nbs in &mut neighbors {
        if nbs.len() > 1 {
            nbs.sort_unstable();
            nbs.dedup();
        }
    }
    neighbors
}

impl MeshAdjacency {
    /// Build triangle adjacency and per-triangle geometric caches for `mesh`.
    pub fn build(mesh: &TriMesh) -> Self {
        let n_tris = mesh.indices.len();
        let mut edge_map: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(n_tris * 3 / 2);
        let mut tri_normals = Vec::with_capacity(n_tris);
        let mut tri_areas = Vec::with_capacity(n_tris);
        let mut tri_centroids = Vec::with_capacity(n_tris);

        for (ti, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
            let a = mesh.positions.get(i0 as usize).copied().unwrap_or([0.0; 3]);
            let b = mesh.positions.get(i1 as usize).copied().unwrap_or([0.0; 3]);
            let c = mesh.positions.get(i2 as usize).copied().unwrap_or([0.0; 3]);
            let n = mesh
                .tri_normals
                .get(ti)
                .copied()
                .unwrap_or_else(|| compute_face_normal(a, b, c));
            tri_normals.push(n);
            tri_areas.push(triangle_area(a, b, c));
            tri_centroids.push([
                (a[0] + b[0] + c[0]) / 3.0,
                (a[1] + b[1] + c[1]) / 3.0,
                (a[2] + b[2] + c[2]) / 3.0,
            ]);

            for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
                if u == v {
                    continue;
                }
                let key = if u < v { (u, v) } else { (v, u) };
                edge_map.entry(key).or_default().push(ti);
            }
        }

        let neighbors = build_tri_neighbors(n_tris, edge_map);

        Self {
            neighbors,
            tri_normals,
            tri_areas,
            tri_centroids,
        }
    }
}

/// Options controlling [`delete_and_heal`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HealOptions {
    /// Remove small disconnected triangle islands left inside deleted loops (e.g. `O`, `A`, `B`, `8`).
    pub remove_enclosed_islands: bool,
    /// Maximum triangle count for an island to be automatically removed.
    pub max_island_tris: usize,
    /// Maximum boundary loop vertex count attempted during hole triangulation.
    pub max_hole_verts: usize,
}

impl Default for HealOptions {
    fn default() -> Self {
        Self {
            remove_enclosed_islands: true,
            max_island_tris: 256,
            max_hole_verts: 4096,
        }
    }
}

/// Summary of a [`delete_and_heal`] operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EditMeshReport {
    /// Number of user-selected triangles removed.
    pub removed_tris: usize,
    /// Number of enclosed orphan island triangles removed.
    pub removed_island_tris: usize,
    /// Number of triangles added to heal the resulting holes.
    pub added_tris: usize,
    /// Remaining boundary edges after healing (`0` means watertight).
    pub remaining_boundary_edges: usize,
    /// Whether the healed mesh is a closed watertight manifold.
    pub is_watertight: bool,
}

/// Flood-fill triangles from `seed_tri` across edges whose dihedral angle is `<= max_angle_deg`.
pub fn select_by_crease_flood(
    adj: &MeshAdjacency,
    seed_tri: usize,
    max_angle_deg: f32,
) -> HashSet<usize> {
    let mut selected = HashSet::new();
    if seed_tri >= adj.neighbors.len() {
        return selected;
    }
    let cos_thresh = max_angle_deg.clamp(0.0, 180.0).to_radians().cos();
    let mut queue = VecDeque::new();
    selected.insert(seed_tri);
    queue.push_back(seed_tri);

    while let Some(curr) = queue.pop_front() {
        let nc = adj.tri_normals[curr];
        for &nb in &adj.neighbors[curr] {
            if selected.contains(&nb) {
                continue;
            }
            let nn = adj.tri_normals[nb];
            let dot = nc[0] * nn[0] + nc[1] * nn[1] + nc[2] * nn[2];
            if dot >= cos_thresh {
                selected.insert(nb);
                queue.push_back(nb);
            }
        }
    }
    selected
}

/// Select an embossed/debossed relief feature (e.g. a customer letter or mark) starting at
/// `seed_tri`, flooding across sharp letter-wall edges while stopping at large surrounding
/// base faces.
pub fn select_relief_feature(
    adj: &MeshAdjacency,
    seed_tri: usize,
    crease_angle_deg: f32,
) -> HashSet<usize> {
    let n_tris = adj.neighbors.len();
    if seed_tri >= n_tris {
        return HashSet::new();
    }

    // Partition mesh into smooth patches using `crease_angle_deg`.
    let cos_thresh = crease_angle_deg.clamp(1.0, 60.0).to_radians().cos();
    let mut tri_to_patch = vec![usize::MAX; n_tris];
    let mut patch_tris: Vec<Vec<usize>> = Vec::new();
    let mut patch_area: Vec<f64> = Vec::new();

    for start in 0..n_tris {
        if tri_to_patch[start] != usize::MAX {
            continue;
        }
        let pid = patch_tris.len();
        let mut tris = Vec::new();
        let mut area = 0.0_f64;
        let mut queue = VecDeque::new();
        tri_to_patch[start] = pid;
        queue.push_back(start);

        while let Some(curr) = queue.pop_front() {
            tris.push(curr);
            area += adj.tri_areas[curr];
            let nc = adj.tri_normals[curr];
            for &nb in &adj.neighbors[curr] {
                if tri_to_patch[nb] != usize::MAX {
                    continue;
                }
                let nn = adj.tri_normals[nb];
                let dot = nc[0] * nn[0] + nc[1] * nn[1] + nc[2] * nn[2];
                if dot >= cos_thresh {
                    tri_to_patch[nb] = pid;
                    queue.push_back(nb);
                }
            }
        }
        patch_tris.push(tris);
        patch_area.push(area);
    }

    let seed_patch = tri_to_patch[seed_tri];
    let seed_area = patch_area[seed_patch].max(1e-6);

    // Build patch adjacency graph.
    let n_patches = patch_tris.len();
    let mut patch_adj: Vec<HashSet<usize>> = vec![HashSet::new(); n_patches];
    for (t, nbs) in adj.neighbors.iter().enumerate() {
        let pt = tri_to_patch[t];
        for &nb in nbs {
            let pnb = tri_to_patch[nb];
            if pt != pnb {
                patch_adj[pt].insert(pnb);
            }
        }
    }

    // Find the largest patch within 2 hops of `seed_patch` as a likely base-face barrier,
    // and treat any patch significantly larger than the seed patch as a base barrier.
    let mut max_nearby_area = seed_area;
    for &p1 in &patch_adj[seed_patch] {
        max_nearby_area = max_nearby_area.max(patch_area[p1]);
        for &p2 in &patch_adj[p1] {
            max_nearby_area = max_nearby_area.max(patch_area[p2]);
        }
    }

    let barrier_thresh = (seed_area * 2.5).max(max_nearby_area * 0.45);
    let max_selected_tris = (n_tris / 2).max(1);

    let mut visited_patches = HashSet::new();
    let mut queue = VecDeque::new();
    visited_patches.insert(seed_patch);
    queue.push_back(seed_patch);

    let mut selected = HashSet::new();
    for &t in &patch_tris[seed_patch] {
        selected.insert(t);
    }

    while let Some(curr_p) = queue.pop_front() {
        for &nb_p in &patch_adj[curr_p] {
            if visited_patches.contains(&nb_p) {
                continue;
            }
            if patch_area[nb_p] > barrier_thresh {
                continue;
            }
            if selected.len() + patch_tris[nb_p].len() > max_selected_tris {
                continue;
            }
            visited_patches.insert(nb_p);
            for &t in &patch_tris[nb_p] {
                selected.insert(t);
            }
            queue.push_back(nb_p);
        }
    }

    selected
}

/// Click a surrounding planar face (`face_seed_tri`) to select all embossed/debossed marks
/// attached to inner boundary holes of that face.
pub fn select_marks_on_face(
    mesh: &TriMesh,
    adj: &MeshAdjacency,
    face_seed_tri: usize,
    coplanar_tol_mm: f32,
    angle_deg: f32,
) -> HashSet<usize> {
    let n_tris = mesh.indices.len();
    if face_seed_tri >= n_tris {
        return HashSet::new();
    }

    let seed_n = adj.tri_normals[face_seed_tri];
    let seed_c = adj.tri_centroids[face_seed_tri];
    let seed_d = seed_n[0] * seed_c[0] + seed_n[1] * seed_c[1] + seed_n[2] * seed_c[2];
    let cos_thresh = angle_deg.clamp(0.5, 45.0).to_radians().cos();

    // 1. Flood-fill the coplanar base face from `face_seed_tri`.
    let mut base_face = HashSet::new();
    let mut queue = VecDeque::new();
    base_face.insert(face_seed_tri);
    queue.push_back(face_seed_tri);

    while let Some(curr) = queue.pop_front() {
        for &nb in &adj.neighbors[curr] {
            if base_face.contains(&nb) {
                continue;
            }
            let nn = adj.tri_normals[nb];
            let dot = seed_n[0] * nn[0] + seed_n[1] * nn[1] + seed_n[2] * nn[2];
            if dot < cos_thresh {
                continue;
            }
            let nc = adj.tri_centroids[nb];
            let d = seed_n[0] * nc[0] + seed_n[1] * nc[1] + seed_n[2] * nc[2];
            if (d - seed_d).abs() <= coplanar_tol_mm {
                base_face.insert(nb);
                queue.push_back(nb);
            }
        }
    }

    // 2. Collect boundary directed edges of `base_face` along with the adjacent non-base triangle.
    let mut boundary_tris: HashMap<(u32, u32), usize> = HashMap::new();
    let mut next_vert: HashMap<u32, Vec<u32>> = HashMap::new();

    for &ti in &base_face {
        let [i0, i1, i2] = mesh.indices[ti];
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            let key = if a < b { (a, b) } else { (b, a) };
            let mut has_base_nb = false;
            let mut non_base_nb = None;
            for &nb in &adj.neighbors[ti] {
                let nb_idx = mesh.indices[nb];
                let shares_edge = [(nb_idx[0], nb_idx[1]), (nb_idx[1], nb_idx[2]), (nb_idx[2], nb_idx[0])]
                    .iter()
                    .any(|&(u, v)| (if u < v { (u, v) } else { (v, u) }) == key);
                if shares_edge {
                    if base_face.contains(&nb) {
                        has_base_nb = true;
                    } else {
                        non_base_nb = Some(nb);
                    }
                }
            }
            if !has_base_nb {
                next_vert.entry(a).or_default().push(b);
                if let Some(nb) = non_base_nb {
                    boundary_tris.insert((a, b), nb);
                }
            }
        }
    }

    // 3. Trace boundary loops of `base_face` and measure each loop's 3D bounding-box diagonal.
    let mut used_edges: HashSet<(u32, u32)> = HashSet::new();
    let mut loops: Vec<Vec<(u32, u32)>> = Vec::new();
    for (&start_v, nexts) in &next_vert {
        for &first_to in nexts {
            if used_edges.contains(&(start_v, first_to)) {
                continue;
            }
            let mut loop_edges = Vec::new();
            let mut curr_from = start_v;
            let mut curr_to = first_to;
            for _ in 0..=boundary_tris.len() + next_vert.len() {
                if !used_edges.insert((curr_from, curr_to)) {
                    break;
                }
                loop_edges.push((curr_from, curr_to));
                if curr_to == start_v {
                    break;
                }
                let Some(cands) = next_vert.get(&curr_to) else {
                    break;
                };
                let Some(&nxt) = cands.iter().find(|&&v| !used_edges.contains(&(curr_to, v))) else {
                    break;
                };
                curr_from = curr_to;
                curr_to = nxt;
            }
            if loop_edges.len() >= 3 {
                loops.push(loop_edges);
            }
        }
    }

    if loops.len() <= 1 {
        return HashSet::new();
    }

    let loop_diag_sq = |edges: &[(u32, u32)]| -> f32 {
        let mut min_p = [f32::INFINITY; 3];
        let mut max_p = [f32::NEG_INFINITY; 3];
        for &(a, _) in edges {
            if let Some(&p) = mesh.positions.get(a as usize) {
                for k in 0..3 {
                    min_p[k] = min_p[k].min(p[k]);
                    max_p[k] = max_p[k].max(p[k]);
                }
            }
        }
        let dx = max_p[0] - min_p[0];
        let dy = max_p[1] - min_p[1];
        let dz = max_p[2] - min_p[2];
        dx * dx + dy * dy + dz * dz
    };

    // Largest loop is the outer perimeter of the face; smaller loops are inner mark holes.
    let mut outer_idx = 0_usize;
    let mut max_diag = -1.0_f32;
    for (idx, lp) in loops.iter().enumerate() {
        let d = loop_diag_sq(lp);
        if d > max_diag {
            max_diag = d;
            outer_idx = idx;
        }
    }

    // 4. Flood from inner loops without crossing `base_face`.
    let max_mark_tris = (n_tris / 2).max(1);
    let mut selected = HashSet::new();
    let mut mark_queue = VecDeque::new();

    for (idx, lp) in loops.iter().enumerate() {
        if idx == outer_idx {
            continue;
        }
        for &edge in lp {
            if let Some(&nb) = boundary_tris.get(&edge)
                && !base_face.contains(&nb)
                && selected.insert(nb)
            {
                mark_queue.push_back(nb);
            }
        }
    }

    while let Some(curr) = mark_queue.pop_front() {
        if selected.len() >= max_mark_tris {
            break;
        }
        for &nb in &adj.neighbors[curr] {
            if base_face.contains(&nb) || selected.contains(&nb) {
                continue;
            }
            if selected.len() >= max_mark_tris {
                break;
            }
            selected.insert(nb);
            mark_queue.push_back(nb);
        }
    }

    selected
}

/// Expand `selected` by one triangle ring along shared edges.
pub fn expand_selection_ring(adj: &MeshAdjacency, selected: &mut HashSet<usize>) {
    let current: Vec<usize> = selected.iter().copied().collect();
    for ti in current {
        if let Some(nbs) = adj.neighbors.get(ti) {
            for &nb in nbs {
                selected.insert(nb);
            }
        }
    }
}

/// Shrink `selected` by one triangle ring (removing boundary triangles of the selection).
pub fn shrink_selection_ring(adj: &MeshAdjacency, selected: &mut HashSet<usize>) {
    let to_remove: Vec<usize> = selected
        .iter()
        .copied()
        .filter(|&ti| {
            adj.neighbors
                .get(ti)
                .is_some_and(|nbs| nbs.iter().any(|nb| !selected.contains(nb)))
        })
        .collect();
    for ti in to_remove {
        selected.remove(&ti);
    }
}

/// Delete `selected_tris` from `mesh`, optionally prune enclosed orphan islands, and heal
/// the resulting boundary loops into a watertight manifold mesh.
pub fn delete_and_heal(
    mesh: &TriMesh,
    selected_tris: &HashSet<usize>,
    opts: &HealOptions,
) -> Result<(TriMesh, EditMeshReport)> {
    if mesh.indices.is_empty() {
        return Err(NestCraftError::InvalidInput(
            "cannot edit an empty mesh".to_owned(),
        ));
    }
    if selected_tris.is_empty() {
        return Err(NestCraftError::InvalidInput(
            "no triangles selected for deletion".to_owned(),
        ));
    }

    let mut deleted_tris = Vec::new();
    let mut kept_indices = Vec::with_capacity(mesh.indices.len());

    for (ti, &tri) in mesh.indices.iter().enumerate() {
        if selected_tris.contains(&ti) {
            deleted_tris.push(tri);
        } else {
            kept_indices.push(tri);
        }
    }
    let removed_tris = deleted_tris.len();

    if removed_tris == 0 {
        return Err(NestCraftError::InvalidInput(
            "selected triangle indices are out of range".to_owned(),
        ));
    }
    if kept_indices.is_empty() {
        return Err(NestCraftError::InvalidInput(
            "cannot delete every triangle in the mesh".to_owned(),
        ));
    }

    let mut removed_island_tris = 0_usize;
    if opts.remove_enclosed_islands && opts.max_island_tris > 0 {
        let cluster_boxes = deleted_cluster_boxes(&mesh.positions, &deleted_tris);
        kept_indices = prune_enclosed_islands(
            &mesh.positions,
            kept_indices,
            &cluster_boxes,
            opts.max_island_tris,
            &mut removed_island_tris,
        );
    }

    let (comp_pos, comp_idx) = compact_mesh(&mesh.positions, &kept_indices);
    let (mut welded_pos, mut welded_idx, _) = weld_vertices(&comp_pos, &comp_idx);
    let added_tris = fill_holes_with_limit(&mut welded_pos, &mut welded_idx, opts.max_hole_verts);
    let (final_pos, final_idx) = compact_mesh(&welded_pos, &welded_idx);
    let healed = TriMesh::from_indexed(final_pos, final_idx)?;
    let rep = analyze_mesh(&healed);

    Ok((
        healed,
        EditMeshReport {
            removed_tris,
            removed_island_tris,
            added_tris,
            remaining_boundary_edges: rep.boundary_edge_count,
            is_watertight: rep.is_watertight_manifold(),
        },
    ))
}

fn uf_find(parent: &mut [usize], mut x: usize) -> usize {
    while parent[x] != x {
        parent[x] = parent[parent[x]];
        x = parent[x];
    }
    x
}

fn uf_union(parent: &mut [usize], a: usize, b: usize) {
    let ra = uf_find(parent, a);
    let rb = uf_find(parent, b);
    if ra != rb {
        parent[rb] = ra;
    }
}

/// Group deleted triangles into edge-connected clusters and return one AABB per cluster.
/// Checking islands against individual clusters prevents deleting unrelated small shells
/// that merely sit between two separately selected marks.
fn deleted_cluster_boxes(
    positions: &[[f32; 3]],
    deleted: &[[u32; 3]],
) -> Vec<([f32; 3], [f32; 3])> {
    let n = deleted.len();
    let mut edge_first: HashMap<(u32, u32), usize> = HashMap::with_capacity(n * 3 / 2);
    let mut parent: Vec<usize> = (0..n).collect();
    for (ti, &[i0, i1, i2]) in deleted.iter().enumerate() {
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            if a == b {
                continue;
            }
            let key = if a < b { (a, b) } else { (b, a) };
            if let Some(&other) = edge_first.get(&key) {
                uf_union(&mut parent, ti, other);
            } else {
                edge_first.insert(key, ti);
            }
        }
    }
    let mut boxes: HashMap<usize, ([f32; 3], [f32; 3])> = HashMap::new();
    for (ti, &tri) in deleted.iter().enumerate() {
        let r = uf_find(&mut parent, ti);
        let entry = boxes
            .entry(r)
            .or_insert(([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]));
        for vi in tri {
            if let Some(&p) = positions.get(vi as usize) {
                for k in 0..3 {
                    entry.0[k] = entry.0[k].min(p[k]);
                    entry.1[k] = entry.1[k].max(p[k]);
                }
            }
        }
    }
    boxes.into_values().collect()
}

fn prune_enclosed_islands(
    positions: &[[f32; 3]],
    indices: Vec<[u32; 3]>,
    cluster_boxes: &[([f32; 3], [f32; 3])],
    max_island_tris: usize,
    removed_count: &mut usize,
) -> Vec<[u32; 3]> {
    let n = indices.len();
    let mut edge_first: HashMap<(u32, u32), usize> = HashMap::with_capacity(n * 3 / 2);
    let mut parent: Vec<usize> = (0..n).collect();

    for (ti, &[i0, i1, i2]) in indices.iter().enumerate() {
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            if a == b {
                continue;
            }
            let key = if a < b { (a, b) } else { (b, a) };
            if let Some(&other) = edge_first.get(&key) {
                uf_union(&mut parent, ti, other);
            } else {
                edge_first.insert(key, ti);
            }
        }
    }

    let mut comp_tris: HashMap<usize, Vec<usize>> = HashMap::new();
    for ti in 0..n {
        let r = uf_find(&mut parent, ti);
        comp_tris.entry(r).or_default().push(ti);
    }
    if comp_tris.len() <= 1 {
        return indices;
    }

    let largest_root = comp_tris
        .iter()
        .max_by_key(|(_, v)| v.len())
        .map(|(&r, _)| r)
        .unwrap_or(0);

    let pad = 1.0_f32;
    let mut drop_roots = HashSet::new();
    for (&r, tris) in &comp_tris {
        if r == largest_root || tris.len() > max_island_tris {
            continue;
        }
        let inside_any_cluster = cluster_boxes.iter().any(|&(del_min, del_max)| {
            for &ti in tris {
                for vi in indices[ti] {
                    if let Some(&p) = positions.get(vi as usize) {
                        for k in 0..3 {
                            if p[k] < del_min[k] - pad || p[k] > del_max[k] + pad {
                                return false;
                            }
                        }
                    }
                }
            }
            true
        });
        if inside_any_cluster {
            drop_roots.insert(r);
            *removed_count += tris.len();
        }
    }

    if drop_roots.is_empty() {
        return indices;
    }

    let mut out = Vec::with_capacity(n - *removed_count);
    for (ti, tri) in indices.into_iter().enumerate() {
        let r = uf_find(&mut parent, ti);
        if !drop_roots.contains(&r) {
            out.push(tri);
        }
    }
    out
}

#[cfg(test)]
#[path = "tests/mesh_edit.rs"]
mod tests;
