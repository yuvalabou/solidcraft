//! Pure-Rust mesh validity diagnostics, manifold/winding checks, shell splitting, and mesh repair.

use std::collections::{HashMap, HashSet, VecDeque};

use crate::model::TriMesh;
use crate::{NestCraftError, Result};

/// Minimum triangle area (mm²) below which a triangle is considered degenerate.
const DEGENERATE_AREA_EPS: f64 = 1e-10;

/// Spatial welding tolerance in millimetres (`0.1 µm`).
const WELD_EPS: f64 = 1e-4;

/// Maximum vertex count for a single boundary hole loop attempted by [`repair_mesh`].
const MAX_HOLE_LOOP_VERTS: usize = 512;

/// Diagnostic summary of a [`TriMesh`]'s topological and geometric validity.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ManifoldReport {
    /// Total number of triangles in the mesh.
    pub triangle_count: usize,
    /// Total number of vertices in the mesh.
    pub vertex_count: usize,
    /// Number of edge-connected triangle shells.
    pub shell_count: usize,
    /// Undirected edges referenced by only 1 triangle (open holes/boundaries).
    pub boundary_edge_count: usize,
    /// Undirected edges referenced by 3 or more triangles.
    pub non_manifold_edge_count: usize,
    /// Undirected edges shared by 2 triangles with inconsistent (same-direction) winding.
    pub flipped_edge_count: usize,
    /// Triangles with zero or near-zero area (or repeated vertex indices).
    pub degenerate_triangle_count: usize,
}

impl ManifoldReport {
    /// Returns `true` when the mesh is a closed, consistently wound, non-degenerate manifold.
    pub fn is_watertight_manifold(&self) -> bool {
        self.triangle_count > 0
            && self.boundary_edge_count == 0
            && self.non_manifold_edge_count == 0
            && self.flipped_edge_count == 0
            && self.degenerate_triangle_count == 0
    }
}

#[derive(Default, Clone, Copy)]
struct EdgeCounts {
    forward: usize,
    reverse: usize,
}

/// Analyze `mesh` for watertightness, winding consistency, non-manifold edges,
/// degenerate triangles, and connected shell count.
pub fn analyze_mesh(mesh: &TriMesh) -> ManifoldReport {
    let triangle_count = mesh.indices.len();
    let vertex_count = mesh.positions.len();

    let mut edges: HashMap<(u32, u32), EdgeCounts> = HashMap::with_capacity(triangle_count * 3 / 2);
    let mut edge_first_tri: HashMap<(u32, u32), usize> = HashMap::with_capacity(triangle_count * 3 / 2);
    let mut uf = UnionFind::new(triangle_count);
    let mut degenerate_triangle_count = 0_usize;

    for (tri_idx, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
        if i0 == i1 || i1 == i2 || i2 == i0 || tri_area_sq(&mesh.positions, i0, i1, i2) <= DEGENERATE_AREA_EPS * DEGENERATE_AREA_EPS {
            degenerate_triangle_count += 1;
        }

        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            if a == b {
                continue;
            }
            let (key, is_forward) = if a < b { ((a, b), true) } else { ((b, a), false) };
            let entry = edges.entry(key).or_default();
            if is_forward {
                entry.forward += 1;
            } else {
                entry.reverse += 1;
            }
            if let Some(&other_tri) = edge_first_tri.get(&key) {
                uf.union(tri_idx, other_tri);
            } else {
                edge_first_tri.insert(key, tri_idx);
            }
        }
    }

    let mut boundary_edge_count = 0_usize;
    let mut non_manifold_edge_count = 0_usize;
    let mut flipped_edge_count = 0_usize;

    for counts in edges.values() {
        let total = counts.forward + counts.reverse;
        if total == 1 {
            boundary_edge_count += 1;
        } else if total > 2 {
            non_manifold_edge_count += 1;
        } else if total == 2 && (counts.forward == 2 || counts.reverse == 2) {
            flipped_edge_count += 1;
        }
    }

    let shell_count = uf.count_components();

    ManifoldReport {
        triangle_count,
        vertex_count,
        shell_count,
        boundary_edge_count,
        non_manifold_edge_count,
        flipped_edge_count,
        degenerate_triangle_count,
    }
}

/// 3D geometric segments and triangles identifying mesh defects for viewport error inspection.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MeshErrors {
    /// Undirected edges referenced by only 1 triangle (open holes / cracks / T-junctions).
    pub boundary_edges: Vec<[[f32; 3]; 2]>,
    /// Undirected edges shared by 2 triangles with inconsistent (same-direction) winding.
    pub flipped_edges: Vec<[[f32; 3]; 2]>,
    /// Undirected edges referenced by 3 or more triangles.
    pub non_manifold_edges: Vec<[[f32; 3]; 2]>,
    /// Degenerate triangles (zero/near-zero area or repeated vertex indices).
    pub degenerate_tris: Vec<[[f32; 3]; 3]>,
}

impl MeshErrors {
    /// Returns `true` when no mesh defects were found.
    pub fn is_empty(&self) -> bool {
        self.boundary_edges.is_empty()
            && self.flipped_edges.is_empty()
            && self.non_manifold_edges.is_empty()
            && self.degenerate_tris.is_empty()
    }

    /// Axis-aligned bounding box `[min, max]` covering all defect geometry in part-local coordinates.
    pub fn bounds(&self) -> Option<[[f32; 3]; 2]> {
        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        let mut any = false;
        let mut include = |p: [f32; 3]| {
            any = true;
            for k in 0..3 {
                min[k] = min[k].min(p[k]);
                max[k] = max[k].max(p[k]);
            }
        };
        for &[a, b] in self
            .boundary_edges
            .iter()
            .chain(self.flipped_edges.iter())
            .chain(self.non_manifold_edges.iter())
        {
            include(a);
            include(b);
        }
        for &[a, b, c] in &self.degenerate_tris {
            include(a);
            include(b);
            include(c);
        }
        any.then_some([min, max])
    }
}

/// Extract 3D segments and triangles for every topological/geometric error in `mesh`.
pub fn collect_mesh_errors(mesh: &TriMesh) -> MeshErrors {
    let triangle_count = mesh.indices.len();
    let mut edges: HashMap<(u32, u32), EdgeCounts> = HashMap::with_capacity(triangle_count * 3 / 2);
    let mut degenerate_tris = Vec::new();

    for &[i0, i1, i2] in &mesh.indices {
        let p0 = mesh.positions.get(i0 as usize).copied().unwrap_or([0.0; 3]);
        let p1 = mesh.positions.get(i1 as usize).copied().unwrap_or([0.0; 3]);
        let p2 = mesh.positions.get(i2 as usize).copied().unwrap_or([0.0; 3]);
        if i0 == i1
            || i1 == i2
            || i2 == i0
            || tri_area_sq(&mesh.positions, i0, i1, i2) <= DEGENERATE_AREA_EPS * DEGENERATE_AREA_EPS
        {
            degenerate_tris.push([p0, p1, p2]);
        }

        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            if a == b {
                continue;
            }
            let (key, is_forward) = if a < b { ((a, b), true) } else { ((b, a), false) };
            let entry = edges.entry(key).or_default();
            if is_forward {
                entry.forward += 1;
            } else {
                entry.reverse += 1;
            }
        }
    }

    let mut boundary_edges = Vec::new();
    let mut non_manifold_edges = Vec::new();
    let mut flipped_edges = Vec::new();

    for ((a, b), counts) in edges {
        let total = counts.forward + counts.reverse;
        let seg = [
            mesh.positions.get(a as usize).copied().unwrap_or([0.0; 3]),
            mesh.positions.get(b as usize).copied().unwrap_or([0.0; 3]),
        ];
        if total == 1 {
            boundary_edges.push(seg);
        } else if total > 2 {
            non_manifold_edges.push(seg);
        } else if total == 2 && (counts.forward == 2 || counts.reverse == 2) {
            flipped_edges.push(seg);
        }
    }

    MeshErrors {
        boundary_edges,
        flipped_edges,
        non_manifold_edges,
        degenerate_tris,
    }
}

/// Split a multi-shell [`TriMesh`] into separate edge-connected [`TriMesh`] parts.
pub fn split_shells(mesh: &TriMesh) -> Result<Vec<TriMesh>> {
    let n_tris = mesh.indices.len();
    let mut edge_first_tri: HashMap<(u32, u32), usize> = HashMap::with_capacity(n_tris * 3 / 2);
    let mut uf = UnionFind::new(n_tris);

    for (tri_idx, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            if a == b {
                continue;
            }
            let key = if a < b { (a, b) } else { (b, a) };
            if let Some(&other_tri) = edge_first_tri.get(&key) {
                uf.union(tri_idx, other_tri);
            } else {
                edge_first_tri.insert(key, tri_idx);
            }
        }
    }

    let mut root_to_group: HashMap<usize, usize> = HashMap::new();
    let mut groups: Vec<Vec<[u32; 3]>> = Vec::new();

    for (tri_idx, &tri) in mesh.indices.iter().enumerate() {
        let root = uf.find(tri_idx);
        let group_idx = match root_to_group.get(&root) {
            Some(&idx) => idx,
            None => {
                let idx = groups.len();
                root_to_group.insert(root, idx);
                groups.push(Vec::new());
                idx
            }
        };
        groups[group_idx].push(tri);
    }

    let mut shells = Vec::with_capacity(groups.len());
    for tris in groups {
        let mut vert_map: HashMap<u32, u32> = HashMap::new();
        let mut positions: Vec<[f32; 3]> = Vec::new();
        let mut indices: Vec<[u32; 3]> = Vec::with_capacity(tris.len());

        for [i0, i1, i2] in tris {
            let m0 = remap_vertex(i0, &mesh.positions, &mut vert_map, &mut positions);
            let m1 = remap_vertex(i1, &mesh.positions, &mut vert_map, &mut positions);
            let m2 = remap_vertex(i2, &mesh.positions, &mut vert_map, &mut positions);
            indices.push([m0, m1, m2]);
        }
        shells.push(TriMesh::from_indexed(positions, indices)?);
    }

    Ok(shells)
}

fn remap_vertex(
    old_idx: u32,
    src_positions: &[[f32; 3]],
    vert_map: &mut HashMap<u32, u32>,
    dst_positions: &mut Vec<[f32; 3]>,
) -> u32 {
    if let Some(&new_idx) = vert_map.get(&old_idx) {
        return new_idx;
    }
    let new_idx = dst_positions.len() as u32;
    let pos = src_positions.get(old_idx as usize).copied().unwrap_or([0.0, 0.0, 0.0]);
    dst_positions.push(pos);
    vert_map.insert(old_idx, new_idx);
    new_idx
}

fn tri_area_sq(positions: &[[f32; 3]], i0: u32, i1: u32, i2: u32) -> f64 {
    let a = positions[i0 as usize];
    let b = positions[i1 as usize];
    let c = positions[i2 as usize];
    let ab = [
        f64::from(b[0]) - f64::from(a[0]),
        f64::from(b[1]) - f64::from(a[1]),
        f64::from(b[2]) - f64::from(a[2]),
    ];
    let ac = [
        f64::from(c[0]) - f64::from(a[0]),
        f64::from(c[1]) - f64::from(a[1]),
        f64::from(c[2]) - f64::from(a[2]),
    ];
    let cx = ab[1] * ac[2] - ab[2] * ac[1];
    let cy = ab[2] * ac[0] - ab[0] * ac[2];
    let cz = ab[0] * ac[1] - ab[1] * ac[0];
    0.25 * (cx * cx + cy * cy + cz * cz)
}

struct UnionFind {
    parent: Vec<usize>,
    rank: Vec<u8>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
            rank: vec![0; n],
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra == rb {
            return;
        }
        if self.rank[ra] < self.rank[rb] {
            self.parent[ra] = rb;
        } else if self.rank[ra] > self.rank[rb] {
            self.parent[rb] = ra;
        } else {
            self.parent[rb] = ra;
            self.rank[ra] = self.rank[ra].saturating_add(1);
        }
    }

    fn count_components(&mut self) -> usize {
        let mut count = 0_usize;
        for i in 0..self.parent.len() {
            if self.find(i) == i {
                count += 1;
            }
        }
        count
    }
}

/// Summary of repairs performed by [`repair_mesh`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RepairSummary {
    /// Mesh diagnostic report before repair.
    pub before: ManifoldReport,
    /// Mesh diagnostic report after repair.
    pub after: ManifoldReport,
    /// Number of duplicate or micro-cracked vertices merged by spatial welding.
    pub welded_vertices: usize,
    /// Number of zero-area or repeated-index degenerate triangles removed.
    pub removed_degenerate_tris: usize,
    /// Number of duplicate or opposite-winding zero-thickness triangles removed.
    pub removed_duplicate_tris: usize,
    /// Number of non-manifold fin triangles removed.
    pub removed_non_manifold_tris: usize,
    /// Number of triangles flipped for consistent local winding or outward shell orientation.
    pub flipped_tris: usize,
    /// Number of triangles added to close boundary holes.
    pub filled_hole_tris: usize,
}

/// Run a multi-pass pure-Rust mesh repair pipeline on `mesh`:
///
/// 1. Boundary-safe vertex welding (`3×3×3` spatial hash neighborhood, `1e-4 mm` tolerance)
/// 2. Degenerate & duplicate triangle removal (cancelling opposing zero-thickness pairs)
/// 3. Non-manifold edge fin resolution
/// 4. Local BFS winding consistency per connected shell
/// 5. Hole filling with pinch-vertex decomposition & non-convex ear-clipping
/// 6. Global outward orientation on closed shells via signed volume
/// 7. Vertex compaction and [`TriMesh`] rebuild
pub fn repair_mesh(mesh: &TriMesh) -> Result<(TriMesh, RepairSummary)> {
    let before = analyze_mesh(mesh);

    // Pass 1: Boundary-safe vertex welding.
    let (mut positions, mut indices, welded_vertices) = weld_vertices(&mesh.positions, &mesh.indices);

    // Pass 2: Remove degenerate and duplicate/opposing triangles.
    let (cleaned_indices, removed_degenerate_tris, removed_duplicate_tris) =
        remove_degenerate_and_duplicate_tris(&positions, indices);
    indices = cleaned_indices;

    // Pass 3: Resolve non-manifold edges by dropping fin triangles.
    let (manifold_indices, removed_non_manifold_tris) = resolve_non_manifold_edges(&positions, indices);
    indices = manifold_indices;

    // Pass 4: Local BFS winding consistency across 2-manifold edges.
    let mut flipped_tris = fix_local_winding(&mut indices);

    // Pass 5: Hole filling with pinch-vertex decomposition and non-convex ear-clipping.
    let filled_hole_tris = fill_holes(&mut positions, &mut indices);

    // Pass 6: Global outward orientation on closed shells only.
    flipped_tris += fix_shell_orientation(&positions, &mut indices);

    // Pass 7: Compact unreferenced vertices and rebuild TriMesh.
    let (compact_positions, compact_indices) = compact_mesh(&positions, &indices);
    if compact_indices.is_empty() {
        return Err(NestCraftError::InvalidInput(
            "mesh repair left no valid triangles".to_owned(),
        ));
    }

    let repaired = TriMesh::from_indexed(compact_positions, compact_indices)?;
    let after = analyze_mesh(&repaired);

    Ok((
        repaired,
        RepairSummary {
            before,
            after,
            welded_vertices,
            removed_degenerate_tris,
            removed_duplicate_tris,
            removed_non_manifold_tris,
            flipped_tris,
            filled_hole_tris,
        },
    ))
}

fn edge_key(a: u32, b: u32) -> (u32, u32) {
    if a < b { (a, b) } else { (b, a) }
}

fn is_degenerate_tri(positions: &[[f32; 3]], [i0, i1, i2]: [u32; 3]) -> bool {
    if i0 == i1 || i1 == i2 || i2 == i0 {
        return true;
    }
    let n = positions.len();
    if i0 as usize >= n || i1 as usize >= n || i2 as usize >= n {
        return true;
    }
    tri_area_sq(positions, i0, i1, i2) <= DEGENERATE_AREA_EPS * DEGENERATE_AREA_EPS
}

/// Pass 1: Boundary-safe vertex welding using a `3×3×3` spatial hash neighborhood.
fn weld_vertices(positions: &[[f32; 3]], indices: &[[u32; 3]]) -> (Vec<[f32; 3]>, Vec<[u32; 3]>, usize) {
    let eps_sq = WELD_EPS * WELD_EPS;
    let inv_eps = 1.0 / WELD_EPS;
    let mut grid: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::with_capacity(positions.len());
    let mut new_positions: Vec<[f32; 3]> = Vec::with_capacity(positions.len());
    let mut remap: Vec<u32> = Vec::with_capacity(positions.len());
    let mut welded_vertices = 0_usize;

    for &p in positions {
        let px = f64::from(p[0]);
        let py = f64::from(p[1]);
        let pz = f64::from(p[2]);
        let cx = (px * inv_eps).floor() as i64;
        let cy = (py * inv_eps).floor() as i64;
        let cz = (pz * inv_eps).floor() as i64;

        let mut best_match: Option<(u32, f64)> = None;
        for dx in -1_i64..=1 {
            for dy in -1_i64..=1 {
                for dz in -1_i64..=1 {
                    if let Some(bucket) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                        for &cand_idx in bucket {
                            if let Some(&q) = new_positions.get(cand_idx as usize) {
                                let ddx = px - f64::from(q[0]);
                                let ddy = py - f64::from(q[1]);
                                let ddz = pz - f64::from(q[2]);
                                let dist_sq = ddx * ddx + ddy * ddy + ddz * ddz;
                                if dist_sq <= eps_sq
                                    && best_match.is_none_or(|(_, best_d)| dist_sq < best_d)
                                {
                                    best_match = Some((cand_idx, dist_sq));
                                }
                            }
                        }
                    }
                }
            }
        }

        if let Some((canonical, _)) = best_match {
            remap.push(canonical);
            welded_vertices += 1;
        } else {
            let new_idx = new_positions.len() as u32;
            new_positions.push(p);
            grid.entry((cx, cy, cz)).or_default().push(new_idx);
            remap.push(new_idx);
        }
    }

    let remapped_indices = indices
        .iter()
        .map(|&[i0, i1, i2]| {
            [
                remap.get(i0 as usize).copied().unwrap_or(i0),
                remap.get(i1 as usize).copied().unwrap_or(i1),
                remap.get(i2 as usize).copied().unwrap_or(i2),
            ]
        })
        .collect();

    (new_positions, remapped_indices, welded_vertices)
}

/// Pass 2: Drop degenerate triangles, deduplicate same-winding triangles, and cancel opposing pairs.
fn remove_degenerate_and_duplicate_tris(
    positions: &[[f32; 3]],
    indices: Vec<[u32; 3]>,
) -> (Vec<[u32; 3]>, usize, usize) {
    let mut removed_degenerate = 0_usize;

    struct TriBucket {
        forward_count: usize,
        reverse_count: usize,
        forward_sample: Option<[u32; 3]>,
        reverse_sample: Option<[u32; 3]>,
    }

    let mut order: Vec<(u32, u32, u32)> = Vec::with_capacity(indices.len());
    let mut buckets: HashMap<(u32, u32, u32), TriBucket> = HashMap::with_capacity(indices.len());

    for tri in indices {
        if is_degenerate_tri(positions, tri) {
            removed_degenerate += 1;
            continue;
        }
        // Rotate so the smallest vertex index comes first (preserves cyclic orientation).
        let [a, b, c] = if tri[0] <= tri[1] && tri[0] <= tri[2] {
            tri
        } else if tri[1] <= tri[0] && tri[1] <= tri[2] {
            [tri[1], tri[2], tri[0]]
        } else {
            [tri[2], tri[0], tri[1]]
        };
        let (key, is_forward) = if b < c {
            ((a, b, c), true)
        } else {
            ((a, c, b), false)
        };

        let entry = buckets.entry(key).or_insert_with(|| {
            order.push(key);
            TriBucket {
                forward_count: 0,
                reverse_count: 0,
                forward_sample: None,
                reverse_sample: None,
            }
        });
        if is_forward {
            entry.forward_count += 1;
            if entry.forward_sample.is_none() {
                entry.forward_sample = Some(tri);
            }
        } else {
            entry.reverse_count += 1;
            if entry.reverse_sample.is_none() {
                entry.reverse_sample = Some(tri);
            }
        }
    }

    let mut out = Vec::with_capacity(order.len());
    let mut removed_duplicate = 0_usize;
    for key in order {
        if let Some(bucket) = buckets.get(&key) {
            let total = bucket.forward_count + bucket.reverse_count;
            if bucket.forward_count > bucket.reverse_count {
                if let Some(tri) = bucket.forward_sample {
                    out.push(tri);
                }
                removed_duplicate += total.saturating_sub(1);
            } else if bucket.reverse_count > bucket.forward_count {
                if let Some(tri) = bucket.reverse_sample {
                    out.push(tri);
                }
                removed_duplicate += total.saturating_sub(1);
            } else {
                // Equal forward & reverse counts cancel in pairs, leaving 0 triangles.
                removed_duplicate += total;
            }
        }
    }

    (out, removed_degenerate, removed_duplicate)
}

/// Pass 3: Iteratively drop extra fin triangles incident to non-manifold edges (`degree > 2`).
fn resolve_non_manifold_edges(positions: &[[f32; 3]], indices: Vec<[u32; 3]>) -> (Vec<[u32; 3]>, usize) {
    let n_tris = indices.len();
    if n_tris <= 1 {
        return (indices, 0);
    }

    let mut edge_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(n_tris * 3 / 2);
    for (ti, &[i0, i1, i2]) in indices.iter().enumerate() {
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            edge_tris.entry(edge_key(a, b)).or_default().push(ti);
        }
    }

    let mut alive = vec![true; n_tris];
    let mut alive_count = n_tris;
    let mut removed = 0_usize;

    let mut edge_alive_count: HashMap<(u32, u32), usize> =
        edge_tris.iter().map(|(&k, v)| (k, v.len())).collect();
    let mut non_manifold_edges: Vec<(u32, u32)> = edge_alive_count
        .iter()
        .filter_map(|(&k, &c)| (c > 2).then_some(k))
        .collect();
    non_manifold_edges.sort_unstable();

    for edge in non_manifold_edges {
        while edge_alive_count.get(&edge).copied().unwrap_or(0) > 2 && alive_count > 1 {
            let Some(incident) = edge_tris.get(&edge) else {
                break;
            };
            // Pick the best fin triangle to remove: most boundary edges first, then smallest area.
            let mut best_tri: Option<(usize, usize, f64)> = None;
            for &ti in incident {
                if !alive.get(ti).copied().unwrap_or(false) {
                    continue;
                }
                let [i0, i1, i2] = indices[ti];
                let mut boundary_edges = 0_usize;
                for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
                    if edge_alive_count.get(&edge_key(a, b)).copied().unwrap_or(0) == 1 {
                        boundary_edges += 1;
                    }
                }
                let area_sq = tri_area_sq(positions, i0, i1, i2);
                let replace = match best_tri {
                    None => true,
                    Some((_, best_b, best_a)) => {
                        boundary_edges > best_b || (boundary_edges == best_b && area_sq < best_a)
                    }
                };
                if replace {
                    best_tri = Some((ti, boundary_edges, area_sq));
                }
            }

            let Some((drop_ti, _, _)) = best_tri else {
                break;
            };
            alive[drop_ti] = false;
            alive_count -= 1;
            removed += 1;
            let [i0, i1, i2] = indices[drop_ti];
            for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
                if let Some(cnt) = edge_alive_count.get_mut(&edge_key(a, b)) {
                    *cnt = cnt.saturating_sub(1);
                }
            }
        }
    }

    if removed == 0 {
        return (indices, 0);
    }

    let kept = indices
        .into_iter()
        .enumerate()
        .filter_map(|(ti, tri)| alive.get(ti).copied().unwrap_or(false).then_some(tri))
        .collect();
    (kept, removed)
}

/// Pass 4: Enforce consistent local winding across 2-manifold edges via BFS per connected component.
fn fix_local_winding(indices: &mut [[u32; 3]]) -> usize {
    let n_tris = indices.len();
    if n_tris == 0 {
        return 0;
    }

    // Map each undirected edge to incident (tri_idx, is_forward_in_tri).
    let mut edge_inc: HashMap<(u32, u32), Vec<(usize, bool)>> = HashMap::with_capacity(n_tris * 3 / 2);
    for (ti, &[i0, i1, i2]) in indices.iter().enumerate() {
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            if a == b {
                continue;
            }
            let (key, is_fwd) = if a < b { ((a, b), true) } else { ((b, a), false) };
            edge_inc.entry(key).or_default().push((ti, is_fwd));
        }
    }

    // Build adjacency only across 2-manifold edges (exactly 2 incident triangles).
    // Each adjacency entry stores (neighbor_tri, same_direction_originally).
    let mut adj: Vec<Vec<(usize, bool)>> = vec![Vec::new(); n_tris];
    for inc in edge_inc.values() {
        if inc.len() == 2 {
            let (t0, f0) = inc[0];
            let (t1, f1) = inc[1];
            let same_dir = f0 == f1;
            adj[t0].push((t1, same_dir));
            adj[t1].push((t0, same_dir));
        }
    }

    let mut visited = vec![false; n_tris];
    let mut flipped = vec![false; n_tris];
    let mut queue = VecDeque::new();
    let mut flip_count = 0_usize;

    for start in 0..n_tris {
        if visited[start] {
            continue;
        }
        visited[start] = true;
        queue.push_back(start);

        while let Some(curr) = queue.pop_front() {
            let curr_flipped = flipped[curr];
            for &(next, same_dir_orig) in &adj[curr] {
                if visited[next] {
                    continue;
                }
                visited[next] = true;
                // Two adjacent triangles must traverse their shared edge in opposite directions.
                // If curr was flipped, its effective direction along the shared edge toggled.
                let needs_flip = same_dir_orig ^ curr_flipped;
                if needs_flip {
                    indices[next].swap(1, 2);
                    flipped[next] = true;
                    flip_count += 1;
                }
                queue.push_back(next);
            }
        }
    }

    flip_count
}

#[derive(Clone, Copy)]
struct BoundaryHalfEdge {
    /// Start vertex of the closing patch edge (reversed relative to the existing boundary triangle).
    from: u32,
    /// End vertex of the closing patch edge.
    to: u32,
    /// Unit normal of the adjacent mesh triangle.
    adj_normal: [f64; 3],
    /// Whether this half-edge has been consumed by a traced loop.
    used: bool,
}

/// Pass 5: Trace boundary loops (with pinch-vertex decomposition) and triangulate holes.
fn fill_holes(positions: &mut Vec<[f32; 3]>, indices: &mut Vec<[u32; 3]>) -> usize {
    if indices.is_empty() {
        return 0;
    }

    // Track undirected edge incidence counts and single-triangle half-edge metadata.
    let mut edge_counts: HashMap<(u32, u32), usize> = HashMap::with_capacity(indices.len() * 3 / 2);
    let mut edge_half: HashMap<(u32, u32), (u32, u32, [f64; 3])> =
        HashMap::with_capacity(indices.len() * 3 / 2);

    for &[i0, i1, i2] in indices.iter() {
        let n = tri_unit_normal_f64(positions, i0, i1, i2);
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            if a == b {
                continue;
            }
            let key = edge_key(a, b);
            let cnt = edge_counts.entry(key).or_insert(0);
            *cnt += 1;
            if *cnt == 1 {
                // Closing patch edge must traverse b -> a.
                edge_half.insert(key, (b, a, n));
            }
        }
    }

    let mut existing_edges: HashSet<(u32, u32)> = edge_counts.keys().copied().collect();
    let mut boundary_edges: Vec<BoundaryHalfEdge> = Vec::new();
    for (key, &cnt) in &edge_counts {
        if cnt == 1
            && let Some(&(from, to, adj_normal)) = edge_half.get(key)
        {
            boundary_edges.push(BoundaryHalfEdge {
                from,
                to,
                adj_normal,
                used: false,
            });
        }
    }

    if boundary_edges.is_empty() {
        return 0;
    }

    // Sort boundary edges deterministically so loop extraction is reproducible.
    boundary_edges.sort_unstable_by_key(|e| (e.from, e.to));

    let mut outgoing: HashMap<u32, Vec<usize>> = HashMap::with_capacity(boundary_edges.len());
    for (idx, e) in boundary_edges.iter().enumerate() {
        outgoing.entry(e.from).or_default().push(idx);
    }

    let mut loops: Vec<(Vec<u32>, Vec<[f64; 3]>)> = Vec::new();

    for start_idx in 0..boundary_edges.len() {
        if boundary_edges[start_idx].used {
            continue;
        }
        let mut walk_edges: Vec<usize> = Vec::new();
        let mut walk_verts: Vec<u32> = Vec::new();
        let mut visited_pos: HashMap<u32, usize> = HashMap::new();
        let mut in_walk: HashSet<usize> = HashSet::new();

        let mut curr_edge = start_idx;
        let max_steps = boundary_edges.len() + 1;

        for _ in 0..max_steps {
            let e = boundary_edges[curr_edge];
            visited_pos.insert(e.from, walk_verts.len());
            walk_verts.push(e.from);
            walk_edges.push(curr_edge);
            in_walk.insert(curr_edge);

            let curr_v = e.to;
            if let Some(&loop_start) = visited_pos.get(&curr_v) {
                // Closed simple loop from loop_start..walk_verts.len()!
                let loop_v: Vec<u32> = walk_verts[loop_start..].to_vec();
                let loop_n: Vec<[f64; 3]> = walk_edges[loop_start..]
                    .iter()
                    .map(|&ei| boundary_edges[ei].adj_normal)
                    .collect();
                for &ei in &walk_edges[loop_start..] {
                    boundary_edges[ei].used = true;
                }
                if loop_v.len() >= 3 {
                    loops.push((loop_v, loop_n));
                }
                break;
            }

            // Choose next unused outgoing boundary edge from curr_v.
            let Some(cands) = outgoing.get(&curr_v) else {
                break;
            };
            let avail: Vec<usize> = cands
                .iter()
                .copied()
                .filter(|&ei| !boundary_edges[ei].used && !in_walk.contains(&ei))
                .collect();
            if avail.is_empty() {
                break;
            }
            curr_edge = if avail.len() == 1 {
                avail[0]
            } else {
                pick_sharpest_interior_turn(positions, e.from, curr_v, e.adj_normal, &avail, &boundary_edges)
            };
        }
    }

    let mut total_added = 0_usize;
    for (loop_verts, loop_normals) in loops {
        if loop_verts.len() < 3 || loop_verts.len() > MAX_HOLE_LOOP_VERTS {
            continue;
        }
        if let Some((patch_tris, new_edges, maybe_centroid)) =
            triangulate_hole_loop(positions, &loop_verts, &loop_normals, &existing_edges)
        {
            if let Some(c) = maybe_centroid {
                positions.push(c);
            }
            for tri in patch_tris {
                if !is_degenerate_tri(positions, tri) {
                    indices.push(tri);
                    total_added += 1;
                }
            }
            for e in new_edges {
                existing_edges.insert(e);
            }
        }
    }

    total_added
}

/// At a pinch vertex `curr` (arriving from `prev`), choose the outgoing boundary half-edge
/// that forms the sharpest interior turn around the local vertex normal.
fn pick_sharpest_interior_turn(
    positions: &[[f32; 3]],
    prev: u32,
    curr: u32,
    in_normal: [f64; 3],
    candidates: &[usize],
    boundary_edges: &[BoundaryHalfEdge],
) -> usize {
    let p_prev = pos_f64(positions, prev);
    let p_curr = pos_f64(positions, curr);
    let in_vec = sub3(p_prev, p_curr);

    let mut best_ei = candidates[0];
    let mut best_angle = f64::INFINITY;

    for &ei in candidates {
        let cand = boundary_edges[ei];
        let p_next = pos_f64(positions, cand.to);
        let out_vec = sub3(p_next, p_curr);

        // Average adjacent face normals to establish the local tangent plane.
        let avg_n = normalize3(add3(in_normal, cand.adj_normal));
        let n = if len3(avg_n) > 1e-9 { avg_n } else { in_normal };

        // Project incoming and outgoing vectors onto the tangent plane.
        let in_proj = normalize3(sub3(in_vec, scale3(n, dot3(in_vec, n))));
        let out_proj = normalize3(sub3(out_vec, scale3(n, dot3(out_vec, n))));

        let sin_a = dot3(n, cross3(in_proj, out_proj));
        let cos_a = dot3(in_proj, out_proj);
        let mut angle = sin_a.atan2(cos_a);
        if angle <= 0.0 {
            angle += std::f64::consts::TAU;
        }
        if angle < best_angle {
            best_angle = angle;
            best_ei = ei;
        }
    }

    best_ei
}

/// Triangulate a single simple closed boundary loop.
/// Returns `Some((triangles, added_internal_edges, optional_centroid_vertex))` on success,
/// or `None` if the loop cannot be safely triangulated without non-manifold edges or self-intersections.
fn triangulate_hole_loop(
    positions: &[[f32; 3]],
    loop_verts: &[u32],
    loop_normals: &[[f64; 3]],
    existing_edges: &HashSet<(u32, u32)>,
) -> Option<(Vec<[u32; 3]>, Vec<(u32, u32)>, Option<[f32; 3]>)> {
    let n = loop_verts.len();
    if n < 3 {
        return None;
    }

    if n == 3 {
        let tri = [loop_verts[0], loop_verts[1], loop_verts[2]];
        if is_degenerate_tri(positions, tri) {
            return None;
        }
        return Some((vec![tri], Vec::new(), None));
    }

    if n == 4 {
        let [v0, v1, v2, v3] = [loop_verts[0], loop_verts[1], loop_verts[2], loop_verts[3]];
        let d02 = edge_key(v0, v2);
        let d13 = edge_key(v1, v3);

        let split_a_ok = !existing_edges.contains(&d02)
            && !is_degenerate_tri(positions, [v0, v1, v2])
            && !is_degenerate_tri(positions, [v0, v2, v3]);
        let split_b_ok = !existing_edges.contains(&d13)
            && !is_degenerate_tri(positions, [v1, v2, v3])
            && !is_degenerate_tri(positions, [v1, v3, v0]);

        let use_a = match (split_a_ok, split_b_ok) {
            (true, false) => true,
            (false, true) => false,
            (false, false) => return None,
            (true, true) => {
                // Prefer better dihedral alignment with adjacent faces, breaking ties by shorter diagonal.
                let score_a = quad_split_score(positions, [v0, v1, v2], [v0, v2, v3], loop_normals, true);
                let score_b = quad_split_score(positions, [v1, v2, v3], [v1, v3, v0], loop_normals, false);
                score_a >= score_b
            }
        };

        return if use_a {
            Some((vec![[v0, v1, v2], [v0, v2, v3]], vec![d02], None))
        } else {
            Some((vec![[v1, v2, v3], [v1, v3, v0]], vec![d13], None))
        };
    }

    // N >= 5: Best-fit plane normal via Newell's method + minimum-dihedral advancing-front ear clipping.
    let plane_n = newell_normal(positions, loop_verts);
    let plane_n = if len3(plane_n) > 1e-9 {
        plane_n
    } else {
        // Fallback to average of adjacent boundary face normals.
        let mut sum = [0.0; 3];
        for &an in loop_normals {
            sum = add3(sum, an);
        }
        let avg = normalize3(sum);
        if len3(avg) > 1e-9 { avg } else { [0.0, 0.0, 1.0] }
    };

    let (u_axis, v_axis) = orthonormal_basis(plane_n);
    let origin = pos_f64(positions, loop_verts[0]);

    let project_2d = |vi: u32| -> [f64; 2] {
        let d = sub3(pos_f64(positions, vi), origin);
        [dot3(d, u_axis), dot3(d, v_axis)]
    };

    let mut active_verts: Vec<u32> = loop_verts.to_vec();
    let mut active_normals: Vec<[f64; 3]> = loop_normals.to_vec();
    let mut added_tris: Vec<[u32; 3]> = Vec::with_capacity(n - 2);
    let mut added_edges: Vec<(u32, u32)> = Vec::with_capacity(n - 3);
    let mut local_edges: HashSet<(u32, u32)> = existing_edges.clone();

    while active_verts.len() > 3 {
        let m = active_verts.len();
        let pts_2d: Vec<[f64; 2]> = active_verts.iter().map(|&v| project_2d(v)).collect();

        let mut best_ear: Option<(usize, f64, [f64; 3])> = None;

        for i in 0..m {
            let prev_i = (i + m - 1) % m;
            let next_i = (i + 1) % m;
            let vp = active_verts[prev_i];
            let vc = active_verts[i];
            let vn = active_verts[next_i];

            let diag = edge_key(vp, vn);
            if local_edges.contains(&diag) {
                continue;
            }
            if is_degenerate_tri(positions, [vp, vc, vn]) {
                continue;
            }

            // Convexity check in the loop's best-fit plane (reject reflex corners).
            let tri_n = tri_unit_normal_f64(positions, vp, vc, vn);
            let plane_dot = dot3(tri_n, plane_n);
            if plane_dot <= 1e-6 {
                continue;
            }

            // 2D ear convexity & empty-triangle check.
            let a2 = pts_2d[prev_i];
            let b2 = pts_2d[i];
            let c2 = pts_2d[next_i];
            if cross2(a2, b2, c2) <= 1e-12 {
                continue;
            }

            let mut contains_other = false;
            for (k, &pk) in pts_2d.iter().enumerate() {
                if k == prev_i || k == i || k == next_i {
                    continue;
                }
                if active_verts[k] == vp || active_verts[k] == vc || active_verts[k] == vn {
                    continue;
                }
                if point_in_tri_2d(pk, a2, b2, c2) {
                    contains_other = true;
                    break;
                }
            }
            if contains_other {
                continue;
            }

            // Score: combine dihedral alignment with adjacent edges and triangle shape quality.
            let n_prev = active_normals[prev_i];
            let n_curr = active_normals[i];
            let dihedral_score = 0.5 * (dot3(tri_n, n_prev) + dot3(tri_n, n_curr));
            let quality = tri_shape_quality(positions, vp, vc, vn);
            let score = dihedral_score + 0.5 * quality;

            if best_ear.is_none_or(|(_, best_s, _)| score > best_s) {
                best_ear = Some((i, score, tri_n));
            }
        }

        if let Some((ear_i, _, tri_n)) = best_ear {
            let prev_i = (ear_i + m - 1) % m;
            let next_i = (ear_i + 1) % m;
            let vp = active_verts[prev_i];
            let vc = active_verts[ear_i];
            let vn = active_verts[next_i];
            let diag = edge_key(vp, vn);

            added_tris.push([vp, vc, vn]);
            added_edges.push(diag);
            local_edges.insert(diag);

            // Edge prev_i now connects vp -> vn; update its adjacent normal to tri_n and remove vc.
            active_normals[prev_i] = tri_n;
            active_verts.remove(ear_i);
            active_normals.remove(ear_i);
        } else {
            // Ear-clipping stalled: only allow a centroid-fan if the remaining loop is strictly star-shaped.
            let mut sum = [0.0_f64; 3];
            for &v in &active_verts {
                sum = add3(sum, pos_f64(positions, v));
            }
            let inv_m = 1.0 / (m as f64);
            let c64 = scale3(sum, inv_m);
            let centroid_f32 = [c64[0] as f32, c64[1] as f32, c64[2] as f32];
            let c_idx = positions.len() as u32;

            let mut star_ok = true;
            let mut fan_tris = Vec::with_capacity(m);
            let mut fan_edges = Vec::with_capacity(m);

            for i in 0..m {
                let va = active_verts[i];
                let vb = active_verts[(i + 1) % m];
                let pa = pos_f64(positions, va);
                let pb = pos_f64(positions, vb);
                let fan_n = cross3(sub3(pa, c64), sub3(pb, c64));
                let fan_len = len3(fan_n);
                if fan_len <= 2.0 * DEGENERATE_AREA_EPS {
                    star_ok = false;
                    break;
                }
                if dot3(scale3(fan_n, 1.0 / fan_len), plane_n) <= 1e-6 {
                    star_ok = false;
                    break;
                }
                fan_tris.push([c_idx, va, vb]);
                fan_edges.push(edge_key(c_idx, va));
            }

            if star_ok {
                added_tris.extend(fan_tris);
                added_edges.extend(fan_edges);
                return Some((added_tris, added_edges, Some(centroid_f32)));
            }
            // Abort filling this loop cleanly without polluting the mesh.
            return None;
        }
    }

    // Close the final remaining triangle.
    if active_verts.len() == 3 {
        let last = [active_verts[0], active_verts[1], active_verts[2]];
        if !is_degenerate_tri(positions, last) {
            added_tris.push(last);
        }
    }

    Some((added_tris, added_edges, None))
}

fn quad_split_score(
    positions: &[[f32; 3]],
    t0: [u32; 3],
    t1: [u32; 3],
    loop_normals: &[[f64; 3]],
    is_02_diag: bool,
) -> f64 {
    let n0 = tri_unit_normal_f64(positions, t0[0], t0[1], t0[2]);
    let n1 = tri_unit_normal_f64(positions, t1[0], t1[1], t1[2]);
    let internal_dihedral = dot3(n0, n1);
    let boundary_align = if is_02_diag {
        dot3(n0, loop_normals[0])
            + dot3(n0, loop_normals[1])
            + dot3(n1, loop_normals[2])
            + dot3(n1, loop_normals[3])
    } else {
        dot3(n0, loop_normals[1])
            + dot3(n0, loop_normals[2])
            + dot3(n1, loop_normals[3])
            + dot3(n1, loop_normals[0])
    };
    let diag_len = len3(sub3(pos_f64(positions, t0[0]), pos_f64(positions, t0[2])));
    internal_dihedral + 0.25 * boundary_align - 1e-4 * diag_len
}

/// Pass 6: For each closed edge-connected shell, flip all triangles if signed volume is negative.
fn fix_shell_orientation(positions: &[[f32; 3]], indices: &mut [[u32; 3]]) -> usize {
    let n_tris = indices.len();
    if n_tris == 0 {
        return 0;
    }

    let mut edge_counts: HashMap<(u32, u32), usize> = HashMap::with_capacity(n_tris * 3 / 2);
    let mut edge_first_tri: HashMap<(u32, u32), usize> = HashMap::with_capacity(n_tris * 3 / 2);
    let mut uf = UnionFind::new(n_tris);

    for (ti, &[i0, i1, i2]) in indices.iter().enumerate() {
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            if a == b {
                continue;
            }
            let key = edge_key(a, b);
            *edge_counts.entry(key).or_insert(0) += 1;
            if let Some(&other) = edge_first_tri.get(&key) {
                uf.union(ti, other);
            } else {
                edge_first_tri.insert(key, ti);
            }
        }
    }

    struct ShellStats {
        tris: Vec<usize>,
        has_boundary: bool,
        signed_vol6: f64,
    }

    let mut shells: HashMap<usize, ShellStats> = HashMap::new();
    for (ti, &[i0, i1, i2]) in indices.iter().enumerate() {
        let root = uf.find(ti);
        let entry = shells.entry(root).or_insert_with(|| ShellStats {
            tris: Vec::new(),
            has_boundary: false,
            signed_vol6: 0.0,
        });
        entry.tris.push(ti);
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            if a != b && edge_counts.get(&edge_key(a, b)).copied().unwrap_or(0) == 1 {
                entry.has_boundary = true;
            }
        }
        entry.signed_vol6 += signed_tetra_vol6_f64(positions, i0, i1, i2);
    }

    let mut flipped = 0_usize;
    for stats in shells.values() {
        if !stats.has_boundary && stats.signed_vol6 < 0.0 {
            for &ti in &stats.tris {
                indices[ti].swap(1, 2);
            }
            flipped += stats.tris.len();
        }
    }

    flipped
}

/// Pass 7: Prune unreferenced vertices and remap indices densely.
fn compact_mesh(positions: &[[f32; 3]], indices: &[[u32; 3]]) -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
    let mut vert_map: HashMap<u32, u32> = HashMap::with_capacity(positions.len());
    let mut out_positions: Vec<[f32; 3]> = Vec::with_capacity(positions.len());
    let mut out_indices: Vec<[u32; 3]> = Vec::with_capacity(indices.len());

    for &[i0, i1, i2] in indices {
        let m0 = remap_vertex(i0, positions, &mut vert_map, &mut out_positions);
        let m1 = remap_vertex(i1, positions, &mut vert_map, &mut out_positions);
        let m2 = remap_vertex(i2, positions, &mut vert_map, &mut out_positions);
        out_indices.push([m0, m1, m2]);
    }

    (out_positions, out_indices)
}

fn pos_f64(positions: &[[f32; 3]], idx: u32) -> [f64; 3] {
    let p = positions.get(idx as usize).copied().unwrap_or([0.0; 3]);
    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
}

fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn len3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

fn normalize3(a: [f64; 3]) -> [f64; 3] {
    let l = len3(a);
    if l > 1e-15 { scale3(a, 1.0 / l) } else { [0.0; 3] }
}

fn tri_unit_normal_f64(positions: &[[f32; 3]], i0: u32, i1: u32, i2: u32) -> [f64; 3] {
    let a = pos_f64(positions, i0);
    let b = pos_f64(positions, i1);
    let c = pos_f64(positions, i2);
    normalize3(cross3(sub3(b, a), sub3(c, a)))
}

fn tri_shape_quality(positions: &[[f32; 3]], i0: u32, i1: u32, i2: u32) -> f64 {
    let a = pos_f64(positions, i0);
    let b = pos_f64(positions, i1);
    let c = pos_f64(positions, i2);
    let ab = sub3(b, a);
    let bc = sub3(c, b);
    let ca = sub3(a, c);
    let area = 0.5 * len3(cross3(ab, sub3(c, a)));
    let denom = dot3(ab, ab) + dot3(bc, bc) + dot3(ca, ca);
    if denom > 1e-15 {
        // Normalized to ~1.0 for an equilateral triangle (4 * sqrt(3) / 3 ≈ 2.3094).
        (4.0 * 3.0_f64.sqrt() * area / denom).clamp(0.0, 1.0)
    } else {
        0.0
    }
}

fn signed_tetra_vol6_f64(positions: &[[f32; 3]], i0: u32, i1: u32, i2: u32) -> f64 {
    let a = pos_f64(positions, i0);
    let b = pos_f64(positions, i1);
    let c = pos_f64(positions, i2);
    dot3(a, cross3(b, c))
}

fn newell_normal(positions: &[[f32; 3]], loop_verts: &[u32]) -> [f64; 3] {
    let mut n = [0.0_f64; 3];
    let m = loop_verts.len();
    for i in 0..m {
        let p = pos_f64(positions, loop_verts[i]);
        let q = pos_f64(positions, loop_verts[(i + 1) % m]);
        n[0] += (p[1] - q[1]) * (p[2] + q[2]);
        n[1] += (p[2] - q[2]) * (p[0] + q[0]);
        n[2] += (p[0] - q[0]) * (p[1] + q[1]);
    }
    normalize3(n)
}

fn orthonormal_basis(n: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let ref_v = if n[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = normalize3(cross3(ref_v, n));
    let v = cross3(n, u);
    (u, v)
}

fn cross2(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn point_in_tri_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    let eps = -1e-11;
    cross2(a, b, p) >= eps && cross2(b, c, p) >= eps && cross2(c, a, p) >= eps
}

#[cfg(test)]
mod tests {
    use super::*;

    fn closed_tetra(offset: [f32; 3]) -> TriMesh {
        let [ox, oy, oz] = offset;
        TriMesh::from_indexed(
            vec![
                [ox, oy, oz],
                [ox + 10.0, oy, oz],
                [ox, oy + 10.0, oz],
                [ox, oy, oz + 10.0],
            ],
            vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
        )
        .expect("valid tetra")
    }

    #[test]
    fn closed_tetra_is_watertight_manifold() {
        let tet = closed_tetra([0.0, 0.0, 0.0]);
        let report = analyze_mesh(&tet);
        assert!(report.is_watertight_manifold());
        assert_eq!(report.shell_count, 1);
        assert_eq!(report.boundary_edge_count, 0);
        assert_eq!(report.non_manifold_edge_count, 0);
        assert_eq!(report.flipped_edge_count, 0);
        assert_eq!(report.degenerate_triangle_count, 0);
    }

    #[test]
    fn open_mesh_reports_boundary_edges() {
        let mesh = TriMesh::from_indexed(
            vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
            vec![[0, 2, 1], [0, 1, 3], [1, 2, 3]],
        )
        .expect("open tet");
        let report = analyze_mesh(&mesh);
        assert!(!report.is_watertight_manifold());
        assert_eq!(report.boundary_edge_count, 3);
        assert_eq!(report.shell_count, 1);
    }

    #[test]
    fn flipped_face_is_detected() {
        let mesh = TriMesh::from_indexed(
            vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
            // Face 0 is flipped relative to faces 1..3
            vec![[0, 1, 2], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
        )
        .expect("flipped tet");
        let report = analyze_mesh(&mesh);
        assert!(!report.is_watertight_manifold());
        assert_eq!(report.flipped_edge_count, 3);
    }

    #[test]
    fn non_manifold_and_degenerate_triangles_are_detected() {
        // 3 triangles sharing edge (0, 1) plus 1 degenerate triangle
        let mesh = TriMesh::from_indexed(
            vec![
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
                [0.0, 10.0, 0.0],
                [0.0, -10.0, 0.0],
                [0.0, 0.0, 10.0],
                [5.0, 0.0, 0.0],
            ],
            vec![[0, 1, 2], [0, 1, 3], [0, 1, 4], [0, 5, 1]],
        )
        .expect("non-manifold");
        let report = analyze_mesh(&mesh);
        assert!(!report.is_watertight_manifold());
        assert_eq!(report.non_manifold_edge_count, 1);
        assert_eq!(report.degenerate_triangle_count, 1);
    }

    #[test]
    fn splits_two_shells_into_separate_meshes() {
        let a = closed_tetra([0.0, 0.0, 0.0]);
        let b = closed_tetra([50.0, 0.0, 0.0]);
        let mut positions = a.positions.clone();
        let offset = positions.len() as u32;
        positions.extend_from_slice(&b.positions);
        let mut indices = a.indices.clone();
        indices.extend(b.indices.iter().map(|&[i0, i1, i2]| [i0 + offset, i1 + offset, i2 + offset]));

        let combined = TriMesh::from_indexed(positions, indices).expect("combined");
        let report = analyze_mesh(&combined);
        assert_eq!(report.shell_count, 2);
        assert!(report.is_watertight_manifold());

        let shells = split_shells(&combined).expect("split");
        assert_eq!(shells.len(), 2);
        assert_eq!(shells[0].indices.len(), 4);
        assert_eq!(shells[1].indices.len(), 4);
        assert!(analyze_mesh(&shells[0]).is_watertight_manifold());
        assert!(analyze_mesh(&shells[1]).is_watertight_manifold());
    }

    fn closed_cube(offset: [f32; 3], size: f32) -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
        let [ox, oy, oz] = offset;
        let positions = vec![
            [ox, oy, oz],
            [ox + size, oy, oz],
            [ox + size, oy + size, oz],
            [ox, oy + size, oz],
            [ox, oy, oz + size],
            [ox + size, oy, oz + size],
            [ox + size, oy + size, oz + size],
            [ox, oy + size, oz + size],
        ];
        // Outward-wound 12 triangles (CCW when viewed from outside).
        let indices = vec![
            // -Z (bottom)
            [0, 3, 2],
            [0, 2, 1],
            // +Z (top)
            [4, 5, 6],
            [4, 6, 7],
            // -Y (front)
            [0, 1, 5],
            [0, 5, 4],
            // +Y (back)
            [2, 3, 7],
            [2, 7, 6],
            // -X (left)
            [0, 4, 7],
            [0, 7, 3],
            // +X (right)
            [1, 2, 6],
            [1, 6, 5],
        ];
        (positions, indices)
    }

    fn mesh_signed_volume(mesh: &TriMesh) -> f64 {
        let vol6: f64 = mesh
            .indices
            .iter()
            .map(|&[i0, i1, i2]| signed_tetra_vol6_f64(&mesh.positions, i0, i1, i2))
            .sum();
        vol6 / 6.0
    }

    #[test]
    fn repair_mesh_welds_duplicate_vertices_and_closes_micro_cracks() {
        let (pos, tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
        // Un-weld every triangle into 3 separate vertices, with tiny 1e-5 mm jitter.
        let mut unwelded_pos = Vec::new();
        let mut unwelded_tris = Vec::new();
        for (ti, &[i0, i1, i2]) in tris.iter().enumerate() {
            let eps = ((ti % 3) as f32) * 1e-5;
            let base = unwelded_pos.len() as u32;
            for vi in [i0, i1, i2] {
                let p = pos[vi as usize];
                unwelded_pos.push([p[0] + eps, p[1], p[2]]);
            }
            unwelded_tris.push([base, base + 1, base + 2]);
        }
        let broken = TriMesh::from_indexed(unwelded_pos, unwelded_tris).expect("unwelded cube");
        assert!(!analyze_mesh(&broken).is_watertight_manifold());

        let (repaired, summary) = repair_mesh(&broken).expect("repair");
        assert!(summary.welded_vertices > 0);
        assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
        assert!((mesh_signed_volume(&repaired) - 1000.0).abs() < 1e-1);
    }

    #[test]
    fn repair_mesh_welds_across_grid_cell_boundaries() {
        let (mut pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
        // Split vertex 0 into two vertices straddling the x = 1e-4 mm cell boundary (0.2*WELD_EPS apart).
        pos[0] = [0.9999e-4, 0.0, 0.0];
        let v0_dup = pos.len() as u32;
        pos.push([1.0001e-4, 0.0, 0.0]);
        // Point one of the triangles using vertex 0 to v0_dup.
        tris[0] = [v0_dup, 3, 2];

        let broken = TriMesh::from_indexed(pos, tris).expect("straddling crack");
        assert!(!analyze_mesh(&broken).is_watertight_manifold());

        let (repaired, summary) = repair_mesh(&broken).expect("repair");
        assert_eq!(summary.welded_vertices, 1);
        assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
        assert_eq!(repaired.positions.len(), 8);
    }

    #[test]
    fn repair_mesh_removes_degenerate_and_duplicate_triangles() {
        let (mut pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
        // Add a collinear degenerate sliver triangle and a same-winding duplicate face.
        let mid_idx = pos.len() as u32;
        pos.push([5.0, 0.0, 0.0]);
        tris.push([0, mid_idx, 1]); // collinear zero-area
        tris.push([4, 5, 6]); // exact duplicate of top face triangle

        let broken = TriMesh::from_indexed(pos, tris).expect("degen+dup");
        assert!(!analyze_mesh(&broken).is_watertight_manifold());

        let (repaired, summary) = repair_mesh(&broken).expect("repair");
        assert_eq!(summary.removed_degenerate_tris, 1);
        assert_eq!(summary.removed_duplicate_tris, 1);
        assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
        assert_eq!(repaired.indices.len(), 12);
    }

    #[test]
    fn repair_mesh_cancels_opposite_winding_duplicate_faces() {
        let (mut pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
        // Add a zero-thickness double-sided fin attached to edge (0, 1).
        let tip = pos.len() as u32;
        pos.push([5.0, -5.0, 0.0]);
        tris.push([0, 1, tip]);
        tris.push([0, tip, 1]); // opposite winding on exact same 3 vertices

        let broken = TriMesh::from_indexed(pos, tris).expect("double-sided fin");
        assert!(!analyze_mesh(&broken).is_watertight_manifold());

        let (repaired, summary) = repair_mesh(&broken).expect("repair");
        assert_eq!(summary.removed_duplicate_tris, 2);
        assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
        assert_eq!(repaired.indices.len(), 12);
    }

    #[test]
    fn repair_mesh_fixes_flipped_winding_and_inward_shell() {
        let (pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
        // Invert entire shell, then flip two faces back so local winding is also inconsistent.
        for tri in &mut tris {
            tri.swap(1, 2);
        }
        tris[0].swap(1, 2);
        tris[5].swap(1, 2);

        let broken = TriMesh::from_indexed(pos, tris).expect("flipped cube");
        assert!(!analyze_mesh(&broken).is_watertight_manifold());

        let (repaired, summary) = repair_mesh(&broken).expect("repair");
        assert!(summary.flipped_tris > 0);
        assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
        assert!(mesh_signed_volume(&repaired) > 999.0);
    }

    #[test]
    fn repair_mesh_open_shell_shifted_from_origin_does_not_invert() {
        // Outward-facing cube shifted far to +X/+Y/+Z with the +Z top face removed.
        // Without the +Z cap, the open signed volume relative to the origin is strongly negative!
        let (pos, mut tris) = closed_cube([1000.0, 1000.0, 1000.0], 10.0);
        // Remove the two +Z top triangles ([4, 5, 6] and [4, 6, 7]).
        tris.retain(|t| *t != [4, 5, 6] && *t != [4, 6, 7]);
        let broken = TriMesh::from_indexed(pos, tris).expect("shifted open cube");
        assert!(mesh_signed_volume(&broken) < 0.0, "precondition: open vol is negative");

        let (repaired, summary) = repair_mesh(&broken).expect("repair");
        assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
        assert_eq!(summary.filled_hole_tris, 2);
        assert!(
            (mesh_signed_volume(&repaired) - 1000.0).abs() < 1e-1,
            "expected +1000, got {}",
            mesh_signed_volume(&repaired)
        );
    }

    #[test]
    fn repair_mesh_fills_triangular_and_quad_holes() {
        // 3-gon hole: remove 1 triangle from a cube.
        let (pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
        tris.pop();
        let broken_tri = TriMesh::from_indexed(pos.clone(), tris).expect("tri hole");
        let (repaired_tri, sum_tri) = repair_mesh(&broken_tri).expect("repair tri hole");
        assert!(sum_tri.after.is_watertight_manifold(), "tri hole: {:?}", sum_tri.after);
        assert_eq!(sum_tri.filled_hole_tris, 1);
        assert!(mesh_signed_volume(&repaired_tri) > 999.0);

        // 4-gon hole: remove both triangles of the +Z face.
        let (_, mut tris2) = closed_cube([0.0, 0.0, 0.0], 10.0);
        tris2.retain(|t| *t != [4, 5, 6] && *t != [4, 6, 7]);
        let broken_quad = TriMesh::from_indexed(pos, tris2).expect("quad hole");
        let (repaired_quad, sum_quad) = repair_mesh(&broken_quad).expect("repair quad hole");
        assert!(sum_quad.after.is_watertight_manifold(), "quad hole: {:?}", sum_quad.after);
        assert_eq!(sum_quad.filled_hole_tris, 2);
        assert!(mesh_signed_volume(&repaired_quad) > 999.0);
    }

    #[test]
    fn repair_mesh_fills_ngon_hole() {
        // Build a 6-sided hexagonal prism with bottom cap closed and top 6-gon cap missing.
        let n = 6_usize;
        let r = 10.0_f32;
        let h = 10.0_f32;
        let mut pos = Vec::with_capacity(2 * n + 1);
        for i in 0..n {
            let a = (i as f32) * std::f32::consts::TAU / (n as f32);
            pos.push([r * a.cos(), r * a.sin(), 0.0]);
        }
        for i in 0..n {
            let a = (i as f32) * std::f32::consts::TAU / (n as f32);
            pos.push([r * a.cos(), r * a.sin(), h]);
        }
        let bot_center = pos.len() as u32;
        pos.push([0.0, 0.0, 0.0]);

        let mut tris = Vec::new();
        for i in 0..n {
            let j = (i + 1) % n;
            let b0 = i as u32;
            let b1 = j as u32;
            let t0 = (n + i) as u32;
            let t1 = (n + j) as u32;
            // Bottom cap (outward -Z).
            tris.push([bot_center, b1, b0]);
            // Side quads (outward radial).
            tris.push([b0, b1, t1]);
            tris.push([b0, t1, t0]);
        }

        let broken = TriMesh::from_indexed(pos, tris).expect("open hex prism");
        assert_eq!(analyze_mesh(&broken).boundary_edge_count, 6);

        let (repaired, summary) = repair_mesh(&broken).expect("repair hex prism");
        assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
        assert_eq!(summary.filled_hole_tris, 4);
        assert!(mesh_signed_volume(&repaired) > 2500.0);
    }

    #[test]
    fn repair_mesh_fills_non_convex_l_shaped_hole() {
        // Extrude a non-convex L-shaped 6-vertex polygon from Z=0 to Z=10,
        // close the bottom face, and leave the top L-shaped 6-gon open.
        let poly_2d: [[f32; 2]; 6] = [
            [0.0, 0.0],
            [20.0, 0.0],
            [20.0, 10.0],
            [10.0, 10.0],
            [10.0, 20.0],
            [0.0, 20.0],
        ];
        let mut pos = Vec::new();
        for &[x, y] in &poly_2d {
            pos.push([x, y, 0.0]);
        }
        for &[x, y] in &poly_2d {
            pos.push([x, y, 10.0]);
        }
        let mut tris = Vec::new();
        // Bottom L-shape (outward -Z): split into two rectangles [0,1,2,3] and [0,3,4,5].
        tris.push([0, 3, 2]);
        tris.push([0, 2, 1]);
        tris.push([0, 5, 4]);
        tris.push([0, 4, 3]);
        // Side walls (outward).
        for i in 0..6_u32 {
            let j = (i + 1) % 6;
            tris.push([i, j, j + 6]);
            tris.push([i, j + 6, i + 6]);
        }

        let broken = TriMesh::from_indexed(pos, tris).expect("open L-prism");
        assert_eq!(analyze_mesh(&broken).boundary_edge_count, 6);

        let (repaired, summary) = repair_mesh(&broken).expect("repair L-prism");
        assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
        assert_eq!(summary.filled_hole_tris, 4);
        // L-shape area = 20*10 + 10*10 = 300 mm², height = 10 mm => volume = 3000 mm³.
        assert!(
            (mesh_signed_volume(&repaired) - 3000.0).abs() < 1e-1,
            "expected 3000.0, got {}",
            mesh_signed_volume(&repaired)
        );
    }

    #[test]
    fn repair_mesh_decomposes_pinch_vertex_figure_eight_holes() {
        // Start with a cube whose +Z face is subdivided with a center vertex (8) into 4 triangles,
        // then remove two opposite triangles meeting only at the center pinch vertex (8):
        // hole 1: (4, 5, 8) and hole 2: (6, 7, 8). They share ONLY vertex 8!
        let (mut pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
        tris.retain(|t| *t != [4, 5, 6] && *t != [4, 6, 7]);
        let center = pos.len() as u32;
        pos.push([5.0, 5.0, 10.0]);
        // Keep only the two remaining top triangles: [5, 6, center] and [7, 4, center].
        tris.push([5, 6, center]);
        tris.push([7, 4, center]);

        let broken = TriMesh::from_indexed(pos, tris).expect("figure-eight pinch holes");
        assert_eq!(analyze_mesh(&broken).boundary_edge_count, 6);

        let (repaired, summary) = repair_mesh(&broken).expect("repair pinch holes");
        assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
        assert_eq!(summary.filled_hole_tris, 2);
        assert!((mesh_signed_volume(&repaired) - 1000.0).abs() < 1e-1);
    }

    #[test]
    fn repair_mesh_handles_non_manifold_fin() {
        let (mut pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
        // Attach an extra non-manifold fin triangle to edge (0, 1).
        let fin_tip = pos.len() as u32;
        pos.push([5.0, -5.0, 0.0]);
        tris.push([0, 1, fin_tip]);

        let broken = TriMesh::from_indexed(pos, tris).expect("fin mesh");
        assert_eq!(analyze_mesh(&broken).non_manifold_edge_count, 1);

        let (repaired, summary) = repair_mesh(&broken).expect("repair fin");
        assert_eq!(summary.removed_non_manifold_tris, 1);
        assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
        assert_eq!(repaired.indices.len(), 12);
    }

    #[test]
    fn collect_mesh_errors_extracts_open_flipped_non_manifold_and_degenerate() {
        // Cube with 1 missing face (4 boundary edges), 1 non-manifold fin, and 1 degenerate sliver.
        let (mut pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
        tris.retain(|t| *t != [4, 5, 6] && *t != [4, 6, 7]);
        let fin_tip = pos.len() as u32;
        pos.push([5.0, -5.0, 0.0]);
        tris.push([0, 1, fin_tip]);
        let mid = pos.len() as u32;
        pos.push([5.0, 0.0, 0.0]);
        tris.push([0, mid, 1]);

        let mesh = TriMesh::from_indexed(pos, tris).expect("broken mesh");
        let errs = collect_mesh_errors(&mesh);
        assert!(!errs.is_empty());
        assert!(errs.boundary_edges.len() >= 4);
        assert!(errs.non_manifold_edges.len() >= 1);
        assert_eq!(errs.degenerate_tris.len(), 1);
        assert!(errs.bounds().is_some());
    }
}
