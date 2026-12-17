//! Pure-Rust mesh validity diagnostics, manifold/winding checks, shell splitting, and mesh repair.

use std::collections::{HashMap, HashSet, VecDeque};

use rapier3d::glamx::DVec3;

use crate::model::{TriMesh, orthonormal_basis_f64};
use crate::{NestCraftError, Result};

/// Minimum triangle area (mm²) below which a triangle is considered degenerate.
const DEGENERATE_AREA_EPS: f64 = 1e-10;

/// Spatial welding tolerance in millimetres (`0.1 µm`).
const WELD_EPS: f64 = 1e-4;

/// Progressively coarser welding tolerances (mm) tried by [`repair_mesh`] when the finest
/// tolerance leaves holes or non-manifold edges (stubborn micro-cracks between shells).
const WELD_EPS_ESCALATION: [f64; 3] = [WELD_EPS, 1e-3, 1e-2];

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

fn build_edge_counts(mesh: &TriMesh, with_shells: bool) -> (HashMap<(u32, u32), EdgeCounts>, UnionFind, Vec<usize>) {
    let triangle_count = mesh.indices.len();
    let mut edges: HashMap<(u32, u32), EdgeCounts> = HashMap::with_capacity(triangle_count * 3 / 2);
    let mut edge_first_tri: HashMap<(u32, u32), usize> = if with_shells {
        HashMap::with_capacity(triangle_count * 3 / 2)
    } else {
        HashMap::new()
    };
    let mut uf = UnionFind::new(if with_shells { triangle_count } else { 0 });
    let mut degenerate_tris = Vec::new();

    for (tri_idx, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
        if i0 == i1
            || i1 == i2
            || i2 == i0
            || tri_area_sq(&mesh.positions, i0, i1, i2) <= DEGENERATE_AREA_EPS * DEGENERATE_AREA_EPS
        {
            degenerate_tris.push(tri_idx);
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
            if with_shells {
                if let Some(&other_tri) = edge_first_tri.get(&key) {
                    uf.union(tri_idx, other_tri);
                } else {
                    edge_first_tri.insert(key, tri_idx);
                }
            }
        }
    }
    (edges, uf, degenerate_tris)
}

/// Union triangles that share at least one undirected edge.
fn union_mesh_edges(indices: &[[u32; 3]]) -> UnionFind {
    let n_tris = indices.len();
    let mut edge_first_tri: HashMap<(u32, u32), usize> = HashMap::with_capacity(n_tris * 3 / 2);
    let mut uf = UnionFind::new(n_tris);
    for (tri_idx, &[i0, i1, i2]) in indices.iter().enumerate() {
        for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
            if a == b {
                continue;
            }
            let key = edge_key(a, b);
            if let Some(&other_tri) = edge_first_tri.get(&key) {
                uf.union(tri_idx, other_tri);
            } else {
                edge_first_tri.insert(key, tri_idx);
            }
        }
    }
    uf
}

/// Analyze `mesh` for watertightness, winding consistency, non-manifold edges,
/// degenerate triangles, and connected shell count.
pub fn analyze_mesh(mesh: &TriMesh) -> ManifoldReport {
    let (edges, mut uf, degenerate_tris) = build_edge_counts(mesh, true);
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

    ManifoldReport {
        triangle_count: mesh.indices.len(),
        vertex_count: mesh.positions.len(),
        shell_count: uf.count_components(),
        boundary_edge_count,
        non_manifold_edge_count,
        flipped_edge_count,
        degenerate_triangle_count: degenerate_tris.len(),
    }
}

/// Repair `mesh` if `auto_repair` is enabled and `analyze_mesh` reports defects.
pub(crate) fn repair_if_needed(mesh: TriMesh, auto_repair: bool) -> (TriMesh, ManifoldReport, bool) {
    let report = analyze_mesh(&mesh);
    if auto_repair && !report.is_watertight_manifold()
        && let Ok((repaired, summary)) = repair_mesh(&mesh)
    {
        return (repaired, summary.after, true);
    }
    (mesh, report, false)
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
    let (edges, _, degenerate_indices) = build_edge_counts(mesh, false);
    let degenerate_tris = degenerate_indices
        .into_iter()
        .map(|ti| {
            let [i0, i1, i2] = mesh.indices[ti];
            [
                mesh.positions.get(i0 as usize).copied().unwrap_or([0.0; 3]),
                mesh.positions.get(i1 as usize).copied().unwrap_or([0.0; 3]),
                mesh.positions.get(i2 as usize).copied().unwrap_or([0.0; 3]),
            ]
        })
        .collect();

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
    let mut uf = union_mesh_edges(&mesh.indices);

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

pub(crate) struct UnionFind {
    parent: Vec<usize>,
    rank: Vec<u8>,
}

impl UnionFind {
    pub(crate) fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
            rank: vec![0; n],
        }
    }

    pub(crate) fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }

    pub(crate) fn union(&mut self, a: usize, b: usize) {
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

    pub(crate) fn count_components(&mut self) -> usize {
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
    let defects = |r: &ManifoldReport| {
        r.boundary_edge_count + r.non_manifold_edge_count + r.flipped_edge_count + r.degenerate_triangle_count
    };
    let mut best: Option<(TriMesh, RepairSummary)> = None;
    let mut last_err = None;
    for eps in WELD_EPS_ESCALATION {
        match repair_mesh_with_weld(mesh, eps) {
            Ok((m, s)) => {
                let done = s.after.is_watertight_manifold();
                if best.as_ref().is_none_or(|(_, b)| defects(&s.after) < defects(&b.after)) {
                    best = Some((m, s));
                }
                if done {
                    break;
                }
            }
            Err(e) => last_err = Some(e),
        }
    }
    best.ok_or_else(|| last_err.unwrap_or_else(|| NestCraftError::InvalidInput("mesh repair failed".to_owned())))
}

fn repair_mesh_with_weld(mesh: &TriMesh, weld_eps: f64) -> Result<(TriMesh, RepairSummary)> {
    let before = analyze_mesh(mesh);

    // Pass 1: Boundary-safe vertex welding.
    let (mut positions, mut indices, welded_vertices) = weld_vertices_eps(&mesh.positions, &mesh.indices, weld_eps);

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

    // Pass 5b: Split any remaining non-manifold (bowtie/pinch) vertices into separate 2-manifold fans.
    split_non_manifold_vertices(&mut positions, &mut indices);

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
pub(crate) fn weld_vertices(positions: &[[f32; 3]], indices: &[[u32; 3]]) -> (Vec<[f32; 3]>, Vec<[u32; 3]>, usize) {
    weld_vertices_eps(positions, indices, WELD_EPS)
}

fn weld_vertices_eps(
    positions: &[[f32; 3]],
    indices: &[[u32; 3]],
    eps: f64,
) -> (Vec<[f32; 3]>, Vec<[u32; 3]>, usize) {
    let eps_sq = eps * eps;
    let inv_eps = 1.0 / eps;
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

/// Pass 3b: Split non-manifold (bowtie/pinch) vertices whose incident triangles form
/// multiple disconnected edge-adjacent fans, duplicating the vertex position per extra fan.
fn split_non_manifold_vertices(positions: &mut Vec<[f32; 3]>, indices: &mut [[u32; 3]]) -> usize {
    let orig_verts = positions.len();
    if orig_verts == 0 || indices.is_empty() {
        return 0;
    }

    let mut vert_tris: Vec<Vec<usize>> = vec![Vec::new(); orig_verts];
    for (ti, tri) in indices.iter().enumerate() {
        for &vi in tri {
            if let Some(list) = vert_tris.get_mut(vi as usize) {
                list.push(ti);
            }
        }
    }

    let mut splits = 0usize;
    for (vi, inc_tris) in vert_tris.iter().enumerate() {
        if inc_tris.len() <= 1 {
            continue;
        }
        let v_u32 = vi as u32;
        let n_inc = inc_tris.len();
        let mut visited = vec![false; n_inc];
        let mut fans: Vec<Vec<usize>> = Vec::new();

        for start in 0..n_inc {
            if visited[start] {
                continue;
            }
            visited[start] = true;
            let mut fan = vec![inc_tris[start]];
            let mut queue = VecDeque::new();
            queue.push_back(start);

            while let Some(cur) = queue.pop_front() {
                let cur_tri = indices[inc_tris[cur]];
                // Other two vertices of `cur_tri` besides `v_u32`.
                let mut cur_other = [u32::MAX; 2];
                let mut k = 0;
                for &u in &cur_tri {
                    if u != v_u32 && k < 2 {
                        cur_other[k] = u;
                        k += 1;
                    }
                }
                for next in 0..n_inc {
                    if visited[next] {
                        continue;
                    }
                    let next_tri = indices[inc_tris[next]];
                    let shares_edge = cur_other[..k].iter().any(|&o| next_tri.contains(&o));
                    if shares_edge {
                        visited[next] = true;
                        fan.push(inc_tris[next]);
                        queue.push_back(next);
                    }
                }
            }
            fans.push(fan);
        }

        if fans.len() <= 1 {
            continue;
        }
        let Some(&pos) = positions.get(vi) else {
            continue;
        };
        // Keep the first fan on `v_u32`; duplicate the vertex for each additional fan.
        for extra_fan in fans.iter().skip(1) {
            let new_vi = positions.len() as u32;
            positions.push(pos);
            for &ti in extra_fan {
                if let Some(tri) = indices.get_mut(ti) {
                    for slot in tri.iter_mut() {
                        if *slot == v_u32 {
                            *slot = new_vi;
                        }
                    }
                }
            }
            splits += 1;
        }
    }

    splits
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
    fill_holes_with_limit(positions, indices, MAX_HOLE_LOOP_VERTS)
}

/// Trace boundary loops (with pinch-vertex decomposition) and triangulate holes up to
/// `max_loop_verts` vertices per loop.
pub(crate) fn fill_holes_with_limit(
    positions: &mut Vec<[f32; 3]>,
    indices: &mut Vec<[u32; 3]>,
    max_loop_verts: usize,
) -> usize {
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
        if loop_verts.len() < 3 || loop_verts.len() > max_loop_verts {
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
    let in_vec = p_prev - p_curr;
    let in_n = DVec3::from_array(in_normal);

    let mut best_ei = candidates[0];
    let mut best_angle = f64::INFINITY;

    for &ei in candidates {
        let cand = boundary_edges[ei];
        let p_next = pos_f64(positions, cand.to);
        let out_vec = p_next - p_curr;

        // Average adjacent face normals to establish the local tangent plane.
        let avg_n = (in_n + DVec3::from_array(cand.adj_normal)).normalize_or_zero();
        let n = if avg_n.length() > 1e-9 { avg_n } else { in_n };

        // Project incoming and outgoing vectors onto the tangent plane.
        let in_proj = (in_vec - n * in_vec.dot(n)).normalize_or_zero();
        let out_proj = (out_vec - n * out_vec.dot(n)).normalize_or_zero();

        let sin_a = n.dot(in_proj.cross(out_proj));
        let cos_a = in_proj.dot(out_proj);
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
    let plane_n = if plane_n.length() > 1e-9 {
        plane_n
    } else {
        // Fallback to average of adjacent boundary face normals.
        let sum: DVec3 = loop_normals.iter().map(|&an| DVec3::from_array(an)).sum();
        let avg = sum.normalize_or_zero();
        if avg.length() > 1e-9 { avg } else { DVec3::Z }
    };

    let (u_arr, v_arr) = orthonormal_basis_f64(plane_n.to_array());
    let u_axis = DVec3::from_array(u_arr);
    let v_axis = DVec3::from_array(v_arr);
    let origin = pos_f64(positions, loop_verts[0]);

    let project_2d = |vi: u32| -> [f64; 2] {
        let d = pos_f64(positions, vi) - origin;
        [d.dot(u_axis), d.dot(v_axis)]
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
            let plane_dot = DVec3::from_array(tri_n).dot(plane_n);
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
            let n_prev = DVec3::from_array(active_normals[prev_i]);
            let n_curr = DVec3::from_array(active_normals[i]);
            let tri_nv = DVec3::from_array(tri_n);
            let dihedral_score = 0.5 * (tri_nv.dot(n_prev) + tri_nv.dot(n_curr));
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
            let sum: DVec3 = active_verts.iter().map(|&v| pos_f64(positions, v)).sum();
            let c64 = sum / (m as f64);
            let centroid_f32 = [c64.x as f32, c64.y as f32, c64.z as f32];
            let c_idx = positions.len() as u32;

            let mut star_ok = true;
            let mut fan_tris = Vec::with_capacity(m);
            let mut fan_edges = Vec::with_capacity(m);

            for i in 0..m {
                let va = active_verts[i];
                let vb = active_verts[(i + 1) % m];
                let pa = pos_f64(positions, va);
                let pb = pos_f64(positions, vb);
                let fan_n = (pa - c64).cross(pb - c64);
                let fan_len = fan_n.length();
                if fan_len <= 2.0 * DEGENERATE_AREA_EPS {
                    star_ok = false;
                    break;
                }
                if (fan_n / fan_len).dot(plane_n) <= 1e-6 {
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

            // Fallback for highly non-planar 3D holes where 2D projection & star-fan stall:
            // clip the shortest-diagonal non-degenerate ear that does not duplicate an existing edge.
            let mut best_3d_ear: Option<(usize, f64)> = None;
            for i in 0..m {
                let prev_i = (i + m - 1) % m;
                let next_i = (i + 1) % m;
                let vp = active_verts[prev_i];
                let vc = active_verts[i];
                let vn = active_verts[next_i];
                if vp == vn || vp == vc || vc == vn {
                    continue;
                }
                let diag = edge_key(vp, vn);
                if existing_edges.contains(&diag) || local_edges.contains(&diag) {
                    continue;
                }
                let p_prev = pos_f64(positions, vp);
                let p_curr = pos_f64(positions, vc);
                let p_next = pos_f64(positions, vn);
                let cross_len = (p_curr - p_prev).cross(p_next - p_prev).length();
                if cross_len <= 2.0 * DEGENERATE_AREA_EPS {
                    continue;
                }
                let diag_len_sq = (p_next - p_prev).length_squared();
                if best_3d_ear.is_none_or(|(_, best_d)| diag_len_sq < best_d) {
                    best_3d_ear = Some((i, diag_len_sq));
                }
            }
            if let Some((ear_i, _)) = best_3d_ear {
                let prev_i = (ear_i + m - 1) % m;
                let next_i = (ear_i + 1) % m;
                let vp = active_verts[prev_i];
                let vc = active_verts[ear_i];
                let vn = active_verts[next_i];
                let diag = edge_key(vp, vn);
                let p_prev = pos_f64(positions, vp);
                let p_curr = pos_f64(positions, vc);
                let p_next = pos_f64(positions, vn);
                let tri_n = (p_curr - p_prev)
                    .cross(p_next - p_prev)
                    .normalize_or_zero();
                added_tris.push([vp, vc, vn]);
                added_edges.push(diag);
                local_edges.insert(diag);
                active_normals[prev_i] = tri_n.to_array();
                active_verts.remove(ear_i);
                active_normals.remove(ear_i);
                continue;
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
    let n0 = DVec3::from_array(tri_unit_normal_f64(positions, t0[0], t0[1], t0[2]));
    let n1 = DVec3::from_array(tri_unit_normal_f64(positions, t1[0], t1[1], t1[2]));
    let ln = |i: usize| DVec3::from_array(loop_normals[i]);
    let internal_dihedral = n0.dot(n1);
    let boundary_align = if is_02_diag {
        n0.dot(ln(0)) + n0.dot(ln(1)) + n1.dot(ln(2)) + n1.dot(ln(3))
    } else {
        n0.dot(ln(1)) + n0.dot(ln(2)) + n1.dot(ln(3)) + n1.dot(ln(0))
    };
    let diag_len = (pos_f64(positions, t0[0]) - pos_f64(positions, t0[2])).length();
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
pub(crate) fn compact_mesh(positions: &[[f32; 3]], indices: &[[u32; 3]]) -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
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

fn pos_f64(positions: &[[f32; 3]], idx: u32) -> DVec3 {
    let p = positions.get(idx as usize).copied().unwrap_or([0.0; 3]);
    DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]))
}

fn tri_unit_normal_f64(positions: &[[f32; 3]], i0: u32, i1: u32, i2: u32) -> [f64; 3] {
    let (a, b, c) = (
        positions.get(i0 as usize).copied().unwrap_or([0.0; 3]),
        positions.get(i1 as usize).copied().unwrap_or([0.0; 3]),
        positions.get(i2 as usize).copied().unwrap_or([0.0; 3]),
    );
    crate::model::tri_unit_normal_f64(a, b, c).unwrap_or([0.0; 3])
}

fn tri_shape_quality(positions: &[[f32; 3]], i0: u32, i1: u32, i2: u32) -> f64 {
    let a = pos_f64(positions, i0);
    let b = pos_f64(positions, i1);
    let c = pos_f64(positions, i2);
    let ab = b - a;
    let bc = c - b;
    let ca = a - c;
    let area = 0.5 * ab.cross(c - a).length();
    let denom = ab.length_squared() + bc.length_squared() + ca.length_squared();
    if denom > 1e-15 {
        // Normalized to ~1.0 for an equilateral triangle (4 * sqrt(3) / 3 ≈ 2.3094).
        (4.0 * 3.0_f64.sqrt() * area / denom).clamp(0.0, 1.0)
    } else {
        0.0
    }
}

fn signed_tetra_vol6_f64(positions: &[[f32; 3]], i0: u32, i1: u32, i2: u32) -> f64 {
    let (a, b, c) = (
        positions.get(i0 as usize).copied().unwrap_or([0.0; 3]),
        positions.get(i1 as usize).copied().unwrap_or([0.0; 3]),
        positions.get(i2 as usize).copied().unwrap_or([0.0; 3]),
    );
    crate::model::signed_tetra_vol6(a, b, c)
}

fn newell_normal(positions: &[[f32; 3]], loop_verts: &[u32]) -> DVec3 {
    let mut n = DVec3::ZERO;
    let m = loop_verts.len();
    for i in 0..m {
        let p = pos_f64(positions, loop_verts[i]);
        let q = pos_f64(positions, loop_verts[(i + 1) % m]);
        n.x += (p.y - q.y) * (p.z + q.z);
        n.y += (p.z - q.z) * (p.x + q.x);
        n.z += (p.x - q.x) * (p.y + q.y);
    }
    n.normalize_or_zero()
}

fn cross2(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn point_in_tri_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    let eps = -1e-11;
    cross2(a, b, p) >= eps && cross2(b, c, p) >= eps && cross2(c, a, p) >= eps
}

#[cfg(test)]
#[path = "tests/manifold.rs"]
mod tests;
