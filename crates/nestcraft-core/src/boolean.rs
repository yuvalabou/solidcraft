//! Local AABB-filtered 3D triangle-mesh boolean operations (`Union`, `Difference`)
//! for NestCraft part labeling (extrude/emboss and subtract/engrave).
//!
//! Only triangles overlapping the tool's bounding box are split and classified;
//! all untouched triangles of the base part are copied verbatim without remeshing.

use std::collections::HashMap;

use crate::model::{Aabb, TriMesh, aabbs_overlap, tri_aabb};
use crate::Result;

/// Supported 3D mesh boolean operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BooleanOp {
    /// `part ∪ tool` (clean single-shell emboss/extrude).
    Union,
    /// `part \ tool` (engrave/subtract).
    Difference,
}

/// Fast watertight shell merge: appends `tool` triangles directly onto `part` without
/// cutting intersecting faces. Standard for SLS slicers when adding raised text.
pub fn merge_meshes_fast(part: &TriMesh, tool: &TriMesh) -> Result<TriMesh> {
    let mut positions = Vec::with_capacity(part.positions.len() + tool.positions.len());
    let mut indices = Vec::with_capacity(part.indices.len() + tool.indices.len());
    positions.extend_from_slice(&part.positions);
    indices.extend_from_slice(&part.indices);
    let offset = positions.len() as u32;
    positions.extend_from_slice(&tool.positions);
    for &[a, b, c] in &tool.indices {
        indices.push([a + offset, b + offset, c + offset]);
    }
    TriMesh::from_indexed(positions, indices)
}

/// Perform a local AABB-filtered boolean operation between `part` and `tool`.
///
/// Triangles of `part` whose AABB does not overlap `tool.bounds` are preserved verbatim.
pub fn mesh_boolean_local(part: &TriMesh, tool: &TriMesh, op: BooleanOp) -> Result<TriMesh> {
    let pad = 1e-3_f32;
    let tool_aabb: Aabb = [
        [tool.bounds[0][0] - pad, tool.bounds[0][1] - pad, tool.bounds[0][2] - pad],
        [tool.bounds[1][0] + pad, tool.bounds[1][1] + pad, tool.bounds[1][2] + pad],
    ];

    let mut untouched_part: Vec<usize> = Vec::new();
    let mut local_part: Vec<usize> = Vec::new();
    let mut local_part_aabbs: Vec<Aabb> = Vec::new();

    for (ti, &[a, b, c]) in part.indices.iter().enumerate() {
        let ta = tri_aabb(
            part.positions[a as usize],
            part.positions[b as usize],
            part.positions[c as usize],
        );
        if aabbs_overlap(ta, tool_aabb) {
            local_part.push(ti);
            local_part_aabbs.push(ta);
        } else {
            untouched_part.push(ti);
        }
    }

    if local_part.is_empty() {
        return match op {
            BooleanOp::Difference => Ok(part.clone()),
            BooleanOp::Union => merge_meshes_fast(part, tool),
        };
    }

    let tool_aabbs: Vec<Aabb> = tool
        .indices
        .iter()
        .map(|&[a, b, c]| {
            tri_aabb(
                tool.positions[a as usize],
                tool.positions[b as usize],
                tool.positions[c as usize],
            )
        })
        .collect();

    // Collect intersection segments for each local part triangle and each tool triangle.
    let mut part_segs: Vec<Vec<([f32; 3], [f32; 3])>> = vec![Vec::new(); local_part.len()];
    let mut tool_segs: Vec<Vec<([f32; 3], [f32; 3])>> = vec![Vec::new(); tool.indices.len()];

    for (li, &pi) in local_part.iter().enumerate() {
        let pa = local_part_aabbs[li];
        let pt = part.indices[pi];
        let p0 = part.positions[pt[0] as usize];
        let p1 = part.positions[pt[1] as usize];
        let p2 = part.positions[pt[2] as usize];

        for (ti, &ta) in tool_aabbs.iter().enumerate() {
            if !aabbs_overlap(pa, ta) {
                continue;
            }
            let tt = tool.indices[ti];
            let q0 = tool.positions[tt[0] as usize];
            let q1 = tool.positions[tt[1] as usize];
            let q2 = tool.positions[tt[2] as usize];

            if let Some((s0, s1)) = tri_tri_intersect_segment_f64([p0, p1, p2], [q0, q1, q2])
                && dist_sq_3d(s0, s1) > 1e-12
            {
                part_segs[li].push((s0, s1));
                tool_segs[ti].push((s0, s1));
            }
        }
    }

    let part_bvh = RayBvh::build(part);
    let tool_bvh = RayBvh::build(tool);

    let mut out_tris: Vec<[[f32; 3]; 3]> =
        Vec::with_capacity(untouched_part.len() + local_part.len() * 4 + tool.indices.len() * 2);

    // 1. Copy all untouched part triangles verbatim.
    for &pi in &untouched_part {
        let t = part.indices[pi];
        out_tris.push([
            part.positions[t[0] as usize],
            part.positions[t[1] as usize],
            part.positions[t[2] as usize],
        ]);
    }

    // 2. Split and classify local part triangles against `tool`.
    for (li, &pi) in local_part.iter().enumerate() {
        let t = part.indices[pi];
        let tri = [
            part.positions[t[0] as usize],
            part.positions[t[1] as usize],
            part.positions[t[2] as usize],
        ];
        let subs = split_triangle_by_segments(tri, &part_segs[li]);
        for sub in subs {
            let c = tri_centroid(sub);
            let inside_tool = tool_bvh.point_inside(tool, c);
            // Both Union and Difference keep part surface that is OUTSIDE tool.
            if !inside_tool {
                out_tris.push(sub);
            }
        }
    }

    // 3. Split and classify tool triangles against `part`.
    for (ti, &t) in tool.indices.iter().enumerate() {
        let tri = [
            tool.positions[t[0] as usize],
            tool.positions[t[1] as usize],
            tool.positions[t[2] as usize],
        ];
        let subs = split_triangle_by_segments(tri, &tool_segs[ti]);
        for sub in subs {
            let c = tri_centroid(sub);
            let inside_part = part_bvh.point_inside(part, c);
            match op {
                BooleanOp::Difference => {
                    // Keep tool surface INSIDE part with flipped winding (cavity walls).
                    if inside_part {
                        out_tris.push([sub[0], sub[2], sub[1]]);
                    }
                }
                BooleanOp::Union => {
                    // Keep tool surface OUTSIDE part with original outward winding.
                    if !inside_part {
                        out_tris.push(sub);
                    }
                }
            }
        }
    }

    weld_triangles_to_mesh(&out_tris, 1e-4)
}

/// Ray-casting BVH over a [`TriMesh`] for fast `O(log N)` surface hit & point-in-mesh queries.
pub(crate) struct RayBvh {
    nodes: Vec<BvhNode>,
    tri_order: Vec<usize>,
}

struct BvhNode {
    bounds: Aabb,
    left_or_first: usize,
    right: usize,
    count: usize, // 0 = internal node (left = left_or_first, right = right)
}

impl RayBvh {
    pub(crate) fn build(mesh: &TriMesh) -> Self {
        let n = mesh.indices.len();
        let mut tri_order: Vec<usize> = (0..n).collect();
        let tri_aabbs: Vec<Aabb> = mesh
            .indices
            .iter()
            .map(|&[a, b, c]| {
                tri_aabb(
                    mesh.positions[a as usize],
                    mesh.positions[b as usize],
                    mesh.positions[c as usize],
                )
            })
            .collect();
        let tri_centers: Vec<[f32; 3]> = tri_aabbs
            .iter()
            .map(|b| {
                [
                    0.5 * (b[0][0] + b[1][0]),
                    0.5 * (b[0][1] + b[1][1]),
                    0.5 * (b[0][2] + b[1][2]),
                ]
            })
            .collect();

        let mut nodes = Vec::with_capacity((n / 4).max(1));
        if n > 0 {
            build_bvh_node(&mut nodes, &mut tri_order, &tri_aabbs, &tri_centers, 0, n);
        }
        Self { nodes, tri_order }
    }

    /// Closest forward ray hit `t > 0` along `(origin, dir)` returning `(t, tri_index)`.
    pub(crate) fn ray_closest_hit(
        &self,
        mesh: &TriMesh,
        origin: [f32; 3],
        dir: [f32; 3],
    ) -> Option<(f32, usize)> {
        if self.nodes.is_empty() {
            return None;
        }
        let inv_dir = [safe_inv(dir[0]), safe_inv(dir[1]), safe_inv(dir[2])];
        let mut best_t = f32::INFINITY;
        let mut best_tri = None;
        let mut stack = [0usize; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let ni = stack[sp];
            let node = &self.nodes[ni];
            if !ray_aabb_hit(origin, inv_dir, node.bounds, best_t) {
                continue;
            }
            if node.count > 0 {
                let end = node.left_or_first + node.count;
                for &ti in &self.tri_order[node.left_or_first..end] {
                    let [a, b, c] = mesh.indices[ti];
                    if let Some(t) = ray_tri_hit(
                        origin,
                        dir,
                        mesh.positions[a as usize],
                        mesh.positions[b as usize],
                        mesh.positions[c as usize],
                    ) && t < best_t
                    {
                        best_t = t;
                        best_tri = Some(ti);
                    }
                }
            } else if sp + 2 <= stack.len() {
                stack[sp] = node.left_or_first;
                stack[sp + 1] = node.right;
                sp += 2;
            }
        }
        best_tri.map(|ti| (best_t, ti))
    }

    /// Robust point-in-mesh test using majority vote across 3 non-axis-aligned rays.
    pub(crate) fn point_inside(&self, mesh: &TriMesh, point: [f32; 3]) -> bool {
        if self.nodes.is_empty() {
            return false;
        }
        let b = mesh.bounds;
        if point[0] < b[0][0] - 1e-4
            || point[0] > b[1][0] + 1e-4
            || point[1] < b[0][1] - 1e-4
            || point[1] > b[1][1] + 1e-4
            || point[2] < b[0][2] - 1e-4
            || point[2] > b[1][2] + 1e-4
        {
            return false;
        }
        // Three irrational-like unit ray directions to avoid edge/vertex grazing degeneracies.
        const DIRS: [[f32; 3]; 3] = [
            [0.731_055_3, 0.517_262_8, 0.444_972_5],
            [-0.389_012_4, 0.812_401_5, 0.434_364_7],
            [0.412_310_6, -0.319_438_3, 0.853_199_4],
        ];
        let mut inside_votes = 0u32;
        for &dir in &DIRS {
            if self.ray_hit_count(mesh, point, dir) % 2 == 1 {
                inside_votes += 1;
            }
        }
        inside_votes >= 2
    }

    fn ray_hit_count(&self, mesh: &TriMesh, origin: [f32; 3], dir: [f32; 3]) -> usize {
        let inv_dir = [safe_inv(dir[0]), safe_inv(dir[1]), safe_inv(dir[2])];
        let mut hits = 0usize;
        let mut stack = [0usize; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let ni = stack[sp];
            let node = &self.nodes[ni];
            if !ray_aabb_hit(origin, inv_dir, node.bounds, f32::INFINITY) {
                continue;
            }
            if node.count > 0 {
                let end = node.left_or_first + node.count;
                for &ti in &self.tri_order[node.left_or_first..end] {
                    let [a, b, c] = mesh.indices[ti];
                    if ray_tri_hit(
                        origin,
                        dir,
                        mesh.positions[a as usize],
                        mesh.positions[b as usize],
                        mesh.positions[c as usize],
                    )
                    .is_some()
                    {
                        hits += 1;
                    }
                }
            } else if sp + 2 <= stack.len() {
                stack[sp] = node.left_or_first;
                stack[sp + 1] = node.right;
                sp += 2;
            }
        }
        hits
    }
}

fn build_bvh_node(
    nodes: &mut Vec<BvhNode>,
    tri_order: &mut [usize],
    tri_aabbs: &[Aabb],
    tri_centers: &[[f32; 3]],
    start: usize,
    end: usize,
) -> usize {
    let mut bounds = [[f32::INFINITY; 3], [f32::NEG_INFINITY; 3]];
    for &ti in &tri_order[start..end] {
        let b = tri_aabbs[ti];
        for k in 0..3 {
            bounds[0][k] = bounds[0][k].min(b[0][k]);
            bounds[1][k] = bounds[1][k].max(b[1][k]);
        }
    }
    let count = end - start;
    let idx = nodes.len();
    nodes.push(BvhNode {
        bounds,
        left_or_first: start,
        right: 0,
        count,
    });
    if count <= 8 {
        return idx;
    }
    let ext = [
        bounds[1][0] - bounds[0][0],
        bounds[1][1] - bounds[0][1],
        bounds[1][2] - bounds[0][2],
    ];
    let axis = if ext[0] >= ext[1] && ext[0] >= ext[2] {
        0
    } else if ext[1] >= ext[2] {
        1
    } else {
        2
    };
    let mid = start + count / 2;
    tri_order[start..end].select_nth_unstable_by(mid - start, |&a, &b| {
        tri_centers[a][axis].total_cmp(&tri_centers[b][axis])
    });

    let left_idx = build_bvh_node(nodes, tri_order, tri_aabbs, tri_centers, start, mid);
    let right_idx = build_bvh_node(nodes, tri_order, tri_aabbs, tri_centers, mid, end);
    nodes[idx].left_or_first = left_idx;
    nodes[idx].right = right_idx;
    nodes[idx].count = 0;
    idx
}

#[inline]
fn safe_inv(v: f32) -> f32 {
    if v.abs() < 1e-12 {
        if v.is_sign_negative() { -1e12 } else { 1e12 }
    } else {
        1.0 / v
    }
}

#[inline]
fn ray_aabb_hit(origin: [f32; 3], inv_dir: [f32; 3], bounds: Aabb, max_t: f32) -> bool {
    let mut tmin = 0.0_f32;
    let mut tmax = max_t;
    for k in 0..3 {
        let t1 = (bounds[0][k] - origin[k]) * inv_dir[k];
        let t2 = (bounds[1][k] - origin[k]) * inv_dir[k];
        tmin = tmin.max(t1.min(t2));
        tmax = tmax.min(t1.max(t2));
        if tmax < tmin {
            return false;
        }
    }
    tmax >= 0.0
}

/// Möller–Trumbore ray-triangle intersection (forward `t > 1e-6`).
#[inline]
fn ray_tri_hit(
    origin: [f32; 3],
    dir: [f32; 3],
    a: [f32; 3],
    b: [f32; 3],
    c: [f32; 3],
) -> Option<f32> {
    let e1 = sub3(b, a);
    let e2 = sub3(c, a);
    let h = cross3(dir, e2);
    let det = dot3(e1, h);
    if det.abs() < 1e-10 {
        return None;
    }
    let inv_det = 1.0 / det;
    let s = sub3(origin, a);
    let u = inv_det * dot3(s, h);
    if !(-1e-6..=1.0 + 1e-6).contains(&u) {
        return None;
    }
    let q = cross3(s, e1);
    let v = inv_det * dot3(dir, q);
    if v < -1e-6 || u + v > 1.0 + 1e-6 {
        return None;
    }
    let t = inv_det * dot3(e2, q);
    (t > 1e-6).then_some(t)
}

// ---------------------------------------------------------------------------
// Conforming 2D Triangle Subdivision by Intersection Segments
// ---------------------------------------------------------------------------

/// Split a single 3D triangle `tri` along all coplanar intersection segments `segs`,
/// producing a conforming set of sub-triangles with the same orientation as `tri`.
fn split_triangle_by_segments(
    tri: [[f32; 3]; 3],
    segs: &[([f32; 3], [f32; 3])],
) -> Vec<[[f32; 3]; 3]> {
    if segs.is_empty() {
        return vec![tri];
    }

    let origin = tri[0];
    let e1 = sub3(tri[1], tri[0]);
    let e2 = sub3(tri[2], tri[0]);
    let normal = cross3(e1, e2);
    let n_len = len3(normal);
    if n_len < 1e-10 {
        return vec![tri];
    }
    let u_len = len3(e1);
    if u_len < 1e-10 {
        return vec![tri];
    }
    let u_dir = scale3(e1, 1.0 / u_len);
    let n_dir = scale3(normal, 1.0 / n_len);
    let v_dir = cross3(n_dir, u_dir);

    let to_2d = |p: [f32; 3]| -> [f64; 2] {
        let d = sub3(p, origin);
        [f64::from(dot3(d, u_dir)), f64::from(dot3(d, v_dir))]
    };

    // Build 2D segments and pre-split at pairwise 2D intersections so no segments cross.
    let mut segs_2d: Vec<([f64; 2], [f64; 2])> = Vec::with_capacity(segs.len());
    for &(s0, s1) in segs {
        let a = to_2d(s0);
        let b = to_2d(s1);
        if dist_sq_2d(a, b) > 1e-12 {
            segs_2d.push((a, b));
        }
    }
    if segs_2d.is_empty() {
        return vec![tri];
    }
    let atomic_segs = split_crossing_segments_2d(&segs_2d);

    let mut mesh2d = LocalTri2D::new(to_2d(tri[0]), to_2d(tri[1]), to_2d(tri[2]), tri);

    for (a, b) in atomic_segs {
        let ia = mesh2d.insert_point(a, origin, u_dir, v_dir);
        let ib = mesh2d.insert_point(b, origin, u_dir, v_dir);
        if let (Some(va), Some(vb)) = (ia, ib)
            && va != vb
        {
            mesh2d.enforce_edge(va, vb);
        }
    }

    mesh2d.extract_3d_tris()
}

struct LocalTri2D {
    pts_2d: Vec<[f64; 2]>,
    pts_3d: Vec<[f32; 3]>,
    tris: Vec<[usize; 3]>,
}

impl LocalTri2D {
    fn new(a2: [f64; 2], b2: [f64; 2], c2: [f64; 2], tri3: [[f32; 3]; 3]) -> Self {
        Self {
            pts_2d: vec![a2, b2, c2],
            pts_3d: vec![tri3[0], tri3[1], tri3[2]],
            tris: vec![[0, 1, 2]],
        }
    }

    fn find_existing_vertex(&self, p: [f64; 2]) -> Option<usize> {
        let eps2 = 1e-8;
        for (i, &q) in self.pts_2d.iter().enumerate() {
            if dist_sq_2d(p, q) <= eps2 {
                return Some(i);
            }
        }
        None
    }

    fn add_vertex(&mut self, p: [f64; 2], origin: [f32; 3], u_dir: [f32; 3], v_dir: [f32; 3]) -> usize {
        let idx = self.pts_2d.len();
        self.pts_2d.push(p);
        let px = p[0] as f32;
        let py = p[1] as f32;
        self.pts_3d.push([
            origin[0] + u_dir[0] * px + v_dir[0] * py,
            origin[1] + u_dir[1] * px + v_dir[1] * py,
            origin[2] + u_dir[2] * px + v_dir[2] * py,
        ]);
        idx
    }

    fn insert_point(
        &mut self,
        p: [f64; 2],
        origin: [f32; 3],
        u_dir: [f32; 3],
        v_dir: [f32; 3],
    ) -> Option<usize> {
        if let Some(existing) = self.find_existing_vertex(p) {
            return Some(existing);
        }

        // 1. Check if `p` lies on any existing triangle edge (split all incident triangles 1->2).
        let edge_tol = 1e-4;
        let mut hit_edge: Option<(usize, usize)> = None;
        for &[a, b, c] in &self.tris {
            for (u, v) in [(a, b), (b, c), (c, a)] {
                if point_on_segment_strict(p, self.pts_2d[u], self.pts_2d[v], edge_tol) {
                    hit_edge = Some((u, v));
                    break;
                }
            }
            if hit_edge.is_some() {
                break;
            }
        }

        if let Some((eu, ev)) = hit_edge {
            let vi = self.add_vertex(p, origin, u_dir, v_dir);
            let mut next_tris = Vec::with_capacity(self.tris.len() + 2);
            for &[a, b, c] in &self.tris {
                if (a == eu && b == ev) || (a == ev && b == eu) {
                    next_tris.push([a, vi, c]);
                    next_tris.push([vi, b, c]);
                } else if (b == eu && c == ev) || (b == ev && c == eu) {
                    next_tris.push([a, b, vi]);
                    next_tris.push([a, vi, c]);
                } else if (c == eu && a == ev) || (c == ev && a == eu) {
                    next_tris.push([a, b, vi]);
                    next_tris.push([vi, b, c]);
                } else {
                    next_tris.push([a, b, c]);
                }
            }
            self.tris = next_tris;
            return Some(vi);
        }

        // 2. Check if `p` lies strictly inside a triangle (split 1->3).
        for ti in 0..self.tris.len() {
            let [a, b, c] = self.tris[ti];
            if point_in_tri_2d_f64(p, self.pts_2d[a], self.pts_2d[b], self.pts_2d[c]) {
                let vi = self.add_vertex(p, origin, u_dir, v_dir);
                self.tris.swap_remove(ti);
                self.tris.push([a, b, vi]);
                self.tris.push([b, c, vi]);
                self.tris.push([c, a, vi]);
                return Some(vi);
            }
        }

        None
    }

    fn has_edge(&self, u: usize, v: usize) -> bool {
        self.tris.iter().any(|&[a, b, c]| {
            (a == u && b == v)
                || (b == u && a == v)
                || (b == u && c == v)
                || (c == u && b == v)
                || (c == u && a == v)
                || (a == u && c == v)
        })
    }

    /// Enforce that segment `(va, vb)` exists as an edge in the conforming triangulation
    /// by removing all triangles whose interiors are crossed by `(va, vb)` and re-triangulating
    /// the left and right cavity halves.
    fn enforce_edge(&mut self, va: usize, vb: usize) {
        self.enforce_edge_depth(va, vb, 0);
    }

    fn enforce_edge_depth(&mut self, va: usize, vb: usize, depth: usize) {
        if va == vb || depth > 32 || self.has_edge(va, vb) {
            return;
        }
        let pa = self.pts_2d[va];
        let pb = self.pts_2d[vb];

        // If any existing vertex lies strictly on segment (va, vb), split recursively at it.
        for vk in 0..self.pts_2d.len() {
            if vk == va || vk == vb {
                continue;
            }
            if point_on_segment_strict(self.pts_2d[vk], pa, pb, 1e-5) {
                self.enforce_edge_depth(va, vk, depth + 1);
                self.enforce_edge_depth(vk, vb, depth + 1);
                return;
            }
        }

        // Find all triangles strictly crossed by segment (va, vb).
        let mut crossed_indices: Vec<usize> = Vec::new();
        for (ti, &[a, b, c]) in self.tris.iter().enumerate() {
            let edges = [(a, b), (b, c), (c, a)];
            let mut crosses = false;
            for (u, v) in edges {
                if u == va || u == vb || v == va || v == vb {
                    continue;
                }
                if segments_properly_intersect(pa, pb, self.pts_2d[u], self.pts_2d[v]) {
                    crosses = true;
                    break;
                }
            }
            if crosses {
                crossed_indices.push(ti);
            }
        }

        if crossed_indices.is_empty() {
            return;
        }

        // Collect directed boundary edges of the union of crossed triangles.
        let mut edge_counts: HashMap<(usize, usize), usize> = HashMap::new();
        for &ti in &crossed_indices {
            let [a, b, c] = self.tris[ti];
            for (u, v) in [(a, b), (b, c), (c, a)] {
                *edge_counts.entry((u, v)).or_insert(0) += 1;
            }
        }

        let mut next_map: HashMap<usize, usize> = HashMap::new();
        for (&(u, v), &cnt) in &edge_counts {
            if cnt == 1 && edge_counts.get(&(v, u)).copied().unwrap_or(0) == 0 {
                next_map.insert(u, v);
            }
        }

        // Walk the boundary CCW from va -> ... -> vb (right chain) and vb -> ... -> va (left chain).
        let mut right_chain = vec![va];
        let mut cur = va;
        let mut guard = next_map.len() + 2;
        while cur != vb && guard > 0 {
            guard -= 1;
            let Some(&nxt) = next_map.get(&cur) else {
                return;
            };
            right_chain.push(nxt);
            cur = nxt;
        }
        if cur != vb {
            return;
        }

        let mut left_chain = vec![vb];
        cur = vb;
        guard = next_map.len() + 2;
        while cur != va && guard > 0 {
            guard -= 1;
            let Some(&nxt) = next_map.get(&cur) else {
                return;
            };
            left_chain.push(nxt);
            cur = nxt;
        }
        if cur != va {
            return;
        }

        let Some(right_tris) = ear_clip_cavity(&self.pts_2d, &right_chain) else {
            return;
        };
        let Some(left_tris) = ear_clip_cavity(&self.pts_2d, &left_chain) else {
            return;
        };

        // Remove crossed triangles (descending order) and insert new ones.
        crossed_indices.sort_unstable_by(|a, b| b.cmp(a));
        for ti in crossed_indices {
            self.tris.swap_remove(ti);
        }
        self.tris.extend(right_tris);
        self.tris.extend(left_tris);
    }

    fn extract_3d_tris(&self) -> Vec<[[f32; 3]; 3]> {
        let mut out = Vec::with_capacity(self.tris.len());
        for &[a, b, c] in &self.tris {
            let p0 = self.pts_3d[a];
            let p1 = self.pts_3d[b];
            let p2 = self.pts_3d[c];
            if len3(cross3(sub3(p1, p0), sub3(p2, p0))) > 1e-10 {
                out.push([p0, p1, p2]);
            }
        }
        out
    }
}

fn split_crossing_segments_2d(segs: &[([f64; 2], [f64; 2])]) -> Vec<([f64; 2], [f64; 2])> {
    let n = segs.len();
    let mut splits: Vec<Vec<f64>> = vec![vec![0.0, 1.0]; n];
    for i in 0..n {
        let (a0, a1) = segs[i];
        for j in (i + 1)..n {
            let (b0, b1) = segs[j];
            if let Some((t, u)) = segment_intersection_params(a0, a1, b0, b1) {
                if t > 1e-6 && t < 1.0 - 1e-6 {
                    splits[i].push(t);
                }
                if u > 1e-6 && u < 1.0 - 1e-6 {
                    splits[j].push(u);
                }
            }
        }
    }

    let mut out = Vec::with_capacity(n);
    for (i, &(a, b)) in segs.iter().enumerate() {
        splits[i].sort_by(f64::total_cmp);
        splits[i].dedup_by(|x, y| (*x - *y).abs() < 1e-6);
        for w in splits[i].windows(2) {
            let t0 = w[0];
            let t1 = w[1];
            let p0 = [a[0] + (b[0] - a[0]) * t0, a[1] + (b[1] - a[1]) * t0];
            let p1 = [a[0] + (b[0] - a[0]) * t1, a[1] + (b[1] - a[1]) * t1];
            if dist_sq_2d(p0, p1) > 1e-12 {
                out.push((p0, p1));
            }
        }
    }
    out
}

fn segment_intersection_params(
    a: [f64; 2],
    b: [f64; 2],
    c: [f64; 2],
    d: [f64; 2],
) -> Option<(f64, f64)> {
    let r = [b[0] - a[0], b[1] - a[1]];
    let s = [d[0] - c[0], d[1] - c[1]];
    let denom = r[0] * s[1] - r[1] * s[0];
    if denom.abs() < 1e-12 {
        return None;
    }
    let qp = [c[0] - a[0], c[1] - a[1]];
    let t = (qp[0] * s[1] - qp[1] * s[0]) / denom;
    let u = (qp[0] * r[1] - qp[1] * r[0]) / denom;
    if (-1e-6..=1.0 + 1e-6).contains(&t) && (-1e-6..=1.0 + 1e-6).contains(&u) {
        Some((t.clamp(0.0, 1.0), u.clamp(0.0, 1.0)))
    } else {
        None
    }
}

fn segments_properly_intersect(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    if let Some((t, u)) = segment_intersection_params(a, b, c, d) {
        t > 1e-5 && t < 1.0 - 1e-5 && u > 1e-5 && u < 1.0 - 1e-5
    } else {
        false
    }
}

fn point_on_segment_strict(p: [f64; 2], a: [f64; 2], b: [f64; 2], tol: f64) -> bool {
    let ab = [b[0] - a[0], b[1] - a[1]];
    let len2 = ab[0] * ab[0] + ab[1] * ab[1];
    if len2 < 1e-14 {
        return false;
    }
    let ap = [p[0] - a[0], p[1] - a[1]];
    let t = (ap[0] * ab[0] + ap[1] * ab[1]) / len2;
    if t <= 1e-5 || t >= 1.0 - 1e-5 {
        return false;
    }
    let proj = [a[0] + ab[0] * t, a[1] + ab[1] * t];
    dist_sq_2d(p, proj) <= tol * tol
}

fn point_in_tri_2d_f64(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    let c1 = cross2d(a, b, p);
    let c2 = cross2d(b, c, p);
    let c3 = cross2d(c, a, p);
    let scale = dist_sq_2d(a, b).max(dist_sq_2d(b, c)).max(dist_sq_2d(c, a)).sqrt().max(1.0);
    let eps = -1e-6 * scale;
    (c1 >= eps && c2 >= eps && c3 >= eps) || (c1 <= -eps && c2 <= -eps && c3 <= -eps)
}

/// High-precision `f64` triangle-triangle intersection segment.
fn tri_tri_intersect_segment_f64(
    t1: [[f32; 3]; 3],
    t2: [[f32; 3]; 3],
) -> Option<([f32; 3], [f32; 3])> {
    let a = [
        [f64::from(t1[0][0]), f64::from(t1[0][1]), f64::from(t1[0][2])],
        [f64::from(t1[1][0]), f64::from(t1[1][1]), f64::from(t1[1][2])],
        [f64::from(t1[2][0]), f64::from(t1[2][1]), f64::from(t1[2][2])],
    ];
    let b = [
        [f64::from(t2[0][0]), f64::from(t2[0][1]), f64::from(t2[0][2])],
        [f64::from(t2[1][0]), f64::from(t2[1][1]), f64::from(t2[1][2])],
        [f64::from(t2[2][0]), f64::from(t2[2][1]), f64::from(t2[2][2])],
    ];
    let mut pts = [[0.0_f64; 3]; 2];
    let mut count = 0usize;
    let mut push_pt = |p: [f64; 3]| -> Option<([f32; 3], [f32; 3])> {
        if count == 0 {
            pts[0] = p;
            count = 1;
        } else if count == 1 {
            let dx = p[0] - pts[0][0];
            let dy = p[1] - pts[0][1];
            let dz = p[2] - pts[0][2];
            if dx * dx + dy * dy + dz * dz > 1e-12 {
                pts[1] = p;
                count = 2;
                return Some((
                    [pts[0][0] as f32, pts[0][1] as f32, pts[0][2] as f32],
                    [pts[1][0] as f32, pts[1][1] as f32, pts[1][2] as f32],
                ));
            }
        }
        None
    };

    for i in 0..3 {
        if let Some(p) = seg_tri_hit_f64(a[i], a[(i + 1) % 3], b)
            && let Some(seg) = push_pt(p)
        {
            return Some(seg);
        }
    }
    for i in 0..3 {
        if let Some(p) = seg_tri_hit_f64(b[i], b[(i + 1) % 3], a)
            && let Some(seg) = push_pt(p)
        {
            return Some(seg);
        }
    }
    None
}

fn seg_tri_hit_f64(p0: [f64; 3], p1: [f64; 3], tri: [[f64; 3]; 3]) -> Option<[f64; 3]> {
    let dir = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let e1 = [tri[1][0] - tri[0][0], tri[1][1] - tri[0][1], tri[1][2] - tri[0][2]];
    let e2 = [tri[2][0] - tri[0][0], tri[2][1] - tri[0][1], tri[2][2] - tri[0][2]];
    let h = [
        dir[1] * e2[2] - dir[2] * e2[1],
        dir[2] * e2[0] - dir[0] * e2[2],
        dir[0] * e2[1] - dir[1] * e2[0],
    ];
    let det = e1[0] * h[0] + e1[1] * h[1] + e1[2] * h[2];
    if det.abs() < 1e-12 {
        return None;
    }
    let inv = 1.0 / det;
    let s = [p0[0] - tri[0][0], p0[1] - tri[0][1], p0[2] - tri[0][2]];
    let u = inv * (s[0] * h[0] + s[1] * h[1] + s[2] * h[2]);
    if !(-1e-7..=1.0 + 1e-7).contains(&u) {
        return None;
    }
    let q = [
        s[1] * e1[2] - s[2] * e1[1],
        s[2] * e1[0] - s[0] * e1[2],
        s[0] * e1[1] - s[1] * e1[0],
    ];
    let v = inv * (dir[0] * q[0] + dir[1] * q[1] + dir[2] * q[2]);
    if v < -1e-7 || u + v > 1.0 + 1e-7 {
        return None;
    }
    let t = inv * (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]);
    if (-1e-7..=1.0 + 1e-7).contains(&t) {
        let tc = t.clamp(0.0, 1.0);
        Some([p0[0] + dir[0] * tc, p0[1] + dir[1] * tc, p0[2] + dir[2] * tc])
    } else {
        None
    }
}

fn ear_clip_cavity(pts: &[[f64; 2]], ring: &[usize]) -> Option<Vec<[usize; 3]>> {
    if ring.len() < 3 {
        return None;
    }
    let mut rem = ring.to_vec();
    let mut tris = Vec::with_capacity(rem.len().saturating_sub(2));
    let mut guard = rem.len() * rem.len() + 16;

    while rem.len() > 3 {
        if guard == 0 {
            return None;
        }
        guard -= 1;
        let n = rem.len();
        let mut clipped = false;
        for i in 0..n {
            let prev = rem[(i + n - 1) % n];
            let curr = rem[i];
            let next = rem[(i + 1) % n];
            if prev == curr || curr == next || prev == next {
                rem.remove(i);
                clipped = true;
                break;
            }
            let a = pts[prev];
            let b = pts[curr];
            let c = pts[next];
            if cross2d(a, b, c) <= 1e-12 {
                continue;
            }
            let mut contains = false;
            for (k, &vk) in rem.iter().enumerate() {
                if k == (i + n - 1) % n || k == i || k == (i + 1) % n {
                    continue;
                }
                if vk == prev || vk == curr || vk == next {
                    continue;
                }
                if point_in_tri_2d_f64(pts[vk], a, b, c) {
                    contains = true;
                    break;
                }
            }
            if !contains {
                tris.push([prev, curr, next]);
                rem.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            return None;
        }
    }
    if rem.len() == 3 {
        let [a, b, c] = [rem[0], rem[1], rem[2]];
        if a != b && b != c && c != a && cross2d(pts[a], pts[b], pts[c]).abs() > 1e-12 {
            tris.push([a, b, c]);
        }
    }
    Some(tris)
}

fn weld_triangles_to_mesh(tris: &[[[f32; 3]; 3]], eps: f32) -> Result<TriMesh> {
    let inv = 1.0 / eps.max(1e-6);
    let mut grid: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(tris.len());
    let mut indices: Vec<[u32; 3]> = Vec::with_capacity(tris.len());
    let eps2 = eps * eps;

    let mut intern = |p: [f32; 3]| -> u32 {
        let cx = (p[0] * inv).round() as i64;
        let cy = (p[1] * inv).round() as i64;
        let cz = (p[2] * inv).round() as i64;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(bucket) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                        for &vi in bucket {
                            if dist_sq_3d(positions[vi as usize], p) <= eps2 {
                                return vi;
                            }
                        }
                    }
                }
            }
        }
        let vi = positions.len() as u32;
        positions.push(p);
        grid.entry((cx, cy, cz)).or_default().push(vi);
        vi
    };

    for &[p0, p1, p2] in tris {
        let a = intern(p0);
        let b = intern(p1);
        let c = intern(p2);
        if a != b && b != c && c != a {
            indices.push([a, b, c]);
        }
    }
    TriMesh::from_indexed(positions, indices)
}

#[inline]
fn cross2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

#[inline]
fn dist_sq_2d(a: [f64; 2], b: [f64; 2]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    dx * dx + dy * dy
}

#[inline]
fn sub3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn dot3(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn len3(v: [f32; 3]) -> f32 {
    dot3(v, v).sqrt()
}

#[inline]
fn scale3(v: [f32; 3], s: f32) -> [f32; 3] {
    [v[0] * s, v[1] * s, v[2] * s]
}

#[inline]
fn dist_sq_3d(a: [f32; 3], b: [f32; 3]) -> f32 {
    let d = sub3(a, b);
    dot3(d, d)
}

#[inline]
fn tri_centroid(tri: [[f32; 3]; 3]) -> [f32; 3] {
    [
        (tri[0][0] + tri[1][0] + tri[2][0]) / 3.0,
        (tri[0][1] + tri[1][1] + tri[2][1]) / 3.0,
        (tri[0][2] + tri[1][2] + tri[2][2]) / 3.0,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::manifold::analyze_mesh;

    fn make_box(min: [f32; 3], max: [f32; 3]) -> TriMesh {
        let [x0, y0, z0] = min;
        let [x1, y1, z1] = max;
        let positions = vec![
            [x0, y0, z0],
            [x1, y0, z0],
            [x1, y1, z0],
            [x0, y1, z0],
            [x0, y0, z1],
            [x1, y0, z1],
            [x1, y1, z1],
            [x0, y1, z1],
        ];
        let indices = vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [2, 3, 7],
            [2, 7, 6],
            [1, 2, 6],
            [1, 6, 5],
            [3, 0, 4],
            [3, 4, 7],
        ];
        TriMesh::from_indexed(positions, indices).unwrap()
    }

    #[test]
    fn boolean_difference_box_pocket_is_watertight_and_reduces_volume() {
        let base = make_box([0.0, 0.0, 0.0], [40.0, 40.0, 10.0]);
        let tool = make_box([15.0, 15.0, 8.0], [25.0, 25.0, 11.0]);
        let res = mesh_boolean_local(&base, &tool, BooleanOp::Difference).unwrap();
        let report = analyze_mesh(&res);
        assert!(
            report.is_watertight_manifold(),
            "difference result must be watertight manifold: {report:?}"
        );
        // Expected volume: 40*40*10 - 10*10*2 = 16000 - 200 = 15800 mm³
        assert!(
            (res.volume_mm3 - 15_800.0).abs() < 5.0,
            "volume {} != 15800",
            res.volume_mm3
        );
    }

    #[test]
    fn boolean_union_box_boss_is_watertight_and_increases_volume() {
        let base = make_box([0.0, 0.0, 0.0], [40.0, 40.0, 10.0]);
        let tool = make_box([15.0, 15.0, 9.0], [25.0, 25.0, 12.0]);
        let res = mesh_boolean_local(&base, &tool, BooleanOp::Union).unwrap();
        let report = analyze_mesh(&res);
        assert!(
            report.is_watertight_manifold(),
            "union result must be watertight manifold: {report:?}"
        );
        // Expected volume: 40*40*10 + 10*10*2 = 16200 mm³
        assert!(
            (res.volume_mm3 - 16_200.0).abs() < 5.0,
            "volume {} != 16200",
            res.volume_mm3
        );
    }
}
