//! 3D triangle-mesh boolean operations (`Union`, `Difference`, `Intersection`)
//! for NestCraft part editing and 3D part labeling.
//!
//! Uses BVH-accelerated triangle-triangle intersection with coplanar 2D overlap
//! clipping, conforming per-triangle subdivision, and coplanar-aware ray-casting
//! classification. Triangles outside the overlapping AABB region are copied
//! verbatim without remeshing.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};

use rayon::prelude::*;

use crate::manifold::{ManifoldReport, analyze_mesh, repair_mesh};
use crate::model::{Aabb, TriMesh, aabbs_overlap, tri_aabb};
use crate::{NestCraftError, Result};

/// Supported 3D mesh boolean operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BooleanOp {
    /// `part ∪ tool` (clean single-shell union / emboss).
    Union,
    /// `part \ tool` (subtract / engrave).
    Difference,
    /// `part ∩ tool` (common overlapping volume).
    Intersection,
}

impl BooleanOp {
    /// Short suffix label used when naming resulting parts.
    pub fn suffix(self) -> &'static str {
        match self {
            Self::Union => "Union",
            Self::Difference => "Subtracted",
            Self::Intersection => "Intersect",
        }
    }

    /// Human-readable operation verb for status messages.
    pub fn display_name(self) -> &'static str {
        match self {
            Self::Union => "Union",
            Self::Difference => "Subtract",
            Self::Intersection => "Intersect",
        }
    }
}

/// Configuration options for [`mesh_boolean_multi`].
#[derive(Debug, Clone, Copy)]
pub struct BooleanOptions {
    /// Automatically run [`repair_mesh`] if the raw boolean output is not watertight manifold.
    pub auto_repair: bool,
}

impl Default for BooleanOptions {
    fn default() -> Self {
        Self { auto_repair: true }
    }
}

/// Output of [`mesh_boolean_multi`] including manifold diagnostics.
#[derive(Debug, Clone)]
pub struct BooleanResult {
    /// Resulting welded triangle mesh.
    pub mesh: TriMesh,
    /// Manifold validation report on the final mesh.
    pub report: ManifoldReport,
    /// Whether automatic mesh repair was applied.
    pub repaired: bool,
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

/// Perform a 3D mesh boolean operation between `part` and `tool`.
///
/// Alias of [`mesh_boolean_local`]; triangles outside the overlapping AABB are
/// preserved verbatim (for `Union` / `Difference`) or discarded (for `Intersection`).
pub fn mesh_boolean(part: &TriMesh, tool: &TriMesh, op: BooleanOp) -> Result<TriMesh> {
    mesh_boolean_local(part, tool, op)
}

/// Fold a boolean operation across a `target` mesh and one or more `tools` sequentially.
///
/// For `Union` this computes `target ∪ tool_0 ∪ tool_1 ...`;
/// for `Difference` this computes `((target \ tool_0) \ tool_1) ...`;
/// for `Intersection` this computes `((target ∩ tool_0) ∩ tool_1) ...`.
pub fn mesh_boolean_multi(
    target: &TriMesh,
    tools: &[&TriMesh],
    op: BooleanOp,
    options: BooleanOptions,
    progress: Option<&dyn Fn(usize, usize)>,
    cancel: Option<&AtomicBool>,
) -> Result<BooleanResult> {
    if tools.is_empty() {
        return Err(NestCraftError::InvalidInput(
            "Select at least one tool mesh for boolean operation".to_owned(),
        ));
    }

    let total = tools.len();
    let mut acc = target.clone();
    for (idx, tool) in tools.iter().enumerate() {
        if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
            return Err(NestCraftError::InvalidInput("Boolean operation cancelled".to_owned()));
        }
        acc = mesh_boolean_local(&acc, tool, op)?;
        if let Some(cb) = progress {
            cb(idx + 1, total);
        }
    }

    let mut report = analyze_mesh(&acc);
    let mut repaired = false;
    if options.auto_repair && !report.is_watertight_manifold()
        && let Ok((fixed, _summary)) = repair_mesh(&acc)
    {
        let fixed_report = analyze_mesh(&fixed);
        // Keep the repaired mesh if it is watertight or has fewer defects.
        if fixed_report.is_watertight_manifold()
            || fixed_report.boundary_edge_count <= report.boundary_edge_count
        {
            acc = fixed;
            report = fixed_report;
            repaired = true;
        }
    }

    Ok(BooleanResult {
        mesh: acc,
        report,
        repaired,
    })
}

/// Perform a local AABB-filtered boolean operation between `part` and `tool`.
///
/// Triangles outside the overlapping AABB region are preserved verbatim (when kept
/// by `op`) without remeshing.
pub fn mesh_boolean_local(part: &TriMesh, tool: &TriMesh, op: BooleanOp) -> Result<TriMesh> {
    let pad = 1e-3_f32;
    let tool_aabb: Aabb = [
        [tool.bounds[0][0] - pad, tool.bounds[0][1] - pad, tool.bounds[0][2] - pad],
        [tool.bounds[1][0] + pad, tool.bounds[1][1] + pad, tool.bounds[1][2] + pad],
    ];
    let part_aabb: Aabb = [
        [part.bounds[0][0] - pad, part.bounds[0][1] - pad, part.bounds[0][2] - pad],
        [part.bounds[1][0] + pad, part.bounds[1][1] + pad, part.bounds[1][2] + pad],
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

    let mut untouched_tool: Vec<usize> = Vec::new();
    let mut local_tool: Vec<usize> = Vec::new();
    for (ti, &[a, b, c]) in tool.indices.iter().enumerate() {
        let ta = tri_aabb(
            tool.positions[a as usize],
            tool.positions[b as usize],
            tool.positions[c as usize],
        );
        if aabbs_overlap(ta, part_aabb) {
            local_tool.push(ti);
        } else {
            untouched_tool.push(ti);
        }
    }

    if local_part.is_empty() || local_tool.is_empty() {
        return match op {
            BooleanOp::Difference => Ok(part.clone()),
            BooleanOp::Union => merge_meshes_fast(part, tool),
            BooleanOp::Intersection => Err(NestCraftError::InvalidInput(
                "Selected parts do not intersect (empty result)".to_owned(),
            )),
        };
    }

    let part_bvh = RayBvh::build(part);
    let tool_bvh = RayBvh::build(tool);

    // Collect intersection segments for each local part triangle and each overlapping tool triangle
    // using BVH AABB culling (parallelized on larger meshes).
    let collect_for_local_part = |li: usize| -> (Vec<([f32; 3], [f32; 3])>, Vec<(usize, ([f32; 3], [f32; 3]))>) {
        let pi = local_part[li];
        let pa = local_part_aabbs[li];
        let padded_pa = [
            [pa[0][0] - 1e-4, pa[0][1] - 1e-4, pa[0][2] - 1e-4],
            [pa[1][0] + 1e-4, pa[1][1] + 1e-4, pa[1][2] + 1e-4],
        ];
        let pt = part.indices[pi];
        let tri_p = [
            part.positions[pt[0] as usize],
            part.positions[pt[1] as usize],
            part.positions[pt[2] as usize],
        ];

        let mut candidates = Vec::new();
        tool_bvh.query_aabb(padded_pa, &mut candidates);

        let mut p_segs = Vec::new();
        let mut t_segs = Vec::new();

        for ti in candidates {
            let tt = tool.indices[ti];
            let tri_q = [
                tool.positions[tt[0] as usize],
                tool.positions[tt[1] as usize],
                tool.positions[tt[2] as usize],
            ];
            let ta = tri_aabb(tri_q[0], tri_q[1], tri_q[2]);
            if !aabbs_overlap(padded_pa, ta) {
                continue;
            }

            if let Some((cp_p, cp_q)) = tri_tri_intersect_coplanar_f64(tri_p, tri_q) {
                p_segs.extend(cp_p);
                for seg in cp_q {
                    t_segs.push((ti, seg));
                }
            } else if let Some((s0, s1)) = tri_tri_intersect_segment_f64(tri_p, tri_q)
                && dist_sq_3d(s0, s1) > 1e-12
            {
                p_segs.push((s0, s1));
                t_segs.push((ti, (s0, s1)));
            }
        }
        (p_segs, t_segs)
    };

    let pair_results: Vec<_> = if local_part.len() >= 128 {
        (0..local_part.len())
            .into_par_iter()
            .map(collect_for_local_part)
            .collect()
    } else {
        (0..local_part.len()).map(collect_for_local_part).collect()
    };

    let mut part_segs: Vec<Vec<([f32; 3], [f32; 3])>> = Vec::with_capacity(local_part.len());
    let mut tool_segs: Vec<Vec<([f32; 3], [f32; 3])>> = vec![Vec::new(); tool.indices.len()];
    for (p_segs, t_segs) in pair_results {
        part_segs.push(p_segs);
        for (ti, seg) in t_segs {
            tool_segs[ti].push(seg);
        }
    }

    let mut out_tris: Vec<[[f32; 3]; 3]> = Vec::with_capacity(
        untouched_part.len() + untouched_tool.len() + local_part.len() * 4 + local_tool.len() * 2,
    );

    // 1. Copy untouched triangles verbatim according to `op`.
    if matches!(op, BooleanOp::Union | BooleanOp::Difference) {
        for &pi in &untouched_part {
            let t = part.indices[pi];
            out_tris.push([
                part.positions[t[0] as usize],
                part.positions[t[1] as usize],
                part.positions[t[2] as usize],
            ]);
        }
    }
    if matches!(op, BooleanOp::Union) {
        for &ti in &untouched_tool {
            let t = tool.indices[ti];
            out_tris.push([
                tool.positions[t[0] as usize],
                tool.positions[t[1] as usize],
                tool.positions[t[2] as usize],
            ]);
        }
    }

    // 2. Split and classify local part triangles against `tool`.
    let classify_part_tri = |li: usize| -> Vec<[[f32; 3]; 3]> {
        let pi = local_part[li];
        let t = part.indices[pi];
        let tri = [
            part.positions[t[0] as usize],
            part.positions[t[1] as usize],
            part.positions[t[2] as usize],
        ];
        let n_p = tri_unit_normal(tri);
        let subs = split_triangle_by_segments(tri, &part_segs[li]);
        let mut kept = Vec::with_capacity(subs.len());
        for sub in subs {
            let c = tri_centroid(sub);
            let keep = if let Some(same_orient) =
                n_p.and_then(|n| tool_bvh.find_coplanar_hit(tool, c, n, 1e-4))
            {
                match op {
                    BooleanOp::Union | BooleanOp::Intersection => same_orient,
                    BooleanOp::Difference => !same_orient,
                }
            } else {
                let inside_tool = tool_bvh.point_inside(tool, c);
                match op {
                    BooleanOp::Union | BooleanOp::Difference => !inside_tool,
                    BooleanOp::Intersection => inside_tool,
                }
            };
            if keep {
                kept.push(sub);
            }
        }
        kept
    };

    if local_part.len() >= 128 {
        let chunks: Vec<_> = (0..local_part.len())
            .into_par_iter()
            .map(classify_part_tri)
            .collect();
        for chunk in chunks {
            out_tris.extend(chunk);
        }
    } else {
        for li in 0..local_part.len() {
            out_tris.extend(classify_part_tri(li));
        }
    }

    // 3. Split and classify local tool triangles against `part`.
    let classify_tool_tri = |ti: usize| -> Vec<[[f32; 3]; 3]> {
        let t = tool.indices[ti];
        let tri = [
            tool.positions[t[0] as usize],
            tool.positions[t[1] as usize],
            tool.positions[t[2] as usize],
        ];
        let n_t = tri_unit_normal(tri);
        let subs = split_triangle_by_segments(tri, &tool_segs[ti]);
        let mut kept = Vec::with_capacity(subs.len());
        for sub in subs {
            let c = tri_centroid(sub);
            // Coplanar overlaps are already resolved deterministically on `part`'s pass.
            if n_t
                .and_then(|n| part_bvh.find_coplanar_hit(part, c, n, 1e-4))
                .is_some()
            {
                continue;
            }
            let inside_part = part_bvh.point_inside(part, c);
            match op {
                BooleanOp::Difference => {
                    // Keep tool surface INSIDE part with flipped winding (cavity walls).
                    if inside_part {
                        kept.push([sub[0], sub[2], sub[1]]);
                    }
                }
                BooleanOp::Union => {
                    // Keep tool surface OUTSIDE part with original outward winding.
                    if !inside_part {
                        kept.push(sub);
                    }
                }
                BooleanOp::Intersection => {
                    // Keep tool surface INSIDE part with original outward winding.
                    if inside_part {
                        kept.push(sub);
                    }
                }
            }
        }
        kept
    };

    if local_tool.len() >= 128 {
        let chunks: Vec<_> = local_tool
            .par_iter()
            .copied()
            .map(classify_tool_tri)
            .collect();
        for chunk in chunks {
            out_tris.extend(chunk);
        }
    } else {
        for &ti in &local_tool {
            out_tris.extend(classify_tool_tri(ti));
        }
    }

    if out_tris.is_empty() {
        return Err(NestCraftError::InvalidInput(
            "Boolean operation produced an empty mesh".to_owned(),
        ));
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

    /// Collect all triangle indices whose BVH leaf bounds overlap `query`.
    pub(crate) fn query_aabb(&self, query: Aabb, out: &mut Vec<usize>) {
        if self.nodes.is_empty() {
            return;
        }
        let mut stack = [0usize; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let ni = stack[sp];
            let node = &self.nodes[ni];
            if !aabbs_overlap(node.bounds, query) {
                continue;
            }
            if node.count > 0 {
                let end = node.left_or_first + node.count;
                out.extend_from_slice(&self.tri_order[node.left_or_first..end]);
            } else if sp + 2 <= stack.len() {
                stack[sp] = node.left_or_first;
                stack[sp + 1] = node.right;
                sp += 2;
            }
        }
    }

    /// Check if `point` lies on a triangle of `mesh` whose plane is coplanar with `(point, normal)`.
    ///
    /// Returns `Some(true)` if the matching triangle has the same normal orientation (`dot > 0`),
    /// `Some(false)` if opposite orientation (`dot < 0`), or `None` if no coplanar triangle covers `point`.
    pub(crate) fn find_coplanar_hit(
        &self,
        mesh: &TriMesh,
        point: [f32; 3],
        normal: [f32; 3],
        eps: f32,
    ) -> Option<bool> {
        if self.nodes.is_empty() {
            return None;
        }
        let query: Aabb = [
            [point[0] - eps, point[1] - eps, point[2] - eps],
            [point[0] + eps, point[1] + eps, point[2] + eps],
        ];
        let mut stack = [0usize; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let ni = stack[sp];
            let node = &self.nodes[ni];
            if !aabbs_overlap(node.bounds, query) {
                continue;
            }
            if node.count > 0 {
                let end = node.left_or_first + node.count;
                for &ti in &self.tri_order[node.left_or_first..end] {
                    let [a, b, c] = mesh.indices[ti];
                    let p0 = mesh.positions[a as usize];
                    let p1 = mesh.positions[b as usize];
                    let p2 = mesh.positions[c as usize];
                    let e1 = sub3(p1, p0);
                    let e2 = sub3(p2, p0);
                    let n = cross3(e1, e2);
                    let n_len = len3(n);
                    if n_len < 1e-10 {
                        continue;
                    }
                    let n_unit = scale3(n, 1.0 / n_len);
                    let dn = dot3(normal, n_unit);
                    if dn.abs() < 0.9995 {
                        continue;
                    }
                    let plane_dist = dot3(sub3(point, p0), n_unit).abs();
                    if plane_dist > eps {
                        continue;
                    }
                    if point_in_tri_3d_coplanar(point, p0, p1, p2) {
                        return Some(dn > 0.0);
                    }
                }
            } else if sp + 2 <= stack.len() {
                stack[sp] = node.left_or_first;
                stack[sp + 1] = node.right;
                sp += 2;
            }
        }
        None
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

/// Detect coplanar triangles `t1` and `t2` and extract 2D overlap boundary segments
/// to split both triangles conformingly.
///
/// Returns `Some((segs_for_t1, segs_for_t2))` when `t1` and `t2` are coplanar (even if
/// they do not overlap, so the caller skips non-coplanar edge-triangle intersection),
/// or `None` when the triangles are not coplanar.
fn tri_tri_intersect_coplanar_f64(
    t1: [[f32; 3]; 3],
    t2: [[f32; 3]; 3],
) -> Option<(Vec<([f32; 3], [f32; 3])>, Vec<([f32; 3], [f32; 3])>)> {
    let to64 = |p: [f32; 3]| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])];
    let a = [to64(t1[0]), to64(t1[1]), to64(t1[2])];
    let b = [to64(t2[0]), to64(t2[1]), to64(t2[2])];

    let e1 = sub3_f64(a[1], a[0]);
    let e2 = sub3_f64(a[2], a[0]);
    let n1 = cross3_f64(e1, e2);
    let n1_len = len3_f64(n1);
    if n1_len < 1e-12 {
        return None;
    }
    let n1_u = scale3_f64(n1, 1.0 / n1_len);

    let n2 = cross3_f64(sub3_f64(b[1], b[0]), sub3_f64(b[2], b[0]));
    let n2_len = len3_f64(n2);
    if n2_len < 1e-12 {
        return None;
    }
    let n2_u = scale3_f64(n2, 1.0 / n2_len);

    if dot3_f64(n1_u, n2_u).abs() < 0.9995 {
        return None;
    }
    for &bk in &b {
        if dot3_f64(sub3_f64(bk, a[0]), n1_u).abs() > 1e-4 {
            return None;
        }
    }

    let u_len = len3_f64(e1);
    if u_len < 1e-12 {
        return Some((Vec::new(), Vec::new()));
    }
    let u_dir = scale3_f64(e1, 1.0 / u_len);
    let v_dir = cross3_f64(n1_u, u_dir);
    let origin = a[0];

    let proj = |p: [f64; 3]| -> [f64; 2] {
        let d = sub3_f64(p, origin);
        [dot3_f64(d, u_dir), dot3_f64(d, v_dir)]
    };
    let lift = |p: [f64; 2]| -> [f32; 3] {
        [
            (origin[0] + u_dir[0] * p[0] + v_dir[0] * p[1]) as f32,
            (origin[1] + u_dir[1] * p[0] + v_dir[1] * p[1]) as f32,
            (origin[2] + u_dir[2] * p[0] + v_dir[2] * p[1]) as f32,
        ]
    };

    let mut a2 = [proj(a[0]), proj(a[1]), proj(a[2])];
    let mut b2 = [proj(b[0]), proj(b[1]), proj(b[2])];
    if cross2d(a2[0], a2[1], a2[2]) < 0.0 {
        a2.swap(1, 2);
    }
    if cross2d(b2[0], b2[1], b2[2]) < 0.0 {
        b2.swap(1, 2);
    }

    let mut segs_on_t1 = Vec::new();
    for i in 0..3 {
        if let Some((p0, p1)) = clip_segment_to_ccw_tri_2d(b2[i], b2[(i + 1) % 3], a2)
            && dist_sq_2d(p0, p1) > 1e-12
        {
            segs_on_t1.push((lift(p0), lift(p1)));
        }
    }

    let mut segs_on_t2 = Vec::new();
    for i in 0..3 {
        if let Some((p0, p1)) = clip_segment_to_ccw_tri_2d(a2[i], a2[(i + 1) % 3], b2)
            && dist_sq_2d(p0, p1) > 1e-12
        {
            segs_on_t2.push((lift(p0), lift(p1)));
        }
    }

    Some((segs_on_t1, segs_on_t2))
}

/// Clip a 2D segment `(p0, p1)` against a CCW triangle `tri` using Cyrus–Beck half-plane clipping.
fn clip_segment_to_ccw_tri_2d(
    p0: [f64; 2],
    p1: [f64; 2],
    tri: [[f64; 2]; 3],
) -> Option<([f64; 2], [f64; 2])> {
    let mut t_enter = 0.0_f64;
    let mut t_leave = 1.0_f64;
    let dx = p1[0] - p0[0];
    let dy = p1[1] - p0[1];

    for i in 0..3 {
        let a = tri[i];
        let b = tri[(i + 1) % 3];
        // Inward normal for CCW edge a -> b is (-(b.y - a.y), b.x - a.x).
        let nx = -(b[1] - a[1]);
        let ny = b[0] - a[0];
        let num = nx * (p0[0] - a[0]) + ny * (p0[1] - a[1]);
        let den = nx * dx + ny * dy;
        if den.abs() < 1e-14 {
            if num < -1e-7 {
                return None;
            }
        } else {
            let t = -num / den;
            if den > 0.0 {
                // Entering half-plane
                t_enter = t_enter.max(t);
            } else {
                // Leaving half-plane
                t_leave = t_leave.min(t);
            }
            if t_enter > t_leave + 1e-7 {
                return None;
            }
        }
    }

    let t0 = t_enter.clamp(0.0, 1.0);
    let t1 = t_leave.clamp(0.0, 1.0);
    if t1 <= t0 + 1e-7 {
        return None;
    }
    Some(([p0[0] + dx * t0, p0[1] + dy * t0], [p0[0] + dx * t1, p0[1] + dy * t1]))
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

#[inline]
fn tri_unit_normal(tri: [[f32; 3]; 3]) -> Option<[f32; 3]> {
    let n = cross3(sub3(tri[1], tri[0]), sub3(tri[2], tri[0]));
    let l = len3(n);
    (l > 1e-10).then(|| scale3(n, 1.0 / l))
}

fn point_in_tri_3d_coplanar(p: [f32; 3], a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> bool {
    let to64 = |q: [f32; 3]| [f64::from(q[0]), f64::from(q[1]), f64::from(q[2])];
    let p = to64(p);
    let a = to64(a);
    let b = to64(b);
    let c = to64(c);
    let v0 = sub3_f64(b, a);
    let v1 = sub3_f64(c, a);
    let v2 = sub3_f64(p, a);
    let d00 = dot3_f64(v0, v0);
    let d01 = dot3_f64(v0, v1);
    let d11 = dot3_f64(v1, v1);
    let d20 = dot3_f64(v2, v0);
    let d21 = dot3_f64(v2, v1);
    let denom = d00 * d11 - d01 * d01;
    if denom.abs() < 1e-18 {
        return false;
    }
    let v = (d11 * d20 - d01 * d21) / denom;
    let w = (d00 * d21 - d01 * d20) / denom;
    let u = 1.0 - v - w;
    u >= -1e-4 && v >= -1e-4 && w >= -1e-4
}

#[inline]
fn sub3_f64(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn dot3_f64(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross3_f64(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn len3_f64(v: [f64; 3]) -> f64 {
    dot3_f64(v, v).sqrt()
}

#[inline]
fn scale3_f64(v: [f64; 3], s: f64) -> [f64; 3] {
    [v[0] * s, v[1] * s, v[2] * s]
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

    #[test]
    fn boolean_intersection_overlapping_boxes_is_watertight_with_exact_volume() {
        let a = make_box([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let b = make_box([5.0, 2.0, 3.0], [15.0, 12.0, 13.0]);
        let res = mesh_boolean(&a, &b, BooleanOp::Intersection).unwrap();
        let report = analyze_mesh(&res);
        assert!(
            report.is_watertight_manifold(),
            "intersection result must be watertight manifold: {report:?}"
        );
        // Overlap box: [5..10] x [2..10] x [3..10] = 5 * 8 * 7 = 280 mm³
        assert!(
            (res.volume_mm3 - 280.0).abs() < 2.0,
            "volume {} != 280",
            res.volume_mm3
        );
    }

    #[test]
    fn boolean_coplanar_z0_union_difference_intersection() {
        // Two overlapping boxes resting on exact Z=0 and sharing top Z=10, Y=0, Y=10 faces.
        let a = make_box([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let b = make_box([5.0, 0.0, 0.0], [15.0, 10.0, 10.0]);

        let u = mesh_boolean(&a, &b, BooleanOp::Union).unwrap();
        let ru = analyze_mesh(&u);
        assert!(ru.is_watertight_manifold(), "coplanar union: {ru:?}");
        assert!((u.volume_mm3 - 1500.0).abs() < 2.0, "union vol {}", u.volume_mm3);

        let d = mesh_boolean(&a, &b, BooleanOp::Difference).unwrap();
        let rd = analyze_mesh(&d);
        assert!(rd.is_watertight_manifold(), "coplanar diff: {rd:?}");
        assert!((d.volume_mm3 - 500.0).abs() < 2.0, "diff vol {}", d.volume_mm3);

        let i = mesh_boolean(&a, &b, BooleanOp::Intersection).unwrap();
        let ri = analyze_mesh(&i);
        assert!(ri.is_watertight_manifold(), "coplanar intersect: {ri:?}");
        assert!((i.volume_mm3 - 500.0).abs() < 2.0, "intersect vol {}", i.volume_mm3);
    }

    #[test]
    fn boolean_touching_face_union_removes_internal_wall() {
        let a = make_box([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let b = make_box([10.0, 0.0, 0.0], [20.0, 10.0, 10.0]);

        let u = mesh_boolean(&a, &b, BooleanOp::Union).unwrap();
        let ru = analyze_mesh(&u);
        assert!(ru.is_watertight_manifold(), "touching union: {ru:?}");
        assert!((u.volume_mm3 - 2000.0).abs() < 2.0, "touching union vol {}", u.volume_mm3);

        let d = mesh_boolean(&a, &b, BooleanOp::Difference).unwrap();
        let rd = analyze_mesh(&d);
        assert!(rd.is_watertight_manifold(), "touching diff: {rd:?}");
        assert!((d.volume_mm3 - 1000.0).abs() < 2.0, "touching diff vol {}", d.volume_mm3);

        assert!(
            mesh_boolean(&a, &b, BooleanOp::Intersection).is_err(),
            "touching faces with zero overlap volume must return error"
        );
    }

    #[test]
    fn boolean_multi_tool_difference_cuts_multiple_pockets() {
        let base = make_box([0.0, 0.0, 0.0], [40.0, 20.0, 10.0]); // 8000 mm³
        let t1 = make_box([5.0, 5.0, 8.0], [15.0, 15.0, 12.0]); // cuts 10*10*2 = 200 mm³
        let t2 = make_box([25.0, 5.0, 8.0], [35.0, 15.0, 12.0]); // cuts 10*10*2 = 200 mm³
        let res = mesh_boolean_multi(
            &base,
            &[&t1, &t2],
            BooleanOp::Difference,
            BooleanOptions::default(),
            None,
            None,
        )
        .unwrap();
        assert!(
            res.report.is_watertight_manifold(),
            "multi-tool diff must be watertight: {:?}",
            res.report
        );
        assert!(
            (res.mesh.volume_mm3 - 7600.0).abs() < 5.0,
            "multi-tool diff vol {} != 7600",
            res.mesh.volume_mm3
        );
    }

    #[test]
    fn boolean_empty_cases_return_error() {
        let a = make_box([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let disjoint = make_box([30.0, 0.0, 0.0], [40.0, 10.0, 10.0]);
        assert!(mesh_boolean(&a, &disjoint, BooleanOp::Intersection).is_err());
        assert!(mesh_boolean(&a, &a, BooleanOp::Difference).is_err());
    }
}
