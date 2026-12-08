//! Watertight 3D triangle-mesh boolean intersection (`A ∩ B`).
//!
//! Splits only the intersecting triangles along canonical edge-triangle intersection
//! segments, triangulates each split triangle with constrained ear-clipping so all
//! seam and shared-edge vertices match by exact vertex ID, and classifies sub-triangles
//! via parallel BVH ray-casting.

use std::collections::{HashMap, HashSet, VecDeque};

use rayon::prelude::*;

use crate::bvh::Bvh;
use crate::manifold::ensure_positive_volume;
use crate::marching::MeshData;

#[derive(Clone, Copy, Debug)]
struct Aabb3 {
    min: [f64; 3],
    max: [f64; 3],
    first: usize,
    count: usize,
}

impl Aabb3 {
    #[inline]
    fn from_tri(v0: [f64; 3], v1: [f64; 3], v2: [f64; 3], tri_idx: usize) -> Self {
        Self {
            min: [
                v0[0].min(v1[0]).min(v2[0]),
                v0[1].min(v1[1]).min(v2[1]),
                v0[2].min(v1[2]).min(v2[2]),
            ],
            max: [
                v0[0].max(v1[0]).max(v2[0]),
                v0[1].max(v1[1]).max(v2[1]),
                v0[2].max(v1[2]).max(v2[2]),
            ],
            first: tri_idx,
            count: 1,
        }
    }

    #[inline]
    fn overlaps(&self, other: &Self) -> bool {
        self.min[0] <= other.max[0]
            && self.max[0] >= other.min[0]
            && self.min[1] <= other.max[1]
            && self.max[1] >= other.min[1]
            && self.min[2] <= other.max[2]
            && self.max[2] >= other.min[2]
    }
}

struct Bvh3d {
    tri_boxes: Vec<Aabb3>,
    nodes: Vec<Aabb3>,
}

impl Bvh3d {
    fn build(verts: &[[f64; 3]], faces: &[[u32; 3]]) -> Self {
        let mut tri_boxes: Vec<Aabb3> = faces
            .iter()
            .enumerate()
            .map(|(i, f)| {
                Aabb3::from_tri(
                    verts[f[0] as usize],
                    verts[f[1] as usize],
                    verts[f[2] as usize],
                    i,
                )
            })
            .collect();

        if tri_boxes.is_empty() {
            return Self {
                tri_boxes,
                nodes: Vec::new(),
            };
        }

        let mut nodes = Vec::with_capacity(tri_boxes.len() * 2);
        nodes.push(Aabb3 {
            min: [0.0; 3],
            max: [0.0; 3],
            first: 0,
            count: tri_boxes.len(),
        });
        Self::subdivide(0, 0, tri_boxes.len(), &mut tri_boxes, &mut nodes);
        Self { tri_boxes, nodes }
    }

    fn subdivide(
        node_idx: usize,
        start: usize,
        end: usize,
        boxes: &mut [Aabb3],
        nodes: &mut Vec<Aabb3>,
    ) {
        let mut bmin = [f64::INFINITY; 3];
        let mut bmax = [f64::NEG_INFINITY; 3];
        for b in &boxes[start..end] {
            for d in 0..3 {
                bmin[d] = bmin[d].min(b.min[d]);
                bmax[d] = bmax[d].max(b.max[d]);
            }
        }
        nodes[node_idx].min = bmin;
        nodes[node_idx].max = bmax;

        let count = end - start;
        if count <= 8 {
            nodes[node_idx].first = start;
            nodes[node_idx].count = count;
            return;
        }

        let ext = [bmax[0] - bmin[0], bmax[1] - bmin[1], bmax[2] - bmin[2]];
        let axis = if ext[0] >= ext[1] && ext[0] >= ext[2] {
            0
        } else if ext[1] >= ext[2] {
            1
        } else {
            2
        };

        if ext[axis] <= 0.0 {
            nodes[node_idx].first = start;
            nodes[node_idx].count = count;
            return;
        }

        let local_mid = count / 2;
        boxes[start..end].select_nth_unstable_by(local_mid, |a, b| {
            let ca = a.min[axis] + a.max[axis];
            let cb = b.min[axis] + b.max[axis];
            ca.total_cmp(&cb)
        });

        let mid = start + local_mid;
        let left_idx = nodes.len();
        nodes.push(Aabb3 {
            min: [0.0; 3],
            max: [0.0; 3],
            first: 0,
            count: 0,
        });
        nodes.push(Aabb3 {
            min: [0.0; 3],
            max: [0.0; 3],
            first: 0,
            count: 0,
        });
        nodes[node_idx].first = left_idx;
        nodes[node_idx].count = 0;

        Self::subdivide(left_idx, start, mid, boxes, nodes);
        Self::subdivide(left_idx + 1, mid, end, boxes, nodes);
    }

    fn query(&self, target: &Aabb3, stack: &mut Vec<usize>, out: &mut Vec<usize>) {
        out.clear();
        if self.nodes.is_empty() {
            return;
        }
        stack.clear();
        stack.push(0);
        while let Some(idx) = stack.pop() {
            let node = &self.nodes[idx];
            if !node.overlaps(target) {
                continue;
            }
            if node.count > 0 {
                for b in &self.tri_boxes[node.first..node.first + node.count] {
                    if b.overlaps(target) {
                        out.push(b.first);
                    }
                }
            } else {
                stack.push(node.first);
                stack.push(node.first + 1);
            }
        }
    }
}

#[inline]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn len_sq3(a: [f64; 3]) -> f64 {
    dot3(a, a)
}

#[inline]
fn edge_key(u: u32, v: u32) -> (u32, u32) {
    if u < v {
        (u, v)
    } else {
        (v, u)
    }
}

#[derive(Clone, Copy, Debug)]
enum CrossKind {
    EdgeATriB {
        edge: (u32, u32),
        tri_b: usize,
        t: f64,
        pos: [f64; 3],
    },
    EdgeBTriA {
        edge: (u32, u32),
        tri_a: usize,
        t: f64,
        pos: [f64; 3],
    },
}

#[inline]
fn non_zero_dist(d: f64) -> f64 {
    if d.abs() < 1e-12 {
        1e-12
    } else {
        d
    }
}

/// Compute canonical edge-triangle intersection endpoints for `(tri_a, tri_b)`.
fn intersect_tri_pair(
    tri_a: usize,
    fa: [u32; 3],
    va: [[f64; 3]; 3],
    tri_b: usize,
    fb: [u32; 3],
    vb: [[f64; 3]; 3],
) -> Option<(CrossKind, CrossKind)> {
    let na_raw = cross3(sub3(va[1], va[0]), sub3(va[2], va[0]));
    let nb_raw = cross3(sub3(vb[1], vb[0]), sub3(vb[2], vb[0]));
    let na_len = len_sq3(na_raw).sqrt();
    let nb_len = len_sq3(nb_raw).sqrt();
    if na_len < 1e-15 || nb_len < 1e-15 {
        return None;
    }
    let na = scale3(na_raw, 1.0 / na_len);
    let nb = scale3(nb_raw, 1.0 / nb_len);

    let dir = cross3(na, nb);
    let dir_len = len_sq3(dir).sqrt();
    if dir_len < 1e-10 {
        return None;
    }

    let da = [
        non_zero_dist(dot3(nb, sub3(va[0], vb[0]))),
        non_zero_dist(dot3(nb, sub3(va[1], vb[0]))),
        non_zero_dist(dot3(nb, sub3(va[2], vb[0]))),
    ];
    if (da[0] > 0.0 && da[1] > 0.0 && da[2] > 0.0) || (da[0] < 0.0 && da[1] < 0.0 && da[2] < 0.0)
    {
        return None;
    }

    let db = [
        non_zero_dist(dot3(na, sub3(vb[0], va[0]))),
        non_zero_dist(dot3(na, sub3(vb[1], va[0]))),
        non_zero_dist(dot3(na, sub3(vb[2], va[0]))),
    ];
    if (db[0] > 0.0 && db[1] > 0.0 && db[2] > 0.0) || (db[0] < 0.0 && db[1] < 0.0 && db[2] < 0.0)
    {
        return None;
    }

    let collect_crossings_a = |pts: &[[f64; 3]; 3],
                               d: &[f64; 3],
                               f: [u32; 3]|
     -> Option<[(f64, CrossKind); 2]> {
        let mut out = [(0.0, CrossKind::EdgeATriB { edge: (0, 0), tri_b: 0, t: 0.0, pos: [0.0; 3] }); 2];
        let mut n = 0;
        for i in 0..3 {
            let j = (i + 1) % 3;
            if (d[i] > 0.0) != (d[j] > 0.0) {
                let (u, v, pu, pv, du, dv) = if f[i] < f[j] {
                    (f[i], f[j], pts[i], pts[j], d[i], d[j])
                } else {
                    (f[j], f[i], pts[j], pts[i], d[j], d[i])
                };
                let t = (du / (du - dv)).clamp(1e-12, 1.0 - 1e-12);
                let pos = add3(pu, scale3(sub3(pv, pu), t));
                let s = dot3(pos, dir);
                out[n] = (
                    s,
                    CrossKind::EdgeATriB {
                        edge: (u, v),
                        tri_b,
                        t,
                        pos,
                    },
                );
                n += 1;
            }
        }
        if n == 2 {
            if out[0].0 > out[1].0 {
                out.swap(0, 1);
            }
            Some(out)
        } else {
            None
        }
    };

    let collect_crossings_b = |pts: &[[f64; 3]; 3],
                               d: &[f64; 3],
                               f: [u32; 3]|
     -> Option<[(f64, CrossKind); 2]> {
        let mut out = [(0.0, CrossKind::EdgeBTriA { edge: (0, 0), tri_a: 0, t: 0.0, pos: [0.0; 3] }); 2];
        let mut n = 0;
        for i in 0..3 {
            let j = (i + 1) % 3;
            if (d[i] > 0.0) != (d[j] > 0.0) {
                let (u, v, pu, pv, du, dv) = if f[i] < f[j] {
                    (f[i], f[j], pts[i], pts[j], d[i], d[j])
                } else {
                    (f[j], f[i], pts[j], pts[i], d[j], d[i])
                };
                let t = (du / (du - dv)).clamp(1e-12, 1.0 - 1e-12);
                let pos = add3(pu, scale3(sub3(pv, pu), t));
                let s = dot3(pos, dir);
                out[n] = (
                    s,
                    CrossKind::EdgeBTriA {
                        edge: (u, v),
                        tri_a,
                        t,
                        pos,
                    },
                );
                n += 1;
            }
        }
        if n == 2 {
            if out[0].0 > out[1].0 {
                out.swap(0, 1);
            }
            Some(out)
        } else {
            None
        }
    };

    let ca = collect_crossings_a(&va, &da, fa)?;
    let cb = collect_crossings_b(&vb, &db, fb)?;

    let s_start = ca[0].0.max(cb[0].0);
    let s_end = ca[1].0.min(cb[1].0);
    if s_end <= s_start + 1e-10 * dir_len {
        return None;
    }

    let start = if ca[0].0 >= cb[0].0 { ca[0].1 } else { cb[0].1 };
    let end = if ca[1].0 <= cb[1].0 { ca[1].1 } else { cb[1].1 };
    Some((start, end))
}

#[inline]
fn orient2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

#[inline]
fn segments_cross_2d(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let o1 = orient2d(a, b, c);
    let o2 = orient2d(a, b, d);
    let o3 = orient2d(c, d, a);
    let o4 = orient2d(c, d, b);
    ((o1 > 0.0 && o2 < 0.0) || (o1 < 0.0 && o2 > 0.0))
        && ((o3 > 0.0 && o4 < 0.0) || (o3 < 0.0 && o4 > 0.0))
}

/// Triangulate a single split triangle `(v0, v1, v2)` with boundary edge splits,
/// interior vertices, and constraint segments, returning global vertex index triangles.
fn triangulate_split_triangle(
    tri_verts: [u32; 3],
    edge_splits: [&[(f64, u32)]; 3],
    interior_verts: &[u32],
    constraints: &[(u32, u32)],
    all_pts: &[[f64; 3]],
    out_seam_edges: &mut Vec<(u32, u32)>,
) -> Vec<[u32; 3]> {
    let p0 = all_pts[tri_verts[0] as usize];
    let p1 = all_pts[tri_verts[1] as usize];
    let p2 = all_pts[tri_verts[2] as usize];

    let n = cross3(sub3(p1, p0), sub3(p2, p0));
    let ax = n[0].abs();
    let ay = n[1].abs();
    let az = n[2].abs();
    let (u_ax, v_ax) = if ax >= ay && ax >= az {
        (1, 2)
    } else if ay >= az {
        (0, 2)
    } else {
        (0, 1)
    };
    let mut flip_uv = false;
    let proj = |p: [f64; 3], flip: bool| -> [f64; 2] {
        if flip {
            [p[v_ax], p[u_ax]]
        } else {
            [p[u_ax], p[v_ax]]
        }
    };
    if orient2d(proj(p0, false), proj(p1, false), proj(p2, false)) < 0.0 {
        flip_uv = true;
    }

    let mut local_to_global: Vec<u32> = Vec::new();
    let mut global_to_local: HashMap<u32, usize> = HashMap::new();
    let mut pts2d: Vec<[f64; 2]> = Vec::new();

    fn add_vert(
        gid: u32,
        local_to_global: &mut Vec<u32>,
        global_to_local: &mut HashMap<u32, usize>,
        pts2d: &mut Vec<[f64; 2]>,
        all_pts: &[[f64; 3]],
        u_ax: usize,
        v_ax: usize,
        flip_uv: bool,
    ) -> usize {
        if let Some(&lid) = global_to_local.get(&gid) {
            return lid;
        }
        let lid = local_to_global.len();
        local_to_global.push(gid);
        global_to_local.insert(gid, lid);
        let p = all_pts[gid as usize];
        let p2 = if flip_uv {
            [p[v_ax], p[u_ax]]
        } else {
            [p[u_ax], p[v_ax]]
        };
        pts2d.push(p2);
        lid
    }

    let l0 = add_vert(
        tri_verts[0],
        &mut local_to_global,
        &mut global_to_local,
        &mut pts2d,
        all_pts,
        u_ax,
        v_ax,
        flip_uv,
    );
    let l1 = add_vert(
        tri_verts[1],
        &mut local_to_global,
        &mut global_to_local,
        &mut pts2d,
        all_pts,
        u_ax,
        v_ax,
        flip_uv,
    );
    let l2 = add_vert(
        tri_verts[2],
        &mut local_to_global,
        &mut global_to_local,
        &mut pts2d,
        all_pts,
        u_ax,
        v_ax,
        flip_uv,
    );

    let mut tris: Vec<[usize; 3]> = vec![[l0, l1, l2]];

    // 1. Insert boundary split vertices along the 3 directed edges (l0->l1, l1->l2, l2->l0).
    let base_edges = [(l0, l1), (l1, l2), (l2, l0)];
    for (ei, &(start_l, end_l)) in base_edges.iter().enumerate() {
        let mut cur_start = start_l;
        for &(_, gid) in edge_splits[ei] {
            let pid = add_vert(
                gid,
                &mut local_to_global,
                &mut global_to_local,
                &mut pts2d,
                all_pts,
                u_ax,
                v_ax,
                flip_uv,
            );
            if pid == cur_start || pid == end_l {
                continue;
            }
            if let Some(ti) = tris.iter().position(|t| {
                (t[0] == cur_start && t[1] == end_l)
                    || (t[1] == cur_start && t[2] == end_l)
                    || (t[2] == cur_start && t[0] == end_l)
            }) {
                let t = tris.swap_remove(ti);
                let opp = if t[0] == cur_start && t[1] == end_l {
                    t[2]
                } else if t[1] == cur_start && t[2] == end_l {
                    t[0]
                } else {
                    t[1]
                };
                tris.push([cur_start, pid, opp]);
                tris.push([pid, end_l, opp]);
                cur_start = pid;
            }
        }
    }

    // 2. Insert interior vertices.
    let c2d = [
        (pts2d[l0][0] + pts2d[l1][0] + pts2d[l2][0]) / 3.0,
        (pts2d[l0][1] + pts2d[l1][1] + pts2d[l2][1]) / 3.0,
    ];
    for &gid in interior_verts {
        if global_to_local.contains_key(&gid) {
            continue;
        }
        let pid = add_vert(
            gid,
            &mut local_to_global,
            &mut global_to_local,
            &mut pts2d,
            all_pts,
            u_ax,
            v_ax,
            flip_uv,
        );
        // Ensure interior vertex is strictly inside the base triangle in 2D so it never
        // splits a boundary edge or creates a negative-area triangle.
        for _ in 0..8 {
            let p = pts2d[pid];
            let a0 = orient2d(pts2d[l0], pts2d[l1], p);
            let a1 = orient2d(pts2d[l1], pts2d[l2], p);
            let a2 = orient2d(pts2d[l2], pts2d[l0], p);
            if a0 > 1e-12 && a1 > 1e-12 && a2 > 1e-12 {
                break;
            }
            pts2d[pid] = [
                p[0] + 1e-8 * (c2d[0] - p[0]),
                p[1] + 1e-8 * (c2d[1] - p[1]),
            ];
        }
        let p = pts2d[pid];

        let mut best_ti = None;
        let mut best_min_area = f64::NEG_INFINITY;
        for (ti, t) in tris.iter().enumerate() {
            let a = orient2d(pts2d[t[0]], pts2d[t[1]], p);
            let b = orient2d(pts2d[t[1]], pts2d[t[2]], p);
            let c = orient2d(pts2d[t[2]], pts2d[t[0]], p);
            let min_a = a.min(b).min(c);
            if min_a > best_min_area {
                best_min_area = min_a;
                best_ti = Some(ti);
            }
        }

        if let Some(ti) = best_ti {
            let t = tris[ti];
            let areas = [
                orient2d(pts2d[t[0]], pts2d[t[1]], p),
                orient2d(pts2d[t[1]], pts2d[t[2]], p),
                orient2d(pts2d[t[2]], pts2d[t[0]], p),
            ];
            let tri_area = orient2d(pts2d[t[0]], pts2d[t[1]], pts2d[t[2]]).abs().max(1e-18);
            let (min_ei, &min_ar) = areas
                .iter()
                .enumerate()
                .min_by(|a, b| a.1.total_cmp(b.1))
                .unwrap();
            let on_edge = if min_ar <= 1e-11 * tri_area.sqrt() {
                Some(min_ei)
            } else {
                None
            };

            if let Some(ei) = on_edge {
                let u = t[ei];
                let v = t[(ei + 1) % 3];
                let opp = t[(ei + 2) % 3];
                // Check if opposite triangle shares (v, u).
                if let Some(tj) = tris.iter().enumerate().position(|(idx, ot)| {
                    idx != ti
                        && ((ot[0] == v && ot[1] == u)
                            || (ot[1] == v && ot[2] == u)
                            || (ot[2] == v && ot[0] == u))
                }) {
                    let ot = tris[tj];
                    let opp2 = if ot[0] == v && ot[1] == u {
                        ot[2]
                    } else if ot[1] == v && ot[2] == u {
                        ot[0]
                    } else {
                        ot[1]
                    };
                    let (hi, lo) = if ti > tj { (ti, tj) } else { (tj, ti) };
                    tris.swap_remove(hi);
                    tris.swap_remove(lo);
                    tris.push([u, pid, opp]);
                    tris.push([pid, v, opp]);
                    tris.push([v, pid, opp2]);
                    tris.push([pid, u, opp2]);
                    continue;
                } else {
                    tris.swap_remove(ti);
                    tris.push([u, pid, opp]);
                    tris.push([pid, v, opp]);
                    continue;
                }
            }

            tris.swap_remove(ti);
            tris.push([t[0], t[1], pid]);
            tris.push([t[1], t[2], pid]);
            tris.push([t[2], t[0], pid]);
        }
    }

    // Step 3: Enforce constraint segments using Sloan's edge-flipping algorithm.
    fn enforce_segment(
        lp: usize,
        lq: usize,
        pts2d: &[[f64; 2]],
        tris: &mut Vec<[usize; 3]>,
        local_to_global: &[u32],
        out_seam_edges: &mut Vec<(u32, u32)>,
    ) {
        if lp == lq {
            return;
        }
        let has_edge = tris.iter().any(|t| {
            (t[0] == lp && (t[1] == lq || t[2] == lq))
                || (t[1] == lp && (t[0] == lq || t[2] == lq))
                || (t[2] == lp && (t[0] == lq || t[1] == lq))
        });
        if has_edge {
            out_seam_edges.push(edge_key(local_to_global[lp], local_to_global[lq]));
            return;
        }

        let pp = pts2d[lp];
        let pq = pts2d[lq];
        let seg_len = ((pq[0] - pp[0]).powi(2) + (pq[1] - pp[1]).powi(2)).sqrt();
        if seg_len < 1e-15 {
            return;
        }

        // First, if any existing vertex lies collinearly on the open segment (lp, lq),
        // split at the closest such vertex so the segment never passes through a vertex.
        let mut best_w = None;
        let mut best_t = f64::INFINITY;
        let dx = pq[0] - pp[0];
        let dy = pq[1] - pp[1];
        let len2 = dx * dx + dy * dy;
        for (w, &pw) in pts2d.iter().enumerate() {
            if w == lp || w == lq {
                continue;
            }
            let t = ((pw[0] - pp[0]) * dx + (pw[1] - pp[1]) * dy) / len2;
            if t > 1e-9 && t < 1.0 - 1e-9 {
                let dist = orient2d(pp, pq, pw).abs() / seg_len;
                if dist < 1e-10 * seg_len && t < best_t {
                    best_t = t;
                    best_w = Some(w);
                }
            }
        }
        if let Some(w) = best_w {
            enforce_segment(lp, w, pts2d, tris, local_to_global, out_seam_edges);
            enforce_segment(w, lq, pts2d, tris, local_to_global, out_seam_edges);
            return;
        }

        // Collect all interior edges strictly crossed by (lp, lq) into a FIFO queue.
        let mut crossed: VecDeque<(usize, usize)> = VecDeque::new();
        for t in tris.iter() {
            for e in 0..3 {
                let u = t[e];
                let v = t[(e + 1) % 3];
                if u >= v || u == lp || u == lq || v == lp || v == lq {
                    continue;
                }
                if segments_cross_2d(pp, pq, pts2d[u], pts2d[v]) {
                    crossed.push_back((u, v));
                }
            }
        }

        if crossed.is_empty() {
            let mut best_w = None;
            let mut best_dist = f64::INFINITY;
            for (w, &pw) in pts2d.iter().enumerate() {
                if w == lp || w == lq {
                    continue;
                }
                let t = ((pw[0] - pp[0]) * dx + (pw[1] - pp[1]) * dy) / len2;
                if t > 0.0 && t < 1.0 {
                    let dist = orient2d(pp, pq, pw).abs() / seg_len;
                    if dist < 1e-6 * seg_len && dist < best_dist {
                        best_dist = dist;
                        best_w = Some(w);
                    }
                }
            }
            if let Some(w) = best_w {
                enforce_segment(lp, w, pts2d, tris, local_to_global, out_seam_edges);
                enforce_segment(w, lq, pts2d, tris, local_to_global, out_seam_edges);
            }
            return;
        }

        let mut guard = crossed.len() * crossed.len() * 4 + 256;
        while let Some((u, v)) = crossed.pop_front() {
            if guard == 0 {
                break;
            }
            guard -= 1;

            // Find the two triangles sharing edge (u, v) and (v, u).
            let t1_idx = tris.iter().position(|t| {
                (t[0] == u && t[1] == v) || (t[1] == u && t[2] == v) || (t[2] == u && t[0] == v)
            });
            let t2_idx = tris.iter().position(|t| {
                (t[0] == v && t[1] == u) || (t[1] == v && t[2] == u) || (t[2] == v && t[0] == u)
            });

            let (Some(i1), Some(i2)) = (t1_idx, t2_idx) else {
                continue;
            };
            let t1 = tris[i1];
            let t2 = tris[i2];
            let a = if t1[0] == u && t1[1] == v {
                t1[2]
            } else if t1[1] == u && t1[2] == v {
                t1[0]
            } else {
                t1[1]
            };
            let b = if t2[0] == v && t2[1] == u {
                t2[2]
            } else if t2[1] == v && t2[2] == u {
                t2[0]
            } else {
                t2[1]
            };

            // Quad is (u, b, v, a) in CCW order. Check if strictly convex (scale-invariant).
            let ab_len2 = (pts2d[b][0] - pts2d[a][0]).powi(2)
                + (pts2d[b][1] - pts2d[a][1]).powi(2);
            let tol = 1e-12 * ab_len2;
            let convex = orient2d(pts2d[b], pts2d[a], pts2d[u]) > tol
                && orient2d(pts2d[a], pts2d[b], pts2d[v]) > tol;

            if !convex {
                // Defer this edge to the back of the FIFO queue.
                crossed.push_back((u, v));
                continue;
            }

            // Flip (u, v) -> (a, b).
            tris[i1] = [a, b, v];
            tris[i2] = [b, a, u];

            // If the new diagonal (a, b) still crosses (lp, lq), push to the back of the FIFO queue.
            if a != lp && a != lq && b != lp && b != lq && segments_cross_2d(pp, pq, pts2d[a], pts2d[b]) {
                let key = if a < b { (a, b) } else { (b, a) };
                crossed.push_back(key);
            }
        }
        out_seam_edges.push(edge_key(local_to_global[lp], local_to_global[lq]));
    }

    for &(g_p, g_q) in constraints {
        let Some(&lp) = global_to_local.get(&g_p) else {
            continue;
        };
        let Some(&lq) = global_to_local.get(&g_q) else {
            continue;
        };
        enforce_segment(lp, lq, &pts2d, &mut tris, &local_to_global, out_seam_edges);
    }

    tris.into_iter()
        .map(|t| {
            [
                local_to_global[t[0]],
                local_to_global[t[1]],
                local_to_global[t[2]],
            ]
        })
        .collect()
}

/// Compute the watertight 3D boolean intersection `A ∩ B` of two closed manifold meshes.
pub fn intersect_meshes(a: &MeshData, b: &MeshData) -> MeshData {
    if a.faces.is_empty() || b.faces.is_empty() {
        return MeshData::default();
    }

    let mut mesh_a = a.clone();
    let mut mesh_b = b.clone();
    ensure_positive_volume(&mut mesh_a);
    ensure_positive_volume(&mut mesh_b);

    let pts_a: Vec<[f64; 3]> = mesh_a
        .points
        .iter()
        .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
        .collect();
    let pts_b: Vec<[f64; 3]> = mesh_b
        .points
        .iter()
        .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
        .collect();

    let bvh_b_3d = Bvh3d::build(&pts_b, &mesh_b.faces);

    // Find all overlapping (tri_a, tri_b) pairs in parallel.
    let raw_intersections: Vec<(usize, usize, CrossKind, CrossKind)> = (0..mesh_a.faces.len())
        .into_par_iter()
        .map_init(
            || (Vec::with_capacity(64), Vec::with_capacity(32)),
            |(stack, candidates), ta| {
                let fa = mesh_a.faces[ta];
                let va = [
                    pts_a[fa[0] as usize],
                    pts_a[fa[1] as usize],
                    pts_a[fa[2] as usize],
                ];
                let box_a = Aabb3::from_tri(va[0], va[1], va[2], ta);
                bvh_b_3d.query(&box_a, stack, candidates);

                let mut hits = Vec::new();
                for &tb in candidates.iter() {
                    let fb = mesh_b.faces[tb];
                    let vb = [
                        pts_b[fb[0] as usize],
                        pts_b[fb[1] as usize],
                        pts_b[fb[2] as usize],
                    ];
                    if let Some((c0, c1)) = intersect_tri_pair(ta, fa, va, tb, fb, vb) {
                        hits.push((ta, tb, c0, c1));
                    }
                }
                hits
            },
        )
        .flatten()
        .collect();

    // Allocate canonical global vertices:
    // [0..pts_a.len()] = A vertices
    // [pts_a.len()..pts_a.len()+pts_b.len()] = B vertices
    // [..] = intersection vertices
    let b_offset = pts_a.len() as u32;
    let mut all_pts: Vec<[f64; 3]> = Vec::with_capacity(pts_a.len() + pts_b.len() + raw_intersections.len());
    all_pts.extend_from_slice(&pts_a);
    all_pts.extend_from_slice(&pts_b);

    #[derive(Hash, PartialEq, Eq)]
    enum Key {
        EA(u32, u32, usize),
        EB(u32, u32, usize),
    }

    let mut canon_map: HashMap<Key, u32> = HashMap::new();
    let mut edge_splits_a: HashMap<(u32, u32), Vec<(f64, u32)>> = HashMap::new();
    let mut edge_splits_b: HashMap<(u32, u32), Vec<(f64, u32)>> = HashMap::new();
    let mut tri_interior_a: HashMap<usize, Vec<u32>> = HashMap::new();
    let mut tri_interior_b: HashMap<usize, Vec<u32>> = HashMap::new();

    let intern_cross = |ck: CrossKind,
                            all_pts: &mut Vec<[f64; 3]>,
                            canon_map: &mut HashMap<Key, u32>,
                            edge_splits_a: &mut HashMap<(u32, u32), Vec<(f64, u32)>>,
                            edge_splits_b: &mut HashMap<(u32, u32), Vec<(f64, u32)>>,
                            tri_interior_a: &mut HashMap<usize, Vec<u32>>,
                            tri_interior_b: &mut HashMap<usize, Vec<u32>>|
     -> u32 {
        match ck {
            CrossKind::EdgeATriB {
                edge,
                tri_b,
                t,
                pos,
            } => {
                let k = Key::EA(edge.0, edge.1, tri_b);
                if let Some(&vid) = canon_map.get(&k) {
                    return vid;
                }
                let vid = all_pts.len() as u32;
                all_pts.push(pos);
                canon_map.insert(k, vid);
                edge_splits_a.entry(edge).or_default().push((t, vid));
                tri_interior_b.entry(tri_b).or_default().push(vid);
                vid
            }
            CrossKind::EdgeBTriA {
                edge,
                tri_a,
                t,
                pos,
            } => {
                let k = Key::EB(edge.0, edge.1, tri_a);
                if let Some(&vid) = canon_map.get(&k) {
                    return vid;
                }
                let vid = all_pts.len() as u32;
                all_pts.push(pos);
                canon_map.insert(k, vid);
                edge_splits_b.entry(edge).or_default().push((t, vid));
                tri_interior_a.entry(tri_a).or_default().push(vid);
                vid
            }
        }
    };

    let mut raw_segs: Vec<(usize, usize, u32, u32)> = Vec::with_capacity(raw_intersections.len());
    for (ta, tb, c0, c1) in raw_intersections {
        let v0 = intern_cross(
            c0,
            &mut all_pts,
            &mut canon_map,
            &mut edge_splits_a,
            &mut edge_splits_b,
            &mut tri_interior_a,
            &mut tri_interior_b,
        );
        let v1 = intern_cross(
            c1,
            &mut all_pts,
            &mut canon_map,
            &mut edge_splits_a,
            &mut edge_splits_b,
            &mut tri_interior_a,
            &mut tri_interior_b,
        );
        raw_segs.push((ta, tb, v0, v1));
    }

    // Deduplicate near-identical split vertices along each edge of A and B,
    // and spatially weld intersection vertices that coincide (e.g. edge_A hitting edge_B).
    let mut remap: HashMap<u32, u32> = HashMap::new();
    let inter_start = pts_a.len() + pts_b.len();
    let mut spatial_weld: HashMap<[i64; 3], u32> = HashMap::with_capacity(all_pts.len() - inter_start);
    for idx in inter_start..all_pts.len() {
        let p = all_pts[idx];
        let key = [
            (p[0] * 1e8).round() as i64,
            (p[1] * 1e8).round() as i64,
            (p[2] * 1e8).round() as i64,
        ];
        if let Some(&first_id) = spatial_weld.get(&key) {
            remap.insert(idx as u32, first_id);
        } else {
            spatial_weld.insert(key, idx as u32);
        }
    }

    let resolve_map = |mut v: u32, rmap: &HashMap<u32, u32>| -> u32 {
        while let Some(&next) = rmap.get(&v) {
            if next == v {
                break;
            }
            v = next;
        }
        v
    };

    let dedup_edges = |splits: &mut HashMap<(u32, u32), Vec<(f64, u32)>>,
                       remap: &mut HashMap<u32, u32>| {
        for vec in splits.values_mut() {
            vec.sort_by(|x, y| x.0.total_cmp(&y.0));
            let mut deduped: Vec<(f64, u32)> = Vec::with_capacity(vec.len());
            for &(t, vid) in vec.iter() {
                let rvid = resolve_map(vid, remap);
                if let Some(&(prev_t, prev_vid)) = deduped.last() {
                    if rvid == prev_vid || (t - prev_t).abs() < 1e-6 {
                        if rvid != prev_vid {
                            remap.insert(rvid, prev_vid);
                        }
                        continue;
                    }
                }
                deduped.push((t, rvid));
            }
            *vec = deduped;
        }
    };
    dedup_edges(&mut edge_splits_a, &mut remap);
    dedup_edges(&mut edge_splits_b, &mut remap);

    let resolve = |v: u32| -> u32 { resolve_map(v, &remap) };

    let mut tri_segs_a: HashMap<usize, Vec<(u32, u32)>> = HashMap::new();
    let mut tri_segs_b: HashMap<usize, Vec<(u32, u32)>> = HashMap::new();
    for (ta, tb, v0, v1) in raw_segs {
        let rv0 = resolve(v0);
        let rv1 = resolve(v1);
        if rv0 != rv1 {
            tri_segs_a.entry(ta).or_default().push((rv0, rv1));
            tri_segs_b.entry(tb).or_default().push((rv0, rv1));
        }
    }

    // Helper to get directed edge splits in the orientation (u -> v).
    let get_directed_splits =
        |u: u32, v: u32, map: &HashMap<(u32, u32), Vec<(f64, u32)>>| -> Vec<(f64, u32)> {
            let key = edge_key(u, v);
            let Some(list) = map.get(&key) else {
                return Vec::new();
            };
            if u < v {
                list.clone()
            } else {
                list.iter().rev().map(|&(t, vid)| (1.0 - t, vid)).collect()
            }
        };

    // Triangulate A (split triangles + unsplit triangles).
    let mut seam_edges_vec: Vec<(u32, u32)> = Vec::new();
    let mut sub_tris_a: Vec<[u32; 3]> = Vec::with_capacity(mesh_a.faces.len());
    for (ta, &f) in mesh_a.faces.iter().enumerate() {
        let e0 = get_directed_splits(f[0], f[1], &edge_splits_a);
        let e1 = get_directed_splits(f[1], f[2], &edge_splits_a);
        let e2 = get_directed_splits(f[2], f[0], &edge_splits_a);
        let iv = tri_interior_a.get(&ta);
        let segs = tri_segs_a.get(&ta);
        if e0.is_empty() && e1.is_empty() && e2.is_empty() && iv.is_none() && segs.is_none() {
            sub_tris_a.push(f);
        } else {
            let iv_resolved: Vec<u32> = iv
                .map(|v| v.iter().map(|&x| resolve(x)).collect())
                .unwrap_or_default();
            let segs_slice = segs.map(Vec::as_slice).unwrap_or(&[]);
            sub_tris_a.extend(triangulate_split_triangle(
                f,
                [&e0, &e1, &e2],
                &iv_resolved,
                segs_slice,
                &all_pts,
                &mut seam_edges_vec,
            ));
        }
    }

    // Triangulate B (using b_offset for B's original vertex indices).
    let mut sub_tris_b: Vec<[u32; 3]> = Vec::with_capacity(mesh_b.faces.len());
    for (tb, &f) in mesh_b.faces.iter().enumerate() {
        let e0 = get_directed_splits(f[0], f[1], &edge_splits_b);
        let e1 = get_directed_splits(f[1], f[2], &edge_splits_b);
        let e2 = get_directed_splits(f[2], f[0], &edge_splits_b);
        let iv = tri_interior_b.get(&tb);
        let segs = tri_segs_b.get(&tb);
        let fb_global = [f[0] + b_offset, f[1] + b_offset, f[2] + b_offset];
        if e0.is_empty() && e1.is_empty() && e2.is_empty() && iv.is_none() && segs.is_none() {
            sub_tris_b.push(fb_global);
        } else {
            let iv_resolved: Vec<u32> = iv
                .map(|v| v.iter().map(|&x| resolve(x)).collect())
                .unwrap_or_default();
            let segs_slice = segs.map(Vec::as_slice).unwrap_or(&[]);
            sub_tris_b.extend(triangulate_split_triangle(
                fb_global,
                [&e0, &e1, &e2],
                &iv_resolved,
                segs_slice,
                &all_pts,
                &mut seam_edges_vec,
            ));
        }
    }

    // Classify sub-triangles in parallel, then repair any sliver misclassification
    // across non-seam edges.
    let seam_edges: HashSet<(u32, u32)> = seam_edges_vec.into_iter().collect();

    let bvh_a = Bvh::build(&pts_a, &mesh_a.faces);
    let bvh_b = Bvh::build(&pts_b, &mesh_b.faces);

    let mut keep_a: Vec<bool> = sub_tris_a
        .par_iter()
        .map_init(
            || (Vec::with_capacity(64), Vec::with_capacity(16)),
            |(stack, hits), &t| {
                let p0 = all_pts[t[0] as usize];
                let p1 = all_pts[t[1] as usize];
                let p2 = all_pts[t[2] as usize];
                let c = [
                    (p0[0] + p1[0] + p2[0]) / 3.0,
                    (p0[1] + p1[1] + p2[1]) / 3.0,
                    (p0[2] + p1[2] + p2[2]) / 3.0,
                ];
                bvh_b.contains_point(c, stack, hits)
            },
        )
        .collect();

    let mut keep_b: Vec<bool> = sub_tris_b
        .par_iter()
        .map_init(
            || (Vec::with_capacity(64), Vec::with_capacity(16)),
            |(stack, hits), &t| {
                let p0 = all_pts[t[0] as usize];
                let p1 = all_pts[t[1] as usize];
                let p2 = all_pts[t[2] as usize];
                let c = [
                    (p0[0] + p1[0] + p2[0]) / 3.0,
                    (p0[1] + p1[1] + p2[1]) / 3.0,
                    (p0[2] + p1[2] + p2[2]) / 3.0,
                ];
                bvh_a.contains_point(c, stack, hits)
            },
        )
        .collect();

    // Majority-vote repair across non-seam edges: if a triangle disagrees with >=2 of its
    // non-seam neighbors, its centroid was on/near the boundary due to sliver geometry.
    let repair_slivers = |sub_tris: &[[u32; 3]], keep: &mut Vec<bool>| {
        let n = sub_tris.len();
        let mut edge_to_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(n * 2);
        for (ti, t) in sub_tris.iter().enumerate() {
            for e in 0..3 {
                let k = edge_key(t[e], t[(e + 1) % 3]);
                if !seam_edges.contains(&k) {
                    edge_to_tris.entry(k).or_default().push(ti);
                }
            }
        }
        for _ in 0..2 {
            let prev = keep.clone();
            let mut changed = false;
            for (ti, t) in sub_tris.iter().enumerate() {
                let mut same = 0i32;
                let mut diff = 0i32;
                for e in 0..3 {
                    let k = edge_key(t[e], t[(e + 1) % 3]);
                    if let Some(nbrs) = edge_to_tris.get(&k) {
                        for &nb in nbrs {
                            if nb != ti {
                                if prev[nb] == prev[ti] {
                                    same += 1;
                                } else {
                                    diff += 1;
                                }
                            }
                        }
                    }
                }
                if diff >= 2 && same == 0 {
                    keep[ti] = !prev[ti];
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
    };

    repair_slivers(&sub_tris_a, &mut keep_a);
    repair_slivers(&sub_tris_b, &mut keep_b);

    let kept_a: Vec<[u32; 3]> = sub_tris_a
        .into_iter()
        .zip(keep_a)
        .filter_map(|(t, k)| if k { Some(t) } else { None })
        .collect();
    let kept_b: Vec<[u32; 3]> = sub_tris_b
        .into_iter()
        .zip(keep_b)
        .filter_map(|(t, k)| if k { Some(t) } else { None })
        .collect();

    let mut faces = Vec::with_capacity(kept_a.len() + kept_b.len());
    for t in kept_a.into_iter().chain(kept_b.into_iter()) {
        let p0 = all_pts[t[0] as usize];
        let p1 = all_pts[t[1] as usize];
        let p2 = all_pts[t[2] as usize];
        if len_sq3(cross3(sub3(p1, p0), sub3(p2, p0))) > 1e-18 {
            faces.push(t);
        }
    }

    let mut result = MeshData {
        points: all_pts
            .into_iter()
            .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
            .collect(),
        faces,
    };
    result.compact_unreferenced();
    ensure_positive_volume(&mut result);
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    fn box_mesh(min: [f32; 3], max: [f32; 3]) -> MeshData {
        let points = vec![
            [min[0], min[1], min[2]],
            [max[0], min[1], min[2]],
            [max[0], max[1], min[2]],
            [min[0], max[1], min[2]],
            [min[0], min[1], max[2]],
            [max[0], min[1], max[2]],
            [max[0], max[1], max[2]],
            [min[0], max[1], max[2]],
        ];
        let faces = vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ];
        MeshData { points, faces }
    }

    fn assert_watertight(mesh: &MeshData) {
        let mut edge_counts: HashMap<(u32, u32), usize> = HashMap::new();
        for f in &mesh.faces {
            for e in 0..3 {
                let u = f[e];
                let v = f[(e + 1) % 3];
                let key = if u < v { (u, v) } else { (v, u) };
                *edge_counts.entry(key).or_insert(0) += 1;
            }
        }
        let non_manifold = edge_counts.values().filter(|&&c| c != 2).count();
        assert_eq!(
            non_manifold, 0,
            "Expected watertight mesh (all edges degree 2), found {non_manifold} non-manifold edges"
        );
    }

    #[test]
    fn test_intersect_overlapping_boxes_watertight() {
        let a = box_mesh([-2.0, -2.0, -2.0], [2.0, 2.0, 2.0]);
        let b = box_mesh([-0.5, -1.0, -1.5], [3.0, 1.0, 1.5]);
        let inter = intersect_meshes(&a, &b);
        assert!(!inter.faces.is_empty());
        assert_watertight(&inter);

        // Expected intersection is [-0.5, 2.0] x [-1.0, 1.0] x [-1.5, 1.5] -> vol = 2.5 * 2.0 * 3.0 = 15.0
        let vol = crate::manifold::signed_volume(&inter);
        assert!(
            (vol - 15.0).abs() < 1e-3,
            "Expected intersection volume ~15.0, got {vol}"
        );
    }
}
