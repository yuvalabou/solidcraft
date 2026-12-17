//! Pure-Rust 3D measurement & SLS wall-thickness analysis engine.
//!
//! Supports:
//! - Sharp feature-edge extraction & vertex/edge/midpoint snapping ([`FeatureEdgeIndex`])
//! - Point-to-Point distance with `dX`/`dY`/`dZ` & `XY` breakdown ([`measure_point_to_point`])
//! - Edge-to-Edge shortest 3D distance & angle ([`measure_edge_to_edge`])
//! - Circular / Diameter 1-click auto-detection on edge loops & 3-point fit
//!   ([`detect_circular_feature`], [`circle_from_three_points`])
//! - 1-click BVH-accelerated point wall-thickness probing ([`probe_wall_thickness`])
//! - Face-to-Face parallel/minimum distance & dihedral angle ([`measure_face_to_face`])
//! - Parallel full-part wall-thickness heatmap analysis ([`analyze_wall_thickness`])

use std::collections::{HashMap, HashSet};

use rapier3d::glamx::{DMat3, DVec3, Vec3};
use rayon::prelude::*;

use crate::model::{
    BuildJob, InstanceId, PartId, Transform3x4, TriMesh, clamp_finite, linear_mat3,
    orthonormal_basis, orthonormal_basis_f64, transform_point,
};
use crate::stair::{SEVERITY_BANDS, severity_band, severity_rgba};
use crate::voxel::MeshBvh;

/// Number of discrete severity color bands emitted for wall-thickness heatmaps.
pub const THICKNESS_BANDS: usize = SEVERITY_BANDS;

/// Snap classification for a picked point in Measure Studio.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SnapKind {
    /// Snapped to a sharp feature vertex (corner / edge endpoint).
    Vertex,
    /// Snapped to the midpoint of a sharp feature edge.
    EdgeMidpoint,
    /// Snapped to the closest point along a sharp feature edge.
    EdgePoint,
    /// Snapped to the area-weighted centroid of a coplanar planar face.
    FaceCenter,
    /// Exact ray-surface hit point on a triangle.
    Surface,
}

impl SnapKind {
    /// Short human-readable badge label.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Vertex => "Vertex",
            Self::EdgeMidpoint => "Midpoint",
            Self::EdgePoint => "Edge",
            Self::FaceCenter => "Face Center",
            Self::Surface => "Surface",
        }
    }
}

/// Resolved snap point in world space.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SnapCandidate {
    /// Snapped 3D world-space coordinate in millimetres.
    pub world_point: [f32; 3],
    /// Outward unit surface normal at the underlying mesh hit.
    pub world_normal: [f32; 3],
    /// Instance that was picked.
    pub instance_id: InstanceId,
    /// Triangle index on the instance's prototype mesh.
    pub tri_index: usize,
    /// Index into [`FeatureEdgeIndex::edges`] if snapped to a sharp feature edge.
    pub edge_index: Option<usize>,
    /// Kind of snap that produced this point.
    pub kind: SnapKind,
}

/// Vertex in a [`FeatureEdgeIndex`] graph.
#[derive(Debug, Clone, PartialEq)]
pub struct FeatureVertex {
    /// World-space vertex position in millimetres.
    pub pos: [f32; 3],
    /// Owning instance.
    pub instance_id: InstanceId,
    /// Incident sharp-edge indices into [`FeatureEdgeIndex::edges`].
    pub edges: Vec<usize>,
}

/// Sharp crease or open boundary edge in world space.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FeatureEdge {
    /// Start endpoint in world millimetres.
    pub a: [f32; 3],
    /// End endpoint in world millimetres.
    pub b: [f32; 3],
    /// Midpoint `(a + b) * 0.5`.
    pub midpoint: [f32; 3],
    /// Index of start vertex in [`FeatureEdgeIndex::vertices`].
    pub v0: usize,
    /// Index of end vertex in [`FeatureEdgeIndex::vertices`].
    pub v1: usize,
    /// Owning instance.
    pub instance_id: InstanceId,
}

/// Precomputed world-space sharp feature vertices and edges for fast snapping and loop detection.
#[derive(Debug, Clone, Default)]
pub struct FeatureEdgeIndex {
    /// Deduplicated sharp-edge vertices.
    pub vertices: Vec<FeatureVertex>,
    /// Extracted sharp/boundary edges.
    pub edges: Vec<FeatureEdge>,
}

impl FeatureEdgeIndex {
    /// Extract sharp feature edges and vertices in world space for `target_ids`.
    #[must_use]
    pub fn build(job: &BuildJob, target_ids: &[InstanceId], crease_angle_deg: f32) -> Self {
        let crease_deg = clamp_finite(crease_angle_deg, 28.0, 5.0, 89.0);
        let cos_thresh = crease_deg.to_radians().cos();

        let mut vertices: Vec<FeatureVertex> = Vec::new();
        let mut edges: Vec<FeatureEdge> = Vec::new();

        for &iid in target_ids {
            let Some(inst) = job.instances.iter().find(|i| i.id == iid) else {
                continue;
            };
            let Some(proto) = job.part(inst.part_id) else {
                continue;
            };
            append_mesh_feature_edges(
                &proto.mesh,
                &inst.transform,
                iid,
                cos_thresh,
                &mut vertices,
                &mut edges,
            );
        }

        Self { vertices, edges }
    }

    /// Extract sharp feature edges and vertices in local space for a single [`TriMesh`].
    #[must_use]
    pub fn build_for_mesh(mesh: &TriMesh, crease_angle_deg: f32) -> Self {
        let crease_deg = clamp_finite(crease_angle_deg, 28.0, 5.0, 89.0);
        let cos_thresh = crease_deg.to_radians().cos();
        let mut vertices: Vec<FeatureVertex> = Vec::new();
        let mut edges: Vec<FeatureEdge> = Vec::new();
        let identity: Transform3x4 = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ];
        append_mesh_feature_edges(
            mesh,
            &identity,
            InstanceId(0),
            cos_thresh,
            &mut vertices,
            &mut edges,
        );
        Self { vertices, edges }
    }
}

fn append_mesh_feature_edges(
    mesh: &TriMesh,
    transform: &Transform3x4,
    iid: InstanceId,
    cos_thresh: f32,
    vertices: &mut Vec<FeatureVertex>,
    edges: &mut Vec<FeatureEdge>,
) {
    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        return;
    }

    // Spatial weld per-instance (0.001 mm grid) so STL duplicate
    // vertices share topology cleanly for edge adjacency and circular loop tracing.
    let mut weld_map: HashMap<[i64; 3], usize> = HashMap::with_capacity(mesh.positions.len());
    let mut welded_pos: Vec<[f32; 3]> = Vec::with_capacity(mesh.positions.len());
    let mut local_to_weld: Vec<usize> = Vec::with_capacity(mesh.positions.len());

    for &p_local in &mesh.positions {
        let p_world = transform_point(transform, p_local);
                if !p_world.iter().all(|v| v.is_finite()) {
                    local_to_weld.push(0);
                    continue;
                }
                let key = quantize_pos(p_world);
                let wid = *weld_map.entry(key).or_insert_with(|| {
                    let id = welded_pos.len();
                    welded_pos.push(p_world);
                    id
                });
                local_to_weld.push(wid);
            }

            // Map undirected welded edge (min_v, max_v) -> up to two adjacent triangle normals.
            let mut edge_adj: HashMap<(usize, usize), ([f32; 3], Option<[f32; 3]>, u32)> =
                HashMap::with_capacity(mesh.indices.len() * 2);

            for (tri_i, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
                let (Some(&w0), Some(&w1), Some(&w2)) = (
                    local_to_weld.get(i0 as usize),
                    local_to_weld.get(i1 as usize),
                    local_to_weld.get(i2 as usize),
                ) else {
                    continue;
                };
                if w0 == w1 || w1 == w2 || w2 == w0 {
                    continue;
                }
                let local_n = mesh.tri_normals.get(tri_i).copied().unwrap_or([0.0, 0.0, 1.0]);
                let wn = (linear_mat3(transform) * Vec3::from_array(local_n)).normalize_or_zero();
                if wn.length_squared() < 1e-10 {
                    continue;
                }
                let wn = wn.to_array();
                for (a, b) in [(w0, w1), (w1, w2), (w2, w0)] {
                    let key = if a < b { (a, b) } else { (b, a) };
                    edge_adj
                        .entry(key)
                        .and_modify(|e| {
                            if e.1.is_none() {
                                e.1 = Some(wn);
                            }
                            e.2 = e.2.saturating_add(1);
                        })
                        .or_insert((wn, None, 1));
                }
            }

            let mut weld_to_feat: HashMap<usize, usize> = HashMap::new();
            let mut get_or_add_v = |wid: usize, verts: &mut Vec<FeatureVertex>| -> Option<usize> {
                if let Some(&fv) = weld_to_feat.get(&wid) {
                    return Some(fv);
                }
                let pos = *welded_pos.get(wid)?;
                let id = verts.len();
                verts.push(FeatureVertex {
                    pos,
                    instance_id: iid,
                    edges: Vec::new(),
                });
                weld_to_feat.insert(wid, id);
                Some(id)
            };

            for ((wa, wb), (n0, n1_opt, count)) in edge_adj {
                let keep = match n1_opt {
                    None => true,
                    Some(n1) => {
                        let dot = Vec3::from_array(n0).dot(Vec3::from_array(n1)).clamp(-1.0, 1.0);
                        count != 2 || dot <= cos_thresh
                    }
                };
                if !keep {
                    continue;
                }
                let (Some(v0), Some(v1)) = (get_or_add_v(wa, vertices), get_or_add_v(wb, vertices)) else {
                    continue;
                };
                let a = vertices[v0].pos;
                let b = vertices[v1].pos;
                if Vec3::from_array(a).distance_squared(Vec3::from_array(b)) < 1e-8 {
                    continue;
                }
                let midpoint = [
                    0.5 * (a[0] + b[0]),
                    0.5 * (a[1] + b[1]),
                    0.5 * (a[2] + b[2]),
                ];
                let edge_idx = edges.len();
                edges.push(FeatureEdge {
                    a,
                    b,
                    midpoint,
                    v0,
                    v1,
                    instance_id: iid,
                });
                vertices[v0].edges.push(edge_idx);
                vertices[v1].edges.push(edge_idx);
            }
}

/// Point-to-point distance measurement result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PointToPointMeasurement {
    pub p0: [f32; 3],
    pub p1: [f32; 3],
    pub distance_mm: f32,
    pub delta: [f32; 3],
    pub xy_distance_mm: f32,
}

/// Compute exact Euclidean 3D distance, signed deltas, and horizontal XY distance between `p0` and `p1`.
#[must_use]
pub fn measure_point_to_point(p0: [f32; 3], p1: [f32; 3]) -> PointToPointMeasurement {
    let dx = p1[0] - p0[0];
    let dy = p1[1] - p0[1];
    let dz = p1[2] - p0[2];
    let dist = (dx * dx + dy * dy + dz * dz).sqrt();
    let xy = (dx * dx + dy * dy).sqrt();
    PointToPointMeasurement {
        p0,
        p1,
        distance_mm: if dist.is_finite() { dist } else { 0.0 },
        delta: [dx, dy, dz],
        xy_distance_mm: if xy.is_finite() { xy } else { 0.0 },
    }
}

/// Edge-to-edge shortest 3D distance and direction angle measurement result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeToEdgeMeasurement {
    pub edge_a: ([f32; 3], [f32; 3]),
    pub edge_b: ([f32; 3], [f32; 3]),
    pub closest_a: [f32; 3],
    pub closest_b: [f32; 3],
    pub distance_mm: f32,
    pub angle_deg: f32,
    pub is_parallel: bool,
}

/// Compute shortest 3D distance, closest points, and acute angle (`0..=90°`) between two line segments.
#[must_use]
pub fn measure_edge_to_edge(
    edge_a: ([f32; 3], [f32; 3]),
    edge_b: ([f32; 3], [f32; 3]),
) -> EdgeToEdgeMeasurement {
    let (closest_a, closest_b, dist) = closest_points_segments(edge_a.0, edge_a.1, edge_b.0, edge_b.1);
    let da = (Vec3::from_array(edge_a.1) - Vec3::from_array(edge_a.0)).normalize_or_zero();
    let db = (Vec3::from_array(edge_b.1) - Vec3::from_array(edge_b.0)).normalize_or_zero();
    let cos_ang = da.dot(db).abs().clamp(0.0, 1.0);
    let angle_deg = cos_ang.acos().to_degrees();
    EdgeToEdgeMeasurement {
        edge_a,
        edge_b,
        closest_a,
        closest_b,
        distance_mm: dist,
        angle_deg,
        is_parallel: angle_deg <= 2.0,
    }
}

/// How a circular measurement was obtained.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CircularMethod {
    /// 1-click automatic loop detection along sharp feature edges.
    AutoEdge,
    /// Exact circumcircle through 3 user-picked points.
    ThreePoint,
}

/// Circular / cylindrical hole or boss measurement result.
#[derive(Debug, Clone, PartialEq)]
pub struct CircularMeasurement {
    pub center: [f32; 3],
    pub normal: [f32; 3],
    pub radius_mm: f32,
    pub diameter_mm: f32,
    pub rms_error_mm: f32,
    pub arc_deg: f32,
    pub loop_points: Vec<[f32; 3]>,
    pub method: CircularMethod,
}

/// 1-click circular feature detection starting from `start_edge` in `index`.
///
/// Traces a smooth, coplanar chain of sharp edges (rejecting 90° box corners), projects
/// the chain onto its best-fit plane via 3×3 covariance PCA, and fits a 2D least-squares circle.
#[must_use]
pub fn detect_circular_feature(
    index: &FeatureEdgeIndex,
    start_edge: usize,
) -> Option<CircularMeasurement> {
    let seed = *index.edges.get(start_edge)?;
    let mut visited_edges: HashSet<usize> = HashSet::new();
    visited_edges.insert(start_edge);

    // Trace forward from seed.v1, and if open, trace backward from seed.v0.
    let mut forward_verts: Vec<usize> = vec![seed.v0, seed.v1];
    let mut closed = false;
    trace_smooth_chain(
        index,
        &mut forward_verts,
        &mut visited_edges,
        seed.v0,
        &mut closed,
    );

    let mut ordered_verts = if closed {
        forward_verts
    } else {
        let mut back_verts: Vec<usize> = vec![seed.v1, seed.v0];
        let mut back_closed = false;
        trace_smooth_chain(
            index,
            &mut back_verts,
            &mut visited_edges,
            seed.v1,
            &mut back_closed,
        );
        // Combine reversed backward chain (excluding duplicate seed.v1, seed.v0) + forward_verts.
        let mut combined: Vec<usize> = back_verts.into_iter().skip(2).rev().collect();
        combined.extend(forward_verts);
        combined
    };

    // Deduplicate trailing closing vertex if identical to first.
    if ordered_verts.len() > 1 && ordered_verts.first() == ordered_verts.last() {
        ordered_verts.pop();
        closed = true;
    }

    if ordered_verts.len() < 5 {
        return None;
    }

    let pts: Vec<[f32; 3]> = ordered_verts
        .iter()
        .filter_map(|&vid| index.vertices.get(vid).map(|v| v.pos))
        .collect();
    if pts.len() < 5 {
        return None;
    }

    fit_circle_3d(&pts, closed, CircularMethod::AutoEdge)
}

/// Result of 1-click cylinder / circular feature detection on a triangle mesh (in mesh-local space).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DetectedCylinder {
    /// Point on the cylinder axis (centroid of the detected cylindrical patch or circular loop).
    pub center: [f32; 3],
    /// Unit cylinder axis direction.
    pub axis: [f32; 3],
    /// Fitted cylinder radius in millimetres.
    pub radius_mm: f32,
}

/// Detect a cylindrical wall or circular rim/end-cap starting from `hit_tri` in `mesh` (local space).
///
/// 1. Flood-fills smoothly connected triangles (dihedral < ~32°) around `hit_tri`. If the patch is
///    curved (non-coplanar), extracts the cylinder axis via the smallest eigenvector of the
///    area-weighted normal scatter matrix and fits a 2D Kåsa circle perpendicular to that axis.
/// 2. If `hit_tri` lies on a flat face (e.g. a cylinder end-cap or flange around a hole), falls back
///    to detecting the nearest circular sharp-edge loop via [`FeatureEdgeIndex`] and
///    [`detect_circular_feature`].
#[must_use]
pub fn detect_cylinder_at_triangle(
    mesh: &TriMesh,
    hit_tri: usize,
    local_hit: [f32; 3],
) -> Option<DetectedCylinder> {
    if hit_tri >= mesh.indices.len() {
        return None;
    }

    // Path A: Flood-fill smooth curved patch around `hit_tri`.
    if let Some(cyl) = detect_cylindrical_wall_patch(mesh, hit_tri) {
        return Some(cyl);
    }

    // Path B: Fallback to circular feature edge loop (e.g. clicked flat cylinder cap or hole rim).
    let index = FeatureEdgeIndex::build_for_mesh(mesh, 25.0);
    if index.edges.is_empty() {
        return None;
    }

    let hit_v = Vec3::from_array(local_hit);
    let mut candidates: Vec<(f32, usize)> = Vec::with_capacity(index.edges.len());
    for (ei, edge) in index.edges.iter().enumerate() {
        let (Some(v0), Some(v1)) = (index.vertices.get(edge.v0), index.vertices.get(edge.v1)) else {
            continue;
        };
        let a = Vec3::from_array(v0.pos);
        let b = Vec3::from_array(v1.pos);
        let ab = b - a;
        let len_sq = ab.length_squared();
        let t = if len_sq > 1e-12 {
            ((hit_v - a).dot(ab) / len_sq).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let closest = a + ab * t;
        candidates.push(((hit_v - closest).length_squared(), ei));
    }
    candidates.sort_by(|a, b| a.0.total_cmp(&b.0));

    for &(_, ei) in candidates.iter().take(24) {
        if let Some(circ) = detect_circular_feature(&index, ei) {
            return Some(DetectedCylinder {
                center: circ.center,
                axis: circ.normal,
                radius_mm: circ.radius_mm,
            });
        }
    }

    None
}

fn detect_cylindrical_wall_patch(mesh: &TriMesh, hit_tri: usize) -> Option<DetectedCylinder> {
    let seed_n = Vec3::from_array(*mesh.tri_normals.get(hit_tri)?).normalize_or_zero();
    if seed_n.length_squared() < 0.5 {
        return None;
    }

    // Quantize positions to 1e-3 mm so unwelded STL cylinders still connect cleanly.
    let quant = |p: [f32; 3]| -> [i64; 3] {
        [
            (f64::from(p[0]) * 1000.0).round() as i64,
            (f64::from(p[1]) * 1000.0).round() as i64,
            (f64::from(p[2]) * 1000.0).round() as i64,
        ]
    };

    let mut pos_to_id: HashMap<[i64; 3], u32> = HashMap::with_capacity(mesh.positions.len());
    let mut welded_ids: Vec<u32> = Vec::with_capacity(mesh.positions.len());
    for &p in &mesh.positions {
        let key = quant(p);
        let next_id = pos_to_id.len() as u32;
        let id = *pos_to_id.entry(key).or_insert(next_id);
        welded_ids.push(id);
    }

    let mut edge_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(mesh.indices.len() * 2);
    for (ti, &[a, b, c]) in mesh.indices.iter().enumerate() {
        let (Some(&wa), Some(&wb), Some(&wc)) = (
            welded_ids.get(a as usize),
            welded_ids.get(b as usize),
            welded_ids.get(c as usize),
        ) else {
            continue;
        };
        for (u, v) in [(wa, wb), (wb, wc), (wc, wa)] {
            edge_tris.entry((u.min(v), u.max(v))).or_default().push(ti);
        }
    }

    // BFS flood-fill across smooth dihedral edges (dot > 0.85, i.e. < ~31.8° between adjacent facets).
    let mut visited: HashSet<usize> = HashSet::new();
    let mut queue = std::collections::VecDeque::new();
    visited.insert(hit_tri);
    queue.push_back(hit_tri);

    let mut patch_tris: Vec<usize> = Vec::new();
    while let Some(ti) = queue.pop_front() {
        patch_tris.push(ti);
        let Some(&[a, b, c]) = mesh.indices.get(ti) else {
            continue;
        };
        let n_cur = mesh
            .tri_normals
            .get(ti)
            .copied()
            .map(Vec3::from_array)
            .unwrap_or(Vec3::Z);
        let (Some(&wa), Some(&wb), Some(&wc)) = (
            welded_ids.get(a as usize),
            welded_ids.get(b as usize),
            welded_ids.get(c as usize),
        ) else {
            continue;
        };
        for (u, v) in [(wa, wb), (wb, wc), (wc, wa)] {
            if let Some(nbs) = edge_tris.get(&(u.min(v), u.max(v))) {
                for &nb in nbs {
                    if visited.contains(&nb) {
                        continue;
                    }
                    let n_nb = mesh
                        .tri_normals
                        .get(nb)
                        .copied()
                        .map(Vec3::from_array)
                        .unwrap_or(Vec3::Z);
                    if n_cur.dot(n_nb) > 0.85 {
                        visited.insert(nb);
                        queue.push_back(nb);
                    }
                }
            }
        }
    }

    fit_cylinder_to_patch(mesh, &welded_ids, &patch_tris, seed_n)
}

/// Fit a cylinder to a pre-collected smooth curved triangle patch.
pub(crate) fn fit_cylinder_to_patch(
    mesh: &TriMesh,
    welded_ids: &[u32],
    patch_tris: &[usize],
    seed_n: Vec3,
) -> Option<DetectedCylinder> {
    if patch_tris.len() < 4 {
        return None;
    }

    // Build area-weighted normal scatter matrix and collect unique patch vertices.
    let mut normal_mat = [[0.0_f64; 3]; 3];
    let mut min_dot_seed = 1.0_f32;
    let mut unique_wverts: HashSet<u32> = HashSet::new();
    let mut patch_pts: Vec<[f32; 3]> = Vec::new();

    for &ti in patch_tris {
        let Some(&[a, b, c]) = mesh.indices.get(ti) else {
            continue;
        };
        let (Some(&pa), Some(&pb), Some(&pc)) = (
            mesh.positions.get(a as usize),
            mesh.positions.get(b as usize),
            mesh.positions.get(c as usize),
        ) else {
            continue;
        };
        let n = mesh
            .tri_normals
            .get(ti)
            .copied()
            .map(Vec3::from_array)
            .unwrap_or(Vec3::Z)
            .normalize_or_zero();
        min_dot_seed = min_dot_seed.min(n.dot(seed_n));
        let area = 0.5
            * (Vec3::from_array(pb) - Vec3::from_array(pa))
                .cross(Vec3::from_array(pc) - Vec3::from_array(pa))
                .length();
        let w = f64::from(area.max(1e-6));
        let nd = [f64::from(n.x), f64::from(n.y), f64::from(n.z)];
        for r in 0..3 {
            for col in 0..3 {
                normal_mat[r][col] += w * nd[r] * nd[col];
            }
        }
        for (vi, p) in [(a, pa), (b, pb), (c, pc)] {
            if let Some(&wid) = welded_ids.get(vi as usize)
                && unique_wverts.insert(wid)
            {
                patch_pts.push(p);
            }
        }
    }

    // If all normals are nearly parallel, this is a flat face, not a cylindrical wall.
    if min_dot_seed > 0.995 || patch_pts.len() < 5 {
        return None;
    }

    // Cylinder axis is perpendicular to all cylinder wall normals => smallest eigenvector of normal_mat.
    let axis = smallest_eigenvector_3x3(normal_mat)?;
    let (u_arr, v_arr) = orthonormal_basis_f64(axis.to_array());
    let (u, v) = (DVec3::from_array(u_arr), DVec3::from_array(v_arr));

    let n_pts = patch_pts.len() as f64;
    let mut mean = DVec3::ZERO;
    for &p in &patch_pts {
        mean += DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]));
    }
    mean /= n_pts;

    let mut pts_2d: Vec<[f64; 2]> = Vec::with_capacity(patch_pts.len());
    for &p in &patch_pts {
        let d = DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2])) - mean;
        pts_2d.push([d.dot(u), d.dot(v)]);
    }

    // Algebraic Kåsa circle fit in the cross-section plane perpendicular to `axis`.
    let mut s_xx = 0.0_f64;
    let mut s_xy = 0.0_f64;
    let mut s_yy = 0.0_f64;
    let mut s_x = 0.0_f64;
    let mut s_y = 0.0_f64;
    let mut rhs = [0.0_f64; 3];
    for &[x, y] in &pts_2d {
        let z = x * x + y * y;
        s_xx += x * x;
        s_xy += x * y;
        s_yy += y * y;
        s_x += x;
        s_y += y;
        rhs[0] += z * x;
        rhs[1] += z * y;
        rhs[2] += z;
    }

    let mat = DMat3::from_cols(
        DVec3::new(s_xx, s_xy, s_x),
        DVec3::new(s_xy, s_yy, s_y),
        DVec3::new(s_x, s_y, n_pts),
    );
    let det = mat.determinant();
    if !det.is_finite() || det.abs() < 1e-12 {
        return None;
    }
    let sol = mat.inverse() * DVec3::from_array(rhs);
    if !sol.is_finite() {
        return None;
    }
    let cx = 0.5 * sol.x;
    let cy = 0.5 * sol.y;
    let r_sq = cx * cx + cy * cy + sol.z;
    if !r_sq.is_finite() || r_sq <= 1e-6 {
        return None;
    }
    let r = r_sq.sqrt();
    if !r.is_finite() || r < 0.2 || r > 1e5 {
        return None;
    }

    let mut err_sq_sum = 0.0_f64;
    for &[x, y] in &pts_2d {
        let dr = (x - cx).hypot(y - cy) - r;
        err_sq_sum += dr * dr;
    }
    let rms = (err_sq_sum / n_pts).sqrt();
    if !rms.is_finite() || rms > (r * 0.06).max(0.15) {
        return None;
    }

    let center_d = mean + u * cx + v * cy;
    Some(DetectedCylinder {
        center: [center_d.x as f32, center_d.y as f32, center_d.z as f32],
        axis: [axis.x as f32, axis.y as f32, axis.z as f32],
        radius_mm: r as f32,
    })
}

/// Exact 3D circumcircle passing through three non-collinear points `p0`, `p1`, `p2`.
#[must_use]
pub fn circle_from_three_points(
    p0: [f32; 3],
    p1: [f32; 3],
    p2: [f32; 3],
) -> Option<CircularMeasurement> {
    let a = DVec3::new(f64::from(p0[0]), f64::from(p0[1]), f64::from(p0[2]));
    let b = DVec3::new(f64::from(p1[0]), f64::from(p1[1]), f64::from(p1[2]));
    let c = DVec3::new(f64::from(p2[0]), f64::from(p2[1]), f64::from(p2[2]));

    let ab = b - a;
    let ac = c - a;
    let cross = ab.cross(ac);
    let cross_sq = cross.length_squared();
    if cross_sq < 1e-12 {
        return None;
    }
    let ab_sq = ab.length_squared();
    let ac_sq = ac.length_squared();

    let offset = (cross.cross(ab) * ac_sq + ac.cross(cross) * ab_sq) / (2.0 * cross_sq);
    let center_d = a + offset;
    let radius = offset.length();
    if !radius.is_finite() || radius < 1e-4 || radius > 1e6 {
        return None;
    }
    let n_len = cross_sq.sqrt();
    let normal = [
        (cross.x / n_len) as f32,
        (cross.y / n_len) as f32,
        (cross.z / n_len) as f32,
    ];
    let center = [center_d.x as f32, center_d.y as f32, center_d.z as f32];
    let r = radius as f32;
    Some(CircularMeasurement {
        center,
        normal,
        radius_mm: r,
        diameter_mm: r * 2.0,
        rms_error_mm: 0.0,
        arc_deg: 360.0,
        loop_points: vec![p0, p1, p2],
        method: CircularMethod::ThreePoint,
    })
}

/// 1-click wall-thickness probe measurement result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThicknessProbeMeasurement {
    pub instance_id: InstanceId,
    pub entry_point: [f32; 3],
    pub exit_point: [f32; 3],
    pub entry_normal: [f32; 3],
    pub thickness_mm: f32,
    pub below_threshold: bool,
}

/// Probe local wall thickness at `world_point` (outward `world_normal`) on `instance_id`
/// using BVH-accelerated inward raycasting (`-normal` + narrow 6-ray cone).
#[must_use]
pub fn probe_wall_thickness(
    job: &BuildJob,
    bvh: &MeshBvh,
    instance_id: InstanceId,
    tri_index: usize,
    world_point: [f32; 3],
    world_normal: [f32; 3],
    min_wall_mm: f32,
) -> Option<ThicknessProbeMeasurement> {
    let inst = job.instances.iter().find(|i| i.id == instance_id)?;
    let proto = job.part(inst.part_id)?;
    let wn = Vec3::from_array(world_normal).normalize_or_zero();
    if wn.length_squared() < 1e-8 {
        return None;
    }

    let m = &inst.transform;
    let lin = DMat3::from_cols(
        DVec3::new(f64::from(m[0][0]), f64::from(m[1][0]), f64::from(m[2][0])),
        DVec3::new(f64::from(m[0][1]), f64::from(m[1][1]), f64::from(m[2][1])),
        DVec3::new(f64::from(m[0][2]), f64::from(m[1][2]), f64::from(m[2][2])),
    );
    let det = lin.determinant();
    let (local_origin, local_inward) = if det.is_finite() && det.abs() >= 1e-12 {
        let inv = lin.inverse();
        let lo = inv
            * DVec3::new(
                f64::from(world_point[0] - m[0][3]),
                f64::from(world_point[1] - m[1][3]),
                f64::from(world_point[2] - m[2][3]),
            );
        let ld = inv * DVec3::new(f64::from(-wn.x), f64::from(-wn.y), f64::from(-wn.z));
        if lo.is_finite() && ld.is_finite() {
            (
                Vec3::new(lo.x as f32, lo.y as f32, lo.z as f32),
                Vec3::new(ld.x as f32, ld.y as f32, ld.z as f32),
            )
        } else {
            (Vec3::ZERO, Vec3::NEG_Z)
        }
    } else {
        (Vec3::ZERO, Vec3::NEG_Z)
    };
    let local_dir = local_inward.normalize_or_zero();
    if local_dir.length_squared() < 1e-8 {
        return None;
    }

    let eps = 1e-3_f32;
    let max_t = 1e5_f32;
    let mut best_dist = f32::INFINITY;
    let mut best_exit_world: Option<[f32; 3]> = None;
    let wp_v = Vec3::from_array(world_point);

    // 1. Primary axial inward ray along -normal.
    if let Some((t, hit_tri)) = bvh.raycast(
        &proto.mesh,
        local_origin.to_array(),
        local_dir.to_array(),
        eps,
        max_t,
        Some(tri_index),
    ) {
        let local_exit = local_origin + local_dir * t;
        let world_exit = transform_point(&inst.transform, local_exit.to_array());
        let d = wp_v.distance(Vec3::from_array(world_exit));
        if d.is_finite() && d > 1e-4 {
            // Check opposing normal when possible; accept axial hit even on non-manifold thin walls.
            let _ = hit_tri;
            best_dist = d;
            best_exit_world = Some(world_exit);
        }
    }

    // 2. Narrow 6-ray cone (8 deg) around -normal to catch slightly tilted opposite walls.
    let (u, v) = orthonormal_basis(local_dir.to_array());
    let (u, v) = (Vec3::from_array(u), Vec3::from_array(v));
    let tilt = 8.0_f32.to_radians();
    let (sin_t, cos_t) = tilt.sin_cos();
    for k in 0..6 {
        let ang = (k as f32) * (std::f32::consts::TAU / 6.0);
        let (sa, ca) = ang.sin_cos();
        let ray_dir = (local_dir * cos_t + (u * ca + v * sa) * sin_t).normalize_or_zero();
        if let Some((t, hit_tri)) = bvh.raycast(
            &proto.mesh,
            local_origin.to_array(),
            ray_dir.to_array(),
            eps,
            max_t,
            Some(tri_index),
        ) {
            let hit_n = Vec3::from_array(proto.mesh.tri_normals.get(hit_tri).copied().unwrap_or([0.0; 3]));
            // Only accept cone hits that strike an opposing wall (outward normal points away from inward ray).
            if hit_n.dot(local_dir) > 0.25 {
                let local_exit = local_origin + ray_dir * t;
                let world_exit = transform_point(&inst.transform, local_exit.to_array());
                let d = wp_v.distance(Vec3::from_array(world_exit));
                if d.is_finite() && d > 1e-4 && d < best_dist {
                    best_dist = d;
                    best_exit_world = Some(world_exit);
                }
            }
        }
    }

    let exit_point = best_exit_world?;
    let threshold = clamp_finite(min_wall_mm, 0.8, 0.05, 50.0);
    Some(ThicknessProbeMeasurement {
        instance_id,
        entry_point: world_point,
        exit_point,
        entry_normal: wn.to_array(),
        thickness_mm: best_dist,
        below_threshold: best_dist < threshold,
    })
}

/// Face-to-face distance and dihedral angle measurement result.
#[derive(Debug, Clone, PartialEq)]
pub struct FaceToFaceMeasurement {
    pub face_a_tris: Vec<[[f32; 3]; 3]>,
    pub face_b_tris: Vec<[[f32; 3]; 3]>,
    pub normal_a: [f32; 3],
    pub normal_b: [f32; 3],
    pub closest_a: [f32; 3],
    pub closest_b: [f32; 3],
    pub min_distance_mm: f32,
    pub perpendicular_distance_mm: Option<f32>,
    pub angle_deg: f32,
}

/// Collect connected coplanar triangles around `seed_tri` on `instance_id` in world space.
#[must_use]
pub fn collect_coplanar_face(
    job: &BuildJob,
    instance_id: InstanceId,
    seed_tri: usize,
) -> Option<(Vec<[[f32; 3]; 3]>, [f32; 3])> {
    let inst = job.instances.iter().find(|i| i.id == instance_id)?;
    let proto = job.part(inst.part_id)?;
    let mesh = &proto.mesh;
    let seed = *mesh.indices.get(seed_tri)?;
    let seed_n = Vec3::from_array(mesh.tri_normals.get(seed_tri).copied().unwrap_or([0.0, 0.0, 1.0]));
    let v0 = Vec3::from_array(*mesh.positions.get(seed[0] as usize)?);
    let seed_d = seed_n.dot(v0);

    let mut tris = Vec::new();
    for (ti, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
        let n = Vec3::from_array(mesh.tri_normals.get(ti).copied().unwrap_or([0.0, 0.0, 1.0]));
        if n.dot(seed_n) < 0.996 {
            continue;
        }
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.positions.get(i0 as usize),
            mesh.positions.get(i1 as usize),
            mesh.positions.get(i2 as usize),
        ) else {
            continue;
        };
        if (seed_n.dot(Vec3::from_array(a)) - seed_d).abs() > 0.05 {
            continue;
        }
        tris.push([
            transform_point(&inst.transform, a),
            transform_point(&inst.transform, b),
            transform_point(&inst.transform, c),
        ]);
    }
    if tris.is_empty() {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.positions.get(seed[0] as usize),
            mesh.positions.get(seed[1] as usize),
            mesh.positions.get(seed[2] as usize),
        ) else {
            return None;
        };
        tris.push([
            transform_point(&inst.transform, a),
            transform_point(&inst.transform, b),
            transform_point(&inst.transform, c),
        ]);
    }
    let wn = (linear_mat3(&inst.transform) * seed_n).normalize_or_zero().to_array();
    Some((tris, wn))
}

/// Compute exact face-to-face distance, parallel perpendicular offset, and dihedral angle.
#[must_use]
pub fn measure_face_to_face(
    face_a_tris: Vec<[[f32; 3]; 3]>,
    normal_a: [f32; 3],
    face_b_tris: Vec<[[f32; 3]; 3]>,
    normal_b: [f32; 3],
) -> Option<FaceToFaceMeasurement> {
    if face_a_tris.is_empty() || face_b_tris.is_empty() {
        return None;
    }
    let na = Vec3::from_array(normal_a).normalize_or_zero();
    let nb = Vec3::from_array(normal_b).normalize_or_zero();
    let dot = na.dot(nb).clamp(-1.0, 1.0);
    // Dihedral angle between planes (0° = parallel same normal, 180° = antiparallel opposite faces).
    let angle_deg = dot.acos().to_degrees();
    let is_parallel = dot.abs() >= 2.0_f32.to_radians().cos();

    let centroid_a = face_centroid(&face_a_tris);
    let centroid_b = face_centroid(&face_b_tris);
    let ca_v = Vec3::from_array(centroid_a);
    let cb_v = Vec3::from_array(centroid_b);

    let perpendicular_distance_mm = if is_parallel {
        Some((cb_v - ca_v).dot(na).abs())
    } else {
        None
    };

    // Sample vertices + centroids to find crisp closest connector segment between the two faces.
    let mut pts_a = Vec::with_capacity(face_a_tris.len() * 3 + 1);
    pts_a.push(centroid_a);
    for tri in &face_a_tris {
        pts_a.extend_from_slice(tri);
    }
    let mut pts_b = Vec::with_capacity(face_b_tris.len() * 3 + 1);
    pts_b.push(centroid_b);
    for tri in &face_b_tris {
        pts_b.extend_from_slice(tri);
    }

    let mut best_d2 = f32::INFINITY;
    let mut closest_a = centroid_a;
    let mut closest_b = centroid_b;

    if is_parallel {
        // For parallel faces, drop perpendicular from centroid_a onto plane B for a clean visual line.
        let signed = (cb_v - ca_v).dot(na);
        closest_a = centroid_a;
        closest_b = (ca_v + na * signed).to_array();
        best_d2 = signed * signed;
    } else {
        // Cap quadratic search on dense planar faces by striding deterministically.
        let step_a = (pts_a.len() / 256).max(1);
        let step_b = (pts_b.len() / 256).max(1);
        for &pa in pts_a.iter().step_by(step_a) {
            let pa_v = Vec3::from_array(pa);
            for &pb in pts_b.iter().step_by(step_b) {
                let d2 = pa_v.distance_squared(Vec3::from_array(pb));
                if d2 < best_d2 {
                    best_d2 = d2;
                    closest_a = pa;
                    closest_b = pb;
                }
            }
        }
    }

    Some(FaceToFaceMeasurement {
        face_a_tris,
        face_b_tris,
        normal_a: na.to_array(),
        normal_b: nb.to_array(),
        closest_a,
        closest_b,
        min_distance_mm: best_d2.max(0.0).sqrt(),
        perpendicular_distance_mm,
        angle_deg,
    })
}

/// Configuration for full-part SLS wall-thickness heatmap analysis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WallThicknessConfig {
    /// Critical minimum wall thickness in millimetres (default `0.8 mm` for PA12 SLS).
    pub min_wall_mm: f32,
    /// Upper warning multiplier (`warn_mm = min_wall_mm * warn_multiplier`, default `1.5`).
    pub warn_multiplier: f32,
}

impl Default for WallThicknessConfig {
    fn default() -> Self {
        Self {
            min_wall_mm: 0.8,
            warn_multiplier: 1.5,
        }
    }
}

impl WallThicknessConfig {
    /// Return a sanitized, finite configuration safe for hostile inputs.
    #[must_use]
    pub fn sanitized(self) -> Self {
        let min_wall_mm = clamp_finite(self.min_wall_mm, 0.8, 0.1, 20.0);
        let warn_multiplier = clamp_finite(self.warn_multiplier, 1.5, 1.05, 4.0);
        Self {
            min_wall_mm,
            warn_multiplier,
        }
    }
}

/// Single world-space triangle flagged as thin or warning-band in the wall-thickness heatmap.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThinWallFace {
    pub verts: [[f32; 3]; 3],
    pub normal: [f32; 3],
    pub thickness_mm: f32,
    /// Quantized severity band in `0..THICKNESS_BANDS` (`0` = mild warning, `THICKNESS_BANDS - 1` = critically thin).
    pub band: u8,
}

/// Per-instance summary of wall-thickness analysis.
#[derive(Debug, Clone, PartialEq)]
pub struct PartThicknessSummary {
    pub instance_id: InstanceId,
    pub name: String,
    pub thin_tri_count: usize,
    pub total_tri_count: usize,
    pub thin_area_mm2: f64,
    pub total_area_mm2: f64,
    pub thin_area_pct: f32,
    pub min_thickness_mm: Option<f32>,
}

/// Full-part wall-thickness heatmap report.
#[derive(Debug, Clone, PartialEq)]
pub struct WallThicknessReport {
    pub config: WallThicknessConfig,
    pub total_thin_tris: usize,
    pub total_thin_area_mm2: f64,
    pub total_surface_area_mm2: f64,
    pub thin_area_pct: f32,
    pub min_thickness_mm: Option<f32>,
    pub affected_part_count: usize,
    pub parts: Vec<PartThicknessSummary>,
    pub faces: Vec<ThinWallFace>,
}

/// Normalized severity `[0.0, 1.0]` for discrete heatmap band index `0..THICKNESS_BANDS`.
#[must_use]
pub fn band_severity(band: usize) -> f32 {
    crate::stair::band_severity(band)
}

/// Map normalized thin-wall severity `0.0` (warning yellow-amber) .. `1.0` (critical crimson red) to RGBA.
#[must_use]
pub fn thickness_rgba(severity: f32) -> [u8; 4] {
    severity_rgba(severity)
}

/// Default thin-wall warning threshold (mm) checked on STL/3MF import.
pub const IMPORT_THIN_WALL_THRESHOLD_MM: f32 = 0.6;

/// Compute the minimum inward wall thickness (mm) at triangle `tri_i` up to `local_max_t`,
/// returning `(triangle_area_mm2, min_thickness_mm)`.
fn raycast_inward_wall_thickness(
    mesh: &TriMesh,
    bvh: &MeshBvh,
    tri_i: usize,
    tf: &Transform3x4,
    local_max_t: f32,
) -> (f64, Option<f32>) {
    let &[i0, i1, i2] = &mesh.indices[tri_i];
    let (Some(&a_loc), Some(&b_loc), Some(&c_loc)) = (
        mesh.positions.get(i0 as usize),
        mesh.positions.get(i1 as usize),
        mesh.positions.get(i2 as usize),
    ) else {
        return (0.0, None);
    };
    let a = transform_point(tf, a_loc);
    let b = transform_point(tf, b_loc);
    let c = transform_point(tf, c_loc);
    let area = crate::model::triangle_area(a, b, c);
    if area <= 1e-10 {
        return (0.0, None);
    }

    let local_n = Vec3::from_array(mesh.tri_normals.get(tri_i).copied().unwrap_or([0.0, 0.0, 1.0]));
    let inward = (-local_n).normalize_or_zero();
    if inward.length_squared() < 1e-8 {
        return (area, None);
    }
    let centroid_loc = (Vec3::from_array(a_loc) + Vec3::from_array(b_loc) + Vec3::from_array(c_loc)) / 3.0;
    let centroid_w = Vec3::from_array(transform_point(tf, centroid_loc.to_array()));

    let mut best_mm = f32::INFINITY;
    if let Some((t, _)) = bvh.raycast(
        mesh,
        centroid_loc.to_array(),
        inward.to_array(),
        1e-3,
        local_max_t,
        Some(tri_i),
    ) {
        let hit_w = Vec3::from_array(transform_point(tf, (centroid_loc + inward * t).to_array()));
        let d = centroid_w.distance(hit_w);
        if d.is_finite() && d > 1e-4 {
            best_mm = best_mm.min(d);
        }
    }
    // 4-ray narrow 10 deg cone for robust thin-rib / fillet capture
    let (u, v) = orthonormal_basis(inward.to_array());
    let (u, v) = (Vec3::from_array(u), Vec3::from_array(v));
    let (sin_t, cos_t) = 10.0_f32.to_radians().sin_cos();
    for &(cu, cv) in &[(1.0_f32, 0.0_f32), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
        let dir = (inward * cos_t + (u * cu + v * cv) * sin_t).normalize_or_zero();
        if let Some((t, hit_tri)) = bvh.raycast(
            mesh,
            centroid_loc.to_array(),
            dir.to_array(),
            1e-3,
            local_max_t,
            Some(tri_i),
        ) {
            let hn = Vec3::from_array(mesh.tri_normals.get(hit_tri).copied().unwrap_or([0.0; 3]));
            if hn.dot(inward) > 0.25 {
                let hit_w = Vec3::from_array(transform_point(tf, (centroid_loc + dir * t).to_array()));
                let d = centroid_w.distance(hit_w);
                if d.is_finite() && d > 1e-4 {
                    best_mm = best_mm.min(d);
                }
            }
        }
    }

    let hit = (best_mm.is_finite()).then_some(best_mm);
    (area, hit)
}

/// Maximum triangles raycast during fast import thin-wall screening.
/// High-poly meshes are evenly strided to this cap so import stays snappy;
/// full-mesh 5-ray cone analysis remains in [`analyze_wall_thickness`].
const MAX_IMPORT_THIN_WALL_SAMPLES: usize = 8_192;

/// Detect whether `mesh` (under `tf`) has any walls thinner than `threshold_mm`.
///
/// Uses a fast single-ray inward check (strided on very high-poly meshes) so
/// import screening completes in milliseconds. Returns `Some(min_thickness_mm)`
/// when at least one sampled triangle measures strictly below `threshold_mm`.
#[must_use]
pub fn detect_thin_walls_below(mesh: &TriMesh, tf: &Transform3x4, threshold_mm: f32) -> Option<f32> {
    let n_tris = mesh.indices.len();
    if n_tris == 0 || !threshold_mm.is_finite() || threshold_mm <= 0.0 {
        return None;
    }
    let bvh = MeshBvh::build(mesh);
    let scale_est = transform_scale_estimate(tf).max(1e-4);
    let local_max_t = (threshold_mm / scale_est) * 1.05;
    let stride = (n_tris / MAX_IMPORT_THIN_WALL_SAMPLES).max(1);
    let sample_count = n_tris.div_ceil(stride);
    let min_mm = (0..sample_count)
        .into_par_iter()
        .filter_map(|s| {
            let tri_i = s * stride;
            let &[i0, i1, i2] = mesh.indices.get(tri_i)?;
            let (&a_loc, &b_loc, &c_loc) = (
                mesh.positions.get(i0 as usize)?,
                mesh.positions.get(i1 as usize)?,
                mesh.positions.get(i2 as usize)?,
            );
            let local_n = Vec3::from_array(mesh.tri_normals.get(tri_i).copied().unwrap_or([0.0, 0.0, 1.0]));
            let inward = (-local_n).normalize_or_zero();
            if inward.length_squared() < 1e-8 {
                return None;
            }
            let centroid_loc =
                (Vec3::from_array(a_loc) + Vec3::from_array(b_loc) + Vec3::from_array(c_loc)) / 3.0;
            let (t, _) = bvh.raycast(
                mesh,
                centroid_loc.to_array(),
                inward.to_array(),
                1e-3,
                local_max_t,
                Some(tri_i),
            )?;
            let centroid_w = Vec3::from_array(transform_point(tf, centroid_loc.to_array()));
            let hit_w = Vec3::from_array(transform_point(tf, (centroid_loc + inward * t).to_array()));
            let d = centroid_w.distance(hit_w);
            (d.is_finite() && d > 1e-4 && d < threshold_mm).then_some(d)
        })
        .reduce(|| f32::INFINITY, f32::min);
    (min_mm.is_finite() && min_mm < threshold_mm).then_some(min_mm)
}

/// Run parallel BVH-accelerated wall-thickness heatmap analysis across `target_ids`.
#[must_use]
pub fn analyze_wall_thickness(
    job: &BuildJob,
    target_ids: &[InstanceId],
    config: WallThicknessConfig,
    bvh_cache: &HashMap<PartId, MeshBvh>,
) -> WallThicknessReport {
    let cfg = config.sanitized();
    let warn_limit = cfg.min_wall_mm * cfg.warn_multiplier;

    let mut total_thin_tris = 0usize;
    let mut total_thin_area_mm2 = 0.0_f64;
    let mut total_surface_area_mm2 = 0.0_f64;
    let mut global_min: Option<f32> = None;
    let mut affected_part_count = 0usize;
    let mut parts = Vec::with_capacity(target_ids.len());
    let mut all_faces: Vec<ThinWallFace> = Vec::new();

    for &iid in target_ids {
        let Some(inst) = job.instances.iter().find(|i| i.id == iid) else {
            continue;
        };
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let owned_bvh;
        let bvh = if let Some(cached) = bvh_cache.get(&inst.part_id) {
            cached
        } else {
            owned_bvh = MeshBvh::build(&proto.mesh);
            &owned_bvh
        };

        let mesh = &proto.mesh;
        let tf = inst.transform;
        let scale_est = transform_scale_estimate(&tf).max(1e-4);
        let local_max_t = (warn_limit / scale_est) * 1.15;

        // Evaluate all triangles in parallel via rayon.
        let tri_results: Vec<(f64, Option<f32>, Option<ThinWallFace>)> = (0..mesh.indices.len())
            .into_par_iter()
            .map(|tri_i| {
                let (area, hit) = raycast_inward_wall_thickness(mesh, bvh, tri_i, &tf, local_max_t);
                let Some(best_mm) = hit.filter(|&mm| mm <= warn_limit) else {
                    return (area, None, None);
                };
                let &[i0, i1, i2] = &mesh.indices[tri_i];
                let (Some(&a_loc), Some(&b_loc), Some(&c_loc)) = (
                    mesh.positions.get(i0 as usize),
                    mesh.positions.get(i1 as usize),
                    mesh.positions.get(i2 as usize),
                ) else {
                    return (area, None, None);
                };
                let a = transform_point(&tf, a_loc);
                let b = transform_point(&tf, b_loc);
                let c = transform_point(&tf, c_loc);

                // Severity: 0.0 at warn_limit -> 0.5 at min_wall_mm -> 1.0 at <= 0.35 * min_wall_mm
                let sev = if best_mm >= cfg.min_wall_mm {
                    let span = (warn_limit - cfg.min_wall_mm).max(1e-4);
                    0.5 * (1.0 - ((best_mm - cfg.min_wall_mm) / span).clamp(0.0, 1.0))
                } else {
                    let floor = cfg.min_wall_mm * 0.35;
                    let span = (cfg.min_wall_mm - floor).max(1e-4);
                    0.5 + 0.5 * (1.0 - ((best_mm - floor) / span).clamp(0.0, 1.0))
                };
                let band = severity_band(sev) as u8;
                let local_n = Vec3::from_array(
                    mesh.tri_normals.get(tri_i).copied().unwrap_or([0.0, 0.0, 1.0]),
                );
                let wn = (linear_mat3(&tf) * local_n).normalize_or_zero().to_array();
                let face = ThinWallFace {
                    verts: [a, b, c],
                    normal: wn,
                    thickness_mm: best_mm,
                    band,
                };
                (area, Some(best_mm), Some(face))
            })
            .collect();

        let mut part_thin_tris = 0usize;
        let mut part_thin_area = 0.0_f64;
        let mut part_total_area = 0.0_f64;
        let mut part_min: Option<f32> = None;

        for (area, thick_opt, face_opt) in tri_results {
            part_total_area += area;
            if let Some(t) = thick_opt {
                part_min = Some(part_min.map_or(t, |cur| cur.min(t)));
                if t < cfg.min_wall_mm {
                    part_thin_tris += 1;
                    part_thin_area += area;
                }
            }
            if let Some(face) = face_opt {
                all_faces.push(face);
            }
        }

        if part_thin_tris > 0 {
            affected_part_count += 1;
        }
        if let Some(pm) = part_min {
            global_min = Some(global_min.map_or(pm, |cur| cur.min(pm)));
        }
        total_thin_tris += part_thin_tris;
        total_thin_area_mm2 += part_thin_area;
        total_surface_area_mm2 += part_total_area;

        let thin_area_pct = if part_total_area > 1e-9 {
            ((part_thin_area / part_total_area) * 100.0).clamp(0.0, 100.0) as f32
        } else {
            0.0
        };
        parts.push(PartThicknessSummary {
            instance_id: iid,
            name: proto.name.clone(),
            thin_tri_count: part_thin_tris,
            total_tri_count: mesh.indices.len(),
            thin_area_mm2: part_thin_area,
            total_area_mm2: part_total_area,
            thin_area_pct,
            min_thickness_mm: part_min,
        });
    }

    let thin_area_pct = if total_surface_area_mm2 > 1e-9 {
        ((total_thin_area_mm2 / total_surface_area_mm2) * 100.0).clamp(0.0, 100.0) as f32
    } else {
        0.0
    };

    WallThicknessReport {
        config: cfg,
        total_thin_tris,
        total_thin_area_mm2,
        total_surface_area_mm2,
        thin_area_pct,
        min_thickness_mm: global_min,
        affected_part_count,
        parts,
        faces: all_faces,
    }
}

// ---------------------------------------------------------------------------
// Internal geometry helpers
// ---------------------------------------------------------------------------

fn trace_smooth_chain(
    index: &FeatureEdgeIndex,
    verts: &mut Vec<usize>,
    visited_edges: &mut HashSet<usize>,
    start_vertex: usize,
    closed: &mut bool,
) {
    let max_steps = 1024usize;
    let mut plane_normal: Option<Vec3> = None;

    for _ in 0..max_steps {
        if verts.len() < 2 {
            break;
        }
        let prev_v = verts[verts.len() - 2];
        let curr_v = verts[verts.len() - 1];
        let p_prev = Vec3::from_array(index.vertices[prev_v].pos);
        let p_curr = Vec3::from_array(index.vertices[curr_v].pos);
        let incoming = (p_curr - p_prev).normalize_or_zero();
        if incoming.length_squared() < 1e-8 {
            break;
        }

        let mut best_next: Option<(f32, usize, usize, Vec3)> = None;
        for &ei in &index.vertices[curr_v].edges {
            if visited_edges.contains(&ei) {
                continue;
            }
            let edge = index.edges[ei];
            let next_v = if edge.v0 == curr_v {
                edge.v1
            } else if edge.v1 == curr_v {
                edge.v0
            } else {
                continue;
            };
            let p_next = Vec3::from_array(index.vertices[next_v].pos);
            let outgoing = (p_next - p_curr).normalize_or_zero();
            if outgoing.length_squared() < 1e-8 {
                continue;
            }
            let turn_dot = incoming.dot(outgoing);
            // Reject sharp corners (>= 60 deg turn) so rectangular faces never chain as circles.
            if turn_dot < 0.50 {
                continue;
            }
            // Reject collinear straight runs if they break out of established plane.
            if let Some(pn) = plane_normal {
                let out_of_plane = outgoing.dot(pn).abs();
                if out_of_plane > 0.22 {
                    continue;
                }
            }
            // Prefer smoothest continuation (highest turn_dot).
            if best_next.is_none_or(|(best_dot, _, _, _)| turn_dot > best_dot) {
                best_next = Some((turn_dot, ei, next_v, outgoing));
            }
        }

        let Some((_, best_ei, next_v, outgoing)) = best_next else {
            break;
        };
        if plane_normal.is_none() {
            let c = incoming.cross(outgoing);
            if c.length_squared() > 1e-6 {
                plane_normal = Some(c.normalize_or_zero());
            }
        }
        visited_edges.insert(best_ei);
        verts.push(next_v);
        if next_v == start_vertex {
            *closed = true;
            break;
        }
    }
}

fn fit_circle_3d(
    pts: &[[f32; 3]],
    closed: bool,
    method: CircularMethod,
) -> Option<CircularMeasurement> {
    let n = pts.len() as f64;
    if pts.len() < 3 {
        return None;
    }
    let mut mean = [0.0_f64; 3];
    for p in pts {
        mean[0] += f64::from(p[0]);
        mean[1] += f64::from(p[1]);
        mean[2] += f64::from(p[2]);
    }
    mean = [mean[0] / n, mean[1] / n, mean[2] / n];

    // 3x3 symmetric covariance matrix
    let mut cov = [[0.0_f64; 3]; 3];
    for p in pts {
        let d = [
            f64::from(p[0]) - mean[0],
            f64::from(p[1]) - mean[1],
            f64::from(p[2]) - mean[2],
        ];
        for r in 0..3 {
            for c in 0..3 {
                cov[r][c] += d[r] * d[c];
            }
        }
    }

    let plane_n = smallest_eigenvector_3x3(cov)?;
    let (u_arr, v_arr) = orthonormal_basis_f64(plane_n.to_array());
    let (u, v) = (DVec3::from_array(u_arr), DVec3::from_array(v_arr));

    // Project onto 2D plane coordinates (x_i, y_i)
    let mut pts_2d = Vec::with_capacity(pts.len());
    let mut max_out_of_plane = 0.0_f64;
    for p in pts {
        let d = DVec3::new(
            f64::from(p[0]) - mean[0],
            f64::from(p[1]) - mean[1],
            f64::from(p[2]) - mean[2],
        );
        max_out_of_plane = max_out_of_plane.max(d.dot(plane_n).abs());
        pts_2d.push([d.dot(u), d.dot(v)]);
    }

    // Algebraic Kasa circle fit: x^2 + y^2 = A*x + B*y + C
    let mut s_xx = 0.0_f64;
    let mut s_xy = 0.0_f64;
    let mut s_yy = 0.0_f64;
    let mut s_x = 0.0_f64;
    let mut s_y = 0.0_f64;
    let mut rhs = [0.0_f64; 3];
    for &[x, y] in &pts_2d {
        let z = x * x + y * y;
        s_xx += x * x;
        s_xy += x * y;
        s_yy += y * y;
        s_x += x;
        s_y += y;
        rhs[0] += z * x;
        rhs[1] += z * y;
        rhs[2] += z;
    }

    let mat = DMat3::from_cols(
        DVec3::new(s_xx, s_xy, s_x),
        DVec3::new(s_xy, s_yy, s_y),
        DVec3::new(s_x, s_y, n),
    );
    let det = mat.determinant();
    if !det.is_finite() || det.abs() < 1e-12 {
        return None;
    }
    let sol = mat.inverse() * DVec3::from_array(rhs);
    if !sol.is_finite() {
        return None;
    }
    let cx = 0.5 * sol.x;
    let cy = 0.5 * sol.y;
    let r_sq = cx * cx + cy * cy + sol.z;
    if !r_sq.is_finite() || r_sq <= 1e-8 {
        return None;
    }
    let r = r_sq.sqrt();
    if !r.is_finite() || r < 1e-3 || r > 1e5 {
        return None;
    }

    // Validate planarity and radial RMS error.
    if max_out_of_plane > (r * 0.08).max(0.15) {
        return None;
    }
    let mut err_sq_sum = 0.0_f64;
    for &[x, y] in &pts_2d {
        let dr = ((x - cx).hypot(y - cy)) - r;
        err_sq_sum += dr * dr;
    }
    let rms = (err_sq_sum / n).sqrt();
    if !rms.is_finite() || rms > (r * 0.06).max(0.05) {
        return None;
    }

    let arc_deg = if closed {
        360.0_f32
    } else {
        let mut total_ang = 0.0_f64;
        for w in pts_2d.windows(2) {
            let a0 = (w[0][1] - cy).atan2(w[0][0] - cx);
            let a1 = (w[1][1] - cy).atan2(w[1][0] - cx);
            let mut da = a1 - a0;
            while da > std::f64::consts::PI {
                da -= std::f64::consts::TAU;
            }
            while da < -std::f64::consts::PI {
                da += std::f64::consts::TAU;
            }
            total_ang += da;
        }
        (total_ang.abs().to_degrees()).clamp(0.0, 360.0) as f32
    };

    let center_d = DVec3::from_array(mean) + u * cx + v * cy;
    let r_f32 = r as f32;
    Some(CircularMeasurement {
        center: [center_d.x as f32, center_d.y as f32, center_d.z as f32],
        normal: [plane_n.x as f32, plane_n.y as f32, plane_n.z as f32],
        radius_mm: r_f32,
        diameter_mm: r_f32 * 2.0,
        rms_error_mm: rms as f32,
        arc_deg,
        loop_points: pts.to_vec(),
        method,
    })
}

/// Jacobi symmetric 3×3 eigensolver returning the unit eigenvector for the smallest eigenvalue.
fn smallest_eigenvector_3x3(mut a: [[f64; 3]; 3]) -> Option<DVec3> {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..24 {
        // Pick largest off-diagonal element.
        let mut p = 0;
        let mut q = 1;
        let mut max_off = a[0][1].abs();
        if a[0][2].abs() > max_off {
            p = 0;
            q = 2;
            max_off = a[0][2].abs();
        }
        if a[1][2].abs() > max_off {
            p = 1;
            q = 2;
            max_off = a[1][2].abs();
        }
        if max_off < 1e-14 {
            break;
        }
        let diff = a[q][q] - a[p][p];
        let t = if diff.abs() < 1e-15 {
            1.0
        } else {
            let phi = diff / (2.0 * a[p][q]);
            let sign = if phi >= 0.0 { 1.0 } else { -1.0 };
            sign / (phi.abs() + (1.0 + phi * phi).sqrt())
        };
        let c = 1.0 / (1.0 + t * t).sqrt();
        let s = t * c;
        let tau = s / (1.0 + c);

        let apq = a[p][q];
        a[p][p] -= t * apq;
        a[q][q] += t * apq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;
        let r = 3 - p - q;
        let arp = a[r][p];
        let arq = a[r][q];
        a[r][p] = arp - s * (arq + tau * arp);
        a[p][r] = a[r][p];
        a[r][q] = arq + s * (arp - tau * arq);
        a[q][r] = a[r][q];
        for row in &mut v {
            let vp = row[p];
            let vq = row[q];
            row[p] = vp - s * (vq + tau * vp);
            row[q] = vq + s * (vp - tau * vq);
        }
    }

    let mut min_col = 0;
    let mut min_val = a[0][0];
    for (k, row) in a.iter().enumerate().skip(1) {
        if row[k] < min_val {
            min_val = row[k];
            min_col = k;
        }
    }
    let vec = DVec3::new(v[0][min_col], v[1][min_col], v[2][min_col]);
    let len = vec.length();
    if len < 1e-12 || !len.is_finite() {
        return None;
    }
    Some(vec / len)
}

/// Exact closest points `(ca, cb, dist)` between 3D line segments `a0-a1` and `b0-b1`.
pub fn closest_points_segments(
    a0: [f32; 3],
    a1: [f32; 3],
    b0: [f32; 3],
    b1: [f32; 3],
) -> ([f32; 3], [f32; 3], f32) {
    use rapier3d::parry::query::ClosestPoints;
    use rapier3d::parry::shape::Segment;
    use rapier3d::prelude::Pose;
    let sa = Segment::new(Vec3::from_array(a0), Vec3::from_array(a1));
    let sb = Segment::new(Vec3::from_array(b0), Vec3::from_array(b1));
    match rapier3d::parry::query::closest_points(&Pose::IDENTITY, &sa, &Pose::IDENTITY, &sb, f32::MAX) {
        Ok(ClosestPoints::WithinMargin(pa, pb)) => (pa.into(), pb.into(), pa.distance(pb)),
        Ok(ClosestPoints::Intersecting) => (a0, a0, 0.0),
        _ => (a0, b0, Vec3::from_array(a0).distance(Vec3::from_array(b0))),
    }
}

fn quantize_pos(p: [f32; 3]) -> [i64; 3] {
    [
        (f64::from(p[0]) * 1000.0).round() as i64,
        (f64::from(p[1]) * 1000.0).round() as i64,
        (f64::from(p[2]) * 1000.0).round() as i64,
    ]
}

fn face_centroid(tris: &[[[f32; 3]; 3]]) -> [f32; 3] {
    let mut sum_area = 0.0_f64;
    let mut sum_pos = [0.0_f64; 3];
    for &[a, b, c] in tris {
        let area = crate::model::triangle_area(a, b, c);
        sum_area += area;
        sum_pos[0] += area * f64::from(a[0] + b[0] + c[0]) / 3.0;
        sum_pos[1] += area * f64::from(a[1] + b[1] + c[1]) / 3.0;
        sum_pos[2] += area * f64::from(a[2] + b[2] + c[2]) / 3.0;
    }
    if sum_area > 1e-9 {
        [
            (sum_pos[0] / sum_area) as f32,
            (sum_pos[1] / sum_area) as f32,
            (sum_pos[2] / sum_area) as f32,
        ]
    } else {
        tris.first().map_or([0.0; 3], |t| t[0])
    }
}

fn transform_scale_estimate(m: &Transform3x4) -> f32 {
    let lin = crate::model::linear_mat3(m);
    lin.x_axis.length().min(lin.y_axis.length()).min(lin.z_axis.length())
}

#[cfg(test)]
#[path = "tests/measure.rs"]
mod tests;
