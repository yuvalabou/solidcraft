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

use rayon::prelude::*;

use crate::model::{
    BuildJob, InstanceId, PartId, Transform3x4, clamp_finite, transform_point,
};
use crate::voxel::MeshBvh;

/// Number of discrete severity color bands emitted for wall-thickness heatmaps.
pub const THICKNESS_BANDS: usize = 8;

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
    /// True if this edge belongs to only one triangle (open boundary).
    pub is_boundary: bool,
    /// Dihedral angle between adjacent triangles in degrees (`180` for boundary edges).
    pub dihedral_deg: f32,
}

/// Precomputed world-space sharp feature vertices and edges for fast snapping and loop detection.
#[derive(Debug, Clone, Default)]
pub struct FeatureEdgeIndex {
    /// Deduplicated sharp-edge vertices.
    pub vertices: Vec<FeatureVertex>,
    /// Extracted sharp/boundary edges.
    pub edges: Vec<FeatureEdge>,
    /// Dihedral crease threshold in degrees used to build this index.
    pub crease_angle_deg: f32,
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
            let mesh = &proto.mesh;
            if mesh.positions.is_empty() || mesh.indices.is_empty() {
                continue;
            }

            // Spatial weld per-instance in world space (0.001 mm grid) so STL duplicate
            // vertices share topology cleanly for edge adjacency and circular loop tracing.
            let mut weld_map: HashMap<[i64; 3], usize> = HashMap::with_capacity(mesh.positions.len());
            let mut welded_pos: Vec<[f32; 3]> = Vec::with_capacity(mesh.positions.len());
            let mut local_to_weld: Vec<usize> = Vec::with_capacity(mesh.positions.len());

            for &p_local in &mesh.positions {
                let p_world = transform_point(&inst.transform, p_local);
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
                let wn = normalize3(transform_normal(&inst.transform, local_n));
                if vec3_len_sq(wn) < 1e-10 {
                    continue;
                }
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
                let (keep, is_boundary, dihedral_deg) = match n1_opt {
                    None => (true, true, 180.0),
                    Some(n1) => {
                        let dot = dot3(n0, n1).clamp(-1.0, 1.0);
                        let deg = dot.acos().to_degrees();
                        (count != 2 || dot <= cos_thresh, count == 1, deg)
                    }
                };
                if !keep {
                    continue;
                }
                let (Some(v0), Some(v1)) = (get_or_add_v(wa, &mut vertices), get_or_add_v(wb, &mut vertices)) else {
                    continue;
                };
                let a = vertices[v0].pos;
                let b = vertices[v1].pos;
                if dist3_sq(a, b) < 1e-8 {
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
                    is_boundary,
                    dihedral_deg,
                });
                vertices[v0].edges.push(edge_idx);
                vertices[v1].edges.push(edge_idx);
            }
        }

        Self {
            vertices,
            edges,
            crease_angle_deg: crease_deg,
        }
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
    let da = normalize3(sub3(edge_a.1, edge_a.0));
    let db = normalize3(sub3(edge_b.1, edge_b.0));
    let cos_ang = dot3(da, db).abs().clamp(0.0, 1.0);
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

/// Exact 3D circumcircle passing through three non-collinear points `p0`, `p1`, `p2`.
#[must_use]
pub fn circle_from_three_points(
    p0: [f32; 3],
    p1: [f32; 3],
    p2: [f32; 3],
) -> Option<CircularMeasurement> {
    let a = [f64::from(p0[0]), f64::from(p0[1]), f64::from(p0[2])];
    let b = [f64::from(p1[0]), f64::from(p1[1]), f64::from(p1[2])];
    let c = [f64::from(p2[0]), f64::from(p2[1]), f64::from(p2[2])];

    let ab = sub3_f64(b, a);
    let ac = sub3_f64(c, a);
    let cross = cross3_f64(ab, ac);
    let cross_sq = dot3_f64(cross, cross);
    if cross_sq < 1e-12 {
        return None;
    }
    let ab_sq = dot3_f64(ab, ab);
    let ac_sq = dot3_f64(ac, ac);

    let term1 = scale3_f64(cross3_f64(cross, ab), ac_sq);
    let term2 = scale3_f64(cross3_f64(ac, cross), ab_sq);
    let offset = scale3_f64(add3_f64(term1, term2), 1.0 / (2.0 * cross_sq));
    let center_d = add3_f64(a, offset);
    let radius = dot3_f64(offset, offset).sqrt();
    if !radius.is_finite() || radius < 1e-4 || radius > 1e6 {
        return None;
    }
    let n_len = cross_sq.sqrt();
    let normal = [
        (cross[0] / n_len) as f32,
        (cross[1] / n_len) as f32,
        (cross[2] / n_len) as f32,
    ];
    let center = [center_d[0] as f32, center_d[1] as f32, center_d[2] as f32];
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
    let wn = normalize3(world_normal);
    if vec3_len_sq(wn) < 1e-8 {
        return None;
    }

    let (local_origin, local_inward) =
        inverse_transform_ray(&inst.transform, world_point, [-wn[0], -wn[1], -wn[2]]);
    let local_dir = normalize3(local_inward);
    if vec3_len_sq(local_dir) < 1e-8 {
        return None;
    }

    let eps = 1e-3_f32;
    let max_t = 1e5_f32;
    let mut best_dist = f32::INFINITY;
    let mut best_exit_world: Option<[f32; 3]> = None;

    // 1. Primary axial inward ray along -normal.
    if let Some((t, hit_tri)) = bvh.raycast(&proto.mesh, local_origin, local_dir, eps, max_t, Some(tri_index)) {
        let local_exit = add3(local_origin, scale3(local_dir, t));
        let world_exit = transform_point(&inst.transform, local_exit);
        let d = dist3_sq(world_point, world_exit).sqrt();
        if d.is_finite() && d > 1e-4 {
            // Check opposing normal when possible; accept axial hit even on non-manifold thin walls.
            let _ = hit_tri;
            best_dist = d;
            best_exit_world = Some(world_exit);
        }
    }

    // 2. Narrow 6-ray cone (8 deg) around -normal to catch slightly tilted opposite walls.
    let (u, v) = ortho_basis(local_dir);
    let tilt = 8.0_f32.to_radians();
    let (sin_t, cos_t) = tilt.sin_cos();
    for k in 0..6 {
        let ang = (k as f32) * (std::f32::consts::TAU / 6.0);
        let (sa, ca) = ang.sin_cos();
        let ray_dir = normalize3([
            local_dir[0] * cos_t + (u[0] * ca + v[0] * sa) * sin_t,
            local_dir[1] * cos_t + (u[1] * ca + v[1] * sa) * sin_t,
            local_dir[2] * cos_t + (u[2] * ca + v[2] * sa) * sin_t,
        ]);
        if let Some((t, hit_tri)) = bvh.raycast(&proto.mesh, local_origin, ray_dir, eps, max_t, Some(tri_index)) {
            let hit_n = proto.mesh.tri_normals.get(hit_tri).copied().unwrap_or([0.0; 3]);
            // Only accept cone hits that strike an opposing wall (outward normal points away from inward ray).
            if dot3(hit_n, local_dir) > 0.25 {
                let local_exit = add3(local_origin, scale3(ray_dir, t));
                let world_exit = transform_point(&inst.transform, local_exit);
                let d = dist3_sq(world_point, world_exit).sqrt();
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
        entry_normal: wn,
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
    let seed_n = mesh.tri_normals.get(seed_tri).copied().unwrap_or([0.0, 0.0, 1.0]);
    let v0 = *mesh.positions.get(seed[0] as usize)?;
    let seed_d = dot3(seed_n, v0);

    let mut tris = Vec::new();
    for (ti, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
        let n = mesh.tri_normals.get(ti).copied().unwrap_or([0.0, 0.0, 1.0]);
        if dot3(n, seed_n) < 0.996 {
            continue;
        }
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.positions.get(i0 as usize),
            mesh.positions.get(i1 as usize),
            mesh.positions.get(i2 as usize),
        ) else {
            continue;
        };
        if (dot3(seed_n, a) - seed_d).abs() > 0.05 {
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
    let wn = normalize3(transform_normal(&inst.transform, seed_n));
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
    let na = normalize3(normal_a);
    let nb = normalize3(normal_b);
    let dot = dot3(na, nb).clamp(-1.0, 1.0);
    // Dihedral angle between planes (0° = parallel same normal, 180° = antiparallel opposite faces).
    let angle_deg = dot.acos().to_degrees();
    let is_parallel = dot.abs() >= 2.0_f32.to_radians().cos();

    let centroid_a = face_centroid(&face_a_tris);
    let centroid_b = face_centroid(&face_b_tris);

    let perpendicular_distance_mm = if is_parallel {
        Some(dot3(sub3(centroid_b, centroid_a), na).abs())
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
        let signed = dot3(sub3(centroid_b, centroid_a), na);
        closest_a = centroid_a;
        closest_b = add3(centroid_a, scale3(na, signed));
        best_d2 = signed * signed;
    } else {
        // Cap quadratic search on dense planar faces by striding deterministically.
        let step_a = (pts_a.len() / 256).max(1);
        let step_b = (pts_b.len() / 256).max(1);
        for &pa in pts_a.iter().step_by(step_a) {
            for &pb in pts_b.iter().step_by(step_b) {
                let d2 = dist3_sq(pa, pb);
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
        normal_a: na,
        normal_b: nb,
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
    if THICKNESS_BANDS <= 1 {
        return 1.0;
    }
    (band.min(THICKNESS_BANDS - 1) as f32) / ((THICKNESS_BANDS - 1) as f32)
}

/// Map normalized thin-wall severity `0.0` (warning yellow-amber) .. `1.0` (critical crimson red) to RGBA.
#[must_use]
pub fn thickness_rgba(severity: f32) -> [u8; 4] {
    let t = severity.clamp(0.0, 1.0);
    // Amber-yellow [250, 204, 21] -> Orange [249, 115, 22] -> Critical Red [220, 38, 38]
    let (r, g, b) = if t < 0.5 {
        let k = t * 2.0;
        (
            250.0 + (249.0 - 250.0) * k,
            204.0 + (115.0 - 204.0) * k,
            21.0 + (22.0 - 21.0) * k,
        )
    } else {
        let k = (t - 0.5) * 2.0;
        (
            249.0 + (220.0 - 249.0) * k,
            115.0 + (38.0 - 115.0) * k,
            22.0 + (38.0 - 22.0) * k,
        )
    };
    [r.round() as u8, g.round() as u8, b.round() as u8, 225]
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
                let &[i0, i1, i2] = &mesh.indices[tri_i];
                let (Some(&a_loc), Some(&b_loc), Some(&c_loc)) = (
                    mesh.positions.get(i0 as usize),
                    mesh.positions.get(i1 as usize),
                    mesh.positions.get(i2 as usize),
                ) else {
                    return (0.0, None, None);
                };
                let a = transform_point(&tf, a_loc);
                let b = transform_point(&tf, b_loc);
                let c = transform_point(&tf, c_loc);
                let area = tri_area_f64(a, b, c);
                if area <= 1e-10 {
                    return (0.0, None, None);
                }

                let local_n = mesh.tri_normals.get(tri_i).copied().unwrap_or([0.0, 0.0, 1.0]);
                let inward = normalize3([-local_n[0], -local_n[1], -local_n[2]]);
                if vec3_len_sq(inward) < 1e-8 {
                    return (area, None, None);
                }
                let centroid_loc = [
                    (a_loc[0] + b_loc[0] + c_loc[0]) / 3.0,
                    (a_loc[1] + b_loc[1] + c_loc[1]) / 3.0,
                    (a_loc[2] + b_loc[2] + c_loc[2]) / 3.0,
                ];
                let centroid_w = transform_point(&tf, centroid_loc);

                let mut best_mm = f32::INFINITY;
                // Primary inward ray
                if let Some((t, _)) =
                    bvh.raycast(mesh, centroid_loc, inward, 1e-3, local_max_t, Some(tri_i))
                {
                    let hit_w = transform_point(&tf, add3(centroid_loc, scale3(inward, t)));
                    let d = dist3_sq(centroid_w, hit_w).sqrt();
                    if d.is_finite() && d > 1e-4 {
                        best_mm = best_mm.min(d);
                    }
                }
                // 4-ray narrow 10 deg cone for robust thin-rib / fillet capture
                let (u, v) = ortho_basis(inward);
                let (sin_t, cos_t) = 10.0_f32.to_radians().sin_cos();
                for &(cu, cv) in &[(1.0_f32, 0.0_f32), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
                    let dir = normalize3([
                        inward[0] * cos_t + (u[0] * cu + v[0] * cv) * sin_t,
                        inward[1] * cos_t + (u[1] * cu + v[1] * cv) * sin_t,
                        inward[2] * cos_t + (u[2] * cu + v[2] * cv) * sin_t,
                    ]);
                    if let Some((t, hit_tri)) =
                        bvh.raycast(mesh, centroid_loc, dir, 1e-3, local_max_t, Some(tri_i))
                    {
                        let hn = mesh.tri_normals.get(hit_tri).copied().unwrap_or([0.0; 3]);
                        if dot3(hn, inward) > 0.25 {
                            let hit_w = transform_point(&tf, add3(centroid_loc, scale3(dir, t)));
                            let d = dist3_sq(centroid_w, hit_w).sqrt();
                            if d.is_finite() && d > 1e-4 {
                                best_mm = best_mm.min(d);
                            }
                        }
                    }
                }

                if !best_mm.is_finite() || best_mm > warn_limit {
                    return (area, None, None);
                }

                // Severity: 0.0 at warn_limit -> 0.5 at min_wall_mm -> 1.0 at <= 0.35 * min_wall_mm
                let sev = if best_mm >= cfg.min_wall_mm {
                    let span = (warn_limit - cfg.min_wall_mm).max(1e-4);
                    0.5 * (1.0 - ((best_mm - cfg.min_wall_mm) / span).clamp(0.0, 1.0))
                } else {
                    let floor = cfg.min_wall_mm * 0.35;
                    let span = (cfg.min_wall_mm - floor).max(1e-4);
                    0.5 + 0.5 * (1.0 - ((best_mm - floor) / span).clamp(0.0, 1.0))
                };
                let band = ((sev * (THICKNESS_BANDS - 1) as f32).round() as usize)
                    .min(THICKNESS_BANDS - 1) as u8;
                let wn = normalize3(transform_normal(&tf, local_n));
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
    let mut plane_normal: Option<[f32; 3]> = None;

    for _ in 0..max_steps {
        if verts.len() < 2 {
            break;
        }
        let prev_v = verts[verts.len() - 2];
        let curr_v = verts[verts.len() - 1];
        let p_prev = index.vertices[prev_v].pos;
        let p_curr = index.vertices[curr_v].pos;
        let incoming = normalize3(sub3(p_curr, p_prev));
        if vec3_len_sq(incoming) < 1e-8 {
            break;
        }

        let mut best_next: Option<(f32, usize, usize, [f32; 3])> = None;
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
            let p_next = index.vertices[next_v].pos;
            let outgoing = normalize3(sub3(p_next, p_curr));
            if vec3_len_sq(outgoing) < 1e-8 {
                continue;
            }
            let turn_dot = dot3(incoming, outgoing);
            // Reject sharp corners (>= 60 deg turn) so rectangular faces never chain as circles.
            if turn_dot < 0.50 {
                continue;
            }
            // Reject collinear straight runs if they break out of established plane.
            if let Some(pn) = plane_normal {
                let out_of_plane = dot3(outgoing, pn).abs();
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
            let c = cross3(incoming, outgoing);
            if vec3_len_sq(c) > 1e-6 {
                plane_normal = Some(normalize3(c));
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
    let (u, v) = ortho_basis_f64(plane_n);

    // Project onto 2D plane coordinates (x_i, y_i)
    let mut pts_2d = Vec::with_capacity(pts.len());
    let mut max_out_of_plane = 0.0_f64;
    for p in pts {
        let d = [
            f64::from(p[0]) - mean[0],
            f64::from(p[1]) - mean[1],
            f64::from(p[2]) - mean[2],
        ];
        max_out_of_plane = max_out_of_plane.max(dot3_f64(d, plane_n).abs());
        pts_2d.push([dot3_f64(d, u), dot3_f64(d, v)]);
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

    let mat = [[s_xx, s_xy, s_x], [s_xy, s_yy, s_y], [s_x, s_y, n]];
    let sol = solve_3x3(mat, rhs)?;
    let cx = 0.5 * sol[0];
    let cy = 0.5 * sol[1];
    let r_sq = cx * cx + cy * cy + sol[2];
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

    let center_d = [
        mean[0] + cx * u[0] + cy * v[0],
        mean[1] + cx * u[1] + cy * v[1],
        mean[2] + cx * u[2] + cy * v[2],
    ];
    let r_f32 = r as f32;
    Some(CircularMeasurement {
        center: [center_d[0] as f32, center_d[1] as f32, center_d[2] as f32],
        normal: [plane_n[0] as f32, plane_n[1] as f32, plane_n[2] as f32],
        radius_mm: r_f32,
        diameter_mm: r_f32 * 2.0,
        rms_error_mm: rms as f32,
        arc_deg,
        loop_points: pts.to_vec(),
        method,
    })
}

/// Jacobi symmetric 3×3 eigensolver returning the unit eigenvector for the smallest eigenvalue.
fn smallest_eigenvector_3x3(mut a: [[f64; 3]; 3]) -> Option<[f64; 3]> {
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
    let vec = [v[0][min_col], v[1][min_col], v[2][min_col]];
    let len = dot3_f64(vec, vec).sqrt();
    if len < 1e-12 || !len.is_finite() {
        return None;
    }
    Some([vec[0] / len, vec[1] / len, vec[2] / len])
}

/// Solve a 3×3 linear system `m * x = b` via Cramer's rule in `f64`.
fn solve_3x3(m: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let det = det3(m);
    if !det.is_finite() || det.abs() < 1e-12 {
        return None;
    }
    let inv = 1.0 / det;
    let x0 = det3([[b[0], m[0][1], m[0][2]], [b[1], m[1][1], m[1][2]], [b[2], m[2][1], m[2][2]]]) * inv;
    let x1 = det3([[m[0][0], b[0], m[0][2]], [m[1][0], b[1], m[1][2]], [m[2][0], b[2], m[2][2]]]) * inv;
    let x2 = det3([[m[0][0], m[0][1], b[0]], [m[1][0], m[1][1], b[1]], [m[2][0], m[2][1], b[2]]]) * inv;
    if x0.is_finite() && x1.is_finite() && x2.is_finite() {
        Some([x0, x1, x2])
    } else {
        None
    }
}

fn det3(m: [[f64; 3]; 3]) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

/// Exact closest points `(ca, cb, dist)` between 3D line segments `a0-a1` and `b0-b1`.
pub fn closest_points_segments(
    a0: [f32; 3],
    a1: [f32; 3],
    b0: [f32; 3],
    b1: [f32; 3],
) -> ([f32; 3], [f32; 3], f32) {
    let d1 = sub3(a1, a0);
    let d2 = sub3(b1, b0);
    let r = sub3(a0, b0);
    let a = dot3(d1, d1);
    let e = dot3(d2, d2);
    let f = dot3(d2, r);

    let (s, t) = if a <= 1e-12 && e <= 1e-12 {
        (0.0_f32, 0.0_f32)
    } else if a <= 1e-12 {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = dot3(d1, r);
        if e <= 1e-12 {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = dot3(d1, d2);
            let denom = a * e - b * b;
            let mut s = if denom.abs() > 1e-12 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };

    let ca = add3(a0, scale3(d1, s));
    let cb = add3(b0, scale3(d2, t));
    (ca, cb, dist3_sq(ca, cb).sqrt())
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
        let area = tri_area_f64(a, b, c);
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

fn tri_area_f64(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> f64 {
    let e1 = [f64::from(b[0] - a[0]), f64::from(b[1] - a[1]), f64::from(b[2] - a[2])];
    let e2 = [f64::from(c[0] - a[0]), f64::from(c[1] - a[1]), f64::from(c[2] - a[2])];
    let cx = e1[1] * e2[2] - e1[2] * e2[1];
    let cy = e1[2] * e2[0] - e1[0] * e2[2];
    let cz = e1[0] * e2[1] - e1[1] * e2[0];
    0.5 * (cx * cx + cy * cy + cz * cz).sqrt()
}

fn transform_normal(m: &Transform3x4, n: [f32; 3]) -> [f32; 3] {
    [
        m[0][0] * n[0] + m[0][1] * n[1] + m[0][2] * n[2],
        m[1][0] * n[0] + m[1][1] * n[1] + m[1][2] * n[2],
        m[2][0] * n[0] + m[2][1] * n[1] + m[2][2] * n[2],
    ]
}

fn transform_scale_estimate(m: &Transform3x4) -> f32 {
    let sx = (m[0][0] * m[0][0] + m[1][0] * m[1][0] + m[2][0] * m[2][0]).sqrt();
    let sy = (m[0][1] * m[0][1] + m[1][1] * m[1][1] + m[2][1] * m[2][1]).sqrt();
    let sz = (m[0][2] * m[0][2] + m[1][2] * m[1][2] + m[2][2] * m[2][2]).sqrt();
    sx.min(sy).min(sz)
}

fn inverse_transform_ray(
    m: &Transform3x4,
    origin: [f32; 3],
    dir: [f32; 3],
) -> ([f32; 3], [f32; 3]) {
    let a = [
        [f64::from(m[0][0]), f64::from(m[0][1]), f64::from(m[0][2])],
        [f64::from(m[1][0]), f64::from(m[1][1]), f64::from(m[1][2])],
        [f64::from(m[2][0]), f64::from(m[2][1]), f64::from(m[2][2])],
    ];
    let rhs_o = [
        f64::from(origin[0] - m[0][3]),
        f64::from(origin[1] - m[1][3]),
        f64::from(origin[2] - m[2][3]),
    ];
    let rhs_d = [f64::from(dir[0]), f64::from(dir[1]), f64::from(dir[2])];
    let lo = solve_3x3(a, rhs_o).unwrap_or([0.0; 3]);
    let ld = solve_3x3(a, rhs_d).unwrap_or([0.0, 0.0, -1.0]);
    (
        [lo[0] as f32, lo[1] as f32, lo[2] as f32],
        [ld[0] as f32, ld[1] as f32, ld[2] as f32],
    )
}

fn ortho_basis(n: [f32; 3]) -> ([f32; 3], [f32; 3]) {
    let ref_v = if n[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = normalize3(cross3(n, ref_v));
    let v = normalize3(cross3(n, u));
    (u, v)
}

fn ortho_basis_f64(n: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let ref_v = if n[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = normalize3_f64(cross3_f64(n, ref_v));
    let v = normalize3_f64(cross3_f64(n, u));
    (u, v)
}

fn add3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale3(a: [f32; 3], s: f32) -> [f32; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn dot3(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn vec3_len_sq(a: [f32; 3]) -> f32 {
    dot3(a, a)
}

fn dist3_sq(a: [f32; 3], b: [f32; 3]) -> f32 {
    vec3_len_sq(sub3(a, b))
}

fn normalize3(a: [f32; 3]) -> [f32; 3] {
    let len = vec3_len_sq(a).sqrt();
    if len > 1e-12 && len.is_finite() {
        [a[0] / len, a[1] / len, a[2] / len]
    } else {
        [0.0, 0.0, 0.0]
    }
}

fn add3_f64(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub3_f64(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale3_f64(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn dot3_f64(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3_f64(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize3_f64(a: [f64; 3]) -> [f64; 3] {
    let len = dot3_f64(a, a).sqrt();
    if len > 1e-14 && len.is_finite() {
        [a[0] / len, a[1] / len, a[2] / len]
    } else {
        [0.0, 0.0, 0.0]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::MachineProfile;
    use crate::primitives::{box_mesh, cylinder_mesh};

    #[test]
    fn point_to_point_computes_exact_distance_and_deltas() {
        let m = measure_point_to_point([1.0, 2.0, 3.0], [4.0, 6.0, 15.0]);
        assert!((m.distance_mm - 13.0).abs() < 1e-4);
        assert!((m.xy_distance_mm - 5.0).abs() < 1e-4);
        assert!((m.delta[0] - 3.0).abs() < 1e-5);
        assert!((m.delta[1] - 4.0).abs() < 1e-5);
        assert!((m.delta[2] - 12.0).abs() < 1e-5);
    }

    #[test]
    fn edge_to_edge_parallel_and_skew() {
        let par = measure_edge_to_edge(
            ([0.0, 0.0, 0.0], [10.0, 0.0, 0.0]),
            ([0.0, 5.0, 0.0], [10.0, 5.0, 0.0]),
        );
        assert!((par.distance_mm - 5.0).abs() < 1e-4);
        assert!(par.is_parallel);
        assert!(par.angle_deg < 0.1);

        let skew = measure_edge_to_edge(
            ([0.0, 0.0, 0.0], [10.0, 0.0, 0.0]),
            ([5.0, -5.0, 3.0], [5.0, 5.0, 3.0]),
        );
        assert!((skew.distance_mm - 3.0).abs() < 1e-4);
        assert!(!skew.is_parallel);
        assert!((skew.angle_deg - 90.0).abs() < 0.1);
    }

    #[test]
    fn feature_edge_index_and_circular_auto_detect_on_cylinder() {
        let cyl = cylinder_mesh(20.0, 25.0, 36).expect("cylinder mesh");
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let pid = job.add_part("Cyl", std::sync::Arc::new(cyl));
        let iid = job.add_instance_centered_on_floor(pid).expect("place cyl");

        let index = FeatureEdgeIndex::build(&job, &[iid], 28.0);
        // 36 segments on bottom cap + 36 segments on top cap = 72 sharp edges.
        assert_eq!(index.edges.len(), 72);

        let circ = detect_circular_feature(&index, 0).expect("should detect cylinder cap circle");
        assert!((circ.radius_mm - 10.0).abs() < 0.05, "radius={}", circ.radius_mm);
        assert!((circ.diameter_mm - 20.0).abs() < 0.1, "diam={}", circ.diameter_mm);
        assert!((circ.arc_deg - 360.0).abs() < 1.0);
        assert_eq!(circ.method, CircularMethod::AutoEdge);
    }

    #[test]
    fn circular_auto_detect_rejects_box_edges() {
        let bx = box_mesh(20.0, 20.0, 20.0).expect("box mesh");
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let pid = job.add_part("Box", std::sync::Arc::new(bx));
        let iid = job.add_instance_centered_on_floor(pid).expect("place box");

        let index = FeatureEdgeIndex::build(&job, &[iid], 28.0);
        assert_eq!(index.edges.len(), 12);
        assert!(detect_circular_feature(&index, 0).is_none());
    }

    #[test]
    fn circle_from_three_points_recovers_exact_radius_and_rejects_collinear() {
        let c = circle_from_three_points([5.0, 0.0, 2.0], [0.0, 5.0, 2.0], [-5.0, 0.0, 2.0])
            .expect("valid circle");
        assert!((c.radius_mm - 5.0).abs() < 1e-3);
        assert!((c.diameter_mm - 10.0).abs() < 1e-3);
        assert!((c.center[0]).abs() < 1e-3);
        assert!((c.center[1]).abs() < 1e-3);
        assert!((c.center[2] - 2.0).abs() < 1e-3);

        assert!(circle_from_three_points([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]).is_none());
    }

    #[test]
    fn wall_thickness_probe_and_heatmap_detect_thin_slab() {
        let slab = box_mesh(30.0, 30.0, 0.6).expect("thin slab");
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let pid = job.add_part("ThinSlab", std::sync::Arc::new(slab));
        let iid = job.add_instance_centered_on_floor(pid).expect("place slab");

        let proto = job.part(pid).expect("proto");
        let bvh = MeshBvh::build(&proto.mesh);

        // Find a top face (+Z normal) triangle and probe downward.
        let top_tri = proto
            .mesh
            .tri_normals
            .iter()
            .position(|n| n[2] > 0.9)
            .expect("top tri");
        let inst = job.instances.iter().find(|i| i.id == iid).expect("inst");
        let wb = inst.mesh_world_bounds(&proto.mesh);
        let top_pt = [
            0.5 * (wb[0][0] + wb[1][0]),
            0.5 * (wb[0][1] + wb[1][1]),
            wb[1][2],
        ];
        let probe = probe_wall_thickness(&job, &bvh, iid, top_tri, top_pt, [0.0, 0.0, 1.0], 0.8)
            .expect("probe hit");
        assert!((probe.thickness_mm - 0.6).abs() < 0.02, "t={}", probe.thickness_mm);
        assert!(probe.below_threshold);

        let mut cache = HashMap::new();
        cache.insert(pid, bvh);
        let rep = analyze_wall_thickness(&job, &[iid], WallThicknessConfig::default(), &cache);
        assert!(rep.total_thin_tris > 0);
        assert!(rep.min_thickness_mm.is_some_and(|m| (m - 0.6).abs() < 0.02));
        assert_eq!(rep.affected_part_count, 1);
    }

    #[test]
    fn face_to_face_parallel_and_perpendicular() {
        let bx = box_mesh(20.0, 10.0, 15.0).expect("box");
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let pid = job.add_part("Box", std::sync::Arc::new(bx));
        let iid = job.add_instance_centered_on_floor(pid).expect("place box");
        let proto = job.part(pid).expect("proto");

        let top_i = proto.mesh.tri_normals.iter().position(|n| n[2] > 0.9).expect("top");
        let bot_i = proto.mesh.tri_normals.iter().position(|n| n[2] < -0.9).expect("bot");
        let side_i = proto.mesh.tri_normals.iter().position(|n| n[0] > 0.9).expect("side");

        let (ta, na) = collect_coplanar_face(&job, iid, top_i).expect("top face");
        let (tb, nb) = collect_coplanar_face(&job, iid, bot_i).expect("bot face");
        let par = measure_face_to_face(ta.clone(), na, tb, nb).expect("par");
        assert!((par.perpendicular_distance_mm.expect("perp") - 15.0).abs() < 0.05);
        assert!((par.angle_deg - 180.0).abs() < 0.5);

        let (ts, ns) = collect_coplanar_face(&job, iid, side_i).expect("side face");
        let perp = measure_face_to_face(ta, na, ts, ns).expect("perp");
        assert!(perp.perpendicular_distance_mm.is_none());
        assert!((perp.angle_deg - 90.0).abs() < 0.5);
    }
}
