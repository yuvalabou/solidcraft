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

#[test]
fn detect_thin_walls_below_flags_sub_threshold_slab_only() {
    let thin = box_mesh(20.0, 20.0, 0.4).expect("thin slab");
    let thick = box_mesh(20.0, 20.0, 1.2).expect("thick slab");
    let id_tf = crate::model::IDENTITY_TRANSFORM;

    let min_thin = detect_thin_walls_below(&thin, &id_tf, IMPORT_THIN_WALL_THRESHOLD_MM)
        .expect("0.4 mm slab must trigger < 0.6 mm warning");
    assert!((min_thin - 0.4).abs() < 0.02, "min_thin={min_thin}");
    assert!(detect_thin_walls_below(&thick, &id_tf, IMPORT_THIN_WALL_THRESHOLD_MM).is_none());
}
