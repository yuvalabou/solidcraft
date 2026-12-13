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
    let res = mesh_boolean_local(&a, &b, BooleanOp::Intersection).unwrap();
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

    let u = mesh_boolean_local(&a, &b, BooleanOp::Union).unwrap();
    let ru = analyze_mesh(&u);
    assert!(ru.is_watertight_manifold(), "coplanar union: {ru:?}");
    assert!((u.volume_mm3 - 1500.0).abs() < 2.0, "union vol {}", u.volume_mm3);

    let d = mesh_boolean_local(&a, &b, BooleanOp::Difference).unwrap();
    let rd = analyze_mesh(&d);
    assert!(rd.is_watertight_manifold(), "coplanar diff: {rd:?}");
    assert!((d.volume_mm3 - 500.0).abs() < 2.0, "diff vol {}", d.volume_mm3);

    let i = mesh_boolean_local(&a, &b, BooleanOp::Intersection).unwrap();
    let ri = analyze_mesh(&i);
    assert!(ri.is_watertight_manifold(), "coplanar intersect: {ri:?}");
    assert!((i.volume_mm3 - 500.0).abs() < 2.0, "intersect vol {}", i.volume_mm3);
}

#[test]
fn boolean_touching_face_union_removes_internal_wall() {
    let a = make_box([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let b = make_box([10.0, 0.0, 0.0], [20.0, 10.0, 10.0]);

    let u = mesh_boolean_local(&a, &b, BooleanOp::Union).unwrap();
    let ru = analyze_mesh(&u);
    assert!(ru.is_watertight_manifold(), "touching union: {ru:?}");
    assert!((u.volume_mm3 - 2000.0).abs() < 2.0, "touching union vol {}", u.volume_mm3);

    let d = mesh_boolean_local(&a, &b, BooleanOp::Difference).unwrap();
    let rd = analyze_mesh(&d);
    assert!(rd.is_watertight_manifold(), "touching diff: {rd:?}");
    assert!((d.volume_mm3 - 1000.0).abs() < 2.0, "touching diff vol {}", d.volume_mm3);

    assert!(
        mesh_boolean_local(&a, &b, BooleanOp::Intersection).is_err(),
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
    assert!(mesh_boolean_local(&a, &disjoint, BooleanOp::Intersection).is_err());
    assert!(mesh_boolean_local(&a, &a, BooleanOp::Difference).is_err());
}

#[test]
fn boolean_full_containment_carves_cavity_and_intersects() {
    let outer = make_box([0.0, 0.0, 0.0], [40.0, 40.0, 40.0]); // 64,000 mm³
    let inner = make_box([15.0, 15.0, 15.0], [25.0, 25.0, 25.0]); // 1,000 mm³

    let diff = mesh_boolean_local(&outer, &inner, BooleanOp::Difference).expect("cavity diff");
    assert!((diff.volume_mm3 - 63_000.0).abs() < 1.0, "got {}", diff.volume_mm3);

    let inter = mesh_boolean_local(&outer, &inner, BooleanOp::Intersection).expect("inner inter");
    assert!((inter.volume_mm3 - 1_000.0).abs() < 1.0, "got {}", inter.volume_mm3);

    let uni = mesh_boolean_local(&outer, &inner, BooleanOp::Union).expect("outer union");
    assert!((uni.volume_mm3 - 64_000.0).abs() < 1.0, "got {}", uni.volume_mm3);
}
