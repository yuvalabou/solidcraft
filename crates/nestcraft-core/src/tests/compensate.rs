use std::sync::atomic::AtomicBool;

use crate::compensate::{
    ZCompFalloff, ZCompOptions, ZCompScope, apply_z_compensation, preview_z_compensation_stats,
    validate_z_compensation,
};
use crate::manifold::analyze_mesh;
use crate::model::TriMesh;
use crate::primitives::{box_mesh, sphere_mesh};

/// Build a watertight L-shaped overhang mesh:
/// - Base column: `x in [0, 10], y in [0, 10], z in [0, 10]`
/// - Overhang arm: `x in [10, 20], y in [0, 10], z in [5, 10]`
fn make_overhang_l_bracket() -> TriMesh {
    // 12 vertices: 6 on front (y=0), 6 on back (y=10)
    // Profile in XZ (CCW looking from -Y):
    // 0: (0, 0), 1: (10, 0), 2: (10, 5), 3: (20, 5), 4: (20, 10), 5: (0, 10)
    let profile = [
        [0.0_f32, 0.0],
        [10.0, 0.0],
        [10.0, 5.0],
        [20.0, 5.0],
        [20.0, 10.0],
        [0.0, 10.0],
    ];
    let mut positions = Vec::with_capacity(12);
    for &[x, z] in &profile {
        positions.push([x, 0.0, z]);
    }
    for &[x, z] in &profile {
        positions.push([x, 10.0, z]);
    }
    let mut indices: Vec<[u32; 3]> = Vec::new();
    // Front face (y=0, normal -Y): triangulate L-shape into 2 quads:
    // Lower rect: 0, 1, 2, 5? Wait: 5 is (0,10), so split at (0,5) isn't a vertex.
    // Diagonal (0,0)-(10,5) splits into:
    // tri(0, 1, 2), tri(0, 2, 5), tri(2, 3, 4), tri(2, 4, 5)
    // Check normal of (0,1,2) with y=0: e1=(10,0,0), e2=(10,0,5) -> e1 x e2 = (0, -50, 0) => -Y!
    for &(a, b, c) in &[(0, 1, 2), (0, 2, 5), (2, 3, 4), (2, 4, 5)] {
        indices.push([a, b, c]);
    }
    // Back face (y=10, normal +Y): reversed winding
    for &(a, b, c) in &[(0, 1, 2), (0, 2, 5), (2, 3, 4), (2, 4, 5)] {
        indices.push([a + 6, c + 6, b + 6]);
    }
    // Perimeter side walls connecting front (i) to back (i+6)
    let n = 6_u32;
    for i in 0..n {
        let j = (i + 1) % n;
        let fi = i;
        let fj = j;
        let bi = i + n;
        let bj = j + n;
        // Edge (fi -> fj) is CCW when viewed from -Y, so outward normal is right-hand of (fi->fj) x (0,1,0)
        // For bottom edge 0->1: (10,0,0) x (0,10,0) = (0,0,+100), so to get -Z we want (fi, bi, fj), (fj, bi, bj)
        indices.push([fi, bi, fj]);
        indices.push([fj, bi, bj]);
    }
    TriMesh::from_indexed(positions, indices).expect("valid L-bracket")
}

#[test]
fn box_z_compensation_trims_bottom_and_stays_watertight() {
    let cube = box_mesh(10.0, 10.0, 10.0).expect("cube");
    assert!(analyze_mesh(&cube).is_watertight_manifold());

    let opts = ZCompOptions {
        amount_mm: 0.25,
        max_angle_deg: 45.0,
        scope: ZCompScope::AllDownFacing,
        falloff: ZCompFalloff::Smooth,
        preserve_thin_walls: true,
        min_wall_mm: 0.4,
        keep_bottom_z: false,
    };

    let res = apply_z_compensation(&cube, &opts, None).expect("z-comp succeeds");
    assert!(analyze_mesh(&res.mesh).is_watertight_manifold());
    assert!((res.mesh.bounds[0][2] - (cube.bounds[0][2] + 0.25)).abs() < 1e-4);
    assert!((res.mesh.bounds[1][2] - cube.bounds[1][2]).abs() < 1e-4);
    assert!((res.report.new_height_mm - 9.75).abs() < 1e-4);
    assert!((res.report.max_shift_mm - 0.25).abs() < 1e-4);
    assert_eq!(res.report.clamped_vertices, 0);
}

#[test]
fn keep_bottom_z_drops_compensated_mesh_to_original_floor() {
    let cube = box_mesh(10.0, 10.0, 10.0).expect("cube");
    let opts = ZCompOptions {
        amount_mm: 0.30,
        keep_bottom_z: true,
        ..Default::default()
    };

    let res = apply_z_compensation(&cube, &opts, None).expect("z-comp succeeds");
    assert!((res.mesh.bounds[0][2] - cube.bounds[0][2]).abs() < 1e-4);
    assert!((res.mesh.bounds[1][2] - (cube.bounds[1][2] - 0.30)).abs() < 1e-4);
    assert!((res.report.new_height_mm - 9.70).abs() < 1e-4);
}

#[test]
fn l_bracket_all_down_facing_vs_bottom_only() {
    let bracket = make_overhang_l_bracket();
    assert!(analyze_mesh(&bracket).is_watertight_manifold());

    // AllDownFacing should trim BOTH the base bottom (z=0 -> 0.25) AND overhang bottom (z=5 -> 5.25).
    let opts_all = ZCompOptions {
        amount_mm: 0.25,
        scope: ZCompScope::AllDownFacing,
        ..Default::default()
    };
    let res_all = apply_z_compensation(&bracket, &opts_all, None).expect("all down-facing");
    assert!(analyze_mesh(&res_all.mesh).is_watertight_manifold());
    // Overhang vertices are indices 2, 3 (front) and 8, 9 (back), originally at z = 5.0
    for &idx in &[2_usize, 3, 8, 9] {
        assert!(
            (res_all.mesh.positions[idx][2] - 5.25).abs() < 1e-4,
            "overhang vertex {idx} should shift to 5.25, got {}",
            res_all.mesh.positions[idx][2]
        );
    }
    // Base bottom vertices 0, 1, 6, 7 should shift to 0.25
    for &idx in &[0_usize, 1, 6, 7] {
        assert!((res_all.mesh.positions[idx][2] - 0.25).abs() < 1e-4);
    }
    // Top vertices 4, 5, 10, 11 stay at 10.0
    for &idx in &[4_usize, 5, 10, 11] {
        assert!((res_all.mesh.positions[idx][2] - 10.0).abs() < 1e-4);
    }

    // BottomOnly should trim ONLY the base bottom (z=0 -> 0.25), leaving overhang at z=5.0.
    let opts_bottom = ZCompOptions {
        amount_mm: 0.25,
        scope: ZCompScope::BottomOnly,
        ..Default::default()
    };
    let res_bottom = apply_z_compensation(&bracket, &opts_bottom, None).expect("bottom only");
    assert!(analyze_mesh(&res_bottom.mesh).is_watertight_manifold());
    for &idx in &[2_usize, 3, 8, 9] {
        assert!(
            (res_bottom.mesh.positions[idx][2] - 5.0).abs() < 1e-4,
            "overhang vertex {idx} should remain at 5.0 in BottomOnly mode"
        );
    }
    for &idx in &[0_usize, 1, 6, 7] {
        assert!((res_bottom.mesh.positions[idx][2] - 0.25).abs() < 1e-4);
    }
}

#[test]
fn thin_wall_protection_clamps_shift_and_prevents_inversion() {
    // 0.50 mm thick plate with 0.30 mm compensation and 0.40 mm min wall => max shift should clamp to 0.10 mm.
    let thin_plate = box_mesh(20.0, 20.0, 0.50).expect("thin plate");
    let opts = ZCompOptions {
        amount_mm: 0.30,
        preserve_thin_walls: true,
        min_wall_mm: 0.40,
        ..Default::default()
    };

    let res = apply_z_compensation(&thin_plate, &opts, None).expect("thin plate clamped");
    assert!(analyze_mesh(&res.mesh).is_watertight_manifold());
    assert!(
        res.report.new_height_mm >= 0.39,
        "height should preserve ~0.40 mm wall, got {}",
        res.report.new_height_mm
    );
    assert!(res.report.clamped_vertices > 0);
}

#[test]
fn sphere_smooth_vs_uniform_falloff_preserves_manifold() {
    let sphere = sphere_mesh(20.0, 24).expect("sphere");
    assert!(analyze_mesh(&sphere).is_watertight_manifold());

    for falloff in [ZCompFalloff::Smooth, ZCompFalloff::Uniform] {
        let opts = ZCompOptions {
            amount_mm: 0.25,
            max_angle_deg: 45.0,
            falloff,
            ..Default::default()
        };
        let res = apply_z_compensation(&sphere, &opts, None).expect("sphere z-comp");
        assert!(analyze_mesh(&res.mesh).is_watertight_manifold());
        assert!(res.report.compensated_triangles > 0);
        assert!(res.report.new_height_mm < res.report.old_height_mm);
    }
}

#[test]
fn preview_stats_matches_classified_area() {
    let cube = box_mesh(10.0, 10.0, 10.0).expect("cube");
    let opts = ZCompOptions::default();
    let preview = preview_z_compensation_stats(&cube, &opts);
    assert_eq!(preview.compensated_triangles, 2);
    assert!((preview.compensated_area_mm2 - 100.0).abs() < 1e-3);
}

#[test]
fn hostile_params_and_cancel_return_errors() {
    let cube = box_mesh(10.0, 10.0, 10.0).expect("cube");

    for bad_amount in [0.0, -0.5, f32::NAN, f32::INFINITY, 25.0] {
        let opts = ZCompOptions {
            amount_mm: bad_amount,
            ..Default::default()
        };
        assert!(validate_z_compensation(&cube, &opts).is_err());
    }

    for bad_angle in [-1.0, 90.0, f32::NAN] {
        let opts = ZCompOptions {
            max_angle_deg: bad_angle,
            ..Default::default()
        };
        assert!(validate_z_compensation(&cube, &opts).is_err());
    }

    let cancel = AtomicBool::new(true);
    assert!(apply_z_compensation(&cube, &ZCompOptions::default(), Some(&cancel)).is_err());
}
