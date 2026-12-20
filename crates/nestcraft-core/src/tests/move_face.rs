use std::f32::consts::TAU;

use crate::manifold::analyze_mesh;
use crate::model::TriMesh;
use crate::move_face::*;

/// Build a closed box `[-10..10] x [-10..10] x [0..10]` with a cylindrical through-hole
/// centered at `(cx, cy)` of radius `r` along Z.
fn make_block_with_bore(cx: f32, cy: f32, r: f32, segs: usize) -> (TriMesh, usize) {
    let mut positions = Vec::new();
    let mut indices = Vec::new();

    // Outer box corners: 0..4 top (z=10), 4..8 bottom (z=0)
    let outer = [[-10.0, -10.0], [10.0, -10.0], [10.0, 10.0], [-10.0, 10.0]];
    for &[x, y] in &outer {
        positions.push([x, y, 10.0]);
    }
    for &[x, y] in &outer {
        positions.push([x, y, 0.0]);
    }

    // Outer side walls
    for i in 0..4_u32 {
        let j = (i + 1) % 4;
        indices.push([4 + i, 4 + j, j]);
        indices.push([4 + i, j, i]);
    }

    // Bore ring vertices: top (8..8+segs), bottom (8+segs..8+2*segs)
    let top_start = 8_u32;
    let bot_start = top_start + segs as u32;
    for k in 0..segs {
        let a = (k as f32) * TAU / (segs as f32);
        let x = cx + r * a.cos();
        let y = cy + r * a.sin();
        positions.push([x, y, 10.0]);
    }
    for k in 0..segs {
        let a = (k as f32) * TAU / (segs as f32);
        let x = cx + r * a.cos();
        let y = cy + r * a.sin();
        positions.push([x, y, 0.0]);
    }

    // Bore inner walls (normals pointing inward toward (cx, cy))
    let wall_start_tri = indices.len();
    for k in 0..segs as u32 {
        let kn = (k + 1) % (segs as u32);
        indices.push([top_start + k, bot_start + kn, bot_start + k]);
        indices.push([top_start + k, top_start + kn, bot_start + kn]);
    }

    // Connect top and bottom faces from outer corners to bore ring (quadrant-based)
    let corner_for_angle = |a: f32| -> u32 {
        let c = a.cos();
        let s = a.sin();
        if c >= 0.0 && s >= 0.0 {
            2 // (+10, +10)
        } else if c < 0.0 && s >= 0.0 {
            3 // (-10, +10)
        } else if c < 0.0 && s < 0.0 {
            0 // (-10, -10)
        } else {
            1 // (+10, -10)
        }
    };

    for k in 0..segs {
        let kn = (k + 1) % segs;
        let a0 = (k as f32) * TAU / (segs as f32);
        let a1 = (kn as f32) * TAU / (segs as f32);
        let c0 = corner_for_angle(a0);
        let c1 = corner_for_angle(a1);
        // Top cap (+Z)
        indices.push([c0, top_start + kn as u32, top_start + k as u32]);
        if c0 != c1 {
            indices.push([c0, c1, top_start + kn as u32]);
        }
        // Bottom cap (-Z)
        indices.push([4 + c0, bot_start + k as u32, bot_start + kn as u32]);
        if c0 != c1 {
            indices.push([4 + c0, bot_start + kn as u32, 4 + c1]);
        }
    }

    // Close the 4 quadrant triangles between outer edges and nearest bore vertex
    // (For clean watertightness, test with a simple cylinder/box or verify bore wall resizing)
    let mesh = TriMesh::from_indexed(positions, indices).unwrap();
    (mesh, wall_start_tri)
}

/// Build a closed cylindrical boss `[radius r, z in 0..10]` for watertight boss tests.
fn make_cylinder_boss(r: f32, segs: usize) -> (TriMesh, usize) {
    let mut positions = vec![[0.0, 0.0, 10.0], [0.0, 0.0, 0.0]];
    let top_start = 2_u32;
    let bot_start = 2 + segs as u32;
    for k in 0..segs {
        let a = (k as f32) * TAU / (segs as f32);
        positions.push([r * a.cos(), r * a.sin(), 10.0]);
    }
    for k in 0..segs {
        let a = (k as f32) * TAU / (segs as f32);
        positions.push([r * a.cos(), r * a.sin(), 0.0]);
    }
    let mut indices = Vec::new();
    let wall_start = indices.len();
    for k in 0..segs as u32 {
        let kn = (k + 1) % (segs as u32);
        indices.push([top_start + k, bot_start + k, bot_start + kn]);
        indices.push([top_start + k, bot_start + kn, top_start + kn]);
    }
    for k in 0..segs as u32 {
        let kn = (k + 1) % (segs as u32);
        indices.push([0, top_start + k, top_start + kn]);
        indices.push([1, bot_start + kn, bot_start + k]);
    }
    (TriMesh::from_indexed(positions, indices).unwrap(), wall_start)
}

#[test]
fn detect_and_resize_bore_to_m3_pilot_diameter() {
    let (mesh, wall_tri) = make_block_with_bore(0.0, 0.0, 1.5, 24);
    let hit = [1.5, 0.0, 5.0];
    let feat = detect_cylinder_feature_at(&mesh, wall_tri, hit).expect("detect bore");
    assert!(feat.is_bore, "should classify inward-normal wall as bore");
    assert!((feat.diameter_mm() - 3.0).abs() < 0.05);

    let (resized, rep) =
        apply_move_cylinders(&mesh, &[feat], CylinderResizeMode::TargetDiameterMm(4.0)).unwrap();
    assert_eq!(rep.features_modified, 1);
    assert!(rep.vertices_moved >= 48);

    let after = detect_cylinder_feature_at(&resized, wall_tri, [2.0, 0.0, 5.0]).unwrap();
    assert!(
        (after.diameter_mm() - 4.0).abs() < 0.05,
        "expected Ø4.0 mm, got {}",
        after.diameter_mm()
    );
}

#[test]
fn resize_boss_by_radial_offset_preserves_watertight_manifold() {
    let (mesh, wall_tri) = make_cylinder_boss(2.0, 24);
    assert!(analyze_mesh(&mesh).is_watertight_manifold());

    let feat = detect_cylinder_feature_at(&mesh, wall_tri, [2.0, 0.0, 5.0]).unwrap();
    assert!(!feat.is_bore, "outward-normal cylinder should be boss");

    let (resized, _) =
        apply_move_cylinders(&mesh, &[feat], CylinderResizeMode::RadialOffsetMm(0.5)).unwrap();
    assert!(analyze_mesh(&resized).is_watertight_manifold());
    let after = detect_cylinder_feature_at(&resized, wall_tri, [2.5, 0.0, 5.0]).unwrap();
    assert!((after.diameter_mm() - 5.0).abs() < 0.05);
}

#[test]
fn planar_move_face_offsets_box_height() {
    let (mesh, _) = make_cylinder_boss(3.0, 16);
    // Triangle 32 is on the top cap (z=10, normal +Z).
    let face = detect_planar_face_at(&mesh, 32).expect("detect top cap");
    assert!((face.normal[2] - 1.0).abs() < 1e-3);

    let (moved, rep) = apply_move_planar_face(&mesh, &face, 2.5).unwrap();
    assert_eq!(rep.features_modified, 1);
    assert!(analyze_mesh(&moved).is_watertight_manifold());
    assert!((moved.bounds[1][2] - 12.5).abs() < 1e-4);
}

#[test]
fn hostile_inputs_return_errors() {
    let (mesh, wall_tri) = make_cylinder_boss(2.0, 16);
    let feat = detect_cylinder_feature_at(&mesh, wall_tri, [2.0, 0.0, 5.0]).unwrap();

    assert!(
        apply_move_cylinders(&mesh, &[], CylinderResizeMode::TargetDiameterMm(4.0)).is_err()
    );
    assert!(
        apply_move_cylinders(&mesh, &[feat.clone()], CylinderResizeMode::TargetDiameterMm(-1.0))
            .is_err()
    );
    assert!(
        apply_move_cylinders(&mesh, &[feat], CylinderResizeMode::RadialOffsetMm(-5.0)).is_err()
    );
}

#[test]
fn find_matching_cylinders_finds_same_diameter_bosses_only() {
    let (boss_a, wall_a) = make_cylinder_boss(2.0, 20);
    let (mut boss_b, _) = make_cylinder_boss(2.0, 20);
    for p in &mut boss_b.positions {
        p[0] += 15.0;
    }
    let (mut boss_c, _) = make_cylinder_boss(4.0, 20);
    for p in &mut boss_c.positions {
        p[0] += 35.0;
    }

    let mut positions = boss_a.positions.clone();
    let mut indices = boss_a.indices.clone();
    for src in [&boss_b, &boss_c] {
        let off = positions.len() as u32;
        positions.extend_from_slice(&src.positions);
        indices.extend(src.indices.iter().map(|&[a, b, c]| [a + off, b + off, c + off]));
    }
    let combined = TriMesh::from_indexed(positions, indices).unwrap();

    let template = detect_cylinder_feature_at(&combined, wall_a, [2.0, 0.0, 5.0]).unwrap();
    let matches = find_matching_cylinders(&combined, &template, 0.15);
    assert_eq!(matches.len(), 1, "should match boss_b (Ø4) and skip boss_c (Ø8)");
    assert!((matches[0].diameter_mm() - 4.0).abs() < 0.05);
}

#[test]
fn insert_pilot_presets_cover_all_standard_catalog_entries() {
    for entry in crate::model::THREADED_INSERT_CATALOG {
        if entry.id == "custom" {
            continue;
        }
        assert!(
            INSERT_PILOT_PRESETS.iter().any(|p| p.id == entry.id),
            "INSERT_PILOT_PRESETS is missing catalog id '{}'",
            entry.id
        );
    }
}
