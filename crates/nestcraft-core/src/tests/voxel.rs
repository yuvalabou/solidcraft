use super::*;
use crate::model::transform_from_translation_euler_deg;

fn box_mesh(min: [f32; 3], max: [f32; 3]) -> TriMesh {
    let positions = vec![
        [min[0], min[1], min[2]],
        [max[0], min[1], min[2]],
        [max[0], max[1], min[2]],
        [min[0], max[1], min[2]],
        [min[0], min[1], max[2]],
        [max[0], min[1], max[2]],
        [max[0], max[1], max[2]],
        [min[0], max[1], max[2]],
    ];
    let indices = vec![
        [0, 2, 1], [0, 3, 2],
        [4, 5, 6], [4, 6, 7],
        [0, 1, 5], [0, 5, 4],
        [1, 2, 6], [1, 6, 5],
        [2, 3, 7], [2, 7, 6],
        [3, 0, 4], [3, 4, 7],
    ];
    TriMesh::from_indexed(positions, indices).expect("valid box")
}

fn open_cup_mesh() -> TriMesh {
    // Outer [0..20, 0..20, 0..20] with open top pocket [4..16, 4..16, 4..20]
    let outer = box_mesh([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]);
    let mut pos = outer.positions;
    let mut idx = vec![
        [0, 2, 1], [0, 3, 2], // bottom
        [0, 1, 5], [0, 5, 4], // front
        [1, 2, 6], [1, 6, 5], // right
        [2, 3, 7], [2, 7, 6], // back
        [3, 0, 4], [3, 4, 7], // left
    ];
    let base = pos.len() as u32;
    pos.extend_from_slice(&[
        [4.0, 4.0, 4.0], [16.0, 4.0, 4.0], [16.0, 16.0, 4.0], [4.0, 16.0, 4.0],
        [4.0, 4.0, 20.0], [16.0, 4.0, 20.0], [16.0, 16.0, 20.0], [4.0, 16.0, 20.0],
    ]);
    // Inner cavity walls (inward-facing) + top rim quads
    idx.extend_from_slice(&[
        [base, base + 1, base + 2], [base, base + 2, base + 3],
        [base, base + 5, base + 1], [base, base + 4, base + 5],
        [base + 1, base + 6, base + 2], [base + 1, base + 5, base + 6],
        [base + 2, base + 7, base + 3], [base + 2, base + 6, base + 7],
        [base + 3, base + 4, base], [base + 3, base + 7, base + 4],
        // Top rim connecting outer [4..7] to inner [base+4..base+7]
        [4, 5, base + 5], [4, base + 5, base + 4],
        [5, 6, base + 6], [5, base + 6, base + 5],
        [6, 7, base + 7], [6, base + 7, base + 6],
        [7, 4, base + 4], [7, base + 4, base + 7],
    ]);
    TriMesh::from_indexed(pos, idx).expect("valid cup")
}

fn torus_mesh(major_r: f32, minor_r: f32, segs: usize, sides: usize) -> TriMesh {
    let mut pos = Vec::with_capacity(segs * sides);
    let mut idx = Vec::with_capacity(segs * sides * 2);
    for i in 0..segs {
        let u = 2.0 * std::f32::consts::PI * (i as f32) / (segs as f32);
        let (su, cu) = u.sin_cos();
        for j in 0..sides {
            let v = 2.0 * std::f32::consts::PI * (j as f32) / (sides as f32);
            let (sv, cv) = v.sin_cos();
            let r = major_r + minor_r * cv;
            pos.push([r * cu, r * su, minor_r * sv]);
        }
    }
    for i in 0..segs {
        let i1 = (i + 1) % segs;
        for j in 0..sides {
            let j1 = (j + 1) % sides;
            let a = (i * sides + j) as u32;
            let b = (i1 * sides + j) as u32;
            let c = (i1 * sides + j1) as u32;
            let d = (i * sides + j1) as u32;
            idx.push([a, b, c]);
            idx.push([a, c, d]);
        }
    }
    TriMesh::from_indexed(pos, idx).expect("valid torus")
}

#[test]
fn bitgrid3d_shift_overlap_stamp_and_unstamp_exact() {
    let mut tray = BitGrid3D::new(140, 20, 20, None).expect("tray");
    let mut mask = BitGrid3D::new(70, 5, 4, None).expect("mask");
    mask.set(0, 0, 0);
    mask.set(63, 2, 1);
    mask.set(69, 4, 3);

    // Stamp across a 64-bit word boundary (ox = 61 puts bit 69 at 130)
    assert!(!tray.overlaps_at(&mask, 61, 3, 2));
    tray.stamp_at(&mask, 61, 3, 2);
    assert!(tray.get(61, 3, 2));
    assert!(tray.get(124, 5, 3));
    assert!(tray.get(130, 7, 5));
    assert_eq!(tray.count_ones(), 3);
    assert!(tray.overlaps_at(&mask, 61, 3, 2));
    // Shifting by 1 voxel clears overlap
    assert!(!tray.overlaps_at(&mask, 62, 3, 2));
    // Out of bounds returns overlap = true
    assert!(tray.overlaps_at(&mask, 80, 3, 2));

    let mut hmap = HeightMap2D::new(140, 20, None).expect("hmap");
    hmap.update_from_stamp(&mask, 61, 3, 2);
    assert_eq!(hmap.max_height_in_rect(61, 3, 70, 5), 6);

    tray.unstamp_at(&mask, 61, 3, 2);
    assert_eq!(tray.count_ones(), 0);
    hmap.rebuild_from_grid(&tray);
    assert_eq!(hmap.max_height_in_rect(0, 0, 140, 20), 0);

    // Localized rect rebuild matches full rebuild after stamp + partial unstamp.
    let mut mask_b = BitGrid3D::new(10, 4, 4, None).expect("mask_b");
    mask_b.set(2, 1, 3);
    tray.stamp_at(&mask, 61, 3, 2);
    tray.stamp_at(&mask_b, 10, 2, 5);
    hmap.rebuild_from_grid(&tray);

    tray.unstamp_at(&mask, 61, 3, 2);
    let mut hmap_rect = hmap.clone();
    hmap_rect.rebuild_rect_from_grid(&tray, 61, 3, 61 + mask.nx, 3 + mask.ny);
    hmap.rebuild_from_grid(&tray);
    assert_eq!(hmap_rect, hmap);
    assert_eq!(hmap_rect.max_height_in_rect(0, 0, 140, 20), 9);
}

#[test]
fn voxelizes_closed_cube_open_cup_torus_flipped_and_leaky_mesh() {
    let id_rot = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let cube = box_mesh([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let (cube_grid, _, _) =
        voxelize_mesh_flood_fill(&cube, &id_rot, 1.0, [0, 0, 0], false, None, None).expect("cube");
    assert!(cube_grid.get(5, 5, 5), "interior of closed cube must be solid");

    // Flipped normals must voxelize identically via flood-fill.
    let mut flipped_idx = cube.indices.clone();
    for tri in &mut flipped_idx {
        tri.swap(1, 2);
    }
    let flipped = TriMesh::from_indexed(cube.positions.clone(), flipped_idx).expect("flipped");
    let (flip_grid, _, _) =
        voxelize_mesh_flood_fill(&flipped, &id_rot, 1.0, [0, 0, 0], false, None, None).expect("flipped");
    assert_eq!(cube_grid, flip_grid);

    // Open cup: walls solid, interior pocket empty when fill_open_cavities=false, filled when true.
    let cup = open_cup_mesh();
    let (cup_open, _, _) =
        voxelize_mesh_flood_fill(&cup, &id_rot, 2.0, [0, 0, 0], false, None, None).expect("cup open");
    assert!(!cup_open.get(5, 5, 6), "open cup pocket must stay empty");
    assert!(cup_open.get(5, 5, 1), "cup floor must be solid");

    let (cup_closed, _, _) =
        voxelize_mesh_flood_fill(&cup, &id_rot, 2.0, [0, 0, 0], true, None, None).expect("cup closed");
    assert!(cup_closed.get(5, 5, 6), "fill_open_cavities fills cup pocket");

    // Torus: center hole stays empty, ring stays solid.
    let torus = torus_mesh(12.0, 4.0, 24, 12);
    let (torus_grid, _, _) =
        voxelize_mesh_flood_fill(&torus, &id_rot, 2.0, [0, 0, 0], false, None, None).expect("torus");
    let cx = torus_grid.nx / 2;
    let cy = torus_grid.ny / 2;
    let cz = torus_grid.nz / 2;
    assert!(!torus_grid.get(cx, cy, cz), "torus center hole must remain open");

    // Leaky mesh (missing one face): flood-fill never produces unbounded solid streaks.
    let leaky = TriMesh::from_indexed(cube.positions.clone(), cube.indices[..10].to_vec()).expect("leaky");
    let (leaky_grid, _, _) =
        voxelize_mesh_flood_fill(&leaky, &id_rot, 1.0, [0, 0, 0], false, None, None).expect("leaky");
    assert!(leaky_grid.count_ones() > 0 && leaky_grid.count_ones() <= cube_grid.count_ones());
}

#[test]
fn edt_3d_matches_brute_force_uniform_and_anisotropic() {
    let mut solid = BitGrid3D::new(9, 9, 9, None).expect("grid");
    solid.set(4, 4, 4);
    solid.set(2, 6, 3);

    let mut scratch = EdtScratch::default();
    edt_3d_squared(&solid, [1.0, 1.0, 1.0], &mut scratch, None, None).expect("edt");

    for z in 0..9 {
        for y in 0..9 {
            for x in 0..9 {
                let d2_a = ((x as f32 - 4.0).powi(2) + (y as f32 - 4.0).powi(2) + (z as f32 - 4.0).powi(2))
                    .min((x as f32 - 2.0).powi(2) + (y as f32 - 6.0).powi(2) + (z as f32 - 3.0).powi(2));
                let got = scratch.dist[(z * 9 + y) * 9 + x];
                assert!((got - d2_a).abs() < 1e-4, "mismatch at ({x},{y},{z}): {got} vs {d2_a}");
            }
        }
    }

    // Anisotropic dilation: radius_xy = 2.0, radius_z = 4.0 from center (4,4,4).
    let mut single = BitGrid3D::new(9, 9, 11, None).expect("single");
    single.set(4, 4, 5);
    let dilated = dilate_clearance_mask(&single, 2.0, 4.0, &mut scratch, None, None).expect("dilate");
    assert!(dilated.get(6, 4, 5));
    assert!(!dilated.get(7, 4, 5));
    assert!(dilated.get(4, 4, 9), "z + 4 must be inside r_z=4.0");
    assert!(!dilated.get(4, 4, 10), "z + 5 must be outside r_z=4.0");
}

#[test]
fn symmetry_pruning_collapses_cube_and_keeps_asymmetric_bracket() {
    let cube = box_mesh([0.0, 0.0, 0.0], [16.0, 16.0, 16.0]);
    let id = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let cube_cands = generate_candidate_rotations(
        &cube,
        id,
        RotationConstraint::Free,
        XyRotationStep::Deg90,
        ZRotationStep::Deg90,
        false,
    );
    assert_eq!(cube_cands.len(), 24);
    let cube_pruned = prune_symmetric_rotations(&cube, &cube_cands, 4.0, None, None).expect("prune");
    assert_eq!(cube_pruned.len(), 1, "cube should collapse 24 -> 1");

    // Asymmetric L-stepped part (10x20x30) should retain multiple distinct orientations.
    let l_pos = vec![
        [0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [20.0, 6.0, 0.0], [6.0, 6.0, 0.0], [6.0, 14.0, 0.0], [0.0, 14.0, 0.0],
        [0.0, 0.0, 30.0], [20.0, 0.0, 30.0], [20.0, 6.0, 30.0], [6.0, 6.0, 30.0], [6.0, 14.0, 30.0], [0.0, 14.0, 30.0],
    ];
    let l_idx = vec![
        [0, 2, 1], [0, 3, 2], [0, 4, 3], [0, 5, 4],
        [6, 7, 8], [6, 8, 9], [6, 9, 10], [6, 10, 11],
        [0, 1, 7], [0, 7, 6], [1, 2, 8], [1, 8, 7],
        [2, 3, 9], [2, 9, 8], [3, 4, 10], [3, 10, 9],
        [4, 5, 11], [4, 11, 10], [5, 0, 6], [5, 6, 11],
    ];
    let l_mesh = TriMesh::from_indexed(l_pos, l_idx).expect("L mesh");
    let l_cands = generate_candidate_rotations(
        &l_mesh,
        id,
        RotationConstraint::Free,
        XyRotationStep::Deg90,
        ZRotationStep::Deg90,
        false,
    );
    let l_pruned = prune_symmetric_rotations(&l_mesh, &l_cands, 2.0, None, None).expect("prune L");
    assert!(l_pruned.len() >= 12, "asymmetric L should keep >= 12 orientations, got {}", l_pruned.len());

    // 0° XY + 0° Z locks rotation to exact base_rot; 0° XY + 45° Z generates 8 Z-only steps;
    // 45° XY + 90° Z adds tilted candidates.
    let tilted_base = rot_x_deg(15.0);
    let locked = generate_candidate_rotations(
        &l_mesh,
        tilted_base,
        RotationConstraint::Free,
        XyRotationStep::Locked0,
        ZRotationStep::Locked0,
        true,
    );
    assert_eq!(locked, vec![tilted_base]);
    let z_only = generate_candidate_rotations(
        &l_mesh,
        id,
        RotationConstraint::Free,
        XyRotationStep::Locked0,
        ZRotationStep::Deg45,
        true,
    );
    assert_eq!(z_only.len(), 8);
    let tilted_45 = generate_candidate_rotations(
        &l_mesh,
        id,
        RotationConstraint::Free,
        XyRotationStep::Deg45,
        ZRotationStep::Deg90,
        false,
    );
    assert!(tilted_45.len() > 24);
}

#[test]
fn contact_score_at_counts_y_neighbors_across_64bit_word_boundary() {
    let mut tray = BitGrid3D::new(130, 4, 2, None).unwrap();
    for x in 63..=66 {
        tray.set(x, 2, 1);
    }
    let mut mask = BitGrid3D::new(4, 1, 1, None).unwrap();
    for x in 0..4 {
        mask.set(x, 0, 0);
    }
    // Mask covers x = 61..=64 at y = 1; wall (y + 1) at x = 63 (low word) and 64 (high word).
    assert_eq!(tray.contact_score_at(&mask, 61, 1, 1), 2);
    // Mask covers x = 63..=66: all four wall voxels, three of them in the high word.
    assert_eq!(tray.contact_score_at(&mask, 63, 1, 1), 4);
}

#[test]
fn stamp_at_signed_matches_bit_by_bit_for_negative_and_positive_offsets() {
    let mut mask = BitGrid3D::new(70, 3, 3, None).unwrap();
    for z in 0..3 {
        for y in 0..3 {
            for x in 0..70 {
                if (x * 7 + y * 3 + z * 5) % 3 != 0 {
                    mask.set(x, y, z);
                }
            }
        }
    }
    for &(ox, oy, oz) in &[
        (0_isize, 0_isize, 0_isize),
        (5, 1, 1),
        (60, 0, 2),
        (-3, -1, 0),
        (-64, 1, -1),
        (-70, 0, 0),
        (63, 2, 1),
        (100, 0, 0),
        (64, -2, 1),
    ] {
        let mut fast = BitGrid3D::new(130, 4, 4, None).unwrap();
        let mut naive = fast.clone();
        fast.stamp_at_signed(&mask, ox, oy, oz);
        for z in 0..mask.nz {
            for y in 0..mask.ny {
                for x in 0..mask.nx {
                    if !mask.get(x, y, z) {
                        continue;
                    }
                    let (tx, ty, tz) = (ox + x as isize, oy + y as isize, oz + z as isize);
                    if tx >= 0 && ty >= 0 && tz >= 0 {
                        naive.set(tx as usize, ty as usize, tz as usize);
                    }
                }
            }
        }
        assert_eq!(fast, naive, "offset ({ox},{oy},{oz})");
    }
}

#[test]
fn local_bvh_closest_distance_matches_brute_force_under_rigid_transforms() {
    let mesh_a = torus_mesh(12.0, 3.0, 16, 10);
    let mesh_b = box_mesh([0.0, 0.0, 0.0], [10.0, 8.0, 6.0]);
    let bvh_a = MeshBvh::build(&mesh_a);
    let bvh_b = MeshBvh::build(&mesh_b);

    let tf_a = transform_from_translation_euler_deg([5.0, -3.0, 10.0], [25.0, 10.0, -15.0]);
    let tf_b = transform_from_translation_euler_deg([22.0, 4.0, 11.0], [-10.0, 35.0, 40.0]);

    let (_, _, bvh_dist) =
        MeshBvh::min_distance_between(&bvh_a, &mesh_a, &tf_a, &bvh_b, &mesh_b, &tf_b, 50.0)
            .expect("within 50 mm");

    let mut brute_d2 = f32::INFINITY;
    for ia in &mesh_a.indices {
        let ta = [
            transform_point(&tf_a, mesh_a.positions[ia[0] as usize]),
            transform_point(&tf_a, mesh_a.positions[ia[1] as usize]),
            transform_point(&tf_a, mesh_a.positions[ia[2] as usize]),
        ];
        for ib in &mesh_b.indices {
            let tb = [
                transform_point(&tf_b, mesh_b.positions[ib[0] as usize]),
                transform_point(&tf_b, mesh_b.positions[ib[1] as usize]),
                transform_point(&tf_b, mesh_b.positions[ib[2] as usize]),
            ];
            let (_, _, d2) = tri_tri_closest_points(ta, tb);
            brute_d2 = brute_d2.min(d2);
        }
    }
    let brute_dist = brute_d2.sqrt();
    assert!((bvh_dist - brute_dist).abs() < 1e-4, "bvh={bvh_dist} vs brute={brute_dist}");
}

#[test]
fn memory_estimator_auto_fit_oom_guard_cpu_budget_and_cancel_work() {
    assert_eq!(CpuBudget::Balanced.resolve_for_cores(24), 18);
    assert_eq!(CpuBudget::Balanced.resolve_for_cores(16), 12);
    assert_eq!(CpuBudget::Balanced.resolve_for_cores(8), 6);
    assert_eq!(CpuBudget::Balanced.resolve_for_cores(4), 2);
    assert_eq!(CpuBudget::Quiet.resolve_for_cores(8), 4);
    assert_eq!(CpuBudget::Max.resolve_for_cores(8), 7);

    let parts = [([40.0, 40.0, 40.0], 24), ([20.0, 30.0, 15.0], 8)];
    let est_fine = estimate_voxel_memory_bytes([800, 800, 900], &parts, 0.5, 2.5, 12);
    let est_fast = estimate_voxel_memory_bytes([200, 200, 225], &parts, 2.0, 2.5, 12);
    assert!(est_fine.total_bytes > est_fast.total_bytes * 10);

    let fitted = auto_fit_resolution_mm([400.0, 400.0, 450.0], &parts, 0.5, 2.5, 12, 64 * 1024 * 1024);
    assert!(fitted > 0.5 && fitted <= 4.0);

    // Hard memory limit cleanly returns Err without panicking.
    assert!(BitGrid3D::new(400, 400, 450, Some(1024)).is_err());

    // Cooperative cancellation cleanly aborts voxelization.
    let cube = box_mesh([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]);
    let cancel = AtomicBool::new(true);
    let id = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    assert!(voxelize_mesh_flood_fill(&cube, &id, 1.0, [0, 0, 0], false, None, Some(&cancel)).is_err());
}

#[test]
fn bvh_violates_clearance_and_point_inside_match_reference() {
    let mesh_a = box_mesh([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let mesh_b = box_mesh([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let bvh_a = MeshBvh::build(&mesh_a);
    let bvh_b = MeshBvh::build(&mesh_b);
    let tf_a = transform_from_translation_euler_deg([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);

    // 2.0 mm XY gap: violates 2.5 mm, passes 1.5 mm.
    let tf_b_xy = transform_from_translation_euler_deg([12.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
    assert!(MeshBvh::violates_clearance(&bvh_a, &mesh_a, &tf_a, &bvh_b, &mesh_b, &tf_b_xy, 2.5, 2.5));
    assert!(!MeshBvh::violates_clearance(&bvh_a, &mesh_a, &tf_a, &bvh_b, &mesh_b, &tf_b_xy, 1.5, 1.5));

    // 3.0 mm Z gap: passes 2.5 mm XY / 2.5 mm Z, violates anisotropic 2.5 mm XY / 3.5 mm Z.
    let tf_b_z = transform_from_translation_euler_deg([0.0, 0.0, 13.0], [0.0, 0.0, 0.0]);
    assert!(!MeshBvh::violates_clearance(&bvh_a, &mesh_a, &tf_a, &bvh_b, &mesh_b, &tf_b_z, 2.5, 2.5));
    assert!(MeshBvh::violates_clearance(&bvh_a, &mesh_a, &tf_a, &bvh_b, &mesh_b, &tf_b_z, 2.5, 3.5));

    // BVH point-inside matches linear point_inside_mesh_x_ray for interior & exterior points.
    let tf_rot = transform_from_translation_euler_deg([15.0, -5.0, 3.0], [17.0, 29.0, 41.0]);
    let inside_pt = transform_point(&tf_rot, [5.0, 5.0, 5.0]);
    let outside_pt = transform_point(&tf_rot, [50.0, 50.0, 50.0]);
    assert_eq!(
        bvh_a.point_inside_x_ray(&mesh_a, &tf_rot, inside_pt),
        crate::model::point_inside_mesh_x_ray(inside_pt, &mesh_a, &tf_rot)
    );
    assert!(bvh_a.point_inside_x_ray(&mesh_a, &tf_rot, inside_pt));
    assert_eq!(
        bvh_a.point_inside_x_ray(&mesh_a, &tf_rot, outside_pt),
        crate::model::point_inside_mesh_x_ray(outside_pt, &mesh_a, &tf_rot)
    );
    assert!(!bvh_a.point_inside_x_ray(&mesh_a, &tf_rot, outside_pt));
}
