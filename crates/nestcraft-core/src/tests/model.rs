use super::*;

fn unit_cube() -> Arc<TriMesh> {
    let positions = vec![
        [0.0, 0.0, 0.0],
        [10.0, 0.0, 0.0],
        [10.0, 10.0, 0.0],
        [0.0, 10.0, 0.0],
        [0.0, 0.0, 10.0],
        [10.0, 0.0, 10.0],
        [10.0, 10.0, 10.0],
        [0.0, 10.0, 10.0],
    ];
    let indices = vec![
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
    Arc::new(TriMesh::from_indexed(positions, indices).expect("valid cube"))
}

#[test]
fn rejects_non_finite_or_empty_mesh() {
    assert!(TriMesh::from_indexed(vec![], vec![]).is_err());
    assert!(TriMesh::from_indexed(vec![[f32::NAN, 0.0, 0.0]], vec![[0, 0, 0]]).is_err());
    assert!(TriMesh::from_indexed(vec![[0.0, 0.0, 0.0]], vec![[0, 1, 0]]).is_err());
}

#[test]
fn computes_cube_volume_and_job_metrics() {
    let cube = unit_cube();
    assert!((cube.volume_mm3 - 1000.0).abs() < 1e-3);
    assert!((cube.surface_area_mm2 - 600.0).abs() < 1e-3);
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("cube", cube);
    let iid = job.add_instance_centered_on_floor(pid).expect("placed");
    assert!(job.is_instance_in_bounds(iid));
    assert!((job.max_z_mm() - 10.0).abs() < 1e-4);
    assert!((job.total_part_volume_mm3() - 1000.0).abs() < 1e-3);
    assert!(job.packing_density_pct() > 0.0);
    assert_eq!(job.instances.iter().filter(|i| i.part_id == pid).count(), 1);

    // Moving inside wall margin triggers out-of-bounds.
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == iid) {
        inst.set_translation([1.0, 10.0, 0.0]);
    }
    assert!(!job.is_instance_in_bounds(iid));
    assert!(job.remove_instance(iid));
    assert_eq!(job.instances.iter().filter(|i| i.part_id == pid).count(), 0);
}

#[test]
fn euler_deg_roundtrips_transform() {
    let pos = [12.5, 34.0, 56.25];
    let deg = [15.0, -25.0, 40.0];
    let tf = transform_from_translation_euler_deg(pos, deg);
    let inst = PartInstance {
        id: InstanceId(1),
        part_id: PartId(1),
        transform: tf,
        constraint: RotationConstraint::Free,
        locked: false,
        hidden: false,
        transparent: false,
        color: None,
        group_id: None,
        quoting: None,
    };
    let out = inst.euler_deg();
    for k in 0..3 {
        assert!((out[k] - deg[k]).abs() < 1e-3, "axis {k}: {} vs {}", out[k], deg[k]);
    }
}

#[test]
fn drop_to_floor_and_center_xy_align_bounds() {
    let cube = unit_cube();
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("cube", cube);
    let tf = transform_from_translation_euler_deg([10.0, 20.0, 35.0], [90.0, 0.0, 45.0]);
    let iid = job.add_instance(pid, tf).expect("added");

    assert!(job.drop_instance_to_floor(iid));
    assert!(job.center_instance_xy(iid));

    let inst = job.instances.iter().find(|i| i.id == iid).expect("inst");
    let wb = inst.world_bounds(job.part(pid).expect("proto").mesh.bounds);
    let [wx, wy, _] = job.machine.size_mm();
    assert!(wb[0][2].abs() < 1e-4, "bottom Z should be 0, got {}", wb[0][2]);
    assert!(((wb[0][0] + wb[1][0]) * 0.5 - wx * 0.5).abs() < 1e-3);
    assert!(((wb[0][1] + wb[1][1]) * 0.5 - wy * 0.5).abs() < 1e-3);
}

#[test]
fn groups_visibility_and_custom_machine_work() {
    let cube = unit_cube();
    let mut job = BuildJob::new(MachineProfile::custom("  My SLS  ", [5.0, 250.0, 300.0]));
    assert_eq!(job.machine.name(), "My SLS");
    assert_eq!(job.machine.size_mm(), [10.0, 250.0, 300.0]);

    let pid = job.add_part("cube", cube);
    let iid = job.add_instance_centered_on_floor(pid).expect("placed");
    let gid = job.create_group("Batch A");
    assert!(job.set_instance_group(iid, Some(gid)));
    assert!(job.is_instance_visible(&job.instances[0]));

    assert!(job.set_group_hidden(gid, true));
    assert!(!job.is_instance_visible(&job.instances[0]));

    assert!(job.set_group_hidden(gid, false));
    assert!(job.set_instance_hidden(iid, true));
    assert!(!job.is_instance_visible(&job.instances[0]));

    assert!(job.set_instance_hidden(iid, false));
    assert!(job.remove_group(gid));
    assert_eq!(job.instances[0].group_id, None);
    assert!(job.is_instance_visible(&job.instances[0]));
}

#[test]
fn free_floor_placement_and_z_zero_clamp_work() {
    let cube = unit_cube();
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let p1 = job.add_part("c1", cube.clone());
    let p2 = job.add_part("c2", cube);

    let i1 = job.add_instance_on_floor_next(p1).expect("i1");
    let i2 = job.add_instance_on_floor_next(p2).expect("i2");
    let wb1 = job.instances[0].world_bounds(job.part(p1).expect("p1").mesh.bounds);
    let wb2 = job.instances[1].world_bounds(job.part(p2).expect("p2").mesh.bounds);
    assert!(wb1[0][2].abs() < 1e-4);
    assert!(wb2[0][2].abs() < 1e-4);
    assert!(wb2[0][0] >= wb1[1][0] + job.clearance_mm - 1e-3);

    // Moving far outside XY bed is still valid above Z = 0.
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == i1) {
        inst.set_translation([-500.0, 900.0, 5.0]);
    }
    assert!(job.is_instance_above_floor(i1));

    // Moving below Z = 0 fails floor check and is lifted back by clamp.
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == i2) {
        inst.set_translation([0.0, 0.0, -4.0]);
    }
    assert!(!job.is_instance_above_floor(i2));
    assert!(job.clamp_instance_above_floor(i2));
    assert!(job.is_instance_above_floor(i2));
}

#[test]
fn duplicate_instance_grid_places_3d_array_without_overlap() {
    let cube = unit_cube();
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("cube", cube);
    let iid = job.add_instance_centered_on_floor(pid).expect("placed");

    let created = job
        .duplicate_instance_grid(iid, [3, 2, 2], [2.0, 3.0, 4.0], None)
        .expect("grid");
    assert_eq!(created.len(), 11);
    assert_eq!(job.instances.len(), 12);
    for inst in &job.instances {
        assert!(job.is_instance_above_floor(inst.id));
    }

    // Respects max_new cap for non-rectangular total counts.
    let capped = job
        .duplicate_instance_grid(iid, [3, 3, 1], [2.0, 2.0, 2.0], Some(6))
        .expect("capped");
    assert_eq!(capped.len(), 6);
}

#[test]
fn duplicate_instances_grid_duplicates_selection_preserving_relative_offsets() {
    let cube = unit_cube();
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("cube", cube);
    let i1 = job.add_instance(pid, IDENTITY_TRANSFORM).expect("i1");
    let mut tf2 = IDENTITY_TRANSFORM;
    tf2[0][3] = 15.0;
    tf2[1][3] = 5.0;
    let i2 = job.add_instance(pid, tf2).expect("i2");

    // Combined AABB is [0..25, 0..15, 0..10] -> dims = [25, 15, 10].
    // With gap [2, 3, 0] and counts [2, 2, 1], step_x = 27, step_y = 18.
    let created = job
        .duplicate_instances_grid(&[i1, i2], [2, 2, 1], [2.0, 3.0, 0.0], Some(2))
        .expect("multi grid");
    assert_eq!(created.len(), 4);
    assert_eq!(job.instances.len(), 6);

    let pos = |id: InstanceId| {
        job.instances
            .iter()
            .find(|inst| inst.id == id)
            .expect("inst")
            .translation()
    };
    // Set 1 (ix=1, iy=0): shifted by +27 in X.
    assert!((pos(created[0])[0] - 27.0).abs() < 1e-4);
    assert!((pos(created[0])[1] - 0.0).abs() < 1e-4);
    assert!((pos(created[1])[0] - (15.0 + 27.0)).abs() < 1e-4);
    assert!((pos(created[1])[1] - 5.0).abs() < 1e-4);
    // Set 2 (ix=0, iy=1): shifted by +18 in Y.
    assert!((pos(created[2])[0] - 0.0).abs() < 1e-4);
    assert!((pos(created[2])[1] - 18.0).abs() < 1e-4);
    assert!((pos(created[3])[0] - 15.0).abs() < 1e-4);
    assert!((pos(created[3])[1] - (5.0 + 18.0)).abs() < 1e-4);
}

#[test]
fn no_build_zone_detects_overlap_with_clearance() {
    let cube = unit_cube();
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("cube", cube.clone());
    let iid = job.add_instance(pid, IDENTITY_TRANSFORM).expect("placed");

    let mut zone = NoBuildZone::new("Keep-Out", cube);
    zone.position = [12.0, 0.0, 0.0];
    zone.clearance_mm = 1.0;
    job.no_build_zone = Some(zone);
    assert!(!job.is_instance_in_no_build_zone(iid));

    if let Some(z) = &mut job.no_build_zone {
        z.clearance_mm = 3.0;
    }
    assert!(job.is_instance_in_no_build_zone(iid));

    if let Some(z) = &mut job.no_build_zone {
        z.enabled = false;
    }
    assert!(!job.is_instance_in_no_build_zone(iid));
}

#[test]
fn bed_origin_sets_bounds_and_center_per_machine() {
    let p110 = BuildJob::new(MachineProfile::FormigaP110);
    assert_eq!(p110.bed_origin, BedOrigin::FrontLeft);
    assert_eq!(p110.bed_xy_bounds(), ([0.0, 0.0], [200.0, 250.0]));
    assert_eq!(p110.bed_center_xy(), [100.0, 125.0]);

    let farsoon = BuildJob::new(MachineProfile::FarsoonHT403P);
    assert_eq!(farsoon.bed_origin, BedOrigin::Center);
    assert_eq!(farsoon.bed_xy_bounds(), ([-200.0, -200.0], [200.0, 200.0]));
    assert_eq!(farsoon.bed_center_xy(), [0.0, 0.0]);
}

#[test]
fn no_build_zone_uses_exact_mesh_not_part_bbox() {
    // L-shaped part: occupies [0..30, 0..10] and [0..10, 0..30], so [15..30, 15..30] is empty!
    let l_positions = vec![
        [0.0, 0.0, 0.0], [30.0, 0.0, 0.0], [30.0, 10.0, 0.0], [10.0, 10.0, 0.0], [10.0, 30.0, 0.0], [0.0, 30.0, 0.0],
        [0.0, 0.0, 5.0], [30.0, 0.0, 5.0], [30.0, 10.0, 5.0], [10.0, 10.0, 5.0], [10.0, 30.0, 5.0], [0.0, 30.0, 5.0],
    ];
    let l_indices = vec![
        [0, 2, 1], [0, 3, 2], [0, 4, 3], [0, 5, 4],
        [6, 7, 8], [6, 8, 9], [6, 9, 10], [6, 10, 11],
        [0, 1, 7], [0, 7, 6], [1, 2, 8], [1, 8, 7],
        [2, 3, 9], [2, 9, 8], [3, 4, 10], [3, 10, 9],
        [4, 5, 11], [4, 11, 10], [5, 0, 6], [5, 6, 11],
    ];
    let l_mesh = Arc::new(TriMesh::from_indexed(l_positions, l_indices).expect("L mesh"));
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("LPart", l_mesh);
    let iid = job.add_instance(pid, IDENTITY_TRANSFORM).expect("placed");

    // Place a 10x10x5 No-Build Zone inside the empty L pocket at [15..25, 15..25, 0..5]
    let mut zone = NoBuildZone::new("PocketZone", unit_cube());
    zone.position = [15.0, 15.0, 0.0];
    zone.clearance_mm = 1.0;
    job.no_build_zone = Some(zone);

    // Part AABB [0..30, 0..30] overlaps the zone, but actual L triangles are >= 5 mm away!
    assert!(!job.is_instance_in_no_build_zone(iid));
}

#[test]
fn remove_instance_and_scale_instance_prune_unused_parts() {
    let cube_a = unit_cube();
    let cube_b = Arc::new(
        TriMesh::from_indexed(cube_a.positions.clone(), cube_a.indices.clone()).expect("valid cube"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid_a = job.add_part("CubeA", cube_a);
    let i1 = job.add_instance_centered_on_floor(pid_a).expect("i1");
    let i2 = job.add_instance_on_floor_next(pid_a).expect("i2");
    let pid_b = job.add_part("CubeB", cube_b);
    let i3 = job.add_instance_on_floor_next(pid_b).expect("i3");

    // Removing one of two instances sharing CubeA keeps CubeA.
    assert!(job.remove_instance(i1));
    assert!(job.part(pid_a).is_some());

    // Removing the remaining instance of CubeA prunes CubeA.
    assert!(job.remove_instance(i2));
    assert!(job.part(pid_a).is_none());

    // Scaling the sole instance of CubeB prunes the old unscaled CubeB prototype.
    let scaled_pid = job.scale_instance(i3, [1.5, 1.0, 1.0]).expect("scaled");
    assert_ne!(scaled_pid, pid_b);
    assert!(job.part(pid_b).is_none());
    assert!(job.part(scaled_pid).is_some());
}

#[test]
fn add_or_reuse_part_deduplicates_name_and_shares_identical_geometry() {
    let cube_a = unit_cube();
    let cube_a_copy = Arc::new(
        TriMesh::from_indexed(cube_a.positions.clone(), cube_a.indices.clone()).expect("valid cube"),
    );
    let cube_b_copy = Arc::new(
        TriMesh::from_indexed(cube_a.positions.clone(), cube_a.indices.clone()).expect("valid cube"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let (p1, created1) = job.add_or_reuse_part("Bracket", cube_a);
    assert!(created1);

    // Same name + bit-identical mesh reuses the existing PartId.
    let (p1_again, created2) = job.add_or_reuse_part("Bracket", cube_a_copy);
    assert!(!created2);
    assert_eq!(p1_again, p1);
    assert_eq!(job.parts.len(), 1);

    // Different name + bit-identical mesh keeps a separate PartPrototype but shares Arc<TriMesh>.
    let (p2, created3) = job.add_or_reuse_part("Bracket_Alt", cube_b_copy);
    assert!(created3);
    assert_ne!(p2, p1);
    assert_eq!(job.parts.len(), 2);
    assert!(Arc::ptr_eq(
        &job.part(p1).expect("p1").mesh,
        &job.part(p2).expect("p2").mesh
    ));
}

#[test]
fn custom_machine_sanitizes_nan_and_infinite_dimensions() {
    let m = MachineProfile::custom("bad", [f32::NAN, f32::INFINITY, -5.0]);
    let sz = m.size_mm();
    assert!(sz.iter().all(|v| v.is_finite()));
    assert_eq!(sz, [200.0, 200.0, 10.0]);
}

fn tilted_plate_45_deg_mesh() -> Arc<TriMesh> {
    let (s, c) = std::f32::consts::FRAC_PI_4.sin_cos();
    let raw = [
        [-50.0_f32, -10.0, -3.0],
        [50.0, -10.0, -3.0],
        [50.0, 10.0, -3.0],
        [-50.0, 10.0, -3.0],
        [-50.0, -10.0, 3.0],
        [50.0, -10.0, 3.0],
        [50.0, 10.0, 3.0],
        [-50.0, 10.0, 3.0],
    ];
    let positions: Vec<[f32; 3]> = raw
        .into_iter()
        .map(|[x, y, z]| [c * x + s * z, y, -s * x + c * z])
        .collect();
    let indices = vec![
        [0, 2, 1], [0, 3, 2], // bottom (-Z before tilt)
        [4, 5, 6], [4, 6, 7], // top (+Z before tilt)
        [0, 1, 5], [0, 5, 4],
        [1, 2, 6], [1, 6, 5],
        [2, 3, 7], [2, 7, 6],
        [3, 0, 4], [3, 4, 7],
    ];
    Arc::new(TriMesh::from_indexed(positions, indices).expect("valid tilted plate"))
}

fn right_triangular_prism_mesh() -> Arc<TriMesh> {
    let positions = vec![
        [0.0, 0.0, 0.0],
        [40.0, 0.0, 0.0],
        [0.0, 0.0, 40.0],
        [0.0, 20.0, 0.0],
        [40.0, 20.0, 0.0],
        [0.0, 20.0, 40.0],
    ];
    let indices = vec![
        [0, 1, 2], // y = 0 cap
        [3, 5, 4], // y = 20 cap
        [0, 3, 4], [0, 4, 1], // z = 0 bottom
        [0, 2, 5], [0, 5, 3], // x = 0 side
        [1, 4, 5], [1, 5, 2], // hypotenuse: outward normal (+1/sqrt(2), 0, +1/sqrt(2))
    ];
    Arc::new(TriMesh::from_indexed(positions, indices).expect("valid prism"))
}

#[test]
fn align_surface_recalculates_tight_world_bounds_and_floor_placement() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);

    // 1) Tilted 100 x 20 x 6 mm plate baked at 45 deg around Y.
    let plate_mesh = tilted_plate_45_deg_mesh();
    let plate_pid = job.add_part("TiltedPlate", Arc::clone(&plate_mesh));
    let plate_id = job.add_instance_centered_on_floor(plate_pid).expect("plate inst");
    let bottom_normal = plate_mesh.tri_normals[0];
    assert!(job.align_instance_face_to_neg_z(plate_id, bottom_normal));
    job.drop_instance_to_floor(plate_id);

    let plate_inst = job.instances.iter().find(|i| i.id == plate_id).expect("plate");
    let tight_wb = plate_inst.mesh_world_bounds(&plate_mesh);
    let loose_wb = plate_inst.world_bounds(plate_mesh.bounds);
    let tight_dims = [
        tight_wb[1][0] - tight_wb[0][0],
        tight_wb[1][1] - tight_wb[0][1],
        tight_wb[1][2] - tight_wb[0][2],
    ];
    let loose_dz = loose_wb[1][2] - loose_wb[0][2];

    assert!((tight_dims[0] - 100.0).abs() < 1e-2, "expected width 100, got {}", tight_dims[0]);
    assert!((tight_dims[1] - 20.0).abs() < 1e-2, "expected depth 20, got {}", tight_dims[1]);
    assert!((tight_dims[2] - 6.0).abs() < 1e-2, "expected height 6, got {}", tight_dims[2]);
    assert!(loose_dz > 50.0, "expected 8-corner bounds to be inflated, got {loose_dz}");
    assert!(tight_dims[2] < loose_dz * 0.2);
    assert!(job.instance_min_z(plate_id).expect("min_z").abs() < 1e-3);
    assert!((job.max_z_mm() - 6.0).abs() < 1e-2);
    for &p in &plate_mesh.positions {
        let wp = transform_point(&plate_inst.transform, p);
        assert!(wp[2] >= -1e-4, "vertex below floor: {wp:?}");
    }

    // Translating the rotated instance must shift cached mesh_world_bounds by exact delta.
    let delta = [12.5_f32, -7.25, 4.0];
    let mut shifted = plate_inst.clone();
    shifted.transform[0][3] += delta[0];
    shifted.transform[1][3] += delta[1];
    shifted.transform[2][3] += delta[2];
    let shifted_wb = shifted.mesh_world_bounds(&plate_mesh);
    for k in 0..3 {
        assert!((shifted_wb[0][k] - (tight_wb[0][k] + delta[k])).abs() < 1e-4);
        assert!((shifted_wb[1][k] - (tight_wb[1][k] + delta[k])).abs() < 1e-4);
    }

    // 2) Right triangular prism (40 x 20 x 40 mm) aligned by its hypotenuse.
    let mut prism_job = BuildJob::new(MachineProfile::FormigaP110);
    let prism_mesh = right_triangular_prism_mesh();
    let prism_pid = prism_job.add_part("Prism", Arc::clone(&prism_mesh));
    let prism_id = prism_job.add_instance_centered_on_floor(prism_pid).expect("prism inst");
    let inv_sqrt2 = std::f32::consts::FRAC_1_SQRT_2;
    assert!(prism_job.align_instance_face_to_neg_z(prism_id, [inv_sqrt2, 0.0, inv_sqrt2]));
    prism_job.clamp_instance_above_floor(prism_id);
    prism_job.drop_instance_to_floor(prism_id);

    let prism_inst = prism_job.instances.iter().find(|i| i.id == prism_id).expect("prism");
    let p_wb = prism_inst.mesh_world_bounds(&prism_mesh);
    let p_dx = p_wb[1][0] - p_wb[0][0];
    let p_dy = p_wb[1][1] - p_wb[0][1];
    let p_dz = p_wb[1][2] - p_wb[0][2];
    let expected_hyp = 40.0 * std::f32::consts::SQRT_2;
    let expected_h = 20.0 * std::f32::consts::SQRT_2;

    assert!((p_dx - expected_hyp).abs() < 1e-2, "expected {expected_hyp}, got {p_dx}");
    assert!((p_dy - 20.0).abs() < 1e-2, "expected 20, got {p_dy}");
    assert!((p_dz - expected_h).abs() < 1e-2, "expected {expected_h}, got {p_dz}");
    assert!(prism_job.instance_min_z(prism_id).expect("min_z").abs() < 1e-3);
    assert!((prism_job.max_z_mm() - expected_h).abs() < 1e-2);
    // Hypotenuse vertices (indices 1, 2, 4, 5) should now rest on Z = 0.
    for vi in [1usize, 2, 4, 5] {
        let wp = transform_point(&prism_inst.transform, prism_mesh.positions[vi]);
        assert!(wp[2].abs() < 1e-3, "aligned face vertex not on floor: {wp:?}");
    }

    // 3) NoBuildZone::world_bounds must also return tight bounds when rotated.
    let mut nbz = NoBuildZone::new("TiltedZone", Arc::clone(&plate_mesh));
    let inst_euler = plate_inst.euler_deg();
    nbz.rotation_deg = inst_euler;
    let nbz_wb = nbz.world_bounds();
    assert!(((nbz_wb[1][2] - nbz_wb[0][2]) - 6.0).abs() < 1e-2);
}

#[test]
fn bed_metrics_only_counts_visible_on_bed_instances() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let mesh_a = unit_cube();
    let mesh_b = unit_cube();
    let pid_a = job.add_part("BoxA", Arc::clone(&mesh_a));
    let pid_b = job.add_part("BoxB", Arc::clone(&mesh_b));

    // Empty bed.
    let empty = job.bed_metrics();
    assert_eq!(empty.on_bed_count, 0);
    assert_eq!(empty.on_bed_unique, 0);
    assert_eq!(empty.outside_count, 0);
    assert_eq!(empty.hidden_count, 0);
    assert_eq!(empty.max_z_mm, 0.0);
    assert_eq!(empty.volume_mm3, 0.0);
    assert_eq!(empty.packing_density_pct, 0.0);

    // Two instances of A on bed (Z up to 10 and 20 mm).
    let on_bed_1 = job
        .add_instance(pid_a, transform_from_translation_euler_deg([40.0, 40.0, 0.0], [0.0; 3]))
        .expect("on_bed_1");
    let _on_bed_2 = job
        .add_instance(pid_a, transform_from_translation_euler_deg([80.0, 40.0, 10.0], [0.0; 3]))
        .expect("on_bed_2");

    // One taller-placed instance of B outside the bed (+X overflow) — must NOT affect vol/max_z/unique.
    let _outside_b = job
        .add_instance(pid_b, transform_from_translation_euler_deg([400.0, 40.0, 100.0], [0.0; 3]))
        .expect("outside_b");

    // One hidden instance of B on the bed — must be excluded from on_bed and outside.
    let hidden_b = job
        .add_instance(pid_b, transform_from_translation_euler_deg([120.0, 40.0, 50.0], [0.0; 3]))
        .expect("hidden_b");
    job.set_instance_hidden(hidden_b, true);

    let m = job.bed_metrics();
    assert_eq!(m.on_bed_count, 2);
    assert_eq!(m.on_bed_unique, 1);
    assert_eq!(m.outside_count, 1);
    assert_eq!(m.hidden_count, 1);
    assert!((m.max_z_mm - 20.0).abs() < 1e-3);
    let expected_vol = 2.0 * mesh_a.volume_mm3;
    assert!((m.volume_mm3 - expected_vol).abs() < 1e-3);
    let [wx, wy, _] = job.machine.size_mm();
    let expected_density = (expected_vol / (f64::from(wx) * f64::from(wy) * 20.0)) * 100.0;
    assert!((m.packing_density_pct - expected_density).abs() < 1e-4);

    // Moving on_bed_1 outside reduces on_bed_count to 1 and increments outside_count to 2.
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == on_bed_1) {
        inst.transform = transform_from_translation_euler_deg([-100.0, 40.0, 0.0], [0.0; 3]);
    }
    let m2 = job.bed_metrics();
    assert_eq!(m2.on_bed_count, 1);
    assert_eq!(m2.on_bed_unique, 1);
    assert_eq!(m2.outside_count, 2);
    assert_eq!(m2.hidden_count, 1);
}

#[test]
fn euler_deg_gimbal_lock_and_scale_preserves_quoting_and_grid_cap() {
    let tf = transform_from_translation_euler_deg([0.0; 3], [30.0, 90.0, 0.0]);
    let inst = PartInstance {
        id: InstanceId(1),
        part_id: PartId(1),
        transform: tf,
        constraint: RotationConstraint::Free,
        locked: false,
        hidden: false,
        transparent: false,
        color: None,
        group_id: None,
        quoting: None,
    };
    let [rx, ry, _rz] = inst.euler_deg();
    assert!((rx - 30.0).abs() < 1e-3, "expected rx ~30°, got {rx}");
    assert!((ry - 90.0).abs() < 1e-3, "expected ry ~90°, got {ry}");

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Box", unit_cube());
    if let Some(p) = job.parts.iter_mut().find(|p| p.id == pid) {
        p.quoting.amt_blast = true;
        p.default_constraint = RotationConstraint::ZOnly;
    }
    let iid = job.add_instance(pid, IDENTITY_TRANSFORM).unwrap();
    // Huge max_new_sets must not panic with capacity overflow.
    let duped = job
        .duplicate_instances_grid(&[iid], [2, 1, 1], [1.0; 3], Some(usize::MAX))
        .unwrap();
    assert_eq!(duped.len(), 1);
    // Scaling must preserve prototype quoting and default_constraint.
    let new_pid = job.scale_instance(iid, [1.5, 1.5, 1.5]).unwrap();
    let new_proto = job.part(new_pid).unwrap();
    assert!(new_proto.quoting.amt_blast);
    assert_eq!(new_proto.default_constraint, RotationConstraint::ZOnly);
}

#[test]
fn rename_part_trims_and_rejects_empty_or_unchanged() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Bracket", unit_cube());
    assert!(!job.rename_part(pid, "   "));
    assert!(!job.rename_part(pid, "Bracket"));
    assert!(!job.rename_part(PartId(999), "Ghost"));
    assert!(job.rename_part(pid, "  Housing Rev B  "));
    assert_eq!(job.part(pid).unwrap().name, "Housing Rev B");
}

fn shifted_scaled_cube(offset: [f32; 3], scale: [f32; 3]) -> Arc<TriMesh> {
    let positions: Vec<[f32; 3]> = unit_cube()
        .positions
        .iter()
        .map(|p| [p[0] * scale[0] + offset[0], p[1] * scale[1] + offset[1], p[2] * scale[2] + offset[2]])
        .collect();
    Arc::new(TriMesh::from_indexed(positions, unit_cube().indices.clone()).unwrap())
}

#[test]
fn replace_part_geometry_preserves_transforms_metadata_and_handles_scope() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Bracket_v1", unit_cube());
    if let Some(proto) = job.part_mut(pid) {
        proto.default_constraint = RotationConstraint::ZOnly;
        proto.quoting.amt_blast = true;
    }
    let gid = job.create_group("Batch A");
    let tf1 = transform_from_translation_euler_deg([40.0, 50.0, 10.0], [0.0, 0.0, 45.0]);
    let tf2 = transform_from_translation_euler_deg([90.0, 50.0, 10.0], [15.0, 30.0, 60.0]);
    let i1 = job.add_instance(pid, tf1).unwrap();
    let i2 = job.add_instance(pid, tf2).unwrap();
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == i1) {
        inst.locked = true;
        inst.transparent = true;
        inst.color = Some([12, 34, 56]);
        inst.group_id = Some(gid);
        inst.quoting = Some(PartQuotingParams {
            dye_dipping: true,
            dye_color: "Black".to_owned(),
            ..Default::default()
        });
    }

    // 1. Replace all instances in place with OriginToOrigin + new name.
    let v2 = shifted_scaled_cube([0.0, 0.0, 0.0], [1.2, 1.0, 1.0]);
    let res_all = job
        .replace_part_geometry(
            pid,
            Arc::clone(&v2),
            ReplacePartOptions {
                scope: ReplaceScope::AllInstances,
                alignment: ReplaceAlignment::OriginToOrigin,
                new_name: Some("Bracket_v2".to_owned()),
            },
        )
        .unwrap();
    assert!(!res_all.forked_prototype);
    assert_eq!(res_all.part_id, pid);
    assert_eq!(res_all.replaced_instance_ids.len(), 2);
    assert_eq!(job.part(pid).unwrap().name, "Bracket_v2");
    assert!(Arc::ptr_eq(&job.part(pid).unwrap().mesh, &v2));
    assert_eq!(job.part(pid).unwrap().default_constraint, RotationConstraint::ZOnly);
    assert!(job.part(pid).unwrap().quoting.amt_blast);
    let inst1 = job.instance(i1).unwrap();
    assert_eq!(inst1.transform, tf1);
    assert!(inst1.locked);
    assert!(inst1.transparent);
    assert_eq!(inst1.color, Some([12, 34, 56]));
    assert_eq!(inst1.group_id, Some(gid));
    assert!(inst1.quoting.as_ref().unwrap().dye_dipping);
    assert_eq!(job.instance(i2).unwrap().transform, tf2);

    // 2. Replace only one instance with BBoxCenter alignment: forks prototype, keeps world bbox center.
    let old_wb2 = job.instance(i2).unwrap().mesh_world_bounds(&v2);
    let old_center2 = [
        0.5 * (old_wb2[0][0] + old_wb2[1][0]),
        0.5 * (old_wb2[0][1] + old_wb2[1][1]),
        0.5 * (old_wb2[0][2] + old_wb2[1][2]),
    ];
    let v3_shifted = shifted_scaled_cube([25.0, -10.0, 5.0], [1.0, 1.0, 1.0]);
    let res_sub = job
        .replace_part_geometry(
            pid,
            Arc::clone(&v3_shifted),
            ReplacePartOptions {
                scope: ReplaceScope::Instances(vec![i2]),
                alignment: ReplaceAlignment::BBoxCenter,
                new_name: Some("Bracket_v3".to_owned()),
            },
        )
        .unwrap();
    assert!(res_sub.forked_prototype);
    assert_ne!(res_sub.part_id, pid);
    assert_eq!(res_sub.replaced_instance_ids, vec![i2]);
    assert_eq!(job.instance(i1).unwrap().part_id, pid);
    assert_eq!(job.part(pid).unwrap().name, "Bracket_v2");
    assert_eq!(job.part(res_sub.part_id).unwrap().name, "Bracket_v3");
    assert!(job.part(res_sub.part_id).unwrap().quoting.amt_blast);
    assert_eq!(job.part(res_sub.part_id).unwrap().default_constraint, RotationConstraint::ZOnly);
    let new_wb2 = job.instance(i2).unwrap().mesh_world_bounds(&v3_shifted);
    let new_center2 = [
        0.5 * (new_wb2[0][0] + new_wb2[1][0]),
        0.5 * (new_wb2[0][1] + new_wb2[1][1]),
        0.5 * (new_wb2[0][2] + new_wb2[1][2]),
    ];
    for k in 0..3 {
        assert!((new_center2[k] - old_center2[k]).abs() < 1e-3);
    }

    // 3. RelativeTransform composes accurately and flags below-floor / out-of-bounds.
    let v4_huge = shifted_scaled_cube([0.0, 0.0, -20.0], [50.0, 50.0, 1.0]);
    let rel = [
        [1.0, 0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
    ];
    let res_rel = job
        .replace_part_geometry(
            res_sub.part_id,
            v4_huge,
            ReplacePartOptions {
                scope: ReplaceScope::AllInstances,
                alignment: ReplaceAlignment::RelativeTransform(rel),
                new_name: None,
            },
        )
        .unwrap();
    assert!(!res_rel.forked_prototype);
    assert_eq!(res_rel.out_of_bounds_ids, vec![i2]);
    assert_eq!(res_rel.below_floor_ids, vec![i2]);
    assert_eq!(job.part(res_sub.part_id).unwrap().name, "Bracket_v3");
}
