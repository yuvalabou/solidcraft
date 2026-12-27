use std::sync::Arc;

use super::*;
use crate::collision;
use crate::model::{
    MachineProfile, NoBuildZone, PartInstance, transform_from_translation_euler_deg,
};

fn inst_ref(job: &BuildJob, id: InstanceId) -> Option<&PartInstance> {
    job.instances.iter().find(|i| i.id == id)
}

fn inst_mut(job: &mut BuildJob, id: InstanceId) -> Option<&mut PartInstance> {
    job.instances.iter_mut().find(|i| i.id == id)
}

fn box_mesh(min: [f32; 3], max: [f32; 3]) -> Arc<TriMesh> {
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
    Arc::new(TriMesh::from_indexed(positions, indices).expect("valid box"))
}

fn open_cup_mesh(outer: [f32; 3], wall: f32) -> Arc<TriMesh> {
    let [ox, oy, oz] = outer;
    let pos = vec![
        [0.0, 0.0, 0.0],
        [ox, 0.0, 0.0],
        [ox, oy, 0.0],
        [0.0, oy, 0.0],
        [0.0, 0.0, oz],
        [ox, 0.0, oz],
        [ox, oy, oz],
        [0.0, oy, oz],
        [wall, wall, wall],
        [ox - wall, wall, wall],
        [ox - wall, oy - wall, wall],
        [wall, oy - wall, wall],
        [wall, wall, oz],
        [ox - wall, wall, oz],
        [ox - wall, oy - wall, oz],
        [wall, oy - wall, oz],
    ];
    let idx = vec![
        [0, 2, 1],
        [0, 3, 2],
        [0, 1, 5],
        [0, 5, 4],
        [1, 2, 6],
        [1, 6, 5],
        [2, 3, 7],
        [2, 7, 6],
        [3, 0, 4],
        [3, 4, 7],
        [8, 9, 10],
        [8, 10, 11],
        [8, 13, 9],
        [8, 12, 13],
        [9, 14, 10],
        [9, 13, 14],
        [10, 15, 11],
        [10, 14, 15],
        [11, 12, 8],
        [11, 15, 12],
        [4, 5, 13],
        [4, 13, 12],
        [5, 6, 14],
        [5, 14, 13],
        [6, 7, 15],
        [6, 15, 14],
        [7, 4, 12],
        [7, 12, 15],
    ];
    Arc::new(TriMesh::from_indexed(pos, idx).expect("valid cup"))
}

#[test]
fn floating_parts_settle_downward_and_preserve_clearance() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 3.0;
    let b = box_mesh([0.0, 0.0, 0.0], [20.0, 20.0, 15.0]);
    let pid = job.add_part("Box", b);
    let id1 = job
        .add_instance(pid, transform_from_translation_euler_deg([40.0, 40.0, 20.0], [0.0, 0.0, 0.0]))
        .expect("i1");
    let id2 = job
        .add_instance(pid, transform_from_translation_euler_deg([40.0, 40.0, 55.0], [0.0, 0.0, 0.0]))
        .expect("i2");

    let cfg = GravitySettleConfig {
        min_distance_mm: 3.0,
        wall_margin_mm: 2.0,
        min_z_mm: 2.0,
        ..GravitySettleConfig::default()
    };
    let res = gravity_settle(&mut job, &cfg, None, None).expect("settle");
    assert!(res.z_reduction_mm > 15.0, "expected large Z drop: {res:?}");
    assert!(inst_ref(&job, id1).expect("i1").transform[2][3] < 4.0);
    assert!(inst_ref(&job, id2).expect("i2").transform[2][3] >= 17.5);
    let col = collision::detect_collisions(&job, None, 3.0);
    assert!(col.pairs.is_empty(), "must preserve >= 3mm clearance: {:?}", col.pairs);
}

#[test]
fn vhacd_allows_small_part_to_drop_into_open_cup_cavity() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.0;
    let cup_pid = job.add_part("Cup", open_cup_mesh([50.0, 50.0, 35.0], 5.0));
    let peg_pid = job.add_part("Peg", box_mesh([0.0, 0.0, 0.0], [16.0, 16.0, 14.0]));
    let cup_id = job
        .add_instance(cup_pid, transform_from_translation_euler_deg([25.0, 25.0, 0.0], [0.0, 0.0, 0.0]))
        .expect("cup");
    // Lock the cup so only the peg drops into its hollow cavity.
    inst_mut(&mut job, cup_id).expect("cup").locked = true;
    let peg_id = job
        .add_instance(peg_pid, transform_from_translation_euler_deg([42.0, 42.0, 50.0], [0.0, 0.0, 0.0]))
        .expect("peg");

    let cfg = GravitySettleConfig {
        min_distance_mm: 2.0,
        wall_margin_mm: 2.0,
        min_z_mm: 0.0,
        max_steps: 240,
        ..GravitySettleConfig::default()
    };
    let res = gravity_settle(&mut job, &cfg, None, None).expect("settle");
    let peg_z = inst_ref(&job, peg_id).expect("peg").transform[2][3];
    // Cup top rim is Z = 35mm, floor inside is Z = 5mm + 2mm clearance = 7mm; peg must drop well below Z = 35mm.
    assert!(
        peg_z < 20.0,
        "peg should fall inside open cup cavity, got z={peg_z}, res={res:?}"
    );
    let col = collision::detect_collisions(&job, None, 2.0);
    assert!(col.pairs.is_empty(), "peg in cavity must keep 2mm clearance: {:?}", col.pairs);
}

#[test]
fn micro_rotation_tilt_cap_clamps_within_max_tilt_deg() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 1.5;
    let tall = box_mesh([-5.0, -5.0, 0.0], [5.0, 5.0, 30.0]);
    let pid = job.add_part("Tall", tall);
    let id = job
        .add_instance(pid, transform_from_translation_euler_deg([40.0, 40.0, 20.0], [0.0, 0.0, 0.0]))
        .expect("tall");
    // Nudge off-balance on top of another box edge so torque tries to tip it over.
    let step_pid = job.add_part("Step", box_mesh([0.0, 0.0, 0.0], [30.0, 30.0, 12.0]));
    let base_id = job
        .add_instance(
            step_pid,
            transform_from_translation_euler_deg([13.0, 25.0, 0.0], [0.0, 0.0, 0.0]),
        )
        .expect("step");
    inst_mut(&mut job, base_id).expect("step").locked = true;
    inst_mut(&mut job, id).expect("tall").constraint = RotationConstraint::Free;

    let max_tilt = 8.0_f32;
    let cfg = GravitySettleConfig {
        min_distance_mm: 1.5,
        allow_micro_rotations: true,
        max_tilt_deg: max_tilt,
        max_steps: 180,
        ..GravitySettleConfig::default()
    };
    let _ = gravity_settle(&mut job, &cfg, None, None).expect("settle");
    let q_after = mat3_to_quat(rotation_from_transform(&inst_ref(&job, id).expect("tall").transform));
    let angle_deg = Quat::IDENTITY.angle_between(q_after).to_degrees();
    assert!(
        angle_deg <= max_tilt + 0.5,
        "tilt {angle_deg} deg exceeded cap {max_tilt} deg"
    );
}

#[test]
fn cap_z_only_locks_xy_tilt_even_with_micro_rotations_enabled() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 1.5;
    let tall = box_mesh([-5.0, -5.0, 0.0], [5.0, 5.0, 30.0]);
    let pid = job.add_part("Tall", tall);
    let id = job
        .add_instance(pid, transform_from_translation_euler_deg([40.0, 40.0, 20.0], [0.0, 0.0, 0.0]))
        .expect("tall");
    // Place off-balance over a locked step edge so gravity tries to tip it in X/Y.
    let step_pid = job.add_part("Step", box_mesh([0.0, 0.0, 0.0], [30.0, 30.0, 12.0]));
    let base_id = job
        .add_instance(
            step_pid,
            transform_from_translation_euler_deg([13.0, 25.0, 0.0], [0.0, 0.0, 0.0]),
        )
        .expect("step");
    inst_mut(&mut job, base_id).expect("step").locked = true;
    inst_mut(&mut job, id).expect("tall").constraint = RotationConstraint::Free;

    let max_tilt = 8.0_f32;
    let cfg = GravitySettleConfig {
        min_distance_mm: 1.5,
        allow_micro_rotations: true,
        max_tilt_deg: max_tilt,
        max_steps: 180,
        ..GravitySettleConfig::default()
    };
    let _ = gravity_settle_with_orientation_freedom(
        &mut job,
        &cfg,
        OrientationFreedom::CapZOnly,
        None,
        None,
        None,
        None,
        None,
    )
    .expect("settle");

    let rot = rotation_from_transform(&inst_ref(&job, id).expect("tall").transform);
    assert!(
        (rot[2][2] - 1.0).abs() < 1e-4,
        "CapZOnly must keep local Z upright (no X/Y tilt), got {rot:?}"
    );
    let q_after = mat3_to_quat(rot);
    let yaw_deg = Quat::IDENTITY.angle_between(q_after).to_degrees();
    assert!(
        yaw_deg <= max_tilt + 0.5,
        "Z micro-yaw {yaw_deg} deg exceeded cap {max_tilt} deg"
    );
}

#[test]
fn fixed_and_no_build_zone_obstacles_are_respected() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.0;
    let nbz_mesh = box_mesh([25.0, 25.0, 0.0], [65.0, 65.0, 20.0]);
    let mut nbz = NoBuildZone::new("Zone", nbz_mesh);
    nbz.clearance_mm = 3.0;
    job.no_build_zone = Some(nbz);

    let part_pid = job.add_part("Part", box_mesh([0.0, 0.0, 0.0], [16.0, 16.0, 16.0]));
    let free_id = job
        .add_instance(part_pid, transform_from_translation_euler_deg([37.0, 37.0, 45.0], [0.0, 0.0, 0.0]))
        .expect("free");
    let fixed_id = job
        .add_instance(part_pid, transform_from_translation_euler_deg([80.0, 80.0, 25.0], [0.0, 0.0, 0.0]))
        .expect("fixed");
    inst_mut(&mut job, fixed_id).expect("fixed").locked = true;

    let cfg = GravitySettleConfig {
        min_distance_mm: 2.0,
        avoid_no_build_zone: true,
        ..GravitySettleConfig::default()
    };
    let _ = gravity_settle(&mut job, &cfg, None, None).expect("settle");
    assert_eq!(
        inst_ref(&job, fixed_id).expect("fixed").transform[2][3],
        25.0,
        "locked part must not move"
    );
    let free_z = inst_ref(&job, free_id).expect("free").transform[2][3];
    assert!(
        free_z >= 22.5,
        "free part must rest above NoBuildZone + clearance (expected >= 22.5, got {free_z})"
    );
}

#[test]
fn cancel_and_stop_and_apply_behave_cleanly() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Box", box_mesh([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]));
    let _ = job
        .add_instance(pid, transform_from_translation_euler_deg([40.0, 40.0, 60.0], [0.0, 0.0, 0.0]))
        .expect("b");

    let stop = AtomicBool::new(true);
    let res_stop = gravity_settle_with_callbacks(
        &mut job,
        &GravitySettleConfig::default(),
        None,
        None,
        None,
        Some(&stop),
        None,
    )
    .expect("stop_and_apply returns Ok");
    assert!(res_stop.stopped_early);
    assert_eq!(res_stop.steps_run, 0);

    let cancel = AtomicBool::new(true);
    let res_cancel = gravity_settle_with_callbacks(
        &mut job,
        &GravitySettleConfig::default(),
        None,
        None,
        Some(&cancel),
        None,
        None,
    );
    assert!(res_cancel.is_err());
}

#[test]
fn multi_instance_stack_is_deterministic_and_clearance_safe() {
    let make_job = || {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        job.clearance_mm = 2.5;
        let cup_pid = job.add_part("Cup", open_cup_mesh([45.0, 45.0, 22.0], 5.0));
        let box_pid = job.add_part("Box", box_mesh([0.0, 0.0, 0.0], [18.0, 18.0, 12.0]));

        let _ = job
            .add_instance(cup_pid, transform_from_translation_euler_deg([30.0, 30.0, 10.0], [0.0, 0.0, 0.0]))
            .expect("cup");
        for z in [40.0, 62.0, 84.0, 106.0] {
            let _ = job
                .add_instance(box_pid, transform_from_translation_euler_deg([43.0, 43.0, z], [0.0, 0.0, 0.0]))
                .expect("box");
        }
        job
    };

    let cfg = GravitySettleConfig {
        min_distance_mm: 2.5,
        wall_margin_mm: 2.0,
        min_z_mm: 1.0,
        max_steps: 240,
        ..GravitySettleConfig::default()
    };

    let mut job_a = make_job();
    let mut job_b = make_job();
    let res_a = gravity_settle(&mut job_a, &cfg, None, None).expect("settle a");
    let res_b = gravity_settle(&mut job_b, &cfg, None, None).expect("settle b");

    assert_eq!(res_a.settled_count, res_b.settled_count);
    assert_eq!(res_a.moved_count, res_b.moved_count);
    assert_eq!(res_a.rolled_back_count, res_b.rolled_back_count);
    assert_eq!(res_a.steps_run, res_b.steps_run);
    assert!((res_a.max_z_after_mm - res_b.max_z_after_mm).abs() <= 1e-5);
    assert!(res_a.z_reduction_mm > 15.0, "expected Z compaction: {res_a:?}");

    for (ia, ib) in job_a.instances.iter().zip(job_b.instances.iter()) {
        for r in 0..3 {
            for c in 0..4 {
                assert!(
                    (ia.transform[r][c] - ib.transform[r][c]).abs() <= 1e-5,
                    "non-deterministic transform at ({r},{c}): {} vs {}",
                    ia.transform[r][c],
                    ib.transform[r][c]
                );
            }
        }
    }

    let col = collision::detect_collisions(&job_a, None, 2.5);
    assert!(
        col.pairs.is_empty(),
        "multi-instance stack violated 2.5mm clearance: {:?}",
        col.pairs
    );
}

#[test]
fn vhacd_handles_degenerate_and_sliver_meshes_without_panicking() {
    // Near-coplanar multi-triangle sheet with >12 triangles (enters V-HACD path) and tiny Z wobble.
    let mut positions = Vec::new();
    let mut indices = Vec::new();
    let n = 12_u32;
    for i in 0..n {
        let angle = (i as f32) * std::f32::consts::TAU / (n as f32);
        let r = 20.0;
        let z_top = 0.02 + if i % 2 == 0 { 1e-4 } else { -1e-4 };
        positions.push([r * angle.cos(), r * angle.sin(), 0.0]);
        positions.push([r * angle.cos(), r * angle.sin(), z_top]);
    }
    for i in 0..n {
        let j = (i + 1) % n;
        let b0 = i * 2;
        let t0 = b0 + 1;
        let b1 = j * 2;
        let t1 = b1 + 1;
        indices.push([b0, b1, t1]);
        indices.push([b0, t1, t0]);
    }
    let mesh = Arc::new(TriMesh::from_indexed(positions, indices).expect("sliver mesh"));
    let shape = build_vhacd_shape(&mesh, Quat::IDENTITY, [PHYS_SCALE; 3], 32, 16);
    assert!(shape.compute_local_aabb().extents().max_element() > 0.0);

    // Ensure gravity_settle completes without panicking on the same mesh.
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Sliver", mesh);
    let _ = job
        .add_instance(pid, transform_from_translation_euler_deg([40.0, 40.0, 20.0], [0.0, 0.0, 0.0]))
        .expect("sliver instance");
    let cfg = GravitySettleConfig {
        min_distance_mm: 2.0,
        wall_margin_mm: 2.0,
        min_z_mm: 1.0,
        max_steps: 20,
        ..GravitySettleConfig::default()
    };
    let res = gravity_settle(&mut job, &cfg, None, None).expect("settle sliver");
    assert!(res.max_z_after_mm.is_finite());
}
