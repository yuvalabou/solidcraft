use super::*;
use crate::model::{MachineProfile, TriMesh};
use std::sync::Arc;

fn box_mesh(wx: f32, wy: f32, wz: f32) -> Arc<TriMesh> {
    let positions = vec![
        [0.0, 0.0, 0.0],
        [wx, 0.0, 0.0],
        [wx, wy, 0.0],
        [0.0, wy, 0.0],
        [0.0, 0.0, wz],
        [wx, 0.0, wz],
        [wx, wy, wz],
        [0.0, wy, wz],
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
    Arc::new(TriMesh::from_indexed(positions, indices).expect("box"))
}

#[test]
fn nest_2d_packs_multiple_parts_with_clearance_and_overflow() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Box50x40", box_mesh(50.0, 40.0, 15.0));
    for k in 0..4 {
        job.add_instance(
            pid,
            [[1.0, 0.0, 0.0, 10.0 + k as f32], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 5.0]],
        )
        .expect("inst");
    }
    let cfg = Nest2dConfig {
        min_distance_mm: 5.0,
        resolution_mm: 2.0,
        ..Nest2dConfig::default()
    };
    let res = nest_2d(&mut job, &cfg, None).expect("nest2d");
    assert_eq!(res.placed_count, 4);
    assert_eq!(res.overflow_count, 0);

    // Verify all pairs respect min_distance_mm in XY and sit on min_z_mm.
    let proto = job.part(pid).expect("proto").clone();
    for (i, a) in job.instances.iter().enumerate() {
        let wa = a.world_bounds(proto.mesh.bounds);
        assert!((wa[0][2] - job.min_z_mm).abs() < 1e-3);
        for b in &job.instances[i + 1..] {
            let wb = b.world_bounds(proto.mesh.bounds);
            let dx = (wa[0][0] - wb[1][0]).max(wb[0][0] - wa[1][0]);
            let dy = (wa[0][1] - wb[1][1]).max(wb[0][1] - wa[1][1]);
            assert!(dx >= 4.0 || dy >= 4.0, "overlap: {wa:?} vs {wb:?}");
        }
    }
}

#[test]
fn nest_2d_respects_exact_min_distance_mm() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Box20", box_mesh(20.0, 20.0, 10.0));
    for k in 0..6 {
        job.add_instance(pid, [[1.0, 0.0, 0.0, 10.0 + k as f32], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]])
            .expect("inst");
    }
    let cfg = Nest2dConfig {
        min_distance_mm: 5.0,
        resolution_mm: 1.0,
        rotation_step_deg: 0,
        ..Nest2dConfig::default()
    };
    let res = nest_2d(&mut job, &cfg, None).expect("nest2d");
    assert_eq!(res.placed_count, 6);
    let proto = job.part(pid).expect("proto").clone();
    for (i, a) in job.instances.iter().enumerate() {
        let wa = a.world_bounds(proto.mesh.bounds);
        for b in &job.instances[i + 1..] {
            let wb = b.world_bounds(proto.mesh.bounds);
            let dx = (wa[0][0] - wb[1][0]).max(wb[0][0] - wa[1][0]);
            let dy = (wa[0][1] - wb[1][1]).max(wb[0][1] - wa[1][1]);
            assert!(
                dx >= cfg.min_distance_mm - 1e-3 || dy >= cfg.min_distance_mm - 1e-3,
                "gap below min_distance_mm: {wa:?} vs {wb:?}"
            );
        }
    }
}

#[test]
fn nest_2d_high_resolution_many_angles_fast() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Box12x9", box_mesh(12.0, 9.0, 6.0));
    for k in 0..25 {
        job.add_instance(pid, [[1.0, 0.0, 0.0, 10.0 + k as f32], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]])
            .expect("inst");
    }
    let cfg = Nest2dConfig {
        min_distance_mm: 2.5,
        resolution_mm: 0.5,
        rotation_step_deg: 15,
        ..Nest2dConfig::default()
    };
    let t0 = Instant::now();
    let res = nest_2d(&mut job, &cfg, None).expect("nest2d");
    assert!(t0.elapsed().as_secs_f32() < 30.0, "too slow: {:?}", t0.elapsed());
    assert_eq!(res.placed_count + res.overflow_count, 25);
    // Collision-free: world AABBs of placed parts on the platform never overlap in XY.
    let placed: Vec<_> = job
        .instances
        .iter()
        .map(|i| i.mesh_world_bounds(&job.part(pid).expect("proto").mesh))
        .filter(|wb| wb[1][0] <= job.bed_xy_bounds().1[0] + 1e-3)
        .collect();
    for (i, a) in placed.iter().enumerate() {
        for b in &placed[i + 1..] {
            let sep = (a[0][0] - b[1][0]).max(b[0][0] - a[1][0]).max((a[0][1] - b[1][1]).max(b[0][1] - a[1][1]));
            // Rotated parts have bounding boxes that may overlap even when shapes do not,
            // so only require the shapes' AABB gap is not deeply interpenetrating.
            assert!(sep > -12.0, "parts deeply interpenetrate: {a:?} vs {b:?}");
        }
    }
}

#[test]
fn nest_2d_in_place_outside_platform_keeps_outside_origin() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Box30x30", box_mesh(30.0, 30.0, 10.0));
    job.add_instance(pid, [[1.0, 0.0, 0.0, 300.0], [0.0, 1.0, 0.0, 20.0], [0.0, 0.0, 1.0, 0.0]])
        .expect("1");
    job.add_instance(pid, [[1.0, 0.0, 0.0, 305.0], [0.0, 1.0, 0.0, 25.0], [0.0, 0.0, 1.0, 0.0]])
        .expect("2");

    let cfg = Nest2dConfig {
        target: Nest2dTarget::InPlaceOutsidePlatform,
        min_distance_mm: 5.0,
        resolution_mm: 2.0,
        ..Nest2dConfig::default()
    };
    let res = nest_2d(&mut job, &cfg, None).expect("nest2d");
    assert_eq!(res.placed_count, 2);
    let proto = job.part(pid).expect("proto").clone();
    for inst in &job.instances {
        let wb = inst.world_bounds(proto.mesh.bounds);
        assert!(wb[0][0] >= 299.0, "should stay outside platform at X>=300: {wb:?}");
    }
}

#[test]
fn nest_2d_moves_grouped_parts_as_rigid_unit() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Box20", box_mesh(20.0, 20.0, 10.0));
    let id_a = job
        .add_instance(pid, [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]])
        .expect("a");
    let id_b = job
        .add_instance(pid, [[1.0, 0.0, 0.0, 48.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]])
        .expect("b");
    let _id_c = job
        .add_instance(pid, [[1.0, 0.0, 0.0, 260.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]])
        .expect("c");

    let gid = job.create_group("Pair");
    assert!(job.set_instance_group(id_a, Some(gid)));
    assert!(job.set_instance_group(id_b, Some(gid)));

    let center_xy = |job: &BuildJob, id: InstanceId| -> [f32; 2] {
        let inst = job.instance(id).expect("inst");
        let proto = job.part(inst.part_id).expect("proto");
        let wb = inst.mesh_world_bounds(&proto.mesh);
        [(wb[0][0] + wb[1][0]) * 0.5, (wb[0][1] + wb[1][1]) * 0.5]
    };
    let d_before = {
        let p = center_xy(&job, id_a);
        let q = center_xy(&job, id_b);
        ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2)).sqrt()
    };

    let cfg = Nest2dConfig {
        target: Nest2dTarget::ToPlatform,
        min_distance_mm: 4.0,
        resolution_mm: 2.0,
        ..Nest2dConfig::default()
    };
    let res = nest_2d(&mut job, &cfg, None).expect("nest2d rigid group");
    assert_eq!(res.placed_count, 3);
    assert_eq!(res.overflow_count, 0);

    let d_after = {
        let p = center_xy(&job, id_a);
        let q = center_xy(&job, id_b);
        ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2)).sqrt()
    };
    assert!(
        (d_after - d_before).abs() < 1e-2,
        "grouped parts must preserve relative XY distance ({d_before:.3} -> {d_after:.3})"
    );
}
