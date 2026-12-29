use super::*;
use crate::model::{IDENTITY_TRANSFORM, MachineProfile};
use std::sync::Arc;

fn cube_mesh(side: f32) -> Arc<TriMesh> {
    let positions = vec![
        [0.0, 0.0, 0.0],
        [side, 0.0, 0.0],
        [side, side, 0.0],
        [0.0, side, 0.0],
        [0.0, 0.0, side],
        [side, 0.0, side],
        [side, side, side],
        [0.0, side, side],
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
    Arc::new(TriMesh::from_indexed(positions, indices).expect("cube"))
}

#[test]
fn collision_detects_overlap_and_emits_voxels() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Cube20", cube_mesh(20.0));
    let a = job.add_instance(pid, IDENTITY_TRANSFORM).expect("a");
    let b = job
        .add_instance(pid, [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]])
        .expect("b");

    let rep = detect_collisions(&job, None, 2.5);
    assert_eq!(rep.pairs.len(), 1);
    assert!(rep.pairs[0].is_hard_intersection);
    assert!(rep.colliding_ids.contains(&a));
    assert!(rep.colliding_ids.contains(&b));
    assert!(!rep.overlap_voxels.is_empty(), "expected 3D overlap voxels");
}

fn translated(x: f32, y: f32, z: f32) -> Transform3x4 {
    [[1.0, 0.0, 0.0, x], [0.0, 1.0, 0.0, y], [0.0, 0.0, 1.0, z]]
}

#[test]
fn incremental_cache_only_retests_moved_part_and_preserves_static_pairs() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Cube20", cube_mesh(20.0));
    let a = job.add_instance(pid, translated(0.0, 0.0, 0.0)).expect("a");
    let b = job.add_instance(pid, translated(10.0, 0.0, 0.0)).expect("b");
    let c = job.add_instance(pid, translated(100.0, 0.0, 0.0)).expect("c");
    let d = job.add_instance(pid, translated(150.0, 0.0, 0.0)).expect("d");

    let mut cache = CollisionCache::new();
    assert_eq!(cache.diff(&job, 3.0), CollisionDiff::FullRebuild);
    let rep0 = cache.sync(&job, 3.0);
    assert_eq!(cache.last_tested_pairs(), 6);
    assert_eq!(rep0.pairs.len(), 1);
    assert_eq!(rep0.pairs[0].a, a);
    assert_eq!(rep0.pairs[0].b, b);
    let static_voxels = rep0.overlap_voxels.clone();
    assert!(!static_voxels.is_empty());

    // No-op sync does zero work.
    assert_eq!(cache.diff(&job, 3.0), CollisionDiff::NoChange);
    let rep_noop = cache.sync(&job, 3.0);
    assert_eq!(cache.last_tested_pairs(), 0);
    assert_eq!(rep_noop, rep0);

    // Move only `c` so it overlaps `d`: only 3 pairs (c vs a, b, d) should be tested.
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == c) {
        inst.set_translation([140.0, 0.0, 0.0]);
    }
    assert_eq!(
        cache.diff(&job, 3.0),
        CollisionDiff::Incremental {
            dirty_ids: HashSet::from([c]),
            removed_ids: HashSet::new(),
        }
    );
    let rep1 = cache.sync(&job, 3.0);
    assert_eq!(cache.last_tested_pairs(), 3);
    assert_eq!(rep1.pairs.len(), 2);
    assert!(rep1.colliding_ids.contains(&a));
    assert!(rep1.colliding_ids.contains(&b));
    assert!(rep1.colliding_ids.contains(&c));
    assert!(rep1.colliding_ids.contains(&d));
    // Untouched static pair's overlap geometry is preserved (downsampled only if total > cap).
    assert!(static_voxels.iter().any(|v| rep1.overlap_voxels.contains(v)));
    assert!(rep0.overlap_quads.iter().any(|q| rep1.overlap_quads.contains(q)));

    // Move `c` back into free space: zero AABB candidate pairs, resolves (c, d) while keeping (a, b).
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == c) {
        inst.set_translation([100.0, 0.0, 0.0]);
    }
    assert_eq!(cache.count_candidate_pairs(&job, &HashSet::from([c])), 0);
    let rep2 = cache.sync(&job, 3.0);
    assert_eq!(rep2.pairs.len(), 1);
    assert_eq!(rep2.pairs[0].a, a);
    assert_eq!(rep2.pairs[0].b, b);
    assert_eq!(rep2.overlap_voxels, static_voxels);
    assert_eq!(rep2.overlap_quads, rep0.overlap_quads);
    assert_eq!(rep2.intersection_segments, rep0.intersection_segments);

    // Hiding `b` is a removal-only update testing 0 pairs and clearing (a, b).
    assert!(job.set_instance_hidden(b, true));
    assert_eq!(
        cache.diff(&job, 3.0),
        CollisionDiff::RemovalsOnly {
            removed_ids: HashSet::from([b]),
        }
    );
    let rep3 = cache.sync(&job, 3.0);
    assert_eq!(cache.last_tested_pairs(), 0);
    assert!(rep3.pairs.is_empty());
    assert!(rep3.overlap_voxels.is_empty());

    // Changing clearance triggers FullRebuild.
    job.clearance_mm = 4.0;
    assert_eq!(cache.diff(&job, 3.0), CollisionDiff::FullRebuild);
}

#[test]
fn incremental_cache_detects_and_clears_clearance_violation() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.5;
    let pid = job.add_part("Cube20", cube_mesh(20.0));
    let a = job.add_instance(pid, translated(0.0, 0.0, 0.0)).expect("a");
    let b = job.add_instance(pid, translated(22.0, 0.0, 0.0)).expect("b");

    let direct = detect_collisions(&job, None, 1.0);
    assert_eq!(direct.pairs.len(), 1);
    assert!(!direct.pairs[0].is_hard_intersection);
    assert!(!direct.overlap_voxels.is_empty());

    let mut cache = CollisionCache::new();
    let cached = cache.sync(&job, 1.0);
    assert_eq!(cached.pairs, direct.pairs);
    assert_eq!(cached.colliding_ids, HashSet::from([a, b]));
    assert!(!cached.overlap_voxels.is_empty());

    // Move `b` past clearance (gap = 5.0 mm > 2.5 mm) -> clears.
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == b) {
        inst.set_translation([25.0, 0.0, 0.0]);
    }
    let cleared = cache.sync(&job, 1.0);
    assert!(cleared.pairs.is_empty());
    assert!(cleared.colliding_ids.is_empty());
    assert!(cleared.overlap_voxels.is_empty());
}

#[test]
fn collision_extracts_exact_boundary_quads_intersection_seams_and_contacts() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.5;
    let pid = job.add_part("Cube20", cube_mesh(20.0));
    let _a = job.add_instance(pid, translated(0.0, 0.0, 0.0)).expect("a");
    let b = job.add_instance(pid, translated(10.0, 0.0, 0.0)).expect("b");

    let hard_rep = detect_collisions(&job, None, 3.0);
    assert!(!hard_rep.overlap_quads.is_empty());
    assert!(hard_rep.overlap_quads.iter().all(|q| q.is_hard));
    assert!(!hard_rep.intersection_segments.is_empty());
    for &(p0, p1) in &hard_rep.intersection_segments {
        for p in [p0, p1] {
            let on_x_face = (p[0] - 10.0).abs() <= 1e-3 || (p[0] - 20.0).abs() <= 1e-3;
            let on_yz_face = p[1].abs() <= 1e-3
                || (p[1] - 20.0).abs() <= 1e-3
                || p[2].abs() <= 1e-3
                || (p[2] - 20.0).abs() <= 1e-3;
            assert!(
                on_x_face || on_yz_face,
                "seam point {p:?} should lie on cube intersection boundary"
            );
            assert!(
                p[0] >= 10.0 - 1e-3 && p[0] <= 20.0 + 1e-3,
                "seam point x out of overlap: {p:?}"
            );
            assert!(p[1] >= -1e-3 && p[1] <= 20.0 + 1e-3, "seam point y out of range: {p:?}");
            assert!(p[2] >= -1e-3 && p[2] <= 20.0 + 1e-3, "seam point z out of range: {p:?}");
        }
    }

    // Move `b` to x = 22.0 (2.0 mm air gap < 2.5 mm clearance) -> clearance violation with contact.
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == b) {
        inst.set_translation([22.0, 0.0, 0.0]);
    }
    let clear_rep = detect_collisions(&job, None, 1.0);
    assert!(!clear_rep.overlap_quads.is_empty());
    assert!(clear_rep.overlap_quads.iter().all(|q| !q.is_hard));
    assert_eq!(clear_rep.contacts.len(), 1);
    let c = clear_rep.contacts[0];
    assert!(!c.is_hard);
    let dx = c.point_b[0] - c.point_a[0];
    let dy = c.point_b[1] - c.point_a[1];
    let dz = c.point_b[2] - c.point_a[2];
    let dist = (dx * dx + dy * dy + dz * dz).sqrt();
    assert!((dist - 2.0).abs() < 1e-3, "expected 2.0 mm contact gap, got {dist}");
}

#[test]
fn coarse_pitch_does_not_flag_valid_clearance_on_45_deg_rotated_parts() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.5;
    let pid = job.add_part("Cube20", cube_mesh(20.0));
    let c = std::f32::consts::FRAC_1_SQRT_2;
    let tf_a = [[c, -c, 0.0, 0.0], [c, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]];
    let tf_b_ok = [
        [c, -c, 0.0, 23.0 * c],
        [c, c, 0.0, 23.0 * c],
        [0.0, 0.0, 1.0, 0.0],
    ];
    let _a = job.add_instance(pid, tf_a).expect("a");
    let b = job.add_instance(pid, tf_b_ok).expect("b");

    let ok_rep = detect_collisions(&job, None, 3.0);
    assert!(
        ok_rep.pairs.is_empty(),
        "3.0 mm gap with 2.5 mm clearance must not report false collision at 3.0 mm pitch: {:?}",
        ok_rep.pairs
    );

    // Move `b` to a 2.0 mm gap (< 2.5 mm clearance): must report 1 non-hard clearance violation.
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == b) {
        inst.set_translation([22.0 * c, 22.0 * c, 0.0]);
    }
    let bad_rep = detect_collisions(&job, None, 3.0);
    assert_eq!(bad_rep.pairs.len(), 1);
    assert!(!bad_rep.pairs[0].is_hard_intersection);
}

#[test]
fn large_overlapping_aabbs_do_not_false_collide_when_clear() {
    // Two 45-deg rotated 100 mm cubes create a large overlapping AABB (~71x71x102 mm)
    // that triggers step_mul > 1 (step >= 6 mm).
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.5;
    let pid = job.add_part("Cube100", cube_mesh(100.0));
    let c = std::f32::consts::FRAC_1_SQRT_2;
    let tf_a = [[c, -c, 0.0, 0.0], [c, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]];
    let tf_b_ok = [
        [c, -c, 0.0, 102.8 * c],
        [c, c, 0.0, 102.8 * c],
        [0.0, 0.0, 1.0, 0.0],
    ];
    let _a = job.add_instance(pid, tf_a).expect("a");
    let b = job.add_instance(pid, tf_b_ok).expect("b");

    let ok_rep = detect_collisions(&job, None, 3.0);
    assert!(
        ok_rep.pairs.is_empty(),
        "2.8 mm gap with 2.5 mm clearance must not collide even with upscaled step: {:?}",
        ok_rep.pairs
    );

    // 2.0 mm gap -> 1 non-hard clearance violation.
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == b) {
        inst.set_translation([102.0 * c, 102.0 * c, 0.0]);
    }
    let clear_rep = detect_collisions(&job, None, 3.0);
    assert_eq!(clear_rep.pairs.len(), 1);
    assert!(!clear_rep.pairs[0].is_hard_intersection);

    // Hard overlap -> 1 hard intersection.
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == b) {
        inst.set_translation([95.0 * c, 95.0 * c, 0.0]);
    }
    let hard_rep = detect_collisions(&job, None, 3.0);
    assert_eq!(hard_rep.pairs.len(), 1);
    assert!(hard_rep.pairs[0].is_hard_intersection);
}

#[test]
fn open_non_manifold_mesh_does_not_flood_empty_gap() {
    // Two parallel open walls at x = 0 and x = 30 (no end caps).
    let positions = vec![
        [0.0, 0.0, 0.0],
        [0.0, 40.0, 0.0],
        [0.0, 40.0, 40.0],
        [0.0, 0.0, 40.0],
        [30.0, 0.0, 0.0],
        [30.0, 40.0, 0.0],
        [30.0, 40.0, 40.0],
        [30.0, 0.0, 40.0],
    ];
    let indices = vec![[0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6]];
    let open_walls = Arc::new(TriMesh::from_indexed(positions, indices).expect("open walls"));

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.5;
    let pid_walls = job.add_part("Walls", open_walls);
    let pid_cube = job.add_part("Cube10", cube_mesh(10.0));
    let _w = job.add_instance(pid_walls, translated(0.0, 0.0, 0.0)).expect("walls");
    // Place closed 10 mm cube cleanly in the empty space x in [10, 20].
    let _c = job.add_instance(pid_cube, translated(10.0, 15.0, 15.0)).expect("cube");

    let rep = detect_collisions(&job, None, 3.0);
    assert!(
        rep.pairs.is_empty(),
        "cube inside open-mesh empty gap must not trigger parity flood collision: {:?}",
        rep.pairs
    );
}

#[test]
fn complete_containment_is_detected_as_hard_intersection() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.5;
    let outer = job.add_part("Outer20", cube_mesh(20.0));
    let inner = job.add_part("Inner2", cube_mesh(2.0));
    let _a = job.add_instance(outer, translated(0.0, 0.0, 0.0)).expect("outer");
    let _b = job.add_instance(inner, translated(4.0, 4.0, 4.0)).expect("inner");

    let rep = detect_collisions(&job, None, 3.0);
    assert_eq!(rep.pairs.len(), 1);
    assert!(rep.pairs[0].is_hard_intersection);
}

#[test]
fn deterministic_parallel_multi_part_collision_results() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.0;
    let pid_a = job.add_part("Cube12", cube_mesh(12.0));
    let pid_b = job.add_part("Cube8", cube_mesh(8.0));

    // 32 instances across multiple parts with overlaps, clearance violations, and clear gaps.
    for i in 0..32_u32 {
        let pid = if i % 2 == 0 { pid_a } else { pid_b };
        let x = (i % 8) as f32 * 13.0 + if i % 5 == 0 { -4.0 } else { 0.0 };
        let y = (i / 8) as f32 * 13.5;
        let z = ((i * 3) % 4) as f32 * 0.5;
        job.add_instance(pid, translated(x, y, z)).expect("inst");
    }

    let baseline = detect_collisions(&job, None, 2.5);
    assert!(!baseline.pairs.is_empty());
    assert!(
        baseline
            .pairs
            .windows(2)
            .all(|w| (w[0].a.0, w[0].b.0) < (w[1].a.0, w[1].b.0)),
        "pairs must be strictly sorted by (a.0, b.0)"
    );

    for _ in 0..5 {
        let run = detect_collisions(&job, None, 2.5);
        assert_eq!(run, baseline);
    }
}

#[test]
fn exact_clearance_boundary_just_inside_vs_just_outside() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.5;
    let pid = job.add_part("Cube20", cube_mesh(20.0));
    let _a = job.add_instance(pid, translated(0.0, 0.0, 0.0)).expect("a");
    let b = job.add_instance(pid, translated(22.49, 0.0, 0.0)).expect("b");

    let inside = detect_collisions(&job, None, 2.0);
    assert_eq!(inside.pairs.len(), 1, "2.49 mm gap < 2.5 mm clearance must collide");
    assert!(!inside.pairs[0].is_hard_intersection);
    assert_eq!(inside.contacts.len(), 1);
    let c = inside.contacts[0];
    let dist = ((c.point_b[0] - c.point_a[0]).powi(2)
        + (c.point_b[1] - c.point_a[1]).powi(2)
        + (c.point_b[2] - c.point_a[2]).powi(2))
    .sqrt();
    assert!((dist - 2.49).abs() < 1e-3, "expected 2.49 mm contact gap, got {dist}");

    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == b) {
        inst.set_translation([22.51, 0.0, 0.0]);
    }
    let outside = detect_collisions(&job, None, 2.0);
    assert!(
        outside.pairs.is_empty(),
        "2.51 mm gap > 2.5 mm clearance must not collide: {:?}",
        outside.pairs
    );
}

#[test]
fn containment_with_shared_boundary_vertex_detected() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.5;
    let outer = job.add_part("Outer20", cube_mesh(20.0));
    let inner = job.add_part("Inner5", cube_mesh(5.0));
    let _a = job.add_instance(outer, translated(0.0, 0.0, 0.0)).expect("outer");
    let _b = job.add_instance(inner, translated(0.0, 0.0, 0.0)).expect("inner");

    let rep = detect_collisions(&job, None, 3.0);
    assert_eq!(rep.pairs.len(), 1);
    assert!(rep.pairs[0].is_hard_intersection);
}

#[test]
fn disconnected_shell_containment_detected() {
    let c1 = cube_mesh(4.0);
    let mut positions = c1.positions.clone();
    let mut indices = c1.indices.clone();
    let base = positions.len() as u32;
    for &p in &c1.positions {
        positions.push([p[0] + 100.0, p[1], p[2]]);
    }
    for &tri in &c1.indices {
        indices.push([tri[0] + base, tri[1] + base, tri[2] + base]);
    }
    let two_shells = Arc::new(TriMesh::from_indexed(positions, indices).expect("two shells"));

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.5;
    let pid_shells = job.add_part("TwoShells", two_shells);
    let pid_outer = job.add_part("Outer20", cube_mesh(20.0));
    let _s = job.add_instance(pid_shells, translated(0.0, 0.0, 0.0)).expect("shells");
    let _o = job.add_instance(pid_outer, translated(92.0, -8.0, -8.0)).expect("outer");

    let rep = detect_collisions(&job, None, 3.0);
    assert_eq!(rep.pairs.len(), 1);
    assert!(rep.pairs[0].is_hard_intersection);
}

#[test]
fn rotated_open_walls_do_not_flood_or_false_collide() {
    let positions = vec![
        [0.0, 0.0, 0.0],
        [0.0, 40.0, 0.0],
        [0.0, 40.0, 40.0],
        [0.0, 0.0, 40.0],
        [30.0, 0.0, 0.0],
        [30.0, 40.0, 0.0],
        [30.0, 40.0, 40.0],
        [30.0, 0.0, 40.0],
    ];
    let indices = vec![[0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6]];
    let open_walls = Arc::new(TriMesh::from_indexed(positions, indices).expect("open walls"));

    let c = std::f32::consts::FRAC_1_SQRT_2;
    let rot45 = [[c, -c, 0.0, 0.0], [c, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]];

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.5;
    let pid_walls = job.add_part("Walls", open_walls);
    let pid_cube = job.add_part("Cube10", cube_mesh(10.0));
    let _w = job.add_instance(pid_walls, rot45).expect("walls");
    // Rotate cube center (15, 20, 15) by 45 deg around Z -> cube sits cleanly in the 30 mm gap.
    let cx = 10.0 * c - 15.0 * c;
    let cy = 10.0 * c + 15.0 * c;
    let tf_cube = [[c, -c, 0.0, cx], [c, c, 0.0, cy], [0.0, 0.0, 1.0, 15.0]];
    let _c = job.add_instance(pid_cube, tf_cube).expect("cube");

    let rep = detect_collisions(&job, None, 3.0);
    assert!(
        rep.pairs.is_empty(),
        "rotated open walls must not flood or false-collide: {:?}",
        rep.pairs
    );
}

#[test]
fn thin_pin_hard_intersection_not_masked_by_clearance_voxels() {
    // Part A: 150x150x10 slab. Part B: 150x150x10 slab at z=12 (2.0 mm gap) + thin 1x1x10 pin piercing Part A.
    let slab = cube_mesh(150.0);
    let mut pos = slab.positions.clone();
    let mut idx = slab.indices.clone();
    // Flatten slab to z in [0, 10]
    for p in &mut pos {
        if p[2] > 1.0 {
            p[2] = 10.0;
        }
    }
    let part_a = Arc::new(TriMesh::from_indexed(pos.clone(), idx.clone()).expect("part_a"));

    // Add a 1x1x10 pin protruding down to z = -5 at (140, 140)
    let base = pos.len() as u32;
    let pin = cube_mesh(1.0);
    for &p in &pin.positions {
        pos.push([p[0] + 140.0, p[1] + 140.0, p[2] * 10.0 - 5.0]);
    }
    for &tri in &pin.indices {
        idx.push([tri[0] + base, tri[1] + base, tri[2] + base]);
    }
    let part_b = Arc::new(TriMesh::from_indexed(pos, idx).expect("part_b"));

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.5;
    let pid_a = job.add_part("SlabA", part_a);
    let pid_b = job.add_part("SlabBWithPin", part_b);
    let _a = job.add_instance(pid_a, translated(0.0, 0.0, 0.0)).expect("a");
    let _b = job.add_instance(pid_b, translated(0.0, 0.0, 12.0)).expect("b");

    let rep = detect_collisions(&job, None, 3.0);
    assert_eq!(rep.pairs.len(), 1);
    assert!(
        rep.pairs[0].is_hard_intersection,
        "thin piercing pin must be reported as hard intersection"
    );
    assert!(
        !rep.intersection_segments.is_empty(),
        "thin piercing pin must emit intersection segments"
    );
}

#[test]
fn parts_outside_bed_are_ignored_by_collision_detection() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.5;
    let pid = job.add_part("Cube20", cube_mesh(20.0));
    // Two overlapping parts placed outside the 200x250 bed (+X overflow / staging area).
    let _out_a = job.add_instance(pid, translated(220.0, 20.0, 0.0)).expect("out_a");
    let _out_b = job.add_instance(pid, translated(225.0, 20.0, 0.0)).expect("out_b");

    let rep = detect_collisions(&job, None, 2.0);
    assert!(
        rep.pairs.is_empty(),
        "parts outside bed must not be collision-checked: {:?}",
        rep.pairs
    );

    let mut cache = CollisionCache::new();
    let cached_rep = cache.sync(&job, 2.0);
    assert!(cached_rep.pairs.is_empty());
    assert_eq!(cache.last_tested_pairs(), 0);
}

#[test]
fn exact_bvh_bed_collisions_detects_intersections_and_containment_only() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 5.0;
    let big = job.add_part("Big30", cube_mesh(30.0));
    let small = job.add_part("Small10", cube_mesh(10.0));

    // Two parts spaced 1 mm apart (violates 5 mm clearance, but NOT a hard BVH collision).
    let a = job.add_instance(big, translated(10.0, 10.0, 0.0)).expect("a");
    let b = job.add_instance(big, translated(41.0, 10.0, 0.0)).expect("b");
    assert!(
        detect_exact_bvh_bed_collisions(&job, None).is_empty(),
        "clearance-only proximity must not trigger exact hard BVH collision"
    );

    // Exact face-to-face coplanar touch (x = 40.0 on both cubes, 0 mm gap) MUST be caught.
    let touch = job.add_instance(big, translated(40.0, 50.0, 0.0)).expect("touch");
    let touch_ref = job.add_instance(big, translated(10.0, 50.0, 0.0)).expect("touch_ref");
    let touching = detect_exact_bvh_bed_collisions(&job, None);
    assert_eq!(touching.len(), 1, "coplanar face-to-face touch must be caught");
    assert_eq!((touching[0].a, touching[0].b), (touch, touch_ref));

    // Remove the touching test pair before testing containment.
    job.instances.retain(|inst| inst.id != touch && inst.id != touch_ref);

    // Place small cube strictly inside `a` (containment without surface intersection).
    let inner = job.add_instance(small, translated(20.0, 20.0, 10.0)).expect("inner");
    let contained = detect_exact_bvh_bed_collisions(&job, None);
    assert_eq!(contained.len(), 1);
    assert_eq!((contained[0].a, contained[0].b), (a, inner));
    assert!(contained[0].is_hard_intersection);

    // Subset containing only `a` and `b` has no collision.
    let subset: HashSet<InstanceId> = [a, b].into_iter().collect();
    assert!(detect_exact_bvh_bed_collisions(&job, Some(&subset)).is_empty());

    // Overlapping parts off the bed (+X overflow) are ignored.
    let _off_a = job.add_instance(small, translated(240.0, 10.0, 0.0)).expect("off_a");
    let _off_b = job.add_instance(small, translated(242.0, 10.0, 0.0)).expect("off_b");
    assert_eq!(detect_exact_bvh_bed_collisions(&job, None).len(), 1);
}

#[test]
fn group_members_are_not_collision_checked_against_each_other() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 3.0;
    let pid = job.add_part("Cube20", cube_mesh(20.0));
    let a = job.add_instance(pid, translated(10.0, 10.0, 0.0)).expect("a");
    let b = job.add_instance(pid, translated(15.0, 10.0, 0.0)).expect("b");
    let c = job.add_instance(pid, translated(15.0, 10.0, 0.0)).expect("c");

    let mut cache = CollisionCache::new();
    let initial = cache.sync(&job, 2.0);
    assert_eq!(initial.pairs.len(), 3);

    // Grouping `a` and `b` skips checking `(a, b)` while still checking both against `c`.
    let gid = job.create_group("Assembly A");
    assert!(job.set_instance_group(a, Some(gid)));
    assert!(job.set_instance_group(b, Some(gid)));

    assert!(detect_collisions(&job, Some(&HashSet::from([a])), 2.0).pairs.len() == 1);
    let grouped = cache.sync(&job, 2.0);
    assert_eq!(grouped.pairs.len(), 2);
    assert!(grouped.pairs.iter().all(|p| !(p.a == a && p.b == b)));
    assert_eq!(detect_exact_bvh_bed_collisions(&job, None).len(), 2);

    // Putting `c` in a different group still checks collisions across groups.
    let gid_b = job.create_group("Assembly B");
    assert!(job.set_instance_group(c, Some(gid_b)));
    assert_eq!(detect_collisions(&job, None, 2.0).pairs.len(), 2);
    assert_eq!(detect_exact_bvh_bed_collisions(&job, None).len(), 2);

    // Putting all three in the same group skips every pair and leaves zero candidates.
    assert!(job.set_instance_group(c, Some(gid)));
    assert_eq!(cache.count_candidate_pairs(&job, &HashSet::from([a, b, c])), 0);
    let all_grouped = cache.sync(&job, 2.0);
    assert!(all_grouped.pairs.is_empty());
    assert!(all_grouped.colliding_ids.is_empty());
    assert!(detect_exact_bvh_bed_collisions(&job, None).is_empty());

    // Ungrouping `b` restores collision checks against `a` and `c`.
    assert!(job.set_instance_group(b, None));
    let ungrouped = cache.sync(&job, 2.0);
    assert_eq!(ungrouped.pairs.len(), 2);
    assert_eq!(detect_exact_bvh_bed_collisions(&job, None).len(), 2);
}

#[test]
fn sinterbox_group_members_skip_internal_collision_checks() {
    use crate::sinterbox::{CageShape, SinterboxConfig, create_sinterbox};

    for shape in [CageShape::Box, CageShape::TightFit] {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        job.clearance_mm = 3.0;
        let pid = job.add_part("Small12", cube_mesh(12.0));
        // Two parts spaced 6 mm apart (> 3 mm bed clearance).
        let p1 = job.add_instance(pid, translated(20.0, 20.0, 10.0)).expect("p1");
        let p2 = job.add_instance(pid, translated(38.0, 20.0, 10.0)).expect("p2");

        // Create Sinterbox with inner_clearance (1.5 mm) < job.clearance_mm (3.0 mm).
        let cfg = SinterboxConfig {
            shape,
            inner_clearance_mm: 1.5,
            window_size_mm: 6.0,
            bar_thickness_mm: 1.5,
            label_enabled: false,
            ..SinterboxConfig::default()
        };
        let sb = create_sinterbox(&mut job, &[p1, p2], &cfg, None).expect("create sinterbox");

        let rep = detect_collisions(&job, None, 2.0);
        assert!(
            rep.pairs.is_empty(),
            "Sinterbox ({shape:?}) members must not collide with each other: {:?}",
            rep.pairs
        );
        assert!(
            detect_exact_bvh_bed_collisions(&job, None).is_empty(),
            "Sinterbox ({shape:?}) must not trigger hard BVH collision within its group"
        );

        // Moving enclosed parts together or into the cage wall is ignored because they share a group.
        let mut job_inner = job.clone();
        if let Some(inst) = job_inner.instances.iter_mut().find(|i| i.id == p2) {
            inst.transform[0][3] = 33.5;
        }
        assert!(detect_collisions(&job_inner, None, 2.0).pairs.is_empty());

        let mut job_pierce = job.clone();
        if let Some(inst) = job_pierce.instances.iter_mut().find(|i| i.id == p1) {
            inst.transform[0][3] -= 3.0;
        }
        assert!(detect_collisions(&job_pierce, None, 2.0).pairs.is_empty());
        assert!(detect_exact_bvh_bed_collisions(&job_pierce, None).is_empty());

        // An external ungrouped part colliding with the cage is still reported.
        let mut job_ext = job.clone();
        let ext = job_ext.add_instance(pid, translated(20.0, 20.0, 10.0)).expect("ext");
        let ext_rep = detect_collisions(&job_ext, None, 2.0);
        assert!(
            ext_rep
                .pairs
                .iter()
                .any(|pair| (pair.a == ext || pair.b == ext) && (pair.a == p1 || pair.b == p1 || pair.a == sb.cage_instance_id || pair.b == sb.cage_instance_id)),
            "external part colliding with group must still be reported: {:?}",
            ext_rep.pairs
        );
    }
}
