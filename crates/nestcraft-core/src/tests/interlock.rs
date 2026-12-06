use super::*;
use std::sync::Arc;
use crate::model::{IDENTITY_TRANSFORM, MachineProfile, TriMesh, transform_from_translation_euler_deg};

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
        [0, 2, 1], [0, 3, 2],
        [4, 5, 6], [4, 6, 7],
        [0, 1, 5], [0, 5, 4],
        [1, 2, 6], [1, 6, 5],
        [2, 3, 7], [2, 7, 6],
        [3, 0, 4], [3, 4, 7],
    ];
    Arc::new(TriMesh::from_indexed(positions, indices).expect("valid box"))
}

fn open_cup_mesh() -> Arc<TriMesh> {
    // Outer [0..24, 0..24, 0..20], inner cavity [4..20, 4..20, 4..20] open at +Z.
    let mut pos = vec![
        [0.0, 0.0, 0.0], [24.0, 0.0, 0.0], [24.0, 24.0, 0.0], [0.0, 24.0, 0.0],
        [0.0, 0.0, 20.0], [24.0, 0.0, 20.0], [24.0, 24.0, 20.0], [0.0, 24.0, 20.0],
        [4.0, 4.0, 4.0], [20.0, 4.0, 4.0], [20.0, 20.0, 4.0], [4.0, 20.0, 4.0],
        [4.0, 4.0, 20.0], [20.0, 4.0, 20.0], [20.0, 20.0, 20.0], [4.0, 20.0, 20.0],
    ];
    let idx = vec![
        [0, 2, 1], [0, 3, 2],
        [0, 1, 5], [0, 5, 4],
        [1, 2, 6], [1, 6, 5],
        [2, 3, 7], [2, 7, 6],
        [3, 0, 4], [3, 4, 7],
        [8, 9, 10], [8, 10, 11],
        [8, 13, 9], [8, 12, 13],
        [9, 14, 10], [9, 13, 14],
        [10, 15, 11], [10, 14, 15],
        [11, 12, 8], [11, 15, 12],
        [4, 5, 13], [4, 13, 12],
        [5, 6, 14], [5, 14, 13],
        [6, 7, 15], [6, 15, 14],
        [7, 4, 12], [7, 12, 15],
    ];
    pos.shrink_to_fit();
    Arc::new(TriMesh::from_indexed(pos, idx).expect("valid cup"))
}

fn torus_mesh(major_r: f32, minor_r: f32, segs: usize, sides: usize) -> Arc<TriMesh> {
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
    Arc::new(TriMesh::from_indexed(pos, idx).expect("valid torus"))
}

#[test]
fn open_cup_with_small_part_inside_is_not_interlocked() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let cup_pid = job.add_part("Cup", open_cup_mesh());
    let inner_pid = job.add_part("InnerCube", box_mesh([0.0, 0.0, 0.0], [8.0, 8.0, 8.0]));
    let _ = job.add_instance(cup_pid, IDENTITY_TRANSFORM).expect("cup");
    let _ = job
        .add_instance(inner_pid, transform_from_translation_euler_deg([8.0, 8.0, 7.0], [0.0, 0.0, 0.0]))
        .expect("inner");

    let report = detect_interlocking(&job, 1.5, &InterlockConfig::default(), None, None).expect("report");
    assert!(report.trapped_ids.is_empty(), "open-cup cavity nesting must be allowed");
    assert_eq!(report.checked_components, 1);
    assert_eq!(report.peeling_order.len(), 2);
}

#[test]
fn linked_tori_rings_are_detected_as_interlocked_while_unlinked_pass() {
    let ring = torus_mesh(20.0, 3.0, 28, 12);

    // Chain-linked: ring B rotated 90° around X and centered on ring A's tube cross-section.
    let mut linked = BuildJob::new(MachineProfile::FormigaP110);
    let p_ring = linked.add_part("Ring", ring.clone());
    let a = linked
        .add_instance(p_ring, transform_from_translation_euler_deg([50.0, 50.0, 30.0], [0.0, 0.0, 0.0]))
        .expect("ring a");
    let b = linked
        .add_instance(p_ring, transform_from_translation_euler_deg([70.0, 50.0, 30.0], [90.0, 0.0, 0.0]))
        .expect("ring b");
    let steps = std::sync::Mutex::new(Vec::new());
    let rep_linked = detect_interlocking_with_progress(
        &linked,
        1.5,
        &InterlockConfig::default(),
        None,
        None,
        Some(&|done, total| {
            if let Ok(mut guard) = steps.lock() {
                guard.push((done, total));
            }
        }),
    )
    .expect("linked");
    assert!(rep_linked.trapped_ids.contains(&a) && rep_linked.trapped_ids.contains(&b));
    assert_eq!(rep_linked.trapped_clusters.len(), 1);
    let steps = steps.into_inner().expect("steps");
    assert!(steps.first() == Some(&(0, 1)) && steps.last() == Some(&(1, 1)));

    // Off-bed linked rings (e.g. in +X overflow area) are excluded from bed interlock checks.
    let mut off_bed = BuildJob::new(MachineProfile::FormigaP110);
    let p_off = off_bed.add_part("Ring", ring.clone());
    let _ = off_bed
        .add_instance(p_off, transform_from_translation_euler_deg([280.0, 50.0, 30.0], [0.0, 0.0, 0.0]))
        .expect("off a");
    let _ = off_bed
        .add_instance(p_off, transform_from_translation_euler_deg([300.0, 50.0, 30.0], [90.0, 0.0, 0.0]))
        .expect("off b");
    let rep_off = detect_interlocking(&off_bed, 1.5, &InterlockConfig::default(), None, None).expect("off bed");
    assert!(rep_off.trapped_ids.is_empty());
    assert_eq!(rep_off.checked_components, 0);

    // Unlinked: ring B translated past A's outer radius so AABBs still overlap slightly or nearby.
    let mut unlinked = BuildJob::new(MachineProfile::FormigaP110);
    let p_ring2 = unlinked.add_part("Ring", ring);
    let _ = unlinked
        .add_instance(p_ring2, transform_from_translation_euler_deg([50.0, 50.0, 30.0], [0.0, 0.0, 0.0]))
        .expect("a");
    let _ = unlinked
        .add_instance(p_ring2, transform_from_translation_euler_deg([96.0, 50.0, 30.0], [90.0, 0.0, 0.0]))
        .expect("b");
    let rep_unlinked =
        detect_interlocking(&unlinked, 1.5, &InterlockConfig::default(), None, None).expect("unlinked");
    assert!(rep_unlinked.trapped_ids.is_empty());
}

#[test]
fn cube_trapped_inside_narrow_window_cage_is_detected_as_interlocked() {
    // Hollow box [0..20, 0..20, 0..20] built out of 6 outer walls with a small 4x4 window on +Z.
    let mut tray = BitGrid3D::new(24, 24, 24, None).expect("tray");
    let mut cage_solid = BitGrid3D::new(20, 20, 20, None).expect("cage");
    for z in 0..20 {
        for y in 0..20 {
            for x in 0..20 {
                let on_wall = !(2..18).contains(&x) || !(2..18).contains(&y) || !(2..18).contains(&z);
                let is_small_window = z >= 18 && (8..12).contains(&x) && (8..12).contains(&y);
                if on_wall && !is_small_window {
                    cage_solid.set(x, y, z);
                }
            }
        }
    }
    tray.stamp_at(&cage_solid, 2, 2, 2);

    // Inner 8x8x8 cube cannot fit through the 4x4 window -> trapped!
    let mut inner = BitGrid3D::new(8, 8, 8, None).expect("inner");
    for z in 0..8 {
        for y in 0..8 {
            for x in 0..8 {
                inner.set(x, y, z);
            }
        }
    }
    let cage_aabb = [[2, 2, 2], [22, 22, 22]];
    assert!(
        !can_part_escape_tray(&tray, &inner, [8, 8, 8], &[cage_aabb], &InterlockConfig::default(), None)
            .expect("checked"),
        "8x8x8 cube inside 4x4-window cage must be detected as interlocked"
    );
}

#[test]
fn l_pocket_part_escapes_via_multi_step_bfs() {
    // Channel that blocks +Z directly above the part, requiring sideways -X slide first then +Z lift!
    let mut tray = BitGrid3D::new(28, 16, 20, None).expect("tray");
    // Floor + overhanging roof blocking x >= 10 at z = 8..10, while x < 10 is open above!
    for x in 0..24 {
        for y in 2..14 {
            tray.set(x, y, 1);
        }
    }
    for x in 10..24 {
        for y in 2..14 {
            tray.set(x, y, 8);
            tray.set(x, y, 9);
        }
    }
    for y in 2..14 {
        for z in 2..8 {
            tray.set(22, y, z);
        }
    }
    // Part at x=12..16, y=5..9, z=3..6: blocked +Z (roof), +X (wall), -Z (floor), ±Y (assume side walls).
    for x in 10..24 {
        for z in 2..8 {
            tray.set(x, 2, z);
            tray.set(x, 13, z);
        }
    }

    let mut part = BitGrid3D::new(4, 4, 4, None).expect("part");
    for z in 0..4 {
        for y in 0..4 {
            for x in 0..4 {
                part.set(x, y, z);
            }
        }
    }
    let blocker = [[0, 2, 1], [24, 14, 10]];
    assert!(
        can_part_escape_tray(&tray, &part, [12, 6, 3], &[blocker], &InterlockConfig::default(), None)
            .expect("bfs escape"),
        "part should slide left in -X out from under overhang and escape +Z"
    );
}

#[test]
fn sequential_peeling_handles_stacked_cap_and_cancellation() {
    // Open cup (id 1) + inner block (id 2) + top lid cap (id 3) resting above the cup.
    // Inner block cannot escape until top lid cap is peeled first!
    let mut cup = BitGrid3D::new(12, 12, 10, None).expect("cup");
    for z in 0..10 {
        for y in 0..12 {
            for x in 0..12 {
                if !(2..10).contains(&x) || !(2..10).contains(&y) || z < 2 {
                    cup.set(x, y, z);
                }
            }
        }
    }
    let mut inner = BitGrid3D::new(4, 4, 4, None).expect("inner");
    let mut lid = BitGrid3D::new(12, 12, 2, None).expect("lid");
    for z in 0..4 {
        for y in 0..4 {
            for x in 0..4 {
                inner.set(x, y, z);
            }
        }
    }
    for z in 0..2 {
        for y in 0..12 {
            for x in 0..12 {
                lid.set(x, y, z);
            }
        }
    }

    let placed = vec![
        PlacedSolidVoxel {
            id: InstanceId(1),
            solid: cup,
            origin: [2, 2, 0],
            world_aabb: [[2, 2, 0], [14, 14, 10]],
        },
        PlacedSolidVoxel {
            id: InstanceId(2),
            solid: inner,
            origin: [6, 6, 3],
            world_aabb: [[6, 6, 3], [10, 10, 7]],
        },
        PlacedSolidVoxel {
            id: InstanceId(3),
            solid: lid,
            origin: [2, 2, 10],
            world_aabb: [[2, 2, 10], [14, 14, 12]],
        },
    ];

    let (order, trapped) =
        verify_peeling_order([16, 16, 16], &placed, &InterlockConfig::default(), None, None).expect("peel");
    assert!(trapped.is_empty());
    assert_eq!(order.len(), 3);
    // Lid (3) must peel before Inner (2).
    let pos_lid = order.iter().position(|&id| id == InstanceId(3)).expect("lid");
    let pos_inner = order.iter().position(|&id| id == InstanceId(2)).expect("inner");
    assert!(pos_lid < pos_inner, "lid must peel before inner block: {order:?}");

    // Cooperative cancellation aborts cleanly.
    let cancel = AtomicBool::new(true);
    assert!(verify_peeling_order([16, 16, 16], &placed, &InterlockConfig::default(), None, Some(&cancel)).is_err());
}

#[test]
fn diagonal_sweep_cannot_tunnel_through_thin_1_voxel_cage() {
    let mut tray = BitGrid3D::new(16, 16, 16, None).expect("tray");
    let mut cage = BitGrid3D::new(12, 12, 12, None).expect("cage");
    for z in 0..12 {
        for y in 0..12 {
            for x in 0..12 {
                if [x, y, z].iter().any(|&c| c == 0 || c == 11) {
                    cage.set(x, y, z);
                }
            }
        }
    }
    tray.stamp_at(&cage, 2, 2, 2);
    let mut inner = BitGrid3D::new(2, 2, 2, None).expect("inner");
    for z in 0..2 {
        for y in 0..2 {
            for x in 0..2 {
                inner.set(x, y, z);
            }
        }
    }
    let cfg = InterlockConfig { use_diagonals: true, ..InterlockConfig::default() };
    let cage_aabb = [[2, 2, 2], [14, 14, 14]];
    assert!(!can_part_escape_tray(&tray, &inner, [7, 7, 7], &[cage_aabb], &cfg, None).expect("checked"));
}
