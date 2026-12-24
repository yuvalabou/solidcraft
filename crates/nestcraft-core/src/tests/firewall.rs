use std::sync::Arc;

use super::*;
use crate::model::{BuildJob, MachineProfile, NoBuildZone, Transform3x4};
use crate::primitives::box_mesh;

fn tf_xyz(x: f32, y: f32, z: f32) -> Transform3x4 {
    [
        [1.0, 0.0, 0.0, x],
        [0.0, 1.0, 0.0, y],
        [0.0, 0.0, 1.0, z],
    ]
}

#[test]
fn non_farsoon_machine_is_rejected() {
    let job = BuildJob::new(MachineProfile::FormigaP110);
    let err = generate_firewall_preview(&job, &FirewallConfig::default()).unwrap_err();
    assert!(err.to_string().contains("Farsoon"));
}

#[test]
fn centered_part_far_from_edges_produces_no_firewalls() {
    let mut job = BuildJob::new(MachineProfile::FarsoonHT403P);
    let mesh = Arc::new(box_mesh(40.0, 40.0, 40.0).unwrap());
    let pid = job.add_part("center_box", mesh);
    job.add_instance(pid, tf_xyz(0.0, 0.0, 20.0)).unwrap();

    let preview = generate_firewall_preview(&job, &FirewallConfig::default()).unwrap();
    assert!(preview.candidates.is_empty());
}

#[test]
fn edge_part_generates_1mm_wall_outside_allowed_area_at_least_10x10cm() {
    let mut job = BuildJob::new(MachineProfile::FarsoonHT403P);
    // FarsoonHT403P is 400x400x450 centered at (0,0), so bed X is [-200, 200].
    // Default wall_margin_mm = 5.0, so allowed X is [-195, 195].
    // Place a small 20x20x20 mm box right at the -X allowed edge: X in [-195, -175].
    let mesh = Arc::new(box_mesh(20.0, 20.0, 20.0).unwrap());
    let pid = job.add_part("small_edge_part", mesh);
    job.add_instance(pid, tf_xyz(-185.0, 0.0, 10.0)).unwrap();

    let preview = generate_firewall_preview(&job, &FirewallConfig::default()).unwrap();
    assert_eq!(preview.candidates.len(), 1);
    let cand = &preview.candidates[0];
    assert_eq!(cand.wall, FirewallWall::LeftNegX);
    assert_eq!(cand.name, "firewall");

    let [bmin, bmax] = cand.bounds;
    let dx = bmax[0] - bmin[0];
    let dy = bmax[1] - bmin[1];
    let dz = bmax[2] - bmin[2];

    // 1 mm thick at the chamber wall edge (bed_min_x = -200.0): [-200.0, -199.0]
    assert!((dx - 1.0).abs() < 1e-3, "expected 1 mm thickness, got {dx}");
    assert!((bmin[0] - (-200.0)).abs() < 1e-3, "expected wall at bed_min_x -200.0, got {}", bmin[0]);
    assert!((bmax[0] - (-199.0)).abs() < 1e-3, "expected wall inner face at -199.0, got {}", bmax[0]);
    assert!(dy >= 49.9, "expected >= 50 mm width, got {dy}");
    assert!(dz >= 49.9, "expected >= 50 mm height, got {dz}");
    assert!(cand.mesh.volume_mm3 > 0.0);
}

#[test]
fn no_build_zone_blocks_firewall_generation() {
    let mut job = BuildJob::new(MachineProfile::FarsoonHT403P);
    let mesh = Arc::new(box_mesh(20.0, 20.0, 20.0).unwrap());
    let pid = job.add_part("edge_part", mesh);
    job.add_instance(pid, tf_xyz(-185.0, 0.0, 10.0)).unwrap();

    // Place a large NoBuildZone covering the entire -X wall margin/edge.
    let nbz_mesh = Arc::new(box_mesh(40.0, 420.0, 460.0).unwrap());
    let mut nbz = NoBuildZone::new("left_keepout", nbz_mesh);
    nbz.position = [-195.0, 0.0, 0.0];
    job.no_build_zone = Some(nbz);

    let preview = generate_firewall_preview(&job, &FirewallConfig::default()).unwrap();
    assert!(
        preview.candidates.is_empty(),
        "expected no firewall where NoBuildZone is set, got {}",
        preview.candidates.len()
    );
}

#[test]
fn per_wall_distance_further_out_reduces_needed_firewall() {
    let mut job = BuildJob::new(MachineProfile::FarsoonHT403P);
    // Part sits at X in [-178.0, -158.0]. With wall_margin = 5.0 (allowed_min_x = -195.0)
    // and proximity = 20.0:
    // - At wall_distance = 0.0 (wall inner face at -195.0), -195 + 20 = -175 >= -178 -> triggers!
    // - At wall_distance = 4.0 (wall inner face at -199.0), -199 + 20 = -179 < -178 -> no wall needed!
    let mesh = Arc::new(box_mesh(20.0, 20.0, 20.0).unwrap());
    let pid = job.add_part("mid_edge_part", mesh);
    job.add_instance(pid, tf_xyz(-168.0, 0.0, 10.0)).unwrap();

    let cfg_close = FirewallConfig {
        wall_distances_mm: Some([0.0, 4.0, 4.0, 4.0]),
        ..Default::default()
    };
    let prev_close = generate_firewall_preview(&job, &cfg_close).unwrap();
    assert_eq!(prev_close.candidates.len(), 1);
    assert!((prev_close.candidates[0].bounds[1][0] - (-195.0)).abs() < 1e-3);

    let cfg_far = FirewallConfig {
        wall_distances_mm: Some([4.0, 4.0, 4.0, 4.0]),
        ..Default::default()
    };
    let prev_far = generate_firewall_preview(&job, &cfg_far).unwrap();
    assert!(prev_far.candidates.is_empty());
}

#[test]
fn apply_firewall_candidates_names_parts_and_groups_in_tree() {
    let mut job = BuildJob::new(MachineProfile::FarsoonHT403P);
    let mesh = Arc::new(box_mesh(20.0, 20.0, 20.0).unwrap());
    let pid = job.add_part("edge_part", mesh);
    job.add_instance(pid, tf_xyz(-185.0, -185.0, 10.0)).unwrap();

    let preview = generate_firewall_preview(&job, &FirewallConfig::default()).unwrap();
    assert_eq!(preview.candidates.len(), 2); // Left (-X) and Front (-Y)

    let res = apply_firewall_candidates(&mut job, &preview.candidates, "Firewall").unwrap();
    assert_eq!(res.instance_ids.len(), 2);

    let group = job.groups.iter().find(|g| g.id == res.group_id).unwrap();
    assert_eq!(group.name, "Firewall");

    for iid in &res.instance_ids {
        let inst = job.instance(*iid).unwrap();
        assert_eq!(inst.group_id, Some(res.group_id));
        assert!(inst.transparent, "firewall instances should default to 50% transparency");
        let proto = job.part(inst.part_id).unwrap();
        assert_eq!(proto.name, "firewall");
    }
}

#[test]
fn firewall_wall_mesh_is_watertight_and_merged() {
    let mut job = BuildJob::new(MachineProfile::FarsoonHT403P);
    let mesh = Arc::new(box_mesh(20.0, 20.0, 20.0).unwrap());
    let pid = job.add_part("small_edge_part", mesh);
    job.add_instance(pid, tf_xyz(-185.0, 0.0, 10.0)).unwrap();

    let preview = generate_firewall_preview(&job, &FirewallConfig::default()).unwrap();
    let cand = &preview.candidates[0];
    let report = crate::manifold::analyze_mesh(&cand.mesh);
    assert!(report.is_watertight_manifold(), "{report:?}");
    assert_eq!(report.shell_count, 1);
    // One merged rectangle per planar face: far fewer triangles than per-cell quads.
    assert!(cand.mesh.indices.len() < 2000);
}


#[test]
fn erasing_middle_column_splits_wall_without_reexpanding() {
    let mut job = BuildJob::new(MachineProfile::FarsoonHT403P);
    let mesh = Arc::new(box_mesh(20.0, 20.0, 20.0).unwrap());
    let pid = job.add_part("edge_part", mesh);
    job.add_instance(pid, tf_xyz(-185.0, 0.0, 10.0)).unwrap();

    let mut preview = generate_firewall_preview(&job, &FirewallConfig::default()).unwrap();
    let grid = preview.wall_grids[FirewallWall::LeftNegX.index()]
        .as_mut()
        .expect("left wall grid populated");
    let orig_count = grid.occupied_count();
    assert!(orig_count > 0);

    let occ_u: Vec<usize> = {
        let mut us: Vec<usize> = (0..grid.nu)
            .filter(|&iu| (0..grid.nz).any(|iz| grid.is_occupied(iu, iz)))
            .collect();
        us.sort_unstable();
        us
    };
    assert!(occ_u.len() >= 3);
    let mid_u = occ_u[occ_u.len() / 2];

    let mut erased = 0usize;
    for iz in 0..grid.nz {
        if grid.set_occupied(mid_u, iz, false) {
            erased += 1;
        }
    }
    assert!(erased > 0);

    let mut next_id = 1usize;
    let split = rebuild_wall_candidates(grid, &mut next_id).unwrap();
    assert_eq!(split.len(), 2, "erasing middle column should split into 2 segments");
    let total_cells: usize = split.iter().map(|c| c.cells.len()).sum();
    assert_eq!(total_cells, orig_count - erased);
    for cand in &split {
        let rep = crate::manifold::analyze_mesh(&cand.mesh);
        assert!(rep.is_watertight_manifold(), "{rep:?}");
        assert_eq!(rep.shell_count, 1);
        // Must NOT have re-expanded to >= 50 mm wide.
        let dy = cand.bounds[1][1] - cand.bounds[0][1];
        assert!(dy < 49.9, "split piece should not re-expand, got width {dy}");
    }
}

#[test]
fn adding_voxels_works_on_empty_wall_and_respects_no_build_zone() {
    let mut job = BuildJob::new(MachineProfile::FarsoonHT403P);
    // Block the Left (-X) wall with a NoBuildZone; leave Right (+X) open.
    let nbz_mesh = Arc::new(box_mesh(40.0, 420.0, 460.0).unwrap());
    let mut nbz = NoBuildZone::new("left_keepout", nbz_mesh);
    nbz.position = [-195.0, 0.0, 0.0];
    job.no_build_zone = Some(nbz);

    let mut preview = generate_firewall_preview(&job, &FirewallConfig::default()).unwrap();
    assert!(preview.candidates.is_empty());

    let left = preview.wall_grids[FirewallWall::LeftNegX.index()]
        .as_mut()
        .expect("left grid initialized even when empty");
    assert!(left.is_blocked(0, 0));
    assert!(!left.set_occupied(0, 0, true), "blocked cell must refuse creation");
    assert!(!left.is_occupied(0, 0));

    let right = preview.wall_grids[FirewallWall::RightPosX.index()]
        .as_mut()
        .expect("right grid initialized even when empty");
    assert!(right.set_occupied(5, 5, true));
    assert!(right.set_occupied(5, 6, true));

    let mut next_id = 1usize;
    let built = rebuild_wall_candidates(right, &mut next_id).unwrap();
    assert_eq!(built.len(), 1);
    assert_eq!(built[0].cells.len(), 2);
    let rep = crate::manifold::analyze_mesh(&built[0].mesh);
    assert!(rep.is_watertight_manifold(), "{rep:?}");
    assert_eq!(rep.shell_count, 1);
}
