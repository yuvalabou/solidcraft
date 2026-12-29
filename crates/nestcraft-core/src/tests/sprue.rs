use super::*;
use crate::manifold::analyze_mesh;
use crate::model::{MachineProfile, transform_from_translation_euler_deg};
use crate::primitives::box_mesh;

fn make_job_with_small_part() -> (BuildJob, InstanceId) {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let mesh = Arc::new(box_mesh(10.0, 8.0, 6.0).expect("box"));
    let pid = job.add_part("Clip", mesh);
    let iid = job
        .add_instance(
            pid,
            transform_from_translation_euler_deg([50.0, 50.0, 2.0], [0.0, 0.0, 0.0]),
        )
        .expect("inst");
    (job, iid)
}

#[test]
fn wheel_solid_post_and_open_ring_generate_watertight_meshes() {
    let (job, iid) = make_job_with_small_part();
    let ttf = include_bytes!("../../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");

    for (hub_style, tiers) in [
        (WheelHubStyle::SolidPost, 1),
        (WheelHubStyle::OpenRing, 2),
    ] {
        let cfg = SprueConfig {
            layout: SprueLayout::Wheel { hub_style, tiers },
            copies: 8,
            label_enabled: true,
            label_text: "CLIP-8".to_owned(),
            ..Default::default()
        };
        let prev = compute_sprue_preview(&job, iid, &cfg, Some(ttf)).expect("wheel preview");
        assert_eq!(prev.part_transforms.len(), 8);
        assert!(prev.sprue_mesh.indices.len() > 100);
        let rep = analyze_mesh(&prev.sprue_mesh);
        assert!(
            rep.is_watertight_manifold(),
            "wheel ({hub_style:?}, tiers={tiers}) manifold: {rep:?}"
        );
    }
}

#[test]
fn tree_patterns_generate_watertight_meshes_and_proper_counts() {
    let (job, iid) = make_job_with_small_part();
    for pattern in [
        TreePattern::OneSided,
        TreePattern::TwoSided,
        TreePattern::FourWay,
    ] {
        let cfg = SprueConfig {
            layout: SprueLayout::Tree { pattern },
            copies: 8,
            label_enabled: false,
            ..Default::default()
        };
        let prev = compute_sprue_preview(&job, iid, &cfg, None).expect("tree preview");
        assert_eq!(prev.part_transforms.len(), 8);
        let rep = analyze_mesh(&prev.sprue_mesh);
        assert!(
            rep.is_watertight_manifold(),
            "tree ({pattern:?}) manifold: {rep:?}"
        );
    }
}

#[test]
fn standalone_splinter_without_spine_is_watertight() {
    let (job, iid) = make_job_with_small_part();
    let cfg = SprueConfig {
        connect_spine: false,
        copies: 3,
        connection_diameter_mm: 1.0,
        ending_diameter_mm: 2.2,
        branch_length_mm: 7.0,
        ..Default::default()
    };
    let prev = compute_sprue_preview(&job, iid, &cfg, None).expect("standalone");
    assert_eq!(prev.part_transforms.len(), 3);
    let rep = analyze_mesh(&prev.sprue_mesh);
    assert!(rep.is_watertight_manifold(), "standalone manifold: {rep:?}");
}

#[test]
fn create_sprue_cluster_groups_parts_shares_prototype_and_clamps_floor() {
    let (mut job, iid) = make_job_with_small_part();
    let orig_pid = job.instances[0].part_id;
    let cfg = SprueConfig {
        layout: SprueLayout::Wheel {
            hub_style: WheelHubStyle::SolidPost,
            tiers: 1,
        },
        copies: 6,
        label_enabled: true,
        label_text: "BATCH-A".to_owned(),
        ..Default::default()
    };

    let res = create_sprue_cluster(&mut job, iid, &cfg, None).expect("create sprue");
    assert_eq!(res.part_instance_ids.len(), 6);
    assert_eq!(job.groups.len(), 1);
    assert_eq!(job.instances.len(), 7); // 6 parts + 1 sprue mesh
    assert!(job.is_instance_above_floor(res.sprue_instance_id));

    for &pid_iid in &res.part_instance_ids {
        let inst = job
            .instances
            .iter()
            .find(|i| i.id == pid_iid)
            .expect("part inst");
        assert_eq!(inst.part_id, orig_pid, "copies must share prototype");
        assert_eq!(inst.group_id, Some(res.group_id));
        assert!(job.is_instance_above_floor(pid_iid));
    }
    let sprue_inst = job
        .instances
        .iter()
        .find(|i| i.id == res.sprue_instance_id)
        .expect("sprue inst");
    assert_eq!(sprue_inst.group_id, Some(res.group_id));
}

#[test]
fn rejects_non_finite_parameters_without_panicking() {
    let (job, iid) = make_job_with_small_part();
    let bad = SprueConfig {
        connection_diameter_mm: f32::NAN,
        ..Default::default()
    };
    assert!(compute_sprue_preview(&job, iid, &bad, None).is_err());

    let bad_pick = SprueConfig {
        anchor: SprueAnchor::PickedSurface {
            world_point: [f32::INFINITY, 0.0, 0.0],
            world_normal: [0.0, 0.0, 1.0],
            snap_to_global_xyz: false,
        },
        ..Default::default()
    };
    assert!(compute_sprue_preview(&job, iid, &bad_pick, None).is_err());
}

#[test]
fn label_tag_clears_top_of_parts_across_all_layouts() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    // Tall part (30 mm in Z) so a low-picked anchor produces a large upward overhang.
    let mesh = Arc::new(box_mesh(12.0, 10.0, 30.0).expect("tall box"));
    let pid = job.add_part("QVP840", mesh);
    let iid = job
        .add_instance(
            pid,
            transform_from_translation_euler_deg([50.0, 50.0, 2.0], [0.0, 0.0, 0.0]),
        )
        .expect("inst");
    let ttf = include_bytes!("../../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");

    let low_anchor = SprueAnchor::PickedSurface {
        world_point: [44.0, 50.0, 6.0],
        world_normal: [-1.0, 0.0, 0.0],
        snap_to_global_xyz: false,
    };
    let part_gap = 3.0_f32;
    let spine_d = 4.0_f32;
    let r_spine = 0.5 * spine_d;
    let layouts = [
        SprueLayout::Wheel {
            hub_style: WheelHubStyle::SolidPost,
            tiers: 1,
        },
        SprueLayout::Wheel {
            hub_style: WheelHubStyle::SolidPost,
            tiers: 2,
        },
        SprueLayout::Wheel {
            hub_style: WheelHubStyle::OpenRing,
            tiers: 1,
        },
        SprueLayout::Wheel {
            hub_style: WheelHubStyle::OpenRing,
            tiers: 2,
        },
        SprueLayout::Tree {
            pattern: TreePattern::OneSided,
        },
        SprueLayout::Tree {
            pattern: TreePattern::TwoSided,
        },
        SprueLayout::Tree {
            pattern: TreePattern::FourWay,
        },
    ];

    for layout in layouts {
        for anchor in [SprueAnchor::GlobalSide(GlobalAxisSide::NegX), low_anchor] {
            let cfg = SprueConfig {
                anchor,
                layout,
                copies: 6,
                spine_diameter_mm: spine_d,
                part_gap_mm: part_gap,
                label_enabled: true,
                label_text: "QVP840".to_owned(),
                ..Default::default()
            };
            let prev = compute_sprue_preview(&job, iid, &cfg, Some(ttf)).expect("preview");
            let rep = analyze_mesh(&prev.sprue_mesh);
            assert!(
                rep.is_watertight_manifold(),
                "{layout:?} manifold: {rep:?}"
            );

            let proto = job.part(job.instances[0].part_id).expect("proto");
            let max_part_z = prev
                .part_transforms
                .iter()
                .map(|tf| proto.mesh.world_bounds(tf)[1][2])
                .fold(f32::NEG_INFINITY, f32::max);
            let min_tag_z = max_part_z + part_gap;

            // The billboard plate (height >= 6.5 mm) must sit strictly above max_part_z + part_gap.
            assert!(
                prev.sprue_mesh.bounds[1][2] >= min_tag_z + 6.5 - 1e-3,
                "{layout:?}: tag top {:.2} did not clear parts {:.2} + gap {part_gap:.2}",
                prev.sprue_mesh.bounds[1][2],
                max_part_z
            );

            // In the clearance band below the billboard, only the cylindrical spine/riser
            // (radius r_spine) may exist — no wide billboard vertices may intrude.
            let anchor_z = match anchor {
                SprueAnchor::PickedSurface { world_point, .. } => world_point[2],
                SprueAnchor::GlobalSide(_) => 17.0,
            };
            let top_tier_z = max_part_z - (32.0 - anchor_z) + r_spine + 0.5;
            let axis_x = prev
                .sprue_mesh
                .positions
                .iter()
                .filter(|p| p[2] > min_tag_z - 0.5 && p[2] < min_tag_z + 0.01)
                .map(|p| p[0])
                .collect::<Vec<_>>();
            let (post_cx, post_cy) = if !axis_x.is_empty() {
                let cx = 0.5
                    * (axis_x.iter().copied().fold(f32::INFINITY, f32::min)
                        + axis_x.iter().copied().fold(f32::NEG_INFINITY, f32::max));
                let cy = 50.0;
                (cx, cy)
            } else {
                (50.0, 50.0)
            };

            for &v in &prev.sprue_mesh.positions {
                if v[2] > top_tier_z && v[2] < min_tag_z - 0.05 {
                    let radial = ((v[0] - post_cx).powi(2) + (v[1] - post_cy).powi(2)).sqrt();
                    assert!(
                        radial <= r_spine + 0.05,
                        "{layout:?}: non-spine vertex {v:?} intrudes below tag clearance z={min_tag_z:.2} (radial={radial:.2}, r_spine={r_spine:.2})"
                    );
                }
            }
        }
    }
}
