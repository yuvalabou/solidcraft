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
