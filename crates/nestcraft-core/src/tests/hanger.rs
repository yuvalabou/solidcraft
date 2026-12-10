use super::*;
use crate::manifold;
use crate::model::{MachineProfile, transform_from_translation_euler_deg};
use crate::primitives::box_mesh;

#[test]
fn amt_hanger_closed_eyelet_and_open_hook_are_watertight_manifold() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Clip", Arc::new(box_mesh(15.0, 12.0, 10.0).expect("box")));
    let iid = job
        .add_instance(
            pid,
            transform_from_translation_euler_deg([40.0, 40.0, 0.0], [0.0, 0.0, 0.0]),
        )
        .expect("iid");

    for style in [HangerStyle::ClosedEyelet, HangerStyle::OpenHook] {
        let cfg = AmtHangerConfig {
            style,
            ..Default::default()
        };
        let mesh = generate_amt_hanger_mesh(&job, &[iid], &cfg).expect("hanger mesh");
        let rep = manifold::analyze_mesh(&mesh);
        assert!(
            rep.is_watertight_manifold(),
            "{style:?} must be watertight manifold: {rep:?}"
        );
    }
}

#[test]
fn create_amt_hanger_rack_multiplies_and_groups_parts() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Knob", Arc::new(box_mesh(12.0, 12.0, 10.0).expect("box")));
    let iid = job
        .add_instance(
            pid,
            transform_from_translation_euler_deg([20.0, 40.0, 0.0], [0.0, 0.0, 0.0]),
        )
        .expect("iid");

    let cfg = AmtHangerConfig {
        copies: 3,
        ..Default::default()
    };
    let res = create_amt_hanger(&mut job, &[iid], &cfg).expect("create rack");
    // 3 part copies + 1 hanger rack = 4 instances
    assert_eq!(job.instances.len(), 4);
    assert_eq!(res.created_instance_ids.len(), 4);
    assert!(job.instances.iter().all(|i| i.group_id == Some(res.group_id)));
}

#[test]
fn amt_hanger_rejects_invalid_inputs_without_panicking() {
    let job = BuildJob::new(MachineProfile::FormigaP110);
    let cfg = AmtHangerConfig::default();
    assert!(generate_amt_hanger_mesh(&job, &[], &cfg).is_err());
    let bad = AmtHangerConfig {
        hook_inner_diameter_mm: f32::NAN,
        ..Default::default()
    };
    assert!(generate_amt_hanger_mesh(&job, &[InstanceId(1)], &bad).is_err());
}

#[test]
fn amt_hanger_picked_surface_and_preview_work_along_arbitrary_normal() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Clip", Arc::new(box_mesh(14.0, 12.0, 10.0).expect("box")));
    let iid = job
        .add_instance(
            pid,
            transform_from_translation_euler_deg([40.0, 40.0, 0.0], [0.0, 0.0, 0.0]),
        )
        .expect("iid");

    let cfg = AmtHangerConfig {
        style: HangerStyle::OpenHook,
        anchor: HangerAnchor::PickedSurface {
            world_point: [47.0, 40.0, 8.0],
            world_normal: [0.707, 0.0, 0.707],
            snap_to_global_xyz: false,
        },
        copies: 2,
        ..Default::default()
    };
    let preview = compute_hanger_preview(&job, iid, &cfg).expect("preview");
    assert_eq!(preview.extra_part_transforms.len(), 1);
    let rep = manifold::analyze_mesh(&preview.hanger_mesh);
    assert!(
        rep.is_watertight_manifold(),
        "PickedSurface preview hanger must be watertight manifold: {rep:?}"
    );
}
