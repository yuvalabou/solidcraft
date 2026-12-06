use std::f32::consts::PI;

use super::*;
use crate::model::{BuildJob, IDENTITY_TRANSFORM, MachineProfile};
use crate::primitives::{box_mesh, tube_mesh};

#[test]
fn split_box_world_xyz_watertight_and_conserves_volume() {
    let b = box_mesh(20.0, 30.0, 40.0).expect("box mesh");
    let orig_vol = b.volume_mm3;

    for (axis, pos, frac) in [
        (CutAxis::X, 2.0_f32, 0.4), // X in [-10, 10], cut at 2 -> + is 8/20=0.4
        (CutAxis::Y, -3.0_f32, 0.6), // Y in [-15, 15], cut at -3 -> + is 18/30=0.6
        (CutAxis::Z, 15.0_f32, 0.625), // Z in [0, 40], cut at 15 -> + is 25/40=0.625
    ] {
        let plane = CutPlane::from_world_axis(axis, pos);
        let res = split_mesh_by_plane(&b, &plane, &CutOptions::default()).expect("split");
        let pos_out = res.positive.expect("pos half");
        let neg_out = res.negative.expect("neg half");

        assert!(
            pos_out.report.is_watertight_manifold(),
            "axis {axis:?} pos not watertight: {:?}",
            pos_out.report
        );
        assert!(
            neg_out.report.is_watertight_manifold(),
            "axis {axis:?} neg not watertight: {:?}",
            neg_out.report
        );
        assert!(
            (pos_out.mesh.volume_mm3 + neg_out.mesh.volume_mm3 - orig_vol).abs() < 1e-2,
            "volume mismatch for {axis:?}"
        );
        assert!(
            (pos_out.mesh.volume_mm3 - orig_vol * frac).abs() < 1e-1,
            "positive volume fraction mismatch for {axis:?}"
        );
    }
}

#[test]
fn split_box_diagonal_part_plane_watertight() {
    let b = box_mesh(20.0, 20.0, 20.0).expect("box mesh");
    let plane =
        CutPlane::from_point_normal([0.0, 0.0, 10.0], [1.0, 0.0, 1.0], 0.0).expect("plane");
    let res = split_mesh_by_plane(&b, &plane, &CutOptions::default()).expect("split");
    let pos_out = res.positive.expect("pos");
    let neg_out = res.negative.expect("neg");

    assert!(pos_out.report.is_watertight_manifold(), "{:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "{:?}", neg_out.report);
    assert!((pos_out.mesh.volume_mm3 - neg_out.mesh.volume_mm3).abs() < 1.0);
    assert!((pos_out.mesh.volume_mm3 + neg_out.mesh.volume_mm3 - b.volume_mm3).abs() < 1.0);
}

#[test]
fn split_hollow_tube_preserves_hole_and_watertightness() {
    let tube = tube_mesh(30.0, 14.0, 24.0, 32).expect("tube");
    let plane = CutPlane::from_world_axis(CutAxis::Z, 12.0);
    let res = split_mesh_by_plane(&tube, &plane, &CutOptions::default()).expect("split");
    let pos_out = res.positive.expect("pos");
    let neg_out = res.negative.expect("neg");

    assert!(pos_out.report.is_watertight_manifold(), "{:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "{:?}", neg_out.report);
    assert!(
        (pos_out.mesh.volume_mm3 + neg_out.mesh.volume_mm3 - tube.volume_mm3).abs() < 1.0
    );
}

#[test]
fn split_keep_single_side_only() {
    let b = box_mesh(20.0, 20.0, 20.0).expect("box");
    let plane = CutPlane::from_world_axis(CutAxis::Z, 10.0);

    let pos_only = split_mesh_by_plane(
        &b,
        &plane,
        &CutOptions {
            keep: CutKeep::Positive,
            ..CutOptions::default()
        },
    )
    .expect("pos only");
    assert!(pos_only.positive.is_some());
    assert!(pos_only.negative.is_none());

    let neg_only = split_mesh_by_plane(
        &b,
        &plane,
        &CutOptions {
            keep: CutKeep::Negative,
            ..CutOptions::default()
        },
    )
    .expect("neg only");
    assert!(neg_only.positive.is_none());
    assert!(neg_only.negative.is_some());
}

#[test]
fn split_with_alignment_pins_and_tolerance_is_watertight_and_accurate() {
    let b = box_mesh(40.0, 30.0, 30.0).expect("box");
    let plane = CutPlane::from_world_axis(CutAxis::Z, 15.0);
    let opts = CutOptions {
        keep: CutKeep::Both,
        pins: AlignmentPinOptions {
            enabled: true,
            count: 2,
            diameter_mm: 4.0,
            height_mm: 5.0,
            tolerance_mm: 0.25,
            chamfer_mm: 0.0,
            pin_side: PinSide::Negative,
            segments: 24,
        },
        auto_repair: false,
    };

    let res = split_mesh_by_plane(&b, &plane, &opts).expect("split with pins");
    assert_eq!(res.placed_pins.len(), 2, "expected 2 pins placed");

    let pos_out = res.positive.expect("socket half");
    let neg_out = res.negative.expect("pin half");
    assert!(
        pos_out.report.is_watertight_manifold(),
        "socket half not watertight: {:?}",
        pos_out.report
    );
    assert!(
        neg_out.report.is_watertight_manifold(),
        "pin half not watertight: {:?}",
        neg_out.report
    );

    let half_vol = b.volume_mm3 * 0.5;
    let expected_pin_vol = 2.0 * f64::from(PI * 2.0 * 2.0 * 5.0);
    let expected_sock_vol = 2.0 * f64::from(PI * 2.25 * 2.25 * 5.25);

    assert!(
        (neg_out.mesh.volume_mm3 - (half_vol + expected_pin_vol)).abs() < 6.0,
        "pin half volume {} vs expected {}",
        neg_out.mesh.volume_mm3,
        half_vol + expected_pin_vol
    );
    assert!(
        (pos_out.mesh.volume_mm3 - (half_vol - expected_sock_vol)).abs() < 8.0,
        "socket half volume {} vs expected {}",
        pos_out.mesh.volume_mm3,
        half_vol - expected_sock_vol
    );
}

#[test]
fn split_pins_respect_thin_part_depth_guard() {
    // Height 6 mm cut at Z=3 -> only 3 mm thick on each side; 5 mm socket must be skipped.
    let thin = box_mesh(30.0, 30.0, 6.0).expect("thin box");
    let plane = CutPlane::from_world_axis(CutAxis::Z, 3.0);
    let opts = CutOptions {
        keep: CutKeep::Both,
        pins: AlignmentPinOptions {
            enabled: true,
            count: 2,
            diameter_mm: 4.0,
            height_mm: 5.0,
            tolerance_mm: 0.25,
            chamfer_mm: 0.4,
            pin_side: PinSide::Negative,
            segments: 24,
        },
        auto_repair: false,
    };
    let res = split_mesh_by_plane(&thin, &plane, &opts).expect("split thin");
    assert!(res.placed_pins.is_empty(), "pins should be skipped on thin part");
    assert!(res.skipped_pins_reason.is_some());
    let pos_out = res.positive.expect("pos");
    let neg_out = res.negative.expect("neg");
    assert!(pos_out.report.is_watertight_manifold(), "pos report: {:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "neg report: {:?}", neg_out.report);
}

#[test]
fn apply_split_results_updates_build_job_and_inherits_metadata() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let mesh = box_mesh(20.0, 20.0, 20.0).expect("box");
    let pid = job.add_part("Bracket", std::sync::Arc::new(mesh.clone()));
    let iid = job.add_instance(pid, IDENTITY_TRANSFORM).expect("inst");
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == iid) {
        inst.color = Some([200, 100, 50]);
    }

    let plane = CutPlane::from_world_axis(CutAxis::Z, 10.0);
    let res = split_mesh_by_plane(&mesh, &plane, &CutOptions::default()).expect("split");
    let created = job
        .apply_split_results(
            vec![(
                iid,
                res.positive.map(|s| s.mesh),
                res.negative.map(|s| s.mesh),
            )],
            false,
        )
        .expect("apply split");

    assert_eq!(created.len(), 2);
    assert!(job.instance(iid).is_none());
    for &cid in &created {
        let inst = job.instance(cid).expect("created inst");
        assert_eq!(inst.color, Some([200, 100, 50]));
    }
}

#[test]
fn split_local_rotated_axis_and_positive_side_chamfered_pins() {
    // Rotate a 30x30x30 box by 35 degrees around Z and split along its local X axis.
    let b = box_mesh(30.0, 30.0, 30.0).expect("box");
    let ang = 35.0_f32.to_radians();
    let (s, c) = ang.sin_cos();
    let tf: Transform3x4 = [
        [c, -s, 0.0, 50.0],
        [s, c, 0.0, 40.0],
        [0.0, 0.0, 1.0, 5.0],
    ];
    let world_mesh = b.transformed(&tf).expect("transformed");
    let plane = CutPlane::from_local_axis(&tf, b.bounds, CutAxis::X, 0.0);
    let opts = CutOptions {
        keep: CutKeep::Both,
        pins: AlignmentPinOptions {
            enabled: true,
            count: 2,
            diameter_mm: 4.0,
            height_mm: 4.0,
            tolerance_mm: 0.3,
            chamfer_mm: 0.4,
            pin_side: PinSide::Positive,
            segments: 24,
        },
        auto_repair: false,
    };
    let res = split_mesh_by_plane(&world_mesh, &plane, &opts).expect("local split");
    assert_eq!(res.placed_pins.len(), 2);
    let pos_out = res.positive.expect("pos");
    let neg_out = res.negative.expect("neg");
    assert!(pos_out.report.is_watertight_manifold(), "pos report: {:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "neg report: {:?}", neg_out.report);
}
