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
        ..CutOptions::default()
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
        ..CutOptions::default()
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
fn split_lip_groove_step_solid_box_watertight_and_volume() {
    let b = box_mesh(30.0, 30.0, 20.0).expect("box");
    let plane = CutPlane::from_world_axis(CutAxis::Z, 10.0);
    let opts = CutOptions {
        keep: CutKeep::Both,
        joint_mode: CutJointMode::LipAndGroove,
        lip_groove: LipGrooveOptions {
            style: LipGrooveStyle::Step,
            lip_width_mm: 2.0,
            outer_margin_mm: 1.0,
            height_mm: 3.0,
            tolerance_mm: 0.2,
            lip_side: PinSide::Negative,
        },
        auto_repair: false,
        ..CutOptions::default()
    };
    let res = split_mesh_by_plane(&b, &plane, &opts).expect("step lip split");
    let pos_out = res.positive.expect("female half");
    let neg_out = res.negative.expect("male half");
    assert!(pos_out.report.is_watertight_manifold(), "pos: {:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "neg: {:?}", neg_out.report);
    assert!(res.joint_summary.is_some());

    let half_vol = b.volume_mm3 * 0.5;
    // Male plateau: (30 - 2*2.2)^2 * 3.0 = 25.6^2 * 3.0 = 1966.08 mmֲ³
    let expected_male = half_vol + (25.6_f64 * 25.6) * 3.0;
    // Female recess: (30 - 2*2.0)^2 * 3.2 = 26^2 * 3.2 = 2163.2 mmֲ³
    let expected_female = half_vol - (26.0_f64 * 26.0) * 3.2;
    assert!(
        (neg_out.mesh.volume_mm3 - expected_male).abs() < 120.0,
        "male vol {} vs expected {}",
        neg_out.mesh.volume_mm3,
        expected_male
    );
    assert!(
        (pos_out.mesh.volume_mm3 - expected_female).abs() < 120.0,
        "female vol {} vs expected {}",
        pos_out.mesh.volume_mm3,
        expected_female
    );
}

#[test]
fn split_lip_groove_step_thin_hollow_tube_watertight() {
    // Outer diameter 30, inner diameter 26 -> 2.0 mm wall (too thin for ֳ˜2 pins!).
    let tube = tube_mesh(30.0, 26.0, 24.0, 36).expect("thin tube");
    let plane = CutPlane::from_world_axis(CutAxis::Z, 12.0);
    let pin_check = preview_cut_pins(
        &tube,
        &plane,
        &AlignmentPinOptions {
            enabled: true,
            diameter_mm: 2.0,
            tolerance_mm: 0.2,
            ..AlignmentPinOptions::default()
        },
    );
    assert!(pin_check.0.is_empty(), "pins should not fit in 2 mm wall");
    assert!(
        pin_check
            .1
            .as_deref()
            .is_some_and(|s| s.contains("Lip/Groove") && s.contains("Castellated")),
        "pin warning should suggest alternatives, got: {:?}",
        pin_check.1
    );

    let opts = CutOptions {
        keep: CutKeep::Both,
        joint_mode: CutJointMode::LipAndGroove,
        lip_groove: LipGrooveOptions {
            style: LipGrooveStyle::Step,
            lip_width_mm: 1.0,
            outer_margin_mm: 0.8,
            height_mm: 2.5,
            tolerance_mm: 0.2,
            lip_side: PinSide::Negative,
        },
        auto_repair: false,
        ..CutOptions::default()
    };
    let res = split_mesh_by_plane(&tube, &plane, &opts).expect("thin tube step split");
    let pos_out = res.positive.expect("female");
    let neg_out = res.negative.expect("male");
    assert!(pos_out.report.is_watertight_manifold(), "pos: {:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "neg: {:?}", neg_out.report);

    let half_vol = tube.volume_mm3 * 0.5;
    assert!(neg_out.mesh.volume_mm3 > half_vol, "male lip should add volume");
    assert!(pos_out.mesh.volume_mm3 < half_vol, "female groove should subtract volume");
}

#[test]
fn split_lip_groove_tongue_hollow_tube_and_pinch_guard() {
    // 4 mm wall tube: outer 30, inner 22.
    let tube = tube_mesh(30.0, 22.0, 24.0, 36).expect("tube");
    let plane = CutPlane::from_world_axis(CutAxis::Z, 12.0);
    let opts = CutOptions {
        keep: CutKeep::Both,
        joint_mode: CutJointMode::LipAndGroove,
        lip_groove: LipGrooveOptions {
            style: LipGrooveStyle::Tongue,
            lip_width_mm: 1.4,
            outer_margin_mm: 1.0,
            height_mm: 2.5,
            tolerance_mm: 0.2,
            lip_side: PinSide::Negative,
        },
        auto_repair: false,
        ..CutOptions::default()
    };
    let res = split_mesh_by_plane(&tube, &plane, &opts).expect("tongue tube split");
    let pos_out = res.positive.expect("female");
    let neg_out = res.negative.expect("male");
    assert!(pos_out.report.is_watertight_manifold(), "pos: {:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "neg: {:?}", neg_out.report);
    let half_vol = tube.volume_mm3 * 0.5;
    assert!(neg_out.mesh.volume_mm3 > half_vol);
    assert!(pos_out.mesh.volume_mm3 < half_vol);

    // Thin 1.2 mm wall cannot fit centered tongue with 1.0 mm margins -> graceful fallback.
    let thin = tube_mesh(30.0, 27.6, 20.0, 32).expect("thin");
    let res_thin = split_mesh_by_plane(&thin, &CutPlane::from_world_axis(CutAxis::Z, 10.0), &opts)
        .expect("thin fallback");
    assert!(res_thin.joint_summary.is_none());
    assert!(res_thin.skipped_pins_reason.is_some());
    assert!(res_thin.positive.expect("pos").report.is_watertight_manifold());
    assert!(res_thin.negative.expect("neg").report.is_watertight_manifold());
}

#[test]
fn split_lip_groove_step_diagonal_plane_and_positive_side() {
    let b = box_mesh(28.0, 28.0, 28.0).expect("box");
    let plane = CutPlane::from_point_normal([0.0, 0.0, 14.0], [1.0, 0.0, 1.0], 0.0).expect("plane");
    let opts = CutOptions {
        keep: CutKeep::Both,
        joint_mode: CutJointMode::LipAndGroove,
        lip_groove: LipGrooveOptions {
            style: LipGrooveStyle::Step,
            lip_width_mm: 2.0,
            outer_margin_mm: 1.0,
            height_mm: 1.0,
            tolerance_mm: 0.2,
            lip_side: PinSide::Positive,
        },
        auto_repair: false,
        ..CutOptions::default()
    };
    let res = split_mesh_by_plane(&b, &plane, &opts).expect("diagonal step split");
    let pos_out = res.positive.expect("pos");
    let neg_out = res.negative.expect("neg");
    assert!(pos_out.report.is_watertight_manifold(), "pos: {:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "neg: {:?}", neg_out.report);
}

#[test]
fn split_castellated_box_zero_tol_exact_volume_and_watertight() {
    let b = box_mesh(40.0, 20.0, 20.0).expect("box");
    let plane = CutPlane::from_world_axis(CutAxis::Z, 10.0);
    let opts = CutOptions {
        keep: CutKeep::Both,
        joint_mode: CutJointMode::Castellated,
        castellated: CastellatedOptions {
            tooth_width_mm: 8.0,
            height_mm: 4.0,
            tolerance_mm: 0.0,
            axis: CastellatedAxis::Auto,
            angle_deg: 0.0,
            flip_phase: false,
        },
        auto_repair: false,
        ..CutOptions::default()
    };
    let res = split_mesh_by_plane(&b, &plane, &opts).expect("castellated split");
    let pos_out = res.positive.expect("pos");
    let neg_out = res.negative.expect("neg");
    assert!(pos_out.report.is_watertight_manifold(), "pos: {:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "neg: {:?}", neg_out.report);
    assert!(
        (pos_out.mesh.volume_mm3 + neg_out.mesh.volume_mm3 - b.volume_mm3).abs() < 1.0,
        "zero-tol castellated volume sum {} != {}",
        pos_out.mesh.volume_mm3 + neg_out.mesh.volume_mm3,
        b.volume_mm3
    );
    assert!((neg_out.mesh.bounds[0][2] - 0.0).abs() < 1e-3);
    assert!((pos_out.mesh.bounds[1][2] - 20.0).abs() < 1e-3);
    // Interlocking teeth cross Z=10 symmetrically (Z=8..12).
    assert!((neg_out.mesh.bounds[1][2] - 12.0).abs() < 1e-2);
    assert!((pos_out.mesh.bounds[0][2] - 8.0).abs() < 1e-2);
}

#[test]
fn split_castellated_thin_hollow_tube_with_tolerance() {
    // 1.0 mm wall hollow tube (outer 30, inner 28) ג€” far too thin for pins or tongue!
    let tube = tube_mesh(30.0, 28.0, 24.0, 36).expect("1mm wall tube");
    let plane = CutPlane::from_world_axis(CutAxis::Z, 12.0);
    let opts = CutOptions {
        keep: CutKeep::Both,
        joint_mode: CutJointMode::Castellated,
        castellated: CastellatedOptions {
            tooth_width_mm: 6.0,
            height_mm: 4.0,
            tolerance_mm: 0.25,
            axis: CastellatedAxis::Auto,
            angle_deg: 0.0,
            flip_phase: false,
        },
        auto_repair: false,
        ..CutOptions::default()
    };
    let res = split_mesh_by_plane(&tube, &plane, &opts).expect("castellated thin tube");
    let pos_out = res.positive.expect("pos");
    let neg_out = res.negative.expect("neg");
    assert!(pos_out.report.is_watertight_manifold(), "pos: {:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "neg: {:?}", neg_out.report);
    assert!(
        pos_out.mesh.volume_mm3 + neg_out.mesh.volume_mm3 < tube.volume_mm3,
        "positive tolerance must leave clearance volume"
    );
    // Flush datum: `+` teeth seat at Z = 10.0, `-` teeth stop at Z = 14.0 - 0.25 = 13.75.
    assert!((pos_out.mesh.bounds[0][2] - 10.0).abs() < 1e-2);
    assert!((neg_out.mesh.bounds[1][2] - 13.75).abs() < 1e-2);
}

#[test]
fn split_castellated_rotated_angle_and_diagonal_plane() {
    let b = box_mesh(32.0, 32.0, 28.0).expect("box");
    let plane = CutPlane::from_point_normal([0.0, 0.0, 14.0], [1.0, 0.0, 1.0], 0.0).expect("plane");
    let opts = CutOptions {
        keep: CutKeep::Both,
        joint_mode: CutJointMode::Castellated,
        castellated: CastellatedOptions {
            tooth_width_mm: 7.0,
            height_mm: 4.0,
            tolerance_mm: 0.2,
            axis: CastellatedAxis::AlongU,
            angle_deg: 45.0,
            flip_phase: true,
        },
        auto_repair: false,
        ..CutOptions::default()
    };
    let res = split_mesh_by_plane(&b, &plane, &opts).expect("rotated diagonal castellated");
    let pos_out = res.positive.expect("pos");
    let neg_out = res.negative.expect("neg");
    assert!(pos_out.report.is_watertight_manifold(), "pos: {:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "neg: {:?}", neg_out.report);
}

#[test]
fn split_joint_hostile_params_never_panic() {
    let b = box_mesh(20.0, 20.0, 20.0).expect("box");
    let plane = CutPlane::from_world_axis(CutAxis::Z, 10.0);

    let lip_opts = CutOptions {
        joint_mode: CutJointMode::LipAndGroove,
        lip_groove: LipGrooveOptions {
            style: LipGrooveStyle::Step,
            lip_width_mm: f32::NAN,
            outer_margin_mm: -5.0,
            height_mm: f32::INFINITY,
            tolerance_mm: -1.0,
            lip_side: PinSide::Negative,
        },
        ..CutOptions::default()
    };
    let _ = split_mesh_by_plane(&b, &plane, &lip_opts);

    let cas_opts = CutOptions {
        joint_mode: CutJointMode::Castellated,
        castellated: CastellatedOptions {
            tooth_width_mm: 0.0,
            height_mm: f32::NAN,
            tolerance_mm: 999.0,
            axis: CastellatedAxis::Auto,
            angle_deg: f32::NEG_INFINITY,
            flip_phase: false,
        },
        ..CutOptions::default()
    };
    let _ = split_mesh_by_plane(&b, &plane, &cas_opts);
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
        ..CutOptions::default()
    };
    let res = split_mesh_by_plane(&world_mesh, &plane, &opts).expect("local split");
    assert_eq!(res.placed_pins.len(), 2);
    let pos_out = res.positive.expect("pos");
    let neg_out = res.negative.expect("neg");
    assert!(pos_out.report.is_watertight_manifold(), "pos report: {:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "neg report: {:?}", neg_out.report);
}
