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
            draft_deg: 0.0,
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
fn split_with_drafted_alignment_pins_is_watertight_and_tapered() {
    let b = box_mesh(40.0, 30.0, 30.0).expect("box");
    let plane = CutPlane::from_world_axis(CutAxis::Z, 15.0);
    let opts = CutOptions {
        keep: CutKeep::Both,
        pins: AlignmentPinOptions {
            enabled: true,
            count: 2,
            diameter_mm: 6.0,
            height_mm: 5.0,
            tolerance_mm: 0.25,
            chamfer_mm: 0.0,
            draft_deg: 5.0,
            pin_side: PinSide::Negative,
            segments: 32,
        },
        auto_repair: false,
        ..CutOptions::default()
    };

    let res = split_mesh_by_plane(&b, &plane, &opts).expect("split with drafted pins");
    assert_eq!(res.placed_pins.len(), 2);

    let p0 = res.placed_pins[0];
    let slope = 5.0_f32.to_radians().tan();
    let expected_r_tip = 3.0 - 5.0 * slope;
    let expected_sr_tip = 3.25 - 5.25 * slope;
    assert!((p0.tip_radius_mm - expected_r_tip).abs() < 1e-4);
    assert!((p0.socket_tip_radius_mm - expected_sr_tip).abs() < 1e-4);
    assert!(p0.tip_radius_mm < p0.radius_mm);
    assert!(p0.socket_tip_radius_mm < p0.socket_radius_mm);
    assert!(p0.socket_tip_radius_mm > p0.tip_radius_mm);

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

    let frustum_vol = |r0: f32, r1: f32, h: f32| -> f64 {
        f64::from((PI * h / 3.0) * (r0 * r0 + r0 * r1 + r1 * r1))
    };
    let half_vol = b.volume_mm3 * 0.5;
    let expected_pin_vol = 2.0 * frustum_vol(3.0, expected_r_tip, 5.0);
    let expected_sock_vol = 2.0 * frustum_vol(3.25, expected_sr_tip, 5.25);

    assert!(
        (neg_out.mesh.volume_mm3 - (half_vol + expected_pin_vol)).abs() < 6.0,
        "drafted pin half volume {} vs expected {}",
        neg_out.mesh.volume_mm3,
        half_vol + expected_pin_vol
    );
    assert!(
        (pos_out.mesh.volume_mm3 - (half_vol - expected_sock_vol)).abs() < 8.0,
        "drafted socket half volume {} vs expected {}",
        pos_out.mesh.volume_mm3,
        half_vol - expected_sock_vol
    );

    // Extreme/invalid draft angles clamp safely and stay watertight.
    let extreme = AlignmentPinOptions {
        enabled: true,
        diameter_mm: 2.0,
        height_mm: 10.0,
        draft_deg: 90.0,
        ..AlignmentPinOptions::default()
    }
    .sanitized();
    assert_eq!(extreme.draft_deg, 30.0);
    let nan_opt = AlignmentPinOptions {
        draft_deg: f32::NAN,
        ..AlignmentPinOptions::default()
    }
    .sanitized();
    assert_eq!(nan_opt.draft_deg, 3.0);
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
            draft_deg: 3.0,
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
            variable_thickness: false,
            min_wall_mm: 1.6,
            step_angle_deg: 0.0,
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
            variable_thickness: false,
            min_wall_mm: 1.6,
            step_angle_deg: 0.0,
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
            variable_thickness: false,
            min_wall_mm: 1.6,
            step_angle_deg: 0.0,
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
            variable_thickness: false,
            min_wall_mm: 1.6,
            step_angle_deg: 0.0,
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
            dovetail_angle_deg: 0.0,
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
            dovetail_angle_deg: 0.0,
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
            dovetail_angle_deg: 0.0,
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
fn split_dovetail_box_zero_tol_exact_volume_and_interlocking_geometry() {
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
            dovetail_angle_deg: 15.0,
        },
        auto_repair: false,
        ..CutOptions::default()
    };
    let (prev, prev_note) = preview_cut_castellated(&b, &plane, &opts.castellated);
    assert!(prev_note.is_none(), "unexpected note: {prev_note:?}");
    let Some(JointPreview::Castellated {
        wave_points,
        tooth_count,
        ..
    }) = prev
    else {
        panic!("expected dovetail preview");
    };
    assert_eq!(tooth_count, 5);
    // Adjacent high/low corners at the same flank boundary must slant outward (dovetail flare).
    let p_high_end = wave_points[1];
    let p_low_start = wave_points[2];
    assert!(
        p_high_end[0] > p_low_start[0] + 0.5,
        "expected dovetail flare: high_end={p_high_end:?}, low_start={p_low_start:?}"
    );

    let res = split_mesh_by_plane(&b, &plane, &opts).expect("dovetail split");
    let pos_out = res.positive.expect("pos");
    let neg_out = res.negative.expect("neg");
    assert!(pos_out.report.is_watertight_manifold(), "pos: {:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "neg: {:?}", neg_out.report);
    assert!(
        res.joint_summary
            .as_deref()
            .is_some_and(|s| s.contains("dovetail joint (5 teeth, 15°)"))
    );
    assert!(
        (pos_out.mesh.volume_mm3 + neg_out.mesh.volume_mm3 - b.volume_mm3).abs() < 1.0,
        "zero-tol dovetail volume sum {} != {}",
        pos_out.mesh.volume_mm3 + neg_out.mesh.volume_mm3,
        b.volume_mm3
    );
    assert!((neg_out.mesh.bounds[1][2] - 12.0).abs() < 1e-2);
    assert!((pos_out.mesh.bounds[0][2] - 8.0).abs() < 1e-2);

    // Verify mechanical interlock: `-` tooth 0 is wider at its tip (Z=12) than at its base (Z=8).
    let tooth0_tip_max_x = neg_out
        .mesh
        .positions
        .iter()
        .filter(|p| p[2] > 11.95 && p[0] < -5.0)
        .map(|p| p[0])
        .fold(f32::NEG_INFINITY, f32::max);
    let tooth0_base_max_x = neg_out
        .mesh
        .positions
        .iter()
        .filter(|p| (p[2] - 8.0).abs() < 0.05 && p[0] > -14.0 && p[0] < -5.0)
        .map(|p| p[0])
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        tooth0_tip_max_x > tooth0_base_max_x + 0.9,
        "tooth 0 should flare wider at tip ({tooth0_tip_max_x}) than base ({tooth0_base_max_x})"
    );
}

#[test]
fn split_dovetail_tolerance_thin_tube_diagonal_and_clamp() {
    // 1. Thin hollow tube with positive tolerance and flipped phase.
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
            flip_phase: true,
            dovetail_angle_deg: 18.0,
        },
        auto_repair: false,
        ..CutOptions::default()
    };
    let res = split_mesh_by_plane(&tube, &plane, &opts).expect("dovetail thin tube");
    let pos_out = res.positive.expect("pos");
    let neg_out = res.negative.expect("neg");
    assert!(pos_out.report.is_watertight_manifold(), "pos: {:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "neg: {:?}", neg_out.report);
    assert!(
        pos_out.mesh.volume_mm3 + neg_out.mesh.volume_mm3 < tube.volume_mm3,
        "positive tolerance must leave clearance volume"
    );
    assert!((pos_out.mesh.bounds[0][2] - 10.0).abs() < 1e-2);
    assert!((neg_out.mesh.bounds[1][2] - 13.75).abs() < 1e-2);

    // 2. Diagonal plane with rotated angle.
    let b = box_mesh(32.0, 32.0, 28.0).expect("box");
    let diag = CutPlane::from_point_normal([0.0, 0.0, 14.0], [1.0, 0.0, 1.0], 0.0).expect("plane");
    let diag_res = split_mesh_by_plane(&b, &diag, &opts).expect("diagonal dovetail");
    assert!(diag_res.positive.expect("pos").report.is_watertight_manifold());
    assert!(diag_res.negative.expect("neg").report.is_watertight_manifold());

    // 3. Narrow teeth with steep angle clamp cleanly instead of self-intersecting.
    let narrow_opts = CutOptions {
        keep: CutKeep::Both,
        joint_mode: CutJointMode::Castellated,
        castellated: CastellatedOptions {
            tooth_width_mm: 3.0,
            height_mm: 10.0,
            tolerance_mm: 0.25,
            axis: CastellatedAxis::Auto,
            angle_deg: 0.0,
            flip_phase: false,
            dovetail_angle_deg: 35.0,
        },
        auto_repair: false,
        ..CutOptions::default()
    };
    let narrow_res = split_mesh_by_plane(&b, &CutPlane::from_world_axis(CutAxis::Z, 14.0), &narrow_opts)
        .expect("clamped dovetail");
    assert!(narrow_res.positive.expect("pos").report.is_watertight_manifold());
    assert!(narrow_res.negative.expect("neg").report.is_watertight_manifold());
    assert!(
        narrow_res
            .skipped_pins_reason
            .as_deref()
            .is_some_and(|s| s.contains("clamped") || s.contains("square teeth")),
        "expected clamp note, got {:?}",
        narrow_res.skipped_pins_reason
    );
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
            variable_thickness: false,
            min_wall_mm: -1.0,
            step_angle_deg: 0.0,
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
            dovetail_angle_deg: f32::NAN,
        },
        ..CutOptions::default()
    };
    let _ = split_mesh_by_plane(&b, &plane, &cas_opts);
}

#[test]
fn split_lip_groove_variable_thickness_hollow_tube_and_solid_box() {
    // 6 mm wall hollow tube (OD 32, ID 20) -> variable 50% step splits at 3.0 mm rim / 3.0 mm lip.
    let tube = tube_mesh(32.0, 20.0, 24.0, 36).expect("6mm wall tube");
    let plane = CutPlane::from_world_axis(CutAxis::Z, 12.0);
    let step_opts = CutOptions {
        keep: CutKeep::Both,
        joint_mode: CutJointMode::LipAndGroove,
        lip_groove: LipGrooveOptions {
            style: LipGrooveStyle::Step,
            height_mm: 2.5,
            tolerance_mm: 0.2,
            lip_side: PinSide::Negative,
            variable_thickness: true,
            ..LipGrooveOptions::default()
        },
        auto_repair: false,
        ..CutOptions::default()
    };
    let (prev, prev_note) = preview_cut_lip_groove(&tube, &plane, &step_opts.lip_groove);
    assert!(prev.is_some(), "variable step preview should succeed: {prev_note:?}");
    let res_step = split_mesh_by_plane(&tube, &plane, &step_opts).expect("variable step tube");
    let pos_s = res_step.positive.expect("female");
    let neg_s = res_step.negative.expect("male");
    assert!(pos_s.report.is_watertight_manifold(), "pos step: {:?}", pos_s.report);
    assert!(neg_s.report.is_watertight_manifold(), "neg step: {:?}", neg_s.report);
    assert!(
        res_step
            .joint_summary
            .as_deref()
            .is_some_and(|s| s.contains("50% variable"))
    );
    let half_tube = tube.volume_mm3 * 0.5;
    // Female recess area = pi * (13^2 - 10^2) ~= 216.8 mm^2, depth = 2.7 -> ~585 mm^3 removed.
    assert!(pos_s.mesh.volume_mm3 < half_tube - 300.0);
    assert!(neg_s.mesh.volume_mm3 > half_tube + 300.0);

    // Variable 50% Tongue on the same 6 mm wall tube -> 1.5 mm margin / 3.0 mm tongue / 1.5 mm margin.
    let tongue_opts = CutOptions {
        lip_groove: LipGrooveOptions {
            style: LipGrooveStyle::Tongue,
            height_mm: 2.5,
            tolerance_mm: 0.2,
            lip_side: PinSide::Negative,
            variable_thickness: true,
            ..LipGrooveOptions::default()
        },
        ..step_opts
    };
    let res_tongue =
        split_mesh_by_plane(&tube, &plane, &tongue_opts).expect("variable tongue tube");
    let pos_t = res_tongue.positive.expect("female tongue");
    let neg_t = res_tongue.negative.expect("male tongue");
    assert!(pos_t.report.is_watertight_manifold(), "pos tongue: {:?}", pos_t.report);
    assert!(neg_t.report.is_watertight_manifold(), "neg tongue: {:?}", neg_t.report);
    assert!(pos_t.mesh.volume_mm3 < half_tube - 300.0);
    assert!(neg_t.mesh.volume_mm3 > half_tube + 300.0);

    // Solid 30x30x20 box -> d_max ~= 15 mm, variable step rim ~= 7.5 mm (15x15 lip = 50% width).
    let b = box_mesh(30.0, 30.0, 20.0).expect("solid box");
    let res_solid = split_mesh_by_plane(&b, &CutPlane::from_world_axis(CutAxis::Z, 10.0), &step_opts)
        .expect("variable step solid");
    let pos_b = res_solid.positive.expect("female solid");
    let neg_b = res_solid.negative.expect("male solid");
    assert!(pos_b.report.is_watertight_manifold(), "pos solid: {:?}", pos_b.report);
    assert!(neg_b.report.is_watertight_manifold(), "neg solid: {:?}", neg_b.report);
    let half_box = b.volume_mm3 * 0.5;
    // Female recess ~= 15 * 15 * 2.7 = 607.5 mm^3; male lip ~= 14.6 * 14.6 * 2.5 = 532.9 mm^3.
    let expected_female = half_box - 15.0 * 15.0 * 2.7;
    let expected_male = half_box + 14.6 * 14.6 * 2.5;
    assert!(
        (pos_b.mesh.volume_mm3 - expected_female).abs() < 120.0,
        "solid female {} vs expected {}",
        pos_b.mesh.volume_mm3,
        expected_female
    );
    assert!(
        (neg_b.mesh.volume_mm3 - expected_male).abs() < 120.0,
        "solid male {} vs expected {}",
        neg_b.mesh.volume_mm3,
        expected_male
    );
}

#[test]
fn split_lip_groove_variable_thickness_skips_thin_regions_under_min_wall() {
    // 1.3 mm uniform wall tube (< 1.6 mm default min_wall_mm) -> skipped cleanly, flat cut.
    let thin_tube = tube_mesh(30.0, 27.4, 24.0, 36).expect("1.3mm wall tube");
    let plane = CutPlane::from_world_axis(CutAxis::Z, 12.0);
    let opts = CutOptions {
        keep: CutKeep::Both,
        joint_mode: CutJointMode::LipAndGroove,
        lip_groove: LipGrooveOptions {
            style: LipGrooveStyle::Step,
            height_mm: 2.5,
            tolerance_mm: 0.2,
            lip_side: PinSide::Negative,
            variable_thickness: true,
            min_wall_mm: 1.6,
            ..LipGrooveOptions::default()
        },
        auto_repair: false,
        ..CutOptions::default()
    };
    let (prev, _) = preview_cut_lip_groove(&thin_tube, &plane, &opts.lip_groove);
    assert!(prev.is_none(), "1.3mm wall should skip lip/groove when min_wall_mm = 1.6");
    let res = split_mesh_by_plane(&thin_tube, &plane, &opts).expect("thin skip");
    assert!(res.joint_summary.is_none());
    assert!(res.positive.expect("pos").report.is_watertight_manifold());
    assert!(res.negative.expect("neg").report.is_watertight_manifold());

    // Eccentric tube: OD 32 at (0,0), ID 22 shifted +3.8 mm in X -> thick side = 8.8 mm, thin side = 1.2 mm.
    let mut positions = Vec::new();
    let mut indices = Vec::new();
    let segs = 48usize;
    let r_out = 16.0_f32;
    let r_in = 11.0_f32;
    let cx_in = 3.8_f32;
    let h = 24.0_f32;
    for i in 0..segs {
        let a = std::f32::consts::TAU * (i as f32) / (segs as f32);
        let (s, c) = a.sin_cos();
        positions.push([r_out * c, r_out * s, 0.0]);
        positions.push([r_out * c, r_out * s, h]);
        positions.push([cx_in + r_in * c, r_in * s, 0.0]);
        positions.push([cx_in + r_in * c, r_in * s, h]);
    }
    for i in 0..segs {
        let j = (i + 1) % segs;
        let ob0 = (i * 4) as u32;
        let ot0 = ob0 + 1;
        let ib0 = ob0 + 2;
        let it0 = ob0 + 3;
        let ob1 = (j * 4) as u32;
        let ot1 = ob1 + 1;
        let ib1 = ob1 + 2;
        let it1 = ob1 + 3;
        indices.push([ob0, ob1, ot1]);
        indices.push([ob0, ot1, ot0]);
        indices.push([ib0, it1, ib1]);
        indices.push([ib0, it0, it1]);
        indices.push([ot0, ot1, it1]);
        indices.push([ot0, it1, it0]);
        indices.push([ob0, ib1, ob1]);
        indices.push([ob0, ib0, ib1]);
    }
    let eccentric = TriMesh::from_indexed(positions, indices).expect("eccentric tube");
    let (prev_ecc, _) = preview_cut_lip_groove(&eccentric, &plane, &opts.lip_groove);
    let Some(JointPreview::LipAndGroove { loops, .. }) = prev_ecc else {
        panic!("eccentric tube should still preview lip on its thick side");
    };
    assert!(!loops.is_empty());
    // Every preview point must lie where local wall thickness T = d_out + d_h >= ~1.6 mm
    // (staying completely clear of the 1.2 mm thin +X side).
    let min_wall = loops
        .iter()
        .flatten()
        .map(|p| {
            let d_out = r_out - (p[0] * p[0] + p[1] * p[1]).sqrt();
            let d_in = ((p[0] - cx_in) * (p[0] - cx_in) + p[1] * p[1]).sqrt() - r_in;
            d_out + d_in
        })
        .fold(f32::INFINITY, f32::min);
    assert!(
        min_wall >= 1.45,
        "lip preview entered thin region under 1.6 mm (min local wall={min_wall:.3} mm)"
    );
    let max_x = loops
        .iter()
        .flatten()
        .map(|p| p[0])
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        max_x < 14.5,
        "lip preview should stay clear of the 1.2 mm thin (+X) side, got max_x={max_x}"
    );
    let res_ecc = split_mesh_by_plane(&eccentric, &plane, &opts).expect("eccentric split");
    assert!(res_ecc.joint_summary.is_some());
    assert!(res_ecc.positive.is_some());
    assert!(res_ecc.negative.is_some());
}

#[test]
fn split_lip_groove_half_lap_solid_box_watertight_and_exact_volume() {
    let b = box_mesh(40.0, 20.0, 20.0).expect("solid box");
    let plane = CutPlane::from_world_axis(CutAxis::Z, 10.0);
    let opts = CutOptions {
        keep: CutKeep::Both,
        joint_mode: CutJointMode::LipAndGroove,
        lip_groove: LipGrooveOptions {
            style: LipGrooveStyle::HalfLap,
            height_mm: 4.0,
            tolerance_mm: 0.0,
            lip_side: PinSide::Negative,
            step_angle_deg: 0.0,
            ..LipGrooveOptions::default()
        },
        auto_repair: false,
        ..CutOptions::default()
    };
    let (prev, note) = preview_cut_lip_groove(&b, &plane, &opts.lip_groove);
    assert!(matches!(prev, Some(JointPreview::Castellated { tooth_count: 2, .. })), "note={note:?}");

    let res = split_mesh_by_plane(&b, &plane, &opts).expect("half-lap split");
    let pos_out = res.positive.expect("pos");
    let neg_out = res.negative.expect("neg");
    assert!(pos_out.report.is_watertight_manifold(), "pos: {:?}", pos_out.report);
    assert!(neg_out.report.is_watertight_manifold(), "neg: {:?}", neg_out.report);
    assert_eq!(res.joint_summary.as_deref(), Some("half-lap stair"));
    // Exact zero-tolerance volume conservation (one-sided 50/50 stair: Z spans 8..12).
    assert!(
        (pos_out.mesh.volume_mm3 + neg_out.mesh.volume_mm3 - b.volume_mm3).abs() < 1.0,
        "half-lap vol sum {} != {}",
        pos_out.mesh.volume_mm3 + neg_out.mesh.volume_mm3,
        b.volume_mm3
    );
    assert!((neg_out.mesh.bounds[1][2] - 12.0).abs() < 1e-2);
    assert!((pos_out.mesh.bounds[0][2] - 8.0).abs() < 1e-2);

    // With positive tolerance, leaves clean clearance and stays watertight.
    let tol_opts = CutOptions {
        lip_groove: LipGrooveOptions {
            tolerance_mm: 0.25,
            step_angle_deg: 90.0,
            lip_side: PinSide::Positive,
            ..opts.lip_groove
        },
        ..opts
    };
    let res_tol = split_mesh_by_plane(&b, &plane, &tol_opts).expect("half-lap tol split");
    let pos_t = res_tol.positive.expect("pos tol");
    let neg_t = res_tol.negative.expect("neg tol");
    assert!(pos_t.report.is_watertight_manifold(), "pos_t: {:?}", pos_t.report);
    assert!(neg_t.report.is_watertight_manifold(), "neg_t: {:?}", neg_t.report);
    assert!(pos_t.mesh.volume_mm3 + neg_t.mesh.volume_mm3 < b.volume_mm3);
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
    if let Some(part) = job.part_mut(pid) {
        part.quoting.amt_blast = true;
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
        let q = job.effective_instance_quoting(inst).expect("quoting");
        assert!(q.amt_blast, "split part should inherit existing quoting");
        assert!(
            q.cut_and_glued,
            "split part should automatically enable cut_and_glued"
        );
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
            draft_deg: 3.0,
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
