use super::*;
use crate::model::{transform_from_translation_euler_deg, transform_point};
use crate::primitives::box_mesh;

fn assert_vec_close(a: [f32; 3], b: [f32; 3], tol: f32) {
    let d = ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
    assert!(d <= tol, "expected {a:?} ≈ {b:?} (dist={d} > {tol})");
}

#[test]
fn default_alignment_is_origin_to_origin() {
    assert_eq!(CompareAlignmentMode::default(), CompareAlignmentMode::OriginToOrigin);
}

#[test]
fn identical_meshes_origin_to_origin_have_zero_deviation() {
    let a = box_mesh(20.0, 10.0, 5.0).unwrap();
    let bvh_a = MeshBvh::build(&a);
    let bed_a = transform_from_translation_euler_deg([10.0, 20.0, 0.0], [0.0, 0.0, 0.0]);
    let bed_b = transform_from_translation_euler_deg([80.0, 50.0, 15.0], [0.0, 0.0, 45.0]);
    let (tf_a, tf_b) = resolve_compare_transforms(
        CompareAlignmentMode::OriginToOrigin,
        &a,
        &bed_a,
        &a,
        &bed_b,
        &[],
    );
    assert_eq!(tf_a, IDENTITY_TRANSFORM);
    assert_eq!(tf_b, IDENTITY_TRANSFORM);

    let rep = compare_meshes(
        &a,
        &bvh_a,
        tf_a,
        &a,
        tf_b,
        true,
        CompareAlignmentMode::OriginToOrigin,
        CompareConfig::default(),
    );
    assert!(rep.stats.max_abs_mm < 1e-4, "max_abs={}", rep.stats.max_abs_mm);
    assert!(rep.stats.rms_mm < 1e-4, "rms={}", rep.stats.rms_mm);
    assert!((rep.stats.within_tol_pct - 100.0).abs() < 1e-4);
}

#[test]
fn bbox_center_aligns_translated_box() {
    let a = box_mesh(10.0, 10.0, 10.0).unwrap();
    let shifted_tf = transform_from_translation_euler_deg([25.0, -10.0, 5.0], [0.0; 3]);
    let b = a.transformed(&shifted_tf).unwrap();
    let bvh_a = MeshBvh::build(&a);

    let (tf_a_orig, tf_b_orig) = resolve_compare_transforms(
        CompareAlignmentMode::OriginToOrigin,
        &a,
        &IDENTITY_TRANSFORM,
        &b,
        &IDENTITY_TRANSFORM,
        &[],
    );
    let rep_orig = compare_meshes(
        &a,
        &bvh_a,
        tf_a_orig,
        &b,
        tf_b_orig,
        true,
        CompareAlignmentMode::OriginToOrigin,
        CompareConfig::default(),
    );
    assert!(rep_orig.stats.max_abs_mm > 10.0);

    let (tf_a_bb, tf_b_bb) = resolve_compare_transforms(
        CompareAlignmentMode::BBoxCenter,
        &a,
        &IDENTITY_TRANSFORM,
        &b,
        &IDENTITY_TRANSFORM,
        &[],
    );
    let rep_bb = compare_meshes(
        &a,
        &bvh_a,
        tf_a_bb,
        &b,
        tf_b_bb,
        true,
        CompareAlignmentMode::BBoxCenter,
        CompareConfig::default(),
    );
    assert!(rep_bb.stats.max_abs_mm < 1e-3, "max_abs={}", rep_bb.stats.max_abs_mm);
}

#[test]
fn single_face_pair_aligns_normal_and_centroid() {
    let pair = FacePair {
        face_a: PickedFace {
            normal: [0.0, 0.0, 1.0],
            centroid: [10.0, 20.0, 30.0],
            tri_indices: vec![],
        },
        face_b: PickedFace {
            normal: [1.0, 0.0, 0.0],
            centroid: [5.0, 0.0, 0.0],
            tri_indices: vec![],
        },
        flip_normal: false,
    };
    let tf = solve_face_pairs_transform(&[pair]);
    let rotated_n = transform_point(&[
        [tf[0][0], tf[0][1], tf[0][2], 0.0],
        [tf[1][0], tf[1][1], tf[1][2], 0.0],
        [tf[2][0], tf[2][1], tf[2][2], 0.0],
    ], [1.0, 0.0, 0.0]);
    assert_vec_close(rotated_n, [0.0, 0.0, 1.0], 1e-4);
    assert_vec_close(transform_point(&tf, [5.0, 0.0, 0.0]), [10.0, 20.0, 30.0], 1e-4);
}

#[test]
fn flip_normal_mates_opposite_faces() {
    let pair = FacePair {
        face_a: PickedFace {
            normal: [0.0, 0.0, 1.0],
            centroid: [0.0, 0.0, 10.0],
            tri_indices: vec![],
        },
        face_b: PickedFace {
            normal: [0.0, 0.0, 1.0],
            centroid: [0.0, 0.0, 0.0],
            tri_indices: vec![],
        },
        flip_normal: true,
    };
    let tf = solve_face_pairs_transform(&[pair]);
    let rotated_n = transform_point(&[
        [tf[0][0], tf[0][1], tf[0][2], 0.0],
        [tf[1][0], tf[1][1], tf[1][2], 0.0],
        [tf[2][0], tf[2][1], tf[2][2], 0.0],
    ], [0.0, 0.0, 1.0]);
    assert_vec_close(rotated_n, [0.0, 0.0, -1.0], 1e-4);
    assert_vec_close(transform_point(&tf, [0.0, 0.0, 0.0]), [0.0, 0.0, 10.0], 1e-4);
}

#[test]
fn two_and_three_face_pairs_recover_rigid_transform() {
    let true_tf = transform_from_translation_euler_deg([15.0, -8.0, 22.0], [30.0, -45.0, 60.0]);
    let inv_true = invert_affine(&true_tf).unwrap();
    let lin = [
        [inv_true[0][0], inv_true[0][1], inv_true[0][2], 0.0],
        [inv_true[1][0], inv_true[1][1], inv_true[1][2], 0.0],
        [inv_true[2][0], inv_true[2][1], inv_true[2][2], 0.0],
    ];

    let make_pair = |pa: [f32; 3], na: [f32; 3]| FacePair {
        face_a: PickedFace { normal: na, centroid: pa, tri_indices: vec![] },
        face_b: PickedFace {
            normal: transform_point(&lin, na),
            centroid: transform_point(&inv_true, pa),
            tri_indices: vec![],
        },
        flip_normal: false,
    };

    let p0 = make_pair([0.0, 0.0, 10.0], [0.0, 0.0, 1.0]);
    let p1 = make_pair([20.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
    let p2 = make_pair([0.0, 15.0, 0.0], [0.0, 1.0, 0.0]);

    // 2 pairs: exact rotation + both plane offsets satisfied.
    let tf2 = solve_face_pairs_transform(&[p0.clone(), p1.clone()]);
    let q_z = transform_point(&tf2, p0.face_b.centroid);
    let q_x = transform_point(&tf2, p1.face_b.centroid);
    assert!((q_z[2] - 10.0).abs() < 1e-3, "z plane err: {q_z:?}");
    assert!((q_x[0] - 20.0).abs() < 1e-3, "x plane err: {q_x:?}");

    // 3 orthogonal pairs: exact full 6-DOF transform recovered.
    let tf3 = solve_face_pairs_transform(&[p0, p1, p2]);
    let test_pt = [7.0, -3.0, 11.0];
    assert_vec_close(
        transform_point(&tf3, transform_point(&inv_true, test_pt)),
        test_pt,
        1e-3,
    );
}

#[test]
fn degenerate_face_pairs_return_finite_transform() {
    let bad = FacePair {
        face_a: PickedFace { normal: [0.0, 0.0, 0.0], centroid: [0.0; 3], tri_indices: vec![] },
        face_b: PickedFace { normal: [f32::NAN, 0.0, 0.0], centroid: [0.0; 3], tri_indices: vec![] },
        flip_normal: false,
    };
    assert_eq!(solve_face_pairs_transform(&[bad]), IDENTITY_TRANSFORM);
}

#[test]
fn deviation_bands_and_signed_comparison() {
    assert_eq!(deviation_to_band(0.0, 0.15, 1.0), 6);
    assert_eq!(deviation_to_band(0.10, 0.15, 1.0), 6);
    assert_eq!(deviation_to_band(-0.10, 0.15, 1.0), 6);
    assert!(deviation_to_band(-0.8, 0.15, 1.0) < 6);
    assert!(deviation_to_band(0.8, 0.15, 1.0) > 6);
    assert_eq!(deviation_to_band(-5.0, 0.15, 1.0), 0);
    assert_eq!(deviation_to_band(5.0, 0.15, 1.0), (DEVIATION_BANDS - 1) as u8);

    let small = box_mesh(10.0, 10.0, 10.0).unwrap();
    let big = box_mesh(12.0, 12.0, 12.0).unwrap();
    let bvh_big = MeshBvh::build(&big);
    let bvh_small = MeshBvh::build(&small);

    // Small inside big -> negative signed distances.
    let rep_in = compare_meshes(
        &big,
        &bvh_big,
        IDENTITY_TRANSFORM,
        &small,
        IDENTITY_TRANSFORM,
        true,
        CompareAlignmentMode::BBoxCenter,
        CompareConfig::default(),
    );
    assert!(rep_in.stats.min_signed_mm < -0.5, "min={}", rep_in.stats.min_signed_mm);

    // Big outside small -> positive signed distances.
    let rep_out = compare_meshes(
        &small,
        &bvh_small,
        IDENTITY_TRANSFORM,
        &big,
        IDENTITY_TRANSFORM,
        true,
        CompareAlignmentMode::BBoxCenter,
        CompareConfig::default(),
    );
    assert!(rep_out.stats.max_signed_mm > 0.5, "max={}", rep_out.stats.max_signed_mm);
}

#[test]
fn bvh_closest_point_finds_exact_distance() {
    let bx = box_mesh(10.0, 10.0, 10.0).unwrap();
    let bvh = MeshBvh::build(&bx);
    let (pt, dist, _) = bvh.closest_point(&bx, [bx.bounds[1][0] + 3.0, 0.0, 0.0]).unwrap();
    assert!((dist - 3.0).abs() < 1e-4, "dist={dist}");
    assert!((pt[0] - bx.bounds[1][0]).abs() < 1e-4, "pt={pt:?}");
}
