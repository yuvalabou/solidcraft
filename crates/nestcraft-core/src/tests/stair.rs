use super::*;
use crate::model::{BuildJob, MachineProfile, TriMesh, transform_from_translation_euler_deg};

fn unit_cube_mesh(size: f32) -> std::sync::Arc<TriMesh> {
    let s = size;
    let positions = vec![
        [0.0, 0.0, 0.0],
        [s, 0.0, 0.0],
        [s, s, 0.0],
        [0.0, s, 0.0],
        [0.0, 0.0, s],
        [s, 0.0, s],
        [s, s, s],
        [0.0, s, s],
    ];
    let indices = vec![
        // Bottom (-Z)
        [0, 2, 1],
        [0, 3, 2],
        // Top (+Z)
        [4, 5, 6],
        [4, 6, 7],
        // Front (-Y)
        [0, 1, 5],
        [0, 5, 4],
        // Back (+Y)
        [2, 3, 7],
        [2, 7, 6],
        // Left (-X)
        [0, 4, 7],
        [0, 7, 3],
        // Right (+X)
        [1, 2, 6],
        [1, 6, 5],
    ];
    std::sync::Arc::new(TriMesh::from_indexed(positions, indices).expect("valid cube"))
}

#[test]
fn axis_aligned_cube_has_zero_stair_faces() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Cube", unit_cube_mesh(20.0));
    job.add_instance(pid, transform_from_translation_euler_deg([10.0, 10.0, 0.0], [0.0, 0.0, 0.0]))
        .expect("instance");

    let rep = analyze_stair_stepping(&job, StairConfig::default(), None);
    assert_eq!(rep.total_stair_tris, 0);
    assert_eq!(rep.affected_part_count, 0);
    assert!(rep.faces.is_empty());
    assert!(rep.worst_angle_deg.is_none());
    assert_eq!(rep.parts.len(), 1);
    assert_eq!(rep.parts[0].total_tri_count, 12);
}

#[test]
fn tilted_cube_flags_top_and_bottom_faces_with_expected_step_width() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Cube", unit_cube_mesh(20.0));
    job.add_instance(
        pid,
        transform_from_translation_euler_deg([10.0, 10.0, 10.0], [10.0, 0.0, 0.0]),
    )
    .expect("instance");

    let cfg = StairConfig {
        min_angle_deg: 1.0,
        max_angle_deg: 25.0,
        layer_thickness_mm: 0.10,
        direction: StairDirection::Both,
    };
    let rep = analyze_stair_stepping(&job, cfg, None);

    // Top (+Z tilted 10 deg) and bottom (-Z tilted 10 deg) = 4 triangles; 4 sides are 80 deg or 90 deg.
    assert_eq!(rep.total_stair_tris, 4);
    assert_eq!(rep.affected_part_count, 1);
    let worst = rep.worst_angle_deg.expect("worst angle");
    assert!((worst - 10.0).abs() < 0.05, "expected ~10 deg, got {worst}");
    let expected_step = 0.10 / 10.0_f32.to_radians().tan();
    assert!(
        (rep.max_step_width_mm - expected_step).abs() < 0.01,
        "expected ~{expected_step:.3} mm, got {:.3} mm",
        rep.max_step_width_mm
    );
    // 2 of 6 equal faces = 33.33% area
    assert!((rep.stair_area_pct - 33.333).abs() < 0.2);
}

#[test]
fn upskin_and_downskin_filters_split_faces_including_mirrored_transform() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Cube", unit_cube_mesh(20.0));
    let mut tr = transform_from_translation_euler_deg([10.0, 10.0, 10.0], [12.0, 0.0, 0.0]);
    // Mirror along X (negative determinant)
    tr[0][0] = -tr[0][0];
    tr[0][1] = -tr[0][1];
    tr[0][2] = -tr[0][2];
    job.add_instance(pid, tr).expect("instance");

    let up = analyze_stair_stepping(
        &job,
        StairConfig {
            direction: StairDirection::Upskin,
            ..StairConfig::default()
        },
        None,
    );
    let down = analyze_stair_stepping(
        &job,
        StairConfig {
            direction: StairDirection::Downskin,
            ..StairConfig::default()
        },
        None,
    );
    assert_eq!(up.total_stair_tris, 2);
    assert_eq!(down.total_stair_tris, 2);
    assert!(up.faces.iter().all(|f| f.normal[2] > 0.0));
    assert!(down.faces.iter().all(|f| f.normal[2] < 0.0));
}

#[test]
fn selected_filter_restricts_analysis_scope() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Cube", unit_cube_mesh(20.0));
    let a = job
        .add_instance(
            pid,
            transform_from_translation_euler_deg([10.0, 10.0, 10.0], [15.0, 0.0, 0.0]),
        )
        .expect("a");
    let b = job
        .add_instance(
            pid,
            transform_from_translation_euler_deg([50.0, 10.0, 10.0], [15.0, 0.0, 0.0]),
        )
        .expect("b");

    let mut filter = HashSet::new();
    filter.insert(a);
    let rep = analyze_stair_stepping(&job, StairConfig::default(), Some(&filter));
    assert_eq!(rep.parts.len(), 1);
    assert_eq!(rep.parts[0].instance_id, a);
    assert_ne!(rep.parts[0].instance_id, b);
    assert_eq!(rep.total_stair_tris, 4);
}

#[test]
fn hostile_config_values_clamp_safely() {
    let cfg = StairConfig {
        min_angle_deg: f32::NAN,
        max_angle_deg: f32::INFINITY,
        layer_thickness_mm: -5.0,
        direction: StairDirection::Both,
    }
    .sanitized();
    assert!(cfg.min_angle_deg.is_finite() && cfg.min_angle_deg >= 0.1);
    assert!(cfg.max_angle_deg.is_finite() && cfg.max_angle_deg > cfg.min_angle_deg);
    assert!(cfg.layer_thickness_mm.is_finite() && cfg.layer_thickness_mm >= 0.02);

    let c_nan = stair_rgba(f32::NAN);
    assert_eq!(c_nan, stair_rgba(0.0));
}
