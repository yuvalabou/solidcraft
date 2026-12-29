use super::*;
use crate::model::{MachineProfile, transform_from_translation_euler_deg};

fn make_box(dx: f32, dy: f32, dz: f32) -> Arc<TriMesh> {
    let positions = vec![
        [0.0, 0.0, 0.0],
        [dx, 0.0, 0.0],
        [dx, dy, 0.0],
        [0.0, dy, 0.0],
        [0.0, 0.0, dz],
        [dx, 0.0, dz],
        [dx, dy, dz],
        [0.0, dy, dz],
    ];
    let indices = vec![
        [0, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [2, 3, 7],
        [2, 7, 6],
        [1, 2, 6],
        [1, 6, 5],
        [3, 0, 4],
        [3, 4, 7],
    ];
    Arc::new(TriMesh::from_indexed(positions, indices).unwrap())
}

#[test]
fn template_resolves_serial_padding_and_tokens() {
    let tpl = LabelTemplate {
        pattern: "{part}-{serial:04}-#{id}".to_owned(),
        serial_start: 10,
        serial_step: 5,
        serial_padding: 2,
    };
    assert!(tpl.has_serial_token());
    assert_eq!(tpl.resolve(0, "Bracket", InstanceId(7)), "Bracket-0010-#7");
    assert_eq!(tpl.resolve(1, "Bracket", InstanceId(8)), "Bracket-0015-#8");

    let plain = LabelTemplate {
        pattern: "REV-B".to_owned(),
        ..Default::default()
    };
    assert!(!plain.has_serial_token());
    assert_eq!(plain.resolve(3, "Bracket", InstanceId(1)), "REV-B");

    let date_tpl = LabelTemplate {
        pattern: "{DATE}".to_owned(),
        ..Default::default()
    };
    assert!(!date_tpl.has_serial_token());
    let resolved_date = date_tpl.resolve(0, "Bracket", InstanceId(1));
    let b = resolved_date.as_bytes();
    assert_eq!(b.len(), 10, "expected ISO 8601 YYYY-MM-DD, got {resolved_date}");
    assert_eq!(b[4], b'-');
    assert_eq!(b[7], b'-');
    assert!(
        b[..4].iter().all(u8::is_ascii_digit)
            && b[5..7].iter().all(u8::is_ascii_digit)
            && b[8..10].iter().all(u8::is_ascii_digit),
        "expected ISO 8601 digits, got {resolved_date}"
    );
}

#[test]
fn batch_serial_labeling_forks_shared_prototypes_and_extrudes_cleanly() {
    let ttf = include_bytes!("../../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Plate", make_box(40.0, 20.0, 10.0));
    let i1 = job.add_instance(pid, transform_from_translation_euler_deg([0.0, 0.0, 0.0], [0.0; 3])).unwrap();
    let i2 = job.add_instance(pid, transform_from_translation_euler_deg([50.0, 0.0, 0.0], [0.0; 3])).unwrap();
    let i3 = job.add_instance(pid, transform_from_translation_euler_deg([100.0, 0.0, 0.0], [0.0; 3])).unwrap();

    let cfg = LabelConfig {
        template: LabelTemplate {
            pattern: "A-{serial:02}".to_owned(),
            serial_start: 1,
            serial_step: 1,
            serial_padding: 2,
        },
        operation: LabelOperation::Extrude {
            fast_shell_merge: false,
        },
        height_mm: 6.0,
        depth_mm: 0.8,
        placement: LabelPlacement::GlobalSide(GlobalAxisSide::PosZ),
        ..Default::default()
    };

    let summary = apply_labels_to_instances(&mut job, &[i1, i2], &cfg, Some(ttf)).unwrap();
    assert_eq!(summary.labeled_count, 2);
    assert_eq!(summary.applied_texts, vec!["A-01", "A-02"]);

    let p1 = job.instances.iter().find(|i| i.id == i1).unwrap().part_id;
    let p2 = job.instances.iter().find(|i| i.id == i2).unwrap().part_id;
    let p3 = job.instances.iter().find(|i| i.id == i3).unwrap().part_id;
    assert_ne!(p1, p3, "labeled instance must fork from unselected sibling");
    assert_ne!(p1, p2, "different serials must have distinct prototypes");

    // Unselected i3 remains untouched at Z = 10.0 mm
    assert!((job.part(p3).unwrap().mesh.bounds[1][2] - 10.0).abs() < 1e-3);
    // Labeled i1 and i2 protrude to Z = 10.8 mm
    assert!((job.part(p1).unwrap().mesh.bounds[1][2] - 10.8).abs() < 0.05);
    assert!((job.part(p2).unwrap().mesh.bounds[1][2] - 10.8).abs() < 0.05);
}

#[test]
fn subtract_label_engraves_cavity_into_top_face() {
    let ttf = include_bytes!("../../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Block", make_box(40.0, 20.0, 10.0));
    let orig_vol = job.part(pid).unwrap().mesh.volume_mm3;
    let iid = job.add_instance(pid, transform_from_translation_euler_deg([0.0, 0.0, 0.0], [0.0; 3])).unwrap();

    let cfg = LabelConfig {
        template: LabelTemplate {
            pattern: "I1".to_owned(),
            ..Default::default()
        },
        operation: LabelOperation::Subtract,
        height_mm: 6.0,
        depth_mm: 1.0,
        placement: LabelPlacement::GlobalSide(GlobalAxisSide::PosZ),
        ..Default::default()
    };

    let summary = apply_labels_to_instances(&mut job, &[iid], &cfg, Some(ttf)).unwrap();
    assert_eq!(summary.labeled_count, 1);
    let new_mesh = &job.part(pid).unwrap().mesh;
    assert!(
        new_mesh.volume_mm3 < orig_vol - 1.0,
        "engraved volume {} should be strictly less than original {}",
        new_mesh.volume_mm3,
        orig_vol
    );
    // Bounds stay within original 10.0 mm height (recessed, not protruding)
    assert!((new_mesh.bounds[1][2] - 10.0).abs() < 0.05);
}

fn make_cylinder(radius: f32, height: f32, segments: usize) -> Arc<TriMesh> {
    let mut positions = Vec::with_capacity(segments * 2 + 2);
    let mut indices = Vec::with_capacity(segments * 4);
    // Center vertices: 0 = bottom center, 1 = top center
    positions.push([0.0, 0.0, 0.0]);
    positions.push([0.0, 0.0, height]);
    for i in 0..segments {
        let ang = (i as f32 / segments as f32) * std::f32::consts::TAU;
        let x = radius * ang.cos();
        let y = radius * ang.sin();
        positions.push([x, y, 0.0]);
        positions.push([x, y, height]);
    }
    for i in 0..segments {
        let next = (i + 1) % segments;
        let b0 = (2 + i * 2) as u32;
        let t0 = (3 + i * 2) as u32;
        let b1 = (2 + next * 2) as u32;
        let t1 = (3 + next * 2) as u32;
        // Bottom cap (-Z)
        indices.push([0, b1, b0]);
        // Top cap (+Z)
        indices.push([1, t0, t1]);
        // Side wall (outward)
        indices.push([b0, b1, t1]);
        indices.push([b0, t1, t0]);
    }
    Arc::new(TriMesh::from_indexed(positions, indices).unwrap())
}

#[test]
fn arc_label_subtracts_coradially_from_cylinder_end_cap() {
    let ttf = include_bytes!("../../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Cyl", make_cylinder(22.0, 10.0, 48));
    let orig_vol = job.part(pid).unwrap().mesh.volume_mm3;
    let iid = job
        .add_instance(pid, transform_from_translation_euler_deg([0.0; 3], [0.0; 3]))
        .unwrap();

    let cfg = LabelConfig {
        template: LabelTemplate {
            pattern: "TOP-ARC".to_owned(),
            ..Default::default()
        },
        operation: LabelOperation::Subtract,
        height_mm: 4.0,
        depth_mm: 0.8,
        placement: LabelPlacement::GlobalSide(GlobalAxisSide::PosZ),
        conform: LabelConform::Arc {
            radius_mm: 14.0,
            direction: ArcDirection::Top,
            center_at_anchor: true,
            cylinder_center_world: None,
        },
        ..Default::default()
    };

    let preview = build_label_preview_mesh_world(&job, iid, "TOP-ARC", &cfg, Some(ttf)).unwrap();
    assert!(analyze_mesh(&preview).is_watertight_manifold());
    // Every preview vertex should sit in the annular band around R = 14 mm (14 ± ~2.5 mm)
    for &[x, y, _] in &preview.positions {
        let r = (x * x + y * y).sqrt();
        assert!(
            (r - 14.0).abs() < 3.0,
            "coradial arc vertex radius {r} should be near 14.0 mm"
        );
    }

    // Also verify Bottom arc direction is watertight
    let mut cfg_bot = cfg.clone();
    cfg_bot.conform = LabelConform::Arc {
        radius_mm: 14.0,
        direction: ArcDirection::Bottom,
        center_at_anchor: true,
        cylinder_center_world: None,
    };
    let preview_bot =
        build_label_preview_mesh_world(&job, iid, "BOT-ARC", &cfg_bot, Some(ttf)).unwrap();
    assert!(analyze_mesh(&preview_bot).is_watertight_manifold());

    let summary = apply_labels_to_instances(&mut job, &[iid], &cfg, Some(ttf)).unwrap();
    assert_eq!(summary.labeled_count, 1);
    let new_mesh = &job.part(pid).unwrap().mesh;
    assert!(
        new_mesh.volume_mm3 < orig_vol - 1.0,
        "subtracted arc volume {} should be strictly less than original {}",
        new_mesh.volume_mm3,
        orig_vol
    );
    assert!((new_mesh.bounds[1][2] - 10.0).abs() < 0.05);
}

#[test]
fn convex_and_concave_cylinder_labels_conform_and_apply() {
    let ttf = include_bytes!("../../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let r_cyl = 20.0_f32;
    let pid = job.add_part("Pipe", make_cylinder(r_cyl, 30.0, 64));
    let iid = job
        .add_instance(pid, transform_from_translation_euler_deg([0.0; 3], [0.0; 3]))
        .unwrap();

    // Convex wrap around cylinder (+X side, Horizontal) with normal offset
    let cfg_convex = LabelConfig {
        template: LabelTemplate {
            pattern: "CYL-20".to_owned(),
            ..Default::default()
        },
        operation: LabelOperation::Extrude {
            fast_shell_merge: false,
        },
        height_mm: 5.0,
        depth_mm: 0.8,
        offset_n_mm: 0.0,
        placement: LabelPlacement::GlobalSide(GlobalAxisSide::PosX),
        conform: LabelConform::ConvexCylinder {
            radius_mm: r_cyl,
            axis: CylinderWrapAxis::Horizontal,
        },
        ..Default::default()
    };

    let preview =
        build_label_preview_mesh_world(&job, iid, "CYL-20", &cfg_convex, Some(ttf)).unwrap();
    assert!(analyze_mesh(&preview).is_watertight_manifold());
    let max_r = preview
        .positions
        .iter()
        .map(|&[x, y, _]| (x * x + y * y).sqrt())
        .fold(0.0_f32, f32::max);
    assert!(
        (max_r - (r_cyl + 0.8)).abs() < 0.15,
        "convex wrapped outer radius {max_r} should match R + depth ({})",
        r_cyl + 0.8
    );

    // Check normal offset shifts outer radius outward by +1.5 mm
    let mut cfg_offset = cfg_convex.clone();
    cfg_offset.offset_n_mm = 1.5;
    let preview_off =
        build_label_preview_mesh_world(&job, iid, "CYL-20", &cfg_offset, Some(ttf)).unwrap();
    let max_r_off = preview_off
        .positions
        .iter()
        .map(|&[x, y, _]| (x * x + y * y).sqrt())
        .fold(0.0_f32, f32::max);
    assert!(
        (max_r_off - (r_cyl + 0.8 + 1.5)).abs() < 0.15,
        "offset outer radius {max_r_off} should match R + depth + offset_n"
    );

    // Check Concave wrap (including vertical axis and hostile small radius clamping)
    let cfg_concave = LabelConfig {
        template: LabelTemplate {
            pattern: "BORE".to_owned(),
            ..Default::default()
        },
        operation: LabelOperation::Extrude {
            fast_shell_merge: false,
        },
        height_mm: 4.0,
        depth_mm: 0.8,
        placement: LabelPlacement::GlobalSide(GlobalAxisSide::PosX),
        conform: LabelConform::ConcaveCylinder {
            radius_mm: 12.0,
            axis: CylinderWrapAxis::Vertical,
        },
        ..Default::default()
    };
    let preview_concave =
        build_label_preview_mesh_world(&job, iid, "BORE", &cfg_concave, Some(ttf)).unwrap();
    assert!(analyze_mesh(&preview_concave).is_watertight_manifold());

    // Apply convex extrude to the cylinder
    let summary = apply_labels_to_instances(&mut job, &[iid], &cfg_convex, Some(ttf)).unwrap();
    assert_eq!(summary.labeled_count, 1);
    let new_mesh = &job.part(pid).unwrap().mesh;
    assert!(
        new_mesh.bounds[1][0] > r_cyl + 0.5,
        "extruded convex label should protrude past cylinder X={r_cyl}, got {}",
        new_mesh.bounds[1][0]
    );
}

#[test]
fn project_to_surface_conforms_to_curved_cylinder() {
    let ttf = include_bytes!("../../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let r_cyl = 20.0_f32;
    let pid = job.add_part("Curved", make_cylinder(r_cyl, 30.0, 64));
    let orig_vol = job.part(pid).unwrap().mesh.volume_mm3;
    let iid = job
        .add_instance(pid, transform_from_translation_euler_deg([0.0; 3], [0.0; 3]))
        .unwrap();

    let cfg = LabelConfig {
        template: LabelTemplate {
            pattern: "PROJ-1".to_owned(),
            ..Default::default()
        },
        operation: LabelOperation::Extrude {
            fast_shell_merge: false,
        },
        height_mm: 5.0,
        depth_mm: 0.8,
        placement: LabelPlacement::GlobalSide(GlobalAxisSide::PosX),
        conform: LabelConform::ProjectToSurface,
        ..Default::default()
    };

    let preview = build_label_preview_mesh_world(&job, iid, "PROJ-1", &cfg, Some(ttf)).unwrap();
    assert!(analyze_mesh(&preview).is_watertight_manifold());

    // Verify vertices follow the curved cylinder surface rather than lying on a flat X = 20 plane:
    // near the Y ends of the text, X should drop noticeably below R = 20 mm.
    let min_x = preview
        .positions
        .iter()
        .map(|p| p[0])
        .fold(f32::INFINITY, f32::min);
    assert!(
        min_x < r_cyl - 1.0,
        "projected text should curve inward along cylinder (min_x={min_x}, R={r_cyl})"
    );

    // Apply Extrude
    let summary = apply_labels_to_instances(&mut job, &[iid], &cfg, Some(ttf)).unwrap();
    assert_eq!(summary.labeled_count, 1);
    assert!(job.part(pid).unwrap().mesh.volume_mm3 > orig_vol + 1.0);
}

#[test]
fn detect_cylinder_and_arc_center_around_picked_cylinder() {
    let ttf = include_bytes!("../../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
    // Build an off-center cylinder at (15, -8, 0..12) with R = 12 mm
    let base_cyl = make_cylinder(12.0, 12.0, 48);
    let shifted_pos: Vec<[f32; 3]> = base_cyl
        .positions
        .iter()
        .map(|&[x, y, z]| [x + 15.0, y - 8.0, z])
        .collect();
    let cyl_mesh = Arc::new(TriMesh::from_indexed(shifted_pos, base_cyl.indices.clone()).unwrap());

    // 1. Detect from a cylindrical side-wall triangle (normal perpendicular to Z)
    let side_tri = cyl_mesh
        .tri_normals
        .iter()
        .position(|n| n[2].abs() < 0.2)
        .unwrap();
    let side_det = crate::measure::detect_cylinder_at_triangle(
        &cyl_mesh,
        side_tri,
        cyl_mesh.positions[cyl_mesh.indices[side_tri][0] as usize],
    )
    .expect("should detect cylinder from side wall");
    assert!((side_det.radius_mm - 12.0).abs() < 0.2, "got R={}", side_det.radius_mm);
    assert!((side_det.center[0] - 15.0).abs() < 0.2);
    assert!((side_det.center[1] - (-8.0)).abs() < 0.2);

    // 2. Detect from the flat top cap triangle (fallback to circular feature edge)
    let top_tri = cyl_mesh
        .tri_normals
        .iter()
        .position(|n| n[2] > 0.99)
        .unwrap();
    let cap_det = crate::measure::detect_cylinder_at_triangle(
        &cyl_mesh,
        top_tri,
        [15.0 + 11.5, -8.0, 12.0],
    )
    .expect("should detect cylinder from flat circular cap");
    assert!((cap_det.radius_mm - 12.0).abs() < 0.2, "got R={}", cap_det.radius_mm);
    assert!((cap_det.center[0] - 15.0).abs() < 0.2);
    assert!((cap_det.center[1] - (-8.0)).abs() < 0.2);

    // 3. Use detected cylinder center as Arc center on a larger plate (+Z plane)
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Flange", make_box(60.0, 60.0, 10.0));
    let iid = job
        .add_instance(pid, transform_from_translation_euler_deg([0.0; 3], [0.0; 3]))
        .unwrap();

    let cfg = LabelConfig {
        template: LabelTemplate {
            pattern: "RING".to_owned(),
            ..Default::default()
        },
        operation: LabelOperation::Subtract,
        height_mm: 3.5,
        depth_mm: 0.6,
        rotation_deg: 90.0,
        placement: LabelPlacement::GlobalSide(GlobalAxisSide::PosZ),
        conform: LabelConform::Arc {
            radius_mm: 15.0,
            direction: ArcDirection::Top,
            center_at_anchor: true,
            cylinder_center_world: Some(side_det.center),
        },
        ..Default::default()
    };

    let preview = build_label_preview_mesh_world(&job, iid, "RING", &cfg, Some(ttf)).unwrap();
    assert!(analyze_mesh(&preview).is_watertight_manifold());
    for &[x, y, _] in &preview.positions {
        let r = ((x - 15.0).powi(2) + (y - (-8.0)).powi(2)).sqrt();
        assert!(
            (r - 15.0).abs() < 2.5,
            "arc vertex ({x}, {y}) should orbit picked cylinder center (15, -8) at R≈15, got r={r}"
        );
    }
}
