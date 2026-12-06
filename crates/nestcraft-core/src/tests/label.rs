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
    assert!(tpl.varies_per_instance());
    assert_eq!(tpl.resolve(0, "Bracket", InstanceId(7)), "Bracket-0010-#7");
    assert_eq!(tpl.resolve(1, "Bracket", InstanceId(8)), "Bracket-0015-#8");

    let plain = LabelTemplate {
        pattern: "REV-B".to_owned(),
        ..Default::default()
    };
    assert!(!plain.has_serial_token());
    assert!(!plain.varies_per_instance());
    assert_eq!(plain.resolve(3, "Bracket", InstanceId(1)), "REV-B");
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
