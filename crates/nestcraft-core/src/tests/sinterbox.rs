use super::*;
use crate::manifold::analyze_mesh;
use crate::model::{MachineProfile, transform_from_translation_euler_deg};

fn make_box_mesh(dx: f32, dy: f32, dz: f32) -> Arc<TriMesh> {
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
        [1, 2, 6],
        [1, 6, 5],
        [2, 3, 7],
        [2, 7, 6],
        [3, 0, 4],
        [3, 4, 7],
    ];
    Arc::new(TriMesh::from_indexed(positions, indices).expect("valid box"))
}

#[test]
fn recommended_window_and_bar_thickness_rules() {
    assert!((recommended_window_size_mm(6.0) - 4.0).abs() < 1e-4);
    assert!(window_exceeds_safe_limit(4.5, 6.0));
    assert!(!window_exceeds_safe_limit(4.0, 6.0));

    assert!((recommended_bar_thickness_mm(3.0) - 0.80).abs() < 1e-4);
    assert!((recommended_bar_thickness_mm(4.0) - 0.80).abs() < 1e-4);
    assert!((recommended_bar_thickness_mm(6.0) - 0.90).abs() < 1e-4);
    assert!((recommended_bar_thickness_mm(8.0) - 1.00).abs() < 1e-4);
    assert!((recommended_bar_thickness_mm(12.0) - 1.00).abs() < 1e-4);
}

#[test]
fn box_sinterbox_is_watertight_manifold_with_and_without_label() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let p = job.add_part("Clip", make_box_mesh(12.0, 8.0, 6.0));
    let i1 = job
        .add_instance(p, transform_from_translation_euler_deg([20.0, 20.0, 0.0], [0.0, 0.0, 0.0]))
        .expect("i1");
    let i2 = job
        .add_instance(p, transform_from_translation_euler_deg([38.0, 20.0, 0.0], [0.0, 0.0, 0.0]))
        .expect("i2");

    let mut cfg = SinterboxConfig {
        shape: CageShape::Box,
        inner_clearance_mm: 2.5,
        window_size_mm: 4.0,
        bar_thickness_mm: 0.8,
        label_enabled: false,
        ..Default::default()
    };
    let (mesh_unlabeled, _) = generate_sinterbox_mesh(&job, &[i1, i2], &cfg, None).expect("unlabeled");
    let rep0 = analyze_mesh(&mesh_unlabeled);
    assert!(rep0.is_watertight_manifold(), "unlabeled manifold: {rep0:?}");

    cfg.label_enabled = true;
    cfg.label_text = "ABOPQR80-CLIP".to_owned();
    let (mesh_fallback, _) = generate_sinterbox_mesh(&job, &[i1, i2], &cfg, None).expect("fallback label");
    let rep1 = analyze_mesh(&mesh_fallback);
    assert!(rep1.is_watertight_manifold(), "fallback labeled manifold: {rep1:?}");

    let ttf = include_bytes!("../../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
    cfg.label_text = "ABOPQR80abdegopq-123".to_owned();
    let (mesh_ttf, _) = generate_sinterbox_mesh(&job, &[i1, i2], &cfg, Some(ttf)).expect("ttf label");
    let rep2 = analyze_mesh(&mesh_ttf);
    assert!(rep2.is_watertight_manifold(), "ttf labeled manifold: {rep2:?}");
}

#[test]
fn all_ascii_printable_glyphs_triangulate_cleanly_in_plex_sans() {
    let ttf = include_bytes!("../../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let p = job.add_part("Wide", make_box_mesh(120.0, 30.0, 20.0));
    let i1 = job.add_instance_centered_on_floor(p).expect("i1");

    let ascii: String = ('!'..='~').collect();
    let cfg = SinterboxConfig {
        shape: CageShape::Box,
        inner_clearance_mm: 2.5,
        window_size_mm: 10.0,
        bar_thickness_mm: 1.0,
        label_enabled: true,
        label_text: ascii,
        ..Default::default()
    };
    let (mesh, _) = generate_sinterbox_mesh(&job, &[i1], &cfg, Some(ttf)).expect("ascii mesh");
    let rep = analyze_mesh(&mesh);
    assert!(rep.is_watertight_manifold(), "ascii ttf manifold: {rep:?}");
}

#[test]
fn tight_fit_sinterbox_carves_l_shape_and_is_watertight_manifold() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let p = job.add_part("Block", make_box_mesh(15.0, 15.0, 15.0));
    let i1 = job
        .add_instance(p, transform_from_translation_euler_deg([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]))
        .expect("i1");
    let i2 = job
        .add_instance(p, transform_from_translation_euler_deg([45.0, 0.0, 0.0], [0.0, 0.0, 0.0]))
        .expect("i2");
    let i3 = job
        .add_instance(p, transform_from_translation_euler_deg([0.0, 45.0, 0.0], [0.0, 0.0, 0.0]))
        .expect("i3");

    let ttf = include_bytes!("../../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
    let cfg_box = SinterboxConfig {
        shape: CageShape::Box,
        inner_clearance_mm: 2.5,
        window_size_mm: 10.0,
        bar_thickness_mm: 1.0,
        label_enabled: true,
        label_text: "L-BATCH".to_owned(),
        ..Default::default()
    };
    let cfg_tight = SinterboxConfig {
        shape: CageShape::TightFit,
        ..cfg_box.clone()
    };

    let (mesh_box, _) = generate_sinterbox_mesh(&job, &[i1, i2, i3], &cfg_box, Some(ttf)).expect("box");
    let (mesh_tight, _) = generate_sinterbox_mesh(&job, &[i1, i2, i3], &cfg_tight, Some(ttf)).expect("tight");

    let rep_tight = analyze_mesh(&mesh_tight);
    assert!(rep_tight.is_watertight_manifold(), "tight fit manifold: {rep_tight:?}");
    assert!(
        mesh_tight.volume_mm3 < mesh_box.volume_mm3 * 0.92,
        "expected TightFit volume ({}) < Box volume ({})",
        mesh_tight.volume_mm3,
        mesh_box.volume_mm3
    );
}

#[test]
fn tight_fit_connects_many_scattered_parts_fast_and_watertight() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let p = job.add_part("Cube", make_box_mesh(10.0, 10.0, 10.0));
    let mut ids = Vec::new();
    for &x in &[0.0_f32, 90.0] {
        for &y in &[0.0_f32, 90.0] {
            for &z in &[0.0_f32, 90.0] {
                let tr = transform_from_translation_euler_deg([x, y, z], [0.0, 0.0, 0.0]);
                ids.push(job.add_instance(p, tr).expect("corner cube"));
            }
        }
    }
    let cfg = SinterboxConfig {
        shape: CageShape::TightFit,
        inner_clearance_mm: 2.5,
        window_size_mm: 10.0,
        bar_thickness_mm: 1.0,
        label_enabled: false,
        ..Default::default()
    };
    let t0 = std::time::Instant::now();
    let (mesh, _) = generate_sinterbox_mesh(&job, &ids, &cfg, None).expect("tight fit");
    assert!(t0.elapsed().as_secs_f32() < 10.0, "tight fit too slow: {:?}", t0.elapsed());
    let rep = analyze_mesh(&mesh);
    assert!(rep.is_watertight_manifold(), "scattered tight fit manifold: {rep:?}");
}

#[test]
fn selects_largest_panel_automatically() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    // X-Y flat part -> TopPosZ should win
    let p_z = job.add_part("FlatXY", make_box_mesh(60.0, 40.0, 8.0));
    let iz = job.add_instance_centered_on_floor(p_z).expect("iz");
    let cfg = SinterboxConfig::default();
    let mz = preview_sinterbox_metrics(&job, &[iz], &cfg, None).expect("mz");
    assert_eq!(mz.chosen_panel, LabelPanel::TopPosZ);

    // X-Z tall wall -> FrontNegY should win
    let p_y = job.add_part("TallXZ", make_box_mesh(60.0, 8.0, 50.0));
    let iy = job.add_instance_centered_on_floor(p_y).expect("iy");
    let my = preview_sinterbox_metrics(&job, &[iy], &cfg, None).expect("my");
    assert_eq!(my.chosen_panel, LabelPanel::FrontNegY);

    // Y-Z tall wall -> RightPosX should win
    let p_x = job.add_part("TallYZ", make_box_mesh(8.0, 60.0, 50.0));
    let ix = job.add_instance_centered_on_floor(p_x).expect("ix");
    let mx = preview_sinterbox_metrics(&job, &[ix], &cfg, None).expect("mx");
    assert_eq!(mx.chosen_panel, LabelPanel::RightPosX);
}

#[test]
fn create_sinterbox_groups_parts_lifts_above_floor_and_roundtrips_nestc() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let p = job.add_part("Gear", make_box_mesh(10.0, 10.0, 6.0));
    let i1 = job
        .add_instance(p, transform_from_translation_euler_deg([20.0, 20.0, 0.0], [0.0, 0.0, 0.0]))
        .expect("i1");
    let i2 = job
        .add_instance(p, transform_from_translation_euler_deg([35.0, 20.0, 0.0], [0.0, 0.0, 0.0]))
        .expect("i2");

    let cfg = SinterboxConfig {
        shape: CageShape::Box,
        inner_clearance_mm: 2.5,
        window_size_mm: 4.0,
        bar_thickness_mm: 0.8,
        label_enabled: true,
        label_text: "Gear".to_owned(),
        ..Default::default()
    };

    let res = create_sinterbox(&mut job, &[i1, i2], &cfg, None).expect("created");
    assert!(res.lifted_z_mm > 3.0);
    assert!(job.is_instance_above_floor(res.cage_instance_id));
    assert_eq!(job.groups.len(), 1);
    for &id in &[i1, i2, res.cage_instance_id] {
        let inst = job.instances.iter().find(|i| i.id == id).expect("inst");
        assert_eq!(inst.group_id, Some(res.group_id));
    }

    let cage_inst = job.instances.iter().find(|i| i.id == res.cage_instance_id).expect("cage");
    assert!(cage_inst.transparent);

    let bytes = crate::io::nestc::write_nestc(&job).expect("write nestc");
    let loaded = crate::io::nestc::read_nestc(&bytes).expect("read nestc");
    assert_eq!(loaded.groups.len(), 1);
    assert_eq!(loaded.instances.len(), 3);
}

#[test]
fn duplicating_sinterbox_creates_separate_groups_and_preserves_transparency() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let p = job.add_part("Gear", make_box_mesh(10.0, 10.0, 6.0));
    let i1 = job
        .add_instance(p, transform_from_translation_euler_deg([20.0, 20.0, 0.0], [0.0, 0.0, 0.0]))
        .expect("i1");
    let i2 = job
        .add_instance(p, transform_from_translation_euler_deg([35.0, 20.0, 0.0], [0.0, 0.0, 0.0]))
        .expect("i2");
    let res = create_sinterbox(&mut job, &[i1, i2], &SinterboxConfig::default(), None).expect("created");
    let members = [i1, i2, res.cage_instance_id];

    // Duplicating the full sinterbox clones a new group per copy with transparent cage.
    let created = job
        .duplicate_instances_grid(&members, [3, 1, 1], [5.0, 0.0, 0.0], None)
        .expect("dup");
    assert_eq!(created.len(), 6);
    assert_eq!(job.groups.len(), 3);
    let summaries = job.sinterbox_group_summaries();
    assert_eq!(summaries.len(), 3);
    for copy in created.chunks_exact(3) {
        let gid = job.instance(copy[0]).expect("c0").group_id.expect("grouped");
        assert_ne!(gid, res.group_id);
        assert!(copy.iter().all(|&id| job.instance(id).expect("inst").group_id == Some(gid)));
        assert!(job.instance(copy[2]).expect("cage").transparent);
        assert_eq!(summaries.get(&gid).expect("summary").enclosed_count, 2);
    }

    // Duplicating only a subset of a group does not create a partial group.
    let single = job
        .duplicate_instances_grid(&[i1], [2, 1, 1], [5.0, 0.0, 0.0], None)
        .expect("single dup");
    assert_eq!(single.len(), 1);
    assert_eq!(job.groups.len(), 3);
    assert_eq!(job.instance(single[0]).expect("single").group_id, None);
}

#[test]
fn rejects_empty_or_invalid_inputs_without_panicking() {
    let job = BuildJob::new(MachineProfile::FormigaP110);
    let cfg = SinterboxConfig::default();
    assert!(analyze_sinterbox_inputs(&job, &[]).is_err());
    assert!(analyze_sinterbox_inputs(&job, &[InstanceId(999)]).is_err());

    let mut job2 = BuildJob::new(MachineProfile::FormigaP110);
    let p = job2.add_part("Cube", make_box_mesh(10.0, 10.0, 10.0));
    let iid = job2.add_instance_centered_on_floor(p).expect("iid");
    let bad = SinterboxConfig {
        window_size_mm: f32::NAN,
        ..cfg
    };
    assert!(generate_sinterbox_mesh(&job2, &[iid], &bad, None).is_err());
}
