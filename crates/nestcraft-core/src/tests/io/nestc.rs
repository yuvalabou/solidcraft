use std::io::Read as _;

use super::*;
use crate::model::{meshes_bit_equal, transform_from_translation_euler_deg};

fn write_legacy_v1_nestc(job: &BuildJob) -> Vec<u8> {
    let machine = job.machine.clone();
    let bed_origin = job.bed_origin;
    let parts = job
        .parts
        .iter()
        .map(|p| NestcPart {
            id: p.id.0,
            name: p.name.clone(),
            positions: p.mesh.positions.clone(),
            indices: p.mesh.indices.clone(),
            mesh_ref: None,
            default_constraint: p.default_constraint,
            quoting: p.quoting.clone(),
            detail_images: Vec::new(),
        })
        .collect();
    let groups = job
        .groups
        .iter()
        .map(|g| NestcGroup {
            id: g.id.0,
            name: g.name.clone(),
            hidden: g.hidden,
        })
        .collect();
    let instances = job
        .instances
        .iter()
        .map(|i| NestcInstance {
            id: i.id.0,
            part_id: i.part_id.0,
            transform: i.transform,
            constraint: i.constraint,
            locked: i.locked,
            hidden: i.hidden,
            transparent: i.transparent,
            color: i.color,
            group_id: i.group_id.map(|g| g.0),
            quoting: i.quoting.clone(),
        })
        .collect();
    let no_build_zone = job.no_build_zone.as_ref().map(|z| NestcNoBuildZone {
        name: z.name.clone(),
        positions: z.mesh.positions.clone(),
        indices: z.mesh.indices.clone(),
        mesh_ref: None,
        position: z.position,
        rotation_deg: z.rotation_deg,
        clearance_mm: z.clearance_mm,
        enabled: z.enabled,
        visible: z.visible,
        locked: z.locked,
    });
    let project = NestcProject {
        version: 1,
        studio: ProcessStudio::Sls,
        machine,
        clearance_mm: job.clearance_mm,
        wall_margin_mm: job.wall_margin_mm,
        min_z_mm: job.min_z_mm,
        bed_origin,
        material_id: job.material_id.clone(),
        metadata: job.metadata.clone(),
        parts,
        groups,
        instances,
        no_build_zone,
    };
    let json = serde_json::to_vec(&project).expect("serialize v1");
    let mut out = Cursor::new(Vec::new());
    {
        let mut zip = ZipWriter::new(&mut out);
        let opts = SimpleFileOptions::default()
        .compression_method(CompressionMethod::Deflated)
        .compression_level(Some(3));
        zip.start_file(PROJECT_ENTRY, opts).expect("start entry");
        zip.write_all(&json).expect("write json");
        zip.finish().expect("finish zip");
    }
    out.into_inner()
}

fn uv_sphere_mesh(radius: f32, rings: usize, sectors: usize, offset: [f32; 3]) -> Arc<TriMesh> {
    let mut positions = Vec::with_capacity((rings + 1) * sectors);
    let mut indices = Vec::with_capacity(rings * sectors * 2);
    for r in 0..=rings {
        let phi = std::f32::consts::PI * (r as f32) / (rings as f32);
        let (sp, cp) = phi.sin_cos();
        for s in 0..sectors {
            let theta = 2.0 * std::f32::consts::PI * (s as f32) / (sectors as f32);
            let (st, ct) = theta.sin_cos();
            positions.push([
                offset[0] + radius * sp * ct,
                offset[1] + radius * sp * st,
                offset[2] + radius * cp,
            ]);
        }
    }
    for r in 0..rings {
        for s in 0..sectors {
            let s_next = (s + 1) % sectors;
            let a = (r * sectors + s) as u32;
            let b = (r * sectors + s_next) as u32;
            let c = ((r + 1) * sectors + s) as u32;
            let d = ((r + 1) * sectors + s_next) as u32;
            indices.push([a, c, b]);
            indices.push([b, c, d]);
        }
    }
    Arc::new(TriMesh::from_indexed(positions, indices).expect("sphere mesh"))
}

#[test]
fn roundtrips_build_job_through_nestc() {
    let mesh = Arc::new(
        TriMesh::from_indexed(
            vec![[-0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
            vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
        )
        .expect("valid tet"),
    );
    let mut job = BuildJob::new(MachineProfile::FarsoonHT403P);
    job.min_z_mm = 3.0;
    job.wall_margin_mm = 8.0;
    let pid = job.add_part("tet", mesh.clone());
    let gid = job.create_group("Batch 1");
    let iid = job
        .add_instance(pid, transform_from_translation_euler_deg([10.0, 20.0, 3.0], [0.0, 0.0, 45.0]))
        .expect("placed");
    assert!(job.set_instance_group(iid, Some(gid)));
    job.no_build_zone = Some(NoBuildZone::new("Zone A", mesh.clone()));

    let bytes = write_nestc(&job).expect("write nestc");

    // Verify v2 ZIP layout: project.json has version == 2, no inline geometry, and meshes/*.nmesh entry.
    {
        let mut archive = ZipArchive::new(Cursor::new(&bytes)).expect("zip");
        let mut entry = archive.by_name(PROJECT_ENTRY).expect("project.json");
        let mut json_str = String::new();
        entry.read_to_string(&mut json_str).expect("read project.json");
        drop(entry);
        let parsed: NestcProject = serde_json::from_str(&json_str).expect("parse json");
        assert_eq!(parsed.version, 2);
        assert!(parsed.parts[0].positions.is_empty());
        assert!(parsed.parts[0].indices.is_empty());
        assert!(parsed.parts[0].mesh_ref.as_deref().is_some_and(|r| r.starts_with("meshes/")));
        let nmesh_count = (0..archive.len())
            .filter(|&idx| {
                archive
                    .name_for_index(idx)
                    .is_some_and(|r| r.is_ok_and(|n| n.starts_with("meshes/")))
            })
            .count();
        assert_eq!(nmesh_count, 1, "shared tet+NBZ mesh should be stored once");
    }

    let loaded = read_nestc(&bytes).expect("read nestc");
    assert_eq!(loaded.bed_origin, BedOrigin::Center);
    assert!((loaded.min_z_mm - 3.0).abs() < 1e-4);
    assert!((loaded.wall_margin_mm - 8.0).abs() < 1e-4);
    assert_eq!(loaded.parts.len(), 1);
    assert_eq!(loaded.groups.len(), 1);
    assert_eq!(loaded.instances.len(), 1);
    assert_eq!(loaded.instances[0].group_id, Some(gid));
    assert!(loaded.no_build_zone.is_some());
    assert!(meshes_bit_equal(&loaded.parts[0].mesh, &mesh));
}

#[test]
fn write_nestc_with_progress_reports_stages_and_roundtrips() {
    let mesh = Arc::new(
        TriMesh::from_indexed(
            vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
            vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
        )
        .expect("valid tet"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("tet", mesh);
    let _ = job.add_instance_centered_on_floor(pid).expect("placed");

    let updates = std::cell::RefCell::new(Vec::<(usize, usize, String)>::new());
    let bytes = write_nestc_with_progress(
        &job,
        Some(&|done, total, stage| {
            updates.borrow_mut().push((done, total, stage.to_owned()));
        }),
    )
    .expect("write nestc with progress");

    let updates = updates.into_inner();
    assert!(updates.len() >= 4, "expected multiple stage updates");
    assert!(updates.windows(2).all(|w| w[0].0 <= w[1].0));
    assert!(updates.iter().all(|u| u.1 == 1000 && !u.2.is_empty()));
    assert_eq!(updates.last().map(|u| u.0), Some(950));

    let loaded = read_nestc(&bytes).expect("read nestc");
    assert_eq!(loaded.parts.len(), 1);
    assert_eq!(loaded.instances.len(), 1);
}

#[test]
fn reads_legacy_v1_inline_json_nestc() {
    let mesh = Arc::new(
        TriMesh::from_indexed(
            vec![[0.0, 0.0, 0.0], [12.0, 0.0, 0.0], [0.0, 12.0, 0.0], [0.0, 0.0, 12.0]],
            vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
        )
        .expect("valid tet"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("legacy_tet", mesh.clone());
    let _ = job.add_instance_centered_on_floor(pid).expect("placed");
    job.no_build_zone = Some(NoBuildZone::new("Legacy Zone", mesh.clone()));

    let v1_bytes = write_legacy_v1_nestc(&job);
    let loaded = read_nestc(&v1_bytes).expect("read legacy v1 nestc");
    assert_eq!(loaded.parts.len(), 1);
    assert_eq!(loaded.parts[0].name, "legacy_tet");
    assert!(meshes_bit_equal(&loaded.parts[0].mesh, &mesh));
    assert!(loaded.no_build_zone.is_some());
}

#[test]
fn deduplicates_identical_meshes_and_prunes_unused_parts_in_nestc() {
    let mesh_a = uv_sphere_mesh(10.0, 8, 12, [0.0, 0.0, 0.0]);
    let mesh_b = Arc::new(
        TriMesh::from_indexed(mesh_a.positions.clone(), mesh_a.indices.clone()).expect("copy"),
    );
    let orphan = uv_sphere_mesh(5.0, 6, 8, [1.0, 2.0, 3.0]);

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let p1 = job.add_part("Part_Alpha", mesh_a);
    let p2 = job.add_part("Part_Beta", mesh_b);
    let _orphan_pid = job.add_part("Orphan_Unused", orphan);
    let _ = job.add_instance_centered_on_floor(p1).expect("i1");
    let _ = job.add_instance_on_floor_next(p2).expect("i2");

    let bytes = write_nestc(&job).expect("write v2");
    let archive = ZipArchive::new(Cursor::new(&bytes)).expect("zip");
    let nmesh_count = (0..archive.len())
        .filter(|&idx| {
            archive
                .name_for_index(idx)
                .is_some_and(|r| r.is_ok_and(|n| n.starts_with("meshes/")))
        })
        .count();
    assert_eq!(nmesh_count, 1, "identical geometries must share one .nmesh entry");

    let loaded = read_nestc(&bytes).expect("read v2");
    assert_eq!(loaded.parts.len(), 2, "unreferenced orphan prototype should be pruned");
    assert_eq!(loaded.parts[0].name, "Part_Alpha");
    assert_eq!(loaded.parts[1].name, "Part_Beta");
    assert!(Arc::ptr_eq(&loaded.parts[0].mesh, &loaded.parts[1].mesh));
}

#[test]
fn hostile_nmesh_payloads_never_panic() {
    assert!(decode_nmesh(b"").is_err());
    assert!(decode_nmesh(b"BAD1\x01\x00\x00\x00\x01\x00\x00\x00\x01\x00\x00\x00").is_err());
    // Bad version
    assert!(decode_nmesh(b"NME1\x02\x00\x00\x00\x01\x00\x00\x00\x01\x00\x00\x00").is_err());
    // Unknown flags
    assert!(decode_nmesh(b"NME1\x01\x00\x08\x00\x01\x00\x00\x00\x01\x00\x00\x00").is_err());
    // Zero counts
    assert!(decode_nmesh(b"NME1\x01\x00\x00\x00\x00\x00\x00\x00\x01\x00\x00\x00").is_err());
    // Huge u32::MAX counts (OOM guard)
    let mut huge = Vec::new();
    huge.extend_from_slice(&NMESH_MAGIC);
    huge.extend_from_slice(&1_u16.to_le_bytes());
    huge.extend_from_slice(&NMESH_DEFAULT_FLAGS.to_le_bytes());
    huge.extend_from_slice(&u32::MAX.to_le_bytes());
    huge.extend_from_slice(&u32::MAX.to_le_bytes());
    assert!(decode_nmesh(&huge).is_err());

    // Valid mesh corrupted with out-of-range index, truncated varint, overlong varint, NaN vertex
    let valid_mesh = TriMesh::from_indexed(
        vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        vec![[0, 1, 2]],
    )
    .expect("valid");
    let valid = encode_nmesh(&valid_mesh).expect("encode");
    // Truncate payload
    assert!(decode_nmesh(&valid[..valid.len() - 1]).is_err());
    // Trailing garbage
    let mut trailing = valid.clone();
    trailing.push(0x00);
    assert!(decode_nmesh(&trailing).is_err());
    // Overlong varint (11 continuation bytes)
    let mut overlong = valid[..NMESH_HEADER_BYTES + 36].to_vec();
    overlong.extend(std::iter::repeat_n(0x80_u8, 11));
    assert!(decode_nmesh(&overlong).is_err());

    // Shuffled positions with NaN coordinate on vertex 0 (v_count == 3, x byte planes at stride 3)
    let mut nan_pos = valid.clone();
    let nan_bytes = f32::NAN.to_le_bytes();
    for (plane, &b) in nan_bytes.iter().enumerate() {
        nan_pos[NMESH_HEADER_BYTES + plane * 3] = b;
    }
    assert!(decode_nmesh(&nan_pos).is_err());
    // Varint index stream with out-of-range index (99 -> zigzag 198 -> varint [0xc6, 0x01])
    let mut bad_idx = valid[..NMESH_HEADER_BYTES + 36].to_vec();
    bad_idx.extend_from_slice(&[0xc6, 0x01, 0x00, 0x00]);
    assert!(decode_nmesh(&bad_idx).is_err());
}

#[test]
fn nestc_v2_vs_v1_size_and_speed_benchmark() {
    let mut job = BuildJob::new(MachineProfile::FarsoonHT403P);
    // 4 distinct tessellated meshes (~72,000 triangles total), 20 instances total.
    let meshes = [
        uv_sphere_mesh(24.0, 90, 100, [0.0, 0.0, 25.0]),
        uv_sphere_mesh(18.5, 90, 100, [1.25, -0.5, 20.0]),
        uv_sphere_mesh(31.0, 90, 100, [-2.0, 3.5, 32.0]),
        uv_sphere_mesh(14.0, 90, 100, [0.0, 0.0, 15.0]),
    ];
    for (idx, mesh) in meshes.iter().enumerate() {
        let pid = job.add_part(format!("SpherePart_{idx}"), Arc::clone(mesh));
        for copy in 0..5 {
            let tf = transform_from_translation_euler_deg(
                [(idx as f32) * 70.0 - 100.0, (copy as f32) * 65.0 - 130.0, 0.0],
                [0.0, 0.0, (copy as f32) * 15.0],
            );
            let _ = job.add_instance(pid, tf).expect("placed");
        }
    }

    let t0 = std::time::Instant::now();
    let v1_bytes = write_legacy_v1_nestc(&job);
    let v1_write_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let t1 = std::time::Instant::now();
    let v1_loaded = read_nestc(&v1_bytes).expect("read v1");
    let v1_read_ms = t1.elapsed().as_secs_f64() * 1000.0;

    let t2 = std::time::Instant::now();
    let v2_bytes = write_nestc(&job).expect("write v2");
    let v2_write_ms = t2.elapsed().as_secs_f64() * 1000.0;

    let t3 = std::time::Instant::now();
    let v2_loaded = read_nestc(&v2_bytes).expect("read v2");
    let v2_read_ms = t3.elapsed().as_secs_f64() * 1000.0;

    println!(
        "[nestc benchmark: {} parts, {} instances, {} tris]\n\
         v1 zipped JSON        : {:>9} bytes | write {:>7.2} ms | read {:>7.2} ms\n\
         v2 shuffled+varint    : {:>9} bytes ({:.1}% of v1) | write {:>7.2} ms | read {:>7.2} ms",
        job.parts.len(),
        job.instances.len(),
        job.parts.iter().map(|p| p.mesh.indices.len()).sum::<usize>(),
        v1_bytes.len(),
        v1_write_ms,
        v1_read_ms,
        v2_bytes.len(),
        (v2_bytes.len() as f64 * 100.0) / (v1_bytes.len() as f64),
        v2_write_ms,
        v2_read_ms,
    );

    assert!(
        v2_bytes.len() * 100 < v1_bytes.len() * 55,
        "expected v2 ({}) to be < 55% of v1 ({})",
        v2_bytes.len(),
        v1_bytes.len()
    );
    for (orig, (a, b)) in job
        .parts
        .iter()
        .zip(v1_loaded.parts.iter().zip(v2_loaded.parts.iter()))
    {
        assert!(meshes_bit_equal(&orig.mesh, &a.mesh));
        assert!(meshes_bit_equal(&orig.mesh, &b.mesh));
    }
}

fn zip_project_json(json: &str) -> Vec<u8> {
    let mut buf = Cursor::new(Vec::new());
    {
        let mut zip = ZipWriter::new(&mut buf);
        let opts = SimpleFileOptions::default();
        zip.start_file(PROJECT_ENTRY, opts).expect("start project.json");
        zip.write_all(json.as_bytes()).expect("write project.json");
        zip.finish().expect("finish zip");
    }
    buf.into_inner()
}

#[test]
fn rejects_hostile_nestc_nan_and_dangling_refs() {
    // Non-finite chamber parameter (JSON null or huge? serde deserializes null/str as error,
    // so test negative clearance and dangling part_id via valid JSON).
    let bad_clearance = r#"{
        "version": 2,
        "machine": "FormigaP110",
        "clearance_mm": -1.0,
        "wall_margin_mm": 5.0,
        "min_z_mm": 0.0,
        "bed_origin": "FrontLeft",
        "material_id": "pa2200",
        "parts": [],
        "groups": [],
        "instances": [],
        "no_build_zone": null
    }"#;
    assert!(read_nestc(&zip_project_json(bad_clearance)).is_err());

    let dangling_part = r#"{
        "version": 2,
        "machine": "FormigaP110",
        "clearance_mm": 2.5,
        "wall_margin_mm": 5.0,
        "min_z_mm": 0.0,
        "bed_origin": "FrontLeft",
        "material_id": "pa2200",
        "parts": [],
        "groups": [],
        "instances": [{
            "id": 1,
            "part_id": 999,
            "transform": [[1.0,0.0,0.0,0.0],[0.0,1.0,0.0,0.0],[0.0,0.0,1.0,0.0]],
            "constraint": "Free",
            "locked": false,
            "hidden": false,
            "transparent": false,
            "color": null,
            "group_id": null
        }],
        "no_build_zone": null
    }"#;
    let err = read_nestc(&zip_project_json(dangling_part)).expect_err("dangling part_id must fail");
    assert!(err.to_string().contains("unknown part"));

    let bad_machine = r#"{
        "version": 2,
        "machine": {"Custom": {"name": "Zero", "size_mm": [0.0, 200.0, 200.0]}},
        "clearance_mm": 2.5,
        "wall_margin_mm": 5.0,
        "min_z_mm": 0.0,
        "bed_origin": "FrontLeft",
        "material_id": "pa2200",
        "parts": [],
        "groups": [],
        "instances": [],
        "no_build_zone": null
    }"#;
    assert!(read_nestc(&zip_project_json(bad_machine)).is_err());
}

#[test]
fn rejects_duplicate_part_group_and_instance_ids() {
    let part = r#"{"id": 1, "name": "T",
        "positions": [[0.0,0.0,0.0],[10.0,0.0,0.0],[0.0,10.0,0.0],[0.0,0.0,10.0]],
        "indices": [[0,2,1],[0,1,3],[1,2,3],[0,3,2]],
        "default_constraint": "Free"}"#;
    let inst = |id: u32| {
        format!(
            r#"{{"id": {id}, "part_id": 1,
            "transform": [[1.0,0.0,0.0,0.0],[0.0,1.0,0.0,0.0],[0.0,0.0,1.0,0.0]],
            "constraint": "Free", "locked": false, "hidden": false,
            "transparent": false, "color": null, "group_id": null}}"#
        )
    };
    let group = |id: u32| format!(r#"{{"id": {id}, "name": "G", "hidden": false}}"#);
    let project = |parts: &str, groups: &str, instances: &str| {
        format!(
            r#"{{"version": 2, "machine": "FormigaP110", "clearance_mm": 2.5,
            "wall_margin_mm": 5.0, "min_z_mm": 0.0, "bed_origin": "FrontLeft",
            "material_id": "pa2200", "parts": [{parts}], "groups": [{groups}],
            "instances": [{instances}], "no_build_zone": null}}"#
        )
    };

    let ok = project(part, &group(1), &inst(1));
    assert!(read_nestc(&zip_project_json(&ok)).is_ok());

    let dup_part = project(&format!("{part},{part}"), "", &inst(1));
    assert!(read_nestc(&zip_project_json(&dup_part)).is_err());
    let dup_group = project(part, &format!("{},{}", group(1), group(1)), &inst(1));
    assert!(read_nestc(&zip_project_json(&dup_group)).is_err());
    let dup_inst = project(part, "", &format!("{},{}", inst(1), inst(1)));
    assert!(read_nestc(&zip_project_json(&dup_inst)).is_err());
}

#[test]
fn nestc_round_trips_and_validates_part_detail_images() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let mesh = Arc::new(
        TriMesh::from_indexed(
            vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
            vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]],
        )
        .expect("tetra"),
    );
    let p1 = job.add_part("Bracket", Arc::clone(&mesh));
    let p2 = job.add_part("BracketCopy", mesh);
    job.add_instance(p1, [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]])
        .expect("place p1");
    job.add_instance(p2, [[1.0, 0.0, 0.0, 20.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]])
        .expect("place p2");

    let fake_png = b"\x89PNG\r\n\x1a\ndetail-bytes-v1".to_vec();
    let d1 = job
        .add_part_detail_image(p1, fake_png.clone(), " Check bore tolerance ".to_owned())
        .expect("add d1");
    let d2 = job
        .add_part_detail_image(p1, b"\x89PNG\r\n\x1a\ndetail-bytes-v2".to_vec(), String::new())
        .expect("add d2");
    // Same PNG bytes on p2 must be deduplicated into one details/<sha256>.png ZIP entry.
    let _ = job
        .add_part_detail_image(p2, fake_png.clone(), "Shared blob".to_owned())
        .expect("add p2 d1");

    let bytes = write_nestc(&job).expect("write nestc");
    let zip = ZipArchive::new(Cursor::new(&bytes)).expect("open zip");
    let detail_entries: Vec<String> = zip
        .file_names()
        .filter_map(|r| r.ok())
        .filter(|n| n.starts_with("details/"))
        .map(|n| n.into_owned())
        .collect();
    assert_eq!(detail_entries.len(), 2, "identical detail PNGs must deduplicate");

    let loaded = read_nestc(&bytes).expect("read nestc");
    let lp1 = loaded.part(p1).expect("loaded p1");
    assert_eq!(lp1.detail_images.len(), 2);
    assert_eq!(lp1.detail_images[0].id, d1);
    assert_eq!(lp1.detail_images[0].note, "Check bore tolerance");
    assert_eq!(&*lp1.detail_images[0].png_bytes, fake_png.as_slice());
    assert_eq!(lp1.detail_images[1].id, d2);

    // Reject path traversal in detail image_ref.
    let bad_ref = r#"{"version": 2, "machine": "FormigaP110", "clearance_mm": 2.5,
        "wall_margin_mm": 5.0, "min_z_mm": 0.0, "bed_origin": "FrontLeft",
        "material_id": "pa2200",
        "parts": [{"id": 1, "name": "T",
            "positions": [[0.0,0.0,0.0],[10.0,0.0,0.0],[0.0,10.0,0.0],[0.0,0.0,10.0]],
            "indices": [[0,2,1],[0,1,3],[1,2,3],[0,3,2]],
            "default_constraint": "Free",
            "detail_images": [{"id": 1, "image_ref": "../evil.png", "note": "bad"}]}],
        "groups": [],
        "instances": [{"id": 1, "part_id": 1,
            "transform": [[1.0,0.0,0.0,0.0],[0.0,1.0,0.0,0.0],[0.0,0.0,1.0,0.0]],
            "constraint": "Free", "locked": false, "hidden": false,
            "transparent": false, "color": null, "group_id": null}],
        "no_build_zone": null}"#;
    assert!(read_nestc(&zip_project_json(bad_ref)).is_err());

    // Reject duplicate detail image id on the same part.
    let dup_detail = r#"{"version": 2, "machine": "FormigaP110", "clearance_mm": 2.5,
        "wall_margin_mm": 5.0, "min_z_mm": 0.0, "bed_origin": "FrontLeft",
        "material_id": "pa2200",
        "parts": [{"id": 1, "name": "T",
            "positions": [[0.0,0.0,0.0],[10.0,0.0,0.0],[0.0,10.0,0.0],[0.0,0.0,10.0]],
            "indices": [[0,2,1],[0,1,3],[1,2,3],[0,3,2]],
            "default_constraint": "Free",
            "detail_images": [
                {"id": 1, "image_ref": "details/a.png", "note": "x"},
                {"id": 1, "image_ref": "details/a.png", "note": "y"}
            ]}],
        "groups": [],
        "instances": [{"id": 1, "part_id": 1,
            "transform": [[1.0,0.0,0.0,0.0],[0.0,1.0,0.0,0.0],[0.0,0.0,1.0,0.0]],
            "constraint": "Free", "locked": false, "hidden": false,
            "transparent": false, "color": null, "group_id": null}],
        "no_build_zone": null}"#;
    assert!(read_nestc(&zip_project_json(dup_detail)).is_err());
}

#[test]
fn nestc_roundtrip_preserves_sla_studio_and_legacy_defaults_to_sls() {
    use crate::studio::ProcessStudio;

    let mut sla_job = BuildJob::new_in_studio(
        ProcessStudio::Sla,
        MachineProfile::custom("NEO E", [450.0, 450.0, 410.0]),
    );
    sla_job.material_id = "sla_taurus".to_owned();
    let tetra = TriMesh::from_indexed(
        vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
        vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]],
    )
    .expect("valid tetra");
    let pid = sla_job.add_part("SlaPart", Arc::new(tetra));
    if let Some(proto) = sla_job.part_mut(pid) {
        proto.quoting.support_removal = true;
        proto.quoting.warn_hollow_part = true;
    }
    let _ = sla_job.add_instance(pid, crate::model::IDENTITY_TRANSFORM);

    let bytes = write_nestc(&sla_job).expect("write sla nestc");
    let loaded = read_nestc(&bytes).expect("read sla nestc");
    assert_eq!(loaded.studio, ProcessStudio::Sla);
    assert_eq!(loaded.material_id, "sla_taurus");
    assert_eq!(loaded.clearance_mm, 7.0);
    assert!(loaded.parts[0].quoting.support_removal);
    assert!(loaded.parts[0].quoting.warn_hollow_part);

    // Legacy JSON without `studio` field defaults cleanly to SLS.
    let legacy = r#"{"version": 2, "machine": "FormigaP110", "clearance_mm": 2.5,
        "wall_margin_mm": 5.0, "min_z_mm": 0.0, "bed_origin": "FrontLeft",
        "material_id": "pa2200", "parts": [], "groups": [], "instances": [],
        "no_build_zone": null}"#;
    let legacy_job = read_nestc(&zip_project_json(legacy)).expect("read legacy");
    assert_eq!(legacy_job.studio, ProcessStudio::Sls);
}
