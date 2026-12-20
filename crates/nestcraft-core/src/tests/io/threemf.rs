use super::*;
use crate::model::{MachineProfile, transform_from_translation_euler_deg};

fn read_threemf_into_job(bytes: &[u8], machine: MachineProfile) -> Result<BuildJob> {
    let loaded = read_threemf(bytes)?;
    let mut job = BuildJob::new(machine);
    for item in loaded {
        let (pid, _) = job.add_or_reuse_part(item.name, item.mesh);
        let _ = job.add_instance(pid, item.transform)?;
    }
    Ok(job)
}

#[test]
fn roundtrips_job_through_threemf() {
    let mesh = Arc::new(
        TriMesh::from_indexed(
            vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
            vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
        )
        .expect("valid tetra"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("tetra", mesh);
    let xf = transform_from_translation_euler_deg([25.0, 30.0, 0.0], [0.0, 0.0, 90.0]);
    job.add_instance(pid, xf).expect("instance added");

    let bytes = write_threemf(&job).expect("3mf written");
    let reloaded = read_threemf_into_job(&bytes, MachineProfile::FormigaP110).expect("3mf read");
    assert_eq!(reloaded.parts.len(), 1);
    assert_eq!(reloaded.instances.len(), 1);
    let t = reloaded.instances[0].translation();
    assert!((t[0] - 25.0).abs() < 1e-4);
    assert!((t[1] - 30.0).abs() < 1e-4);
}

#[test]
fn rejects_invalid_3mf_zip() {
    assert!(read_threemf(b"not a zip").is_err());
}

fn zip_single_model(model_xml: &str) -> Vec<u8> {
    let mut buf = Cursor::new(Vec::new());
    {
        let mut zip = ZipWriter::new(&mut buf);
        let opts = SimpleFileOptions::default();
        zip.start_file("3D/3dmodel.model", opts).expect("start model");
        zip.write_all(model_xml.as_bytes()).expect("write model");
        zip.finish().expect("finish zip");
    }
    buf.into_inner()
}

#[test]
fn rejects_cyclic_3mf_components() {
    let xml = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
<object id="1" type="model"><components><component objectid="2"/></components></object>
<object id="2" type="model"><components><component objectid="1"/></components></object>
  </resources>
  <build><item objectid="1"/></build>
</model>"#;
    let bytes = zip_single_model(xml);
    let err = read_threemf(&bytes).expect_err("cyclic 3MF must be rejected");
    assert!(err.to_string().contains("cyclic"));
}

#[test]
fn allows_shared_dag_3mf_components() {
    let xml = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
<object id="2" name="leaf" type="model">
  <mesh>
    <vertices>
      <vertex x="0" y="0" z="0"/><vertex x="10" y="0" z="0"/>
      <vertex x="0" y="10" z="0"/><vertex x="0" y="0" z="10"/>
    </vertices>
    <triangles>
      <triangle v1="0" v2="2" v3="1"/><triangle v1="0" v2="1" v3="3"/>
      <triangle v1="1" v2="2" v3="3"/><triangle v1="2" v2="0" v3="3"/>
    </triangles>
  </mesh>
</object>
<object id="1" type="model">
  <components>
    <component objectid="2" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>
    <component objectid="2" transform="1 0 0 0 1 0 0 0 1 20 0 0"/>
  </components>
</object>
  </resources>
  <build><item objectid="1"/></build>
</model>"#;
    let bytes = zip_single_model(xml);
    let items = read_threemf(&bytes).expect("shared DAG components should succeed");
    assert_eq!(items.len(), 2);
    assert!((items[1].transform[0][3] - 20.0).abs() < 1e-4);
}

#[test]
fn subset_export_only_writes_requested_instances() {
    let mesh = Arc::new(
        TriMesh::from_indexed(
            vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
            vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
        )
        .expect("valid tetra"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("tetra", mesh);
    let a = job.add_instance(pid, transform_from_translation_euler_deg([0.0, 0.0, 0.0], [0.0; 3])).unwrap();
    job.add_instance(pid, transform_from_translation_euler_deg([500.0, 0.0, 0.0], [0.0; 3])).unwrap();

    let only: std::collections::HashSet<_> = [a].into_iter().collect();
    let bytes = write_threemf_subset(&job, Some(&only)).expect("3mf written");
    let reloaded = read_threemf_into_job(&bytes, MachineProfile::FormigaP110).expect("3mf read");
    assert_eq!(reloaded.instances.len(), 1);
}

#[test]
fn threemf_rejects_dag_component_bomb_and_scales_units() {
    // 20-level binary DAG = 2^20 = 1,048,576 items > MAX_3MF_ITEMS.
    let mut xml = String::from(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="20" type="model"><mesh>
      <vertices><vertex x="0" y="0" z="0"/><vertex x="1" y="0" z="0"/><vertex x="0" y="1" z="0"/></vertices>
      <triangles><triangle v1="0" v2="1" v3="2"/></triangles>
    </mesh></object>"#,
    );
    for id in (1..=19).rev() {
        let next = id + 1;
        xml.push_str(&format!(
            r#"<object id="{id}" type="model"><components><component objectid="{next}"/><component objectid="{next}"/></components></object>"#
        ));
    }
    xml.push_str(r#"</resources><build><item objectid="1"/></build></model>"#);
    assert!(read_threemf(&zip_single_model(&xml)).is_err());

    // Inch unit scaling + self-closing <mesh/> must not corrupt subsequent object.
    let inch_xml = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="inch" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="1" type="model"><mesh/></object>
    <object id="2" type="model"><mesh>
      <vertices><vertex x="0" y="0" z="0"/><vertex x="1" y="0" z="0"/><vertex x="0" y="1" z="0"/></vertices>
      <triangles><triangle v1="0" v2="1" v3="2"/></triangles>
    </mesh></object>
  </resources>
  <build><item objectid="2"/></build>
</model>"#;
    let items = read_threemf(&zip_single_model(inch_xml)).expect("inch 3mf");
    assert_eq!(items.len(), 1);
    assert!((items[0].mesh.bounds[1][0] - 25.4).abs() < 1e-3);
}

#[test]
fn reads_non_default_root_model_from_rels() {
    let comp_xml = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="1" name="wrong_component" type="model"><mesh>
      <vertices><vertex x="0" y="0" z="0"/><vertex x="1" y="0" z="0"/><vertex x="0" y="1" z="0"/></vertices>
      <triangles><triangle v1="0" v2="1" v3="2"/></triangles>
    </mesh></object>
  </resources>
  <build><item objectid="1"/></build>
</model>"#;
    let root_xml = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="2" name="real_root" type="model"><mesh>
      <vertices><vertex x="0" y="0" z="0"/><vertex x="5" y="0" z="0"/><vertex x="0" y="5" z="0"/></vertices>
      <triangles><triangle v1="0" v2="1" v3="2"/></triangles>
    </mesh></object>
  </resources>
  <build><item objectid="2"/></build>
</model>"#;
    let rels_xml = r#"<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Target="/3D/custom_root.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>"#;
    let mut buf = Cursor::new(Vec::new());
    {
        let mut zip = ZipWriter::new(&mut buf);
        let opts = SimpleFileOptions::default();
        zip.start_file("3D/a_component.model", opts).expect("comp");
        zip.write_all(comp_xml.as_bytes()).expect("comp xml");
        zip.start_file("3D/custom_root.model", opts).expect("root");
        zip.write_all(root_xml.as_bytes()).expect("root xml");
        zip.start_file("_rels/.rels", opts).expect("rels");
        zip.write_all(rels_xml.as_bytes()).expect("rels xml");
        zip.finish().expect("finish");
    }
    let items = read_threemf(&buf.into_inner()).expect("read 3mf");
    assert_eq!(items.len(), 1);
    assert_eq!(items[0].name, "real_root");
}