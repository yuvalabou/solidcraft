use super::*;
use crate::model::{
    MachineProfile, TriMesh, transform_from_translation_euler_deg,
};
use std::sync::Arc;

fn box_mesh(dx: f32, dy: f32, dz: f32) -> Arc<TriMesh> {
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
    Arc::new(TriMesh::from_indexed(positions, indices).expect("box"))
}

#[test]
fn base64_matches_rfc4648_vectors() {
    assert_eq!(encode_base64(b""), "");
    assert_eq!(encode_base64(b"f"), "Zg==");
    assert_eq!(encode_base64(b"fo"), "Zm8=");
    assert_eq!(encode_base64(b"foo"), "Zm9v");
    assert_eq!(encode_base64(b"foobar"), "Zm9vYmFy");
    assert_eq!(encode_base64(b"\x89PNG\r\n\x1a\n"), "iVBORw0KGgo=");
}

#[test]
fn collect_groups_identical_parts_and_respects_scope() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let p_big = job.add_part("Housing", box_mesh(40.0, 30.0, 20.0));
    let p_small = job.add_part("Clip", box_mesh(10.0, 10.0, 5.0));

    let tr_in_1 = transform_from_translation_euler_deg([10.0, 10.0, 0.0], [0.0, 0.0, 0.0]);
    let tr_in_2 = transform_from_translation_euler_deg([60.0, 10.0, 0.0], [0.0, 0.0, 90.0]);
    let tr_in_3 = transform_from_translation_euler_deg([10.0, 60.0, 0.0], [0.0, 0.0, 0.0]);
    let tr_oob = transform_from_translation_euler_deg([400.0, 10.0, 0.0], [0.0, 0.0, 0.0]);

    let id1 = job.add_instance(p_small, tr_in_1).expect("id1");
    let id2 = job.add_instance(p_small, tr_in_2).expect("id2");
    let id3 = job.add_instance(p_big, tr_in_3).expect("id3");
    let _id4 = job.add_instance(p_small, tr_oob).expect("id4");
    job.set_instance_color(id2, Some([255, 0, 0]));

    // Selected scope: id1 + id3
    let mut selected = HashSet::new();
    selected.insert(id1);
    selected.insert(id3);
    let sheet_sel = CleaningSheet::collect(
        &job,
        &selected,
        "MyBed".to_owned(),
        CleaningSheetConfig::default(),
    );
    assert_eq!(sheet_sel.total_instances, 2);
    assert_eq!(sheet_sel.items.len(), 2);
    // Default SizeDesc puts Housing first
    assert_eq!(sheet_sel.items[0].name, "Housing");
    assert_eq!(sheet_sel.items[1].name, "Clip");

    // AllVisible + grouped: viewport color does not split identical parts (id1, id2, id4 group together)
    let sheet_all = CleaningSheet::collect(
        &job,
        &selected,
        "".to_owned(),
        CleaningSheetConfig {
            scope: CleaningSheetScope::AllVisible,
            sort: CleaningSheetSort::QtyDesc,
            ..Default::default()
        },
    );
    assert_eq!(sheet_all.job_title, "Untitled Bed");
    assert_eq!(sheet_all.total_instances, 4);
    assert_eq!(sheet_all.items.len(), 2);
    assert_eq!(sheet_all.items[0].qty, 3);
    assert_eq!(sheet_all.items[0].name, "Clip");
    assert_eq!(sheet_all.items[0].color_rgb, None);

    // InsideMachine excludes id4 (oob)
    let sheet_in = CleaningSheet::collect(
        &job,
        &selected,
        "Job".to_owned(),
        CleaningSheetConfig {
            scope: CleaningSheetScope::InsideMachine,
            group_identical: false,
            sort: CleaningSheetSort::NameAsc,
            ..Default::default()
        },
    );
    assert_eq!(sheet_in.total_instances, 3);
    assert_eq!(sheet_in.items.len(), 3);
    assert!(sheet_in.items.iter().all(|it| it.qty == 1));
}

#[test]
fn to_html_contains_a4_css_escaped_fields_and_embedded_png() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Bracket <A&B>", box_mesh(20.0, 10.0, 15.0));
    let tr = transform_from_translation_euler_deg([10.0, 10.0, 0.0], [0.0, 0.0, 0.0]);
    let id1 = job.add_instance(pid, tr).expect("id1");
    let id2 = job.add_instance(pid, tr).expect("id2");
    let id3 = job.add_instance(pid, tr).expect("id3");

    let mut selected = HashSet::new();
    selected.insert(id1);
    selected.insert(id2);
    selected.insert(id3);

    let mut sheet = CleaningSheet::collect(
        &job,
        &selected,
        "Batch <42>".to_owned(),
        CleaningSheetConfig {
            page_orientation: CleaningSheetOrientation::Landscape,
            ..Default::default()
        },
    );
    sheet.items[0].thumb_primary_png = b"\x89PNG\r\n\x1a\n".to_vec();

    let html = sheet.to_html();
    assert!(html.contains("@page { size: A4 landscape; margin: 10mm; }"));
    assert!(html.contains("Batch &lt;42&gt;"));
    assert!(html.contains("Bracket &lt;A&amp;B&gt;"));
    assert!(html.contains("data:image/png;base64,iVBORw0KGgo="));
    assert!(html.contains("&times;3"));
    assert!(html.contains("card-grid"));
    assert!(html.contains("parts-table"));
    assert!(!html.contains("Scope:"));
    assert!(html.contains("Small part (&lt;25 mm)"));
}

#[test]
fn small_part_hint_omitted_when_any_dimension_reaches_25mm() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("LargerBracket", box_mesh(25.0, 10.0, 10.0));
    let tr = transform_from_translation_euler_deg([10.0, 10.0, 0.0], [0.0, 0.0, 0.0]);
    let id1 = job.add_instance(pid, tr).expect("id1");

    let mut selected = HashSet::new();
    selected.insert(id1);

    let sheet = CleaningSheet::collect(
        &job,
        &selected,
        "Larger Job".to_owned(),
        CleaningSheetConfig::default(),
    );
    let html = sheet.to_html();
    assert!(!html.contains("Small part (&lt;25 mm)"));
}

#[test]
fn to_html_renders_large_job_info_banner_with_machine_material_order_and_customer() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.metadata.order_number = "ORD-9021".to_owned();
    job.metadata.customer = "Acme <Robotics>".to_owned();
    let pid = job.add_part("Cover", box_mesh(40.0, 30.0, 10.0));
    let tr = transform_from_translation_euler_deg([10.0, 10.0, 0.0], [0.0, 0.0, 0.0]);
    let id1 = job.add_instance(pid, tr).expect("id1");
    let selected = HashSet::from([id1]);

    let html = CleaningSheet::collect(
        &job,
        &selected,
        "Shop Bed".to_owned(),
        CleaningSheetConfig::default(),
    )
    .to_html();
    assert!(html.contains("job-banner"));
    assert!(html.contains("font-size: 18pt"));
    assert!(html.contains("Machine"));
    assert!(html.contains("Material"));
    assert!(html.contains("Order #"));
    assert!(html.contains("Customer"));
    assert!(html.contains("Formiga P110"));
    assert!(!html.contains("200&times;250&times;330 mm"));
    assert!(html.contains("ORD-9021"));
    assert!(html.contains("Acme &lt;Robotics&gt;"));

    // Blank order/customer still render write-in slots so shop staff can fill them by hand.
    let mut blank_job = BuildJob::new(MachineProfile::FormigaP110);
    let pid2 = blank_job.add_part("Cover", box_mesh(40.0, 30.0, 10.0));
    let id2 = blank_job.add_instance(pid2, tr).expect("id2");
    let blank_html = CleaningSheet::collect(
        &blank_job,
        &HashSet::from([id2]),
        "Blank Bed".to_owned(),
        CleaningSheetConfig::default(),
    )
    .to_html();
    assert!(blank_html.contains("job-blank"));
    assert!(blank_html.contains("Order #"));
    assert!(blank_html.contains("Customer"));
}

#[test]
fn cleaning_sheet_includes_part_detail_images_and_notes() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Manifold", box_mesh(50.0, 40.0, 20.0));
    let tr = [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]];
    let id = job.add_instance(pid, tr).expect("id");
    job.add_part_detail_image(
        pid,
        b"\x89PNG\r\n\x1a\ndetail".to_vec(),
        "Blow out internal channel <A>".to_owned(),
    )
    .expect("add detail");

    let html = CleaningSheet::collect(
        &job,
        &HashSet::from([id]),
        "Detail Bed".to_owned(),
        CleaningSheetConfig::default(),
    )
    .to_html();
    assert!(html.contains("Detail &times;1"));
    assert!(html.contains("detail-sheet"));
    assert!(html.contains("Part Detail Images"));
    assert!(html.contains("Blow out internal channel &lt;A&gt;"));
    assert!(html.contains("data:image/png;base64,"));
}
