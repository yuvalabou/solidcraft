use super::*;
use crate::model::{BuildJob, MachineProfile, TriMesh};
use std::sync::Arc;

fn tiny_png(w: u32, h: u32) -> Vec<u8> {
    let mut out = Vec::new();
    {
        let mut enc = png::Encoder::new(&mut out, w, h);
        enc.set_color(png::ColorType::Rgba);
        enc.set_depth(png::BitDepth::Eight);
        let mut writer = enc.write_header().expect("header");
        let data = vec![200u8; (w * h * 4) as usize];
        writer.write_image_data(&data).expect("pixels");
    }
    out
}

fn unit_cube_mesh() -> Arc<TriMesh> {
    let positions = vec![
        [0.0, 0.0, 0.0],
        [20.0, 0.0, 0.0],
        [20.0, 20.0, 0.0],
        [0.0, 20.0, 0.0],
        [0.0, 0.0, 20.0],
        [20.0, 0.0, 20.0],
        [20.0, 20.0, 20.0],
        [0.0, 20.0, 20.0],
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
    Arc::new(TriMesh::from_indexed(positions, indices).expect("cube"))
}

#[test]
fn pdf_export_produces_valid_pdf_with_views_and_logo() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Bracket", unit_cube_mesh());
    job.add_instance(
        pid,
        [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]],
    )
    .expect("place");

    let mut rep = BuildReport::generate(&job);
    rep.logo_png = Some(tiny_png(16, 8));
    rep.views.iso_png = tiny_png(32, 24);
    rep.views.front_png = tiny_png(24, 12);
    rep.views.top_png = tiny_png(24, 24);
    rep.views.side_png = tiny_png(24, 12);

    let pdf_bytes = rep.to_pdf().expect("pdf");
    assert!(pdf_bytes.starts_with(b"%PDF-"));
    assert!(pdf_bytes.windows(5).any(|w| w == b"%%EOF"));
    assert!(pdf_bytes.windows(6).any(|w| w == b"ImLogo"));
    assert!(pdf_bytes.windows(5).any(|w| w == b"ImIso"));
}

#[test]
fn pdf_export_handles_corrupt_png_gracefully() {
    let job = BuildJob::new(MachineProfile::FormigaP110);
    let mut rep = BuildReport::generate(&job);
    rep.logo_png = Some(b"not a valid png".to_vec());
    rep.views.iso_png = b"corrupt".to_vec();

    let pdf_bytes = rep.to_pdf().expect("pdf must succeed despite corrupt images");
    assert!(pdf_bytes.starts_with(b"%PDF-"));
    assert!(pdf_bytes.windows(5).any(|w| w == b"%%EOF"));
    assert!(pdf_bytes.windows(8).any(|w| w == b"/Count 1"));
}

#[test]
fn pdf_export_includes_parts_table_and_post_process_breakdown_pages() {
    use crate::model::{PartQuotingParams, ThreadedInsertSpec};

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let p1 = job.add_part("Enclosure", unit_cube_mesh());
    if let Some(proto) = job.part_mut(p1) {
        proto.quoting = PartQuotingParams {
            amt_blast: true,
            dye_dipping: true,
            dye_color: "Black".to_owned(),
            paint_coating: false,
            paint_spec: String::new(),
            inserts: vec![
                ThreadedInsertSpec::from_catalog("m3", 4),
                ThreadedInsertSpec::from_catalog("m4", 2),
            ],
            shop_notes: "Mask internal threads".to_owned(),
            ..Default::default()
        };
    }
    job.add_instance(
        p1,
        [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]],
    )
    .expect("place");

    let mut rep = BuildReport::generate(&job);
    rep.part_thumbnails.insert(p1.0, tiny_png(32, 32));
    assert_eq!(rep.total_inserts, 6);
    assert_eq!(rep.part_rows.len(), 1);
    let page1_bytes = build_page_content(&rep, false, &[], 2);
    let page1_text = String::from_utf8_lossy(&page1_bytes);
    assert!(!page1_text.contains("Total Inserts:"));
    assert!(!page1_text.contains("Add-ons:"));

    let mut thumbs = HashMap::new();
    let img = decode_png_to_opaque_rgb(&tiny_png(32, 32)).expect("decode thumb");
    thumbs.insert(
        p1.0,
        PartThumbXObj {
            name: "ImPart0".to_owned(),
            image: img,
            pdf_ref: Ref::new(99),
        },
    );
    let mut parts_pages = build_parts_pages(&rep, &thumbs);
    assert_eq!(parts_pages.len(), 1);
    let (page2_content, page2_xobjs) = parts_pages.remove(0);
    let page2_bytes = page2_content.finish().to_vec();
    assert_eq!(page2_xobjs.len(), 1);
    assert_eq!(page2_xobjs[0].0, "ImPart0");
    let page2_text = String::from_utf8_lossy(&page2_bytes);
    assert!(page2_text.contains("Parts Breakdown & Calculation Basis"));
    assert!(page2_text.contains("Finish Summary"));
    assert!(page2_text.contains("Notes"));
    assert!(page2_text.contains("6 ins"));
    assert!(page2_text.contains("Enclosure"));
    assert!(page2_text.contains("ImPart0"));
    assert!(page2_text.contains("AMT BLAST"));
    assert!(page2_text.contains("Dye: Black"));
    assert!(page2_text.contains("4x M3"));
    assert!(page2_text.contains("2x M4"));
    assert!(page2_text.contains("Mask internal threads"));
    assert!(page2_text.contains("POST-PROCESSING & HARDWARE SUMMARY"));
    assert!(page2_text.contains("Total Qty"));
    assert!(page2_text.contains("Inserts: M3"));
    assert!(page2_text.contains("Inserts: M4"));
    assert!(page2_text.contains("CALCULATION BASIS - LEGACY 2022 PENTAHO MODEL"));

    let pdf_bytes = rep.to_pdf().expect("pdf");
    assert!(pdf_bytes.starts_with(b"%PDF-"));
    assert!(pdf_bytes.windows(8).any(|w| w == b"/Count 2"));
    assert!(pdf_bytes.windows(7).any(|w| w == b"ImPart0"));

    // Turning off include_calculation_sheet omits internal costs & formula card while staying 2 pages.
    let mut cust_cfg = rep.config.clone();
    cust_cfg.include_calculation_sheet = false;
    let rep_cust = BuildReport::generate_with_config(&job, &cust_cfg);
    let mut cust_pages = build_parts_pages(&rep_cust, &thumbs);
    assert_eq!(cust_pages.len(), 1);
    let (cust_p2_content, _) = cust_pages.remove(0);
    let cust_p2_bytes = cust_p2_content.finish().to_vec();
    let cust_p2 = String::from_utf8_lossy(&cust_p2_bytes);
    assert!(!cust_p2.contains("CALCULATION BASIS"));
    assert!(!cust_p2.contains("Cost \\(pre-markup\\)"));
}

#[test]
fn pdf_export_handles_corrupt_part_thumbnail_gracefully() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("CorruptThumbPart", unit_cube_mesh());
    job.add_instance(
        pid,
        [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]],
    )
    .expect("place");

    let mut rep = BuildReport::generate(&job);
    rep.part_thumbnails.insert(pid.0, b"corrupt png".to_vec());

    let pdf_bytes = rep.to_pdf().expect("pdf must succeed despite corrupt part thumb");
    assert!(pdf_bytes.starts_with(b"%PDF-"));
    assert!(pdf_bytes.windows(5).any(|w| w == b"%%EOF"));
    assert!(pdf_bytes.windows(8).any(|w| w == b"/Count 2"));
}

#[test]
fn pdf_export_paginates_large_parts_tables() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    for i in 0..55 {
        let pid = job.add_part(&format!("Part_{i:02}"), unit_cube_mesh());
        if let Some(proto) = job.part_mut(pid) {
            proto.quoting.amt_blast = true;
        }
        job.add_instance(
            pid,
            [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]],
        )
        .expect("place");
    }

    let rep = BuildReport::generate(&job);
    let parts_pages = build_parts_pages(&rep, &HashMap::new());
    assert!(
        parts_pages.len() >= 3,
        "expected multi-page pagination for 55 consolidated part rows, got {}",
        parts_pages.len()
    );
    let pdf_bytes = rep.to_pdf().expect("multi-page pdf");
    assert!(pdf_bytes.starts_with(b"%PDF-"));
    assert!(pdf_bytes.windows(5).any(|w| w == b"%%EOF"));
}

#[test]
fn pdf_transliterates_symbols_and_flags_non_ascii_text() {
    assert_eq!(sanitize_pdf_ascii("€10 ± 0.1° µm"), "EUR10 +/- 0.1 deg um");
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.metadata.customer = "Acme € Ltd".to_owned();
    assert!(!BuildReport::generate(&job).has_non_ascii_pdf_text());
    job.metadata.customer = "דגמים".to_owned();
    assert!(BuildReport::generate(&job).has_non_ascii_pdf_text());
}

#[test]
fn quote_html_and_pdf_render_dedicated_third_page_for_detail_images() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Nozzle", unit_cube_mesh());
    job.add_instance(
        pid,
        [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]],
    )
    .expect("place");
    let png = tiny_png(24, 16);
    job.add_part_detail_image(pid, png.clone(), "Check chamfer <0.2 mm>".to_owned())
        .expect("add d1");
    job.add_part_detail_image(pid, b"not a valid png".to_vec(), "Corrupt image skipped".to_owned())
        .expect("add corrupt");

    let rep = BuildReport::generate(&job);
    assert_eq!(rep.part_detail_images.get(&pid.0).map(Vec::len), Some(2));
    assert!(!rep.has_non_ascii_pdf_text());

    let html = rep.to_html();
    assert!(html.contains("detail-appendix"));
    assert!(html.contains("Part Detail Images"));
    assert!(html.contains("Check chamfer &lt;0.2 mm&gt;"));
    assert!(html.contains("Page 1 / 3"));
    assert!(html.contains("Page 2 / 3"));
    assert!(html.contains("Page 3 / 3"));

    let pdf_bytes = rep.to_pdf().expect("pdf with detail page");
    assert!(pdf_bytes.starts_with(b"%PDF-"));
    assert!(pdf_bytes.windows(8).any(|w| w == b"/Count 3"));
    assert!(pdf_bytes.windows(9).any(|w| w == b"ImDetail0"));

    // Verify decode_png_rgba round-trips valid PNG and rejects corrupt bytes.
    let (w, h, rgba) = decode_png_rgba(&png).expect("decode rgba");
    assert_eq!((w, h), (24, 16));
    assert_eq!(rgba.len(), 24 * 16 * 4);
    assert!(decode_png_rgba(b"corrupt").is_none());

    // Non-ASCII detail image note triggers PDF warning flag.
    job.add_part_detail_image(pid, png, "לבדוק הברגה".to_owned())
        .expect("add hebrew note");
    assert!(BuildReport::generate(&job).has_non_ascii_pdf_text());
}
