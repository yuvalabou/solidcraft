use super::*;
use crate::model::TriMesh;
use std::sync::Arc;

fn unit_cube_mesh() -> Arc<TriMesh> {
    let positions = vec![
        [0.0, 0.0, 0.0],
        [10.0, 0.0, 0.0],
        [10.0, 10.0, 0.0],
        [0.0, 10.0, 0.0],
        [0.0, 0.0, 10.0],
        [10.0, 0.0, 10.0],
        [10.0, 10.0, 10.0],
        [0.0, 10.0, 10.0],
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
fn pentaho_sample_pdf_math_matches_reference() {
    // Reproduces tools/quoting_editor/sample.pdf:
    // Formiga P110 (250x200), PA2200, 10 parts, Outbox 118.7 x 194.5 x 34.0 mm, Density 12.73%
    let cfg = QuotingConfig::default();
    let mat = *material_by_id("pa2200");
    let v_parts_cm3 = 0.1273 * (250.0 * 200.0 * 34.0 / 1000.0); // 216.41 cm³
    let p = compute_pentaho_pricing(
        10,
        [118.7, 194.5, 34.0],
        v_parts_cm3,
        [250.0, 200.0],
        mat,
        &cfg,
    );

    assert!((p.platform_density_pct - 12.73).abs() < 0.02);
    assert!((p.handling_cost - 659.0).abs() < 0.1);
    assert!((p.printing_build_cost - 820.0).abs() < 0.1);
    assert!((p.printing_parts_cost - 378.7).abs() < 0.5);
    assert!((p.platform_weight_kg - 0.91).abs() < 0.05);
    assert!((p.material_build_cost - 103.9).abs() < 3.0);
    assert!((p.total_build_cost - (p.handling_cost + p.printing_build_cost + p.material_build_cost)).abs() < 1e-6);
    assert!((p.margin_build_price - p.total_build_cost * 1.2).abs() < 1e-6);
    assert!((p.margin_parts_price - p.total_parts_cost * 1.3).abs() < 1e-6);
    assert!((p.per_part_price - (p.margin_parts_price / 10.0)).abs() < 1e-6);
}

#[test]
fn report_excludes_out_of_bounds_parts_and_uses_material() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.material_id = "fs3300".to_owned();
    let pid = job.add_part("Cube", unit_cube_mesh());
    let tr_in = [[1.0, 0.0, 0.0, 20.0], [0.0, 1.0, 0.0, 20.0], [0.0, 0.0, 1.0, 0.0]];
    let tr_out = [[1.0, 0.0, 0.0, 500.0], [0.0, 1.0, 0.0, 20.0], [0.0, 0.0, 1.0, 0.0]];
    job.add_instance(pid, tr_in).expect("in");
    job.add_instance(pid, tr_out).expect("out");

    let rep = BuildReport::generate(&job);
    assert_eq!(rep.included_parts.len(), 1);
    assert_eq!(rep.excluded_oob_count, 1);
    assert_eq!(rep.material.id, "fs3300");
    assert!(rep.margin_build_price > rep.total_build_cost);
    assert!(rep.per_part_price >= rep.config.part_min_price);
    assert!(rep.to_html().contains("FS3300PA"));
    assert!(rep.to_csv().contains("Excluded Out-of-Bounds,1"));
}

#[test]
fn handling_respects_cap_and_min_floor() {
    let cfg = QuotingConfig::default();
    let mat = *material_by_id("pa2200");
    let p_600 = compute_pentaho_pricing(600, [100.0, 100.0, 50.0], 100.0, [250.0, 200.0], mat, &cfg);
    // At cap=500: 200 * 500^-0.482 = 10.01 -> rounded 10.0 -> 600 * 10.0 = 6000.0
    assert!((p_600.handling_cost - 6000.0).abs() < 1.0);
}

#[test]
fn format_money_and_timestamp_work() {
    assert_eq!(format_money_1dp(1581.4), "1,581.4");
    assert_eq!(format_money_1dp(659.0), "659.0");
    assert_eq!(format_money_1dp(140.86), "140.9");
    assert_eq!(format_utc_timestamp(0), "1970-01-01 00:00");
}

#[test]
fn quoting_config_round_trip_serde() {
    let cfg = QuotingConfig {
        company_name: "Hirsh Prototypes".to_owned(),
        logo_png_path: Some("C:/logos/hirsh.png".to_owned()),
        part_margin: 1.35,
        ..QuotingConfig::default()
    };
    let json = serde_json::to_string(&cfg).expect("serialize");
    let parsed: QuotingConfig = serde_json::from_str(&json).expect("deserialize");
    assert_eq!(cfg, parsed);
}

#[test]
fn part_finishing_and_inserts_flow_to_quote_nestc_and_cleaning_sheet() {
    use crate::cleaning_sheet::{CleaningSheet, CleaningSheetConfig, CleaningSheetScope};
    use crate::io::nestc::{read_nestc, write_nestc};
    use crate::model::{PartQuotingParams, ThreadedInsertSpec};
    use std::collections::HashSet;

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Enclosure", unit_cube_mesh());
    if let Some(proto) = job.part_mut(pid) {
        proto.quoting = PartQuotingParams {
            amt_blast: true,
            dye_dipping: true,
            dye_color: "Black".to_owned(),
            paint_coating: false,
            paint_spec: String::new(),
            inserts: vec![ThreadedInsertSpec::from_catalog("m3", 4)],
            shop_notes: "Mask boss faces before dye".to_owned(),
            ..Default::default()
        };
    }
    job.add_instance(
        pid,
        [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]],
    )
    .expect("inst1");
    job.add_instance(
        pid,
        [[1.0, 0.0, 0.0, 40.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]],
    )
    .expect("inst2");

    // Round-trip through .nestc archive.
    let buf = write_nestc(&job).expect("write nestc");
    let reloaded = read_nestc(&buf).expect("read nestc");
    let reloaded_proto = reloaded.part(pid).expect("proto");
    assert!(reloaded_proto.quoting.amt_blast);
    assert_eq!(reloaded_proto.quoting.dye_color, "Black");
    assert_eq!(reloaded_proto.quoting.inserts.iter().map(|i| i.qty_per_part).sum::<u32>(), 4);

    // Quote report includes finishing + inserts and aggregates procurement across 2 instances.
    let rep = BuildReport::generate(&reloaded);
    assert!(rep.finishing_total_cost > 0.0);
    // 2 instances * 4 M3 inserts * (0.90 + 1.80) = 21.60 ILS
    assert!((rep.inserts_total_cost - 21.60).abs() < 1e-6);
    assert_eq!(rep.total_inserts, 8);
    assert_eq!(rep.insert_procurement, vec![("M3".to_owned(), 8)]);
    assert!(rep.addons_total_cost > 0.0);
    assert!(
        (rep.total_build_cost
            - (rep.handling_cost + rep.printing_build_cost + rep.material_build_cost))
            .abs()
            < 1e-6
    );
    assert!(
        (rep.total_parts_cost
            - (rep.handling_cost + rep.printing_parts_cost + rep.material_parts_cost))
            .abs()
            < 1e-6
    );
    let html = rep.to_html();
    assert!(!html.contains("Add-ons:"));
    assert!(!html.contains("Total Inserts:"));
    assert!(html.contains("8 inserts"));
    assert!(html.contains("Inserts: M3"));
    let csv = rep.to_csv();
    assert!(csv.contains("Total Inserts,8"));
    assert!(csv.contains("AMT BLAST"));
    let pdf = rep.to_pdf().expect("pdf with addons");
    assert!(pdf.starts_with(b"%PDF-"));

    // Cleaning sheet prints finishing badges & shop notes.
    let sheet = CleaningSheet::collect(
        &reloaded,
        &HashSet::new(),
        "Enclosure Batch".to_owned(),
        CleaningSheetConfig {
            scope: CleaningSheetScope::AllVisible,
            ..Default::default()
        },
    );
    let cs_html = sheet.to_html();
    assert!(cs_html.contains("AMT BLAST"));
    assert!(cs_html.contains("Dye: Black"));
    assert!(cs_html.contains("4x M3"));
    assert!(cs_html.contains("Mask boss faces before dye"));
}

#[test]
fn quote_lines_consolidate_instances_and_split_multi_finish_options() {
    use crate::model::{PartQuotingParams, ThreadedInsertSpec};

    let mut job = BuildJob::new(MachineProfile::FormigaP110);

    // Part A: 3 instances, no finishing -> 1 consolidated line (qty 3).
    let p_plain = job.add_part("Bracket", unit_cube_mesh());
    for i in 0..3 {
        job.add_instance(
            p_plain,
            [
                [1.0, 0.0, 0.0, 10.0 + (i as f32) * 20.0],
                [0.0, 1.0, 0.0, 10.0],
                [0.0, 0.0, 1.0, 0.0],
            ],
        )
        .expect("plain inst");
    }

    // Part B: 2 instances, 1 finishing option -> 1 consolidated line (qty 2).
    let p_single = job.add_part("Cap", unit_cube_mesh());
    if let Some(proto) = job.part_mut(p_single) {
        proto.quoting.amt_blast = true;
    }
    for i in 0..2 {
        job.add_instance(
            p_single,
            [
                [1.0, 0.0, 0.0, 10.0 + (i as f32) * 20.0],
                [0.0, 1.0, 0.0, 40.0],
                [0.0, 0.0, 1.0, 0.0],
            ],
        )
        .expect("single inst");
    }

    // Part C: 4 instances, 3 options (AMT BLAST + Dye: Black + 2x M3) -> 1 base line + 3 addon lines (each qty 4).
    let p_multi = job.add_part("Enclosure", unit_cube_mesh());
    if let Some(proto) = job.part_mut(p_multi) {
        proto.quoting = PartQuotingParams {
            amt_blast: true,
            dye_dipping: true,
            dye_color: "Black".to_owned(),
            paint_coating: false,
            paint_spec: String::new(),
            inserts: vec![ThreadedInsertSpec::from_catalog("m3", 2)],
            shop_notes: String::new(),
            ..Default::default()
        };
    }
    for i in 0..4 {
        job.add_instance(
            p_multi,
            [
                [1.0, 0.0, 0.0, 10.0 + (i as f32) * 20.0],
                [0.0, 1.0, 0.0, 70.0],
                [0.0, 0.0, 1.0, 0.0],
            ],
        )
        .expect("multi inst");
    }

    let rep = BuildReport::generate(&job);
    // 9 total instances on platform, consolidated into 1 + (1 + 1 + 1) + (1 + 3 + 1) = 9 quote lines.
    assert_eq!(rep.included_parts.len(), 9);
    assert_eq!(rep.quote_lines.len(), 9);

    // Part A: Bracket, qty 3, single line (no add-ons -> no PartTotal row).
    assert_eq!(rep.quote_lines[0].kind, QuoteLineKind::Part);
    assert_eq!(rep.quote_lines[0].name, "Bracket");
    assert_eq!(rep.quote_lines[0].qty, 3);
    assert!(rep.quote_lines[0].finishing_label.is_empty());
    assert!(
        (rep.quote_lines[0].line_total - rep.quote_lines[0].unit_price * 3.0).abs() < 1e-9
    );

    // Part B: Cap, qty 2, base line + AMT BLAST add-on line + PartTotal line.
    assert_eq!(rep.quote_lines[1].kind, QuoteLineKind::Part);
    assert_eq!(rep.quote_lines[1].name, "Cap");
    assert_eq!(rep.quote_lines[1].qty, 2);
    assert_eq!(rep.quote_lines[1].finishing_label, "Base Print");

    assert_eq!(rep.quote_lines[2].kind, QuoteLineKind::Addon);
    assert_eq!(rep.quote_lines[2].name, "Cap");
    assert_eq!(rep.quote_lines[2].qty, 2);
    assert_eq!(rep.quote_lines[2].finishing_label, "AMT BLAST");
    assert!(rep.quote_lines[2].unit_price > 0.0);
    assert!(
        (rep.quote_lines[2].line_total - rep.quote_lines[2].unit_price * 2.0).abs() < 1e-9
    );

    assert_eq!(rep.quote_lines[3].kind, QuoteLineKind::PartTotal);
    assert_eq!(rep.quote_lines[3].name, "Cap");
    assert_eq!(rep.quote_lines[3].qty, 2);
    assert_eq!(rep.quote_lines[3].finishing_label, "Finished Part");
    assert!(
        (rep.quote_lines[3].unit_price
            - (rep.quote_lines[1].unit_price + rep.quote_lines[2].unit_price))
            .abs()
            < 1e-9
    );
    assert!(
        (rep.quote_lines[3].line_total - rep.quote_lines[3].unit_price * 2.0).abs() < 1e-9
    );

    // Part C: Enclosure, qty 4, base line + 3 split option lines + PartTotal line.
    assert_eq!(rep.quote_lines[4].kind, QuoteLineKind::Part);
    assert_eq!(rep.quote_lines[4].name, "Enclosure");
    assert_eq!(rep.quote_lines[4].qty, 4);
    assert_eq!(rep.quote_lines[4].finishing_label, "Base Print");

    let addon_labels: Vec<&str> = rep.quote_lines[5..8]
        .iter()
        .map(|l| {
            assert_eq!(l.kind, QuoteLineKind::Addon);
            assert_eq!(l.name, "Enclosure");
            assert_eq!(l.qty, 4);
            assert!((l.line_total - l.unit_price * 4.0).abs() < 1e-9);
            l.finishing_label.as_str()
        })
        .collect();
    assert_eq!(addon_labels, vec!["AMT BLAST", "Dye: Black", "2x M3"]);

    assert_eq!(rep.quote_lines[8].kind, QuoteLineKind::PartTotal);
    assert_eq!(rep.quote_lines[8].name, "Enclosure");
    assert_eq!(rep.quote_lines[8].qty, 4);
    assert_eq!(rep.quote_lines[8].finishing_label, "Finished Part");
    let enc_expected_unit: f64 = rep.quote_lines[4..8].iter().map(|l| l.unit_price).sum();
    assert!((rep.quote_lines[8].unit_price - enc_expected_unit).abs() < 1e-9);
    assert!(
        (rep.quote_lines[8].line_total - rep.quote_lines[8].unit_price * 4.0).abs() < 1e-9
    );

    // Table total must sum billable rows (Part + Addon) without double-counting PartTotal.
    let expected_total: f64 =
        rep.quote_lines[0].line_total + rep.quote_lines[3].line_total + rep.quote_lines[8].line_total;
    assert!((rep.parts_table_total() - expected_total).abs() < 1e-9);

    // Aggregated post-process breakdown combines AMT BLAST across Cap (2) + Enclosure (4) = 6 parts.
    assert_eq!(rep.post_process_breakdown.len(), 3);
    assert_eq!(rep.post_process_breakdown[0].label, "AMT BLAST");
    assert_eq!(rep.post_process_breakdown[0].part_qty, 6);
    assert_eq!(rep.post_process_breakdown[0].insert_qty, None);
    assert_eq!(rep.post_process_breakdown[1].label, "Dye: Black");
    assert_eq!(rep.post_process_breakdown[1].part_qty, 4);
    assert_eq!(rep.post_process_breakdown[1].insert_qty, None);
    assert_eq!(rep.post_process_breakdown[2].label, "Inserts: M3");
    assert_eq!(rep.post_process_breakdown[2].part_qty, 4);
    assert_eq!(rep.post_process_breakdown[2].insert_qty, Some(8));

    // Insert add-on line carries the multiplied total insert count (4 parts * 2 M3 = 8).
    let m3_line = rep
        .quote_lines
        .iter()
        .find(|l| l.kind == QuoteLineKind::Addon && l.finishing_label == "2x M3")
        .expect("M3 addon line");
    assert_eq!(m3_line.total_inserts, 8);
    assert_eq!(m3_line.display_finishing_label(), "2x M3 (8 total)");

    // HTML prints consolidated parts table (no `no-print` class on `.parts-appendix`) and post-process breakdown.
    let html = rep.to_html();
    assert!(!html.contains("parts-appendix no-print"));
    assert!(html.contains("parts-appendix\""));
    assert!(html.contains(">Qty</th>"));
    assert!(html.contains("Finish Summary"));
    assert!(html.contains("Notes</th>"));
    assert!(html.contains("class=\"note-box\""));
    assert!(html.contains("AMT BLAST"));
    assert!(html.contains("Dye: Black"));
    assert!(html.contains("2x M3 (8 total)"));
    assert!(html.contains("8 inserts"));
    assert!(html.contains("Post-Processing &amp; Hardware Summary"));
    assert!(html.contains("Total Qty</th>"));
    assert!(html.contains("Inserts: M3"));

    let csv = rep.to_csv();
    assert!(csv.contains("Qty,Line Type,Part,"));
    assert!(csv.contains("3,Part,Bracket,"));
    assert!(csv.contains("2,Part,Cap,"));
    assert!(csv.contains("2,Option,Cap,,,,,,AMT BLAST,"));
    assert!(csv.contains("2,PartTotal,Cap,,,,,,Finished Part,"));
    assert!(csv.contains("4,Part,Enclosure,"));
    assert!(csv.contains("4,Option,Enclosure,,,,,,AMT BLAST,"));
    assert!(csv.contains("4,Option,Enclosure,,,,,,Dye: Black,"));
    assert!(csv.contains("4,Option,Enclosure,,,,,,2x M3,"));
    assert!(csv.contains("4,PartTotal,Enclosure,,,,,,Finished Part,"));
    assert!(csv.contains("Post-Process,Parts,Inserts,Base Cost,Quoted Price"));
    assert!(csv.contains("AMT BLAST,6,,"));
    assert!(csv.contains("Inserts: M3,4,8,"));
    assert!(csv.contains("Total Post-Processing,,8,"));
}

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
fn mixed_size_parts_allocate_base_price_proportionally_and_reconcile() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let p_big = job.add_part("Housing", box_mesh(80.0, 80.0, 60.0));
    let p_small = job.add_part("Clip", box_mesh(10.0, 10.0, 10.0));

    job.add_instance(
        p_big,
        [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]],
    )
    .expect("big");
    for i in 0..4 {
        job.add_instance(
            p_small,
            [
                [1.0, 0.0, 0.0, 110.0 + (i as f32) * 20.0],
                [0.0, 1.0, 0.0, 10.0],
                [0.0, 0.0, 1.0, 0.0],
            ],
        )
        .expect("small");
    }

    let rep = BuildReport::generate(&job);
    assert_eq!(rep.quote_lines.len(), 2);
    let big_line = &rep.quote_lines[0];
    let small_line = &rep.quote_lines[1];
    assert_eq!(big_line.name, "Housing");
    assert_eq!(small_line.name, "Clip");

    // Housing (384 cm3) must be substantially more expensive than a tiny 1 cm3 clip.
    assert!(
        big_line.unit_price > small_line.unit_price * 2.5,
        "expected Housing ({:.2}) >> Clip ({:.2})",
        big_line.unit_price,
        small_line.unit_price
    );

    // Because neither part hits the 30 ILS floor (N=5 handling alone > 30 ILS),
    // the sum of Parts Table line totals must reconcile exactly with Page 1 margin_parts_price.
    let table_total: f64 = rep.quote_lines.iter().map(|l| l.line_total).sum();
    assert!(
        (table_total - rep.margin_parts_price).abs() < 1e-6,
        "table_total={table_total:.4} vs margin_parts_price={:.4}",
        rep.margin_parts_price
    );
}

#[test]
fn identical_parts_preserve_equal_unit_pricing() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Bracket", box_mesh(30.0, 30.0, 30.0));
    for i in 0..5 {
        job.add_instance(
            pid,
            [
                [1.0, 0.0, 0.0, 10.0 + (i as f32) * 40.0],
                [0.0, 1.0, 0.0, 10.0],
                [0.0, 0.0, 1.0, 0.0],
            ],
        )
        .expect("inst");
    }

    let rep = BuildReport::generate(&job);
    assert_eq!(rep.quote_lines.len(), 1);
    assert!(
        (rep.quote_lines[0].unit_price - rep.per_part_price).abs() < 1e-6,
        "identical batch should match flat per_part_price"
    );
}

#[test]
fn zero_volume_and_degenerate_parts_fall_back_safely() {
    let mat = *material_by_id("pa2200");
    let costs = allocate_part_base_unit_costs(
        &[(2, [0.0, 0.0, 0.0], 0.0), (2, [f32::NAN, 0.0, 0.0], f64::NAN)],
        100.0,
        80.0,
        120.0,
        mat,
    );
    assert_eq!(costs.len(), 2);
    // Falls back cleanly to equal 1/4 share: (100 + 80 + 120) / 4 = 75.0
    for &c in &costs {
        assert!(c.is_finite());
        assert!((c - 75.0).abs() < 1e-9);
    }
}

#[test]
fn bed_metadata_roundtrips_nestc_and_flows_to_report_outputs() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.metadata.bed_name = "Bed-04 / PA2200".to_owned();
    job.metadata.quote_number = "Q-2026-0142".to_owned();
    job.metadata.order_number = "ORD-1042".to_owned();
    job.metadata.customer = "Acme Robotics".to_owned();
    job.metadata.prepared_by = "Alex".to_owned();
    job.metadata.notes = "Rush 48h turnaround".to_owned();
    let pid = job.add_part("Housing", box_mesh(25.0, 25.0, 25.0));
    let _ = job.add_instance(
        pid,
        [
            [1.0, 0.0, 0.0, 10.0],
            [0.0, 1.0, 0.0, 10.0],
            [0.0, 0.0, 1.0, 0.0],
        ],
    );

    let bytes = crate::io::nestc::write_nestc(&job).expect("write nestc");
    let loaded = crate::io::nestc::read_nestc(&bytes).expect("read nestc");
    assert_eq!(loaded.metadata, job.metadata);

    let rep = BuildReport::generate(&loaded);
    assert_eq!(rep.default_export_stem(), "Q-2026-0142_Bed-04___PA2200");

    let html = rep.to_html();
    assert!(html.contains("Q-2026-0142"));
    assert!(html.contains("Bed-04 / PA2200"));
    assert!(html.contains("Acme Robotics"));
    assert!(html.contains("Alex"));
    assert!(html.contains("Rush 48h turnaround"));

    let csv = rep.to_csv();
    assert!(csv.contains("Quote Number,Q-2026-0142"));
    assert!(csv.contains("Bed Name,Bed-04 / PA2200"));
    assert!(csv.contains("Customer,Acme Robotics"));
    assert!(csv.contains("Prepared By,Alex"));
    assert!(csv.contains("Notes,Rush 48h turnaround"));

    let pdf = rep.to_pdf().expect("pdf with metadata");
    assert!(pdf.starts_with(b"%PDF-"));

    let cs = crate::cleaning_sheet::CleaningSheet::collect(
        &loaded,
        &std::collections::HashSet::new(),
        String::new(),
        crate::cleaning_sheet::CleaningSheetConfig {
            scope: crate::cleaning_sheet::CleaningSheetScope::InsideMachine,
            ..Default::default()
        },
    );
    let cs_html = cs.to_html();
    assert!(cs_html.contains("Bed-04 / PA2200"));
    assert!(cs_html.contains("Order #"));
    assert!(cs_html.contains("ORD-1042"));
    assert!(!cs_html.contains("Quote #:"));
    assert!(cs_html.contains("Acme Robotics"));
    assert!(cs_html.contains("Alex"));
    assert!(cs_html.contains("Rush 48h turnaround"));
}

#[test]
fn paint_finishes_multicolor_laser_and_hebrew_text_flow_to_quote_and_nestc() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.metadata.bed_name = "מגש בדיקה 01".to_owned();
    job.metadata.customer = "לקוח לדוגמה".to_owned();
    let pid = job.add_part("Cover", box_mesh(30.0, 30.0, 10.0));
    if let Some(p) = job.part_mut(pid) {
        p.quoting.paint_coating = true;
        p.quoting.paint_finishes = vec![
            crate::model::PaintFinish::Shiny,
            crate::model::PaintFinish::SilkMatt,
        ];
        p.quoting.paint_colors = vec!["Black".to_owned(), "Red".to_owned()];
        p.quoting.laser_marking = true;
        p.quoting.laser_spec = "Logo + S/N".to_owned();
    }
    let _ = job.add_instance(
        pid,
        [
            [1.0, 0.0, 0.0, 10.0],
            [0.0, 1.0, 0.0, 10.0],
            [0.0, 0.0, 1.0, 0.0],
        ],
    );

    let bytes = crate::io::nestc::write_nestc(&job).expect("write nestc");
    let loaded = crate::io::nestc::read_nestc(&bytes).expect("read nestc");
    assert_eq!(loaded.metadata.bed_name, "מגש בדיקה 01");
    let loaded_q = &loaded.part(pid).expect("part").quoting;
    assert_eq!(
        loaded_q.paint_finishes,
        vec![
            crate::model::PaintFinish::Shiny,
            crate::model::PaintFinish::SilkMatt,
        ]
    );
    assert_eq!(loaded_q.paint_colors, vec!["Black", "Red"]);
    assert!(loaded_q.laser_marking);
    assert_eq!(loaded_q.laser_spec, "Logo + S/N");

    let rep = BuildReport::generate(&loaded);
    let html = rep.to_html();
    assert!(html.contains("Paint: Shiny, Silk Matt | Black + Red"));
    assert!(html.contains("Laser: Logo + S/N"));
    assert!(html.contains("מגש בדיקה 01"));
    assert!(html.contains("לקוח לדוגמה"));

    let mut no_table_cfg = QuotingConfig::for_job(&loaded);
    no_table_cfg.include_parts_table = false;
    let rep_no_table = BuildReport::generate_with_config(&loaded, &no_table_cfg);
    assert!(!rep_no_table.to_html().contains("parts-appendix\""));
    let pdf_no_table = rep_no_table.to_pdf().expect("pdf without parts table");
    assert!(pdf_no_table.starts_with(b"%PDF-"));
    // Without the parts appendix, only 1 page is emitted.
    let pdf_text = String::from_utf8_lossy(&pdf_no_table);
    assert!(pdf_text.contains("/Count 1"));
}

#[test]
fn formula_template_and_custom_expression_eval_and_fallback() {
    use crate::formula::{FormulaContext, FormulaTemplate, eval_formula, validate_formula};

    let ctx = FormulaContext {
        base: 20.0,
        rate: 0.5,
        min_fee: 10.0,
        area: 100.0,
        volume: 30.0,
        bbox_vol: 60.0,
        x: 50.0,
        y: 40.0,
        z: 30.0,
        qty: 5.0,
        build_qty: 10.0,
        hw: 1.0,
        labor: 2.0,
        dims: 4.0,
        support_area: 15.0,
        support_vol: 6.0,
        shadow_area: 12.0,
    };

    assert!((FormulaTemplate::Standard.evaluate(&ctx) - 70.0).abs() < 1e-9);
    assert!((FormulaTemplate::FlatPerPart.evaluate(&ctx) - 20.0).abs() < 1e-9);
    assert!((FormulaTemplate::AreaOnly.evaluate(&ctx) - 50.0).abs() < 1e-9);
    assert!((FormulaTemplate::VolumeBased.evaluate(&ctx) - 35.0).abs() < 1e-9);
    assert!((FormulaTemplate::BoundingBoxVolume.evaluate(&ctx) - 50.0).abs() < 1e-9);

    assert!(validate_formula("base + area * rate * 0.8").is_ok());
    let custom_val = eval_formula("max(min_fee, base + volume * rate)", &ctx).expect("valid");
    assert!((custom_val - 35.0).abs() < 1e-9);

    // Hostile / invalid expression never panics and falls back to Standard.
    assert!(validate_formula("1 / 0").is_err());
    assert!(validate_formula("unknown_var + 1").is_err());
    assert!(eval_formula("clamp(1, 10^308*10 - 10^308*10, 10^308*10 - 10^308*10)", &ctx).is_err());
    let fallback = FormulaTemplate::Custom("1 / 0".to_owned()).evaluate(&ctx);
    assert!((fallback - 70.0).abs() < 1e-9);
}

#[test]
fn qty_decay_modes_and_floor_clamping() {
    let mut cfg = QtyDecayConfig {
        mode: QtyDecayMode::PowerLaw,
        power_exp: -0.2,
        exp_rate: 0.05,
        min_multiplier: 0.50,
        cap_qty: 100,
        tiers: vec![
            QtyDecayTier { min_qty: 1, multiplier: 1.0 },
            QtyDecayTier { min_qty: 10, multiplier: 0.85 },
            QtyDecayTier { min_qty: 50, multiplier: 0.70 },
        ],
    };
    assert!((cfg.multiplier_for_qty(1) - 1.0).abs() < 1e-9);
    let m10 = cfg.multiplier_for_qty(10);
    let m50 = cfg.multiplier_for_qty(50);
    assert!(m10 < 1.0 && m50 < m10 && m50 >= 0.50);

    cfg.mode = QtyDecayMode::Exponential;
    let e10 = cfg.multiplier_for_qty(10);
    let e100 = cfg.multiplier_for_qty(100);
    assert!(e10 < 1.0 && e100 < e10 && e100 >= 0.50);

    cfg.mode = QtyDecayMode::SteppedTiers;
    assert!((cfg.multiplier_for_qty(5) - 1.0).abs() < 1e-9);
    assert!((cfg.multiplier_for_qty(10) - 0.85).abs() < 1e-9);
    assert!((cfg.multiplier_for_qty(50) - 0.70).abs() < 1e-9);
}

#[test]
fn quoting_db_live_insert_material_and_sample_preview_update() {
    use crate::model::ThreadedInsertSpec;

    let mut cfg = QuotingConfig::default();
    if let Some(m3) = cfg.inserts.iter_mut().find(|i| i.thread == "M3") {
        m3.unit_hw_cost = 10.0;
        m3.unit_labor_cost = 5.0;
    }
    if let Some(pp) = cfg.post_processes.iter_mut().find(|p| p.id == "amt_blast") {
        pp.base_fee = 50.0;
        pp.area_rate = 0.0;
        pp.volume_rate = 0.0;
        pp.min_order_price = 0.0;
    }
    cfg.part_qty_decay = QtyDecayConfig {
        mode: QtyDecayMode::SteppedTiers,
        tiers: vec![
            QtyDecayTier { min_qty: 1, multiplier: 1.0 },
            QtyDecayTier { min_qty: 20, multiplier: 0.75 },
        ],
        ..Default::default()
    };

    let mut quoting = PartQuotingParams::default();
    quoting.amt_blast = true;
    quoting.inserts.push(ThreadedInsertSpec::from_catalog("m3", 2));

    let input_1 = SamplePartQuoteInput {
        qty: 1,
        quoting: quoting.clone(),
        ..Default::default()
    };
    let input_20 = SamplePartQuoteInput {
        qty: 20,
        quoting,
        ..Default::default()
    };

    let p1 = compute_sample_part_quote(&input_1, [200.0, 250.0], "pa2200", &cfg);
    let p20 = compute_sample_part_quote(&input_20, [200.0, 250.0], "pa2200", &cfg);

    // 50 (AMT) + 2 * (10 + 5) (M3) = 80 pre-margin; * 1.3 part_margin = 104.0
    assert!((p1.addons_quoted_per_part - 104.0).abs() < 1e-6);
    assert!((p1.part_qty_decay_multiplier - 1.0).abs() < 1e-9);
    assert!((p20.part_qty_decay_multiplier - 0.75).abs() < 1e-9);
    assert!(p20.unit_price < p1.unit_price);
}

#[test]
fn legacy_quoting_json_deserializes_with_defaults() {
    let legacy = r#"{"currency_code":"USD","amt_base_fee":42.0,"laser_base_fee":22.0}"#;
    let cfg = serde_json::from_str::<QuotingConfig>(legacy)
        .expect("legacy json")
        .sanitized();
    assert_eq!(cfg.currency_code, "USD");
    assert!(!cfg.materials.is_empty());
    assert!(!cfg.inserts.is_empty());
    assert!(!cfg.machines.is_empty());
    let amt = cfg.post_process_by_id("amt_blast").expect("amt_blast");
    assert!((amt.base_fee - 42.0).abs() < 1e-9);
    let laser = cfg.post_process_by_id("laser_marking").expect("laser");
    assert!((laser.base_fee - 22.0).abs() < 1e-9);
}

#[test]
fn sanitized_quoting_config_backfills_m1_6_and_m2_inserts_in_order() {
    let mut cfg = QuotingConfig::default();
    cfg.inserts.retain(|i| !i.id.eq_ignore_ascii_case("m2"));
    assert!(cfg.insert_item_by_key("m2").is_none());

    let sanitized = cfg.sanitized();
    let threads: Vec<&str> = sanitized.inserts.iter().take(4).map(|i| i.thread.as_str()).collect();
    assert_eq!(threads, vec!["M1.6", "M2", "M2.5", "M3"]);

    // Also verify when both M1.6 and M2 are absent.
    let mut cfg_both = QuotingConfig::default();
    cfg_both
        .inserts
        .retain(|i| !i.id.eq_ignore_ascii_case("m1.6") && !i.id.eq_ignore_ascii_case("m2"));
    let sanitized_both = cfg_both.sanitized();
    let threads_both: Vec<&str> = sanitized_both.inserts.iter().take(4).map(|i| i.thread.as_str()).collect();
    assert_eq!(threads_both, vec!["M1.6", "M2", "M2.5", "M3"]);
}

#[test]
fn estimate_build_hours_handles_zero_and_positive_heights() {
    let mut cfg = QuotingConfig::default();
    cfg.build_rate_mm_per_hr = 15.0;
    cfg.setup_hrs = 1.5;

    assert_eq!(estimate_build_hours(0.0, &cfg), 0.0);
    assert_eq!(estimate_build_hours(-5.0, &cfg), 0.0);
    assert_eq!(estimate_build_hours(f64::NAN, &cfg), 0.0);
    // 45 mm / 15 mm/hr = 3.0 hr + 1.5 hr setup = 4.5 hr
    assert!((estimate_build_hours(45.0, &cfg) - 4.5).abs() < 1e-9);
}

#[test]
fn sinterbox_groups_cage_and_enclosed_parts_as_single_unit_with_qty() {
    use crate::cleaning_sheet::{CleaningSheet, CleaningSheetConfig, CleaningSheetScope};
    use crate::model::transform_from_translation_euler_deg;
    use crate::sinterbox::{SinterboxConfig, create_sinterbox};

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Clip", box_mesh(12.0, 12.0, 10.0));
    let i1 = job
        .add_instance(
            pid,
            transform_from_translation_euler_deg([40.0, 40.0, 5.0], [0.0, 0.0, 0.0]),
        )
        .expect("i1");
    let i2 = job
        .add_instance(
            pid,
            transform_from_translation_euler_deg([60.0, 40.0, 5.0], [0.0, 0.0, 0.0]),
        )
        .expect("i2");
    let cfg = SinterboxConfig {
        label_enabled: false,
        ..Default::default()
    };
    let res = create_sinterbox(&mut job, &[i1, i2], &cfg, None).expect("create sinterbox");

    let rep = BuildReport::generate(&job);
    assert_eq!(rep.included_parts.len(), 1);
    assert_eq!(rep.quote_lines.len(), 1);
    assert_eq!(rep.quote_lines[0].qty, 1);
    assert!(rep.quote_lines[0].name.contains("×2"));

    let sheet = CleaningSheet::collect(
        &job,
        &std::collections::HashSet::new(),
        "SinterboxBed".to_owned(),
        CleaningSheetConfig {
            scope: CleaningSheetScope::AllVisible,
            ..Default::default()
        },
    );
    assert_eq!(sheet.items.len(), 1);
    assert_eq!(sheet.total_instances, 2);
    assert_eq!(sheet.items[0].part_id, pid);
    assert_ne!(sheet.items[0].part_id, res.cage_part_id);
    assert_eq!(sheet.items[0].name, "Clip");
    assert_eq!(sheet.items[0].qty, 2);
    assert!(sheet.items[0].inside_sinterbox);
    let html = sheet.to_html();
    assert!(html.contains("Printed inside Sinterbox"));
    assert!(!sheet.items[0].instance_ids.contains(&res.cage_instance_id));
}

#[test]
fn per_instance_quoting_splits_report_and_cleaning_sheet_lines_and_roundtrips_nestc() {
    use crate::cleaning_sheet::{CleaningSheet, CleaningSheetConfig, CleaningSheetScope};
    use crate::io::nestc::{read_nestc, write_nestc};
    use crate::model::transform_from_translation_euler_deg;

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Knob", box_mesh(15.0, 15.0, 15.0));
    let i1 = job
        .add_instance(
            pid,
            transform_from_translation_euler_deg([20.0, 20.0, 0.0], [0.0, 0.0, 0.0]),
        )
        .expect("i1");
    let i2 = job
        .add_instance(
            pid,
            transform_from_translation_euler_deg([60.0, 20.0, 0.0], [0.0, 0.0, 0.0]),
        )
        .expect("i2");

    job.instances[0].quoting = Some(PartQuotingParams {
        dye_dipping: true,
        dye_color: "Black".to_owned(),
        ..Default::default()
    });
    job.instances[1].quoting = Some(PartQuotingParams {
        dye_dipping: true,
        dye_color: "White".to_owned(),
        ..Default::default()
    });

    let rep = BuildReport::generate(&job);
    let main_lines: Vec<_> = rep
        .quote_lines
        .iter()
        .filter(|l| l.kind == QuoteLineKind::Part)
        .collect();
    assert_eq!(main_lines.len(), 2);
    assert!(rep.quote_lines.iter().any(|l| l.kind == QuoteLineKind::Addon && l.finishing_label.contains("Black")));
    assert!(rep.quote_lines.iter().any(|l| l.kind == QuoteLineKind::Addon && l.finishing_label.contains("White")));

    let sheet = CleaningSheet::collect(
        &job,
        &std::collections::HashSet::new(),
        "PerInst".to_owned(),
        CleaningSheetConfig {
            scope: CleaningSheetScope::AllVisible,
            ..Default::default()
        },
    );
    assert_eq!(sheet.items.len(), 2);

    let bytes = write_nestc(&job).expect("write");
    let loaded = read_nestc(&bytes).expect("read");
    assert_eq!(
        loaded.instances.iter().find(|i| i.id == i1).and_then(|i| i.quoting.as_ref()).map(|q| q.dye_color.as_str()),
        Some("Black")
    );
    assert_eq!(
        loaded.instances.iter().find(|i| i.id == i2).and_then(|i| i.quoting.as_ref()).map(|q| q.dye_color.as_str()),
        Some("White")
    );
}

#[test]
fn amt_blast_accounts_for_volume_and_enforces_min_order_price() {
    use crate::model::transform_from_translation_euler_deg;

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid_small = job.add_part("Small", box_mesh(10.0, 10.0, 10.0)); // 1 cm³
    let _i1 = job
        .add_instance(
            pid_small,
            transform_from_translation_euler_deg([20.0, 20.0, 0.0], [0.0, 0.0, 0.0]),
        )
        .expect("i1");
    if let Some(p) = job.part_mut(pid_small) {
        p.quoting.amt_blast = true;
    }

    let mut cfg = QuotingConfig::for_job(&job);
    if let Some(pp) = cfg.post_processes.iter_mut().find(|p| p.id == "amt_blast") {
        pp.base_fee = 10.0;
        pp.area_rate = 0.0;
        pp.volume_rate = 2.0;
        pp.min_fee = 0.0;
        pp.min_order_price = 100.0;
    }

    // Single 1 cm³ part: raw = 10 + 2*1 = 12 < 100 min_order_price => clamped to 100.0
    let rep_small = BuildReport::generate_with_config(&job, &cfg);
    assert!((rep_small.finishing_total_cost - 100.0).abs() < 1e-6);

    // Big 100 cm³ part: raw = 10 + 2*100 = 210 > 100 min_order_price => 210.0
    let mut job_big = BuildJob::new(MachineProfile::FormigaP110);
    let pid_b = job_big.add_part("Big", box_mesh(100.0, 100.0, 10.0));
    job_big
        .add_instance(
            pid_b,
            transform_from_translation_euler_deg([20.0, 20.0, 0.0], [0.0, 0.0, 0.0]),
        )
        .expect("ib");
    if let Some(p) = job_big.part_mut(pid_b) {
        p.quoting.amt_blast = true;
    }
    let rep_big = BuildReport::generate_with_config(&job_big, &cfg);
    assert!((rep_big.finishing_total_cost - 210.0).abs() < 1e-6);
}

#[test]
fn amt_blast_defaults_to_volume_only_0_1_ils_per_cc() {
    use crate::model::transform_from_translation_euler_deg;

    let cfg = QuotingConfig::default();
    let amt = cfg.post_process_by_id("amt_blast").expect("amt_blast");
    assert!((amt.base_fee - 0.0).abs() < 1e-9);
    assert!((amt.area_rate - 0.0).abs() < 1e-9);
    assert!((amt.volume_rate - 0.10).abs() < 1e-9);
    assert!((amt.min_order_price - 80.0).abs() < 1e-9);

    // 1000 cm³ part (100x100x100 mm) -> 1000 * 0.10 = 100.0 ILS (> 80.0 min order).
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Large", box_mesh(100.0, 100.0, 100.0));
    job.add_instance(
        pid,
        transform_from_translation_euler_deg([20.0, 20.0, 0.0], [0.0, 0.0, 0.0]),
    )
    .expect("inst");
    if let Some(p) = job.part_mut(pid) {
        p.quoting.amt_blast = true;
    }
    let rep = BuildReport::generate_with_config(&job, &cfg);
    assert!((rep.finishing_total_cost - 100.0).abs() < 1e-6);

    // Untouched legacy saved defaults (20 base, 0.12 area, 0 vol, 0 min_order) migrate cleanly.
    let mut legacy = QuotingConfig::default();
    if let Some(pp) = legacy.post_processes.iter_mut().find(|p| p.id == "amt_blast") {
        pp.base_fee = 20.0;
        pp.area_rate = 0.12;
        pp.volume_rate = 0.0;
        pp.min_order_price = 0.0;
    }
    let migrated = legacy.sanitized();
    let migrated_amt = migrated.post_process_by_id("amt_blast").expect("amt_blast");
    assert!((migrated_amt.base_fee - 0.0).abs() < 1e-9);
    assert!((migrated_amt.area_rate - 0.0).abs() < 1e-9);
    assert!((migrated_amt.volume_rate - 0.10).abs() < 1e-9);
    assert!((migrated_amt.min_order_price - 80.0).abs() < 1e-9);
}

#[test]
fn dye_dipping_differentiates_black_vs_other_colors() {
    let mut cfg = QuotingConfig::default();
    cfg.dye_other_color_surcharge = 25.0;

    let q_black = PartQuotingParams {
        dye_dipping: true,
        dye_color: "Black".to_owned(),
        ..Default::default()
    };
    let q_red = PartQuotingParams {
        dye_dipping: true,
        dye_color: "Red".to_owned(),
        ..Default::default()
    };

    let (fin_black, _) = compute_part_addons_cost(50.0, &q_black, &cfg);
    let (fin_red, _) = compute_part_addons_cost(50.0, &q_red, &cfg);
    assert!((fin_red - fin_black - 25.0).abs() < 1e-9);
}

#[test]
fn paint_color_is_listed_in_breakdown_but_excluded_from_automated_pricing() {
    use crate::model::{PaintFinish, transform_from_translation_euler_deg};

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Cover", box_mesh(20.0, 20.0, 10.0));
    job.add_instance(
        pid,
        transform_from_translation_euler_deg([20.0, 20.0, 0.0], [0.0, 0.0, 0.0]),
    )
    .expect("i1");
    if let Some(p) = job.part_mut(pid) {
        p.quoting.paint_coating = true;
        p.quoting.paint_finishes = vec![PaintFinish::Matt];
        p.quoting.paint_colors = vec!["RAL 7016".to_owned()];
    }

    let rep = BuildReport::generate(&job);
    assert_eq!(rep.finishing_total_cost, 0.0);
    assert!(rep
        .quote_lines
        .iter()
        .any(|l| l.kind == QuoteLineKind::Addon && l.finishing_label.contains("RAL 7016")));
    assert!(rep
        .post_process_breakdown
        .iter()
        .any(|r| r.label.contains("RAL 7016") && r.quoted_price == 0.0));
}

#[test]
fn part_rows_consolidate_finish_summary_notes_and_html_thumbnails() {
    use crate::model::{PartQuotingParams, ThreadedInsertSpec, transform_from_translation_euler_deg};

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let p_a = job.add_part("Housing", box_mesh(30.0, 20.0, 15.0));
    if let Some(p) = job.part_mut(p_a) {
        p.quoting = PartQuotingParams {
            amt_blast: true,
            dye_dipping: true,
            dye_color: "Black".to_owned(),
            inserts: vec![ThreadedInsertSpec::from_catalog("m3", 4)],
            shop_notes: "Check M3 depth".to_owned(),
            ..Default::default()
        };
    }
    let p_b = job.add_part("Spacer", box_mesh(10.0, 10.0, 5.0));
    for i in 0..2 {
        job.add_instance(
            p_a,
            transform_from_translation_euler_deg([20.0 + i as f32 * 40.0, 20.0, 0.0], [0.0; 3]),
        )
        .expect("place a");
    }
    job.add_instance(
        p_b,
        transform_from_translation_euler_deg([20.0, 70.0, 0.0], [0.0; 3]),
    )
    .expect("place b");

    let mut rep = BuildReport::generate(&job);
    rep.part_thumbnails.insert(p_a.0, vec![0x89, 0x50, 0x4E, 0x47]);

    assert_eq!(rep.part_rows.len(), 2);
    assert_eq!(rep.part_rows[0].name, "Housing");
    assert_eq!(rep.part_rows[0].qty, 2);
    assert_eq!(rep.part_rows[0].instance_ids.len(), 2);
    assert_eq!(
        rep.part_rows[0].finish_summary,
        "AMT BLAST, Dye: Black, 4x M3 (8 total)"
    );
    assert_eq!(rep.part_rows[0].notes, "Check M3 depth");

    assert_eq!(rep.part_rows[1].name, "Spacer");
    assert_eq!(rep.part_rows[1].qty, 1);
    assert!(rep.part_rows[1].finish_summary.is_empty());
    assert!(rep.part_rows[1].notes.is_empty());

    let part_rows_sum: f64 = rep.part_rows.iter().map(|r| r.line_total).sum();
    assert!(
        (part_rows_sum - rep.parts_table_total()).abs() < 1e-6,
        "part_rows sum {part_rows_sum} must match parts_table_total {}",
        rep.parts_table_total()
    );

    let html = rep.to_html();
    assert!(html.contains("Finish Summary"));
    assert!(html.contains("class=\"part-thumb\""));
    assert!(html.contains("<span class=\"ftag\">AMT BLAST</span>"));
    assert!(html.contains("<span class=\"ftag\">Dye: Black</span>"));
    assert!(html.contains("<span class=\"ftag\">4x M3 (8 total)</span>"));
    assert!(html.contains("<div class=\"note-box\">Check M3 depth</div>"));
    assert!(html.contains("<div class=\"note-box\"></div>"));
}

#[test]
fn non_amt_min_order_price_volume_formula_no_double_charge_and_csv_tab_guard() {
    use crate::model::transform_from_translation_euler_deg;

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Cube", box_mesh(10.0, 10.0, 10.0)); // 1 cm³
    job.add_instance(
        pid,
        transform_from_translation_euler_deg([20.0, 20.0, 0.0], [0.0, 0.0, 0.0]),
    )
    .expect("inst");
    if let Some(p) = job.part_mut(pid) {
        p.quoting.dye_dipping = true;
        p.quoting.amt_blast = true;
    }

    let mut cfg = QuotingConfig::for_job(&job);
    if let Some(pp) = cfg.post_processes.iter_mut().find(|p| p.id == "dye_dipping") {
        pp.base_fee = 5.0;
        pp.area_rate = 0.0;
        pp.volume_rate = 0.0;
        pp.min_order_price = 50.0;
    }
    if let Some(pp) = cfg.post_processes.iter_mut().find(|p| p.id == "amt_blast") {
        pp.base_fee = 0.0;
        pp.area_rate = 0.0;
        pp.volume_rate = 10.0;
        pp.min_order_price = 0.0;
        pp.formula = FormulaTemplate::VolumeBased;
    }

    let rep = BuildReport::generate_with_config(&job, &cfg);
    // Dye dipping clamped to 50.0 + AMT BLAST 1 * 10.0 (not 20.0 double-charged) = 60.0.
    assert!((rep.finishing_total_cost - 60.0).abs() < 1e-6);
    assert!(current_timestamp_string().ends_with(" UTC"));
    assert_eq!(csv_cell("\t=1+1"), "'\t=1+1");
    assert_eq!(csv_cell("\r=1+1"), "\"'\r=1+1\"");

    // Non-black dye surcharge still applies when dye base/area cost is zero.
    let mut q_dye = PartQuotingParams::default();
    q_dye.dye_dipping = true;
    q_dye.dye_color = "Red".to_owned();
    let mut cfg_dye = QuotingConfig::for_job(&job);
    cfg_dye.dye_other_color_surcharge = 25.0;
    if let Some(pp) = cfg_dye.post_processes.iter_mut().find(|p| p.id == "dye_dipping") {
        pp.base_fee = 0.0;
        pp.area_rate = 0.0;
        pp.volume_rate = 0.0;
        pp.min_order_price = 0.0;
    }
    let items = compute_part_addon_items(10.0, &q_dye, &cfg_dye);
    assert!(items.iter().any(|(lbl, c, _)| lbl == "Dye: Red" && (*c - 25.0).abs() < 1e-6));
}

#[test]
fn multi_bed_quote_shared_order_and_overflow() {
    use crate::model::{ThreadedInsertSpec, transform_from_translation_euler_deg};

    let mut job = BuildJob::new(MachineProfile::FormigaP110); // 200x250x330
    let pid = job.add_part("Housing", box_mesh(60.0, 60.0, 40.0));
    if let Some(p) = job.part_mut(pid) {
        p.quoting.amt_blast = true;
        p.quoting
            .inserts
            .push(ThreadedInsertSpec::from_catalog("m3", 2));
    }

    // 8 parts inside the machine envelope (2x2x2 grid).
    for iz in 0..2 {
        for iy in 0..2 {
            for ix in 0..2 {
                job.add_instance(
                    pid,
                    transform_from_translation_euler_deg(
                        [20.0 + ix as f32 * 70.0, 20.0 + iy as f32 * 70.0, iz as f32 * 50.0],
                        [0.0, 0.0, 0.0],
                    ),
                )
                .expect("on-bed inst");
            }
        }
    }
    // 12 overflow parts placed in +X overflow strip outside the 200mm X envelope.
    for i in 0..12 {
        job.add_instance(
            pid,
            transform_from_translation_euler_deg(
                [300.0 + (i % 4) as f32 * 70.0, 20.0 + (i / 4) as f32 * 70.0, 0.0],
                [0.0, 0.0, 0.0],
            ),
        )
        .expect("overflow inst");
    }

    let cfg = QuotingConfig::for_job(&job);

    // 1. OnBedOnly (default): only the 8 on-bed parts are quoted.
    let rep_bed = BuildReport::generate_with_config(&job, &cfg);
    assert_eq!(rep_bed.quote_scope, QuoteScope::OnBedOnly);
    assert_eq!(rep_bed.included_parts.len(), 8);
    assert_eq!(rep_bed.excluded_oob_count, 12);
    assert_eq!(rep_bed.order_part_count, 8);
    assert!((rep_bed.estimated_beds - 1.0).abs() < 1e-6);
    assert_eq!(rep_bed.total_inserts, 16);
    assert!(!rep_bed.is_multi_bed_order());

    // 2. FullOrderShared: 20 parts = 2.5 beds linearly scaled.
    let rep_shared = BuildReport::generate_with_options(
        &job,
        &cfg,
        &QuoteOptions {
            scope: QuoteScope::FullOrderShared,
            ..Default::default()
        },
    );
    assert!(rep_shared.is_multi_bed_order());
    assert_eq!(rep_shared.included_parts.len(), 8);
    assert_eq!(rep_shared.order_part_count, 20);
    assert!((rep_shared.estimated_beds - 2.5).abs() < 1e-6);
    assert_eq!(rep_shared.full_beds, 2);
    assert!((rep_shared.partial_bed_fraction - 0.5).abs() < 1e-6);
    assert_eq!(rep_shared.total_builds, 3);
    assert_eq!(rep_shared.total_inserts, 40);
    assert_eq!(rep_shared.part_rows.len(), 1);
    assert_eq!(rep_shared.part_rows[0].qty, 20);
    assert_eq!(rep_shared.part_rows[0].on_bed_qty, 8);
    assert_eq!(rep_shared.part_rows[0].overflow_qty, 12);
    assert!((rep_shared.printing_build_cost - rep_bed.printing_build_cost * 2.5).abs() < 1e-6);
    assert!((rep_shared.material_build_cost - rep_bed.material_build_cost * 2.5).abs() < 1e-6);
    assert!((rep_shared.handling_cost - compute_handling_cost(20, &cfg)).abs() < 1e-6);

    // 3. FullOrderDedicated: 2 full beds + 1 partial bed with its own setup_hrs and pillow_z_mm.
    let rep_ded = BuildReport::generate_with_options(
        &job,
        &cfg,
        &QuoteOptions {
            scope: QuoteScope::FullOrderDedicated,
            ..Default::default()
        },
    );
    assert!(rep_ded.is_multi_bed_order());
    assert_eq!(rep_ded.order_part_count, 20);
    assert_eq!(rep_ded.total_builds, 3);
    assert!(
        rep_ded.printing_build_cost > rep_shared.printing_build_cost,
        "dedicated 3rd build must add setup_hrs overhead over 2.5x shared"
    );
    assert!(
        rep_ded.material_build_cost > rep_shared.material_build_cost,
        "dedicated 3rd build must add pillow powder overhead over 2.5x shared"
    );

    // HTML, PDF, and CSV all render cleanly and include order scope info.
    let html = rep_ded.to_html();
    assert!(html.contains("Order Scope"));
    assert!(html.contains("20 pcs (8/bed"));
    assert!(html.contains("3 builds (2 full + 1 partial)"));
    let csv = rep_ded.to_csv();
    assert!(csv.contains("Quote Scope,Full Order (Dedicated)"));
    assert!(csv.contains("Order Parts,20"));
    assert!(csv.contains("Total Builds,3"));
    let pdf = rep_ded.to_pdf().expect("dedicated multi-bed PDF");
    assert!(pdf.starts_with(b"%PDF-"));
}

#[test]
fn multi_bed_manual_qty_override() {
    use crate::model::transform_from_translation_euler_deg;

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Bracket", box_mesh(50.0, 50.0, 30.0));
    let mut first_inst_id = 0u32;
    for ix in 0..4 {
        let id = job
            .add_instance(
                pid,
                transform_from_translation_euler_deg([10.0 + ix as f32 * 45.0, 20.0, 0.0], [0.0; 3]),
            )
            .expect("inst");
        if ix == 0 {
            first_inst_id = id.0;
        }
    }

    let cfg = QuotingConfig::for_job(&job);
    let rep_bed = BuildReport::generate_with_config(&job, &cfg);
    let mut overrides = std::collections::HashMap::new();
    // 4 on bed, override Order Qty to 8 -> exact 2.0 beds (Dedicated == Shared).
    overrides.insert(first_inst_id, 8);
    let rep_shared = BuildReport::generate_with_options(
        &job,
        &cfg,
        &QuoteOptions {
            scope: QuoteScope::FullOrderShared,
            order_qty_overrides: overrides.clone(),
            ..Default::default()
        },
    );
    let rep_ded = BuildReport::generate_with_options(
        &job,
        &cfg,
        &QuoteOptions {
            scope: QuoteScope::FullOrderDedicated,
            order_qty_overrides: overrides,
            ..Default::default()
        },
    );
    assert_eq!(rep_shared.order_part_count, 8);
    assert_eq!(rep_ded.full_beds, 2);
    assert_eq!(rep_ded.total_builds, 2);
    assert!(rep_ded.partial_bed_fraction.abs() < 1e-6);
    assert!((rep_shared.printing_build_cost - rep_bed.printing_build_cost * 2.0).abs() < 1e-6);
    assert!((rep_shared.material_build_cost - rep_bed.material_build_cost * 2.0).abs() < 1e-6);
    assert!((rep_shared.total_build_cost - rep_ded.total_build_cost).abs() < 1e-6);
    assert!((rep_shared.total_parts_cost - rep_ded.total_parts_cost).abs() < 1e-6);
}

#[test]
fn amt_blast_bbox_volume_and_custom_formulas_reflected_in_sample_calculator() {
    let mut quoting = PartQuotingParams::default();
    quoting.amt_blast = true;
    // Built-in sample dimensions: 50x40x30 mm -> bbox_vol = 60 cm³, vol = 25 cm³, area = 85 cm².
    let input = SamplePartQuoteInput {
        size_mm: [50.0, 40.0, 30.0],
        volume_cm3: 25.0,
        area_cm2: 85.0,
        qty: 100,
        quoting,
        ..Default::default()
    };

    let make_cfg = |formula: FormulaTemplate, base_fee: f64, area_rate: f64, volume_rate: f64| {
        let mut cfg = QuotingConfig::default();
        if let Some(pp) = cfg.post_processes.iter_mut().find(|p| p.id == "amt_blast") {
            pp.base_fee = base_fee;
            pp.area_rate = area_rate;
            pp.volume_rate = volume_rate;
            pp.min_fee = 0.0;
            pp.min_order_price = 0.0;
            pp.formula = formula;
        }
        cfg
    };

    let amt_cost = |cfg: &QuotingConfig| -> f64 {
        let preview = compute_sample_part_quote(&input, [200.0, 250.0], "pa2200", cfg);
        preview
            .addon_items
            .iter()
            .find(|(lbl, _, _)| lbl == "AMT BLAST")
            .map(|&(_, c, _)| c)
            .expect("AMT BLAST line")
    };

    // VolumeBased: 0 + 25 * 0.10 = 2.5
    let cfg_vol = make_cfg(FormulaTemplate::VolumeBased, 0.0, 0.0, 0.10);
    assert!((amt_cost(&cfg_vol) - 2.5).abs() < 1e-9);

    // BoundingBoxVolume: 0 + 60 * 0.10 = 6.0 (not 2.5 from volume, not 0.0 from area_rate)
    let cfg_bbox = make_cfg(FormulaTemplate::BoundingBoxVolume, 0.0, 0.0, 0.10);
    assert!((amt_cost(&cfg_bbox) - 6.0).abs() < 1e-9);

    // BoundingBoxVolume with non-zero area_rate still uses volume_rate and does not double-charge vol.
    let cfg_bbox_both = make_cfg(FormulaTemplate::BoundingBoxVolume, 5.0, 0.50, 0.10);
    assert!((amt_cost(&cfg_bbox_both) - 11.0).abs() < 1e-9);

    // BoundingBoxVolume falls back to area_rate when volume_rate is 0.
    let cfg_bbox_fallback = make_cfg(FormulaTemplate::BoundingBoxVolume, 5.0, 0.20, 0.0);
    assert!((amt_cost(&cfg_bbox_fallback) - 17.0).abs() < 1e-9);

    // Custom bbox_vol and volume formulas use volume_rate without double-charging vol.
    let cfg_custom_bbox = make_cfg(
        FormulaTemplate::Custom("base + bbox_vol * rate".to_owned()),
        2.0,
        0.0,
        0.10,
    );
    assert!((amt_cost(&cfg_custom_bbox) - 8.0).abs() < 1e-9);

    let cfg_custom_vol = make_cfg(
        FormulaTemplate::Custom("base + volume * rate".to_owned()),
        2.0,
        0.0,
        0.10,
    );
    assert!((amt_cost(&cfg_custom_vol) - 4.5).abs() < 1e-9);

    // Custom formula mixing area and bbox_vol keeps area_rate for `rate` and does not add `+ vol * volume_rate`.
    let cfg_custom_mixed = make_cfg(
        FormulaTemplate::Custom("base + area * rate + bbox_vol * 0.05".to_owned()),
        1.0,
        0.10,
        0.50,
    );
    // 1.0 + 85.0 * 0.10 + 60.0 * 0.05 = 1.0 + 8.5 + 3.0 = 12.5
    assert!((amt_cost(&cfg_custom_mixed) - 12.5).abs() < 1e-9);
}

#[test]
fn per_part_build_price_matches_machine_quote_divided_by_parts() {
    let empty_job = BuildJob::new(MachineProfile::FormigaP110);
    let empty_rep = BuildReport::generate(&empty_job);
    assert_eq!(empty_rep.per_part_build_price(), 0.0);

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Cube", unit_cube_mesh());
    for i in 0..4 {
        job.add_instance(
            pid,
            [
                [1.0, 0.0, 0.0, 10.0 + (i as f32) * 20.0],
                [0.0, 1.0, 0.0, 10.0],
                [0.0, 0.0, 1.0, 0.0],
            ],
        )
        .expect("inst");
    }

    let rep = BuildReport::generate(&job);
    let expected = rep.margin_build_price / (rep.order_part_count as f64);
    assert!((rep.per_part_build_price() - expected).abs() < 1e-9);

    let html = rep.to_html();
    let per_part_b = format_money_1dp(expected);
    assert!(html.contains(&format!(
        "<tr class=\"row-avg\"><td class=\"lbl\">Avg. / Part (print only)</td><td class=\"num col-build\"><span class=\"ltr\">{per_part_b}</span></td>"
    )));

    let csv = rep.to_csv();
    assert!(csv.contains(&format!("Per Part Build Price,{expected:.2}")));

    let pdf = rep.to_pdf().expect("pdf");
    assert!(pdf.starts_with(b"%PDF-"));
}

#[test]
fn quote_reconciliation_post_process_markup_and_calc_sheet_toggle() {
    use crate::model::{PartQuotingParams, ThreadedInsertSpec};

    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Housing", box_mesh(55.0, 45.0, 34.0));
    if let Some(proto) = job.part_mut(pid) {
        proto.quoting = PartQuotingParams {
            amt_blast: true,
            dye_dipping: true,
            dye_color: "Black".to_owned(),
            inserts: vec![ThreadedInsertSpec::from_catalog("m3", 4)],
            ..Default::default()
        };
    }
    for i in 0..3 {
        job.add_instance(
            pid,
            [
                [1.0, 0.0, 0.0, 10.0 + (i as f32) * 60.0],
                [0.0, 1.0, 0.0, 10.0],
                [0.0, 0.0, 1.0, 0.0],
            ],
        )
        .expect("inst");
    }

    // Default: inherits part_margin for post-processing and shows Calculation Basis.
    let mut cfg = QuotingConfig::for_job(&job);
    cfg.part_qty_decay.mode = QtyDecayMode::PowerLaw;
    cfg.part_qty_decay.power_exp = -0.15;
    let rep = BuildReport::generate_with_config(&job, &cfg);
    let recon = rep.reconciliation();
    let bridged = recon.page1_print_parts
        + recon.qty_decay_delta
        + recon.min_floor_delta
        + recon.addons_quoted_total;
    assert!(
        (bridged - recon.page2_grand_total).abs() < 1e-6,
        "reconciliation bridge {bridged} must equal grand total {}",
        recon.page2_grand_total
    );
    for row in &rep.part_rows {
        let sum = row.allocation.handling_per_part
            + row.allocation.material_per_part
            + row.allocation.printing_per_part;
        assert!((sum - row.allocation.pre_margin_base).abs() < 1e-9);
    }
    let html_on = rep.to_html();
    assert!(html_on.contains("Calculation Basis"));
    assert!(html_on.contains("Direct Cost (pre-margin)"));
    assert!(html_on.contains("Cost (pre-markup)"));
    assert!(html_on.contains("Already included in the parts table above"));
    assert!(html_on.contains("Handl "));
    assert!(!html_on.contains("excl. VAT"));
    assert!(!html_on.contains("Sintered Volume"));

    // Hebrew RTL output uses natural Hebrew phrasing and dir="rtl".
    let mut he_cfg = cfg.clone();
    he_cfg.quote_language = QuoteLanguage::Hebrew;
    let html_he = BuildReport::generate_with_config(&job, &he_cfg).to_html();
    assert!(html_he.contains("lang=\"he\" dir=\"rtl\""));
    assert!(html_he.contains("סה״כ להצעה"));
    assert!(html_he.contains("איך המחיר מחושב"));
    assert!(html_he.contains("כלול בטבלת החלקים מעל"));

    // Explicit post-processing markup = 1.00x (no markup) and calc sheet OFF.
    let mut cust_cfg = cfg;
    cust_cfg.post_process_margin = Some(1.0);
    cust_cfg.include_calculation_sheet = false;
    let rep_cust = BuildReport::generate_with_config(&job, &cust_cfg);
    assert!((rep_cust.config.effective_post_process_margin() - 1.0).abs() < 1e-9);
    assert!(
        (rep_cust.reconciliation().addons_quoted_total - rep_cust.addons_total_cost).abs() < 1e-6
    );
    let html_off = rep_cust.to_html();
    assert!(!html_off.contains("Calculation Basis"));
    assert!(!html_off.contains("Direct Cost (pre-margin)"));
    assert!(!html_off.contains("Cost (pre-markup)"));
    assert!(!html_off.contains("Handl "));
}

#[test]
fn cut_and_glued_post_process_flows_to_english_and_hebrew_quotes() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Large Frame", box_mesh(40.0, 20.0, 10.0));
    if let Some(p) = job.part_mut(pid) {
        p.quoting.cut_and_glued = true;
        assert!(!p.quoting.is_empty());
        assert_eq!(p.quoting.badges(), vec!["Cut & Glued".to_owned()]);
    }
    let _ = job.add_instance(
        pid,
        [
            [1.0, 0.0, 0.0, 10.0],
            [0.0, 1.0, 0.0, 10.0],
            [0.0, 0.0, 1.0, 0.0],
        ],
    );

    let mut cfg = QuotingConfig::for_job(&job);
    // Simulate a legacy saved config missing `cut_and_glued`.
    cfg.post_processes.retain(|pp| pp.id != "cut_and_glued");
    let cfg = cfg.sanitized();
    assert!(cfg.post_process_by_id("cut_and_glued").is_some());

    let rep_en = BuildReport::generate_with_config(&job, &cfg);
    assert!(rep_en
        .post_process_breakdown
        .iter()
        .any(|r| r.label == "Cut & Glued" && r.part_qty == 1));
    assert!(rep_en.to_html().contains("Cut &amp; Glued"));

    let mut he_cfg = cfg;
    he_cfg.quote_language = QuoteLanguage::Hebrew;
    let html_he = BuildReport::generate_with_config(&job, &he_cfg).to_html();
    assert!(html_he.contains("חתוך ומודבק"));
}

#[test]
fn sla_studio_capabilities_cleaning_sheet_and_quoting_templates() {
    use crate::cleaning_sheet::{CleaningSheet, CleaningSheetConfig, CleaningSheetScope};
    use crate::formula::{FormulaContext, eval_formula};
    use crate::sla_analysis::{SlaAnalysisConfig, analyze_sla_job};
    use crate::studio::ProcessStudio;

    let sls = ProcessStudio::Sls.capabilities();
    let sla = ProcessStudio::Sla.capabilities();
    assert!(sls.z_comp && sla.z_comp, "Z-Comp must be enabled in both studios");
    assert!(sls.cleaning_sheet && sla.cleaning_sheet);
    assert!(sls.laser_marking && sla.laser_marking);
    assert!(sls.amt_blast && !sla.amt_blast);
    assert!(sls.dye_dipping && !sla.dye_dipping, "Dye Dipping is SLS-only");
    assert!(!sls.sla_warning_pills && sla.sla_warning_pills);
    assert!(!sla.nest_3d && !sla.sinterbox && !sla.firewall);

    // FormulaContext supports SLA variables.
    let ctx = FormulaContext {
        base: 15.0,
        rate: 0.5,
        shadow_area: 20.0,
        support_vol: 8.0,
        support_area: 30.0,
        ..Default::default()
    };
    let val = eval_formula("base + shadow_area * rate + support_vol", &ctx).expect("sla expr");
    assert!((val - 33.0).abs() < 1e-9);

    // Floating cube above Z=0 triggers external overhang & shadow area at 60 deg default.
    let mut job = BuildJob::new_in_studio(
        ProcessStudio::Sla,
        MachineProfile::custom("VIPER 1", [250.0, 250.0, 130.0]),
    );
    let pid = job.add_part("FloatingBox", unit_cube_mesh());
    if let Some(proto) = job.part_mut(pid) {
        proto.quoting.support_removal = true;
        proto.quoting.wash_and_cure = true;
        proto.quoting.laser_marking = true;
        proto.quoting.dye_dipping = true; // must be suppressed in SLA
        proto.quoting.warn_delicate = true;
        proto.quoting.warn_hollow_part = true;
    }
    let _ = job.add_instance(
        pid,
        [
            [1.0, 0.0, 0.0, 20.0],
            [0.0, 1.0, 0.0, 20.0],
            [0.0, 0.0, 1.0, 10.0],
        ],
    );

    let sla_cfg = SlaAnalysisConfig::default();
    assert!((sla_cfg.overhang_angle_deg - 60.0).abs() < 1e-6);
    let sla_rep = analyze_sla_job(&job, sla_cfg);
    assert!(sla_rep.summary.external_overhang_part_count == 1);
    // 10x10 mm = 1.0 cm² shadow area
    assert!((sla_rep.summary.total_shadow_area_cm2 - 1.0).abs() < 0.25);
    assert!(sla_rep.summary.total_support_volume_cm3 > 0.0);

    // SLA Cleaning Sheet includes SLA badges + warning pills and suppresses Dye/AMT.
    let mut cs_cfg = CleaningSheetConfig::default();
    cs_cfg.scope = CleaningSheetScope::AllVisible;
    let sheet = CleaningSheet::collect_with_sla_report(
        &job,
        &std::collections::HashSet::new(),
        "SLA Bed".to_owned(),
        cs_cfg,
        Some("9120"),
        Some(&sla_rep),
    );
    assert_eq!(sheet.studio, ProcessStudio::Sla);
    assert_eq!(sheet.items.len(), 1);
    let item = &sheet.items[0];
    assert!(item.finishing_badges.iter().any(|b| b == "Support Removal"));
    assert!(item.finishing_badges.iter().any(|b| b == "Wash & Cure"));
    assert!(item.finishing_badges.iter().any(|b| b.contains("Laser")));
    assert!(!item.finishing_badges.iter().any(|b| b.contains("Dye")));
    assert!(item.warning_pills.iter().any(|p| p == "Delicate"));
    assert!(item.warning_pills.iter().any(|p| p == "Hollow Part"));
    let html = sheet.to_html();
    assert!(html.contains("SLA Wash &amp; Cleaning Sheet"));
    assert!(html.contains("Hollow Part"));

    // SLA quoting uses seeded 9120 resin and excludes Dye Dipping & hollow surcharge.
    let q_cfg = QuotingConfig::for_job(&job);
    let opts = QuoteOptions {
        sla_summary_by_part: sla_rep.quote_metrics_by_part(),
        ..Default::default()
    };
    let rep = BuildReport::generate_with_options(&job, &q_cfg, &opts);
    assert_eq!(rep.studio, ProcessStudio::Sla);
    assert_eq!(rep.material.short_code, "9120");
    assert!(rep.post_process_breakdown.iter().any(|r| r.label == "Support Removal"));
    assert!(!rep.post_process_breakdown.iter().any(|r| r.label.contains("Dye")));
}

#[test]
fn time_model_laser_features_rl_convergence_and_hostile_safety() {
    use crate::studio::ProcessStudio;
    use crate::time_model::{
        BuildTimeFeatures, LaserTimePriors, TimeConfidence, TimeModelKey, TimeModelStore,
    };

    let mut job = BuildJob::new_in_studio(
        ProcessStudio::Sla,
        MachineProfile::custom("VIPER 1", [250.0, 250.0, 130.0]),
    );
    let pid = job.add_part("TallPillar", unit_cube_mesh());
    let _ = job.add_instance(
        pid,
        [
            [1.0, 0.0, 0.0, 20.0],
            [0.0, 1.0, 0.0, 20.0],
            [0.0, 0.0, 5.0, 0.0], // 50 mm tall thin pillar -> activates min_layer_time_hr
        ],
    );

    let key = TimeModelKey::new(ProcessStudio::Sla, "VIPER 1", "sla_9120");
    let priors = LaserTimePriors::for_studio(ProcessStudio::Sla);
    let feats = BuildTimeFeatures::extract(&job, 0.10, priors, None, None);
    assert!(feats.contour_time_hr > 0.0, "contour time must be positive");
    assert!(feats.hatch_time_hr > 0.0, "hatch time must be positive");
    assert!(feats.scan_time_hr > 0.0, "scan/jump time must be positive");
    assert!(
        feats.min_layer_time_hr > 0.0,
        "thin pillar should engage min_layer_time_hr floor"
    );

    let mut store = TimeModelStore::default();
    let est0 = store.predict(&key, &feats);
    assert_eq!(est0.confidence, TimeConfidence::Prior);
    assert!(est0.hours > priors.setup_hrs);

    // Hostile inputs must be safely rejected without panicking.
    assert!(store.record_actual(&key, feats, f64::NAN, "bad".to_owned(), "2026".to_owned()).is_none());
    assert!(store.record_actual(&key, feats, -3.0, "bad".to_owned(), "2026".to_owned()).is_none());

    // Log biased actual print times (+1.5h higher than prior) and verify RL adapts toward truth.
    let target_actual = est0.hours + 1.5;
    let mut prev_err = (target_actual - est0.hours).abs();
    for i in 0..8 {
        let upd = store
            .record_actual(&key, feats, target_actual, format!("Run {i}"), "20261229".to_owned())
            .expect("valid update");
        assert!(upd.error_after_hr.abs() <= upd.error_before_hr.abs() + 1e-6);
        prev_err = upd.error_after_hr.abs();
    }
    let est_learned = store.predict(&key, &feats);
    assert!(matches!(est_learned.confidence, TimeConfidence::Calibrated(8)));
    assert!(prev_err < 1.0, "RL updates should reduce prediction error substantially");

    // Fallback hierarchy resolves unseen resin on same machine.
    let unseen_resin = TimeModelKey::new(ProcessStudio::Sla, "VIPER 1", "sla_new");
    let est_fallback = store.predict(&unseen_resin, &feats);
    assert!(est_fallback.hours > est0.hours);

    // Outlier deletion + retrain stays clean and finite.
    let bad_rec = store
        .record_actual(&key, feats, 50.0, "Outlier".to_owned(), "20261229".to_owned())
        .expect("outlier logged");
    assert!(bad_rec.sample_count == 9);
    let outlier_id = store.history.last().expect("outlier").id;
    assert!(store.delete_record(outlier_id));
    let est_clean = store.predict(&key, &feats);
    assert!((est_clean.hours - est_learned.hours).abs() < 1e-6);
}
