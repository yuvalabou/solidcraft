use super::*;
use crate::manifold::analyze_mesh;

#[test]
fn build_text_mesh_watertight_with_holes() {
    let ttf = include_bytes!("../../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
    let opts = TextMeshOptions {
        height_mm: 8.0,
        z_min_mm: -0.2,
        z_max_mm: 0.8,
        letter_spacing: 1.0,
        line_spacing: 1.25,
        align: TextAlign::Center,
        font_weight: 700.0,
        font_index: 0,
    };
    let mesh = build_text_mesh("AB08-O", Some(ttf), &opts).unwrap();
    let report = analyze_mesh(&mesh);
    assert!(
        report.is_watertight_manifold(),
        "text mesh must be watertight manifold: {report:?}"
    );
    let h = mesh.bounds[1][1] - mesh.bounds[0][1];
    let d = mesh.bounds[1][2] - mesh.bounds[0][2];
    assert!((h - 8.0).abs() < 0.05, "height {h} != 8.0");
    assert!((d - 1.0).abs() < 1e-4, "depth {d} != 1.0");
}

#[test]
fn build_multiline_text_mesh_expands_height_and_is_watertight() {
    let ttf = include_bytes!("../../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
    let opts = TextMeshOptions {
        height_mm: 5.0,
        z_min_mm: -0.1,
        z_max_mm: 0.6,
        line_spacing: 1.3,
        align: TextAlign::Center,
        ..Default::default()
    };
    let single = build_text_mesh("PART-A", Some(ttf), &opts).unwrap();
    let multi = build_text_mesh("PART-A\nSN-001", Some(ttf), &opts).unwrap();
    assert!(analyze_mesh(&multi).is_watertight_manifold());
    let h1 = single.bounds[1][1] - single.bounds[0][1];
    let h2 = multi.bounds[1][1] - multi.bounds[0][1];
    assert!(h2 > h1 * 2.0, "2-line height {h2} should exceed 2x single line {h1}");
}

#[test]
fn build_text_mesh_fallback_without_font() {
    let mesh = build_text_mesh("A-01", None, &TextMeshOptions::default()).unwrap();
    let report = analyze_mesh(&mesh);
    assert!(report.is_watertight_manifold());
}

#[test]
fn subdivide_poly2d_splits_long_edges_and_extrudes_watertight() {
    let ttf = include_bytes!("../../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
    let opts = TextMeshOptions {
        height_mm: 10.0,
        z_min_mm: -0.2,
        z_max_mm: 0.8,
        ..Default::default()
    };
    let polys = layout_text_polys_mm("H0O-E", Some(ttf), &opts).unwrap();
    let max_edge = 0.8_f32;
    let sub_polys: Vec<SubdividedPoly2D> = polys
        .iter()
        .map(|p| subdivide_poly2d(p, max_edge))
        .collect();

    for sp in &sub_polys {
        for &[a, b, c] in &sp.tris {
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let pu = sp.verts[u as usize];
                let pv = sp.verts[v as usize];
                let len = ((pv[0] - pu[0]).powi(2) + (pv[1] - pu[1]).powi(2)).sqrt();
                assert!(
                    len <= max_edge + 1e-3,
                    "subdivided edge length {len} exceeds {max_edge}"
                );
            }
        }
    }

    let mesh = extrude_subdivided_polys_mapped(&sub_polys, |[u, v]| {
        ([u, v, -0.2], [u, v, 0.8])
    })
    .unwrap();
    let report = analyze_mesh(&mesh);
    assert!(
        report.is_watertight_manifold(),
        "subdivided extruded mesh must be watertight manifold: {report:?}"
    );
}
