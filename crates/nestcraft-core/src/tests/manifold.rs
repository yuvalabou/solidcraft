use super::*;

fn closed_tetra(offset: [f32; 3]) -> TriMesh {
    let [ox, oy, oz] = offset;
    TriMesh::from_indexed(
        vec![
            [ox, oy, oz],
            [ox + 10.0, oy, oz],
            [ox, oy + 10.0, oz],
            [ox, oy, oz + 10.0],
        ],
        vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
    )
    .expect("valid tetra")
}

#[test]
fn closed_tetra_is_watertight_manifold() {
    let tet = closed_tetra([0.0, 0.0, 0.0]);
    let report = analyze_mesh(&tet);
    assert!(report.is_watertight_manifold());
    assert_eq!(report.shell_count, 1);
    assert_eq!(report.boundary_edge_count, 0);
    assert_eq!(report.non_manifold_edge_count, 0);
    assert_eq!(report.flipped_edge_count, 0);
    assert_eq!(report.degenerate_triangle_count, 0);
}

#[test]
fn open_mesh_reports_boundary_edges() {
    let mesh = TriMesh::from_indexed(
        vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
        vec![[0, 2, 1], [0, 1, 3], [1, 2, 3]],
    )
    .expect("open tet");
    let report = analyze_mesh(&mesh);
    assert!(!report.is_watertight_manifold());
    assert_eq!(report.boundary_edge_count, 3);
    assert_eq!(report.shell_count, 1);
}

#[test]
fn flipped_face_is_detected() {
    let mesh = TriMesh::from_indexed(
        vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
        // Face 0 is flipped relative to faces 1..3
        vec![[0, 1, 2], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
    )
    .expect("flipped tet");
    let report = analyze_mesh(&mesh);
    assert!(!report.is_watertight_manifold());
    assert_eq!(report.flipped_edge_count, 3);
}

#[test]
fn non_manifold_and_degenerate_triangles_are_detected() {
    // 3 triangles sharing edge (0, 1) plus 1 degenerate triangle
    let mesh = TriMesh::from_indexed(
        vec![
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [0.0, 10.0, 0.0],
            [0.0, -10.0, 0.0],
            [0.0, 0.0, 10.0],
            [5.0, 0.0, 0.0],
        ],
        vec![[0, 1, 2], [0, 1, 3], [0, 1, 4], [0, 5, 1]],
    )
    .expect("non-manifold");
    let report = analyze_mesh(&mesh);
    assert!(!report.is_watertight_manifold());
    assert_eq!(report.non_manifold_edge_count, 1);
    assert_eq!(report.degenerate_triangle_count, 1);
}

#[test]
fn splits_two_shells_into_separate_meshes() {
    let a = closed_tetra([0.0, 0.0, 0.0]);
    let b = closed_tetra([50.0, 0.0, 0.0]);
    let mut positions = a.positions.clone();
    let offset = positions.len() as u32;
    positions.extend_from_slice(&b.positions);
    let mut indices = a.indices.clone();
    indices.extend(b.indices.iter().map(|&[i0, i1, i2]| [i0 + offset, i1 + offset, i2 + offset]));

    let combined = TriMesh::from_indexed(positions, indices).expect("combined");
    let report = analyze_mesh(&combined);
    assert_eq!(report.shell_count, 2);
    assert!(report.is_watertight_manifold());

    let shells = split_shells(&combined).expect("split");
    assert_eq!(shells.len(), 2);
    assert_eq!(shells[0].indices.len(), 4);
    assert_eq!(shells[1].indices.len(), 4);
    assert!(analyze_mesh(&shells[0]).is_watertight_manifold());
    assert!(analyze_mesh(&shells[1]).is_watertight_manifold());
}

fn closed_cube(offset: [f32; 3], size: f32) -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
    let [ox, oy, oz] = offset;
    let positions = vec![
        [ox, oy, oz],
        [ox + size, oy, oz],
        [ox + size, oy + size, oz],
        [ox, oy + size, oz],
        [ox, oy, oz + size],
        [ox + size, oy, oz + size],
        [ox + size, oy + size, oz + size],
        [ox, oy + size, oz + size],
    ];
    // Outward-wound 12 triangles (CCW when viewed from outside).
    let indices = vec![
        // -Z (bottom)
        [0, 3, 2],
        [0, 2, 1],
        // +Z (top)
        [4, 5, 6],
        [4, 6, 7],
        // -Y (front)
        [0, 1, 5],
        [0, 5, 4],
        // +Y (back)
        [2, 3, 7],
        [2, 7, 6],
        // -X (left)
        [0, 4, 7],
        [0, 7, 3],
        // +X (right)
        [1, 2, 6],
        [1, 6, 5],
    ];
    (positions, indices)
}

fn mesh_signed_volume(mesh: &TriMesh) -> f64 {
    let vol6: f64 = mesh
        .indices
        .iter()
        .map(|&[i0, i1, i2]| signed_tetra_vol6_f64(&mesh.positions, i0, i1, i2))
        .sum();
    vol6 / 6.0
}

#[test]
fn repair_mesh_welds_duplicate_vertices_and_closes_micro_cracks() {
    let (pos, tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
    // Un-weld every triangle into 3 separate vertices, with tiny 1e-5 mm jitter.
    let mut unwelded_pos = Vec::new();
    let mut unwelded_tris = Vec::new();
    for (ti, &[i0, i1, i2]) in tris.iter().enumerate() {
        let eps = ((ti % 3) as f32) * 1e-5;
        let base = unwelded_pos.len() as u32;
        for vi in [i0, i1, i2] {
            let p = pos[vi as usize];
            unwelded_pos.push([p[0] + eps, p[1], p[2]]);
        }
        unwelded_tris.push([base, base + 1, base + 2]);
    }
    let broken = TriMesh::from_indexed(unwelded_pos, unwelded_tris).expect("unwelded cube");
    assert!(!analyze_mesh(&broken).is_watertight_manifold());

    let (repaired, summary) = repair_mesh(&broken).expect("repair");
    assert!(summary.welded_vertices > 0);
    assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
    assert!((mesh_signed_volume(&repaired) - 1000.0).abs() < 1e-1);
}

#[test]
fn repair_mesh_welds_across_grid_cell_boundaries() {
    let (mut pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
    // Split vertex 0 into two vertices straddling the x = 1e-4 mm cell boundary (0.2*WELD_EPS apart).
    pos[0] = [0.9999e-4, 0.0, 0.0];
    let v0_dup = pos.len() as u32;
    pos.push([1.0001e-4, 0.0, 0.0]);
    // Point one of the triangles using vertex 0 to v0_dup.
    tris[0] = [v0_dup, 3, 2];

    let broken = TriMesh::from_indexed(pos, tris).expect("straddling crack");
    assert!(!analyze_mesh(&broken).is_watertight_manifold());

    let (repaired, summary) = repair_mesh(&broken).expect("repair");
    assert_eq!(summary.welded_vertices, 1);
    assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
    assert_eq!(repaired.positions.len(), 8);
}

#[test]
fn repair_mesh_removes_degenerate_and_duplicate_triangles() {
    let (mut pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
    // Add a collinear degenerate sliver triangle and a same-winding duplicate face.
    let mid_idx = pos.len() as u32;
    pos.push([5.0, 0.0, 0.0]);
    tris.push([0, mid_idx, 1]); // collinear zero-area
    tris.push([4, 5, 6]); // exact duplicate of top face triangle

    let broken = TriMesh::from_indexed(pos, tris).expect("degen+dup");
    assert!(!analyze_mesh(&broken).is_watertight_manifold());

    let (repaired, summary) = repair_mesh(&broken).expect("repair");
    assert_eq!(summary.removed_degenerate_tris, 1);
    assert_eq!(summary.removed_duplicate_tris, 1);
    assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
    assert_eq!(repaired.indices.len(), 12);
}

#[test]
fn repair_mesh_cancels_opposite_winding_duplicate_faces() {
    let (mut pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
    // Add a zero-thickness double-sided fin attached to edge (0, 1).
    let tip = pos.len() as u32;
    pos.push([5.0, -5.0, 0.0]);
    tris.push([0, 1, tip]);
    tris.push([0, tip, 1]); // opposite winding on exact same 3 vertices

    let broken = TriMesh::from_indexed(pos, tris).expect("double-sided fin");
    assert!(!analyze_mesh(&broken).is_watertight_manifold());

    let (repaired, summary) = repair_mesh(&broken).expect("repair");
    assert_eq!(summary.removed_duplicate_tris, 2);
    assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
    assert_eq!(repaired.indices.len(), 12);
}

#[test]
fn repair_mesh_fixes_flipped_winding_and_inward_shell() {
    let (pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
    // Invert entire shell, then flip two faces back so local winding is also inconsistent.
    for tri in &mut tris {
        tri.swap(1, 2);
    }
    tris[0].swap(1, 2);
    tris[5].swap(1, 2);

    let broken = TriMesh::from_indexed(pos, tris).expect("flipped cube");
    assert!(!analyze_mesh(&broken).is_watertight_manifold());

    let (repaired, summary) = repair_mesh(&broken).expect("repair");
    assert!(summary.flipped_tris > 0);
    assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
    assert!(mesh_signed_volume(&repaired) > 999.0);
}

#[test]
fn repair_mesh_open_shell_shifted_from_origin_does_not_invert() {
    // Outward-facing cube shifted far to +X/+Y/+Z with the +Z top face removed.
    // Without the +Z cap, the open signed volume relative to the origin is strongly negative!
    let (pos, mut tris) = closed_cube([1000.0, 1000.0, 1000.0], 10.0);
    // Remove the two +Z top triangles ([4, 5, 6] and [4, 6, 7]).
    tris.retain(|t| *t != [4, 5, 6] && *t != [4, 6, 7]);
    let broken = TriMesh::from_indexed(pos, tris).expect("shifted open cube");
    assert!(mesh_signed_volume(&broken) < 0.0, "precondition: open vol is negative");

    let (repaired, summary) = repair_mesh(&broken).expect("repair");
    assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
    assert_eq!(summary.filled_hole_tris, 2);
    assert!(
        (mesh_signed_volume(&repaired) - 1000.0).abs() < 1e-1,
        "expected +1000, got {}",
        mesh_signed_volume(&repaired)
    );
}

#[test]
fn repair_mesh_fills_triangular_and_quad_holes() {
    // 3-gon hole: remove 1 triangle from a cube.
    let (pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
    tris.pop();
    let broken_tri = TriMesh::from_indexed(pos.clone(), tris).expect("tri hole");
    let (repaired_tri, sum_tri) = repair_mesh(&broken_tri).expect("repair tri hole");
    assert!(sum_tri.after.is_watertight_manifold(), "tri hole: {:?}", sum_tri.after);
    assert_eq!(sum_tri.filled_hole_tris, 1);
    assert!(mesh_signed_volume(&repaired_tri) > 999.0);

    // 4-gon hole: remove both triangles of the +Z face.
    let (_, mut tris2) = closed_cube([0.0, 0.0, 0.0], 10.0);
    tris2.retain(|t| *t != [4, 5, 6] && *t != [4, 6, 7]);
    let broken_quad = TriMesh::from_indexed(pos, tris2).expect("quad hole");
    let (repaired_quad, sum_quad) = repair_mesh(&broken_quad).expect("repair quad hole");
    assert!(sum_quad.after.is_watertight_manifold(), "quad hole: {:?}", sum_quad.after);
    assert_eq!(sum_quad.filled_hole_tris, 2);
    assert!(mesh_signed_volume(&repaired_quad) > 999.0);
}

#[test]
fn repair_mesh_fills_ngon_hole() {
    // Build a 6-sided hexagonal prism with bottom cap closed and top 6-gon cap missing.
    let n = 6_usize;
    let r = 10.0_f32;
    let h = 10.0_f32;
    let mut pos = Vec::with_capacity(2 * n + 1);
    for i in 0..n {
        let a = (i as f32) * std::f32::consts::TAU / (n as f32);
        pos.push([r * a.cos(), r * a.sin(), 0.0]);
    }
    for i in 0..n {
        let a = (i as f32) * std::f32::consts::TAU / (n as f32);
        pos.push([r * a.cos(), r * a.sin(), h]);
    }
    let bot_center = pos.len() as u32;
    pos.push([0.0, 0.0, 0.0]);

    let mut tris = Vec::new();
    for i in 0..n {
        let j = (i + 1) % n;
        let b0 = i as u32;
        let b1 = j as u32;
        let t0 = (n + i) as u32;
        let t1 = (n + j) as u32;
        // Bottom cap (outward -Z).
        tris.push([bot_center, b1, b0]);
        // Side quads (outward radial).
        tris.push([b0, b1, t1]);
        tris.push([b0, t1, t0]);
    }

    let broken = TriMesh::from_indexed(pos, tris).expect("open hex prism");
    assert_eq!(analyze_mesh(&broken).boundary_edge_count, 6);

    let (repaired, summary) = repair_mesh(&broken).expect("repair hex prism");
    assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
    assert_eq!(summary.filled_hole_tris, 4);
    assert!(mesh_signed_volume(&repaired) > 2500.0);
}

#[test]
fn repair_mesh_fills_non_convex_l_shaped_hole() {
    // Extrude a non-convex L-shaped 6-vertex polygon from Z=0 to Z=10,
    // close the bottom face, and leave the top L-shaped 6-gon open.
    let poly_2d: [[f32; 2]; 6] = [
        [0.0, 0.0],
        [20.0, 0.0],
        [20.0, 10.0],
        [10.0, 10.0],
        [10.0, 20.0],
        [0.0, 20.0],
    ];
    let mut pos = Vec::new();
    for &[x, y] in &poly_2d {
        pos.push([x, y, 0.0]);
    }
    for &[x, y] in &poly_2d {
        pos.push([x, y, 10.0]);
    }
    let mut tris = Vec::new();
    // Bottom L-shape (outward -Z): split into two rectangles [0,1,2,3] and [0,3,4,5].
    tris.push([0, 3, 2]);
    tris.push([0, 2, 1]);
    tris.push([0, 5, 4]);
    tris.push([0, 4, 3]);
    // Side walls (outward).
    for i in 0..6_u32 {
        let j = (i + 1) % 6;
        tris.push([i, j, j + 6]);
        tris.push([i, j + 6, i + 6]);
    }

    let broken = TriMesh::from_indexed(pos, tris).expect("open L-prism");
    assert_eq!(analyze_mesh(&broken).boundary_edge_count, 6);

    let (repaired, summary) = repair_mesh(&broken).expect("repair L-prism");
    assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
    assert_eq!(summary.filled_hole_tris, 4);
    // L-shape area = 20*10 + 10*10 = 300 mm², height = 10 mm => volume = 3000 mm³.
    assert!(
        (mesh_signed_volume(&repaired) - 3000.0).abs() < 1e-1,
        "expected 3000.0, got {}",
        mesh_signed_volume(&repaired)
    );
}

#[test]
fn repair_mesh_decomposes_pinch_vertex_figure_eight_holes() {
    // Start with a cube whose +Z face is subdivided with a center vertex (8) into 4 triangles,
    // then remove two opposite triangles meeting only at the center pinch vertex (8):
    // hole 1: (4, 5, 8) and hole 2: (6, 7, 8). They share ONLY vertex 8!
    let (mut pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
    tris.retain(|t| *t != [4, 5, 6] && *t != [4, 6, 7]);
    let center = pos.len() as u32;
    pos.push([5.0, 5.0, 10.0]);
    // Keep only the two remaining top triangles: [5, 6, center] and [7, 4, center].
    tris.push([5, 6, center]);
    tris.push([7, 4, center]);

    let broken = TriMesh::from_indexed(pos, tris).expect("figure-eight pinch holes");
    assert_eq!(analyze_mesh(&broken).boundary_edge_count, 6);

    let (repaired, summary) = repair_mesh(&broken).expect("repair pinch holes");
    assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
    assert_eq!(summary.filled_hole_tris, 2);
    assert!((mesh_signed_volume(&repaired) - 1000.0).abs() < 1e-1);
}

#[test]
fn repair_mesh_handles_non_manifold_fin() {
    let (mut pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
    // Attach an extra non-manifold fin triangle to edge (0, 1).
    let fin_tip = pos.len() as u32;
    pos.push([5.0, -5.0, 0.0]);
    tris.push([0, 1, fin_tip]);

    let broken = TriMesh::from_indexed(pos, tris).expect("fin mesh");
    assert_eq!(analyze_mesh(&broken).non_manifold_edge_count, 1);

    let (repaired, summary) = repair_mesh(&broken).expect("repair fin");
    assert_eq!(summary.removed_non_manifold_tris, 1);
    assert!(summary.after.is_watertight_manifold(), "report: {:?}", summary.after);
    assert_eq!(repaired.indices.len(), 12);
}

#[test]
fn collect_mesh_errors_extracts_open_flipped_non_manifold_and_degenerate() {
    // Cube with 1 missing face (4 boundary edges), 1 non-manifold fin, and 1 degenerate sliver.
    let (mut pos, mut tris) = closed_cube([0.0, 0.0, 0.0], 10.0);
    tris.retain(|t| *t != [4, 5, 6] && *t != [4, 6, 7]);
    let fin_tip = pos.len() as u32;
    pos.push([5.0, -5.0, 0.0]);
    tris.push([0, 1, fin_tip]);
    let mid = pos.len() as u32;
    pos.push([5.0, 0.0, 0.0]);
    tris.push([0, mid, 1]);

    let mesh = TriMesh::from_indexed(pos, tris).expect("broken mesh");
    let errs = collect_mesh_errors(&mesh);
    assert!(!errs.is_empty());
    assert!(errs.boundary_edges.len() >= 4);
    assert!(errs.non_manifold_edges.len() >= 1);
    assert_eq!(errs.degenerate_tris.len(), 1);
    assert!(errs.bounds().is_some());
}
