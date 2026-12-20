use std::collections::HashSet;

use crate::mesh_edit::*;
use crate::model::TriMesh;

/// Build a closed box `[0..20] x [0..20] x [0..10]` whose top face (`z=10`) has an
/// embossed square boss `[6..14] x [6..14] x [10..12]` (simulating a raised mark/letter).
fn make_box_with_embossed_mark() -> TriMesh {
    // Outer ring at z=10:
    //  0: (0,0,10), 1: (20,0,10), 2: (20,20,10), 3: (0,20,10)
    // Inner base loop at z=10:
    //  4: (6,6,10), 5: (14,6,10), 6: (14,14,10), 7: (6,14,10)
    // Boss top at z=12:
    //  8: (6,6,12), 9: (14,6,12), 10: (14,14,12), 11: (6,14,12)
    // Bottom at z=0:
    //  12: (0,0,0), 13: (20,0,0), 14: (20,20,0), 15: (0,20,0)
    let positions = vec![
        [0.0, 0.0, 10.0],
        [20.0, 0.0, 10.0],
        [20.0, 20.0, 10.0],
        [0.0, 20.0, 10.0],
        [6.0, 6.0, 10.0],
        [14.0, 6.0, 10.0],
        [14.0, 14.0, 10.0],
        [6.0, 14.0, 10.0],
        [6.0, 6.0, 12.0],
        [14.0, 6.0, 12.0],
        [14.0, 14.0, 12.0],
        [6.0, 14.0, 12.0],
        [0.0, 0.0, 0.0],
        [20.0, 0.0, 0.0],
        [20.0, 20.0, 0.0],
        [0.0, 20.0, 0.0],
    ];
    let indices = vec![
        // Bottom (normal -Z)
        [12, 15, 14],
        [12, 14, 13],
        // 4 outer side walls
        [12, 13, 1],
        [12, 1, 0],
        [13, 14, 2],
        [13, 2, 1],
        [14, 15, 3],
        [14, 3, 2],
        [15, 12, 0],
        [15, 0, 3],
        // Top annular face around the boss (z=10, normal +Z)
        [0, 1, 5],
        [0, 5, 4],
        [1, 2, 6],
        [1, 6, 5],
        [2, 3, 7],
        [2, 7, 6],
        [3, 0, 4],
        [3, 4, 7],
        // Boss side walls (indices 18..26)
        [4, 5, 9],
        [4, 9, 8],
        [5, 6, 10],
        [5, 10, 9],
        [6, 7, 11],
        [6, 11, 10],
        [7, 4, 8],
        [7, 8, 11],
        // Boss top cap (indices 26..28)
        [8, 9, 10],
        [8, 10, 11],
    ];
    TriMesh::from_indexed(positions, indices).unwrap()
}

#[test]
fn relief_select_and_heal_restores_flat_watertight_box() {
    let mesh = make_box_with_embossed_mark();
    let adj = MeshAdjacency::build(&mesh);

    // Click on the boss top cap (triangle 26).
    let selected = select_relief_feature(&adj, 26, 20.0);
    // Boss has 8 side-wall tris + 2 top-cap tris = 10 tris.
    assert_eq!(selected.len(), 10, "expected full boss relief selected");

    let (healed, rep) = delete_and_heal(&mesh, &selected, &HealOptions::default()).unwrap();
    assert!(rep.is_watertight, "healed mesh should be watertight");
    assert_eq!(rep.remaining_boundary_edges, 0);
    assert_eq!(rep.removed_tris, 10);
    assert!(rep.added_tris >= 2);
    // Height should return from 12.0 mm back to 10.0 mm.
    assert!((healed.bounds[1][2] - 10.0).abs() < 1e-4);
}

#[test]
fn marks_on_face_selects_embossed_mark_from_base_face_click() {
    let mesh = make_box_with_embossed_mark();
    let adj = MeshAdjacency::build(&mesh);

    // Click on the surrounding top base face (triangle 10).
    let selected = select_marks_on_face(&mesh, &adj, 10, 0.05, 10.0);
    assert_eq!(
        selected.len(),
        10,
        "clicking base face should select the inner boss triangles"
    );

    let (healed, rep) = delete_and_heal(&mesh, &selected, &HealOptions::default()).unwrap();
    assert!(rep.is_watertight);
    assert!((healed.bounds[1][2] - 10.0).abs() < 1e-4);
}

#[test]
fn crease_flood_and_ring_expand_shrink() {
    let mesh = make_box_with_embossed_mark();
    let adj = MeshAdjacency::build(&mesh);

    let mut sel = select_by_crease_flood(&adj, 26, 15.0);
    assert_eq!(sel.len(), 2, "top cap of boss is 2 coplanar triangles");

    expand_selection_ring(&adj, &mut sel);
    assert!(sel.len() > 2, "expanding should include side walls");

    shrink_selection_ring(&adj, &mut sel);
    assert_eq!(sel.len(), 2, "shrinking should return to the cap");
}

#[test]
fn delete_and_heal_prunes_enclosed_island() {
    // Take the embossed box and add a small disconnected island inside the boss bounds.
    let mut mesh = make_box_with_embossed_mark();
    let base_v = mesh.positions.len() as u32;
    mesh.positions.extend_from_slice(&[
        [9.0, 9.0, 10.0],
        [11.0, 9.0, 10.0],
        [11.0, 11.0, 10.0],
        [9.0, 11.0, 10.0],
    ]);
    mesh.indices.push([base_v, base_v + 1, base_v + 2]);
    mesh.indices.push([base_v, base_v + 2, base_v + 3]);
    let mesh = TriMesh::from_indexed(mesh.positions, mesh.indices).unwrap();

    let selected: HashSet<usize> = (18..28).collect();
    let (healed, rep) = delete_and_heal(&mesh, &selected, &HealOptions::default()).unwrap();
    assert_eq!(rep.removed_island_tris, 2);
    assert!(rep.is_watertight);
    assert!((healed.bounds[1][2] - 10.0).abs() < 1e-4);
}

#[test]
fn hostile_inputs_return_errors_without_panicking() {
    let mesh = make_box_with_embossed_mark();
    let empty_sel = HashSet::new();
    assert!(delete_and_heal(&mesh, &empty_sel, &HealOptions::default()).is_err());

    let all_sel: HashSet<usize> = (0..mesh.indices.len()).collect();
    assert!(delete_and_heal(&mesh, &all_sel, &HealOptions::default()).is_err());

    let out_of_range = HashSet::from([9999]);
    assert!(delete_and_heal(&mesh, &out_of_range, &HealOptions::default()).is_err());
}

#[test]
fn delete_and_heal_keeps_unrelated_shell_between_distant_deleted_clusters() {
    // Two small separated deleted triangles at x=0 and x=40, plus an unrelated small island at x=20.
    let positions = vec![
        // Large base slab (keeps component count > 1 and stays largest).
        [0.0, 0.0, 0.0], [50.0, 0.0, 0.0], [50.0, 50.0, 0.0], [0.0, 50.0, 0.0],
        // Deleted triangle cluster A near x=0.
        [0.0, 0.0, 10.0], [2.0, 0.0, 10.0], [1.0, 2.0, 10.0],
        // Deleted triangle cluster B near x=40.
        [40.0, 0.0, 10.0], [42.0, 0.0, 10.0], [41.0, 2.0, 10.0],
        // Unrelated small island sitting between A and B at x=20.
        [20.0, 0.0, 10.0], [22.0, 0.0, 10.0], [21.0, 2.0, 10.0],
    ];
    let indices = vec![
        [0, 1, 2], [0, 2, 3],
        [4, 5, 6],
        [7, 8, 9],
        [10, 11, 12],
    ];
    let mesh = TriMesh::from_indexed(positions, indices).unwrap();
    let selected = HashSet::from([2, 3]);
    let (_healed, rep) = delete_and_heal(&mesh, &selected, &HealOptions::default()).unwrap();
    assert_eq!(rep.removed_island_tris, 0);
}
