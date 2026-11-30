# `sinterbox.rs` Performance, Accuracy & Reuse Plan

## Objective

Eliminate quadratic/brute-force bottlenecks in `TightFit` cage generation, replace `HashMap` vertex interning with flat indexing, fix triangle-vs-cell corner misses, and delete duplicated geometry helpers.

## Code to Delete / Consolidate First

1. **Delete duplicated `closest_point_on_triangle`** (~55 lines):
   * `crate::model::point_tri_dist_sq` already exists in the crate. Replace `closest_point_on_triangle` with `model::point_tri_dist_sq` (or exact padded-box SAT via `voxel::tri_overlaps_voxel_box`).
2. **Delete linear scans in `find_axis_cell` and `axis_cell_range`**:
   * `cell_bounds[k]` is sorted and monotonically increasing; replace $O(N)$ linear scans with `partition_point` binary search (or $O(1)$ arithmetic indexing since cells have uniform pitch `actual_w + b`).

## Step-by-Step Implementation Plan

### Phase 1: Fix `connect_occupied_components` ($O(V)$ Multi-Source BFS)

**Problem:** Currently re-runs full connected-components BFS from scratch after every single bridge and searches for the closest pair in $O(C_1 \cdot C_2)$ brute force across all occupied cells.

* [ ] Replace the brute-force `best_pair` double loop with a **3D multi-source 6-connected BFS** starting from all boundary cells of `comps[0]`:
  * Track `parent: Vec<usize>` (or `dist`) over the `n[0] * n[1] * n[2]` grid (at most $48^3 = 110,592$ cells).
  * Stop as soon as the BFS reaches any cell belonging to another component (`comp_id != 0`), then backtrack the shortest Manhattan bridge directly into `occupied`.
  * Merge the reached component into component `0` and repeat only until all components are merged (without recomputing components from scratch).

### Phase 2: Flat Vertex Interning in `emit_subgrid_mesh`

* [ ] Replace `vert_map: HashMap<(usize, usize, usize), u32>` with a flat `Vec<u32>` of size `(sx + 1) * (sy + 1) * (sz + 1)` initialized to `u32::MAX` (`const UNSET: u32 = u32::MAX`).
* [ ] Pre-allocate `positions` and `indices` with a reasonable initial capacity to avoid repeated reallocations.

### Phase 3: Conservative Exact Triangle-to-Cell Coverage (`compute_tight_fit_occupancy`)

**Problem:** `tri_to_aabb_dist_sq` only samples the box center, 3 vertices, and 3 edge midpoints, which can miss a large triangle grazing a cell corner.

* [ ] Replace `tri_to_aabb_dist_sq` with an exact conservative check:
  * Expand each cell AABB by `clearance_mm` (half-extents + `clearance_mm`) and test triangle-vs-expanded-box overlap (or reuse `voxel::tri_overlaps_voxel_box` generalized to `[f32; 3]` half-extents).
  * Keep the fast `occupied[idx]` skip before running the SAT check.

## Cross-Module Reuse & Refactor Opportunities (Agent Must Evaluate)

1. **Generalize `voxel::tri_overlaps_voxel_box` to non-cubic half-extents `[f32; 3]`**: Currently takes a scalar `half: f32`. Extending it to `half: [f32; 3]` lets `sinterbox.rs` reuse the exact 13-axis SAT test for non-cubic `(actual_w, actual_w, actual_w)` + `clearance_mm` cells instead of maintaining a separate approximate distance function.
2. **Reuse `model::point_tri_dist_sq`**: Remove the local copy of Ericson's `closest_point_on_triangle`.
3. **Reuse shared test mesh builders**: Replace local `make_box_mesh` with the shared `#[cfg(test)]` test fixture module if introduced.

## Verification & Mandatory Tests

* [ ] All existing `sinterbox.rs` tests pass (`recommended_window_and_bar_thickness_rules`, `box_sinterbox_is_watertight_manifold_with_and_without_label`, `all_ascii_printable_glyphs_triangulate_cleanly_in_plex_sans`, `tight_fit_sinterbox_carves_l_shape_and_is_watertight_manifold`, `selects_largest_panel_automatically`, `create_sinterbox_groups_parts_lifts_above_floor_and_roundtrips_nestc`, `rejects_empty_or_invalid_inputs_without_panicking`).
* [ ] Add test **`tight_fit_connects_many_scattered_parts_fast_and_watertight`**: place 8 small cubes in the 8 corners of a 120×120×120 mm volume under `CageShape::TightFit`; verify `analyze_mesh(&mesh).is_watertight_manifold()` and fast completion.
* [ ] Run `cargo test` and `cargo clippy --all-targets`.



## Review Amendments

* \[ \] **Priority**: Phase 3 (coverage correctness) goes first. The `find_axis_cell` / `axis_cell_range` change is a micro-optimization (at most 48 cells) and goes last.
* \[ \] **SAT generalization**: add `tri_overlaps_voxel_box_aabb(.., half: [f32; 3])` and make the scalar `tri_overlaps_voxel_box` delegate to it. This leaves existing thermal and collision callers untouched.
* \[ \] **Clearance semantics**: a SAT test on an expanded box gives Chebyshev clearance, not Euclidean. Either accept slightly larger cages at corners and document it, or use SAT for culling and `model::point_tri_dist_sq` for confirmation.
* \[ \] **Distance helper**: check that no caller uses the closest point itself before replacing `closest_point_on_triangle` with `point_tri_dist_sq` (squared distance only).
* \[ \] **BFS invariant**: after a bridge is carved, its cells belong to component 0, and later BFS runs treat them as sources. The test must check that bridges keep the mesh watertight and manifold.
* \[ \] **Test bound**: give `tight_fit_connects_many_scattered_parts_fast_and_watertight` a numeric time limit (for example 2 s in debug).
* \[ \] **Verification**: also run `cargo build -p nestcraft` and `cargo test -p nestcraft-core -p nestcraft`.



## Status (2026-11-30)

**Done**
* Phase 1: `connect_occupied_components` labels components once, then runs a multi-source BFS from component 0, carves the shortest path and merges.
* Phase 2: `emit_subgrid_mesh` uses a flat `Vec<u32>` vertex table, with `positions` and `indices` reserved up front.
* Phase 3: occupancy uses the exact SAT test `voxel::tri_overlaps_aabb` against each cell grown by `clearance_mm`. This is Chebyshev (box) clearance, not Euclidean, so cages can be slightly larger at corners.
* Deleted `tri_to_aabb_dist_sq` and the duplicated `closest_point_on_triangle`. `model::point_tri_dist_sq` was not needed, because the SAT test replaces both.
* `find_axis_cell` and `axis_cell_range` use `partition_point`.
* `voxel::tri_overlaps_aabb` added with per-axis half extents; `tri_overlaps_voxel_box` delegates to it.
* Test added: `tight_fit_connects_many_scattered_parts_fast_and_watertight` (8 cubes at the corners of a 100 mm span).

**Deferred (not done)**
* Replacing the local `make_box_mesh` with a shared test fixture module.
