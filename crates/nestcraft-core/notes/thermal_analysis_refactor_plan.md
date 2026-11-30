# `thermal.rs` Performance, Accuracy & Reuse Plan

## Objective

Fix the inverted Z-slice/triangle loop in `voxelize_part_into`, eliminate the coarse-voxel tag-overwrite bug that corrupts small-part thermal stats, parallelize part voxelization with `rayon`, and consolidate duplicated 3D prefix-sum & scanline code.

## Code to Delete / Consolidate First

1. **Delete duplicated 3D prefix sum logic**:
   * Both `thermal.rs` (`ThermalMapReport::compute_with_progress`) and `nest3d.rs` (`CoarseThermalSliceGrid::evaluate`) implement the exact same 3D inclusion-exclusion prefix sum table and box-query formula.
   * Extract a shared `pub(crate) struct PrefixSum3D` (e.g., in `voxel.rs` or a dedicated small utility) and use it in both files.
2. **Delete inline matrix multiplication in `voxelize_part_into`**:
   * Use `crate::model::transform_point(&tr, *p)`.

## Step-by-Step Implementation Plan

### Phase 1: Fix Inverted Triangle Loop in `voxelize_part_into` ($O(T \cdot Z)$ -> $O(T + \text{active})$)

**Problem:** Currently loops `for iz in z_lo..z_hi` on the outside and scans **all** `indices` on the inside, multiplying triangle work by the number of Z slices.

* [ ] Bucket triangles by Z-slice span once (or invert the loop):
  * Allocate `slice_segs: Vec<Vec<([f32; 2], [f32; 2], i8)>>` of length `z_hi - z_lo` (at most 100 slices).
  * Loop over `indices` **once**: compute `t_min_z..t_max_z`, map to `[tri_z0..=tri_z1]`, and push the Z-plane intersection segment (plus triangle X-normal sign `i8` for winding-depth parity) only into the slices that triangle actually crosses.
  * Then scan `iz in z_lo..z_hi` and `iy in y_lo..y_hi` over the pre-bucketed `slice_segs[iz - z_lo]`.

### Phase 2: Fix Coarse-Voxel Tag-Overwrite Bug on Nearby/Small Parts

**Problem:** `occ[(iz * ny + iy) * nx + ix] = tag` overwrites any previous part sharing the same 5+ mm coarse voxel. When two parts sit 2.5 mm apart, the second part erases the first part's voxels, skewing `mean_density_pct` / `peak_density_pct` or dropping tiny parts to `0.0%`.

* [ ] Decouple global occupancy from per-part voxel membership:
  * Build a global binary occupancy grid `global_occ: Vec<u8>` (or `BitGrid3D`) where any occupied cell is `1` (used to build `PrefixSum3D`).
  * For each included part, record its own compact list of occupied flat voxel indices `part_voxels: Vec<u32>` (already naturally bounded because each part's local AABB in a `<= 100³` grid is small; if a tiny part falls between voxel centers, stamp its centroid voxel so `part_voxels` is never empty).
  * After building `PrefixSum3D`, evaluate `peak_density_pct`, `mean_density_pct`, and `hotspot_xyz` for each part by iterating its own `part_voxels` list—zero cross-part overwrites!

### Phase 3: Parallelize Per-Part Voxelization with `rayon`

* [ ] Voxelize included parts in parallel via `rayon::prelude::*` into per-part `Vec<u32>` voxel lists (batching by worker count if `progress.is_some()` so the non-`Sync` progress callback still updates smoothly on the main thread).
* [ ] Merge the per-part voxel lists into `global_occ`, build `PrefixSum3D`, and compute per-part + global thermal reports.

## Cross-Module Reuse & Refactor Opportunities (Agent Must Evaluate)

1. **Shared `PrefixSum3D` (used by `thermal.rs` and `nest3d.rs`)**:
   * API: `PrefixSum3D::build_from_counts(&mut self, nx, ny, nz, get_val)` and `PrefixSum3D::box_sum(&self, x0, y0, z0, x1, y1, z1) -> u32`.
   * Eliminates duplicate 8-corner inclusion-exclusion formulas in `thermal.rs` and `nest3d::CoarseThermalSliceGrid::evaluate`.
2. **Shared Winding-Depth Scanline Voxelizer (used by `thermal.rs` and `collision.rs`)**:
   * `thermal::voxelize_part_into` and `collision::fill_scanline_mask` are near-identical copies of the same scanline algorithm (and both suffer from even-odd parity flooding on open meshes).
   * Consolidating into a single `pub(crate)` Z-bucketed winding-depth scanline voxelizer in `voxel.rs` fixes both performance and open-mesh accuracy in one place.

## Verification & Mandatory Tests

* [ ] Existing test `thermal_map_flags_solid_cube_hotspot` passes.
* [ ] Add regression test **`adjacent_small_parts_do_not_overwrite_each_others_thermal_stats`**: place two 4 mm cubes 1.5 mm apart (sharing the same 5 mm coarse voxel cell); verify **both** parts report `peak_density_pct > 0.0` and `mean_density_pct > 0.0` (neither is erased to 0).
* [ ] Add regression test **`open_mesh_does_not_flood_thermal_density`**: place two parallel angled open walls 30 mm apart; verify `peak_density_pct` does not flood the empty air between them.
* [ ] Run `cargo test` and `cargo clippy --all-targets`.



## Review Amendments

* \[ \] **Order**: land Phase 2 (the tag-overwrite fix) and its test first, because it changes the outputs the other phases are compared against. Then Phase 1, then Phase 3.
* \[ \] **PR split**: keep this plan to `thermal.rs` plus the shared `PrefixSum3D`. Move the shared voxelizer for `collision.rs` into a separate PR, because it can change nesting results and goldens.
* \[ \] **`PrefixSum3D` API**: use `PrefixSum3D::from_fn(nx, ny, nz, f) -> Self` and `box_sum(...) -> u32` instead of `build_from_counts(&mut self, ..)`.
* \[ \] **Per-part voxels**: if a part can span most of the grid, use a per-part bounding box plus a bitset instead of `Vec<u32>` (up to 1M entries per part).
* \[ \] **Open meshes**: winding depth only works for closed, consistently oriented meshes. Define a policy (treat as empty, or thin-shell fallback). `open_mesh_does_not_flood_thermal_density` must state the expected density both between and on the walls.
* \[ \] **Progress**: use an `AtomicUsize` counter polled by the main thread, or batch by worker count.
* \[ \] **Verification**: also run `cargo build -p nestcraft` and `cargo test -p nestcraft-core -p nestcraft`.



## Status (2026-11-30)

**Done**
* Phase 1: `voxelize_part_into` buckets each triangle's slice segment into only the Z slices it crosses (one pass over triangles).
* Phase 2: global occupancy is binary; each part keeps its own sorted voxel list, so nearby parts no longer overwrite each other. A part too small to hit a voxel centre gets its centre voxel stamped.
* Phase 3: parts are voxelized in parallel with rayon, then merged. The progress callback now fires at the start and at the end of voxelization.
* Shared `voxel::PrefixSum3D` (`from_fn`, `rebuild`, `box_sum`), used by `thermal.rs` and `nest3d::CoarseThermalSliceGrid`.
* `transform_point` replaces the inline matrix multiply.
* Open-mesh policy: `mesh_is_closed` checks that every edge has an even triangle count. Open meshes are voxelized as a surface only, so no fill is added between walls. Closed meshes keep the even-odd fill.
* Tests added: `adjacent_small_parts_do_not_overwrite_each_others_thermal_stats`, `open_mesh_does_not_flood_thermal_density`.

**Deferred (not done)**
* Shared winding-depth scanline voxelizer with `collision::fill_scanline_mask` (needs its own PR; it can change collision and nesting results).
