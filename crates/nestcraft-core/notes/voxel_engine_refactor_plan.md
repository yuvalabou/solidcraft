# `voxel.rs` Performance, Correctness & Reuse Plan

## Objective

Upgrade `voxel.rs` as the shared spatial/voxel foundation for `collision.rs`, `nest3d.rs`, `nest2d.rs`, and `interlock.rs`: fix `BitGrid3D` bitwise bugs, accelerate `MeshBvh`, speed up voxelization/EDT/heightmap updates, and expose reusable primitives to eliminate duplicated code across the crate.

## Code to Delete / Consolidate First

1. **Deduplicate `coarse_surface_signature` and `voxelize_mesh_flood_fill`**:

   * Both functions perform the exact same vertex rotation, bounds calculation, and triangle-vs-voxel SAT rasterization loop.

   * Extract a single helper `rasterize_mesh_surface(mesh, rot, pitch, pad, max_bytes, cancel) -> Result<(BitGrid3D, [f32; 3], [f32; 3])>` and call it from both functions.

2. **Fix memory estimator under-counting**:

   * In `estimate_voxel_memory_bytes`, `build_part_orientation_catalog` keeps `EdtScratch` alive while accumulating `catalog`. Change `edt_scratch_bytes.max(mask_cache_bytes)` to `edt_scratch_bytes.saturating_add(mask_cache_bytes)` (or release/cap scratch accurately).

## Step-by-Step Implementation Plan

### Phase 1: Fix `BitGrid3D` Bitwise Bugs & Word-Level Hot Loops

* \[ \] **Fix `BitGrid3D::overlaps_at` row boundary check**:

  * Change `(s_row + wx + 1) < self.words.len()` to `word_off + wx + 1 < self.words_x` so high-bit shifts never bleed into the next Y-row.

* \[ \] **Fix `BitGrid3D::contact_score_at` missing high-word Y-neighbors**:

  * In the `y > 0` and `y + 1 < self.ny` neighbor checks, include the `bit_shift != 0` high-word (`mw >> (64 - bit_shift)`) contribution, matching the `z - 1` check.

* \[ \] **Add `BitGrid3D::stamp_at_signed(&mut self, mask: &BitGrid3D, ox: isize, oy: isize, oz: isize)`**:

  * Implement using word-level shifted `u64` OR operations (mirroring `overlaps_at_signed`), so `nest3d.rs` can delete its slow bit-by-bit `stamp_at_signed`.

* \[ \] **Optimize `HeightMap2D::update_from_stamp` and `rebuild_rect_from_grid`**:

  * Process 64 X-columns per word using `u64` bitmasks (`while remaining_mask != 0`) scanning `z` top-down and clearing resolved bits as soon as a column's highest occupied `z` is found, instead of calling `grid.get(x, y, z)` bit-by-bit.

* \[ \] **Pack `u64` words directly in `dilate_clearance_mask`**:

  * Build each `u64` word in a local register across 64 X-voxels and write once to `out.words[idx]` instead of calling `out.set(x, y, z)` per voxel.

### Phase 2: Accelerate `MeshBvh` (Shared by `nest3d.rs` & `collision.rs`)

* \[ \] **Eliminate redundant AABB transforms in `bvh_pair_query`**:

  * Pass precomputed `wb_a` / `wb_b` down the recursion instead of recomputing `world_aabb_of_box` both when ordering children (`dl <= dr`) and again on child entry.

* \[ \] **Cache transformed leaf triangles**:

  * When `na.is_leaf && nb.is_leaf`, transform the `<= 8` triangles of `nb` into a small stack array `[ [[f32; 3]; 3]; BVH_LEAF_MAX_TRIS ]` **once** before looping over `na`'s triangles (cuts triangle transforms in leaves by up to 8×).

* \[ \] **Add relative-space traversal option & general queries**:

  * Add `MeshBvh::query_aabb(&self, local_aabb: Aabb, stack: &mut Vec<u32>, out_tris: &mut Vec<u32>)`.

  * Add `MeshBvh::intersect_segments_between(...)` using dual-tree traversal so `collision.rs` can drop its custom `TriGrid` entirely.

### Phase 3: Speed Up `voxelize_mesh_flood_fill` & `edt_3d_squared`

* \[ \] **Shrink flood-fill queue memory by 3×**:

  * Replace `VecDeque<(u32, u32, u32)>` (12 bytes/voxel) with `VecDeque<u32>` storing flat voxel indices `((z * wny + y) * wnx + x) as u32` (4 bytes/voxel), with fallback to `u64` only if `wnx * wny * wnz > u32::MAX as usize`.

* \[ \] **Fast-path axis-aligned / small triangles in `rasterize_mesh_surface`**:

  * If a triangle's voxel AABB is `1×1×1`, mark the voxel directly without running 13-axis SAT.

  * Precompute triangle plane normal and edge vectors once per triangle rather than inside the `(iz, iy, ix)` inner loop of `tri_overlaps_voxel_box`.

* \[ \] **Add `edt_1d_into` as `pub(crate)` (and optional `edt_2d_squared`)**:

  * Expose the Felzenszwalb-Huttenlocher 1D/2D EDT so `nest2d.rs` can replace its $O(W \cdot H \cdot R^2)$ dilation loop with exact $O(W \cdot H)$ Euclidean dilation.

## Cross-Module Reuse & Refactor Opportunities (Agent Must Evaluate)

Ask the agent to inspect callers (`collision.rs`, `nest3d.rs`, `nest2d.rs`, `interlock.rs`) and consolidate where clean:

1. **Shared `MeshBvh` ownership on `TriMesh` (or `PartPrototype`)**: Instead of `nest3d.rs` building a temporary `HashMap<PartId, Arc<MeshBvh>>` on every run and `collision.rs` having no BVH at all, consider attaching a lazy `OnceLock<MeshBvh>` to `TriMesh` (or `PartPrototype`) so BVH is built once per loaded mesh and shared everywhere.

2. **Shared 1D/2D/3D EDT**: Reuse `edt_1d_into` from `voxel.rs` in `nest2d.rs` for exact 2D clearance dilation.

3. **Shared `BitGrid3D` signed/unsigned word-shift helpers**: Extract a small internal helper for shifted `u64` word overlap/OR/AND-NOT operations shared by `overlaps_at`, `stamp_at`, `unstamp_at`, `stamp_at_signed`, and `interlock::overlaps_at_signed`.

## Verification & Mandatory Tests

* \[ \] All existing `voxel.rs` tests pass (`bitgrid3d_shift_overlap_stamp_and_unstamp_exact`, `voxelizes_closed_cube_open_cup_torus_flipped_and_leaky_mesh`, `edt_3d_matches_brute_force_uniform_and_anisotropic`, `symmetry_pruning_collapses_cube_and_keeps_asymmetric_bracket`, `local_bvh_closest_distance_matches_brute_force_under_rigid_transforms`, `memory_estimator_auto_fit_oom_guard_cpu_budget_and_cancel_work`).

* \[ \] Add unit test **`contact_score_at_counts_y_neighbors_across_64bit_word_boundary`**: place mask at `ox = 61` adjacent to a `y + 1` wall spanning bit 63..66; verify contact score includes the high-word bits.

* \[ \] Add unit test **`stamp_at_signed_matches_bit_by_bit_for_negative_and_positive_offsets`**: verify word-level `stamp_at_signed` against a naive reference across positive/negative `(ox, oy, oz)` and 64-bit word boundaries.

* \[ \] Run `cargo test` and `cargo clippy --all-targets`.