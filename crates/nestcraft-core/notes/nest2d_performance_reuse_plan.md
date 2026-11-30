# `nest2d.rs` Performance, Accuracy & Reuse Plan

## Objective

Eliminate OS thread spawning inside the placement loop, replace the $O(W \cdot H \cdot R^2)$ dilation hotspot with exact $O(W \cdot H)$ 2D EDT (reusing `voxel.rs`), fix sub-pixel clearance rounding, and speed up 2D placement scanning.

## Code to Delete / Consolidate First

1. **Delete `std::thread::scope` OS thread-spawning blocks**:

   * `nest_2d_with_progress` spawns raw OS threads both for mask rasterization and *inside* the per-part loop (spawning up to 24 OS threads per part!).

   * Replace both with `rayon::prelude::*` (`par_iter()`), which is already a crate dependency.

2. **Delete $O(W \cdot H \cdot R^2)$ `BitGrid::stamp_dilated` circle-offset loop**:

   * Currently stamps every `(dx, dy)` in a disk for every solid pixel bit-by-bit.

   * Replace by pre-dilating each unique `BitMask` **once** during parallel preprocessing using exact 2D EDT (reusing `voxel::edt_1d_into`) or separable horizontal/vertical word-level dilation, then stamping into `tray` with a single word-level `u64` OR (`stamp_mask_at`).

3. **Delete repeated `mesh_world_bounds` inside `movable_indices.sort_by`**:

   * Precompute `(idx, area)` once before sorting (`sort_by_cached_key` or a `Vec<(usize, f32)>`).

## Step-by-Step Implementation Plan

### Phase 1: Exact Clearance & Fast Word-Level Mask Stamping

* \[ \] **Fix sub-pixel clearance guarantee**:

  * Account for rasterization discretization (`half_clear_cells = (0.5 * min_dist / res) + 0.5` per part, or `dilate_radius = (min_dist / res) + 1.0` when dilating only the stamped tray) so two nested parts are strictly separated by `>= min_distance_mm` even on worst-case pixel boundaries.

* \[ \] **Pre-dilate masks in parallel using `voxel::edt_1d_into` (or fast 2D EDT)**:

  * Store both `solid_mask` (for `solid_count` / `used_area_pct`) and `clearance_mask` (or dilate on stamp using a fast 2D EDT on the local padded mask bounds).

  * Implement `BitGrid::stamp_at(&mut self, mask: &BitMask, ox: isize, oy: isize)` using shifted `u64` word-level OR operations instead of pixel-by-pixel `self.set`.

### Phase 2: Faster 2D Placement Search (`find_first_fit`)

* \[ \] **Track active row bounds / row-occupancy skip**:

  * Maintain `row_full` or skip empty/full `u64` words during `find_first_fit`, and advance `gx` faster when a word-level collision occurs (e.g., if `tw == u64::MAX`, jump `gx` to the next 64-bit word boundary when `mask` has bits in that word).

* \[ \] **Keep `tray` search bounded by `best_score` across candidate angles**:

  * When evaluating multiple rotation angles for a part, allow passing `max_gy: usize` (derived from the best `gy + mask.h` found so far, or via an `AtomicUsize` shared across Rayon tasks) so worse angles abort early instead of scanning the entire bed.

### Phase 3: Faster 2D Projection & Rasterization

* \[ \] **Avoid redundant 3D-to-2D projection per angle**:

  * For `ZOnly` / `Free` parts rotating only around Z, project vertices into the part's base XY plane **once** (or even better, compute the 2D convex hull / silhouette or reuse `verts_xy` and rotate 2D points by `(cos, sin)` instead of full 3×4 matrix multiplies).

* \[ \] **Switch `rasterize_mesh_xy` from per-pixel barycentric test to scanline edge stepping** (or skip degenerate/vertical triangles whose 2D signed area is `< 1e-6`, which currently waste time on every side wall of an extruded 3D mesh!).

  * Filtering vertical side-wall triangles (`|(b - a) × (c - a)| < 1e-6`) alone cuts triangle rasterization work by 30%–50% on typical CAD parts.

* \[ \] **Deduplicate `rot_key` for Z-only rotations**:

  * Same issue as `nest3d.rs`: two identical parts with different initial Z-yaw currently produce different `rot_key`s and duplicate mask rasterization + OBB computation. Canonicalize Z-yaw out of `rot_key` when `inst.constraint != RotationConstraint::Fixed`.

## Cross-Module Reuse & Refactor Opportunities (Agent Must Evaluate)

1. **Reuse `voxel::edt_1d_into` for 2D Euclidean dilation**: Eliminates the $O(R^2)$ circle loop and keeps one battle-tested Felzenszwalb-Huttenlocher implementation in the crate.

2. **Reuse `BitGrid3D` (with `nz = 1`) or extract shared `BitRowOps`**: Notice `nest2d::BitGrid` / `BitMask` duplicates the exact same `u64` shifted-word `fits_at` / `stamp_at` logic as `voxel::BitGrid3D`. Evaluate whether `nest2d.rs` can either wrap `BitGrid3D` (`nz = 1`) directly or share the low-level shifted-word row operations helper from `voxel.rs`.

3. **Reuse `rayon` consistently**: Remove raw `std::thread::scope` usage so 2D nesting respects the same thread pool ergonomics as 3D nesting (and optionally accepts `CpuBudget` / `AtomicBool` cancellation in the future).

## Verification & Mandatory Tests

* \[ \] All existing `nest2d.rs` tests pass (`nest_2d_packs_multiple_parts_with_clearance_and_overflow`, `nest_2d_in_place_outside_platform_keeps_outside_origin`).

* \[ \] Tighten clearance assertion in `nest_2d_packs_multiple_parts_with_clearance_and_overflow` (or add a dedicated test **`nest_2d_respects_exact_min_distance_mm`**) asserting actual part-to-part gap `>= cfg.min_distance_mm - 1e-3` (not `4.0` for a `5.0 mm` setting).

* \[ \] Add test **`nest_2d_high_resolution_many_angles_fast`**: 25 parts at `resolution_mm = 0.5`, `rotation_step_deg = 15`, `min_distance_mm = 2.5`; verify collision-free placement and fast completion.

* \[ \] Run `cargo test` and `cargo clippy --all-targets`.



## Review Amendments

* \[ \] **Baseline first**: add a timed test or bench before any change, so the speed claims can be checked.
* \[ \] **Pick one clearance model**: dilate each part by `half_clear_cells = 0.5 * min_dist / res + 0.5`. Stamp the dilated mask into the tray and test collisions with the dilated mask, so the clearance is not doubled or halved. Keep `solid_mask` for area stats.
* \[ \] **Dilation**: make `voxel::edt_1d_into` `pub(crate)` (it is private today). A separable box dilation is conservative at diagonals, so use an exact disk via EDT if tight packing matters. Cap or bound the memory of per-rotation dilated masks (use local padded bounds).
* \[ \] **Determinism**: do not share an `AtomicUsize` best-score across Rayon tasks. Use a deterministic reduction, or evaluate angles sequentially with a running bound.
* \[ \] **`rot_key` Z-yaw dedup**: first verify the angle sweep uses absolute angles, not angles relative to the initial yaw. Otherwise results change.
* \[ \] **Rasterizer filter**: after skipping near-zero-area triangles, test that thin walls are still covered.
* \[ \] **Shared bit ops**: extract the shifted-word row helper. Do not wrap `BitGrid3D` with `nz = 1`.
* \[ \] **Tests**: measure the gap with a defined metric and allow a `± resolution_mm` tolerance. Give the "fast" test a numeric time bound.
* \[ \] **Scope**: `nestc.rs` also uses `thread::scope` (lines 646 and 902). Mark it in or out of scope.
* \[ \] **Verification**: also run `cargo build -p nestcraft` and `cargo test -p nestcraft-core -p nestcraft`. Regenerate goldens only with a derivation.



## Status (2026-11-30)

**Done**
* `std::thread::scope` replaced by rayon `par_iter` for mask rasterization and per-angle `find_first_fit`. Order-preserving, so the best-angle choice stays deterministic.
* Clearance fix: `clearance_cells` dilates by `ceil(d / res) + 1` cells so the real gap is at least `min_distance_mm`.
* `BitGrid::stamp_dilated` now works per solid run and per `dy` with word-level `set_range`. It is an exact disk, so `voxel::edt_1d_into` was not reused.
* The area sort computes areas once.
* Tests added: `nest_2d_respects_exact_min_distance_mm`, `nest_2d_high_resolution_many_angles_fast`.

**Deferred (not done)**
* Early abort and row skipping in `find_first_fit` (a shared `AtomicUsize` would make results non-deterministic).
* Scanline rasterization and vertical-wall triangle skipping (it could erase thin vertical plates; needs a conservative-coverage test first).
* `rot_key` Z-yaw dedup (first verify the angle sweep is absolute, not relative to the initial yaw).
* Shared bit-row helper with `voxel::BitGrid3D`.
