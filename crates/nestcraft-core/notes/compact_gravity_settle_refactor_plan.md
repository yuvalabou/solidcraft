# `compact.rs` Performance, Directional Shadow Drop & Reuse Plan

## Objective

Eliminate unnecessary `rapier3d` + V-HACD overhead for pure vertical gravity settling by introducing an analytical **Directional Shadow (Z-Buffer) Drop** fast path, fix the per-step full-mesh vertex-scanning bottleneck in the physics loop, parallelize V-HACD with cooperative cancellation, fix clearance/tilt/error-swallowing bugs, and deduplicate shared logic with `nest3d.rs`.

## Code to Delete / Consolidate First

1. **Deduplicate `effective_max_z`, `part_half_clearance_xy_z`, and scope partitioning with `nest3d.rs`**:
   * `GravitySettleConfig::effective_max_z`, `part_half_clearance_xy_z`, and the `movable_indices` / `fixed_indices` loop are copy-pasted from `nest3d.rs`.
   * Extract shared `pub(crate)` helpers (e.g., `compute_effective_max_z`, `compute_part_half_clearance_xy_z`, `partition_movable_fixed`) into a shared module or `nest3d.rs` and call them from both files.
2. **Stop rebuilding `MeshBvh` from scratch on every settle call**:
   * Accept/reuse the shared `MeshBvh` (from `TriMesh` / `OnceLock<MeshBvh>` once Phase 1 of `voxel_refactor_plan.md` lands, or pass `&HashMap<PartId, Arc<MeshBvh>>` from `nest3d.rs` Stage 3).
3. **Delete `fixed_indices` AABB recomputation inside the physics step loop**:
   * `fixed_max_z` is constant; compute it **once** before the simulation loop instead of scanning every vertex of every fixed mesh on all 240 steps.

## Step-by-Step Implementation Plan

### Phase 1: Analytical Directional Shadow (Z-Buffer) Drop Fast Path

**Goal:** When moving strictly along `-Z` (`direction == SettleDirection::DownZ && !allow_micro_rotations`), bypass `rapier3d` and V-HACD completely by computing only the leading front ("shadow") of each falling part against underlying geometry.

* [ ] **Implement bottom-up Z-Buffer Shadow Drop (`shadow_drop_z`)**:
  1. Sort `movable_indices` ascending by initial `min_z` (lowest parts settle first so upper parts land on their settled positions).
  2. For each falling part (and static obstacles/NBZ), rasterize only its 2D XY **leading/trailing Z-envelope** (`min_z[ix, iy]` for the falling part's underside, `max_z[ix, iy]` for underlying settled geometry) at a fine grid pitch (e.g., `1.0–1.5 mm`):
     * Using `min_z` / `max_z` per XY column captures the exact leading front **without trusting STL triangle normal orientation** (immune to flipped normals).
     * Dilate the falling part's XY shadow by `req_xy` (or expand the query neighborhood) so vertical walls and silhouette rims respect XY clearance.
  3. **Handle overhangs safely**: When computing the drop distance $\Delta z$ for part $A$ at `(ix, iy)`, only consider underlying columns where `obstacle_max_z <= part_min_z[ix, iy] + eps` (ignore roofs/overhangs sitting *above* part $A$).
  4. **Exact BVH refine**: After computing the shadow-drop target `dz`, verify clearance with `pair_violates_clearance` against XY-overlapping underlying neighbors (using a tiny binary search / step-back if voxel discretization slightly grazed clearance).
* [ ] **Routing policy in `gravity_settle_with_orientation_freedom`**:
  * If `cfg.direction == SettleDirection::DownZ && !cfg.allow_micro_rotations` -> run **only** `shadow_drop_z` (skip Rapier & V-HACD entirely; instant settlement).
  * If `cfg.direction == SettleDirection::DownZPlusInwardXY || cfg.allow_micro_rotations` -> run `shadow_drop_z` as a fast pre-pass to remove free-fall air gap, then run Rapier for `<= 60` steps (instead of 180–240) for sideways sliding / micro-tilting.

### Phase 2: Fix Rapier Loop Bottlenecks (When Physics Path Runs)

* [ ] **Eliminate per-step `mesh_world_bounds` + `PartInstance::clone()` inside `for step in 1..=max_steps`**:
  * Precompute `fixed_max_z` once before the loop.
  * For dynamic parts, read `step_max_z` and `sum_min_z` directly from Rapier's collider AABBs (`col.compute_aabb()`) scaled back by `1.0 / scale_xyz[2]` (subtracting `skin_mm`), or transform only the 8 corners of `proto.mesh.bounds`—zero full-vertex scans and zero `PartInstance::clone()` per step.
* [ ] **Parallelize V-HACD decomposition with `rayon` + cooperative cancellation**:
  * Collect unique `ShapeCacheKey` jobs before inserting into `bodies`/`colliders`.
  * Build V-HACD shapes in parallel via `rayon::prelude::*`, checking `is_cancelled(cancel)` before each job so large organic meshes don't freeze the UI un-cancellably.
* [ ] **Fix `AdaptiveByPartMass` floor/wall skin hover bug**:
  * Currently chamber floor/walls are offset by the *minimum* `base_half_xy/z`, causing large parts with larger adaptive `contact_skin` to hover above `min_z_mm` and bounce off walls.
  * Either apply the extra adaptive skin via a Rapier collision filter/custom contact or offset each body's floor/wall interaction consistently (or clamp the final floor contact cleanly).
* [ ] **Fix `clamp_micro_rotation` to clamp tilt (X/Y) without choking Z-yaw**:
  * Decompose relative rotation `q_rel = q_init.conjugate() * q_cur` into swing-twist around world/local Z, and clamp only the **swing (tilt)** angle to `max_tilt_rad` while preserving allowed Z-yaw (for `Free` parts).

### Phase 3: Fix $O(N^3)$ Exact Rollback Gate & Error Swallowing

* [ ] **Cache world AABBs + Sweep-and-Prune in `run_exact_clearance_rollback_pass`**:
  * Precompute `fixed_wbs: Vec<(usize, Aabb, (f32, f32))>` once and maintain `dyn_wbs: Vec<Aabb>` updated **only** when a part is rolled back (eliminates $O(N^3)$ `mesh_world_bounds` calls).
  * Skip `pair_violates_clearance` immediately whenever padded AABBs do not overlap (or sort by X-min).
* [ ] **Propagate `detect_interlocking` errors instead of swallowing them**:
  * Replace `if let Ok(il_rep) = detect_interlocking(...)` with `let il_rep = detect_interlocking(...)?;` so cooperative cancellation (`cancel`) and OOM errors are never silently ignored.

## Cross-Module Reuse & Refactor Opportunities (Agent Must Evaluate)

1. **Shared `ClearanceConfig` / `BedScope` helper (`nest3d.rs` <-> `compact.rs`)**: Consolidate `effective_max_z`, `part_half_clearance_xy_z`, and `partition_instances` so both Stage 1–2 and Stage 3 use the exact same rules and never drift.
2. **Shared `MeshBvh` ownership**: Once `TriMesh` (or `PartPrototype`) caches its `MeshBvh` lazily, remove the local `bvh_map` construction from both `nest3d.rs` and `compact.rs`.
3. **Shared test fixtures**: Move `box_mesh` and `open_cup_mesh` to the shared `#[cfg(test)]` fixture module instead of duplicating them in `compact.rs`.

## Verification & Mandatory Tests

* [ ] All existing `compact.rs` tests pass (`floating_parts_settle_downward_and_preserve_clearance`, `vhacd_allows_small_part_to_drop_into_open_cup_cavity`, `micro_rotation_tilt_cap_clamps_within_max_tilt_deg`, `fixed_and_no_build_zone_obstacles_are_respected`, `cancel_and_stop_and_apply_behave_cleanly`).
* [ ] Add test **`shadow_drop_respects_overhang_without_blocking_lower_part`**: place a locked overhanging roof at Z=40 and a small part underneath it at Z=20; verify the small part drops cleanly to `min_z_mm` instead of getting stuck on the roof's global shadow.
* [ ] Add test **`shadow_drop_handles_flipped_normals_safely`**: flip all triangle windings on a falling box and a static floor box; verify `gravity_settle` drops cleanly to exact clearance with 0 collisions.
* [ ] Add test **`adaptive_clearance_large_part_settles_flush_to_min_z`**: verify a large part under `ClearanceMode::AdaptiveByPartMass` settles down to `min_z_mm` rather than hovering by its extra adaptive half-clearance.
* [ ] Run `cargo test` and `cargo clippy --all-targets`.