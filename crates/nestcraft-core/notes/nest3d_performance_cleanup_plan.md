# Nest3D Performance & Bloat-Removal Plan

## Objective

Eliminate the severe runtime bottlenecks in `nest3d.rs` (aiming for a **20×–100× speedup** on real SLS beds) without regressing geometric accuracy, interlocking safety, or existing test coverage, while removing duplicated and dead work.

## Code to Delete / Cut First (Zero-Value Overhead)

1. **Delete per-iteration `aabb_of_rotated_mesh` calls inside `place_single_item`**:

   * Currently re-transforms every mesh vertex on every orientation in every `place_single_item` call.

   * Precompute `local_rot_wb: Aabb` **once** inside `CachedMaskEntry` during `build_one_catalog`.

2. **Cut wasted 3D prefix sum in `CoarseThermalSliceGrid::evaluate`**:

   * Pass `need_thermal: bool` (`cfg.thermal_weight > 0.0`) and `need_slice: bool` (`cfg.slice_smoothness_weight > 0.0`).

   * Skip building `prefix_buf` and scanning the 3D volume entirely when `!need_thermal`.

3. **Cut double verification in the Exact Final Gate**:

   * Currently runs `collision::detect_collisions(job, None, 3.0)` AND immediately follows it with a full $O(N^2)$ `pair_violates_clearance` BVH loop.

   * Replace both with a **single** X-axis Sweep-and-Prune exact BVH + NBZ verification pass covering isotropic, anisotropic, and adaptive clearances uniformly.

4. **Eliminate unused `coarse_prune_pitch_mm` preprocessing cost**:

   * `build_one_catalog` computes coarse prune masks that `place_single_item` never reads. Either wire coarse-mask rejection into `place_single_item` OR disable coarse mask generation in `PartVoxelConfig` until used.

## Step-by-Step Implementation Plan

### Phase 1: Invert `try_candidate` & Defer Exact BVH / Interlock Checks (`place_single_item`)

**Goal:** Stop running `contact_score_at`, linear `MeshBvh` scans, and 3D interlocking BFS on invalid or suboptimal grid cells.

* \[ \] **Reorder checks inside `try_candidate` from cheapest to most expensive**:

  1. **Cheap Z-bound lower bound**: Compute `z_top = oz + s_hi[2]`. Before touching any voxel grid, compute the *optimistic lower bound* on `score` (assuming maximum possible contact bonus and zero thermal/slice penalty). If `optimistic_score >= best.score`, reject in $O(1)$.

  2. **World bounds check**: Using precomputed `entry.local_rot_wb`, reject out-of-bounds `(tx, ty, tz)` in $O(1)$.

  3. **Voxel overlap check FIRST**: Check `above_hmap` shortcut and `tray_clearance.overlaps_at(&orient.clearance_mask, ox, oy, oz)`. If overlapping, reject immediately.

  4. **Scoring AFTER voxel-free confirmation**: Only now compute `tray_clearance.contact_score_at(...)` and optional thermal/slice penalties. If `score >= best.score`, reject.

* \[ \] **Defer `nbz_violated`, `pair_violates_clearance`, and `can_part_escape_tray` out of the XY inner scan**:

  * During the XY scan of a given `oz` layer (or orientation), collect up to a small fixed cap of the best voxel-free candidates (e.g., `LayerTopK`, `K = 8`, sorted by `score`) **without** calling BVH or interlock BFS.

  * After scanning the layer, iterate `LayerTopK` in ascending `score` order and run:

    1. `nbz_violated`

    2. `pair_violates_clearance` (against `fixed_obstacles` and `placed`, skipping any neighbor whose padded AABB doesn't overlap `wb`)

    3. `can_part_escape_tray` (only if `cfg.prevent_interlocking`)

  * Accept the **first** candidate in `LayerTopK` that passes exact checks and immediately update `best` (and `orient_found_oz`). If all `K` fail, fall back or continue to the next layer.

### Phase 2: HeightMap-Driven 2D Drop & Cavity Probe Pruning (`place_single_item`)

**Goal:** Eliminate scanning dozens of guaranteed-colliding Z slices from `oz_min` upward.

* \[ \] **Fast 2D Drop when `!cfg.allow_open_cavities`**:

  * Precompute a 2D bottom-Z profile (`bottom_z: Vec<u16>`, length `nx * ny`) per `PartOrientationMask` (the lowest occupied Z of `clearance_mask` at each `(ix, iy)`).

  * For each `(ox, oy)` in the XY scan, compute the exact minimum non-colliding `oz` directly from `hmap` and `bottom_z` in a single pass over the 2D footprint (`oz = max(hmap[ox+ix, oy+iy] - bottom_z[ix, iy])`).

  * This collapses the 3D `(oz, oy, ox)` search into a **2D `(oy, ox)` scan**—zero wasted Z-layers below the surface.

* \[ \] **Prune cavity probes when `cfg.allow_open_cavities` is enabled**:

  * Track `placed_voxel_aabbs` alongside `placed_xy_centers`.

  * Inside the `oz` loop, **skip** any placed part whose Z-span does not overlap `[oz, oz + solid_dz]` (`va[1][2] <= oz || va[0][2] >= oz + solid_dz`).

  * Skip cavity probing altogether for parts whose solid volume fills their bounding box (no hollow pocket to nest inside, e.g., `solid_count / bbox_voxels > 0.85`).

* \[ \] **Adaptive coarse-to-fine XY stride**:

  * Allow larger initial stride (`4` or `5` when `area > 60_000`) with local refinement (`±(stride - 1)`) around the top-scoring coarse hits rather than refining every single intermediate hit.

### Phase 3: Preprocessing, Caching & BitGrid Word-Ops

**Goal:** Speed up startup/preprocessing and eliminate redundant voxelization + EDT passes.

* \[ \] **Precompute `local_rot_wb: Aabb` in `CachedMaskEntry`**:

  * Compute once in `build_one_catalog` and store alongside `orient` and `tight_solid`.

* \[ \] **Deduplicate `ZOnly` catalog keys**:

  * When `eff_c == RotationConstraint::ZOnly` and `cfg.z_rotation_step != ZRotationStep::Locked0`, canonicalize the Z-yaw out of `rot` before hashing `rkey` (keep only the tilt / local Z-axis) so multiple instances of the same part with different initial Z-rotations share a single voxelized catalog.

* \[ \] **Parallelize & deduplicate `fixed_indices` voxelization**:

  * Group `scope.fixed_indices` by `(part_id, rot_bits, halves)`, voxelize + EDT-dilate unique fixed prototypes in parallel via `pool`, then stamp all fixed instances into `base_tray_solid` / `base_tray_clearance`.

* \[ \] **Word-level `stamp_at_signed`**:

  * Replace the per-bit `mask.get(ix, iy, iz)` / `tray.set(...)` inner loop with shifted `u64` word-level OR operations (matching `BitGrid3D::stamp_at` performance).

### Phase 4: Stage 2 Scratch Reuse (Zero Per-Offspring Mega-Allocations)

**Goal:** Stop cloning 20–100 MB `BitGrid3D` buffers on every GA child in `decode_genome_fresh`.

* \[ \] Introduce a per-worker `DecodeScratch` struct holding preallocated `tray_clearance: BitGrid3D`, `tray_solid: BitGrid3D`, `hmap: HeightMap2D`, and `coarse: Option<CoarseThermalSliceGrid>`.

* \[ \] In `decode_genome_fresh`, reset scratch buffers via `copy_from_slice` from `base_tray_*` (using Rayon `map_init` / thread-local scratch) instead of allocating new `Vec<u64>` buffers per offspring.

* \[ \] Only clone `LiveBedState` when an offspring actually wins admission into an island slot.

### Phase 5: Broad-Phase Pruning for Exact Neighbor Checks

**Goal:** Replace linear `for pl in placed.iter()` scans in `place_single_item` and the Exact Final Gate.

* \[ \] Maintain a lightweight spatial acceleration (e.g., X-sorted index or coarse 2D XY grid of placed `world_bounds`) so `pair_violates_clearance` only checks neighbors whose padded AABB overlaps `wb`.

* \[ \] In the Exact Final Gate, sort `non_overflow_movable` by `wb[0][0]` and break the inner `ib` loop as soon as `wb_b[0][0] > wb_a[1][0] + max_req`.

## Verification & Mandatory Benchmarks/Tests

### 1. Existing Test Suite

All existing tests in `nest3d.rs` must pass with zero regressions:

* `constructive_3d_packs_multiple_parts_collision_free`

* `selected_only_and_keep_in_bounds_fixed_never_move_fixed_parts`

* `max_z_limit_enforced_and_overflow_routed_to_plus_x`

* `open_cavity_allowed_and_interlocking_rejected`

* `hostile_inputs_memory_guard_and_cancellation`

* `anisotropic_z_and_adaptive_part_mass_clearance_verified`

* `nest_3d_with_stage3_gravity_settle_compacts_cleanly`

* `constructive_blbf_streams_live_transforms_during_placement`

* `stage2_modes_ruin_ga_hybrid_produce_valid_collision_free_beds_and_stream_live`

* `stage2_thermal_and_slice_objectives_track_and_respect_weights`

* `stage2_stop_and_apply_responds_promptly_with_valid_incumbent`

* `xy_and_z_zero_deg_sliders_lock_rotation_without_fixed_mode`

* `blbf_portfolios_defaults_to_one_clamps_and_controls_stage1_count`

### 2. New Regression & Performance Guard Tests

* \[ \] **`zonly_instances_with_different_initial_yaws_share_catalog`**: Add 5 identical parts with different initial Z-rotations under `RotationConstraint::ZOnly`; verify `catalog_specs.len() == 1` and result is collision-free.

* \[ \] **`drop_2d_matches_3d_scan_when_cavities_disabled`**: Run `allow_open_cavities = false` on a multi-layer bed of 15 mixed boxes; assert `placed_count == 15`, `overflow_count == 0`, and 0 exact collisions.

* \[ \] **`deferred_topk_catches_interlock_and_falls_back_cleanly`**: Re-verify the interlocked torus test (`open_cavity_allowed_and_interlocking_rejected`) works with deferred `LayerTopK` validation (and falls back properly if all top-K candidates interlock).

* \[ \] **`slice_only_mode_skips_3d_prefix_sum`**: Verify `thermal_weight = 0.0, slice_smoothness_weight = 0.3` returns `peak_thermal_pct == None`, `slice_fill_std_pct.is_some()`, and `prefix_buf.is_empty()`.

## Agent Execution Rules

1. **Preserve public API** (`Nest3dConfig`, `Nest3dPreset`, `Nest3dOptimizerMode`, `Nest3dProgress`, `Nest3dResult`, `nest_3d`, `nest_3d_with_callbacks`, `estimate_nest3d_memory`, `auto_fit_nest3d_resolution`).

2. **No new external crates**.

3. **Benchmark before and after** (e.g., 40-part mixed bed at `resolution_mm = 1.0`, `Balanced` preset) and record wall-clock ms for `Preprocessing`, `Constructive`, `Refining`, and `Verifying` phases.

4. **Run `cargo test` and `cargo clippy --all-targets`** after every phase; do not proceed with warnings or failing tests.