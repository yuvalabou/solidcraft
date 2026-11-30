# `interlock.rs` Correctness, Performance & Reuse Plan

## Objective

Fix the diagonal-tunneling geometric bug in `interlock.rs`, make `can_part_escape_tray` fast enough for `nest3d.rs` and standalone peeling, remove dead code, and reuse shared voxel/broad-phase utilities.

## Code to Delete / Consolidate First

1. **Delete dead function `crop_bitgrid`** (if unused anywhere in the workspace—verify with `rg crop_bitgrid` first).

2. **Avoid recomputing `tight_solid_bounds(part_solid)` on every call**:

   * `nest3d.rs` already precomputes `tight_solid` in `CachedMaskEntry`, and `verify_peeling_order` already has `PlacedSolidVoxel::world_aabb`.

   * Add `can_part_escape_tray_with_bounds(..., part_tight: VoxelAabb, ...)` and have `can_part_escape_tray` delegate to it so callers with cached bounds pay $O(1)$ instead of scanning the entire `part_solid` grid.

## Step-by-Step Implementation Plan

### Phase 1: Fix Diagonal Sweep Tunneling Bug (`straight_sweep_escapes`)

**Bug:** Stepping by `dir = [±1, ±1, ±1]` moves 1 voxel simultaneously in X, Y, and Z, allowing a part to tunnel straight through a 1-voxel-thick wall or corner edge without triggering `overlaps_at_signed`.

* \[ \] In `straight_sweep_escapes`, when `dir` is diagonal (more than one non-zero axis), enforce **non-tunneling intermediate checks** between `step - 1` and `step`—e.g., verify at least one 6-connected sub-step path from `delta(step - 1)` to `delta(step)` is collision-free (or test the axis-decomposed intermediate positions `[prev_x + dx, prev_y, prev_z]` / `[prev_x, prev_y + dy, prev_z]` / `[prev_x, prev_y, prev_z + dz]`).

* \[ \] Keep cardinal sweeps (`|dx| + |dy| + |dz| == 1`) fast with zero extra checks.

### Phase 2: Replace Slow `HashSet<[i32; 3]>` BFS with Flat Bitset / Scratch Buffer

**Goal:** Eliminate SipHash overhead and per-call heap allocations in Tier 2 BFS.

* \[ \] Introduce a reusable `InterlockScratch` struct (or thread-local scratch) holding:

  * `queue: VecDeque<[i16; 3]>` (6 bytes/entry instead of 12).

  * A compact flat `visited` bitset (or fixed-bounds `BitGrid3D` sized to the local escape box around `origin`, capped to e.g. `±64` voxels) with stamp/generation counter or fast `.fill(0)` reset, falling back to `HashSet` only if the escape box exceeds the compact bound.

* \[ \] **Order BFS neighbors toward the nearest escape face** (Greedy/Best-First bias or prioritizing `+Z` and the axis closest to `escape_box` boundary) so L-pockets and curved cavities escape in dozens of pops instead of thousands.

* \[ \] **Lower default `max_bfs_states` for hot nesting calls** (or allow `nest3d.rs` to pass a tighter budget like `512..=1024` while standalone `detect_interlocking` keeps `4096`).

### Phase 3: Speed Up `detect_interlocking` Broad-Phase & Voxelization

* \[ \] **Replace $O(N^2)$ connected-components loop in `detect_interlocking`**:

  * Sort `active` by `world_bounds[0][0]` (X-min) and use Sweep-and-Prune (or Union-Find over X-overlapping pairs) to build AABB-overlapping components in $O(N \log N)$.

* \[ \] **Deduplicate voxelization for identical `(PartId, quantized_rotation)` inside `detect_interlocking`**:

  * Cache `(solid, grid_origin, tight_bounds)` in a `HashMap` so 50 identical parts in a connected cluster are voxelized once instead of 50 times.

  * Parallelize unique prototype voxelization with `rayon` when a cluster has multiple unique parts.

## Cross-Module Reuse & Refactor Opportunities (Agent Must Evaluate)

1. **Move `overlaps_at_signed` into `voxel::BitGrid3D`**: It is a core `BitGrid3D` operation (sibling to `overlaps_at` and the new `stamp_at_signed`). Keeping all shifted `u64` word-level `BitGrid3D` methods in `voxel.rs` prevents drift and lets `interlock.rs` stay purely topological.

2. **Move `tight_solid_bounds` and `VoxelAabb` into `voxel.rs`**: Both `nest3d.rs` and `interlock.rs` use them as general `BitGrid3D` metadata.

3. **Shared test mesh builders**: `box_mesh`, `open_cup_mesh`, and `torus_mesh` are currently copy-pasted identically across `voxel.rs`, `interlock.rs`, and `nest3d.rs`. Consider a `#[cfg(test)] pub(crate) mod test_meshes` helper module to eliminate ~250 lines of duplicate test fixtures.

## Verification & Mandatory Tests

* \[ \] All existing `interlock.rs` tests pass (`open_cup_with_small_part_inside_is_not_interlocked`, `linked_tori_rings_are_detected_as_interlocked_while_unlinked_pass`, `cube_trapped_inside_narrow_window_cage_is_detected_as_interlocked`, `l_pocket_part_escapes_via_multi_step_bfs`, `sequential_peeling_handles_stacked_cap_and_cancellation`).

* \[ \] Add regression test **`diagonal_sweep_cannot_tunnel_through_thin_1_voxel_cage`**: build a sealed 1-voxel-thick hollow box around a 2×2×2 inner cube with `use_diagonals = true`; assert `can_part_escape_tray` returns `Ok(false)`.

* \[ \] Run `cargo test` and `cargo clippy --all-targets`.