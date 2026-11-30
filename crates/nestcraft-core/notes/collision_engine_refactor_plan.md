# Collision Engine Refactor Plan: Exact-First, BVH-Accelerated & Lean

## Objective
Refactor `collision.rs` (and `TriMesh` in `model.rs`) to maximize **geometric accuracy** and **runtime performance**, while **deleting redundant code** (`TriGrid`, duplicate clearance checks, and double triangle-collection paths).

### Core Architectural Principle
**Decouple exact geometric truth from voxel visualization.**
- Exact BVH-accelerated triangle queries determine `is_hard_intersection`, `intersection_segments`, `contacts`, and containment.
- Voxelization (`overlap_voxels`, `overlap_quads`) runs **only after** an exact collision is confirmed, solely for rendering.

---

## Code to Delete / Consolidate (Cut Bloat First)
Before or during the refactor, remove the following redundant components from `collision.rs`:
1. **Delete `struct TriGrid` and its `impl`** (~55 lines): Replaced entirely by the per-mesh BVH. Eliminates 512 `Vec` heap allocations per candidate pair.
2. **Delete duplicate clearance distance check inside `fast_overlap_voxels`**: Currently `spatial_min_tri_closest_points` and `collect_tris_in_box` are executed *both* inside `fast_overlap_voxels` and again in the fallback path of `test_single_pair`. Run distance query once in the exact narrow-phase.
3. **Delete the `seam_box` vs `ov_exact` double-collection retry block** in `test_single_pair`: With BVH-accelerated dual-tree intersection, exact triangle-triangle intersection is fast enough to run directly once.
4. **Delete linear `collect_tris_in_box` full-mesh scans**: Replace with BVH AABB queries in local mesh space.

---

## Step-by-Step Implementation Plan

### Phase 1: Local-Space BVH on `TriMesh` (`model.rs` or new `bvh.rs`)
**Goal:** Replace $O(T)$ linear triangle scans with $O(\log T)$ spatial queries.

- [ ] Add a flat, cache-friendly binary BVH to `TriMesh` (built once in `TriMesh::from_indexed` or lazily via `OnceLock<MeshBvh>`):
  - `BvhNode { aabb: Aabb, left_or_first: u32, count: u32 }` (leaf when `count > 0`, internal node when `count == 0` with children at `left_or_first` and `left_or_first + 1`).
  - Store reordered `tri_indices: Vec<u32>` so leaf nodes reference contiguous slices.
  - Use midpoint or binned-SAH split along the longest AABB axis; leaf threshold `4..=8` triangles.
- [ ] Add `invert_transform(tf: &Transform3x4) -> Option<Transform3x4>` (affine inverse) and `transform_aabb(tf: &Transform3x4, aabb: Aabb) -> Aabb`.
- [ ] Implement BVH queries:
  - `query_aabb(&self, local_aabb: Aabb, stack: &mut Vec<u32>, out_tris: &mut Vec<u32>)`
  - **Dual-tree intersection (`bvh_intersect_segments`)**: Traverse `bvh_a` and `bvh_b` simultaneously using relative transform `inv(tf_b) * tf_a` (or world-space transformed node AABBs). Collect up to `MAX_PAIR_SEGMENTS` via `tri_tri_intersect_segment`.
  - **Dual-tree branch-and-bound distance (`bvh_min_distance`)**: Priority/best-first traversal pruned by `min_d2` and upper bound `clearance_sq + 1e-5`. Early exit immediately if `min_d2 <= 1e-6`.

### Phase 2: Sweep-and-Prune Broad-Phase (`collision.rs`)
**Goal:** Replace $O(N^2)$ pair loops with $O(N \log N)$ X-axis sweep.

- [ ] In `build_entries`, sort `entries` by `wb_pad[0][0]` (`f32::total_cmp`).
- [ ] In `test_pairs_into`:
  - **Full pass (`active_ids == None`)**: For each `i`, loop `j` from `i + 1..entries.len()` and `break` immediately when `entries[j].wb_pad[0][0] > entries[i].wb_pad[1][0]`.
  - **Incremental pass (`active_ids == Some(moving)`)**: For each active `i`, sweep forward while `entries[j].wb_pad[0][0] <= entries[i].wb_pad[1][0]` and backward while `entries[j].wb_pad[1][0] >= entries[i].wb_pad[0][0]` (or binary search the start index), skipping duplicate active-active pairs (`is_active[j] && j < i`).
- [ ] Apply the same X-sweep pruning to `CollisionCache::count_candidate_pairs`.

### Phase 3: Exact-First Narrow-Phase & Containment Fix (`collision.rs`)
**Goal:** Eliminate false negatives on thin features, coplanar contacts, and multi-shell meshes.

- [ ] Rewrite `test_single_pair` with strict exact-first control flow:
  1. **Broad AABB reject**: If `!aabbs_overlap(a.wb_pad, b.wb_pad)` -> return `None`.
  2. **Hard intersection check** (whenever `aabbs_overlap(a.wb, b.wb)`):
     - Run `bvh_intersect_segments(a, b, MAX_PAIR_SEGMENTS)`.
     - If `!segments.is_empty()` -> `is_hard = true`.
     - Else run `any_component_strictly_inside(a, b) || any_component_strictly_inside(b, a)` -> if true, `is_hard = true`.
  3. **Clearance check** (only if `!is_hard && clearance > 0.0`):
     - Run `bvh_min_distance(a, b, clearance_sq + 1e-5)`.
     - If `min_d2 > clearance_sq + 1e-5` -> return `None` (**zero voxelization work on clear pairs**).
     - Else `is_hard = min_d2 <= 1e-4`, record `contact`.
  4. If `!is_hard && clearance == 0.0` -> return `None`.
  5. **Visualization pass** (only reached for confirmed collisions):
     - Run `extract_overlap_voxels` (using BVH-filtered triangles inside `ov`) to produce `voxels` and `quads`.
     - If voxelization produces 0 voxels (e.g., ultra-thin grazing contact), emit the single midpoint fallback voxel from `contact` or `ov` center.
- [ ] Fix `any_vertex_strictly_inside` -> `any_component_strictly_inside`:
  - Precompute (or sample) at least one representative vertex per connected component of `TriMesh` (or fallback to sampling multiple vertices / triangle centroids if vertex 0 lies on the outer shell boundary where `la <= 1e-9` or `|solid_angle|` is near $\pm 2\pi$).
  - Reject immediately if the sample point is outside `outer.wb`.

### Phase 4: Fix Scanline Voxelizer & Remove Allocation Churn (`collision.rs`)
**Goal:** Prevent angled open meshes from flooding empty space and eliminate per-pair heap allocations.

- [ ] Introduce `struct CollisionScratch` owned by `test_pairs_into` and passed as `&mut CollisionScratch` to `test_single_pair`:
  - Reusable buffers: `bvh_stack`, `tris_a`, `tris_b`, `mask_a`, `mask_b`, `occupied`, `slab_tris`, `segs`, `xs`.
  - Use `.clear()` / `.resize()` instead of allocating new `Vec`s per pair.
- [ ] Fix `fill_scanline_mask`:
  - Query triangles inside the YZ slab via `mesh.bvh.query_aabb(...)` instead of iterating all `mesh.indices`.
  - Replace blind even-odd pairing (`xs.as_chunks::<2>()`) with **signed winding depth**:
    - For each triangle crossing `(z, y)`, compute the sign of its world-space X-normal (`nx > 0.0` -> `+1`, `nx < 0.0` -> `-1`).
    - Store `(x, delta: i8)` in `xs`, sort by `x`, and accumulate `depth += delta`. Fill spans where `depth != 0` (for outward/inward consistent closed shells, open sheets won't flood empty gaps regardless of rotation).
    - Keep the existing winding-number validation as ground truth so non-manifold/flipped-normal meshes remain safe.

### Phase 5: Cache Stability & Reporting Polish (`collision.rs`)
- [ ] In `CollisionCache::diff`, quantize `clearance` and `pitch` (e.g., `(v * 1000.0).round()`) or compare with `1e-4` epsilon so UI slider float jitter does not trigger `FullRebuild`.
- [ ] In `append_capped`, when capping `intersection_segments`, prefer contiguous slices per pair (or deterministic truncation per pair) instead of `step_by(stride)` so rendered seam lines stay continuous rather than dashed.

---

## Verification & Mandatory Tests

### 1. Existing Suite
All existing tests in `collision.rs` must pass unchanged:
- `collision_detects_overlap_and_emits_voxels`
- `incremental_cache_only_retests_moved_part_and_preserves_static_pairs`
- `incremental_cache_detects_and_clears_clearance_violation`
- `collision_extracts_exact_boundary_quads_intersection_seams_and_contacts`
- `coarse_pitch_does_not_flag_valid_clearance_on_45_deg_rotated_parts`
- `large_overlapping_aabbs_do_not_false_collide_when_clear`
- `open_non_manifold_mesh_does_not_flood_empty_gap`
- `complete_containment_is_detected_as_hard_intersection`

### 2. New Regression Tests to Add
- [ ] **`thin_pin_hard_intersection_not_masked_by_clearance_voxels`**: Two large 150 mm parts with a 2.0 mm clearance violation on one side and a 1.0 mm thin pin piercing the other side at `voxel_pitch = 3.0`. Must report `is_hard_intersection == true` and non-empty `intersection_segments`.
- [ ] **`rotated_open_walls_do_not_flood_or_false_collide`**: Same open parallel walls from `open_non_manifold_mesh_does_not_flood_empty_gap`, rotated 45 degrees around Z, with a 10 mm cube in the gap. Must report `pairs.is_empty()`.
- [ ] **`containment_with_shared_boundary_vertex_detected`**: Inner cube completely inside outer cube, sharing vertex `(0, 0, 0)` on the boundary. Must report `is_hard_intersection == true`.
- [ ] **`disconnected_shell_containment_detected`**: Single `TriMesh` containing two disjoint cubes; cube #0 is outside, cube #1 is strictly inside another instance. Must report `is_hard_intersection == true`.
- [ ] **`sweep_and_prune_matches_brute_force`**: 60 randomly placed instances; assert `detect_collisions` produces identical `pairs` set and `is_hard_intersection` flags as a brute-force reference.

---

## Agent Execution Rules
1. **No new external crates** unless already in `Cargo.toml`.
2. **Preserve public API** (`CollisionReport`, `CollisionPair`, `CollisionQuad`, `CollisionContact`, `CollisionDiff`, `CollisionCache`, `detect_collisions`, `detect_collisions_with_progress`).
3. **Run `cargo test` and `cargo clippy --all-targets`** after each phase; do not proceed to the next phase with failing tests or warnings.
4. **Verify net LOC reduction** in `collision.rs` after deleting `TriGrid` and duplicate clearance/collection paths.