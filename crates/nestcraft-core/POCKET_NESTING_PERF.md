# Pocket / Cavity Nesting Performance Review & Optimization Plan

This note summarizes why open-cavity (pocket) nesting in `nestcraft-core` can become a bottleneck on dense or concave trays, and outlines a concrete plan to speed it up without sacrificing packing density.

---

## 1. Current Behavior & Bottlenecks

In `src/nest3d.rs`, after the fast 2D HeightMap drop pass finishes for an orientation, a second pass runs targeted 3D cavity probes whenever `allow_open_cavities` is enabled (`nest3d.rs:1874-1990`).

### Why it gets slow

1. **Exhaustive 3D scan per probe × per orientation × per part**
   - Every orientation of every part iterates over all entries in `cavity_probes_ref`.
   - Inside each probe, a triple nested loop (`oz`, `oy`, `ox`) tests `entry.sparse_clearance.overlaps_at(tray_clearance_ref, ox, oy, oz)`.
   - Unlike the 2D HeightMap pass (which jumps directly to the resting Z), the cavity probe always steps `oz` by `1` from `pz_lo` to `pz_hi`. Once the bed floor fills up and `local_best` sits higher on the tray, `oz_cap` / `b.origin[2] + 2` grows large, causing every probe to be scanned across many Z layers.

2. **Probes store the outer `solid_aabb` and are never pruned**
   - When a part with `has_cavity == true` is placed (`nest3d.rs:2040-2044`), its **outer** `solid_aabb` is pushed to `cavity_probes`.
   - The size pre-filter (`solid_dx + 2 > p_dx || solid_dy + 2 > p_dy`) compares against the outer dimensions of the hollow part, not the smaller interior pocket.
   - Probes are never shrunk or retired after smaller parts fill the pocket, so subsequent parts continue 3D-scanning already-full cavities.

3. **False positives in `mask_has_cavity`**
   - `mask_has_cavity` (`nest3d.rs:837-873`) flags any mask where X-row gaps between the first and last solid bit have `x_pocket_gaps >= 16` and `>= 4%` of `solid_vox`.
   - Gears, ribbed plates, L/U/C-brackets, and tilted concave parts all trigger this and become `CavityProbe`s, multiplying 3D scan work for every smaller part that follows.
   - Furthermore, pockets open straight up (`+Z`) are often already reachable by the 2D HeightMap pass; the 3D cavity pass is primarily needed for overhangs, arches, sideways/flipped pockets, or stepped interiors.

4. **Exact validation & interlocking checks always fire inside pockets**
   - Inside a pocket, the candidate's AABB overlaps the surrounding hollow part, so `validate_exact` (`nest3d.rs:1556-1647`) cannot cull via AABB broadphase:
     - Exact BVH clearance (`pair_violates_clearance`) runs against the surrounding mesh(es).
     - Topological escape (`can_part_escape_tray_with_bounds` in `src/interlock.rs`) cannot take the disjoint-AABB fast exit and runs the 14-direction ray sweep (falling back to 6-connected 3D BFS for curved/L-shaped pockets).
   - *Note on `z = 0` (bed floor):* In `src/interlock.rs`, `overlaps_at_signed` treats voxels outside the tray bounds (`oz < 0`) as free air and `cardinals` includes `[0, 0, -1]`. A part inside a flipped (upside-down) bucket therefore escapes downward in `-Z` without being blocked by the bed floor, matching physical SLS depowdering.

---

## 2. Optimization Plan

### Step 1: Track actual interior pocket AABBs & free voxel counts (and prune full probes)

**Goal:** Eliminate scans of solid walls, reject oversized candidates early, and retire probes once filled.

- **Precompute interior void bounds per orientation:**
  - During orientation catalog construction (where `mask_has_cavity` is already computed), record the interior void's tight bounding box `[void_lo, void_hi]` and empty voxel count `free_vox` (rather than just a `bool`).
- **Store interior bounds on `CavityProbe`:**
  - Change `CavityProbe` from `{ voxel_aabb }` (outer AABB) to `{ void_aabb, free_vox }`, shifted by the placed part's `[ox, oy, oz]`.
- **O(1) volume pre-check:**
  - Before entering the 3D loop for a probe, skip immediately if `candidate_solid_vox > probe.free_vox` or if the candidate's solid dimensions exceed `probe.void_aabb`.
- **Update & prune probes on stamp:**
  - Whenever a new part is stamped into `tray_clearance` (`nest3d.rs:2036`), for any existing `CavityProbe` whose `void_aabb` overlaps the newly stamped `solid_aabb`, recount remaining free voxels in `tray_clearance` within `probe.void_aabb`.
  - Remove the probe if `free_vox` drops below a minimum threshold (or below the smallest remaining unplaced part's `solid_vox`).

### Step 2: Tighten `mask_has_cavity` to remove false positives

**Goal:** Stop creating `CavityProbe`s for parts that have no real 3D pocket (gears, ribs, thin brackets).

- Require **multi-axis enclosure** (e.g., empty voxels enclosed on ≥ 2 cardinal axes, matching `fill_pocket_spans` in `src/voxel.rs:1026`, or specifically voids with a solid overhang in `+Z` that the 2D HeightMap cannot reach).
- Require a minimum contiguous interior extent (e.g., void bounding box at least `3×3×3` voxels) so thin grooves and gear teeth are ignored.

### Step 3: Coarse-to-fine Z stepping & per-slice occupancy skip

**Goal:** Cut 3D scan iterations by 2–3× on tall or partially filled pockets without losing floor-hugging precision.

- **Coarse-to-fine `oz` loop:**
  - Step `oz` by `z_stride` (`2` or `3`) instead of `1`.
  - As soon as a coarse layer `oz` yields a collision-free candidate, refine downward over `(oz.saturating_sub(z_stride - 1))..oz` at stride `1` to settle the part onto the exact pocket floor.
- **Per-Z-slice occupancy pre-check (optional follow-up):**
  - Maintain a compact per-Z-slice free-voxel count (or bitmask of non-full Z slices) on `CavityProbe` so full Z slices are skipped in `O(1)` without entering the `(ox, oy)` loop.

---

## 3. Verification & Benchmarking

Before and after implementing each step:
1. Run `cargo test -p nestcraft-core -p nestcraft` and `cargo build -p nestcraft`.
2. Verify `open_cavity_allowed_and_interlocking_rejected` (`nest3d.rs:3555`) and flipped-bucket / arch nesting still place inner parts at the same Z height.
3. Measure wall-clock time and `collision_checks` / `candidates_tested` counters on a multi-part tray containing both hollow parts (cups/housings) and concave non-pocket parts (brackets/gears).
