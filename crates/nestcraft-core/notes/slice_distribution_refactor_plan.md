# `slice.rs` Performance & Reuse Plan

## Objective

Parallelize Z-slice cross-section computation across parts with `rayon`, eliminate per-part scratch allocations, and remove duplicated transform math.

## Code to Delete / Consolidate First

1. **Delete `fn transform_pt`**:
   * Exact duplicate of `crate::model::transform_point`. Replace all call sites with `transform_point(&tr, *p)`.

## Step-by-Step Implementation Plan

### Phase 1: Parallel Per-Part Slicing with Thread-Local Scratch Buffers

**Constraint:** Preserve the public signature `compute_with_progress(job: &BuildJob, layer_step_mm: f32, progress: Option<&dyn Fn(usize, usize)>)` where `progress` is **not** `Sync`.

* [ ] Extract a pure helper `slice_single_part_into(positions, indices, tr, p_min_z, p_max_z, start_z, step, count, world_verts_buf, signed_buf, hit_buf, out_areas, out_parts)` that reuses pre-allocated scratch buffers (`.clear()` / `.fill(0.0)` / `.fill(false)`).
* [ ] **When `progress.is_none()`** (or in chunks of `rayon::current_num_threads()` when `progress.is_some()` so the main thread can still invoke `cb(done, total)` safely without requiring `Sync`):
  * Process parts in parallel using `rayon::prelude::*` (`par_iter().fold(...)` + `reduce(...)` into `(Vec<f64>, Vec<usize>)`).
  * Only clear/reset `signed_buf[p_lo..=p_hi]` and `hit_buf[p_lo..=p_hi]` (the part's actual Z-span) instead of zeroing the full `0..count` array on every part.

### Phase 2: Micro-Optimizations in the Triangle Loop

* [ ] Skip horizontal triangles early (`(t_max_z - t_min_z) <= 1e-7`) before computing `tri_normal_raw` or `lo..=hi`.
* [ ] Compute `tri_normal_raw` only if `lo <= hi && hi < count` (already mostly true, keep it strictly after the bounds check).

## Cross-Module Reuse & Refactor Opportunities (Agent Must Evaluate)

1. **Reuse `crate::model::transform_point`**: Delete local `transform_pt`.
2. **Expose `pub(crate) fn slice_triangle_segment` (or a shared Z-plane intersection helper)**: Notice `slice.rs`, `collision.rs`, and `thermal.rs` all implement near-identical triangle-vs-horizontal-plane edge interpolation loops. Evaluate extracting a tiny `#[inline]` helper in `model.rs` to keep edge-crossing epsilons consistent across the crate.

## Verification & Mandatory Tests

* [ ] Existing test `slice_distribution_computes_exact_box_cross_section_and_excludes_oob` passes.
* [ ] Add test **`slice_distribution_parallel_matches_single_threaded_multi_part`**: place 20 rotated/translated boxes at varying Z heights; assert `compute` and `compute_with_progress` return identical `layers`, `peak_area_mm2`, `peak_z_mm`, and `mean_area_mm2` within `1e-6`.
* [ ] Run `cargo test` and `cargo clippy --all-targets`.