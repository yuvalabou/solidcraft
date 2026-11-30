# `nestc.rs` Performance, Consistency & Hardening Plan

## Objective

Speed up `.nestc` v2 archive save/load times on large multi-mesh projects without breaking format compatibility (v1 or v2), unify parallelism on `rayon`, and close minor hostile-input validation gaps.

## Code to Delete / Consolidate First

1. **Replace manual `std::thread::scope` worker loops with `rayon`**:
   * Both `encode_unique_meshes` and `decode_unique_mesh_refs` manually compute thread counts, chunk slices, and spawn raw OS threads.
   * Replace both with `rayon::prelude::*` (`par_iter()` / `par_iter().map_init(...)`) to reuse the existing global thread pool and cut ~50 lines of boilerplate.

## Step-by-Step Implementation Plan

### Phase 1: Single-Pass Byte-Lane Shuffling & Fast Unshuffling (`encode_nmesh_with_flags` / `decode_nmesh`)

**Problem:** `encode_nmesh_with_flags` currently iterates over `mesh.positions` **12 separate times** (`3 axes × 4 lanes`), causing repeated L1/L2 cache misses on high-poly meshes. On decode, `read_plane_f32` performs 4 checked `.get()` calls per axis (12 bounds checks per vertex) even though `pos_slice.len() == v_count * 12` is already guaranteed.

* [ ] **Single-pass shuffle in `encode_nmesh_with_flags`**:
  * Reserve and resize the position payload region (`pos_bytes = v_count * 12`) once, split it into 12 mutable plane slices (`&mut [u8]` of length `v_count`), and write all 12 bytes per vertex in a **single pass** over `mesh.positions`.
* [ ] **Bounds-check-free unshuffle in `decode_nmesh`**:
  * After verifying `pos_slice.len() == v_count * 12`, split `pos_slice` into 12 fixed `&[u8]` slices of length `v_count` (or 3 axis × 4 plane slices) and index directly inside `for i in 0..v_count`, eliminating `read_plane_f32` and 12 `Result`/`Option` checks per vertex.
* [ ] **Use `try_reserve_exact` on `positions` and `indices` in `decode_nmesh`**:
  * Protect against hostile `.nmesh` headers that pass `v_count`/`t_count` checks against a large buffer but could trigger an OOM abort on allocation.

### Phase 2: Faster ZIP Compression (`write_nestc_with_progress`)

**Problem:** All `.nmesh` blobs are currently compressed sequentially on a single thread using Deflate's default compression level (6), which dominates save latency on large beds.

* [ ] **Tune Deflate compression level**:
  * Set `SimpleFileOptions::default().compression_method(CompressionMethod::Deflated).compression_level(Some(3))` (benchmark level `1`, `2`, `3` vs default `6` on `nestc_v2_vs_v1_size_and_speed_benchmark` to confirm 2×–4× faster writes while staying well under the `< 55% of v1` size assertion).
* [ ] **Evaluate parallel pre-compression (`raw_copy_file` / parallel Deflate)**:
  * Check if the `zip` crate version in `Cargo.toml` supports `ZipWriter::raw_copy_file` or writing pre-deflated streams. If so (and `flate2` is already in the dependency tree), compress each unique `.nmesh` blob in parallel via `rayon` alongside SHA-256 hashing, then write pre-compressed entries sequentially into the ZIP. If not available without adding new crates, keep tuned level `2..=3` Deflate.

### Phase 3: Rayon Migration & Worker-Local `ZipArchive`

* [ ] Rewrite `encode_unique_meshes` using `unique_meshes.par_iter().map(...)`.
* [ ] Rewrite `decode_unique_mesh_refs` using `unique_refs.par_iter().map_init(|| ZipArchive::new(Cursor::new(bytes)), ...)`:
  * Constructs one `ZipArchive` per Rayon worker thread rather than spawning OS threads manually.

### Phase 4: Hostile-Input Hardening (`read_nestc`)

* [ ] **Reject duplicate IDs in `project.json`**:
  * Return `Err(NestCraftError::InvalidInput(...))` if `part_ids.insert(pid)` is `false` (duplicate `PartId`), `group_ids.insert(gid)` is `false` (duplicate `GroupId`), or a duplicate `InstanceId` is encountered in `project.instances`.
* [ ] **Validate `mesh_ref` uniqueness / clean error on missing inline geometry**:
  * Ensure v1 parts without `mesh_ref` still validate cleanly via `TriMesh::from_indexed` (already handled) and that `mesh_ref` cannot contain backslashes (`\`) or leading slashes.

## Cross-Module Reuse & Refactor Opportunities (Agent Must Evaluate)

1. **Consistent `rayon` parallelism across the crate**: Alongside `nest2d.rs`, `slice.rs`, `thermal.rs`, and `compact.rs`, migrating `nestc.rs` off `std::thread::scope` ensures the entire workspace shares one thread pool with zero ad-hoc OS thread spawning.
2. **Optional `write_nestc_with_cancel`**: If large project saves run on a background worker in the UI, consider whether `write_nestc_with_progress` should accept an optional `cancel: Option<&AtomicBool>` (reusing `voxel::is_cancelled`) in a non-breaking sibling helper, or keep the current API untouched if saves are already sub-second after Phase 2.

## Verification & Mandatory Tests

* [ ] All existing `nestc.rs` tests pass (`roundtrips_build_job_through_nestc`, `write_nestc_with_progress_reports_stages_and_roundtrips`, `reads_legacy_v1_inline_json_nestc`, `deduplicates_identical_meshes_and_prunes_unused_parts_in_nestc`, `hostile_nmesh_payloads_never_panic`, `nestc_v2_vs_v1_size_and_speed_benchmark`, `rejects_hostile_nestc_nan_and_dangling_refs`).
* [ ] Run `cargo test nestc_v2_vs_v1_size_and_speed_benchmark -- --nocapture` before and after to verify write/read speedup and confirm v2 size remains `< 55%` of v1.
* [ ] Add regression test **`rejects_duplicate_part_group_and_instance_ids`**: verify hostile `project.json` containing duplicate `part.id`, `group.id`, or `instance.id` returns `Err`.
* [ ] Run `cargo test` and `cargo clippy --all-targets`.