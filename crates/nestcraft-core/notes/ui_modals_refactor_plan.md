# `ui_modals.rs` Modularization, Caching & Responsiveness Plan

## Objective

Break the `ui_modals.rs` monolith into a clean, domain-grouped `modals/` module where each heavy modal owns its **own state struct and preview cache** (slimming down `NestCraftApp`), eliminate 60 FPS per-frame recomputation in open dialogs, deduplicate window/widget boilerplate, and move blocking archive I/O off the UI thread.

## Target Module Layout

Replace `ui_modals.rs` with a `modals/` directory (re-exported via `modals/mod.rs`):

```text
modals/
├── mod.rs             # Shared modal helpers (`centered_window`, `open_file_in_default_app`, shared clearance UI)
├── nest3d.rs          # `Nest3dModalState` + cached `MemoryEstimate`
├── gravity_settle.rs  # `GravitySettleModalState`
├── nest2d.rs          # `Nest2dModalState`
├── sinterbox.rs       # `SinterboxModalState` + cached `SinterboxMetrics`
├── cleaning_sheet.rs  # `CleaningSheetModalState` + cached preview counts
├── failed_print.rs    # `FailedPrintModalState` + cached `FailedPrintReport` + async `.nestc` load
├── report.rs          # `ReportModalState` (already cached `BuildReport`)
├── transform.rs       # Short edit modals: Move, Scale, Duplicate, Color Picker (each with its own state struct)
└── overlays.rs        # Lightweight overlays/dialogs: Drop overlay, Load/Save/Calc progress, Below-Zero, Keep/Delete, Custom Platform, Export STL
```

> **Critical Architectural Rule:** Do **not** simply split `impl NestCraftApp` across 10 files while leaving 60+ loose fields on `NestCraftApp`. Move each modal's fields and preview cache into its own struct (e.g., `pub(crate) sinterbox_modal: SinterboxModalState`) stored on `NestCraftApp`.

## Code to Delete / Consolidate First

1. **Extract `centered_modal_window(ctx, title, open)` helper in `modals/mod.rs`**:
   * Eliminates 15+ repetitions of `.collapsible(false).resizable(false).movable(true).pivot(egui::Align2::CENTER_CENTER).default_pos(ctx.content_rect().center())`.
2. **Extract shared clearance/margin UI widgets (`draw_clearance_and_margins_ui`)**:
   * `draw_nest3d_modal` and `draw_gravity_settle_modal` duplicate nearly identical `ClearanceMode`, `Min Distance / Adaptive Max`, `Separate Z`, `Margins (Wall / Min Z)`, `Z Ceiling`, `Prevent Interlocking`, and `Avoid No-Build Zone` rows. Extract reusable widget helpers in `modals/mod.rs`.

## Step-by-Step Implementation Plan

### Phase 1: Add Lightweight Revision Counters to `NestCraftApp`

**Goal:** Give all modal preview caches an $O(1)$ invalidation key.

* [ ] Add `job_revision: u64` (incremented inside `mark_dirty()` and whenever `job` mutates) and `selection_revision: u64` (incremented whenever `selected` / `selected_set` changes) to `NestCraftApp`.

### Phase 2: Eliminate 60 FPS Per-Frame Recomputations via Preview Caches

* [ ] **`sinterbox.rs` (`SinterboxModalState`)**:
  * Cache `cached_metrics: Option<SinterboxMetrics>` keyed by `(job_revision, selection_revision)` + a `dirty: bool` flag set only when a dialog widget returns `.changed()` or a preset button is clicked.
  * Never call `sinterbox::preview_sinterbox_metrics` on idle frames.
* [ ] **`cleaning_sheet.rs` (`CleaningSheetModalState`)**:
  * Cache `cached_summary: Option<(usize, usize)>` (`(row_count, total_parts)`) keyed by `(job_revision, selection_revision)` + `dirty: bool` set when any `CleaningSheetConfig` control changes.
  * Never call `CleaningSheet::collect` + clone config on idle frames.
* [ ] **`failed_print.rs` (`FailedPrintModalState`)**:
  * Cache `cached_report: Option<FailedPrintReport>` keyed by `(job_revision, external_job_rev, z_bits)` so `FailedPrintReport::classify` only runs when `failed_print_z_mm`, the source job, or the current bed changes.
  * **Offload external `.nestc` loading off the UI thread**: When the user picks a file via `"Browse .nestc..."`, spawn a background worker (or reuse `load_task` / a small `mpsc::Receiver`) to run `std::fs::read` + `read_nestc`, displaying a loading indicator inside the modal instead of freezing the event loop.
* [ ] **`nest3d.rs` (`Nest3dModalState`)**:
  * Cache `cached_mem_est: Option<MemoryEstimate>` keyed by `(job_revision, selection_revision)` + `dirty: bool` set when `nest3d_config` changes.
  * Eliminates per-frame `estimate_nest3d_memory` (which computes `mesh_world_bounds` for every instance when `keep_in_bounds_fixed` is enabled).

### Phase 3: Split Files & Encapsulate State Structs

* [ ] Move each modal into its target file under `modals/` one at a time, moving its loose fields from `NestCraftApp` into the corresponding `*ModalState` struct.
* [ ] Have each modal's `draw(...)` method return a small typed action enum (e.g., `SinterboxModalAction::Apply | SwitchToDuplicate | None`) or take only the minimal context it needs, so `NestCraftApp` only handles high-level mutations (`apply_create_sinterbox`, `start_nest3d`, etc.).
* [ ] Keep `draw_drop_overlay`, `draw_load_progress_modal`, `draw_save_progress_modal`, `draw_calc_progress_modal`, `draw_below_zero_import_modal`, `draw_keep_delete_modal`, `draw_custom_platform_modal`, and `draw_export_stl_modal` cleanly grouped in `modals/overlays.rs`.

## Verification & Mandatory Checks

* [ ] Verify `NestCraftApp` struct loses 40+ loose modal fields in favor of clean `*ModalState` fields.
* [ ] Verify that opening `Sinterbox`, `Cleaning Sheet`, `Failed Print`, or `3D Auto-Nest` and letting the window idle executes **zero** calls to `preview_sinterbox_metrics`, `CleaningSheet::collect`, `FailedPrintReport::classify`, or `estimate_nest3d_memory` after the first frame.
* [ ] Run `cargo check --all-targets`, `cargo test`, and `cargo clippy --all-targets`.