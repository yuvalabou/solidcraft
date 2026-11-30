# `ui_parts_panel.rs` Modularization, Virtualization & Bug-Fix Plan

## Objective

Split `ui_parts_panel.rs` into a focused `parts_panel/` module (`mod.rs`, `tree.rs`, `inspector.rs`), fix the duplicate Undo bug and context-menu drift, eliminate per-frame geometry checks and $O(P \cdot I)$ filtering, virtualize the parts tree with `ScrollArea::show_rows`, and prevent `manifold_report` from freezing the UI on import.

## Target Module Layout

Replace `ui_parts_panel.rs` with a `parts_panel/` directory:

```text
parts_panel/
├── mod.rs        # `PartsPanelState`, cache invalidation, thumbnail & manifold budgeting, `draw_parts_browser`
├── tree.rs       # Flat `TreeRow` builder, virtualized `ScrollArea::show_rows`, single unified context menu
└── inspector.rs  # `draw_selected_part_section` + cached `SelectedPartMetrics`
```

## Bugs & Bloat to Fix First

1. **Fix duplicate `push_undo()` on `TreeAction::Duplicate`**:
   * Currently `for action in actions` calls `self.push_undo()` before the `match`, and `TreeAction::Duplicate(id)` calls `self.push_undo()` a **second time** inside the arm. Remove the inner `self.push_undo()` so duplicating pushes exactly one undo snapshot.
2. **Unify the 3× copy-pasted instance context menu into a single `draw_instance_context_menu(...)` function**:
   * Currently duplicated across Group Members, Single-Instance Prototypes (`count == 1`), and Expanded Prototype Instances—and already out of sync (`"Cleaning Sheet (Selected)..."` is missing from `count == 1`, and `"Assign to Group"` is missing from Group Members).
   * One shared helper ensures identical behavior across all tree rows and cuts ~200 lines of duplicated UI code.

## Step-by-Step Implementation Plan

### Phase 1: Cached Flat Tree Model & Single-Pass Grouping (`parts_panel/tree.rs`)

**Problem:** Every frame currently runs $O(G \cdot I + P \cdot I)$ linear `.filter()` passes allocating new `Vec`s per group/part, and calls `is_instance_above_floor(id)` + `is_instance_in_no_build_zone(id)` for every instance on the bed at 60 FPS.

* [ ] Define a flat display row enum for the tree:
  ```rust
  enum TreeRow {
      GroupHeader { group_id: GroupId, name: String, count: usize, hidden: bool },
      GroupEmptyHint { group_id: GroupId },
      GroupMember(CachedInstanceRow),
      Separator,
      SinglePart(CachedInstanceRow),
      ProtoHeader { part_id: PartId, name: String, count: usize, expanded: bool, non_manifold: bool, multi_shell: bool, tooltip: String },
      ProtoInstance(CachedInstanceRow),
  }
  ```
* [ ] Store `CachedInstanceRow { id: InstanceId, part_id: PartId, group_id: Option<GroupId>, label: String, color: Option<[u8; 3]>, hidden: bool, visible: bool, transparent: bool, locked: bool, above_floor: bool, in_nbz: bool, tooltip: Option<String> }`.
* [ ] Rebuild `PartsPanelCache` (`rows: Vec<TreeRow>`, `tree_order: Vec<InstanceId>`, `has_empty_groups: bool`) **only** when `(job_revision, expanded_revision, manifold_revision)` changes:
  * Bucket instances by `group_id` and `part_id` in a **single $O(I)$ pass** using `HashMap`s.
  * Compute `above_floor` and `in_nbz` once per instance during cache rebuild (never during idle 60 FPS draws).

### Phase 2: Virtualized Tree Rendering (`ScrollArea::show_rows`)

**Problem:** Rendering 500–2,000 instances builds 500–2,000 `egui` widgets and context menus every frame even though only ~20 rows fit in the sidebar viewport.

* [ ] Replace `ScrollArea::vertical().show(ui, ...)` in the tree with `ScrollArea::vertical().show_rows(ui, row_height, cache.rows.len(), |ui, row_range| { ... })`.
* [ ] Render only `cache.rows[row_range]`, invoking the single unified `draw_instance_context_menu(...)` only for visible rows.
* [ ] Keep `Shift+Click` range selection working cleanly using `cache.tree_order` (already precomputed in the cache).

### Phase 3: Budget `manifold_report` Generation (`parts_panel/mod.rs`)

**Problem:** `draw_parts_browser` currently loops over *all* `self.job.parts` and calls `self.manifold_report(pid)` synchronously on the UI thread in one frame, freezing the viewport after batch STL imports.

* [ ] Mirror `ensure_part_thumbnails` with an `ensure_manifold_reports(&mut self, ctx: &egui::Context)` helper that computes at most `1..=2` missing `manifold_report`s per frame (or offloads to a background worker thread) and calls `ctx.request_repaint()` + increments `manifold_revision` when new reports finish.

### Phase 4: Cache Selected Part Inspector Metrics (`parts_panel/inspector.rs`)

**Problem:** `draw_selected_part_section` currently recomputes `mesh_world_bounds`, `is_instance_above_floor`, `is_instance_in_no_build_zone`, and multi-selection total volume every frame while a part is selected.

* [ ] Store `CachedInspectorMetrics` in `PartsPanelState` keyed by `(job_revision, selection_revision)`:
  * `selected_count`, `total_vol_cm3`, `dims`, `min_z`, `max_z`, `vol_cm3`, `area_cm2`, `above_floor`, `in_nbz`.
* [ ] Recompute only when selection or `job_revision` changes.

## Verification & Mandatory Checks

* [ ] Verify `TreeAction::Duplicate` pushes exactly 1 undo entry (one `Ctrl+Z` cleanly reverts the duplication).
* [ ] Verify right-clicking a group member, a single-instance part, and an expanded multi-instance part all expose the exact same consistent context menu actions (including `"Cleaning Sheet (Selected)..."` and `"Assign to Group"`).
* [ ] Verify scrolling a 500-instance bed stays smooth at 60 FPS with zero per-frame `mesh_world_bounds` calls while idle.
* [ ] Run `cargo check --all-targets`, `cargo test`, and `cargo clippy --all-targets`.