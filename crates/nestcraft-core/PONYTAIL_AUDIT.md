# Ponytail Audit Notes (`apps/nestcraft` & `crates/nestcraft-core`)

Status: **All 40 ranked recommendations refactored** (`-2,670` net lines across `apps/nestcraft` and `crates/nestcraft-core`, `-1` direct dependency removed: `wgpu` from `apps/nestcraft/Cargo.toml`).

Verified with:
- `cargo clippy -p nestcraft-core -p nestcraft -- -D warnings` (clean)
- `cargo build -p nestcraft` (clean)
- `cargo test -p nestcraft-core -p nestcraft` (`72` app tests + `180` core tests passing; `1` pre-existing `nest3d` corridor test unchanged from baseline)

## Completed Cuts

| Rank | Status | Tag | Summary |
|---:|---|---|---|
| 1 | Done | `native:` | Replaced 7× duplicated 3D vector/matrix/Rodrigues/basis helpers across `measure.rs`, `sprue.rs`, `boolean.rs`, `label.rs`, `manifold.rs`, `cut.rs`, `stair.rs` with `rapier3d::glamx` and shared rigid-transform/basis helpers in `model.rs`. |
| 2 | Done | `shrink:` | Replaced duplicate `RayBvh` (`boolean.rs`) and brute-force ray-triangle loop (`cut.rs`) with `voxel::MeshBvh` (`raycast`, `query_aabb`, `ray_hit_count`, `point_inside_3ray`), also adopted by `label.rs` and `sprue.rs`. |
| 3 | Done | `shrink:` | Unified the 23-action instance context menu and 24-flag dispatch across `ui_viewport.rs`, `ui_parts_panel/tree.rs`, and `ui_parts_panel/mod.rs` into `InstanceContextAction` + `draw_shared_instance_context_menu` + `apply_instance_context_action`. |
| 4 | Done | `native:` | Replaced hand-rolled triangle/segment/ray narrow-phase primitives in `model.rs` with `rapier3d::parry` queries. |
| 5 | Done | `shrink:` | Extracted `segmented_enum` in `ui_modals/mod.rs` and replaced all 28 enum/toggle `segmented` match blocks across modals, build panel, and inspector. |
| 6 | Done | `shrink:` | Extracted `new_instanced_mesh`, `single_instance_mesh`, `ScenePalette`, `append_no_build_zone`, `draw_studio_bounds_and_triad`, `append_banded_faces`, and `combined_world_bounds` in `viewport.rs`, and replaced 4 inline projections with `project_world_to_screen`. |
| 7 | Done | `shrink:` | Extracted `draw_studio_hud` in `ui_viewport.rs` to unify the 4 isolated Studio HUD overlays (Error Inspection, Label, Sprue, Measure) with a single `studio_hud_rect`. |
| 8 | Done | `delete:` | Moved `#[cfg(test)]`-only synchronous I/O and fixture helpers from `app.rs` into `apps/nestcraft/src/tests/app.rs`. |
| 9 | Done | `yagni:` | Grouped 67 legacy flat modal/tool fields on `NestCraftApp` into 10 `#[derive(Default)]` dialog/panel state structs and added `any_blocking_modal_open()`. |
| 10 | Done | `shrink:` | Extracted `floating_tool_window`, `dense_segmented_row`, `global_side_picker`, and `copies_preset_row` in `ui_modals/mod.rs` for `boolean.rs`, `split.rs`, `labels.rs`, `sprue.rs`, and `measure.rs`. |
| 11 | Done | `shrink:` | Extracted `show_edge_panel`, `draw_toolbar_strip`, `draw_analysis_sidebar`, and `color_swatch` across `ui_bars.rs`, `ui_build_panel.rs`, `ui_parts_panel/mod.rs`, and `ui_modals/nest3d_profiler.rs`. |
| 12 | Done | `delete:` | Deleted dead `BitGrid3D::contact_score_at`, `byte_len`, `clear_all`, `tri_overlaps_voxel_box`, `HeightMap2D::rebuild_from_grid`, and unused `XyRotationStep::deg`/`base_tilt_count` and `ZRotationStep::deg` in `voxel.rs`. |
| 13 | Done | `shrink:` | Centralized isolated-studio lifecycle into `enter_isolated_studio` / `close_active_studio` with a single `studio_prev_camera` and `studio_hud_rect`, deleting redundant per-studio fields. |
| 14 | Done | `yagni:` | Derived `Serialize`/`Deserialize` on `MachineProfile`, `BedOrigin`, and `RotationConstraint` in `model.rs`; deleted mirror enums, write-only `NestcMeshMeta`, and unshuffled `.nmesh` branches in `io/nestc.rs`. |
| 15 | Done | `delete:` / `shrink:` | Deleted 7 dead/test-only `model.rs` methods, added `with_instance_bounds_mut`, and delegated `PartInstance::world_bounds` to `transform_aabb`. |
| 16 | Done | `shrink:` | Exposed `signed_area_2d`, `point_in_ring`, and `ear_clip_indices` from `text_mesh.rs` and reused them in `boolean.rs` and `cut.rs`. |
| 17 | Done | `shrink:` | Extracted `ordered_selected_ids`, `instance_label`, `snapshot_world_mesh`, `handle_camera_shortcuts`, and `rodrigues_3x3` in `app.rs` and reused them across `boolean.rs`, `split.rs`, `measure.rs`, and `app.rs`. |
| 18 | Done | `shrink:` | Exposed `manifold::weld_vertices` as `pub(crate)` and replaced duplicate spatial vertex welders in `boolean.rs` and `cut.rs`. |
| 19 | Done | `shrink:` | Shared `transform_linear_point`, `transform_world_point`, `linear_det3`, `fit_ortho_camera_with_aspect`, and `render_scene_png` between `cleaning_sheet.rs` and `report_views.rs`. |
| 20 | Done | `shrink:` | Shared `compute_effective_max_z` and `compute_part_half_clearance_xy_z` between `nest3d.rs` and `compact.rs`, and deleted `mesh_local_bounds` in favor of `mesh.bounds`. |
| 21 | Done | `delete:` | Deleted dead `preview_label_quad_world`, `LabelTemplate::varies_per_instance`, `mesh_boolean` alias, and single-caller `layout_text_2d`. |
| 22 | Done | `shrink:` | Merged `append_male_pin` and `append_female_socket` in `cut.rs` into `append_revolved_rings`. |
| 23 | Done | `shrink:` | Added `select_instances` and `for_each_selected_mut` on `NestCraftApp` and replaced manual selection updates and `len > 8` lookup branches across `app.rs`, `ui_viewport.rs`, `labels.rs`, and `sprue.rs`. |
| 24 | Done | `yagni:` / `shrink:` | Deleted `detect_collisions_with_progress`, simplified `detect_collisions` over `CollisionCache::sync`, and shared `active_in_machine_instances` in `collision.rs`. |
| 25 | Done | `shrink:` | Extracted `hash_no_build_zone`, `CachedInstanceRow::build`, `instance_label_text`, and `draw_manifold_buttons` in `ui_parts_panel`. |
| 26 | Done | `shrink:` | Extracted `#[inline(always)] fn visit_mask_words` for `BitGrid3D::overlaps_at`, `stamp_at`, and `unstamp_at` in `voxel.rs`. |
| 27 | Done | `shrink:` | Extracted `build_edge_counts` in `manifold.rs` for `analyze_mesh` and `collect_mesh_errors`. |
| 28 | Done | `shrink:` | Exposed `manifold::UnionFind` + `union_mesh_edges` and replaced hand-rolled Union-Find in `interlock.rs` and `collision.rs`. |
| 29 | Done | `delete:` | Deleted legacy 3-slot `machines.json` / `slot_0..2` migration code in `app.rs`. |
| 30 | Done | `shrink:` | Shared `escape_xml` (`report.rs`, `cleaning_sheet.rs`, `io/threemf.rs`), `csv_cell` (`report.rs`, `recovery.rs`), `fit_box` (`report_pdf.rs`), and deleted `ParametricShape::build_mesh` (`primitives.rs`). |
| 31 | Done | `delete:` | Deleted speculative unread thermal/slice config & always-`None` result fields in `nest3d.rs` and dead UI references. |
| 32 | Done | `shrink:` | Extracted `ray_pick_instance_tri` and `draw_lifted_crosshair` in `viewport.rs`. |
| 33 | Done | `shrink:` | Added `GlobalAxisSide::raycast_surface_point` in `label.rs` and reused it in `sprue.rs`. |
| 34 | Done | `delete:` | Moved test-only `read_threemf_into_job` to `tests/io/threemf.rs`, dropped ignored `bool` return in `ensure_model_cached`, and unified `parse_object_ref` in `io/threemf.rs`. |
| 35 | Done | `yagni:` | Deleted 7 trivial 1-line alias / single-caller wrappers in `app.rs` and updated all call sites. |
| 36 | Done | `shrink:` | Cached `SpruePreview` on `SprueUiState`, eliminating per-frame 3D sprue + text mesh regeneration in `draw_sprue_modal`. |
| 37 | Done | `shrink:` | Extracted `manifold::repair_if_needed` and reused it in `boolean.rs`, `cut.rs`, and `label.rs`. |
| 38 | Done | `shrink:` | Shared `SEVERITY_BANDS`, `severity_band`, `band_severity`, and `severity_rgba` between `stair.rs` and `measure.rs`. |
| 39 | Done | `delete:` | Removed unused `wgpu` dependency from `apps/nestcraft/Cargo.toml` and deleted dead fields (`group_name_edited`, `picked_instance_id`, hardcoded `font_weight`). |
| 40 | Done | `delete:` | Deleted dead `BarItem::label` in `nest3d_profiler.rs` and unused `q_verts` allocation in `cleaning_sheet.rs`. |
