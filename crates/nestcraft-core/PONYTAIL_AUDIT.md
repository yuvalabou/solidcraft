# Ponytail Audit Notes (`apps/nestcraft` & `crates/nestcraft-core`)

Pass 1: **All 40 ranked recommendations refactored** (`-2,670` net lines across `apps/nestcraft` and `crates/nestcraft-core`, `-1` direct dependency removed: `wgpu` from `apps/nestcraft/Cargo.toml`).

Pass 2: **28 of 45 ranked findings refactored** (`-1,053` net lines across 43 source files in `apps/nestcraft` and `crates/nestcraft-core`; `-0` deps, all 12 core + 15 app deps actively used).

Verified with:
- `cargo clippy -p nestcraft-core -p nestcraft -- -D warnings` (clean)
- `cargo build -p nestcraft` (clean)
- `cargo test -p nestcraft-core -p nestcraft` (`73` app tests + `192` core tests passing; `1` pre-existing `nest3d::tests::coarse_resolution_single_orientation_places_in_narrow_corridor_via_half_voxel_nudge` failure and `1` ignored unchanged from baseline)

## Pass 2 Findings (Refactored & Remaining)

| Rank | Status | Tag | Est. Net | Finding |
|---:|---|---|---:|---|
| 1 | Partial | `shrink:` | -140 | Added `dense_segmented_enum_row` in `apps/nestcraft/src/ui_modals/mod.rs` and adopted across `cleaning_sheet.rs`, `nest3d.rs`, `gravity_settle.rs`, and `nest2d.rs` (`transform.rs`, `nest3d_profiler.rs`, `overlays.rs` remain). |
| 2 | Done | `delete:` | -105 | Deleted dead `column_tops` and `HeightMap2D` from `crates/nestcraft-core/src/voxel.rs` and its unit test in `tests/voxel.rs`. |
| 3 | Pending | `shrink:` | -95 | Verbose `if ui.add(...).changed() { changed = true; }` (~28×), 31 repeated dim header labels, and duplicated `PowerLaw`/`Exponential` tail in `draw_qty_decay_editor` in `apps/nestcraft/src/ui_modals/quoting_db.rs`. |
| 4 | Pending | `shrink:` | -90 | Duplicate X-sweep-and-prune exact BVH+NBZ clearance gate between `nest_3d_with_callbacks` (`crates/nestcraft-core/src/nest3d.rs:2566-2685`) and `run_exact_clearance_rollback_pass` (`crates/nestcraft-core/src/compact.rs:480-653`). |
| 5 | Done | `native:` | -85 | Unified triangle normal/area/signed-volume helpers into `crates/nestcraft-core/src/model.rs` using `rapier3d::glamx` across `model.rs`, `io/stl.rs`, `manifold.rs`, `measure.rs`, `stair.rs`, and `slice.rs`. |
| 6 | Partial | `shrink:` | -85 | Extracted `draw_active_machine_quoting_grid` in `apps/nestcraft/src/ui_modals/mod.rs` shared by `report.rs` and `quoting_db.rs` (company/logo and bed metadata grids remain). |
| 7 | Done | `shrink:` | -85 | Replaced repetitive `DragValue` rows in `apps/nestcraft/src/ui_modals/library.rs` with local `mm_row` and `seg_row` closures. |
| 8 | Done | `delete:` | -79 | Deleted dead `pub fn overlaps_at_signed` from `crates/nestcraft-core/src/interlock.rs`. |
| 9 | Done | `native:` | -70 | Replaced hand-rolled cofactor `invert_transform` with `rapier3d::glamx::{DMat3, DVec3}` and `transform_aabb` with `crate::model::transform_aabb` in `crates/nestcraft-core/src/collision.rs`. |
| 10 | Pending | `shrink:` | -65 | Duplicate sparse `u64` voxel mask: `SparseWord` + `SparseBitMask` (`crates/nestcraft-core/src/nest3d.rs`) vs `SparsePartWords` (`crates/nestcraft-core/src/interlock.rs`). |
| 11 | Pending | `native:` | -65 | Hand-rolled 3×3 rotation matrices (`rotate_vec3`, `mat3_mul`, `rot_z_deg`, `rot_x_deg`, `rot_y_deg`, `rotation_from_transform`, `world_aabb_of_box`, `compose_inv_rigid_tf`) in `crates/nestcraft-core/src/voxel.rs`. |
| 12 | Partial | `shrink:` | -65 | Added in-place `toggle_row` in `apps/nestcraft/src/ui_modals/mod.rs` and adopted in `cleaning_sheet.rs`, `gravity_settle.rs`, `nest2d.rs`, and `nest3d.rs` (other modals remain). |
| 13 | Done | `shrink:` | -55 | Extracted `scope_segmented_row` in `apps/nestcraft/src/ui_modals/mod.rs` and replaced duplicated blocks in `gravity_settle.rs`, `nest2d.rs`, and `nest3d.rs`. |
| 14 | Done | `native:` | -50 | Added `linear_mat3` in `model.rs`, used `Mat3::from_euler(EulerRot::ZYX, ...)` & `Quat::from_rotation_arc` in `model.rs`, `Affine3A` for `mul_3x4` in `io/threemf.rs`, and `linear_mat3` in `measure.rs` & `stair.rs`. |
| 15 | Done | `delete:` | -45 | Deleted dead Stage 2 GA leftovers (`Nest3dOptimizerMode`, `optimizer_mode`, `stage2_iterations`, `Nest3dPhase::Refining`) from `nest3d.rs`, `tests/nest3d.rs`, and `apps/nestcraft/src/app.rs`. |
| 16 | Done | `shrink:` | -45 | Extracted `spawn_nest3d_task` in `apps/nestcraft/src/app.rs` unifying `start_nest3d` and `start_gravity_settle`. |
| 17 | Pending | `yagni:` | -45 | 16-variant `PostProcessEdit` command enum and `apply_post_process_to_selected` replay loop in `apps/nestcraft/src/ui_parts_panel/inspector.rs:334-645`. |
| 18 | Done | `native:` | -40 | Replaced hand-rolled `closest_points_segments` in `crates/nestcraft-core/src/measure.rs` with `rapier3d::parry::query::closest_points` on `Segment`. |
| 19 | Done | `shrink:` | -38 | Extracted `single_copies_batch_controls` in `apps/nestcraft/src/ui_modals/mod.rs` shared by `sinterbox.rs` and `labels.rs`. |
| 20 | Pending | `shrink:` | -35 | Duplicated `point_in_tri_2d` / `cross2d` / `dist_sq_2d` helpers across `manifold.rs`, `boolean.rs`, `text_mesh.rs`, and `cut.rs`. |
| 21 | Pending | `shrink:` | -35 | Duplicated top-down peeling fixed-point loop in `can_candidate_peel_with_cluster` and `verify_peeling_order` (`crates/nestcraft-core/src/interlock.rs`). |
| 22 | Pending | `shrink:` | -35 | Duplicated Z-slice / Y-scanline triangle rasterizer between `fill_scanline_mask` (`collision.rs`) and `voxelize_part_into` (`thermal.rs`). |
| 23 | Pending | `shrink:` | -35 | Duplicated `per_part` instancing loop in `build_gpu_scene_with_exclude` and `build_moving_scene` (`apps/nestcraft/src/viewport.rs`). |
| 24 | Partial | `shrink:` | -35 | Unified PDF/HTML/CSV `rfd::FileDialog` + write + open blocks in `apps/nestcraft/src/ui_modals/report.rs` (`failed_print.rs` remains). |
| 25 | Done | `shrink:` | -35 | Extracted `optional_drag_row` in `apps/nestcraft/src/ui_modals/mod.rs` shared by `gravity_settle.rs` and `nest3d.rs`. |
| 26 | Pending | `yagni:` | -32 | Test-only `SlsMaterial` forwarding wrappers `allocate_part_base_unit_costs` and `compute_pentaho_pricing` in `crates/nestcraft-core/src/report.rs`. |
| 27 | Pending | `shrink:` | -30 | Duplicate edge-classification (`analyze_mesh` vs `collect_mesh_errors`) and `edge_counts` + `UnionFind` rebuild (`fix_shell_orientation`) in `crates/nestcraft-core/src/manifold.rs`. |
| 28 | Done | `shrink:` | -30 | Extracted `load_leaf_tris` helper in `crates/nestcraft-core/src/voxel.rs` replacing 4 identical `tb_cache` loops in `MeshBvh`. |
| 29 | Done | `shrink:` | -30 | Replaced 4 copy-pasted view image decode + PDF placement blocks in `BuildReport::to_pdf` (`crates/nestcraft-core/src/report_pdf.rs`) with a loop. |
| 30 | Done | `shrink:` | -30 | Removed redundant `if len > 1 { par_iter() } else { first() }` branches in `gravity_settle_with_orientation_freedom` (`crates/nestcraft-core/src/compact.rs`). |
| 31 | Done | `shrink:` | -30 | Factored XY/XZ/YZ checkerboard slice loops in `eliminate_coarse_pinches` (`crates/nestcraft-core/src/sinterbox.rs`) into an axis-parameterized pass. |
| 32 | Done | `shrink:` | -30 | Extracted `ray_pick_mesh` in `apps/nestcraft/src/viewport.rs` shared by `ray_pick_instance_tri`, `pick_firewall_candidate`, and `pick_no_build_zone`. |
| 33 | Done | `shrink:` | -30 | Extracted `reset_scale_inputs` and `close_scale` closures in `apps/nestcraft/src/ui_modals/transform.rs`. |
| 34 | Done | `shrink:` | -28 | Extracted `draw_viewport_pill` in `apps/nestcraft/src/ui_viewport.rs` for rotation, live measure, snap tag, and measurement callout pills. |
| 35 | Pending | `shrink:` | -28 | Duplicated `combined_world_bounds` loop in `apps/nestcraft/src/ui_modals/split.rs` and `measure.rs`. |
| 36 | Done | `shrink:` | -26 | Extracted `rotate_instance_around_center` and collapsed `add_or_reuse_part` to a single pass in `crates/nestcraft-core/src/model.rs`. |
| 37 | Done | `delete:` | -25 | Deleted dead `CutAxis::label` (`cut.rs`); kept `CutPlane::flipped` (`split.rs:234`) and `SnapKind::label` (`ui_viewport.rs:861`) which are actively called. |
| 38 | Pending | `yagni:` | -25 | Trivial 1-line forwarding wrappers/constants (`STAIR_BANDS`/`stair_rgba`, `THICKNESS_BANDS`/`band_severity`/`thickness_rgba`, `write_nestc`, `SliceDistribution::compute`, `duplicate_instance`/`is_instance_in_no_build_zone`). |
| 39 | Done | `shrink:` | -25 | Extracted `save_to_library` in `apps/nestcraft/src/library.rs` shared by `save_current_parametric_to_library`, `import_stl_to_library`, and `save_selected_part_to_library`. |
| 40 | Pending | `shrink:` | -25 | 4× duplicated XYZ `DragValue` rows in `apps/nestcraft/src/ui_build_panel.rs` and `ui_parts_panel/inspector.rs`. |
| 41 | Done | `shrink:` | -25 | Extracted `instance_bar` closure across `Top25Slowest` and `AllNestingOrder` in `apps/nestcraft/src/ui_modals/nest3d_profiler.rs`. |
| 42 | Done | `yagni:` | -24 | Deleted mirror enum `BedOriginCfg` + `From` impls in `apps/nestcraft/src/app.rs` and used `nestcraft_core::model::BedOrigin` directly. |
| 43 | Done | `delete:` | -24 | Deleted permanently disabled `(coming soon)` placeholder buttons (`Shell`, `Offset`, `Up / Downskin`, `Shadow Area`) in `apps/nestcraft/src/ui_bars.rs`. |
| 44 | Done | `delete:` | -20 | Deleted write-only struct fields (`FeatureEdge::is_boundary`/`dihedral_deg`, `FeatureEdgeIndex::crease_angle_deg` in `measure.rs`; `SprueMetrics::anchor_point`/`anchor_dir`, `SprueCreateResult::sprue_part_id` in `sprue.rs`). |
| 45 | Partial | `shrink:` / `yagni:` / `stdlib:` | -175 | Completed: `io/nestc.rs` `split4`, `viewport.rs` `transform_local_aabb` -> `model::transform_aabb`, `app.rs` `toggle_selected_flag`, `ui_bars.rs` `selected_parts_bounds` & `fit_and_status`, `firewall.rs` `expand_cell_range` & `inv_rigid_point`, `sinterbox.rs` `short_min_mm` & `if p.text_along_u`, `boolean.rs` `model::aabbs_overlap`, `cut.rs` `rem_euclid(TAU)`, `label.rs` `trim_start_matches('0')`, `ui_modals/mod.rs` `centered_modal_window` -> `centered_progress_window`, `firewall.rs::voxel_size_mm`, `measure.rs::warn_multiplier`. Remaining: `boolean.rs` `par_iter`, `label.rs` `TextMeshOptions`, `interlock.rs` `can_part_escape_tray_with_bounds`, `viewport.rs` `IdLookup` & `INSPECT_DEFAULT_TRANSFORM`, `sprue.rs::append_oriented_box`, `sinterbox.rs::append_extruded_label`, `report.rs::is_bounds_inside_machine`, `nest3d.rs::aabb_of_rotated_mesh`, `library::mesh_dims_mm`. |

## Completed Cuts (Previous Pass)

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
