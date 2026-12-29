use crate::app::*;
use crate::viewport;
use std::collections::HashSet;
use std::path::Path;
use std::sync::Arc;

use nestcraft_core::io::{nestc, stl, threemf};
use nestcraft_core::manifold::{self};
use nestcraft_core::model::{
    IDENTITY_TRANSFORM, NoBuildZone, TriMesh,
};
use solidcraft_viewport::StandardView;

impl NestCraftApp {
    fn new() -> Self {
        Self::new_with_capturer(None)
    }

    fn add_sample_part(&mut self) {
        self.sample_counter += 1;
        let idx = self.sample_counter;
        if let Ok(mesh) = create_sample_bracket_mesh(idx) {
            self.push_undo();
            let name = format!("Sample Bracket #{idx}");
            let pid = self.job.add_part(name.clone(), Arc::new(mesh));
            if let Ok(iid) = self.job.add_instance_on_floor_next(pid) {
                self.select_instance(Some(iid));
                self.status = format!("Added {name}");
            }
        }
    }

    fn save_bed_file(&mut self, path: &Path) {
        let saved_config = SavedBedConfig::from_job(&self.job);
        match nestc::write_nestc(&self.job) {
            Ok(bytes) => {
                if let Err(e) = std::fs::write(path, bytes) {
                    self.status = format!("Save bed failed: {e}");
                } else {
                    self.current_bed_path = Some(path.to_path_buf());
                    self.last_saved_config = Some(saved_config);
                    self.status = format!("Saved bed to {}", path.display());
                }
            }
            Err(e) => {
                self.status = format!("Save bed error: {e}");
            }
        }
    }

    fn open_bed_file(&mut self, path: &Path) {
        let bytes = match std::fs::read(path) {
            Ok(b) => b,
            Err(e) => {
                self.status = format!("Open bed failed: {e}");
                return;
            }
        };
        match nestc::read_nestc(&bytes) {
            Ok(job) => {
                let display = path.display().to_string();
                self.apply_loaded_bed(job, &display, Some(path.to_path_buf()));
            }
            Err(e) => {
                self.status = format!("Open bed error: {e}");
            }
        }
    }

    fn import_single_file(&mut self, path: &Path) -> Result<(usize, String), String> {
        let bytes = std::fs::read(path).map_err(|_| format!("Failed to read {}", path.display()))?;
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .map(str::to_ascii_lowercase)
            .unwrap_or_default();

        if ext == "nestc" {
            self.open_bed_file(path);
            Ok((self.job.instances.len(), format!("Opened bed {}", path.display())))
        } else if ext == "3mf" || crate::step_import::is_cad_ext(&ext) {
            let items = if crate::step_import::is_cad_ext(&ext) {
                let file_name = path
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or("part.step");
                let label = if crate::step_import::is_xt_ext(&ext) { "Parasolid XT" } else { "STEP" };
                crate::step_import::read_cad(&bytes, file_name, &ext)
                    .map_err(|e| format!("{label} import error: {e}"))?
            } else {
                threemf::read_threemf(&bytes).map_err(|e| format!("3MF import error: {e}"))?
            };
            let count = items.len();
            for item in items {
                let (pid, _) = self.job.add_or_reuse_part(item.name, item.mesh);
                if let Ok(iid) = self.job.add_instance(pid, item.transform) {
                    if let Some(min_z) = self.job.instance_min_z(iid)
                        && min_z < -1e-4
                    {
                        self.below_zero_import_dialog.push((iid, min_z));
                    }
                    self.select_instance(Some(iid));
                }
            }
            Ok((count, format!("Imported {count} build item(s) from {}", path.display())))
        } else if ext == "stl" {
            let mesh = stl::parse_stl(&bytes).map_err(|e| format!("STL import error: {e}"))?;
            let name = path
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("part")
                .to_owned();
            let (pid, _) = self.job.add_or_reuse_part(name.clone(), Arc::new(mesh));
            if let Ok(iid) = self.job.add_instance(pid, IDENTITY_TRANSFORM) {
                if let Some(min_z) = self.job.instance_min_z(iid)
                    && min_z < -1e-4
                {
                    self.below_zero_import_dialog.push((iid, min_z));
                }
                self.select_instance(Some(iid));
            }
            Ok((1, format!("Imported '{name}'")))
        } else {
            Err(format!("Unsupported file '{}' (expected .stl, .3mf, .step, or .stp)", path.display()))
        }
    }

    fn import_files<P: AsRef<Path>>(&mut self, paths: &[P]) {
        if paths.is_empty() {
            return;
        }
        if paths.len() == 1 {
            match self.import_single_file(paths[0].as_ref()) {
                Ok((count, msg)) => {
                    self.status = msg;
                    if count > 0 {
                        self.mark_dirty();
                    }
                }
                Err(err) => self.status = err,
            }
            return;
        }

        let mut imported_files = 0usize;
        let mut imported_items = 0usize;
        let mut errors = Vec::new();

        for path in paths {
            match self.import_single_file(path.as_ref()) {
                Ok((count, _)) => {
                    imported_files += 1;
                    imported_items += count;
                }
                Err(err) => errors.push(err),
            }
        }

        if imported_items > 0 {
            self.mark_dirty();
        }
        self.status = if errors.is_empty() {
            format!("Imported {imported_items} item(s) from {imported_files} file(s)")
        } else if imported_files > 0 {
            format!(
                "Imported {imported_items} item(s) from {imported_files} file(s); {} failed ({})",
                errors.len(),
                errors[0]
            )
        } else {
            format!("Import failed for {} file(s): {}", errors.len(), errors[0])
        };
    }
}

fn create_sample_bracket_mesh(variant: u32) -> nestcraft_core::Result<TriMesh> {
    let scale = 1.0 + 0.15 * f32::from((variant % 3) as u8);
    let (w, d, h) = (30.0 * scale, 20.0 * scale, 25.0 * scale);
    let positions = vec![
        [0.0, 0.0, 0.0],
        [w, 0.0, 0.0],
        [w, d, 0.0],
        [0.0, d, 0.0],
        [0.0, 0.0, h],
        [w, 0.0, h],
        [w, d, h],
        [0.0, d, h],
    ];
    let indices = vec![
        [0, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [1, 2, 6],
        [1, 6, 5],
        [2, 3, 7],
        [2, 7, 6],
        [3, 0, 4],
        [3, 4, 7],
    ];
    TriMesh::from_indexed(positions, indices)
}

    

    #[test]
    fn export_part_menu_label_pluralizes_for_multi_selection() {
        assert_eq!(export_part_menu_label(0), "Export Part...");
        assert_eq!(export_part_menu_label(1), "Export Part...");
        assert_eq!(export_part_menu_label(2), "Export Parts...");
    }

    #[test]
    fn view_zoom_helpers_frame_parts_platform_and_screen_rect() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let iid = app.selected.expect("selected");
        app.job.instances[0].set_translation([10.0, 10.0, 0.0]);

        app.zoom_to_selected();
        let selected_dist = app.camera.distance;

        app.zoom_to_platform();
        let platform_dist = app.camera.distance;
        assert!(platform_dist > selected_dist);

        app.zoom_to_all_parts();
        assert!((app.camera.distance - selected_dist).abs() < 1e-4);

        app.zoom_to_all();
        assert!(app.camera.distance >= platform_dist - 1e-4);

        let viewport = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(800.0, 600.0));
        let half_rect = egui::Rect::from_center_size(viewport.center(), egui::vec2(400.0, 300.0));
        let before_dist = app.camera.distance;
        app.zoom_to_screen_rect(viewport, half_rect);
        assert!((app.camera.distance - before_dist * 0.5).abs() < 1e-4);
        let _ = iid;
    }

    #[test]
    fn app_initializes_and_syncs_scene() {
        let mut app = NestCraftApp::new();
        app.sync_scene_if_dirty();
        assert!(!app.scene_dirty);
        assert!(app.scene_slot.lock().is_ok_and(|g| g.is_some()));
    }

    #[test]
    fn dragging_instance_uses_moving_layer_without_dirtying_scene() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let iid = app.selected.expect("selected");
        let start = app.job.instances[0].translation();
        app.sync_scene_if_dirty();
        let key_before = app.scene_key;

        app.drag_state = Some(DragState {
            anchor_id: iid,
            instances: vec![(iid, start)],
            start_hit: start,
            plane_z: start[2],
            min_allowed_dz: f32::NEG_INFINITY,
        });
        app.start_moving_layer(viewport::DragExclude::Instances(vec![iid]));
        app.sync_scene_if_dirty();
        assert!(!app.scene_dirty);
        assert_ne!(app.scene_key, key_before);
        let key_during_drag = app.scene_key;

        // Simulated drag frame: update translation without marking scene dirty.
        app.job.instances[0].set_translation([start[0] + 15.0, start[1] - 5.0, start[2] + 3.0]);
        assert!(!app.scene_dirty);
        app.sync_scene_if_dirty();
        assert_eq!(app.scene_key, key_during_drag);

        let mv = app.current_moving_layer().expect("moving layer active");
        assert_eq!(mv.key, app.moving_key);
        assert!((mv.transform[3][0] - 15.0).abs() < 1e-4);
        assert!((mv.transform[3][1] + 5.0).abs() < 1e-4);
        assert!((mv.transform[3][2] - 3.0).abs() < 1e-4);
    }

    #[test]
    fn sample_part_and_90_deg_rotation_update_scene() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        assert_eq!(app.job.instances.len(), 1);
        let iid = app.selected.expect("selected");
        app.rotate_selected_90(0);
        app.sync_scene_if_dirty();
        assert!(!app.scene_dirty);
        assert!(app.job.drop_instance_to_floor(iid));
        assert!(app.job.is_instance_in_bounds(iid));
    }

    #[test]
    fn shortcut_helpers_nudge_duplicate_hide_lock_and_delete() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        assert!(app.selected.is_some());
        let before = app.job.instances[0].translation();
        app.nudge_selected([5.0, -3.0, 2.0]);
        let after = app.job.instances[0].translation();
        assert!((after[0] - (before[0] + 5.0)).abs() < 1e-4);
        assert!((after[1] - (before[1] - 3.0)).abs() < 1e-4);
        assert!((after[2] - (before[2] + 2.0)).abs() < 1e-4);

        app.toggle_selected_hidden();
        assert!(app.job.instances[0].hidden);
        app.toggle_selected_transparent();
        assert!(app.job.instances[0].transparent);
        app.toggle_selected_transparent();
        assert!(!app.job.instances[0].transparent);
        app.set_selected_color(Some([0x22, 0xAA, 0xFF]));
        assert_eq!(app.job.instances[0].color, Some([0x22, 0xAA, 0xFF]));
        app.set_selected_color(None);
        assert_eq!(app.job.instances[0].color, None);
        app.toggle_selected_locked();
        assert!(app.job.instances[0].locked);

        app.dup.axes = [true, false, false];
        app.dup.counts = [3, 1, 1];
        app.dup.exact_total = false;
        app.duplicate_selected();
        assert_eq!(app.job.instances.len(), 3);
        app.delete_selected();
        assert_eq!(app.job.instances.len(), 2);
    }

    #[test]
    fn duplicate_selected_duplicates_all_parts_in_multi_selection_with_single_undo() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.add_sample_part();
        let id0 = app.job.instances[0].id;
        let id1 = app.job.instances[1].id;
        app.job.instances[1].set_translation([40.0, 0.0, 0.0]);

        app.select_instance(Some(id0));
        app.toggle_select_instance(id1);
        assert_eq!(app.selected_set.len(), 2);

        app.open_duplicate_dialog();
        assert!(app.dup.open);
        app.dup.axes = [true, false, false];
        app.dup.counts = [2, 1, 1];
        app.dup.exact_total = false;
        app.duplicate_selected();

        assert_eq!(app.job.instances.len(), 4);
        assert_eq!(app.selected_set.len(), 2);
        assert!(!app.selected_set.contains(&id0));
        assert!(!app.selected_set.contains(&id1));

        assert!(app.undo());
        assert_eq!(app.job.instances.len(), 2);
    }

    #[test]
    fn put_aside_selected_moves_unlocked_parts_outside_bed_with_single_undo() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.add_sample_part();
        app.add_sample_part();
        let id0 = app.job.instances[0].id;
        let id1 = app.job.instances[1].id;
        let id2 = app.job.instances[2].id;
        app.job.instances[0].set_translation([10.0, 10.0, 0.0]);
        app.job.instances[1].set_translation([40.0, 10.0, 0.0]);
        app.job.instances[2].set_translation([70.0, 10.0, 0.0]);
        app.job.instances[2].locked = true;

        let orig0 = app.job.instances[0].translation();
        let orig1 = app.job.instances[1].translation();
        let orig2 = app.job.instances[2].translation();
        let ([_, _], [bx1, _]) = app.job.bed_xy_bounds();

        app.select_instance(Some(id0));
        app.toggle_select_instance(id1);
        app.toggle_select_instance(id2);
        app.put_aside_selected();

        let wb = |id: nestcraft_core::model::InstanceId| {
            let inst = app.job.instances.iter().find(|i| i.id == id).expect("inst");
            let proto = app.job.part(inst.part_id).expect("proto");
            inst.mesh_world_bounds(&proto.mesh)
        };
        let wb0 = wb(id0);
        let wb1 = wb(id1);
        assert!(wb0[0][0] > bx1, "part 0 must be outside bed (+X): {wb0:?}");
        assert!(wb1[0][0] > bx1, "part 1 must be outside bed (+X): {wb1:?}");
        assert!(
            wb1[0][1] >= wb0[1][1] || wb1[0][0] >= wb0[1][0],
            "put-aside parts must not overlap: {wb0:?} vs {wb1:?}"
        );
        // Locked part stays put.
        assert_eq!(app.job.instances[2].translation(), orig2);

        // Single undo restores both moved parts.
        assert!(app.undo());
        assert_eq!(app.job.instances[0].translation(), orig0);
        assert_eq!(app.job.instances[1].translation(), orig1);
    }

    #[test]
    fn import_files_loads_multiple_stls_and_reports_partial_failures() {
        let dir = std::env::temp_dir().join(format!("nestcraft_multi_import_{}", std::process::id()));
        let _ = std::fs::create_dir_all(&dir);
        let ascii_stl = b"solid tri\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 10 0 0\nvertex 0 10 0\nendloop\nendfacet\nendsolid tri\n";
        let stl_a = dir.join("part_a.stl");
        let stl_b = dir.join("part_b.STL");
        let bad = dir.join("notes.txt");
        assert!(std::fs::write(&stl_a, ascii_stl).is_ok());
        assert!(std::fs::write(&stl_b, ascii_stl).is_ok());
        assert!(std::fs::write(&bad, b"not a mesh").is_ok());

        let mut app = NestCraftApp::new();
        app.scene_dirty = false;
        app.import_files(&[&stl_a, &stl_b]);
        assert_eq!(app.job.instances.len(), 2);
        assert!(app.scene_dirty);
        assert!(app.status.contains("Imported 2 item(s) from 2 file(s)"), "status: {}", app.status);

        app.import_files(&[&stl_a, &bad]);
        assert_eq!(app.job.instances.len(), 3);
        assert!(app.status.contains("1 failed"), "status: {}", app.status);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn view_cycle_and_hint_track_camera_orientation() {
        let mut app = NestCraftApp::new();
        assert_eq!(app.current_standard_view(), Some(StandardView::Iso));

        app.cycle_standard_view();
        assert_eq!(app.current_standard_view(), Some(StandardView::Top));
        app.cycle_standard_view();
        assert_eq!(app.current_standard_view(), Some(StandardView::Bottom));

        app.camera.orbit_unlimited_through_roll(40.0, 25.0);
        assert_eq!(app.current_standard_view(), None);

        app.cycle_standard_view();
        assert_eq!(app.current_standard_view(), Some(StandardView::Iso));
    }

    #[test]
    fn side_views_map_arrows_to_z_and_screen_horizontal() {
        let mut app = NestCraftApp::new();
        assert_eq!(app.arrow_nudge_axes(), ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]));

        app.set_standard_view(StandardView::Front);
        assert_eq!(app.arrow_nudge_axes(), ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]));

        app.set_standard_view(StandardView::Back);
        assert_eq!(app.arrow_nudge_axes(), ([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]));

        app.set_standard_view(StandardView::Right);
        assert_eq!(app.arrow_nudge_axes(), ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0]));

        app.set_standard_view(StandardView::Left);
        assert_eq!(app.arrow_nudge_axes(), ([0.0, -1.0, 0.0], [0.0, 0.0, 1.0]));

        app.set_standard_view(StandardView::Top);
        assert_eq!(app.arrow_nudge_axes(), ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]));
    }

    #[test]
    fn compact_distribution_recalculates_grid_across_enabled_axes() {
        assert_eq!(distribute_compact_grid(6, [true, true, false]), [3, 2, 1]);
        assert_eq!(distribute_compact_grid(12, [true, true, true]), [3, 2, 2]);
        assert_eq!(distribute_compact_grid(5, [false, true, false]), [1, 5, 1]);
    }

    #[test]
    fn ctrl_click_and_shift_click_multi_select_in_tree() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let i1 = app.selected.expect("i1");
        app.add_sample_part();
        let i2 = app.selected.expect("i2");
        app.add_sample_part();
        let i3 = app.selected.expect("i3");
        app.add_sample_part();
        let i4 = app.selected.expect("i4");

        let order = vec![i1, i2, i3, i4];
        app.select_instance(Some(i1));
        assert_eq!(app.selected_set.len(), 1);

        // Shift+Click i3 selects range i1..=i3.
        app.select_tree_range(&order, i3);
        assert_eq!(app.selected_set, HashSet::from([i1, i2, i3]));

        // Ctrl+Click toggles i2 off and i4 on.
        app.toggle_select_instance(i2);
        assert_eq!(app.selected_set, HashSet::from([i1, i3]));
        app.toggle_select_instance(i4);
        assert_eq!(app.selected_set, HashSet::from([i1, i3, i4]));

        // Delete removes all selected instances.
        app.delete_selected();
        assert_eq!(app.job.instances.len(), 1);
        assert_eq!(app.job.instances[0].id, i2);
    }

    #[test]
    fn no_build_zone_config_and_stl_roundtrip_in_dir() {
        let dir = std::env::temp_dir().join(format!("nestcraft_nbz_test_{}", std::process::id()));
        let _ = std::fs::create_dir_all(&dir);
        let ascii_stl = b"solid nbz\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 10 0 0\nvertex 0 10 0\nendloop\nendfacet\nendsolid nbz\n";
        assert!(std::fs::write(dir.join("zone.stl"), ascii_stl).is_ok());

        let mesh = Arc::new(stl::parse_stl(ascii_stl).expect("valid stl"));
        let mut zone = NoBuildZone::new("Recoater Keep-Out", mesh);
        zone.position = [15.0, 20.0, 5.0];
        zone.rotation_deg = [0.0, 0.0, 90.0];
        zone.clearance_mm = 3.5;
        zone.enabled = true;
        zone.visible = false;

        assert!(save_no_build_zone_config_to_dir(&dir, &zone).is_ok());
        let loaded = load_no_build_zone_from_dir(&dir).expect("loaded zone");
        assert_eq!(loaded.name, "Recoater Keep-Out");
        assert_eq!(loaded.position, [15.0, 20.0, 5.0]);
        assert_eq!(loaded.rotation_deg, [0.0, 0.0, 90.0]);
        assert!((loaded.clearance_mm - 3.5).abs() < 1e-4);
        assert!(loaded.enabled);
        assert!(!loaded.visible);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn machines_config_roundtrip_and_min_z_floor_work() {
        let dir = std::env::temp_dir().join(format!("nestcraft_machines_test_{}", std::process::id()));
        let _ = std::fs::create_dir_all(&dir);
        let mut presets = default_machine_presets();
        presets[0].size_mm = [165.0, 215.0, 325.0];
        presets[0].wall_margin_mm = 7.5;
        presets[0].min_z_mm = 2.0;
        presets[0].clearance_mm = 3.0;
        assert!(save_machine_presets_to_dir(&dir, &presets).is_ok());
        let loaded = load_machine_presets_from_dir(&dir).expect("loaded presets");
        assert_eq!(loaded, presets);

        // Legacy machines.json (without `version`) migrates Formiga slots to 195x240x300.
        let legacy_json = serde_json::json!([
            {
                "name": "EOS Formiga P110",
                "size_mm": [200.0, 290.0, 330.0],
                "wall_margin_mm": 5.0,
                "min_z_mm": 0.0,
                "clearance_mm": 2.5,
                "bed_origin": "FrontLeft",
                "material_id": "pa2200"
            },
            {
                "name": "EOS Formiga P110 Velocis",
                "size_mm": [180.0, 220.0, 310.0],
                "wall_margin_mm": 5.0,
                "min_z_mm": 0.0,
                "clearance_mm": 2.5,
                "bed_origin": "FrontLeft",
                "material_id": "pa2200"
            },
            {
                "name": "EOS Formiga P100",
                "size_mm": [200.0, 250.0, 330.0],
                "wall_margin_mm": 5.0,
                "min_z_mm": 0.0,
                "clearance_mm": 2.5,
                "bed_origin": "FrontLeft",
                "material_id": "pa3200gb"
            },
            {
                "name": "Farsoon HT403P",
                "size_mm": [400.0, 400.0, 450.0],
                "wall_margin_mm": 5.0,
                "min_z_mm": 0.0,
                "clearance_mm": 2.5,
                "bed_origin": "Center",
                "material_id": "pa2200"
            },
            {
                "name": "Farsoon SS403P",
                "size_mm": [400.0, 400.0, 450.0],
                "wall_margin_mm": 5.0,
                "min_z_mm": 0.0,
                "clearance_mm": 2.5,
                "bed_origin": "Center",
                "material_id": "fs3300"
            },
            {
                "name": "Custom SLS",
                "size_mm": [250.0, 250.0, 300.0],
                "wall_margin_mm": 5.0,
                "min_z_mm": 0.0,
                "clearance_mm": 2.5,
                "bed_origin": "FrontLeft",
                "material_id": "pa2200"
            }
        ]);
        std::fs::write(
            dir.join("machines.json"),
            serde_json::to_string_pretty(&legacy_json).expect("legacy json"),
        )
        .expect("write legacy machines.json");
        let migrated = load_machine_presets_from_dir(&dir).expect("migrated presets");
        for slot in [0, 1, 2] {
            assert_eq!(migrated[slot].size_mm, [195.0, 240.0, 300.0]);
            assert_eq!(migrated[slot].wall_margin_mm, 10.0);
            assert_eq!(migrated[slot].version, CURRENT_MACHINE_PRESET_VERSION);
        }
        assert_eq!(migrated[3].size_mm, [400.0, 400.0, 450.0]);
        assert_eq!(migrated[3].wall_margin_mm, 19.0);
        assert_eq!(migrated[4].wall_margin_mm, 19.0);
        assert_eq!(migrated[5].wall_margin_mm, 5.0);
        assert_eq!(migrated[0].ip_address.as_deref(), Some("192.115.0.101"));
        assert_eq!(migrated[1].ip_address.as_deref(), Some("192.115.0.105"));
        assert_eq!(migrated[2].ip_address.as_deref(), Some("192.115.0.100"));
        assert_eq!(migrated[3].ip_address.as_deref(), Some("192.115.0.180"));
        assert_eq!(migrated[4].ip_address.as_deref(), Some("192.115.0.169"));
        assert_eq!(migrated[5].ip_address, None);
        let _ = std::fs::remove_dir_all(&dir);

        let mut app = NestCraftApp::new();
        app.job.min_z_mm = 5.0;
        app.add_sample_part();
        let iid = app.selected.expect("selected");
        assert!(app.job.is_instance_above_floor(iid));
        app.nudge_selected([0.0, 0.0, -10.0]);
        assert!(app.job.is_instance_above_floor(iid));
        let wb = app.job.instances[0].world_bounds(app.job.part(app.job.instances[0].part_id).expect("part").mesh.bounds);
        assert!((wb[0][2] - 5.0).abs() < 1e-3);
    }

    #[test]
    fn machine_ping_validation_reply_parsing_and_preset_ip_preservation() {
        use crate::machine_status::{PingState, parse_ping_reply, tooltip_text, validate_ip};

        assert!(validate_ip("192.115.0.101").is_some());
        assert!(validate_ip("  192.115.0.105  ").is_some());
        assert!(validate_ip("::1").is_some());
        assert!(validate_ip("").is_none());
        assert!(validate_ip("-t").is_none());
        assert!(validate_ip("192.115.0.999").is_none());
        assert!(validate_ip("machine.local").is_none());

        // Windows normal echo reply.
        let win_ok = "Pinging 192.115.0.101 with 32 bytes of data:\r\nReply from 192.115.0.101: bytes=32 time=2ms TTL=64\r\n";
        assert_eq!(parse_ping_reply(true, win_ok), Some(Some(2)));

        // Windows sub-millisecond LAN reply.
        let win_fast = "Reply from 192.115.0.100: bytes=32 time<1ms TTL=128";
        assert_eq!(parse_ping_reply(true, win_fast), Some(Some(0)));

        // Windows IPv6 echo reply omits TTL=.
        let win_v6 = "Pinging fe80::1%12 with 32 bytes of data:\r\nReply from fe80::1%12: time<1ms\r\n";
        assert_eq!(parse_ping_reply(true, win_v6), Some(Some(0)));
        let win_v6_ms = "Pinging 2001:db8::1 with 32 bytes of data:\r\nReply from 2001:db8::1: time=3ms\r\n";
        assert_eq!(parse_ping_reply(true, win_v6_ms), Some(Some(3)));

        // Windows Destination host unreachable can exit with status 0; must be treated as offline.
        let win_unreach = "Reply from 192.115.0.5: Destination host unreachable.";
        assert_eq!(parse_ping_reply(true, win_unreach), None);

        // Timeout or non-zero exit.
        assert_eq!(parse_ping_reply(false, "Request timed out."), None);
        assert_eq!(parse_ping_reply(false, win_ok), None);

        // Unix ping output.
        let unix_ok = "64 bytes from 192.115.0.105: icmp_seq=1 ttl=64 time=1.42 ms";
        assert_eq!(parse_ping_reply(true, unix_ok), Some(Some(1)));

        // Localized output without English `time=` still detects TTL=.
        let localized = "Antwort von 192.115.0.101: Bytes=32 Zeit=3ms TTL=64";
        assert_eq!(parse_ping_reply(true, localized), Some(None));

        // Tooltip formatting.
        assert!(tooltip_text("EOS Formiga P110", Some("192.115.0.101"), &PingState::Online { rtt_ms: Some(0) }).contains("<1 ms"));
        assert!(tooltip_text("EOS Formiga P110", Some("192.115.0.101"), &PingState::Online { rtt_ms: Some(4) }).contains("4 ms"));
        assert!(tooltip_text("Farsoon HT403P", Some("192.115.0.180"), &PingState::Offline).contains("Offline"));
        assert!(tooltip_text("Custom SLS", None, &PingState::Unconfigured).contains("No IP configured"));

        // Saving v5 presets with an explicitly cleared IP must not be overwritten on reload.
        let dir = std::env::temp_dir().join(format!("nestcraft_ip_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let mut presets = default_machine_presets();
        presets[0].ip_address = None;
        presets[5].ip_address = Some("192.115.0.222".to_owned());
        assert!(save_machine_presets_to_dir(&dir, &presets).is_ok());
        let reloaded = load_machine_presets_from_dir(&dir).expect("reloaded presets");
        assert_eq!(reloaded[0].ip_address, None);
        assert_eq!(reloaded[5].ip_address.as_deref(), Some("192.115.0.222"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn z_warning_threshold_renders_red_hatched_shadow_when_exceeded() {
        let presets = default_machine_presets();
        assert_eq!(presets[0].z_warning_threshold_mm, None);
        assert_eq!(presets[3].z_warning_threshold_mm, Some(520.0));
        assert_eq!(presets[4].z_warning_threshold_mm, Some(520.0));

        let mut app = NestCraftApp::new();
        app.apply_machine_slot(3);
        app.job.machine = nestcraft_core::model::MachineProfile::custom("Farsoon Tall", [400.0, 400.0, 600.0]);
        let tokens = solidcraft_theme::Tokens::dark();
        let selected = HashSet::new();

        // Disabled by default until toggled on demand.
        assert!(!app.show_z_warning_zone);
        let scene_default = crate::viewport::build_gpu_scene(&app.job, &selected, &tokens, &mut app.scene_cache);
        assert!(!scene_default.instanced.iter().any(|m| m.key == 0x5a57_4152_4e01));

        // Toggling on with build height 600 > 520 threshold emits the Z-warning shadow + hatching.
        app.toggle_z_warning_zone();
        assert!(app.show_z_warning_zone);
        let scene_warn = crate::viewport::build_gpu_scene(&app.job, &selected, &tokens, &mut app.scene_cache);
        assert!(scene_warn.instanced.iter().any(|m| m.key == 0x5a57_4152_4e01));

        // Toggling off hides the Z-warning zone again.
        app.toggle_z_warning_zone();
        assert!(!app.show_z_warning_zone);
        let scene_hidden = crate::viewport::build_gpu_scene(&app.job, &selected, &tokens, &mut app.scene_cache);
        assert!(!scene_hidden.instanced.iter().any(|m| m.key == 0x5a57_4152_4e01));

        // Raising threshold above machine height suppresses the risk zone even when toggled on.
        app.toggle_z_warning_zone();
        assert!(app.show_z_warning_zone);
        app.scene_cache.z_warning_threshold_mm = Some(650.0);
        let scene_safe = crate::viewport::build_gpu_scene(&app.job, &selected, &tokens, &mut app.scene_cache);
        assert!(!scene_safe.instanced.iter().any(|m| m.key == 0x5a57_4152_4e01));
    }

    #[test]
    fn move_selection_supports_relative_and_absolute_modes() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let i1 = app.selected.expect("i1");
        app.add_sample_part();
        let i2 = app.selected.expect("i2");

        // Select both i1 and i2 (with i2 as primary anchor).
        app.select_instance(Some(i1));
        app.toggle_select_instance(i2);
        let p1_before = app.job.instances[0].translation();
        let p2_before = app.job.instances[1].translation();

        // Relative move by (+10, -5, +4)
        app.apply_move_selection(false, [10.0, -5.0, 4.0]);
        let p1_rel = app.job.instances[0].translation();
        let p2_rel = app.job.instances[1].translation();
        assert!((p1_rel[0] - (p1_before[0] + 10.0)).abs() < 1e-4);
        assert!((p2_rel[1] - (p2_before[1] - 5.0)).abs() < 1e-4);
        assert!((p2_rel[2] - (p2_before[2] + 4.0)).abs() < 1e-4);

        // Absolute move places anchor i2 at (50, 60, 10) and preserves relative offset to i1.
        app.apply_move_selection(true, [50.0, 60.0, 10.0]);
        let p1_abs = app.job.instances[0].translation();
        let p2_abs = app.job.instances[1].translation();
        assert!((p2_abs[0] - 50.0).abs() < 1e-4);
        assert!((p2_abs[1] - 60.0).abs() < 1e-4);
        assert!((p2_abs[2] - 10.0).abs() < 1e-4);
        assert!(((p2_abs[0] - p1_abs[0]) - (p2_rel[0] - p1_rel[0])).abs() < 1e-4);
    }

    #[test]
    fn save_bed_and_export_individual_stls_work() {
        let dir = std::env::temp_dir().join(format!("nestcraft_mvp_io_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::create_dir_all(&dir);

        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.add_sample_part();
        app.export_stl.prefix = "job_שלום".to_owned();
        app.export_stl.suffix = "_sls!".to_owned();
        app.export_stl.include_id = true;

        let exported = app.export_individual_stls(&dir).expect("exported stls");
        assert_eq!(exported, 2);
        let files: Vec<_> = std::fs::read_dir(&dir)
            .expect("read dir")
            .filter_map(|e| e.ok())
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .collect();
        assert_eq!(files.len(), 2);
        assert!(files.iter().all(|f| f.is_ascii()
            && !f.contains('#')
            && !f.contains(' ')
            && f.starts_with("job_")
            && f.ends_with("_sls_.stl")));

        // Switching machines does not carry over the active machine's No-Build Zone.
        let mesh = app.job.parts[0].mesh.clone();
        app.job.no_build_zone = Some(NoBuildZone::new("P110 Zone", mesh));
        app.apply_machine_slot(3);
        assert_ne!(
            app.job.no_build_zone.as_ref().map(|z| z.name.as_str()),
            Some("P110 Zone")
        );

        let bed_path = dir.join("test_bed.nestc");
        app.save_bed_file(&bed_path);
        assert!(bed_path.exists());

        let mut app2 = NestCraftApp::new();
        app2.open_bed_file(&bed_path);
        assert_eq!(app2.job.instances.len(), 2);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn async_load_task_processes_stl_files_and_tracks_progress() {
        let dir = std::env::temp_dir().join(format!("nestcraft_async_load_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::create_dir_all(&dir);
        let ascii_stl = b"solid tri\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 10 0 0\nvertex 0 10 0\nendloop\nendfacet\nendsolid tri\n";
        let stl_a = dir.join("a.stl");
        let stl_b = dir.join("b.stl");
        assert!(std::fs::write(&stl_a, ascii_stl).is_ok());
        assert!(std::fs::write(&stl_b, ascii_stl).is_ok());

        let ctx = egui::Context::default();
        let mut app = NestCraftApp::new();
        app.start_import_files(vec![stl_a, stl_b], &ctx);
        assert!(app.load_task.is_some());

        for _ in 0..100 {
            app.poll_load_task(&ctx);
            if app.load_task.is_none() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(app.load_task.is_none());
        assert_eq!(app.job.instances.len(), 2);
        let c0 = app.job.instances[0].color;
        let c1 = app.job.instances[1].color;
        assert!(c0.is_some() && c1.is_some(), "imported parts must get colors");
        assert_ne!(c0, c1, "distinct imported parts must get distinct colors");
        assert!(app.below_zero_import_dialog.is_empty());
        assert!(app.thin_wall_warnings.is_empty());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn async_import_warns_on_thin_wall_below_0_6mm() {
        let dir = std::env::temp_dir().join(format!("nestcraft_thin_wall_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::create_dir_all(&dir);

        let thin_stl = dir.join("thin_fin.stl");
        let mesh = nestcraft_core::primitives::box_mesh(20.0, 20.0, 0.4).expect("thin box");
        let bytes = nestcraft_core::io::stl::write_binary_stl(&mesh, None).expect("stl");
        assert!(std::fs::write(&thin_stl, bytes).is_ok());

        let mut app = NestCraftApp::new();
        let ctx = egui::Context::default();
        app.start_import_files(vec![thin_stl], &ctx);
        for _ in 0..200 {
            app.poll_load_task(&ctx);
            app.poll_post_import_checks(&ctx);
            if app.load_task.is_none() && app.post_import_check_task.is_none() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(app.load_task.is_none());
        assert!(app.post_import_check_task.is_none());
        assert_eq!(app.thin_wall_warnings.len(), 1);
        assert_eq!(app.thin_wall_warnings[0].1, "thin_fin");
        assert!((app.thin_wall_warnings[0].2 - 0.4).abs() < 0.02);
        assert!(app.thin_wall_warning_since.is_some());

        // Auto-dismisses after the 5-second TTL expires.
        app.thin_wall_warning_since =
            std::time::Instant::now().checked_sub(crate::app::THIN_WALL_WARNING_TTL);
        app.poll_post_import_checks(&ctx);
        assert!(app.thin_wall_warnings.is_empty());
        assert!(app.thin_wall_warning_since.is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn importing_stl_preserves_model_location_and_prompts_below_zero() {
        let dir = std::env::temp_dir().join(format!("nestcraft_model_loc_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::create_dir_all(&dir);

        let above_stl = dir.join("above.stl");
        let above_txt = b"solid tri\nfacet normal 0 0 1\nouter loop\nvertex 40 55 12\nvertex 50 55 12\nvertex 40 65 22\nendloop\nendfacet\nendsolid tri\n";
        assert!(std::fs::write(&above_stl, above_txt).is_ok());

        let below_stl = dir.join("below.stl");
        let below_txt = b"solid tri\nfacet normal 0 0 1\nouter loop\nvertex 40 55 -8\nvertex 50 55 -8\nvertex 40 65 2\nendloop\nendfacet\nendsolid tri\n";
        assert!(std::fs::write(&below_stl, below_txt).is_ok());

        let mut app = NestCraftApp::new();
        assert!(app.import_single_file(&above_stl).is_ok());
        assert!(app.below_zero_import_dialog.is_empty());
        let id_above = app.job.instances[0].id;
        assert!((app.job.instance_min_z(id_above).expect("min_z") - 12.0).abs() < 1e-4);

        assert!(app.import_single_file(&below_stl).is_ok());
        assert_eq!(app.below_zero_import_dialog.len(), 1);
        let id_below = app.job.instances[1].id;
        assert!((app.job.instance_min_z(id_below).expect("min_z") + 8.0).abs() < 1e-4);

        app.reset_below_zero_imported_parts();
        assert!(app.below_zero_import_dialog.is_empty());
        assert!(app.job.instance_min_z(id_below).expect("min_z").abs() < 1e-4);
        let proto = app.job.part(app.job.instances[1].part_id).expect("part");
        let wb = app.job.instances[1].world_bounds(proto.mesh.bounds);
        assert!((wb[0][0] - 40.0).abs() < 1e-4);
        assert!((wb[0][1] - 55.0).abs() < 1e-4);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn undo_and_redo_restore_unlimited_steps() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let iid = app.selected.expect("selected");
        let p0 = app.job.instances[0].translation();

        app.nudge_selected([10.0, 0.0, 0.0]);
        let p1 = app.job.instances[0].translation();
        assert!((p1[0] - (p0[0] + 10.0)).abs() < 1e-4);

        app.toggle_selected_transparent();
        assert!(app.job.instances[0].transparent);

        app.delete_selected();
        assert!(app.job.instances.is_empty());

        // Undo delete -> transparent -> nudge -> add_sample_part
        assert!(app.undo());
        assert_eq!(app.job.instances.len(), 1);
        assert_eq!(app.job.instances[0].id, iid);
        assert!(app.job.instances[0].transparent);

        assert!(app.undo());
        assert!(!app.job.instances[0].transparent);

        assert!(app.undo());
        assert!((app.job.instances[0].translation()[0] - p0[0]).abs() < 1e-4);

        assert!(app.undo());
        assert!(app.job.instances.is_empty());

        // Stack exhausted
        assert!(!app.undo());

        // Redo all the way back
        assert!(app.redo());
        assert_eq!(app.job.instances.len(), 1);
        assert!(app.redo());
        assert!((app.job.instances[0].translation()[0] - (p0[0] + 10.0)).abs() < 1e-4);
        assert!(app.redo());
        assert!(app.job.instances[0].transparent);
        assert!(app.redo());
        assert!(app.job.instances.is_empty());
        assert!(!app.redo());
    }

    #[test]
    fn merge_selected_parts_and_shells_to_parts_roundtrip_with_undo() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let i1 = app.selected.expect("i1");
        app.add_sample_part();
        let i2 = app.selected.expect("i2");
        assert_eq!(app.job.instances.len(), 2);

        app.select_instance(Some(i1));
        app.toggle_select_instance(i2);
        app.merge_selected_parts_with_keep(&[i1, i2], false);
        assert_eq!(app.job.instances.len(), 1);
        let merged_id = app.selected.expect("merged");

        app.shells_to_parts_for_with_keep(vec![merged_id], false);
        assert_eq!(app.job.instances.len(), 2);
        assert_eq!(app.selected_set.len(), 2);

        assert!(app.undo());
        assert_eq!(app.job.instances.len(), 1);
        assert!(app.undo());
        assert_eq!(app.job.instances.len(), 2);

        // Merging with keep_sources = true preserves originals (2 + 1 = 3).
        app.select_instance(Some(i1));
        app.toggle_select_instance(i2);
        app.merge_selected_parts_with_keep(&[i1, i2], true);
        assert_eq!(app.job.instances.len(), 3);
        let kept_merged_id = app.selected.expect("kept_merged");

        // Splitting with keep_source = true preserves the merged source (3 + 2 = 5).
        app.shells_to_parts_for_with_keep(vec![kept_merged_id], true);
        assert_eq!(app.job.instances.len(), 5);
        assert!(app.undo());
        assert_eq!(app.job.instances.len(), 3);
    }

    #[test]
    fn faulty_placed_instance_ids_flags_non_watertight_meshes() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        assert!(app.faulty_placed_instance_ids().is_empty());

        // Single open triangle is non-watertight and must be flagged.
        let open_mesh = TriMesh::from_indexed(
            vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]],
            vec![[0, 1, 2]],
        )
        .expect("open triangle mesh");
        let pid = app.job.add_part("OpenTriangle".to_owned(), Arc::new(open_mesh));
        let faulty_id = app.job.add_instance_on_floor_next(pid).expect("instance");
        assert_eq!(app.faulty_placed_instance_ids(), vec![faulty_id]);
    }

    fn open_cube_mesh() -> TriMesh {
        let positions = vec![
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 10.0, 0.0],
            [0.0, 10.0, 0.0],
            [0.0, 0.0, 10.0],
            [10.0, 0.0, 10.0],
            [10.0, 10.0, 10.0],
            [0.0, 10.0, 10.0],
        ];
        // Cube missing the +Z top face (2 triangles).
        let indices = vec![
            [0, 3, 2],
            [0, 2, 1],
            [0, 1, 5],
            [0, 5, 4],
            [2, 3, 7],
            [2, 7, 6],
            [0, 4, 7],
            [0, 7, 3],
            [1, 2, 6],
            [1, 6, 5],
        ];
        TriMesh::from_indexed(positions, indices).expect("open cube")
    }

    #[test]
    fn repair_part_mesh_updates_prototype_and_clears_faulty_flag() {
        let mut app = NestCraftApp::new();
        let pid = app.job.add_part("BrokenCube".to_owned(), Arc::new(open_cube_mesh()));
        let iid = app.job.add_instance_on_floor_next(pid).expect("instance");

        assert_eq!(app.faulty_placed_instance_ids(), vec![iid]);

        app.push_undo();
        assert!(app.repair_part_mesh(pid));
        assert!(app.faulty_placed_instance_ids().is_empty());
        assert!(
            app.manifold_report(pid)
                .is_some_and(|r| r.is_watertight_manifold())
        );

        // Undo restores the original non-watertight mesh and re-flags the instance.
        assert!(app.undo());
        assert_eq!(app.faulty_placed_instance_ids(), vec![iid]);
    }

    #[test]
    fn repair_selected_parts_dedups_prototypes_and_uses_single_undo() {
        let mut app = NestCraftApp::new();
        let pid = app.job.add_part("BrokenCube".to_owned(), Arc::new(open_cube_mesh()));
        let id1 = app.job.add_instance_on_floor_next(pid).expect("inst1");
        let id2 = app.job.add_instance_on_floor_next(pid).expect("inst2");
        app.selected_set.insert(id1);
        app.selected_set.insert(id2);
        app.selected = Some(id1);

        assert_eq!(app.faulty_placed_instance_ids().len(), 2);
        let undo_before = app.undo_stack.len();

        app.repair_selected_parts();
        assert_eq!(app.undo_stack.len(), undo_before + 1);
        assert!(app.faulty_placed_instance_ids().is_empty());

        // Single undo reverts both instances back to the original broken prototype.
        assert!(app.undo());
        assert_eq!(app.faulty_placed_instance_ids().len(), 2);
    }

    #[test]
    fn error_inspection_isolates_part_zooms_to_errors_and_restores_camera_on_exit() {
        let mut app = NestCraftApp::new();
        let pid = app.job.add_part("BrokenCube".to_owned(), Arc::new(open_cube_mesh()));
        let iid = app.job.add_instance_on_floor_next(pid).expect("inst");
        let orig_cam = app.camera.clone();

        app.open_error_inspection(pid, Some(iid));
        let insp = app.error_inspect.as_ref().expect("inspection active");
        assert_eq!(insp.part_id, pid);
        assert_eq!(insp.errors.boundary_edges.len(), 4);
        assert!(app.scene_dirty);
        app.sync_scene_if_dirty();
        assert!(!app.scene_dirty);

        let part_dist = app.camera.distance;
        app.zoom_camera_to_mesh_errors();
        assert!(app.camera.distance > 0.0 && app.camera.distance <= part_dist * 2.0);

        app.close_error_inspection();
        assert!(app.error_inspect.is_none());
        assert!((app.camera.distance - orig_cam.distance).abs() < 1e-6);
    }

    #[test]
    fn rotate_transform_around_pivot_rotates_90_deg_around_z() {
        let orig = [
            [1.0, 0.0, 0.0, 20.0],
            [0.0, 1.0, 0.0, 10.0],
            [0.0, 0.0, 1.0, 5.0],
        ];
        let pivot = [10.0, 10.0, 5.0];
        let rotated = rotate_transform_around_pivot(orig, pivot, [0.0, 0.0, 1.0], std::f32::consts::FRAC_PI_2);
        assert!((rotated[0][3] - 10.0).abs() < 1e-4);
        assert!((rotated[1][3] - 20.0).abs() < 1e-4);
        assert!((rotated[2][3] - 5.0).abs() < 1e-4);
    }

    #[test]
    fn rotating_off_origin_part_keeps_its_own_centroid_fixed() {
        let mut app = NestCraftApp::new();
        // Box with local coordinates far from (0, 0, 0): [100..120, 50..70, 10..30]
        let mesh = TriMesh::from_indexed(
            vec![
                [100.0, 50.0, 10.0],
                [120.0, 50.0, 10.0],
                [120.0, 70.0, 10.0],
                [100.0, 70.0, 10.0],
                [100.0, 50.0, 30.0],
                [120.0, 50.0, 30.0],
                [120.0, 70.0, 30.0],
                [100.0, 70.0, 30.0],
            ],
            vec![
                [0, 2, 1],
                [0, 3, 2],
                [4, 5, 6],
                [4, 6, 7],
                [0, 1, 5],
                [0, 5, 4],
                [1, 2, 6],
                [1, 6, 5],
                [2, 3, 7],
                [2, 7, 6],
                [3, 0, 4],
                [3, 4, 7],
            ],
        )
        .expect("valid box");
        let pid = app.job.add_part("off_origin", Arc::new(mesh));
        let iid = app.job.add_instance(pid, IDENTITY_TRANSFORM).expect("placed");
        app.select_instance(Some(iid));

        app.rotate_selected_90(2);
        let proto = app.job.part(pid).expect("part");
        let wb = app.job.instances[0].world_bounds(proto.mesh.bounds);
        let cx = (wb[0][0] + wb[1][0]) * 0.5;
        let cy = (wb[0][1] + wb[1][1]) * 0.5;
        let cz = (wb[0][2] + wb[1][2]) * 0.5;
        assert!((cx - 110.0).abs() < 1e-3, "cx={cx}");
        assert!((cy - 60.0).abs() < 1e-3, "cy={cy}");
        assert!((cz - 20.0).abs() < 1e-3, "cz={cz}");

        // Rotations are about world axes: Rx(45) * Rz(90) maps +X to (0, cos45, sin45).
        app.rotate_selected_by(0, 45.0);
        let tf = app.job.instances[0].transform;
        let s = std::f32::consts::FRAC_1_SQRT_2;
        assert!(tf[0][0].abs() < 1e-3 && (tf[1][0] - s).abs() < 1e-3 && (tf[2][0] - s).abs() < 1e-3);
        let wb = app.job.instances[0].world_bounds(app.job.part(pid).expect("part").mesh.bounds);
        let c = [
            (wb[0][0] + wb[1][0]) * 0.5,
            (wb[0][1] + wb[1][1]) * 0.5,
            (wb[0][2] + wb[1][2]) * 0.5,
        ];
        // Pure rotation about the shared centerpoint keeps the (rotated) centroid in place.
        assert!((c[0] - 110.0).abs() < 1e-2, "cx={}", c[0]);
    }

    #[test]
    fn render_part_thumbnail_produces_shaded_image() {
        let mesh = create_sample_bracket_mesh(0).expect("sample mesh");
        let img = render_part_thumbnail(&mesh);
        assert_eq!(img.resolution(), [THUMB_PX, THUMB_PX]);
        let opaque_pixels = img.pixels().iter().filter(|c| c.a() == 255).count();
        assert!(opaque_pixels > 20 && opaque_pixels < THUMB_PX * THUMB_PX);
    }

    #[test]
    fn group_and_ungroup_selected_parts_with_undo() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let i1 = app.selected.expect("i1");
        app.add_sample_part();
        let i2 = app.selected.expect("i2");
        app.select_instance(Some(i1));
        app.toggle_select_instance(i2);

        app.group_selected_parts("My Group".to_owned());
        assert_eq!(app.job.groups.len(), 1);
        assert!(app.job.instances.iter().all(|i| i.group_id.is_some()));

        app.ungroup_selected_parts();
        assert!(app.job.instances.iter().all(|i| i.group_id.is_none()));

        assert!(app.undo());
        assert!(app.job.instances.iter().all(|i| i.group_id.is_some()));
        assert!(app.undo());
        assert!(app.job.groups.is_empty());
        assert!(app.job.instances.iter().all(|i| i.group_id.is_none()));

        app.job.create_group("Empty 1");
        app.job.create_group("Empty 2");
        assert_eq!(app.job.remove_empty_groups(), 2);
        assert!(app.job.groups.is_empty());
    }

    #[test]
    fn align_instance_face_to_neg_z_rotates_top_face_downward() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let iid = app.selected.expect("selected");
        let bounds = app.job.part(app.job.instances[0].part_id).expect("part").mesh.bounds;
        let top_before = app.job.instances[0].world_bounds(bounds)[1][2];

        // Aligning +Z top face to -Z flips the part upside down by 180 deg.
        assert!(app.job.align_instance_face_to_neg_z(iid, [0.0, 0.0, 1.0]));
        let m = app.job.instances[0].transform;
        let wn_z = m[2][2];
        assert!((wn_z + 1.0).abs() < 1e-4, "expected -1.0, got {wn_z}");
        let top_after = app.job.instances[0].world_bounds(bounds)[1][2];
        assert!((top_before - top_after).abs() < 1e-3);
    }

    #[test]
    fn align_surface_recalculates_app_part_dimensions_and_z_span() {
        let (s, c) = std::f32::consts::FRAC_PI_4.sin_cos();
        let raw = [
            [-50.0_f32, -10.0, -3.0],
            [50.0, -10.0, -3.0],
            [50.0, 10.0, -3.0],
            [-50.0, 10.0, -3.0],
            [-50.0, -10.0, 3.0],
            [50.0, -10.0, 3.0],
            [50.0, 10.0, 3.0],
            [-50.0, 10.0, 3.0],
        ];
        let positions: Vec<[f32; 3]> = raw
            .into_iter()
            .map(|[x, y, z]| [c * x + s * z, y, -s * x + c * z])
            .collect();
        let indices = vec![
            [0, 2, 1], [0, 3, 2],
            [4, 5, 6], [4, 6, 7],
            [0, 1, 5], [0, 5, 4],
            [1, 2, 6], [1, 6, 5],
            [2, 3, 7], [2, 7, 6],
            [3, 0, 4], [3, 4, 7],
        ];
        let mesh = Arc::new(TriMesh::from_indexed(positions, indices).expect("valid tilted plate"));
        let bottom_normal = mesh.tri_normals[0];

        let mut app = NestCraftApp::new();
        app.job.min_z_mm = 0.0;
        let pid = app.job.add_part("TiltedPlate", mesh);
        let iid = app.job.add_instance_centered_on_floor(pid).expect("inst");
        app.select_instance(Some(iid));

        assert!(app.job.align_instance_face_to_neg_z(iid, bottom_normal));
        app.job.clamp_instance_above_floor(iid);

        let dims = app.selected_primary_dims();
        assert!((dims[0] - 100.0).abs() < 1e-2, "expected 100, got {}", dims[0]);
        assert!((dims[1] - 20.0).abs() < 1e-2, "expected 20, got {}", dims[1]);
        assert!((dims[2] - 6.0).abs() < 1e-2, "expected 6, got {}", dims[2]);
        let min_z = app.job.instance_min_z(iid).expect("min_z");
        assert!(min_z >= -1e-3, "expected min_z >= 0, got {min_z}");
        assert!(((app.job.max_z_mm() - min_z) - 6.0).abs() < 1e-2);

        assert!(app.job.drop_instance_to_floor(iid));
        assert!(app.job.instance_min_z(iid).expect("min_z").abs() < 1e-3);
        assert!((app.job.max_z_mm() - 6.0).abs() < 1e-2);
    }

    #[test]
    fn scaling_part_supports_uniform_per_axis_and_imperial_metric_with_undo() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let iid = app.selected.expect("selected");
        let dims0 = {
            let b = app.job.part(app.job.instances[0].part_id).expect("part").mesh.bounds;
            app.job.instances[0].world_bounds(b)
        };
        let dx0 = dims0[1][0] - dims0[0][0];
        let dy0 = dims0[1][1] - dims0[0][1];
        let dz0 = dims0[1][2] - dims0[0][2];

        // Per-axis scale (2x X, 1x Y, 0.5x Z)
        app.apply_scale_selection([2.0, 1.0, 0.5]);
        let b1 = app.job.part(app.job.instances[0].part_id).expect("part").mesh.bounds;
        let wb1 = app.job.instances[0].world_bounds(b1);
        assert!(((wb1[1][0] - wb1[0][0]) - dx0 * 2.0).abs() < 1e-3);
        assert!(((wb1[1][1] - wb1[0][1]) - dy0).abs() < 1e-3);
        assert!(((wb1[1][2] - wb1[0][2]) - dz0 * 0.5).abs() < 1e-3);

        // Imperial -> Metric (x 25.4)
        app.apply_scale_selection([25.4, 25.4, 25.4]);
        let b2 = app.job.part(app.job.instances[0].part_id).expect("part").mesh.bounds;
        let wb2 = app.job.instances[0].world_bounds(b2);
        assert!(((wb2[1][0] - wb2[0][0]) - dx0 * 2.0 * 25.4).abs() < 1e-2);

        // Undo back to original size
        assert!(app.undo());
        assert!(app.undo());
        let b_undo = app.job.part(app.job.instances[0].part_id).expect("part").mesh.bounds;
        let wb_undo = app.job.instances[0].world_bounds(b_undo);
        assert!(((wb_undo[1][0] - wb_undo[0][0]) - dx0).abs() < 1e-3);
        let _ = iid;
    }

    #[test]
    fn create_sinterbox_groups_multi_selection_and_undoes_cleanly() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let i1 = app.selected.expect("i1");
        app.add_sample_part();
        let i2 = app.selected.expect("i2");
        app.select_instance(Some(i1));
        app.toggle_select_instance(i2);

        app.open_sinterbox_dialog();
        assert!(app.sinterbox.open);
        assert_eq!(app.sinterbox.label_text, "Sample Bracket #1");

        app.apply_create_sinterbox();
        assert_eq!(app.job.groups.len(), 1);
        assert_eq!(app.job.instances.len(), 3);
        let gid = app.job.groups[0].id;
        assert!(app.job.instances.iter().all(|i| i.group_id == Some(gid)));

        let cage_inst = app.job.instances.last().expect("cage");
        assert!(cage_inst.transparent);
        let cage_mesh = &app.job.part(cage_inst.part_id).expect("cage part").mesh;
        assert!(manifold::analyze_mesh(cage_mesh).is_watertight_manifold());

        assert!(app.undo());
        assert!(app.job.groups.is_empty());
        assert_eq!(app.job.instances.len(), 2);
    }

    #[test]
    fn create_sinterbox_single_part_with_multiplication_creates_batch_and_group() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        assert_eq!(app.selected_set.len(), 1);

        app.open_sinterbox_dialog();
        app.sinterbox.single_copies = 4;
        app.sinterbox.shape_idx = 1; // Tight Fit
        app.apply_create_sinterbox();

        assert_eq!(app.job.groups.len(), 1);
        assert_eq!(app.job.instances.len(), 5); // 4 parts + 1 cage
        let gid = app.job.groups[0].id;
        assert!(app.job.instances.iter().all(|i| i.group_id == Some(gid)));

        let cage_inst = app.job.instances.last().expect("cage");
        let cage_mesh = &app.job.part(cage_inst.part_id).expect("cage part").mesh;
        assert!(manifold::analyze_mesh(cage_mesh).is_watertight_manifold());

        assert!(app.undo());
        assert!(app.job.groups.is_empty());
        assert_eq!(app.job.instances.len(), 1);
    }

    #[test]
    fn rotation_matrix_matches_rotate_transform_and_moving_layer_active() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let inst = &app.job.instances[0];
        let orig = inst.transform;
        let pivot = [10.0, 20.0, 5.0];
        let axis = world_axis(0);
        let angle = 0.75_f32;

        let rotated = rotate_transform_around_pivot(orig, pivot, axis, angle);
        let m4 = rotation_matrix_4x4_col_major(pivot, axis, angle);

        // Apply `m4 * orig` to a test point [1, 2, 3] and compare with `rotated`.
        let p = [1.0_f32, 2.0, 3.0];
        let mut p_orig = [0.0_f32; 3];
        let mut p_rot = [0.0_f32; 3];
        for r in 0..3 {
            p_orig[r] = orig[r][0] * p[0] + orig[r][1] * p[1] + orig[r][2] * p[2] + orig[r][3];
            p_rot[r] = rotated[r][0] * p[0] + rotated[r][1] * p[1] + rotated[r][2] * p[2] + rotated[r][3];
        }
        let mut p_m4 = [0.0_f32; 3];
        for r in 0..3 {
            p_m4[r] = m4[0][r] * p_orig[0] + m4[1][r] * p_orig[1] + m4[2][r] * p_orig[2] + m4[3][r];
            assert!((p_m4[r] - p_rot[r]).abs() < 1e-4, "mismatch at {r}: {} vs {}", p_m4[r], p_rot[r]);
        }

        let id = inst.id;
        app.rotate_drag = Some(RotateDragState {
            pivot,
            pivot_screen: egui::pos2(100.0, 100.0),
            axis: 2,
            angle_rad: 0.5,
            prev_pos: egui::pos2(110.0, 100.0),
            edge_tangent: egui::vec2(1.0, 0.0),
            instances: vec![(id, orig)],
        });
        app.start_moving_layer(viewport::DragExclude::Instances(vec![id]));
        let layer = app.current_moving_layer().expect("moving layer during rotate_drag");
        assert_eq!(layer.transform, rotation_matrix_4x4_col_major(pivot, world_axis(2), 0.5));
    }

    #[test]
    fn projection_toggle_and_default_view_axes() {
        let mut app = NestCraftApp::new();
        assert_eq!(app.camera.fov, 0.0);

        // Default view looks from Front-Left (+X right, +Y far/away).
        let (right, _, back) = app.camera.basis();
        assert!(right.x > 0.0, "Default view should put +X to the right: right={right:?}");
        assert!(back.y < 0.0, "Default view should put +Y far/away: back={back:?}");

        let initial_hh = app.camera.half_height();
        let reset_cam = app.default_camera_for_job();
        assert_eq!(reset_cam.fov, 0.0);
        assert!((reset_cam.yaw - std::f64::consts::FRAC_PI_4).abs() < 1e-9);

        app.toggle_projection();
        assert!(app.camera.fov > 0.0);
        assert!((app.camera.half_height() - initial_hh).abs() < 1e-6);

        app.toggle_projection();
        assert_eq!(app.camera.fov, 0.0);
        assert!((app.camera.half_height() - initial_hh).abs() < 1e-6);
    }

    #[test]
    fn show_edges_toggle_flips_cache_and_marks_scene_dirty() {
        let mut app = NestCraftApp::new();
        assert!(!app.scene_cache.show_edges);

        app.scene_dirty = false;
        app.toggle_show_edges();
        assert!(app.scene_cache.show_edges);
        assert!(app.scene_dirty);
        assert_eq!(app.status, "Edges: Shown");

        app.scene_dirty = false;
        app.toggle_show_edges();
        assert!(!app.scene_cache.show_edges);
        assert!(app.scene_dirty);
        assert_eq!(app.status, "Edges: Hidden");
    }

    #[test]
    fn collision_check_updates_incrementally_for_single_part_moves_and_ignores_selection() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let i1 = app.selected.expect("i1");
        app.add_sample_part();
        let i2 = app.selected.expect("i2");
        app.add_sample_part();
        let i3 = app.selected.expect("i3");

        // Place i1 and i2 overlapping, and i3 far away in free space inside the bed.
        app.job.instances[0].set_translation([0.0, 0.0, 0.0]);
        app.job.instances[1].set_translation([10.0, 0.0, 0.0]);
        app.job.instances[2].set_translation([150.0, 150.0, 0.0]);

        app.collision_check_active = true;
        let initial_rep = app.collision_cache.sync(&app.job, COLLISION_VOXEL_PITCH_MM);
        app.apply_collision_report(&initial_rep, true);
        assert_eq!(app.collision_cache.last_tested_pairs(), 3);
        assert_eq!(app.scene_cache.collision_ids, HashSet::from([i1, i2]));

        // Selecting i3 must not spawn a background calc task or re-test any pairs.
        app.select_instance(Some(i3));
        assert!(app.calc_task.is_none());
        assert_eq!(app.collision_cache.last_tested_pairs(), 3);

        // Nudging i3 in free space completes synchronously without spawning a background task.
        app.nudge_selected([5.0, 0.0, 0.0]);
        assert!(app.calc_task.is_none());
        assert_eq!(app.collision_cache.last_tested_pairs(), 2);
        assert_eq!(app.scene_cache.collision_ids, HashSet::from([i1, i2]));

        // Live-dragging i3 into i2 tests only 2 pairs (i3 vs i1, i3 vs i2) and adds i3 to collision_ids.
        let i3_start = app.job.instances[2].translation();
        app.drag_state = Some(DragState {
            anchor_id: i3,
            instances: vec![(i3, i3_start)],
            start_hit: i3_start,
            plane_z: i3_start[2],
            min_allowed_dz: f32::NEG_INFINITY,
        });
        app.job.instances[2].set_translation([15.0, 0.0, 0.0]);
        app.update_live_drag_collision();
        assert_eq!(app.collision_cache.last_tested_pairs(), 2);
        assert_eq!(app.scene_cache.collision_ids, HashSet::from([i1, i2, i3]));

        // Moving i3 back to free space resolves i3's collision while preserving static pair (i1, i2).
        app.job.instances[2].set_translation([150.0, 150.0, 0.0]);
        app.update_live_drag_collision();
        assert_eq!(app.collision_cache.last_tested_pairs(), 2);
        assert_eq!(app.scene_cache.collision_ids, HashSet::from([i1, i2]));
    }

    #[test]
    fn calc_progress_modal_shown_only_for_initial_calculations_not_updates() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.add_sample_part();
        app.add_sample_part();
        app.job.instances[0].set_translation([0.0, 0.0, 0.0]);
        app.job.instances[1].set_translation([10.0, 0.0, 0.0]);
        app.job.instances[2].set_translation([150.0, 150.0, 0.0]);

        // Pressing Collision Check button shows progress modal; toggling off cancels task; toggling on again shows it.
        app.toggle_collision_check();
        assert!(app.calc_task.as_ref().is_some_and(|t| t.show_progress));
        app.toggle_collision_check();
        assert!(app.calc_task.is_none());
        app.toggle_collision_check();
        assert!(app.calc_task.as_ref().is_some_and(|t| t.show_progress));

        // After cache is initialized, moving a part into overlap triggers an update without progress modal.
        app.calc_task = None;
        let _ = app.collision_cache.sync(&app.job, COLLISION_VOXEL_PITCH_MM);
        app.job.instances[2].set_translation([15.0, 0.0, 0.0]);
        app.start_collision_check(false);
        assert!(app.calc_task.as_ref().is_some_and(|t| !t.show_progress));

        // Initial thermal map shows progress; refreshing existing thermal map does not.
        app.calc_task = None;
        app.start_thermal_map();
        assert!(app.calc_task.as_ref().is_some_and(|t| t.show_progress));
        app.calc_task = None;
        app.thermal_report = Some(nestcraft_core::thermal::ThermalMapReport::compute(&app.job));
        app.start_thermal_map();
        assert!(app.calc_task.as_ref().is_some_and(|t| !t.show_progress));

        // Initial slice distribution shows progress; dirtying & recomputing keeps cache and hides progress.
        app.calc_task = None;
        app.start_slice_distribution();
        assert!(app.calc_task.as_ref().is_some_and(|t| t.show_progress));
        app.calc_task = None;
        app.slice_dist.cache = Some(nestcraft_core::slice::SliceDistribution::compute(&app.job, 1.0));
        app.slice_dist.open = true;
        app.mark_dirty();
        assert!(app.slice_dist.cache.is_some());
        assert!(app.slice_dist.dirty);
        app.calc_task = None;
        app.start_slice_distribution();
        assert!(!app.slice_dist.dirty);
        assert!(app.calc_task.as_ref().is_some_and(|t| !t.show_progress));
    }

    #[test]
    fn async_save_bed_tracks_progress_writes_file_and_sets_hint() {
        let dir = std::env::temp_dir().join(format!("nestcraft_async_save_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::create_dir_all(&dir);
        let bed_path = dir.join("saved_job.nestc");

        let ctx = egui::Context::default();
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.add_sample_part();

        app.start_save_bed(bed_path.clone(), &ctx);
        assert!(app.save_task.is_some());

        for _ in 0..100 {
            app.poll_save_task(&ctx);
            if app.save_task.is_none() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(app.save_task.is_none());
        assert!(bed_path.exists());
        assert!(matches!(
            &app.save_hint,
            Some((msg, false, _)) if msg.contains("Saved") && msg.contains("saved_job.nestc")
        ));

        let mut app2 = NestCraftApp::new();
        app2.open_bed_file(&bed_path);
        assert_eq!(app2.job.instances.len(), 2);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn default_save_filename_uses_date_bed_and_material_convention() {
        assert_eq!(civil_from_days(0), (1970, 1, 1));
        assert_eq!(civil_from_days(20_782), (2026, 11, 25));

        assert_eq!(
            format_job_save_filename("20261125", "Farsoon HT403P", "pa2200", "nestc"),
            "20261125_ht403_2200.nestc"
        );
        assert_eq!(
            format_job_save_filename("20261125", "EOS Formiga P110", "pa2200", "nestc"),
            "20261125_p110_2200.nestc"
        );
        assert_eq!(
            format_job_save_filename("20261125", "Farsoon HT403P", "fs3300", "3mf"),
            "20261125_ht403_3300.3mf"
        );
        assert_eq!(
            format_job_save_filename("20261125", "EOS Formiga P110 Velocis", "pa2200", "nestc"),
            "20261125_p110v_2200.nestc"
        );
        assert_eq!(
            format_job_save_filename("20261125", "EOS Formiga P100", "pa2200", "nestc"),
            "20261125_p100_2200.nestc"
        );
        assert_eq!(
            format_job_save_filename("20261125", "Farsoon SS403P", "fs3300", "3mf"),
            "20261125_ss403_3300.3mf"
        );
        assert_eq!(
            format_job_save_filename("20261125", "Custom SLS", "pa2210fr", "nestc"),
            "20261125_custom_sls_2210fr.nestc"
        );

        let app = NestCraftApp::new();
        let name = app.default_save_filename("nestc");
        assert!(name.ends_with("_p110_2200.nestc"), "unexpected name: {name}");
        assert!(name[..8].bytes().all(|b| b.is_ascii_digit()), "expected yyyymmdd prefix: {name}");
    }

    #[test]
    fn five_predefined_machines_configure_nbz_and_materials() {
        let presets = default_machine_presets();
        assert_eq!(presets.len(), MACHINE_SLOT_COUNT);
        assert_eq!(presets[0].name, "EOS Formiga P110");
        assert_eq!(presets[1].name, "EOS Formiga P110 Velocis");
        assert_eq!(presets[2].name, "EOS Formiga P100");
        assert_eq!(presets[3].name, "Farsoon HT403P");
        assert_eq!(presets[4].name, "Farsoon SS403P");
        assert_eq!(presets[5].name, "Custom SLS");

        // P110, P110 Velocis, P100 share [195, 240, 300] (effective build after scaling) Front-Left and 10 mm wall margin.
        for slot in [0, 1, 2] {
            assert_eq!(presets[slot].size_mm, [195.0, 240.0, 300.0]);
            assert_eq!(presets[slot].wall_margin_mm, 10.0);
            assert_eq!(presets[slot].bed_origin, nestcraft_core::model::BedOrigin::FrontLeft);
        }
        // P110 & P110 Velocis share NBZ directory; P100 has no NBZ.
        assert!(slot_supports_no_build_zone(0));
        assert!(slot_supports_no_build_zone(1));
        assert_eq!(no_build_zone_dir_for_slot(0), no_build_zone_dir_for_slot(1));
        assert!(!slot_supports_no_build_zone(2));
        assert!(no_build_zone_dir_for_slot(2).is_none());

        // P110 & P110 Velocis are locked to PA2200; P100 is locked to PA3200GB.
        assert_eq!(slot_fixed_material_id(0), Some("pa2200"));
        assert_eq!(slot_fixed_material_id(1), Some("pa2200"));
        assert_eq!(slot_fixed_material_id(2), Some("pa3200gb"));
        assert_eq!(slot_fixed_material_id(3), None);
        assert_eq!(slot_fixed_material_id(4), None);
        assert_eq!(slot_fixed_material_id(5), None);
        assert_eq!(presets[0].material_id, "pa2200");
        assert_eq!(presets[1].material_id, "pa2200");
        assert_eq!(presets[2].material_id, "pa3200gb");

        // HT403P and SS403P share [400, 400, 450] Center origin with 19 mm wall margin and distinct default materials.
        assert_eq!(presets[3].size_mm, [400.0, 400.0, 450.0]);
        assert_eq!(presets[4].size_mm, [400.0, 400.0, 450.0]);
        assert_eq!(presets[3].wall_margin_mm, 19.0);
        assert_eq!(presets[4].wall_margin_mm, 19.0);
        assert_eq!(presets[3].bed_origin, nestcraft_core::model::BedOrigin::Center);
        assert_eq!(presets[4].bed_origin, nestcraft_core::model::BedOrigin::Center);
        assert_eq!(presets[3].material_id, "pa2200");
        assert_eq!(presets[4].material_id, "fs3300");

        let mut app = NestCraftApp::new();
        app.machine_presets = presets.to_vec();
        app.apply_machine_slot(0);
        assert_eq!(app.job.material_id, "pa2200");
        app.apply_machine_slot(1);
        assert_eq!(app.job.material_id, "pa2200");
        app.apply_machine_slot(2);
        assert_eq!(app.job.material_id, "pa3200gb");
        app.apply_machine_slot(3);
        assert_eq!(app.job.material_id, "pa2200");
        app.apply_machine_slot(4);
        assert_eq!(app.job.material_id, "fs3300");

        let mesh = app.job.parts.first().map(|p| p.mesh.clone()).unwrap_or_else(|| {
            Arc::new(create_sample_bracket_mesh(0).expect("bracket"))
        });
        app.job.no_build_zone = Some(NoBuildZone::new("Temp Zone", mesh));
        app.apply_machine_slot(2);
        assert!(app.job.no_build_zone.is_none());
    }

    #[test]
    fn import_deduplicates_prototypes_and_delete_prunes_with_undo() {
        let dir = std::env::temp_dir().join(format!("nestcraft_dedup_prune_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::create_dir_all(&dir);

        // Multi-instance 3MF with 2 instances of 1 part.
        let mut src_job = nestcraft_core::model::BuildJob::new(nestcraft_core::model::MachineProfile::FormigaP110);
        let mesh = Arc::new(create_sample_bracket_mesh(0).expect("bracket"));
        let pid = src_job.add_part("Bracket3MF", mesh);
        let _ = src_job.add_instance_centered_on_floor(pid).expect("i1");
        let _ = src_job.add_instance_on_floor_next(pid).expect("i2");
        let threemf_bytes = nestcraft_core::io::threemf::write_threemf(&src_job).expect("3mf");
        let threemf_path = dir.join("multi.3mf");
        assert!(std::fs::write(&threemf_path, threemf_bytes).is_ok());

        // Single STL file imported twice, plus a differently named copy with identical STL bytes.
        let stl_bytes = stl::write_binary_stl(&src_job.parts[0].mesh, None).expect("stl");
        let stl_path = dir.join("single.stl");
        let stl_copy_path = dir.join("single_copy.stl");
        assert!(std::fs::write(&stl_path, &stl_bytes).is_ok());
        assert!(std::fs::write(&stl_copy_path, &stl_bytes).is_ok());

        let mut app = NestCraftApp::new();
        let _ = app.import_single_file(&threemf_path).expect("import 3mf");
        assert_eq!(app.job.instances.len(), 2);
        assert_eq!(app.job.parts.len(), 1, "multi-instance 3MF should share 1 prototype");

        let _ = app.import_single_file(&stl_path).expect("import stl 1");
        let _ = app.import_single_file(&stl_path).expect("import stl 2");
        assert_eq!(app.job.instances.len(), 4);
        assert_eq!(app.job.parts.len(), 2, "re-importing same STL should reuse prototype");
        let stl_pid = app.job.parts[1].id;

        let _ = app.import_single_file(&stl_copy_path).expect("import stl copy");
        assert_eq!(app.job.instances.len(), 5);
        assert_eq!(app.job.parts.len(), 3, "different filename keeps its own prototype");
        assert!(Arc::ptr_eq(&app.job.parts[1].mesh, &app.job.parts[2].mesh));

        // Delete both `single` STL instances and verify prototype + caches are pruned, then undo restores them.
        let stl_insts: Vec<_> = app
            .job
            .instances
            .iter()
            .filter(|i| i.part_id == stl_pid)
            .map(|i| i.id)
            .collect();
        app.selected_set = stl_insts.into_iter().collect();
        app.selected = app.selected_set.iter().copied().next();
        app.delete_selected();
        assert_eq!(app.job.instances.len(), 3);
        assert_eq!(app.job.parts.len(), 2);
        assert!(!app.scene_cache.parts.contains_key(&stl_pid));

        assert!(app.undo());
        assert_eq!(app.job.instances.len(), 5);
        assert_eq!(app.job.parts.len(), 3);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn quick_save_reuses_path_until_machine_or_config_changes() {
        let dir = std::env::temp_dir().join(format!("nestcraft_quicksave_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::create_dir_all(&dir);
        let bed_path = dir.join("bed_one.nestc");
        let bed_path_two = dir.join("bed_two.nestc");

        let ctx = egui::Context::default();
        let mut app = NestCraftApp::new();
        assert_eq!(app.quick_save_target(), None);

        app.add_sample_part();
        app.start_save_bed(bed_path.clone(), &ctx);
        for _ in 0..100 {
            app.poll_save_task(&ctx);
            if app.save_task.is_none() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert_eq!(app.quick_save_target(), Some(bed_path.clone()));

        // Adding/moving parts keeps the same machine & config, so quick-save remains active.
        app.add_sample_part();
        app.nudge_selected([5.0, 0.0, 0.0]);
        assert_eq!(app.quick_save_target(), Some(bed_path.clone()));

        // Changing material clears quick-save; reverting it restores quick-save.
        let prev_mat = app.job.material_id.clone();
        app.job.material_id = "fs3300".to_owned();
        assert_eq!(app.quick_save_target(), None);
        app.job.material_id = prev_mat;
        assert_eq!(app.quick_save_target(), Some(bed_path.clone()));

        // Changing wall margin, min Z, clearance, bed origin, or machine slot invalidates quick-save.
        let prev_margin = app.job.wall_margin_mm;
        app.job.wall_margin_mm += 1.0;
        assert_eq!(app.quick_save_target(), None);
        app.job.wall_margin_mm = prev_margin;

        let prev_min_z = app.job.min_z_mm;
        app.job.min_z_mm += 2.0;
        assert_eq!(app.quick_save_target(), None);
        app.job.min_z_mm = prev_min_z;

        let prev_clearance = app.job.clearance_mm;
        app.job.clearance_mm += 0.5;
        assert_eq!(app.quick_save_target(), None);
        app.job.clearance_mm = prev_clearance;

        let prev_origin = app.job.bed_origin;
        app.job.bed_origin = nestcraft_core::model::BedOrigin::Center;
        assert_eq!(app.quick_save_target(), None);
        app.job.bed_origin = prev_origin;
        assert_eq!(app.quick_save_target(), Some(bed_path.clone()));

        app.apply_machine_slot(3);
        assert_eq!(app.quick_save_target(), None);

        // Saving under a new path enables quick-save for the new path.
        app.save_bed_file(&bed_path_two);
        assert_eq!(app.quick_save_target(), Some(bed_path_two.clone()));

        // Opening an existing .nestc bed sets quick-save to the opened path.
        let mut app2 = NestCraftApp::new();
        app2.open_bed_file(&bed_path);
        assert_eq!(app2.quick_save_target(), Some(bed_path));

        // Loading an unsaved generated job (e.g. Reprint Job) clears quick-save.
        let reprint = nestcraft_core::model::BuildJob::new(nestcraft_core::model::MachineProfile::FormigaP110);
        app2.apply_loaded_bed(reprint, "Reprint Job", None);
        assert_eq!(app2.quick_save_target(), None);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn nest3d_dialog_memory_autofit_cancel_and_undo_behave_cleanly() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.add_sample_part();
        assert_eq!(app.job.instances.len(), 2);

        app.open_nest3d_dialog();
        assert!(app.nest3d_dialog_open);
        assert_eq!(app.nest3d_config.blbf_portfolios, 1);
        assert!(app.nest3d_sys_avail_ram_bytes > 0);

        // Tight RAM cap triggers auto-fit coarsening without panicking.
        let fitted = nestcraft_core::nest3d::auto_fit_nest3d_resolution(
            &app.job,
            &app.nest3d_config,
            Some(&app.selected_set),
            4 * 1024 * 1024,
        );
        assert!((0.5..=4.0).contains(&fitted));

        // Starting and polling a 3D nest pushes a single undo snapshot when finished.
        let orig_tfs: Vec<_> = app.job.instances.iter().map(|i| i.transform).collect();
        app.nest3d_config.resolution_mm = 2.0;
        app.nest3d_config.time_limit_secs = 1.5;
        let ctx = egui::Context::default();
        app.start_nest3d(&ctx);
        assert!(app.is_nest3d_running());
        assert!(!app.nest3d_dialog_open);

        for _ in 0..400 {
            app.poll_nest3d_task(&ctx);
            if !app.is_nest3d_running() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(!app.is_nest3d_running());
        assert!(app.nest3d_last_result.is_some());
        assert!(!app.undo_stack.is_empty());

        // Undo restores the pre-nest transforms cleanly.
        assert!(app.undo());
        let restored_tfs: Vec<_> = app.job.instances.iter().map(|i| i.transform).collect();
        assert_eq!(restored_tfs, orig_tfs);

        // Starting again and cancelling immediately restores original bed without adding undo entries.
        let undo_len_before_cancel = app.undo_stack.len();
        app.start_nest3d(&ctx);
        app.request_nest3d_cancel();
        for _ in 0..200 {
            app.poll_nest3d_task(&ctx);
            if !app.is_nest3d_running() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(!app.is_nest3d_running());
        assert_eq!(app.undo_stack.len(), undo_len_before_cancel);
        let after_cancel_tfs: Vec<_> = app.job.instances.iter().map(|i| i.transform).collect();
        assert_eq!(after_cancel_tfs, orig_tfs);
    }

    #[test]
    fn dragging_130_parts_skips_sync_collision_when_inactive_or_multi_select() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let pid = app.job.parts[0].id;
        for _ in 1..130 {
            let _ = app.job.add_instance(pid, IDENTITY_TRANSFORM).expect("add 130th");
        }
        assert_eq!(app.job.instances.len(), 130);

        let all_ids: Vec<nestcraft_core::model::InstanceId> =
            app.job.instances.iter().map(|i| i.id).collect();
        app.selected_set = all_ids.iter().copied().collect();
        app.selected = all_ids.first().copied();
        let drag_instances: Vec<(nestcraft_core::model::InstanceId, [f32; 3])> = app
            .job
            .instances
            .iter()
            .map(|i| (i.id, i.translation()))
            .collect();
        app.drag_state = Some(DragState {
            anchor_id: all_ids[0],
            instances: drag_instances,
            start_hit: [0.0, 0.0, 0.0],
            plane_z: 0.0,
            min_allowed_dz: 0.0,
        });

        // 1. With collision_check_active == false, dragging 130 overlapping parts must not run
        // collision detection or populate hl_slot.
        app.start_moving_layer(viewport::DragExclude::Instances(all_ids));
        assert!(app.calc_task.is_none());
        app.update_live_drag_collision();
        assert!(!app.collision_overlay_nonempty);
        assert!(app.hl_slot.lock().is_ok_and(|g| g.is_none()));

        // 2. Even with collision_check_active == true, multi-part drag (>1 part) skips synchronous
        // UI-thread collision_cache.sync and defers refresh to drag release.
        app.collision_check_active = true;
        let _ = app.collision_cache.sync(&app.job, COLLISION_VOXEL_PITCH_MM);
        for inst in &mut app.job.instances {
            inst.set_translation([12.0, 4.0, 0.0]);
        }
        app.update_live_drag_collision();
        assert!(app.calc_task.is_none());
        assert_ne!(
            app.collision_cache.diff(&app.job, COLLISION_VOXEL_PITCH_MM),
            nestcraft_core::collision::CollisionDiff::NoChange
        );
    }

    #[test]
    fn gravity_settle_dialog_runs_compacts_and_supports_undo_and_cancel() {
        let mut app = NestCraftApp::new();
        app.job.no_build_zone = None;
        app.job.wall_margin_mm = 5.0;
        app.job.min_z_mm = 0.0;
        app.job.clearance_mm = 2.0;
        app.add_sample_part();
        app.add_sample_part();
        assert_eq!(app.job.instances.len(), 2);

        let [cx, cy] = app.job.bed_center_xy();
        app.job.instances[0].set_translation([cx - 15.0, cy - 10.0, 25.0]);
        app.job.instances[1].set_translation([cx - 15.0, cy - 10.0, 65.0]);

        app.open_gravity_settle_dialog();
        assert!(app.gravity_settle_dialog_open);

        let orig_tfs: Vec<_> = app.job.instances.iter().map(|i| i.transform).collect();
        let ctx = egui::Context::default();
        app.start_gravity_settle(&ctx);
        assert!(app.is_nest3d_running());
        assert!(!app.gravity_settle_dialog_open);

        for _ in 0..200 {
            app.poll_nest3d_task(&ctx);
            if !app.is_nest3d_running() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(!app.is_nest3d_running());
        let res = app.gravity_settle_last_result.as_ref().expect("settle result");
        assert!(res.z_reduction_mm > 0.0, "expected Z compaction: {res:?}");
        assert!(!app.undo_stack.is_empty());

        // Single Ctrl+Z undo restores original transforms cleanly.
        assert!(app.undo());
        let restored_tfs: Vec<_> = app.job.instances.iter().map(|i| i.transform).collect();
        assert_eq!(restored_tfs, orig_tfs);

        // Cancel mid-flight restores original bed without pushing an undo entry.
        let undo_len_before_cancel = app.undo_stack.len();
        app.start_gravity_settle(&ctx);
        app.request_nest3d_cancel();
        for _ in 0..200 {
            app.poll_nest3d_task(&ctx);
            if !app.is_nest3d_running() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(!app.is_nest3d_running());
        assert_eq!(app.undo_stack.len(), undo_len_before_cancel);
        let after_cancel_tfs: Vec<_> = app.job.instances.iter().map(|i| i.transform).collect();
        assert_eq!(after_cancel_tfs, orig_tfs);
    }

    #[test]
    fn nest3d_default_max_z_limit_uses_on_bed_max_z_and_falls_back_to_ceiling() {
        use nestcraft_core::model::transform_from_translation_euler_deg;
        let box_of_height = |h: f32| {
            let p = vec![
                [0.0, 0.0, 0.0],
                [20.0, 0.0, 0.0],
                [20.0, 20.0, 0.0],
                [0.0, 20.0, 0.0],
                [0.0, 0.0, h],
                [20.0, 0.0, h],
                [20.0, 20.0, h],
                [0.0, 20.0, h],
            ];
            let i = vec![
                [0, 3, 2], [0, 2, 1], [4, 5, 6], [4, 6, 7],
                [0, 1, 5], [0, 5, 4], [2, 3, 7], [2, 7, 6],
                [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
            ];
            Arc::new(TriMesh::from_indexed(p, i).expect("box"))
        };
        let mut app = NestCraftApp::new();
        app.job.wall_margin_mm = 5.0;
        app.job.min_z_mm = 0.0;
        let [wx, _, machine_z] = app.job.machine.size_mm();
        let ceiling = machine_z - app.job.wall_margin_mm;

        // Empty bed falls back to machine Z ceiling.
        assert!((app.nest3d_default_max_z_limit_mm() - ceiling).abs() < 1e-3);

        let [cx, cy] = app.job.bed_center_xy();
        let on_bed = app.job.add_part("OnBed", box_of_height(42.0));
        let _ = app
            .job
            .add_instance(on_bed, transform_from_translation_euler_deg([cx, cy, 0.0], [0.0; 3]))
            .expect("on_bed");
        assert!((app.nest3d_default_max_z_limit_mm() - 42.0).abs() < 1e-3);

        // Taller part outside the bed is ignored.
        let off_bed = app.job.add_part("OffBed", box_of_height(180.0));
        let _ = app
            .job
            .add_instance(off_bed, transform_from_translation_euler_deg([wx + 80.0, cy, 0.0], [0.0; 3]))
            .expect("off_bed");
        assert!((app.nest3d_default_max_z_limit_mm() - 42.0).abs() < 1e-3);

        // Hidden taller part on the bed is ignored.
        let hidden = app.job.add_part("Hidden", box_of_height(150.0));
        let hidden_id = app
            .job
            .add_instance(hidden, transform_from_translation_euler_deg([cx + 25.0, cy, 0.0], [0.0; 3]))
            .expect("hidden");
        app.job.instances.iter_mut().find(|i| i.id == hidden_id).expect("inst").hidden = true;
        assert!((app.nest3d_default_max_z_limit_mm() - 42.0).abs() < 1e-3);

        // On-bed height exceeding machine ceiling clamps to ceiling.
        app.job.wall_margin_mm = 200.0;
        let clamped_ceiling = (machine_z - 200.0).max(1.0);
        let tall_bed = app.job.add_part("TallBed", box_of_height(clamped_ceiling - 1.0));
        let _ = app
            .job
            .add_instance(tall_bed, transform_from_translation_euler_deg([cx, cy, 2.0], [0.0; 3]))
            .expect("tall_bed");
        assert!((app.nest3d_default_max_z_limit_mm() - clamped_ceiling).abs() < 1e-3);
    }

    #[test]
    fn nesting_and_gravity_settle_default_to_selected_only() {
        assert!(nestcraft_core::nest2d::Nest2dConfig::default().selected_only);
        assert!(nestcraft_core::nest3d::Nest3dConfig::default().selected_only);
        assert!(nestcraft_core::compact::GravitySettleConfig::default().selected_only);

        let mut app = NestCraftApp::new();
        app.add_sample_part();
        assert!(!app.selected_set.is_empty());

        app.nest2d_config.selected_only = false;
        app.nest3d_config.selected_only = false;
        app.gravity_settle_config.selected_only = false;
        app.open_nest2d_dialog();
        app.open_nest3d_dialog();
        app.open_gravity_settle_dialog();
        assert!(app.nest2d_config.selected_only);
        assert!(app.nest3d_config.selected_only);
        assert!(app.gravity_settle_config.selected_only);

        app.select_instance(None);
        assert!(app.selected_set.is_empty());
        app.open_nest2d_dialog();
        app.open_nest3d_dialog();
        app.open_gravity_settle_dialog();
        assert!(!app.nest2d_config.selected_only);
        assert!(!app.nest3d_config.selected_only);
        assert!(!app.gravity_settle_config.selected_only);
    }

    #[test]
    fn poll_nest3d_task_coalesces_live_transforms_and_dirties_scene() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.add_sample_part();
        let id0 = app.job.instances[0].id;
        let id1 = app.job.instances[1].id;
        app.scene_dirty = false;

        let (tx, rx) = std::sync::mpsc::channel();
        let tf_old = [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]];
        let tf_new_0 = [[1.0, 0.0, 0.0, 42.0], [0.0, 1.0, 0.0, 18.0], [0.0, 0.0, 1.0, 5.0]];
        let tf_new_1 = [[1.0, 0.0, 0.0, 88.0], [0.0, 1.0, 0.0, 24.0], [0.0, 0.0, 1.0, 12.0]];

        let mk_prog = |max_z: f32, live: Option<Vec<(nestcraft_core::model::InstanceId, nestcraft_core::model::Transform3x4)>>| {
            nestcraft_core::nest3d::Nest3dProgress {
                phase: nestcraft_core::nest3d::Nest3dPhase::Constructive,
                label: "Constructive".to_owned(),
                done: 1,
                total: 2,
                best_max_z_mm: max_z,
                best_density_pct: 12.0,
                best_placed: 2,
                best_overflow: 0,
                generation: 1,
                elapsed_ms: 15,
                live_transforms: live,
                catalog_snapshot: None,
                latest_instance_profile: None,
            }
        };

        tx.send(Nest3dMsg::Progress(mk_prog(30.0, Some(vec![(id0, tf_old), (id1, tf_old)]))))
            .expect("send 1");
        tx.send(Nest3dMsg::Progress(mk_prog(22.0, Some(vec![(id0, tf_new_0), (id1, tf_new_1)]))))
            .expect("send 2");
        tx.send(Nest3dMsg::Progress(mk_prog(22.0, None)))
            .expect("send 3");

        app.nest3d_task = Some(ActiveNest3dTask {
            cancel: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
            stop_and_apply: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
            pre_nest_snapshot: app.snapshot(),
            started_at: std::time::Instant::now(),
            latest: mk_prog(50.0, None),
            rx,
        });

        let ctx = egui::Context::default();
        app.poll_nest3d_task(&ctx);
        assert!(app.scene_dirty);
        assert_eq!(app.job.instances[0].transform, tf_new_0);
        assert_eq!(app.job.instances[1].transform, tf_new_1);
        let task = app.nest3d_task.as_ref().expect("still active");
        assert!((task.latest.best_max_z_mm - 22.0).abs() < 1e-4);
        drop(tx);
    }

    #[test]
    fn nest3d_worker_panic_and_disconnect_report_failure_not_cancel() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let original_tf = app.job.instances[0].transform;
        let ctx = egui::Context::default();

        // 1. Channel disconnect without a terminal message reports an error and restores the bed.
        let (tx, rx) = std::sync::mpsc::channel();
        drop(tx);
        app.job.instances[0].transform[0][3] += 25.0;
        app.nest3d_task = Some(ActiveNest3dTask {
            cancel: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
            stop_and_apply: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
            pre_nest_snapshot: {
                let mut snap = app.snapshot();
                snap.job.instances[0].transform = original_tf;
                snap
            },
            started_at: std::time::Instant::now(),
            latest: nestcraft_core::nest3d::Nest3dProgress {
                phase: nestcraft_core::nest3d::Nest3dPhase::Compacting,
                label: "Compacting".to_owned(),
                done: 0,
                total: 1,
                best_max_z_mm: 20.0,
                best_density_pct: 5.0,
                best_placed: 1,
                best_overflow: 0,
                generation: 0,
                elapsed_ms: 0,
                live_transforms: None,
                catalog_snapshot: None,
                latest_instance_profile: None,
            },
            rx,
        });
        app.poll_nest3d_task(&ctx);
        assert!(app.nest3d_task.is_none());
        assert_eq!(app.job.instances[0].transform, original_tf);
        assert!(
            app.status.contains("3D Nest error:") && app.status.contains("unexpectedly"),
            "unexpected disconnect status: {}",
            app.status
        );

        // 2. Worker panic is caught by catch_unwind and surfaced in status.
        let initial_progress = nestcraft_core::nest3d::Nest3dProgress {
            phase: nestcraft_core::nest3d::Nest3dPhase::Compacting,
            label: "Compacting".to_owned(),
            done: 0,
            total: 1,
            best_max_z_mm: 20.0,
            best_density_pct: 5.0,
            best_placed: 1,
            best_overflow: 0,
            generation: 0,
            elapsed_ms: 0,
            live_transforms: None,
            catalog_snapshot: None,
            latest_instance_profile: None,
        };
        app.spawn_nest3d_task(&ctx, initial_progress, "running...", |_, _, _, _, _, _, _| {
            panic!("boom in settle");
        });
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while app.nest3d_task.is_some() && std::time::Instant::now() < deadline {
            app.poll_nest3d_task(&ctx);
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(app.nest3d_task.is_none());
        assert_eq!(app.job.instances[0].transform, original_tf);
        assert!(
            app.status.contains("worker panic: boom in settle"),
            "unexpected panic status: {}",
            app.status
        );
    }

    #[test]
    fn nested_parts_are_deselected_while_overflow_stays_selected() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.add_sample_part();
        let id0 = app.job.instances[0].id;
        let id1 = app.job.instances[1].id;
        app.selected_set.insert(id0);
        app.selected_set.insert(id1);
        app.selected = Some(id0);
        app.selection_anchor = Some(id0);

        // Place id0 inside the bed and id1 outside (+X overflow strip).
        let ([bx0, by0], [bx1, _]) = app.job.bed_xy_bounds();
        let in_bed_tf = [
            [1.0, 0.0, 0.0, bx0 + 30.0],
            [0.0, 1.0, 0.0, by0 + 30.0],
            [0.0, 0.0, 1.0, 10.0],
        ];
        let overflow_tf = [
            [1.0, 0.0, 0.0, bx1 + 80.0],
            [0.0, 1.0, 0.0, by0 + 30.0],
            [0.0, 0.0, 1.0, 10.0],
        ];

        let (tx, rx) = std::sync::mpsc::channel();
        let prog = nestcraft_core::nest3d::Nest3dProgress {
            phase: nestcraft_core::nest3d::Nest3dPhase::Constructive,
            label: "Constructive".to_owned(),
            done: 1,
            total: 2,
            best_max_z_mm: 20.0,
            best_density_pct: 5.0,
            best_placed: 1,
            best_overflow: 1,
            generation: 0,
            elapsed_ms: 5,
            live_transforms: Some(vec![(id0, in_bed_tf), (id1, overflow_tf)]),
            catalog_snapshot: None,
            latest_instance_profile: None,
        };
        tx.send(Nest3dMsg::Progress(prog.clone())).expect("send");
        app.nest3d_task = Some(ActiveNest3dTask {
            cancel: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
            stop_and_apply: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
            pre_nest_snapshot: app.snapshot(),
            started_at: std::time::Instant::now(),
            latest: prog,
            rx,
        });

        let ctx = egui::Context::default();
        app.poll_nest3d_task(&ctx);
        assert!(
            !app.selected_set.contains(&id0),
            "in-bounds nested part should be deselected"
        );
        assert!(
            app.selected_set.contains(&id1),
            "overflow part outside bed should remain selected"
        );
        assert_eq!(app.selected, Some(id1));

        // In-place 2D deselects even when outside the platform.
        app.deselect_nested_instances([id1], false);
        assert!(app.selected_set.is_empty());
        assert_eq!(app.selected, None);
        drop(tx);
    }

    #[test]
    fn undo_clears_transient_interaction_and_modal_flags() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let iid = app.selected.expect("selected");
        app.nudge_selected([5.0, 0.0, 0.0]);

        app.rotate_gizmo_open = true;
        app.rotate_drag = Some(RotateDragState {
            pivot: [0.0; 3],
            pivot_screen: egui::pos2(10.0, 10.0),
            axis: 2,
            angle_rad: 0.5,
            prev_pos: egui::pos2(20.0, 10.0),
            edge_tangent: egui::vec2(0.0, 1.0),
            instances: vec![(iid, IDENTITY_TRANSFORM)],
        });
        app.box_select = Some(BoxSelectState {
            start: egui::pos2(0.0, 0.0),
            current: egui::pos2(50.0, 50.0),
            additive: false,
        });
        app.zoom_rect = Some((egui::pos2(0.0, 0.0), egui::pos2(50.0, 50.0)));
        app.zoom_rect_mode = true;
        app.color_picker.undo_pushed = true;

        assert!(app.undo());
        assert!(app.rotate_drag.is_none());
        assert!(!app.rotate_gizmo_open);
        assert!(app.box_select.is_none());
        assert!(app.zoom_rect.is_none());
        assert!(!app.zoom_rect_mode);
        assert!(!app.color_picker.undo_pushed);
    }

    #[test]
    fn cleaning_sheet_renders_crisp_white_background_png_in_printing_orientation() {
        use crate::cleaning_sheet::{
            ISO_PITCH_RAD, ISO_YAW_RAD, PRINT_NEUTRAL_RGB, fit_ortho_camera, render_part_png,
            trimesh_to_scene,
        };
        use nestcraft_core::model::transform_from_translation_euler_deg;

        let mesh = create_sample_bracket_mesh(0).expect("sample mesh");
        let tr = transform_from_translation_euler_deg([40.0, 50.0, 10.0], [35.0, 0.0, 90.0]);

        let (scene, bounds) = trimesh_to_scene(&mesh, &tr, PRINT_NEUTRAL_RGB);
        let positions = scene
            .meshes
            .first()
            .map(|sm| sm.mesh.positions.as_slice())
            .unwrap_or(&[]);
        let cam = fit_ortho_camera(positions, &bounds, ISO_YAW_RAD, ISO_PITCH_RAD);
        let canvas = solidcraft_viewport::render(&scene, &cam, 128, 128);
        assert_eq!(canvas.rgba.len(), 128 * 128 * 4);
        // Corner pixel (0, 0) must be pure white paper background
        assert_eq!(&canvas.rgba[0..4], &[255, 255, 255, 255]);
        // Interior must contain shaded part pixels (non-white)
        let non_white = canvas
            .rgba
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|px| px[0] < 250 || px[1] < 250 || px[2] < 250)
            .count();
        assert!(non_white > 100, "expected shaded part pixels, found {non_white}");

        let png_bytes = render_part_png(
            None,
            &mesh,
            &tr,
            PRINT_NEUTRAL_RGB,
            ISO_YAW_RAD,
            ISO_PITCH_RAD,
            256,
        );
        assert!(png_bytes.starts_with(b"\x89PNG\r\n\x1a\n"));
        assert_eq!(&png_bytes[12..16], b"IHDR");
        let w = u32::from_be_bytes([png_bytes[16], png_bytes[17], png_bytes[18], png_bytes[19]]);
        let h = u32::from_be_bytes([png_bytes[20], png_bytes[21], png_bytes[22], png_bytes[23]]);
        assert_eq!((w, h), (256, 256));
    }

    #[test]
    fn cleaning_sheet_end_to_end_groups_and_embeds_pngs() {
        use crate::cleaning_sheet::render_cleaning_sheet_thumbnails;
        use nestcraft_core::cleaning_sheet::{
            CleaningSheet, CleaningSheetConfig, CleaningSheetScope, CleaningSheetViewMode,
        };

        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let i1 = app.selected.expect("i1");
        let pid = app.job.instances[0].part_id;
        let tr2 = nestcraft_core::model::transform_from_translation_euler_deg(
            [60.0, 20.0, 0.0],
            [0.0, 0.0, 90.0],
        );
        let i2 = app.job.add_instance(pid, tr2).expect("i2");
        app.select_instance(Some(i1));
        app.toggle_select_instance(i2);

        app.job.metadata.requested_date = "2026-12-31".to_owned();
        let cfg = CleaningSheetConfig {
            scope: CleaningSheetScope::Selected,
            group_identical: true,
            view_mode: CleaningSheetViewMode::DualIsoAndOpposite,
            ..Default::default()
        };
        let mut sheet = CleaningSheet::collect(
            &app.job,
            &app.selected_set,
            "TestBed".to_owned(),
            cfg,
        );
        assert_eq!(sheet.total_instances, 2);
        assert_eq!(sheet.items.len(), 1);
        assert_eq!(sheet.items[0].qty, 2);

        render_cleaning_sheet_thumbnails(
            &mut sheet,
            &app.job,
            None,
            (app.camera.yaw, app.camera.pitch),
            None,
        );
        assert!(sheet.items[0].thumb_primary_png.starts_with(b"\x89PNG\r\n\x1a\n"));
        assert!(
            sheet.items[0]
                .thumb_secondary_png
                .as_ref()
                .is_some_and(|p| p.starts_with(b"\x89PNG\r\n\x1a\n"))
        );

        let html = sheet.to_html();
        assert!(html.contains("TestBed"));
        assert!(html.contains("data:image/png;base64,"));
        assert!(html.contains("&times;2"));
        assert!(html.contains("Requested Date"));
        assert!(html.contains("<strong><span dir=\"auto\">2026-12-31</span></strong>"));
        assert!(html.contains("Priority"));
        assert!(html.contains("aria-label=\"Priority\""));
    }

    fn test_torus_mesh(major_r: f32, minor_r: f32, seg_u: usize, seg_v: usize) -> Arc<TriMesh> {
        let mut pos = Vec::with_capacity(seg_u * seg_v);
        let mut idx = Vec::with_capacity(seg_u * seg_v * 2);
        for iu in 0..seg_u {
            let u = (iu as f32 / seg_u as f32) * std::f32::consts::TAU;
            let (cu, su) = (u.cos(), u.sin());
            for iv in 0..seg_v {
                let v = (iv as f32 / seg_v as f32) * std::f32::consts::TAU;
                let (cv, sv) = (v.cos(), v.sin());
                let r = major_r + minor_r * cv;
                pos.push([r * cu, r * su, minor_r * sv]);
            }
        }
        for iu in 0..seg_u {
            let iu1 = (iu + 1) % seg_u;
            for iv in 0..seg_v {
                let iv1 = (iv + 1) % seg_v;
                let a = (iu * seg_v + iv) as u32;
                let b = (iu1 * seg_v + iv) as u32;
                let c = (iu1 * seg_v + iv1) as u32;
                let d = (iu * seg_v + iv1) as u32;
                idx.push([a, b, c]);
                idx.push([a, c, d]);
            }
        }
        Arc::new(TriMesh::from_indexed(pos, idx).expect("valid torus"))
    }

    #[test]
    fn interlock_check_detects_linked_rings_highlights_and_toggles_cleanly() {
        use nestcraft_core::model::transform_from_translation_euler_deg;

        let mut app = NestCraftApp::new();
        let pid = app.job.add_part("Torus", test_torus_mesh(20.0, 3.0, 24, 12));
        let a = app
            .job
            .add_instance(pid, transform_from_translation_euler_deg([50.0, 50.0, 30.0], [0.0, 0.0, 0.0]))
            .expect("ring a");
        let b = app
            .job
            .add_instance(pid, transform_from_translation_euler_deg([70.0, 50.0, 30.0], [90.0, 0.0, 0.0]))
            .expect("ring b");

        // Pressing Interlock Check toggles active and starts progress-tracked background check.
        app.toggle_interlock_check();
        assert!(app.interlock_check_active);
        assert!(app.calc_task.as_ref().is_some_and(|t| t.title == "Interlock Check" && t.show_progress));

        // Toggling off mid-flight cancels task cleanly; toggling back on restarts it.
        app.toggle_interlock_check();
        assert!(!app.interlock_check_active);
        assert!(app.calc_task.is_none());

        app.toggle_interlock_check();
        assert!(app.interlock_check_active);
        let ctx = egui::Context::default();
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(10);
        while app.calc_task.is_some() && std::time::Instant::now() < deadline {
            app.poll_calc_task(&ctx);
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(app.calc_task.is_none(), "interlock task should complete within timeout");
        assert_eq!(app.scene_cache.interlock_ids, HashSet::from([a, b]));
        assert!(app.collision_overlay_nonempty);
        assert!(app.hl_slot.lock().is_ok_and(|g| g.as_ref().is_some_and(|s| !s.lines.is_empty())));
        assert!(app.status.contains("2 trapped part(s) in 1 cluster(s)"), "status={}", app.status);

        // If Collision Check is also enabled and marked dirty, both checks chain cleanly without dropping interlock.
        app.collision_check_active = true;
        app.mark_dirty();
        while (app.calc_task.is_some() || app.interlock_dirty) && std::time::Instant::now() < deadline {
            app.poll_calc_task(&ctx);
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(app.calc_task.is_none());
        assert!(!app.interlock_dirty);
        assert_eq!(app.scene_cache.interlock_ids, HashSet::from([a, b]));

        // Disabling Collision Check preserves Interlock Check highlight; disabling Interlock clears it.
        app.toggle_collision_check();
        assert!(!app.collision_check_active);
        assert!(app.collision_overlay_nonempty);
        assert_eq!(app.scene_cache.interlock_ids, HashSet::from([a, b]));

        app.toggle_interlock_check();
        assert!(!app.interlock_check_active);
        assert!(app.scene_cache.interlock_ids.is_empty());
        assert!(!app.collision_overlay_nonempty);
        assert_eq!(app.status, "Interlock Check disabled");
    }

    #[test]
    fn stair_highlight_toggles_updates_on_tilt_and_clears_overlay() {
        let mut app = NestCraftApp::new();
        let cube = std::sync::Arc::new(nestcraft_core::primitives::box_mesh(20.0, 20.0, 20.0).expect("cube"));
        let pid = app.job.add_part("Cube", cube);
        let iid = app
            .job
            .add_instance(pid, nestcraft_core::model::IDENTITY_TRANSFORM)
            .expect("inst");

        // Axis-aligned cube has no shallow stair-stepping faces.
        app.toggle_stair_highlight();
        assert!(app.stair.open);
        let rep = app.stair.report.as_ref().expect("stair report");
        assert_eq!(rep.total_stair_tris, 0);
        assert!(!app.collision_overlay_nonempty);

        // Tilting the cube by 12 degrees exposes top and bottom shallow faces.
        if let Some(inst) = app.job.instances.iter_mut().find(|i| i.id == iid) {
            inst.transform =
                nestcraft_core::model::transform_from_translation_euler_deg([0.0, 0.0, 10.0], [12.0, 0.0, 0.0]);
        }
        app.mark_dirty();
        let rep = app.stair.report.as_ref().expect("updated stair report");
        assert_eq!(rep.total_stair_tris, 4);
        assert_eq!(rep.affected_part_count, 1);
        assert!(app.collision_overlay_nonempty);

        // Toggling off clears the report and overlay.
        app.toggle_stair_highlight();
        assert!(!app.stair.open);
        assert!(app.stair.report.is_none());
        assert!(!app.collision_overlay_nonempty);
        assert_eq!(app.status, "Stair Highlight disabled");
    }

    #[test]
    fn library_parametric_shapes_add_to_chamber_with_undo() {
        let mut app = NestCraftApp::new();
        assert!(app.job.instances.is_empty());

        for shape_idx in 0..5 {
            app.library.shape_idx = shape_idx;
            app.add_current_parametric_part();
            assert!(app.library.last_error.is_none());
        }
        assert_eq!(app.job.instances.len(), 5);
        assert_eq!(app.job.parts.len(), 5);

        // Undo removes the last added parametric part cleanly.
        app.undo();
        assert_eq!(app.job.instances.len(), 4);
    }

    #[test]
    fn library_permanent_stl_storage_roundtrips_import_save_load_and_delete() {
        let dir = std::env::temp_dir().join("nestcraft_test_library_roundtrip");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");

        let box_mesh =
            nestcraft_core::primitives::box_mesh(20.0, 20.0, 20.0).expect("calibration box");
        let saved = crate::library::save_mesh_to_library_dir(&dir, "Calibration Cube", &box_mesh)
            .expect("save mesh");
        assert_eq!(saved.name, "Calibration Cube");
        assert_eq!(saved.triangle_count, 12);

        // Saving with the same name creates a unique file instead of overwriting.
        let saved2 = crate::library::save_mesh_to_library_dir(&dir, "Calibration Cube", &box_mesh)
            .expect("save duplicate name");
        assert_ne!(saved.path, saved2.path);

        // Import an external STL into the library directory.
        let ext_stl_path = dir.join("external_src.bin");
        let stl_bytes =
            nestcraft_core::io::stl::write_binary_stl(&box_mesh, None).expect("encode stl");
        std::fs::write(&ext_stl_path, stl_bytes).expect("write external stl");
        let imported = crate::library::import_stl_to_library_dir(&dir, &ext_stl_path)
            .expect("import stl to library");
        assert_eq!(imported.name, "external_src");

        let entries = crate::library::load_library_entries_from_dir(&dir);
        assert_eq!(entries.len(), 3);

        crate::library::delete_library_entry(&saved2).expect("delete library entry");
        let after_delete = crate::library::load_library_entries_from_dir(&dir);
        assert_eq!(after_delete.len(), 2);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn quote_report_renders_four_views_and_exports_pdf_and_html() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let rep = app.build_export_report();
        assert_eq!(rep.included_parts.len(), 1);
        assert!(rep.views.iso_png.starts_with(b"\x89PNG\r\n\x1a\n"));
        assert!(rep.views.front_png.starts_with(b"\x89PNG\r\n\x1a\n"));
        assert!(rep.views.top_png.starts_with(b"\x89PNG\r\n\x1a\n"));
        assert!(rep.views.side_png.starts_with(b"\x89PNG\r\n\x1a\n"));

        let pdf = rep.to_pdf().expect("export quote pdf");
        assert!(pdf.starts_with(b"%PDF-"));
        assert!(pdf.windows(5).any(|w| w == b"%%EOF"));
        assert!(pdf.windows(5).any(|w| w == b"ImIso"));
        assert!(pdf.windows(7).any(|w| w == b"ImFront"));
        assert!(pdf.windows(5).any(|w| w == b"ImTop"));
        assert!(pdf.windows(6).any(|w| w == b"ImSide"));

        let html = rep.to_html();
        assert!(html.contains("Outbox"));
        assert!(html.contains("Handling"));
        assert!(html.contains("data:image/png;base64,"));

        // Verify quoting.json round-trip persistence.
        let dir = std::env::temp_dir().join("nestcraft_quoting_cfg_test");
        let _ = std::fs::remove_dir_all(&dir);
        app.quoting_config.company_name = "Hirsh Prototypes".to_owned();
        app.quoting_config.part_margin = 1.35;
        save_quoting_config_to_dir(&dir, &app.quoting_config).expect("save quoting config");
        let loaded = load_quoting_config_from_dir(&dir).expect("load quoting config");
        assert_eq!(loaded.company_name, "Hirsh Prototypes");
        assert!((loaded.part_margin - 1.35).abs() < 1e-9);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn post_process_applies_individually_to_all_selected_parts() {
        use crate::ui_parts_panel::inspector::PostProcessEdit;
        use nestcraft_core::model::ThreadedInsertSpec;

        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.add_sample_part();
        app.add_sample_part();
        assert_eq!(app.job.instances.len(), 3);

        let id0 = app.job.instances[0].id;
        let id1 = app.job.instances[1].id;
        let id2 = app.job.instances[2].id;
        let pid0 = app.job.instances[0].part_id;
        let pid1 = app.job.instances[1].part_id;
        let pid2 = app.job.instances[2].part_id;
        assert_ne!(pid0, pid1);
        assert_ne!(pid1, pid2);

        // Give part 1 pre-existing individual settings that must be preserved.
        if let Some(p1) = app.job.part_mut(pid1) {
            p1.quoting.paint_coating = true;
            p1.quoting.paint_spec = "Matte Grey".to_owned();
            p1.quoting.dye_color = "Navy".to_owned();
        }

        // Select parts 0 and 1 (leave part 2 unselected).
        app.select_instance(Some(id0));
        app.toggle_select_instance(id1);
        assert_eq!(app.selected_part_ids(), vec![pid0, pid1]);

        app.apply_post_process_to_selected(&PostProcessEdit::SetAmtBlast(true));
        app.apply_post_process_to_selected(&PostProcessEdit::SetDyeDipping(true));
        app.apply_post_process_to_selected(&PostProcessEdit::SetServiceabilityTag(true));
        app.apply_post_process_to_selected(&PostProcessEdit::SetInspections(true));
        app.apply_post_process_to_selected(&PostProcessEdit::SetCutAndGlued(true));
        app.apply_post_process_to_selected(&PostProcessEdit::AddInsert(
            ThreadedInsertSpec::from_catalog("m3", 4),
        ));
        app.apply_post_process_to_selected(&PostProcessEdit::SetShopNotes("Check threads".to_owned()));

        let q0 = app
            .job
            .effective_instance_quoting(&app.job.instances[0])
            .expect("inst 0");
        let q1 = app
            .job
            .effective_instance_quoting(&app.job.instances[1])
            .expect("inst 1");
        let q2 = app
            .job
            .effective_instance_quoting(&app.job.instances[2])
            .expect("inst 2");

        assert!(q0.amt_blast && q1.amt_blast && !q2.amt_blast);
        assert!(q0.serviceability_tag && q1.serviceability_tag && !q2.serviceability_tag);
        assert!(q0.inspections && q1.inspections && !q2.inspections);
        assert!(q0.cut_and_glued && q1.cut_and_glued && !q2.cut_and_glued);
        assert!(q0.badges().iter().any(|b| b == "Serviceability Tag"));
        assert!(q0.badges().iter().any(|b| b == "Inspections"));
        assert!(q0.badges().iter().any(|b| b == "Cut & Glued"));
        assert!(q0.dye_dipping && q1.dye_dipping && !q2.dye_dipping);
        assert_eq!(q0.dye_color, "Black");
        assert_eq!(q1.dye_color, "Navy");
        assert!(!q0.paint_coating);
        assert!(q1.paint_coating && q1.paint_spec == "Matte Grey");
        assert_eq!(q0.inserts.len(), 1);
        assert_eq!(q1.inserts.len(), 1);
        assert!(q2.inserts.is_empty());

        assert_eq!(q0.shop_notes, "Check threads");
        assert_eq!(q1.shop_notes, "Check threads");
        assert!(q2.shop_notes.is_empty());

        // Now duplicate part 0 and give the new instance a distinct dye color.
        app.select_instance(Some(id0));
        app.duplicate_selected();
        let id_dup = app.selected.expect("dup");
        assert_eq!(app.job.instances.last().expect("last").part_id, pid0);
        app.apply_post_process_to_selected(&PostProcessEdit::SetDyeColor("White".to_owned()));
        let q0_after = app
            .job
            .effective_instance_quoting(&app.job.instances[0])
            .expect("inst 0");
        let q_dup = app
            .job
            .effective_instance_quoting(app.job.instances.iter().find(|i| i.id == id_dup).expect("dup"))
            .expect("dup");
        assert_eq!(q0_after.dye_color, "Black");
        assert_eq!(q_dup.dye_color, "White");
        let _ = id2;
    }

    #[test]
    fn select_all_instances_context_action_selects_matching_part_id_only() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.duplicate_selected();
        let pid_a = app.job.instances[0].part_id;
        app.add_sample_part();
        let pid_b = app.job.instances[2].part_id;
        assert_ne!(pid_a, pid_b);

        app.apply_instance_context_action(
            crate::ui_parts_panel::InstanceContextAction::SelectAllInstances(pid_a),
        );
        assert_eq!(app.selected_set.len(), 2);
        assert!(app.selected_set.contains(&app.job.instances[0].id));
        assert!(app.selected_set.contains(&app.job.instances[1].id));
        assert!(!app.selected_set.contains(&app.job.instances[2].id));
    }

    #[test]
    fn rename_part_context_action_updates_name_and_supports_undo() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let pid = app.job.instances[0].part_id;
        let orig = app.job.part(pid).expect("proto").name.clone();

        app.apply_instance_context_action(
            crate::ui_parts_panel::InstanceContextAction::RenamePart(pid),
        );
        assert!(app.rename_part_dlg.open);
        assert_eq!(app.rename_part_dlg.part_id, Some(pid));
        assert_eq!(app.rename_part_dlg.name, orig);
        assert!(app.any_blocking_modal_open());

        assert!(!app.apply_rename_part(pid, "   "));
        assert_eq!(app.job.part(pid).expect("proto").name, orig);

        assert!(app.apply_rename_part(pid, "  Renamed Bracket  "));
        assert_eq!(app.job.part(pid).expect("proto").name, "Renamed Bracket");
        assert!(app.undo());
        assert_eq!(app.job.part(pid).expect("proto").name, orig);
    }

    #[test]
    fn quote_search_dirs_roundtrip_and_find_matching_order_folders() {
        use crate::ui_modals::quote_search::{
            ScanOptions, filter_indexed_quote_dirs, index_quote_order_dirs_cancellable,
            index_quote_order_dirs_with_options, is_quote_or_order_dir_name,
            load_quote_search_dirs_from_dir, load_quote_search_index_from_dir,
            save_quote_search_dirs_to_dir, save_quote_search_index_to_dir,
            search_quote_order_dirs,
        };

        assert!(is_quote_or_order_dir_name("SO-2026-1042"));
        assert!(is_quote_or_order_dir_name("so_100"));
        assert!(is_quote_or_order_dir_name("PQ2026-55"));
        assert!(is_quote_or_order_dir_name("pq 12"));
        assert!(!is_quote_or_order_dir_name("Q-2026-1042"));
        assert!(!is_quote_or_order_dir_name("Acme"));
        assert!(!is_quote_or_order_dir_name("STL"));
        assert!(!is_quote_or_order_dir_name("S"));
        assert!(!is_quote_or_order_dir_name(""));

        let dir = std::env::temp_dir().join(format!("nestcraft_quote_search_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let orders_root = dir.join("orders_root_token");
        let so_folder = orders_root.join("2026").join("Acme").join("SO-2026-1042_Bracket");
        let so_stl_sub = so_folder.join("STL");
        let pq_folder = orders_root.join("pq-2026-1099_Beta_Clip");
        let irrelevant = orders_root.join("Q-2026-1042_Acme_Old");
        assert!(std::fs::create_dir_all(&so_stl_sub).is_ok());
        assert!(std::fs::create_dir_all(&pq_folder).is_ok());
        assert!(std::fs::create_dir_all(&irrelevant).is_ok());
        assert!(std::fs::write(so_folder.join("acme_bed.nestc"), b"dummy").is_ok());

        save_quote_search_dirs_to_dir(&dir, &[orders_root.clone()]).expect("save dirs");
        let loaded = load_quote_search_dirs_from_dir(&dir);
        assert_eq!(loaded, vec![orders_root.clone()]);

        // Empty query returns only SO* and PQ* directories (no intermediate or STL/Q-* folders).
        let all_hits = search_quote_order_dirs(&loaded, "", 20);
        let names: Vec<&str> = all_hits.iter().map(|h| h.name.as_str()).collect();
        assert_eq!(names, vec!["pq-2026-1099_Beta_Clip", "SO-2026-1042_Bracket"]);

        // Query matches relative path (parent customer + SO number) and finds .nestc files.
        let hits = search_quote_order_dirs(&loaded, "1042 acme", 20);
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].name, "SO-2026-1042_Bracket");
        assert_eq!(hits[0].nestc_files.len(), 1);

        // Tokens appearing only in the configured root path must not match.
        let root_hits = search_quote_order_dirs(&loaded, "orders_root_token", 20);
        assert!(root_hits.is_empty());

        // Persisted index cache round-trips for matching dirs and invalidates when dirs change.
        let built_index = index_quote_order_dirs_cancellable(&loaded, None);
        save_quote_search_index_to_dir(&dir, &loaded, &built_index).expect("save index");
        let cached = load_quote_search_index_from_dir(&dir, &loaded).expect("load cached index");
        assert_eq!(cached.folders, built_index.folders);
        let mismatched = load_quote_search_index_from_dir(&dir, &[dir.join("other_root")]);
        assert!(mismatched.is_none());

        // Opening the dialog only triggers an automatic scan when no index has been loaded yet.
        let mut app = NestCraftApp::new();
        app.quote_search.dirs = loaded.clone();
        app.quote_search.index = cached;
        app.quote_search.index_loaded = true;
        app.quote_search.index_dirty = false;
        app.open_quote_search_dialog();
        assert!(!app.quote_search.index_dirty);
        assert!(app.quote_search.filter_dirty);

        app.quote_search.index_loaded = false;
        app.quote_search.index_dirty = false;
        app.open_quote_search_dialog();
        assert!(app.quote_search.index_dirty);

        // Rescan minimizes the popup, runs in background, and raises the finished banner when done.
        let ctx = egui::Context::default();
        app.trigger_quote_search_rescan(&ctx);
        assert!(!app.quote_search.open, "rescan should minimize the quote search popup");
        for _ in 0..200 {
            app.poll_quote_index(&ctx);
            if app.quote_search.index_rx.is_none() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(app.quote_search.index_rx.is_none());
        let (banner_count, _) = app
            .quote_search
            .scan_finished_banner
            .expect("finished banner should appear after background rescan");
        assert_eq!(banner_count, built_index.folders.len());

        // Re-opening the dialog clears the finished banner.
        app.open_quote_search_dialog();
        assert!(app.quote_search.scan_finished_banner.is_none());

        // Fast default scan skips nested SO/PQ inside an already-matched SO folder and stops at depth 4;
        // deep scan (depth 6, descend_into_matches) finds both.
        let nested_so = so_folder.join("SO-nested-inside");
        let deep_so = orders_root
            .join("d1")
            .join("d2")
            .join("d3")
            .join("d4")
            .join("SO-depth5");
        assert!(std::fs::create_dir_all(&nested_so).is_ok());
        assert!(std::fs::create_dir_all(&deep_so).is_ok());

        let fast_idx = index_quote_order_dirs_with_options(
            &loaded,
            ScanOptions::for_ui(false, false),
            None,
            None,
            None,
            None,
        );
        let fast_names: Vec<&str> = fast_idx.folders.iter().map(|f| f.name.as_str()).collect();
        assert!(!fast_names.contains(&"SO-nested-inside"));
        assert!(!fast_names.contains(&"SO-depth5"));
        assert!(!fast_idx.leaf_mtimes.is_empty());

        let deep_idx = index_quote_order_dirs_with_options(
            &loaded,
            ScanOptions::for_ui(true, false),
            None,
            None,
            None,
            None,
        );
        let deep_names: Vec<&str> = deep_idx.folders.iter().map(|f| f.name.as_str()).collect();
        assert!(deep_names.contains(&"SO-nested-inside"));
        assert!(deep_names.contains(&"SO-depth5"));

        // Incremental (Quick) scan preserves folders and leaf_mtimes from cache.
        let inc_idx = index_quote_order_dirs_with_options(
            &loaded,
            ScanOptions::for_ui(false, true),
            Some(&fast_idx),
            None,
            None,
            None,
        );
        assert_eq!(inc_idx.folders, fast_idx.folders);
        assert_eq!(inc_idx.leaf_mtimes, fast_idx.leaf_mtimes);

        // Partial sort returns exact top-K ordering when max_results < total matches.
        let (top1, total) = filter_indexed_quote_dirs(&fast_idx, "", 1);
        assert_eq!(total, 2);
        assert_eq!(top1.len(), 1);
        assert_eq!(top1[0].name, "pq-2026-1099_Beta_Clip");

        // Legacy v1 JSON index file still loads seamlessly.
        let legacy_json = serde_json::json!({
            "dirs": loaded,
            "folders": [{
                "name": "SO-2026-1042_Bracket",
                "name_lower": "so-2026-1042_bracket",
                "rel_path_lower": "2026/acme/so-2026-1042_bracket",
                "path": so_folder,
                "depth": 3
            }]
        });
        assert!(
            std::fs::write(
                dir.join("quote_search_index.json"),
                serde_json::to_vec(&legacy_json).expect("legacy json")
            )
            .is_ok()
        );
        let from_legacy = load_quote_search_index_from_dir(&dir, &loaded).expect("load v1 index");
        assert_eq!(from_legacy.folders.len(), 1);
        assert_eq!(from_legacy.folders[0].name, "SO-2026-1042_Bracket");

        // Streaming callback receives discovered matches during scan.
        let mut streamed = 0usize;
        let mut cb = |batch: Vec<_>| {
            streamed += batch.len();
        };
        let _ = index_quote_order_dirs_with_options(
            &loaded,
            ScanOptions::for_ui(false, false),
            None,
            None,
            None,
            Some(&mut cb),
        );
        assert_eq!(streamed, fast_idx.folders.len());

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn recent_jobs_dedups_most_recent_first_and_persists() {
        let dir = std::env::temp_dir().join(format!("nestcraft_recent_jobs_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);

        let mut app = NestCraftApp::new();
        app.recent_jobs.clear();
        let a = dir.join("a.nestc");
        let b = dir.join("b.nestc");
        app.record_recent_job(&a);
        app.record_recent_job(&b);
        app.record_recent_job(&a);
        assert_eq!(app.recent_jobs, vec![a.clone(), b.clone()]);

        save_recent_jobs_to_dir(&dir, &app.recent_jobs).expect("save");
        let loaded = load_recent_jobs_from_dir(&dir);
        assert_eq!(loaded, vec![a, b]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn selecting_instance_expands_collapsed_prototype_and_queues_tree_scroll() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.duplicate_selected();
        let pid = app.job.instances[0].part_id;
        let id0 = app.job.instances[0].id;
        app.expanded_parts.clear();
        app.scroll_tree_to_selection = None;

        app.select_instance(Some(id0));
        assert!(app.expanded_parts.contains(&pid));
        assert_eq!(app.scroll_tree_to_selection, Some(id0));
    }

    #[test]
    fn min_bbox_orientation_minimizes_tilted_bar_volume_and_height() {
        let mut app = NestCraftApp::new();
        let mesh = Arc::new(nestcraft_core::primitives::box_mesh(40.0, 10.0, 5.0).expect("bar"));
        let pid = app.job.add_part("Bar", mesh.clone());
        let tf = nestcraft_core::model::transform_from_translation_euler_deg(
            [50.0, 50.0, 0.0],
            [35.0, 45.0, 20.0],
        );
        let iid = app.job.add_instance(pid, tf).expect("iid");
        let before_wb = app.job.instances[0].mesh_world_bounds(&mesh);
        let before_vol = (before_wb[1][0] - before_wb[0][0])
            * (before_wb[1][1] - before_wb[0][1])
            * (before_wb[1][2] - before_wb[0][2]);

        app.apply_instance_context_action(
            crate::ui_parts_panel::InstanceContextAction::MinBboxOrientation(iid),
        );
        let after_wb = app.job.instances[0].mesh_world_bounds(&mesh);
        let after_vol = (after_wb[1][0] - after_wb[0][0])
            * (after_wb[1][1] - after_wb[0][1])
            * (after_wb[1][2] - after_wb[0][2]);
        let after_z = after_wb[1][2] - after_wb[0][2];

        assert!(after_vol < before_vol * 0.5, "before={before_vol} after={after_vol}");
        assert!((after_z - 5.0).abs() < 0.1, "after_z={after_z}");

        // Reset orientation restores identity rotation while keeping XY center and min Z.
        let before_reset_cx = 0.5 * (after_wb[0][0] + after_wb[1][0]);
        let before_reset_cy = 0.5 * (after_wb[0][1] + after_wb[1][1]);
        let before_reset_min_z = after_wb[0][2];
        app.apply_instance_context_action(
            crate::ui_parts_panel::InstanceContextAction::ResetOrientation(iid),
        );
        let reset_inst = &app.job.instances[0];
        let euler = reset_inst.euler_deg();
        assert!(euler.iter().all(|a| a.abs() < 1e-3), "expected zero euler: {euler:?}");
        let reset_wb = reset_inst.mesh_world_bounds(&mesh);
        assert!((0.5 * (reset_wb[0][0] + reset_wb[1][0]) - before_reset_cx).abs() < 1e-3);
        assert!((0.5 * (reset_wb[0][1] + reset_wb[1][1]) - before_reset_cy).abs() < 1e-3);
        assert!((reset_wb[0][2] - before_reset_min_z).abs() < 1e-3);
    }

    #[test]
    fn amt_hanger_modal_creates_grouped_hanger_and_undoes_cleanly() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let initial_count = app.job.instances.len();
        app.open_amt_hanger_dialog();
        assert!(app.hanger_ui.open);
        assert!(app.hanger_ui.cached_preview.is_some());
        app.close_hanger_studio();
        assert!(!app.hanger_ui.open);

        app.open_amt_hanger_dialog();
        assert!(app.hanger_ui.open);
        assert!(app.apply_amt_hanger());
        assert!(!app.hanger_ui.open);
        assert_eq!(app.job.instances.len(), initial_count + 1);
        assert!(app.undo());
        assert_eq!(app.job.instances.len(), initial_count);
    }

    #[test]
    fn export_individual_stls_blocks_when_bed_parts_collide_on_exact_bvh() {
        let dir = std::env::temp_dir().join(format!(
            "nestcraft_export_bvh_collision_guard_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);

        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.add_sample_part();
        assert_eq!(app.job.instances.len(), 2);

        // Move instance 1 directly on top of instance 0 so they collide on the bed.
        let tf0 = app.job.instances[0].transform;
        app.job.instances[1].transform = tf0;

        let err = app
            .export_individual_stls(&dir)
            .expect_err("colliding bed parts must block STL export");
        assert!(
            err.contains("STL export blocked") && err.contains("exact BVH"),
            "unexpected error message: {err}"
        );
        assert!(
            !dir.exists(),
            "blocked STL export must not create output directory or write files"
        );

        // Selected-only export of a single part should still succeed even if another pair collides.
        let id0 = app.job.instances[0].id;
        app.select_instance(Some(id0));
        app.export_stl.selected_only = true;
        let exported_single = app
            .export_individual_stls(&dir)
            .expect("single selected part does not collide with itself");
        assert_eq!(exported_single, 1);

        // Separate the two parts on the bed and export all visible parts.
        let _ = std::fs::remove_dir_all(&dir);
        app.export_stl.selected_only = false;
        app.job.instances[1].transform[0][3] = tf0[0][3] + 80.0;
        let exported_all = app
            .export_individual_stls(&dir)
            .expect("separated bed parts should export cleanly");
        assert_eq!(exported_all, 2);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn labels_studio_multiplies_single_part_with_serials_and_invalidates_scene_cache() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let iid = app.job.instances[0].id;
        let orig_pid = app.job.instances[0].part_id;
        app.select_instance(Some(iid));
        app.sync_scene_if_dirty();
        assert!(app.scene_cache.parts.contains_key(&orig_pid));

        app.open_labels_dialog();
        assert!(app.label_ui.open);
        app.label_ui.single_copies = 4;
        app.label_ui.template_pattern = "SN-{serial:03}".to_owned();
        app.label_ui.operation_idx = 0; // Extrude
        app.apply_labels_to_selected(&[iid]);

        assert_eq!(app.job.instances.len(), 4, "must multiply into 4 instances");
        assert_eq!(app.label_ui.target_instance_ids.len(), 4);
        assert!(!app.label_ui.show_preview);
        let mut pids = HashSet::new();
        for inst in &app.job.instances {
            pids.insert(inst.part_id);
            assert!(
                !app.scene_cache.parts.contains_key(&inst.part_id),
                "stale scene_cache entry remained for {:?}",
                inst.part_id
            );
        }
        assert_eq!(pids.len(), 4, "each serial copy must have its own PartPrototype");

        app.close_labels_studio();
        assert!(!app.label_ui.open);
        assert!(app.undo(), "single undo must revert multiply + labeling");
        assert_eq!(app.job.instances.len(), 1);
    }

    #[test]
    fn sprue_studio_creates_wheel_and_tree_groups_and_undoes_cleanly() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let iid = app.job.instances[0].id;
        app.select_instance(Some(iid));

        // 1. Open Sprue Studio & apply a 6-part Radial Wheel
        app.open_sprue_studio();
        assert!(app.sprue_ui.open);
        assert_eq!(app.sprue_ui.target_instance_id, Some(iid));
        app.sprue_ui.layout_idx = 0; // Wheel
        app.sprue_ui.wheel_hub_idx = 1; // Open Ring
        app.sprue_ui.copies = 6;
        app.sprue_ui.connection_diameter_mm = 1.0;
        app.sprue_ui.ending_diameter_mm = 2.4;
        app.sprue_ui.branch_length_mm = 5.5;
        app.sync_scene_if_dirty();
        app.apply_sprue_cluster();

        assert!(!app.sprue_ui.open, "studio closes after applying");
        assert_eq!(app.job.groups.len(), 1, "one PartGroup created");
        assert_eq!(app.job.instances.len(), 7, "6 parts + 1 sprue mesh");
        assert_eq!(app.selected_set.len(), 7, "entire sprue group selected");

        // Undo reverts to the single original part
        assert!(app.undo(), "undo must revert sprue wheel creation");
        assert_eq!(app.job.instances.len(), 1);
        assert!(app.job.groups.is_empty());

        // 2. Re-open & apply a 4-part 2-Sided Tree
        app.select_instance(Some(iid));
        app.open_sprue_studio();
        app.sprue_ui.layout_idx = 1; // Tree
        app.sprue_ui.tree_pattern_idx = 1; // 2-Sided
        app.sprue_ui.copies = 4;
        app.apply_sprue_cluster();

        assert_eq!(app.job.groups.len(), 1);
        assert_eq!(app.job.instances.len(), 5, "4 parts + 1 tree sprue mesh");
    }

    #[test]
    fn boolean_dialog_selection_swap_and_apply_result() {
        use nestcraft_core::boolean::{BooleanOp, BooleanOptions, mesh_boolean_multi};
        use nestcraft_core::model::transform_from_translation_euler_deg;
        use nestcraft_core::primitives::box_mesh;

        let mut app = NestCraftApp::new();
        let mesh_a = Arc::new(box_mesh(20.0, 20.0, 20.0).unwrap());
        let mesh_b = Arc::new(box_mesh(20.0, 20.0, 20.0).unwrap());
        let pa = app.job.add_part("BoxA", mesh_a);
        let pb = app.job.add_part("BoxB", mesh_b);
        let ia = app
            .job
            .add_instance(pa, transform_from_translation_euler_deg([0.0, 0.0, 0.0], [0.0; 3]))
            .unwrap();
        let ib = app
            .job
            .add_instance(pb, transform_from_translation_euler_deg([10.0, 0.0, 0.0], [0.0; 3]))
            .unwrap();

        app.select_instance(Some(ia));
        app.selected_set.insert(ib);

        app.open_boolean_dialog();
        assert!(app.boolean_ui.open);
        assert_eq!(app.boolean_ui.target_id, Some(ia));
        assert_eq!(app.boolean_ui.tool_ids, vec![ib]);
        assert!(app.scene_cache.boolean_role_colors.is_some());

        // Swap A <-> B
        assert!(app.boolean_ui.swap_target_and_tool());
        assert_eq!(app.boolean_ui.target_id, Some(ib));
        assert_eq!(app.boolean_ui.tool_ids, vec![ia]);

        // Compute transformed world-space Difference and apply (keep_originals = false)
        let wa = app
            .job
            .part(pa)
            .unwrap()
            .mesh
            .transformed(&app.job.instance(ia).unwrap().transform)
            .unwrap();
        let wb = app
            .job
            .part(pb)
            .unwrap()
            .mesh
            .transformed(&app.job.instance(ib).unwrap().transform)
            .unwrap();
        let res = mesh_boolean_multi(
            &wa,
            &[&wb],
            BooleanOp::Difference,
            BooleanOptions::default(),
            None,
            None,
        )
        .unwrap();
        assert!(res.report.is_watertight_manifold());

        let new_id = app
            .job
            .apply_boolean_result(&[ia, ib], ia, BooleanOp::Difference.suffix(), res.mesh, false)
            .unwrap();
        assert_eq!(app.job.instances.len(), 1);
        assert_eq!(app.job.instances[0].id, new_id);
        let new_proto = app.job.part(app.job.instances[0].part_id).unwrap();
        assert_eq!(new_proto.name, "BoxA (Subtracted)");
        assert!((new_proto.mesh.volume_mm3 - 4000.0).abs() < 5.0);
    }

    #[test]
    fn measure_studio_workflow_isolated_single_and_multi_part() {
        use crate::ui_modals::measure::{MeasureToolMode, MeasurementData};
        use nestcraft_core::measure::{SnapCandidate, SnapKind};
        use nestcraft_core::model::transform_from_translation_euler_deg;
        use nestcraft_core::primitives::{box_mesh, cylinder_mesh};

        let mut app = NestCraftApp::new();
        let cyl = Arc::new(cylinder_mesh(16.0, 20.0, 32).unwrap());
        let slab = Arc::new(box_mesh(20.0, 20.0, 0.5).unwrap());
        let pc = app.job.add_part("Cyl16", cyl);
        let ps = app.job.add_part("ThinSlab", slab);
        let ic = app
            .job
            .add_instance(pc, transform_from_translation_euler_deg([20.0, 20.0, 0.0], [0.0; 3]))
            .unwrap();
        let is = app
            .job
            .add_instance(ps, transform_from_translation_euler_deg([60.0, 20.0, 0.0], [0.0; 3]))
            .unwrap();

        // 1. Multi-part selection opens Measure Studio isolating both parts and saves camera.
        app.select_instance(Some(ic));
        app.selected_set.insert(is);
        let orig_cam = app.camera;
        app.open_measure_studio(None);
        assert!(app.measure_ui.open);
        assert_eq!(app.measure_ui.target_instance_ids, vec![ic, is]);
        assert!(app.measure_ui.feature_index.is_some());
        assert_eq!(app.measure_ui.bvh_cache.len(), 2);

        // 2. Point-to-point measurement between the two isolated parts.
        app.on_measure_click(SnapCandidate {
            world_point: [20.0, 20.0, 0.0],
            world_normal: [0.0, 0.0, 1.0],
            instance_id: ic,
            tri_index: 0,
            edge_index: None,
            kind: SnapKind::Vertex,
        });
        assert_eq!(app.measure_ui.pending_picks.len(), 1);
        app.on_measure_click(SnapCandidate {
            world_point: [60.0, 20.0, 0.0],
            world_normal: [0.0, 0.0, 1.0],
            instance_id: is,
            tri_index: 0,
            edge_index: None,
            kind: SnapKind::Vertex,
        });
        assert!(app.measure_ui.pending_picks.is_empty());
        assert_eq!(app.measure_ui.measurements.len(), 1);
        match &app.measure_ui.measurements[0].data {
            MeasurementData::PointToPoint(m) => assert!((m.distance_mm - 40.0).abs() < 1e-4),
            other => panic!("expected PointToPoint, got {other:?}"),
        }

        // 3. Auto circular detection on the cylinder's first sharp edge.
        app.measure_ui.mode = MeasureToolMode::CircularAuto;
        app.on_measure_click(SnapCandidate {
            world_point: [28.0, 20.0, 0.0],
            world_normal: [0.0, 0.0, 1.0],
            instance_id: ic,
            tri_index: 0,
            edge_index: Some(0),
            kind: SnapKind::EdgePoint,
        });
        assert_eq!(app.measure_ui.measurements.len(), 2);
        match &app.measure_ui.measurements[1].data {
            MeasurementData::Circular(c) => {
                assert!((c.diameter_mm - 16.0).abs() < 0.1, "diam={}", c.diameter_mm);
            }
            other => panic!("expected Circular, got {other:?}"),
        }

        // 4. Wall thickness heatmap flags the 0.5 mm thin slab below 0.8 mm threshold.
        app.run_measure_thickness_heatmap();
        let rep = app.measure_ui.heatmap_report.as_ref().expect("heatmap report");
        assert!(rep.total_thin_tris > 0);
        assert!(rep.min_thickness_mm.is_some_and(|t| (t - 0.5).abs() < 0.05));

        // 5. Closing Measure Studio restores original camera and clears caches.
        app.close_measure_studio();
        assert!(!app.measure_ui.open);
        assert_eq!(app.camera.distance, orig_cam.distance);
        assert!(app.measure_ui.feature_index.is_none());
        assert!(app.measure_ui.bvh_cache.is_empty());
    }

    #[test]
    fn compare_studio_origin_default_face_align_swap_and_close() {
        use crate::ui_modals::compare::ComparePickSide;
        use nestcraft_core::compare::CompareAlignmentMode;
        use nestcraft_core::model::transform_from_translation_euler_deg;
        use nestcraft_core::primitives::box_mesh;
        use std::sync::Arc;

        let mut app = NestCraftApp::new();
        let mesh_a = Arc::new(box_mesh(20.0, 20.0, 10.0).unwrap());
        let shifted = transform_from_translation_euler_deg([40.0, 10.0, 0.0], [0.0, 0.0, 90.0]);
        let mesh_b = Arc::new(mesh_a.transformed(&shifted).unwrap());

        let pa = app.job.add_part("RefBox", mesh_a);
        let pb = app.job.add_part("ShiftedBox", mesh_b);
        let ia = app
            .job
            .add_instance(pa, transform_from_translation_euler_deg([10.0, 10.0, 0.0], [0.0; 3]))
            .unwrap();
        let ib = app
            .job
            .add_instance(pb, transform_from_translation_euler_deg([90.0, 30.0, 0.0], [0.0; 3]))
            .unwrap();

        app.select_instance(Some(ia));
        app.selected_set.insert(ib);
        let orig_cam = app.camera;

        app.open_compare_studio();
        assert!(app.compare_ui.open);
        assert_eq!(app.compare_ui.alignment, CompareAlignmentMode::OriginToOrigin);
        assert_eq!(app.compare_ui.ref_instance_id, Some(ia));
        assert_eq!(app.compare_ui.cmp_instance_id, Some(ib));
        assert!(app.compare_ui.report.is_some());

        // Pick matching top faces on A and B.
        let top_a = app
            .job
            .part(pa)
            .unwrap()
            .mesh
            .tri_normals
            .iter()
            .position(|n| n[2] > 0.9)
            .unwrap();
        let top_b = app
            .job
            .part(pb)
            .unwrap()
            .mesh
            .tri_normals
            .iter()
            .position(|n| n[2] > 0.9)
            .unwrap();
        app.compare_ui.picking_faces = true;
        app.on_compare_click(ComparePickSide::RefA, top_a);
        assert!(app.compare_ui.pending_face_a.is_some());
        assert_eq!(app.compare_ui.pending_pick_side, ComparePickSide::CmpB);
        app.on_compare_click(ComparePickSide::CmpB, top_b);
        assert_eq!(app.compare_ui.face_pairs.len(), 1);
        assert_eq!(app.compare_ui.alignment, CompareAlignmentMode::AlignFaces);
        let aligned_rep = app.compare_ui.report.as_ref().unwrap();
        assert!(aligned_rep.stats.max_abs_mm < 0.01, "max_abs={}", aligned_rep.stats.max_abs_mm);

        // Swap A <-> B cleanly swaps ids and face pairs.
        app.swap_compare_meshes();
        assert_eq!(app.compare_ui.ref_instance_id, Some(ib));
        assert_eq!(app.compare_ui.cmp_instance_id, Some(ia));
        assert_eq!(app.compare_ui.face_pairs.len(), 1);

        // Exit restores camera and clears caches.
        app.close_compare_studio();
        assert!(!app.compare_ui.open);
        assert_eq!(app.camera.distance, orig_cam.distance);
        assert!(app.compare_ui.bvh_a_cache.is_none());
        assert!(app.compare_ui.report.is_none());
    }

    #[test]
    fn firewall_preview_delete_and_apply_groups_in_tree() {
        let mut app = NestCraftApp::new();
        // Default machine is Formiga P110 -> Firewall should refuse to open.
        app.open_firewall_dialog();
        assert!(!app.firewall_ui.open);

        // Switch to Farsoon HT403P and place a part near the -X and -Y corner.
        app.job = nestcraft_core::model::BuildJob::new(nestcraft_core::model::MachineProfile::FarsoonHT403P);
        let mesh = Arc::new(nestcraft_core::primitives::box_mesh(20.0, 20.0, 20.0).unwrap());
        let pid = app.job.add_part("corner_part", mesh);
        app.job
            .add_instance(
                pid,
                [
                    [1.0, 0.0, 0.0, -185.0],
                    [0.0, 1.0, 0.0, -185.0],
                    [0.0, 0.0, 1.0, 10.0],
                ],
            )
            .unwrap();

        app.open_firewall_dialog();
        assert!(app.firewall_ui.open);
        assert_eq!(app.firewall_ui.candidates.len(), 2);

        // Delete one candidate from the preview, then apply the remaining one.
        let remove_id = app.firewall_ui.candidates[0].id;
        app.delete_firewall_candidate(remove_id);
        assert_eq!(app.firewall_ui.candidates.len(), 1);

        app.apply_firewall();
        assert!(!app.firewall_ui.open);
        assert_eq!(app.job.instances.len(), 2); // 1 original + 1 firewall
        let fw_group = app
            .job
            .groups
            .iter()
            .find(|g| g.name == "Firewall")
            .expect("Firewall group created");
        let fw_inst = &app.job.instances[1];
        assert_eq!(fw_inst.group_id, Some(fw_group.id));
        assert!(fw_inst.transparent, "firewall should be created 50% transparent");
        assert_eq!(app.job.part(fw_inst.part_id).unwrap().name, "firewall");
    }

    #[test]
    fn firewall_voxel_brush_erase_add_and_undo() {
        let mut app = NestCraftApp::new();
        app.job = nestcraft_core::model::BuildJob::new(nestcraft_core::model::MachineProfile::FarsoonHT403P);
        let mesh = Arc::new(nestcraft_core::primitives::box_mesh(20.0, 20.0, 20.0).unwrap());
        let pid = app.job.add_part("edge_part", mesh);
        app.job
            .add_instance(
                pid,
                [
                    [1.0, 0.0, 0.0, -185.0],
                    [0.0, 1.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0, 10.0],
                ],
            )
            .unwrap();

        app.open_firewall_dialog();
        assert_eq!(app.firewall_ui.candidates.len(), 1);
        let initial_voxels = app.firewall_ui.total_voxel_count();
        let victim = app.firewall_ui.candidates[0].cells[0];
        let wall = app.firewall_ui.candidates[0].wall;

        // Erase one voxel as a stroke and verify count decreased.
        assert!(app.apply_firewall_voxel_brush(&[(wall, victim.0, victim.1)], false));
        app.commit_firewall_brush_stroke();
        assert_eq!(app.firewall_ui.total_voxel_count(), initial_voxels - 1);

        // Undo restores the erased voxel.
        assert!(app.undo_firewall_edit());
        assert_eq!(app.firewall_ui.total_voxel_count(), initial_voxels);

        // Add voxels on an initially empty opposite wall.
        let right = nestcraft_core::firewall::FirewallWall::RightPosX;
        assert!(app.apply_firewall_voxel_brush(&[(right, 4, 4), (right, 4, 5)], true));
        app.commit_firewall_brush_stroke();
        assert_eq!(app.firewall_ui.total_voxel_count(), initial_voxels + 2);
        assert_eq!(app.firewall_ui.candidates.len(), 2);

        // Apply commits both walls into the Firewall group.
        app.apply_firewall();
        assert!(!app.firewall_ui.open);
        assert_eq!(app.job.instances.len(), 3);
    }

    #[test]
    fn locked_parts_ignore_nudge_move_and_drop_to_floor() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let iid = app.job.instances[0].id;
        app.job.instances[0].set_translation([10.0, 20.0, 30.0]);
        app.job.instances[0].locked = true;
        app.select_instance(Some(iid));
        let before = app.job.instances[0].translation();

        app.nudge_selected([5.0, -5.0, 2.0]);
        assert_eq!(app.job.instances[0].translation(), before);
        app.apply_move_selection(false, [10.0, 0.0, 0.0]);
        assert_eq!(app.job.instances[0].translation(), before);
        app.drop_selected_to_floor();
        assert_eq!(app.job.instances[0].translation(), before);
    }

    #[test]
    fn dye_color_preview_resolves_ral_hex_and_plain_names_and_rejects_unknown() {
        use crate::ui_parts_panel::inspector::resolve_color_preview;
        assert_eq!(resolve_color_preview("RAL 9005"), Some([10, 10, 10]));
        assert_eq!(resolve_color_preview("ral5015"), Some([34, 113, 179]));
        assert_eq!(resolve_color_preview("3020"), Some([204, 6, 5]));
        assert_eq!(resolve_color_preview("Black"), Some([20, 20, 22]));
        assert_eq!(resolve_color_preview("forest-green"), Some([22, 78, 44]));
        assert_eq!(resolve_color_preview("#ff8800"), Some([255, 136, 0]));
        assert_eq!(resolve_color_preview("#0f0"), Some([0, 255, 0]));
        assert_eq!(resolve_color_preview("Matte RAL 3020"), Some([204, 6, 5]));
        assert_eq!(resolve_color_preview("Glossy Red"), Some([204, 34, 34]));
        assert_eq!(resolve_color_preview("UV #ff8800"), Some([255, 136, 0]));
        assert_eq!(resolve_color_preview("unrecognized_custom_dye"), None);
        assert_eq!(resolve_color_preview("   "), None);
    }

    #[test]
    fn format_elapsed_ms_scales_from_ms_to_seconds_to_minutes() {
        use crate::app::format_elapsed_ms;
        assert_eq!(format_elapsed_ms(0), "0 ms");
        assert_eq!(format_elapsed_ms(420), "420 ms");
        assert_eq!(format_elapsed_ms(999), "999 ms");
        assert_eq!(format_elapsed_ms(1_000), "1.0 s");
        assert_eq!(format_elapsed_ms(12_340), "12.3 s");
        assert_eq!(format_elapsed_ms(59_949), "59.9 s");
        assert_eq!(format_elapsed_ms(59_950), "1m 00s");
        assert_eq!(format_elapsed_ms(60_000), "1m 00s");
        assert_eq!(format_elapsed_ms(75_000), "1m 15s");
        assert_eq!(format_elapsed_ms(125_400), "2m 05s");
    }

    #[test]
    fn preview_renderers_produce_non_background_pixels_for_mesh_and_tpms_cutaway() {
        use crate::ui_modals::preview::{render_mesh_preview, render_shell_cutaway_preview};
        use crate::ui_modals::shell::ShellMode;
        let bg = [24_u8, 24, 28];
        let bg_col = egui::Color32::from_rgb(bg[0], bg[1], bg[2]);

        let mesh = nestcraft_core::primitives::generate_primitive_mesh(
            &nestcraft_core::primitives::ParametricShape::dogbone_iso527_1b(),
        )
        .expect("dogbone");
        let img = render_mesh_preview(&mesh, 120, 90, 0.65, 0.48, bg, [180, 185, 192]);
        assert_eq!(img.resolution(), [120, 90]);
        assert!(img.pixels().iter().any(|&p| p != bg_col), "primitive preview must render mesh");

        let shell_img = render_shell_cutaway_preview(
            ShellMode::Tpms,
            nestcraft_core::shell::TpmsType::Gyroid,
            2.0,
            8.0,
            1.2,
            0.0,
            false,
            120,
            90,
            0.65,
            0.48,
            bg,
        );
        assert_eq!(shell_img.resolution(), [120, 90]);
        assert!(
            shell_img.pixels().iter().any(|&p| p != bg_col),
            "shell cutaway preview must render geometry"
        );
    }

    #[test]
    fn async_export_individual_stls_tracks_two_tier_progress_and_writes_files() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.add_sample_part();
        let ctx = egui::Context::default();
        let dir = std::env::temp_dir().join(format!(
            "nestcraft_async_export_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        app.export_stl.selected_only = false;
        app.start_export_individual_stls(dir.clone(), &ctx)
            .expect("start async export");
        assert!(app.export_stl_task.is_some());
        for _ in 0..200 {
            app.poll_export_stl_task(&ctx);
            if app.export_stl_task.is_none() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        assert!(app.export_stl_task.is_none(), "async STL export should complete");
        let count = std::fs::read_dir(&dir)
            .expect("export dir")
            .filter_map(|e| e.ok())
            .filter(|e| e.path().extension().and_then(|s| s.to_str()) == Some("stl"))
            .count();
        assert_eq!(count, 2);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn rotation_gizmo_ring_hit_test_picks_ring_and_axis_tip() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(800.0, 600.0));
        let gizmo = crate::viewport::project_rotation_gizmo(
            &app.job,
            &app.selected_set,
            &app.camera,
            rect,
            false,
        )
        .expect("rotation gizmo projected");
        assert_eq!(gizmo.rings.len(), 3);
        for ring in &gizmo.rings {
            let pt = ring.screen_points[ring.screen_points.len() / 4];
            assert!(
                crate::ui_viewport::pick_gizmo_ring(&gizmo, pt, 12.0).is_some(),
                "ring {} should be pickable at its projected point",
                ring.axis
            );
            if let Some(tip) = ring.axis_tip {
                assert_eq!(
                    crate::ui_viewport::pick_gizmo_ring(&gizmo, tip, 12.0),
                    Some(ring.axis),
                    "axis {} tip should be pickable",
                    ring.axis
                );
            }
        }
        assert_eq!(
            crate::ui_viewport::pick_gizmo_ring(&gizmo, egui::pos2(5.0, 5.0), 12.0),
            None
        );
    }

    #[test]
    fn fixed_rotation_blocks_key_and_min_bbox_rotations() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let iid = app.job.instances[0].id;
        app.job.instances[0].constraint = nestcraft_core::model::RotationConstraint::Fixed;
        app.select_instance(Some(iid));
        let before = app.job.instances[0].transform;

        app.rotate_selected_90(0);
        app.rotate_selected_by(1, 45.0);
        app.rotate_selected_90(2);
        app.orient_selected_to_min_bbox();
        assert_eq!(
            app.job.instances[0].transform, before,
            "Fixed rotation part must never be rotated by keys or min-bbox"
        );
    }

    #[test]
    fn grouped_parts_select_move_and_rotate_together_as_rigid_unit() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let i1 = app.selected.expect("i1");
        app.add_sample_part();
        let i2 = app.selected.expect("i2");
        app.job.instances[1].set_translation([40.0, 0.0, 0.0]);
        app.select_instances(&[i1, i2]);
        app.group_selected_parts("Sinterbox".to_owned());

        // Selecting one member via select_instance_or_group selects the entire group.
        app.select_instance_or_group(Some(i1));
        assert_eq!(app.selected_set.len(), 2);

        // Even if only one member is in selected_set (e.g. tree click), nudge/move/rotate moves the whole group.
        app.select_instance(Some(i1));
        let p1_before = app.job.instances[0].translation();
        let p2_before = app.job.instances[1].translation();
        app.nudge_selected([10.0, 5.0, 0.0]);
        assert_eq!(app.job.instances[0].translation()[0], p1_before[0] + 10.0);
        assert_eq!(app.job.instances[1].translation()[0], p2_before[0] + 10.0);
        assert_eq!(app.job.instances[1].translation()[1], p2_before[1] + 5.0);
    }

    #[test]
    fn multi_selection_renders_single_combined_inclusion_bbox() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let i1 = app.selected.expect("i1");
        app.add_sample_part();
        let i2 = app.selected.expect("i2");
        app.job.instances[1].set_translation([80.0, 0.0, 0.0]);
        app.select_instances(&[i1, i2]);

        let tokens = solidcraft_theme::Tokens::dark();
        let scene_one = crate::viewport::build_gpu_scene(
            &app.job,
            &HashSet::from([i1]),
            &tokens,
            &mut app.scene_cache,
        );
        let scene_two = crate::viewport::build_gpu_scene(
            &app.job,
            &app.selected_set,
            &tokens,
            &mut app.scene_cache,
        );
        // Both single and multi-selection emit exactly 1 wireframe box (12 edges), not 2 boxes (24 edges).
        assert_eq!(scene_two.lines.len(), scene_one.lines.len());
    }

    #[test]
    fn parallel_batch_progress_aggregates_concurrent_workers_monotonically() {
        let tracker = crate::app::ParallelBatchProgress::new(4, 4, "Preparing...".to_owned());

        // Worker 0 starts item 0 at 50%; Worker 1 starts item 1 at 20%.
        tracker.set_item_progress(0, 0, 0.50, || "Worker 0: item 0".to_owned());
        let (done, total, g1, f1, _, workers) = tracker.snapshot();
        assert_eq!((done, total, workers), (0, 4, 4));
        assert!((g1 - 0.125).abs() < 1e-3);
        assert!((f1 - 0.50).abs() < 1e-3);

        // Worker 1 starting a fresh file at 0.20 must advance global progress
        // (never jump backwards) and must not clobber focused item 0's bar.
        tracker.set_item_progress(1, 1, 0.20, || "Worker 1: item 1".to_owned());
        let (_, _, g2, f2, stage2, _) = tracker.snapshot();
        assert!(g2 > g1, "global progress must advance across parallel workers");
        assert!((g2 - 0.175).abs() < 1e-3);
        assert!((f2 - 0.50).abs() < 1e-3, "focused per-file bar must not flicker to another worker");
        assert_eq!(stage2, "Worker 0: item 0");

        // Completing item 0 switches focus to the next active item (item 1).
        tracker.finish_item(0, 0, "Finished item 0".to_owned());
        let (done3, _, g3, f3, stage3, _) = tracker.snapshot();
        assert_eq!(done3, 1);
        assert!((g3 - 0.30).abs() < 1e-3);
        assert!((f3 - 0.20).abs() < 1e-3);
        assert_eq!(stage3, "Worker 1: item 1");
    }

    #[test]
    fn opening_job_automatically_selects_matching_machine_slot() {
        let mut app = NestCraftApp::new();
        assert_eq!(app.active_machine_slot, 0);

        // Opening a Farsoon HT403P job selects slot 3 and keeps its saved clearance.
        let mut ht403_job =
            nestcraft_core::model::BuildJob::new(nestcraft_core::model::MachineProfile::FarsoonHT403P);
        ht403_job.clearance_mm = 4.25;
        app.apply_loaded_bed(ht403_job, "ht403.nestc", None);
        assert_eq!(app.active_machine_slot, 3);
        assert!((app.job.clearance_mm - 4.25).abs() < 1e-5);

        // Opening an EOS Formiga P100 job selects slot 2.
        let p100_job = nestcraft_core::model::BuildJob::new(
            nestcraft_core::model::MachineProfile::custom("EOS Formiga P100", [195.0, 240.0, 300.0]),
        );
        app.apply_loaded_bed(p100_job, "p100.nestc", None);
        assert_eq!(app.active_machine_slot, 2);

        // Opening a custom/unrecognised machine selects the custom slot and mirrors its specs.
        let custom_job = nestcraft_core::model::BuildJob::new(
            nestcraft_core::model::MachineProfile::custom("Sinterit Lisa", [150.0, 200.0, 150.0]),
        );
        app.apply_loaded_bed(custom_job, "lisa.nestc", None);
        assert_eq!(app.active_machine_slot, CUSTOM_MACHINE_SLOT);
        assert_eq!(app.machine_presets[CUSTOM_MACHINE_SLOT].name, "Sinterit Lisa");
        assert_eq!(app.machine_presets[CUSTOM_MACHINE_SLOT].size_mm, [150.0, 200.0, 150.0]);
    }

    #[test]
    fn apply_replace_part_invalidates_caches_updates_collision_cache_and_undoes() {
        let mut app = NestCraftApp::new();
        let mesh_a = Arc::new(
            nestcraft_core::primitives::generate_primitive_mesh(
                &nestcraft_core::primitives::ParametricShape::Box {
                    width_mm: 10.0,
                    depth_mm: 10.0,
                    height_mm: 10.0,
                },
            )
            .unwrap(),
        );
        let mesh_b = Arc::new(
            nestcraft_core::primitives::generate_primitive_mesh(
                &nestcraft_core::primitives::ParametricShape::Box {
                    width_mm: 14.0,
                    depth_mm: 14.0,
                    height_mm: 14.0,
                },
            )
            .unwrap(),
        );
        let pid = app.job.add_part("Housing_v1", Arc::clone(&mesh_a));
        let iid = app.job.add_instance_centered_on_floor(pid).unwrap();
        let orig_tf = app.job.instance(iid).unwrap().transform;

        // Populate caches before replacement.
        let _ = app.manifold_report(pid);
        let _ = app.collision_cache.sync(&app.job, COLLISION_VOXEL_PITCH_MM);
        assert!(app.manifold_cache.contains_key(&pid));
        app.scene_cache.parts.insert(pid, crate::viewport::mesh_to_shared_tris(&mesh_a));

        let res = app
            .apply_replace_part(
                pid,
                Arc::clone(&mesh_b),
                nestcraft_core::model::ReplacePartOptions {
                    scope: nestcraft_core::model::ReplaceScope::AllInstances,
                    alignment: nestcraft_core::model::ReplaceAlignment::OriginToOrigin,
                    new_name: Some("Housing_v2".to_owned()),
                },
                None,
            )
            .unwrap();
        assert_eq!(res.part_id, pid);
        assert_eq!(app.job.part(pid).unwrap().name, "Housing_v2");
        assert!(Arc::ptr_eq(&app.job.part(pid).unwrap().mesh, &mesh_b));
        assert_eq!(app.job.instance(iid).unwrap().transform, orig_tf);
        assert!(!app.manifold_cache.contains_key(&pid));
        assert!(!app.scene_cache.parts.contains_key(&pid));
        assert!(!app.part_thumbs.contains_key(&pid));
        assert!(matches!(
            app.collision_cache.diff(&app.job, COLLISION_VOXEL_PITCH_MM),
            nestcraft_core::collision::CollisionDiff::Incremental { ref dirty_ids, .. } if dirty_ids.contains(&iid)
        ));

        app.undo();
        assert_eq!(app.job.part(pid).unwrap().name, "Housing_v1");
        assert!(Arc::ptr_eq(&app.job.part(pid).unwrap().mesh, &mesh_a));
        app.redo();
        assert_eq!(app.job.part(pid).unwrap().name, "Housing_v2");
        assert!(Arc::ptr_eq(&app.job.part(pid).unwrap().mesh, &mesh_b));
    }

    #[test]
    fn replace_part_from_bed_part_maps_world_baked_shell_and_removes_source() {
        let mut app = NestCraftApp::new();
        let orig_mesh = Arc::new(
            nestcraft_core::primitives::generate_primitive_mesh(
                &nestcraft_core::primitives::ParametricShape::Box {
                    width_mm: 20.0,
                    depth_mm: 10.0,
                    height_mm: 10.0,
                },
            )
            .unwrap(),
        );
        let pid_orig = app.job.add_part("Bracket", Arc::clone(&orig_mesh));
        let tf1 = nestcraft_core::model::transform_from_translation_euler_deg(
            [40.0, 60.0, 10.0],
            [0.0, 0.0, 90.0],
        );
        let tf2 = nestcraft_core::model::transform_from_translation_euler_deg(
            [110.0, 60.0, 10.0],
            [0.0, 0.0, 0.0],
        );
        let i1 = app.job.add_instance(pid_orig, tf1).unwrap();
        let i2 = app.job.add_instance(pid_orig, tf2).unwrap();

        // Simulate Shell/Boolean/Z-Comp creating a world-baked copy at IDENTITY_TRANSFORM over i1.
        let world_shell = orig_mesh.transformed(&tf1).unwrap();
        let shell_id = app
            .job
            .apply_boolean_result(&[i1], i1, "Shell", world_shell, true)
            .unwrap();

        // Selecting both original + shell opens directly in Bed Part mode with BedPose alignment.
        app.select_instances(&[i1, shell_id]);
        app.open_replace_part_dialog(pid_orig, Some(i1));
        assert_eq!(
            app.replace_part_dlg.source_mode,
            crate::ui_modals::replace_part::ReplaceSourceMode::BedPart
        );
        assert_eq!(app.replace_part_dlg.bed_source_instance_id, Some(shell_id));
        assert_eq!(
            app.replace_part_dlg.alignment,
            crate::ui_modals::replace_part::ReplaceAlignMode::BedPose
        );

        let shell_proto = app
            .job
            .part(app.job.instance(shell_id).unwrap().part_id)
            .unwrap();
        let b_in_a = nestcraft_core::compare::aligned_bed_transform_b(
            &nestcraft_core::model::IDENTITY_TRANSFORM,
            &tf1,
            &nestcraft_core::model::IDENTITY_TRANSFORM,
        )
        .unwrap();
        let local_shell = Arc::new(shell_proto.mesh.transformed(&b_in_a).unwrap());
        let expected_wb2 = app.job.instance(i2).unwrap().mesh_world_bounds(&orig_mesh);

        app.apply_replace_part(
            pid_orig,
            local_shell,
            nestcraft_core::model::ReplacePartOptions {
                scope: nestcraft_core::model::ReplaceScope::AllInstances,
                alignment: nestcraft_core::model::ReplaceAlignment::OriginToOrigin,
                new_name: Some("Bracket (Shell)".to_owned()),
            },
            Some(shell_id),
        )
        .unwrap();

        assert!(app.job.instance(shell_id).is_none(), "source bed part should be removed");
        assert_eq!(app.job.part(pid_orig).unwrap().name, "Bracket (Shell)");
        let actual_wb2 = app
            .job
            .instance(i2)
            .unwrap()
            .mesh_world_bounds(&app.job.part(pid_orig).unwrap().mesh);
        for axis in 0..3 {
            assert!((actual_wb2[0][axis] - expected_wb2[0][axis]).abs() < 1e-3);
            assert!((actual_wb2[1][axis] - expected_wb2[1][axis]).abs() < 1e-3);
        }

        // Single undo restores both the original part AND the removed shell instance.
        app.undo();
        assert!(app.job.instance(shell_id).is_some());
        assert_eq!(app.job.part(pid_orig).unwrap().name, "Bracket");

        // Closing Compare Studio after "Inspect in Compare" returns to Replace Part
        // and suppresses the same-frame Esc key so Replace does not close immediately.
        app.open_compare_studio();
        app.compare_ui.return_to_replace_part = true;
        app.replace_part_dlg.open = false;
        app.close_compare_studio();
        assert!(app.replace_part_dlg.open);
        assert!(app.replace_part_dlg.suppress_esc_once);
        assert!(!app.compare_ui.return_to_replace_part);
    }

    #[test]
    fn replace_part_bed_preview_uses_synthetic_part_id_without_mutating_job() {
        let mut app = NestCraftApp::new();
        let mesh_a = Arc::new(
            nestcraft_core::primitives::generate_primitive_mesh(
                &nestcraft_core::primitives::ParametricShape::Box {
                    width_mm: 10.0,
                    depth_mm: 10.0,
                    height_mm: 10.0,
                },
            )
            .unwrap(),
        );
        let mesh_b = Arc::new(
            nestcraft_core::primitives::generate_primitive_mesh(
                &nestcraft_core::primitives::ParametricShape::Box {
                    width_mm: 16.0,
                    depth_mm: 16.0,
                    height_mm: 16.0,
                },
            )
            .unwrap(),
        );
        let pid = app.job.add_part("Old", Arc::clone(&mesh_a));
        let iid = app.job.add_instance_centered_on_floor(pid).unwrap();
        app.open_replace_part_with_mesh(
            iid,
            "New".to_owned(),
            Arc::clone(&mesh_b),
            nestcraft_core::model::ReplaceAlignment::OriginToOrigin,
        );
        app.replace_part_dlg.cached_preview_mesh = Some(Arc::clone(&mesh_b));

        let preview = app.build_replace_preview_job().unwrap();
        let preview_id = crate::ui_modals::replace_part::REPLACE_PREVIEW_PART_ID;
        assert_eq!(preview.instance(iid).unwrap().part_id, preview_id);
        assert!(Arc::ptr_eq(&preview.part(preview_id).unwrap().mesh, &mesh_b));
        assert!(preview.instance(iid).unwrap().color.is_some());

        // Real job remains completely untouched.
        assert_eq!(app.job.instance(iid).unwrap().part_id, pid);
        assert!(Arc::ptr_eq(&app.job.part(pid).unwrap().mesh, &mesh_a));

        // Disabling preview or clearing it restores normal rendering and drops cache entry.
        app.replace_part_dlg.show_bed_preview = false;
        assert!(app.build_replace_preview_job().is_none());
        app.clear_replace_preview();
        assert!(!app.scene_cache.parts.contains_key(&preview_id));
    }

    #[test]
    fn scale_modal_live_updates_other_dims_and_requests_repaint() {
        let mut app = NestCraftApp::new();
        let mesh = Arc::new(
            nestcraft_core::primitives::generate_primitive_mesh(
                &nestcraft_core::primitives::ParametricShape::Box {
                    width_mm: 100.0,
                    depth_mm: 50.0,
                    height_mm: 20.0,
                },
            )
            .unwrap(),
        );
        let pid = app.job.add_part("Rect", mesh);
        let iid = app.job.add_instance_centered_on_floor(pid).unwrap();
        app.selected_set.insert(iid);
        app.open_scale_dialog();
        app.scale_dlg.uniform = true;
        app.scale_dlg.mode_idx = 1; // Absolute (mm)

        let ctx = egui::Context::default();
        let screen = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(1280.0, 820.0));
        let collect_dim_boxes = |shapes: &[egui::epaint::ClippedShape]| {
            let mut texts = Vec::new();
            fn walk(shape: &egui::Shape, out: &mut Vec<(egui::Pos2, String)>) {
                match shape {
                    egui::Shape::Text(t) => {
                        out.push((t.visual_bounding_rect().center(), t.galley.text().to_owned()));
                    }
                    egui::Shape::Vec(v) => {
                        for child in v {
                            walk(child, out);
                        }
                    }
                    _ => {}
                }
            }
            for cs in shapes {
                walk(&cs.shape, &mut texts);
            }
            let mut boxes: Vec<(egui::Pos2, String)> = texts
                .iter()
                .filter(|(_, s)| s == " mm")
                .filter_map(|(mm_pos, _)| {
                    texts
                        .iter()
                        .filter(|(p, s)| (p.y - mm_pos.y).abs() < 4.0 && p.x < mm_pos.x && s.trim().parse::<f32>().is_ok())
                        .max_by(|a, b| a.0.x.total_cmp(&b.0.x))
                        .map(|(p, s)| (*p, s.clone()))
                })
                .collect();
            boxes.sort_by(|a, b| a.0.y.total_cmp(&b.0.y));
            boxes
        };
        let run_frame = |app: &mut NestCraftApp, events: Vec<egui::Event>| {
            let mut out = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(screen),
                    events,
                    ..Default::default()
                },
                |ui| app.draw_scale_modal(ui.ctx()),
            );
            out.textures_delta.clear();
            out
        };

        // Frame 1 & 2: lay out the centered window and discover the Size X/Y/Z DragValue positions.
        let _ = run_frame(&mut app, vec![]);
        let out = run_frame(&mut app, vec![]);
        let boxes = collect_dim_boxes(&out.shapes);
        assert_eq!(boxes.len(), 3, "expected 3 dim boxes, got {boxes:?}");
        let size_y_pos = boxes[1].0;

        // Click Size Y to enter edit mode (select-all), then type "100" without Enter or blur.
        let _ = run_frame(
            &mut app,
            vec![
                egui::Event::PointerMoved(size_y_pos),
                egui::Event::PointerButton {
                    pos: size_y_pos,
                    button: egui::PointerButton::Primary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
                egui::Event::PointerButton {
                    pos: size_y_pos,
                    button: egui::PointerButton::Primary,
                    pressed: false,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
        let typed = run_frame(&mut app, vec![egui::Event::Text("100".to_owned())]);
        assert!((app.scale_dlg.abs_mm[0] - 200.0).abs() < 1e-3);
        assert!((app.scale_dlg.abs_mm[1] - 100.0).abs() < 1e-3);
        assert!((app.scale_dlg.abs_mm[2] - 40.0).abs() < 1e-3);
        assert!((app.scale_dlg.pct[0] - 200.0).abs() < 1e-3);
        assert!((app.scale_dlg.factor[0] - 2.0).abs() < 1e-4);
        assert!(
            typed
                .viewport_output
                .values()
                .any(|v| v.repaint_delay.is_zero()),
            "editing Size Y must request an immediate repaint so Size X updates live"
        );

        // Next frame (with no input) must display the live-updated Size X and Size Z text.
        let after = run_frame(&mut app, vec![]);
        let after_boxes = collect_dim_boxes(&after.shapes);
        assert_eq!(after_boxes.len(), 2, "Size Y is in TextEdit mode; X and Z show mm suffix: {after_boxes:?}");
        assert!(after_boxes[0].1.starts_with("200"), "Size X text = {:?}", after_boxes[0].1);
        assert!(after_boxes[1].1.starts_with("40"), "Size Z text = {:?}", after_boxes[1].1);

        // Per-Axis mode: editing Size X must not alter Size Y or Size Z.
        app.scale_dlg.uniform = false;
        let _ = run_frame(&mut app, vec![]);
        let size_x_pos = collect_dim_boxes(&run_frame(&mut app, vec![]).shapes)[0].0;
        let _ = run_frame(
            &mut app,
            vec![
                egui::Event::PointerMoved(size_x_pos),
                egui::Event::PointerButton {
                    pos: size_x_pos,
                    button: egui::PointerButton::Primary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
                egui::Event::PointerButton {
                    pos: size_x_pos,
                    button: egui::PointerButton::Primary,
                    pressed: false,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
        let _ = run_frame(&mut app, vec![egui::Event::Text("50".to_owned())]);
        assert!((app.scale_dlg.abs_mm[0] - 50.0).abs() < 1e-3);
        assert!((app.scale_dlg.abs_mm[1] - 100.0).abs() < 1e-3);
        assert!((app.scale_dlg.abs_mm[2] - 40.0).abs() < 1e-3);
        assert!((app.scale_dlg.pct[0] - 50.0).abs() < 1e-3);
        assert!((app.scale_dlg.pct[1] - 200.0).abs() < 1e-3);
    }

    #[test]
    fn reduce_mesh_reuses_solidcraft_reducer_in_place_and_keep_original_with_undo() {
        let mut app = NestCraftApp::new();
        // Sphere with high segment count gives a closed mesh that QEM reduces cleanly.
        let sphere = Arc::new(
            nestcraft_core::primitives::generate_primitive_mesh(
                &nestcraft_core::primitives::ParametricShape::Sphere {
                    diameter_mm: 30.0,
                    segments: 24,
                },
            )
            .unwrap(),
        );
        let orig_tris = sphere.indices.len();
        assert!(orig_tris > 200, "expected high-poly sphere, got {orig_tris}");
        let pid = app.job.add_part("Sphere", sphere);
        let i1 = app.job.add_instance_centered_on_floor(pid).unwrap();
        let i2 = app.job.duplicate_instance(i1, 1).unwrap()[0];
        let i2_t_before = app.job.instance(i2).unwrap().transform;

        // Reduce in-place: both shared instances update and keep their transforms, with undo.
        let target = orig_tris / 2;
        let out = crate::ui_modals::reduce_mesh::reduce_trimesh(
            pid,
            &app.job.part(pid).unwrap().mesh,
            target,
        )
        .expect("solidcraft reduce_trimesh should succeed on closed sphere");
        assert!(out.achieved_tris < orig_tris);
        assert_eq!(out.mesh.indices.len(), out.achieved_tris);
        assert!(out.mesh.volume_mm3 > 0.0);

        app.apply_reduce_mesh_results(vec![out], &[i1, i2], false);
        assert_eq!(app.job.instances.len(), 2);
        assert!(app.job.part(pid).unwrap().mesh.indices.len() < orig_tris);
        assert_eq!(app.job.instance(i2).unwrap().transform, i2_t_before);
        assert!(app.status.contains("Reduced 1 part(s):"));

        assert!(app.undo());
        assert_eq!(app.job.part(pid).unwrap().mesh.indices.len(), orig_tris);

        // Keep original mode creates one shared reduced prototype and clones selected instances.
        let out2 = crate::ui_modals::reduce_mesh::reduce_trimesh(
            pid,
            &app.job.part(pid).unwrap().mesh,
            target,
        )
        .unwrap();
        let reduced_tris = out2.achieved_tris;
        app.apply_reduce_mesh_results(vec![out2], &[i1, i2], true);
        assert_eq!(app.job.instances.len(), 4);
        assert_eq!(app.job.part(pid).unwrap().mesh.indices.len(), orig_tris);
        let new_pids: std::collections::HashSet<_> = app
            .selected_set
            .iter()
            .filter_map(|id| app.job.instance(*id).map(|i| i.part_id))
            .collect();
        assert_eq!(new_pids.len(), 1);
        let new_pid = *new_pids.iter().next().unwrap();
        assert_ne!(new_pid, pid);
        assert_eq!(app.job.part(new_pid).unwrap().mesh.indices.len(), reduced_tris);

        // Reject target >= original cleanly.
        let err = crate::ui_modals::reduce_mesh::reduce_trimesh(
            pid,
            &app.job.part(pid).unwrap().mesh,
            orig_tris,
        );
        assert!(err.is_err());
    }

    #[test]
    fn progress_modal_never_clashes_with_same_title_tool_window() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let iid = app.job.instances[0].id;
        app.selected_set.insert(iid);
        app.open_reduce_mesh_dialog();
        let (_tx, rx) = std::sync::mpsc::channel();
        app.calc_task = Some(BackgroundCalcTask {
            title: "Reduce Mesh".to_owned(),
            show_progress: true,
            completed: Arc::new(std::sync::atomic::AtomicUsize::new(0)),
            total: Arc::new(std::sync::atomic::AtomicUsize::new(1)),
            stage: Arc::new(std::sync::Mutex::new(
                "Reducing 'Sample Part' (12,000 → 6,000 tris, 50%)...".to_owned(),
            )),
            started_at: std::time::Instant::now(),
            cancel: Arc::new(std::sync::atomic::AtomicBool::new(false)),
            rx,
        });
        let ctx = egui::Context::default();
        crate::icons::install_look_and_icons(&ctx);
        solidcraft_theme::apply(&ctx);
        ctx.options_mut(|o| o.warn_on_id_clash = true);
        let screen = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(1280.0, 820.0));
        let mut frame = |frame_i: usize| {
            let mut out = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(screen),
                    ..Default::default()
                },
                |ui| {
                    app.draw_reduce_mesh_modal(ui.ctx());
                    app.draw_calc_progress_modal(ui.ctx());
                },
            );
            out.textures_delta.clear();
            let mut errs = Vec::new();
            fn walk(s: &egui::Shape, errs: &mut Vec<String>) {
                match s {
                    egui::Shape::Text(t) => {
                        let txt = t.galley.text();
                        if txt.contains("use of") {
                            errs.push(txt.to_owned());
                        }
                    }
                    egui::Shape::Vec(v) => {
                        for c in v {
                            walk(c, errs);
                        }
                    }
                    _ => {}
                }
            }
            for cs in &out.shapes {
                walk(&cs.shape, &mut errs);
            }
            assert!(errs.is_empty(), "frame {frame_i} ID clashes: {errs:#?}");
        };
        frame(0);
        frame(1);
    }

    #[test]
    fn invert_selection_flips_visible_parts_and_skips_hidden() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.add_sample_part();
        app.add_sample_part();
        let id0 = app.job.instances[0].id;
        let id1 = app.job.instances[1].id;
        let id2 = app.job.instances[2].id;
        app.job.set_instance_hidden(id2, true);

        // Select id0 -> invert selects only visible unselected id1 (skips hidden id2).
        app.select_instance(Some(id0));
        app.invert_selection();
        assert_eq!(app.selected_set.len(), 1);
        assert!(app.selected_set.contains(&id1));
        assert!(!app.selected_set.contains(&id0));
        assert!(!app.selected_set.contains(&id2));

        // Invert again flips back to id0.
        app.invert_selection();
        assert_eq!(app.selected_set.len(), 1);
        assert!(app.selected_set.contains(&id0));

        // When all visible parts are selected, invert clears the selection.
        app.select_all_visible();
        assert_eq!(app.selected_set.len(), 2);
        app.invert_selection();
        assert!(app.selected_set.is_empty());

        // When nothing is selected, invert selects all visible parts.
        app.invert_selection();
        assert_eq!(app.selected_set.len(), 2);
        assert!(app.selected_set.contains(&id0));
        assert!(app.selected_set.contains(&id1));
        assert!(!app.selected_set.contains(&id2));
    }

    #[test]
    fn assign_unique_colors_gives_each_selected_part_distinct_color_with_undo() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        app.add_sample_part();
        app.add_sample_part();
        let id0 = app.job.instances[0].id;
        let id1 = app.job.instances[1].id;
        let id2 = app.job.instances[2].id;
        let same = Some([10, 20, 30]);
        app.job.set_instance_color(id0, same);
        app.job.set_instance_color(id1, same);
        app.job.set_instance_color(id2, same);

        app.select_instances(&[id0, id1, id2]);
        app.assign_unique_colors_to_selected();

        let colors: std::collections::HashSet<[u8; 3]> = [id0, id1, id2]
            .into_iter()
            .filter_map(|id| app.job.instance(id).and_then(|i| i.color))
            .collect();
        assert_eq!(colors.len(), 3, "each selected part should have a unique color");

        app.undo();
        for id in [id0, id1, id2] {
            assert_eq!(app.job.instance(id).and_then(|i| i.color), same);
        }
    }

    #[test]
    fn top_banner_update_button_stays_visible_on_narrow_windows() {
        let mut app = NestCraftApp::new();
        let ctx = egui::Context::default();
        let screen = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(800.0, 600.0));

        let find_text_rect = |shapes: &[egui::epaint::ClippedShape], needle: &str| {
            fn walk(shape: &egui::Shape, needle: &str) -> Option<egui::Rect> {
                match shape {
                    egui::Shape::Text(t) if t.galley.text() == needle => {
                        Some(t.visual_bounding_rect())
                    }
                    egui::Shape::Vec(v) => v.iter().find_map(|child| walk(child, needle)),
                    _ => None,
                }
            }
            shapes.iter().find_map(|cs| walk(&cs.shape, needle))
        };

        let render = |app: &mut NestCraftApp| {
            let t = solidcraft_theme::Tokens::get();
            let mut out = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(screen),
                    ..Default::default()
                },
                |ui| {
                    let c = ui.ctx().clone();
                    app.draw_app_bar(ui, &c, &t);
                    app.draw_workspace_and_ribbon(ui, &c, &t);
                },
            );
            out.textures_delta.clear();
            out
        };

        // Run two frames so egui settles layout widths.
        let _ = render(&mut app);
        let out = render(&mut app);
        let caption_w = if cfg!(target_os = "macos") {
            0.0
        } else {
            solidcraft_ui_kit::window_chrome::WIDTH
        };
        let rect = find_text_rect(&out.shapes, "Check for Updates")
            .expect("Check for Updates button must be rendered on the top banner");
        assert!(
            rect.left() >= 0.0 && rect.right() <= screen.right() - caption_w,
            "Check for Updates button must stay visible left of caption buttons inside an 800px window, got {rect:?}"
        );

        // When a newer release is offered, the pinned button switches to "Update to X.Y.Z"
        // and stays visible inside the narrow window.
        app.updater.release = Some(crate::update::Release {
            tag: "nestcraft-v99.0.0".into(),
            version: "99.0.0".into(),
            notes: "Test release".into(),
            html_url: crate::update::RELEASES_PAGE.into(),
            assets: Vec::new(),
        });
        let _ = render(&mut app);
        let out = render(&mut app);
        let rect = find_text_rect(&out.shapes, "Update to 99.0.0")
            .expect("Update to 99.0.0 button must be rendered on the top banner");
        assert!(
            rect.left() >= 0.0 && rect.right() <= screen.right() - caption_w,
            "Update to 99.0.0 button must stay visible left of caption buttons inside an 800px window, got {rect:?}"
        );

        // Verify both Light and Dark themes render cleanly with the themed app bar.
        let prev_dark = solidcraft_theme::is_dark();
        for dark in [false, true] {
            solidcraft_theme::set_dark(dark);
            solidcraft_theme::apply(&ctx);
            let _ = render(&mut app);
        }
        solidcraft_theme::set_dark(prev_dark);
        solidcraft_theme::apply(&ctx);
    }

    #[test]
    fn detail_image_crop_scales_with_dpi_and_rejects_tiny_regions() {
        let img = egui::ColorImage::filled([100, 80], egui::Color32::from_rgb(20, 120, 220));
        let rect_pts = egui::Rect::from_min_max(egui::pos2(10.0, 5.0), egui::pos2(30.0, 20.0));
        let (w, h, png) =
            crate::ui_modals::detail_image::crop_color_image_to_png(&img, rect_pts, 2.0)
                .expect("crop at 2x dpi");
        assert_eq!((w, h), (40, 30));
        assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));

        let decoded = crate::ui_modals::detail_image::png_bytes_to_color_image(&png)
            .expect("decode cropped png");
        assert_eq!(decoded.resolution(), [40, 30]);
        assert_eq!(decoded.pixels()[0], egui::Color32::from_rgb(20, 120, 220));

        // Out-of-bounds rect clamps safely to image dimensions.
        let oob = egui::Rect::from_min_max(egui::pos2(-50.0, -50.0), egui::pos2(200.0, 200.0));
        let (cw, ch, _) =
            crate::ui_modals::detail_image::crop_color_image_to_png(&img, oob, 1.0)
                .expect("clamped crop");
        assert_eq!((cw, ch), (100, 80));

        // Tiny (< 4px) crop is rejected.
        let tiny = egui::Rect::from_min_max(egui::pos2(1.0, 1.0), egui::pos2(2.0, 2.0));
        assert!(
            crate::ui_modals::detail_image::crop_color_image_to_png(&img, tiny, 1.0).is_err()
        );
    }

    #[test]
    fn detail_image_save_undo_redo_and_cache_purge() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let pid = app.job.parts[0].id;
        let png = solidcraft_viewport::png(4, 4, vec![255; 4 * 4 * 4]).expect("encode png");

        app.push_undo();
        let did = app
            .job
            .add_part_detail_image(pid, png.clone(), "Check rib thickness".to_owned())
            .expect("add detail");
        let ctx = egui::Context::default();
        let tex = ctx.load_texture(
            "detail_test",
            crate::ui_modals::detail_image::png_bytes_to_color_image(&png).expect("ci"),
            egui::TextureOptions::LINEAR,
        );
        app.detail_thumbs.insert((pid, did), tex);
        assert_eq!(app.job.part(pid).expect("part").detail_images.len(), 1);

        // Undo removes detail image; redo restores it.
        app.undo();
        assert!(app.job.part(pid).expect("part").detail_images.is_empty());
        app.redo();
        assert_eq!(app.job.part(pid).expect("part").detail_images.len(), 1);

        // Removing the detail image and purging clears its cached texture.
        assert!(app.job.remove_part_detail_image(pid, did));
        app.purge_unused_part_caches();
        assert!(!app.detail_thumbs.contains_key(&(pid, did)));
    }

    #[test]
    fn print_screen_and_ctrl_shift_p_trigger_and_esc_cancels_detail_capture() {
        let mut app = NestCraftApp::new();
        app.add_sample_part();
        let pid = app.job.parts[0].id;
        let ctx = egui::Context::default();

        let press = |app: &mut NestCraftApp, key: egui::Key, modifiers: egui::Modifiers| {
            let mut input = egui::RawInput::default();
            input.events.push(egui::Event::Key {
                key,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers,
            });
            let mut out = ctx.run_ui(input, |ui| {
                let c = ui.ctx().clone();
                app.handle_shortcuts(&c);
            });
            out.textures_delta.clear();
        };

        // PrintScreen starts capture even when the Quote modal is open, hiding it.
        app.report_dialog_open = true;
        press(&mut app, egui::Key::PrintScreen, egui::Modifiers::NONE);
        assert!(app.detail_image_ui.is_capturing());
        assert_eq!(app.detail_image_ui.target_part_id, Some(pid));
        assert!(!app.report_dialog_open);

        // Escape cancels capture and restores the Quote modal.
        press(&mut app, egui::Key::Escape, egui::Modifiers::NONE);
        assert!(!app.detail_image_ui.is_capturing());
        assert!(app.report_dialog_open);

        // Ctrl+Shift+P starts capture as the reliable fallback shortcut.
        app.report_dialog_open = false;
        let cmd_shift = egui::Modifiers {
            command: true,
            ctrl: true,
            shift: true,
            ..Default::default()
        };
        press(&mut app, egui::Key::P, cmd_shift);
        assert!(app.detail_image_ui.is_capturing());
        assert_eq!(app.detail_image_ui.target_part_id, Some(pid));
        press(&mut app, egui::Key::Escape, egui::Modifiers::NONE);
        assert!(!app.detail_image_ui.is_capturing());
    }

    #[test]
    fn studio_switch_preserves_independent_beds_and_sla_presets() {
        use nestcraft_core::model::{BuildJob, MachineProfile};
        use nestcraft_core::studio::ProcessStudio;

        let sla_presets = default_sla_machine_presets();
        assert_eq!(sla_presets.len(), 7, "6 shop SLA machines + Custom SLA");
        assert_eq!(sla_presets[0].name, "VIPER 1");
        assert_eq!(sla_presets[0].size_mm, [250.0, 250.0, 130.0]);
        assert_eq!(sla_presets[0].clearance_mm, 7.0);
        assert_eq!(sla_presets[5].name, "RAPLASS 700");
        assert_eq!(sla_presets[5].size_mm, [700.0, 700.0, 410.0]);
        assert_eq!(sla_presets[5].supported_layer_heights_mm, vec![0.05, 0.10, 0.15, 0.20]);

        let mut app = NestCraftApp::new();
        assert_eq!(app.active_studio, ProcessStudio::Sls);
        app.add_sample_part();
        let sls_count = app.job.instances.len();
        assert_eq!(sls_count, 1);

        // Switch to SLA Studio: fresh empty SLA bed with 7 machine slots.
        app.switch_studio(ProcessStudio::Sla);
        assert_eq!(app.active_studio, ProcessStudio::Sla);
        assert_eq!(app.job.studio, ProcessStudio::Sla);
        assert_eq!(app.machine_presets.len(), 7);
        assert_eq!(app.job.instances.len(), 0);
        app.add_sample_part();
        app.add_sample_part();
        assert_eq!(app.job.instances.len(), 2);

        // Switch back to SLS: original 1-part SLS bed is completely intact.
        app.switch_studio(ProcessStudio::Sls);
        assert_eq!(app.active_studio, ProcessStudio::Sls);
        assert_eq!(app.job.instances.len(), 1);

        // Loading an SLA `.nestc` while in SLS auto-switches to SLA without disturbing SLS bed.
        let mut loaded_sla = BuildJob::new_in_studio(
            ProcessStudio::Sla,
            MachineProfile::custom("NEO S", [450.0, 450.0, 210.0]),
        );
        loaded_sla.material_id = "sla_evolve".to_owned();
        app.apply_loaded_bed(loaded_sla, "test_sla.nestc", None);
        assert_eq!(app.active_studio, ProcessStudio::Sla);
        assert_eq!(app.job.machine.name(), "NEO S");
        assert_eq!(app.active_machine_slot, 4);

        app.switch_studio(ProcessStudio::Sls);
        assert_eq!(app.job.instances.len(), 1);
    }

    #[test]
    fn ribbon_tabs_commands_dirty_tracking_and_responsive_layout() {
        use crate::app::NestCraftRibbonTab;
        use nestcraft_core::studio::ProcessStudio;

        // SLS exposes 5 tabs including Prepare; SLA exposes 4 tabs without Prepare.
        assert_eq!(NestCraftRibbonTab::visible_for(ProcessStudio::Sls).len(), 5);
        assert!(NestCraftRibbonTab::visible_for(ProcessStudio::Sls).contains(&NestCraftRibbonTab::Prepare));
        assert_eq!(NestCraftRibbonTab::visible_for(ProcessStudio::Sla).len(), 4);
        assert!(!NestCraftRibbonTab::visible_for(ProcessStudio::Sla).contains(&NestCraftRibbonTab::Prepare));

        let mut app = NestCraftApp::new();
        assert!(!app.is_bed_dirty());
        app.add_sample_part();
        // Empty edit_revision == saved_revision until an undoable edit occurs.
        app.push_undo();
        assert!(app.is_bed_dirty());
        app.saved_revision = app.edit_revision;
        assert!(!app.is_bed_dirty());

        // SLS command catalog includes SLS-only tools.
        let sls_ids = app.visible_ribbon_command_ids();
        for expected in ["nest_3d", "gravity_settle", "sinterbox", "sprue_tree", "amt_hanger", "thermal_map", "interlock_check", "z_risk_zone", "firewall", "z_comp", "cleaning_sheet", "export_stls"] {
            assert!(sls_ids.contains(&expected), "SLS ribbon missing {expected}");
        }

        // Switching to SLA while on Prepare clamps active_tab to Edit and gates commands.
        app.ribbon.active_tab = NestCraftRibbonTab::Prepare;
        app.switch_studio(ProcessStudio::Sla);
        // Fresh SLA session starts on Edit.
        assert_eq!(app.ribbon.active_tab, NestCraftRibbonTab::Edit);
        let sla_ids = app.visible_ribbon_command_ids();
        for forbidden in ["nest_3d", "gravity_settle", "sinterbox", "sprue_tree", "amt_hanger", "thermal_map", "interlock_check", "z_risk_zone", "firewall"] {
            assert!(!sla_ids.contains(&forbidden), "SLA ribbon must exclude SLS-only {forbidden}");
        }
        for kept in ["z_comp", "sla_analysis", "sla_cavities", "sla_overhangs", "sla_shadow", "cleaning_sheet", "export_stls", "log_time"] {
            assert!(sla_ids.contains(&kept), "SLA ribbon missing {kept}");
        }

        // Render both studios at narrow (800x600) and wide (1920x1080) viewports without panicking.
        let ctx = egui::Context::default();
        for studio in [ProcessStudio::Sls, ProcessStudio::Sla] {
            app.switch_studio(studio);
            for (w, h) in [(800.0_f32, 600.0_f32), (1920.0_f32, 1080.0_f32)] {
                let screen = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(w, h));
                let t = solidcraft_theme::Tokens::get();
                let mut out = ctx.run_ui(
                    egui::RawInput {
                        screen_rect: Some(screen),
                        ..Default::default()
                    },
                    |ui| {
                        let c = ui.ctx().clone();
                        app.draw_app_bar(ui, &c, &t);
                        app.draw_workspace_and_ribbon(ui, &c, &t);
                    },
                );
                out.textures_delta.clear();
            }
        }
    }
