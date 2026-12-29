use super::*;
use nestcraft_core::model::IDENTITY_TRANSFORM;
use solidcraft_viewport_gpu::view::INSTANCE_SIZE;

#[test]
fn builds_instanced_scene_for_duplicate_parts() {
    let mesh = Arc::new(
        TriMesh::from_indexed(
            vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
            vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
        )
        .expect("valid mesh"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("bracket", mesh);
    let i1 = job.add_instance(pid, IDENTITY_TRANSFORM).expect("i1");
    let _ = job.duplicate_instance(i1, 3).expect("duplicated");

    let mut cache = SceneCache::default();
    let selected = HashSet::from([i1]);
    let scene = build_gpu_scene(&job, &selected, &Tokens::get(), &mut cache);
    assert_eq!(scene.instanced.len(), 1);
    assert_eq!(scene.instanced[0].instances.len(), 4 * INSTANCE_SIZE);
    assert!(!scene.lines.is_empty());
}

#[test]
fn drag_splits_moving_instance_and_caches_no_build_zone_tris() {
    let mesh = Arc::new(
        TriMesh::from_indexed(
            vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
            vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
        )
        .expect("valid mesh"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("bracket", mesh.clone());
    let i1 = job.add_instance(pid, IDENTITY_TRANSFORM).expect("i1");
    let i2 = job.add_instance(pid, IDENTITY_TRANSFORM).expect("i2");
    job.no_build_zone = Some(nestcraft_core::model::NoBuildZone::new("nbz", mesh));

    let mut cache = SceneCache::default();
    let selected = HashSet::from([i1]);
    let tokens = Tokens::get();
    let exclude = DragExclude::Instances(vec![i1]);
    let static_scene = build_gpu_scene_with_exclude(
        &job,
        &selected,
        &tokens,
        &mut cache,
        Some(&exclude),
    );
    let moving_scene = build_moving_scene(&job, &selected, &tokens, &mut cache, &exclude);
    assert_eq!(static_scene.instanced.len(), 2); // i2 + no_build_zone
    assert_eq!(static_scene.instanced[0].instances.len(), INSTANCE_SIZE);
    assert_eq!(moving_scene.instanced.len(), 1);
    assert_eq!(moving_scene.instanced[0].instances.len(), INSTANCE_SIZE);
    assert!(Arc::ptr_eq(&static_scene.instanced[0].tris, &moving_scene.instanced[0].tris));

    let second_static = build_gpu_scene(&job, &selected, &tokens, &mut cache);
    let nbz_a = static_scene.instanced.iter().find(|m| m.key == u64::MAX).expect("nbz a");
    let nbz_b = second_static.instanced.iter().find(|m| m.key == u64::MAX).expect("nbz b");
    assert!(Arc::ptr_eq(&nbz_a.tris, &nbz_b.tris));
    let _ = i2;
}

#[test]
fn transparent_instance_uses_faded_look_separate_from_opaque_siblings() {
    let mesh = Arc::new(
        TriMesh::from_indexed(
            vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
            vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
        )
        .expect("valid mesh"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("bracket", mesh);
    let i1 = job.add_instance(pid, IDENTITY_TRANSFORM).expect("i1");
    let i2 = job.add_instance(pid, IDENTITY_TRANSFORM).expect("i2");
    assert!(job.set_instance_transparent(i2, true));

    let mut cache = SceneCache::default();
    let scene = build_gpu_scene(&job, &HashSet::from([i1]), &Tokens::get(), &mut cache);
    assert_eq!(scene.instanced.len(), 2);
    assert!(scene.instanced.iter().any(|m| m.look == InstanceLook::Pbr));
    assert!(scene.instanced.iter().any(|m| m.look == InstanceLook::Faded));
    assert!(Arc::ptr_eq(&scene.instanced[0].tris, &scene.instanced[1].tris));
    assert!(
        scene
            .palette
            .materials()
            .iter()
            .any(|mat| mat.pbr && mat.metallic == 0.0 && mat.roughness >= 0.8)
    );
}

#[test]
fn ray_picks_centered_instance() {
    let mesh = Arc::new(
        TriMesh::from_indexed(
            vec![
                [-10.0, -10.0, 0.0],
                [10.0, -10.0, 0.0],
                [10.0, 10.0, 0.0],
                [-10.0, 10.0, 0.0],
                [-10.0, -10.0, 20.0],
                [10.0, -10.0, 20.0],
                [10.0, 10.0, 20.0],
                [-10.0, 10.0, 20.0],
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
        .expect("valid box"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("box", mesh);
    let iid = job.add_instance_centered_on_floor(pid).expect("placed");

    let mut cam = default_camera(&job.machine);
    cam.target = [100.0, 125.0, 10.0].into();
    let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(800.0, 600.0));
    let picked = pick_instance(&job, &cam, rect, rect.center());
    assert_eq!(picked, Some(iid));
}

#[test]
fn ray_misses_empty_aabb_corner_of_tetrahedron() {
    let mesh = Arc::new(
        TriMesh::from_indexed(
            vec![[0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [0.0, 20.0, 0.0], [0.0, 0.0, 20.0]],
            vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
        )
        .expect("valid tet"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("tet", mesh);
    let _iid = job.add_instance_centered_on_floor(pid).expect("placed");

    // Top-down camera looking at the empty (18, 18, 18) corner of the tet's AABB.
    let cam = Camera {
        target: [108.0, 133.0, 10.0].into(),
        yaw: 0.0,
        pitch: 1.54,
        roll: 0.0,
        distance: 100.0,
        fov: 0.5,
        up: UpAxis::Z,
        frame: None,
    };
    let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(800.0, 600.0));
    assert_eq!(pick_instance(&job, &cam, rect, rect.center()), None);
}

#[test]
fn box_select_finds_visible_instance_in_screen_rect() {
    let mesh = Arc::new(
        TriMesh::from_indexed(
            vec![
                [-10.0, -10.0, 0.0],
                [10.0, -10.0, 0.0],
                [10.0, 10.0, 0.0],
                [-10.0, 10.0, 0.0],
                [-10.0, -10.0, 20.0],
                [10.0, -10.0, 20.0],
                [10.0, 10.0, 20.0],
                [-10.0, 10.0, 20.0],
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
        .expect("valid box"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("box", mesh);
    let iid = job.add_instance_centered_on_floor(pid).expect("placed");

    let cam = default_camera(&job.machine);
    let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(800.0, 600.0));
    assert_eq!(instances_in_screen_rect(&job, &cam, rect, rect), vec![iid]);
    let empty = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(5.0, 5.0));
    assert!(instances_in_screen_rect(&job, &cam, rect, empty).is_empty());

    let selected = HashSet::from([iid]);
    let centers = selected_centerpoints(&job, &selected, &cam, rect);
    assert_eq!(centers.len(), 1);
    assert!(centers[0].valid);
    assert!(rect.contains(centers[0].screen_pos));
    assert!(selected_rotation_handle(&job, &selected, &cam, rect).is_some());

    assert!(selected_centerpoints(&job, &HashSet::new(), &cam, rect).is_empty());
    assert!(selected_rotation_handle(&job, &HashSet::new(), &cam, rect).is_none());
}

#[test]
fn collision_highlight_uses_depth_tested_yellow_geometry_without_xray() {
    let cube = Arc::new(
        TriMesh::from_indexed(
            vec![
                [0.0, 0.0, 0.0],
                [20.0, 0.0, 0.0],
                [20.0, 20.0, 0.0],
                [0.0, 20.0, 0.0],
                [0.0, 0.0, 20.0],
                [20.0, 0.0, 20.0],
                [20.0, 20.0, 20.0],
                [0.0, 20.0, 20.0],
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
        .expect("valid cube"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("cube", cube);
    let _a = job.add_instance(pid, nestcraft_core::model::IDENTITY_TRANSFORM).expect("a");
    let _b = job
        .add_instance(pid, [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]])
        .expect("b");

    let rep = nestcraft_core::collision::detect_collisions(&job, None, 3.0);
    let hl = build_analysis_highlight_scene(&job, Some(&rep), None, None, None, None, None);
    assert!(hl.xray.is_empty(), "collision highlight should not use xray");
    assert!(hl.overlay.is_empty(), "collision highlight should not draw un-occluded overlay lines");
    assert!(!hl.trans.is_empty(), "expected depth-tested translucent yellow overlap quads");
    assert!(!hl.lines.is_empty(), "expected depth-tested seam/contact lines");

    let mut cache = SceneCache {
        collision_ids: rep.colliding_ids.clone(),
        ..Default::default()
    };
    let scene = build_gpu_scene_with_exclude(&job, &HashSet::new(), &Tokens::get(), &mut cache, None);
    assert!(
        scene
            .instanced
            .iter()
            .all(|m| matches!(m.look, InstanceLook::Opaque | InstanceLook::Pbr)),
        "colliding non-transparent parts should stay opaque"
    );

    let irep = nestcraft_core::interlock::InterlockReport {
        trapped_ids: rep.colliding_ids.clone(),
        trapped_clusters: vec![job.instances.iter().map(|i| i.id).collect()],
        peeling_order: Vec::new(),
        checked_components: 1,
    };
    let combined = build_analysis_highlight_scene(&job, Some(&rep), Some(&irep), None, None, None, None);
    assert!(combined.xray.is_empty(), "analysis highlight must stay depth-tested");
    assert!(!combined.lines.is_empty(), "expected wireframe and cluster link lines");
}

#[test]
fn stair_highlight_emits_depth_tested_tris_only_for_shallow_faces() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let cube = TriMesh::from_indexed(
        vec![
            [0.0, 0.0, 0.0],
            [20.0, 0.0, 0.0],
            [20.0, 20.0, 0.0],
            [0.0, 20.0, 0.0],
            [0.0, 0.0, 20.0],
            [20.0, 0.0, 20.0],
            [20.0, 20.0, 20.0],
            [0.0, 20.0, 20.0],
        ],
        vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [2, 3, 7],
            [2, 7, 6],
            [0, 4, 7],
            [0, 7, 3],
            [1, 2, 6],
            [1, 6, 5],
        ],
    )
    .expect("valid cube");
    let pid = job.add_part("cube", Arc::new(cube));
    let iid = job
        .add_instance(pid, nestcraft_core::model::IDENTITY_TRANSFORM)
        .expect("inst");

    let flat_rep = nestcraft_core::stair::analyze_stair_stepping(
        &job,
        nestcraft_core::stair::StairConfig::default(),
        None,
    );
    let flat_hl = build_analysis_highlight_scene(&job, None, None, Some(&flat_rep), None, None, None);
    assert!(flat_hl.tris.is_empty(), "axis-aligned cube should emit no stair tris");

    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == iid) {
        inst.transform =
            nestcraft_core::model::transform_from_translation_euler_deg([0.0, 0.0, 10.0], [12.0, 0.0, 0.0]);
    }
    let tilted_rep = nestcraft_core::stair::analyze_stair_stepping(
        &job,
        nestcraft_core::stair::StairConfig::default(),
        None,
    );
    let tilted_hl = build_analysis_highlight_scene(&job, None, None, Some(&tilted_rep), None, None, None);
    assert!(tilted_hl.xray.is_empty(), "stair highlight must stay depth-tested");
    assert!(tilted_hl.overlay.is_empty(), "stair highlight must not draw xray overlay");
    assert!(!tilted_hl.tris.is_empty(), "tilted cube should emit depth-tested stair tris");
}

#[test]
fn mesh_to_shared_tris_uses_exact_vertex_normals_without_flat_derivatives() {
    let mesh = TriMesh::from_indexed(
        vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
        vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
    )
    .expect("valid tet");

    let tris = mesh_to_shared_tris(&mesh);
    assert!(!tris.flat, "must keep vertex normals instead of flat derivative reconstruction");
    for (tri_i, corners) in tris.corners().enumerate() {
        let expected = mesh.tri_normals[tri_i];
        for (_, n) in corners {
            for k in 0..3 {
                assert!((n[k] - expected[k]).abs() < 1e-6);
            }
        }
    }
}

#[test]
fn viewport_lights_include_bottom_illumination_and_ambient_fill() {
    let lights = viewport_lights();
    assert!(
        lights.len() <= 21,
        "product_lights shader buffer holds at most 21 lights"
    );
    let has_bottom_dir = lights.iter().any(|l| l[3] == 0.0 && l[2] < -0.5 && l[4] > 0.0);
    let has_top_dir = lights.iter().any(|l| l[3] == 0.0 && l[2] > 0.5 && l[4] > 0.0);
    let has_ambient = lights.iter().any(|l| l[3] == 4.0 && l[4] > 0.0);
    assert!(has_top_dir, "must preserve upper directional lighting");
    assert!(has_bottom_dir, "must illuminate undersides from -Z");
    assert!(has_ambient, "must include gentle ambient fill");
}

#[test]
fn next_import_color_assigns_distinct_colors_and_reuses_same_part() {
    let mut job = BuildJob::default();
    let mesh = Arc::new(
        TriMesh::from_indexed(
            vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
        )
        .expect("tet"),
    );

    let mut seen = HashSet::new();
    let count = IMPORT_PART_PALETTE.len() + 6;
    let mut first_pid = None;
    let mut first_color = None;
    for i in 0..count {
        let pid = job.add_part(format!("part_{i}"), Arc::clone(&mesh));
        let color = next_import_color(&job, pid);
        assert!(seen.insert(color), "color {color:?} repeated at part {i}");
        let iid = job.add_instance(pid, IDENTITY_TRANSFORM).expect("inst");
        job.set_instance_color(iid, Some(color));
        if i == 0 {
            first_pid = Some(pid);
            first_color = Some(color);
        }
    }

    let reused = next_import_color(&job, first_pid.expect("first pid"));
    assert_eq!(Some(reused), first_color, "existing part_id should reuse its color");
}

#[test]
fn firewall_add_brush_picks_inward_facing_wall_and_respects_target_override() {
    use nestcraft_core::firewall::{FirewallConfig, FirewallWall, generate_firewall_preview};

    let job = BuildJob::new(MachineProfile::FarsoonHT403P);
    let preview = generate_firewall_preview(&job, &FirewallConfig::default()).expect("preview");
    let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(800.0, 600.0));

    // Place camera on +X side looking across the chamber toward the -X (Left) wall.
    let mut cam = default_camera_with_origin(&job.machine, job.bed_origin);
    cam.target = [0.0, 0.0, 100.0].into();
    cam.distance = 600.0;
    cam.yaw = 0.0;
    cam.pitch = 0.15;

    let eye = cam.eye().to_f32();
    let center = egui::pos2(400.0, 300.0);
    // Find whichever wall is actually behind the center ray (inward-facing).
    let auto_hits = pick_firewall_add_voxels_in_brush(
        &job,
        &preview.wall_grids,
        &cam,
        rect,
        center,
        36.0,
        None,
    );
    assert!(!auto_hits.is_empty(), "auto add brush should hit an inward-facing wall");
    let chosen_wall = auto_hits[0].0;
    let chosen_grid = preview.wall_grids[chosen_wall.index()].as_ref().expect("grid");
    let axis = usize::from(!chosen_grid.axis_is_x);
    assert!(
        (eye[axis] - chosen_grid.plane_t()) * chosen_grid.inward_normal()[axis] > 0.0,
        "auto add brush must pick a wall whose inner face points toward the camera"
    );

    // Explicit target_wall override restricts picking to the requested wall.
    let forced_hits = pick_firewall_add_voxels_in_brush(
        &job,
        &preview.wall_grids,
        &cam,
        rect,
        center,
        36.0,
        Some(FirewallWall::LeftNegX),
    );
    assert!(
        forced_hits.iter().all(|&(w, _, _)| w == FirewallWall::LeftNegX),
        "target_wall override must only return cells on the chosen wall"
    );
}

#[test]
fn firewall_erase_brush_ignores_occluded_opposite_wall() {
    use nestcraft_core::firewall::{FirewallConfig, FirewallWall, generate_firewall_preview};

    let mut job = BuildJob::new(MachineProfile::FarsoonHT403P);
    let mesh = Arc::new(nestcraft_core::primitives::box_mesh(20.0, 40.0, 40.0).expect("box"));
    let pid = job.add_part("p", mesh);
    // Put identical parts near Left (-X) and Right (+X) walls at Y=0, Z=100.
    job.add_instance(
        pid,
        [[1.0, 0.0, 0.0, -185.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 100.0]],
    )
    .expect("left");
    job.add_instance(
        pid,
        [[1.0, 0.0, 0.0, 185.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 100.0]],
    )
    .expect("right");

    let preview = generate_firewall_preview(&job, &FirewallConfig::default()).expect("preview");
    let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(800.0, 600.0));
    let mut cam = default_camera_with_origin(&job.machine, job.bed_origin);
    cam.target = [0.0, 0.0, 100.0].into();
    cam.distance = 600.0;
    cam.yaw = 0.0;
    cam.pitch = 0.0;

    let eye = cam.eye().to_f32();
    let left_grid = preview.wall_grids[FirewallWall::LeftNegX.index()].as_ref().expect("left");
    let right_grid = preview.wall_grids[FirewallWall::RightPosX.index()].as_ref().expect("right");
    let (near_wall, far_wall) = if (eye[0] - left_grid.plane_t()).abs() < (eye[0] - right_grid.plane_t()).abs() {
        (FirewallWall::LeftNegX, FirewallWall::RightPosX)
    } else {
        (FirewallWall::RightPosX, FirewallWall::LeftNegX)
    };
    let near_grid = preview.wall_grids[near_wall.index()].as_ref().expect("near");
    let sample_cell = (0..near_grid.nz)
        .flat_map(|iz| (0..near_grid.nu).map(move |iu| (iu, iz)))
        .find(|&(iu, iz)| near_grid.is_occupied(iu, iz))
        .expect("occupied cell on near wall");
    let screen_pt = project_world_to_screen(&job, &cam, rect, near_grid.cell_center(sample_cell.0, sample_cell.1))
        .expect("projected");

    let hits = pick_firewall_voxels_in_brush(&job, &preview.wall_grids, &cam, rect, screen_pt, 20.0);
    assert!(
        hits.iter().any(|&(w, _, _)| w == near_wall),
        "expected near wall hit, got {hits:?}"
    );
    assert!(
        hits.iter().all(|&(w, _, _)| w != far_wall),
        "far wall behind near wall must be occluded, got {hits:?}"
    );
}

#[test]
fn show_edges_emits_cached_crease_edges_on_static_and_moving_scenes() {
    let cube = Arc::new(
        TriMesh::from_indexed(
            vec![
                [-10.0, -10.0, 0.0],
                [10.0, -10.0, 0.0],
                [10.0, 10.0, 0.0],
                [-10.0, 10.0, 0.0],
                [-10.0, -10.0, 20.0],
                [10.0, -10.0, 20.0],
                [10.0, 10.0, 20.0],
                [-10.0, 10.0, 20.0],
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
        .expect("cube"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("cube", cube);
    let i1 = job.add_instance(pid, IDENTITY_TRANSFORM).expect("i1");
    let _i2 = job.add_instance(pid, IDENTITY_TRANSFORM).expect("i2");

    let mut cache = SceneCache::default();
    let selected = HashSet::from([i1]);
    let tokens = Tokens::get();

    // Off by default: no instanced edges attached and no cache entry populated.
    let off_scene = build_gpu_scene(&job, &selected, &tokens, &mut cache);
    assert!(off_scene.instanced[0].edges.is_none());
    assert!(cache.part_edges.is_empty());

    // Enabled: cube has 12 sharp 90-degree edges (face diagonals omitted).
    cache.show_edges = true;
    let exclude = DragExclude::Instances(vec![i1]);
    let on_scene =
        build_gpu_scene_with_exclude(&job, &selected, &tokens, &mut cache, Some(&exclude));
    let moving_scene = build_moving_scene(&job, &selected, &tokens, &mut cache, &exclude);
    let static_edges = on_scene.instanced[0]
        .edges
        .as_ref()
        .expect("static edges");
    let moving_edges = moving_scene.instanced[0]
        .edges
        .as_ref()
        .expect("moving edges");
    assert_eq!(static_edges.segments(), 12);
    assert!(Arc::ptr_eq(static_edges, moving_edges));
}

#[test]
fn show_edges_applies_to_all_isolated_studios() {
    let cube = Arc::new(
        TriMesh::from_indexed(
            vec![
                [-10.0, -10.0, 0.0],
                [10.0, -10.0, 0.0],
                [10.0, 10.0, 0.0],
                [-10.0, 10.0, 0.0],
                [-10.0, -10.0, 20.0],
                [10.0, -10.0, 20.0],
                [10.0, 10.0, 20.0],
                [-10.0, 10.0, 20.0],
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
        .expect("cube"),
    );
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("cube", cube.clone());
    let i1 = job.add_instance(pid, IDENTITY_TRANSFORM).expect("i1");
    let proto = job.part(pid).expect("proto").clone();
    let tokens = Tokens::get();
    let errors = MeshErrors::default();
    let compare_ui = crate::ui_modals::compare::CompareUiState::default();
    let mut measure_ui = crate::ui_modals::measure::MeasureUiState::default();
    measure_ui.target_instance_ids = vec![i1];

    for show_edges in [false, true] {
        let mut cache = SceneCache::default();
        cache.show_edges = show_edges;

        let scenes = [
            build_edit_mesh_studio_scene(&proto, IDENTITY_TRANSFORM, None, &tokens, &mut cache),
            build_label_studio_scene(
                &proto,
                IDENTITY_TRANSFORM,
                None,
                Some(&cube),
                false,
                &tokens,
                &mut cache,
            ),
            build_sprue_studio_scene(
                &proto,
                IDENTITY_TRANSFORM,
                None,
                None,
                false,
                &tokens,
                &mut cache,
            ),
            build_hanger_studio_scene(&proto, IDENTITY_TRANSFORM, None, None, &tokens, &mut cache),
            build_compare_studio_scene(
                &cube,
                pid,
                IDENTITY_TRANSFORM,
                &cube,
                Some(pid),
                IDENTITY_TRANSFORM,
                &compare_ui,
                &tokens,
                &mut cache,
            ),
            build_measure_studio_scene(&job, &measure_ui, &tokens, &mut cache),
            build_mesh_error_scene(&proto, IDENTITY_TRANSFORM, &errors, &tokens, &mut cache, false),
        ];

        for (idx, sc) in scenes.iter().enumerate() {
            assert!(!sc.instanced.is_empty(), "studio {idx} has instanced mesh");
            for mesh in &sc.instanced {
                if show_edges {
                    let e = mesh
                        .edges
                        .as_ref()
                        .unwrap_or_else(|| panic!("studio {idx} missing edges when enabled"));
                    assert_eq!(e.segments(), 12, "studio {idx} expected 12 cube edges");
                } else {
                    assert!(
                        mesh.edges.is_none(),
                        "studio {idx} unexpectedly emitted edges when disabled"
                    );
                }
            }
        }
    }
}
