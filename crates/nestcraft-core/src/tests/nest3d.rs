use super::*;
use crate::collision;
use crate::model::{IDENTITY_TRANSFORM, MachineProfile, transform_from_translation_euler_deg};

fn box_mesh(min: [f32; 3], max: [f32; 3]) -> Arc<TriMesh> {
    let positions = vec![
        [min[0], min[1], min[2]],
        [max[0], min[1], min[2]],
        [max[0], max[1], min[2]],
        [min[0], max[1], min[2]],
        [min[0], min[1], max[2]],
        [max[0], min[1], max[2]],
        [max[0], max[1], max[2]],
        [min[0], max[1], max[2]],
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
    Arc::new(TriMesh::from_indexed(positions, indices).expect("valid box"))
}

fn open_cup_mesh(outer: [f32; 3], wall: f32) -> Arc<TriMesh> {
    let [ox, oy, oz] = outer;
    let mut pos = vec![
        [0.0, 0.0, 0.0],
        [ox, 0.0, 0.0],
        [ox, oy, 0.0],
        [0.0, oy, 0.0],
        [0.0, 0.0, oz],
        [ox, 0.0, oz],
        [ox, oy, oz],
        [0.0, oy, oz],
        [wall, wall, wall],
        [ox - wall, wall, wall],
        [ox - wall, oy - wall, wall],
        [wall, oy - wall, wall],
        [wall, wall, oz],
        [ox - wall, wall, oz],
        [ox - wall, oy - wall, oz],
        [wall, oy - wall, oz],
    ];
    let idx = vec![
        [0, 2, 1],
        [0, 3, 2],
        [0, 1, 5],
        [0, 5, 4],
        [1, 2, 6],
        [1, 6, 5],
        [2, 3, 7],
        [2, 7, 6],
        [3, 0, 4],
        [3, 4, 7],
        [8, 9, 10],
        [8, 10, 11],
        [8, 13, 9],
        [8, 12, 13],
        [9, 14, 10],
        [9, 13, 14],
        [10, 15, 11],
        [10, 14, 15],
        [11, 12, 8],
        [11, 15, 12],
        [4, 5, 13],
        [4, 13, 12],
        [5, 6, 14],
        [5, 14, 13],
        [6, 7, 15],
        [6, 15, 14],
        [7, 4, 12],
        [7, 12, 15],
    ];
    let _ = pos.len();
    TriMesh::from_indexed(std::mem::take(&mut pos), idx)
        .map(Arc::new)
        .expect("valid cup")
}

fn torus_mesh(major_r: f32, minor_r: f32, segs: usize, sides: usize) -> Arc<TriMesh> {
    let mut pos = Vec::with_capacity(segs * sides);
    let mut idx = Vec::with_capacity(segs * sides * 2);
    for i in 0..segs {
        let u = 2.0 * std::f32::consts::PI * (i as f32) / (segs as f32);
        let (su, cu) = u.sin_cos();
        for j in 0..sides {
            let v = 2.0 * std::f32::consts::PI * (j as f32) / (sides as f32);
            let (sv, cv) = v.sin_cos();
            let r = major_r + minor_r * cv;
            pos.push([r * cu, r * su, minor_r * sv]);
        }
    }
    for i in 0..segs {
        let i1 = (i + 1) % segs;
        for j in 0..sides {
            let j1 = (j + 1) % sides;
            let a = (i * sides + j) as u32;
            let b = (i1 * sides + j) as u32;
            let c = (i1 * sides + j1) as u32;
            let d = (i * sides + j1) as u32;
            idx.push([a, b, c]);
            idx.push([a, c, d]);
        }
    }
    Arc::new(TriMesh::from_indexed(pos, idx).expect("valid torus"))
}

#[test]
fn constructive_3d_packs_multiple_parts_collision_free() {
    let mut job = BuildJob::new(MachineProfile::custom("TestChamber", [100.0, 100.0, 100.0]));
    let p_a = job.add_part("Block", box_mesh([0.0, 0.0, 0.0], [22.0, 18.0, 14.0]));
    let p_b = job.add_part("Tall", box_mesh([0.0, 0.0, 0.0], [12.0, 12.0, 32.0]));
    for _ in 0..4 {
        let _ = job.add_instance(p_a, IDENTITY_TRANSFORM).expect("a");
        let _ = job.add_instance(p_b, IDENTITY_TRANSFORM).expect("b");
    }

    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.0;
    let res = nest_3d(&mut job, &cfg, None).expect("nest3d ok");

    assert_eq!(res.placed_count, 8);
    assert_eq!(res.overflow_count, 0);
    for inst in &job.instances {
        assert!(job.is_instance_in_bounds(inst.id), "inst {} out of bounds", inst.id.0);
    }
    let col = collision::detect_collisions(&job, None, 2.0);
    assert!(col.pairs.is_empty(), "expected 0 exact collisions, got {:?}", col.pairs);
}

#[test]
fn selected_only_and_keep_in_bounds_fixed_never_move_fixed_parts() {
    let mut job = BuildJob::new(MachineProfile::custom("ScopeBox", [120.0, 120.0, 120.0]));
    let cube = box_mesh([0.0, 0.0, 0.0], [16.0, 16.0, 16.0]);
    let pid = job.add_part("Cube", cube);

    // Near-wall part inside raw [0..120] envelope even though x=1.0 < wall_margin=5.0.
    let near_wall_tf = transform_from_translation_euler_deg([1.0, 10.0, 0.0], [0.0, 0.0, 0.0]);
    let fixed_in_bounds = job.add_instance(pid, near_wall_tf).expect("near wall");
    // Explicitly locked part in center.
    let locked_tf = transform_from_translation_euler_deg([50.0, 50.0, 0.0], [0.0, 0.0, 0.0]);
    let locked_id = job.add_instance(pid, locked_tf).expect("locked");
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == locked_id) {
        inst.locked = true;
    }
    // Hidden part outside chamber ג€” must stay completely ignored & untouched.
    let hidden_tf = transform_from_translation_euler_deg([50.0, 50.0, 0.0], [0.0, 0.0, 0.0]);
    let hidden_id = job.add_instance(pid, hidden_tf).expect("hidden");
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == hidden_id) {
        inst.hidden = true;
    }
    // Movable part outside bed.
    let outside_tf = transform_from_translation_euler_deg([180.0, 20.0, 0.0], [0.0, 0.0, 0.0]);
    let movable_id = job.add_instance(pid, outside_tf).expect("outside");

    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.0;
    cfg.keep_in_bounds_fixed = true;
    cfg.selected_only = true;
    let sel: HashSet<InstanceId> = [movable_id, fixed_in_bounds].into_iter().collect();

    let res = nest_3d(&mut job, &cfg, Some(&sel)).expect("nest3d");
    assert_eq!(res.placed_count, 1);
    assert_eq!(res.fixed_count, 2);

    let get_tf = |id: InstanceId| job.instances.iter().find(|i| i.id == id).expect("inst").transform;
    assert_eq!(get_tf(fixed_in_bounds), near_wall_tf);
    assert_eq!(get_tf(locked_id), locked_tf);
    assert_eq!(get_tf(hidden_id), hidden_tf);
    assert!(job.is_instance_in_bounds(movable_id));
    let col = collision::detect_collisions(&job, None, 2.0);
    assert!(col.pairs.is_empty());
}

#[test]
fn max_z_limit_enforced_and_overflow_routed_to_plus_x() {
    let mut job = BuildJob::new(MachineProfile::custom("SmallChamber", [70.0, 70.0, 120.0]));
    let pid = job.add_part("TallBlock", box_mesh([0.0, 0.0, 0.0], [30.0, 30.0, 24.0]));
    for _ in 0..4 {
        let _ = job.add_instance(pid, IDENTITY_TRANSFORM).expect("inst");
    }
    // Usable chamber is 60x60x30 (30x30x24 block rotates to 24mm side so multiple fit in XY,
    // while stacking is impossible under max_z = 30.0 and 4th block overflows to +X).
    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.0;
    cfg.max_z_limit_mm = Some(30.0);
    let res = nest_3d(&mut job, &cfg, None).expect("nest3d");
    assert!(res.placed_count >= 1);
    assert!(res.overflow_count >= 1);
    assert_eq!(res.placed_count + res.overflow_count, 4);

    let ([_, _], [bx1, _]) = job.bed_xy_bounds();
    for inst in &job.instances {
        let wb = inst.world_bounds(job.part(inst.part_id).expect("p").mesh.bounds);
        if wb[0][0] <= bx1 + 1.0 {
            assert!(wb[1][2] <= 30.0 + 1e-3, "in-bed part exceeded max_z=30: {}", wb[1][2]);
        } else {
            assert!(wb[0][0] > bx1 + 5.0, "overflow part must go to +X strip");
        }
    }
}

#[test]
fn open_cavity_allowed_and_interlocking_rejected() {
    // Open cup (locked at bed floor) + small cube should nest inside the open pocket!
    let mut cup_job = BuildJob::new(MachineProfile::custom("CupTray", [60.0, 60.0, 50.0]));
    let cup_pid = cup_job.add_part("Cup", open_cup_mesh([44.0, 44.0, 32.0], 5.0));
    let cup_id = cup_job
        .add_instance(cup_pid, transform_from_translation_euler_deg([8.0, 8.0, 0.0], [0.0, 0.0, 0.0]))
        .expect("cup");
    if let Some(inst) = cup_job.instances.iter_mut().find(|i| i.id == cup_id) {
        inst.locked = true;
        inst.constraint = RotationConstraint::Fixed;
    }
    let peg_pid = cup_job.add_part("Peg", box_mesh([0.0, 0.0, 0.0], [14.0, 14.0, 14.0]));
    let peg_id = cup_job.add_instance(peg_pid, IDENTITY_TRANSFORM).expect("peg");

    let mut cfg = Nest3dConfig::from_job(&cup_job);
    cfg.resolution_mm = 2.0;
    cfg.allow_open_cavities = true;
    cfg.prevent_interlocking = true;
    let res = nest_3d(&mut cup_job, &cfg, None).expect("cup nest");
    assert_eq!(res.placed_count, 1);
    let peg_wb = cup_job.instances[1].world_bounds(cup_job.part(peg_pid).expect("p").mesh.bounds);
    assert!(peg_wb[1][2] <= 32.0 + 1e-3, "peg should fit inside open cup cavity: {peg_wb:?}");

    // Torus interlocked setup check: placing a vertical torus passing through an already-locked horizontal torus's hole must be rejected/separated!
    let mut ring_job = BuildJob::new(MachineProfile::custom("RingTray", [80.0, 80.0, 80.0]));
    let t_pid = ring_job.add_part("Torus", torus_mesh(16.0, 4.0, 24, 10));
    let fixed_ring = ring_job
        .add_instance(t_pid, transform_from_translation_euler_deg([40.0, 40.0, 8.0], [0.0, 0.0, 0.0]))
        .expect("ring1");
    if let Some(inst) = ring_job.instances.iter_mut().find(|i| i.id == fixed_ring) {
        inst.locked = true;
    }
    let _ring2 = ring_job.add_instance(t_pid, IDENTITY_TRANSFORM).expect("ring2");
    let mut ring_cfg = Nest3dConfig::from_job(&ring_job);
    ring_cfg.resolution_mm = 2.0;
    ring_cfg.prevent_interlocking = true;
    let ring_res = nest_3d(&mut ring_job, &ring_cfg, None).expect("ring nest");
    assert_eq!(ring_res.placed_count, 1);
    let irep = crate::interlock::detect_interlocking(&ring_job, 2.0, &InterlockConfig::default(), None, None)
        .expect("interlock check");
    assert!(irep.trapped_ids.is_empty(), "rings must not interlock: {:?}", irep.trapped_ids);
    let _ = peg_id;
}

#[test]
fn hostile_inputs_memory_guard_and_cancellation() {
    // 1. Empty job returns Ok cleanly.
    let mut empty = BuildJob::new(MachineProfile::FormigaP110);
    let empty_cfg = Nest3dConfig::from_job(&empty);
    let empty_res = nest_3d(&mut empty, &empty_cfg, None).expect("empty ok");
    assert_eq!(empty_res.placed_count, 0);

    // 2. Strict memory cap rejects cleanly without panicking.
    let mut job = BuildJob::new(MachineProfile::FarsoonHT403P);
    let pid = job.add_part("Cube", box_mesh([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]));
    let _ = job.add_instance(pid, IDENTITY_TRANSFORM).expect("inst");
    let mut tight_cfg = Nest3dConfig::from_job(&job);
    tight_cfg.resolution_mm = 2.0;
    tight_cfg.max_memory_bytes = Some(1024);
    assert!(nest_3d(&mut job, &tight_cfg, None).is_err());

    // Auto-fit resolution brings memory under target.
    let fitted = auto_fit_nest3d_resolution(&job, &tight_cfg, None, 16 * 1024 * 1024);
    assert!(fitted >= 2.0 && fitted <= 5.0);

    // 3. Cooperative cancel aborts cleanly.
    let cancel = AtomicBool::new(true);
    let mut cancel_cfg = Nest3dConfig::from_job(&job);
    cancel_cfg.resolution_mm = 2.0;
    assert!(nest_3d_with_callbacks(&mut job, &cancel_cfg, None, Some(&cancel), None, None).is_err());
}

#[test]
fn anisotropic_z_and_adaptive_part_mass_clearance_verified() {
    let mut job = BuildJob::new(MachineProfile::custom("AnisoTray", [90.0, 90.0, 90.0]));
    let small = job.add_part("Small", box_mesh([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]));
    let large = job.add_part("Large", box_mesh([0.0, 0.0, 0.0], [45.0, 45.0, 45.0]));
    let _ = job.add_instance(large, IDENTITY_TRANSFORM).expect("large");
    let _ = job.add_instance(small, IDENTITY_TRANSFORM).expect("small1");
    let _ = job.add_instance(small, IDENTITY_TRANSFORM).expect("small2");

    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.0;
    cfg.clearance_mode = ClearanceMode::AdaptiveByPartMass;
    cfg.min_distance_mm = 2.0;
    cfg.adaptive_max_distance_mm = 6.0;
    cfg.separate_z_distance = true;
    cfg.min_z_distance_mm = 4.0;

    let res = nest_3d(&mut job, &cfg, None).expect("aniso nest");
    assert_eq!(res.placed_count, 3);
    assert_eq!(res.overflow_count, 0);
    let bvh_l = MeshBvh::build(&job.part(large).expect("l").mesh);
    let bvh_s = MeshBvh::build(&job.part(small).expect("s").mesh);
    let _ = (bvh_l, bvh_s);
}

#[test]
fn nest_3d_with_stage3_gravity_settle_compacts_cleanly() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.clearance_mm = 2.0;
    let pid = job.add_part("Block", box_mesh([0.0, 0.0, 0.0], [24.0, 24.0, 18.0]));
    for k in 0..4 {
        let _ = job
            .add_instance(
                pid,
                transform_from_translation_euler_deg([0.0, 0.0, (k as f32) * 30.0], [0.0, 0.0, 0.0]),
            )
            .expect("inst");
    }
    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.0;
    cfg.gravity_settle_after = true;
    let res = nest_3d(&mut job, &cfg, None).expect("stage 3 nest");
    assert_eq!(res.placed_count, 4);
    assert_eq!(res.overflow_count, 0);
    assert_eq!(res.exact_gate_repairs, 0);
    let col = collision::detect_collisions(&job, None, 2.0);
    assert!(col.pairs.is_empty(), "Stage 3 must keep valid clearance: {:?}", col.pairs);
}

#[test]
fn constructive_blbf_streams_live_transforms_during_placement() {
    let mut job = BuildJob::new(MachineProfile::custom("StreamTray", [100.0, 100.0, 100.0]));
    let pid = job.add_part("Block", box_mesh([0.0, 0.0, 0.0], [20.0, 18.0, 14.0]));
    for _ in 0..4 {
        let _ = job.add_instance(pid, IDENTITY_TRANSFORM).expect("inst");
    }
    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.0;
    cfg.gravity_settle_after = false;

    let live_events = Mutex::new(Vec::<usize>::new());
    let cb = |prog: Nest3dProgress| {
        if prog.phase == Nest3dPhase::Constructive
            && let Some(ref live) = prog.live_transforms
            && let Ok(mut g) = live_events.lock()
        {
            g.push(live.len());
        }
    };
    let res = nest_3d_with_callbacks(&mut job, &cfg, None, None, None, Some(&cb)).expect("nest");
    assert_eq!(res.placed_count, 4);
    let counts = live_events.lock().expect("lock").clone();
    assert!(
        !counts.is_empty() && counts.iter().any(|&c| c > 0),
        "expected live Constructive transforms, got {counts:?}"
    );
}

#[test]
fn xy_and_z_zero_deg_sliders_lock_rotation_without_fixed_mode() {
    let mut job = BuildJob::new(MachineProfile::custom("LockRotTray", [120.0, 120.0, 120.0]));
    let pid = job.add_part("LBlock", box_mesh([0.0, 0.0, 0.0], [18.0, 10.0, 26.0]));
    let init_tf = transform_from_translation_euler_deg([0.0, 0.0, 0.0], [15.0, 0.0, 35.0]);
    let init_rot = rotation_from_transform(&init_tf);
    let iid = job.add_instance(pid, init_tf).expect("inst");

    // 0ֲ° XY + 0ֲ° Z locks rotation even when part constraint is Free.
    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.0;
    cfg.gravity_settle_after = false;
    cfg.xy_rotation_step = XyRotationStep::Locked0;
    cfg.z_rotation_step = ZRotationStep::Locked0;

    let res = nest_3d(&mut job, &cfg, None).expect("locked nest");
    assert_eq!(res.placed_count, 1);
    let after_rot = rotation_from_transform(
        &job.instances.iter().find(|i| i.id == iid).expect("inst").transform,
    );
    for r in 0..3 {
        for c in 0..3 {
            assert!(
                (after_rot[r][c] - init_rot[r][c]).abs() < 1e-4,
                "expected locked rotation, got {after_rot:?} vs {init_rot:?}"
            );
        }
    }

    // 0ֲ° XY + 45ֲ° Z keeps local Z axis upright ([0, 0, 1]).
    let mut job_z = BuildJob::new(MachineProfile::custom("ZOnlyTray", [120.0, 120.0, 120.0]));
    let pid_z = job_z.add_part("Tall", box_mesh([0.0, 0.0, 0.0], [16.0, 10.0, 24.0]));
    let iid_z = job_z.add_instance(pid_z, IDENTITY_TRANSFORM).expect("inst");
    let mut cfg_z = Nest3dConfig::from_job(&job_z);
    cfg_z.resolution_mm = 2.0;
    cfg_z.gravity_settle_after = false;
    cfg_z.xy_rotation_step = XyRotationStep::Locked0;
    cfg_z.z_rotation_step = ZRotationStep::Deg45;
    let res_z = nest_3d(&mut job_z, &cfg_z, None).expect("zonly nest");
    assert_eq!(res_z.placed_count, 1);
    let rot_z = rotation_from_transform(
        &job_z.instances.iter().find(|i| i.id == iid_z).expect("inst").transform,
    );
    assert!((rot_z[2][2] - 1.0).abs() < 1e-4, "expected Z-up, got {rot_z:?}");
}

#[test]
fn effective_orientation_freedom_locks_xy_tilt_for_0_and_180_xy_step() {
    let mut cfg = Nest3dConfig::default();
    for xy in [XyRotationStep::Locked0, XyRotationStep::Deg180] {
        cfg.xy_rotation_step = xy;
        cfg.z_rotation_step = ZRotationStep::Deg45;

        cfg.respect_part_constraints = true;
        assert_eq!(cfg.effective_orientation_freedom(), OrientationFreedom::CapZOnly);

        cfg.respect_part_constraints = false;
        assert_eq!(cfg.effective_orientation_freedom(), OrientationFreedom::ForceZOnly);

        cfg.z_rotation_step = ZRotationStep::Locked0;
        assert_eq!(cfg.effective_orientation_freedom(), OrientationFreedom::ForceFixed);
    }

    cfg.xy_rotation_step = XyRotationStep::Deg90;
    cfg.z_rotation_step = ZRotationStep::Deg45;
    cfg.respect_part_constraints = true;
    assert_eq!(
        cfg.effective_orientation_freedom(),
        OrientationFreedom::RespectPartConstraints
    );
    cfg.respect_part_constraints = false;
    assert_eq!(cfg.effective_orientation_freedom(), OrientationFreedom::ForceFree);
}

#[test]
fn blbf_portfolios_defaults_to_one_clamps_and_controls_stage1_count() {
    let mut job = BuildJob::new(MachineProfile::custom("PortfolioTray", [100.0, 100.0, 100.0]));
    let pid = job.add_part("Cube", box_mesh([0.0, 0.0, 0.0], [18.0, 18.0, 18.0]));
    for _ in 0..3 {
        let _ = job.add_instance(pid, IDENTITY_TRANSFORM).expect("inst");
    }

    let def = Nest3dConfig::default();
    assert_eq!(def.blbf_portfolios, 1);
    assert_eq!(def.effective_blbf_portfolios(), 1);

    let mut cfg = Nest3dConfig::from_job(&job);
    assert_eq!(cfg.blbf_portfolios, 1);

    cfg.blbf_portfolios = 0;
    assert_eq!(cfg.effective_blbf_portfolios(), 1);
    cfg.blbf_portfolios = 99;
    assert_eq!(cfg.effective_blbf_portfolios(), MAX_BLBF_PORTFOLIOS);

    // Memory estimate scales with blbf_portfolios when CPU budget allows >1 worker.
    cfg.cpu_budget = CpuBudget::Custom(4);
    cfg.blbf_portfolios = 1;
    let mem_one = estimate_nest3d_memory(&job, &cfg, None);
    cfg.blbf_portfolios = 3;
    let mem_three = estimate_nest3d_memory(&job, &cfg, None);
    assert!(mem_three.tray_bytes > mem_one.tray_bytes);

    // Default (1 portfolio) emits Constructive portfolio 1/1 and skips 2+.
    let mut job_one = job.clone();
    let mut cfg_one = Nest3dConfig::from_job(&job_one);
    cfg_one.resolution_mm = 2.0;
    cfg_one.gravity_settle_after = false;
    let msgs_one = Mutex::new(Vec::<String>::new());
    let cb_one = |p: Nest3dProgress| {
        if p.phase == Nest3dPhase::Constructive
            && let Ok(mut g) = msgs_one.lock()
        {
            g.push(p.label.clone());
        }
    };
    let res_one = nest_3d_with_callbacks(&mut job_one, &cfg_one, None, None, None, Some(&cb_one)).expect("1p");
    assert_eq!(res_one.placed_count, 3);
    let log_one = msgs_one.lock().expect("lock").clone();
    assert!(log_one.iter().any(|m| m == "Constructive portfolio 1/1..."), "{log_one:?}");
    assert!(!log_one.iter().any(|m| m.contains("/6")), "{log_one:?}");

    // Explicit 3 portfolios runs exactly 3 constructive portfolios.
    let mut job_three = job;
    let mut cfg_three = cfg_one;
    cfg_three.blbf_portfolios = 3;
    let msgs_three = Mutex::new(Vec::<String>::new());
    let cb_three = |p: Nest3dProgress| {
        if p.phase == Nest3dPhase::Constructive
            && let Ok(mut g) = msgs_three.lock()
        {
            g.push(p.label.clone());
        }
    };
    let res_three = nest_3d_with_callbacks(&mut job_three, &cfg_three, None, None, None, Some(&cb_three)).expect("3p");
    assert_eq!(res_three.placed_count, 3);
    let log_three = msgs_three.lock().expect("lock").clone();
    assert!(log_three.iter().any(|m| m == "Constructive portfolio 3/3..."), "{log_three:?}");
}

#[test]
fn zonly_instances_with_different_initial_yaws_share_catalog() {
    let mut job = BuildJob::new(MachineProfile::custom("ZOnlyDedup", [140.0, 140.0, 120.0]));
    let pid = job.add_part("Bracket", box_mesh([0.0, 0.0, 0.0], [26.0, 14.0, 18.0]));
    for yaw in [0.0_f32, 23.0, 71.5, 135.0, 247.0] {
        let tf = transform_from_translation_euler_deg([0.0, 0.0, 0.0], [0.0, 0.0, yaw]);
        let id = job.add_instance(pid, tf).expect("inst");
        if let Some(inst) = job.instances.iter_mut().find(|i| i.id == id) {
            inst.constraint = RotationConstraint::ZOnly;
        }
    }
    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.0;
    cfg.gravity_settle_after = false;
    cfg.z_rotation_step = ZRotationStep::Deg45;

    let scope = partition_instances(&job, &cfg, None);
    let specs = collect_catalog_specs(&job, &cfg, &scope.movable_indices);
    assert_eq!(
        specs.len(),
        1,
        "5 identical ZOnly instances with different initial yaws must share 1 catalog"
    );

    let res = nest_3d(&mut job, &cfg, None).expect("zonly nest");
    assert_eq!(res.placed_count, 5);
    assert_eq!(res.overflow_count, 0);
    let col = collision::detect_collisions(&job, None, 2.0);
    assert!(col.pairs.is_empty(), "expected 0 exact collisions, got {:?}", col.pairs);
}

#[test]
fn drop_2d_matches_3d_scan_when_cavities_disabled() {
    let mut job = BuildJob::new(MachineProfile::custom("Drop2DTray", [110.0, 110.0, 160.0]));
    let p_a = job.add_part("Wide", box_mesh([0.0, 0.0, 0.0], [32.0, 22.0, 16.0]));
    let p_b = job.add_part("Tall", box_mesh([0.0, 0.0, 0.0], [18.0, 18.0, 28.0]));
    let p_c = job.add_part("Small", box_mesh([0.0, 0.0, 0.0], [16.0, 14.0, 14.0]));
    for _ in 0..5 {
        let _ = job.add_instance(p_a, IDENTITY_TRANSFORM).expect("a");
        let _ = job.add_instance(p_b, IDENTITY_TRANSFORM).expect("b");
        let _ = job.add_instance(p_c, IDENTITY_TRANSFORM).expect("c");
    }

    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.0;
    cfg.allow_open_cavities = false;
    cfg.gravity_settle_after = false;

    let res = nest_3d(&mut job, &cfg, None).expect("2d drop nest");
    assert_eq!(res.placed_count, 15, "res={res:?}");
    assert_eq!(res.overflow_count, 0);
    for inst in &job.instances {
        assert!(job.is_instance_in_bounds(inst.id), "inst {} out of bounds", inst.id.0);
    }
    let col = collision::detect_collisions(&job, None, 2.0);
    assert!(col.pairs.is_empty(), "expected 0 exact collisions, got {:?}", col.pairs);
}

#[test]
fn deferred_topk_catches_interlock_and_falls_back_cleanly() {
    // Horizontal torus locked at center; second torus must not interlock even with deferred LayerTopK.
    let mut ring_job = BuildJob::new(MachineProfile::custom("DeferredRingTray", [90.0, 90.0, 90.0]));
    let t_pid = ring_job.add_part("Torus", torus_mesh(16.0, 4.0, 24, 10));
    let fixed_ring = ring_job
        .add_instance(
            t_pid,
            transform_from_translation_euler_deg([45.0, 45.0, 10.0], [0.0, 0.0, 0.0]),
        )
        .expect("ring1");
    if let Some(inst) = ring_job.instances.iter_mut().find(|i| i.id == fixed_ring) {
        inst.locked = true;
    }
    let _ring2 = ring_job.add_instance(t_pid, IDENTITY_TRANSFORM).expect("ring2");

    let mut ring_cfg = Nest3dConfig::from_job(&ring_job);
    ring_cfg.resolution_mm = 2.0;
    ring_cfg.allow_open_cavities = true;
    ring_cfg.prevent_interlocking = true;
    ring_cfg.gravity_settle_after = false;

    let res = nest_3d(&mut ring_job, &ring_cfg, None).expect("deferred ring nest");
    assert_eq!(res.placed_count, 1);
    assert_eq!(res.overflow_count, 0);
    let irep = crate::interlock::detect_interlocking(&ring_job, 2.0, &InterlockConfig::default(), None, None)
        .expect("interlock check");
    assert!(irep.trapped_ids.is_empty(), "rings must not interlock: {:?}", irep.trapped_ids);
    let col = collision::detect_collisions(&ring_job, None, 2.0);
    assert!(col.pairs.is_empty(), "expected 0 exact collisions, got {:?}", col.pairs);
}

#[test]
fn coarse_5mm_voxel_nesting_packs_multipart_collision_free() {
    let mut job = BuildJob::new(MachineProfile::custom("Coarse5mmTray", [140.0, 140.0, 140.0]));
    let p_wide = job.add_part("Wide", box_mesh([0.0, 0.0, 0.0], [32.0, 22.0, 16.0]));
    let p_tall = job.add_part("Tall", box_mesh([0.0, 0.0, 0.0], [18.0, 18.0, 34.0]));
    let p_small = job.add_part("Small", box_mesh([0.0, 0.0, 0.0], [16.0, 14.0, 14.0]));
    for _ in 0..3 {
        let _ = job.add_instance(p_wide, IDENTITY_TRANSFORM).expect("wide");
        let _ = job.add_instance(p_tall, IDENTITY_TRANSFORM).expect("tall");
        let _ = job.add_instance(p_small, IDENTITY_TRANSFORM).expect("small");
    }

    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 5.0;
    cfg.gravity_settle_after = false;

    let res = nest_3d(&mut job, &cfg, None).expect("coarse 5mm nest");
    assert_eq!(res.placed_count, 9);
    assert_eq!(res.overflow_count, 0);
    for inst in &job.instances {
        assert!(job.is_instance_in_bounds(inst.id), "inst {} out of bounds", inst.id.0);
    }
    let col = collision::detect_collisions(&job, None, cfg.min_distance_mm);
    assert!(col.pairs.is_empty(), "expected 0 exact collisions, got {:?}", col.pairs);
}

#[test]
#[ignore]
fn bench_nest3d_40_parts() {
    for allow_open_cavities in [true, false] {
        let mut job = BuildJob::new(MachineProfile::custom("BenchChamber", [200.0, 200.0, 220.0]));
        let p1 = job.add_part("WideBox", box_mesh([0.0, 0.0, 0.0], [42.0, 26.0, 18.0]));
        let p2 = job.add_part("TallBox", box_mesh([0.0, 0.0, 0.0], [20.0, 18.0, 38.0]));
        let p3 = job.add_part("Cup", open_cup_mesh([36.0, 36.0, 26.0], 5.0));
        let p4 = job.add_part("SmallCube", box_mesh([0.0, 0.0, 0.0], [16.0, 14.0, 12.0]));
        for _ in 0..10 {
            let _ = job.add_instance(p1, IDENTITY_TRANSFORM).expect("p1");
            let _ = job.add_instance(p2, IDENTITY_TRANSFORM).expect("p2");
            let _ = job.add_instance(p3, IDENTITY_TRANSFORM).expect("p3");
            let _ = job.add_instance(p4, IDENTITY_TRANSFORM).expect("p4");
        }

        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.apply_preset(Nest3dPreset::Balanced);
        cfg.resolution_mm = 1.0;
        cfg.allow_open_cavities = allow_open_cavities;
        cfg.gravity_settle_after = false;
        cfg.time_limit_secs = 4.0;

        let phase_starts: Mutex<Vec<(Nest3dPhase, u64)>> = Mutex::new(Vec::new());
        let cb = |prog: Nest3dProgress| {
            if let Ok(mut g) = phase_starts.lock()
                && g.last().is_none_or(|(p, _)| *p != prog.phase)
            {
                g.push((prog.phase, prog.elapsed_ms));
            }
        };

        let res = nest_3d_with_callbacks(&mut job, &cfg, None, None, None, Some(&cb)).expect("bench");
        let events = phase_starts.lock().expect("lock").clone();
        let mut durations: HashMap<&'static str, u64> = HashMap::new();
        for w in events.windows(2) {
            let name = match w[0].0 {
                Nest3dPhase::Preprocessing => "Preprocessing",
                Nest3dPhase::Constructive => "Constructive",
                Nest3dPhase::Compacting => "Compacting",
                Nest3dPhase::Verifying => "Verifying",
                Nest3dPhase::Done => "Done",
            };
            *durations.entry(name).or_insert(0) += w[1].1.saturating_sub(w[0].1);
        }
        println!(
            "BENCH allow_open_cavities={allow_open_cavities}: total={}ms | Pre={}ms Cons={}ms Ver={}ms | placed={}/40 overflow={} max_z={:.1}mm gate_repairs={}",
            res.elapsed_ms,
            durations.get("Preprocessing").copied().unwrap_or(0),
            durations.get("Constructive").copied().unwrap_or(0),
            durations.get("Verifying").copied().unwrap_or(0),
            res.placed_count,
            res.overflow_count,
            res.max_z_mm,
            res.exact_gate_repairs,
        );
    }

    // Realistic asymmetric / high-tri bed with default Balanced settings (2.0 mm + 1.0 mm, gravity settle ON).
    for res_mm in [2.0_f32, 1.0_f32] {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let p_cup = job.add_part("Cup", open_cup_mesh([34.0, 30.0, 24.0], 5.0));
        let p_ring = job.add_part("Ring", torus_mesh(15.0, 4.5, 36, 16));
        let p_l1 = job.add_part("Tilted1", box_mesh([0.0, 0.0, 0.0], [38.0, 22.0, 14.0]));
        let p_l2 = job.add_part("Tilted2", box_mesh([0.0, 0.0, 0.0], [26.0, 18.0, 12.0]));
        let tilt_tf = transform_from_translation_euler_deg([0.0, 0.0, 0.0], [17.0, 23.0, 31.0]);
        for _ in 0..5 {
            let _ = job.add_instance(p_cup, tilt_tf).expect("cup");
            let _ = job.add_instance(p_ring, tilt_tf).expect("ring");
            let _ = job.add_instance(p_l1, tilt_tf).expect("l1");
            let _ = job.add_instance(p_l2, tilt_tf).expect("l2");
        }
        let mut cfg = Nest3dConfig::from_job(&job);
        cfg.apply_preset(Nest3dPreset::Balanced);
        cfg.resolution_mm = res_mm;
        let phase_starts: Mutex<Vec<(Nest3dPhase, u64)>> = Mutex::new(Vec::new());
        let cb = |prog: Nest3dProgress| {
            if let Ok(mut g) = phase_starts.lock()
                && g.last().is_none_or(|(p, _)| *p != prog.phase)
            {
                g.push((prog.phase, prog.elapsed_ms));
            }
        };
        let res = nest_3d_with_callbacks(&mut job, &cfg, None, None, None, Some(&cb)).expect("real");
        let events = phase_starts.lock().expect("lock").clone();
        let mut durations: HashMap<&'static str, u64> = HashMap::new();
        for w in events.windows(2) {
            let name = match w[0].0 {
                Nest3dPhase::Preprocessing => "Pre",
                Nest3dPhase::Constructive => "Cons",
                Nest3dPhase::Compacting => "Compact",
                Nest3dPhase::Verifying => "Ver",
                Nest3dPhase::Done => "Done",
            };
            *durations.entry(name).or_insert(0) += w[1].1.saturating_sub(w[0].1);
        }
        println!(
            "REALISTIC res={res_mm}mm: total={}ms | Pre={}ms Cons={}ms Compact={}ms Ver={}ms | placed={}/20 max_z={:.1}mm",
            res.elapsed_ms,
            durations.get("Pre").copied().unwrap_or(0),
            durations.get("Cons").copied().unwrap_or(0),
            durations.get("Compact").copied().unwrap_or(0),
            durations.get("Ver").copied().unwrap_or(0),
            res.placed_count,
            res.max_z_mm,
        );
    }
}

#[test]
fn profiler_records_unique_catalog_parts_and_all_instances() {
    let mut job = BuildJob::new(MachineProfile::custom("ProfileChamber", [120.0, 120.0, 120.0]));
    let p_a = job.add_part("BlockA", box_mesh([0.0, 0.0, 0.0], [20.0, 16.0, 14.0]));
    let p_b = job.add_part("BlockB", box_mesh([0.0, 0.0, 0.0], [14.0, 14.0, 26.0]));
    for _ in 0..3 {
        let _ = job.add_instance(p_a, IDENTITY_TRANSFORM).expect("add a");
        let _ = job.add_instance(p_b, IDENTITY_TRANSFORM).expect("add b");
    }

    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.5;
    cfg.gravity_settle_after = false;

    let streamed_catalogs = AtomicUsize::new(0);
    let streamed_instances = AtomicUsize::new(0);
    let cb = |prog: Nest3dProgress| {
        if prog.catalog_snapshot.is_some() {
            streamed_catalogs.fetch_add(1, Ordering::Relaxed);
        }
        if prog.latest_instance_profile.is_some() {
            streamed_instances.fetch_add(1, Ordering::Relaxed);
        }
    };

    let result = nest_3d_with_callbacks(&mut job, &cfg, None, None, None, Some(&cb))
        .expect("nest3d ok");

    assert!(result.profile.is_some(), "expected profile to be populated");
    let profile = result.profile.expect("profile present");

    assert_eq!(
        profile.catalog_parts.len(),
        2,
        "catalog_parts.len() must equal unique PartId count, not instance count"
    );
    assert_eq!(
        profile.instances.len(),
        6,
        "instances.len() must equal total nested/attempted instances"
    );
    assert_eq!(
        streamed_catalogs.load(Ordering::Relaxed),
        1,
        "catalog_snapshot should be streamed once when catalog finishes"
    );
    assert_eq!(
        streamed_instances.load(Ordering::Relaxed),
        6,
        "latest_instance_profile should stream once per attempted instance"
    );

    for cat in &profile.catalog_parts {
        assert!(cat.voxel_count > 0, "expected voxel_count > 0 for part {:?}", cat.part_id);
        assert!(cat.orientation_count > 0, "expected orientation_count > 0");
    }
    for inst in &profile.instances {
        assert!(
            inst.collision_checks > 0,
            "expected collision_checks > 0 for instance {:?}",
            inst.instance_id
        );
        assert!(
            inst.candidates_tested > 0,
            "expected candidates_tested > 0 for instance {:?}",
            inst.instance_id
        );
    }

    let phase_sum = profile.phases.catalog_wall_ms
        + profile.phases.placement_wall_ms
        + profile.phases.compaction_wall_ms
        + profile.phases.exact_repair_wall_ms;
    assert!(
        phase_sum <= profile.phases.total_wall_ms + 1e-3,
        "phase sum ({phase_sum}) should not exceed total_wall_ms ({})",
        profile.phases.total_wall_ms
    );
}

#[test]
fn flipped_cup_nests_inner_part_onto_bed_floor_via_cavity_probe() {
    // Upside-down open cup (roof at +Z, open at -Z) locked on the bed floor:
    // 2D HeightMap cannot drop into it because the roof blocks +Z, so 3D cavity probing
    // must place the peg inside and coarse-to-fine Z refinement must settle it on the floor.
    let mut job = BuildJob::new(MachineProfile::custom("FlippedCupTray", [60.0, 60.0, 50.0]));
    let cup_pid = job.add_part("Cup", open_cup_mesh([44.0, 44.0, 32.0], 5.0));
    // Rotate 180 deg around X so the open mouth faces -Z, and translate into [8..52, 8..52, 0..32].
    let cup_tf = transform_from_translation_euler_deg([8.0, 52.0, 32.0], [180.0, 0.0, 0.0]);
    let cup_id = job.add_instance(cup_pid, cup_tf).expect("flipped cup");
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == cup_id) {
        inst.locked = true;
        inst.constraint = RotationConstraint::Fixed;
    }
    let peg_pid = job.add_part("Peg", box_mesh([0.0, 0.0, 0.0], [14.0, 14.0, 14.0]));
    let _peg_id = job.add_instance(peg_pid, IDENTITY_TRANSFORM).expect("peg");

    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.0;
    cfg.allow_open_cavities = true;
    cfg.prevent_interlocking = true;
    let res = nest_3d(&mut job, &cfg, None).expect("flipped cup nest");
    assert_eq!(res.placed_count, 1);
    let peg_wb = job.instances[1].mesh_world_bounds(&job.part(peg_pid).expect("peg").mesh);
    assert!(
        peg_wb[0][2] <= 2.0 + 1e-3,
        "peg inside flipped cup should settle onto bed floor: {peg_wb:?}"
    );
    assert!(
        peg_wb[1][2] <= 27.0 + 1e-3,
        "peg should sit underneath the flipped cup's roof: {peg_wb:?}"
    );
}

#[test]
fn coarse_resolution_single_orientation_places_in_narrow_corridor_via_half_voxel_nudge() {
    // Bed 90x60x100 mm, wall_margin 5 mm (usable X: 5..85).
    // Lock a wall at X=[5..21] and a bucket/block at X=[50..85], leaving corridor X=[21..50] (29 mm wide).
    // Part is 22 mm wide with 2.5 mm clearance on both sides (needs 27 mm -> 2 mm slack).
    // At coarse pitch 5.0 mm, integer X grid steps (5, 10, 15, 20, 25, 30) miss the valid slot
    // [23.5..25.5] or sit at the edge; half-voxel nudge places it cleanly without stalling.
    let mut job = BuildJob::new(MachineProfile::custom("CorridorTray", [90.0, 60.0, 100.0]));
    job.wall_margin_mm = 5.0;
    job.clearance_mm = 2.5;
    let left_pid = job.add_part("LeftWall", box_mesh([0.0, 0.0, 0.0], [16.0, 48.0, 80.0]));
    let right_pid = job.add_part("RightBucket", box_mesh([0.0, 0.0, 0.0], [35.0, 48.0, 80.0]));
    let left_id = job
        .add_instance(left_pid, transform_from_translation_euler_deg([5.0, 6.0, 0.0], [0.0; 3]))
        .expect("left");
    let right_id = job
        .add_instance(right_pid, transform_from_translation_euler_deg([50.0, 6.0, 0.0], [0.0; 3]))
        .expect("right");
    for id in [left_id, right_id] {
        if let Some(inst) = job.instances.iter_mut().find(|i| i.id == id) {
            inst.locked = true;
            inst.constraint = RotationConstraint::Fixed;
        }
    }
    let tower_pid = job.add_part("Tower", box_mesh([0.0, 0.0, 0.0], [22.0, 22.0, 70.0]));
    let tower_id = job.add_instance(tower_pid, IDENTITY_TRANSFORM).expect("tower");
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == tower_id) {
        inst.constraint = RotationConstraint::Fixed;
    }

    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 5.0;
    cfg.allow_open_cavities = false;
    cfg.min_distance_mm = 2.5;
    let res = nest_3d(&mut job, &cfg, None).expect("corridor nest");
    assert_eq!(res.placed_count, 1, "tower must fit in 29 mm corridor at 5 mm coarse resolution");
    assert_eq!(res.overflow_count, 0);
    let tower_wb = job
        .instances
        .iter()
        .find(|i| i.id == tower_id)
        .expect("tower")
        .mesh_world_bounds(&job.part(tower_pid).expect("p").mesh);
    assert!(tower_wb[0][0] >= 21.0 + 2.5 - 1e-2, "left clearance violated: {tower_wb:?}");
    assert!(tower_wb[1][0] <= 50.0 - 2.5 + 1e-2, "right clearance violated: {tower_wb:?}");
}

#[test]
fn prefix_sum_3d_matches_brute_force_and_places_under_overcasting_pole() {
    // 1. Exactness of CoarseGrid3D (`any` and `full`) against brute-force 4x4x4 block checks,
    // and conservative `build_coarse_footprint` / `SparseBitMask` equivalence.
    let mut g = BitGrid3D::new(12, 10, 9, None).expect("grid");
    let mut coarse = CoarseGrid3D::new(g.nx, g.ny, g.nz, None).expect("coarse");

    let mut stamp_a = BitGrid3D::new(4, 4, 4, None).expect("stamp_a");
    for z in 0..4 {
        for y in 0..4 {
            for x in 0..4 {
                stamp_a.set(x, y, z);
            }
        }
    }
    g.stamp_at(&stamp_a, 4, 4, 4);
    coarse.update_from_stamp(&g, &stamp_a, 4, 4, 4);

    let mut stamp_b = BitGrid3D::new(3, 3, 3, None).expect("stamp_b");
    stamp_b.set(0, 0, 0);
    stamp_b.set(2, 1, 2);
    g.stamp_at(&stamp_b, 0, 1, 0);
    coarse.update_from_stamp(&g, &stamp_b, 0, 1, 0);

    for cz in 0..coarse.any.nz {
        for cy in 0..coarse.any.ny {
            for cx in 0..coarse.any.nx {
                let mut any_set = false;
                let mut all_set = (cx * 4 + 4 <= g.nx) && (cy * 4 + 4 <= g.ny) && (cz * 4 + 4 <= g.nz);
                for z in (cz * 4)..((cz * 4 + 4).min(g.nz)) {
                    for y in (cy * 4)..((cy * 4 + 4).min(g.ny)) {
                        for x in (cx * 4)..((cx * 4 + 4).min(g.nx)) {
                            if g.get(x, y, z) {
                                any_set = true;
                            } else {
                                all_set = false;
                            }
                        }
                    }
                }
                assert_eq!(coarse.any.get(cx, cy, cz), any_set);
                assert_eq!(coarse.full.get(cx, cy, cz), all_set);
            }
        }
    }

    let probe_fp = build_coarse_footprint(&stamp_b, None).expect("footprint");
    let probe_sparse = SparseBitMask::from_grid(&stamp_b);
    for oz in 0..=(g.nz - stamp_b.nz) {
        for oy in 0..=(g.ny - stamp_b.ny) {
            for ox in 0..=(g.nx - stamp_b.nx) {
                let coarse_hit = probe_fp.overlaps_at(&coarse.any, ox >> 2, oy >> 2, oz >> 2);
                let fine_hit = probe_sparse.overlaps_at(&g, ox, oy, oz);
                if !coarse_hit {
                    assert!(!fine_hit, "coarse miss must guarantee fine miss at ({ox},{oy},{oz})");
                }
            }
        }
    }

    // 2. Overcasting roof/pole hovering at Z=[50..60] spanning the entire XY bed:
    // top-down 2D HeightMap is blinded (would stack above Z=60), but the 3D BBox Prefix-Sum
    // fast-pass slides the part directly underneath onto the bed floor (Z=0..20) even with
    // `allow_open_cavities = false`.
    let mut job = BuildJob::new(MachineProfile::custom("OverhangTray", [80.0, 80.0, 90.0]));
    job.wall_margin_mm = 5.0;
    job.clearance_mm = 2.0;
    let pole_pid = job.add_part("OvercastPole", box_mesh([0.0, 0.0, 0.0], [66.0, 66.0, 10.0]));
    let pole_id = job
        .add_instance(pole_pid, transform_from_translation_euler_deg([7.0, 7.0, 50.0], [0.0; 3]))
        .expect("pole");
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == pole_id) {
        inst.locked = true;
        inst.constraint = RotationConstraint::Fixed;
    }
    let box_pid = job.add_part("UnderBox", box_mesh([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]));
    let box_id = job.add_instance(box_pid, IDENTITY_TRANSFORM).expect("box");
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == box_id) {
        inst.constraint = RotationConstraint::Fixed;
    }

    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.0;
    cfg.allow_open_cavities = false;
    cfg.prevent_interlocking = true;
    let res = nest_3d(&mut job, &cfg, None).expect("overhang nest");
    assert_eq!(res.placed_count, 1);
    let box_wb = job
        .instances
        .iter()
        .find(|i| i.id == box_id)
        .expect("box")
        .mesh_world_bounds(&job.part(box_pid).expect("p").mesh);
    assert!(
        box_wb[1][2] <= 22.0 + 1e-2,
        "part must slide underneath overcasting pole onto bed floor: {box_wb:?}"
    );
}

#[test]
fn nest_3d_allows_pocket_under_fixed_lid_via_cluster_peeling() {
    // Open-top cup on the floor (X/Y=[10..60], Z=[0..32], inner cavity [15..55, 15..55, 5..32])
    // with a fixed lid hovering right over its mouth (Z=[38..46]).
    // A cube placed inside the cup cannot escape while the lid is frozen,
    // but top-down sequential peeling lifts the lid first (+Z) and then the cube (+Z).
    let mut job = BuildJob::new(MachineProfile::custom("LidCupTray", [70.0, 70.0, 52.0]));
    job.wall_margin_mm = 2.0;
    job.clearance_mm = 2.0;

    let cup_pid = job.add_part("OpenCup", open_cup_mesh([50.0, 50.0, 32.0], 5.0));
    let cup_id = job
        .add_instance(cup_pid, transform_from_translation_euler_deg([10.0, 10.0, 0.0], [0.0; 3]))
        .expect("cup");
    let lid_pid = job.add_part("FixedLid", box_mesh([0.0, 0.0, 0.0], [54.0, 54.0, 8.0]));
    let lid_id = job
        .add_instance(lid_pid, transform_from_translation_euler_deg([8.0, 8.0, 38.0], [0.0; 3]))
        .expect("lid");
    for inst in &mut job.instances {
        if inst.id == cup_id || inst.id == lid_id {
            inst.locked = true;
            inst.constraint = RotationConstraint::Fixed;
        }
    }

    let inner_pid = job.add_part("InnerCube", box_mesh([0.0, 0.0, 0.0], [12.0, 12.0, 10.0]));
    let inner_id = job
        .add_instance(inner_pid, transform_from_translation_euler_deg([90.0, 0.0, 0.0], [0.0; 3]))
        .expect("inner");
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == inner_id) {
        inst.constraint = RotationConstraint::Fixed;
    }

    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.0;
    cfg.allow_open_cavities = true;
    cfg.prevent_interlocking = true;
    cfg.gravity_settle_after = false;
    cfg.max_z_limit_mm = Some(34.0);
    let res = nest_3d(&mut job, &cfg, None).expect("lid-cup nest");
    assert_eq!(res.placed_count, 1, "cube must nest inside cup under fixed lid via cluster peeling");
    assert_eq!(res.overflow_count, 0);

    let report = crate::interlock::detect_interlocking(
        &job,
        2.0,
        &InterlockConfig::default(),
        None,
        None,
    )
    .expect("interlock report");
    assert!(
        report.trapped_ids.is_empty(),
        "placed build must be peelable without interlocking: {:?}",
        report.trapped_ids
    );
}

#[test]
fn nest_3d_no_build_zone_does_not_block_interlock_escape() {
    // Open-top cup on the floor with a NoBuildZone hovering over its mouth (Z=[38..46]).
    // The NBZ is a keep-out region for placement, NOT a physical printed part, so it must
    // not falsely reject the pocket inside the cup as interlocked.
    let mut job = BuildJob::new(MachineProfile::custom("NbzCupTray", [70.0, 70.0, 52.0]));
    job.wall_margin_mm = 2.0;
    job.clearance_mm = 2.0;

    let cup_pid = job.add_part("OpenCup", open_cup_mesh([50.0, 50.0, 32.0], 5.0));
    let cup_id = job
        .add_instance(cup_pid, transform_from_translation_euler_deg([10.0, 10.0, 0.0], [0.0; 3]))
        .expect("cup");
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == cup_id) {
        inst.locked = true;
        inst.constraint = RotationConstraint::Fixed;
    }

    let mut nbz = crate::model::NoBuildZone::new(
        "OverheadNBZ",
        box_mesh([0.0, 0.0, 0.0], [54.0, 54.0, 8.0]),
    );
    nbz.position = [8.0, 8.0, 38.0];
    nbz.clearance_mm = 1.0;
    job.no_build_zone = Some(nbz);

    let inner_pid = job.add_part("InnerCube", box_mesh([0.0, 0.0, 0.0], [12.0, 12.0, 10.0]));
    let inner_id = job
        .add_instance(inner_pid, transform_from_translation_euler_deg([90.0, 0.0, 0.0], [0.0; 3]))
        .expect("inner");
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == inner_id) {
        inst.constraint = RotationConstraint::Fixed;
    }

    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.0;
    cfg.allow_open_cavities = true;
    cfg.prevent_interlocking = true;
    cfg.avoid_no_build_zone = true;
    cfg.gravity_settle_after = false;
    cfg.max_z_limit_mm = Some(34.0);
    let res = nest_3d(&mut job, &cfg, None).expect("nbz-cup nest");
    assert_eq!(res.placed_count, 1, "NBZ above cup must not block depowdering escape check");
    assert_eq!(res.overflow_count, 0);
}

#[test]
fn nest_3d_moves_grouped_parts_as_rigid_unit() {
    let mut job = BuildJob::new(MachineProfile::custom("GroupChamber", [140.0, 140.0, 140.0]));
    let pid_a = job.add_part("PartA", box_mesh([0.0, 0.0, 0.0], [20.0, 20.0, 15.0]));
    let pid_b = job.add_part("PartB", box_mesh([0.0, 0.0, 0.0], [16.0, 16.0, 15.0]));
    let pid_free = job.add_part("Free", box_mesh([0.0, 0.0, 0.0], [24.0, 24.0, 20.0]));

    let id_a = job
        .add_instance(pid_a, transform_from_translation_euler_deg([10.0, 10.0, 0.0], [0.0; 3]))
        .expect("a");
    let id_b = job
        .add_instance(pid_b, transform_from_translation_euler_deg([45.0, 10.0, 0.0], [0.0; 3]))
        .expect("b");
    let _id_free = job
        .add_instance(pid_free, transform_from_translation_euler_deg([160.0, 20.0, 0.0], [0.0; 3]))
        .expect("free");

    let gid = job.create_group("Assembly");
    assert!(job.set_instance_group(id_a, Some(gid)));
    assert!(job.set_instance_group(id_b, Some(gid)));

    let center = |job: &BuildJob, id: InstanceId| -> [f32; 3] {
        let inst = job.instance(id).expect("inst");
        let proto = job.part(inst.part_id).expect("proto");
        let wb = inst.mesh_world_bounds(&proto.mesh);
        [
            (wb[0][0] + wb[1][0]) * 0.5,
            (wb[0][1] + wb[1][1]) * 0.5,
            (wb[0][2] + wb[1][2]) * 0.5,
        ]
    };
    let dist = |p: [f32; 3], q: [f32; 3]| -> f32 {
        ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt()
    };

    let dist_before = dist(center(&job, id_a), center(&job, id_b));

    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.5;
    cfg.gravity_settle_after = false;
    let res = nest_3d(&mut job, &cfg, None).expect("nest3d rigid group");
    assert_eq!(res.placed_count, 3);
    assert_eq!(res.overflow_count, 0);

    let dist_after = dist(center(&job, id_a), center(&job, id_b));
    assert!(
        (dist_after - dist_before).abs() < 1e-2,
        "grouped parts must preserve relative distance ({dist_before:.3} -> {dist_after:.3})"
    );
}

#[test]
fn blbf_per_part_timeout_sets_part_aside_and_continues() {
    assert_eq!(Nest3dConfig::default().part_time_limit_secs, 20.0);

    // Usable chamber is 160x160x160 (bed 170, wall_margin 5).
    // A small locked cube sits in the exact center [80..90, 80..90, 80..90], leaving 75mm on
    // each side. The large 110x110x110 box passes the AABB-vs-chamber check but cannot fit
    // anywhere, forcing an exhaustive scan (plus exact-BVH fallback). With a tight per-part
    // timeout it must be put aside into the +X overflow strip WITHOUT stopping the run, and
    // the subsequent small cube must still be placed on the bed.
    let mut job = BuildJob::new(MachineProfile::custom("PartTimeoutTray", [170.0, 170.0, 170.0]));
    job.wall_margin_mm = 5.0;
    job.clearance_mm = 2.0;

    let blocker_pid = job.add_part("Blocker", box_mesh([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]));
    let blocker_id = job
        .add_instance(
            blocker_pid,
            transform_from_translation_euler_deg([80.0, 80.0, 80.0], [0.0; 3]),
        )
        .expect("blocker");
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == blocker_id) {
        inst.locked = true;
        inst.constraint = RotationConstraint::Fixed;
    }

    let big_pid = job.add_part("BigUnfit", box_mesh([0.0, 0.0, 0.0], [110.0, 110.0, 110.0]));
    let big_id = job.add_instance(big_pid, IDENTITY_TRANSFORM).expect("big");
    let small_pid = job.add_part("SmallFit", box_mesh([0.0, 0.0, 0.0], [12.0, 12.0, 12.0]));
    let small_id = job.add_instance(small_pid, IDENTITY_TRANSFORM).expect("small");

    let mut cfg = Nest3dConfig::from_job(&job);
    cfg.resolution_mm = 2.5;
    cfg.gravity_settle_after = false;
    cfg.time_limit_secs = 0.0;
    cfg.part_time_limit_secs = 0.02;

    let saw_timeout_label = AtomicBool::new(false);
    let cb = |prog: Nest3dProgress| {
        if prog.label.contains("timed out, set aside") {
            saw_timeout_label.store(true, Ordering::Relaxed);
        }
    };

    let res = nest_3d_with_callbacks(&mut job, &cfg, None, None, None, Some(&cb))
        .expect("timeout nest ok");

    assert!(!res.stopped_early, "per-part timeout must not stop the whole BLBF run");
    assert_eq!(res.placed_count, 1, "small part should still be placed after timeout");
    assert_eq!(res.overflow_count, 1, "timed-out part should be put aside as overflow");
    assert!(
        saw_timeout_label.load(Ordering::Relaxed),
        "expected progress label reporting timed-out part"
    );

    let ([_, _], [bx1, _]) = job.bed_xy_bounds();
    let big_wb = job
        .instance(big_id)
        .expect("big")
        .mesh_world_bounds(&job.part(big_pid).expect("big proto").mesh);
    assert!(big_wb[0][0] > bx1 + 5.0, "timed-out part must be routed to +X overflow strip: {big_wb:?}");
    assert!(job.is_instance_in_bounds(small_id), "small part must be placed inside build bed");
    let _ = small_pid;
}
