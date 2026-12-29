//! Background import/export, save/load, 3D/2D nesting, collision, interlock, thermal, and NBZ workflows.

#[allow(unused_imports)]
use super::*;

fn manifold_quality_label(watertight: bool, repaired: bool) -> &'static str {
    if watertight {
        if repaired {
            "watertight, auto-repaired"
        } else {
            "watertight"
        }
    } else {
        "non-manifold — run Repair Mesh if needed"
    }
}

impl NestCraftApp {
    fn cleanup_replaced_sources(&mut self, source_ids: &[InstanceId]) {
        for id in source_ids {
            self.euler_edit.remove(id);
        }
        self.purge_unused_part_caches();
    }
}

/// Load all mesh/solid items from an external `.stl`, `.3mf`, or `.step`/`.stp` file as `(name, Arc<TriMesh>)` pairs.
pub(crate) fn load_external_mesh_items(path: &Path) -> Result<Vec<(String, Arc<TriMesh>)>, String> {
    let file_stem = path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("Part")
        .to_owned();
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let bytes = std::fs::read(path).map_err(|e| format!("Failed to read file: {e}"))?;
    let items: Vec<(String, Arc<TriMesh>)> = if crate::step_import::is_cad_ext(&ext) {
        let loaded = crate::step_import::read_cad(&bytes, &file_stem, &ext)?;
        if loaded.is_empty() {
            return Err("CAD file contained no solids.".to_owned());
        }
        let multi = loaded.len() > 1;
        loaded
            .into_iter()
            .map(|it| {
                let name = if multi && !it.name.trim().is_empty() {
                    it.name
                } else {
                    file_stem.clone()
                };
                (name, it.mesh)
            })
            .collect()
    } else if ext == "3mf" {
        let loaded = threemf::read_threemf(&bytes).map_err(|e| e.to_string())?;
        if loaded.is_empty() {
            return Err("3MF file contained no meshes.".to_owned());
        }
        let multi = loaded.len() > 1;
        loaded
            .into_iter()
            .map(|it| {
                let name = if multi && !it.name.trim().is_empty() {
                    it.name
                } else {
                    file_stem.clone()
                };
                (name, it.mesh)
            })
            .collect()
    } else if ext == "stl" {
        let mesh = Arc::new(stl::parse_stl(&bytes).map_err(|e| e.to_string())?);
        vec![(file_stem, mesh)]
    } else {
        return Err(format!(
            "Unsupported file '{}' (expected .stl, .3mf, .step, .stp, .x_t, or .p_t)",
            path.display()
        ));
    };
    Ok(items)
}

pub(crate) fn load_single_file_outcome_with_progress(
    path: &Path,
    inner_parallelism: usize,
    on_progress: &(dyn Fn(f32, String) + Sync),
) -> BackgroundLoadOutcome {
    let file_name = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("file")
        .to_owned();
    on_progress(0.10, format!("Reading {file_name}..."));
    let bytes = match std::fs::read(path) {
        Ok(b) => b,
        Err(e) => return BackgroundLoadOutcome::Failed(format!("Failed to read {}: {e}", path.display())),
    };
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .map(str::to_ascii_lowercase)
        .unwrap_or_default();
    if ext == "nestc" {
        on_progress(0.50, format!("Opening project {file_name}..."));
        match nestc::read_nestc(&bytes) {
            Ok(job) => {
                on_progress(1.0, format!("Opened {file_name}"));
                BackgroundLoadOutcome::OpenedBed {
                    job: Box::new(job),
                    path: Some(path.to_path_buf()),
                    path_display: path.display().to_string(),
                }
            }
            Err(e) => BackgroundLoadOutcome::Failed(format!("Open bed error: {e}")),
        }
    } else if ext == "3mf" || crate::step_import::is_cad_ext(&ext) {
        let is_cad = crate::step_import::is_cad_ext(&ext);
        let loaded = if is_cad {
            let label = if crate::step_import::is_xt_ext(&ext) { "Parasolid XT" } else { "STEP" };
            crate::step_import::read_cad_with_progress(&bytes, &file_name, &ext, on_progress)
                .map_err(|e| format!("{label} import error: {e}"))
        } else {
            on_progress(0.35, format!("Parsing 3MF {file_name}..."));
            threemf::read_threemf(&bytes).map_err(|e| format!("3MF import error: {e}"))
        };
        let norm_base = if is_cad { 0.72_f32 } else { 0.55_f32 };
        let norm_span = 0.95_f32 - norm_base;
        match loaded {
            Ok(items) => {
                let mut unique_meshes: Vec<(usize, Arc<TriMesh>)> = Vec::new();
                let mut seen_ptrs: HashSet<usize> = HashSet::new();
                for item in &items {
                    let key = Arc::as_ptr(&item.mesh) as usize;
                    if seen_ptrs.insert(key) {
                        unique_meshes.push((key, Arc::clone(&item.mesh)));
                    }
                }
                let n_unique = unique_meshes.len().max(1);
                let mesh_workers = inner_parallelism.min(n_unique).clamp(1, 16);
                let tris_by_ptr: HashMap<usize, Arc<SharedTris>> =
                    if mesh_workers <= 1 || unique_meshes.len() <= 1 {
                        unique_meshes
                            .into_iter()
                            .enumerate()
                            .map(|(idx, (key, mesh))| {
                                let frac = norm_base + norm_span * ((idx + 1) as f32 / n_unique as f32);
                                on_progress(
                                    frac,
                                    format!("Building normals ({file_name} {}/{n_unique})...", idx + 1),
                                );
                                (key, viewport::mesh_to_shared_tris(&mesh))
                            })
                            .collect()
                    } else {
                        let next = AtomicUsize::new(0);
                        let done_meshes = AtomicUsize::new(0);
                        let results: Mutex<Vec<(usize, Arc<SharedTris>)>> =
                            Mutex::new(Vec::with_capacity(unique_meshes.len()));
                        let unique_ref = &unique_meshes;
                        let file_name_ref = &file_name;
                        std::thread::scope(|s| {
                            for _ in 0..mesh_workers {
                                s.spawn(|| {
                                    let mut local = Vec::new();
                                    loop {
                                        let idx = next.fetch_add(1, Ordering::Relaxed);
                                        let Some((key, mesh)) = unique_ref.get(idx) else {
                                            break;
                                        };
                                        local.push((*key, viewport::mesh_to_shared_tris(mesh)));
                                        let done = done_meshes.fetch_add(1, Ordering::Relaxed) + 1;
                                        let frac = norm_base + norm_span * (done as f32 / n_unique as f32);
                                        on_progress(
                                            frac,
                                            format!(
                                                "Building normals ({file_name_ref} {done}/{n_unique})..."
                                            ),
                                        );
                                    }
                                    if let Ok(mut g) = results.lock() {
                                        g.extend(local);
                                    }
                                });
                            }
                        });
                        results.into_inner().unwrap_or_default().into_iter().collect()
                    };

                let prepared = items
                    .into_iter()
                    .filter_map(|item| {
                        let key = Arc::as_ptr(&item.mesh) as usize;
                        let tris = tris_by_ptr.get(&key)?;
                        Some((item, Arc::clone(tris)))
                    })
                    .collect();
                on_progress(1.0, format!("Loaded {file_name}"));
                BackgroundLoadOutcome::Imported {
                    name: file_name,
                    kind: ImportedKind::ThreeMf(prepared),
                }
            }
            Err(e) => BackgroundLoadOutcome::Failed(e),
        }
    } else if ext == "stl" {
        on_progress(0.35, format!("Parsing STL {file_name}..."));
        match stl::parse_stl(&bytes) {
            Ok(mesh) => {
                let mesh = Arc::new(mesh);
                on_progress(0.70, format!("Building normals ({file_name})..."));
                let tris = viewport::mesh_to_shared_tris(&mesh);
                let stem = path
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .unwrap_or("part")
                    .to_owned();
                on_progress(1.0, format!("Loaded {file_name}"));
                BackgroundLoadOutcome::Imported {
                    name: stem,
                    kind: ImportedKind::Stl(mesh, tris),
                }
            }
            Err(e) => BackgroundLoadOutcome::Failed(format!("STL import error: {e}")),
        }
    } else {
        BackgroundLoadOutcome::Failed(format!(
            "Unsupported file '{}' (expected .stl, .3mf, .step, .stp, or .nestc)",
            path.display()
        ))
    }
}


impl NestCraftApp {
    pub(crate) fn rebuild_analysis_overlay(&mut self) {
        let col = self
            .collision_check_active
            .then_some(self.collision_report.as_ref())
            .flatten();
        let il = self
            .interlock_check_active
            .then_some(self.interlock_report.as_ref())
            .flatten();
        let st = self
            .stair.open
            .then_some(self.stair.report.as_ref())
            .flatten();
        let split_preview = self.current_split_overlay_preview();
        let fw_voxel_brush = self.firewall_ui.open
            && self.firewall_ui.edit_mode != crate::ui_modals::firewall::FirewallEditMode::DeleteWall;
        let firewall_preview = self.firewall_ui.open.then_some(viewport::FirewallOverlay {
            candidates: self.firewall_ui.candidates.as_slice(),
            hovered_candidate_id: self.firewall_ui.hovered_candidate_id,
            wall_grids: &self.firewall_ui.wall_grids,
            voxel_brush_mode: fw_voxel_brush,
            add_mode: self.firewall_ui.hovered_add_mode,
            hovered_voxels: &self.firewall_ui.hovered_voxels,
        });
        let sla_ov = if self.active_studio == nestcraft_core::studio::ProcessStudio::Sla
            && (self.sla_analysis.show_cavities
                || self.sla_analysis.show_overhangs
                || self.sla_analysis.show_shadow)
        {
            self.sla_analysis.report.as_ref().map(|report| {
                viewport::SlaOverlayOptions {
                    report,
                    show_cavities: self.sla_analysis.show_cavities,
                    show_overhangs: self.sla_analysis.show_overhangs,
                    show_shadow: self.sla_analysis.show_shadow,
                }
            })
        } else {
            None
        };
        let col_empty = col.is_none_or(|rep| {
            rep.colliding_ids.is_empty()
                && rep.overlap_voxels.is_empty()
                && rep.overlap_quads.is_empty()
                && rep.intersection_segments.is_empty()
                && rep.contacts.is_empty()
        });
        let il_empty = il.is_none_or(|rep| rep.trapped_ids.is_empty());
        let st_empty = st.is_none_or(|rep| rep.faces.is_empty());
        let fw_empty = firewall_preview
            .as_ref()
            .is_none_or(|ov| ov.candidates.is_empty() && (!ov.voxel_brush_mode || ov.hovered_voxels.is_empty()));
        let sla_empty = sla_ov.as_ref().is_none_or(|ov| {
            (!ov.show_cavities || ov.report.cavities.is_empty())
                && (!ov.show_overhangs || ov.report.overhang_faces.is_empty())
                && (!ov.show_shadow || ov.report.shadow_quads.is_empty())
        });
        let is_empty =
            col_empty && il_empty && st_empty && split_preview.is_none() && fw_empty && sla_empty;
        if is_empty && !self.collision_overlay_nonempty {
            return;
        }
        let hl = viewport::build_analysis_highlight_scene(
            &self.job,
            col,
            il,
            st,
            split_preview.as_ref(),
            firewall_preview,
            sla_ov,
        );
        if let Ok(mut guard) = self.hl_slot.lock() {
            *guard = Some(hl);
        }
        self.hl_key = self.hl_key.wrapping_add(1).max(1);
        self.collision_overlay_nonempty = !is_empty;
    }

    pub(crate) fn apply_collision_overlay(&mut self, rep: &nestcraft_core::collision::CollisionReport) {
        self.collision_report = Some(rep.clone());
        self.rebuild_analysis_overlay();
    }

    pub(crate) fn apply_collision_report(
        &mut self,
        rep: &nestcraft_core::collision::CollisionReport,
        update_status: bool,
    ) {
        if self.scene_cache.collision_ids != rep.colliding_ids {
            self.scene_cache.collision_ids = rep.colliding_ids.clone();
            self.scene_dirty = true;
        }
        self.apply_collision_overlay(rep);
        if update_status {
            self.status = if rep.pairs.is_empty() {
                format!("Collision Check: No collisions ({:.1} mm clearance)", rep.clearance_mm)
            } else {
                format!(
                    "Collision Check: {} colliding pair(s), {} overlap voxel(s)",
                    rep.pairs.len(),
                    rep.overlap_voxels.len()
                )
            };
        }
    }

    pub(crate) fn apply_interlock_report(
        &mut self,
        rep: &nestcraft_core::interlock::InterlockReport,
        update_status: bool,
    ) {
        self.interlock_report = Some(rep.clone());
        if self.scene_cache.interlock_ids != rep.trapped_ids {
            self.scene_cache.interlock_ids = rep.trapped_ids.clone();
            self.scene_dirty = true;
        }
        self.rebuild_analysis_overlay();
        if update_status {
            self.status = if rep.trapped_ids.is_empty() {
                format!(
                    "Interlock Check: No interlocking parts ({} component(s) checked)",
                    rep.checked_components
                )
            } else {
                format!(
                    "Interlock Check: {} trapped part(s) in {} cluster(s)",
                    rep.trapped_ids.len(),
                    rep.trapped_clusters.len()
                )
            };
        }
    }

    pub(crate) fn clear_collision_highlight(&mut self) {
        self.collision_report = None;
        if !self.scene_cache.collision_ids.is_empty() {
            self.scene_cache.collision_ids.clear();
            self.scene_dirty = true;
        }
        self.rebuild_analysis_overlay();
    }

    pub(crate) fn toggle_collision_check(&mut self) {
        if let Some(task) = &self.calc_task
            && task.title == "Collision Check"
        {
            task.cancel.store(true, Ordering::Relaxed);
            self.calc_task = None;
        }
        self.collision_check_active = !self.collision_check_active;
        if self.collision_check_active {
            self.collision_cache.clear();
            self.collision_report = None;
            self.start_collision_check(true);
        } else {
            self.collision_cache.clear();
            self.clear_collision_highlight();
            self.status = "Collision Check disabled".to_owned();
            self.scene_dirty = true;
        }
    }

    pub(crate) fn toggle_interlock_check(&mut self) {
        if let Some(task) = &self.calc_task
            && task.title == "Interlock Check"
        {
            task.cancel.store(true, Ordering::Relaxed);
            self.calc_task = None;
        }
        self.interlock_check_active = !self.interlock_check_active;
        if self.interlock_check_active {
            self.interlock_report = None;
            self.interlock_dirty = false;
            self.start_interlock_check(true);
        } else {
            self.interlock_dirty = false;
            self.interlock_report = None;
            if !self.scene_cache.interlock_ids.is_empty() {
                self.scene_cache.interlock_ids.clear();
                self.scene_dirty = true;
            }
            self.rebuild_analysis_overlay();
            self.status = "Interlock Check disabled".to_owned();
            self.scene_dirty = true;
        }
    }

    pub(crate) fn start_interlock_check(&mut self, show_progress: bool) {
        if !show_progress && self.calc_task.is_some() {
            self.interlock_dirty = true;
            return;
        }
        if self.job.instances.is_empty() {
            let empty = nestcraft_core::interlock::InterlockReport {
                trapped_ids: HashSet::new(),
                trapped_clusters: Vec::new(),
                peeling_order: Vec::new(),
                checked_components: 0,
            };
            self.apply_interlock_report(&empty, true);
            return;
        }
        self.interlock_dirty = false;
        let job = self.job.clone();
        self.spawn_calc_task_cancellable("Interlock Check", show_progress, move |c, t, cancel| {
            let cfg = nestcraft_core::interlock::InterlockConfig::default();
            let res = nestcraft_core::interlock::detect_interlocking_with_progress(
                &job,
                INTERLOCK_VOXEL_PITCH_MM,
                &cfg,
                None,
                Some(&cancel),
                Some(&|done, tot| {
                    c.store(done, Ordering::Relaxed);
                    t.store(tot.max(1), Ordering::Relaxed);
                }),
            );
            CalcOutcome::Interlock(res.map_err(|e| e.to_string()))
        });
    }

    pub(crate) fn spawn_calc_task(
        &mut self,
        title: &str,
        show_progress: bool,
        work: impl FnOnce(Arc<AtomicUsize>, Arc<AtomicUsize>) -> CalcOutcome + Send + 'static,
    ) {
        self.spawn_calc_task_cancellable(title, show_progress, move |c, t, _cancel| work(c, t));
    }

    pub(crate) fn spawn_calc_task_cancellable(
        &mut self,
        title: &str,
        show_progress: bool,
        work: impl FnOnce(Arc<AtomicUsize>, Arc<AtomicUsize>, Arc<AtomicBool>) -> CalcOutcome + Send + 'static,
    ) {
        self.spawn_calc_task_with_stage(title, show_progress, String::new(), move |c, t, cancel, _stage| {
            work(c, t, cancel)
        });
    }

    pub(crate) fn spawn_calc_task_with_stage(
        &mut self,
        title: &str,
        show_progress: bool,
        initial_stage: String,
        work: impl FnOnce(Arc<AtomicUsize>, Arc<AtomicUsize>, Arc<AtomicBool>, Arc<Mutex<String>>) -> CalcOutcome
            + Send
            + 'static,
    ) {
        if let Some(prev) = &self.calc_task {
            prev.cancel.store(true, Ordering::Relaxed);
        }
        let completed = Arc::new(AtomicUsize::new(0));
        let total = Arc::new(AtomicUsize::new(1));
        let stage = Arc::new(Mutex::new(initial_stage));
        let cancel = Arc::new(AtomicBool::new(false));
        let c = completed.clone();
        let t = total.clone();
        let s = stage.clone();
        let cancel_worker = cancel.clone();
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            let out = work(c, t, cancel_worker, s);
            let _ = tx.send(out);
        });
        self.calc_task = Some(BackgroundCalcTask {
            title: title.to_owned(),
            show_progress,
            completed,
            total,
            stage,
            started_at: std::time::Instant::now(),
            cancel,
            rx,
        });
    }

    pub(crate) fn start_collision_check(&mut self, show_progress: bool) {
        use nestcraft_core::collision::CollisionDiff;
        match self.collision_cache.diff(&self.job, COLLISION_VOXEL_PITCH_MM) {
            CollisionDiff::NoChange => return,
            CollisionDiff::RemovalsOnly { .. } => {
                let rep = self.collision_cache.sync(&self.job, COLLISION_VOXEL_PITCH_MM);
                self.apply_collision_report(&rep, true);
                return;
            }
            CollisionDiff::Incremental { ref dirty_ids, .. }
                if self.collision_cache.count_candidate_pairs(&self.job, dirty_ids) == 0 =>
            {
                let rep = self.collision_cache.sync(&self.job, COLLISION_VOXEL_PITCH_MM);
                self.apply_collision_report(&rep, true);
                return;
            }
            CollisionDiff::FullRebuild
                if !show_progress
                    && !self.collision_cache.is_initialized()
                    && self
                        .calc_task
                        .as_ref()
                        .is_some_and(|t| t.title == "Collision Check") =>
            {
                return;
            }
            CollisionDiff::Incremental { .. } | CollisionDiff::FullRebuild => {}
        }

        let job = self.job.clone();
        let mut cache = self.collision_cache.clone();
        self.spawn_calc_task("Collision Check", show_progress, move |c, t| {
            let rep = cache.sync_with_progress(
                &job,
                COLLISION_VOXEL_PITCH_MM,
                Some(&|done, tot| {
                    c.store(done, Ordering::Relaxed);
                    t.store(tot.max(1), Ordering::Relaxed);
                }),
            );
            CalcOutcome::Collision {
                report: rep,
                cache: Box::new(cache),
            }
        });
    }

    pub(crate) fn request_nest3d_stop_and_apply(&mut self) {
        if let Some(task) = &self.nest3d_task {
            task.stop_and_apply.store(true, Ordering::Relaxed);
            self.status = "Stopping 3D Nest and applying best layout...".to_owned();
        }
    }

    pub(crate) fn request_nest3d_cancel(&mut self) {
        if let Some(task) = &self.nest3d_task {
            task.cancel.store(true, Ordering::Relaxed);
            self.status = "Cancelling 3D Nest...".to_owned();
        }
    }

    pub(crate) fn spawn_nest3d_task(
        &mut self,
        ctx: &egui::Context,
        initial_progress: nestcraft_core::nest3d::Nest3dProgress,
        status: &str,
        work: impl FnOnce(
                nestcraft_core::model::BuildJob,
                HashSet<InstanceId>,
                Arc<AtomicBool>,
                Arc<AtomicBool>,
                mpsc::Sender<Nest3dMsg>,
                egui::Context,
                std::time::Instant,
            ) -> Nest3dMsg
            + Send
            + 'static,
    ) {
        self.drag_state = None;
        self.rotate_drag = None;
        self.drag_zone = None;
        self.moving_target = None;
        self.clear_align_face_mode();

        let pre_nest_snapshot = self.snapshot();
        let job = self.job.clone();
        let sel = self.selected_set.clone();
        let cancel = Arc::new(AtomicBool::new(false));
        let stop_and_apply = Arc::new(AtomicBool::new(false));
        let (tx, rx) = mpsc::channel();

        let cancel_bg = Arc::clone(&cancel);
        let stop_bg = Arc::clone(&stop_and_apply);
        let ctx_bg = ctx.clone();
        let started_at = std::time::Instant::now();
        std::thread::spawn(move || {
            let msg = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                work(job, sel, cancel_bg, stop_bg, tx.clone(), ctx_bg.clone(), started_at)
            })) {
                Ok(msg) => msg,
                Err(payload) => {
                    let detail = if let Some(s) = payload.downcast_ref::<&str>() {
                        *s
                    } else if let Some(s) = payload.downcast_ref::<String>() {
                        s.as_str()
                    } else {
                        "unknown panic"
                    };
                    Nest3dMsg::Failed(format!("worker panic: {detail}"))
                }
            };
            let _ = tx.send(msg);
            ctx_bg.request_repaint();
        });

        self.nest3d_task = Some(ActiveNest3dTask {
            cancel,
            stop_and_apply,
            pre_nest_snapshot,
            started_at,
            latest: initial_progress,
            rx,
        });
        self.status = status.to_owned();
    }

    pub(crate) fn start_nest3d(&mut self, ctx: &egui::Context) {
        if self.is_nest3d_running() || self.calc_task.is_some() || self.job.instances.is_empty() {
            return;
        }
        self.nest3d_dialog_open = false;
        let cfg = self.nest3d_config.clone();
        let initial_progress = nestcraft_core::nest3d::Nest3dProgress {
            phase: nestcraft_core::nest3d::Nest3dPhase::Preprocessing,
            label: "Preparing 3D voxel masks...".to_owned(),
            done: 0,
            total: 1,
            best_max_z_mm: self.job.max_z_mm(),
            best_density_pct: self.job.packing_density_pct(),
            best_placed: 0,
            best_overflow: self.job.instances.len(),
            generation: 0,
            elapsed_ms: 0,
            live_transforms: None,
            catalog_snapshot: None,
            latest_instance_profile: None,
        };
        self.nest3d_profile = Some(nestcraft_core::nest3d::Nest3dProfile::default());
        self.spawn_nest3d_task(
            ctx,
            initial_progress,
            "3D Nesting running (camera orbit/zoom active; Esc to cancel)...",
            move |mut job, sel, cancel_bg, stop_bg, tx, ctx_bg, _| {
                let cb = |prog: nestcraft_core::nest3d::Nest3dProgress| {
                    let _ = tx.send(Nest3dMsg::Progress(prog));
                    ctx_bg.request_repaint();
                };
                match nestcraft_core::nest3d::nest_3d_with_callbacks(
                    &mut job,
                    &cfg,
                    Some(&sel),
                    Some(cancel_bg.as_ref()),
                    Some(stop_bg.as_ref()),
                    Some(&cb),
                ) {
                    Ok(_) if cancel_bg.load(Ordering::Relaxed) => Nest3dMsg::Cancelled,
                    Ok(result) => Nest3dMsg::Finished { job: Box::new(job), result },
                    Err(_) if cancel_bg.load(Ordering::Relaxed) => Nest3dMsg::Cancelled,
                    Err(e) => Nest3dMsg::Failed(e.to_string()),
                }
            },
        );
        self.sync_nest3d_ceiling_overlay();
    }

    pub(crate) fn start_gravity_settle(&mut self, ctx: &egui::Context) {
        if self.is_nest3d_running() || self.calc_task.is_some() || self.job.instances.is_empty() {
            return;
        }
        self.gravity_settle_dialog_open = false;
        let cfg = self.gravity_settle_config.clone();
        let total_vol: f64 = self
            .job
            .instances
            .iter()
            .filter(|i| self.job.is_instance_visible(i))
            .filter_map(|i| self.job.part(i.part_id).map(|p| p.mesh.volume_mm3))
            .sum();
        let [w, d, _] = self.job.machine.size_mm();
        let bed_area = f64::from(w) * f64::from(d);
        let initial_placed = self.job.instances.iter().filter(|i| self.job.is_instance_visible(i)).count();

        let initial_progress = nestcraft_core::nest3d::Nest3dProgress {
            phase: nestcraft_core::nest3d::Nest3dPhase::Compacting,
            label: "Building physics collision shapes (V-HACD)...".to_owned(),
            done: 0,
            total: cfg.max_steps.max(1) as usize,
            best_max_z_mm: self.job.max_z_mm(),
            best_density_pct: self.job.packing_density_pct(),
            best_placed: initial_placed,
            best_overflow: 0,
            generation: 0,
            elapsed_ms: 0,
            live_transforms: None,
            catalog_snapshot: None,
            latest_instance_profile: None,
        };
        self.spawn_nest3d_task(
            ctx,
            initial_progress,
            "Gravity Settle running (camera orbit/zoom active; Esc to cancel)...",
            move |mut job, sel, cancel_bg, stop_bg, tx, ctx_bg, started_bg| {
                let cb = |sp: nestcraft_core::compact::GravitySettleProgress| {
                    let density = if bed_area > 1e-4 && sp.max_z_mm > 1e-4 {
                        (total_vol / (bed_area * f64::from(sp.max_z_mm))) * 100.0
                    } else {
                        0.0
                    };
                    let prog = nestcraft_core::nest3d::Nest3dProgress {
                        phase: nestcraft_core::nest3d::Nest3dPhase::Compacting,
                        label: format!(
                            "Gravity Settle step {}/{} ({}/{} sleeping, -Z {:.1} mm)",
                            sp.step, sp.total_steps, sp.sleeping_count, sp.dynamic_count, sp.z_reduction_mm
                        ),
                        done: sp.step as usize,
                        total: sp.total_steps.max(1) as usize,
                        best_max_z_mm: sp.max_z_mm,
                        best_density_pct: density,
                        best_placed: initial_placed,
                        best_overflow: 0,
                        generation: 0,
                        elapsed_ms: started_bg.elapsed().as_millis() as u64,
                        live_transforms: sp.preview_transforms,
                        catalog_snapshot: None,
                        latest_instance_profile: None,
                    };
                    let _ = tx.send(Nest3dMsg::Progress(prog));
                    ctx_bg.request_repaint();
                };
                match nestcraft_core::compact::gravity_settle_with_callbacks(
                    &mut job,
                    &cfg,
                    Some(&sel),
                    None,
                    Some(cancel_bg.as_ref()),
                    Some(stop_bg.as_ref()),
                    Some(&cb),
                ) {
                    Ok(_) if cancel_bg.load(Ordering::Relaxed) => Nest3dMsg::Cancelled,
                    Ok(result) => Nest3dMsg::SettleFinished { job: Box::new(job), result },
                    Err(_) if cancel_bg.load(Ordering::Relaxed) => Nest3dMsg::Cancelled,
                    Err(e) => Nest3dMsg::Failed(e.to_string()),
                }
            },
        );
    }

    /// Deselect selected instances that have been nested (placed inside the build envelope,
    /// or all specified instances when `require_in_bounds` is `false` for in-place 2D nesting).
    /// Unplaced or overflowed instances stay selected so they remain visually distinct.
    pub(crate) fn deselect_nested_instances(
        &mut self,
        ids: impl IntoIterator<Item = InstanceId>,
        require_in_bounds: bool,
    ) {
        if self.selected_set.is_empty() {
            return;
        }
        let mut changed = false;
        for id in ids {
            if self.selected_set.contains(&id)
                && (!require_in_bounds || self.job.is_instance_in_bounds(id))
                && self.selected_set.remove(&id)
            {
                changed = true;
            }
        }
        if changed {
            if self.selected.is_some_and(|s| !self.selected_set.contains(&s)) {
                self.selected = self.selected_set.iter().copied().next();
            }
            if self.selection_anchor.is_some_and(|a| !self.selected_set.contains(&a)) {
                self.selection_anchor = self.selected;
            }
        }
    }

    pub(crate) fn poll_nest3d_task(&mut self, ctx: &egui::Context) {
        let Some(mut task) = self.nest3d_task.take() else {
            return;
        };
        let mut finished: Option<Nest3dMsg> = None;
        let mut latest_live: Option<Vec<(InstanceId, nestcraft_core::model::Transform3x4)>> = None;
        loop {
            match task.rx.try_recv() {
                Ok(Nest3dMsg::Progress(mut prog)) => {
                    if let Some(live) = prog.live_transforms.take() {
                        latest_live = Some(live);
                    }
                    if let Some(cat) = prog.catalog_snapshot.take() {
                        let buf = self
                            .nest3d_profile
                            .get_or_insert_with(nestcraft_core::nest3d::Nest3dProfile::default);
                        buf.catalog_parts = cat;
                        buf.phases.catalog_wall_ms = prog.elapsed_ms as f64;
                    }
                    if let Some(inst_prof) = prog.latest_instance_profile.take() {
                        let buf = self
                            .nest3d_profile
                            .get_or_insert_with(nestcraft_core::nest3d::Nest3dProfile::default);
                        buf.instances.push(inst_prof);
                        buf.phases.placement_wall_ms =
                            (prog.elapsed_ms as f64 - buf.phases.catalog_wall_ms).max(0.0);
                    }
                    if let Some(buf) = self.nest3d_profile.as_mut() {
                        buf.phases.total_wall_ms = prog.elapsed_ms as f64;
                    }
                    task.latest = prog;
                }
                Ok(msg) => {
                    finished = Some(msg);
                    break;
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    finished = Some(Nest3dMsg::Failed(
                        "3D Nest worker stopped unexpectedly".to_owned(),
                    ));
                    break;
                }
            }
        }
        if finished.is_none()
            && let Some(live) = latest_live
        {
            let mut updated_ids: Vec<InstanceId> = Vec::with_capacity(live.len());
            let by_id: HashMap<InstanceId, nestcraft_core::model::Transform3x4> =
                live.into_iter().collect();
            for inst in &mut self.job.instances {
                if let Some(&tf) = by_id.get(&inst.id) {
                    inst.transform = tf;
                    updated_ids.push(inst.id);
                }
            }
            if matches!(task.latest.phase, nestcraft_core::nest3d::Nest3dPhase::Constructive) {
                self.deselect_nested_instances(updated_ids, true);
            }
            self.scene_dirty = true;
        }

        if let Some(msg) = finished {
            match msg {
                Nest3dMsg::Finished { job, result } => {
                    self.push_undo_snapshot(task.pre_nest_snapshot);
                    self.job = *job;
                    let nested_candidates: Vec<InstanceId> = self
                        .job
                        .instances
                        .iter()
                        .filter(|i| !i.locked && self.job.is_instance_visible(i))
                        .map(|i| i.id)
                        .collect();
                    self.deselect_nested_instances(nested_candidates, true);
                    self.euler_edit.clear();
                    self.mark_dirty();
                    let stopped_note = if result.stopped_early { " (stopped early)" } else { "" };
                    self.status = format!(
                        "3D Nest{stopped_note}: {} placed, {} overflow | Max Z {:.1} mm | Density {:.2}% ({})",
                        result.placed_count,
                        result.overflow_count,
                        result.max_z_mm,
                        result.packing_density_pct,
                        format_elapsed_ms(result.elapsed_ms),
                    );
                    if let Some(ref prof) = result.profile {
                        self.nest3d_profile = Some(prof.clone());
                    }
                    self.nest3d_last_result = Some(result);
                }
                Nest3dMsg::SettleFinished { job, result } => {
                    self.push_undo_snapshot(task.pre_nest_snapshot);
                    self.job = *job;
                    self.euler_edit.clear();
                    self.mark_dirty();
                    let stopped_note = if result.stopped_early { " (stopped early)" } else { "" };
                    let rb_note = if result.rolled_back_count > 0 {
                        format!(", {} rolled back", result.rolled_back_count)
                    } else {
                        String::new()
                    };
                    self.status = format!(
                        "Gravity Settle{stopped_note}: {} moved{rb_note} | Max Z {:.1} -> {:.1} mm (-{:.1} mm, {} steps, {})",
                        result.moved_count,
                        result.max_z_before_mm,
                        result.max_z_after_mm,
                        result.z_reduction_mm,
                        result.steps_run,
                        format_elapsed_ms(result.elapsed_ms),
                    );
                    self.gravity_settle_last_result = Some(result);
                }
                Nest3dMsg::Cancelled => {
                    self.restore_snapshot(task.pre_nest_snapshot);
                    self.status = "3D Nesting cancelled — bed restored".to_owned();
                }
                Nest3dMsg::Failed(err) => {
                    self.restore_snapshot(task.pre_nest_snapshot);
                    self.status = format!("3D Nest error: {err}");
                }
                Nest3dMsg::Progress(_) => {}
            }
            self.sync_nest3d_ceiling_overlay();
        } else {
            ctx.request_repaint_after(std::time::Duration::from_millis(50));
            self.nest3d_task = Some(task);
        }
    }

    pub(crate) fn start_nest2d(&mut self) {
        let mut job = self.job.clone();
        let cfg = self.nest2d_config.clone();
        let sel = self.selected_set.clone();
        self.spawn_calc_task("2D Auto-Nest", true, move |c, t| {
            match nestcraft_core::nest2d::nest_2d_with_progress(
                &mut job,
                &cfg,
                Some(&sel),
                Some(&|done, tot| {
                    c.store(done, Ordering::Relaxed);
                    t.store(tot.max(1), Ordering::Relaxed);
                }),
            ) {
                Ok(result) => CalcOutcome::Nest2d {
                    job: Box::new(job),
                    result,
                },
                Err(e) => CalcOutcome::Nest2dFailed(e.to_string()),
            }
        });
    }

    pub(crate) fn start_thermal_map(&mut self) {
        let show_progress = self.thermal_report.is_none();
        let job = self.job.clone();
        self.spawn_calc_task("Thermal Map", show_progress, move |c, t| {
            let rep = nestcraft_core::thermal::ThermalMapReport::compute_with_progress(
                &job,
                Some(&|done, tot| {
                    c.store(done, Ordering::Relaxed);
                    t.store(tot.max(1), Ordering::Relaxed);
                }),
            );
            CalcOutcome::Thermal(rep)
        });
    }

    pub(crate) fn start_slice_distribution(&mut self) {
        let show_progress = self.slice_dist.cache.is_none();
        self.slice_dist.dirty = false;
        let job = self.job.clone();
        let step = self.slice_dist.step_mm;
        self.spawn_calc_task("Slice Distribution", show_progress, move |c, t| {
            let dist = nestcraft_core::slice::SliceDistribution::compute_with_progress(
                &job,
                step,
                Some(&|done, tot| {
                    c.store(done, Ordering::Relaxed);
                    t.store(tot.max(1), Ordering::Relaxed);
                }),
            );
            CalcOutcome::Slice(dist)
        });
    }

    pub(crate) fn poll_calc_task(&mut self, ctx: &egui::Context) {
        let Some(task) = &self.calc_task else {
            return;
        };
        ctx.request_repaint_after(std::time::Duration::from_millis(50));
        match task.rx.try_recv() {
            Ok(outcome) => {
                self.calc_task = None;
                match outcome {
                    CalcOutcome::Collision { report, cache } => {
                        if self.collision_check_active {
                            self.collision_cache = *cache;
                            self.apply_collision_report(&report, true);
                            if self.collision_cache.diff(&self.job, COLLISION_VOXEL_PITCH_MM)
                                != nestcraft_core::collision::CollisionDiff::NoChange
                            {
                                self.start_collision_check(false);
                            }
                        }
                    }
                    CalcOutcome::Interlock(res) => {
                        if self.interlock_check_active {
                            match res {
                                Ok(rep) => self.apply_interlock_report(&rep, true),
                                Err(e) => self.status = format!("Interlock Check error: {e}"),
                            }
                        }
                    }
                    CalcOutcome::Nest2d { job, result } => {
                        self.push_undo();
                        self.job = *job;
                        let nested_candidates: Vec<InstanceId> = self
                            .job
                            .instances
                            .iter()
                            .filter(|i| !i.locked && self.job.is_instance_visible(i))
                            .map(|i| i.id)
                            .collect();
                        let require_in_bounds =
                            self.nest2d_config.target == nestcraft_core::nest2d::Nest2dTarget::ToPlatform;
                        self.deselect_nested_instances(nested_candidates, require_in_bounds);
                        self.euler_edit.clear();
                        self.mark_dirty();
                        self.status = format!(
                            "2D Nest: {} placed, {} overflow ({:.1}% fill, {})",
                            result.placed_count,
                            result.overflow_count,
                            result.used_area_pct,
                            format_elapsed_ms(result.elapsed_ms),
                        );
                        self.nest2d_last_result = Some(result);
                    }
                    CalcOutcome::Nest2dFailed(e) => {
                        self.status = format!("2D Nest error: {e}");
                    }
                    CalcOutcome::Thermal(rep) => {
                        let mut colors = HashMap::with_capacity(rep.parts.len());
                        for p in &rep.parts {
                            colors.insert(p.instance_id, nestcraft_core::thermal::thermal_rgba(p.peak_density_pct));
                        }
                        self.scene_cache.thermal_colors = Some(colors);
                        self.scene_cache.thermal_cloud = self
                            .thermal_cloud_visible
                            .then(|| Arc::new(rep.cloud.clone()));
                        self.thermal_report = Some(rep);
                        self.scene_dirty = true;
                        self.status = "Thermal Map updated (volumetric 3D cloud + 20×20×20 mm density)".to_owned();
                    }
                    CalcOutcome::SlaAnalysis(rep) => {
                        if self.active_studio == nestcraft_core::studio::ProcessStudio::Sla {
                            let s = rep.summary;
                            self.sla_analysis.report = Some(rep);
                            self.sla_analysis.dirty = false;
                            self.sla_analysis.dirty_since = None;
                            self.rebuild_analysis_overlay();
                            if self.report_dialog_open {
                                self.regenerate_report_preview();
                            }
                            self.status = format!(
                                "SLA Analysis: {} cavity(ies), {} inside overhang part(s), shadow {:.1} cm² (~{:.1} cm³ support)",
                                s.total_cavities,
                                s.inside_overhang_part_count,
                                s.total_shadow_area_cm2,
                                s.total_support_volume_cm3,
                            );
                        }
                    }
                    CalcOutcome::Slice(dist) => {
                        self.slice_dist.cache = Some(dist);
                        self.slice_dist.dirty = false;
                        self.status = "Slice Distribution updated".to_owned();
                    }
                    CalcOutcome::CleaningSheetReady {
                        html,
                        save_path,
                        item_count,
                        total_parts,
                    } => {
                        let path = save_path
                            .unwrap_or_else(|| std::env::temp_dir().join("nestcraft_cleaning_sheet.html"));
                        match std::fs::write(&path, html)
                            .and_then(|()| crate::ui_modals::open_file_in_default_app(&path))
                        {
                            Ok(()) => {
                                self.status = format!(
                                    "Opened cleaning sheet ({item_count} rows / {total_parts} parts): {}",
                                    path.display()
                                );
                            }
                            Err(e) => {
                                self.status = format!("Failed to open cleaning sheet: {e}");
                            }
                        }
                    }
                    CalcOutcome::BooleanReady {
                        mesh,
                        report,
                        repaired,
                        op,
                        target_id,
                        source_ids,
                        keep_originals,
                    } => {
                        let tri_count = mesh.indices.len();
                        let vol_cm3 = mesh.volume_mm3 / 1000.0;
                        self.push_undo();
                        match self.job.apply_boolean_result(
                            &source_ids,
                            target_id,
                            op.suffix(),
                            mesh,
                            keep_originals,
                        ) {
                            Ok(new_id) => {
                                if !keep_originals {
                                    self.cleanup_replaced_sources(&source_ids);
                                }
                                self.boolean_ui.open = false;
                                self.boolean_ui.last_error = None;
                                self.sync_boolean_role_colors();
                                self.select_instance(Some(new_id));
                                self.mark_dirty();
                                let quality =
                                    manifold_quality_label(report.is_watertight_manifold(), repaired);
                                self.status = format!(
                                    "Boolean {} complete: #{} ({tri_count} tris, {vol_cm3:.2} cm³, {quality})",
                                    op.display_name(),
                                    new_id.0
                                );
                            }
                            Err(e) => {
                                self.undo_stack.pop();
                                let msg = format!("Boolean {} failed: {e}", op.display_name());
                                self.boolean_ui.last_error = Some(msg.clone());
                                self.status = msg;
                            }
                        }
                    }
                    CalcOutcome::BooleanFailed(err) => {
                        self.boolean_ui.last_error = Some(err.clone());
                        self.status = format!("Boolean failed: {err}");
                    }
                    CalcOutcome::ShellReady {
                        mesh,
                        target_id,
                        keep_original,
                    } => {
                        let tri_count = mesh.indices.len();
                        let vol_cm3 = mesh.volume_mm3 / 1000.0;
                        self.push_undo();
                        match self.job.apply_boolean_result(
                            &[target_id],
                            target_id,
                            "Shell",
                            mesh,
                            keep_original,
                        ) {
                            Ok(new_id) => {
                                if !keep_original {
                                    self.euler_edit.remove(&target_id);
                                    self.purge_unused_part_caches();
                                }
                                self.shell_ui.open = false;
                                self.shell_ui.last_error = None;
                                self.select_instance(Some(new_id));
                                self.mark_dirty();
                                self.status = format!(
                                    "Shell complete: #{} ({tri_count} tris, {vol_cm3:.2} cm³)",
                                    new_id.0
                                );
                            }
                            Err(e) => {
                                self.undo_stack.pop();
                                let msg = format!("Shell failed: {e}");
                                self.shell_ui.last_error = Some(msg.clone());
                                self.status = msg;
                            }
                        }
                    }
                    CalcOutcome::ShellFailed(err) => {
                        self.shell_ui.last_error = Some(err.clone());
                        self.status = format!("Shell failed: {err}");
                    }
                    CalcOutcome::ZCompReady {
                        results,
                        keep_originals,
                    } => {
                        let count = results.len();
                        let total_tris: usize =
                            results.iter().map(|(_, r)| r.report.compensated_triangles).sum();
                        let total_clamped: usize =
                            results.iter().map(|(_, r)| r.report.clamped_vertices).sum();
                        let max_shift: f32 = results
                            .iter()
                            .map(|(_, r)| r.report.max_shift_mm)
                            .fold(0.0_f32, f32::max);

                        self.push_undo();
                        let mut created_ids = Vec::with_capacity(count);
                        let mut failed: Option<String> = None;
                        for (source_id, res) in results {
                            match self.job.apply_boolean_result(
                                &[source_id],
                                source_id,
                                "Z-Comp",
                                res.mesh,
                                keep_originals,
                            ) {
                                Ok(new_id) => {
                                    if !keep_originals {
                                        self.euler_edit.remove(&source_id);
                                    }
                                    created_ids.push(new_id);
                                }
                                Err(e) => {
                                    failed = Some(format!("Z-Compensation failed: {e}"));
                                    break;
                                }
                            }
                        }

                        if let Some(msg) = failed {
                            if let Some(snap) = self.undo_stack.pop() {
                                self.restore_snapshot(snap);
                            }
                            self.z_comp_ui.last_error = Some(msg.clone());
                            self.status = msg;
                        } else {
                            if !keep_originals {
                                self.purge_unused_part_caches();
                            }
                            self.z_comp_ui.open = false;
                            self.z_comp_ui.last_error = None;
                            self.select_instances(&created_ids);
                            self.mark_dirty();
                            let clamp_note = if total_clamped > 0 {
                                format!(" ({total_clamped} thin-wall vertices protected)")
                            } else {
                                String::new()
                            };
                            self.status = format!(
                                "Z-Compensation applied to {count} part(s): {total_tris} down-facing tris, max shift {max_shift:.2} mm{clamp_note}"
                            );
                        }
                    }
                    CalcOutcome::ZCompFailed(err) => {
                        self.z_comp_ui.last_error = Some(err.clone());
                        self.status = format!("Z-Compensation failed: {err}");
                    }
                    CalcOutcome::ReduceMeshReady {
                        results,
                        source_ids,
                        keep_originals,
                    } => {
                        self.apply_reduce_mesh_results(results, &source_ids, keep_originals);
                    }
                    CalcOutcome::ReduceMeshFailed(err) => {
                        self.reduce_mesh_ui.last_error = Some(err.clone());
                        self.status = format!("Mesh reduction failed: {err}");
                    }
                    CalcOutcome::SplitReady {
                        results,
                        keep_originals,
                    } => {
                        let total_pins: usize = results.iter().map(|r| r.placed_pins).sum();
                        let first_joint_summary =
                            results.iter().find_map(|r| r.joint_summary.clone());
                        let all_watertight = results.iter().all(|r| r.watertight_all);
                        let repaired_any = results.iter().any(|r| r.repaired_any);
                        let first_pin_note = results.iter().find_map(|r| r.pin_note.clone());
                        let source_ids: Vec<InstanceId> = results.iter().map(|r| r.source_id).collect();
                        let entries: Vec<_> = results
                            .into_iter()
                            .map(|r| (r.source_id, r.positive, r.negative))
                            .collect();

                        self.push_undo();
                        match self.job.apply_split_results(entries, keep_originals) {
                            Ok(created_ids) if !created_ids.is_empty() => {
                                if !keep_originals {
                                    self.cleanup_replaced_sources(&source_ids);
                                }
                                self.close_split_dialog();
                                self.select_instances(&created_ids);
                                let quality = manifold_quality_label(all_watertight, repaired_any);
                                let pin_str = if let Some(summary) = first_joint_summary {
                                    format!(", {summary}")
                                } else if total_pins > 0 {
                                    format!(", {total_pins} alignment pin(s)")
                                } else if let Some(note) = first_pin_note {
                                    format!(" ({note})")
                                } else {
                                    String::new()
                                };
                                self.status = format!(
                                    "Split complete: {} part(s) created ({quality}{pin_str})",
                                    created_ids.len()
                                );
                            }
                            Ok(_) => {
                                self.undo_stack.pop();
                                let msg = "Split produced no output parts (check Keep mode and plane position).".to_owned();
                                self.split_ui.last_error = Some(msg.clone());
                                self.status = msg;
                            }
                            Err(e) => {
                                self.undo_stack.pop();
                                let msg = format!("Split failed: {e}");
                                self.split_ui.last_error = Some(msg.clone());
                                self.status = msg;
                            }
                        }
                    }
                    CalcOutcome::SplitFailed(err) => {
                        self.split_ui.last_error = Some(err.clone());
                        self.status = format!("Split failed: {err}");
                    }
                }
                if self.thermal_map_open && self.thermal_dirty && self.calc_task.is_none() {
                    self.thermal_dirty = false;
                    self.start_thermal_map();
                } else if self.interlock_check_active && self.interlock_dirty && self.calc_task.is_none() {
                    self.interlock_dirty = false;
                    self.start_interlock_check(false);
                }
            }
            Err(TryRecvError::Empty) => {}
            Err(TryRecvError::Disconnected) => {
                self.calc_task = None;
                if self.thermal_map_open && self.thermal_dirty {
                    self.thermal_dirty = false;
                    self.start_thermal_map();
                } else if self.interlock_check_active && self.interlock_dirty {
                    self.interlock_dirty = false;
                    self.start_interlock_check(false);
                }
            }
        }
    }

    pub(crate) fn update_live_drag_collision(&mut self) {
        if !self.collision_check_active {
            return;
        }
        let mut active = HashSet::new();
        if let Some(ds) = &self.drag_state {
            for (id, _) in &ds.instances {
                active.insert(*id);
            }
        }
        if let Some(rd) = &self.rotate_drag {
            for (id, _) in &rd.instances {
                active.insert(*id);
            }
        }
        if active.len() != 1 {
            // Defer multi-part or empty live collision checks until drag release (`mark_dirty`).
            return;
        }
        if self.collision_cache.is_initialized()
            && !matches!(
                self.collision_cache.diff(&self.job, COLLISION_VOXEL_PITCH_MM),
                nestcraft_core::collision::CollisionDiff::FullRebuild
            )
        {
            let rep = self.collision_cache.sync(&self.job, COLLISION_VOXEL_PITCH_MM);
            self.apply_collision_report(&rep, false);
        }
    }

    pub(crate) fn toggle_thermal_map(&mut self) {
        self.thermal_map_open = !self.thermal_map_open;
        if self.thermal_map_open {
            self.start_thermal_map();
        } else {
            self.scene_cache.thermal_colors = None;
            self.scene_cache.thermal_cloud = None;
            self.thermal_report = None;
            self.status = "Thermal Map disabled".to_owned();
            self.scene_dirty = true;
        }
    }

    pub(crate) fn refresh_stair_highlight(&mut self) {
        let filter = self.stair.selected_only.then_some(&self.selected_set);
        let rep = nestcraft_core::stair::analyze_stair_stepping(&self.job, self.stair.config, filter);
        self.status = if rep.total_stair_tris == 0 {
            format!(
                "Stair Highlight: No shallow faces ({:.1}°–{:.0}°)",
                rep.config.min_angle_deg, rep.config.max_angle_deg
            )
        } else {
            format!(
                "Stair Highlight: {:.1}% area ({} part(s), max step {:.2} mm)",
                rep.stair_area_pct, rep.affected_part_count, rep.max_step_width_mm
            )
        };
        self.stair.report = Some(rep);
        self.rebuild_analysis_overlay();
    }

    pub(crate) fn active_machine_z_warning_threshold(&self) -> Option<f32> {
        self.machine_presets
            .get(self.active_machine_slot)
            .and_then(|p| p.z_warning_threshold_mm)
    }

    pub(crate) fn sync_z_warning_cache(&mut self) {
        self.scene_cache.z_warning_threshold_mm = if self.show_z_warning_zone {
            self.active_machine_z_warning_threshold()
        } else {
            None
        };
    }

    pub(crate) fn toggle_z_warning_zone(&mut self) {
        self.show_z_warning_zone = !self.show_z_warning_zone;
        self.sync_z_warning_cache();
        self.mark_dirty();
        self.status = if self.show_z_warning_zone {
            "Z-height risk zone overlay enabled".to_owned()
        } else {
            "Z-height risk zone overlay hidden".to_owned()
        };
    }

    pub(crate) fn toggle_stair_highlight(&mut self) {
        self.stair.open = !self.stair.open;
        if self.stair.open {
            self.refresh_stair_highlight();
        } else {
            self.stair.report = None;
            self.rebuild_analysis_overlay();
            self.status = "Stair Highlight disabled".to_owned();
        }
    }

    pub(crate) fn start_sla_analysis(&mut self, show_progress: bool) {
        if self.active_studio != nestcraft_core::studio::ProcessStudio::Sla {
            return;
        }
        if self.job.instances.is_empty() {
            self.sla_analysis.report = None;
            self.sla_analysis.dirty = false;
            self.sla_analysis.dirty_since = None;
            self.rebuild_analysis_overlay();
            return;
        }
        if self.calc_task.is_some() {
            self.sla_analysis.dirty = true;
            return;
        }
        self.sla_analysis.dirty = false;
        self.sla_analysis.dirty_since = None;
        let job = self.job.clone();
        let cfg = self.sla_analysis.config.sanitized();
        self.spawn_calc_task("Analyzing SLA Printability", show_progress, move |_c, _t| {
            let rep = nestcraft_core::sla_analysis::analyze_sla_job(&job, cfg);
            CalcOutcome::SlaAnalysis(rep)
        });
    }

    pub(crate) fn poll_sla_auto_analysis(&mut self, ctx: &egui::Context) {
        if self.active_studio != nestcraft_core::studio::ProcessStudio::Sla
            || !self.sla_analysis.dirty
            || self.job.instances.is_empty()
            || self.calc_task.is_some()
            || self.load_task.is_some()
            || self.drag_state.is_some()
            || self.rotate_drag.is_some()
        {
            return;
        }
        const DEBOUNCE: std::time::Duration = std::time::Duration::from_millis(220);
        if let Some(since) = self.sla_analysis.dirty_since {
            let elapsed = since.elapsed();
            if elapsed < DEBOUNCE {
                ctx.request_repaint_after(DEBOUNCE.saturating_sub(elapsed));
                return;
            }
        }
        self.start_sla_analysis(false);
    }

    pub(crate) fn import_no_build_zone_stl(&mut self, path: &Path) {
        if !slot_supports_no_build_zone_for_studio(self.active_studio, self.active_machine_slot) {
            self.status = "Selected machine does not use a No-Build Zone".to_owned();
            return;
        }
        let bytes = match std::fs::read(path) {
            Ok(b) => b,
            Err(e) => {
                self.status = format!("Failed to read {}: {e}", path.display());
                return;
            }
        };
        let mesh = match stl::parse_stl(&bytes) {
            Ok(m) => Arc::new(m),
            Err(e) => {
                self.status = format!("No-Build Zone STL error: {e}");
                return;
            }
        };
        let name = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("No-Build Zone")
            .to_owned();
        let zone = NoBuildZone::new(name.clone(), mesh);
        if let Some(dir) = no_build_zone_dir_for_studio_slot(self.active_studio, self.active_machine_slot) {
            if let Err(e) = std::fs::create_dir_all(&dir) {
                self.status = format!("Failed to create {}: {e}", dir.display());
                return;
            }
            if let Err(e) = std::fs::write(dir.join("zone.stl"), &bytes) {
                self.status = format!("Failed to save {}: {e}", dir.display());
                return;
            }
            if let Err(e) = save_no_build_zone_config_to_dir(&dir, &zone) {
                self.status = e;
                return;
            }
        }
        self.job.no_build_zone = Some(zone);
        self.mark_dirty();
        self.status = format!("Saved No-Build Zone '{name}'");
    }

    pub(crate) fn persist_no_build_zone(&mut self) {
        if let (Some(dir), Some(zone)) = (
            no_build_zone_dir_for_studio_slot(self.active_studio, self.active_machine_slot),
            &self.job.no_build_zone,
        ) && let Err(e) = save_no_build_zone_config_to_dir(&dir, zone)
        {
            self.status = e;
        }
    }

    pub(crate) fn quick_save_target(&self) -> Option<PathBuf> {
        let path = self.current_bed_path.as_ref()?;
        let saved = self.last_saved_config.as_ref()?;
        let today = today_yyyymmdd();
        if let Some(stem_day) = yyyymmdd_from_filename(path)
            && stem_day != today
        {
            return None;
        }
        let file_day = std::fs::metadata(path)
            .and_then(|m| m.modified())
            .ok()
            .map(yyyymmdd_from_system_time);
        if saved == &SavedBedConfig::from_job(&self.job) && file_day.is_none_or(|d| d == today) {
            Some(path.clone())
        } else {
            None
        }
    }

    pub(crate) fn trigger_save_bed(&mut self, ctx: &egui::Context) {
        if self.save_task.is_some() {
            return;
        }
        if let Some(path) = self.quick_save_target() {
            self.start_save_bed(path, ctx);
            return;
        }
        let mut dialog = rfd::FileDialog::new()
            .add_filter("NestCraft Bed", &["nestc"])
            .set_file_name(self.default_save_filename("nestc"));
        if let Some(parent) = self.current_bed_path.as_deref().and_then(Path::parent) {
            dialog = dialog.set_directory(parent);
        }
        if let Some(path) = dialog.save_file() {
            self.start_save_bed(path, ctx);
        }
    }

    pub(crate) fn start_save_bed(&mut self, path: PathBuf, ctx: &egui::Context) {
        if self.save_task.is_some() {
            return;
        }
        let file_name = path
            .file_name()
            .and_then(|s| s.to_str())
            .filter(|s| !s.is_empty())
            .unwrap_or("bed.nestc")
            .to_owned();
        let path_display = path.display().to_string();
        let job = self.job.clone();
        let saved_config = SavedBedConfig::from_job(&job);
        let progress_permille = Arc::new(AtomicUsize::new(0));
        let stage = Arc::new(Mutex::new("Preparing parts...".to_owned()));
        let (tx, rx) = mpsc::channel();

        let p_bg = Arc::clone(&progress_permille);
        let s_bg = Arc::clone(&stage);
        let ctx_bg = ctx.clone();
        let fname_bg = file_name.clone();
        std::thread::spawn(move || {
            let res = nestc::write_nestc_with_progress(
                &job,
                Some(&|done, total, label| {
                    let permille = ((done.saturating_mul(950)) / total.max(1)).min(950);
                    p_bg.store(permille, Ordering::Relaxed);
                    if let Ok(mut guard) = s_bg.lock() {
                        *guard = label.to_owned();
                    }
                    ctx_bg.request_repaint();
                }),
            );
            let outcome = match res {
                Ok(bytes) => {
                    if let Ok(mut guard) = s_bg.lock() {
                        *guard = "Writing file...".to_owned();
                    }
                    p_bg.store(960, Ordering::Relaxed);
                    ctx_bg.request_repaint();
                    match write_bytes_atomic(&path, &bytes) {
                        Ok(()) => {
                            p_bg.store(1000, Ordering::Relaxed);
                            SaveOutcome::Saved {
                                path,
                                path_display,
                                file_name: fname_bg,
                                saved_config,
                            }
                        }
                        Err(e) => SaveOutcome::Failed(format!("Save bed failed: {e}")),
                    }
                }
                Err(e) => SaveOutcome::Failed(format!("Save bed error: {e}")),
            };
            let _ = tx.send(outcome);
            ctx_bg.request_repaint();
        });

        self.save_hint = None;
        self.status = format!("Saving {file_name}...");
        self.save_task = Some(ActiveSaveTask {
            file_name,
            progress_permille,
            stage,
            rx,
        });
    }

    pub(crate) fn poll_save_task(&mut self, ctx: &egui::Context) {
        if let Some((_, _, at)) = &self.save_hint
            && at.elapsed() >= std::time::Duration::from_millis(2500)
        {
            self.save_hint = None;
        }
        let Some(task) = &self.save_task else {
            return;
        };
        ctx.request_repaint_after(std::time::Duration::from_millis(50));
        match task.rx.try_recv() {
            Ok(SaveOutcome::Saved {
                path,
                path_display,
                file_name,
                saved_config,
            }) => {
                self.save_task = None;
                self.record_recent_job(&path);
                self.current_bed_path = Some(path);
                self.last_saved_config = Some(saved_config);
                self.saved_revision = self.edit_revision;
                self.status = format!("Saved bed to {path_display}");
                self.save_hint = Some((format!("Saved {file_name}"), false, std::time::Instant::now()));
            }
            Ok(SaveOutcome::Failed(msg)) => {
                self.save_task = None;
                self.status = msg.clone();
                self.save_hint = Some((msg, true, std::time::Instant::now()));
            }
            Err(TryRecvError::Empty) => {}
            Err(TryRecvError::Disconnected) => {
                self.save_task = None;
            }
        }
    }

    pub(crate) fn default_save_filename(&self, ext: &str) -> String {
        format_job_save_filename(
            &today_yyyymmdd(),
            self.job.machine.name(),
            &self.job.material_id,
            ext,
        )
    }

    pub(crate) fn record_recent_job(&mut self, path: &Path) {
        self.recent_jobs.retain(|p| p != path);
        self.recent_jobs.insert(0, path.to_path_buf());
        self.recent_jobs.truncate(MAX_RECENT_JOBS);
        if let Some(dir) = nestcraft_data_dir() {
            let _ = save_recent_jobs_to_dir(&dir, &self.recent_jobs);
        }
    }

    pub(crate) fn apply_loaded_bed(&mut self, job: BuildJob, path_display: &str, source_path: Option<PathBuf>) {
        if job.studio != self.active_studio {
            self.switch_studio(job.studio);
        }
        self.job = job;
        self.job.studio = self.active_studio;
        self.sync_active_machine_slot_from_job();
        match source_path {
            Some(path) => {
                self.record_recent_job(&path);
                self.last_saved_config = Some(SavedBedConfig::from_job(&self.job));
                self.current_bed_path = Some(path);
            }
            None => {
                self.current_bed_path = None;
                self.last_saved_config = None;
            }
        }
        self.select_instances(&[]);
        self.euler_edit.clear();
        self.scene_cache = viewport::SceneCache::default();
        self.sync_z_warning_cache();
        self.drag_state = None;
        self.drag_zone = None;
        self.moving_target = None;
        self.clear_align_face_mode();
        self.undo_stack.clear();
        self.redo_stack.clear();
        self.edit_revision = 0;
        self.saved_revision = 0;
        self.manifold_cache.clear();
        self.post_import_check_task = None;
        self.part_thumbs.clear();
        self.detail_thumbs.clear();
        self.expanded_parts.clear();
        self.collision_cache.clear();
        self.collision_report = None;
        self.interlock_report = None;
        self.interlock_dirty = false;
        self.slice_dist.cache = None;
        self.slice_dist.dirty = false;
        self.scene_cache.thermal_colors = None;
        self.scene_cache.thermal_cloud = None;
        self.thermal_report = None;
        self.stair.report = None;
        self.sla_analysis.report = None;
        self.sla_analysis.badges_dismissed = false;
        self.camera = self.default_camera_for_job();
        self.mark_dirty();
        if self.report_dialog_open {
            self.regenerate_report_preview();
        }
        self.status = format!("Opened bed {path_display}");
    }

    pub(crate) fn start_import_files(&mut self, paths: Vec<PathBuf>, ctx: &egui::Context) {
        if paths.is_empty() {
            return;
        }
        let total = paths.len();
        let avail = std::thread::available_parallelism().map_or(4, |n| n.get());
        let workers = avail.min(total).clamp(1, 16);
        let inner_parallelism = (avail / workers).max(1);
        let progress = Arc::new(ParallelBatchProgress::new(
            total,
            workers,
            format!("Preparing import ({total} file(s))..."),
        ));
        let (tx, rx) = mpsc::channel();
        let ctx_bg = ctx.clone();
        self.load_task = Some(ActiveLoadTask {
            rx,
            progress: Arc::clone(&progress),
            completed: 0,
            total,
            imported_files: 0,
            imported_items: 0,
            below_zero_instances: Vec::new(),
            imported_for_check: Vec::new(),
            pushed_undo: false,
            errors: Vec::new(),
        });

        let paths = Arc::new(paths);
        let next_idx = Arc::new(AtomicUsize::new(0));

        for worker_id in 0..workers {
            let paths = Arc::clone(&paths);
            let next_idx = Arc::clone(&next_idx);
            let progress = Arc::clone(&progress);
            let tx = tx.clone();
            let ctx_bg = ctx_bg.clone();
            std::thread::spawn(move || loop {
                let item_idx = next_idx.fetch_add(1, Ordering::Relaxed);
                let Some(path) = paths.get(item_idx) else {
                    break;
                };
                let file_name = path
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or("file")
                    .to_owned();
                let outcome = load_single_file_outcome_with_progress(
                    path,
                    inner_parallelism,
                    &|file_frac, stage| {
                        progress.set_item_progress(worker_id, item_idx, file_frac, || stage);
                    },
                );
                progress.finish_item(worker_id, item_idx, format!("Finished {file_name}"));
                let _ = tx.send(outcome);
                ctx_bg.request_repaint();
            });
        }
    }

    /// Right-most X of the staging anchor (at least the right edge of the build bed)
    /// when the bed already has parts, or `None` when empty so the first import lands
    /// at its original coordinates.
    fn staging_max_x(&self) -> Option<f32> {
        let existing_max_x = self
            .job
            .instances
            .iter()
            .filter_map(|inst| {
                let proto = self.job.part(inst.part_id)?;
                Some(inst.mesh_world_bounds(&proto.mesh)[1][0])
            })
            .reduce(f32::max)?;
        let bed_max_x = self.job.bed_xy_bounds().1[0];
        Some(existing_max_x.max(bed_max_x))
    }

    /// Shift a freshly imported instance in X so it sits clear of all existing parts.
    fn place_in_staging(&mut self, iid: InstanceId, max_x: f32) {
        const STAGING_GAP_MM: f32 = 20.0;
        let Some(inst) = self.job.instances.iter_mut().find(|i| i.id == iid) else {
            return;
        };
        let Some(proto) = self.job.parts.iter().find(|p| p.id == inst.part_id) else {
            return;
        };
        let min_x = inst.mesh_world_bounds(&proto.mesh)[0][0];
        let mut t = inst.translation();
        t[0] += max_x + STAGING_GAP_MM - min_x;
        inst.set_translation(t);
    }

    pub(crate) fn poll_load_task(&mut self, ctx: &egui::Context) {
        let Some(mut task) = self.load_task.take() else {
            return;
        };
        let mut disconnected = false;
        let mut opened_bed = false;
        let mut last_imported_id = None;
        let mut any_imported = false;
        loop {
            match task.rx.try_recv() {
                Ok(outcome) => {
                    task.completed = task.completed.saturating_add(1).min(task.total);
                    match outcome {
                        BackgroundLoadOutcome::Imported { name, kind } => {
                            if !task.pushed_undo {
                                self.push_undo();
                                task.pushed_undo = true;
                            }
                            task.imported_files += 1;
                            let staging_max_x = self.staging_max_x();
                            let mut register_item = |part_name: String,
                                                     mesh: Arc<TriMesh>,
                                                     shared_tris,
                                                     tf,
                                                     staging_x: Option<f32>| {
                                let mesh_for_check = Arc::clone(&mesh);
                                let (pid, created) = self.job.add_or_reuse_part(part_name.clone(), mesh);
                                if created || !self.scene_cache.parts.contains_key(&pid) {
                                    self.scene_cache.parts.insert(pid, shared_tris);
                                }
                                let part_color = viewport::next_import_color(&self.job, pid);
                                if let Ok(iid) = self.job.add_instance(pid, tf) {
                                    self.job.set_instance_color(iid, Some(part_color));
                                    if let Some(max_x) = staging_x {
                                        self.place_in_staging(iid, max_x);
                                    }
                                    if let Some(min_z) = self.job.instance_min_z(iid)
                                        && min_z < -1e-4
                                    {
                                        task.below_zero_instances.push((iid, min_z));
                                    }
                                    task.imported_for_check.push((
                                        iid,
                                        pid,
                                        part_name,
                                        mesh_for_check,
                                        tf,
                                    ));
                                    last_imported_id = Some(iid);
                                    task.imported_items += 1;
                                    any_imported = true;
                                }
                            };
                            match kind {
                                ImportedKind::Stl(mesh, shared_tris) => {
                                    register_item(name, mesh, shared_tris, IDENTITY_TRANSFORM, staging_max_x);
                                }
                                ImportedKind::ThreeMf(items) => {
                                    let staging_dx = staging_max_x.and_then(|max_x| {
                                        let batch_min_x = items
                                            .iter()
                                            .map(|(item, _)| {
                                                item.mesh.world_bounds(&item.transform)[0][0]
                                            })
                                            .reduce(f32::min)?;
                                        Some(max_x + 20.0 - batch_min_x)
                                    });
                                    for (item, shared_tris) in items {
                                        let mut tf = item.transform;
                                        if let Some(dx) = staging_dx {
                                            tf[0][3] += dx;
                                        }
                                        register_item(item.name, item.mesh, shared_tris, tf, None);
                                    }
                                }
                            }
                        }
                        BackgroundLoadOutcome::OpenedBed {
                            job,
                            path,
                            path_display,
                        } => {
                            self.apply_loaded_bed(*job, &path_display, path);
                            opened_bed = true;
                        }
                        BackgroundLoadOutcome::Failed(err) => {
                            task.errors.push(err);
                        }
                    }
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    disconnected = true;
                    break;
                }
            }
        }
        if let Some(iid) = last_imported_id {
            self.select_instance(Some(iid));
        } else if any_imported {
            self.mark_dirty();
        }

        if disconnected || task.completed >= task.total {
            if !opened_bed {
                if !task.below_zero_instances.is_empty() {
                    self.below_zero_import_dialog.extend(task.below_zero_instances);
                }
                if !task.imported_for_check.is_empty() {
                    self.start_post_import_checks(task.imported_for_check, ctx);
                }
                if task.imported_items > 0 {
                    self.status = if task.errors.is_empty() {
                        format!("Imported {} item(s) from {} file(s)", task.imported_items, task.imported_files)
                    } else {
                        format!(
                            "Imported {} item(s) from {} file(s); {} failed ({})",
                            task.imported_items,
                            task.imported_files,
                            task.errors.len(),
                            task.errors[0]
                        )
                    };
                } else if let Some(first_err) = task.errors.first() {
                    self.status = first_err.clone();
                }
            }
            self.load_task = None;
        } else {
            ctx.request_repaint_after(std::time::Duration::from_millis(50));
            self.load_task = Some(task);
        }
    }

    /// Run manifold analysis and fast thin-wall screening in a non-blocking
    /// background pass after imported parts are already visible in the viewport.
    pub(crate) fn start_post_import_checks(
        &mut self,
        items: Vec<PostImportCheckItem>,
        ctx: &egui::Context,
    ) {
        if items.is_empty() {
            return;
        }
        let already_cached: HashSet<PartId> = self.manifold_cache.keys().copied().collect();
        let thin_threshold_mm = self.active_studio.thin_wall_threshold_mm();
        let (tx, rx) = mpsc::channel();
        let ctx_bg = ctx.clone();
        self.post_import_check_task = Some(ActivePostImportCheckTask { rx });

        std::thread::spawn(move || {
            // 1. Deduplicate manifold analysis per unique uncached PartId.
            let mut seen_manifold: HashSet<PartId> = already_cached;
            let mut unique_for_manifold: Vec<(PartId, Arc<TriMesh>)> = Vec::new();
            for (_, pid, _, mesh, _) in &items {
                if seen_manifold.insert(*pid) {
                    unique_for_manifold.push((*pid, Arc::clone(mesh)));
                }
            }
            for (pid, mesh) in unique_for_manifold {
                let report = manifold::analyze_mesh(&mesh);
                let _ = tx.send(PostImportCheckMsg::Manifold(pid, report));
                ctx_bg.request_repaint();
            }

            // 2. Deduplicate thin-wall screening per (PartId, quantized scale)
            //    so instanced parts only build a BVH and raycast once.
            let mut thin_cache: HashMap<(PartId, i32), Option<f32>> = HashMap::new();
            for (iid, pid, part_name, mesh, tf) in items {
                let sx = (tf[0][0] * tf[0][0] + tf[1][0] * tf[1][0] + tf[2][0] * tf[2][0]).sqrt();
                let sy = (tf[0][1] * tf[0][1] + tf[1][1] * tf[1][1] + tf[2][1] * tf[2][1]).sqrt();
                let sz = (tf[0][2] * tf[0][2] + tf[1][2] * tf[1][2] + tf[2][2] * tf[2][2]).sqrt();
                let scale_key = (((sx + sy + sz) / 3.0) * 1000.0).round() as i32;
                let thin_mm = *thin_cache.entry((pid, scale_key)).or_insert_with(|| {
                    nestcraft_core::measure::detect_thin_walls_below(
                        &mesh,
                        &tf,
                        thin_threshold_mm,
                    )
                });
                if let Some(min_mm) = thin_mm {
                    let _ = tx.send(PostImportCheckMsg::ThinWall(iid, part_name, min_mm));
                    ctx_bg.request_repaint();
                }
            }

            let _ = tx.send(PostImportCheckMsg::Done);
            ctx_bg.request_repaint();
        });
    }

    pub(crate) fn poll_post_import_checks(&mut self, ctx: &egui::Context) {
        if let Some(since) = self.thin_wall_warning_since
            && since.elapsed() >= THIN_WALL_WARNING_TTL
        {
            self.thin_wall_warnings.clear();
            self.thin_wall_warning_since = None;
        }
        let Some(task) = self.post_import_check_task.take() else {
            return;
        };
        let mut finished = false;
        loop {
            match task.rx.try_recv() {
                Ok(PostImportCheckMsg::Manifold(pid, report)) => {
                    if self.job.part(pid).is_some() {
                        self.manifold_cache.entry(pid).or_insert(report);
                    }
                }
                Ok(PostImportCheckMsg::ThinWall(iid, name, min_mm)) => {
                    if self.job.instances.iter().any(|i| i.id == iid)
                        && !self.thin_wall_warnings.iter().any(|(id, _, _)| *id == iid)
                    {
                        self.thin_wall_warnings.push((iid, name, min_mm));
                        self.thin_wall_warning_since = Some(std::time::Instant::now());
                    }
                }
                Ok(PostImportCheckMsg::Done) | Err(TryRecvError::Disconnected) => {
                    finished = true;
                    break;
                }
                Err(TryRecvError::Empty) => break,
            }
        }
        if !finished {
            ctx.request_repaint_after(std::time::Duration::from_millis(50));
            self.post_import_check_task = Some(task);
        }
    }

    /// Exact BVH hard-collision gate for STL job export.
    ///
    /// Returns `Err((message, colliding_ids))` if any exported visible parts on the build bed
    /// collide on exact mesh-to-mesh BVH intersection or containment.
    pub(crate) fn check_export_stl_bed_collisions(
        &self,
    ) -> Result<(), (String, HashSet<InstanceId>)> {
        let subset = self.export_stl.selected_only.then_some(&self.selected_set);
        let pairs = nestcraft_core::collision::detect_exact_bvh_bed_collisions(&self.job, subset);
        if pairs.is_empty() {
            return Ok(());
        }
        let mut colliding_ids = HashSet::with_capacity(pairs.len() * 2);
        let label_for = |id: InstanceId| -> String {
            self.job
                .instances
                .iter()
                .find(|inst| inst.id == id)
                .and_then(|inst| self.job.part(inst.part_id))
                .map_or_else(
                    || format!("#{}", id.0),
                    |proto| format!("{} #{}", proto.name, id.0),
                )
        };
        let mut preview = Vec::with_capacity(pairs.len().min(4));
        for (idx, pair) in pairs.iter().enumerate() {
            colliding_ids.insert(pair.a);
            colliding_ids.insert(pair.b);
            if idx < 4 {
                preview.push(format!("{} <-> {}", label_for(pair.a), label_for(pair.b)));
            }
        }
        let extra = if pairs.len() > 4 {
            format!(" (+{} more)", pairs.len() - 4)
        } else {
            String::new()
        };
        let msg = format!(
            "STL export blocked: {} colliding part pair(s) on bed (exact BVH): {}{}",
            pairs.len(),
            preview.join(", "),
            extra
        );
        Err((msg, colliding_ids))
    }

    /// Safe export filter: selected parts, or visible parts that touch the machine envelope
    /// (staging-area / off-bed parts are never exported implicitly).
    pub(crate) fn export_instance_included(&self, inst: &nestcraft_core::model::PartInstance, selected_only: bool) -> bool {
        if selected_only {
            return self.selected_set.contains(&inst.id);
        }
        if !self.job.is_instance_visible(inst) {
            return false;
        }
        self.job
            .part(inst.part_id)
            .is_some_and(|p| self.job.bounds_overlap_machine(inst.mesh_world_bounds(&p.mesh)))
    }

    #[cfg(test)]
    pub(crate) fn export_individual_stls(&self, dir: &Path) -> Result<usize, String> {
        self.check_export_stl_bed_collisions()
            .map_err(|(msg, _)| msg)?;
        self.export_individual_stls_verified(dir)
    }

    fn unique_export_stl_stem(
        &self,
        proto_name: &str,
        inst_id: u32,
        used_names: &mut HashSet<String>,
    ) -> String {
        let mut stem = format_export_stl_stem(
            &self.export_stl.prefix,
            proto_name,
            inst_id,
            self.export_stl.include_id,
            &self.export_stl.suffix,
        );
        if !used_names.insert(stem.to_ascii_lowercase()) {
            let mut n = 2usize;
            loop {
                let candidate = format!("{stem}_{n}");
                if used_names.insert(candidate.to_ascii_lowercase()) {
                    stem = candidate;
                    break;
                }
                n += 1;
            }
        }
        stem
    }

    #[cfg(test)]
    pub(crate) fn export_individual_stls_verified(&self, dir: &Path) -> Result<usize, String> {
        let instances: Vec<&nestcraft_core::model::PartInstance> = self
            .job
            .instances
            .iter()
            .filter(|inst| {
                self.export_instance_included(inst, self.export_stl.selected_only)
            })
            .collect();
        if instances.is_empty() {
            return Err("No matching parts to export".to_owned());
        }
        std::fs::create_dir_all(dir).map_err(|e| format!("Failed to create {}: {e}", dir.display()))?;
        let mut used_names: HashSet<String> = HashSet::new();
        let mut count = 0usize;
        for inst in instances {
            let Some(proto) = self.job.part(inst.part_id) else {
                continue;
            };
            let stem = self.unique_export_stl_stem(&proto.name, inst.id.0, &mut used_names);
            let tf = self.export_stl.apply_transform.then_some(&inst.transform);
            let bytes = stl::write_binary_stl(&proto.mesh, tf).map_err(|e| format!("STL write error: {e}"))?;
            let out_path = dir.join(format!("{stem}.stl"));
            std::fs::write(&out_path, bytes)
                .map_err(|e| format!("Failed to write {}: {e}", out_path.display()))?;
            count += 1;
        }
        Ok(count)
    }

    /// Launch asynchronous multi-file STL export with two-tier (Global + Per-File) progress reporting.
    pub(crate) fn start_export_individual_stls(
        &mut self,
        dir: PathBuf,
        ctx: &egui::Context,
    ) -> Result<(), String> {
        let mut plan: Vec<(
            Arc<nestcraft_core::model::TriMesh>,
            Option<nestcraft_core::model::Transform3x4>,
            String,
        )> = Vec::new();
        let mut used_names: HashSet<String> = HashSet::new();
        for inst in &self.job.instances {
            if !self.export_instance_included(inst, self.export_stl.selected_only) {
                continue;
            }
            let Some(proto) = self.job.part(inst.part_id) else {
                continue;
            };
            let stem = self.unique_export_stl_stem(&proto.name, inst.id.0, &mut used_names);
            let tf = self.export_stl.apply_transform.then_some(inst.transform);
            plan.push((Arc::clone(&proto.mesh), tf, stem));
        }
        if plan.is_empty() {
            return Err("No matching parts to export".to_owned());
        }
        let total = plan.len();
        if let Err(e) = std::fs::create_dir_all(&dir) {
            return Err(format!("Failed to create {}: {e}", dir.display()));
        }
        let workers = std::thread::available_parallelism()
            .map_or(4, |n| n.get())
            .min(total)
            .clamp(1, 16);
        let progress = Arc::new(ParallelBatchProgress::new(
            total,
            workers,
            format!("Preparing export ({total} file(s))..."),
        ));
        let (tx, rx) = mpsc::channel();
        let ctx_bg = ctx.clone();
        let dir_bg = Arc::new(dir.clone());
        self.export_stl_task = Some(ActiveExportStlTask {
            rx,
            progress: Arc::clone(&progress),
            dir,
        });

        let plan = Arc::new(plan);
        let next_idx = Arc::new(AtomicUsize::new(0));
        let abort = Arc::new(AtomicBool::new(false));
        let remaining_workers = Arc::new(AtomicUsize::new(workers));

        for worker_id in 0..workers {
            let plan = Arc::clone(&plan);
            let next_idx = Arc::clone(&next_idx);
            let abort = Arc::clone(&abort);
            let remaining_workers = Arc::clone(&remaining_workers);
            let progress = Arc::clone(&progress);
            let dir_bg = Arc::clone(&dir_bg);
            let tx = tx.clone();
            let ctx_bg = ctx_bg.clone();
            std::thread::spawn(move || {
                loop {
                    if abort.load(Ordering::Acquire) {
                        break;
                    }
                    let item_idx = next_idx.fetch_add(1, Ordering::Relaxed);
                    let Some((mesh, tf, stem)) = plan.get(item_idx) else {
                        break;
                    };
                    let file_name = format!("{stem}.stl");
                    progress.set_item_progress(worker_id, item_idx, 0.20, || {
                        format!("Encoding {file_name}...")
                    });
                    let bytes = match stl::write_binary_stl(mesh, tf.as_ref()) {
                        Ok(b) => b,
                        Err(e) => {
                            if !abort.swap(true, Ordering::AcqRel) {
                                let _ = tx.send(Err(format!("STL write error ({file_name}): {e}")));
                                ctx_bg.request_repaint();
                            }
                            break;
                        }
                    };
                    if abort.load(Ordering::Acquire) {
                        break;
                    }
                    progress.set_item_progress(worker_id, item_idx, 0.75, || {
                        format!("Writing {file_name}...")
                    });
                    let out_path = dir_bg.join(&file_name);
                    if let Err(e) = std::fs::write(&out_path, bytes) {
                        if !abort.swap(true, Ordering::AcqRel) {
                            let _ = tx.send(Err(format!("Failed to write {}: {e}", out_path.display())));
                            ctx_bg.request_repaint();
                        }
                        break;
                    }
                    progress.finish_item(worker_id, item_idx, format!("Exported {file_name}"));
                    ctx_bg.request_repaint();
                }
                if remaining_workers.fetch_sub(1, Ordering::AcqRel) == 1 && !abort.load(Ordering::Acquire) {
                    let _ = tx.send(Ok(total));
                    ctx_bg.request_repaint();
                }
            });
        }
        Ok(())
    }

    pub(crate) fn poll_export_stl_task(&mut self, ctx: &egui::Context) {
        let Some(task) = self.export_stl_task.take() else {
            return;
        };
        let mut finished: Option<Result<usize, String>> = None;
        let mut disconnected = false;
        loop {
            match task.rx.try_recv() {
                Ok(res) => {
                    finished = Some(res);
                    break;
                }
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => {
                    disconnected = true;
                    break;
                }
            }
        }
        if let Some(res) = finished {
            match res {
                Ok(n) => {
                    let msg = format!("Exported {n} STL file(s) to {}", task.dir.display());
                    self.status = msg.clone();
                    self.save_hint = Some((msg, false, std::time::Instant::now()));
                }
                Err(e) => {
                    self.status = e.clone();
                    self.save_hint = Some((e, true, std::time::Instant::now()));
                }
            }
            ctx.request_repaint();
        } else if !disconnected {
            self.export_stl_task = Some(task);
            ctx.request_repaint_after(std::time::Duration::from_millis(32));
        }
    }

    pub(crate) fn clear_no_build_zone(&mut self) {
        self.job.no_build_zone = None;
        if let Some(dir) = no_build_zone_dir_for_studio_slot(self.active_studio, self.active_machine_slot) {
            let _ = std::fs::remove_file(dir.join("zone.stl"));
            let _ = std::fs::remove_file(dir.join("config.json"));
        }
        self.mark_dirty();
        self.status = "Cleared No-Build Zone".to_owned();
    }

    pub(crate) fn handle_dropped_files(&mut self, ctx: &egui::Context) {
        let dropped = ctx.input_mut(|i| std::mem::take(&mut i.raw.dropped_files));
        if dropped.is_empty() || self.is_nest3d_running() {
            return;
        }
        let paths: Vec<std::path::PathBuf> = dropped
            .into_iter()
            .map(|f| f.path().to_path_buf())
            .filter(|p| !p.as_os_str().is_empty())
            .collect();
        if !paths.is_empty() {
            self.start_import_files(paths, ctx);
        }
    }


    pub(crate) fn export_threemf_file(&mut self, path: &Path) {
        let selected_only = !self.selected_set.is_empty();
        let ids: HashSet<InstanceId> = self
            .job
            .instances
            .iter()
            .filter(|i| self.export_instance_included(i, selected_only))
            .map(|i| i.id)
            .collect();
        if ids.is_empty() {
            self.status = "No selected or on-bed parts to export".to_owned();
            return;
        }
        match threemf::write_threemf_subset(&self.job, Some(&ids)) {
            Ok(bytes) => match std::fs::write(path, bytes) {
                Ok(()) => self.status = format!("Exported {} part(s) ({}) to {}", ids.len(), if selected_only { "selected" } else { "inside machine" }, path.display()),
                Err(e) => self.status = format!("Write error: {e}"),
            },
            Err(e) => self.status = format!("3MF export error: {e}"),
        }
    }

}
