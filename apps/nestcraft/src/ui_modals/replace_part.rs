//! Head-to-head ("in-place") part replacement modal: swap an updated STL/3MF/STEP file OR
//! another part already in the viewport (e.g. after Shell, Labels, Boolean, or Z-Comp) directly
//! into an existing build while preserving placement transforms, locks, colors, groups, and
//! quoting metadata, with background collision, interlock, bounds, and manifold checks.

use std::collections::HashSet;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::mpsc::{self, Receiver};

use nestcraft_core::collision::{self, CollisionPair};
use nestcraft_core::compare::aligned_bed_transform_b;
use nestcraft_core::interlock::{self, InterlockConfig};
use nestcraft_core::manifold::{self, ManifoldReport};
use nestcraft_core::model::{
    BuildJob, IDENTITY_TRANSFORM, InstanceId, PartId, ReplaceAlignment, ReplacePartOptions,
    ReplaceScope, Transform3x4, TriMesh,
};
use solidcraft_ui_kit::container::BackingTooltipExt as _;
use solidcraft_ui_kit::{Button, Segments, StatusTone, button, row, status_line};

use super::{centered_modal_window, modal_action_footer, segmented_enum, toggle_row};
use crate::app::{COLLISION_VOXEL_PITCH_MM, INTERLOCK_VOXEL_PITCH_MM, NestCraftApp};

/// Where the replacement geometry comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum ReplaceSourceMode {
    #[default]
    File,
    BedPart,
}

/// Scope choice inside the Replace Part dialog.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum ReplaceScopeMode {
    #[default]
    AllInstances,
    SelectedOnly,
}

/// Alignment choice inside the Replace Part dialog.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum ReplaceAlignMode {
    #[default]
    OriginToOrigin,
    BBoxCenter,
    /// Map the bed part's world geometry into the anchor instance's local coordinate frame
    /// (exact match for world-baked Shell / Boolean / Z-Comp outputs).
    BedPose,
    FromCompare,
}

/// Results of the background safety & diff check for a pending replacement.
#[derive(Debug, Clone)]
pub(crate) struct ReplacePreflightReport {
    pub(crate) check_gen: u64,
    pub(crate) dims_old: [f32; 3],
    pub(crate) dims_new: [f32; 3],
    pub(crate) vol_old_mm3: f64,
    pub(crate) vol_new_mm3: f64,
    pub(crate) area_old_mm2: f64,
    pub(crate) area_new_mm2: f64,
    pub(crate) tris_old: usize,
    pub(crate) tris_new: usize,
    pub(crate) manifold_new: ManifoldReport,
    pub(crate) manifold_after_repair: Option<ManifoldReport>,
    pub(crate) hard_collisions: Vec<CollisionPair>,
    pub(crate) clearance_violations: Vec<CollisionPair>,
    pub(crate) clearance_mm: f32,
    pub(crate) trapped_ids: Vec<InstanceId>,
    pub(crate) trapped_other_count: usize,
    pub(crate) interlock_error: Option<String>,
    pub(crate) out_of_bounds_ids: Vec<InstanceId>,
    pub(crate) below_floor_ids: Vec<InstanceId>,
    pub(crate) in_nbz_ids: Vec<InstanceId>,
    pub(crate) replaced_count: usize,
}

/// Synthetic prototype ID used exclusively for live bed replacement preview so real
/// `BuildJob` prototypes and `scene_cache.parts` entries are never overwritten.
pub(crate) const REPLACE_PREVIEW_PART_ID: PartId = PartId(u32::MAX - 1);

const PREVIEW_OK_RGB: [u8; 3] = [48, 196, 178];
const PREVIEW_WARN_RGB: [u8; 3] = [240, 172, 48];
const PREVIEW_ERR_RGB: [u8; 3] = [232, 82, 72];

/// UI and background-check state for the Replace Part modal.
pub(crate) struct ReplacePartDialogState {
    pub(crate) open: bool,
    pub(crate) source_mode: ReplaceSourceMode,
    pub(crate) source_part_id: Option<PartId>,
    pub(crate) anchor_instance_id: Option<InstanceId>,
    pub(crate) selected_instance_ids: Vec<InstanceId>,
    pub(crate) scope: ReplaceScopeMode,
    pub(crate) alignment: ReplaceAlignMode,
    pub(crate) compare_rel_tf: Option<Transform3x4>,
    pub(crate) loaded_items: Vec<(String, Arc<TriMesh>)>,
    pub(crate) selected_item_idx: usize,
    pub(crate) source_path: Option<PathBuf>,
    pub(crate) bed_source_instance_id: Option<InstanceId>,
    pub(crate) remove_bed_source: bool,
    pub(crate) rename_to_new: bool,
    pub(crate) auto_repair_if_needed: bool,
    pub(crate) export_after_replace: bool,
    pub(crate) show_bed_preview: bool,
    pub(crate) cached_preview_mesh: Option<Arc<TriMesh>>,
    pub(crate) load_error: Option<String>,
    pub(crate) check_gen: u64,
    pub(crate) check_rx: Option<Receiver<ReplacePreflightReport>>,
    pub(crate) preflight: Option<ReplacePreflightReport>,
    pub(crate) suppress_esc_once: bool,
}

impl Default for ReplacePartDialogState {
    fn default() -> Self {
        Self {
            open: false,
            source_mode: ReplaceSourceMode::File,
            source_part_id: None,
            anchor_instance_id: None,
            selected_instance_ids: Vec::new(),
            scope: ReplaceScopeMode::AllInstances,
            alignment: ReplaceAlignMode::OriginToOrigin,
            compare_rel_tf: None,
            loaded_items: Vec::new(),
            selected_item_idx: 0,
            source_path: None,
            bed_source_instance_id: None,
            remove_bed_source: true,
            rename_to_new: true,
            auto_repair_if_needed: false,
            export_after_replace: false,
            show_bed_preview: true,
            cached_preview_mesh: None,
            load_error: None,
            check_gen: 0,
            check_rx: None,
            preflight: None,
            suppress_esc_once: false,
        }
    }
}

impl ReplacePartDialogState {
    fn effective_alignment(&self) -> ReplaceAlignment {
        match self.alignment {
            ReplaceAlignMode::OriginToOrigin | ReplaceAlignMode::BedPose => {
                ReplaceAlignment::OriginToOrigin
            }
            ReplaceAlignMode::BBoxCenter => ReplaceAlignment::BBoxCenter,
            ReplaceAlignMode::FromCompare => self
                .compare_rel_tf
                .map_or(ReplaceAlignment::OriginToOrigin, ReplaceAlignment::RelativeTransform),
        }
    }

    fn effective_scope(&self) -> ReplaceScope {
        match self.scope {
            ReplaceScopeMode::AllInstances => ReplaceScope::AllInstances,
            ReplaceScopeMode::SelectedOnly if !self.selected_instance_ids.is_empty() => {
                ReplaceScope::Instances(self.selected_instance_ids.clone())
            }
            ReplaceScopeMode::SelectedOnly => ReplaceScope::AllInstances,
        }
    }
}

/// Choose the default alignment when replacing `anchor` with another bed part `src`.
/// World-baked outputs from Shell/Boolean/Z-Comp sit at `IDENTITY_TRANSFORM`, so `BedPose`
/// maps them back into `anchor`'s local frame automatically.
fn default_bed_part_alignment(anchor_tf: &Transform3x4, src_tf: &Transform3x4) -> ReplaceAlignMode {
    let is_identity = |m: &Transform3x4| {
        (0..3).all(|r| {
            (0..4).all(|c| {
                let target = if r == c { 1.0 } else { 0.0 };
                (m[r][c] - target).abs() < 1e-4
            })
        })
    };
    if is_identity(src_tf) && !is_identity(anchor_tf) {
        ReplaceAlignMode::BedPose
    } else {
        ReplaceAlignMode::OriginToOrigin
    }
}

/// Build the replacement `(name, mesh, remove_instance_id)` for either File or Bed Part mode.
fn resolve_replacement_input(
    job: &BuildJob,
    dlg: &ReplacePartDialogState,
) -> Option<(String, Arc<TriMesh>, Option<InstanceId>)> {
    match dlg.source_mode {
        ReplaceSourceMode::File => {
            let (name, mesh) = dlg.loaded_items.get(dlg.selected_item_idx)?.clone();
            Some((name, mesh, None))
        }
        ReplaceSourceMode::BedPart => {
            let src_id = dlg.bed_source_instance_id?;
            let src_inst = job.instance(src_id)?;
            let src_proto = job.part(src_inst.part_id)?;
            let mesh = if dlg.alignment == ReplaceAlignMode::BedPose
                && let Some(anchor_id) = dlg.anchor_instance_id
                && let Some(anchor_inst) = job.instance(anchor_id)
                && let Some(b_in_a) = aligned_bed_transform_b(
                    &IDENTITY_TRANSFORM,
                    &anchor_inst.transform,
                    &src_inst.transform,
                )
            {
                src_proto
                    .mesh
                    .transformed(&b_in_a)
                    .map(Arc::new)
                    .unwrap_or_else(|_| Arc::clone(&src_proto.mesh))
            } else {
                Arc::clone(&src_proto.mesh)
            };
            let remove_id = dlg.remove_bed_source.then_some(src_id);
            Some((src_proto.name.clone(), mesh, remove_id))
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn spawn_preflight_check(
    check_gen: u64,
    job: BuildJob,
    source_part_id: PartId,
    new_mesh: Arc<TriMesh>,
    scope: ReplaceScope,
    alignment: ReplaceAlignment,
    remove_instance_id: Option<InstanceId>,
    auto_repair: bool,
    ctx: egui::Context,
) -> Receiver<ReplacePreflightReport> {
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        let Some(old_mesh) = job.part(source_part_id).map(|p| Arc::clone(&p.mesh)) else {
            return;
        };
        let manifold_new = manifold::analyze_mesh(&new_mesh);
        let (effective_mesh, manifold_after_repair) =
            if auto_repair && !manifold_new.is_watertight_manifold() {
                match manifold::repair_mesh(&new_mesh) {
                    Ok((fixed, summary)) => (Arc::new(fixed), Some(summary.after)),
                    Err(_) => (Arc::clone(&new_mesh), None),
                }
            } else {
                (Arc::clone(&new_mesh), None)
            };

        let dims_old = old_mesh.dimensions();
        let dims_new = effective_mesh.dimensions();
        let vol_old_mm3 = old_mesh.volume_mm3;
        let vol_new_mm3 = effective_mesh.volume_mm3;
        let area_old_mm2 = old_mesh.surface_area_mm2;
        let area_new_mm2 = effective_mesh.surface_area_mm2;
        let tris_old = old_mesh.indices.len();
        let tris_new = effective_mesh.indices.len();

        let mut sim_job = job;
        let clearance_mm = sim_job.clearance_mm.max(0.0);
        let Ok(res) = sim_job.replace_part_geometry(
            source_part_id,
            effective_mesh,
            ReplacePartOptions {
                scope,
                alignment,
                new_name: None,
            },
        ) else {
            return;
        };

        if let Some(rm_id) = remove_instance_id
            && !res.replaced_instance_ids.contains(&rm_id)
        {
            let _ = sim_job.remove_instance(rm_id);
        }

        let affected_set: HashSet<InstanceId> = res.replaced_instance_ids.iter().copied().collect();
        let col_report =
            collision::detect_collisions(&sim_job, Some(&affected_set), COLLISION_VOXEL_PITCH_MM);
        let mut hard_collisions = Vec::new();
        let mut clearance_violations = Vec::new();
        for pair in col_report.pairs {
            if pair.is_hard_intersection {
                hard_collisions.push(pair);
            } else {
                clearance_violations.push(pair);
            }
        }

        let (trapped_ids, trapped_other_count, interlock_error) =
            match interlock::detect_interlocking(
                &sim_job,
                INTERLOCK_VOXEL_PITCH_MM,
                &InterlockConfig::default(),
                None,
                None,
            ) {
                Ok(il) => {
                    let mut affected_trapped: Vec<InstanceId> = il
                        .trapped_ids
                        .iter()
                        .copied()
                        .filter(|id| affected_set.contains(id))
                        .collect();
                    affected_trapped.sort_unstable_by_key(|id| id.0);
                    let other_count = il.trapped_ids.len().saturating_sub(affected_trapped.len());
                    (affected_trapped, other_count, None)
                }
                Err(e) => (Vec::new(), 0, Some(e.to_string())),
            };

        let _ = tx.send(ReplacePreflightReport {
            check_gen,
            dims_old,
            dims_new,
            vol_old_mm3,
            vol_new_mm3,
            area_old_mm2,
            area_new_mm2,
            tris_old,
            tris_new,
            manifold_new,
            manifold_after_repair,
            hard_collisions,
            clearance_violations,
            clearance_mm,
            trapped_ids,
            trapped_other_count,
            interlock_error,
            out_of_bounds_ids: res.out_of_bounds_ids,
            below_floor_ids: res.below_floor_ids,
            in_nbz_ids: res.in_nbz_ids,
            replaced_count: res.replaced_instance_ids.len(),
        });
        ctx.request_repaint();
    });
    rx
}

fn format_id_list(ids: &[InstanceId]) -> String {
    const MAX_SHOW: usize = 6;
    let shown: Vec<String> = ids.iter().take(MAX_SHOW).map(|id| format!("#{}", id.0)).collect();
    if ids.len() > MAX_SHOW {
        format!("{} (+{} more)", shown.join(", "), ids.len() - MAX_SHOW)
    } else {
        shown.join(", ")
    }
}

fn format_pair_list(pairs: &[CollisionPair]) -> String {
    const MAX_SHOW: usize = 5;
    let shown: Vec<String> = pairs
        .iter()
        .take(MAX_SHOW)
        .map(|p| format!("#{}↔#{}", p.a.0, p.b.0))
        .collect();
    if pairs.len() > MAX_SHOW {
        format!("{} (+{} more)", shown.join(", "), pairs.len() - MAX_SHOW)
    } else {
        shown.join(", ")
    }
}

fn pick_replacement_file() -> Option<PathBuf> {
    rfd::FileDialog::new()
        .set_title("Select Replacement Part File")
        .add_filter(
            "3D Mesh / CAD",
            &["stl", "STL", "3mf", "3MF", "step", "STEP", "stp", "STP", "x_t", "X_T", "p_t", "P_T"],
        )
        .pick_file()
}

impl NestCraftApp {
    fn best_bed_source_candidate(
        &self,
        source_part_id: PartId,
    ) -> (Option<InstanceId>, bool) {
        let old_name_lower = self
            .job
            .part(source_part_id)
            .map(|p| p.name.to_ascii_lowercase())
            .unwrap_or_default();

        // If another prototype is also selected, prefer it directly and open in Bed Part mode.
        if let Some(sel_other) = self
            .ordered_selected_ids()
            .into_iter()
            .find(|&id| {
                self.job
                    .instance(id)
                    .is_some_and(|i| i.part_id != source_part_id)
            })
        {
            return (Some(sel_other), true);
        }

        // Otherwise pick a name-matched derived part (e.g. "Bracket (Shell)") if present,
        // or the first other instance on the bed.
        let by_name = self
            .job
            .instances
            .iter()
            .rev()
            .find(|i| {
                i.part_id != source_part_id
                    && !old_name_lower.is_empty()
                    && self
                        .job
                        .part(i.part_id)
                        .is_some_and(|p| p.name.to_ascii_lowercase().starts_with(&old_name_lower))
            })
            .map(|i| i.id);
        let fallback = self
            .job
            .instances
            .iter()
            .find(|i| i.part_id != source_part_id)
            .map(|i| i.id);
        (by_name.or(fallback), false)
    }

    /// Open the Replace Part modal so the operator can choose either a file or another part in the viewport.
    pub(crate) fn open_replace_part_dialog(
        &mut self,
        source_part_id: PartId,
        anchor_instance_id: Option<InstanceId>,
    ) {
        if self.job.part(source_part_id).is_none() {
            return;
        }
        let anchor = anchor_instance_id.or_else(|| {
            self.job
                .instances
                .iter()
                .find(|i| i.part_id == source_part_id)
                .map(|i| i.id)
        });
        let selected_for_part: Vec<InstanceId> = self
            .job
            .instances
            .iter()
            .filter(|i| i.part_id == source_part_id && self.selected_set.contains(&i.id))
            .map(|i| i.id)
            .collect();

        let (bed_candidate, prefer_bed) = self.best_bed_source_candidate(source_part_id);
        let default_align = if prefer_bed
            && let Some(a_id) = anchor
            && let Some(s_id) = bed_candidate
            && let (Some(ai), Some(si)) = (self.job.instance(a_id), self.job.instance(s_id))
        {
            default_bed_part_alignment(&ai.transform, &si.transform)
        } else {
            ReplaceAlignMode::OriginToOrigin
        };

        self.replace_part_dlg = ReplacePartDialogState {
            open: true,
            source_mode: if prefer_bed {
                ReplaceSourceMode::BedPart
            } else {
                ReplaceSourceMode::File
            },
            source_part_id: Some(source_part_id),
            anchor_instance_id: anchor,
            selected_instance_ids: selected_for_part,
            scope: ReplaceScopeMode::AllInstances,
            alignment: default_align,
            bed_source_instance_id: bed_candidate,
            remove_bed_source: true,
            rename_to_new: true,
            show_bed_preview: true,
            ..Default::default()
        };
        self.scene_cache.parts.remove(&REPLACE_PREVIEW_PART_ID);
        self.scene_dirty = true;
    }

    /// Open the Replace Part modal pre-loaded with a mesh (e.g. handed off from Compare Studio).
    pub(crate) fn open_replace_part_with_mesh(
        &mut self,
        ref_instance_id: InstanceId,
        name: String,
        mesh: Arc<TriMesh>,
        alignment: ReplaceAlignment,
    ) {
        let Some(inst) = self.job.instance(ref_instance_id) else {
            return;
        };
        let source_part_id = inst.part_id;
        let selected_for_part: Vec<InstanceId> = self
            .job
            .instances
            .iter()
            .filter(|i| i.part_id == source_part_id && self.selected_set.contains(&i.id))
            .map(|i| i.id)
            .collect();

        let (align_mode, compare_rel_tf) = match alignment {
            ReplaceAlignment::OriginToOrigin => (ReplaceAlignMode::OriginToOrigin, None),
            ReplaceAlignment::BBoxCenter => (ReplaceAlignMode::BBoxCenter, None),
            ReplaceAlignment::RelativeTransform(tf) => (ReplaceAlignMode::FromCompare, Some(tf)),
        };

        self.replace_part_dlg = ReplacePartDialogState {
            open: true,
            source_mode: ReplaceSourceMode::File,
            source_part_id: Some(source_part_id),
            anchor_instance_id: Some(ref_instance_id),
            selected_instance_ids: selected_for_part,
            scope: ReplaceScopeMode::AllInstances,
            alignment: align_mode,
            compare_rel_tf,
            loaded_items: vec![(name, mesh)],
            selected_item_idx: 0,
            rename_to_new: true,
            show_bed_preview: true,
            ..Default::default()
        };
        self.scene_cache.parts.remove(&REPLACE_PREVIEW_PART_ID);
        self.scene_dirty = true;
    }

    /// Build a non-destructive preview `BuildJob` showing the pending replacement on the real bed.
    /// Returns `None` when the modal is closed, preview is off, or no replacement mesh is ready.
    pub(crate) fn build_replace_preview_job(&self) -> Option<BuildJob> {
        if !self.replace_part_dlg.open || !self.replace_part_dlg.show_bed_preview {
            return None;
        }
        let source_part_id = self.replace_part_dlg.source_part_id?;
        let preview_mesh = self.replace_part_dlg.cached_preview_mesh.clone()?;

        let mut sim_job = self.job.clone();
        let res = sim_job
            .replace_part_geometry(
                source_part_id,
                Arc::clone(&preview_mesh),
                ReplacePartOptions {
                    scope: self.replace_part_dlg.effective_scope(),
                    alignment: self.replace_part_dlg.effective_alignment(),
                    new_name: None,
                },
            )
            .ok()?;

        if self.replace_part_dlg.source_mode == ReplaceSourceMode::BedPart
            && self.replace_part_dlg.remove_bed_source
            && let Some(src_id) = self.replace_part_dlg.bed_source_instance_id
            && !res.replaced_instance_ids.contains(&src_id)
        {
            let _ = sim_job.remove_instance(src_id);
        }

        // Move the previewed instances onto a synthetic PartId so real scene_cache.parts entries
        // stay untouched until the operator commits.
        let replaced_set: HashSet<InstanceId> = res.replaced_instance_ids.iter().copied().collect();
        let proto_inst_count = sim_job
            .instances
            .iter()
            .filter(|i| i.part_id == res.part_id)
            .count();
        let replace_proto_in_place =
            !res.forked_prototype && res.replaced_instance_ids.len() == proto_inst_count;
        if let Some(proto) = sim_job.part_mut(res.part_id) {
            if replace_proto_in_place {
                proto.id = REPLACE_PREVIEW_PART_ID;
            } else {
                let mut cloned = proto.clone();
                cloned.id = REPLACE_PREVIEW_PART_ID;
                sim_job.parts.push(cloned);
            }
        }

        let mut err_ids: HashSet<InstanceId> = HashSet::new();
        let mut warn_ids: HashSet<InstanceId> = HashSet::new();
        if let Some(rep) = &self.replace_part_dlg.preflight {
            for p in &rep.hard_collisions {
                err_ids.insert(p.a);
                err_ids.insert(p.b);
            }
            for &id in &rep.trapped_ids {
                err_ids.insert(id);
            }
            for &id in &rep.below_floor_ids {
                err_ids.insert(id);
            }
            for &id in &rep.in_nbz_ids {
                err_ids.insert(id);
            }
            for p in &rep.clearance_violations {
                warn_ids.insert(p.a);
                warn_ids.insert(p.b);
            }
            for &id in &rep.out_of_bounds_ids {
                warn_ids.insert(id);
            }
        }

        for inst in &mut sim_job.instances {
            if replaced_set.contains(&inst.id) {
                inst.part_id = REPLACE_PREVIEW_PART_ID;
                inst.color = Some(if err_ids.contains(&inst.id) {
                    PREVIEW_ERR_RGB
                } else if warn_ids.contains(&inst.id) {
                    PREVIEW_WARN_RGB
                } else {
                    PREVIEW_OK_RGB
                });
            }
        }

        Some(sim_job)
    }

    pub(crate) fn clear_replace_preview(&mut self) {
        self.replace_part_dlg.cached_preview_mesh = None;
        self.scene_cache.parts.remove(&REPLACE_PREVIEW_PART_ID);
        self.scene_dirty = true;
    }

    fn restart_replace_preflight(&mut self, ctx: &egui::Context) {
        let Some(source_part_id) = self.replace_part_dlg.source_part_id else {
            self.clear_replace_preview();
            return;
        };
        let Some((_, new_mesh, remove_id)) =
            resolve_replacement_input(&self.job, &self.replace_part_dlg)
        else {
            self.replace_part_dlg.check_rx = None;
            self.replace_part_dlg.preflight = None;
            self.clear_replace_preview();
            return;
        };
        self.replace_part_dlg.cached_preview_mesh = Some(Arc::clone(&new_mesh));
        self.scene_cache.parts.remove(&REPLACE_PREVIEW_PART_ID);
        self.scene_dirty = true;
        self.replace_part_dlg.check_gen = self.replace_part_dlg.check_gen.wrapping_add(1).max(1);
        let check_gen = self.replace_part_dlg.check_gen;
        let rx = spawn_preflight_check(
            check_gen,
            self.job.clone(),
            source_part_id,
            new_mesh,
            self.replace_part_dlg.effective_scope(),
            self.replace_part_dlg.effective_alignment(),
            remove_id,
            self.replace_part_dlg.auto_repair_if_needed,
            ctx.clone(),
        );
        self.replace_part_dlg.check_rx = Some(rx);
        self.replace_part_dlg.preflight = None;
    }

    fn poll_replace_preflight(&mut self) {
        let Some(rx) = &self.replace_part_dlg.check_rx else {
            return;
        };
        match rx.try_recv() {
            Ok(report) => {
                self.replace_part_dlg.check_rx = None;
                if report.check_gen == self.replace_part_dlg.check_gen {
                    self.replace_part_dlg.preflight = Some(report);
                    if self.replace_part_dlg.show_bed_preview {
                        self.scene_dirty = true;
                    }
                }
            }
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                self.replace_part_dlg.check_rx = None;
            }
            Err(std::sync::mpsc::TryRecvError::Empty) => {}
        }
    }

    pub(crate) fn draw_replace_part_modal(&mut self, ctx: &egui::Context) {
        if !self.replace_part_dlg.open {
            return;
        }
        let Some(source_part_id) = self.replace_part_dlg.source_part_id else {
            self.replace_part_dlg.open = false;
            return;
        };
        let Some(old_name) = self.job.part(source_part_id).map(|p| p.name.clone()) else {
            self.replace_part_dlg.open = false;
            self.replace_part_dlg.source_part_id = None;
            return;
        };

        let bed_candidates: Vec<(InstanceId, String)> = self
            .job
            .instances
            .iter()
            .filter(|i| i.part_id != source_part_id)
            .filter_map(|i| {
                let p = self.job.part(i.part_id)?;
                Some((i.id, format!("#{} {}", i.id.0, p.name)))
            })
            .collect();

        if self.replace_part_dlg.source_mode == ReplaceSourceMode::BedPart
            && self
                .replace_part_dlg
                .bed_source_instance_id
                .is_none_or(|id| !bed_candidates.iter().any(|(cid, _)| *cid == id))
        {
            self.replace_part_dlg.bed_source_instance_id =
                bed_candidates.first().map(|(id, _)| *id);
        }

        let resolved = resolve_replacement_input(&self.job, &self.replace_part_dlg);
        let has_mesh = resolved.is_some();

        self.poll_replace_preflight();
        if has_mesh
            && self.replace_part_dlg.preflight.is_none()
            && self.replace_part_dlg.check_rx.is_none()
        {
            self.restart_replace_preflight(ctx);
        }

        let total_instances = self
            .job
            .instances
            .iter()
            .filter(|i| i.part_id == source_part_id)
            .count();
        let selected_count = self.replace_part_dlg.selected_instance_ids.len();
        let can_pick_selected = selected_count > 0 && selected_count < total_instances;
        let has_compare_align = self.replace_part_dlg.compare_rel_tf.is_some();

        let mut open = self.replace_part_dlg.open;
        let mut do_replace = false;
        let mut do_cancel = false;
        let mut do_change_file = false;
        let mut do_inspect_compare = false;
        let mut needs_recheck = false;

        let new_stem_display = resolved
            .as_ref()
            .map(|(n, _, _)| n.clone())
            .unwrap_or_else(|| "Select a source".to_owned());
        let file_label = self
            .replace_part_dlg
            .source_path
            .as_ref()
            .and_then(|p| p.file_name())
            .and_then(|n| n.to_str())
            .map(str::to_owned)
            .or_else(|| {
                self.replace_part_dlg
                    .loaded_items
                    .get(self.replace_part_dlg.selected_item_idx)
                    .map(|(n, _)| n.clone())
            })
            .unwrap_or_else(|| "No file selected".to_owned());
        let checking = self.replace_part_dlg.check_rx.is_some();

        centered_modal_window(ctx, "Replace Part In Place", &mut open)
            .default_width(440.0)
            .show(ctx, |ui| {
                ui.set_min_width(410.0);

                row(ui, "Current Part", |ui| {
                    ui.label(
                        egui::RichText::new(format!("{old_name} (×{total_instances})")).strong(),
                    );
                });

                let prev_source = self.replace_part_dlg.source_mode;
                row(ui, "Source", |ui| {
                    ui.push_id("replace_part_source_seg", |ui| {
                        segmented_enum(
                            ui,
                            &mut self.replace_part_dlg.source_mode,
                            &[
                                (ReplaceSourceMode::File, "File"),
                                (ReplaceSourceMode::BedPart, "Bed Part"),
                            ],
                            Segments {
                                dense: true,
                                ..Default::default()
                            },
                        )
                    });
                });
                if self.replace_part_dlg.source_mode != prev_source {
                    if self.replace_part_dlg.source_mode == ReplaceSourceMode::BedPart {
                        if let Some(a_id) = self.replace_part_dlg.anchor_instance_id
                            && let Some(s_id) = self.replace_part_dlg.bed_source_instance_id
                            && let (Some(ai), Some(si)) =
                                (self.job.instance(a_id), self.job.instance(s_id))
                        {
                            self.replace_part_dlg.alignment =
                                default_bed_part_alignment(&ai.transform, &si.transform);
                        }
                    } else if self.replace_part_dlg.alignment == ReplaceAlignMode::BedPose {
                        self.replace_part_dlg.alignment = ReplaceAlignMode::OriginToOrigin;
                    }
                    needs_recheck = true;
                }

                match self.replace_part_dlg.source_mode {
                    ReplaceSourceMode::File => {
                        row(ui, "New File", |ui| {
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::Label::new(egui::RichText::new(&file_label)).truncate(),
                                )
                                .backing_on_hover_text(&file_label);
                                let browse_lbl = if self.replace_part_dlg.loaded_items.is_empty() {
                                    "Browse File..."
                                } else {
                                    "Change File..."
                                };
                                if button(ui, browse_lbl, Button::Small).clicked() {
                                    do_change_file = true;
                                }
                            });
                        });

                        if self.replace_part_dlg.loaded_items.len() > 1 {
                            row(ui, "Object", |ui| {
                                let cur = self.replace_part_dlg.selected_item_idx;
                                let selected_lbl = self
                                    .replace_part_dlg
                                    .loaded_items
                                    .get(cur)
                                    .map(|(n, _)| n.as_str())
                                    .unwrap_or("Object");
                                egui::ComboBox::from_id_salt("replace_part_object_combo")
                                    .selected_text(selected_lbl)
                                    .width(220.0)
                                    .show_ui(ui, |ui| {
                                        for (idx, (name, mesh)) in
                                            self.replace_part_dlg.loaded_items.iter().enumerate()
                                        {
                                            let lbl =
                                                format!("{name} ({} tris)", mesh.indices.len());
                                            if ui.selectable_label(cur == idx, lbl).clicked() {
                                                self.replace_part_dlg.selected_item_idx = idx;
                                                needs_recheck = true;
                                            }
                                        }
                                    });
                            });
                        }
                    }
                    ReplaceSourceMode::BedPart => {
                        if bed_candidates.is_empty() {
                            status_line(
                                ui,
                                "No other parts on the bed to replace from.",
                                StatusTone::Dim,
                            );
                        } else {
                            let selected_lbl = self
                                .replace_part_dlg
                                .bed_source_instance_id
                                .and_then(|id| {
                                    bed_candidates
                                        .iter()
                                        .find(|(cid, _)| *cid == id)
                                        .map(|(_, l)| l.clone())
                                })
                                .unwrap_or_else(|| "Select part...".to_owned());
                            row(ui, "Replace With", |ui| {
                                egui::ComboBox::from_id_salt("replace_part_bed_combo")
                                    .selected_text(&selected_lbl)
                                    .width(230.0)
                                    .truncate()
                                    .show_ui(ui, |ui| {
                                        for (cid, lbl) in &bed_candidates {
                                            if ui
                                                .selectable_label(
                                                    self.replace_part_dlg.bed_source_instance_id
                                                        == Some(*cid),
                                                    lbl,
                                                )
                                                .clicked()
                                            {
                                                self.replace_part_dlg.bed_source_instance_id =
                                                    Some(*cid);
                                                if let Some(a_id) =
                                                    self.replace_part_dlg.anchor_instance_id
                                                    && let (Some(ai), Some(si)) = (
                                                        self.job.instance(a_id),
                                                        self.job.instance(*cid),
                                                    )
                                                {
                                                    self.replace_part_dlg.alignment =
                                                        default_bed_part_alignment(
                                                            &ai.transform,
                                                            &si.transform,
                                                        );
                                                }
                                                needs_recheck = true;
                                            }
                                        }
                                    });
                            });
                            if toggle_row(
                                ui,
                                "replace_part_remove_bed_src",
                                "Remove source bed part after replace",
                                &mut self.replace_part_dlg.remove_bed_source,
                            ) {
                                needs_recheck = true;
                            }
                        }
                    }
                }

                if let Some(err) = &self.replace_part_dlg.load_error {
                    status_line(ui, err, StatusTone::Error);
                }

                if total_instances > 1 && can_pick_selected {
                    let all_lbl = format!("All Instances (×{total_instances})");
                    let sel_lbl = format!("Selected Only (×{selected_count})");
                    let prev_scope = self.replace_part_dlg.scope;
                    row(ui, "Scope", |ui| {
                        ui.push_id("replace_part_scope_seg", |ui| {
                            segmented_enum(
                                ui,
                                &mut self.replace_part_dlg.scope,
                                &[
                                    (ReplaceScopeMode::AllInstances, all_lbl.as_str()),
                                    (ReplaceScopeMode::SelectedOnly, sel_lbl.as_str()),
                                ],
                                Segments {
                                    dense: true,
                                    ..Default::default()
                                },
                            )
                        });
                    });
                    if self.replace_part_dlg.scope != prev_scope {
                        needs_recheck = true;
                    }
                }

                let prev_align = self.replace_part_dlg.alignment;
                row(ui, "Alignment", |ui| {
                    ui.push_id("replace_part_align_seg", |ui| {
                        if self.replace_part_dlg.source_mode == ReplaceSourceMode::BedPart {
                            segmented_enum(
                                ui,
                                &mut self.replace_part_dlg.alignment,
                                &[
                                    (ReplaceAlignMode::OriginToOrigin, "Local Origin"),
                                    (ReplaceAlignMode::BBoxCenter, "BBox Center"),
                                    (ReplaceAlignMode::BedPose, "Bed Pose"),
                                ],
                                Segments {
                                    dense: true,
                                    ..Default::default()
                                },
                            )
                        } else if has_compare_align {
                            segmented_enum(
                                ui,
                                &mut self.replace_part_dlg.alignment,
                                &[
                                    (ReplaceAlignMode::OriginToOrigin, "Local Origin"),
                                    (ReplaceAlignMode::BBoxCenter, "BBox Center"),
                                    (ReplaceAlignMode::FromCompare, "Compare"),
                                ],
                                Segments {
                                    dense: true,
                                    ..Default::default()
                                },
                            )
                        } else {
                            segmented_enum(
                                ui,
                                &mut self.replace_part_dlg.alignment,
                                &[
                                    (ReplaceAlignMode::OriginToOrigin, "Local Origin"),
                                    (ReplaceAlignMode::BBoxCenter, "BBox Center"),
                                ],
                                Segments {
                                    dense: true,
                                    ..Default::default()
                                },
                            )
                        }
                    });
                });
                if self.replace_part_dlg.alignment != prev_align {
                    needs_recheck = true;
                }

                if self.replace_part_dlg.alignment == ReplaceAlignMode::BedPose {
                    status_line(
                        ui,
                        "Maps the selected bed part's world geometry into the target part's local frame (ideal for Shell, Boolean & Z-Comp outputs).",
                        StatusTone::Dim,
                    );
                }

                if has_mesh {
                    if toggle_row(
                        ui,
                        "replace_part_preview_bed",
                        "Preview replacement on bed (teal = ok, amber = warning, red = collision)",
                        &mut self.replace_part_dlg.show_bed_preview,
                    ) {
                        self.scene_dirty = true;
                    }
                    let rename_lbl = format!("Use new part name (\"{new_stem_display}\")");
                    toggle_row(
                        ui,
                        "replace_part_rename",
                        &rename_lbl,
                        &mut self.replace_part_dlg.rename_to_new,
                    );
                }

                let new_has_errors = self
                    .replace_part_dlg
                    .preflight
                    .as_ref()
                    .is_some_and(|p| !p.manifold_new.is_watertight_manifold());
                if (new_has_errors || self.replace_part_dlg.auto_repair_if_needed)
                    && toggle_row(
                        ui,
                        "replace_part_auto_repair",
                        "Auto-repair non-manifold mesh on replace",
                        &mut self.replace_part_dlg.auto_repair_if_needed,
                    )
                {
                    needs_recheck = true;
                }

                toggle_row(
                    ui,
                    "replace_part_export_after",
                    "Export replaced STL(s) to folder after replace...",
                    &mut self.replace_part_dlg.export_after_replace,
                );

                ui.add_space(4.0);
                ui.separator();
                ui.add_space(4.0);

                if !has_mesh {
                    status_line(
                        ui,
                        if self.replace_part_dlg.source_mode == ReplaceSourceMode::File {
                            "Choose an STL, 3MF, or STEP file — or switch Source to Bed Part."
                        } else {
                            "Pick a replacement part from the build chamber."
                        },
                        StatusTone::Dim,
                    );
                } else if checking {
                    status_line(
                        ui,
                        "Checking manifold, collisions, and interlocking...",
                        StatusTone::Dim,
                    );
                } else if let Some(rep) = &self.replace_part_dlg.preflight {
                    ui.label(egui::RichText::new("Geometry Diff").strong());
                    let vol_old = rep.vol_old_mm3 / 1000.0;
                    let vol_new = rep.vol_new_mm3 / 1000.0;
                    let vol_delta = vol_new - vol_old;
                    let vol_pct = if vol_old > 1e-6 {
                        format!(" ({:+.1}%)", (vol_delta / vol_old) * 100.0)
                    } else {
                        String::new()
                    };
                    let area_old = rep.area_old_mm2 / 100.0;
                    let area_new = rep.area_new_mm2 / 100.0;

                    egui::Grid::new("replace_part_diff_grid")
                        .num_columns(4)
                        .spacing([10.0, 3.0])
                        .show(ui, |ui| {
                            ui.label(egui::RichText::new("").small());
                            ui.label(egui::RichText::new("Old").small().strong());
                            ui.label(egui::RichText::new("New").small().strong());
                            ui.label(egui::RichText::new("Δ").small().strong());
                            ui.end_row();

                            ui.label(egui::RichText::new("Dims (mm)").small().weak());
                            ui.label(
                                egui::RichText::new(format!(
                                    "{:.1}×{:.1}×{:.1}",
                                    rep.dims_old[0], rep.dims_old[1], rep.dims_old[2]
                                ))
                                .small(),
                            );
                            ui.label(
                                egui::RichText::new(format!(
                                    "{:.1}×{:.1}×{:.1}",
                                    rep.dims_new[0], rep.dims_new[1], rep.dims_new[2]
                                ))
                                .small(),
                            );
                            ui.label(
                                egui::RichText::new(format!(
                                    "{:+.1}, {:+.1}, {:+.1}",
                                    rep.dims_new[0] - rep.dims_old[0],
                                    rep.dims_new[1] - rep.dims_old[1],
                                    rep.dims_new[2] - rep.dims_old[2],
                                ))
                                .small(),
                            );
                            ui.end_row();

                            ui.label(egui::RichText::new("Volume (cm³)").small().weak());
                            ui.label(egui::RichText::new(format!("{vol_old:.2}")).small());
                            ui.label(egui::RichText::new(format!("{vol_new:.2}")).small());
                            ui.label(
                                egui::RichText::new(format!("{vol_delta:+.2}{vol_pct}")).small(),
                            );
                            ui.end_row();

                            ui.label(egui::RichText::new("Area (cm²)").small().weak());
                            ui.label(egui::RichText::new(format!("{area_old:.1}")).small());
                            ui.label(egui::RichText::new(format!("{area_new:.1}")).small());
                            ui.label(
                                egui::RichText::new(format!("{:+.1}", area_new - area_old)).small(),
                            );
                            ui.end_row();

                            ui.label(egui::RichText::new("Triangles").small().weak());
                            ui.label(egui::RichText::new(format!("{}", rep.tris_old)).small());
                            ui.label(egui::RichText::new(format!("{}", rep.tris_new)).small());
                            let dt = rep.tris_new as i64 - rep.tris_old as i64;
                            ui.label(egui::RichText::new(format!("{dt:+}")).small());
                            ui.end_row();
                        });

                    let active_manifold = rep
                        .manifold_after_repair
                        .as_ref()
                        .unwrap_or(&rep.manifold_new);
                    if active_manifold.is_watertight_manifold() {
                        let suffix = if rep.manifold_after_repair.is_some() {
                            " (after auto-repair)"
                        } else {
                            ""
                        };
                        status_line(
                            ui,
                            &format!(
                                "Manifold: Watertight ({} shell(s)){suffix}",
                                active_manifold.shell_count
                            ),
                            StatusTone::Dim,
                        );
                    } else {
                        status_line(
                            ui,
                            &format!(
                                "Manifold: {} open · {} flipped · {} non-manifold edges",
                                active_manifold.boundary_edge_count,
                                active_manifold.flipped_edge_count,
                                active_manifold.non_manifold_edge_count
                            ),
                            StatusTone::Warning,
                        );
                    }

                    ui.add_space(4.0);
                    ui.label(egui::RichText::new("Bed Fit & Safety Check").strong());

                    let has_hard = !rep.hard_collisions.is_empty();
                    let has_clearance = !rep.clearance_violations.is_empty();
                    let has_trapped = !rep.trapped_ids.is_empty();
                    let has_oob = !rep.out_of_bounds_ids.is_empty();
                    let has_floor = !rep.below_floor_ids.is_empty();
                    let has_nbz = !rep.in_nbz_ids.is_empty();
                    let has_any_issue = has_hard
                        || has_clearance
                        || has_trapped
                        || has_oob
                        || has_floor
                        || has_nbz
                        || rep.interlock_error.is_some();

                    if !has_any_issue {
                        let extra = if rep.trapped_other_count > 0 {
                            format!(
                                " ({} unrelated trapped part(s) elsewhere on bed)",
                                rep.trapped_other_count
                            )
                        } else {
                            String::new()
                        };
                        status_line(
                            ui,
                            &format!(
                                "OK: {} instance(s) clear — no collisions or interlocking{extra}.",
                                rep.replaced_count
                            ),
                            StatusTone::Dim,
                        );
                    } else {
                        if has_hard {
                            status_line(
                                ui,
                                &format!(
                                    "Hard collision: {} pair(s) [{}]",
                                    rep.hard_collisions.len(),
                                    format_pair_list(&rep.hard_collisions)
                                ),
                                StatusTone::Error,
                            );
                        }
                        if has_clearance {
                            status_line(
                                ui,
                                &format!(
                                    "Clearance (< {:.1} mm): {} pair(s) [{}]",
                                    rep.clearance_mm,
                                    rep.clearance_violations.len(),
                                    format_pair_list(&rep.clearance_violations)
                                ),
                                StatusTone::Warning,
                            );
                        }
                        if has_trapped {
                            status_line(
                                ui,
                                &format!(
                                    "Interlocking: {} replaced part(s) trapped [{}]",
                                    rep.trapped_ids.len(),
                                    format_id_list(&rep.trapped_ids)
                                ),
                                StatusTone::Error,
                            );
                        }
                        if let Some(err) = &rep.interlock_error {
                            status_line(
                                ui,
                                &format!("Interlock check failed: {err}"),
                                StatusTone::Warning,
                            );
                        }
                        if has_oob {
                            status_line(
                                ui,
                                &format!(
                                    "Out of bounds / wall margin: {}",
                                    format_id_list(&rep.out_of_bounds_ids)
                                ),
                                StatusTone::Warning,
                            );
                        }
                        if has_floor {
                            status_line(
                                ui,
                                &format!(
                                    "Below min Z floor: {}",
                                    format_id_list(&rep.below_floor_ids)
                                ),
                                StatusTone::Error,
                            );
                        }
                        if has_nbz {
                            status_line(
                                ui,
                                &format!(
                                    "Intersects No-Build Zone: {}",
                                    format_id_list(&rep.in_nbz_ids)
                                ),
                                StatusTone::Error,
                            );
                        }
                    }
                }

                ui.add_space(4.0);
                if has_mesh
                    && self.replace_part_dlg.anchor_instance_id.is_some()
                    && button(ui, "Inspect in Compare", Button::Small)
                        .backing_on_hover_text(
                            "Open Compare Meshes Studio with a 3D deviation heatmap",
                        )
                        .clicked()
                {
                    do_inspect_compare = true;
                }

                let primary_lbl = if self.replace_part_dlg.export_after_replace {
                    "Replace & Export..."
                } else {
                    "Replace"
                };
                let (p, c) = modal_action_footer(ui, primary_lbl, has_mesh, "Cancel");
                do_replace = p;
                do_cancel = c;
            });

        let suppress_esc = std::mem::take(&mut self.replace_part_dlg.suppress_esc_once);
        if !suppress_esc && ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            do_cancel = true;
        }

        if do_change_file && let Some(path) = pick_replacement_file() {
            match crate::app::load_external_mesh_items(&path) {
                Ok(items) => {
                    self.replace_part_dlg.loaded_items = items;
                    self.replace_part_dlg.selected_item_idx = 0;
                    self.replace_part_dlg.source_path = Some(path);
                    self.replace_part_dlg.compare_rel_tf = None;
                    if self.replace_part_dlg.alignment == ReplaceAlignMode::FromCompare {
                        self.replace_part_dlg.alignment = ReplaceAlignMode::OriginToOrigin;
                    }
                    self.replace_part_dlg.load_error = None;
                    needs_recheck = true;
                }
                Err(e) => {
                    self.replace_part_dlg.load_error = Some(e.clone());
                    self.status = e;
                }
            }
        }

        if needs_recheck {
            self.restart_replace_preflight(ctx);
        }

        if do_inspect_compare
            && let Some(anchor_id) = self.replace_part_dlg.anchor_instance_id
            && let Some((name, mesh, _)) = resolved.clone()
        {
            let align = self.replace_part_dlg.alignment;
            let source_mode = self.replace_part_dlg.source_mode;
            let bed_src_id = self.replace_part_dlg.bed_source_instance_id;
            self.replace_part_dlg.open = false;
            self.replace_part_dlg.check_rx = None;
            self.scene_cache.parts.remove(&REPLACE_PREVIEW_PART_ID);
            self.select_instance(Some(anchor_id));
            self.open_compare_studio();
            self.compare_ui.return_to_replace_part = true;
            if source_mode == ReplaceSourceMode::BedPart
                && let Some(src_id) = bed_src_id
                && align != ReplaceAlignMode::BedPose
            {
                self.compare_ui.external_b = None;
                self.compare_ui.cmp_instance_id = Some(src_id);
            } else {
                self.compare_ui.external_b = Some((name, mesh));
            }
            self.compare_ui.alignment = match align {
                ReplaceAlignMode::BBoxCenter => {
                    nestcraft_core::compare::CompareAlignmentMode::BBoxCenter
                }
                ReplaceAlignMode::OriginToOrigin
                | ReplaceAlignMode::BedPose
                | ReplaceAlignMode::FromCompare => {
                    nestcraft_core::compare::CompareAlignmentMode::OriginToOrigin
                }
            };
            self.recompute_compare_report();
            self.refresh_compare_highlight();
            self.frame_compare_studio();
            return;
        }

        if do_replace {
            let Some((new_name_stem, raw_mesh, remove_id)) = resolved else {
                return;
            };
            let export_after = self.replace_part_dlg.export_after_replace;
            let final_mesh = if self.replace_part_dlg.auto_repair_if_needed {
                let rep = manifold::analyze_mesh(&raw_mesh);
                if !rep.is_watertight_manifold() {
                    manifold::repair_mesh(&raw_mesh)
                        .map(|(fixed, _)| Arc::new(fixed))
                        .unwrap_or(raw_mesh)
                } else {
                    raw_mesh
                }
            } else {
                raw_mesh
            };

            let opts = ReplacePartOptions {
                scope: self.replace_part_dlg.effective_scope(),
                alignment: self.replace_part_dlg.effective_alignment(),
                new_name: self.replace_part_dlg.rename_to_new.then_some(new_name_stem),
            };
            match self.apply_replace_part(source_part_id, final_mesh, opts, remove_id) {
                Ok(res) => {
                    self.replace_part_dlg.open = false;
                    self.replace_part_dlg.check_rx = None;
                    self.clear_replace_preview();
                    if export_after {
                        let replaced_ids = res.replaced_instance_ids;
                        self.select_instances(&replaced_ids);
                        let prev_selected_only = self.export_stl.selected_only;
                        self.export_stl.selected_only = true;
                        if let Some(dir) = rfd::FileDialog::new()
                            .set_title("Export Replaced STL(s)")
                            .pick_folder()
                            && let Err(e) = self.start_export_individual_stls(dir, ctx)
                        {
                            self.status = format!("Replaced, but export failed: {e}");
                        }
                        self.export_stl.selected_only = prev_selected_only;
                    }
                }
                Err(e) => {
                    self.replace_part_dlg.load_error = Some(e.clone());
                    self.status = format!("Replace failed: {e}");
                }
            }
        } else if do_cancel || !open {
            self.replace_part_dlg.open = false;
            self.replace_part_dlg.check_rx = None;
            self.clear_replace_preview();
        }
    }
}
