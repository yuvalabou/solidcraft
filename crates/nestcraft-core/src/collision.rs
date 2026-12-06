//! Fast exact 3D mesh-to-mesh collision detection & overlap voxel extraction.

use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use rayon::prelude::*;

use crate::model::{
    Aabb, BuildJob, GroupId, InstanceId, PartId, Transform3x4, TriMesh, aabbs_overlap,
    point_tri_dist_sq, transform_point, tri_aabb,
};
use crate::voxel::MeshBvh;

const MAX_VOXELS: usize = 1500;
const MAX_QUADS: usize = 3000;
const MAX_PAIR_QUADS: usize = 1500;
const MAX_SEGMENTS: usize = 2000;
const MAX_PAIR_SEGMENTS: usize = 500;

/// A colliding or clearance-violating pair of placed instances.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CollisionPair {
    pub a: InstanceId,
    pub b: InstanceId,
    pub is_hard_intersection: bool,
}

/// One exposed outer boundary face of an overlap or clearance-violation volume.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CollisionQuad {
    pub verts: [[f32; 3]; 4],
    pub normal: [f32; 3],
    pub is_hard: bool,
}

/// Exact closest surface points for a clearance violation or grazing contact.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CollisionContact {
    pub point_a: [f32; 3],
    pub point_b: [f32; 3],
    pub is_hard: bool,
}

/// Collision detection summary including exact overlap voxel centers, boundary quads,
/// intersection seam segments, and closest surface contact markers.
#[derive(Debug, Clone, PartialEq)]
pub struct CollisionReport {
    pub clearance_mm: f32,
    pub voxel_pitch_mm: f32,
    pub pairs: Vec<CollisionPair>,
    pub colliding_ids: HashSet<InstanceId>,
    pub overlap_voxels: Vec<[f32; 3]>,
    pub overlap_quads: Vec<CollisionQuad>,
    pub intersection_segments: Vec<([f32; 3], [f32; 3])>,
    pub contacts: Vec<CollisionContact>,
}

/// Classification of scene changes relative to a cached [`CollisionCache`] state.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CollisionDiff {
    NoChange,
    RemovalsOnly {
        removed_ids: HashSet<InstanceId>,
    },
    Incremental {
        dirty_ids: HashSet<InstanceId>,
        removed_ids: HashSet<InstanceId>,
    },
    FullRebuild,
}

#[derive(Debug, Clone)]
struct InstanceSnapshot {
    part_id: PartId,
    mesh: Arc<TriMesh>,
    transform_bits: [[u32; 4]; 3],
}

#[derive(Debug, Clone)]
struct PairCollision {
    is_hard_intersection: bool,
    voxels: Vec<[f32; 3]>,
    quads: Vec<CollisionQuad>,
    segments: Vec<([f32; 3], [f32; 3])>,
    contact: Option<CollisionContact>,
}

fn transform_bits(tf: &Transform3x4) -> [[u32; 4]; 3] {
    let norm = |v: f32| if v == 0.0 { 0.0_f32.to_bits() } else { v.to_bits() };
    [
        [norm(tf[0][0]), norm(tf[0][1]), norm(tf[0][2]), norm(tf[0][3])],
        [norm(tf[1][0]), norm(tf[1][1]), norm(tf[1][2]), norm(tf[1][3])],
        [norm(tf[2][0]), norm(tf[2][1]), norm(tf[2][2]), norm(tf[2][3])],
    ]
}

#[derive(Debug, Clone)]
struct PartAccel {
    mesh: Arc<TriMesh>,
    bvh: Arc<MeshBvh>,
    component_samples: Vec<[f32; 3]>,
}

/// Incremental per-pair collision cache so single-part edits avoid re-testing the whole bed.
#[derive(Debug, Clone, Default)]
pub struct CollisionCache {
    initialized: bool,
    clearance_mm: f32,
    voxel_pitch_mm: f32,
    snapshots: HashMap<InstanceId, InstanceSnapshot>,
    part_accel: HashMap<PartId, PartAccel>,
    pair_results: HashMap<(InstanceId, InstanceId), PairCollision>,
    last_tested_pairs: usize,
}

impl CollisionCache {
    /// Construct an empty, uninitialized collision cache.
    pub fn new() -> Self {
        Self::default()
    }

    /// Clear all cached snapshots and pair results.
    pub fn clear(&mut self) {
        self.initialized = false;
        self.last_tested_pairs = 0;
        self.snapshots.clear();
        self.part_accel.clear();
        self.pair_results.clear();
    }

    /// Return `true` after at least one full or synced pass has populated the cache.
    pub fn is_initialized(&self) -> bool {
        self.initialized
    }

    /// Number of candidate instance pairs tested during the most recent `sync` call.
    pub fn last_tested_pairs(&self) -> usize {
        self.last_tested_pairs
    }

    /// Classify what changed in `job` since the cached collision state.
    pub fn diff(&self, job: &BuildJob, voxel_pitch_mm: f32) -> CollisionDiff {
        let clearance = job.clearance_mm.max(0.0);
        let pitch = voxel_pitch_mm.clamp(1.0, 10.0);
        if !self.initialized
            || (self.clearance_mm - clearance).abs() > 1e-4
            || (self.voxel_pitch_mm - pitch).abs() > 1e-4
        {
            return CollisionDiff::FullRebuild;
        }

        let part_map: HashMap<PartId, &Arc<TriMesh>> = job.parts.iter().map(|p| (p.id, &p.mesh)).collect();
        let hidden_groups: HashSet<GroupId> = job.groups.iter().filter(|g| g.hidden).map(|g| g.id).collect();

        let mut seen = HashSet::with_capacity(job.instances.len());
        let mut dirty_ids = HashSet::new();
        for inst in &job.instances {
            if inst.hidden || inst.group_id.is_some_and(|g| hidden_groups.contains(&g)) {
                continue;
            }
            let Some(&mesh) = part_map.get(&inst.part_id) else {
                continue;
            };
            let wb = inst.mesh_world_bounds(mesh);
            if !job.bounds_overlap_machine(wb) {
                continue;
            }
            seen.insert(inst.id);
            let tf_bits = transform_bits(&inst.transform);
            let changed = match self.snapshots.get(&inst.id) {
                None => true,
                Some(prev) => {
                    prev.part_id != inst.part_id
                        || !Arc::ptr_eq(&prev.mesh, mesh)
                        || prev.transform_bits != tf_bits
                }
            };
            if changed {
                dirty_ids.insert(inst.id);
            }
        }

        let removed_ids: HashSet<InstanceId> = self
            .snapshots
            .keys()
            .copied()
            .filter(|id| !seen.contains(id))
            .collect();

        if dirty_ids.is_empty() && removed_ids.is_empty() {
            CollisionDiff::NoChange
        } else if dirty_ids.is_empty() {
            CollisionDiff::RemovalsOnly { removed_ids }
        } else {
            CollisionDiff::Incremental {
                dirty_ids,
                removed_ids,
            }
        }
    }

    /// Count how many AABB-overlapping pairs involve at least one instance in `dirty_ids`.
    pub fn count_candidate_pairs(&self, job: &BuildJob, dirty_ids: &HashSet<InstanceId>) -> usize {
        if dirty_ids.is_empty() {
            return 0;
        }
        let bounds = build_broadphase_bounds(job, job.clearance_mm.max(0.0));
        let pairs = collect_candidate_pairs(&bounds, Some(dirty_ids), |(id, _)| *id, |(_, wb)| *wb);
        pairs.len()
    }

    /// Assemble a deterministic [`CollisionReport`] from the cached pair results.
    pub fn report(&self) -> CollisionReport {
        assemble_report(self.clearance_mm, self.voxel_pitch_mm, &self.pair_results)
    }

    /// Incrementally synchronize the cache with `job` and return the updated report.
    pub fn sync(&mut self, job: &BuildJob, voxel_pitch_mm: f32) -> CollisionReport {
        self.sync_with_progress(job, voxel_pitch_mm, None)
    }

    /// Incrementally synchronize the cache with `job`, reporting `(done, total)` progress.
    pub fn sync_with_progress(
        &mut self,
        job: &BuildJob,
        voxel_pitch_mm: f32,
        progress: Option<&dyn Fn(usize, usize)>,
    ) -> CollisionReport {
        match self.diff(job, voxel_pitch_mm) {
            CollisionDiff::NoChange => {
                self.last_tested_pairs = 0;
                if let Some(cb) = progress {
                    cb(1, 1);
                }
                self.report()
            }
            CollisionDiff::RemovalsOnly { removed_ids } => {
                for id in &removed_ids {
                    self.snapshots.remove(id);
                }
                self.pair_results
                    .retain(|(a, b), _| !removed_ids.contains(a) && !removed_ids.contains(b));
                self.last_tested_pairs = 0;
                if let Some(cb) = progress {
                    cb(1, 1);
                }
                self.report()
            }
            CollisionDiff::Incremental {
                dirty_ids,
                removed_ids,
            } => {
                for id in &removed_ids {
                    self.snapshots.remove(id);
                }
                self.pair_results.retain(|(a, b), _| {
                    !removed_ids.contains(a)
                        && !removed_ids.contains(b)
                        && !dirty_ids.contains(a)
                        && !dirty_ids.contains(b)
                });
                let entries = build_entries(job, self.clearance_mm, &mut self.part_accel);
                for entry in &entries {
                    if dirty_ids.contains(&entry.id) {
                        self.snapshots.insert(
                            entry.id,
                            InstanceSnapshot {
                                part_id: entry.part_id,
                                mesh: Arc::clone(entry.mesh_arc),
                                transform_bits: transform_bits(&entry.tf),
                            },
                        );
                    }
                }
                self.last_tested_pairs = test_pairs_into(
                    &entries,
                    Some(&dirty_ids),
                    self.clearance_mm,
                    self.voxel_pitch_mm,
                    progress,
                    &mut self.pair_results,
                );
                self.report()
            }
            CollisionDiff::FullRebuild => {
                let clearance = job.clearance_mm.max(0.0);
                let pitch = voxel_pitch_mm.clamp(1.0, 10.0);
                self.snapshots.clear();
                self.pair_results.clear();
                self.initialized = true;
                self.clearance_mm = clearance;
                self.voxel_pitch_mm = pitch;

                let entries = build_entries(job, clearance, &mut self.part_accel);
                for entry in &entries {
                    self.snapshots.insert(
                        entry.id,
                        InstanceSnapshot {
                            part_id: entry.part_id,
                            mesh: Arc::clone(entry.mesh_arc),
                            transform_bits: transform_bits(&entry.tf),
                        },
                    );
                }
                self.last_tested_pairs =
                    test_pairs_into(&entries, None, clearance, pitch, progress, &mut self.pair_results);
                self.report()
            }
        }
    }
}

/// Detect part-to-part collisions / clearance violations and extract 3D overlap voxels.
///
/// When `active_ids` is `Some(moving)`, only pairs involving at least one instance in `moving`
/// are tested (for fast live drag highlighting).
pub fn detect_collisions(
    job: &BuildJob,
    active_ids: Option<&HashSet<InstanceId>>,
    voxel_pitch_mm: f32,
) -> CollisionReport {
    detect_collisions_with_progress(job, active_ids, voxel_pitch_mm, None)
}

/// Detect part-to-part collisions with optional `(done, total)` progress callback.
pub fn detect_collisions_with_progress(
    job: &BuildJob,
    active_ids: Option<&HashSet<InstanceId>>,
    voxel_pitch_mm: f32,
    progress: Option<&dyn Fn(usize, usize)>,
) -> CollisionReport {
    let clearance = job.clearance_mm.max(0.0);
    let pitch = voxel_pitch_mm.clamp(1.0, 10.0);
    let mut part_accel = HashMap::new();
    let entries = build_entries(job, clearance, &mut part_accel);
    let mut pair_results = HashMap::new();
    test_pairs_into(&entries, active_ids, clearance, pitch, progress, &mut pair_results);
    assemble_report(clearance, pitch, &pair_results)
}

/// Fast exact BVH hard-collision & touch check for visible parts on the build bed.
///
/// Returns all colliding or touching `(a, b)` pairs (sorted deterministically with
/// `a.0 <= b.0`) whose triangle meshes intersect or touch (`MeshBvh::violates_clearance`
/// at `0.0 mm`, catching piercing intersections, coplanar face-to-face contact, and
/// grazing edge/vertex contact within `1e-3 mm`) or where one connected component is
/// strictly contained inside the other (exact solid-angle generalized winding number).
///
/// Unlike [`detect_collisions`], this skips clearance-distance queries and overlap
/// voxel/quad extraction, making it suitable as a fast pre-export safety gate.
/// When `subset_ids` is `Some(ids)`, only visible on-bed instances in `ids` are tested
/// against each other.
pub fn detect_exact_bvh_bed_collisions(
    job: &BuildJob,
    subset_ids: Option<&HashSet<InstanceId>>,
) -> Vec<CollisionPair> {
    let mut part_accel = HashMap::new();
    // Pad broadphase AABBs slightly (0.02 mm) so exact face-to-face / grazing touches
    // are never skipped by floating-point boundary rounding.
    let mut entries = build_entries(job, 0.02, &mut part_accel);
    if let Some(allowed) = subset_ids {
        entries.retain(|e| allowed.contains(&e.id));
    }
    let candidate_pairs = collect_candidate_pairs(&entries, None, |e| e.id, |e| e.wb_pad);
    if candidate_pairs.is_empty() {
        return Vec::new();
    }

    let mut pairs: Vec<CollisionPair> = candidate_pairs
        .par_iter()
        .filter_map(|&(i, j)| {
            let (ea, eb) = if entries[i].id.0 <= entries[j].id.0 {
                (&entries[i], &entries[j])
            } else {
                (&entries[j], &entries[i])
            };
            if !aabbs_overlap(ea.wb_pad, eb.wb_pad) {
                return None;
            }
            let touches_or_intersects = MeshBvh::violates_clearance(
                &ea.bvh, ea.mesh, &ea.tf, &eb.bvh, eb.mesh, &eb.tf, 0.0, 0.0,
            );
            let collides = touches_or_intersects
                || any_component_strictly_inside(ea, eb)
                || any_component_strictly_inside(eb, ea);
            collides.then_some(CollisionPair {
                a: ea.id,
                b: eb.id,
                is_hard_intersection: true,
            })
        })
        .collect();

    pairs.sort_unstable_by_key(|p| (p.a.0, p.b.0));
    pairs
}

struct Entry<'a> {
    id: InstanceId,
    part_id: PartId,
    mesh: &'a TriMesh,
    mesh_arc: &'a Arc<TriMesh>,
    bvh: Arc<MeshBvh>,
    component_samples: Vec<[f32; 3]>,
    tf: Transform3x4,
    wb: Aabb,
    wb_pad: Aabb,
}

#[derive(Default)]
struct ScanlineScratch {
    bvh_stack: Vec<u32>,
    tri_indices: Vec<u32>,
    slab_tris: Vec<([[f32; 3]; 3], i8)>,
    segs: Vec<([f32; 2], [f32; 2], i8)>,
    xs: Vec<(f32, i8)>,
}

#[derive(Default)]
struct CollisionScratch {
    scan: ScanlineScratch,
    tris_a: Vec<([[f32; 3]; 3], Aabb)>,
    tris_b: Vec<([[f32; 3]; 3], Aabb)>,
    mask_a: Vec<bool>,
    mask_b: Vec<bool>,
    near_a: Vec<bool>,
    occupied: Vec<bool>,
}

fn find_root(parent: &mut [u32], mut x: u32) -> u32 {
    while parent[x as usize] != x {
        let p = parent[x as usize];
        parent[x as usize] = parent[p as usize];
        x = p;
    }
    x
}

fn build_component_samples(mesh: &TriMesh) -> Vec<[f32; 3]> {
    let n_verts = mesh.positions.len();
    if n_verts == 0 || mesh.indices.is_empty() {
        return Vec::new();
    }
    let mut parent: Vec<u32> = (0..n_verts as u32).collect();
    for &[i0, i1, i2] in &mesh.indices {
        if (i0 as usize) < n_verts && (i1 as usize) < n_verts && (i2 as usize) < n_verts {
            let r0 = find_root(&mut parent, i0);
            let r1 = find_root(&mut parent, i1);
            let r2 = find_root(&mut parent, i2);
            parent[r1 as usize] = r0;
            parent[r2 as usize] = r0;
        }
    }

    let mut comp_tris: HashMap<u32, Vec<usize>> = HashMap::new();
    for (ti, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
        if (i0 as usize) < n_verts && (i1 as usize) < n_verts && (i2 as usize) < n_verts {
            let root = find_root(&mut parent, i0);
            comp_tris.entry(root).or_default().push(ti);
        }
    }

    let mut roots: Vec<u32> = comp_tris.keys().copied().collect();
    roots.sort_unstable();

    let mut samples = Vec::with_capacity(roots.len() * 6);
    for root in roots {
        if let Some(tris) = comp_tris.get(&root) {
            let step = (tris.len() / 6).max(1);
            for &ti in tris.iter().step_by(step).take(6) {
                let tri = mesh.indices[ti];
                let a = mesh.positions[tri[0] as usize];
                let b = mesh.positions[tri[1] as usize];
                let c = mesh.positions[tri[2] as usize];
                samples.push([
                    (a[0] + b[0] + c[0]) / 3.0,
                    (a[1] + b[1] + c[1]) / 3.0,
                    (a[2] + b[2] + c[2]) / 3.0,
                ]);
            }
        }
    }
    samples
}

fn build_broadphase_bounds(job: &BuildJob, clearance: f32) -> Vec<(InstanceId, Aabb)> {
    let part_map: HashMap<PartId, &Arc<TriMesh>> = job.parts.iter().map(|p| (p.id, &p.mesh)).collect();
    let hidden_groups: HashSet<GroupId> = job.groups.iter().filter(|g| g.hidden).map(|g| g.id).collect();
    let pad = clearance * 0.5;

    let mut bounds = Vec::with_capacity(job.instances.len());
    for inst in &job.instances {
        if inst.hidden || inst.group_id.is_some_and(|g| hidden_groups.contains(&g)) {
            continue;
        }
        let Some(&mesh_arc) = part_map.get(&inst.part_id) else {
            continue;
        };
        let wb = inst.mesh_world_bounds(mesh_arc);
        if !job.bounds_overlap_machine(wb) {
            continue;
        }
        let wb_pad = [
            [wb[0][0] - pad, wb[0][1] - pad, wb[0][2] - pad],
            [wb[1][0] + pad, wb[1][1] + pad, wb[1][2] + pad],
        ];
        bounds.push((inst.id, wb_pad));
    }
    bounds.sort_by(|a, b| a.1[0][0].total_cmp(&b.1[0][0]));
    bounds
}

fn build_entries<'a>(
    job: &'a BuildJob,
    clearance: f32,
    part_accel: &mut HashMap<PartId, PartAccel>,
) -> Vec<Entry<'a>> {
    let part_map: HashMap<PartId, &'a Arc<TriMesh>> = job.parts.iter().map(|p| (p.id, &p.mesh)).collect();
    let hidden_groups: HashSet<GroupId> = job.groups.iter().filter(|g| g.hidden).map(|g| g.id).collect();
    let pad = clearance * 0.5;

    let mut entries = Vec::with_capacity(job.instances.len());
    for inst in &job.instances {
        if inst.hidden || inst.group_id.is_some_and(|g| hidden_groups.contains(&g)) {
            continue;
        }
        let Some(&mesh_arc) = part_map.get(&inst.part_id) else {
            continue;
        };
        let wb = inst.mesh_world_bounds(mesh_arc);
        if !job.bounds_overlap_machine(wb) {
            continue;
        }
        let needs_rebuild = match part_accel.get(&inst.part_id) {
            Some(existing) => !Arc::ptr_eq(&existing.mesh, mesh_arc),
            None => true,
        };
        if needs_rebuild {
            part_accel.insert(
                inst.part_id,
                PartAccel {
                    mesh: Arc::clone(mesh_arc),
                    bvh: Arc::new(MeshBvh::build(mesh_arc)),
                    component_samples: build_component_samples(mesh_arc),
                },
            );
        }
        let Some(accel) = part_accel.get(&inst.part_id) else {
            continue;
        };
        let wb_pad = [
            [wb[0][0] - pad, wb[0][1] - pad, wb[0][2] - pad],
            [wb[1][0] + pad, wb[1][1] + pad, wb[1][2] + pad],
        ];
        entries.push(Entry {
            id: inst.id,
            part_id: inst.part_id,
            mesh: mesh_arc.as_ref(),
            mesh_arc,
            bvh: Arc::clone(&accel.bvh),
            component_samples: accel.component_samples.clone(),
            tf: inst.transform,
            wb,
            wb_pad,
        });
    }
    entries.sort_by(|a, b| a.wb_pad[0][0].total_cmp(&b.wb_pad[0][0]));
    entries
}

/// X-axis sweep-and-prune broadphase on `wb_pad`-sorted entries.
fn collect_candidate_pairs<T>(
    sorted: &[T],
    active_ids: Option<&HashSet<InstanceId>>,
    get_id: impl Fn(&T) -> InstanceId,
    get_wb: impl Fn(&T) -> Aabb,
) -> Vec<(usize, usize)> {
    let n = sorted.len();
    let mut pairs = Vec::new();
    if n < 2 {
        return pairs;
    }

    if let Some(moving) = active_ids {
        let is_active: Vec<bool> = sorted.iter().map(|e| moving.contains(&get_id(e))).collect();
        let mut prefix_max_x = Vec::with_capacity(n);
        let mut cur_max = f32::NEG_INFINITY;
        for item in sorted {
            cur_max = cur_max.max(get_wb(item)[1][0]);
            prefix_max_x.push(cur_max);
        }

        for (i, &active) in is_active.iter().enumerate() {
            if !active {
                continue;
            }
            let wb_i = get_wb(&sorted[i]);
            for (j, item_j) in sorted.iter().enumerate().skip(i + 1) {
                let wb_j = get_wb(item_j);
                if wb_j[0][0] > wb_i[1][0] {
                    break;
                }
                if aabbs_overlap(wb_i, wb_j) {
                    pairs.push((i, j));
                }
            }
            for j in (0..i).rev() {
                if prefix_max_x[j] < wb_i[0][0] {
                    break;
                }
                if is_active[j] {
                    continue;
                }
                let wb_j = get_wb(&sorted[j]);
                if aabbs_overlap(wb_i, wb_j) {
                    pairs.push((i, j));
                }
            }
        }
    } else {
        for (i, item_i) in sorted.iter().enumerate() {
            let wb_i = get_wb(item_i);
            for (j, item_j) in sorted.iter().enumerate().skip(i + 1) {
                let wb_j = get_wb(item_j);
                if wb_j[0][0] > wb_i[1][0] {
                    break;
                }
                if aabbs_overlap(wb_i, wb_j) {
                    pairs.push((i, j));
                }
            }
        }
    }

    pairs
}

fn test_pairs_into(
    entries: &[Entry<'_>],
    active_ids: Option<&HashSet<InstanceId>>,
    clearance: f32,
    pitch: f32,
    progress: Option<&dyn Fn(usize, usize)>,
    out_pairs: &mut HashMap<(InstanceId, InstanceId), PairCollision>,
) -> usize {
    let n = entries.len();
    let logical_tested_pairs = if let Some(moving) = active_ids {
        let active_count = entries.iter().filter(|e| moving.contains(&e.id)).count();
        active_count * n.saturating_sub(active_count) + active_count * active_count.saturating_sub(1) / 2
    } else {
        n * n.saturating_sub(1) / 2
    };

    let candidate_pairs = collect_candidate_pairs(entries, active_ids, |e| e.id, |e| e.wb_pad);
    let total_steps = candidate_pairs.len().max(1);
    if let Some(cb) = progress {
        cb(0, total_steps);
    }

    let clearance_sq = clearance * clearance;
    let mut results: Vec<((InstanceId, InstanceId), PairCollision)> = candidate_pairs
        .par_iter()
        .map_init(CollisionScratch::default, |scratch, &(i, j)| {
            let (ea, eb) = if entries[i].id.0 <= entries[j].id.0 {
                (&entries[i], &entries[j])
            } else {
                (&entries[j], &entries[i])
            };
            test_single_pair(ea, eb, clearance, clearance_sq, pitch, MAX_VOXELS, scratch)
                .map(|col| ((ea.id, eb.id), col))
        })
        .flatten()
        .collect();

    results.sort_unstable_by_key(|((a, b), _)| (a.0, b.0));
    for (pair, col) in results {
        out_pairs.insert(pair, col);
    }

    if let Some(cb) = progress {
        cb(total_steps, total_steps);
    }

    logical_tested_pairs
}

/// Exact Van Oosterom & Strackee solid-angle generalized winding number test.
/// Handles outward/inward/mirrored closed meshes and rejects open shells.
fn point_inside_mesh_winding(p: [f32; 3], mesh: &TriMesh, tf: &Transform3x4) -> bool {
    let px = p[0] as f64;
    let py = p[1] as f64;
    let pz = p[2] as f64;
    let mut solid_angle = 0.0_f64;

    for tri in &mesh.indices {
        let va = transform_point(tf, mesh.positions[tri[0] as usize]);
        let vb = transform_point(tf, mesh.positions[tri[1] as usize]);
        let vc = transform_point(tf, mesh.positions[tri[2] as usize]);

        let a = [va[0] as f64 - px, va[1] as f64 - py, va[2] as f64 - pz];
        let b = [vb[0] as f64 - px, vb[1] as f64 - py, vb[2] as f64 - pz];
        let c = [vc[0] as f64 - px, vc[1] as f64 - py, vc[2] as f64 - pz];

        let la = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
        let lb = (b[0] * b[0] + b[1] * b[1] + b[2] * b[2]).sqrt();
        let lc = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt();
        if la <= 1e-9 || lb <= 1e-9 || lc <= 1e-9 {
            return false;
        }

        let cross_bc = [
            b[1] * c[2] - b[2] * c[1],
            b[2] * c[0] - b[0] * c[2],
            b[0] * c[1] - b[1] * c[0],
        ];
        let num = a[0] * cross_bc[0] + a[1] * cross_bc[1] + a[2] * cross_bc[2];
        let dot_ab = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let dot_bc = b[0] * c[0] + b[1] * c[1] + b[2] * c[2];
        let dot_ca = c[0] * a[0] + c[1] * a[1] + c[2] * a[2];
        let den = la * lb * lc + dot_ab * lc + dot_bc * la + dot_ca * lb;
        solid_angle += 2.0 * num.atan2(den);
    }

    solid_angle.abs() > std::f64::consts::TAU
}

fn any_component_strictly_inside(inner: &Entry<'_>, outer: &Entry<'_>) -> bool {
    if !aabbs_overlap(inner.wb, outer.wb) {
        return false;
    }
    for &local_pt in &inner.component_samples {
        let wp = transform_point(&inner.tf, local_pt);
        if aabbs_overlap([wp, wp], outer.wb) && point_inside_mesh_winding(wp, outer.mesh, &outer.tf) {
            return true;
        }
    }
    false
}

fn test_single_pair(
    a: &Entry<'_>,
    b: &Entry<'_>,
    clearance: f32,
    clearance_sq: f32,
    pitch: f32,
    voxel_budget: usize,
    scratch: &mut CollisionScratch,
) -> Option<PairCollision> {
    if !aabbs_overlap(a.wb_pad, b.wb_pad) {
        return None;
    }

    let mut is_hard = false;
    let mut segments = Vec::new();
    let mut contact = None;

    if aabbs_overlap(a.wb, b.wb) {
        segments = MeshBvh::intersect_segments_between(
            &a.bvh,
            a.mesh,
            &a.tf,
            &b.bvh,
            b.mesh,
            &b.tf,
            MAX_PAIR_SEGMENTS,
        );
        if !segments.is_empty()
            || any_component_strictly_inside(a, b)
            || any_component_strictly_inside(b, a)
        {
            is_hard = true;
        }
    }

    if !is_hard && clearance > 0.0 {
        let (pa, pb, dist) = MeshBvh::min_distance_between(
            &a.bvh,
            a.mesh,
            &a.tf,
            &b.bvh,
            b.mesh,
            &b.tf,
            clearance + 1e-3,
        )?;
        let min_d2 = dist * dist;
        if min_d2 > clearance_sq + 1e-5 {
            return None;
        }
        is_hard = min_d2 <= 1e-4;
        contact = Some(CollisionContact {
            point_a: pa,
            point_b: pb,
            is_hard,
        });
    }

    if !is_hard && clearance == 0.0 {
        return None;
    }

    let ov = [
        [
            a.wb_pad[0][0].max(b.wb_pad[0][0]),
            a.wb_pad[0][1].max(b.wb_pad[0][1]),
            a.wb_pad[0][2].max(b.wb_pad[0][2]),
        ],
        [
            a.wb_pad[1][0].min(b.wb_pad[1][0]),
            a.wb_pad[1][1].min(b.wb_pad[1][1]),
            a.wb_pad[1][2].min(b.wb_pad[1][2]),
        ],
    ];

    let (voxels, quads) = extract_overlap_voxels(
        ov,
        pitch,
        clearance * 0.5,
        a,
        b,
        is_hard,
        contact,
        &segments,
        voxel_budget,
        scratch,
    );

    Some(PairCollision {
        is_hard_intersection: is_hard,
        voxels,
        quads,
        segments,
        contact,
    })
}

fn append_capped<T: Copy>(slices: &[&[T]], limit: usize, out: &mut Vec<T>) {
    let total: usize = slices.iter().map(|s| s.len()).sum();
    if total == 0 || limit == 0 {
        return;
    }
    if total <= limit {
        out.reserve(total);
        for s in slices {
            out.extend_from_slice(s);
        }
        return;
    }
    out.reserve(limit);
    let non_empty = slices.iter().filter(|s| !s.is_empty()).count().max(1);
    let per_pair = (limit / non_empty).max(1);
    for s in slices {
        if out.len() >= limit {
            break;
        }
        let remaining = limit - out.len();
        let take = per_pair.min(remaining).min(s.len());
        out.extend_from_slice(&s[..take]);
    }
}

fn assemble_report(
    clearance_mm: f32,
    voxel_pitch_mm: f32,
    pair_results: &HashMap<(InstanceId, InstanceId), PairCollision>,
) -> CollisionReport {
    let mut sorted: Vec<((InstanceId, InstanceId), &PairCollision)> =
        pair_results.iter().map(|(&k, v)| (k, v)).collect();
    sorted.sort_unstable_by_key(|((a, b), _)| (a.0, b.0));

    let mut pairs = Vec::with_capacity(sorted.len());
    let mut colliding_ids = HashSet::with_capacity(sorted.len() * 2);
    let mut contacts = Vec::new();
    let mut voxel_slices = Vec::with_capacity(sorted.len());
    let mut quad_slices = Vec::with_capacity(sorted.len());
    let mut segment_slices = Vec::with_capacity(sorted.len());

    for &((a, b), col) in &sorted {
        pairs.push(CollisionPair {
            a,
            b,
            is_hard_intersection: col.is_hard_intersection,
        });
        colliding_ids.insert(a);
        colliding_ids.insert(b);
        if let Some(c) = col.contact {
            contacts.push(c);
        }
        voxel_slices.push(col.voxels.as_slice());
        quad_slices.push(col.quads.as_slice());
        segment_slices.push(col.segments.as_slice());
    }

    let mut overlap_voxels = Vec::new();
    append_capped(&voxel_slices, MAX_VOXELS, &mut overlap_voxels);
    let mut overlap_quads = Vec::new();
    append_capped(&quad_slices, MAX_QUADS, &mut overlap_quads);
    let mut intersection_segments = Vec::new();
    append_capped(&segment_slices, MAX_SEGMENTS, &mut intersection_segments);

    CollisionReport {
        clearance_mm,
        voxel_pitch_mm,
        pairs,
        colliding_ids,
        overlap_voxels,
        overlap_quads,
        intersection_segments,
        contacts,
    }
}

fn invert_transform(tf: &Transform3x4) -> Option<Transform3x4> {
    let m00 = tf[0][0] as f64;
    let m01 = tf[0][1] as f64;
    let m02 = tf[0][2] as f64;
    let m10 = tf[1][0] as f64;
    let m11 = tf[1][1] as f64;
    let m12 = tf[1][2] as f64;
    let m20 = tf[2][0] as f64;
    let m21 = tf[2][1] as f64;
    let m22 = tf[2][2] as f64;

    let c00 = m11 * m22 - m12 * m21;
    let c01 = m12 * m20 - m10 * m22;
    let c02 = m10 * m21 - m11 * m20;
    let det = m00 * c00 + m01 * c01 + m02 * c02;
    if !det.is_finite() || det.abs() <= 1e-12 {
        return None;
    }
    let inv_det = 1.0 / det;
    let r = [
        [
            c00 * inv_det,
            (m02 * m21 - m01 * m22) * inv_det,
            (m01 * m12 - m02 * m11) * inv_det,
        ],
        [
            c01 * inv_det,
            (m00 * m22 - m02 * m20) * inv_det,
            (m02 * m10 - m00 * m12) * inv_det,
        ],
        [
            c02 * inv_det,
            (m01 * m20 - m00 * m21) * inv_det,
            (m00 * m11 - m01 * m10) * inv_det,
        ],
    ];
    let tx = tf[0][3] as f64;
    let ty = tf[1][3] as f64;
    let tz = tf[2][3] as f64;
    Some([
        [
            r[0][0] as f32,
            r[0][1] as f32,
            r[0][2] as f32,
            -(r[0][0] * tx + r[0][1] * ty + r[0][2] * tz) as f32,
        ],
        [
            r[1][0] as f32,
            r[1][1] as f32,
            r[1][2] as f32,
            -(r[1][0] * tx + r[1][1] * ty + r[1][2] * tz) as f32,
        ],
        [
            r[2][0] as f32,
            r[2][1] as f32,
            r[2][2] as f32,
            -(r[2][0] * tx + r[2][1] * ty + r[2][2] * tz) as f32,
        ],
    ])
}

fn transform_aabb(tf: &Transform3x4, local: Aabb) -> Aabb {
    let center = [
        0.5 * (local[0][0] + local[1][0]),
        0.5 * (local[0][1] + local[1][1]),
        0.5 * (local[0][2] + local[1][2]),
    ];
    let half = [
        0.5 * (local[1][0] - local[0][0]),
        0.5 * (local[1][1] - local[0][1]),
        0.5 * (local[1][2] - local[0][2]),
    ];
    let wc = transform_point(tf, center);
    let mut wh = [0.0_f32; 3];
    for r in 0..3 {
        wh[r] = tf[r][0].abs() * half[0] + tf[r][1].abs() * half[1] + tf[r][2].abs() * half[2];
    }
    [
        [wc[0] - wh[0], wc[1] - wh[1], wc[2] - wh[2]],
        [wc[0] + wh[0], wc[1] + wh[1], wc[2] + wh[2]],
    ]
}

fn collect_tris_in_box_bvh(
    mesh: &TriMesh,
    bvh: &MeshBvh,
    tf: &Transform3x4,
    world_box: Aabb,
    scan: &mut ScanlineScratch,
    out: &mut Vec<([[f32; 3]; 3], Aabb)>,
) {
    out.clear();
    scan.tri_indices.clear();
    if let Some(inv_tf) = invert_transform(tf) {
        let local_box = transform_aabb(&inv_tf, world_box);
        bvh.query_aabb(local_box, &mut scan.bvh_stack, &mut scan.tri_indices);
        for &ti in &scan.tri_indices {
            let tri = mesh.indices[ti as usize];
            let a = transform_point(tf, mesh.positions[tri[0] as usize]);
            let b = transform_point(tf, mesh.positions[tri[1] as usize]);
            let c = transform_point(tf, mesh.positions[tri[2] as usize]);
            let tb = tri_aabb(a, b, c);
            if aabbs_overlap(tb, world_box) {
                out.push(([a, b, c], tb));
            }
        }
    } else {
        for tri in &mesh.indices {
            let a = transform_point(tf, mesh.positions[tri[0] as usize]);
            let b = transform_point(tf, mesh.positions[tri[1] as usize]);
            let c = transform_point(tf, mesh.positions[tri[2] as usize]);
            let tb = tri_aabb(a, b, c);
            if aabbs_overlap(tb, world_box) {
                out.push(([a, b, c], tb));
            }
        }
    }
}

fn extract_exposed_quads(
    ov: Aabb,
    step: f32,
    dims: [usize; 3],
    occupied: &[bool],
    is_hard: bool,
    max_quads: usize,
) -> Vec<CollisionQuad> {
    let [nx, ny, nz] = dims;
    let mut quads = Vec::new();
    let is_occ = |ix: isize, iy: isize, iz: isize| -> bool {
        if ix < 0 || iy < 0 || iz < 0 {
            return false;
        }
        let (ux, uy, uz) = (ix as usize, iy as usize, iz as usize);
        ux < nx && uy < ny && uz < nz && occupied[(uz * ny + uy) * nx + ux]
    };

    for iz in 0..nz {
        let z0 = ov[0][2] + iz as f32 * step;
        let z1 = z0 + step;
        for iy in 0..ny {
            let y0 = ov[0][1] + iy as f32 * step;
            let y1 = y0 + step;
            for ix in 0..nx {
                let idx = (iz * ny + iy) * nx + ix;
                if !occupied[idx] {
                    continue;
                }
                let x0 = ov[0][0] + ix as f32 * step;
                let x1 = x0 + step;
                let (six, siy, siz) = (ix as isize, iy as isize, iz as isize);

                let faces: [([isize; 3], [f32; 3], [[f32; 3]; 4]); 6] = [
                    ([-1, 0, 0], [-1.0, 0.0, 0.0], [[x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]]),
                    ([1, 0, 0], [1.0, 0.0, 0.0], [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]]),
                    ([0, -1, 0], [0.0, -1.0, 0.0], [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]]),
                    ([0, 1, 0], [0.0, 1.0, 0.0], [[x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [x1, y1, z0]]),
                    ([0, 0, -1], [0.0, 0.0, -1.0], [[x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0]]),
                    ([0, 0, 1], [0.0, 0.0, 1.0], [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]]),
                ];
                for (d, normal, verts) in faces {
                    if !is_occ(six + d[0], siy + d[1], siz + d[2]) {
                        quads.push(CollisionQuad { verts, normal, is_hard });
                        if quads.len() >= max_quads {
                            return quads;
                        }
                    }
                }
            }
        }
    }
    quads
}

/// Extract overlap/clearance visualization voxels and exposed boundary quads after exact collision confirmation.
#[allow(clippy::too_many_arguments)]
fn extract_overlap_voxels(
    ov: Aabb,
    pitch: f32,
    half_clear: f32,
    a: &Entry<'_>,
    b: &Entry<'_>,
    is_hard: bool,
    contact: Option<CollisionContact>,
    segments: &[([f32; 3], [f32; 3])],
    budget: usize,
    scratch: &mut CollisionScratch,
) -> (Vec<[f32; 3]>, Vec<CollisionQuad>) {
    if budget == 0 {
        return (Vec::new(), Vec::new());
    }

    let max_extent = (ov[1][0] - ov[0][0])
        .max(ov[1][1] - ov[0][1])
        .max(ov[1][2] - ov[0][2])
        .max(0.5);
    let base_step = (max_extent / 16.0).clamp(0.5, pitch);

    let sx = ((ov[1][0] - ov[0][0]) / base_step).ceil().max(1.0) as usize;
    let sy = ((ov[1][1] - ov[0][1]) / base_step).ceil().max(1.0) as usize;
    let sz = ((ov[1][2] - ov[0][2]) / base_step).ceil().max(1.0) as usize;
    let total = sx.saturating_mul(sy).saturating_mul(sz);
    let step_mul = if total > 4096 {
        ((total as f32 / 3000.0).cbrt()).ceil().max(1.0)
    } else {
        1.0
    };
    let step = base_step * step_mul;

    let nx = (((ov[1][0] - ov[0][0]) / step).ceil() as usize).clamp(1, 48);
    let ny = (((ov[1][1] - ov[0][1]) / step).ceil() as usize).clamp(1, 48);
    let nz = (((ov[1][2] - ov[0][2]) / step).ceil() as usize).clamp(1, 48);
    let grid_len = nx * ny * nz;

    scratch.mask_a.resize(grid_len, false);
    scratch.mask_a.fill(false);
    scratch.mask_b.resize(grid_len, false);
    scratch.mask_b.fill(false);
    scratch.occupied.resize(grid_len, false);
    scratch.occupied.fill(false);

    fill_scanline_mask(
        a.mesh,
        &a.bvh,
        &a.tf,
        a.wb,
        ov,
        step,
        [nx, ny, nz],
        &mut scratch.mask_a,
        &mut scratch.scan,
    );
    fill_scanline_mask(
        b.mesh,
        &b.bvh,
        &b.tf,
        b.wb,
        ov,
        step,
        [nx, ny, nz],
        &mut scratch.mask_b,
        &mut scratch.scan,
    );

    let mut voxels = Vec::new();
    if is_hard {
        for iz in 0..nz {
            let z0 = ov[0][2] + iz as f32 * step;
            for iy in 0..ny {
                let y0 = ov[0][1] + iy as f32 * step;
                for ix in 0..nx {
                    let idx = (iz * ny + iy) * nx + ix;
                    if scratch.mask_a[idx] && scratch.mask_b[idx] {
                        scratch.occupied[idx] = true;
                        if voxels.len() < budget {
                            let x0 = ov[0][0] + ix as f32 * step;
                            voxels.push([x0 + 0.5 * step, y0 + 0.5 * step, z0 + 0.5 * step]);
                        }
                    }
                }
            }
        }
    } else if half_clear > 0.0 {
        let clearance = half_clear * 2.0;
        let ov_pad = [
            [ov[0][0] - clearance, ov[0][1] - clearance, ov[0][2] - clearance],
            [ov[1][0] + clearance, ov[1][1] + clearance, ov[1][2] + clearance],
        ];
        collect_tris_in_box_bvh(a.mesh, &a.bvh, &a.tf, ov_pad, &mut scratch.scan, &mut scratch.tris_a);
        collect_tris_in_box_bvh(b.mesh, &b.bvh, &b.tf, ov_pad, &mut scratch.scan, &mut scratch.tris_b);

        let tol = half_clear + step * 0.5;
        let tol_sq = tol * tol;
        let tri_voxel_range = |tb: Aabb| -> Option<([usize; 3], [usize; 3])> {
            let mut lo = [0usize; 3];
            let mut hi = [0usize; 3];
            let dims = [nx, ny, nz];
            for k in 0..3 {
                let a_idx = (((tb[0][k] - tol - ov[0][k]) / step) - 0.5).floor() as isize;
                let b_idx = (((tb[1][k] + tol - ov[0][k]) / step) - 0.5).ceil() as isize;
                let max_idx = dims[k] as isize - 1;
                if b_idx < 0 || a_idx > max_idx {
                    return None;
                }
                lo[k] = a_idx.clamp(0, max_idx) as usize;
                hi[k] = b_idx.clamp(0, max_idx) as usize;
            }
            Some((lo, hi))
        };

        scratch.near_a.resize(grid_len, false);
        scratch.near_a.copy_from_slice(&scratch.mask_a);

        for &(t, tb) in &scratch.tris_a {
            let Some((lo, hi)) = tri_voxel_range(tb) else {
                continue;
            };
            for iz in lo[2]..=hi[2] {
                let z = ov[0][2] + (iz as f32 + 0.5) * step;
                for iy in lo[1]..=hi[1] {
                    let y = ov[0][1] + (iy as f32 + 0.5) * step;
                    for ix in lo[0]..=hi[0] {
                        let idx = (iz * ny + iy) * nx + ix;
                        if !scratch.near_a[idx] {
                            let p = [ov[0][0] + (ix as f32 + 0.5) * step, y, z];
                            if point_tri_dist_sq(p, t) <= tol_sq {
                                scratch.near_a[idx] = true;
                            }
                        }
                    }
                }
            }
        }

        for iz in 0..nz {
            let z0 = ov[0][2] + iz as f32 * step;
            for iy in 0..ny {
                let y0 = ov[0][1] + iy as f32 * step;
                for ix in 0..nx {
                    let idx = (iz * ny + iy) * nx + ix;
                    if scratch.near_a[idx] && scratch.mask_b[idx] {
                        scratch.occupied[idx] = true;
                        if voxels.len() < budget {
                            let x0 = ov[0][0] + ix as f32 * step;
                            voxels.push([x0 + 0.5 * step, y0 + 0.5 * step, z0 + 0.5 * step]);
                        }
                    }
                }
            }
        }

        for &(t, tb) in &scratch.tris_b {
            let Some((lo, hi)) = tri_voxel_range(tb) else {
                continue;
            };
            for iz in lo[2]..=hi[2] {
                let z = ov[0][2] + (iz as f32 + 0.5) * step;
                for iy in lo[1]..=hi[1] {
                    let y = ov[0][1] + (iy as f32 + 0.5) * step;
                    for ix in lo[0]..=hi[0] {
                        let idx = (iz * ny + iy) * nx + ix;
                        if scratch.near_a[idx] && !scratch.occupied[idx] {
                            let p = [ov[0][0] + (ix as f32 + 0.5) * step, y, z];
                            if point_tri_dist_sq(p, t) <= tol_sq {
                                scratch.occupied[idx] = true;
                                if voxels.len() < budget {
                                    voxels.push(p);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    if voxels.is_empty() {
        let pt = if let Some(c) = contact {
            [
                (c.point_a[0] + c.point_b[0]) * 0.5,
                (c.point_a[1] + c.point_b[1]) * 0.5,
                (c.point_a[2] + c.point_b[2]) * 0.5,
            ]
        } else if let Some(&(s0, s1)) = segments.first() {
            [(s0[0] + s1[0]) * 0.5, (s0[1] + s1[1]) * 0.5, (s0[2] + s1[2]) * 0.5]
        } else {
            [
                (ov[0][0] + ov[1][0]) * 0.5,
                (ov[0][1] + ov[1][1]) * 0.5,
                (ov[0][2] + ov[1][2]) * 0.5,
            ]
        };
        voxels.push(pt);
        let ix = (((pt[0] - ov[0][0]) / step).floor() as isize).clamp(0, nx as isize - 1) as usize;
        let iy = (((pt[1] - ov[0][1]) / step).floor() as isize).clamp(0, ny as isize - 1) as usize;
        let iz = (((pt[2] - ov[0][2]) / step).floor() as isize).clamp(0, nz as isize - 1) as usize;
        scratch.occupied[(iz * ny + iy) * nx + ix] = true;
    }

    let quads = extract_exposed_quads(ov, step, [nx, ny, nz], &scratch.occupied, is_hard, MAX_PAIR_QUADS);
    (voxels, quads)
}

#[allow(clippy::too_many_arguments)]
fn fill_scanline_mask(
    mesh: &TriMesh,
    bvh: &MeshBvh,
    tf: &Transform3x4,
    wb: Aabb,
    ov: Aabb,
    step: f32,
    dims: [usize; 3],
    mask: &mut [bool],
    scan: &mut ScanlineScratch,
) {
    let [nx, ny, nz] = dims;
    let y_lo = ov[0][1];
    let y_hi = ov[0][1] + ny as f32 * step;
    let z_lo = ov[0][2];
    let z_hi = ov[0][2] + nz as f32 * step;

    let slab_world = [[wb[0][0] - 1.0, y_lo, z_lo], [wb[1][0] + 1.0, y_hi, z_hi]];
    scan.slab_tris.clear();
    scan.tri_indices.clear();

    let push_tri = |tri: [u32; 3], out: &mut Vec<([[f32; 3]; 3], i8)>| {
        let a = transform_point(tf, mesh.positions[tri[0] as usize]);
        let b = transform_point(tf, mesh.positions[tri[1] as usize]);
        let c = transform_point(tf, mesh.positions[tri[2] as usize]);
        let t_min_y = a[1].min(b[1]).min(c[1]);
        let t_max_y = a[1].max(b[1]).max(c[1]);
        let t_min_z = a[2].min(b[2]).min(c[2]);
        let t_max_z = a[2].max(b[2]).max(c[2]);
        if t_max_y >= y_lo && t_min_y <= y_hi && t_max_z >= z_lo && t_min_z <= z_hi {
            let nx_cross = (b[1] - a[1]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[1] - a[1]);
            let sign = if nx_cross > 0.0 {
                1_i8
            } else if nx_cross < 0.0 {
                -1_i8
            } else {
                0_i8
            };
            if sign != 0 {
                out.push(([a, b, c], sign));
            }
        }
    };

    if let Some(inv_tf) = invert_transform(tf) {
        let local_slab = transform_aabb(&inv_tf, slab_world);
        bvh.query_aabb(local_slab, &mut scan.bvh_stack, &mut scan.tri_indices);
        for &ti in &scan.tri_indices {
            push_tri(mesh.indices[ti as usize], &mut scan.slab_tris);
        }
    } else {
        for &tri in &mesh.indices {
            push_tri(tri, &mut scan.slab_tris);
        }
    }

    if scan.slab_tris.is_empty() {
        return;
    }

    for iz in 0..nz {
        let z = ov[0][2] + (iz as f32 + 0.5) * step;
        scan.segs.clear();
        for &([a, b, c], sign) in &scan.slab_tris {
            let edges = [(a, b), (b, c), (c, a)];
            let mut pts = [[0.0_f32; 2]; 2];
            let mut found = 0usize;
            for (p0, p1) in edges {
                if (p0[2] <= z) != (p1[2] <= z) {
                    let dz = p1[2] - p0[2];
                    if dz.abs() > 1e-6 && found < 2 {
                        let t = ((z - p0[2]) / dz).clamp(0.0, 1.0);
                        pts[found] = [p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1])];
                        found += 1;
                    }
                }
            }
            if found == 2 {
                scan.segs.push((pts[0], pts[1], sign));
            }
        }
        if scan.segs.is_empty() {
            continue;
        }
        for iy in 0..ny {
            let y = ov[0][1] + (iy as f32 + 0.5) * step;
            scan.xs.clear();
            for &(p0, p1, sign) in &scan.segs {
                if (p0[1] <= y) != (p1[1] <= y) {
                    let dy = p1[1] - p0[1];
                    if dy.abs() > 1e-6 {
                        let t = ((y - p0[1]) / dy).clamp(0.0, 1.0);
                        scan.xs.push((p0[0] + t * (p1[0] - p0[0]), sign));
                    }
                }
            }
            if scan.xs.len() < 2 {
                continue;
            }
            scan.xs.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut depth = 0_i32;
            for k in 0..(scan.xs.len() - 1) {
                depth += i32::from(scan.xs[k].1);
                if depth == 0 {
                    continue;
                }
                let x0 = scan.xs[k].0;
                let x1 = scan.xs[k + 1].0;
                let lo_f = ((x0 - ov[0][0]) / step - 0.5).ceil();
                let hi_f = ((x1 - ov[0][0]) / step - 0.5).floor() + 1.0;
                if hi_f <= lo_f {
                    continue;
                }
                let ix0 = (lo_f.max(0.0) as usize).min(nx);
                let ix1 = (hi_f.max(0.0) as usize).min(nx);
                for ix in ix0..ix1 {
                    mask[(iz * ny + iy) * nx + ix] = true;
                }
            }
        }
    }
}

#[cfg(test)]
#[path = "tests/collision.rs"]
mod tests;
