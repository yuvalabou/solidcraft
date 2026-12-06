//! Topological interlocking detection & sequential peeling verification for 3D SLS builds.
//!
//! Open-cavity nesting (e.g. placing a small part inside an open bracket/cup) is **allowed**,
//! while topologically trapped configurations (e.g. linked rings or enclosed cages where no
//! rigid translational escape path exists) are rejected or reported.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::sync::Arc;
use std::sync::atomic::AtomicBool;

use crate::model::{Aabb, BuildJob, InstanceId, aabbs_overlap};
use crate::voxel::{BitGrid3D, is_cancelled, rotation_from_transform, voxelize_mesh_flood_fill};
use crate::{NestCraftError, Result};

/// Integer voxel-space bounding box `[min_inclusive, max_exclusive]`.
pub type VoxelAabb = [[usize; 3]; 2];

/// Configuration for translational escape / interlocking checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InterlockConfig {
    /// Maximum states explored by the bounded 6-connected voxel BFS fallback.
    pub max_bfs_states: usize,
    /// Include 8 diagonal `(±1, ±1, ±1)` straight sweeps alongside the 6 cardinal axes.
    pub use_diagonals: bool,
}

impl Default for InterlockConfig {
    fn default() -> Self {
        Self {
            max_bfs_states: 4096,
            use_diagonals: true,
        }
    }
}

/// Diagnostic summary returned by [`detect_interlocking`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct InterlockReport {
    /// Instances that could not be peeled/extracted without colliding.
    pub trapped_ids: HashSet<InstanceId>,
    /// Groups of mutually interlocking instance IDs (one entry per trapped component).
    pub trapped_clusters: Vec<Vec<InstanceId>>,
    /// Valid sequential disassembly/depowdering order for all non-trapped instances.
    pub peeling_order: Vec<InstanceId>,
    /// Number of multi-part AABB-overlapping components voxelized and verified.
    pub checked_components: usize,
}

/// One placed solid voxel mask for sequential peeling verification.
#[derive(Debug, Clone)]
pub struct PlacedSolidVoxel {
    pub id: InstanceId,
    pub solid: BitGrid3D,
    pub origin: [usize; 3],
    pub world_aabb: VoxelAabb,
}

fn check_cancel(cancel: Option<&AtomicBool>) -> Result<()> {
    if is_cancelled(cancel) {
        Err(NestCraftError::InvalidInput("interlocking check cancelled".to_owned()))
    } else {
        Ok(())
    }
}

/// Return the tight occupied `[min_inclusive, max_exclusive]` voxel bounds inside `mask`.
pub fn tight_solid_bounds(mask: &BitGrid3D) -> Option<VoxelAabb> {
    let mut lo = [usize::MAX; 3];
    let mut hi = [0_usize; 3];
    let mut any = false;
    for iz in 0..mask.nz {
        for iy in 0..mask.ny {
            let row = (iz * mask.ny + iy) * mask.words_x;
            for wx in 0..mask.words_x {
                let w = mask.words[row + wx];
                if w == 0 {
                    continue;
                }
                any = true;
                lo[1] = lo[1].min(iy);
                hi[1] = hi[1].max(iy + 1);
                lo[2] = lo[2].min(iz);
                hi[2] = hi[2].max(iz + 1);
                let first_bit = w.trailing_zeros() as usize;
                let last_bit = 63 - (w.leading_zeros() as usize);
                lo[0] = lo[0].min(wx * 64 + first_bit);
                hi[0] = hi[0].max((wx * 64 + last_bit + 1).min(mask.nx));
            }
        }
    }
    any.then_some([lo, hi])
}

/// Bitwise overlap test allowing signed offsets (voxels outside `tray` bounds count as free air).
pub fn overlaps_at_signed(tray: &BitGrid3D, mask: &BitGrid3D, ox: isize, oy: isize, oz: isize) -> bool {
    let z_start = (-oz).max(0) as usize;
    let z_end = ((tray.nz as isize) - oz).clamp(0, mask.nz as isize) as usize;
    let y_start = (-oy).max(0) as usize;
    let y_end = ((tray.ny as isize) - oy).clamp(0, mask.ny as isize) as usize;
    if z_start >= z_end || y_start >= y_end {
        return false;
    }

    if ox >= 0 {
        let oxu = ox as usize;
        if oxu >= tray.nx {
            return false;
        }
        let word_off = oxu >> 6;
        let bit_shift = (oxu & 63) as u32;
        for iz in z_start..z_end {
            let tz = (oz + iz as isize) as usize;
            let sz_off = tz * tray.ny;
            let mz_off = iz * mask.ny;
            for iy in y_start..y_end {
                let ty = (oy + iy as isize) as usize;
                let s_row = (sz_off + ty) * tray.words_x;
                let m_row = (mz_off + iy) * mask.words_x;
                for wx in 0..mask.words_x {
                    let mw = mask.words[m_row + wx];
                    if mw == 0 {
                        continue;
                    }
                    let dst = word_off + wx;
                    if dst >= tray.words_x {
                        break;
                    }
                    if (tray.words[s_row + dst] & (mw << bit_shift)) != 0 {
                        return true;
                    }
                    if bit_shift != 0 {
                        let hi = mw >> (64 - bit_shift);
                        if hi != 0 && dst + 1 < tray.words_x && (tray.words[s_row + dst + 1] & hi) != 0 {
                            return true;
                        }
                    }
                }
            }
        }
    } else {
        let neg = (-ox) as usize;
        if neg >= mask.nx {
            return false;
        }
        let src_skip = neg >> 6;
        let rshift = (neg & 63) as u32;
        for iz in z_start..z_end {
            let tz = (oz + iz as isize) as usize;
            let sz_off = tz * tray.ny;
            let mz_off = iz * mask.ny;
            for iy in y_start..y_end {
                let ty = (oy + iy as isize) as usize;
                let s_row = (sz_off + ty) * tray.words_x;
                let m_row = (mz_off + iy) * mask.words_x;
                for wx in src_skip..mask.words_x {
                    let dst = wx - src_skip;
                    if dst >= tray.words_x {
                        break;
                    }
                    let mut combined = mask.words[m_row + wx] >> rshift;
                    if rshift != 0 && wx + 1 < mask.words_x {
                        combined |= mask.words[m_row + wx + 1] << (64 - rshift);
                    }
                    if combined != 0 && (tray.words[s_row + dst] & combined) != 0 {
                        return true;
                    }
                }
            }
        }
    }
    false
}

#[inline]
fn voxel_aabbs_overlap(a: VoxelAabb, b: VoxelAabb) -> bool {
    a[0][0] < b[1][0]
        && a[1][0] > b[0][0]
        && a[0][1] < b[1][1]
        && a[1][1] > b[0][1]
        && a[0][2] < b[1][2]
        && a[1][2] > b[0][2]
}

#[inline]
fn shifted_aabb_outside_box(part: VoxelAabb, delta: [isize; 3], escape_box: VoxelAabb) -> bool {
    for k in 0..3 {
        let lo = part[0][k] as isize + delta[k];
        let hi = part[1][k] as isize + delta[k];
        if hi <= escape_box[0][k] as isize || lo >= escape_box[1][k] as isize {
            return true;
        }
    }
    false
}

/// Check if `part_solid` placed at `origin` inside `tray_solid` has a collision-free
/// translational escape path away from overlapping neighbors (`existing_aabbs`).
///
/// Open-cavity placements (like sitting inside an open cup) return `Ok(true)`, while
/// topologically trapped placements (linked rings or enclosed cages) return `Ok(false)`.
pub fn can_part_escape_tray(
    tray_solid: &BitGrid3D,
    part_solid: &BitGrid3D,
    origin: [usize; 3],
    existing_aabbs: &[VoxelAabb],
    cfg: &InterlockConfig,
    cancel: Option<&AtomicBool>,
) -> Result<bool> {
    let Some(tight) = tight_solid_bounds(part_solid) else {
        return Ok(true);
    };
    can_part_escape_tray_with_bounds(tray_solid, part_solid, tight, origin, existing_aabbs, cfg, cancel)
}

/// Compact sparse list of non-zero `(iz, iy, wx, word)` entries extracted from a part's `BitGrid3D`
/// for fast repeated signed overlap queries during ray sweeps and BFS.
#[derive(Debug, Clone)]
pub struct SparsePartWords {
    entries: Vec<(isize, isize, isize, u64)>, // (iz, iy, wx_bit_offset, non_zero_word)
}

impl SparsePartWords {
    /// Extract all non-zero 64-bit words from `mask` for fast repeated overlap queries.
    pub fn from_grid(mask: &BitGrid3D) -> Self {
        let mut entries = Vec::new();
        for iz in 0..mask.nz {
            let z_off = iz * mask.ny;
            for iy in 0..mask.ny {
                let row = (z_off + iy) * mask.words_x;
                for wx in 0..mask.words_x {
                    let mw = mask.words[row + wx];
                    if mw != 0 {
                        entries.push((iz as isize, iy as isize, (wx * 64) as isize, mw));
                    }
                }
            }
        }
        Self { entries }
    }

    #[inline]
    fn overlaps_at_signed(&self, tray: &BitGrid3D, ox: isize, oy: isize, oz: isize) -> bool {
        let tnz = tray.nz as isize;
        let tny = tray.ny as isize;
        let twx = tray.words_x as isize;
        for &(iz, iy, wx_bits, mw) in &self.entries {
            let tz = oz + iz;
            if tz < 0 || tz >= tnz {
                continue;
            }
            let ty = oy + iy;
            if ty < 0 || ty >= tny {
                continue;
            }
            let bit_x = ox + wx_bits;
            let word_idx = bit_x.div_euclid(64);
            let bit_shift = bit_x.rem_euclid(64) as u32;
            let s_row = (tz as usize * tray.ny + ty as usize) * tray.words_x;
            if word_idx >= 0 && word_idx < twx && (tray.words[s_row + word_idx as usize] & (mw << bit_shift)) != 0 {
                return true;
            }
            if bit_shift != 0 {
                let hi_idx = word_idx + 1;
                let hi = mw >> (64 - bit_shift);
                if hi != 0 && hi_idx >= 0 && hi_idx < twx && (tray.words[s_row + hi_idx as usize] & hi) != 0 {
                    return true;
                }
            }
        }
        false
    }
}

/// Pre-voxelized solid part already placed on the tray, used for fast local-cluster
/// peeling verification during 3D auto-nesting.
#[derive(Debug, Clone)]
pub struct TraySolidPart {
    pub solid: Arc<BitGrid3D>,
    pub sparse: Arc<SparsePartWords>,
    pub origin: [isize; 3],
    pub tight: VoxelAabb,
    pub world_aabb: VoxelAabb,
}

/// Like [`can_part_escape_tray`], but with precomputed tight bounds of `part_solid`.
pub fn can_part_escape_tray_with_bounds(
    tray_solid: &BitGrid3D,
    part_solid: &BitGrid3D,
    tight: VoxelAabb,
    origin: [usize; 3],
    existing_aabbs: &[VoxelAabb],
    cfg: &InterlockConfig,
    cancel: Option<&AtomicBool>,
) -> Result<bool> {
    let sparse_part = SparsePartWords::from_grid(part_solid);
    can_part_escape_tray_with_sparse(
        tray_solid,
        &sparse_part,
        tight,
        origin,
        existing_aabbs,
        cfg,
        cancel,
    )
}

/// Like [`can_part_escape_tray_with_bounds`], but accepts a precomputed [`SparsePartWords`]
/// to avoid re-scanning `part_solid` on every candidate evaluation.
pub fn can_part_escape_tray_with_sparse(
    tray_solid: &BitGrid3D,
    sparse_part: &SparsePartWords,
    tight: VoxelAabb,
    origin: [usize; 3],
    existing_aabbs: &[VoxelAabb],
    cfg: &InterlockConfig,
    cancel: Option<&AtomicBool>,
) -> Result<bool> {
    let part_world: VoxelAabb = [
        [origin[0] + tight[0][0], origin[1] + tight[0][1], origin[2] + tight[0][2]],
        [origin[0] + tight[1][0], origin[1] + tight[1][1], origin[2] + tight[1][2]],
    ];

    // Tier 0: AABB overlap pre-filter.
    let escape_box = if existing_aabbs.is_empty() {
        [[0, 0, 0], [tray_solid.nx, tray_solid.ny, tray_solid.nz]]
    } else {
        let mut any_overlap = false;
        let mut union_lo = [usize::MAX; 3];
        let mut union_hi = [0_usize; 3];
        for &nb in existing_aabbs {
            if voxel_aabbs_overlap(part_world, nb) {
                any_overlap = true;
                for k in 0..3 {
                    union_lo[k] = union_lo[k].min(nb[0][k]);
                    union_hi[k] = union_hi[k].max(nb[1][k]);
                }
            }
        }
        if !any_overlap {
            return Ok(true);
        }
        [union_lo, union_hi]
    };

    can_part_escape_box_with_sparse(tray_solid, sparse_part, part_world, origin, escape_box, cfg, cancel)
}

fn can_part_escape_box_with_sparse(
    tray_solid: &BitGrid3D,
    sparse_part: &SparsePartWords,
    part_world: VoxelAabb,
    origin: [usize; 3],
    escape_box: VoxelAabb,
    cfg: &InterlockConfig,
    cancel: Option<&AtomicBool>,
) -> Result<bool> {

    // Tier 1: Straight-line ray sweeps (+Z first, then cardinals, then optional 8 diagonals).
    let cardinals: [[isize; 3]; 6] = [
        [0, 0, 1],
        [1, 0, 0],
        [-1, 0, 0],
        [0, 1, 0],
        [0, -1, 0],
        [0, 0, -1],
    ];
    for dir in cardinals {
        check_cancel(cancel)?;
        if straight_sweep_escapes(tray_solid, sparse_part, origin, part_world, escape_box, dir) {
            return Ok(true);
        }
    }
    if cfg.use_diagonals {
        let diagonals: [[isize; 3]; 8] = [
            [1, 1, 1],
            [-1, 1, 1],
            [1, -1, 1],
            [-1, -1, 1],
            [1, 1, -1],
            [-1, 1, -1],
            [1, -1, -1],
            [-1, -1, -1],
        ];
        for dir in diagonals {
            check_cancel(cancel)?;
            if straight_sweep_escapes(tray_solid, sparse_part, origin, part_world, escape_box, dir) {
                return Ok(true);
            }
        }
    }

    // Tier 2: Bounded 6-connected translational BFS (handles L-shaped / curved pockets).
    if cfg.max_bfs_states == 0 {
        return Ok(false);
    }
    // Deltas outside `(lo, hi)` per axis have already escaped, so this box bounds every stored state.
    let mut lo = [0_i32; 3];
    let mut dims = [0_usize; 3];
    for k in 0..3 {
        let l = escape_box[0][k] as i64 - part_world[1][k] as i64;
        let h = escape_box[1][k] as i64 - part_world[0][k] as i64;
        let (Ok(l), Ok(h)) = (i32::try_from(l), i32::try_from(h)) else {
            return Ok(false);
        };
        lo[k] = l;
        dims[k] = (h - l + 1).max(1) as usize;
    }
    let mut visited = Visited::new(lo, dims);
    let mut heap: BinaryHeap<Reverse<(u32, u32, [i32; 3])>> = BinaryHeap::new();
    let mut seq = 0_u32;
    visited.insert([0, 0, 0]);
    heap.push(Reverse((0, seq, [0, 0, 0])));
    let mut stored = 1_usize;

    // Best-first: states closer to an escape face are expanded first.
    let remaining = |p: [i32; 3]| -> u32 {
        let mut best = u32::MAX;
        for k in 0..3 {
            let to_lo = (p[k] as i64 - lo[k] as i64).unsigned_abs();
            let to_hi = (lo[k] as i64 + dims[k] as i64 - 1 - p[k] as i64).unsigned_abs();
            best = best.min(to_lo.min(to_hi) as u32);
        }
        best
    };

    let mut pops = 0_usize;
    while let Some(Reverse((_, _, cur))) = heap.pop() {
        pops += 1;
        if (pops & 255) == 0 {
            check_cancel(cancel)?;
        }
        if pops > cfg.max_bfs_states {
            break;
        }

        for dir in cardinals {
            let next = [
                cur[0] + dir[0] as i32,
                cur[1] + dir[1] as i32,
                cur[2] + dir[2] as i32,
            ];
            if visited.contains(next) {
                continue;
            }
            let delta = [next[0] as isize, next[1] as isize, next[2] as isize];
            let ox = origin[0] as isize + delta[0];
            let oy = origin[1] as isize + delta[1];
            let oz = origin[2] as isize + delta[2];
            if sparse_part.overlaps_at_signed(tray_solid, ox, oy, oz) {
                continue;
            }
            if shifted_aabb_outside_box(part_world, delta, escape_box) {
                return Ok(true);
            }
            if stored < cfg.max_bfs_states {
                visited.insert(next);
                stored += 1;
                seq += 1;
                heap.push(Reverse((remaining(next), seq, next)));
            }
        }
    }

    Ok(false)
}

/// Visited-set for the BFS: flat bitset over the bounded delta box, `HashSet` if it is huge.
enum Visited {
    Flat { lo: [i32; 3], dims: [usize; 3], bits: Vec<u64> },
    Hash(HashSet<[i32; 3]>),
}

impl Visited {
    fn new(lo: [i32; 3], dims: [usize; 3]) -> Self {
        match dims[0].checked_mul(dims[1]).and_then(|v| v.checked_mul(dims[2])) {
            Some(total) if total <= (1 << 24) => Self::Flat {
                lo,
                dims,
                bits: vec![0; total.div_ceil(64)],
            },
            _ => Self::Hash(HashSet::new()),
        }
    }

    fn index(lo: [i32; 3], dims: [usize; 3], p: [i32; 3]) -> Option<usize> {
        let mut idx = 0_usize;
        for k in (0..3).rev() {
            let c = usize::try_from(p[k] as i64 - lo[k] as i64).ok()?;
            if c >= dims[k] {
                return None;
            }
            idx = idx * dims[k] + c;
        }
        Some(idx)
    }

    fn contains(&self, p: [i32; 3]) -> bool {
        match self {
            Self::Flat { lo, dims, bits } => {
                Self::index(*lo, *dims, p).is_some_and(|i| bits[i >> 6] & (1 << (i & 63)) != 0)
            }
            Self::Hash(h) => h.contains(&p),
        }
    }

    fn insert(&mut self, p: [i32; 3]) {
        match self {
            Self::Flat { lo, dims, bits } => {
                if let Some(i) = Self::index(*lo, *dims, p) {
                    bits[i >> 6] |= 1 << (i & 63);
                }
            }
            Self::Hash(h) => {
                h.insert(p);
            }
        }
    }
}

fn straight_sweep_escapes(
    tray_solid: &BitGrid3D,
    sparse_part: &SparsePartWords,
    origin: [usize; 3],
    part_world: VoxelAabb,
    escape_box: VoxelAabb,
    dir: [isize; 3],
) -> bool {
    let blocked = |delta: [isize; 3]| {
        sparse_part.overlaps_at_signed(
            tray_solid,
            origin[0] as isize + delta[0],
            origin[1] as isize + delta[1],
            origin[2] as isize + delta[2],
        )
    };
    let diagonal = dir.iter().filter(|&&d| d != 0).count() > 1;
    let mut step = 1_isize;
    loop {
        let delta = [dir[0] * step, dir[1] * step, dir[2] * step];
        if blocked(delta) {
            return false;
        }
        if diagonal {
            // A diagonal voxel step must not tunnel through thin walls: require one
            // 6-connected axis-by-axis path from the previous position to this one.
            let prev = [dir[0] * (step - 1), dir[1] * (step - 1), dir[2] * (step - 1)];
            let perms: [[usize; 3]; 6] =
                [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
            let any_path = perms.iter().any(|perm| {
                let mut p = prev;
                for &k in &perm[..2] {
                    if dir[k] == 0 {
                        continue;
                    }
                    p[k] += dir[k];
                    if blocked(p) {
                        return false;
                    }
                }
                true
            });
            if !any_path {
                return false;
            }
        }
        if shifted_aabb_outside_box(part_world, delta, escape_box) {
            return true;
        }
        step += 1;
    }
}

/// Verify whether placing `candidate_solid` at `candidate_origin` admits a valid
/// sequential peeling order alongside `existing_parts`, matching [`detect_interlocking`].
///
/// Fast path: if `candidate_solid` has no AABB-overlapping neighbors or can escape on its own
/// via a straight-line sweep against `tray_solid`, returns `Ok(true)` immediately.
///
/// Fallback: when the candidate is tucked underneath or between existing parts (e.g. fixed parts
/// already on the tray), gathers only the AABB-overlapping connected component and runs
/// top-down sequential peeling so upper parts can peel off first.
#[allow(clippy::too_many_arguments)]
pub fn can_candidate_peel_with_cluster(
    tray_solid: &BitGrid3D,
    candidate_solid: &BitGrid3D,
    candidate_sparse: &SparsePartWords,
    candidate_tight: VoxelAabb,
    candidate_origin: [usize; 3],
    existing_parts: &[TraySolidPart],
    cfg: &InterlockConfig,
    max_bytes: Option<usize>,
    cancel: Option<&AtomicBool>,
) -> Result<bool> {
    let part_world: VoxelAabb = [
        [
            candidate_origin[0] + candidate_tight[0][0],
            candidate_origin[1] + candidate_tight[0][1],
            candidate_origin[2] + candidate_tight[0][2],
        ],
        [
            candidate_origin[0] + candidate_tight[1][0],
            candidate_origin[1] + candidate_tight[1][1],
            candidate_origin[2] + candidate_tight[1][2],
        ],
    ];

    // Tier 0: Find directly AABB-overlapping neighbors.
    let mut seed_neighbors = Vec::new();
    let mut union_lo = [usize::MAX; 3];
    let mut union_hi = [0_usize; 3];
    for (idx, nb) in existing_parts.iter().enumerate() {
        if voxel_aabbs_overlap(part_world, nb.world_aabb) {
            seed_neighbors.push(idx);
            for k in 0..3 {
                union_lo[k] = union_lo[k].min(nb.world_aabb[0][k]);
                union_hi[k] = union_hi[k].max(nb.world_aabb[1][k]);
            }
        }
    }
    if seed_neighbors.is_empty() {
        return Ok(true);
    }

    // Tier 1 fast path: straight-line escape of the candidate alone against the static tray.
    let fast_cfg = InterlockConfig {
        max_bfs_states: 0,
        use_diagonals: cfg.use_diagonals,
    };
    if can_part_escape_box_with_sparse(
        tray_solid,
        candidate_sparse,
        part_world,
        candidate_origin,
        [union_lo, union_hi],
        &fast_cfg,
        cancel,
    )? {
        return Ok(true);
    }

    // Tier 2: Expand to the AABB-overlapping connected component of `existing_parts`
    // and verify sequential peeling (identical semantics to `detect_interlocking`).
    let mut in_cluster = vec![false; existing_parts.len()];
    let mut cluster_indices = Vec::with_capacity(seed_neighbors.len() + 4);
    let mut stack = seed_neighbors;
    while let Some(idx) = stack.pop() {
        if in_cluster[idx] {
            continue;
        }
        in_cluster[idx] = true;
        cluster_indices.push(idx);
        let aabb_i = existing_parts[idx].world_aabb;
        for (j, nb) in existing_parts.iter().enumerate() {
            if !in_cluster[j] && voxel_aabbs_overlap(aabb_i, nb.world_aabb) {
                stack.push(j);
            }
        }
    }

    struct ClusterItem<'a> {
        solid: &'a BitGrid3D,
        sparse: &'a SparsePartWords,
        origin_signed: [isize; 3],
        tight: VoxelAabb,
    }

    let mut items: Vec<ClusterItem<'_>> = Vec::with_capacity(cluster_indices.len() + 1);
    items.push(ClusterItem {
        solid: candidate_solid,
        sparse: candidate_sparse,
        origin_signed: [
            candidate_origin[0] as isize,
            candidate_origin[1] as isize,
            candidate_origin[2] as isize,
        ],
        tight: candidate_tight,
    });
    for &ci in &cluster_indices {
        let p = &existing_parts[ci];
        items.push(ClusterItem {
            solid: &p.solid,
            sparse: &p.sparse,
            origin_signed: p.origin,
            tight: p.tight,
        });
    }

    let mut comp_min = [isize::MAX; 3];
    let mut comp_max = [isize::MIN; 3];
    for item in &items {
        let dims = [item.solid.nx as isize, item.solid.ny as isize, item.solid.nz as isize];
        for k in 0..3 {
            comp_min[k] = comp_min[k].min(item.origin_signed[k]);
            comp_max[k] = comp_max[k].max(item.origin_signed[k] + dims[k]);
        }
    }
    let local_dims = [
        (comp_max[0] - comp_min[0]).max(1) as usize,
        (comp_max[1] - comp_min[1]).max(1) as usize,
        (comp_max[2] - comp_min[2]).max(1) as usize,
    ];
    let mut local_tray = BitGrid3D::new(local_dims[0], local_dims[1], local_dims[2], max_bytes)?;

    let mut local_origins: Vec<[usize; 3]> = Vec::with_capacity(items.len());
    let mut local_aabbs: Vec<VoxelAabb> = Vec::with_capacity(items.len());
    for item in &items {
        let lo = [
            (item.origin_signed[0] - comp_min[0]) as usize,
            (item.origin_signed[1] - comp_min[1]) as usize,
            (item.origin_signed[2] - comp_min[2]) as usize,
        ];
        local_tray.stamp_at(item.solid, lo[0], lo[1], lo[2]);
        let wa = [
            [lo[0] + item.tight[0][0], lo[1] + item.tight[0][1], lo[2] + item.tight[0][2]],
            [lo[0] + item.tight[1][0], lo[1] + item.tight[1][1], lo[2] + item.tight[1][2]],
        ];
        local_origins.push(lo);
        local_aabbs.push(wa);
    }

    // Peel top-down (`max_z` descending) so upper parts lift off before lower ones.
    let mut remaining: Vec<usize> = (0..items.len()).collect();
    remaining.sort_by(|&a, &b| local_aabbs[b][1][2].cmp(&local_aabbs[a][1][2]));
    let mut neighbor_aabbs: Vec<VoxelAabb> = Vec::with_capacity(items.len());

    loop {
        check_cancel(cancel)?;
        let mut peeled_any = false;
        let mut idx = 0_usize;
        while idx < remaining.len() {
            check_cancel(cancel)?;
            let item_i = remaining[idx];
            let it = &items[item_i];
            let lo = local_origins[item_i];

            neighbor_aabbs.clear();
            for &other_i in &remaining {
                if other_i != item_i {
                    neighbor_aabbs.push(local_aabbs[other_i]);
                }
            }

            local_tray.unstamp_at(it.solid, lo[0], lo[1], lo[2]);
            let escaped = can_part_escape_tray_with_sparse(
                &local_tray,
                it.sparse,
                it.tight,
                lo,
                &neighbor_aabbs,
                cfg,
                cancel,
            )?;
            if escaped {
                remaining.remove(idx);
                peeled_any = true;
            } else {
                local_tray.stamp_at(it.solid, lo[0], lo[1], lo[2]);
                idx += 1;
            }
        }
        if !peeled_any || remaining.is_empty() {
            break;
        }
    }

    Ok(remaining.is_empty())
}

/// Verify whether a full placement admits a valid sequential translational peeling order.
///
/// Returns `(peeling_order, trapped_ids)`.
pub fn verify_peeling_order(
    tray_dims: [usize; 3],
    placed: &[PlacedSolidVoxel],
    cfg: &InterlockConfig,
    max_bytes: Option<usize>,
    cancel: Option<&AtomicBool>,
) -> Result<(Vec<InstanceId>, Vec<InstanceId>)> {
    if placed.is_empty() {
        return Ok((Vec::new(), Vec::new()));
    }
    let mut tray_solid = BitGrid3D::new(tray_dims[0], tray_dims[1], tray_dims[2], max_bytes)?;
    let mut sparse_masks = Vec::with_capacity(placed.len());
    let mut tight_bounds = Vec::with_capacity(placed.len());
    for p in placed {
        tray_solid.stamp_at(&p.solid, p.origin[0], p.origin[1], p.origin[2]);
        sparse_masks.push(SparsePartWords::from_grid(&p.solid));
        tight_bounds.push(tight_solid_bounds(&p.solid));
    }

    // Peel top-down (`max_z` descending) so upper caps un-nest before lower parts.
    let mut remaining: Vec<usize> = (0..placed.len()).collect();
    remaining.sort_by(|&a, &b| placed[b].world_aabb[1][2].cmp(&placed[a].world_aabb[1][2]));

    let mut peeling_order = Vec::with_capacity(placed.len());
    let mut neighbor_aabbs = Vec::with_capacity(placed.len());

    loop {
        check_cancel(cancel)?;
        let mut peeled_any = false;
        let mut idx = 0_usize;
        while idx < remaining.len() {
            check_cancel(cancel)?;
            let item_i = remaining[idx];
            let p = &placed[item_i];

            neighbor_aabbs.clear();
            for &other_i in &remaining {
                if other_i != item_i {
                    neighbor_aabbs.push(placed[other_i].world_aabb);
                }
            }

            tray_solid.unstamp_at(&p.solid, p.origin[0], p.origin[1], p.origin[2]);
            let escaped = match tight_bounds[item_i] {
                Some(tight) => can_part_escape_tray_with_sparse(
                    &tray_solid,
                    &sparse_masks[item_i],
                    tight,
                    p.origin,
                    &neighbor_aabbs,
                    cfg,
                    cancel,
                )?,
                None => true,
            };
            if escaped {
                peeling_order.push(p.id);
                remaining.remove(idx);
                peeled_any = true;
            } else {
                tray_solid.stamp_at(&p.solid, p.origin[0], p.origin[1], p.origin[2]);
                idx += 1;
            }
        }
        if !peeled_any || remaining.is_empty() {
            break;
        }
    }

    let trapped_ids = remaining.into_iter().map(|i| placed[i].id).collect();
    Ok((peeling_order, trapped_ids))
}

/// Run a standalone interlocking diagnostic across all visible on-bed instances of a [`BuildJob`].
///
/// Groups instances into AABB-overlapping connected components first so isolated parts
/// pass in $O(1)$ without voxelization.
pub fn detect_interlocking(
    job: &BuildJob,
    pitch_mm: f32,
    cfg: &InterlockConfig,
    max_bytes: Option<usize>,
    cancel: Option<&AtomicBool>,
) -> Result<InterlockReport> {
    detect_interlocking_with_progress(job, pitch_mm, cfg, max_bytes, cancel, None)
}

/// Progress-reporting variant of [`detect_interlocking`] calling `progress(done, total)` per
/// multi-part AABB component.
pub fn detect_interlocking_with_progress(
    job: &BuildJob,
    pitch_mm: f32,
    cfg: &InterlockConfig,
    max_bytes: Option<usize>,
    cancel: Option<&AtomicBool>,
    progress: Option<&dyn Fn(usize, usize)>,
) -> Result<InterlockReport> {
    let pitch = pitch_mm.clamp(0.25, 10.0);
    struct ActiveInst<'a> {
        id: InstanceId,
        part_id: crate::model::PartId,
        mesh: &'a crate::model::TriMesh,
        transform: crate::model::Transform3x4,
        world_bounds: Aabb,
    }

    let mut active = Vec::new();
    for inst in &job.instances {
        if !job.is_instance_visible(inst) {
            continue;
        }
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let world_bounds = inst.mesh_world_bounds(&proto.mesh);
        if !job.bounds_overlap_machine(world_bounds) {
            continue;
        }
        active.push(ActiveInst {
            id: inst.id,
            part_id: inst.part_id,
            mesh: &proto.mesh,
            transform: inst.transform,
            world_bounds,
        });
    }

    let n = active.len();
    let mut trapped_ids = HashSet::new();
    let mut trapped_clusters = Vec::new();
    let mut peeling_order = Vec::with_capacity(n);
    let mut checked_components = 0_usize;

    // Sweep-and-prune over X + union-find: AABB-overlap components in O(N log N + pairs).
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    let mut by_x: Vec<usize> = (0..n).collect();
    by_x.sort_by(|&a, &b| active[a].world_bounds[0][0].total_cmp(&active[b].world_bounds[0][0]));
    for (pos, &i) in by_x.iter().enumerate() {
        check_cancel(cancel)?;
        let max_x = active[i].world_bounds[1][0];
        for &j in &by_x[pos + 1..] {
            if active[j].world_bounds[0][0] > max_x {
                break;
            }
            if aabbs_overlap(active[i].world_bounds, active[j].world_bounds) {
                let (ri, rj) = (find(&mut parent, i), find(&mut parent, j));
                if ri != rj {
                    parent[rj.max(ri)] = rj.min(ri);
                }
            }
        }
    }
    let mut components: Vec<Vec<usize>> = Vec::new();
    let mut comp_of_root: HashMap<usize, usize> = HashMap::new();
    for i in 0..n {
        let r = find(&mut parent, i);
        let ci = *comp_of_root.entry(r).or_insert_with(|| {
            components.push(Vec::new());
            components.len() - 1
        });
        components[ci].push(i);
    }

    let total_multi = components.iter().filter(|c| c.len() > 1).count().max(1);
    if let Some(cb) = progress {
        cb(0, total_multi);
    }

    type ProtoKey = (crate::model::PartId, [i32; 9]);
    let mut proto_cache: HashMap<ProtoKey, (BitGrid3D, [f32; 3], Option<VoxelAabb>)> = HashMap::new();

    for comp in components {
        check_cancel(cancel)?;

        if comp.len() == 1 {
            peeling_order.push(active[comp[0]].id);
            continue;
        }

        checked_components += 1;
        let mut comp_min = [f32::INFINITY; 3];
        for &idx in &comp {
            for (k, min_k) in comp_min.iter_mut().enumerate() {
                *min_k = (*min_k).min(active[idx].world_bounds[0][k]);
            }
        }

        let mut placed = Vec::with_capacity(comp.len());
        let mut tray_dims = [1_usize; 3];
        for &idx in &comp {
            check_cancel(cancel)?;
            let item = &active[idx];
            let rot = rotation_from_transform(&item.transform);
            let mut qrot = [0_i32; 9];
            for (i, q) in qrot.iter_mut().enumerate() {
                *q = (rot[i / 3][i % 3] * 1000.0).round() as i32;
            }
            let key = (item.part_id, qrot);
            if let std::collections::hash_map::Entry::Vacant(e) = proto_cache.entry(key) {
                let (solid, grid_origin, _) =
                    voxelize_mesh_flood_fill(item.mesh, &rot, pitch, [0, 0, 0], false, max_bytes, cancel)?;
                let tight = tight_solid_bounds(&solid);
                e.insert((solid, grid_origin, tight));
            }
            let Some((solid, grid_origin, tight)) = proto_cache.get(&key) else {
                continue;
            };
            let solid = solid.clone();
            let world_origin = [
                grid_origin[0] + item.transform[0][3],
                grid_origin[1] + item.transform[1][3],
                grid_origin[2] + item.transform[2][3],
            ];
            let origin = [
                ((world_origin[0] - comp_min[0]) / pitch).round().max(0.0) as usize,
                ((world_origin[1] - comp_min[1]) / pitch).round().max(0.0) as usize,
                ((world_origin[2] - comp_min[2]) / pitch).round().max(0.0) as usize,
            ];
            let bounds = tight.unwrap_or([[0, 0, 0], [solid.nx, solid.ny, solid.nz]]);
            let world_aabb = [
                [origin[0] + bounds[0][0], origin[1] + bounds[0][1], origin[2] + bounds[0][2]],
                [origin[0] + bounds[1][0], origin[1] + bounds[1][1], origin[2] + bounds[1][2]],
            ];
            for k in 0..3 {
                tray_dims[k] = tray_dims[k].max(origin[k] + [solid.nx, solid.ny, solid.nz][k]);
            }
            placed.push(PlacedSolidVoxel {
                id: item.id,
                solid,
                origin,
                world_aabb,
            });
        }

        let (comp_peel, comp_trapped) =
            verify_peeling_order(tray_dims, &placed, cfg, max_bytes, cancel)?;
        peeling_order.extend(comp_peel);
        if !comp_trapped.is_empty() {
            for &tid in &comp_trapped {
                trapped_ids.insert(tid);
            }
            trapped_clusters.push(comp_trapped);
        }
        if let Some(cb) = progress {
            cb(checked_components, total_multi);
        }
    }

    Ok(InterlockReport {
        trapped_ids,
        trapped_clusters,
        peeling_order,
        checked_components,
    })
}

#[cfg(test)]
#[path = "tests/interlock.rs"]
mod tests;
