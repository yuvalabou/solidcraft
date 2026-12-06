//! Pure-Rust 3D voxelization, Felzenszwalb-Huttenlocher 3D Euclidean Distance Transform (EDT),
//! `u64` bitpacked clearance masks, coarse-first rotation symmetry pruning, local-space `MeshBvh`,
//! and RAM/CPU resource guardrails for 3D nesting.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};

use crate::model::{
    Aabb, RotationConstraint, Transform3x4, TriMesh, aabbs_overlap, transform_point,
    tri_aabb, tri_tri_closest_points, tri_tri_intersect_segment,
};
use crate::{NestCraftError, Result};

const EDT_INF: f32 = 1e15;
const BVH_LEAF_MAX_TRIS: usize = 8;

/// Cooperative cancellation helper for worker loops.
#[inline]
pub fn is_cancelled(cancel: Option<&AtomicBool>) -> bool {
    cancel.is_some_and(|flag| flag.load(Ordering::Relaxed))
}

fn check_cancel(cancel: Option<&AtomicBool>) -> Result<()> {
    if is_cancelled(cancel) {
        Err(NestCraftError::InvalidInput("operation cancelled".to_owned()))
    } else {
        Ok(())
    }
}

/// CPU worker thread budget preset (spares cores so OS & 60 FPS viewport never hang).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CpuBudget {
    /// Use 50% of logical cores (minimum 1).
    Quiet,
    /// Use 75% of logical cores, always leaving at least 2 logical cores free (minimum 1).
    #[default]
    Balanced,
    /// Use all logical cores except 1 (minimum 1).
    Max,
    /// Explicit worker thread count (clamped to `1..=64`).
    Custom(usize),
}

impl CpuBudget {
    /// Resolve the concrete number of worker threads given host logical parallelism.
    pub fn resolve_workers(self) -> usize {
        let cores = std::thread::available_parallelism()
            .map_or(4, |n| n.get())
            .max(1);
        self.resolve_for_cores(cores)
    }

    /// Resolve worker threads for a specified core count (deterministic helper for tests).
    pub fn resolve_for_cores(self, cores: usize) -> usize {
        let cores = cores.max(1);
        match self {
            Self::Quiet => (cores / 2).max(1),
            Self::Balanced => ((cores * 3) / 4).min(cores.saturating_sub(2)).max(1),
            Self::Max => cores.saturating_sub(1).max(1),
            Self::Custom(n) => n.clamp(1, 64),
        }
    }
}

/// Estimated peak memory breakdown (bytes) before allocating voxel/EDT structures.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MemoryEstimate {
    /// Bitgrid + heightmap memory across worker tray instances.
    pub tray_bytes: usize,
    /// Reusable `f32` EDT scratch memory across preprocessing workers.
    pub edt_scratch_bytes: usize,
    /// Packed `u64` orientation mask cache across unique part prototypes.
    pub mask_cache_bytes: usize,
    /// Estimated total peak RAM in bytes.
    pub total_bytes: usize,
}

/// Fallible zero-initialized allocation guarded by `max_bytes` and `Vec::try_reserve_exact`.
pub fn try_alloc_zeroed<T: Copy + Default>(len: usize, max_bytes: Option<usize>) -> Result<Vec<T>> {
    let elem_bytes = std::mem::size_of::<T>();
    let total_bytes = len
        .checked_mul(elem_bytes)
        .ok_or_else(|| NestCraftError::InvalidInput("voxel buffer size overflow".to_owned()))?;
    if let Some(limit) = max_bytes
        && total_bytes > limit
    {
        return Err(NestCraftError::InvalidInput(format!(
            "voxel allocation ({total_bytes} bytes) exceeds memory limit ({limit} bytes)"
        )));
    }
    let mut vec = Vec::new();
    vec.try_reserve_exact(len).map_err(|_| {
        NestCraftError::InvalidInput(format!(
            "out of memory allocating {total_bytes} bytes for voxel buffer"
        ))
    })?;
    vec.resize(len, T::default());
    Ok(vec)
}

/// Estimate peak memory (bytes) for 3D voxel nesting before allocating.
///
/// `unique_part_boxes` contains `(part_local_dims_mm, orientation_count)` for each unique `PartId`.
pub fn estimate_voxel_memory_bytes(
    tray_dims: [usize; 3],
    unique_part_boxes: &[([f32; 3], usize)],
    resolution_mm: f32,
    max_clearance_mm: f32,
    workers: usize,
) -> MemoryEstimate {
    let pitch = resolution_mm.clamp(0.25, 10.0);
    let workers = workers.max(1);

    let nx = tray_dims[0].max(1);
    let ny = tray_dims[1].max(1);
    let nz = tray_dims[2].max(1);
    let words_x = nx.div_ceil(64);
    let single_tray_bytes = words_x
        .saturating_mul(ny)
        .saturating_mul(nz)
        .saturating_mul(8);
    let heightmap_bytes = nx.saturating_mul(ny).saturating_mul(2);
    // Solid + clearance tray per worker + 1 shared base_tray.
    let tray_bytes = single_tray_bytes
        .saturating_mul(2 * workers + 1)
        .saturating_add(heightmap_bytes.saturating_mul(workers + 1));

    let pad = (max_clearance_mm.max(0.0) / pitch).ceil() as usize + 2;
    let mut max_part_voxels: usize = 0;
    let mut mask_cache_bytes: usize = 0;

    for &(dims, orient_count) in unique_part_boxes {
        let px = ((dims[0].max(pitch) / pitch).ceil() as usize).saturating_add(2 * pad);
        let py = ((dims[1].max(pitch) / pitch).ceil() as usize).saturating_add(2 * pad);
        let pz = ((dims[2].max(pitch) / pitch).ceil() as usize).saturating_add(2 * pad);
        let voxels = px.saturating_mul(py).saturating_mul(pz);
        max_part_voxels = max_part_voxels.max(voxels);

        let mask_words = px.div_ceil(64).saturating_mul(py).saturating_mul(pz);
        // solid_mask + clearance_mask per orientation.
        let one_orient_bytes = mask_words.saturating_mul(16);
        mask_cache_bytes = mask_cache_bytes.saturating_add(one_orient_bytes.saturating_mul(orient_count.max(1)));
    }

    // f32 distance field + work arrays per worker during preprocessing (released after packing).
    let edt_workers = workers.min(unique_part_boxes.len().max(1));
    let edt_scratch_bytes = max_part_voxels
        .saturating_mul(std::mem::size_of::<f32>())
        .saturating_mul(edt_workers);

    let total_bytes = tray_bytes.saturating_add(edt_scratch_bytes.saturating_add(mask_cache_bytes));
    MemoryEstimate {
        tray_bytes,
        edt_scratch_bytes,
        mask_cache_bytes,
        total_bytes,
    }
}

/// Auto-fit the finest `resolution_mm >= requested_res_mm` (up to `4.0 mm`) whose estimated
/// peak RAM stays within `max_memory_bytes`.
pub fn auto_fit_resolution_mm(
    tray_span_mm: [f32; 3],
    unique_part_boxes: &[([f32; 3], usize)],
    requested_res_mm: f32,
    max_clearance_mm: f32,
    workers: usize,
    max_memory_bytes: usize,
) -> f32 {
    let mut res = requested_res_mm.clamp(0.5, 4.0);
    for _ in 0..32 {
        let dims = [
            (tray_span_mm[0].max(1.0) / res).ceil() as usize,
            (tray_span_mm[1].max(1.0) / res).ceil() as usize,
            (tray_span_mm[2].max(1.0) / res).ceil() as usize,
        ];
        let est = estimate_voxel_memory_bytes(dims, unique_part_boxes, res, max_clearance_mm, workers);
        if est.total_bytes <= max_memory_bytes || res >= 4.0 {
            return res;
        }
        res = (res + 0.1).min(4.0);
    }
    res
}

/// Bitpacked 3D binary voxel grid (`u64` words along X for fast bitwise `&` / `|` probing).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BitGrid3D {
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub words_x: usize,
    pub words: Vec<u64>,
}

impl BitGrid3D {
    /// Allocate an empty `BitGrid3D` with optional memory-budget check.
    pub fn new(nx: usize, ny: usize, nz: usize, max_bytes: Option<usize>) -> Result<Self> {
        let nx = nx.max(1);
        let ny = ny.max(1);
        let nz = nz.max(1);
        let words_x = nx.div_ceil(64);
        let total_words = words_x
            .checked_mul(ny)
            .and_then(|v| v.checked_mul(nz))
            .ok_or_else(|| NestCraftError::InvalidInput("3D bitgrid dimension overflow".to_owned()))?;
        let words = try_alloc_zeroed::<u64>(total_words, max_bytes)?;
        Ok(Self {
            nx,
            ny,
            nz,
            words_x,
            words,
        })
    }

    /// Memory consumed by the `words` backing buffer in bytes.
    pub fn byte_len(&self) -> usize {
        self.words.len().saturating_mul(std::mem::size_of::<u64>())
    }

    /// Clear all voxels to `0`.
    pub fn clear_all(&mut self) {
        self.words.fill(0);
    }

    /// Read voxel occupancy at `(x, y, z)`. Returns `false` if out of bounds.
    #[inline]
    pub fn get(&self, x: usize, y: usize, z: usize) -> bool {
        if x >= self.nx || y >= self.ny || z >= self.nz {
            return false;
        }
        let idx = (z * self.ny + y) * self.words_x + (x >> 6);
        self.words.get(idx).is_some_and(|w| (w >> (x & 63)) & 1 != 0)
    }

    /// Set voxel `(x, y, z)` to `1`. No-op if out of bounds.
    #[inline]
    pub fn set(&mut self, x: usize, y: usize, z: usize) {
        if x >= self.nx || y >= self.ny || z >= self.nz {
            return;
        }
        let idx = (z * self.ny + y) * self.words_x + (x >> 6);
        if let Some(w) = self.words.get_mut(idx) {
            *w |= 1_u64 << (x & 63);
        }
    }

    /// Clear voxel `(x, y, z)` to `0`. No-op if out of bounds.
    #[inline]
    pub fn clear(&mut self, x: usize, y: usize, z: usize) {
        if x >= self.nx || y >= self.ny || z >= self.nz {
            return;
        }
        let idx = (z * self.ny + y) * self.words_x + (x >> 6);
        if let Some(w) = self.words.get_mut(idx) {
            *w &= !(1_u64 << (x & 63));
        }
    }

    /// Total number of `1` bits in the grid.
    pub fn count_ones(&self) -> usize {
        self.words.iter().map(|w| w.count_ones() as usize).sum()
    }

    /// Fast 64-bit FNV-1a hash of dimensions and packed bits (for symmetry pruning).
    pub fn hash64(&self) -> u64 {
        let mut h = 0xcbf29ce484222325_u64;
        for v in [self.nx as u64, self.ny as u64, self.nz as u64] {
            h ^= v;
            h = h.wrapping_mul(0x100000001b3);
        }
        for &w in &self.words {
            h ^= w;
            h = h.wrapping_mul(0x100000001b3);
        }
        h
    }

    /// Return `true` if `mask` placed at `(ox, oy, oz)` goes out of bounds or shares any `1` bit with `self`.
    pub fn overlaps_at(&self, mask: &BitGrid3D, ox: usize, oy: usize, oz: usize) -> bool {
        if ox + mask.nx > self.nx || oy + mask.ny > self.ny || oz + mask.nz > self.nz {
            return true;
        }
        let word_off = ox >> 6;
        let bit_shift = (ox & 63) as u32;
        for iz in 0..mask.nz {
            let sz_off = (oz + iz) * self.ny;
            let mz_off = iz * mask.ny;
            for iy in 0..mask.ny {
                let s_row = (sz_off + oy + iy) * self.words_x + word_off;
                let m_row = (mz_off + iy) * mask.words_x;
                for wx in 0..mask.words_x {
                    let mw = mask.words[m_row + wx];
                    if mw == 0 {
                        continue;
                    }
                    let lo = mw << bit_shift;
                    if (self.words[s_row + wx] & lo) != 0 {
                        return true;
                    }
                    if bit_shift != 0 {
                        let hi = mw >> (64 - bit_shift);
                        if hi != 0 && word_off + wx + 1 < self.words_x && (self.words[s_row + wx + 1] & hi) != 0 {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }

    /// OR-stamp `mask` into `self` at `(ox, oy, oz)`.
    pub fn stamp_at(&mut self, mask: &BitGrid3D, ox: usize, oy: usize, oz: usize) {
        if ox + mask.nx > self.nx || oy + mask.ny > self.ny || oz + mask.nz > self.nz {
            return;
        }
        let word_off = ox >> 6;
        let bit_shift = (ox & 63) as u32;
        for iz in 0..mask.nz {
            let sz_off = (oz + iz) * self.ny;
            let mz_off = iz * mask.ny;
            for iy in 0..mask.ny {
                let s_row = (sz_off + oy + iy) * self.words_x + word_off;
                let m_row = (mz_off + iy) * mask.words_x;
                for wx in 0..mask.words_x {
                    let mw = mask.words[m_row + wx];
                    if mw == 0 {
                        continue;
                    }
                    self.words[s_row + wx] |= mw << bit_shift;
                    if bit_shift != 0 {
                        let hi = mw >> (64 - bit_shift);
                        if hi != 0 && word_off + wx + 1 < self.words_x {
                            self.words[s_row + wx + 1] |= hi;
                        }
                    }
                }
            }
        }
    }

    /// Clear `mask`'s `1` bits from `self` at `(ox, oy, oz)` (for Ruin-and-Recreate un-placement).
    pub fn unstamp_at(&mut self, mask: &BitGrid3D, ox: usize, oy: usize, oz: usize) {
        if ox + mask.nx > self.nx || oy + mask.ny > self.ny || oz + mask.nz > self.nz {
            return;
        }
        let word_off = ox >> 6;
        let bit_shift = (ox & 63) as u32;
        for iz in 0..mask.nz {
            let sz_off = (oz + iz) * self.ny;
            let mz_off = iz * mask.ny;
            for iy in 0..mask.ny {
                let s_row = (sz_off + oy + iy) * self.words_x + word_off;
                let m_row = (mz_off + iy) * mask.words_x;
                for wx in 0..mask.words_x {
                    let mw = mask.words[m_row + wx];
                    if mw == 0 {
                        continue;
                    }
                    self.words[s_row + wx] &= !(mw << bit_shift);
                    if bit_shift != 0 {
                        let hi = mw >> (64 - bit_shift);
                        if hi != 0 && word_off + wx + 1 < self.words_x {
                            self.words[s_row + wx + 1] &= !hi;
                        }
                    }
                }
            }
        }
    }

    /// OR-stamp `mask` into `self` at a signed offset, clipping anything outside `self`.
    ///
    /// Word-level equivalent of a bit-by-bit stamp: each source word is split across at most two
    /// destination words.
    pub fn stamp_at_signed(&mut self, mask: &BitGrid3D, ox: isize, oy: isize, oz: isize) {
        let clip = |o: isize, tray: usize, m: usize| -> (usize, usize) {
            let lo = o.checked_neg().unwrap_or(isize::MAX).max(0) as usize;
            let hi = (tray as isize).saturating_sub(o).clamp(0, m as isize) as usize;
            (lo, hi)
        };
        let (z0, z1) = clip(oz, self.nz, mask.nz);
        let (y0, y1) = clip(oy, self.ny, mask.ny);
        let (x0, x1) = clip(ox, self.nx, mask.nx);
        if x0 >= x1 || y0 >= y1 || z0 >= z1 {
            return;
        }
        for iz in z0..z1 {
            let tz = (oz + iz as isize) as usize;
            for iy in y0..y1 {
                let ty = (oy + iy as isize) as usize;
                let s_row = (tz * self.ny + ty) * self.words_x;
                let m_row = (iz * mask.ny + iy) * mask.words_x;
                for wx in (x0 >> 6)..=((x1 - 1) >> 6) {
                    let base = wx * 64;
                    let mw = mask.words[m_row + wx]
                        & bit_range_mask(x0.saturating_sub(base).min(64), x1.saturating_sub(base).min(64));
                    if mw == 0 {
                        continue;
                    }
                    let pos = ox + base as isize;
                    let word = pos.div_euclid(64);
                    let shift = pos.rem_euclid(64) as u32;
                    let (lo, hi) = split_shift(mw, shift);
                    for (w, bits) in [(word, lo), (word + 1, hi)] {
                        if bits != 0
                            && w >= 0
                            && (w as usize) < self.words_x
                            && let Some(dst) = self.words.get_mut(s_row + w as usize)
                        {
                            *dst |= bits;
                        }
                    }
                }
            }
        }
    }

    /// Score floor, wall, and neighbor-voxel contact for `mask` placed at `(ox, oy, oz)`.
    pub fn contact_score_at(&self, mask: &BitGrid3D, ox: usize, oy: usize, oz: usize) -> u32 {
        if ox + mask.nx > self.nx || oy + mask.ny > self.ny || oz + mask.nz > self.nz {
            return 0;
        }
        let mut score = 0_u32;
        if ox == 0 || ox + mask.nx == self.nx {
            score += (mask.ny * mask.nz) as u32;
        }
        if oy == 0 || oy + mask.ny == self.ny {
            score += (mask.nx * mask.nz) as u32;
        }
        let word_off = ox >> 6;
        let bit_shift = (ox & 63) as u32;

        for iz in 0..mask.nz {
            let z = oz + iz;
            let mz_off = iz * mask.ny;
            for iy in 0..mask.ny {
                let y = oy + iy;
                let m_row = (mz_off + iy) * mask.words_x;
                for wx in 0..mask.words_x {
                    let mw = mask.words[m_row + wx];
                    if mw == 0 {
                        continue;
                    }
                    if z == 0 {
                        score += mw.count_ones() * 2;
                    } else {
                        let below_row = ((z - 1) * self.ny + y) * self.words_x + word_off + wx;
                        score += (self.words[below_row] & (mw << bit_shift)).count_ones() * 2;
                        if bit_shift != 0 {
                            let hi = mw >> (64 - bit_shift);
                            if hi != 0 && word_off + wx + 1 < self.words_x {
                                score += (self.words[below_row + 1] & hi).count_ones() * 2;
                            }
                        }
                    }
                    let lo = mw << bit_shift;
                    let hi = if bit_shift != 0 && word_off + wx + 1 < self.words_x {
                        mw >> (64 - bit_shift)
                    } else {
                        0
                    };
                    if y > 0 {
                        let ym_row = (z * self.ny + (y - 1)) * self.words_x + word_off + wx;
                        score += (self.words[ym_row] & lo).count_ones();
                        if hi != 0 {
                            score += (self.words[ym_row + 1] & hi).count_ones();
                        }
                    }
                    if y + 1 < self.ny {
                        let yp_row = (z * self.ny + (y + 1)) * self.words_x + word_off + wx;
                        score += (self.words[yp_row] & lo).count_ones();
                        if hi != 0 {
                            score += (self.words[yp_row + 1] & hi).count_ones();
                        }
                    }
                }
            }
        }
        score
    }
}

/// Mask with bits `[lo, hi)` set (`lo <= hi <= 64`).
#[inline]
fn bit_range_mask(lo: usize, hi: usize) -> u64 {
    if hi <= lo {
        return 0;
    }
    let upper = if hi >= 64 { !0_u64 } else { (1_u64 << hi) - 1 };
    let lower = if lo == 0 { 0 } else { (1_u64 << lo) - 1 };
    upper & !lower
}

/// Split `mw` shifted left by `bit_shift` (`0..64`) into `(low_word_part, carry_into_next_word)`.
#[inline]
fn split_shift(mw: u64, bit_shift: u32) -> (u64, u64) {
    if bit_shift == 0 {
        (mw, 0)
    } else {
        (mw << bit_shift, mw >> (64 - bit_shift))
    }
}

/// For each X column in `[x_lo, x_hi)` of row `y`, call `emit(x, top_z + 1)` for columns that have
/// at least one occupied voxel. Scans Z top-down 64 columns at a time.
fn column_tops(grid: &BitGrid3D, y: usize, x_lo: usize, x_hi: usize, mut emit: impl FnMut(usize, usize)) {
    if x_lo >= x_hi || y >= grid.ny {
        return;
    }
    for wx in (x_lo >> 6)..=((x_hi - 1) >> 6) {
        let base = wx * 64;
        let mut remaining = bit_range_mask(x_lo.saturating_sub(base).min(64), x_hi.saturating_sub(base).min(64));
        for z in (0..grid.nz).rev() {
            if remaining == 0 {
                break;
            }
            let hit = grid.words[(z * grid.ny + y) * grid.words_x + wx] & remaining;
            let mut bits = hit;
            while bits != 0 {
                let b = bits.trailing_zeros() as usize;
                bits &= bits - 1;
                emit(base + b, z + 1);
            }
            remaining &= !hit;
        }
    }
}

/// 2D XY heightmap (`heights[y * nx + x] = max_occupied_z + 1`, `0` = empty column).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HeightMap2D {
    pub nx: usize,
    pub ny: usize,
    pub heights: Vec<u16>,
}

impl HeightMap2D {
    /// Allocate an empty heightmap.
    pub fn new(nx: usize, ny: usize, max_bytes: Option<usize>) -> Result<Self> {
        let nx = nx.max(1);
        let ny = ny.max(1);
        let len = nx
            .checked_mul(ny)
            .ok_or_else(|| NestCraftError::InvalidInput("heightmap size overflow".to_owned()))?;
        let heights = try_alloc_zeroed::<u16>(len, max_bytes)?;
        Ok(Self { nx, ny, heights })
    }

    /// Reset all column heights to `0`.
    pub fn clear(&mut self) {
        self.heights.fill(0);
    }

    /// Update column heights after stamping `mask` at `(ox, oy, oz)`.
    pub fn update_from_stamp(&mut self, mask: &BitGrid3D, ox: usize, oy: usize, oz: usize) {
        let x_end = mask.nx.min(self.nx.saturating_sub(ox));
        let y_end = mask.ny.min(self.ny.saturating_sub(oy));
        for iy in 0..y_end {
            let row_off = (oy + iy) * self.nx + ox;
            let heights = &mut self.heights;
            column_tops(mask, iy, 0, x_end, |ix, top| {
                let h = u16::try_from(oz + top).unwrap_or(u16::MAX);
                if h > heights[row_off + ix] {
                    heights[row_off + ix] = h;
                }
            });
        }
    }

    /// Recompute exact column heights from a `BitGrid3D` (used after Ruin-and-Recreate un-stamping).
    pub fn rebuild_from_grid(&mut self, grid: &BitGrid3D) {
        self.heights.fill(0);
        self.rebuild_rect_from_grid(grid, 0, 0, self.nx, self.ny);
    }

    /// Recompute exact column heights inside `[x0..x1, y0..y1]` from `grid` (fast localized Ruin-and-Recreate update).
    pub fn rebuild_rect_from_grid(
        &mut self,
        grid: &BitGrid3D,
        x0: usize,
        y0: usize,
        x1: usize,
        y1: usize,
    ) {
        let x_lo = x0.min(self.nx).min(grid.nx);
        let y_lo = y0.min(self.ny).min(grid.ny);
        let x_hi = x1.min(self.nx).min(grid.nx);
        let y_hi = y1.min(self.ny).min(grid.ny);
        if x_lo >= x_hi || y_lo >= y_hi {
            return;
        }
        for y in y_lo..y_hi {
            let row = y * self.nx;
            self.heights[row + x_lo..row + x_hi].fill(0);
            let heights = &mut self.heights;
            column_tops(grid, y, x_lo, x_hi, |x, top| {
                heights[row + x] = u16::try_from(top).unwrap_or(u16::MAX);
            });
        }
    }

    /// Return the maximum column height inside rectangle `[ox..ox+w, oy..oy+d]`.
    pub fn max_height_in_rect(&self, ox: usize, oy: usize, w: usize, d: usize) -> usize {
        let x_end = ox.saturating_add(w).min(self.nx);
        let y_end = oy.saturating_add(d).min(self.ny);
        let mut best = 0_u16;
        for y in oy..y_end {
            let row = y * self.nx;
            for x in ox..x_end {
                best = best.max(self.heights[row + x]);
            }
        }
        usize::from(best)
    }
}

/// Reusable 3D inclusion-exclusion prefix sum (summed-volume table) over `u32` cell values.
///
/// Shared by thermal density analysis and the nest3d coarse thermal grid.
#[derive(Debug, Clone, Default)]
pub(crate) struct PrefixSum3D {
    sx: usize,
    sy: usize,
    buf: Vec<u32>,
}

impl PrefixSum3D {
    /// Build a table for an `nx * ny * nz` grid from `get(x, y, z)`.
    pub(crate) fn from_fn(nx: usize, ny: usize, nz: usize, get: impl Fn(usize, usize, usize) -> u32) -> Self {
        let mut s = Self::default();
        s.rebuild(nx, ny, nz, get);
        s
    }

    /// Rebuild in place, reusing the allocation.
    pub(crate) fn rebuild(&mut self, nx: usize, ny: usize, nz: usize, get: impl Fn(usize, usize, usize) -> u32) {
        self.sx = nx + 1;
        self.sy = ny + 1;
        let needed = self.sx * self.sy * (nz + 1);
        self.buf.clear();
        self.buf.resize(needed, 0);
        let (sx, sy) = (self.sx, self.sy);
        let p = |x: usize, y: usize, z: usize| (z * sy + y) * sx + x;
        for z in 0..nz {
            for y in 0..ny {
                for x in 0..nx {
                    let sum = get(x, y, z)
                        + self.buf[p(x, y + 1, z + 1)]
                        + self.buf[p(x + 1, y, z + 1)]
                        + self.buf[p(x + 1, y + 1, z)]
                        - self.buf[p(x, y, z + 1)]
                        - self.buf[p(x, y + 1, z)]
                        - self.buf[p(x + 1, y, z)]
                        + self.buf[p(x, y, z)];
                    self.buf[p(x + 1, y + 1, z + 1)] = sum;
                }
            }
        }
    }

    /// Sum over the half-open box `[x0, x1) x [y0, y1) x [z0, z1)`.
    #[inline]
    pub(crate) fn box_sum(&self, x0: usize, y0: usize, z0: usize, x1: usize, y1: usize, z1: usize) -> u32 {
        let p = |x: usize, y: usize, z: usize| self.buf[(z * self.sy + y) * self.sx + x];
        p(x1, y1, z1) + p(x0, y0, z1) + p(x0, y1, z0) + p(x1, y0, z0)
            - p(x0, y1, z1)
            - p(x1, y0, z1)
            - p(x1, y1, z0)
            - p(x0, y0, z0)
    }
}

/// Exact 13-axis SAT triangle-vs-axis-aligned-box overlap test (`center`, cubic `half_extent`).
pub fn tri_overlaps_voxel_box(a: [f32; 3], b: [f32; 3], c: [f32; 3], center: [f32; 3], half: f32) -> bool {
    tri_overlaps_aabb(a, b, c, center, [half; 3])
}

/// Exact 13-axis SAT triangle-vs-axis-aligned-box overlap test with per-axis half extents.
pub fn tri_overlaps_aabb(a: [f32; 3], b: [f32; 3], c: [f32; 3], center: [f32; 3], half: [f32; 3]) -> bool {
    TriSat::new(a, b, c).overlaps(center, half)
}

/// Triangle with edge vectors, plane normal and bounds precomputed for repeated SAT box tests.
struct TriSat {
    v: [[f32; 3]; 3],
    edges: [[f32; 3]; 3],
    normal: [f32; 3],
    lo: [f32; 3],
    hi: [f32; 3],
}

impl TriSat {
    fn new(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> Self {
        let e0 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let e1 = [c[0] - b[0], c[1] - b[1], c[2] - b[2]];
        let e2 = [a[0] - c[0], a[1] - c[1], a[2] - c[2]];
        let normal = [
            e0[1] * e1[2] - e0[2] * e1[1],
            e0[2] * e1[0] - e0[0] * e1[2],
            e0[0] * e1[1] - e0[1] * e1[0],
        ];
        let mut lo = [0.0; 3];
        let mut hi = [0.0; 3];
        for k in 0..3 {
            lo[k] = a[k].min(b[k]).min(c[k]);
            hi[k] = a[k].max(b[k]).max(c[k]);
        }
        Self {
            v: [a, b, c],
            edges: [e0, e1, e2],
            normal,
            lo,
            hi,
        }
    }

    fn overlaps(&self, center: [f32; 3], half: [f32; 3]) -> bool {
        const SAT_EPS: f32 = 1e-5;
        // 1. Box face normals (X, Y, Z) via the precomputed triangle bounds.
        for k in 0..3 {
            if self.lo[k] - center[k] > half[k] + SAT_EPS || self.hi[k] - center[k] < -half[k] - SAT_EPS {
                return false;
            }
        }
        let rel = |p: [f32; 3]| [p[0] - center[0], p[1] - center[1], p[2] - center[2]];
        let (v0, v1, v2) = (rel(self.v[0]), rel(self.v[1]), rel(self.v[2]));

        // 2. 9 edge cross-product axes
        for e in &self.edges {
            if !sat_axis_test(0.0, -e[2], e[1], v0, v1, v2, half)
                || !sat_axis_test(e[2], 0.0, -e[0], v0, v1, v2, half)
                || !sat_axis_test(-e[1], e[0], 0.0, v0, v1, v2, half)
            {
                return false;
            }
        }

        // 3. Triangle plane normal
        let n = self.normal;
        let d = n[0] * v0[0] + n[1] * v0[1] + n[2] * v0[2];
        let r = half[0] * n[0].abs() + half[1] * n[1].abs() + half[2] * n[2].abs();
        d.abs() <= r + 1e-6
    }
}

#[inline]
fn sat_axis_test(ax: f32, ay: f32, az: f32, v0: [f32; 3], v1: [f32; 3], v2: [f32; 3], half: [f32; 3]) -> bool {
    let p0 = ax * v0[0] + ay * v0[1] + az * v0[2];
    let p1 = ax * v1[0] + ay * v1[1] + az * v1[2];
    let p2 = ax * v2[0] + ay * v2[1] + az * v2[2];
    let r = half[0] * ax.abs() + half[1] * ay.abs() + half[2] * az.abs() + 1e-6;
    let lo = p0.min(p1).min(p2);
    let hi = p0.max(p1).max(p2);
    lo <= r && hi >= -r
}

#[inline]
fn rotate_vec3(rot: &[[f32; 3]; 3], p: [f32; 3]) -> [f32; 3] {
    [
        rot[0][0] * p[0] + rot[0][1] * p[1] + rot[0][2] * p[2],
        rot[1][0] * p[0] + rot[1][1] * p[1] + rot[1][2] * p[2],
        rot[2][0] * p[0] + rot[2][1] * p[1] + rot[2][2] * p[2],
    ]
}

/// Conservatively voxelize `mesh` under rotation `rot` using surface triangle-AABB rasterization
/// + bounded 6-connected exterior flood-fill (safe on flipped normals and non-manifold/leaky STLs).
///
/// Returns `(solid_mask_with_pad, grid_origin_mm, rotated_dims_mm)`.
pub fn voxelize_mesh_flood_fill(
    mesh: &TriMesh,
    rot: &[[f32; 3]; 3],
    pitch: f32,
    pad_voxels: [usize; 3],
    fill_open_cavities: bool,
    max_bytes: Option<usize>,
    cancel: Option<&AtomicBool>,
) -> Result<(BitGrid3D, [f32; 3], [f32; 3])> {
    let pitch = pitch.clamp(0.1, 20.0);
    let (surface, rmin, dims_mm) = rasterize_mesh_surface(mesh, rot, pitch, 1, max_bytes, cancel)?;
    let (wnx, wny, wnz) = (surface.nx, surface.ny, surface.nz);
    let (inner_nx, inner_ny, inner_nz) = (wnx - 2, wny - 2, wnz - 2);

    // 6-connected exterior scanline flood-fill starting from (0, 0, 0).
    let mut visited = BitGrid3D::new(wnx, wny, wnz, max_bytes)?;
    flood_exterior_scanline(&surface, &mut visited, cancel)?;

    let solid_nx = inner_nx + 2 * pad_voxels[0];
    let solid_ny = inner_ny + 2 * pad_voxels[1];
    let solid_nz = inner_nz + 2 * pad_voxels[2];
    let mut solid = BitGrid3D::new(solid_nx, solid_ny, solid_nz, max_bytes)?;

    // Word-level copy of `(surface | !visited)` from inner `[1..=inner]` into `solid` at `pad_voxels`.
    let px = pad_voxels[0];
    for iz in 0..inner_nz {
        let src_z = (iz + 1) * surface.ny;
        let dst_z = (pad_voxels[2] + iz) * solid.ny;
        for iy in 0..inner_ny {
            let src_row = (src_z + iy + 1) * surface.words_x;
            let dst_row = (dst_z + pad_voxels[1] + iy) * solid.words_x;
            let x_lo = 1_usize;
            let x_hi = 1 + inner_nx;
            for wx in (x_lo >> 6)..=((x_hi - 1) >> 6) {
                let base = wx * 64;
                let valid = bit_range_mask(
                    x_lo.saturating_sub(base).min(64),
                    x_hi.saturating_sub(base).min(64),
                );
                let bits = (surface.words[src_row + wx] | !visited.words[src_row + wx]) & valid;
                if bits == 0 {
                    continue;
                }
                let dst_pos = px as isize + (base as isize - 1);
                let dst_word = dst_pos.div_euclid(64);
                let shift = dst_pos.rem_euclid(64) as u32;
                let (lo, hi) = split_shift(bits, shift);
                if lo != 0 && dst_word >= 0 && (dst_word as usize) < solid.words_x {
                    solid.words[dst_row + dst_word as usize] |= lo;
                }
                if hi != 0 && dst_word + 1 >= 0 && ((dst_word + 1) as usize) < solid.words_x {
                    solid.words[dst_row + (dst_word + 1) as usize] |= hi;
                }
            }
        }
    }

    if fill_open_cavities {
        fill_pocket_spans(&mut solid, pad_voxels, [inner_nx, inner_ny, inner_nz], max_bytes)?;
    }

    let origin = [
        rmin[0] - (pad_voxels[0] as f32) * pitch,
        rmin[1] - (pad_voxels[1] as f32) * pitch,
        rmin[2] - (pad_voxels[2] as f32) * pitch,
    ];
    Ok((solid, origin, dims_mm))
}

/// Rotate `mesh` by `rot`, then SAT-rasterize its surface into a `BitGrid3D` with `pad` empty voxels
/// on every side. Returns `(grid, rotated_min_corner_mm, rotated_dims_mm)`; voxel `(pad, pad, pad)`
/// has its minimum corner at `rotated_min_corner_mm`.
fn rasterize_mesh_surface(
    mesh: &TriMesh,
    rot: &[[f32; 3]; 3],
    pitch: f32,
    pad: usize,
    max_bytes: Option<usize>,
    cancel: Option<&AtomicBool>,
) -> Result<(BitGrid3D, [f32; 3], [f32; 3])> {
    let mut rmin = [f32::INFINITY; 3];
    let mut rmax = [f32::NEG_INFINITY; 3];
    let mut rot_verts = Vec::new();
    rot_verts
        .try_reserve_exact(mesh.positions.len())
        .map_err(|_| NestCraftError::InvalidInput("out of memory rotating mesh vertices".to_owned()))?;
    for &p in &mesh.positions {
        let rp = rotate_vec3(rot, p);
        for k in 0..3 {
            rmin[k] = rmin[k].min(rp[k]);
            rmax[k] = rmax[k].max(rp[k]);
        }
        rot_verts.push(rp);
    }
    let dims_mm = [
        (rmax[0] - rmin[0]).max(0.0),
        (rmax[1] - rmin[1]).max(0.0),
        (rmax[2] - rmin[2]).max(0.0),
    ];
    let inner = dims_mm.map(|d| ((d / pitch - 1e-4).ceil().max(1.0)) as usize);
    let mut grid = BitGrid3D::new(inner[0] + 2 * pad, inner[1] + 2 * pad, inner[2] + 2 * pad, max_bytes)?;
    let half = pitch * 0.5;

    for (tri_idx, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
        if (tri_idx & 1023) == 0 {
            check_cancel(cancel)?;
        }
        let (Some(&a), Some(&b), Some(&c)) = (
            rot_verts.get(i0 as usize),
            rot_verts.get(i1 as usize),
            rot_verts.get(i2 as usize),
        ) else {
            continue;
        };
        let tri = TriSat::new(a, b, c);
        let mut lo = [0_usize; 3];
        let mut hi = [0_usize; 3];
        for k in 0..3 {
            lo[k] = (((tri.lo[k] - rmin[k]) / pitch).floor().max(0.0) as usize).min(inner[k] - 1);
            hi[k] = (((tri.hi[k] - rmin[k]) / pitch).floor().max(0.0) as usize).min(inner[k] - 1);
        }
        // Fast path: a triangle strictly inside one voxel needs no SAT test.
        let eps = pitch * 1e-3;
        if lo == hi
            && (0..3).all(|k| {
                let cell_lo = rmin[k] + lo[k] as f32 * pitch;
                tri.lo[k] - cell_lo > eps && cell_lo + pitch - tri.hi[k] > eps
            })
        {
            grid.set(lo[0] + pad, lo[1] + pad, lo[2] + pad);
            continue;
        }
        for iz in lo[2]..=hi[2] {
            let cz = rmin[2] + (iz as f32 + 0.5) * pitch;
            for iy in lo[1]..=hi[1] {
                let cy = rmin[1] + (iy as f32 + 0.5) * pitch;
                for ix in lo[0]..=hi[0] {
                    let gx = ix + pad;
                    let gy = iy + pad;
                    let gz = iz + pad;
                    if grid.get(gx, gy, gz) {
                        continue;
                    }
                    let cx = rmin[0] + (ix as f32 + 0.5) * pitch;
                    if tri.overlaps([cx, cy, cz], [half; 3]) {
                        grid.set(gx, gy, gz);
                    }
                }
            }
        }
    }
    Ok((grid, rmin, dims_mm))
}

/// Mark every air voxel reachable from `(0, 0, 0)` through 6-connected non-surface voxels
/// using an X-scanline flood fill (dramatically fewer queue ops than per-voxel BFS).
fn flood_exterior_scanline(
    surface: &BitGrid3D,
    visited: &mut BitGrid3D,
    cancel: Option<&AtomicBool>,
) -> Result<()> {
    let (wnx, wny, wnz) = (surface.nx, surface.ny, surface.nz);
    let words_x = surface.words_x;
    let mut stack: Vec<(usize, usize, usize)> = Vec::with_capacity(1024);
    if !surface.get(0, 0, 0) {
        stack.push((0, 0, 0));
    }
    let mut pops = 0_usize;

    while let Some((sx, y, z)) = stack.pop() {
        pops += 1;
        if (pops & 1023) == 0 {
            check_cancel(cancel)?;
        }
        let row = (z * wny + y) * words_x;
        let is_open = |x: usize, vis: &BitGrid3D| -> bool {
            let idx = row + (x >> 6);
            ((surface.words[idx] | vis.words[idx]) >> (x & 63)) & 1 == 0
        };
        if !is_open(sx, visited) {
            continue;
        }
        // Expand contiguous open X-span [x_lo..=x_hi].
        let mut x_lo = sx;
        while x_lo > 0 && is_open(x_lo - 1, visited) {
            x_lo -= 1;
        }
        let mut x_hi = sx;
        while x_hi + 1 < wnx && is_open(x_hi + 1, visited) {
            x_hi += 1;
        }
        // Mark [x_lo..=x_hi] visited at word level.
        let (w_lo, w_hi) = (x_lo >> 6, x_hi >> 6);
        for wi in w_lo..=w_hi {
            let b0 = if wi == w_lo { x_lo & 63 } else { 0 };
            let b1 = if wi == w_hi { (x_hi & 63) + 1 } else { 64 };
            visited.words[row + wi] |= bit_range_mask(b0, b1);
        }

        // Seed adjacent Y and Z rows for each open sub-run in [x_lo..=x_hi].
        let mut seed_row = |ny: usize, nz: usize| {
            let nrow = (nz * wny + ny) * words_x;
            let mut in_run = false;
            for wi in w_lo..=w_hi {
                let base = wi * 64;
                let b0 = if wi == w_lo { x_lo & 63 } else { 0 };
                let b1 = if wi == w_hi { (x_hi & 63) + 1 } else { 64 };
                let mask = bit_range_mask(b0, b1);
                let open = !(surface.words[nrow + wi] | visited.words[nrow + wi]) & mask;
                if open == 0 {
                    in_run = false;
                    continue;
                }
                if open == mask {
                    if !in_run {
                        stack.push((base + b0, ny, nz));
                        in_run = true;
                    }
                    continue;
                }
                let mut bx = b0;
                while bx < b1 {
                    if (open >> bx) & 1 != 0 {
                        if !in_run {
                            stack.push((base + bx, ny, nz));
                            in_run = true;
                        }
                    } else {
                        in_run = false;
                    }
                    bx += 1;
                }
            }
        };

        if y > 0 {
            seed_row(y - 1, z);
        }
        if y + 1 < wny {
            seed_row(y + 1, z);
        }
        if z > 0 {
            seed_row(y, z - 1);
        }
        if z + 1 < wnz {
            seed_row(y, z + 1);
        }
    }
    Ok(())
}

/// Close open cavities/pockets/through-holes (voxels enclosed on >= 2 of 3 cardinal axes).
fn fill_pocket_spans(
    solid: &mut BitGrid3D,
    pad: [usize; 3],
    inner: [usize; 3],
    max_bytes: Option<usize>,
) -> Result<()> {
    let [inx, iny, inz] = inner;
    let total = inx
        .checked_mul(iny)
        .and_then(|v| v.checked_mul(inz))
        .ok_or_else(|| NestCraftError::InvalidInput("cavity closure size overflow".to_owned()))?;
    let mut votes = try_alloc_zeroed::<u8>(total, max_bytes)?;

    // X-spans
    for iz in 0..inz {
        for iy in 0..iny {
            let mut first = None;
            let mut last = 0_usize;
            for ix in 0..inx {
                if solid.get(pad[0] + ix, pad[1] + iy, pad[2] + iz) {
                    if first.is_none() {
                        first = Some(ix);
                    }
                    last = ix;
                }
            }
            if let Some(lo) = first {
                for ix in lo..=last {
                    votes[(iz * iny + iy) * inx + ix] += 1;
                }
            }
        }
    }
    // Y-spans
    for iz in 0..inz {
        for ix in 0..inx {
            let mut first = None;
            let mut last = 0_usize;
            for iy in 0..iny {
                if solid.get(pad[0] + ix, pad[1] + iy, pad[2] + iz) {
                    if first.is_none() {
                        first = Some(iy);
                    }
                    last = iy;
                }
            }
            if let Some(lo) = first {
                for iy in lo..=last {
                    votes[(iz * iny + iy) * inx + ix] += 1;
                }
            }
        }
    }
    // Z-spans
    for iy in 0..iny {
        for ix in 0..inx {
            let mut first = None;
            let mut last = 0_usize;
            for iz in 0..inz {
                if solid.get(pad[0] + ix, pad[1] + iy, pad[2] + iz) {
                    if first.is_none() {
                        first = Some(iz);
                    }
                    last = iz;
                }
            }
            if let Some(lo) = first {
                for iz in lo..=last {
                    votes[(iz * iny + iy) * inx + ix] += 1;
                }
            }
        }
    }

    for iz in 0..inz {
        for iy in 0..iny {
            for ix in 0..inx {
                if votes[(iz * iny + iy) * inx + ix] >= 2 {
                    solid.set(pad[0] + ix, pad[1] + iy, pad[2] + iz);
                }
            }
        }
    }
    Ok(())
}

/// Reusable thread-local scratch buffers for $O(N)$ Felzenszwalb-Huttenlocher 3D EDT.
#[derive(Debug, Default)]
pub struct EdtScratch {
    pub dist: Vec<f32>,
    f: Vec<f32>,
    v: Vec<usize>,
    z: Vec<f32>,
}

impl EdtScratch {
    fn prepare(&mut self, total_voxels: usize, max_axis: usize, max_bytes: Option<usize>) -> Result<()> {
        let total_bytes = total_voxels
            .checked_mul(std::mem::size_of::<f32>())
            .ok_or_else(|| NestCraftError::InvalidInput("EDT scratch overflow".to_owned()))?;
        if let Some(limit) = max_bytes
            && total_bytes > limit
        {
            return Err(NestCraftError::InvalidInput(format!(
                "EDT scratch ({total_bytes} bytes) exceeds memory limit ({limit} bytes)"
            )));
        }
        if self.dist.len() < total_voxels {
            self.dist
                .try_reserve_exact(total_voxels - self.dist.len())
                .map_err(|_| NestCraftError::InvalidInput("out of memory for EDT field".to_owned()))?;
        }
        self.dist.resize(total_voxels, EDT_INF);

        if self.f.len() < max_axis {
            self.f.resize(max_axis, 0.0);
        }
        if self.v.len() < max_axis {
            self.v.resize(max_axis, 0);
        }
        if self.z.len() < max_axis + 1 {
            self.z.resize(max_axis + 1, 0.0);
        }
        Ok(())
    }
}

/// 1D squared Euclidean distance transform via Felzenszwalb-Huttenlocher parabolic lower envelope.
pub(crate) fn edt_1d_into(f: &[f32], n: usize, scale_sq: f32, v: &mut [usize], z: &mut [f32], out_fn: impl FnMut(usize, f32)) {
    let mut write_out = out_fn;
    if n == 0 {
        return;
    }
    let scale = scale_sq.max(1e-8);
    let mut k = 0_usize;
    v[0] = 0;
    z[0] = -EDT_INF;
    z[1] = EDT_INF;

    for q in 1..n {
        let fq = f[q];
        if fq >= EDT_INF * 0.5 {
            continue;
        }
        let qf = q as f32;
        loop {
            let vk = v[k];
            let fvk = f[vk];
            if fvk >= EDT_INF * 0.5 {
                v[k] = q;
                break;
            }
            let vkf = vk as f32;
            let s = ((fq + scale * qf * qf) - (fvk + scale * vkf * vkf)) / (2.0 * scale * (qf - vkf));
            if s <= z[k] {
                if k == 0 {
                    v[0] = q;
                    break;
                }
                k -= 1;
            } else {
                k += 1;
                v[k] = q;
                z[k] = s;
                z[k + 1] = EDT_INF;
                break;
            }
        }
    }

    if f[v[0]] >= EDT_INF * 0.5 {
        for q in 0..n {
            write_out(q, EDT_INF);
        }
        return;
    }

    let mut idx = 0_usize;
    for q in 0..n {
        let qf = q as f32;
        while z[idx + 1] < qf {
            idx += 1;
        }
        let dq = qf - (v[idx] as f32);
        let val = scale * dq * dq + f[v[idx]];
        write_out(q, val.min(EDT_INF));
    }
}

/// Compute squared anisotropic 3D Euclidean distance transform of `solid` into `scratch.dist`.
///
/// Pass `scale_sq = [1.0, 1.0, (r_xy / r_z).powi(2)]` to measure distance normalized to XY voxel units.
pub fn edt_3d_squared(
    solid: &BitGrid3D,
    scale_sq: [f32; 3],
    scratch: &mut EdtScratch,
    max_bytes: Option<usize>,
    cancel: Option<&AtomicBool>,
) -> Result<()> {
    let nx = solid.nx;
    let ny = solid.ny;
    let nz = solid.nz;
    let total = nx
        .checked_mul(ny)
        .and_then(|v| v.checked_mul(nz))
        .ok_or_else(|| NestCraftError::InvalidInput("3D EDT size overflow".to_owned()))?;
    let max_axis = nx.max(ny).max(nz);
    scratch.prepare(total, max_axis, max_bytes)?;

    // Initialize binary grid & run X pass (word-level, skipping completely empty rows).
    for z in 0..nz {
        if (z & 15) == 0 {
            check_cancel(cancel)?;
        }
        for y in 0..ny {
            let row = (z * ny + y) * nx;
            let s_row = (z * ny + y) * solid.words_x;
            let mut any_solid = false;
            for wx in 0..solid.words_x {
                if solid.words[s_row + wx] != 0 {
                    any_solid = true;
                    break;
                }
            }
            if !any_solid {
                scratch.dist[row..row + nx].fill(EDT_INF);
                continue;
            }
            for wx in 0..solid.words_x {
                let w = solid.words[s_row + wx];
                let base = wx * 64;
                let end = (base + 64).min(nx);
                if w == 0 {
                    scratch.f[base..end].fill(EDT_INF);
                } else {
                    for x in base..end {
                        scratch.f[x] = if (w >> (x - base)) & 1 != 0 { 0.0 } else { EDT_INF };
                    }
                }
            }
            edt_1d_into(&scratch.f, nx, scale_sq[0], &mut scratch.v, &mut scratch.z, |x, val| {
                scratch.dist[row + x] = val;
            });
        }
    }

    // Y pass
    for z in 0..nz {
        if (z & 15) == 0 {
            check_cancel(cancel)?;
        }
        for x in 0..nx {
            let z_off = z * ny * nx + x;
            for y in 0..ny {
                scratch.f[y] = scratch.dist[z_off + y * nx];
            }
            edt_1d_into(&scratch.f, ny, scale_sq[1], &mut scratch.v, &mut scratch.z, |y, val| {
                scratch.dist[z_off + y * nx] = val;
            });
        }
    }

    // Z pass
    let plane = nx * ny;
    for y in 0..ny {
        if (y & 15) == 0 {
            check_cancel(cancel)?;
        }
        for x in 0..nx {
            let xy_off = y * nx + x;
            for z in 0..nz {
                scratch.f[z] = scratch.dist[z * plane + xy_off];
            }
            edt_1d_into(&scratch.f, nz, scale_sq[2], &mut scratch.v, &mut scratch.z, |z, val| {
                scratch.dist[z * plane + xy_off] = val;
            });
        }
    }

    Ok(())
}

/// Dilate `solid` into an ellipsoidal/spherical clearance mask (`radius_xy_voxels`, `radius_z_voxels`).
pub fn dilate_clearance_mask(
    solid: &BitGrid3D,
    radius_xy_voxels: f32,
    radius_z_voxels: f32,
    scratch: &mut EdtScratch,
    max_bytes: Option<usize>,
    cancel: Option<&AtomicBool>,
) -> Result<BitGrid3D> {
    if radius_xy_voxels <= 0.0 || radius_z_voxels <= 0.0 || (radius_xy_voxels < 0.9999 && radius_z_voxels < 0.9999) {
        return Ok(solid.clone());
    }
    let z_ratio = radius_xy_voxels / radius_z_voxels;
    edt_3d_squared(
        solid,
        [1.0, 1.0, z_ratio * z_ratio],
        scratch,
        max_bytes,
        cancel,
    )?;

    let thresh = radius_xy_voxels * radius_xy_voxels + 1e-4;
    let mut out = BitGrid3D::new(solid.nx, solid.ny, solid.nz, max_bytes)?;
    for z in 0..solid.nz {
        for y in 0..solid.ny {
            let row = (z * solid.ny + y) * solid.nx;
            let out_row = (z * solid.ny + y) * out.words_x;
            for wx in 0..out.words_x {
                let base = wx * 64;
                let end = (base + 64).min(solid.nx);
                let mut word = 0_u64;
                for x in base..end {
                    if scratch.dist[row + x] <= thresh {
                        word |= 1_u64 << (x - base);
                    }
                }
                out.words[out_row + wx] = word;
            }
        }
    }
    Ok(out)
}

/// Smoothly compute half-clearance `r_p` (mm) from part solid volume (`min_gap/2 ..= max_gap/2`).
pub fn adaptive_part_half_clearance_mm(volume_mm3: f64, min_gap_mm: f32, max_gap_mm: f32) -> f32 {
    let lo = min_gap_mm.max(0.0);
    let hi = max_gap_mm.max(lo);
    const VOL_SMALL: f64 = 5_000.0;
    const VOL_LARGE: f64 = 100_000.0;
    let t = ((volume_mm3 - VOL_SMALL) / (VOL_LARGE - VOL_SMALL)).clamp(0.0, 1.0) as f32;
    0.5 * (lo + t * (hi - lo))
}

/// XY tilt angular step for 3D candidate orientations (`0° (Locked)` disables X/Y tilting).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum XyRotationStep {
    /// 0° — X/Y orientation locked to current part pose.
    Locked0,
    /// 180° flips only (upright + upside-down).
    Deg180,
    /// 90° steps (6 cardinal face-down directions).
    #[default]
    Deg90,
    /// 45° steps (cardinal + 45° X/Y tilted candidates).
    Deg45,
    /// 30° steps (cardinal + 30°/60° X/Y tilted candidates).
    Deg30,
}

impl XyRotationStep {
    pub fn slider_index(self) -> usize {
        match self {
            Self::Locked0 => 0,
            Self::Deg180 => 1,
            Self::Deg90 => 2,
            Self::Deg45 => 3,
            Self::Deg30 => 4,
        }
    }

    pub fn from_slider_index(idx: usize) -> Self {
        match idx {
            0 => Self::Locked0,
            1 => Self::Deg180,
            2 => Self::Deg90,
            3 => Self::Deg45,
            _ => Self::Deg30,
        }
    }

    pub fn deg(self) -> u16 {
        match self {
            Self::Locked0 => 0,
            Self::Deg180 => 180,
            Self::Deg90 => 90,
            Self::Deg45 => 45,
            Self::Deg30 => 30,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Locked0 => "0° (Locked)",
            Self::Deg180 => "180°",
            Self::Deg90 => "90°",
            Self::Deg45 => "45°",
            Self::Deg30 => "30°",
        }
    }

    pub fn base_tilt_count(self) -> usize {
        match self {
            Self::Locked0 => 1,
            Self::Deg180 => 2,
            Self::Deg90 => 6,
            Self::Deg45 => 10,
            Self::Deg30 => 14,
        }
    }
}

/// Z-axis yaw angular step for 3D candidate orientations (`0° (Locked)` disables Z rotation).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ZRotationStep {
    /// 0° — Z rotation locked to current part pose.
    Locked0,
    /// 180° steps (2 candidates).
    Deg180,
    /// 90° steps (4 candidates).
    Deg90,
    /// 45° steps (8 candidates).
    #[default]
    Deg45,
    /// 30° steps (12 candidates).
    Deg30,
    /// 15° steps (24 candidates).
    Deg15,
}

impl ZRotationStep {
    pub fn slider_index(self) -> usize {
        match self {
            Self::Locked0 => 0,
            Self::Deg180 => 1,
            Self::Deg90 => 2,
            Self::Deg45 => 3,
            Self::Deg30 => 4,
            Self::Deg15 => 5,
        }
    }

    pub fn from_slider_index(idx: usize) -> Self {
        match idx {
            0 => Self::Locked0,
            1 => Self::Deg180,
            2 => Self::Deg90,
            3 => Self::Deg45,
            4 => Self::Deg30,
            _ => Self::Deg15,
        }
    }

    pub fn deg(self) -> u16 {
        match self {
            Self::Locked0 => 0,
            Self::Deg180 => 180,
            Self::Deg90 => 90,
            Self::Deg45 => 45,
            Self::Deg30 => 30,
            Self::Deg15 => 15,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Locked0 => "0° (Locked)",
            Self::Deg180 => "180°",
            Self::Deg90 => "90°",
            Self::Deg45 => "45°",
            Self::Deg30 => "30°",
            Self::Deg15 => "15°",
        }
    }

    pub fn yaw_count(self) -> usize {
        match self {
            Self::Locked0 => 1,
            Self::Deg180 => 2,
            Self::Deg90 => 4,
            Self::Deg45 => 8,
            Self::Deg30 => 12,
            Self::Deg15 => 24,
        }
    }
}

/// Estimated candidate orientation count for RAM budgeting given `constraint`, `xy_step`, and `z_step`.
pub fn estimated_orientation_count(
    constraint: RotationConstraint,
    xy_step: XyRotationStep,
    z_step: ZRotationStep,
) -> usize {
    let (eff_xy, eff_z) = match constraint {
        RotationConstraint::Fixed => (XyRotationStep::Locked0, ZRotationStep::Locked0),
        RotationConstraint::ZOnly => (XyRotationStep::Locked0, z_step),
        RotationConstraint::Free => (xy_step, z_step),
    };
    if eff_xy == XyRotationStep::Locked0 {
        return eff_z.yaw_count();
    }
    let cardinals = if eff_xy == XyRotationStep::Deg180 { 2 } else { 6 };
    let cardinal_z = match eff_z {
        ZRotationStep::Locked0 => 1,
        ZRotationStep::Deg180 => 2,
        ZRotationStep::Deg90 => 4,
        ZRotationStep::Deg45 => 8,
        ZRotationStep::Deg30 | ZRotationStep::Deg15 => 12,
    };
    let extra_tilts = match eff_xy {
        XyRotationStep::Deg45 => 4,
        XyRotationStep::Deg30 => 8,
        _ => 0,
    };
    let tilted_z = match eff_z {
        ZRotationStep::Locked0 => 1,
        ZRotationStep::Deg180 => 2,
        ZRotationStep::Deg90 | ZRotationStep::Deg45 => 4,
        ZRotationStep::Deg30 | ZRotationStep::Deg15 => 6,
    };
    cardinals * cardinal_z + extra_tilts * tilted_z
}

fn mat3_mul(a: &[[f32; 3]; 3], b: &[[f32; 3]; 3]) -> [[f32; 3]; 3] {
    let mut out = [[0.0_f32; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    out
}

#[inline]
fn sin_cos_deg_clean(deg: f32) -> (f32, f32) {
    let (mut s, mut c) = deg.to_radians().sin_cos();
    for target in [-1.0_f32, 0.0, 1.0] {
        if (s - target).abs() < 1e-6 {
            s = target;
        }
        if (c - target).abs() < 1e-6 {
            c = target;
        }
    }
    (s, c)
}

fn rot_z_deg(deg: f32) -> [[f32; 3]; 3] {
    let (s, c) = sin_cos_deg_clean(deg);
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}

fn rot_x_deg(deg: f32) -> [[f32; 3]; 3] {
    let (s, c) = sin_cos_deg_clean(deg);
    [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
}

fn rot_y_deg(deg: f32) -> [[f32; 3]; 3] {
    let (s, c) = sin_cos_deg_clean(deg);
    [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
}

/// Extract the orthonormal 3×3 rotation matrix from a rigid `Transform3x4` (normalizing columns).
pub fn rotation_from_transform(tf: &Transform3x4) -> [[f32; 3]; 3] {
    let mut c0 = [tf[0][0], tf[1][0], tf[2][0]];
    let mut c1 = [tf[0][1], tf[1][1], tf[2][1]];
    let len0 = (c0[0] * c0[0] + c0[1] * c0[1] + c0[2] * c0[2]).sqrt();
    if len0 > 1e-8 {
        c0 = [c0[0] / len0, c0[1] / len0, c0[2] / len0];
    } else {
        c0 = [1.0, 0.0, 0.0];
    }
    let dot01 = c0[0] * c1[0] + c0[1] * c1[1] + c0[2] * c1[2];
    c1 = [c1[0] - dot01 * c0[0], c1[1] - dot01 * c0[1], c1[2] - dot01 * c0[2]];
    let len1 = (c1[0] * c1[0] + c1[1] * c1[1] + c1[2] * c1[2]).sqrt();
    if len1 > 1e-8 {
        c1 = [c1[0] / len1, c1[1] / len1, c1[2] / len1];
    } else {
        c1 = [0.0, 1.0, 0.0];
    }
    let c2 = [
        c0[1] * c1[2] - c0[2] * c1[1],
        c0[2] * c1[0] - c0[0] * c1[2],
        c0[0] * c1[1] - c0[1] * c1[0],
    ];
    [
        [c0[0], c1[0], c2[0]],
        [c0[1], c1[1], c2[1]],
        [c0[2], c1[2], c2[2]],
    ]
}

/// Compute a right-handed PCA principal-axis alignment rotation for `mesh` (3×3 Jacobi eigensolver).
pub fn compute_pca_rotation(mesh: &TriMesh) -> [[f32; 3]; 3] {
    if mesh.positions.len() < 3 {
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    let inv_n = 1.0 / (mesh.positions.len() as f64);
    let mut mean = [0.0_f64; 3];
    for p in &mesh.positions {
        mean[0] += f64::from(p[0]);
        mean[1] += f64::from(p[1]);
        mean[2] += f64::from(p[2]);
    }
    mean[0] *= inv_n;
    mean[1] *= inv_n;
    mean[2] *= inv_n;

    let mut cov = [[0.0_f64; 3]; 3];
    for p in &mesh.positions {
        let d = [
            f64::from(p[0]) - mean[0],
            f64::from(p[1]) - mean[1],
            f64::from(p[2]) - mean[2],
        ];
        for r in 0..3 {
            for c in 0..3 {
                cov[r][c] += d[r] * d[c];
            }
        }
    }

    let mut v = [[1.0_f64, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..24 {
        let mut p_idx = 0;
        let mut q_idx = 1;
        let mut max_off = cov[0][1].abs();
        for (a, b) in [(0, 2), (1, 2)] {
            if cov[a][b].abs() > max_off {
                max_off = cov[a][b].abs();
                p_idx = a;
                q_idx = b;
            }
        }
        if max_off < 1e-12 {
            break;
        }
        let app = cov[p_idx][p_idx];
        let aqq = cov[q_idx][q_idx];
        let apq = cov[p_idx][q_idx];
        let tau = (aqq - app) / (2.0 * apq);
        let t = if tau >= 0.0 {
            1.0 / (tau + (1.0 + tau * tau).sqrt())
        } else {
            -1.0 / (-tau + (1.0 + tau * tau).sqrt())
        };
        let c = 1.0 / (1.0 + t * t).sqrt();
        let s = t * c;

        cov[p_idx][p_idx] = app - t * apq;
        cov[q_idx][q_idx] = aqq + t * apq;
        cov[p_idx][q_idx] = 0.0;
        cov[q_idx][p_idx] = 0.0;
        let r = 3 - p_idx - q_idx;
        let arp = cov[r][p_idx];
        let arq = cov[r][q_idx];
        cov[r][p_idx] = c * arp - s * arq;
        cov[p_idx][r] = cov[r][p_idx];
        cov[r][q_idx] = s * arp + c * arq;
        cov[q_idx][r] = cov[r][q_idx];
        for row in &mut v {
            let vrp = row[p_idx];
            let vrq = row[q_idx];
            row[p_idx] = c * vrp - s * vrq;
            row[q_idx] = s * vrp + c * vrq;
        }
    }

    // Sort eigenvectors descending by eigenvalue so principal axis aligns with X, smallest with Z.
    let mut order = [0_usize, 1, 2];
    order.sort_by(|&a, &b| cov[b][b].total_cmp(&cov[a][a]));
    let e0 = [v[0][order[0]], v[1][order[0]], v[2][order[0]]];
    let e1 = [v[0][order[1]], v[1][order[1]], v[2][order[1]]];
    let e2 = [
        e0[1] * e1[2] - e0[2] * e1[1],
        e0[2] * e1[0] - e0[0] * e1[2],
        e0[0] * e1[1] - e0[1] * e1[0],
    ];
    // Transpose (rows = principal axes) rotates mesh into principal frame.
    [
        [e0[0] as f32, e0[1] as f32, e0[2] as f32],
        [e1[0] as f32, e1[1] as f32, e1[2] as f32],
        [e2[0] as f32, e2[1] as f32, e2[2] as f32],
    ]
}

fn octahedral_rotations() -> Vec<[[f32; 3]; 3]> {
    let base_up = [
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        rot_x_deg(180.0),
        rot_x_deg(90.0),
        rot_x_deg(-90.0),
        rot_y_deg(90.0),
        rot_y_deg(-90.0),
    ];
    let mut out = Vec::with_capacity(24);
    for b in &base_up {
        for k in 0..4 {
            out.push(mat3_mul(&rot_z_deg((k as f32) * 90.0), b));
        }
    }
    out
}

/// Generate candidate 3×3 orientation matrices respecting `constraint`, `(xy_step, z_step)`,
/// and optional PCA pre-alignment.
pub fn generate_candidate_rotations(
    mesh: &TriMesh,
    base_rot: [[f32; 3]; 3],
    constraint: RotationConstraint,
    xy_step: XyRotationStep,
    z_step: ZRotationStep,
    use_pca_prealign: bool,
) -> Vec<[[f32; 3]; 3]> {
    let (eff_xy, eff_z) = match constraint {
        RotationConstraint::Fixed => (XyRotationStep::Locked0, ZRotationStep::Locked0),
        RotationConstraint::ZOnly => (XyRotationStep::Locked0, z_step),
        RotationConstraint::Free => (xy_step, z_step),
    };

    if eff_xy == XyRotationStep::Locked0 {
        let count = eff_z.yaw_count();
        if count <= 1 {
            return vec![base_rot];
        }
        let step = 360.0 / (count as f32);
        return (0..count)
            .map(|i| mat3_mul(&rot_z_deg((i as f32) * step), &base_rot))
            .collect();
    }

    let cardinal_tilts: Vec<[[f32; 3]; 3]> = if eff_xy == XyRotationStep::Deg180 {
        vec![
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            rot_x_deg(180.0),
        ]
    } else {
        vec![
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            rot_x_deg(180.0),
            rot_x_deg(90.0),
            rot_x_deg(-90.0),
            rot_y_deg(90.0),
            rot_y_deg(-90.0),
        ]
    };

    let extra_tilts: Vec<[[f32; 3]; 3]> = match eff_xy {
        XyRotationStep::Deg45 => vec![
            rot_x_deg(45.0),
            rot_y_deg(45.0),
            rot_x_deg(-45.0),
            rot_y_deg(-45.0),
        ],
        XyRotationStep::Deg30 => vec![
            rot_x_deg(30.0),
            rot_y_deg(30.0),
            rot_x_deg(-30.0),
            rot_y_deg(-30.0),
            rot_x_deg(60.0),
            rot_y_deg(60.0),
            rot_x_deg(-60.0),
            rot_y_deg(-60.0),
        ],
        _ => Vec::new(),
    };

    let cardinal_z = match eff_z {
        ZRotationStep::Locked0 => 1,
        ZRotationStep::Deg180 => 2,
        ZRotationStep::Deg90 => 4,
        ZRotationStep::Deg45 => 8,
        ZRotationStep::Deg30 | ZRotationStep::Deg15 => 12,
    };
    let tilted_z = match eff_z {
        ZRotationStep::Locked0 => 1,
        ZRotationStep::Deg180 => 2,
        ZRotationStep::Deg90 | ZRotationStep::Deg45 => 4,
        ZRotationStep::Deg30 | ZRotationStep::Deg15 => 6,
    };

    let mut rots = Vec::with_capacity(
        cardinal_tilts.len() * cardinal_z + extra_tilts.len() * tilted_z,
    );

    if eff_z == ZRotationStep::Locked0 {
        // Z rotation is locked: preserve `base_rot` yaw on every tilt, keeping `base_rot` first.
        for tilt in &cardinal_tilts {
            rots.push(mat3_mul(tilt, &base_rot));
        }
        for tilt in &extra_tilts {
            rots.push(mat3_mul(tilt, &base_rot));
        }
        return rots;
    }

    let z_step_card = 360.0 / (cardinal_z as f32);
    for tilt in &cardinal_tilts {
        for k in 0..cardinal_z {
            let rz = rot_z_deg((k as f32) * z_step_card);
            let r = if eff_xy == XyRotationStep::Deg180 {
                mat3_mul(&mat3_mul(&rz, tilt), &base_rot)
            } else {
                mat3_mul(&rz, tilt)
            };
            rots.push(r);
        }
    }

    if !extra_tilts.is_empty() {
        let z_step_tilt = 360.0 / (tilted_z as f32);
        for tilt in &extra_tilts {
            for k in 0..tilted_z {
                rots.push(mat3_mul(&rot_z_deg((k as f32) * z_step_tilt), tilt));
            }
        }
    }

    if use_pca_prealign && eff_xy != XyRotationStep::Deg180 {
        let pca = compute_pca_rotation(mesh);
        let mut pca_oct = octahedral_rotations()
            .into_iter()
            .map(|r| mat3_mul(&r, &pca))
            .collect::<Vec<_>>();
        pca_oct.extend(rots);
        pca_oct
    } else {
        rots
    }
}

fn rotated_mesh_dims(mesh: &TriMesh, rot: &[[f32; 3]; 3]) -> [f32; 3] {
    let mut lo = [f32::INFINITY; 3];
    let mut hi = [f32::NEG_INFINITY; 3];
    for &p in &mesh.positions {
        let rp = rotate_vec3(rot, p);
        for k in 0..3 {
            lo[k] = lo[k].min(rp[k]);
            hi[k] = hi[k].max(rp[k]);
        }
    }
    [
        (hi[0] - lo[0]).max(0.0),
        (hi[1] - lo[1]).max(0.0),
        (hi[2] - lo[2]).max(0.0),
    ]
}

fn coarse_surface_signature(
    mesh: &TriMesh,
    rot: &[[f32; 3]; 3],
    coarse_pitch_mm: f32,
    max_bytes: Option<usize>,
) -> Result<(BitGrid3D, [f32; 3])> {
    let pitch = coarse_pitch_mm.clamp(1.0, 12.0);
    let (grid, _, dims) = rasterize_mesh_surface(mesh, rot, pitch, 0, max_bytes, None)?;
    Ok((grid, dims))
}

/// Deduplicate candidate rotations by coarse voxel bitpattern (`3–4 mm` pitch) and sort
/// surviving orientations by `(height_z, footprint_xy)` ascending.
pub fn prune_symmetric_rotations(
    mesh: &TriMesh,
    candidates: &[[[f32; 3]; 3]],
    coarse_pitch_mm: f32,
    max_bytes: Option<usize>,
    cancel: Option<&AtomicBool>,
) -> Result<Vec<[[f32; 3]; 3]>> {
    let mut seen: HashMap<u64, Vec<BitGrid3D>> = HashMap::new();
    let mut surviving: Vec<([[f32; 3]; 3], [f32; 3])> = Vec::new();

    for (idx, rot) in candidates.iter().enumerate() {
        if (idx & 7) == 0 {
            check_cancel(cancel)?;
        }
        let (sig_grid, dims) = coarse_surface_signature(mesh, rot, coarse_pitch_mm, max_bytes)?;
        let h = sig_grid.hash64();
        let bucket = seen.entry(h).or_default();
        if bucket.iter().any(|existing| existing == &sig_grid) {
            continue;
        }
        bucket.push(sig_grid);
        surviving.push((*rot, dims));
    }

    surviving.sort_by(|a, b| {
        let za = a.1[2];
        let zb = b.1[2];
        za.total_cmp(&zb)
            .then_with(|| (a.1[0] * a.1[1]).total_cmp(&(b.1[0] * b.1[1])))
    });
    Ok(surviving.into_iter().map(|(rot, _)| rot).collect())
}

/// Precomputed voxelized representation for one `(PartPrototype, orientation)`.
#[derive(Debug, Clone)]
pub struct PartOrientationMask {
    pub rotation: [[f32; 3]; 3],
    pub grid_origin_mm: [f32; 3],
    pub rotated_dims_mm: [f32; 3],
    pub solid_mask: BitGrid3D,
    pub clearance_mask: BitGrid3D,
}

/// Configuration for building a prototype's orientation mask catalog.
#[derive(Debug, Clone, Copy)]
pub struct PartVoxelConfig {
    pub resolution_mm: f32,
    pub half_clearance_xy_mm: f32,
    pub half_clearance_z_mm: f32,
    pub fill_open_cavities: bool,
    pub coarse_prune_pitch_mm: f32,
    pub max_memory_bytes: Option<usize>,
}

/// Build the symmetry-pruned orientation mask catalog for a single prototype using one reusable `EdtScratch`.
pub fn build_part_orientation_catalog(
    mesh: &TriMesh,
    candidates: &[[[f32; 3]; 3]],
    cfg: PartVoxelConfig,
    cancel: Option<&AtomicBool>,
) -> Result<Vec<PartOrientationMask>> {
    let pitch = cfg.resolution_mm.clamp(0.25, 10.0);
    let pruned = prune_symmetric_rotations(
        mesh,
        candidates,
        cfg.coarse_prune_pitch_mm.max(pitch * 2.0),
        cfg.max_memory_bytes,
        cancel,
    )?;

    // Tight dilation keeps narrow cavities accessible; Stage 3/collision.rs verify exact clearance.
    let rad_xy_vox = if cfg.half_clearance_xy_mm > 0.0 {
        cfg.half_clearance_xy_mm / pitch + 0.35
    } else {
        0.0
    };
    let rad_z_vox = if cfg.half_clearance_z_mm > 0.0 {
        cfg.half_clearance_z_mm / pitch + 0.35
    } else {
        0.0
    };
    let pad_xy = rad_xy_vox.ceil() as usize;
    let pad_z = rad_z_vox.ceil() as usize;
    let pad = [pad_xy, pad_xy, pad_z];

    let mut scratch = EdtScratch::default();
    let mut catalog = Vec::with_capacity(pruned.len());
    for rot in pruned {
        check_cancel(cancel)?;
        let (solid_mask, grid_origin_mm, rotated_dims_mm) = voxelize_mesh_flood_fill(
            mesh,
            &rot,
            pitch,
            pad,
            cfg.fill_open_cavities,
            cfg.max_memory_bytes,
            cancel,
        )?;
        let clearance_mask = dilate_clearance_mask(
            &solid_mask,
            rad_xy_vox,
            rad_z_vox,
            &mut scratch,
            cfg.max_memory_bytes,
            cancel,
        )?;
        catalog.push(PartOrientationMask {
            rotation: rot,
            grid_origin_mm,
            rotated_dims_mm: if rotated_dims_mm == [0.0; 3] {
                rotated_mesh_dims(mesh, &rot)
            } else {
                rotated_dims_mm
            },
            solid_mask,
            clearance_mask,
        });
    }
    Ok(catalog)
}

#[derive(Debug, Clone)]
struct BvhNode {
    bounds: Aabb,
    left_or_first: u32,
    count_or_right: u32,
    is_leaf: bool,
}

/// Pure-Rust local-space AABB-BVH built once per unique `PartPrototype` for fast Stage 3 compaction.
#[derive(Debug, Clone)]
pub struct MeshBvh {
    nodes: Vec<BvhNode>,
    tri_order: Vec<u32>,
}

impl MeshBvh {
    /// Build a local-space AABB-BVH over `mesh.indices`.
    pub fn build(mesh: &TriMesh) -> Self {
        let n = mesh.indices.len();
        let mut tri_order: Vec<u32> = (0..n as u32).collect();
        let mut tri_bounds = Vec::with_capacity(n);
        let mut centroids = Vec::with_capacity(n);
        for &[i0, i1, i2] in &mesh.indices {
            let a = mesh.positions[i0 as usize];
            let b = mesh.positions[i1 as usize];
            let c = mesh.positions[i2 as usize];
            let lo = [a[0].min(b[0]).min(c[0]), a[1].min(b[1]).min(c[1]), a[2].min(b[2]).min(c[2])];
            let hi = [a[0].max(b[0]).max(c[0]), a[1].max(b[1]).max(c[1]), a[2].max(b[2]).max(c[2])];
            tri_bounds.push([lo, hi]);
            centroids.push([
                (a[0] + b[0] + c[0]) / 3.0,
                (a[1] + b[1] + c[1]) / 3.0,
                (a[2] + b[2] + c[2]) / 3.0,
            ]);
        }

        let mut nodes = Vec::with_capacity((n / 4).max(1) * 2);
        if !tri_order.is_empty() {
            build_bvh_rec(&mut nodes, &mut tri_order, 0, n, &tri_bounds, &centroids);
        }
        Self { nodes, tri_order }
    }

    /// Collect indices of triangles whose local bounds overlap `local_aabb` into `out_tris`.
    /// `stack` is reusable scratch.
    pub fn query_aabb(&self, local_aabb: Aabb, stack: &mut Vec<u32>, out_tris: &mut Vec<u32>) {
        stack.clear();
        if self.nodes.is_empty() {
            return;
        }
        stack.push(0);
        while let Some(idx) = stack.pop() {
            let node = &self.nodes[idx as usize];
            if aabb_min_dist_sq(node.bounds, local_aabb) > 0.0 {
                continue;
            }
            if node.is_leaf {
                let start = node.left_or_first as usize;
                out_tris.extend_from_slice(&self.tri_order[start..start + node.count_or_right as usize]);
            } else {
                stack.push(node.left_or_first);
                stack.push(node.count_or_right);
            }
        }
    }

    /// Cast a local-space ray `(origin + t * dir)` against `mesh` and return the closest hit
    /// `(t, tri_index)` within `[t_min, t_max]`, optionally skipping `exclude_tri`.
    pub fn raycast(
        &self,
        mesh: &TriMesh,
        origin: [f32; 3],
        dir: [f32; 3],
        t_min: f32,
        t_max: f32,
        exclude_tri: Option<usize>,
    ) -> Option<(f32, usize)> {
        if self.nodes.is_empty()
            || !t_min.is_finite()
            || !t_max.is_finite()
            || t_min > t_max
            || !origin.iter().all(|v| v.is_finite())
            || !dir.iter().all(|v| v.is_finite())
        {
            return None;
        }
        let dir_len_sq = dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2];
        if dir_len_sq <= 1e-18 {
            return None;
        }

        let mut best_t = t_max;
        let mut best_tri: Option<usize> = None;
        let mut stack: Vec<u32> = Vec::with_capacity(64);
        ray_aabb_t(origin, dir, self.nodes[0].bounds, t_min, best_t)?;
        stack.push(0);

        while let Some(idx) = stack.pop() {
            let Some(node) = self.nodes.get(idx as usize) else {
                continue;
            };
            if node.is_leaf {
                let start = node.left_or_first as usize;
                let end = start.saturating_add(node.count_or_right as usize).min(self.tri_order.len());
                for &tri_u32 in &self.tri_order[start..end] {
                    let tri_i = tri_u32 as usize;
                    if exclude_tri == Some(tri_i) {
                        continue;
                    }
                    let Some(&[i0, i1, i2]) = mesh.indices.get(tri_i) else {
                        continue;
                    };
                    let (Some(&a), Some(&b), Some(&c)) = (
                        mesh.positions.get(i0 as usize),
                        mesh.positions.get(i1 as usize),
                        mesh.positions.get(i2 as usize),
                    ) else {
                        continue;
                    };
                    if let Some(t) = ray_tri_hit(origin, dir, a, b, c)
                        && t >= t_min
                        && t < best_t
                    {
                        best_t = t;
                        best_tri = Some(tri_i);
                    }
                }
            } else {
                let l_idx = node.left_or_first;
                let r_idx = node.count_or_right;
                let tl = self
                    .nodes
                    .get(l_idx as usize)
                    .and_then(|n| ray_aabb_t(origin, dir, n.bounds, t_min, best_t));
                let tr = self
                    .nodes
                    .get(r_idx as usize)
                    .and_then(|n| ray_aabb_t(origin, dir, n.bounds, t_min, best_t));
                match (tl, tr) {
                    (Some(a), Some(b)) => {
                        if a <= b {
                            stack.push(r_idx);
                            stack.push(l_idx);
                        } else {
                            stack.push(l_idx);
                            stack.push(r_idx);
                        }
                    }
                    (Some(_), None) => stack.push(l_idx),
                    (None, Some(_)) => stack.push(r_idx),
                    (None, None) => {}
                }
            }
        }

        best_tri.map(|tri_i| (best_t, tri_i))
    }

    /// Find the closest surface points `(point_a_world, point_b_world, dist_mm)` between `mesh_a`
    /// and `mesh_b` under world transforms `tf_a` and `tf_b`, pruning branches farther than `max_dist_mm`.
    pub fn min_distance_between(
        bvh_a: &Self,
        mesh_a: &TriMesh,
        tf_a: &Transform3x4,
        bvh_b: &Self,
        mesh_b: &TriMesh,
        tf_b: &Transform3x4,
        max_dist_mm: f32,
    ) -> Option<([f32; 3], [f32; 3], f32)> {
        if bvh_a.nodes.is_empty() || bvh_b.nodes.is_empty() {
            return None;
        }
        let mut best_d2 = max_dist_mm.max(0.0) * max_dist_mm.max(0.0) + 1e-6;
        let mut best_pts: Option<([f32; 3], [f32; 3])> = None;

        let wb_a = world_aabb_of_box(bvh_a.nodes[0].bounds, tf_a);
        let wb_b = world_aabb_of_box(bvh_b.nodes[0].bounds, tf_b);
        bvh_pair_query(
            bvh_a,
            mesh_a,
            tf_a,
            0,
            wb_a,
            bvh_b,
            mesh_b,
            tf_b,
            0,
            wb_b,
            &mut best_d2,
            &mut best_pts,
        );

        best_pts.map(|(pa, pb)| (pa, pb, best_d2.max(0.0).sqrt()))
    }

    /// Return `true` as soon as ANY triangle pair between `mesh_a` (under `tf_a`) and `mesh_b`
    /// (under `tf_b`) violates the required clearance `(req_xy_mm, req_z_mm)`.
    ///
    /// Unlike [`Self::min_distance_between`], this early-exits the entire BVH traversal on the
    /// first violating triangle pair instead of searching for the global minimum distance.
    #[allow(clippy::too_many_arguments)]
    pub fn violates_clearance(
        bvh_a: &Self,
        mesh_a: &TriMesh,
        tf_a: &Transform3x4,
        bvh_b: &Self,
        mesh_b: &TriMesh,
        tf_b: &Transform3x4,
        req_xy_mm: f32,
        req_z_mm: f32,
    ) -> bool {
        if bvh_a.nodes.is_empty() || bvh_b.nodes.is_empty() {
            return false;
        }
        let req_xy = req_xy_mm.max(0.0);
        let req_z = req_z_mm.max(0.0);
        let max_req = req_xy.max(req_z) + 1e-2;
        let prune_d2 = max_req * max_req + 1e-6;
        let isotropic = (req_xy - req_z).abs() <= 1e-4;
        let iso_thresh_d2 = (req_xy + 1e-3) * (req_xy + 1e-3);

        let wb_a = world_aabb_of_box(bvh_a.nodes[0].bounds, tf_a);
        let wb_b = world_aabb_of_box(bvh_b.nodes[0].bounds, tf_b);
        if aabb_min_dist_sq(wb_a, wb_b) > prune_d2 {
            return false;
        }
        // Fast path for isotropic clearance with a rigid `tf_b`: transform `a` into `b`'s local
        // frame once so `bvh_b`'s node bounds and leaf triangles need zero transforms or rotation
        // inflation during traversal.
        if isotropic && is_rigid_transform(tf_b) {
            let tf_a_in_b = compose_inv_rigid_tf(tf_b, tf_a);
            let lb_a = world_aabb_of_box(bvh_a.nodes[0].bounds, &tf_a_in_b);
            return bvh_clearance_violation_local_b_rec(
                bvh_a,
                mesh_a,
                &tf_a_in_b,
                0,
                lb_a,
                bvh_b,
                mesh_b,
                0,
                prune_d2,
                iso_thresh_d2,
            );
        }
        bvh_clearance_violation_rec(
            bvh_a,
            mesh_a,
            tf_a,
            0,
            wb_a,
            bvh_b,
            mesh_b,
            tf_b,
            0,
            wb_b,
            prune_d2,
            isotropic,
            iso_thresh_d2,
            req_xy,
            req_z,
        )
    }

    /// BVH-accelerated +X ray parity containment test (equivalent to `point_inside_mesh_x_ray`
    /// in `O(log T)` instead of scanning all triangles linearly).
    pub fn point_inside_x_ray(
        &self,
        mesh: &TriMesh,
        tf: &Transform3x4,
        world_p: [f32; 3],
    ) -> bool {
        if self.nodes.is_empty() {
            return false;
        }
        let mut hits = 0_usize;
        bvh_point_inside_x_ray_rec(self, mesh, tf, 0, world_p, &mut hits);
        hits % 2 == 1
    }

    /// Collect up to `max_segments` triangle-triangle intersection segments between `mesh_a`
    /// and `mesh_b` under world transforms `tf_a` and `tf_b`.
    pub fn intersect_segments_between(
        bvh_a: &Self,
        mesh_a: &TriMesh,
        tf_a: &Transform3x4,
        bvh_b: &Self,
        mesh_b: &TriMesh,
        tf_b: &Transform3x4,
        max_segments: usize,
    ) -> Vec<([f32; 3], [f32; 3])> {
        if bvh_a.nodes.is_empty() || bvh_b.nodes.is_empty() || max_segments == 0 {
            return Vec::new();
        }
        let wb_a = world_aabb_of_box(bvh_a.nodes[0].bounds, tf_a);
        let wb_b = world_aabb_of_box(bvh_b.nodes[0].bounds, tf_b);
        let mut out = Vec::new();
        bvh_intersect_rec(
            bvh_a,
            mesh_a,
            tf_a,
            0,
            wb_a,
            bvh_b,
            mesh_b,
            tf_b,
            0,
            wb_b,
            max_segments,
            &mut out,
        );
        out
    }
}

fn merge_aabb(a: Aabb, b: Aabb) -> Aabb {
    [
        [a[0][0].min(b[0][0]), a[0][1].min(b[0][1]), a[0][2].min(b[0][2])],
        [a[1][0].max(b[1][0]), a[1][1].max(b[1][1]), a[1][2].max(b[1][2])],
    ]
}

fn ray_aabb_t(
    origin: [f32; 3],
    dir: [f32; 3],
    [lo, hi]: Aabb,
    t_min: f32,
    t_max: f32,
) -> Option<f32> {
    let mut t0 = t_min;
    let mut t1 = t_max;
    for k in 0..3 {
        if dir[k].abs() < 1e-12 {
            if origin[k] < lo[k] || origin[k] > hi[k] {
                return None;
            }
        } else {
            let inv = 1.0 / dir[k];
            let mut a = (lo[k] - origin[k]) * inv;
            let mut b = (hi[k] - origin[k]) * inv;
            if a > b {
                std::mem::swap(&mut a, &mut b);
            }
            t0 = t0.max(a);
            t1 = t1.min(b);
            if t0 > t1 {
                return None;
            }
        }
    }
    Some(t0)
}

fn ray_tri_hit(
    origin: [f32; 3],
    dir: [f32; 3],
    a: [f32; 3],
    b: [f32; 3],
    c: [f32; 3],
) -> Option<f32> {
    let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let p = [
        dir[1] * e2[2] - dir[2] * e2[1],
        dir[2] * e2[0] - dir[0] * e2[2],
        dir[0] * e2[1] - dir[1] * e2[0],
    ];
    let det = e1[0] * p[0] + e1[1] * p[1] + e1[2] * p[2];
    if det.abs() < 1e-12 {
        return None;
    }
    let inv_det = 1.0 / det;
    let tvec = [origin[0] - a[0], origin[1] - a[1], origin[2] - a[2]];
    let u = (tvec[0] * p[0] + tvec[1] * p[1] + tvec[2] * p[2]) * inv_det;
    if !(-1e-6..=1.0 + 1e-6).contains(&u) {
        return None;
    }
    let q = [
        tvec[1] * e1[2] - tvec[2] * e1[1],
        tvec[2] * e1[0] - tvec[0] * e1[2],
        tvec[0] * e1[1] - tvec[1] * e1[0],
    ];
    let v = (dir[0] * q[0] + dir[1] * q[1] + dir[2] * q[2]) * inv_det;
    if v < -1e-6 || u + v > 1.0 + 1e-6 {
        return None;
    }
    let t = (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]) * inv_det;
    if t.is_finite() { Some(t) } else { None }
}

fn build_bvh_rec(
    nodes: &mut Vec<BvhNode>,
    tri_order: &mut [u32],
    start: usize,
    end: usize,
    tri_bounds: &[Aabb],
    centroids: &[[f32; 3]],
) -> u32 {
    let mut bounds = tri_bounds[tri_order[start] as usize];
    for &ti in &tri_order[start + 1..end] {
        bounds = merge_aabb(bounds, tri_bounds[ti as usize]);
    }
    let count = end - start;
    let node_idx = nodes.len() as u32;
    if count <= BVH_LEAF_MAX_TRIS {
        nodes.push(BvhNode {
            bounds,
            left_or_first: start as u32,
            count_or_right: count as u32,
            is_leaf: true,
        });
        return node_idx;
    }

    let dx = bounds[1][0] - bounds[0][0];
    let dy = bounds[1][1] - bounds[0][1];
    let dz = bounds[1][2] - bounds[0][2];
    let axis = if dx >= dy && dx >= dz {
        0
    } else if dy >= dz {
        1
    } else {
        2
    };
    let mid = start + count / 2;
    tri_order[start..end].select_nth_unstable_by(count / 2, |&a, &b| {
        centroids[a as usize][axis].total_cmp(&centroids[b as usize][axis])
    });

    nodes.push(BvhNode {
        bounds,
        left_or_first: 0,
        count_or_right: 0,
        is_leaf: false,
    });
    let left = build_bvh_rec(nodes, tri_order, start, mid, tri_bounds, centroids);
    let right = build_bvh_rec(nodes, tri_order, mid, end, tri_bounds, centroids);
    nodes[node_idx as usize].left_or_first = left;
    nodes[node_idx as usize].count_or_right = right;
    node_idx
}

#[inline]
fn world_aabb_of_box(local: Aabb, m: &Transform3x4) -> Aabb {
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
    let wc = transform_point(m, center);
    let mut wh = [0.0_f32; 3];
    for r in 0..3 {
        wh[r] = m[r][0].abs() * half[0] + m[r][1].abs() * half[1] + m[r][2].abs() * half[2];
    }
    [
        [wc[0] - wh[0], wc[1] - wh[1], wc[2] - wh[2]],
        [wc[0] + wh[0], wc[1] + wh[1], wc[2] + wh[2]],
    ]
}

#[inline]
fn aabb_min_dist_sq(a: Aabb, b: Aabb) -> f32 {
    let mut d2 = 0.0_f32;
    for k in 0..3 {
        if a[1][k] < b[0][k] {
            let d = b[0][k] - a[1][k];
            d2 += d * d;
        } else if b[1][k] < a[0][k] {
            let d = a[0][k] - b[1][k];
            d2 += d * d;
        }
    }
    d2
}

#[allow(clippy::too_many_arguments)]
fn bvh_pair_query(
    bvh_a: &MeshBvh,
    mesh_a: &TriMesh,
    tf_a: &Transform3x4,
    idx_a: u32,
    wb_a: Aabb,
    bvh_b: &MeshBvh,
    mesh_b: &TriMesh,
    tf_b: &Transform3x4,
    idx_b: u32,
    wb_b: Aabb,
    best_d2: &mut f32,
    best_pts: &mut Option<([f32; 3], [f32; 3])>,
) {
    if *best_d2 <= 1e-10 {
        return;
    }
    let na = &bvh_a.nodes[idx_a as usize];
    let nb = &bvh_b.nodes[idx_b as usize];
    if aabb_min_dist_sq(wb_a, wb_b) >= *best_d2 {
        return;
    }

    if na.is_leaf && nb.is_leaf {
        let a_start = na.left_or_first as usize;
        let a_end = a_start + na.count_or_right as usize;
        let b_start = nb.left_or_first as usize;
        let b_end = b_start + nb.count_or_right as usize;
        // Transform b's leaf triangles & AABBs once instead of once per a-triangle.
        let mut tb_cache = [([[0.0_f32; 3]; 3], [[0.0_f32; 3]; 2]); BVH_LEAF_MAX_TRIS];
        let nb_tris = (b_end - b_start).min(BVH_LEAF_MAX_TRIS);
        for (slot, &tb_idx) in tb_cache.iter_mut().zip(&bvh_b.tri_order[b_start..b_start + nb_tris]) {
            let ib = mesh_b.indices[tb_idx as usize];
            let p0 = transform_point(tf_b, mesh_b.positions[ib[0] as usize]);
            let p1 = transform_point(tf_b, mesh_b.positions[ib[1] as usize]);
            let p2 = transform_point(tf_b, mesh_b.positions[ib[2] as usize]);
            *slot = ([p0, p1, p2], tri_aabb(p0, p1, p2));
        }
        for &ta_idx in &bvh_a.tri_order[a_start..a_end] {
            let ia = mesh_a.indices[ta_idx as usize];
            let p0 = transform_point(tf_a, mesh_a.positions[ia[0] as usize]);
            let p1 = transform_point(tf_a, mesh_a.positions[ia[1] as usize]);
            let p2 = transform_point(tf_a, mesh_a.positions[ia[2] as usize]);
            let ta = [p0, p1, p2];
            let ba = tri_aabb(p0, p1, p2);
            for &(tb, bb) in &tb_cache[..nb_tris] {
                if aabb_min_dist_sq(ba, bb) >= *best_d2 {
                    continue;
                }
                let (pa, pb, d2) = tri_tri_closest_points(ta, tb);
                if d2 < *best_d2 {
                    *best_d2 = d2;
                    *best_pts = Some((pa, pb));
                    if d2 <= 1e-10 {
                        return;
                    }
                }
            }
        }
        return;
    }

    if na.is_leaf || (!nb.is_leaf && aabb_volume(nb.bounds) >= aabb_volume(na.bounds)) {
        let bl = nb.left_or_first;
        let br = nb.count_or_right;
        let wl = world_aabb_of_box(bvh_b.nodes[bl as usize].bounds, tf_b);
        let wr = world_aabb_of_box(bvh_b.nodes[br as usize].bounds, tf_b);
        let order = if aabb_min_dist_sq(wb_a, wl) <= aabb_min_dist_sq(wb_a, wr) {
            [(bl, wl), (br, wr)]
        } else {
            [(br, wr), (bl, wl)]
        };
        for (child, wb) in order {
            bvh_pair_query(
                bvh_a, mesh_a, tf_a, idx_a, wb_a, bvh_b, mesh_b, tf_b, child, wb, best_d2, best_pts,
            );
        }
    } else {
        let al = na.left_or_first;
        let ar = na.count_or_right;
        let wl = world_aabb_of_box(bvh_a.nodes[al as usize].bounds, tf_a);
        let wr = world_aabb_of_box(bvh_a.nodes[ar as usize].bounds, tf_a);
        let order = if aabb_min_dist_sq(wl, wb_b) <= aabb_min_dist_sq(wr, wb_b) {
            [(al, wl), (ar, wr)]
        } else {
            [(ar, wr), (al, wl)]
        };
        for (child, wb) in order {
            bvh_pair_query(
                bvh_a, mesh_a, tf_a, child, wb, bvh_b, mesh_b, tf_b, idx_b, wb_b, best_d2, best_pts,
            );
        }
    }
}

#[inline]
fn aabb_volume(b: Aabb) -> f32 {
    (b[1][0] - b[0][0]).max(0.0) * (b[1][1] - b[0][1]).max(0.0) * (b[1][2] - b[0][2]).max(0.0)
}

#[inline]
fn is_rigid_transform(m: &Transform3x4) -> bool {
    // Check orthonormal rows: R * R^T == I within 1e-3.
    for r in 0..3 {
        let dot_self = m[r][0] * m[r][0] + m[r][1] * m[r][1] + m[r][2] * m[r][2];
        if (dot_self - 1.0).abs() > 1e-3 {
            return false;
        }
        for c in (r + 1)..3 {
            let dot_cross = m[r][0] * m[c][0] + m[r][1] * m[c][1] + m[r][2] * m[c][2];
            if dot_cross.abs() > 1e-3 {
                return false;
            }
        }
    }
    true
}

#[inline]
fn compose_inv_rigid_tf(b: &Transform3x4, a: &Transform3x4) -> Transform3x4 {
    // inv(B) = [R_b^T | -R_b^T * t_b]; inv(B) * A = [R_b^T * R_a | R_b^T * (t_a - t_b)]
    let dt = [a[0][3] - b[0][3], a[1][3] - b[1][3], a[2][3] - b[2][3]];
    let mut out = [[0.0_f32; 4]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = b[0][r] * a[0][c] + b[1][r] * a[1][c] + b[2][r] * a[2][c];
        }
        out[r][3] = b[0][r] * dt[0] + b[1][r] * dt[1] + b[2][r] * dt[2];
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn bvh_clearance_violation_local_b_rec(
    bvh_a: &MeshBvh,
    mesh_a: &TriMesh,
    tf_a_in_b: &Transform3x4,
    idx_a: u32,
    lb_a: Aabb,
    bvh_b: &MeshBvh,
    mesh_b: &TriMesh,
    idx_b: u32,
    prune_d2: f32,
    iso_thresh_d2: f32,
) -> bool {
    let nb = &bvh_b.nodes[idx_b as usize];
    let lb_b = nb.bounds;
    if aabb_min_dist_sq(lb_a, lb_b) > prune_d2 {
        return false;
    }
    let na = &bvh_a.nodes[idx_a as usize];

    if na.is_leaf && nb.is_leaf {
        let a_start = na.left_or_first as usize;
        let a_end = a_start + na.count_or_right as usize;
        let b_start = nb.left_or_first as usize;
        let b_end = b_start + nb.count_or_right as usize;
        let mut tb_cache = [([[0.0_f32; 3]; 3], [[0.0_f32; 3]; 2]); BVH_LEAF_MAX_TRIS];
        let nb_tris = (b_end - b_start).min(BVH_LEAF_MAX_TRIS);
        for (slot, &tb_idx) in tb_cache.iter_mut().zip(&bvh_b.tri_order[b_start..b_start + nb_tris]) {
            let ib = mesh_b.indices[tb_idx as usize];
            let p0 = mesh_b.positions[ib[0] as usize];
            let p1 = mesh_b.positions[ib[1] as usize];
            let p2 = mesh_b.positions[ib[2] as usize];
            *slot = ([p0, p1, p2], tri_aabb(p0, p1, p2));
        }
        for &ta_idx in &bvh_a.tri_order[a_start..a_end] {
            let ia = mesh_a.indices[ta_idx as usize];
            let p0 = transform_point(tf_a_in_b, mesh_a.positions[ia[0] as usize]);
            let p1 = transform_point(tf_a_in_b, mesh_a.positions[ia[1] as usize]);
            let p2 = transform_point(tf_a_in_b, mesh_a.positions[ia[2] as usize]);
            let ta = [p0, p1, p2];
            let ba = tri_aabb(p0, p1, p2);
            for &(tb, bb) in &tb_cache[..nb_tris] {
                if aabb_min_dist_sq(ba, bb) > prune_d2 {
                    continue;
                }
                let (_, _, d2) = tri_tri_closest_points(ta, tb);
                if d2 <= iso_thresh_d2 {
                    return true;
                }
            }
        }
        return false;
    }

    if na.is_leaf || (!nb.is_leaf && aabb_volume(lb_b) >= aabb_volume(na.bounds)) {
        let bl = nb.left_or_first;
        let br = nb.count_or_right;
        let dl = aabb_min_dist_sq(lb_a, bvh_b.nodes[bl as usize].bounds);
        let dr = aabb_min_dist_sq(lb_a, bvh_b.nodes[br as usize].bounds);
        let order = if dl <= dr { [bl, br] } else { [br, bl] };
        for child in order {
            if bvh_clearance_violation_local_b_rec(
                bvh_a,
                mesh_a,
                tf_a_in_b,
                idx_a,
                lb_a,
                bvh_b,
                mesh_b,
                child,
                prune_d2,
                iso_thresh_d2,
            ) {
                return true;
            }
        }
    } else {
        let al = na.left_or_first;
        let ar = na.count_or_right;
        let wl = world_aabb_of_box(bvh_a.nodes[al as usize].bounds, tf_a_in_b);
        let wr = world_aabb_of_box(bvh_a.nodes[ar as usize].bounds, tf_a_in_b);
        let order = if aabb_min_dist_sq(wl, lb_b) <= aabb_min_dist_sq(wr, lb_b) {
            [(al, wl), (ar, wr)]
        } else {
            [(ar, wr), (al, wl)]
        };
        for (child, lb) in order {
            if bvh_clearance_violation_local_b_rec(
                bvh_a,
                mesh_a,
                tf_a_in_b,
                child,
                lb,
                bvh_b,
                mesh_b,
                idx_b,
                prune_d2,
                iso_thresh_d2,
            ) {
                return true;
            }
        }
    }
    false
}

#[allow(clippy::too_many_arguments)]
fn bvh_clearance_violation_rec(
    bvh_a: &MeshBvh,
    mesh_a: &TriMesh,
    tf_a: &Transform3x4,
    idx_a: u32,
    wb_a: Aabb,
    bvh_b: &MeshBvh,
    mesh_b: &TriMesh,
    tf_b: &Transform3x4,
    idx_b: u32,
    wb_b: Aabb,
    prune_d2: f32,
    isotropic: bool,
    iso_thresh_d2: f32,
    req_xy: f32,
    req_z: f32,
) -> bool {
    if aabb_min_dist_sq(wb_a, wb_b) > prune_d2 {
        return false;
    }
    let na = &bvh_a.nodes[idx_a as usize];
    let nb = &bvh_b.nodes[idx_b as usize];

    if na.is_leaf && nb.is_leaf {
        let a_start = na.left_or_first as usize;
        let a_end = a_start + na.count_or_right as usize;
        let b_start = nb.left_or_first as usize;
        let b_end = b_start + nb.count_or_right as usize;
        let mut tb_cache = [([[0.0_f32; 3]; 3], [[0.0_f32; 3]; 2]); BVH_LEAF_MAX_TRIS];
        let nb_tris = (b_end - b_start).min(BVH_LEAF_MAX_TRIS);
        for (slot, &tb_idx) in tb_cache.iter_mut().zip(&bvh_b.tri_order[b_start..b_start + nb_tris]) {
            let ib = mesh_b.indices[tb_idx as usize];
            let p0 = transform_point(tf_b, mesh_b.positions[ib[0] as usize]);
            let p1 = transform_point(tf_b, mesh_b.positions[ib[1] as usize]);
            let p2 = transform_point(tf_b, mesh_b.positions[ib[2] as usize]);
            *slot = ([p0, p1, p2], tri_aabb(p0, p1, p2));
        }
        for &ta_idx in &bvh_a.tri_order[a_start..a_end] {
            let ia = mesh_a.indices[ta_idx as usize];
            let p0 = transform_point(tf_a, mesh_a.positions[ia[0] as usize]);
            let p1 = transform_point(tf_a, mesh_a.positions[ia[1] as usize]);
            let p2 = transform_point(tf_a, mesh_a.positions[ia[2] as usize]);
            let ta = [p0, p1, p2];
            let ba = tri_aabb(p0, p1, p2);
            for &(tb, bb) in &tb_cache[..nb_tris] {
                if aabb_min_dist_sq(ba, bb) > prune_d2 {
                    continue;
                }
                let (pa, pb, d2) = tri_tri_closest_points(ta, tb);
                if d2 <= 1e-8 {
                    return true;
                }
                if isotropic {
                    if d2 <= iso_thresh_d2 {
                        return true;
                    }
                } else {
                    let dx = if req_xy > 1e-4 { (pa[0] - pb[0]) / req_xy } else { 0.0 };
                    let dy = if req_xy > 1e-4 { (pa[1] - pb[1]) / req_xy } else { 0.0 };
                    let dz = if req_z > 1e-4 { (pa[2] - pb[2]) / req_z } else { 0.0 };
                    if (dx * dx + dy * dy + dz * dz) <= 1.0 + 1e-3 {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    if na.is_leaf || (!nb.is_leaf && aabb_volume(nb.bounds) >= aabb_volume(na.bounds)) {
        let bl = nb.left_or_first;
        let br = nb.count_or_right;
        let wl = world_aabb_of_box(bvh_b.nodes[bl as usize].bounds, tf_b);
        let wr = world_aabb_of_box(bvh_b.nodes[br as usize].bounds, tf_b);
        let order = if aabb_min_dist_sq(wb_a, wl) <= aabb_min_dist_sq(wb_a, wr) {
            [(bl, wl), (br, wr)]
        } else {
            [(br, wr), (bl, wl)]
        };
        for (child, wb) in order {
            if bvh_clearance_violation_rec(
                bvh_a, mesh_a, tf_a, idx_a, wb_a, bvh_b, mesh_b, tf_b, child, wb,
                prune_d2, isotropic, iso_thresh_d2, req_xy, req_z,
            ) {
                return true;
            }
        }
    } else {
        let al = na.left_or_first;
        let ar = na.count_or_right;
        let wl = world_aabb_of_box(bvh_a.nodes[al as usize].bounds, tf_a);
        let wr = world_aabb_of_box(bvh_a.nodes[ar as usize].bounds, tf_a);
        let order = if aabb_min_dist_sq(wl, wb_b) <= aabb_min_dist_sq(wr, wb_b) {
            [(al, wl), (ar, wr)]
        } else {
            [(ar, wr), (al, wl)]
        };
        for (child, wb) in order {
            if bvh_clearance_violation_rec(
                bvh_a, mesh_a, tf_a, child, wb, bvh_b, mesh_b, tf_b, idx_b, wb_b,
                prune_d2, isotropic, iso_thresh_d2, req_xy, req_z,
            ) {
                return true;
            }
        }
    }
    false
}

fn bvh_point_inside_x_ray_rec(
    bvh: &MeshBvh,
    mesh: &TriMesh,
    tf: &Transform3x4,
    idx: u32,
    p: [f32; 3],
    hits: &mut usize,
) {
    let node = &bvh.nodes[idx as usize];
    let wb = world_aabb_of_box(node.bounds, tf);
    const EPS: f32 = 1e-5;
    if wb[1][0] < p[0] - EPS
        || wb[0][1] > p[1] + EPS
        || wb[1][1] < p[1] - EPS
        || wb[0][2] > p[2] + EPS
        || wb[1][2] < p[2] - EPS
    {
        return;
    }
    if node.is_leaf {
        let start = node.left_or_first as usize;
        let end = start + node.count_or_right as usize;
        for &tri_idx in &bvh.tri_order[start..end] {
            let tri = mesh.indices[tri_idx as usize];
            let a = transform_point(tf, mesh.positions[tri[0] as usize]);
            let b = transform_point(tf, mesh.positions[tri[1] as usize]);
            let c = transform_point(tf, mesh.positions[tri[2] as usize]);
            let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let h = [0.0, e2[2], -e2[1]];
            let det = e1[0] * h[0] + e1[1] * h[1] + e1[2] * h[2];
            if det.abs() < 1e-8 {
                continue;
            }
            let inv = 1.0 / det;
            let s = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
            let u = inv * (s[0] * h[0] + s[1] * h[1] + s[2] * h[2]);
            if !(0.0..=1.0).contains(&u) {
                continue;
            }
            let q = [
                s[1] * e1[2] - s[2] * e1[1],
                s[2] * e1[0] - s[0] * e1[2],
                s[0] * e1[1] - s[1] * e1[0],
            ];
            let v = inv * q[0];
            if v < 0.0 || u + v > 1.0 {
                continue;
            }
            let t = inv * (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]);
            if t > 1e-6 {
                *hits += 1;
            }
        }
        return;
    }
    bvh_point_inside_x_ray_rec(bvh, mesh, tf, node.left_or_first, p, hits);
    bvh_point_inside_x_ray_rec(bvh, mesh, tf, node.count_or_right, p, hits);
}

#[allow(clippy::too_many_arguments)]
fn bvh_intersect_rec(
    bvh_a: &MeshBvh,
    mesh_a: &TriMesh,
    tf_a: &Transform3x4,
    idx_a: u32,
    wb_a: Aabb,
    bvh_b: &MeshBvh,
    mesh_b: &TriMesh,
    tf_b: &Transform3x4,
    idx_b: u32,
    wb_b: Aabb,
    max_segments: usize,
    out: &mut Vec<([f32; 3], [f32; 3])>,
) {
    if out.len() >= max_segments || !aabbs_overlap(wb_a, wb_b) {
        return;
    }
    let na = &bvh_a.nodes[idx_a as usize];
    let nb = &bvh_b.nodes[idx_b as usize];

    if na.is_leaf && nb.is_leaf {
        let a_start = na.left_or_first as usize;
        let a_end = a_start + na.count_or_right as usize;
        let b_start = nb.left_or_first as usize;
        let b_end = b_start + nb.count_or_right as usize;
        let mut tb_cache = [([[0.0_f32; 3]; 3], [[0.0_f32; 3]; 2]); BVH_LEAF_MAX_TRIS];
        let nb_tris = (b_end - b_start).min(BVH_LEAF_MAX_TRIS);
        for (slot, &tb_idx) in tb_cache.iter_mut().zip(&bvh_b.tri_order[b_start..b_start + nb_tris]) {
            let ib = mesh_b.indices[tb_idx as usize];
            let p0 = transform_point(tf_b, mesh_b.positions[ib[0] as usize]);
            let p1 = transform_point(tf_b, mesh_b.positions[ib[1] as usize]);
            let p2 = transform_point(tf_b, mesh_b.positions[ib[2] as usize]);
            *slot = ([p0, p1, p2], tri_aabb(p0, p1, p2));
        }
        for &ta_idx in &bvh_a.tri_order[a_start..a_end] {
            let ia = mesh_a.indices[ta_idx as usize];
            let p0 = transform_point(tf_a, mesh_a.positions[ia[0] as usize]);
            let p1 = transform_point(tf_a, mesh_a.positions[ia[1] as usize]);
            let p2 = transform_point(tf_a, mesh_a.positions[ia[2] as usize]);
            let ta = [p0, p1, p2];
            let ba = tri_aabb(p0, p1, p2);
            for &(tb, bb) in &tb_cache[..nb_tris] {
                if !aabbs_overlap(ba, bb) {
                    continue;
                }
                if let Some(seg) = tri_tri_intersect_segment(ta, tb) {
                    out.push(seg);
                    if out.len() >= max_segments {
                        return;
                    }
                }
            }
        }
        return;
    }

    if na.is_leaf || (!nb.is_leaf && aabb_volume(nb.bounds) >= aabb_volume(na.bounds)) {
        let bl = nb.left_or_first;
        let br = nb.count_or_right;
        let wl = world_aabb_of_box(bvh_b.nodes[bl as usize].bounds, tf_b);
        let wr = world_aabb_of_box(bvh_b.nodes[br as usize].bounds, tf_b);
        bvh_intersect_rec(
            bvh_a, mesh_a, tf_a, idx_a, wb_a, bvh_b, mesh_b, tf_b, bl, wl, max_segments, out,
        );
        bvh_intersect_rec(
            bvh_a, mesh_a, tf_a, idx_a, wb_a, bvh_b, mesh_b, tf_b, br, wr, max_segments, out,
        );
    } else {
        let al = na.left_or_first;
        let ar = na.count_or_right;
        let wl = world_aabb_of_box(bvh_a.nodes[al as usize].bounds, tf_a);
        let wr = world_aabb_of_box(bvh_a.nodes[ar as usize].bounds, tf_a);
        bvh_intersect_rec(
            bvh_a, mesh_a, tf_a, al, wl, bvh_b, mesh_b, tf_b, idx_b, wb_b, max_segments, out,
        );
        bvh_intersect_rec(
            bvh_a, mesh_a, tf_a, ar, wr, bvh_b, mesh_b, tf_b, idx_b, wb_b, max_segments, out,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::transform_from_translation_euler_deg;

    fn box_mesh(min: [f32; 3], max: [f32; 3]) -> TriMesh {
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
            [0, 2, 1], [0, 3, 2],
            [4, 5, 6], [4, 6, 7],
            [0, 1, 5], [0, 5, 4],
            [1, 2, 6], [1, 6, 5],
            [2, 3, 7], [2, 7, 6],
            [3, 0, 4], [3, 4, 7],
        ];
        TriMesh::from_indexed(positions, indices).expect("valid box")
    }

    fn open_cup_mesh() -> TriMesh {
        // Outer [0..20, 0..20, 0..20] with open top pocket [4..16, 4..16, 4..20]
        let outer = box_mesh([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]);
        let mut pos = outer.positions;
        let mut idx = vec![
            [0, 2, 1], [0, 3, 2], // bottom
            [0, 1, 5], [0, 5, 4], // front
            [1, 2, 6], [1, 6, 5], // right
            [2, 3, 7], [2, 7, 6], // back
            [3, 0, 4], [3, 4, 7], // left
        ];
        let base = pos.len() as u32;
        pos.extend_from_slice(&[
            [4.0, 4.0, 4.0], [16.0, 4.0, 4.0], [16.0, 16.0, 4.0], [4.0, 16.0, 4.0],
            [4.0, 4.0, 20.0], [16.0, 4.0, 20.0], [16.0, 16.0, 20.0], [4.0, 16.0, 20.0],
        ]);
        // Inner cavity walls (inward-facing) + top rim quads
        idx.extend_from_slice(&[
            [base, base + 1, base + 2], [base, base + 2, base + 3],
            [base, base + 5, base + 1], [base, base + 4, base + 5],
            [base + 1, base + 6, base + 2], [base + 1, base + 5, base + 6],
            [base + 2, base + 7, base + 3], [base + 2, base + 6, base + 7],
            [base + 3, base + 4, base], [base + 3, base + 7, base + 4],
            // Top rim connecting outer [4..7] to inner [base+4..base+7]
            [4, 5, base + 5], [4, base + 5, base + 4],
            [5, 6, base + 6], [5, base + 6, base + 5],
            [6, 7, base + 7], [6, base + 7, base + 6],
            [7, 4, base + 4], [7, base + 4, base + 7],
        ]);
        TriMesh::from_indexed(pos, idx).expect("valid cup")
    }

    fn torus_mesh(major_r: f32, minor_r: f32, segs: usize, sides: usize) -> TriMesh {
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
        TriMesh::from_indexed(pos, idx).expect("valid torus")
    }

    #[test]
    fn bitgrid3d_shift_overlap_stamp_and_unstamp_exact() {
        let mut tray = BitGrid3D::new(140, 20, 20, None).expect("tray");
        let mut mask = BitGrid3D::new(70, 5, 4, None).expect("mask");
        mask.set(0, 0, 0);
        mask.set(63, 2, 1);
        mask.set(69, 4, 3);

        // Stamp across a 64-bit word boundary (ox = 61 puts bit 69 at 130)
        assert!(!tray.overlaps_at(&mask, 61, 3, 2));
        tray.stamp_at(&mask, 61, 3, 2);
        assert!(tray.get(61, 3, 2));
        assert!(tray.get(124, 5, 3));
        assert!(tray.get(130, 7, 5));
        assert_eq!(tray.count_ones(), 3);
        assert!(tray.overlaps_at(&mask, 61, 3, 2));
        // Shifting by 1 voxel clears overlap
        assert!(!tray.overlaps_at(&mask, 62, 3, 2));
        // Out of bounds returns overlap = true
        assert!(tray.overlaps_at(&mask, 80, 3, 2));

        let mut hmap = HeightMap2D::new(140, 20, None).expect("hmap");
        hmap.update_from_stamp(&mask, 61, 3, 2);
        assert_eq!(hmap.max_height_in_rect(61, 3, 70, 5), 6);

        tray.unstamp_at(&mask, 61, 3, 2);
        assert_eq!(tray.count_ones(), 0);
        hmap.rebuild_from_grid(&tray);
        assert_eq!(hmap.max_height_in_rect(0, 0, 140, 20), 0);

        // Localized rect rebuild matches full rebuild after stamp + partial unstamp.
        let mut mask_b = BitGrid3D::new(10, 4, 4, None).expect("mask_b");
        mask_b.set(2, 1, 3);
        tray.stamp_at(&mask, 61, 3, 2);
        tray.stamp_at(&mask_b, 10, 2, 5);
        hmap.rebuild_from_grid(&tray);

        tray.unstamp_at(&mask, 61, 3, 2);
        let mut hmap_rect = hmap.clone();
        hmap_rect.rebuild_rect_from_grid(&tray, 61, 3, 61 + mask.nx, 3 + mask.ny);
        hmap.rebuild_from_grid(&tray);
        assert_eq!(hmap_rect, hmap);
        assert_eq!(hmap_rect.max_height_in_rect(0, 0, 140, 20), 9);
    }

    #[test]
    fn voxelizes_closed_cube_open_cup_torus_flipped_and_leaky_mesh() {
        let id_rot = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let cube = box_mesh([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let (cube_grid, _, _) =
            voxelize_mesh_flood_fill(&cube, &id_rot, 1.0, [0, 0, 0], false, None, None).expect("cube");
        assert!(cube_grid.get(5, 5, 5), "interior of closed cube must be solid");

        // Flipped normals must voxelize identically via flood-fill.
        let mut flipped_idx = cube.indices.clone();
        for tri in &mut flipped_idx {
            tri.swap(1, 2);
        }
        let flipped = TriMesh::from_indexed(cube.positions.clone(), flipped_idx).expect("flipped");
        let (flip_grid, _, _) =
            voxelize_mesh_flood_fill(&flipped, &id_rot, 1.0, [0, 0, 0], false, None, None).expect("flipped");
        assert_eq!(cube_grid, flip_grid);

        // Open cup: walls solid, interior pocket empty when fill_open_cavities=false, filled when true.
        let cup = open_cup_mesh();
        let (cup_open, _, _) =
            voxelize_mesh_flood_fill(&cup, &id_rot, 2.0, [0, 0, 0], false, None, None).expect("cup open");
        assert!(!cup_open.get(5, 5, 6), "open cup pocket must stay empty");
        assert!(cup_open.get(5, 5, 1), "cup floor must be solid");

        let (cup_closed, _, _) =
            voxelize_mesh_flood_fill(&cup, &id_rot, 2.0, [0, 0, 0], true, None, None).expect("cup closed");
        assert!(cup_closed.get(5, 5, 6), "fill_open_cavities fills cup pocket");

        // Torus: center hole stays empty, ring stays solid.
        let torus = torus_mesh(12.0, 4.0, 24, 12);
        let (torus_grid, _, _) =
            voxelize_mesh_flood_fill(&torus, &id_rot, 2.0, [0, 0, 0], false, None, None).expect("torus");
        let cx = torus_grid.nx / 2;
        let cy = torus_grid.ny / 2;
        let cz = torus_grid.nz / 2;
        assert!(!torus_grid.get(cx, cy, cz), "torus center hole must remain open");

        // Leaky mesh (missing one face): flood-fill never produces unbounded solid streaks.
        let leaky = TriMesh::from_indexed(cube.positions.clone(), cube.indices[..10].to_vec()).expect("leaky");
        let (leaky_grid, _, _) =
            voxelize_mesh_flood_fill(&leaky, &id_rot, 1.0, [0, 0, 0], false, None, None).expect("leaky");
        assert!(leaky_grid.count_ones() > 0 && leaky_grid.count_ones() <= cube_grid.count_ones());
    }

    #[test]
    fn edt_3d_matches_brute_force_uniform_and_anisotropic() {
        let mut solid = BitGrid3D::new(9, 9, 9, None).expect("grid");
        solid.set(4, 4, 4);
        solid.set(2, 6, 3);

        let mut scratch = EdtScratch::default();
        edt_3d_squared(&solid, [1.0, 1.0, 1.0], &mut scratch, None, None).expect("edt");

        for z in 0..9 {
            for y in 0..9 {
                for x in 0..9 {
                    let d2_a = ((x as f32 - 4.0).powi(2) + (y as f32 - 4.0).powi(2) + (z as f32 - 4.0).powi(2))
                        .min((x as f32 - 2.0).powi(2) + (y as f32 - 6.0).powi(2) + (z as f32 - 3.0).powi(2));
                    let got = scratch.dist[(z * 9 + y) * 9 + x];
                    assert!((got - d2_a).abs() < 1e-4, "mismatch at ({x},{y},{z}): {got} vs {d2_a}");
                }
            }
        }

        // Anisotropic dilation: radius_xy = 2.0, radius_z = 4.0 from center (4,4,4).
        let mut single = BitGrid3D::new(9, 9, 11, None).expect("single");
        single.set(4, 4, 5);
        let dilated = dilate_clearance_mask(&single, 2.0, 4.0, &mut scratch, None, None).expect("dilate");
        assert!(dilated.get(6, 4, 5));
        assert!(!dilated.get(7, 4, 5));
        assert!(dilated.get(4, 4, 9), "z + 4 must be inside r_z=4.0");
        assert!(!dilated.get(4, 4, 10), "z + 5 must be outside r_z=4.0");
    }

    #[test]
    fn symmetry_pruning_collapses_cube_and_keeps_asymmetric_bracket() {
        let cube = box_mesh([0.0, 0.0, 0.0], [16.0, 16.0, 16.0]);
        let id = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let cube_cands = generate_candidate_rotations(
            &cube,
            id,
            RotationConstraint::Free,
            XyRotationStep::Deg90,
            ZRotationStep::Deg90,
            false,
        );
        assert_eq!(cube_cands.len(), 24);
        let cube_pruned = prune_symmetric_rotations(&cube, &cube_cands, 4.0, None, None).expect("prune");
        assert_eq!(cube_pruned.len(), 1, "cube should collapse 24 -> 1");

        // Asymmetric L-stepped part (10x20x30) should retain multiple distinct orientations.
        let l_pos = vec![
            [0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [20.0, 6.0, 0.0], [6.0, 6.0, 0.0], [6.0, 14.0, 0.0], [0.0, 14.0, 0.0],
            [0.0, 0.0, 30.0], [20.0, 0.0, 30.0], [20.0, 6.0, 30.0], [6.0, 6.0, 30.0], [6.0, 14.0, 30.0], [0.0, 14.0, 30.0],
        ];
        let l_idx = vec![
            [0, 2, 1], [0, 3, 2], [0, 4, 3], [0, 5, 4],
            [6, 7, 8], [6, 8, 9], [6, 9, 10], [6, 10, 11],
            [0, 1, 7], [0, 7, 6], [1, 2, 8], [1, 8, 7],
            [2, 3, 9], [2, 9, 8], [3, 4, 10], [3, 10, 9],
            [4, 5, 11], [4, 11, 10], [5, 0, 6], [5, 6, 11],
        ];
        let l_mesh = TriMesh::from_indexed(l_pos, l_idx).expect("L mesh");
        let l_cands = generate_candidate_rotations(
            &l_mesh,
            id,
            RotationConstraint::Free,
            XyRotationStep::Deg90,
            ZRotationStep::Deg90,
            false,
        );
        let l_pruned = prune_symmetric_rotations(&l_mesh, &l_cands, 2.0, None, None).expect("prune L");
        assert!(l_pruned.len() >= 12, "asymmetric L should keep >= 12 orientations, got {}", l_pruned.len());

        // 0° XY + 0° Z locks rotation to exact base_rot; 0° XY + 45° Z generates 8 Z-only steps;
        // 45° XY + 90° Z adds tilted candidates.
        let tilted_base = rot_x_deg(15.0);
        let locked = generate_candidate_rotations(
            &l_mesh,
            tilted_base,
            RotationConstraint::Free,
            XyRotationStep::Locked0,
            ZRotationStep::Locked0,
            true,
        );
        assert_eq!(locked, vec![tilted_base]);
        let z_only = generate_candidate_rotations(
            &l_mesh,
            id,
            RotationConstraint::Free,
            XyRotationStep::Locked0,
            ZRotationStep::Deg45,
            true,
        );
        assert_eq!(z_only.len(), 8);
        let tilted_45 = generate_candidate_rotations(
            &l_mesh,
            id,
            RotationConstraint::Free,
            XyRotationStep::Deg45,
            ZRotationStep::Deg90,
            false,
        );
        assert!(tilted_45.len() > 24);
    }

    #[test]
    fn contact_score_at_counts_y_neighbors_across_64bit_word_boundary() {
        let mut tray = BitGrid3D::new(130, 4, 2, None).unwrap();
        for x in 63..=66 {
            tray.set(x, 2, 1);
        }
        let mut mask = BitGrid3D::new(4, 1, 1, None).unwrap();
        for x in 0..4 {
            mask.set(x, 0, 0);
        }
        // Mask covers x = 61..=64 at y = 1; wall (y + 1) at x = 63 (low word) and 64 (high word).
        assert_eq!(tray.contact_score_at(&mask, 61, 1, 1), 2);
        // Mask covers x = 63..=66: all four wall voxels, three of them in the high word.
        assert_eq!(tray.contact_score_at(&mask, 63, 1, 1), 4);
    }

    #[test]
    fn stamp_at_signed_matches_bit_by_bit_for_negative_and_positive_offsets() {
        let mut mask = BitGrid3D::new(70, 3, 3, None).unwrap();
        for z in 0..3 {
            for y in 0..3 {
                for x in 0..70 {
                    if (x * 7 + y * 3 + z * 5) % 3 != 0 {
                        mask.set(x, y, z);
                    }
                }
            }
        }
        for &(ox, oy, oz) in &[
            (0_isize, 0_isize, 0_isize),
            (5, 1, 1),
            (60, 0, 2),
            (-3, -1, 0),
            (-64, 1, -1),
            (-70, 0, 0),
            (63, 2, 1),
            (100, 0, 0),
            (64, -2, 1),
        ] {
            let mut fast = BitGrid3D::new(130, 4, 4, None).unwrap();
            let mut naive = fast.clone();
            fast.stamp_at_signed(&mask, ox, oy, oz);
            for z in 0..mask.nz {
                for y in 0..mask.ny {
                    for x in 0..mask.nx {
                        if !mask.get(x, y, z) {
                            continue;
                        }
                        let (tx, ty, tz) = (ox + x as isize, oy + y as isize, oz + z as isize);
                        if tx >= 0 && ty >= 0 && tz >= 0 {
                            naive.set(tx as usize, ty as usize, tz as usize);
                        }
                    }
                }
            }
            assert_eq!(fast, naive, "offset ({ox},{oy},{oz})");
        }
    }

    #[test]
    fn local_bvh_closest_distance_matches_brute_force_under_rigid_transforms() {
        let mesh_a = torus_mesh(12.0, 3.0, 16, 10);
        let mesh_b = box_mesh([0.0, 0.0, 0.0], [10.0, 8.0, 6.0]);
        let bvh_a = MeshBvh::build(&mesh_a);
        let bvh_b = MeshBvh::build(&mesh_b);

        let tf_a = transform_from_translation_euler_deg([5.0, -3.0, 10.0], [25.0, 10.0, -15.0]);
        let tf_b = transform_from_translation_euler_deg([22.0, 4.0, 11.0], [-10.0, 35.0, 40.0]);

        let (_, _, bvh_dist) =
            MeshBvh::min_distance_between(&bvh_a, &mesh_a, &tf_a, &bvh_b, &mesh_b, &tf_b, 50.0)
                .expect("within 50 mm");

        let mut brute_d2 = f32::INFINITY;
        for ia in &mesh_a.indices {
            let ta = [
                transform_point(&tf_a, mesh_a.positions[ia[0] as usize]),
                transform_point(&tf_a, mesh_a.positions[ia[1] as usize]),
                transform_point(&tf_a, mesh_a.positions[ia[2] as usize]),
            ];
            for ib in &mesh_b.indices {
                let tb = [
                    transform_point(&tf_b, mesh_b.positions[ib[0] as usize]),
                    transform_point(&tf_b, mesh_b.positions[ib[1] as usize]),
                    transform_point(&tf_b, mesh_b.positions[ib[2] as usize]),
                ];
                let (_, _, d2) = tri_tri_closest_points(ta, tb);
                brute_d2 = brute_d2.min(d2);
            }
        }
        let brute_dist = brute_d2.sqrt();
        assert!((bvh_dist - brute_dist).abs() < 1e-4, "bvh={bvh_dist} vs brute={brute_dist}");
    }

    #[test]
    fn memory_estimator_auto_fit_oom_guard_cpu_budget_and_cancel_work() {
        assert_eq!(CpuBudget::Balanced.resolve_for_cores(24), 18);
        assert_eq!(CpuBudget::Balanced.resolve_for_cores(16), 12);
        assert_eq!(CpuBudget::Balanced.resolve_for_cores(8), 6);
        assert_eq!(CpuBudget::Balanced.resolve_for_cores(4), 2);
        assert_eq!(CpuBudget::Quiet.resolve_for_cores(8), 4);
        assert_eq!(CpuBudget::Max.resolve_for_cores(8), 7);

        let parts = [([40.0, 40.0, 40.0], 24), ([20.0, 30.0, 15.0], 8)];
        let est_fine = estimate_voxel_memory_bytes([800, 800, 900], &parts, 0.5, 2.5, 12);
        let est_fast = estimate_voxel_memory_bytes([200, 200, 225], &parts, 2.0, 2.5, 12);
        assert!(est_fine.total_bytes > est_fast.total_bytes * 10);

        let fitted = auto_fit_resolution_mm([400.0, 400.0, 450.0], &parts, 0.5, 2.5, 12, 64 * 1024 * 1024);
        assert!(fitted > 0.5 && fitted <= 4.0);

        // Hard memory limit cleanly returns Err without panicking.
        assert!(BitGrid3D::new(400, 400, 450, Some(1024)).is_err());

        // Cooperative cancellation cleanly aborts voxelization.
        let cube = box_mesh([0.0, 0.0, 0.0], [20.0, 20.0, 20.0]);
        let cancel = AtomicBool::new(true);
        let id = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        assert!(voxelize_mesh_flood_fill(&cube, &id, 1.0, [0, 0, 0], false, None, Some(&cancel)).is_err());
    }

    #[test]
    fn bvh_violates_clearance_and_point_inside_match_reference() {
        let mesh_a = box_mesh([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let mesh_b = box_mesh([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let bvh_a = MeshBvh::build(&mesh_a);
        let bvh_b = MeshBvh::build(&mesh_b);
        let tf_a = transform_from_translation_euler_deg([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);

        // 2.0 mm XY gap: violates 2.5 mm, passes 1.5 mm.
        let tf_b_xy = transform_from_translation_euler_deg([12.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        assert!(MeshBvh::violates_clearance(&bvh_a, &mesh_a, &tf_a, &bvh_b, &mesh_b, &tf_b_xy, 2.5, 2.5));
        assert!(!MeshBvh::violates_clearance(&bvh_a, &mesh_a, &tf_a, &bvh_b, &mesh_b, &tf_b_xy, 1.5, 1.5));

        // 3.0 mm Z gap: passes 2.5 mm XY / 2.5 mm Z, violates anisotropic 2.5 mm XY / 3.5 mm Z.
        let tf_b_z = transform_from_translation_euler_deg([0.0, 0.0, 13.0], [0.0, 0.0, 0.0]);
        assert!(!MeshBvh::violates_clearance(&bvh_a, &mesh_a, &tf_a, &bvh_b, &mesh_b, &tf_b_z, 2.5, 2.5));
        assert!(MeshBvh::violates_clearance(&bvh_a, &mesh_a, &tf_a, &bvh_b, &mesh_b, &tf_b_z, 2.5, 3.5));

        // BVH point-inside matches linear point_inside_mesh_x_ray for interior & exterior points.
        let tf_rot = transform_from_translation_euler_deg([15.0, -5.0, 3.0], [17.0, 29.0, 41.0]);
        let inside_pt = transform_point(&tf_rot, [5.0, 5.0, 5.0]);
        let outside_pt = transform_point(&tf_rot, [50.0, 50.0, 50.0]);
        assert_eq!(
            bvh_a.point_inside_x_ray(&mesh_a, &tf_rot, inside_pt),
            crate::model::point_inside_mesh_x_ray(inside_pt, &mesh_a, &tf_rot)
        );
        assert!(bvh_a.point_inside_x_ray(&mesh_a, &tf_rot, inside_pt));
        assert_eq!(
            bvh_a.point_inside_x_ray(&mesh_a, &tf_rot, outside_pt),
            crate::model::point_inside_mesh_x_ray(outside_pt, &mesh_a, &tf_rot)
        );
        assert!(!bvh_a.point_inside_x_ray(&mesh_a, &tf_rot, outside_pt));
    }
}
