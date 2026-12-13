//! 3D sliding-box sintered thermal density analysis for SLS powder beds.

use crate::model::{transform_point, BuildJob, InstanceId, Transform3x4};
use crate::report::is_bounds_inside_machine;
use crate::voxel::PrefixSum3D;
use rayon::prelude::*;

/// Per-instance thermal density summary.
#[derive(Debug, Clone, PartialEq)]
pub struct PartThermalReport {
    /// Instance identifier.
    pub instance_id: InstanceId,
    /// Part prototype name.
    pub name: String,
    /// Maximum local sintered volume fraction (`0.0..=100.0` %) in a 20×20×20 mm neighborhood.
    pub peak_density_pct: f32,
    /// Mean local sintered volume fraction (`0.0..=100.0` %) across the part's voxels.
    pub mean_density_pct: f32,
    /// World-space `[x, y, z]` mm coordinate of the part's hottest voxel.
    pub hotspot_xyz: [f32; 3],
}

/// A single voxel sample in the volumetric 3D thermal cloud.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalCloudVoxel {
    /// World-space center `[x, y, z]` in millimetres.
    pub center_mm: [f32; 3],
    /// Side length of this voxel cube in millimetres (~2.0 mm, or coarsened on very large beds).
    pub size_mm: f32,
    /// Normalized thermal intensity in `0.0..=1.0` (`0.0` = cool powder, `1.0` = peak hotspot).
    pub heat: f32,
}

/// Sparse volumetric 3D thermal cloud covering the active build bed.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ThermalCloud {
    /// Computation voxel pitch in millimetres (nominally `2.0` mm).
    pub pitch_mm: f32,
    /// Emitted voxel cube size in millimetres (`>= pitch_mm`).
    pub render_size_mm: f32,
    /// Non-cool voxels (`heat >= 0.04`) for near-transparent volumetric rendering.
    pub voxels: Vec<ThermalCloudVoxel>,
}

/// Chamber-wide 3D thermal density map result.
#[derive(Debug, Clone, PartialEq)]
pub struct ThermalMapReport {
    /// Voxel pitch used in mm.
    pub pitch_mm: f32,
    /// Sliding neighborhood box size in mm (default `20.0`).
    pub kernel_mm: f32,
    /// Peak local sintered density (`0.0..=100.0` %) across all included parts.
    pub peak_density_pct: f32,
    /// World-space `[x, y, z]` mm coordinate of the global hotspot.
    pub hotspot_xyz: [f32; 3],
    /// Number of parts exceeding the 30% thermal hotspot threshold.
    pub hotspot_part_count: usize,
    /// Number of visible placed parts excluded for being outside the machine.
    pub excluded_oob_count: usize,
    /// Per-part thermal summaries sorted hottest-first.
    pub parts: Vec<PartThermalReport>,
    /// Volumetric 3D thermal cloud (~2×2 mm voxels) with mass-weighted sources and powder cooling.
    pub cloud: ThermalCloud,
}

/// Map normalized volumetric cloud heat (`0.0..=1.0`) to a near-transparent RGBA color.
pub fn thermal_cloud_rgba(heat: f32, max_alpha: u8) -> [u8; 4] {
    let t = if heat.is_finite() { heat.clamp(0.0, 1.0) } else { 0.0 };
    let (c0, c1, u) = if t < 0.35 {
        ([59.0_f32, 130.0, 246.0], [34.0_f32, 197.0, 94.0], t / 0.35)
    } else if t < 0.68 {
        ([34.0_f32, 197.0, 94.0], [245.0_f32, 158.0, 11.0], (t - 0.35) / 0.33)
    } else {
        ([245.0_f32, 158.0, 11.0], [239.0_f32, 68.0, 68.0], (t - 0.68) / 0.32)
    };
    let alpha = if max_alpha == 0 {
        0
    } else {
        let hi = f32::from(max_alpha);
        let lo = 4.0_f32.min(hi);
        (t.powf(0.85) * hi).round().clamp(lo, hi) as u8
    };
    [
        (c0[0] + (c1[0] - c0[0]) * u).round() as u8,
        (c0[1] + (c1[1] - c0[1]) * u).round() as u8,
        (c0[2] + (c1[2] - c0[2]) * u).round() as u8,
        alpha,
    ]
}

/// Map a local sintered density percentage (`0..=100`) to an RGBA color ramp.
pub fn thermal_rgba(density_pct: f32) -> [u8; 4] {
    let t = if density_pct.is_finite() {
        (density_pct / 35.0).clamp(0.0, 1.0)
    } else {
        0.0
    };
    // 0.0 -> blue, 0.43 (~15%) -> green, 0.71 (~25%) -> amber, 1.0 (35%+) -> red
    let (c0, c1, u) = if t < 0.43 {
        ([59.0_f32, 130.0, 246.0], [34.0_f32, 197.0, 94.0], t / 0.43)
    } else if t < 0.71 {
        ([34.0_f32, 197.0, 94.0], [245.0_f32, 158.0, 11.0], (t - 0.43) / 0.28)
    } else {
        ([245.0_f32, 158.0, 11.0], [239.0_f32, 68.0, 68.0], (t - 0.71) / 0.29)
    };
    [
        (c0[0] + (c1[0] - c0[0]) * u).round() as u8,
        (c0[1] + (c1[1] - c0[1]) * u).round() as u8,
        (c0[2] + (c1[2] - c0[2]) * u).round() as u8,
        255,
    ]
}

impl ThermalMapReport {
    /// Compute a 20×20×20 mm sliding-box thermal density map for visible parts inside the machine.
    pub fn compute(job: &BuildJob) -> Self {
        Self::compute_with_progress(job, None)
    }

    /// Compute a 20×20×20 mm sliding-box thermal density map with optional `(done, total)` progress callback.
    pub fn compute_with_progress(job: &BuildJob, progress: Option<&dyn Fn(usize, usize)>) -> Self {
        const KERNEL_MM: f32 = 20.0;
        const CLOUD_TARGET_PITCH_MM: f32 = 2.0;
        const MAX_AXIS_CELLS: usize = 240;

        let ([min_x, min_y], [max_x, max_y]) = job.bed_xy_bounds();
        let min_z = job.min_z_mm;
        let machine_max_z = job.machine.size_mm()[2];

        let total_insts = job.instances.len().max(1);
        if let Some(cb) = progress {
            cb(0, total_insts);
        }

        let mut excluded_oob_count = 0usize;
        let mut work = Vec::new();
        let mut highest_part_z = min_z + 10.0;
        for inst in &job.instances {
            if !job.is_instance_visible(inst) {
                continue;
            }
            let Some(proto) = job.part(inst.part_id) else {
                continue;
            };
            let wb = inst.mesh_world_bounds(&proto.mesh);
            if !is_bounds_inside_machine(job, wb) {
                excluded_oob_count += 1;
                continue;
            }
            highest_part_z = highest_part_z.max(wb[1][2]);
            work.push((inst, proto, wb));
        }

        let max_z = (highest_part_z + 20.0).min(machine_max_z).max(min_z + 10.0);
        let span_x = (max_x - min_x).max(10.0);
        let span_y = (max_y - min_y).max(10.0);
        let span_z = (max_z - min_z).max(10.0);

        // Target ~2×2 mm voxels for volumetric thermal cloud, capped at 240 cells per axis.
        let max_span = span_x.max(span_y).max(span_z);
        let pitch = (max_span / MAX_AXIS_CELLS as f32).max(CLOUD_TARGET_PITCH_MM);
        let nx = ((span_x / pitch).ceil() as usize).clamp(1, MAX_AXIS_CELLS);
        let ny = ((span_y / pitch).ceil() as usize).clamp(1, MAX_AXIS_CELLS);
        let nz = ((span_z / pitch).ceil() as usize).clamp(1, MAX_AXIS_CELLS);

        let total_cells = nx * ny * nz;
        // Binary global occupancy; per-part membership lives in `IncludedPart::voxels`.
        let mut occ = vec![0u8; total_cells];

        struct IncludedPart {
            instance_id: InstanceId,
            name: String,
            sum_density: f64,
            voxel_count: usize,
            peak_density_pct: f32,
            hotspot_xyz: [f32; 3],
            voxels: Vec<u32>,
        }

        let mut included: Vec<IncludedPart> = Vec::new();

        // Voxelize all included parts in parallel.
        let voxel_lists: Vec<Vec<u32>> = work
            .par_iter()
            .map(|(inst, proto, wb)| {
                voxelize_part_into(
                    &proto.mesh.positions,
                    &proto.mesh.indices,
                    inst.transform,
                    *wb,
                    [min_x, min_y, min_z],
                    pitch,
                    [nx, ny, nz],
                )
            })
            .collect();
        if let Some(cb) = progress {
            cb(total_insts, total_insts);
        }

        let sintered_density = crate::report::material_by_id(&job.material_id).sintered_density_g_cm3 as f32;
        let voxel_vol_cm3 = (pitch * pitch * pitch) / 1000.0;
        let mut heat_source = vec![0.0_f32; total_cells];

        for ((inst, proto, wb), voxels) in work.iter().zip(voxel_lists) {
            let part_mass_g = (voxels.len() as f32) * voxel_vol_cm3 * sintered_density;
            // Mass/volume-driven thermal weight in [0.25, 1.0].
            let mass_weight = (0.25 + 0.75 * (1.0 - (-part_mass_g / 80.0).exp())).clamp(0.25, 1.0);
            for &flat in &voxels {
                let idx = flat as usize;
                occ[idx] = 1;
                if mass_weight > heat_source[idx] {
                    heat_source[idx] = mass_weight;
                }
            }
            included.push(IncludedPart {
                instance_id: inst.id,
                name: proto.name.clone(),
                sum_density: 0.0,
                voxel_count: 0,
                peak_density_pct: 0.0,
                hotspot_xyz: [
                    (wb[0][0] + wb[1][0]) * 0.5,
                    (wb[0][1] + wb[1][1]) * 0.5,
                    (wb[0][2] + wb[1][2]) * 0.5,
                ],
                voxels,
            });
        }

        if included.is_empty() {
            return Self {
                pitch_mm: pitch,
                kernel_mm: KERNEL_MM,
                peak_density_pct: 0.0,
                hotspot_xyz: [0.0, 0.0, 0.0],
                hotspot_part_count: 0,
                excluded_oob_count,
                parts: Vec::new(),
                cloud: ThermalCloud {
                    pitch_mm: pitch,
                    render_size_mm: pitch,
                    voxels: Vec::new(),
                },
            };
        }

        let cloud = build_thermal_cloud(&heat_source, [min_x, min_y, min_z], pitch, [nx, ny, nz]);

        // Build 3D prefix sum over binary occupancy (1 if occupied, 0 if empty).
        let pref = PrefixSum3D::from_fn(nx, ny, nz, |x, y, z| u32::from(occ[(z * ny + y) * nx + x] != 0));

        let r = ((KERNEL_MM * 0.5) / pitch).round().max(1.0) as usize;
        let mut global_peak = 0.0_f32;
        let mut global_hotspot = [0.0_f32; 3];

        for part in &mut included {
            for &flat in &part.voxels {
                let flat = flat as usize;
                let x = flat % nx;
                let y = (flat / nx) % ny;
                let z = flat / (nx * ny);
                let (x0, x1) = (x.saturating_sub(r), (x + r + 1).min(nx));
                let (y0, y1) = (y.saturating_sub(r), (y + r + 1).min(ny));
                let (z0, z1) = (z.saturating_sub(r), (z + r + 1).min(nz));
                let solid = pref.box_sum(x0, y0, z0, x1, y1, z1);
                let box_cells = ((x1 - x0) * (y1 - y0) * (z1 - z0)).max(1) as f32;
                let pct = (solid as f32 / box_cells) * 100.0;
                let world = [
                    min_x + (x as f32 + 0.5) * pitch,
                    min_y + (y as f32 + 0.5) * pitch,
                    min_z + (z as f32 + 0.5) * pitch,
                ];
                part.sum_density += f64::from(pct);
                part.voxel_count += 1;
                if pct > part.peak_density_pct {
                    part.peak_density_pct = pct;
                    part.hotspot_xyz = world;
                }
                if pct > global_peak {
                    global_peak = pct;
                    global_hotspot = world;
                }
            }
        }

        let mut parts: Vec<PartThermalReport> = included
            .into_iter()
            .map(|p| PartThermalReport {
                instance_id: p.instance_id,
                name: p.name,
                peak_density_pct: p.peak_density_pct,
                mean_density_pct: if p.voxel_count > 0 {
                    (p.sum_density / p.voxel_count as f64) as f32
                } else {
                    0.0
                },
                hotspot_xyz: p.hotspot_xyz,
            })
            .collect();
        parts.sort_by(|a, b| b.peak_density_pct.total_cmp(&a.peak_density_pct));
        let hotspot_part_count = parts.iter().filter(|p| p.peak_density_pct >= 30.0).count();

        Self {
            pitch_mm: pitch,
            kernel_mm: KERNEL_MM,
            peak_density_pct: global_peak,
            hotspot_xyz: global_hotspot,
            hotspot_part_count,
            excluded_oob_count,
            parts,
            cloud,
        }
    }
}

/// Diffuse mass-weighted part heat sources into surrounding powder voids so cooling is gradual.
fn build_thermal_cloud(
    heat_source: &[f32],
    origin: [f32; 3],
    pitch: f32,
    dims: [usize; 3],
) -> ThermalCloud {
    const DIFFUSION_PASSES: usize = 6;
    const MIN_VISIBLE_HEAT: f32 = 0.04;
    const MAX_CLOUD_VOXELS: usize = 80_000;

    let [nx, ny, nz] = dims;
    let total = nx * ny * nz;
    if total == 0 {
        return ThermalCloud {
            pitch_mm: pitch,
            render_size_mm: pitch,
            voxels: Vec::new(),
        };
    }

    let mut cur = heat_source.to_vec();
    let mut tmp = vec![0.0_f32; total];
    let slice_len = nx * ny;

    for _ in 0..DIFFUSION_PASSES {
        // X pass (parallel over Z-Y rows)
        tmp.par_chunks_mut(nx)
            .enumerate()
            .for_each(|(row, dst)| {
                let src = &cur[row * nx..(row + 1) * nx];
                for x in 0..nx {
                    let l = if x > 0 { src[x - 1] } else { 0.0 };
                    let c = src[x];
                    let r = if x + 1 < nx { src[x + 1] } else { 0.0 };
                    dst[x] = (l + c + r) * (1.0 / 3.0);
                }
            });

        // Y pass (parallel over Z slices)
        cur.par_chunks_mut(slice_len)
            .enumerate()
            .for_each(|(z, dst_slice)| {
                let src_slice = &tmp[z * slice_len..(z + 1) * slice_len];
                for y in 0..ny {
                    let y0 = y.saturating_sub(1);
                    let y2 = (y + 1).min(ny - 1);
                    for x in 0..nx {
                        let u = if y > 0 { src_slice[y0 * nx + x] } else { 0.0 };
                        let c = src_slice[y * nx + x];
                        let d = if y + 1 < ny { src_slice[y2 * nx + x] } else { 0.0 };
                        dst_slice[y * nx + x] = (u + c + d) * (1.0 / 3.0);
                    }
                }
            });

        // Z pass + anchor solid part voxels at their mass-weighted heat source.
        tmp.par_chunks_mut(slice_len)
            .enumerate()
            .for_each(|(z, dst_slice)| {
                let base = z * slice_len;
                for i in 0..slice_len {
                    let b = if z > 0 { cur[(z - 1) * slice_len + i] } else { 0.0 };
                    let c = cur[base + i];
                    let f = if z + 1 < nz { cur[(z + 1) * slice_len + i] } else { 0.0 };
                    let diffused = (b + c + f) * (1.0 / 3.0);
                    dst_slice[i] = diffused.max(heat_source[base + i]);
                }
            });

        std::mem::swap(&mut cur, &mut tmp);
    }

    // Collect sparse active voxels; downsample 2×2×2 if exceeding render budget.
    let mut step = 1usize;
    let mut grid = cur;
    let (mut gnx, mut gny, mut gnz) = (nx, ny, nz);

    loop {
        let active_count = grid.par_iter().filter(|&&h| h >= MIN_VISIBLE_HEAT).count();
        if active_count <= MAX_CLOUD_VOXELS || (gnx <= 1 && gny <= 1 && gnz <= 1) {
            let render_size_mm = pitch * step as f32;
            let mut voxels = Vec::with_capacity(active_count);
            for z in 0..gnz {
                let cz = origin[2] + (z as f32 + 0.5) * render_size_mm;
                for y in 0..gny {
                    let cy = origin[1] + (y as f32 + 0.5) * render_size_mm;
                    let row = (z * gny + y) * gnx;
                    for x in 0..gnx {
                        let heat = grid[row + x];
                        if heat >= MIN_VISIBLE_HEAT {
                            voxels.push(ThermalCloudVoxel {
                                center_mm: [origin[0] + (x as f32 + 0.5) * render_size_mm, cy, cz],
                                size_mm: render_size_mm,
                                heat: heat.clamp(0.0, 1.0),
                            });
                        }
                    }
                }
            }
            return ThermalCloud {
                pitch_mm: pitch,
                render_size_mm,
                voxels,
            };
        }

        let nnx = gnx.div_ceil(2);
        let nny = gny.div_ceil(2);
        let nnz = gnz.div_ceil(2);
        let mut next = vec![0.0_f32; nnx * nny * nnz];
        for z in 0..nnz {
            for y in 0..nny {
                for x in 0..nnx {
                    let mut sum = 0.0_f32;
                    let mut cnt = 0_u32;
                    for dz in 0..2 {
                        let sz = z * 2 + dz;
                        if sz >= gnz { continue; }
                        for dy in 0..2 {
                            let sy = y * 2 + dy;
                            if sy >= gny { continue; }
                            for dx in 0..2 {
                                let sx = x * 2 + dx;
                                if sx >= gnx { continue; }
                                sum += grid[(sz * gny + sy) * gnx + sx];
                                cnt += 1;
                            }
                        }
                    }
                    next[(z * nny + y) * nnx + x] = if cnt > 0 { sum / cnt as f32 } else { 0.0 };
                }
            }
        }
        grid = next;
        gnx = nnx;
        gny = nny;
        gnz = nnz;
        step *= 2;
    }
}

/// `true` when every undirected edge is shared by an even number of triangles (no open boundary).
fn mesh_is_closed(indices: &[[u32; 3]]) -> bool {
    let mut edges: std::collections::HashMap<(u32, u32), u32> = std::collections::HashMap::new();
    for t in indices {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            *edges.entry((a.min(b), a.max(b))).or_insert(0) += 1;
        }
    }
    !edges.is_empty() && edges.values().all(|&n| n % 2 == 0)
}

#[allow(clippy::too_many_arguments)]
fn voxelize_part_into(
    positions: &[[f32; 3]],
    indices: &[[u32; 3]],
    tr: Transform3x4,
    wb: [[f32; 3]; 2],
    origin: [f32; 3],
    pitch: f32,
    dims: [usize; 3],
) -> Vec<u32> {
    let [nx, ny, nz] = dims;
    let world_verts: Vec<[f32; 3]> = positions.iter().map(|p| transform_point(&tr, *p)).collect();

    let z_lo = (((wb[0][2] - origin[2]) / pitch).floor().max(0.0) as usize).min(nz);
    let z_hi = (((wb[1][2] - origin[2]) / pitch).ceil().max(0.0) as usize).min(nz);
    let y_lo = (((wb[0][1] - origin[1]) / pitch).floor().max(0.0) as usize).min(ny);
    let y_hi = (((wb[1][1] - origin[1]) / pitch).ceil().max(0.0) as usize).min(ny);

    // Bucket each triangle's slice segment into only the Z slices it crosses (O(T + active)).
    let mut slice_segs: Vec<Vec<([f32; 2], [f32; 2])>> = vec![Vec::new(); z_hi.saturating_sub(z_lo)];
    for tri in indices {
        let a = world_verts[tri[0] as usize];
        let b = world_verts[tri[1] as usize];
        let c = world_verts[tri[2] as usize];
        let t_min = a[2].min(b[2]).min(c[2]);
        let t_max = a[2].max(b[2]).max(c[2]);
        // Slice centres sit at `(iz + 0.5) * pitch`; widen by one slice, the exact test below filters.
        let first = (((t_min - origin[2]) / pitch - 0.5).floor() - 1.0).max(z_lo as f32) as usize;
        let last = ((((t_max - origin[2]) / pitch - 0.5).ceil() + 1.0).max(0.0) as usize).min(z_hi.saturating_sub(1));
        let edges = [(a, b), (b, c), (c, a)];
        for iz in first..=last {
            if iz < z_lo || iz >= z_hi {
                continue;
            }
            let z = origin[2] + (iz as f32 + 0.5) * pitch;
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
                slice_segs[iz - z_lo].push((pts[0], pts[1]));
            }
        }
    }

    let closed = mesh_is_closed(indices);
    let mut xs: Vec<f32> = Vec::new();
    let mut voxels: Vec<u32> = Vec::new();

    for iz in z_lo..z_hi {
        let segs = &slice_segs[iz - z_lo];
        if segs.is_empty() {
            continue;
        }
        if !closed {
            // Open mesh: even-odd fill would flood the gap between walls, so mark only the surface.
            for &(p0, p1) in segs {
                let len = ((p1[0] - p0[0]).powi(2) + (p1[1] - p0[1]).powi(2)).sqrt();
                let steps = ((len / (pitch * 0.5)).ceil() as usize).clamp(1, 4096);
                for s in 0..=steps {
                    let t = s as f32 / steps as f32;
                    let fx = (p0[0] + t * (p1[0] - p0[0]) - origin[0]) / pitch;
                    let fy = (p0[1] + t * (p1[1] - p0[1]) - origin[1]) / pitch;
                    if fx < 0.0 || fy < 0.0 {
                        continue;
                    }
                    let (ix, iy) = (fx as usize, fy as usize);
                    if ix < nx && iy < ny {
                        voxels.push(((iz * ny + iy) * nx + ix) as u32);
                    }
                }
            }
            continue;
        }
        for iy in y_lo..y_hi {
            let y = origin[1] + (iy as f32 + 0.5) * pitch;
            xs.clear();
            for &(p0, p1) in segs {
                if (p0[1] <= y) != (p1[1] <= y) {
                    let dy = p1[1] - p0[1];
                    if dy.abs() > 1e-6 {
                        let t = ((y - p0[1]) / dy).clamp(0.0, 1.0);
                        xs.push(p0[0] + t * (p1[0] - p0[0]));
                    }
                }
            }
            if xs.len() < 2 {
                continue;
            }
            xs.sort_by(f32::total_cmp);
            for &[x0, x1] in xs.as_chunks::<2>().0 {
                let x_start = (((x0 - origin[0]) / pitch).floor().max(0.0) as usize).min(nx);
                let x_end = (((x1 - origin[0]) / pitch).ceil().max(0.0) as usize).min(nx);
                for ix in x_start..x_end {
                    let flat = (iz * ny + iy) * nx + ix;
                    voxels.push(flat as u32);
                }
            }
        }
    }
    voxels.sort_unstable();
    voxels.dedup();
    if voxels.is_empty() && nx * ny * nz > 0 {
        // Tiny part between voxel centres: stamp its centre voxel so it is never dropped.
        let cell = |v: f32, o: f32, n: usize| (((v - o) / pitch).floor().max(0.0) as usize).min(n - 1);
        let ix = cell((wb[0][0] + wb[1][0]) * 0.5, origin[0], nx);
        let iy = cell((wb[0][1] + wb[1][1]) * 0.5, origin[1], ny);
        let iz = cell((wb[0][2] + wb[1][2]) * 0.5, origin[2], nz);
        let flat = (iz * ny + iy) * nx + ix;
        voxels.push(flat as u32);
    }
    voxels
}

#[cfg(test)]
#[path = "tests/thermal.rs"]
mod tests;
