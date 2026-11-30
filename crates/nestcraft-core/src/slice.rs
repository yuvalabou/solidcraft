//! Exact 2D cross-section (sintered area) distribution across Z layers.

use rayon::prelude::*;

use crate::model::{BuildJob, Transform3x4, transform_point};
use crate::report::is_bounds_inside_machine;

/// Single Z-slice sample in a layer distribution profile.
#[derive(Debug, Clone, PartialEq)]
pub struct SliceLayerSample {
    /// Slice plane height in millimetres.
    pub z_mm: f32,
    /// Total sintered cross-section area at `z_mm` in mm².
    pub area_mm2: f64,
    /// Percentage of the machine bed XY area (`area_mm2 / bed_area_mm2 * 100.0`).
    pub fill_pct: f64,
    /// Number of placed parts intersecting `z_mm`.
    pub part_count: usize,
}

/// Z-layer cross-section area distribution across a build job.
#[derive(Debug, Clone, PartialEq)]
pub struct SliceDistribution {
    /// Sampling step between consecutive Z slices in mm.
    pub layer_step_mm: f32,
    /// Lowest Z of included parts in mm (`0.0` if empty).
    pub z_min_mm: f32,
    /// Highest Z of included parts in mm (`0.0` if empty).
    pub z_max_mm: f32,
    /// Machine XY bed area in mm².
    pub bed_area_mm2: f64,
    /// Peak cross-section area across sampled layers in mm².
    pub peak_area_mm2: f64,
    /// Z height where `peak_area_mm2` occurs in mm.
    pub peak_z_mm: f32,
    /// Mean cross-section area across sampled layers in mm².
    pub mean_area_mm2: f64,
    /// Number of visible placed parts excluded for being outside the machine.
    pub excluded_oob_count: usize,
    /// Sampled Z layers ordered from bottom (`z_min`) to top (`z_max`).
    pub layers: Vec<SliceLayerSample>,
}

impl SliceDistribution {
    /// Compute the Z-slice cross-section area distribution for visible parts inside `job`'s machine.
    pub fn compute(job: &BuildJob, layer_step_mm: f32) -> Self {
        Self::compute_with_progress(job, layer_step_mm, None)
    }

    /// Compute the Z-slice cross-section area distribution with optional `(done, total)` progress callback.
    pub fn compute_with_progress(
        job: &BuildJob,
        layer_step_mm: f32,
        progress: Option<&dyn Fn(usize, usize)>,
    ) -> Self {
        let step = layer_step_mm.clamp(0.1, 20.0);
        let [bed_x, bed_y, _] = job.machine.size_mm();
        let bed_area_mm2 = (f64::from(bed_x) * f64::from(bed_y)).max(1.0);

        let mut excluded_oob_count = 0usize;
        let mut active_parts: Vec<ActivePart<'_>> = Vec::new();
        let mut global_min_z = f32::INFINITY;
        let mut global_max_z = f32::NEG_INFINITY;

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
            global_min_z = global_min_z.min(wb[0][2]);
            global_max_z = global_max_z.max(wb[1][2]);
            active_parts.push(ActivePart {
                positions: &proto.mesh.positions,
                indices: &proto.mesh.indices,
                tr: inst.transform,
                min_z: wb[0][2],
                max_z: wb[1][2],
            });
        }

        if active_parts.is_empty() || !global_min_z.is_finite() || !global_max_z.is_finite() {
            return Self {
                layer_step_mm: step,
                z_min_mm: 0.0,
                z_max_mm: 0.0,
                bed_area_mm2,
                peak_area_mm2: 0.0,
                peak_z_mm: 0.0,
                mean_area_mm2: 0.0,
                excluded_oob_count,
                layers: Vec::new(),
            };
        }

        let start_z = (global_min_z / step).floor() * step + step * 0.5;
        let span = (global_max_z - start_z).max(0.0);
        let count = ((span / step).floor() as usize + 1).clamp(1, 5000);
        let mut layer_areas = vec![0.0_f64; count];
        let mut layer_parts = vec![0_usize; count];

        let total_parts = active_parts.len().max(1);
        if let Some(cb) = progress {
            cb(0, total_parts);
        }

        // Without a progress callback process everything in one parallel batch; with one,
        // process thread-count sized batches so the (non-Sync) callback stays on this thread.
        let batch = if progress.is_some() {
            rayon::current_num_threads().max(1)
        } else {
            total_parts
        };
        let mut done = 0usize;
        for chunk in active_parts.chunks(batch) {
            let (areas, parts) = chunk
                .par_iter()
                .fold(
                    || (Scratch::new(count), vec![0.0_f64; count], vec![0_usize; count]),
                    |(mut scratch, mut areas, mut parts), part| {
                        slice_single_part_into(part, start_z, step, count, &mut scratch, &mut areas, &mut parts);
                        (scratch, areas, parts)
                    },
                )
                .map(|(_, areas, parts)| (areas, parts))
                .reduce(
                    || (vec![0.0_f64; count], vec![0_usize; count]),
                    |(mut a1, mut p1), (a2, p2)| {
                        for (x, y) in a1.iter_mut().zip(a2) {
                            *x += y;
                        }
                        for (x, y) in p1.iter_mut().zip(p2) {
                            *x += y;
                        }
                        (a1, p1)
                    },
                );
            for (x, y) in layer_areas.iter_mut().zip(areas) {
                *x += y;
            }
            for (x, y) in layer_parts.iter_mut().zip(parts) {
                *x += y;
            }
            done += chunk.len();
            if let Some(cb) = progress {
                cb(done, total_parts);
            }
        }

        let mut layers = Vec::with_capacity(count);
        let mut peak_area_mm2 = 0.0_f64;
        let mut peak_z_mm = start_z;
        let mut sum_area = 0.0_f64;

        for (idx, area) in layer_areas.into_iter().enumerate() {
            let z_mm = start_z + idx as f32 * step;
            let fill_pct = (area / bed_area_mm2) * 100.0;
            if area > peak_area_mm2 {
                peak_area_mm2 = area;
                peak_z_mm = z_mm;
            }
            sum_area += area;
            layers.push(SliceLayerSample {
                z_mm,
                area_mm2: area,
                fill_pct,
                part_count: layer_parts[idx],
            });
        }

        let mean_area_mm2 = if layers.is_empty() {
            0.0
        } else {
            sum_area / layers.len() as f64
        };

        Self {
            layer_step_mm: step,
            z_min_mm: global_min_z,
            z_max_mm: global_max_z,
            bed_area_mm2,
            peak_area_mm2,
            peak_z_mm,
            mean_area_mm2,
            excluded_oob_count,
            layers,
        }
    }
}

struct ActivePart<'a> {
    positions: &'a [[f32; 3]],
    indices: &'a [[u32; 3]],
    tr: Transform3x4,
    min_z: f32,
    max_z: f32,
}

/// Reusable per-worker buffers; `signed`/`hit` are all-zero/false between parts.
struct Scratch {
    world: Vec<[f32; 3]>,
    signed: Vec<f64>,
    hit: Vec<bool>,
}

impl Scratch {
    fn new(count: usize) -> Self {
        Self {
            world: Vec::new(),
            signed: vec![0.0; count],
            hit: vec![false; count],
        }
    }
}

/// Slice one part and add its non-negative area / hit count into `out_areas` / `out_parts`.
fn slice_single_part_into(
    part: &ActivePart<'_>,
    start_z: f32,
    step: f32,
    count: usize,
    scratch: &mut Scratch,
    out_areas: &mut [f64],
    out_parts: &mut [usize],
) {
    scratch.world.clear();
    scratch.world.extend(part.positions.iter().map(|p| transform_point(&part.tr, *p)));
    let mut touched_lo = usize::MAX;
    let mut touched_hi = 0usize;

    for tri in part.indices {
        let (Some(&a), Some(&b), Some(&c)) = (
            scratch.world.get(tri[0] as usize),
            scratch.world.get(tri[1] as usize),
            scratch.world.get(tri[2] as usize),
        ) else {
            continue;
        };
        let t_min_z = a[2].min(b[2]).min(c[2]);
        let t_max_z = a[2].max(b[2]).max(c[2]);
        if t_max_z <= start_z || (t_max_z - t_min_z) <= 1e-7 {
            continue;
        }
        let lo = ((t_min_z - start_z) / step).ceil().max(0.0) as usize;
        let hi = ((t_max_z - start_z) / step).floor().min((count - 1) as f32) as usize;
        if lo > hi || hi >= count {
            continue;
        }
        let n = tri_normal_raw(a, b, c);
        for idx in lo..=hi {
            let z = start_z + idx as f32 * step;
            if let Some((p, q)) = slice_triangle_segment(a, b, c, n, z) {
                scratch.signed[idx] += 0.5 * (p[0] * q[1] - q[0] * p[1]);
                scratch.hit[idx] = true;
                touched_lo = touched_lo.min(idx);
                touched_hi = touched_hi.max(idx);
            }
        }
    }

    let p_lo = ((part.min_z - start_z) / step).ceil().max(0.0) as usize;
    let p_hi = ((part.max_z - start_z) / step).floor().min((count - 1) as f32) as usize;
    for idx in p_lo.min(count)..=p_hi.min(count - 1) {
        out_areas[idx] += scratch.signed[idx].abs();
        if scratch.hit[idx] || scratch.signed[idx].abs() > 1e-6 {
            out_parts[idx] += 1;
        }
    }

    // Reset only the touched span plus the part's Z-span.
    let lo = touched_lo.min(p_lo.min(count - 1));
    let hi = touched_hi.max(p_hi.min(count - 1));
    if lo <= hi {
        scratch.signed[lo..=hi].fill(0.0);
        scratch.hit[lo..=hi].fill(false);
    }
}

fn tri_normal_raw(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> [f64; 3] {
    let ux = f64::from(b[0] - a[0]);
    let uy = f64::from(b[1] - a[1]);
    let uz = f64::from(b[2] - a[2]);
    let vx = f64::from(c[0] - a[0]);
    let vy = f64::from(c[1] - a[1]);
    let vz = f64::from(c[2] - a[2]);
    [uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx]
}

/// Intersect triangle `(a, b, c)` with horizontal plane `Z = z` and orient segment CCW around `+Z`.
fn slice_triangle_segment(
    a: [f32; 3],
    b: [f32; 3],
    c: [f32; 3],
    n: [f64; 3],
    z: f32,
) -> Option<([f64; 2], [f64; 2])> {
    let edges = [(a, b), (b, c), (c, a)];
    let mut pts = [[0.0_f64; 2]; 2];
    let mut found = 0usize;

    for (p0, p1) in edges {
        let below0 = p0[2] <= z;
        let below1 = p1[2] <= z;
        if below0 != below1 {
            let dz = f64::from(p1[2] - p0[2]);
            if dz.abs() > 1e-9 {
                let t = (f64::from(z - p0[2]) / dz).clamp(0.0, 1.0);
                if found < 2 {
                    pts[found] = [
                        f64::from(p0[0]) + t * f64::from(p1[0] - p0[0]),
                        f64::from(p0[1]) + t * f64::from(p1[1] - p0[1]),
                    ];
                    found += 1;
                }
            }
        }
    }

    if found < 2 {
        return None;
    }

    let (p, q) = (pts[0], pts[1]);
    // Orient p -> q so that (q - p) × (+Z) aligns with outward triangle normal n.
    let cross_dot = (q[1] - p[1]) * n[0] - (q[0] - p[0]) * n[1];
    if cross_dot >= 0.0 {
        Some((p, q))
    } else {
        Some((q, p))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{MachineProfile, TriMesh, transform_from_translation_euler_deg};
    use std::sync::Arc;

    fn box_mesh(wx: f32, wy: f32, wz: f32) -> Arc<TriMesh> {
        let positions = vec![
            [0.0, 0.0, 0.0],
            [wx, 0.0, 0.0],
            [wx, wy, 0.0],
            [0.0, wy, 0.0],
            [0.0, 0.0, wz],
            [wx, 0.0, wz],
            [wx, wy, wz],
            [0.0, wy, wz],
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
        Arc::new(TriMesh::from_indexed(positions, indices).expect("box"))
    }

    #[test]
    fn slice_distribution_computes_exact_box_cross_section_and_excludes_oob() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let pid = job.add_part("Box20x10x10", box_mesh(20.0, 10.0, 10.0));
        let tr_in = [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]];
        let tr_out = [[1.0, 0.0, 0.0, 500.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]];
        job.add_instance(pid, tr_in).expect("in");
        job.add_instance(pid, tr_out).expect("out");

        let dist = SliceDistribution::compute(&job, 1.0);
        assert_eq!(dist.excluded_oob_count, 1);
        assert_eq!(dist.layers.len(), 10);
        assert!((dist.peak_area_mm2 - 200.0).abs() < 1e-3, "got {}", dist.peak_area_mm2);
        assert!((dist.mean_area_mm2 - 200.0).abs() < 1e-3, "got {}", dist.mean_area_mm2);
        assert!(dist.layers.iter().all(|l| l.part_count == 1));
    }

    #[test]
    fn slice_distribution_parallel_matches_single_threaded_multi_part() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let pid = job.add_part("Box", box_mesh(12.0, 8.0, 6.0));
        for i in 0..20_u32 {
            let f = i as f32;
            let tr = transform_from_translation_euler_deg(
                [20.0 + (f % 5.0) * 30.0, 20.0 + (f / 5.0).floor() * 30.0, f * 2.5],
                [f * 7.0, f * 3.0, f * 17.0],
            );
            job.add_instance(pid, tr).expect("instance");
        }
        let a = SliceDistribution::compute(&job, 0.5);
        let seen = std::cell::Cell::new(0usize);
        let b = SliceDistribution::compute_with_progress(&job, 0.5, Some(&|d, _| seen.set(d)));
        assert_eq!(seen.get(), 20);
        assert_eq!(a.layers.len(), b.layers.len());
        assert!(!a.layers.is_empty());
        for (x, y) in a.layers.iter().zip(&b.layers) {
            assert!((x.area_mm2 - y.area_mm2).abs() < 1e-6);
            assert_eq!(x.part_count, y.part_count);
            assert!((x.z_mm - y.z_mm).abs() < 1e-6);
        }
        assert!((a.peak_area_mm2 - b.peak_area_mm2).abs() < 1e-6);
        assert!((a.peak_z_mm - b.peak_z_mm).abs() < 1e-6);
        assert!((a.mean_area_mm2 - b.mean_area_mm2).abs() < 1e-6);
    }
}
