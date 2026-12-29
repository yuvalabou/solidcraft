//! SLA printability analysis: sealed hollow cavities, external & self-shadowed inside overhangs,
//! and build-plate support shadow footprint + estimated support resin volume.
//!
//! Designed to run automatically in the background whenever parts are imported or reoriented in
//! SLA Studio without blocking the viewport.

use std::collections::HashMap;

use rayon::prelude::*;

use crate::model::{
    Aabb, BuildJob, InstanceId, PartId, TriMesh, clamp_finite, inv_rigid_point, inv_rigid_vec,
    rot_vec, transform_point,
};
use crate::shell::classify_internal_cavity_shells;
use crate::voxel::MeshBvh;

/// Default SLA overhang threshold in degrees from horizontal (confirmed `60°`).
pub const DEFAULT_SLA_OVERHANG_ANGLE_DEG: f32 = 60.0;

/// Configuration for [`analyze_sla_job`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlaAnalysisConfig {
    /// Downward surfaces inclined shallower than this angle from horizontal (`0..=89°`)
    /// are flagged as overhangs (`n.z < -cos(overhang_angle_deg)`). Default: `60.0°`.
    pub overhang_angle_deg: f32,
    /// Minimum enclosed volume (mm³) for a sealed cavity shell to be reported. Default: `10.0`.
    pub min_cavity_volume_mm3: f64,
    /// XY grid cell size (mm) used to rasterize projected support shadow area. Default: `1.0`.
    pub shadow_grid_pitch_mm: f32,
    /// Height above the build plate (`min_z_mm`) below which flat base faces are ignored. Default: `0.2`.
    pub floor_clearance_mm: f32,
    /// Fraction (`0.01..=1.0`) of empty volume beneath overhangs filled by support structures. Default: `0.15`.
    pub support_fill_fraction: f64,
}

impl Default for SlaAnalysisConfig {
    fn default() -> Self {
        Self {
            overhang_angle_deg: DEFAULT_SLA_OVERHANG_ANGLE_DEG,
            min_cavity_volume_mm3: 10.0,
            shadow_grid_pitch_mm: 1.0,
            floor_clearance_mm: 0.2,
            support_fill_fraction: 0.15,
        }
    }
}

impl SlaAnalysisConfig {
    /// Return a finite, range-clamped copy safe for hostile inputs.
    #[must_use]
    pub fn sanitized(self) -> Self {
        let min_cavity_volume_mm3 = if self.min_cavity_volume_mm3.is_finite() {
            self.min_cavity_volume_mm3.clamp(0.1, 1e9)
        } else {
            10.0
        };
        let support_fill_fraction = if self.support_fill_fraction.is_finite() {
            self.support_fill_fraction.clamp(0.01, 1.0)
        } else {
            0.15
        };
        Self {
            overhang_angle_deg: clamp_finite(
                self.overhang_angle_deg,
                DEFAULT_SLA_OVERHANG_ANGLE_DEG,
                5.0,
                89.0,
            ),
            min_cavity_volume_mm3,
            shadow_grid_pitch_mm: clamp_finite(self.shadow_grid_pitch_mm, 1.0, 0.25, 10.0),
            floor_clearance_mm: clamp_finite(self.floor_clearance_mm, 0.2, 0.0, 5.0),
            support_fill_fraction,
        }
    }
}

/// Classification of a downward-facing overhang triangle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OverhangKind {
    /// Unobstructed path directly down to the build plate.
    External,
    /// Self-shadowed by another surface of the same part directly below (`-Z`).
    Inside,
}

/// Single world-space overhang triangle for 3D viewport highlighting.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OverhangFace {
    pub instance_id: InstanceId,
    pub verts: [[f32; 3]; 3],
    pub normal: [f32; 3],
    pub kind: OverhangKind,
    /// Normalized severity in `0.0..=1.0` (`1.0` = flat horizontal overhang `n.z = -1`).
    pub severity: f32,
}

/// Single world-space sealed internal cavity detected inside a part instance.
#[derive(Debug, Clone, PartialEq)]
pub struct CavityFinding {
    pub instance_id: InstanceId,
    pub part_id: PartId,
    pub part_name: String,
    pub bounds: Aabb,
    pub volume_mm3: f64,
    /// World-space triangles of the trapped cavity shell for translucent highlighting.
    pub triangles: Vec<[[f32; 3]; 3]>,
}

/// Single projected support shadow cell rendered on the build plate (`Z = min_z + 0.08`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShadowQuad {
    pub min_x: f32,
    pub min_y: f32,
    pub max_x: f32,
    pub max_y: f32,
    pub z_mm: f32,
    pub is_internal: bool,
}

/// Per-instance support shadow & volume breakdown.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SupportShadowReport {
    /// Projected XY area (mm²) of external overhangs reaching the build plate.
    pub external_shadow_area_mm2: f64,
    /// Projected XY area (mm²) of self-shadowed inside overhangs.
    pub internal_shadow_area_mm2: f64,
    /// Total support shadow footprint (mm²).
    pub total_shadow_area_mm2: f64,
    /// Estimated support resin volume (cm³) = `under_overhang_vol * support_fill_fraction`.
    pub estimated_support_volume_cm3: f64,
}

/// Per-part SLA quoting metrics fed into [`crate::report::QuoteOptions`].
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SlaPartQuoteMetrics {
    /// Overhang surface area needing supports (cm²).
    pub support_area_cm2: f64,
    /// Estimated support resin volume (cm³).
    pub support_vol_cm3: f64,
    /// Projected support shadow footprint area (cm²).
    pub shadow_area_cm2: f64,
    /// True if at least one sealed cavity was detected on this part.
    pub has_cavities: bool,
    /// True if at least one inside (self-shadowed) overhang was detected on this part.
    pub has_inside_overhangs: bool,
}

/// Per-instance summary displayed in the SLA Analysis sidebar.
#[derive(Debug, Clone, PartialEq)]
pub struct PartSlaSummary {
    pub instance_id: InstanceId,
    pub part_id: PartId,
    pub name: String,
    pub cavity_count: usize,
    pub cavity_volume_cm3: f64,
    pub external_overhang_tris: usize,
    pub inside_overhang_tris: usize,
    pub external_overhang_area_cm2: f64,
    pub inside_overhang_area_cm2: f64,
    pub shadow: SupportShadowReport,
}

impl PartSlaSummary {
    /// Returns `true` if this part has any flagged cavity, overhang, or support shadow.
    pub fn has_any_issue(&self) -> bool {
        self.cavity_count > 0
            || self.external_overhang_tris > 0
            || self.inside_overhang_tris > 0
    }
}

/// Aggregate counters powering the default-raised bottom-right viewport alert badges.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SlaIssueSummary {
    pub total_cavities: usize,
    pub cavity_part_count: usize,
    pub total_cavity_volume_cm3: f64,
    pub external_overhang_part_count: usize,
    pub inside_overhang_part_count: usize,
    pub total_external_overhang_area_cm2: f64,
    pub total_inside_overhang_area_cm2: f64,
    pub total_shadow_area_cm2: f64,
    pub total_support_volume_cm3: f64,
}

impl SlaIssueSummary {
    /// Returns `true` when at least one SLA printability finding should be raised.
    pub fn has_alerts(&self) -> bool {
        self.total_cavities > 0
            || self.inside_overhang_part_count > 0
            || self.total_shadow_area_cm2 > 0.05
    }
}

/// Complete SLA printability analysis report for a [`BuildJob`].
#[derive(Debug, Clone, PartialEq)]
pub struct SlaAnalysisReport {
    pub config: SlaAnalysisConfig,
    pub summary: SlaIssueSummary,
    pub parts: Vec<PartSlaSummary>,
    pub cavities: Vec<CavityFinding>,
    pub overhang_faces: Vec<OverhangFace>,
    pub shadow_quads: Vec<ShadowQuad>,
}

impl SlaAnalysisReport {
    /// Build a per-`PartId` quoting metrics map (averaged across visible instances of each part).
    pub fn quote_metrics_by_part(&self) -> HashMap<u32, SlaPartQuoteMetrics> {
        let mut accum: HashMap<u32, (SlaPartQuoteMetrics, usize)> = HashMap::new();
        for p in &self.parts {
            let entry = accum
                .entry(p.part_id.0)
                .or_insert_with(|| (SlaPartQuoteMetrics::default(), 0));
            entry.0.support_area_cm2 +=
                p.external_overhang_area_cm2 + p.inside_overhang_area_cm2;
            entry.0.support_vol_cm3 += p.shadow.estimated_support_volume_cm3;
            entry.0.shadow_area_cm2 += p.shadow.total_shadow_area_mm2 / 100.0;
            entry.0.has_cavities |= p.cavity_count > 0;
            entry.0.has_inside_overhangs |= p.inside_overhang_tris > 0;
            entry.1 += 1;
        }
        accum
            .into_iter()
            .map(|(pid, (mut m, n))| {
                let nf = n.max(1) as f64;
                m.support_area_cm2 /= nf;
                m.support_vol_cm3 /= nf;
                m.shadow_area_cm2 /= nf;
                (pid, m)
            })
            .collect()
    }
}

#[derive(Debug, Clone)]
struct LocalCavity {
    volume_mm3: f64,
    triangles: Vec<[[f32; 3]; 3]>,
}

fn tri_area_f64(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> f64 {
    let ab = [
        f64::from(b[0] - a[0]),
        f64::from(b[1] - a[1]),
        f64::from(b[2] - a[2]),
    ];
    let ac = [
        f64::from(c[0] - a[0]),
        f64::from(c[1] - a[1]),
        f64::from(c[2] - a[2]),
    ];
    let cx = ab[1] * ac[2] - ab[2] * ac[1];
    let cy = ab[2] * ac[0] - ab[0] * ac[2];
    let cz = ab[0] * ac[1] - ab[1] * ac[0];
    0.5 * (cx * cx + cy * cy + cz * cz).sqrt()
}

fn compute_local_cavities(mesh: &TriMesh, min_vol_mm3: f64) -> Vec<LocalCavity> {
    let Ok((shells, _keep, cavities)) = classify_internal_cavity_shells(mesh) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for idx in cavities {
        let Some(shell) = shells.get(idx) else {
            continue;
        };
        let vol = shell.volume_mm3.abs();
        if !vol.is_finite() || vol < min_vol_mm3 {
            continue;
        }
        let mut tris = Vec::with_capacity(shell.indices.len());
        for &[i0, i1, i2] in &shell.indices {
            if let (Some(&a), Some(&b), Some(&c)) = (
                shell.positions.get(i0 as usize),
                shell.positions.get(i1 as usize),
                shell.positions.get(i2 as usize),
            ) {
                tris.push([a, b, c]);
            }
        }
        if !tris.is_empty() {
            out.push(LocalCavity {
                volume_mm3: vol,
                triangles: tris,
            });
        }
    }
    out
}

#[inline]
fn point_in_tri_2d(px: f32, py: f32, a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> Option<[f32; 3]> {
    let v0x = b[0] - a[0];
    let v0y = b[1] - a[1];
    let v1x = c[0] - a[0];
    let v1y = c[1] - a[1];
    let denom = v0x * v1y - v1x * v0y;
    if denom.abs() < 1e-8 {
        return None;
    }
    let vx = px - a[0];
    let vy = py - a[1];
    let u = (vx * v1y - v1x * vy) / denom;
    let v = (v0x * vy - vx * v0y) / denom;
    let w = 1.0 - u - v;
    if u >= -1e-4 && v >= -1e-4 && w >= -1e-4 {
        Some([w, u, v])
    } else {
        None
    }
}

struct InstanceAnalysisOutput {
    summary: PartSlaSummary,
    cavities: Vec<CavityFinding>,
    overhang_faces: Vec<OverhangFace>,
    shadow_quads: Vec<ShadowQuad>,
}

/// Analyze all visible part instances in `job` for SLA printability issues.
pub fn analyze_sla_job(job: &BuildJob, raw_cfg: SlaAnalysisConfig) -> SlaAnalysisReport {
    let cfg = raw_cfg.sanitized();
    let cos_thresh = cfg.overhang_angle_deg.to_radians().cos();
    let nz_cutoff = -cos_thresh;
    let floor_z = job.min_z_mm + cfg.floor_clearance_mm;
    let shadow_z = job.min_z_mm + 0.08;

    // Collect visible instances and deduplicate expensive prototype precomputation (BVH + cavities).
    let visible_indices: Vec<usize> = job
        .instances
        .iter()
        .enumerate()
        .filter(|(_, inst)| job.is_instance_visible(inst) && job.part(inst.part_id).is_some())
        .map(|(i, _)| i)
        .collect();

    let mut unique_part_ids: Vec<PartId> = Vec::new();
    for &i in &visible_indices {
        let pid = job.instances[i].part_id;
        if !unique_part_ids.contains(&pid) {
            unique_part_ids.push(pid);
        }
    }

    let proto_cache: HashMap<PartId, (MeshBvh, Vec<LocalCavity>)> = unique_part_ids
        .par_iter()
        .filter_map(|&pid| {
            let proto = job.part(pid)?;
            let bvh = MeshBvh::build(&proto.mesh);
            let cavities = compute_local_cavities(&proto.mesh, cfg.min_cavity_volume_mm3);
            Some((pid, (bvh, cavities)))
        })
        .collect();

    let outputs: Vec<InstanceAnalysisOutput> = visible_indices
        .par_iter()
        .filter_map(|&inst_idx| {
            let inst = job.instances.get(inst_idx)?;
            let proto = job.part(inst.part_id)?;
            let (bvh, local_cavities) = proto_cache.get(&inst.part_id)?;
            let mesh = &proto.mesh;
            let tr = &inst.transform;

            // 1. Transform sealed internal cavity shells to world space.
            let mut cavities = Vec::with_capacity(local_cavities.len());
            let mut cavity_vol_mm3 = 0.0_f64;
            for lc in local_cavities {
                let mut lo = [f32::INFINITY; 3];
                let mut hi = [f32::NEG_INFINITY; 3];
                let mut world_tris = Vec::with_capacity(lc.triangles.len());
                for tri in &lc.triangles {
                    let wa = transform_point(tr, tri[0]);
                    let wb = transform_point(tr, tri[1]);
                    let wc = transform_point(tr, tri[2]);
                    for p in [wa, wb, wc] {
                        for k in 0..3 {
                            lo[k] = lo[k].min(p[k]);
                            hi[k] = hi[k].max(p[k]);
                        }
                    }
                    world_tris.push([wa, wb, wc]);
                }
                cavity_vol_mm3 += lc.volume_mm3;
                cavities.push(CavityFinding {
                    instance_id: inst.id,
                    part_id: inst.part_id,
                    part_name: proto.name.clone(),
                    bounds: [lo, hi],
                    volume_mm3: lc.volume_mm3,
                    triangles: world_tris,
                });
            }

            // 2. Classify external vs. self-shadowed inside overhangs via local-space -Z raycast.
            let local_down = inv_rigid_vec(tr, [0.0, 0.0, -1.0]);
            let mut overhang_faces = Vec::new();
            let mut ext_tris = 0usize;
            let mut int_tris = 0usize;
            let mut ext_area_mm2 = 0.0_f64;
            let mut int_area_mm2 = 0.0_f64;

            // Track world bounds of overhang triangles for compact per-part XY shadow grid.
            let mut oh_min_x = f32::INFINITY;
            let mut oh_min_y = f32::INFINITY;
            let mut oh_max_x = f32::NEG_INFINITY;
            let mut oh_max_y = f32::NEG_INFINITY;
            let mut oh_support_base: Vec<f32> = Vec::new();

            for (tri_i, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
                let (Some(&la), Some(&lb), Some(&lc), Some(&ln)) = (
                    mesh.positions.get(i0 as usize),
                    mesh.positions.get(i1 as usize),
                    mesh.positions.get(i2 as usize),
                    mesh.tri_normals.get(tri_i),
                ) else {
                    continue;
                };
                let wn = rot_vec(tr, ln);
                let wn_len = (wn[0] * wn[0] + wn[1] * wn[1] + wn[2] * wn[2]).sqrt();
                if wn_len <= 1e-7 {
                    continue;
                }
                let wn = [wn[0] / wn_len, wn[1] / wn_len, wn[2] / wn_len];
                if wn[2] >= nz_cutoff {
                    continue;
                }
                let wa = transform_point(tr, la);
                let wb = transform_point(tr, lb);
                let wc = transform_point(tr, lc);
                let centroid_w = [
                    (wa[0] + wb[0] + wc[0]) / 3.0,
                    (wa[1] + wb[1] + wc[1]) / 3.0,
                    (wa[2] + wb[2] + wc[2]) / 3.0,
                ];
                if centroid_w[2] <= floor_z {
                    continue;
                }

                let area = tri_area_f64(wa, wb, wc);
                if !area.is_finite() || area <= 1e-7 {
                    continue;
                }

                // Cast downward ray from slightly below centroid in local coordinates.
                let origin_w = [centroid_w[0], centroid_w[1], centroid_w[2] - 0.05];
                let origin_l = inv_rigid_point(tr, origin_w);
                let max_dist = (centroid_w[2] - job.min_z_mm).max(0.1);
                let hit = bvh.raycast(mesh, origin_l, local_down, 1e-3, max_dist, Some(tri_i));

                let (kind, base_z) = match hit {
                    Some((t, _)) => (OverhangKind::Inside, (origin_w[2] - t).max(job.min_z_mm)),
                    None => (OverhangKind::External, job.min_z_mm),
                };

                let denom = (1.0 - cos_thresh).max(1e-4);
                let severity = ((-wn[2] - cos_thresh) / denom).clamp(0.0, 1.0);

                match kind {
                    OverhangKind::External => {
                        ext_tris += 1;
                        ext_area_mm2 += area;
                    }
                    OverhangKind::Inside => {
                        int_tris += 1;
                        int_area_mm2 += area;
                    }
                }
                for p in [wa, wb, wc] {
                    oh_min_x = oh_min_x.min(p[0]);
                    oh_min_y = oh_min_y.min(p[1]);
                    oh_max_x = oh_max_x.max(p[0]);
                    oh_max_y = oh_max_y.max(p[1]);
                }
                overhang_faces.push(OverhangFace {
                    instance_id: inst.id,
                    verts: [wa, wb, wc],
                    normal: wn,
                    kind,
                    severity,
                });
                oh_support_base.push(base_z);
            }

            // 3. Rasterize projected XY support shadow area & estimate support volume.
            let mut shadow = SupportShadowReport::default();
            let mut shadow_quads = Vec::new();
            if !overhang_faces.is_empty() && oh_min_x.is_finite() && oh_max_x > oh_min_x {
                let span_x = (oh_max_x - oh_min_x).max(0.1);
                let span_y = (oh_max_y - oh_min_y).max(0.1);
                // Keep per-part grid bounded (<= ~40,000 cells) even on 700x700 RAPLASS beds.
                let min_pitch = ((span_x * span_y) / 40_000.0).sqrt();
                let pitch = cfg.shadow_grid_pitch_mm.max(min_pitch).max(0.25);
                let nx = ((span_x / pitch).ceil() as usize).clamp(1, 256);
                let ny = ((span_y / pitch).ceil() as usize).clamp(1, 256);
                let cell_area_mm2 = f64::from(pitch) * f64::from(pitch);

                // Per cell: 0 = empty, 1 = external, 2 = internal; plus accumulated support height.
                let mut cell_kind = vec![0_u8; nx * ny];
                let mut cell_height = vec![0.0_f32; nx * ny];

                for (face, &base_z) in overhang_faces.iter().zip(&oh_support_base) {
                    let [a, b, c] = face.verts;
                    let t_min_x = a[0].min(b[0]).min(c[0]);
                    let t_max_x = a[0].max(b[0]).max(c[0]);
                    let t_min_y = a[1].min(b[1]).min(c[1]);
                    let t_max_y = a[1].max(b[1]).max(c[1]);

                    let ix0 = (((t_min_x - oh_min_x) / pitch).floor().max(0.0) as usize).min(nx - 1);
                    let ix1 = (((t_max_x - oh_min_x) / pitch).floor().max(0.0) as usize).min(nx - 1);
                    let iy0 = (((t_min_y - oh_min_y) / pitch).floor().max(0.0) as usize).min(ny - 1);
                    let iy1 = (((t_max_y - oh_min_y) / pitch).floor().max(0.0) as usize).min(ny - 1);

                    let k_val = match face.kind {
                        OverhangKind::External => 1_u8,
                        OverhangKind::Inside => 2_u8,
                    };

                    for iy in iy0..=iy1 {
                        let py = oh_min_y + (iy as f32 + 0.5) * pitch;
                        for ix in ix0..=ix1 {
                            let px = oh_min_x + (ix as f32 + 0.5) * pitch;
                            if let Some([w, u, v]) = point_in_tri_2d(px, py, a, b, c) {
                                let z_top = w * a[2] + u * b[2] + v * c[2];
                                let h = (z_top - base_z).max(0.0);
                                let idx = iy * nx + ix;
                                if cell_kind[idx] < k_val {
                                    cell_kind[idx] = k_val;
                                }
                                if h > cell_height[idx] {
                                    cell_height[idx] = h;
                                }
                            }
                        }
                    }
                }

                let mut ext_cells = 0usize;
                let mut int_cells = 0usize;
                let mut under_vol_mm3 = 0.0_f64;

                // Row-run merge contiguous cells of the same kind to keep GPU quad counts compact.
                for iy in 0..ny {
                    let y0 = oh_min_y + iy as f32 * pitch;
                    let y1 = y0 + pitch;
                    let mut ix = 0;
                    while ix < nx {
                        let k = cell_kind[iy * nx + ix];
                        if k == 0 {
                            ix += 1;
                            continue;
                        }
                        let run_start = ix;
                        while ix < nx && cell_kind[iy * nx + ix] == k {
                            let h = cell_height[iy * nx + ix];
                            under_vol_mm3 += cell_area_mm2 * f64::from(h);
                            if k == 2 {
                                int_cells += 1;
                            } else {
                                ext_cells += 1;
                            }
                            ix += 1;
                        }
                        let x0 = oh_min_x + run_start as f32 * pitch;
                        let x1 = oh_min_x + ix as f32 * pitch;
                        shadow_quads.push(ShadowQuad {
                            min_x: x0,
                            min_y: y0,
                            max_x: x1,
                            max_y: y1,
                            z_mm: shadow_z,
                            is_internal: k == 2,
                        });
                    }
                }

                shadow.external_shadow_area_mm2 = ext_cells as f64 * cell_area_mm2;
                shadow.internal_shadow_area_mm2 = int_cells as f64 * cell_area_mm2;
                shadow.total_shadow_area_mm2 =
                    shadow.external_shadow_area_mm2 + shadow.internal_shadow_area_mm2;
                shadow.estimated_support_volume_cm3 =
                    (under_vol_mm3 * cfg.support_fill_fraction) / 1_000.0;
            }

            let summary = PartSlaSummary {
                instance_id: inst.id,
                part_id: inst.part_id,
                name: proto.name.clone(),
                cavity_count: cavities.len(),
                cavity_volume_cm3: cavity_vol_mm3 / 1_000.0,
                external_overhang_tris: ext_tris,
                inside_overhang_tris: int_tris,
                external_overhang_area_cm2: ext_area_mm2 / 100.0,
                inside_overhang_area_cm2: int_area_mm2 / 100.0,
                shadow,
            };

            Some(InstanceAnalysisOutput {
                summary,
                cavities,
                overhang_faces,
                shadow_quads,
            })
        })
        .collect();

    let mut summary = SlaIssueSummary::default();
    let mut parts = Vec::with_capacity(outputs.len());
    let mut cavities = Vec::new();
    let mut overhang_faces = Vec::new();
    let mut shadow_quads = Vec::new();

    for out in outputs {
        if out.summary.cavity_count > 0 {
            summary.total_cavities += out.summary.cavity_count;
            summary.cavity_part_count += 1;
            summary.total_cavity_volume_cm3 += out.summary.cavity_volume_cm3;
        }
        if out.summary.external_overhang_tris > 0 {
            summary.external_overhang_part_count += 1;
            summary.total_external_overhang_area_cm2 += out.summary.external_overhang_area_cm2;
        }
        if out.summary.inside_overhang_tris > 0 {
            summary.inside_overhang_part_count += 1;
            summary.total_inside_overhang_area_cm2 += out.summary.inside_overhang_area_cm2;
        }
        summary.total_shadow_area_cm2 += out.summary.shadow.total_shadow_area_mm2 / 100.0;
        summary.total_support_volume_cm3 += out.summary.shadow.estimated_support_volume_cm3;

        parts.push(out.summary);
        cavities.extend(out.cavities);
        overhang_faces.extend(out.overhang_faces);
        shadow_quads.extend(out.shadow_quads);
    }

    // Sort parts with highest severity issues first (cavities -> inside overhangs -> shadow area).
    parts.sort_by(|a, b| {
        b.cavity_count
            .cmp(&a.cavity_count)
            .then_with(|| b.inside_overhang_tris.cmp(&a.inside_overhang_tris))
            .then_with(|| {
                b.shadow
                    .total_shadow_area_mm2
                    .total_cmp(&a.shadow.total_shadow_area_mm2)
            })
            .then_with(|| a.name.cmp(&b.name))
    });

    SlaAnalysisReport {
        config: cfg,
        summary,
        parts,
        cavities,
        overhang_faces,
        shadow_quads,
    }
}
