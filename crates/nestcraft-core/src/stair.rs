//! SLS layer stair-stepping analysis for shallow-angle mesh faces.
//!
//! In Powder Bed Fusion (SLS), faces inclined at a shallow non-zero angle `alpha`
//! to the horizontal XY build plane exhibit discrete layer terraces of horizontal
//! width `h / tan(alpha)`. Perfectly horizontal faces (`alpha ~ 0 deg`) sit on a
//! single slice layer and do not stair-step, while steep/vertical faces stack
//! cleanly along Z.

use std::collections::HashSet;

use crate::model::{BuildJob, InstanceId, Transform3x4, clamp_finite, transform_point};

/// Number of discrete severity color bands emitted for viewport highlighting.
pub const STAIR_BANDS: usize = 8;

/// Which surface orientations to include in stair-stepping analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StairDirection {
    /// Highlight both upward-facing and downward-facing shallow surfaces.
    #[default]
    Both,
    /// Highlight only upward-facing (`n_z > 0`) shallow surfaces.
    Upskin,
    /// Highlight only downward-facing (`n_z < 0`) shallow surfaces.
    Downskin,
}

/// Configuration parameters for shallow-angle stair-stepping analysis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StairConfig {
    /// Lower inclination cutoff in degrees (excludes flat horizontal faces sitting on one layer).
    pub min_angle_deg: f32,
    /// Upper inclination threshold in degrees (faces steeper than this are considered acceptable).
    pub max_angle_deg: f32,
    /// Build layer thickness in millimetres used to compute horizontal terrace width `h / tan(alpha)`.
    pub layer_thickness_mm: f32,
    /// Surface orientation filter (`Both`, `Upskin`, or `Downskin`).
    pub direction: StairDirection,
}

impl Default for StairConfig {
    fn default() -> Self {
        Self {
            min_angle_deg: 1.0,
            max_angle_deg: 25.0,
            layer_thickness_mm: 0.10,
            direction: StairDirection::Both,
        }
    }
}

impl StairConfig {
    /// Return a clamped, finite configuration safe for hostile inputs.
    #[must_use]
    pub fn sanitized(self) -> Self {
        let min_angle_deg = clamp_finite(self.min_angle_deg, 1.0, 0.1, 44.0);
        let max_angle_deg = clamp_finite(self.max_angle_deg, 25.0, min_angle_deg + 0.5, 60.0);
        let layer_thickness_mm = clamp_finite(self.layer_thickness_mm, 0.10, 0.02, 1.0);
        Self {
            min_angle_deg,
            max_angle_deg,
            layer_thickness_mm,
            direction: self.direction,
        }
    }
}

/// A single world-space mesh triangle flagged as prone to layer stair-stepping.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StairFace {
    /// World-space triangle vertices `[a, b, c]` in millimetres.
    pub verts: [[f32; 3]; 3],
    /// Outward unit world-space normal.
    pub normal: [f32; 3],
    /// Quantized severity band in `0..STAIR_BANDS` (`0` = mildest, `STAIR_BANDS - 1` = severest).
    pub band: u8,
}

/// Per-instance summary of stair-stepping exposure.
#[derive(Debug, Clone, PartialEq)]
pub struct PartStairSummary {
    /// Instance identifier.
    pub instance_id: InstanceId,
    /// Instance display name.
    pub name: String,
    /// Number of flagged shallow-angle triangles on this part.
    pub stair_tri_count: usize,
    /// Total non-degenerate triangles on this part.
    pub total_tri_count: usize,
    /// Surface area of flagged faces in mm².
    pub stair_area_mm2: f64,
    /// Total surface area of the part in mm².
    pub total_area_mm2: f64,
    /// Percentage of part surface area flagged (`0..=100`).
    pub stair_area_pct: f32,
    /// Shallowest flagged angle on this part in degrees, if any.
    pub worst_angle_deg: Option<f32>,
    /// Largest horizontal terrace step-over width in millimetres among flagged faces.
    pub max_step_width_mm: f32,
}

/// Build-wide stair-stepping analysis report.
#[derive(Debug, Clone, PartialEq)]
pub struct StairReport {
    /// Sanitized configuration used to compute this report.
    pub config: StairConfig,
    /// Total number of flagged triangles across analyzed parts.
    pub total_stair_tris: usize,
    /// Total surface area of flagged triangles in mm².
    pub total_stair_area_mm2: f64,
    /// Total surface area of all analyzed parts in mm².
    pub total_surface_area_mm2: f64,
    /// Percentage of analyzed surface area flagged (`0..=100`).
    pub stair_area_pct: f32,
    /// Number of analyzed parts with at least one flagged face.
    pub affected_part_count: usize,
    /// Shallowest flagged inclination angle across the build in degrees, if any.
    pub worst_angle_deg: Option<f32>,
    /// Largest horizontal terrace step-over width in millimetres across the build.
    pub max_step_width_mm: f32,
    /// Per-part breakdown sorted descending by affected area percentage, then area.
    pub parts: Vec<PartStairSummary>,
    /// Flagged world-space triangles ready for viewport overlay rendering.
    pub faces: Vec<StairFace>,
}

/// Map normalized stair-stepping severity `t` in `[0.0, 1.0]` to an RGBA color.
///
/// - `0.0` (mild, near `max_angle_deg`): warm amber `[255, 215, 50, 215]`
/// - `0.5` (moderate): vivid orange `[255, 125, 20, 225]`
/// - `1.0` (severe, near `min_angle_deg`): deep crimson `[235, 35, 35, 235]`
#[must_use]
pub fn stair_rgba(severity: f32) -> [u8; 4] {
    let t = clamp_finite(severity, 0.0, 0.0, 1.0);
    let (c0, c1, u) = if t < 0.5 {
        ([255.0_f32, 215.0, 50.0, 215.0], [255.0_f32, 125.0, 20.0, 225.0], t * 2.0)
    } else {
        (
            [255.0_f32, 125.0, 20.0, 225.0],
            [235.0_f32, 35.0, 35.0, 235.0],
            (t - 0.5) * 2.0,
        )
    };
    let lerp = |a: f32, b: f32| (a + (b - a) * u).round().clamp(0.0, 255.0) as u8;
    [
        lerp(c0[0], c1[0]),
        lerp(c0[1], c1[1]),
        lerp(c0[2], c1[2]),
        lerp(c0[3], c1[3]),
    ]
}

/// Representative normalized severity in `[0.0, 1.0]` for a discrete band index `0..STAIR_BANDS`.
#[must_use]
pub fn band_severity(band: usize) -> f32 {
    if STAIR_BANDS <= 1 {
        return 1.0;
    }
    let idx = band.min(STAIR_BANDS - 1);
    idx as f32 / (STAIR_BANDS - 1) as f32
}

/// Determinant of the upper-left 3x3 linear part of a [`Transform3x4`].
fn linear_det(m: &Transform3x4) -> f32 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

/// Analyze shallow-angle stair-stepping faces across visible parts in `job`.
///
/// When `selected_filter` is `Some(ids)`, only visible instances whose ID is in `ids`
/// are analyzed.
#[must_use]
pub fn analyze_stair_stepping(
    job: &BuildJob,
    config: StairConfig,
    selected_filter: Option<&HashSet<InstanceId>>,
) -> StairReport {
    let cfg = config.sanitized();
    let angle_span = (cfg.max_angle_deg - cfg.min_angle_deg).max(1e-3);

    let mut parts = Vec::new();
    let mut faces = Vec::new();
    let mut total_stair_tris = 0_usize;
    let mut total_stair_area_mm2 = 0.0_f64;
    let mut total_surface_area_mm2 = 0.0_f64;
    let mut affected_part_count = 0_usize;
    let mut worst_angle_deg: Option<f32> = None;
    let mut max_step_width_mm = 0.0_f32;

    for inst in &job.instances {
        if !job.is_instance_visible(inst) {
            continue;
        }
        if let Some(filter) = selected_filter
            && !filter.contains(&inst.id)
        {
            continue;
        }
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };

        let mirrored = linear_det(&inst.transform) < 0.0;
        let mut part_stair_tris = 0_usize;
        let mut part_total_tris = 0_usize;
        let mut part_stair_area = 0.0_f64;
        let mut part_total_area = 0.0_f64;
        let mut part_worst_angle: Option<f32> = None;
        let mut part_max_step = 0.0_f32;

        for tri in &proto.mesh.indices {
            let (Some(&la), Some(&lb), Some(&lc)) = (
                proto.mesh.positions.get(tri[0] as usize),
                proto.mesh.positions.get(tri[1] as usize),
                proto.mesh.positions.get(tri[2] as usize),
            ) else {
                continue;
            };
            let a = transform_point(&inst.transform, la);
            let b = transform_point(&inst.transform, lb);
            let c = transform_point(&inst.transform, lc);

            let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let cx = e1[1] * e2[2] - e1[2] * e2[1];
            let cy = e1[2] * e2[0] - e1[0] * e2[2];
            let cz = e1[0] * e2[1] - e1[1] * e2[0];
            let len = (cx * cx + cy * cy + cz * cz).sqrt();
            if !len.is_finite() || len <= 1e-12 {
                continue;
            }

            let area = 0.5 * f64::from(len);
            part_total_tris += 1;
            part_total_area += area;

            let sign = if mirrored { -1.0_f32 } else { 1.0_f32 };
            let nx = sign * cx / len;
            let ny = sign * cy / len;
            let nz = sign * cz / len;

            let dir_ok = match cfg.direction {
                StairDirection::Both => true,
                StairDirection::Upskin => nz > 0.0,
                StairDirection::Downskin => nz < 0.0,
            };
            if !dir_ok {
                continue;
            }

            let alpha_rad = nz.abs().clamp(0.0, 1.0).acos();
            let alpha_deg = alpha_rad.to_degrees();
            if alpha_deg < cfg.min_angle_deg || alpha_deg > cfg.max_angle_deg {
                continue;
            }

            let tan_a = alpha_rad.tan();
            let step_w = if tan_a.is_finite() && tan_a > 1e-5 {
                cfg.layer_thickness_mm / tan_a
            } else {
                0.0
            };

            let severity = ((cfg.max_angle_deg - alpha_deg) / angle_span).clamp(0.0, 1.0);
            let band = ((severity * (STAIR_BANDS - 1) as f32).round() as usize).min(STAIR_BANDS - 1) as u8;

            part_stair_tris += 1;
            part_stair_area += area;
            part_worst_angle = Some(match part_worst_angle {
                Some(prev) => prev.min(alpha_deg),
                None => alpha_deg,
            });
            if step_w > part_max_step {
                part_max_step = step_w;
            }

            faces.push(StairFace {
                verts: if mirrored { [a, c, b] } else { [a, b, c] },
                normal: [nx, ny, nz],
                band,
            });
        }

        total_stair_tris += part_stair_tris;
        total_stair_area_mm2 += part_stair_area;
        total_surface_area_mm2 += part_total_area;
        if part_stair_tris > 0 {
            affected_part_count += 1;
        }
        if let Some(wa) = part_worst_angle {
            worst_angle_deg = Some(match worst_angle_deg {
                Some(prev) => prev.min(wa),
                None => wa,
            });
        }
        if part_max_step > max_step_width_mm {
            max_step_width_mm = part_max_step;
        }

        let stair_area_pct = if part_total_area > 1e-9 {
            ((part_stair_area / part_total_area) * 100.0).clamp(0.0, 100.0) as f32
        } else {
            0.0
        };

        parts.push(PartStairSummary {
            instance_id: inst.id,
            name: proto.name.clone(),
            stair_tri_count: part_stair_tris,
            total_tri_count: part_total_tris,
            stair_area_mm2: part_stair_area,
            total_area_mm2: part_total_area,
            stair_area_pct,
            worst_angle_deg: part_worst_angle,
            max_step_width_mm: part_max_step,
        });
    }

    parts.sort_by(|a, b| {
        b.stair_area_pct
            .total_cmp(&a.stair_area_pct)
            .then_with(|| b.stair_area_mm2.total_cmp(&a.stair_area_mm2))
            .then_with(|| a.name.cmp(&b.name))
    });

    let stair_area_pct = if total_surface_area_mm2 > 1e-9 {
        ((total_stair_area_mm2 / total_surface_area_mm2) * 100.0).clamp(0.0, 100.0) as f32
    } else {
        0.0
    };

    StairReport {
        config: cfg,
        total_stair_tris,
        total_stair_area_mm2,
        total_surface_area_mm2,
        stair_area_pct,
        affected_part_count,
        worst_angle_deg,
        max_step_width_mm,
        parts,
        faces,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{BuildJob, MachineProfile, TriMesh, transform_from_translation_euler_deg};

    fn unit_cube_mesh(size: f32) -> std::sync::Arc<TriMesh> {
        let s = size;
        let positions = vec![
            [0.0, 0.0, 0.0],
            [s, 0.0, 0.0],
            [s, s, 0.0],
            [0.0, s, 0.0],
            [0.0, 0.0, s],
            [s, 0.0, s],
            [s, s, s],
            [0.0, s, s],
        ];
        let indices = vec![
            // Bottom (-Z)
            [0, 2, 1],
            [0, 3, 2],
            // Top (+Z)
            [4, 5, 6],
            [4, 6, 7],
            // Front (-Y)
            [0, 1, 5],
            [0, 5, 4],
            // Back (+Y)
            [2, 3, 7],
            [2, 7, 6],
            // Left (-X)
            [0, 4, 7],
            [0, 7, 3],
            // Right (+X)
            [1, 2, 6],
            [1, 6, 5],
        ];
        std::sync::Arc::new(TriMesh::from_indexed(positions, indices).expect("valid cube"))
    }

    #[test]
    fn axis_aligned_cube_has_zero_stair_faces() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let pid = job.add_part("Cube", unit_cube_mesh(20.0));
        job.add_instance(pid, transform_from_translation_euler_deg([10.0, 10.0, 0.0], [0.0, 0.0, 0.0]))
            .expect("instance");

        let rep = analyze_stair_stepping(&job, StairConfig::default(), None);
        assert_eq!(rep.total_stair_tris, 0);
        assert_eq!(rep.affected_part_count, 0);
        assert!(rep.faces.is_empty());
        assert!(rep.worst_angle_deg.is_none());
        assert_eq!(rep.parts.len(), 1);
        assert_eq!(rep.parts[0].total_tri_count, 12);
    }

    #[test]
    fn tilted_cube_flags_top_and_bottom_faces_with_expected_step_width() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let pid = job.add_part("Cube", unit_cube_mesh(20.0));
        job.add_instance(
            pid,
            transform_from_translation_euler_deg([10.0, 10.0, 10.0], [10.0, 0.0, 0.0]),
        )
        .expect("instance");

        let cfg = StairConfig {
            min_angle_deg: 1.0,
            max_angle_deg: 25.0,
            layer_thickness_mm: 0.10,
            direction: StairDirection::Both,
        };
        let rep = analyze_stair_stepping(&job, cfg, None);

        // Top (+Z tilted 10 deg) and bottom (-Z tilted 10 deg) = 4 triangles; 4 sides are 80 deg or 90 deg.
        assert_eq!(rep.total_stair_tris, 4);
        assert_eq!(rep.affected_part_count, 1);
        let worst = rep.worst_angle_deg.expect("worst angle");
        assert!((worst - 10.0).abs() < 0.05, "expected ~10 deg, got {worst}");
        let expected_step = 0.10 / 10.0_f32.to_radians().tan();
        assert!(
            (rep.max_step_width_mm - expected_step).abs() < 0.01,
            "expected ~{expected_step:.3} mm, got {:.3} mm",
            rep.max_step_width_mm
        );
        // 2 of 6 equal faces = 33.33% area
        assert!((rep.stair_area_pct - 33.333).abs() < 0.2);
    }

    #[test]
    fn upskin_and_downskin_filters_split_faces_including_mirrored_transform() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let pid = job.add_part("Cube", unit_cube_mesh(20.0));
        let mut tr = transform_from_translation_euler_deg([10.0, 10.0, 10.0], [12.0, 0.0, 0.0]);
        // Mirror along X (negative determinant)
        tr[0][0] = -tr[0][0];
        tr[0][1] = -tr[0][1];
        tr[0][2] = -tr[0][2];
        job.add_instance(pid, tr).expect("instance");

        let up = analyze_stair_stepping(
            &job,
            StairConfig {
                direction: StairDirection::Upskin,
                ..StairConfig::default()
            },
            None,
        );
        let down = analyze_stair_stepping(
            &job,
            StairConfig {
                direction: StairDirection::Downskin,
                ..StairConfig::default()
            },
            None,
        );
        assert_eq!(up.total_stair_tris, 2);
        assert_eq!(down.total_stair_tris, 2);
        assert!(up.faces.iter().all(|f| f.normal[2] > 0.0));
        assert!(down.faces.iter().all(|f| f.normal[2] < 0.0));
    }

    #[test]
    fn selected_filter_restricts_analysis_scope() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let pid = job.add_part("Cube", unit_cube_mesh(20.0));
        let a = job
            .add_instance(
                pid,
                transform_from_translation_euler_deg([10.0, 10.0, 10.0], [15.0, 0.0, 0.0]),
            )
            .expect("a");
        let b = job
            .add_instance(
                pid,
                transform_from_translation_euler_deg([50.0, 10.0, 10.0], [15.0, 0.0, 0.0]),
            )
            .expect("b");

        let mut filter = HashSet::new();
        filter.insert(a);
        let rep = analyze_stair_stepping(&job, StairConfig::default(), Some(&filter));
        assert_eq!(rep.parts.len(), 1);
        assert_eq!(rep.parts[0].instance_id, a);
        assert_ne!(rep.parts[0].instance_id, b);
        assert_eq!(rep.total_stair_tris, 4);
    }

    #[test]
    fn hostile_config_values_clamp_safely() {
        let cfg = StairConfig {
            min_angle_deg: f32::NAN,
            max_angle_deg: f32::INFINITY,
            layer_thickness_mm: -5.0,
            direction: StairDirection::Both,
        }
        .sanitized();
        assert!(cfg.min_angle_deg.is_finite() && cfg.min_angle_deg >= 0.1);
        assert!(cfg.max_angle_deg.is_finite() && cfg.max_angle_deg > cfg.min_angle_deg);
        assert!(cfg.layer_thickness_mm.is_finite() && cfg.layer_thickness_mm >= 0.02);

        let c_nan = stair_rgba(f32::NAN);
        assert_eq!(c_nan, stair_rgba(0.0));
    }
}
