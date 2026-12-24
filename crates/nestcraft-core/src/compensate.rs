//! SLS Z-compensation: trim downward-facing surfaces upward (`+Z`) to compensate for
//! bottom-layer laser penetration / cure-through growth in powder-bed SLS.
//!
//! Operates directly on the triangle mesh in world (print) orientation:
//! - Preserves watertight manifold topology without remeshing coplanar walls.
//! - Supports `AllDownFacing` (all overhangs/downskins) or `BottomOnly`.
//! - Supports `Smooth` angle-weighted falloff or `Uniform` constant shift.
//! - Uses BVH upward raycasting + incident-triangle anti-inversion checks to prevent
//!   self-intersections and protect thin walls.

use std::sync::atomic::{AtomicBool, Ordering};

use crate::model::{TriMesh, compute_face_normal, triangle_area};
use crate::voxel::MeshBvh;
use crate::{NestCraftError, Result};

/// Tolerance in millimetres for [`ZCompScope::BottomOnly`] surface detection.
const BOTTOM_ONLY_TOL_MM: f32 = 0.1;

/// Minimum effective angle in degrees so `0°` still matches horizontal faces under f32 rounding.
const MIN_EFFECTIVE_ANGLE_DEG: f32 = 0.5;

/// Which down-facing surfaces receive Z-compensation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ZCompScope {
    /// Compensate all downward-facing surfaces (bottom faces, overhangs, horizontal hole roofs).
    #[default]
    AllDownFacing,
    /// Compensate only downward-facing surfaces at the lowest Z level of the part.
    BottomOnly,
}

/// How Z-compensation scales with overhang angle between `0°` (horizontal `-Z`) and `max_angle_deg`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ZCompFalloff {
    /// Full `amount_mm` on horizontal `-Z` faces, tapering smoothly to `0` at `max_angle_deg`.
    #[default]
    Smooth,
    /// Constant `amount_mm` across all down-facing surfaces up to `max_angle_deg`.
    Uniform,
}

/// Configuration options for [`apply_z_compensation`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ZCompOptions {
    /// Upward `+Z` trim distance in millimetres (typical PA12 SLS: `0.15–0.30 mm`).
    pub amount_mm: f32,
    /// Maximum overhang angle from horizontal (`-Z`) in degrees (`0°..=85°`).
    pub max_angle_deg: f32,
    /// Whether to compensate all down-facing surfaces or only the bottom-most faces.
    pub scope: ZCompScope,
    /// Falloff profile across angled down-facing surfaces.
    pub falloff: ZCompFalloff,
    /// Clamp vertex displacement using upward BVH thickness rays to protect thin walls.
    pub preserve_thin_walls: bool,
    /// Minimum vertical wall thickness in millimetres to preserve when `preserve_thin_walls` is enabled.
    pub min_wall_mm: f32,
    /// If `true`, shift the compensated mesh back down so its minimum Z matches the original.
    pub keep_bottom_z: bool,
}

impl Default for ZCompOptions {
    fn default() -> Self {
        Self {
            amount_mm: 0.25,
            max_angle_deg: 45.0,
            scope: ZCompScope::AllDownFacing,
            falloff: ZCompFalloff::Smooth,
            preserve_thin_walls: true,
            min_wall_mm: 0.4,
            keep_bottom_z: false,
        }
    }
}

/// Summary metrics for a Z-compensation preview or completed operation.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ZCompReport {
    /// Number of triangles classified as down-facing within `max_angle_deg` and `scope`.
    pub compensated_triangles: usize,
    /// Total triangles in the mesh.
    pub total_triangles: usize,
    /// Total surface area (mm²) of compensated down-facing triangles.
    pub compensated_area_mm2: f64,
    /// Number of vertices that received a non-zero `+Z` shift.
    pub shifted_vertices: usize,
    /// Number of vertices whose shift was reduced by thin-wall or anti-inversion protection.
    pub clamped_vertices: usize,
    /// Maximum applied `+Z` vertex shift in millimetres.
    pub max_shift_mm: f32,
    /// Original mesh Z height in millimetres.
    pub old_height_mm: f32,
    /// Resulting mesh Z height in millimetres.
    pub new_height_mm: f32,
}

/// Output of [`apply_z_compensation`].
#[derive(Debug, Clone)]
pub struct ZCompResult {
    /// Compensated triangle mesh.
    pub mesh: TriMesh,
    /// Diagnostic summary of the operation.
    pub report: ZCompReport,
}

fn invalid(msg: impl Into<String>) -> NestCraftError {
    NestCraftError::InvalidInput(msg.into())
}

/// Validate [`ZCompOptions`] against `part` without modifying geometry.
pub fn validate_z_compensation(part: &TriMesh, opts: &ZCompOptions) -> Result<()> {
    if part.positions.is_empty() || part.indices.is_empty() {
        return Err(invalid("Part mesh has no triangles"));
    }
    if !opts.amount_mm.is_finite() || opts.amount_mm <= 0.0 || opts.amount_mm > 10.0 {
        return Err(invalid(
            "Compensation amount must be between 0.01 mm and 10.0 mm",
        ));
    }
    if !opts.max_angle_deg.is_finite() || !(0.0..=85.0).contains(&opts.max_angle_deg) {
        return Err(invalid("Max overhang angle must be between 0° and 85°"));
    }
    if opts.preserve_thin_walls
        && (!opts.min_wall_mm.is_finite() || !(0.0..=20.0).contains(&opts.min_wall_mm))
    {
        return Err(invalid(
            "Minimum wall thickness must be between 0.0 mm and 20.0 mm",
        ));
    }
    let height = part.bounds[1][2] - part.bounds[0][2];
    if !height.is_finite() || height <= 1e-5 {
        return Err(invalid("Part has zero Z height"));
    }
    Ok(())
}

/// Classify triangles matching the down-facing angle and scope criteria.
fn classify_down_facing(part: &TriMesh, opts: &ZCompOptions) -> (Vec<bool>, f32, usize, f64) {
    let eff_angle_deg = opts.max_angle_deg.clamp(0.0, 85.0).max(MIN_EFFECTIVE_ANGLE_DEG);
    let cos_cutoff = eff_angle_deg.to_radians().cos();
    let min_z = part.bounds[0][2];
    let bottom_limit = min_z + BOTTOM_ONLY_TOL_MM;

    let mut is_down = vec![false; part.indices.len()];
    let mut count = 0_usize;
    let mut area_mm2 = 0.0_f64;

    for (ti, tri) in part.indices.iter().enumerate() {
        let Some(&n) = part.tri_normals.get(ti) else {
            continue;
        };
        if n[2] > -cos_cutoff {
            continue;
        }
        let (Some(&a), Some(&b), Some(&c)) = (
            part.positions.get(tri[0] as usize),
            part.positions.get(tri[1] as usize),
            part.positions.get(tri[2] as usize),
        ) else {
            continue;
        };
        if opts.scope == ZCompScope::BottomOnly {
            let centroid_z = (a[2] + b[2] + c[2]) / 3.0;
            if centroid_z > bottom_limit {
                continue;
            }
        }
        is_down[ti] = true;
        count += 1;
        area_mm2 += triangle_area(a, b, c);
    }

    (is_down, cos_cutoff, count, area_mm2)
}

/// Fast read-only preview of how many triangles and how much down-facing area match `opts`.
pub fn preview_z_compensation_stats(part: &TriMesh, opts: &ZCompOptions) -> ZCompReport {
    let (_is_down, _cos_cutoff, count, area_mm2) = classify_down_facing(part, opts);
    let old_height_mm = (part.bounds[1][2] - part.bounds[0][2]).max(0.0);
    ZCompReport {
        compensated_triangles: count,
        total_triangles: part.indices.len(),
        compensated_area_mm2: area_mm2,
        shifted_vertices: 0,
        clamped_vertices: 0,
        max_shift_mm: 0.0,
        old_height_mm,
        new_height_mm: old_height_mm,
    }
}

/// Apply SLS Z-compensation to a world-space [`TriMesh`].
///
/// Shifts vertices on downward-facing surfaces upward (`+Z`) by up to `opts.amount_mm`,
/// preserving watertight topology and clamping against thin-wall punch-through and
/// triangle inversion.
pub fn apply_z_compensation(
    part: &TriMesh,
    opts: &ZCompOptions,
    cancel: Option<&AtomicBool>,
) -> Result<ZCompResult> {
    validate_z_compensation(part, opts)?;
    if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
        return Err(invalid("Z-compensation cancelled"));
    }

    let n_verts = part.positions.len();
    let (is_down, cos_cutoff, down_tri_count, down_area_mm2) = classify_down_facing(part, opts);
    let old_min_z = part.bounds[0][2];
    let old_height_mm = (part.bounds[1][2] - old_min_z).max(0.0);

    if down_tri_count == 0 {
        return Err(invalid(
            "No down-facing surfaces found matching the current angle and scope",
        ));
    }

    // Per-vertex accumulation from down-facing incident triangles only.
    let mut down_area_sum = vec![0.0_f64; n_verts];
    let mut down_nz_sum = vec![0.0_f64; n_verts];
    let mut down_centroid_xy = vec![[0.0_f64; 2]; n_verts];
    let mut has_down = vec![false; n_verts];

    for (ti, tri) in part.indices.iter().enumerate() {
        if !is_down[ti] {
            continue;
        }
        let Some(&n) = part.tri_normals.get(ti) else {
            continue;
        };
        let (Some(&a), Some(&b), Some(&c)) = (
            part.positions.get(tri[0] as usize),
            part.positions.get(tri[1] as usize),
            part.positions.get(tri[2] as usize),
        ) else {
            continue;
        };
        let area = triangle_area(a, b, c).max(1e-12);
        let cx = (f64::from(a[0]) + f64::from(b[0]) + f64::from(c[0])) / 3.0;
        let cy = (f64::from(a[1]) + f64::from(b[1]) + f64::from(c[1])) / 3.0;
        for &vi_u32 in tri {
            let vi = vi_u32 as usize;
            if vi < n_verts {
                has_down[vi] = true;
                down_area_sum[vi] += area;
                down_nz_sum[vi] += area * f64::from(n[2]);
                down_centroid_xy[vi][0] += area * cx;
                down_centroid_xy[vi][1] += area * cy;
            }
        }
    }

    // Compute raw per-vertex +Z shift.
    let mut shifts = vec![0.0_f32; n_verts];
    let smooth_denom = (1.0 - cos_cutoff).max(1e-5);
    for vi in 0..n_verts {
        if !has_down[vi] {
            continue;
        }
        let area = down_area_sum[vi];
        if area <= 0.0 {
            continue;
        }
        let avg_nz = (down_nz_sum[vi] / area).clamp(-1.0, 0.0) as f32;
        let weight = match opts.falloff {
            ZCompFalloff::Uniform => 1.0_f32,
            ZCompFalloff::Smooth => {
                if cos_cutoff >= 0.9999 {
                    1.0_f32
                } else {
                    ((-avg_nz - cos_cutoff) / smooth_denom).clamp(0.0, 1.0)
                }
            }
        };
        shifts[vi] = opts.amount_mm * weight;
    }

    if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
        return Err(invalid("Z-compensation cancelled"));
    }

    let mut clamped_flag = vec![false; n_verts];

    // Step 1: Thin-wall protection via upward +Z BVH raycast.
    if opts.preserve_thin_walls {
        let bvh = MeshBvh::build(part);
        let ray_max = opts.amount_mm + opts.min_wall_mm + 1.0;
        let ray_eps = 1e-3_f32;

        for vi in 0..n_verts {
            if shifts[vi] <= 0.0 {
                continue;
            }
            if vi.is_multiple_of(4096) && cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
                return Err(invalid("Z-compensation cancelled"));
            }
            let p = part.positions[vi];
            let area = down_area_sum[vi];
            // Nudge origin slightly toward the down-facing triangle interior in XY
            // so corner vertices don't graze vertical side walls.
            let (ox, oy) = if area > 0.0 {
                let cx = (down_centroid_xy[vi][0] / area) as f32;
                let cy = (down_centroid_xy[vi][1] / area) as f32;
                let dx = cx - p[0];
                let dy = cy - p[1];
                let len = (dx * dx + dy * dy).sqrt();
                if len > 1e-6 {
                    let nudge = (len * 0.1).min(1e-2);
                    (p[0] + dx / len * nudge, p[1] + dy / len * nudge)
                } else {
                    (p[0], p[1])
                }
            } else {
                (p[0], p[1])
            };

            let origin = [ox, oy, p[2] + ray_eps];
            if let Some((t_hit, _tri_idx)) =
                bvh.raycast(part, origin, [0.0, 0.0, 1.0], 0.0, ray_max, None)
            {
                let thickness = t_hit + ray_eps;
                let allowed = (thickness - opts.min_wall_mm).max(0.0);
                if allowed + 1e-6 < shifts[vi] {
                    shifts[vi] = allowed;
                    clamped_flag[vi] = true;
                }
            }
        }
    }

    // Step 2: Anti-inversion relaxation on non-downfacing triangles (and sharp knife-edges).
    // Ensures no side wall or up-facing triangle flips normal or collapses to zero area.
    for _pass in 0..4 {
        let mut any_clamped = false;
        for (ti, tri) in part.indices.iter().enumerate() {
            if is_down[ti] {
                continue;
            }
            let i0 = tri[0] as usize;
            let i1 = tri[1] as usize;
            let i2 = tri[2] as usize;
            if i0 >= n_verts || i1 >= n_verts || i2 >= n_verts {
                continue;
            }
            let s0 = shifts[i0];
            let s1 = shifts[i1];
            let s2 = shifts[i2];
            if s0 <= 0.0 && s1 <= 0.0 && s2 <= 0.0 {
                continue;
            }
            let a = part.positions[i0];
            let b = part.positions[i1];
            let c = part.positions[i2];
            let old_area = triangle_area(a, b, c);
            if old_area <= 1e-12 {
                continue;
            }
            let Some(&old_n) = part.tri_normals.get(ti) else {
                continue;
            };

            let is_valid = |scale: f32| -> bool {
                let a2 = [a[0], a[1], a[2] + s0 * scale];
                let b2 = [b[0], b[1], b[2] + s1 * scale];
                let c2 = [c[0], c[1], c[2] + s2 * scale];
                let new_area = triangle_area(a2, b2, c2);
                if new_area < old_area * 0.05 {
                    return false;
                }
                let new_n = compute_face_normal(a2, b2, c2);
                let dot = old_n[0] * new_n[0] + old_n[1] * new_n[1] + old_n[2] * new_n[2];
                dot >= 0.15
            };

            if !is_valid(1.0) {
                let mut lo = 0.0_f32;
                let mut hi = 1.0_f32;
                for _ in 0..10 {
                    let mid = 0.5 * (lo + hi);
                    if is_valid(mid) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let safe_scale = lo * 0.95;
                for &idx in &[i0, i1, i2] {
                    if shifts[idx] > 0.0 {
                        shifts[idx] *= safe_scale;
                        clamped_flag[idx] = true;
                    }
                }
                any_clamped = true;
            }
        }
        if !any_clamped {
            break;
        }
    }

    // Apply vertex shifts.
    let mut new_positions = Vec::with_capacity(n_verts);
    let mut shifted_vertices = 0_usize;
    let mut clamped_vertices = 0_usize;
    let mut max_shift_mm = 0.0_f32;

    for (vi, &p) in part.positions.iter().enumerate() {
        let dz = shifts[vi];
        if dz > 1e-6 {
            shifted_vertices += 1;
            max_shift_mm = max_shift_mm.max(dz);
        }
        if clamped_flag[vi] {
            clamped_vertices += 1;
        }
        new_positions.push([p[0], p[1], p[2] + dz]);
    }

    if opts.keep_bottom_z {
        let new_min_z = new_positions
            .iter()
            .map(|p| p[2])
            .fold(f32::INFINITY, f32::min);
        if new_min_z.is_finite() {
            let drop_dz = old_min_z - new_min_z;
            if drop_dz.abs() > 1e-6 {
                for p in &mut new_positions {
                    p[2] += drop_dz;
                }
            }
        }
    }

    let mesh = TriMesh::from_indexed(new_positions, part.indices.clone())?;
    let new_height_mm = (mesh.bounds[1][2] - mesh.bounds[0][2]).max(0.0);

    Ok(ZCompResult {
        mesh,
        report: ZCompReport {
            compensated_triangles: down_tri_count,
            total_triangles: part.indices.len(),
            compensated_area_mm2: down_area_mm2,
            shifted_vertices,
            clamped_vertices,
            max_shift_mm,
            old_height_mm,
            new_height_mm,
        },
    })
}

#[cfg(test)]
#[path = "tests/compensate.rs"]
mod tests;
