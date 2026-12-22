//! Pure-Rust mesh comparison: origin/bbox/bed/face(s) alignment, signed surface deviation
//! analysis, and diverging deviation heatmap bands.

use rapier3d::glamx::{Mat3, Quat, Vec3};
use rayon::prelude::*;

use crate::model::{
    IDENTITY_TRANSFORM, Transform3x4, TriMesh, compose_transform, transform_point,
};
use crate::voxel::MeshBvh;

/// Number of discrete color bands in the diverging signed-deviation heatmap.
pub const DEVIATION_BANDS: usize = 13;

/// Alignment strategy used to position the Compared mesh (B) relative to the Reference mesh (A).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CompareAlignmentMode {
    /// Place both meshes at their raw local origin `(0, 0, 0)` with identity rotation.
    #[default]
    OriginToOrigin,
    /// Translate mesh B so its bounding-box center coincides with mesh A's bounding-box center.
    BBoxCenter,
    /// Keep both meshes at their current build-bed transforms.
    BedPosition,
    /// Rigidly align mesh B onto mesh A using 1, 2, or 3 picked planar face pairs.
    AlignFaces,
}

impl CompareAlignmentMode {
    pub const fn label(self) -> &'static str {
        match self {
            Self::OriginToOrigin => "Origin to Origin",
            Self::BBoxCenter => "BBox Center",
            Self::BedPosition => "Bed Position",
            Self::AlignFaces => "Align Face(s)",
        }
    }
}

/// A planar face picked on a mesh in its local coordinate space.
#[derive(Debug, Clone, PartialEq)]
pub struct PickedFace {
    pub normal: [f32; 3],
    pub centroid: [f32; 3],
    pub tri_indices: Vec<usize>,
}

/// One corresponding planar face pair between Reference (A) and Compared (B).
#[derive(Debug, Clone, PartialEq)]
pub struct FacePair {
    pub face_a: PickedFace,
    pub face_b: PickedFace,
    /// When `false` (default for comparing identical/revised parts), align `n_b -> +n_a`.
    /// When `true` (mating opposite faces), align `n_b -> -n_a`.
    pub flip_normal: bool,
}

/// Deviation analysis configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CompareConfig {
    /// Deviation band within which surfaces are colored green (`|d| <= tolerance_mm`).
    pub tolerance_mm: f32,
    /// Full-scale range for red/blue saturation (`[-color_range_mm, +color_range_mm]`).
    pub color_range_mm: f32,
    /// Compute signed distance (inside negative, outside positive) vs unsigned distance.
    pub signed: bool,
}

impl Default for CompareConfig {
    fn default() -> Self {
        Self {
            tolerance_mm: 0.15,
            color_range_mm: 1.0,
            signed: true,
        }
    }
}

impl CompareConfig {
    pub fn sanitized(self) -> Self {
        let tolerance_mm = if self.tolerance_mm.is_finite() {
            self.tolerance_mm.clamp(0.005, 50.0)
        } else {
            0.15
        };
        let color_range_mm = if self.color_range_mm.is_finite() {
            self.color_range_mm.clamp(tolerance_mm * 1.1, 200.0)
        } else {
            1.0_f32.max(tolerance_mm * 2.0)
        };
        Self {
            tolerance_mm,
            color_range_mm,
            signed: self.signed,
        }
    }
}

/// One compared triangle colored by its deviation band in the studio display frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeviationFace {
    pub verts: [[f32; 3]; 3],
    pub normal: [f32; 3],
    pub signed_dist_mm: f32,
    pub band: u8,
}

/// Summary statistics for a mesh-to-mesh comparison.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct MeshCompareStats {
    pub volume_a_mm3: f64,
    pub volume_b_mm3: f64,
    pub area_a_mm2: f64,
    pub area_b_mm2: f64,
    pub tris_a: usize,
    pub tris_b: usize,
    pub dims_a: [f32; 3],
    pub dims_b: [f32; 3],
    pub min_signed_mm: f32,
    pub max_signed_mm: f32,
    pub max_abs_mm: f32,
    pub mean_abs_mm: f32,
    pub rms_mm: f32,
    pub within_tol_pct: f64,
}

/// Full result of comparing two meshes under a chosen alignment transform.
#[derive(Debug, Clone)]
pub struct CompareReport {
    pub config: CompareConfig,
    pub alignment: CompareAlignmentMode,
    /// Display transform for Reference mesh A.
    pub tf_a: Transform3x4,
    /// Display transform for Compared mesh B.
    pub tf_b: Transform3x4,
    pub stats: MeshCompareStats,
    pub faces: Vec<DeviationFace>,
}

/// Build a [`PickedFace`] from a detected connected planar face on `mesh`.
pub fn picked_face_from_planar(
    face: &crate::move_face::PlanarFeature,
) -> PickedFace {
    PickedFace {
        normal: face.normal,
        centroid: face.center,
        tri_indices: face.tri_indices.clone(),
    }
}

/// Resolve the display transforms `(tf_a, tf_b)` for the requested comparison alignment mode.
pub fn resolve_compare_transforms(
    mode: CompareAlignmentMode,
    mesh_a: &TriMesh,
    bed_tf_a: &Transform3x4,
    mesh_b: &TriMesh,
    bed_tf_b: &Transform3x4,
    face_pairs: &[FacePair],
) -> (Transform3x4, Transform3x4) {
    match mode {
        CompareAlignmentMode::OriginToOrigin => (IDENTITY_TRANSFORM, IDENTITY_TRANSFORM),
        CompareAlignmentMode::BBoxCenter => {
            let ca = aabb_center(mesh_a.bounds);
            let cb = aabb_center(mesh_b.bounds);
            let tf_b = [
                [1.0, 0.0, 0.0, ca[0] - cb[0]],
                [0.0, 1.0, 0.0, ca[1] - cb[1]],
                [0.0, 0.0, 1.0, ca[2] - cb[2]],
            ];
            (IDENTITY_TRANSFORM, tf_b)
        }
        CompareAlignmentMode::BedPosition => (*bed_tf_a, *bed_tf_b),
        CompareAlignmentMode::AlignFaces => {
            let tf_b = solve_face_pairs_transform(face_pairs);
            (IDENTITY_TRANSFORM, tf_b)
        }
    }
}

/// Compute the world transform to apply to instance B on the build bed so it matches the
/// aligned relative placement in Compare Studio.
pub fn aligned_bed_transform_b(
    bed_tf_a: &Transform3x4,
    display_tf_a: &Transform3x4,
    display_tf_b: &Transform3x4,
) -> Option<Transform3x4> {
    let inv_display_a = invert_affine(display_tf_a)?;
    let rel_b_in_a = compose_transform(&inv_display_a, display_tf_b);
    Some(compose_transform(bed_tf_a, &rel_b_in_a))
}

/// Solve a rigid transform mapping mesh B's local frame onto mesh A's local frame from
/// 1, 2, or 3+ planar face pairs.
///
/// - **1 pair**: exact plane normal alignment + coplanar + centroid match.
/// - **2 pairs**: primary plane exact, secondary plane sets yaw around primary normal;
///   translation solves both plane equations simultaneously and centers along the intersection line.
/// - **3+ pairs**: primary + secondary datum rotation; translation solves the 3-plane least-squares
///   intersection, falling back gracefully along any rank-deficient direction.
pub fn solve_face_pairs_transform(pairs: &[FacePair]) -> Transform3x4 {
    let valid: Vec<(Vec3, Vec3, Vec3, Vec3)> = pairs
        .iter()
        .filter_map(|p| {
            let na_raw = Vec3::from_array(p.face_a.normal);
            let nb_raw = Vec3::from_array(p.face_b.normal);
            if !na_raw.is_finite()
                || !nb_raw.is_finite()
                || na_raw.length_squared() < 1e-8
                || nb_raw.length_squared() < 1e-8
            {
                return None;
            }
            let pa = Vec3::from_array(p.face_a.centroid);
            let pb = Vec3::from_array(p.face_b.centroid);
            if !pa.is_finite() || !pb.is_finite() {
                return None;
            }
            let na = na_raw.normalize() * if p.flip_normal { -1.0 } else { 1.0 };
            let nb = nb_raw.normalize();
            Some((pa, na, pb, nb))
        })
        .collect();

    let Some(&(pa0, na0, pb0, nb0)) = valid.first() else {
        return IDENTITY_TRANSFORM;
    };

    // Primary rotation: align nb0 -> na0.
    let q0 = rotation_arc_safe(nb0, na0);
    let mut q = q0;

    // Secondary datum rotation: lock twist around na0 using the first non-parallel pair.
    if valid.len() >= 2 {
        for &(_, na_j, _, nb_j) in &valid[1..] {
            let u_raw = (q0 * nb_j) - na0 * (q0 * nb_j).dot(na0);
            let v_raw = na_j - na0 * na_j.dot(na0);
            let u_len = u_raw.length();
            let v_len = v_raw.length();
            if u_len > 0.05 && v_len > 0.05 {
                let u = u_raw / u_len;
                let v = v_raw / v_len;
                let sin_a = na0.dot(u.cross(v));
                let cos_a = u.dot(v).clamp(-1.0, 1.0);
                let angle = sin_a.atan2(cos_a);
                q = Quat::from_axis_angle(na0, angle) * q0;
                break;
            }
        }
    }

    let r = Mat3::from_quat(q.normalize());

    // Anchor translation fills any unconstrained nullspace direction.
    let inv_n = 1.0 / (valid.len() as f32);
    let mut t_anchor = Vec3::ZERO;
    for &(pa, _, pb, _) in &valid {
        t_anchor += pa - r * pb;
    }
    t_anchor *= inv_n;

    // Normal equations M * t = rhs for plane constraints n_i . (R * p_b_i + t) = n_i . p_a_i.
    let mut m = [[0.0_f64; 3]; 3];
    let mut rhs = [0.0_f64; 3];
    for &(pa, na, pb, _) in &valid {
        let n = [f64::from(na.x), f64::from(na.y), f64::from(na.z)];
        let d = pa - r * pb;
        let b = f64::from(na.dot(d));
        for row in 0..3 {
            rhs[row] += n[row] * b;
            for col in 0..3 {
                m[row][col] += n[row] * n[col];
            }
        }
    }

    let ta = [f64::from(t_anchor.x), f64::from(t_anchor.y), f64::from(t_anchor.z)];
    let mut delta = [0.0_f64; 3];
    for row in 0..3 {
        let m_ta = m[row][0] * ta[0] + m[row][1] * ta[1] + m[row][2] * ta[2];
        delta[row] = rhs[row] - m_ta;
    }

    let (eig_vals, eig_vecs) = jacobi_eigen_sym3(m);
    let mut t = ta;
    for k in 0..3 {
        if eig_vals[k] > 1e-3 {
            let v = eig_vecs[k];
            let coeff = (v[0] * delta[0] + v[1] * delta[1] + v[2] * delta[2]) / eig_vals[k];
            t[0] += coeff * v[0];
            t[1] += coeff * v[1];
            t[2] += coeff * v[2];
        }
    }

    // For a single pair, explicitly guard against floating-point drift on the centroid match.
    let t_final = if valid.len() == 1 {
        pa0 - r * pb0
    } else {
        Vec3::new(t[0] as f32, t[1] as f32, t[2] as f32)
    };

    [
        [r.x_axis.x, r.y_axis.x, r.z_axis.x, t_final.x],
        [r.x_axis.y, r.y_axis.y, r.z_axis.y, t_final.y],
        [r.x_axis.z, r.y_axis.z, r.z_axis.z, t_final.z],
    ]
}

/// Map a signed deviation value (mm) into a discrete color band `0..DEVIATION_BANDS`.
///
/// The center band (`DEVIATION_BANDS / 2`) represents `|d| <= tolerance_mm` (green).
#[must_use]
pub fn deviation_to_band(signed_mm: f32, tolerance_mm: f32, color_range_mm: f32) -> u8 {
    let half = (DEVIATION_BANDS / 2) as i32; // 6
    let tol = tolerance_mm.max(1e-5);
    let range = color_range_mm.max(tol * 1.1);
    if !signed_mm.is_finite() || signed_mm.abs() <= tol {
        return half as u8;
    }
    let frac = ((signed_mm.abs() - tol) / (range - tol)).clamp(0.0, 1.0);
    let step = (frac * half as f32).ceil().clamp(1.0, half as f32) as i32;
    let idx = if signed_mm < 0.0 {
        half - step
    } else {
        half + step
    };
    idx.clamp(0, (DEVIATION_BANDS - 1) as i32) as u8
}

/// RGBA color for a diverging signed-deviation heatmap band (`0..DEVIATION_BANDS`).
///
/// `0` = deep blue (recessed / missing material), `6` = green (within tolerance),
/// `12` = deep red (proud / added material).
#[must_use]
pub fn deviation_band_rgba(band: usize) -> [u8; 4] {
    const LUT: [[u8; 4]; DEVIATION_BANDS] = [
        [24, 68, 224, 255],   // 0: -max (deep blue)
        [32, 112, 238, 255],  // 1
        [38, 158, 240, 255],  // 2
        [44, 198, 228, 255],  // 3: cyan
        [52, 214, 186, 255],  // 4
        [82, 218, 134, 255],  // 5
        [56, 198, 86, 255],   // 6: within tolerance (green)
        [154, 220, 68, 255],  // 7
        [228, 218, 48, 255],  // 8: yellow
        [246, 174, 38, 255],  // 9
        [244, 120, 34, 255],  // 10: orange
        [236, 68, 40, 255],   // 11
        [204, 28, 36, 255],   // 12: +max (deep red)
    ];
    LUT[band.min(DEVIATION_BANDS - 1)]
}

/// Run parallel BVH-accelerated surface deviation analysis of `mesh_b` against reference `mesh_a`.
#[must_use]
pub fn compare_meshes(
    mesh_a: &TriMesh,
    bvh_a: &MeshBvh,
    tf_a: Transform3x4,
    mesh_b: &TriMesh,
    tf_b: Transform3x4,
    mesh_a_closed: bool,
    alignment: CompareAlignmentMode,
    config: CompareConfig,
) -> CompareReport {
    let cfg = config.sanitized();
    let inv_a = invert_affine(&tf_a).unwrap_or(IDENTITY_TRANSFORM);
    let b_to_a = compose_transform(&inv_a, &tf_b);
    let linear_b = Mat3::from_cols(
        Vec3::new(tf_b[0][0], tf_b[1][0], tf_b[2][0]),
        Vec3::new(tf_b[0][1], tf_b[1][1], tf_b[2][1]),
        Vec3::new(tf_b[0][2], tf_b[1][2], tf_b[2][2]),
    );
    let scale_a = average_linear_scale(&tf_a).max(1e-4);

    let per_tri: Vec<Option<(f64, DeviationFace)>> = (0..mesh_b.indices.len())
        .into_par_iter()
        .map(|ti| {
            let &[i0, i1, i2] = mesh_b.indices.get(ti)?;
            let (&a_loc, &b_loc, &c_loc) = (
                mesh_b.positions.get(i0 as usize)?,
                mesh_b.positions.get(i1 as usize)?,
                mesh_b.positions.get(i2 as usize)?,
            );
            let centroid_loc = [
                (a_loc[0] + b_loc[0] + c_loc[0]) / 3.0,
                (a_loc[1] + b_loc[1] + c_loc[1]) / 3.0,
                (a_loc[2] + b_loc[2] + c_loc[2]) / 3.0,
            ];
            let p_in_a = transform_point(&b_to_a, centroid_loc);
            let (closest_a, dist_a_local, hit_tri) = bvh_a.closest_point(mesh_a, p_in_a)?;
            let unsigned_mm = dist_a_local * scale_a;

            let signed_mm = if !cfg.signed || unsigned_mm <= 1e-4 {
                unsigned_mm
            } else if mesh_a_closed {
                if bvh_a.point_inside_3ray(mesh_a, p_in_a) {
                    -unsigned_mm
                } else {
                    unsigned_mm
                }
            } else {
                let n_a = mesh_a.tri_normals.get(hit_tri).copied().unwrap_or([0.0, 0.0, 1.0]);
                let d_vec = [
                    p_in_a[0] - closest_a[0],
                    p_in_a[1] - closest_a[1],
                    p_in_a[2] - closest_a[2],
                ];
                let dot = d_vec[0] * n_a[0] + d_vec[1] * n_a[1] + d_vec[2] * n_a[2];
                if dot < 0.0 { -unsigned_mm } else { unsigned_mm }
            };

            let aw = transform_point(&tf_b, a_loc);
            let bw = transform_point(&tf_b, b_loc);
            let cw = transform_point(&tf_b, c_loc);
            let ab = Vec3::from_array(bw) - Vec3::from_array(aw);
            let ac = Vec3::from_array(cw) - Vec3::from_array(aw);
            let area = 0.5 * f64::from(ab.cross(ac).length());

            let n_loc = Vec3::from_array(mesh_b.tri_normals.get(ti).copied().unwrap_or([0.0, 0.0, 1.0]));
            let wn = (linear_b * n_loc).normalize_or_zero().to_array();
            let band = deviation_to_band(signed_mm, cfg.tolerance_mm, cfg.color_range_mm);

            Some((
                area,
                DeviationFace {
                    verts: [aw, bw, cw],
                    normal: wn,
                    signed_dist_mm: signed_mm,
                    band,
                },
            ))
        })
        .collect();

    let mut faces = Vec::with_capacity(per_tri.len());
    let mut min_signed = f32::INFINITY;
    let mut max_signed = f32::NEG_INFINITY;
    let mut max_abs = 0.0_f32;
    let mut area_sum = 0.0_f64;
    let mut abs_weighted = 0.0_f64;
    let mut sq_weighted = 0.0_f64;
    let mut within_area = 0.0_f64;

    for item in per_tri.into_iter().flatten() {
        let (area, f) = item;
        let d = f.signed_dist_mm;
        let ad = d.abs();
        min_signed = min_signed.min(d);
        max_signed = max_signed.max(d);
        max_abs = max_abs.max(ad);
        if area > 0.0 && area.is_finite() {
            area_sum += area;
            abs_weighted += area * f64::from(ad);
            sq_weighted += area * f64::from(ad) * f64::from(ad);
            if ad <= cfg.tolerance_mm {
                within_area += area;
            }
        }
        faces.push(f);
    }

    if !min_signed.is_finite() {
        min_signed = 0.0;
    }
    if !max_signed.is_finite() {
        max_signed = 0.0;
    }

    let (mean_abs_mm, rms_mm, within_tol_pct) = if area_sum > 1e-12 {
        (
            (abs_weighted / area_sum) as f32,
            (sq_weighted / area_sum).sqrt() as f32,
            (within_area / area_sum) * 100.0,
        )
    } else {
        (0.0, 0.0, 100.0)
    };

    CompareReport {
        config: cfg,
        alignment,
        tf_a,
        tf_b,
        stats: MeshCompareStats {
            volume_a_mm3: mesh_a.volume_mm3,
            volume_b_mm3: mesh_b.volume_mm3,
            area_a_mm2: mesh_a.surface_area_mm2,
            area_b_mm2: mesh_b.surface_area_mm2,
            tris_a: mesh_a.indices.len(),
            tris_b: mesh_b.indices.len(),
            dims_a: mesh_a.dimensions(),
            dims_b: mesh_b.dimensions(),
            min_signed_mm: min_signed,
            max_signed_mm: max_signed,
            max_abs_mm: max_abs,
            mean_abs_mm,
            rms_mm,
            within_tol_pct,
        },
        faces,
    }
}

fn aabb_center([lo, hi]: [[f32; 3]; 2]) -> [f32; 3] {
    [
        0.5 * (lo[0] + hi[0]),
        0.5 * (lo[1] + hi[1]),
        0.5 * (lo[2] + hi[2]),
    ]
}

fn rotation_arc_safe(from: Vec3, to: Vec3) -> Quat {
    let f = from.normalize_or_zero();
    let t = to.normalize_or_zero();
    let dot = f.dot(t);
    if dot < -0.999_99 {
        let axis = any_perp_unit(f);
        Quat::from_axis_angle(axis, std::f32::consts::PI)
    } else if dot > 0.999_99 {
        Quat::IDENTITY
    } else {
        Quat::from_rotation_arc(f, t)
    }
}

fn any_perp_unit(v: Vec3) -> Vec3 {
    let trial = if v.x.abs() < 0.8 {
        Vec3::X
    } else {
        Vec3::Y
    };
    v.cross(trial).normalize_or_zero()
}

fn average_linear_scale(m: &Transform3x4) -> f32 {
    let sx = (m[0][0] * m[0][0] + m[1][0] * m[1][0] + m[2][0] * m[2][0]).sqrt();
    let sy = (m[0][1] * m[0][1] + m[1][1] * m[1][1] + m[2][1] * m[2][1]).sqrt();
    let sz = (m[0][2] * m[0][2] + m[1][2] * m[1][2] + m[2][2] * m[2][2]).sqrt();
    (sx + sy + sz) / 3.0
}

fn invert_affine(m: &Transform3x4) -> Option<Transform3x4> {
    let a = [
        [f64::from(m[0][0]), f64::from(m[0][1]), f64::from(m[0][2])],
        [f64::from(m[1][0]), f64::from(m[1][1]), f64::from(m[1][2])],
        [f64::from(m[2][0]), f64::from(m[2][1]), f64::from(m[2][2])],
    ];
    let det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    if !det.is_finite() || det.abs() < 1e-12 {
        return None;
    }
    let inv_det = 1.0 / det;
    let inv = [
        [
            (a[1][1] * a[2][2] - a[1][2] * a[2][1]) * inv_det,
            (a[0][2] * a[2][1] - a[0][1] * a[2][2]) * inv_det,
            (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * inv_det,
        ],
        [
            (a[1][2] * a[2][0] - a[1][0] * a[2][2]) * inv_det,
            (a[0][0] * a[2][2] - a[0][2] * a[2][0]) * inv_det,
            (a[0][2] * a[1][0] - a[0][0] * a[1][2]) * inv_det,
        ],
        [
            (a[1][0] * a[2][1] - a[1][1] * a[2][0]) * inv_det,
            (a[0][1] * a[2][0] - a[0][0] * a[2][1]) * inv_det,
            (a[0][0] * a[1][1] - a[0][1] * a[1][0]) * inv_det,
        ],
    ];
    let t = [f64::from(m[0][3]), f64::from(m[1][3]), f64::from(m[2][3])];
    let it = [
        -(inv[0][0] * t[0] + inv[0][1] * t[1] + inv[0][2] * t[2]),
        -(inv[1][0] * t[0] + inv[1][1] * t[1] + inv[1][2] * t[2]),
        -(inv[2][0] * t[0] + inv[2][1] * t[1] + inv[2][2] * t[2]),
    ];
    Some([
        [inv[0][0] as f32, inv[0][1] as f32, inv[0][2] as f32, it[0] as f32],
        [inv[1][0] as f32, inv[1][1] as f32, inv[1][2] as f32, it[1] as f32],
        [inv[2][0] as f32, inv[2][1] as f32, inv[2][2] as f32, it[2] as f32],
    ])
}

/// Jacobi eigendecomposition of a 3×3 real symmetric matrix.
/// Returns `(eigenvalues, eigenvectors_as_rows)`.
fn jacobi_eigen_sym3(mut a: [[f64; 3]; 3]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..24 {
        let mut p = 0;
        let mut q = 1;
        let mut max_off = a[0][1].abs();
        if a[0][2].abs() > max_off {
            max_off = a[0][2].abs();
            p = 0;
            q = 2;
        }
        if a[1][2].abs() > max_off {
            max_off = a[1][2].abs();
            p = 1;
            q = 2;
        }
        if max_off < 1e-12 {
            break;
        }
        let diff = a[q][q] - a[p][p];
        let t = if diff.abs() < 1e-15 {
            if a[p][q] >= 0.0 { 1.0 } else { -1.0 }
        } else {
            let phi = diff / (2.0 * a[p][q]);
            let sign = if phi >= 0.0 { 1.0 } else { -1.0 };
            sign / (phi.abs() + (1.0 + phi * phi).sqrt())
        };
        let c = 1.0 / (1.0 + t * t).sqrt();
        let s = t * c;
        let app = a[p][p];
        let aqq = a[q][q];
        let apq = a[p][q];
        a[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq;
        a[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;
        let r = 3 - p - q;
        let arp = a[r][p];
        let arq = a[r][q];
        a[r][p] = c * arp - s * arq;
        a[p][r] = a[r][p];
        a[r][q] = s * arp + c * arq;
        a[q][r] = a[r][q];
        for row in &mut v {
            let vrp = row[p];
            let vrq = row[q];
            row[p] = c * vrp - s * vrq;
            row[q] = s * vrp + c * vrq;
        }
    }
    let vals = [a[0][0], a[1][1], a[2][2]];
    let vecs = [
        [v[0][0], v[1][0], v[2][0]],
        [v[0][1], v[1][1], v[2][1]],
        [v[0][2], v[1][2], v[2][2]],
    ];
    (vals, vecs)
}

#[cfg(test)]
#[path = "tests/compare.rs"]
mod tests;
