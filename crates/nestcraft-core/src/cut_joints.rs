//! Thin-wall interlocking joint builders for [`super::split_mesh_by_plane`]:
//! - **Lip & Groove** (`Step` / rabbet and centered `Tongue` & groove) via 2D cross-section
//!   signed-distance fields, marching squares, and direct conformal stitching (with boolean
//!   fallback when a stepped rabbet crosses a curved or tapered hollow inner wall).
//! - **Castellated** (square-wave / finger joint) via exact multi-plane slab clipping and
//!   conformal loop capping (zero wall thinning, zero 3D booleans).

use std::collections::HashMap;

use rapier3d::glamx::Vec3;

use super::{
    CAP_EDGE_PLANE_EPS, CutKeep, CutLoop, CutPlane, CutResult, PLANE_EPS, PinSide, RawMesh,
    SOCKET_BACK_WALL_MM, clip_mesh_by_plane, dist_sq_2d, extract_cut_loops, finalize_side_mesh,
    lerp_plane_cross, min_dist_to_loops, point_in_cross_section, point_seg_dist_2d, weld_raw_mesh,
};
use crate::boolean::{BooleanOp, mesh_boolean_local};
use crate::model::{TriMesh, clamp_finite};
use crate::text_mesh::{point_in_ring, signed_area_2d, triangulate_loops};
use crate::voxel::MeshBvh;
use crate::{NestCraftError, Result};

/// Minimum 2D radial clearance (mm) between a step contour and existing cross-section edges
/// required to use the direct conformal stitching path.
const STEP_CONFORMAL_MIN_GAP_MM: f32 = 0.25;
/// Overshoot (mm) extending the boolean groove subtraction prism past the cut plane to avoid
/// coplanar bottom faces.
const BOOL_OVERSHOOT_MM: f32 = 0.5;
/// Maximum marching-squares grid dimension along either 2D axis.
const SDF_MAX_GRID_DIM: usize = 192;
/// Ramer-Douglas-Peucker simplification epsilon (mm) for marching-squares contours.
const CONTOUR_RDP_EPS_MM: f32 = 0.025;
/// Maximum allowed `|dot(tri_normal, dir)|` for treating an inner hole wall as vertical
/// along the lip direction in the conformal Step fast path.
const VERTICAL_HOLE_NORMAL_TOL: f32 = 0.08;

/// Which interlocking joint geometry to generate along the split plane.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CutJointMode {
    /// Flat plane cut with no alignment feature.
    #[default]
    None,
    /// Cylindrical alignment pins and recessed sockets (best for thick solid regions).
    Pins,
    /// Continuous perimeter lip & groove (Step/Rabbet or centered Tongue & Groove).
    LipAndGroove,
    /// Alternating square-wave / finger joint spanning the cut plane (zero wall thinning).
    Castellated,
}

/// Cross-section profile style for [`CutJointMode::LipAndGroove`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LipGrooveStyle {
    /// Perimeter rabbet step: outer rim stays flush while the inner portion steps up.
    /// Creates a stair on hollow walls and a centered boss/pocket on solid sections.
    #[default]
    Step,
    /// Centered tongue & groove ridge inside the cross-section wall.
    /// Hides the seam on both outside and inside faces (~2.6 mm+ walls).
    Tongue,
    /// True one-sided half-lap stair joint (`_|¯`) splitting the cut face 50/50 across an axis.
    /// Ideal for solid parts (zero booleans, exact watertight slab cut with full clearance).
    HalfLap,
}

/// Configuration for [`CutJointMode::LipAndGroove`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LipGrooveOptions {
    /// Step (rabbet) or centered tongue & groove style.
    pub style: LipGrooveStyle,
    /// For `Step`, the flush outer rim thickness (mm).
    /// For `Tongue`, the raised ridge width (mm).
    pub lip_width_mm: f32,
    /// For `Tongue`, the solid wall margin kept on both outside and inside faces (mm).
    pub outer_margin_mm: f32,
    /// Male lip protrusion height (mm). Female groove depth is `height_mm + tolerance_mm`.
    pub height_mm: f32,
    /// Clearance tolerance (mm) added radially to the mating gap and in depth to the groove.
    pub tolerance_mm: f32,
    /// Which half receives the protruding male lip (the opposite half gets the recessed groove).
    pub lip_side: PinSide,
    /// When `true`, automatically sizes the lip/tongue to 50% of the local wall thickness
    /// (for hollow sections) or 50% of the component's inscribed thickness (for solid sections),
    /// ignoring `lip_width_mm` and `outer_margin_mm`.
    pub variable_thickness: bool,
    /// When `variable_thickness` is `true`, areas thinner than this wall thickness (mm)
    /// are left flat (no lip/groove cut there). Set `0.0` to disable.
    pub min_wall_mm: f32,
    /// In-plane rotation angle (degrees, `0..=360`) orienting the stair edge for [`LipGrooveStyle::HalfLap`].
    pub step_angle_deg: f32,
}

impl Default for LipGrooveOptions {
    fn default() -> Self {
        Self {
            style: LipGrooveStyle::Step,
            lip_width_mm: 1.2,
            outer_margin_mm: 1.0,
            height_mm: 2.5,
            tolerance_mm: 0.20,
            lip_side: PinSide::Negative,
            variable_thickness: false,
            min_wall_mm: 1.6,
            step_angle_deg: 0.0,
        }
    }
}

impl LipGrooveOptions {
    /// Return a sanitized copy with all dimensions clamped to safe finite bounds.
    #[must_use]
    pub fn sanitized(self) -> Self {
        let tolerance_mm = clamp_finite(self.tolerance_mm, 0.20, 0.0, 2.0);
        Self {
            style: self.style,
            lip_width_mm: clamp_finite(self.lip_width_mm, 1.2, 0.4, 20.0),
            outer_margin_mm: clamp_finite(self.outer_margin_mm, 1.0, 0.4, 20.0),
            height_mm: clamp_finite(self.height_mm, 2.5, 0.5, 20.0),
            tolerance_mm,
            lip_side: self.lip_side,
            variable_thickness: self.variable_thickness,
            min_wall_mm: clamp_finite(self.min_wall_mm, 1.6, 0.0, 20.0),
            step_angle_deg: clamp_finite(self.step_angle_deg, 0.0, 0.0, 360.0),
        }
    }
}

/// Primary tooth-stepping direction in the cut plane for [`CutJointMode::Castellated`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CastellatedAxis {
    /// Automatically step teeth along the cross-section's longest 2D extent.
    #[default]
    Auto,
    /// Step teeth along the plane's `U` basis vector.
    AlongU,
    /// Step teeth along the plane's `V` basis vector.
    AlongV,
}

/// Configuration for [`CutJointMode::Castellated`] (square-wave / finger joint).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CastellatedOptions {
    /// Nominal width of each tooth/valley along the stepping axis (mm).
    pub tooth_width_mm: f32,
    /// Total peak-to-valley tooth height centered on the cut plane (mm).
    pub height_mm: f32,
    /// Clearance tolerance (mm) applied laterally between mating flanks and at the `-` tooth tips.
    pub tolerance_mm: f32,
    /// Stepping direction in the cut plane.
    pub axis: CastellatedAxis,
    /// Additional in-plane rotation angle in degrees (`0..=180`).
    pub angle_deg: f32,
    /// Swap which half starts with a protruding tooth at the negative end.
    pub flip_phase: bool,
}

impl Default for CastellatedOptions {
    fn default() -> Self {
        Self {
            tooth_width_mm: 8.0,
            height_mm: 4.0,
            tolerance_mm: 0.20,
            axis: CastellatedAxis::Auto,
            angle_deg: 0.0,
            flip_phase: false,
        }
    }
}

impl CastellatedOptions {
    /// Return a sanitized copy with all dimensions clamped to safe finite bounds.
    #[must_use]
    pub fn sanitized(self) -> Self {
        let tolerance_mm = clamp_finite(self.tolerance_mm, 0.20, 0.0, 2.0);
        let min_tooth = (2.0 * tolerance_mm + 0.8).max(1.0);
        Self {
            tooth_width_mm: clamp_finite(self.tooth_width_mm, 8.0, min_tooth, 100.0),
            height_mm: clamp_finite(self.height_mm, 4.0, 0.5, 30.0),
            tolerance_mm,
            axis: self.axis,
            angle_deg: clamp_finite(self.angle_deg, 0.0, 0.0, 180.0),
            flip_phase: self.flip_phase,
        }
    }
}

/// Live 3D viewport preview geometry for Lip & Groove or Castellated joints.
#[derive(Debug, Clone)]
pub enum JointPreview {
    /// Closed 3D contour loops of the male lip/tongue at the cut plane.
    LipAndGroove {
        /// Loop polylines lying on the cut plane (`h = 0`).
        loops: Vec<Vec<[f32; 3]>>,
        /// Protrusion height (mm) along the lip side direction.
        height_mm: f32,
        /// Which side receives the male lip.
        side: PinSide,
    },
    /// Alternating tooth rib segments projected on the cut plane.
    Castellated {
        /// Pairs of `[start, end]` points along the cut plane marking tooth boundary ribs.
        flank_segments: Vec<([f32; 3], [f32; 3])>,
        /// World-space tooth centerline bars on the `-` side (`h = +H/2`) and `+` side (`h = -H/2`).
        wave_points: Vec<[f32; 3]>,
        /// Plane normal pointing `+`.
        normal: [f32; 3],
        /// Total tooth height (mm).
        height_mm: f32,
        /// Number of teeth spanning the cross-section.
        tooth_count: usize,
    },
}

// ---------------------------------------------------------------------------
// Public preview helpers
// ---------------------------------------------------------------------------

/// Compute live 3D viewport preview geometry for a Lip & Groove split.
pub fn preview_cut_lip_groove(
    mesh: &TriMesh,
    plane: &CutPlane,
    opts: &LipGrooveOptions,
) -> (Option<JointPreview>, Option<String>) {
    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        return (None, None);
    }
    let Ok(norm_plane) = CutPlane::from_point_normal(plane.origin, plane.normal, 0.0) else {
        return (None, None);
    };
    let clean = opts.sanitized();
    if clean.style == LipGrooveStyle::HalfLap {
        return preview_half_lap(mesh, &norm_plane, &clean);
    }
    let (u, v, n) = norm_plane.basis();
    let (pos_raw, neg_raw) = clip_mesh_by_plane(mesh, &norm_plane);
    if pos_raw.indices.is_empty() || neg_raw.indices.is_empty() {
        return (
            None,
            Some("Cut plane does not intersect the part".to_owned()),
        );
    }
    let pos_w = weld_raw_mesh(&pos_raw.positions, &pos_raw.indices);
    let neg_w = weld_raw_mesh(&neg_raw.positions, &neg_raw.indices);
    let loops = extract_cut_loops(&pos_w.positions, &pos_w.indices, &norm_plane, u, v);
    let uv_loops: Vec<Vec<[f32; 2]>> = loops.into_iter().map(|l| l.uv).collect();
    let comps = classify_components(&uv_loops);
    if comps.is_empty() {
        return (
            None,
            Some("No closed cut cross-section found for lip & groove".to_owned()),
        );
    }

    let lip_loops_2d = match clean.style {
        LipGrooveStyle::Step if clean.variable_thickness => {
            extract_step_variable_loops(&comps, clean.tolerance_mm, clean.min_wall_mm, false)
        }
        LipGrooveStyle::Step => {
            extract_step_preview_loops(&comps, clean.lip_width_mm + clean.tolerance_mm)
        }
        LipGrooveStyle::Tongue if clean.variable_thickness => {
            extract_tongue_variable_loops(&comps, clean.tolerance_mm, clean.min_wall_mm)
        }
        LipGrooveStyle::Tongue => extract_tongue_loops(
            &comps,
            clean.outer_margin_mm + clean.tolerance_mm,
            (clean.lip_width_mm - 2.0 * clean.tolerance_mm).max(0.1),
        ),
        LipGrooveStyle::HalfLap => Vec::new(),
    };

    if lip_loops_2d.is_empty() {
        let msg = match clean.style {
            LipGrooveStyle::Step if clean.variable_thickness => format!(
                "Cross-section is too thin for 50% variable step + {:.2} mm tolerance (try Castellated)",
                clean.tolerance_mm
            ),
            LipGrooveStyle::Step => format!(
                "Cross-section is too thin for {:.2} mm rim + {:.2} mm tolerance (try Castellated)",
                clean.lip_width_mm, clean.tolerance_mm
            ),
            LipGrooveStyle::Tongue if clean.variable_thickness => format!(
                "Wall is too thin for 50% variable tongue + {:.2} mm tolerance — try Step or Castellated",
                clean.tolerance_mm
            ),
            LipGrooveStyle::Tongue => format!(
                "Wall is too thin for tongue ({:.2} mm margins + {:.2} mm ridge) — try Step or Castellated",
                clean.outer_margin_mm, clean.lip_width_mm
            ),
            LipGrooveStyle::HalfLap => String::new(),
        };
        return (None, Some(msg));
    }

    let socket_dir = match clean.lip_side {
        PinSide::Negative => n,
        PinSide::Positive => [-n[0], -n[1], -n[2]],
    };
    let socket_mesh = match clean.lip_side {
        PinSide::Negative => &pos_w,
        PinSide::Positive => &neg_w,
    };
    let depth_loops: Vec<Vec<[f32; 2]>> =
        if clean.style == LipGrooveStyle::Step && comps_have_holes(&comps) {
            filter_depth_sample_loops(&lip_loops_2d, &comps)
        } else {
            lip_loops_2d.clone()
        };
    let depth_ok = check_loops_depth_ok(
        &depth_loops,
        socket_mesh,
        &norm_plane,
        u,
        v,
        socket_dir,
        clean.height_mm + clean.tolerance_mm + SOCKET_BACK_WALL_MM,
    );
    let note = if !depth_ok {
        Some(format!(
            "Part may be thinner than {:.1} mm groove depth + back wall in some regions",
            clean.height_mm + clean.tolerance_mm
        ))
    } else {
        None
    };

    let loops_3d: Vec<Vec<[f32; 3]>> = lip_loops_2d
        .into_iter()
        .map(|ring| {
            ring.into_iter()
                .map(|uv| norm_plane.lift_3d(uv, 0.0, u, v, n))
                .collect()
        })
        .collect();

    (
        Some(JointPreview::LipAndGroove {
            loops: loops_3d,
            height_mm: clean.height_mm,
            side: clean.lip_side,
        }),
        note,
    )
}

/// Compute live 3D viewport preview geometry for a Castellated split.
pub fn preview_cut_castellated(
    mesh: &TriMesh,
    plane: &CutPlane,
    opts: &CastellatedOptions,
) -> (Option<JointPreview>, Option<String>) {
    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        return (None, None);
    }
    let Ok(norm_plane) = CutPlane::from_point_normal(plane.origin, plane.normal, 0.0) else {
        return (None, None);
    };
    let clean = opts.sanitized();
    let (u0, v0, n) = norm_plane.basis();
    let (pos_raw, neg_raw) = clip_mesh_by_plane(mesh, &norm_plane);
    if pos_raw.indices.is_empty() || neg_raw.indices.is_empty() {
        return (
            None,
            Some("Cut plane does not intersect the part".to_owned()),
        );
    }
    let pos_w = weld_raw_mesh(&pos_raw.positions, &pos_raw.indices);
    let loops = extract_cut_loops(&pos_w.positions, &pos_w.indices, &norm_plane, u0, v0);
    let uv_loops: Vec<Vec<[f32; 2]>> = loops.into_iter().map(|l| l.uv).collect();
    if uv_loops.is_empty() {
        return (
            None,
            Some("No closed cut cross-section found for castellated teeth".to_owned()),
        );
    }

    let (u, v) = choose_castellated_basis(u0, v0, &uv_loops, clean.axis, clean.angle_deg);
    let (u_min, u_max, v_min, v_max) = loop_bounds_in_basis(&pos_w.positions, &norm_plane, u, v);
    let bounds = compute_tooth_boundaries(u_min, u_max, clean.tooth_width_mm);
    let tooth_count = bounds.len().saturating_sub(1);

    let half_h = 0.5 * clean.height_mm;
    let flank_segments: Vec<([f32; 3], [f32; 3])> = bounds
        .iter()
        .skip(1)
        .take(bounds.len().saturating_sub(2))
        .map(|&bu| {
            let a = norm_plane.lift_3d([bu, v_min], 0.0, u, v, n);
            let b = norm_plane.lift_3d([bu, v_max], 0.0, u, v, n);
            (a, b)
        })
        .collect();

    // Build a clean square-wave polyline along the cross-section centerline in `v`.
    let v_mid = 0.5 * (v_min + v_max);
    let mut wave_points: Vec<[f32; 3]> = Vec::new();
    for i in 0..tooth_count {
        let a = bounds[i];
        let b = bounds[i + 1];
        let is_high = (i % 2 == 0) != clean.flip_phase;
        let h = if is_high { half_h } else { -half_h };
        wave_points.push(norm_plane.lift_3d([a, v_mid], h, u, v, n));
        wave_points.push(norm_plane.lift_3d([b, v_mid], h, u, v, n));
    }

    let (h_min, h_max) = mesh_extent_along_normal(mesh, &norm_plane);
    let note = if tooth_count < 2 {
        Some("Tooth width exceeds cross-section span — reduce tooth width".to_owned())
    } else if -half_h <= h_min + 0.3 || half_h >= h_max - 0.3 {
        Some(format!(
            "Part is shallow near cut plane for {:.1} mm tooth height",
            clean.height_mm
        ))
    } else {
        None
    };

    (
        Some(JointPreview::Castellated {
            flank_segments,
            wave_points,
            normal: n,
            height_mm: clean.height_mm,
            tooth_count,
        }),
        note,
    )
}

// ---------------------------------------------------------------------------
// Lip & Groove builder
// ---------------------------------------------------------------------------

pub(super) fn split_lip_and_groove(
    mesh: &TriMesh,
    plane: &CutPlane,
    keep: CutKeep,
    opts: &LipGrooveOptions,
    auto_repair: bool,
) -> Result<CutResult> {
    let clean = opts.sanitized();
    if clean.style == LipGrooveStyle::HalfLap {
        return split_half_lap(mesh, plane, keep, &clean, auto_repair);
    }
    let (u, v, n) = plane.basis();
    let (pos_raw, neg_raw) = clip_mesh_by_plane(mesh, plane);
    let has_pos = !pos_raw.indices.is_empty();
    let has_neg = !neg_raw.indices.is_empty();

    if !has_pos && !has_neg {
        return Err(NestCraftError::InvalidInput(
            "mesh produced no triangles after plane split".to_owned(),
        ));
    }
    if !has_pos || !has_neg {
        let side_out = finalize_side_mesh(mesh.clone(), auto_repair);
        return Ok(CutResult {
            positive: (has_pos && matches!(keep, CutKeep::Both | CutKeep::Positive))
                .then(|| side_out.clone()),
            negative: (has_neg && matches!(keep, CutKeep::Both | CutKeep::Negative))
                .then_some(side_out),
            placed_pins: Vec::new(),
            skipped_pins_reason: Some(
                "Cut plane does not intersect this part (no cross-section for lip & groove)"
                    .to_owned(),
            ),
            joint_summary: None,
        });
    }

    let pos_w = weld_raw_mesh(&pos_raw.positions, &pos_raw.indices);
    let neg_w = weld_raw_mesh(&neg_raw.positions, &neg_raw.indices);
    let pos_loops = extract_cut_loops(&pos_w.positions, &pos_w.indices, plane, u, v);
    let neg_loops = extract_cut_loops(&neg_w.positions, &neg_w.indices, plane, u, v);

    let ref_uv: Vec<Vec<[f32; 2]>> = if !pos_loops.is_empty() {
        pos_loops.iter().map(|l| l.uv.clone()).collect()
    } else {
        neg_loops.iter().map(|l| l.uv.clone()).collect()
    };
    let comps = classify_components(&ref_uv);

    let want_pos = matches!(keep, CutKeep::Both | CutKeep::Positive);
    let want_neg = matches!(keep, CutKeep::Both | CutKeep::Negative);

    let (lip_dir, (u_c, v_c)) = match clean.lip_side {
        PinSide::Negative => (n, (u, v)),
        PinSide::Positive => ([-n[0], -n[1], -n[2]], (u, [-v[0], -v[1], -v[2]])),
    };
    let socket_mesh = match clean.lip_side {
        PinSide::Negative => &pos_w,
        PinSide::Positive => &neg_w,
    };

    // Extract male/female 2D band loops.
    let (male_loops, female_loops, use_step_conformal, note) = match clean.style {
        LipGrooveStyle::HalfLap => (Vec::new(), Vec::new(), false, None),
        LipGrooveStyle::Tongue => {
            let (m, f) = if clean.variable_thickness {
                (
                    extract_tongue_variable_loops(&comps, clean.tolerance_mm, clean.min_wall_mm),
                    extract_tongue_variable_loops(&comps, 0.0, clean.min_wall_mm),
                )
            } else {
                let male_margin = clean.outer_margin_mm + clean.tolerance_mm;
                let male_width = (clean.lip_width_mm - 2.0 * clean.tolerance_mm).max(0.0);
                let m = if male_width > 0.15 {
                    extract_tongue_loops(&comps, male_margin, male_width)
                } else {
                    Vec::new()
                };
                let f = extract_tongue_loops(&comps, clean.outer_margin_mm, clean.lip_width_mm);
                (m, f)
            };
            if m.is_empty() || f.is_empty() {
                (
                    Vec::new(),
                    Vec::new(),
                    false,
                    Some(
                        "Wall is too thin for centered tongue & groove — try Step (Rabbet) or Castellated"
                            .to_owned(),
                    ),
                )
            } else if !check_loops_depth_ok(
                &f,
                socket_mesh,
                plane,
                u,
                v,
                lip_dir,
                clean.height_mm + clean.tolerance_mm + SOCKET_BACK_WALL_MM,
            ) {
                (
                    Vec::new(),
                    Vec::new(),
                    false,
                    Some(format!(
                        "Part is too thin along cut normal for {:.1} mm groove depth",
                        clean.height_mm + clean.tolerance_mm
                    )),
                )
            } else {
                (m, f, false, None)
            }
        }
        LipGrooveStyle::Step if clean.variable_thickness => {
            let m_outer_only =
                extract_step_variable_outer_offsets(&comps, clean.tolerance_mm, clean.min_wall_mm);
            let f_outer_only =
                extract_step_variable_outer_offsets(&comps, 0.0, clean.min_wall_mm);
            let m_region =
                extract_step_variable_loops(&comps, clean.tolerance_mm, clean.min_wall_mm, true);
            let f_region = extract_step_variable_loops(&comps, 0.0, clean.min_wall_mm, true);
            if m_region.is_empty() || f_region.is_empty() {
                (
                    Vec::new(),
                    Vec::new(),
                    false,
                    Some(
                        "Cross-section is too thin for 50% variable step + tolerance — try Castellated"
                            .to_owned(),
                    ),
                )
            } else {
                let male_clear = step_loops_strictly_inside_components(&m_outer_only, &comps);
                let female_clear = step_loops_strictly_inside_components(&f_outer_only, &comps);
                let holes_vertical = !comps_have_holes(&comps)
                    || inner_holes_are_vertical(socket_mesh, plane, u, v, lip_dir, &comps);
                let depth_loops: Vec<Vec<[f32; 2]>> = if comps_have_holes(&comps) {
                    filter_depth_sample_loops(&f_outer_only, &comps)
                } else {
                    f_region.clone()
                };
                if !check_loops_depth_ok(
                    &depth_loops,
                    socket_mesh,
                    plane,
                    u,
                    v,
                    lip_dir,
                    clean.height_mm + clean.tolerance_mm + SOCKET_BACK_WALL_MM,
                ) {
                    (
                        Vec::new(),
                        Vec::new(),
                        false,
                        Some(format!(
                            "Part is too thin along cut normal for {:.1} mm groove depth",
                            clean.height_mm + clean.tolerance_mm
                        )),
                    )
                } else if male_clear && female_clear && holes_vertical {
                    (m_outer_only, f_outer_only, true, None)
                } else {
                    // Boolean fallback for curved/tapered hollow walls; inner loop overshoots into hole.
                    (m_region, f_region, false, None)
                }
            }
        }
        LipGrooveStyle::Step => {
            let m_off = clean.lip_width_mm + clean.tolerance_mm;
            let f_off = clean.lip_width_mm;
            let m_outer_only = extract_step_outer_offsets(&comps, m_off);
            let f_outer_only = extract_step_outer_offsets(&comps, f_off);
            let m_region = extract_step_preview_loops(&comps, m_off);
            let f_region = extract_step_preview_loops(&comps, f_off);

            if m_region.is_empty() || f_region.is_empty() {
                (
                    Vec::new(),
                    Vec::new(),
                    false,
                    Some(
                        "Cross-section is too thin for requested rim width + tolerance — try Castellated"
                            .to_owned(),
                    ),
                )
            } else {
                let male_clear = step_loops_strictly_inside_components(&m_outer_only, &comps);
                let female_clear = step_loops_strictly_inside_components(&f_outer_only, &comps);
                let holes_vertical = !comps_have_holes(&comps)
                    || inner_holes_are_vertical(socket_mesh, plane, u, v, lip_dir, &comps);
                let depth_loops: Vec<Vec<[f32; 2]>> = if comps_have_holes(&comps) {
                    filter_depth_sample_loops(&f_outer_only, &comps)
                } else {
                    f_region.clone()
                };
                let depth_ok = check_loops_depth_ok(
                    &depth_loops,
                    socket_mesh,
                    plane,
                    u,
                    v,
                    lip_dir,
                    clean.height_mm + clean.tolerance_mm + SOCKET_BACK_WALL_MM,
                );
                if !depth_ok {
                    (
                        Vec::new(),
                        Vec::new(),
                        false,
                        Some(format!(
                            "Part is too thin along cut normal for {:.1} mm groove depth",
                            clean.height_mm + clean.tolerance_mm
                        )),
                    )
                } else if male_clear && female_clear && holes_vertical {
                    (m_outer_only, f_outer_only, true, None)
                } else {
                    // Use boolean fallback for curved/tapered hollow inner walls or pinching ribs.
                    (m_region, f_region, false, None)
                }
            }
        }
    };

    let has_feature = !male_loops.is_empty() && !female_loops.is_empty();
    let is_boolean_step = has_feature && clean.style == LipGrooveStyle::Step && !use_step_conformal;
    let groove_depth = clean.height_mm + clean.tolerance_mm;

    let build_half = |half: &RawMesh, cut_loops: &[CutLoop], is_positive: bool| -> Result<TriMesh> {
        let is_male = (clean.lip_side == PinSide::Positive) == is_positive;
        if !has_feature {
            return cap_flat_half(half, cut_loops, plane, u, v, n, is_positive);
        }
        let feature_loops = if is_male { &male_loops } else { &female_loops };
        let depth = if is_male { clean.height_mm } else { groove_depth };

        match clean.style {
            LipGrooveStyle::HalfLap => cap_flat_half(half, cut_loops, plane, u, v, n, is_positive),
            LipGrooveStyle::Tongue => cap_and_extrude_interior_loops(
                half,
                cut_loops,
                feature_loops,
                plane,
                u,
                v,
                n,
                u_c,
                v_c,
                lip_dir,
                is_positive,
                is_male,
                depth,
            ),
            LipGrooveStyle::Step if use_step_conformal && (is_male || !comps_have_holes(&comps)) => {
                cap_and_extrude_step_conformal(
                    half,
                    cut_loops,
                    feature_loops,
                    plane,
                    u,
                    v,
                    n,
                    u_c,
                    v_c,
                    lip_dir,
                    is_positive,
                    is_male,
                    depth,
                )
            }
            LipGrooveStyle::Step if use_step_conformal && !is_male && comps_have_holes(&comps) => {
                cap_female_hollow_step_slab(
                    half,
                    cut_loops,
                    feature_loops,
                    &comps,
                    plane,
                    u,
                    v,
                    n,
                    u_c,
                    v_c,
                    lip_dir,
                    is_positive,
                    depth,
                )
            }
            LipGrooveStyle::Step => {
                let base_mesh = cap_flat_half(half, cut_loops, plane, u, v, n, is_positive)?;
                let prism_loops = if use_step_conformal {
                    extract_step_preview_loops(&comps, clean.lip_width_mm)
                } else {
                    feature_loops.to_vec()
                };
                if prism_loops.is_empty() {
                    return Ok(base_mesh);
                }
                let prism = build_extruded_loops_mesh(
                    &prism_loops,
                    plane,
                    u,
                    v,
                    lip_dir,
                    -BOOL_OVERSHOOT_MM,
                    depth,
                )?;
                let op = if is_male {
                    BooleanOp::Union
                } else {
                    BooleanOp::Difference
                };
                match mesh_boolean_local(&base_mesh, &prism, op) {
                    Ok(m) => Ok(m),
                    Err(_) => Ok(base_mesh),
                }
            }
        }
    };

    let positive = if want_pos {
        let m = build_half(&pos_w, &pos_loops, true)?;
        Some(finalize_side_mesh(m, auto_repair))
    } else {
        None
    };
    let negative = if want_neg {
        let m = build_half(&neg_w, &neg_loops, false)?;
        Some(finalize_side_mesh(m, auto_repair))
    } else {
        None
    };

    let summary = if has_feature {
        let style_name = match (clean.style, clean.variable_thickness) {
            (LipGrooveStyle::Step, false) => "step lip & groove",
            (LipGrooveStyle::Step, true) => "step lip & groove (50% variable)",
            (LipGrooveStyle::Tongue, false) => "tongue & groove",
            (LipGrooveStyle::Tongue, true) => "tongue & groove (50% variable)",
            (LipGrooveStyle::HalfLap, _) => "half-lap stair",
        };
        if is_boolean_step {
            Some(format!("{style_name} (boolean)"))
        } else {
            Some(style_name.to_owned())
        }
    } else {
        None
    };

    Ok(CutResult {
        positive,
        negative,
        placed_pins: Vec::new(),
        skipped_pins_reason: note,
        joint_summary: summary,
    })
}

/// Cap a half with a plain flat conformal cap (no alignment features).
fn cap_flat_half(
    half: &RawMesh,
    cut_loops: &[CutLoop],
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
    n: [f32; 3],
    is_positive_half: bool,
) -> Result<TriMesh> {
    let mut out = RawMesh {
        positions: half.positions.clone(),
        indices: half.indices.clone(),
    };
    if !cut_loops.is_empty() {
        let mut all_loops: Vec<Vec<[f32; 2]>> = Vec::with_capacity(cut_loops.len());
        let mut exact_xyz: HashMap<(u32, u32), [f32; 3]> = HashMap::new();
        for cl in cut_loops {
            all_loops.push(cl.uv.clone());
            for (&uv, &xyz) in cl.uv.iter().zip(&cl.xyz) {
                exact_xyz.insert((uv[0].to_bits(), uv[1].to_bits()), xyz);
            }
        }
        if let Some(poly) = triangulate_loops(&all_loops) {
            append_cap_poly(&mut out, &poly, &exact_xyz, plane, u, v, n, 0.0, is_positive_half);
        }
    }
    let welded = weld_raw_mesh(&out.positions, &out.indices);
    TriMesh::from_indexed(welded.positions, welded.indices)
}

#[allow(clippy::too_many_arguments)]
fn append_cap_poly(
    out: &mut RawMesh,
    poly: &crate::text_mesh::Poly2D,
    exact_xyz: &HashMap<(u32, u32), [f32; 3]>,
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
    n: [f32; 3],
    h: f32,
    face_neg_n: bool,
) {
    let base = out.positions.len() as u32;
    for &uv in &poly.verts {
        let xyz = if h == 0.0 {
            exact_xyz
                .get(&(uv[0].to_bits(), uv[1].to_bits()))
                .copied()
                .unwrap_or_else(|| plane.lift_3d(uv, 0.0, u, v, n))
        } else {
            plane.lift_3d(uv, h, u, v, n)
        };
        out.positions.push(xyz);
    }
    for &[a, b, c] in &poly.tris {
        if face_neg_n {
            out.indices.push([base + a, base + c, base + b]);
        } else {
            out.indices.push([base + a, base + b, base + c]);
        }
    }
}

/// Conformal cap + extrusion for strictly-interior Tongue & Groove band loops.
#[allow(clippy::too_many_arguments)]
fn cap_and_extrude_interior_loops(
    half: &RawMesh,
    cut_loops: &[CutLoop],
    band_loops: &[Vec<[f32; 2]>],
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
    n: [f32; 3],
    u_c: [f32; 3],
    v_c: [f32; 3],
    lip_dir: [f32; 3],
    is_positive_half: bool,
    is_male: bool,
    depth: f32,
) -> Result<TriMesh> {
    let mut out = RawMesh {
        positions: half.positions.clone(),
        indices: half.indices.clone(),
    };
    let mut exact_xyz: HashMap<(u32, u32), [f32; 3]> = HashMap::new();
    let mut base_loops: Vec<Vec<[f32; 2]>> = Vec::with_capacity(cut_loops.len() + band_loops.len());
    for cl in cut_loops {
        base_loops.push(cl.uv.clone());
        for (&uv, &xyz) in cl.uv.iter().zip(&cl.xyz) {
            exact_xyz.insert((uv[0].to_bits(), uv[1].to_bits()), xyz);
        }
    }
    for bl in band_loops {
        base_loops.push(bl.clone());
    }

    if let Some(base_poly) = triangulate_loops(&base_loops) {
        append_cap_poly(&mut out, &base_poly, &exact_xyz, plane, u, v, n, 0.0, is_positive_half);
    } else {
        return cap_flat_half(half, cut_loops, plane, u, v, n, is_positive_half);
    }

    // Plateau / groove floor cap in `(u, v)` space lifted along `lip_dir` by `depth`.
    let signed_h = if lip_dir_matches_n(lip_dir, n) { depth } else { -depth };
    if let Some(top_poly) = triangulate_loops(band_loops) {
        let face_neg_n = if is_male {
            !lip_dir_matches_n(lip_dir, n)
        } else {
            lip_dir_matches_n(lip_dir, n)
        };
        let empty = HashMap::new();
        append_cap_poly(&mut out, &top_poly, &empty, plane, u, v, n, signed_h, face_neg_n);
    }

    // Stitch vertical walls in `(u_c, v_c, lip_dir)` right-handed frame.
    append_extruded_walls(
        &mut out,
        band_loops,
        plane,
        u,
        v,
        n,
        u_c,
        v_c,
        lip_dir,
        0.0,
        depth,
        !is_male,
    );

    let welded = weld_raw_mesh(&out.positions, &out.indices);
    TriMesh::from_indexed(welded.positions, welded.indices)
}

/// Conformal cap + extrusion for Step / Rabbet when step loops lie strictly inside the
/// cross-section and any hollow inner walls are vertical.
#[allow(clippy::too_many_arguments)]
fn cap_and_extrude_step_conformal(
    half: &RawMesh,
    cut_loops: &[CutLoop],
    step_loops: &[Vec<[f32; 2]>],
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
    n: [f32; 3],
    u_c: [f32; 3],
    v_c: [f32; 3],
    lip_dir: [f32; 3],
    is_positive_half: bool,
    is_male: bool,
    depth: f32,
) -> Result<TriMesh> {
    let mut out = RawMesh {
        positions: half.positions.clone(),
        indices: half.indices.clone(),
    };
    let mut exact_xyz: HashMap<(u32, u32), [f32; 3]> = HashMap::new();
    let uv_all: Vec<Vec<[f32; 2]>> = cut_loops.iter().map(|cl| cl.uv.clone()).collect();
    for cl in cut_loops {
        for (&uv, &xyz) in cl.uv.iter().zip(&cl.xyz) {
            exact_xyz.insert((uv[0].to_bits(), uv[1].to_bits()), xyz);
        }
    }
    let comps = classify_components(&uv_all);

    // Build outer rim loops at h = 0 (each outer loop minus its step loop).
    let mut rim_loops: Vec<Vec<[f32; 2]>> = Vec::new();
    for comp in &comps {
        rim_loops.push(comp.outer.clone());
    }
    for sl in step_loops {
        rim_loops.push(sl.clone());
    }
    if let Some(rim_poly) = triangulate_loops(&rim_loops) {
        append_cap_poly(&mut out, &rim_poly, &exact_xyz, plane, u, v, n, 0.0, is_positive_half);
    } else {
        return cap_flat_half(half, cut_loops, plane, u, v, n, is_positive_half);
    }

    // Build plateau loops at h = signed_h (each step loop minus any holes inside it).
    let mut plateau_loops: Vec<Vec<[f32; 2]>> = step_loops.to_vec();
    let mut inner_holes: Vec<Vec<[f32; 2]>> = Vec::new();
    for comp in &comps {
        for hole in &comp.holes {
            plateau_loops.push(hole.clone());
            inner_holes.push(hole.clone());
        }
    }
    let signed_h = if lip_dir_matches_n(lip_dir, n) { depth } else { -depth };
    if let Some(plat_poly) = triangulate_loops(&plateau_loops) {
        let face_neg_n = if is_male {
            !lip_dir_matches_n(lip_dir, n)
        } else {
            lip_dir_matches_n(lip_dir, n)
        };
        let empty = HashMap::new();
        append_cap_poly(&mut out, &plat_poly, &empty, plane, u, v, n, signed_h, face_neg_n);
    }

    // Vertical step walls along `step_loops` (outer CCWs in `(u_c, v_c)`).
    append_extruded_walls_explicit(
        &mut out,
        step_loops,
        plane,
        v,
        u_c,
        v_c,
        lip_dir,
        0.0,
        depth,
        !is_male,
        true,
    );
    // Vertical continuation walls along any hollow `inner_holes` connecting h=0 to h=depth
    // (male half only — female hollow half uses boolean subtraction so bore opens cleanly at h=depth).
    if is_male && !inner_holes.is_empty() {
        append_extruded_walls_explicit(
            &mut out,
            &inner_holes,
            plane,
            v,
            u_c,
            v_c,
            lip_dir,
            0.0,
            depth,
            false,
            false,
        );
    }

    let welded = weld_raw_mesh(&out.positions, &out.indices);
    TriMesh::from_indexed(welded.positions, welded.indices)
}

/// Zero-boolean female Step/Rabbet builder for hollow vertical-walled parts:
/// clips `half` at `depth`, drops inner-bore wall components from the `[0, depth]` slab,
/// and conformally caps the outer rim (`h = 0`), vertical step wall (`0..depth`), and
/// groove floor (`h = depth`).
#[allow(clippy::too_many_arguments)]
fn cap_female_hollow_step_slab(
    half: &RawMesh,
    cut_loops: &[CutLoop],
    step_loops: &[Vec<[f32; 2]>],
    comps: &[CsComponent],
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
    n: [f32; 3],
    u_c: [f32; 3],
    v_c: [f32; 3],
    lip_dir: [f32; 3],
    is_positive_half: bool,
    depth: f32,
) -> Result<TriMesh> {
    let Ok(half_tri) = TriMesh::from_indexed(half.positions.clone(), half.indices.clone()) else {
        return cap_flat_half(half, cut_loops, plane, u, v, n, is_positive_half);
    };
    let floor_plane = CutPlane {
        origin: [
            plane.origin[0] + lip_dir[0] * depth,
            plane.origin[1] + lip_dir[1] * depth,
            plane.origin[2] + lip_dir[2] * depth,
        ],
        normal: lip_dir,
    };
    let (beyond_raw, slab_raw) = clip_mesh_by_plane(&half_tri, &floor_plane);
    let slab_w = weld_raw_mesh(&slab_raw.positions, &slab_raw.indices);

    // Keep only connected components of `slab_w` that lie on outer loops (discarding inner bores).
    let kept_slab = keep_outer_slab_components(&slab_w, plane, u, v, comps);
    let mut out = weld_raw_mesh(&beyond_raw.positions, &beyond_raw.indices);
    append_raw_mesh(&mut out, &kept_slab);

    // Outer rim cap at h = 0 (outer loops minus step loops).
    let mut exact_xyz0: HashMap<(u32, u32), [f32; 3]> = HashMap::new();
    for cl in cut_loops {
        for (&uv, &xyz) in cl.uv.iter().zip(&cl.xyz) {
            exact_xyz0.insert((uv[0].to_bits(), uv[1].to_bits()), xyz);
        }
    }
    let mut rim_loops: Vec<Vec<[f32; 2]>> = comps.iter().map(|c| c.outer.clone()).collect();
    rim_loops.extend(step_loops.iter().cloned());
    if let Some(rim_poly) = triangulate_loops(&rim_loops) {
        append_cap_poly(&mut out, &rim_poly, &exact_xyz0, plane, u, v, n, 0.0, is_positive_half);
    } else {
        return cap_flat_half(half, cut_loops, plane, u, v, n, is_positive_half);
    }

    // Groove floor cap at h = depth (step loops minus actual floor hole loops from `beyond_raw`).
    let beyond_w = weld_raw_mesh(&beyond_raw.positions, &beyond_raw.indices);
    let floor_loops = extract_cut_loops(&beyond_w.positions, &beyond_w.indices, &floor_plane, u, v);
    let mut exact_xyz1: HashMap<(u32, u32), [f32; 3]> = HashMap::new();
    let floor_uv: Vec<Vec<[f32; 2]>> = floor_loops
        .iter()
        .map(|cl| {
            for (&uv, &xyz) in cl.uv.iter().zip(&cl.xyz) {
                exact_xyz1.insert((uv[0].to_bits(), uv[1].to_bits()), xyz);
            }
            cl.uv.clone()
        })
        .collect();
    let floor_comps = classify_components(&floor_uv);
    let mut plateau_loops: Vec<Vec<[f32; 2]>> = step_loops.to_vec();
    for fc in &floor_comps {
        for hole in &fc.holes {
            plateau_loops.push(hole.clone());
        }
    }
    if let Some(plat_poly) = triangulate_loops(&plateau_loops) {
        let face_neg_n = lip_dir_matches_n(lip_dir, n);
        append_cap_poly(
            &mut out,
            &plat_poly,
            &exact_xyz1,
            &floor_plane,
            u,
            v,
            n,
            0.0,
            face_neg_n,
        );
    }

    // Inward vertical step walls along `step_loops` from h = 0 to h = depth.
    append_extruded_walls_explicit(
        &mut out,
        step_loops,
        plane,
        v,
        u_c,
        v_c,
        lip_dir,
        0.0,
        depth,
        true,
        true,
    );

    let welded = weld_raw_mesh(&out.positions, &out.indices);
    TriMesh::from_indexed(welded.positions, welded.indices)
}

/// Partition `slab` into edge-connected triangle shells and retain only shells whose
/// vertices on the cut plane lie closer to an outer loop than to an inner hole loop.
fn keep_outer_slab_components(
    slab: &RawMesh,
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
    comps: &[CsComponent],
) -> RawMesh {
    let n_tris = slab.indices.len();
    if n_tris == 0 {
        return RawMesh::default();
    }
    // Build vertex-to-triangle adjacency for fast BFS component discovery.
    let mut v2t: HashMap<u32, Vec<usize>> = HashMap::new();
    for (ti, &[a, b, c]) in slab.indices.iter().enumerate() {
        for vid in [a, b, c] {
            v2t.entry(vid).or_default().push(ti);
        }
    }
    let mut visited = vec![false; n_tris];
    let mut out = RawMesh::default();
    let mut stack = Vec::new();
    let mut comp_tris = Vec::new();

    for start in 0..n_tris {
        if visited[start] {
            continue;
        }
        visited[start] = true;
        stack.push(start);
        comp_tris.clear();
        let mut best_outer_d = f32::INFINITY;
        let mut best_hole_d = f32::INFINITY;

        while let Some(ti) = stack.pop() {
            comp_tris.push(ti);
            let tri = slab.indices[ti];
            for &vid in &tri {
                let p = slab.positions[vid as usize];
                if plane.signed_distance_f64(p).abs() <= CAP_EDGE_PLANE_EPS * 5.0 {
                    let uv = plane.project_2d(p, u, v);
                    for c in comps {
                        best_outer_d = best_outer_d.min(min_dist_to_ring(uv, &c.outer));
                        for h in &c.holes {
                            best_hole_d = best_hole_d.min(min_dist_to_ring(uv, h));
                        }
                    }
                }
                if let Some(nbrs) = v2t.get(&vid) {
                    for &nt in nbrs {
                        if !visited[nt] {
                            visited[nt] = true;
                            stack.push(nt);
                        }
                    }
                }
            }
        }

        if best_outer_d <= best_hole_d {
            for &ti in &comp_tris {
                let [a, b, c] = slab.indices[ti];
                out.push_tri(
                    slab.positions[a as usize],
                    slab.positions[b as usize],
                    slab.positions[c as usize],
                );
            }
        }
    }
    out
}

/// Stitch vertical wall quads for 2D loops with explicit target winding (`want_ccw`).
#[allow(clippy::too_many_arguments)]
fn append_extruded_walls_explicit(
    out: &mut RawMesh,
    loops_uv: &[Vec<[f32; 2]>],
    plane: &CutPlane,
    v: [f32; 3],
    u_c: [f32; 3],
    v_c: [f32; 3],
    lip_dir: [f32; 3],
    h0: f32,
    h1: f32,
    inward: bool,
    want_ccw: bool,
) {
    let flip_v = Vec3::from_array(v_c).dot(Vec3::from_array(v)) < 0.0;
    for raw_ring in loops_uv {
        if raw_ring.len() < 3 {
            continue;
        }
        let mut ring: Vec<[f32; 2]> = raw_ring
            .iter()
            .map(|&[pu, pv]| [pu, if flip_v { -pv } else { pv }])
            .collect();
        let area = signed_area_2d(&ring);
        if (want_ccw && area < 0.0) || (!want_ccw && area > 0.0) {
            ring.reverse();
        }
        push_wall_ring(out, &ring, plane, u_c, v_c, lip_dir, h0, h1, inward);
    }
}

#[allow(clippy::too_many_arguments)]
fn push_wall_ring(
    out: &mut RawMesh,
    ring: &[[f32; 2]],
    plane: &CutPlane,
    u_c: [f32; 3],
    v_c: [f32; 3],
    lip_dir: [f32; 3],
    h0: f32,
    h1: f32,
    inward: bool,
) {
    let len = ring.len();
    let base_lo = out.positions.len() as u32;
    for &uvc in ring {
        out.positions.push([
            plane.origin[0] + u_c[0] * uvc[0] + v_c[0] * uvc[1] + lip_dir[0] * h0,
            plane.origin[1] + u_c[1] * uvc[0] + v_c[1] * uvc[1] + lip_dir[1] * h0,
            plane.origin[2] + u_c[2] * uvc[0] + v_c[2] * uvc[1] + lip_dir[2] * h0,
        ]);
    }
    let base_hi = out.positions.len() as u32;
    for &uvc in ring {
        out.positions.push([
            plane.origin[0] + u_c[0] * uvc[0] + v_c[0] * uvc[1] + lip_dir[0] * h1,
            plane.origin[1] + u_c[1] * uvc[0] + v_c[1] * uvc[1] + lip_dir[1] * h1,
            plane.origin[2] + u_c[2] * uvc[0] + v_c[2] * uvc[1] + lip_dir[2] * h1,
        ]);
    }
    for i in 0..len {
        let j = (i + 1) % len;
        let a0 = base_lo + i as u32;
        let b0 = base_lo + j as u32;
        let a1 = base_hi + i as u32;
        let b1 = base_hi + j as u32;
        if inward {
            out.indices.push([b0, a0, a1]);
            out.indices.push([b0, a1, b1]);
        } else {
            out.indices.push([a0, b0, b1]);
            out.indices.push([a0, b1, a1]);
        }
    }
}

/// Stitch vertical wall quads for 2D loops in `(u, v)` extruded along `lip_dir` from `h0` to `h1`.
/// Loop winding is normalized using nesting depth parity in the right-handed `(u_c, v_c, lip_dir)` frame.
#[allow(clippy::too_many_arguments)]
fn append_extruded_walls(
    out: &mut RawMesh,
    loops_uv: &[Vec<[f32; 2]>],
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
    n: [f32; 3],
    u_c: [f32; 3],
    v_c: [f32; 3],
    lip_dir: [f32; 3],
    h0: f32,
    h1: f32,
    inward: bool,
) {
    // Reproject loops into `(u_c, v_c)` to guarantee CCW outers / CW holes in the extrusion frame.
    let flip_v = Vec3::from_array(v_c).dot(Vec3::from_array(v)) < 0.0;
    let reprojected: Vec<Vec<[f32; 2]>> = loops_uv
        .iter()
        .map(|ring| {
            ring.iter()
                .map(|&[pu, pv]| [pu, if flip_v { -pv } else { pv }])
                .collect()
        })
        .collect();
    let oriented = orient_loops_by_depth(&reprojected);
    let _ = (u, v, n, u_c, v_c);

    for ring in oriented {
        if ring.len() >= 3 {
            push_wall_ring(out, &ring, plane, u_c, v_c, lip_dir, h0, h1, inward);
        }
    }
}

/// Build a closed watertight 3D prism mesh by extruding `loops_uv` along `dir` from `h0` to `h1`.
fn build_extruded_loops_mesh(
    loops_uv: &[Vec<[f32; 2]>],
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
    dir: [f32; 3],
    h0: f32,
    h1: f32,
) -> Result<TriMesh> {
    let (_, _, n) = plane.basis();
    let dir_is_pos = lip_dir_matches_n(dir, n);
    let (u_c, v_c) = if dir_is_pos {
        (u, v)
    } else {
        (u, [-v[0], -v[1], -v[2]])
    };
    let mut out = RawMesh::default();
    let empty = HashMap::new();
    let poly = triangulate_loops(loops_uv).ok_or_else(|| {
        NestCraftError::InvalidInput("failed to triangulate lip & groove profile".to_owned())
    })?;
    let s0 = if dir_is_pos { h0 } else { -h0 };
    let s1 = if dir_is_pos { h1 } else { -h1 };
    // Bottom cap faces `-dir`, top cap faces `+dir`.
    append_cap_poly(&mut out, &poly, &empty, plane, u, v, n, s0, dir_is_pos);
    append_cap_poly(&mut out, &poly, &empty, plane, u, v, n, s1, !dir_is_pos);
    append_extruded_walls(&mut out, loops_uv, plane, u, v, n, u_c, v_c, dir, h0, h1, false);
    let welded = weld_raw_mesh(&out.positions, &out.indices);
    TriMesh::from_indexed(welded.positions, welded.indices)
}

fn lip_dir_matches_n(dir: [f32; 3], n: [f32; 3]) -> bool {
    Vec3::from_array(dir).dot(Vec3::from_array(n)) > 0.0
}

// ---------------------------------------------------------------------------
// Castellated (square-wave / finger joint) builder
// ---------------------------------------------------------------------------

pub(super) fn split_castellated(
    mesh: &TriMesh,
    plane: &CutPlane,
    keep: CutKeep,
    opts: &CastellatedOptions,
    auto_repair: bool,
) -> Result<CutResult> {
    let clean = opts.sanitized();
    let (u0, v0, n) = plane.basis();
    let (pos_check, neg_check) = clip_mesh_by_plane(mesh, plane);
    if pos_check.indices.is_empty() || neg_check.indices.is_empty() {
        let side_out = finalize_side_mesh(mesh.clone(), auto_repair);
        let has_pos = !pos_check.indices.is_empty();
        return Ok(CutResult {
            positive: (has_pos && matches!(keep, CutKeep::Both | CutKeep::Positive))
                .then(|| side_out.clone()),
            negative: (!has_pos && matches!(keep, CutKeep::Both | CutKeep::Negative))
                .then_some(side_out),
            placed_pins: Vec::new(),
            skipped_pins_reason: Some(
                "Cut plane does not intersect this part (no cross-section for castellated teeth)"
                    .to_owned(),
            ),
            joint_summary: None,
        });
    }

    let pos_w = weld_raw_mesh(&pos_check.positions, &pos_check.indices);
    let uv_loops: Vec<Vec<[f32; 2]>> =
        extract_cut_loops(&pos_w.positions, &pos_w.indices, plane, u0, v0)
            .into_iter()
            .map(|l| l.uv)
            .collect();
    let (u, v) = choose_castellated_basis(u0, v0, &uv_loops, clean.axis, clean.angle_deg);

    // Measure part extent along `u` inside the tooth slab and along `n`.
    let (u_min, u_max, _, _) = loop_bounds_in_basis(&pos_w.positions, plane, u, v);
    let (h_min, h_max) = mesh_extent_along_normal(mesh, plane);
    let half_h = 0.5 * clean.height_mm;

    let bounds = compute_tooth_boundaries(u_min, u_max, clean.tooth_width_mm);
    let tooth_count = bounds.len().saturating_sub(1);

    let want_pos = matches!(keep, CutKeep::Both | CutKeep::Positive);
    let want_neg = matches!(keep, CutKeep::Both | CutKeep::Negative);

    // If the part doesn't extend past both tooth planes, fall back cleanly to a flat cut.
    if tooth_count < 2 || -half_h <= h_min + 0.1 || half_h >= h_max - 0.1 {
        let neg_w = weld_raw_mesh(&neg_check.positions, &neg_check.indices);
        let pos_loops = extract_cut_loops(&pos_w.positions, &pos_w.indices, plane, u0, v0);
        let neg_loops = extract_cut_loops(&neg_w.positions, &neg_w.indices, plane, u0, v0);
        let note = if tooth_count < 2 {
            "Tooth width exceeds cross-section span — reduce tooth width".to_owned()
        } else {
            format!(
                "Part is too shallow near cut plane for {:.1} mm tooth height",
                clean.height_mm
            )
        };
        return Ok(CutResult {
            positive: want_pos
                .then(|| cap_flat_half(&pos_w, &pos_loops, plane, u0, v0, n, true))
                .transpose()?
                .map(|m| finalize_side_mesh(m, auto_repair)),
            negative: want_neg
                .then(|| cap_flat_half(&neg_w, &neg_loops, plane, u0, v0, n, false))
                .transpose()?
                .map(|m| finalize_side_mesh(m, auto_repair)),
            placed_pins: Vec::new(),
            skipped_pins_reason: Some(note),
            joint_summary: None,
        });
    }

    let half_tol = 0.5 * clean.tolerance_mm;
    let margin_pad = clean.tooth_width_mm.max(10.0);

    let negative = if want_neg {
        // `-` side: body below `h = -H/2`, teeth up to `h = +H/2 - tol` on even parity (unless flipped).
        let h_base = -half_h;
        let h_top = (half_h - clean.tolerance_mm).max(h_base + 0.2);
        let intervals = build_tooth_intervals(&bounds, half_tol, clean.flip_phase, margin_pad);
        let m = build_castellated_half(
            mesh, plane, u, v, n, h_base, h_top, true, &intervals,
        )?;
        Some(finalize_side_mesh(m, auto_repair))
    } else {
        None
    };

    let positive = if want_pos {
        // `+` side: body above `h = +H/2`, teeth down to `h = -H/2` on opposite parity (flush datum!).
        let flipped_plane = CutPlane {
            origin: [
                plane.origin[0] + n[0] * half_h,
                plane.origin[1] + n[1] * half_h,
                plane.origin[2] + n[2] * half_h,
            ],
            normal: [-n[0], -n[1], -n[2]],
        };
        let fn_dir = flipped_plane.normal;
        // Keep right-handed `(u, v_f, fn_dir)` basis matching `u`.
        let v_f = [-v[0], -v[1], -v[2]];
        let intervals = build_tooth_intervals(&bounds, half_tol, !clean.flip_phase, margin_pad);
        let m = build_castellated_half(
            mesh,
            &flipped_plane,
            u,
            v_f,
            fn_dir,
            0.0,
            clean.height_mm,
            true,
            &intervals,
        )?;
        Some(finalize_side_mesh(m, auto_repair))
    } else {
        None
    };

    Ok(CutResult {
        positive,
        negative,
        placed_pins: Vec::new(),
        skipped_pins_reason: None,
        joint_summary: Some(format!("castellated joint ({tooth_count} teeth)")),
    })
}

/// Exact 2-step one-sided half-lap stair joint (`_|¯`) preview reusing the castellated preview renderer.
fn preview_half_lap(
    mesh: &TriMesh,
    norm_plane: &CutPlane,
    clean: &LipGrooveOptions,
) -> (Option<JointPreview>, Option<String>) {
    let (u0, v0, n) = norm_plane.basis();
    let (pos_raw, neg_raw) = clip_mesh_by_plane(mesh, norm_plane);
    if pos_raw.indices.is_empty() || neg_raw.indices.is_empty() {
        return (None, Some("Cut plane does not intersect the part".to_owned()));
    }
    let pos_w = weld_raw_mesh(&pos_raw.positions, &pos_raw.indices);
    let loops = extract_cut_loops(&pos_w.positions, &pos_w.indices, norm_plane, u0, v0);
    let uv_loops: Vec<Vec<[f32; 2]>> = loops.into_iter().map(|l| l.uv).collect();
    if uv_loops.is_empty() {
        return (
            None,
            Some("No closed cut cross-section found for half-lap stair".to_owned()),
        );
    }

    let (u, v) = choose_castellated_basis(
        u0,
        v0,
        &uv_loops,
        CastellatedAxis::Auto,
        clean.step_angle_deg,
    );
    let (u_min, u_max, v_min, v_max) = loop_bounds_in_basis(&pos_w.positions, norm_plane, u, v);
    let u_mid = 0.5 * (u_min + u_max);
    let half_h = 0.5 * clean.height_mm;
    let flip_phase = clean.lip_side == PinSide::Positive;

    let flank_segments = vec![(
        norm_plane.lift_3d([u_mid, v_min], 0.0, u, v, n),
        norm_plane.lift_3d([u_mid, v_max], 0.0, u, v, n),
    )];
    let v_mid = 0.5 * (v_min + v_max);
    let h0 = if !flip_phase { half_h } else { -half_h };
    let h1 = -h0;
    let wave_points = vec![
        norm_plane.lift_3d([u_min, v_mid], h0, u, v, n),
        norm_plane.lift_3d([u_mid, v_mid], h0, u, v, n),
        norm_plane.lift_3d([u_mid, v_mid], h1, u, v, n),
        norm_plane.lift_3d([u_max, v_mid], h1, u, v, n),
    ];

    let (h_min, h_max) = mesh_extent_along_normal(mesh, norm_plane);
    let note = if -half_h <= h_min + 0.3 || half_h >= h_max - 0.3 {
        Some(format!(
            "Part is shallow near cut plane for {:.1} mm stair height",
            clean.height_mm
        ))
    } else {
        None
    };

    (
        Some(JointPreview::Castellated {
            flank_segments,
            wave_points,
            normal: n,
            height_mm: clean.height_mm,
            tooth_count: 2,
        }),
        note,
    )
}

/// Exact zero-boolean one-sided half-lap stair joint (`_|¯`) splitting the cut face 50/50.
fn split_half_lap(
    mesh: &TriMesh,
    plane: &CutPlane,
    keep: CutKeep,
    clean: &LipGrooveOptions,
    auto_repair: bool,
) -> Result<CutResult> {
    let (u0, v0, n) = plane.basis();
    let (pos_check, neg_check) = clip_mesh_by_plane(mesh, plane);
    if pos_check.indices.is_empty() || neg_check.indices.is_empty() {
        let side_out = finalize_side_mesh(mesh.clone(), auto_repair);
        let has_pos = !pos_check.indices.is_empty();
        return Ok(CutResult {
            positive: (has_pos && matches!(keep, CutKeep::Both | CutKeep::Positive))
                .then(|| side_out.clone()),
            negative: (!has_pos && matches!(keep, CutKeep::Both | CutKeep::Negative))
                .then_some(side_out),
            placed_pins: Vec::new(),
            skipped_pins_reason: Some(
                "Cut plane does not intersect this part (no cross-section for half-lap stair)"
                    .to_owned(),
            ),
            joint_summary: None,
        });
    }

    let pos_w = weld_raw_mesh(&pos_check.positions, &pos_check.indices);
    let uv_loops: Vec<Vec<[f32; 2]>> =
        extract_cut_loops(&pos_w.positions, &pos_w.indices, plane, u0, v0)
            .into_iter()
            .map(|l| l.uv)
            .collect();
    let (u, v) = choose_castellated_basis(
        u0,
        v0,
        &uv_loops,
        CastellatedAxis::Auto,
        clean.step_angle_deg,
    );
    let (u_min, u_max, _, _) = loop_bounds_in_basis(&pos_w.positions, plane, u, v);
    let (h_min, h_max) = mesh_extent_along_normal(mesh, plane);
    let half_h = 0.5 * clean.height_mm;
    let span = u_max - u_min;

    let want_pos = matches!(keep, CutKeep::Both | CutKeep::Positive);
    let want_neg = matches!(keep, CutKeep::Both | CutKeep::Negative);

    if span <= (2.0 * clean.tolerance_mm + 0.8) || -half_h <= h_min + 0.1 || half_h >= h_max - 0.1 {
        let neg_w = weld_raw_mesh(&neg_check.positions, &neg_check.indices);
        let pos_loops = extract_cut_loops(&pos_w.positions, &pos_w.indices, plane, u0, v0);
        let neg_loops = extract_cut_loops(&neg_w.positions, &neg_w.indices, plane, u0, v0);
        let note = if span <= (2.0 * clean.tolerance_mm + 0.8) {
            "Cross-section span is too narrow for half-lap stair + tolerance".to_owned()
        } else {
            format!(
                "Part is too shallow near cut plane for {:.1} mm stair height",
                clean.height_mm
            )
        };
        return Ok(CutResult {
            positive: want_pos
                .then(|| cap_flat_half(&pos_w, &pos_loops, plane, u0, v0, n, true))
                .transpose()?
                .map(|m| finalize_side_mesh(m, auto_repair)),
            negative: want_neg
                .then(|| cap_flat_half(&neg_w, &neg_loops, plane, u0, v0, n, false))
                .transpose()?
                .map(|m| finalize_side_mesh(m, auto_repair)),
            placed_pins: Vec::new(),
            skipped_pins_reason: Some(note),
            joint_summary: None,
        });
    }

    let bounds = [u_min, 0.5 * (u_min + u_max), u_max];
    let half_tol = 0.5 * clean.tolerance_mm;
    let margin_pad = span.max(10.0);
    let flip_phase = clean.lip_side == PinSide::Positive;

    let negative = if want_neg {
        let h_base = -half_h;
        let h_top = (half_h - clean.tolerance_mm).max(h_base + 0.2);
        let intervals = build_tooth_intervals(&bounds, half_tol, flip_phase, margin_pad);
        let m = build_castellated_half(mesh, plane, u, v, n, h_base, h_top, true, &intervals)?;
        Some(finalize_side_mesh(m, auto_repair))
    } else {
        None
    };

    let positive = if want_pos {
        let flipped_plane = CutPlane {
            origin: [
                plane.origin[0] + n[0] * half_h,
                plane.origin[1] + n[1] * half_h,
                plane.origin[2] + n[2] * half_h,
            ],
            normal: [-n[0], -n[1], -n[2]],
        };
        let fn_dir = flipped_plane.normal;
        let v_f = [-v[0], -v[1], -v[2]];
        let intervals = build_tooth_intervals(&bounds, half_tol, !flip_phase, margin_pad);
        let m = build_castellated_half(
            mesh,
            &flipped_plane,
            u,
            v_f,
            fn_dir,
            0.0,
            clean.height_mm,
            true,
            &intervals,
        )?;
        Some(finalize_side_mesh(m, auto_repair))
    } else {
        None
    };

    Ok(CutResult {
        positive,
        negative,
        placed_pins: Vec::new(),
        skipped_pins_reason: None,
        joint_summary: Some("half-lap stair".to_owned()),
    })
}

/// Build one half of a castellated cut in a canonical frame where:
/// - `body` lies on `h <= h_base`
/// - teeth protrude from `h = h_base` to `h = h_top` along `+n`
/// - each kept tooth spans `u in [lo, hi]` from `intervals`.
#[allow(clippy::too_many_arguments)]
fn build_castellated_half(
    mesh: &TriMesh,
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
    n: [f32; 3],
    h_base: f32,
    h_top: f32,
    _keep_body_below: bool,
    intervals: &[(f32, f32)],
) -> Result<TriMesh> {
    let base_plane = CutPlane {
        origin: [
            plane.origin[0] + n[0] * h_base,
            plane.origin[1] + n[1] * h_base,
            plane.origin[2] + n[2] * h_base,
        ],
        normal: n,
    };
    let top_plane = CutPlane {
        origin: [
            plane.origin[0] + n[0] * h_top,
            plane.origin[1] + n[1] * h_top,
            plane.origin[2] + n[2] * h_top,
        ],
        normal: n,
    };

    let (above_raw, body_raw) = clip_mesh_by_plane(mesh, &base_plane);
    let above_mesh = TriMesh::from_indexed(above_raw.positions, above_raw.indices)
        .unwrap_or_else(|_| mesh.clone());
    let (_beyond_raw, slab_raw) = clip_mesh_by_plane(&above_mesh, &top_plane);

    // Collect deduplicated internal vertical flank positions in ascending `u` order.
    let mut flank_us: Vec<f32> = Vec::with_capacity(intervals.len() * 2);
    for &(lo, hi) in intervals {
        flank_us.push(lo);
        flank_us.push(hi);
    }
    flank_us.sort_by(f32::total_cmp);
    flank_us.dedup_by(|a, b| (*a - *b).abs() < 1e-4);

    let flank_planes: Vec<CutPlane> = flank_us
        .iter()
        .map(|&bu| CutPlane {
            origin: [
                plane.origin[0] + u[0] * bu,
                plane.origin[1] + u[1] * bu,
                plane.origin[2] + u[2] * bu,
            ],
            normal: u,
        })
        .collect();

    // Subdivide `body`'s boundary edges on `base_plane` at the exact same vertical flank planes
    // so every tooth base shares bit-for-bit identical vertices with `body`.
    let mut body = weld_raw_mesh(&body_raw.positions, &body_raw.indices);
    for fp in &flank_planes {
        body = subdivide_raw_mesh_on_base_plane(&body, &base_plane, fp);
    }

    // Cap `slab` on both `base_plane` (`-n`) and `top_plane` (`+n`) BEFORE clipping along
    // `flank_planes`, so every resulting vertical strip is already closed on top & bottom
    // and only open along its left/right vertical flank planes!
    let mut slab_closed = weld_raw_mesh(&slab_raw.positions, &slab_raw.indices);
    let top_loops = extract_cut_loops(&slab_closed.positions, &slab_closed.indices, &top_plane, u, v);
    if !top_loops.is_empty() {
        let mut exact_xyz: HashMap<(u32, u32), [f32; 3]> = HashMap::new();
        let uvs: Vec<Vec<[f32; 2]>> = top_loops
            .iter()
            .map(|cl| {
                for (&uv, &xyz) in cl.uv.iter().zip(&cl.xyz) {
                    exact_xyz.insert((uv[0].to_bits(), uv[1].to_bits()), xyz);
                }
                cl.uv.clone()
            })
            .collect();
        if let Some(poly) = triangulate_loops(&uvs) {
            // Top of tooth faces `+n` (CCW in `(u, v)` -> face_neg_n = false).
            append_cap_poly(&mut slab_closed, &poly, &exact_xyz, &top_plane, u, v, n, 0.0, false);
        }
    }
    let base_loops = extract_cut_loops(&slab_closed.positions, &slab_closed.indices, &base_plane, u, v);
    if !base_loops.is_empty() {
        let mut exact_xyz: HashMap<(u32, u32), [f32; 3]> = HashMap::new();
        let uvs: Vec<Vec<[f32; 2]>> = base_loops
            .iter()
            .map(|cl| {
                for (&uv, &xyz) in cl.uv.iter().zip(&cl.xyz) {
                    exact_xyz.insert((uv[0].to_bits(), uv[1].to_bits()), xyz);
                }
                cl.uv.clone()
            })
            .collect();
        if let Some(poly) = triangulate_loops(&uvs) {
            // Bottom of slab faces `-n` (`face_neg_n = true`).
            append_cap_poly(&mut slab_closed, &poly, &exact_xyz, &base_plane, u, v, n, 0.0, true);
        }
    }
    let mut current = weld_raw_mesh(&slab_closed.positions, &slab_closed.indices);
    let mut combined = body;

    let total_flanks = flank_planes.len();
    // Each `current` chunk before plane `k` spans `(-inf, flank_us[0])` for `k==0`,
    // `[flank_us[k-1], flank_us[k])` for `0 < k < total_flanks`, and `[flank_us[last], +inf)` after.
    let mut strips: Vec<(Option<f32>, Option<f32>, RawMesh)> = Vec::with_capacity(total_flanks + 1);
    for (k, fp) in flank_planes.iter().enumerate() {
        if current.indices.is_empty() {
            break;
        }
        let Ok(cur_tri) = TriMesh::from_indexed(current.positions.clone(), current.indices.clone())
        else {
            break;
        };
        let (right, left) = clip_mesh_by_plane(&cur_tri, fp);
        let lo_u = (k > 0).then(|| flank_us[k - 1]);
        let hi_u = Some(flank_us[k]);
        if !left.indices.is_empty() {
            strips.push((lo_u, hi_u, weld_raw_mesh(&left.positions, &left.indices)));
        }
        current = weld_raw_mesh(&right.positions, &right.indices);
    }
    if !current.indices.is_empty() {
        let lo_u = flank_us.last().copied();
        strips.push((lo_u, None, current));
    }

    // Keep strips whose midpoint lies inside any tooth interval.
    let n_vec = Vec3::from_array(n);
    for (lo_opt, hi_opt, strip) in strips {
        let mid_u = match (lo_opt, hi_opt) {
            (Some(a), Some(b)) => 0.5 * (a + b),
            (Some(a), None) => a + 1.0,
            (None, Some(b)) => b - 1.0,
            (None, None) => continue,
        };
        let keep_strip = intervals
            .iter()
            .any(|&(ia, ib)| mid_u > ia + 1e-4 && mid_u < ib - 1e-4);
        if !keep_strip || strip.indices.is_empty() {
            continue;
        }

        // Because `slab_closed` was capped on top and bottom before vertical clipping,
        // the strip's left & right vertical flank loops are now 100% closed!
        let mut s = strip;
        let s_closed_ref = RawMesh {
            positions: s.positions.clone(),
            indices: s.indices.clone(),
        };
        if let Some(lo_u) = lo_opt {
            let lp = CutPlane {
                origin: [
                    plane.origin[0] + u[0] * lo_u,
                    plane.origin[1] + u[1] * lo_u,
                    plane.origin[2] + u[2] * lo_u,
                ],
                normal: u,
            };
            append_strip_flank(&s_closed_ref, &mut s, &lp, v, n, u, true);
        }
        if let Some(hi_u) = hi_opt {
            let rp = CutPlane {
                origin: [
                    plane.origin[0] + u[0] * hi_u,
                    plane.origin[1] + u[1] * hi_u,
                    plane.origin[2] + u[2] * hi_u,
                ],
                normal: u,
            };
            append_strip_flank(&s_closed_ref, &mut s, &rp, v, n, u, false);
        }

        // Drop the internal tooth-base cap triangles lying on `base_plane` with normal `-n`.
        // Flank caps retain their exact bottom chords along `base_plane`.
        s.indices.retain(|&[a, b, c]| {
            let pa = s.positions[a as usize];
            let pb = s.positions[b as usize];
            let pc = s.positions[c as usize];
            let on_base = base_plane.signed_distance_f64(pa).abs() <= CAP_EDGE_PLANE_EPS
                && base_plane.signed_distance_f64(pb).abs() <= CAP_EDGE_PLANE_EPS
                && base_plane.signed_distance_f64(pc).abs() <= CAP_EDGE_PLANE_EPS;
            if !on_base {
                return true;
            }
            let va = Vec3::from_array(pa);
            let tri_n = (Vec3::from_array(pb) - va)
                .cross(Vec3::from_array(pc) - va)
                .normalize_or_zero();
            tri_n.dot(n_vec) >= -0.5
        });

        append_raw_mesh(&mut combined, &s);
    }

    // Weld body + capped teeth: shared tooth-base edges cancel automatically, leaving ONLY
    // the exact valley loops open on `base_plane`!
    let mut merged = weld_raw_mesh(&combined.positions, &combined.indices);
    let valley_loops = extract_cut_loops(&merged.positions, &merged.indices, &base_plane, u, v);
    if !valley_loops.is_empty() {
        let mut exact_xyz: HashMap<(u32, u32), [f32; 3]> = HashMap::new();
        let uvs: Vec<Vec<[f32; 2]>> = valley_loops
            .iter()
            .map(|cl| {
                for (&uv, &xyz) in cl.uv.iter().zip(&cl.xyz) {
                    exact_xyz.insert((uv[0].to_bits(), uv[1].to_bits()), xyz);
                }
                cl.uv.clone()
            })
            .collect();
        if let Some(poly) = triangulate_loops(&uvs) {
            // Valley cap faces `+n` (`face_neg_n = false`).
            append_cap_poly(&mut merged, &poly, &exact_xyz, &base_plane, u, v, n, 0.0, false);
        }
    }

    let mut final_w = weld_raw_mesh(&merged.positions, &merged.indices);
    close_three_edge_sliver_holes(&mut final_w);
    flip_collinear_slivers(&mut final_w);
    TriMesh::from_indexed(final_w.positions, final_w.indices)
}

/// Close any 3-edge open cycle left when ear-clipping skipped a final collinear triangle,
/// allowing [`flip_collinear_slivers`] to immediately flip it into two non-degenerate triangles.
fn close_three_edge_sliver_holes(mesh: &mut RawMesh) {
    let mut directed: HashMap<(u32, u32), usize> = HashMap::with_capacity(mesh.indices.len() * 3);
    for &[a, b, c] in &mesh.indices {
        for (e0, e1) in [(a, b), (b, c), (c, a)] {
            *directed.entry((e0, e1)).or_insert(0) += 1;
        }
    }
    let mut open_rev: HashMap<u32, u32> = HashMap::new();
    for (&(a, b), &cnt) in &directed {
        let rev = directed.get(&(b, a)).copied().unwrap_or(0);
        if cnt > rev {
            open_rev.entry(b).or_insert(a);
        }
    }
    if open_rev.len() < 3 {
        return;
    }
    let mut visited = std::collections::HashSet::new();
    for &start in open_rev.keys() {
        if visited.contains(&start) {
            continue;
        }
        let Some(&b) = open_rev.get(&start) else { continue };
        let Some(&c) = open_rev.get(&b) else { continue };
        let Some(&back) = open_rev.get(&c) else { continue };
        if back == start && start != b && b != c && c != start {
            mesh.indices.push([start, b, c]);
            visited.insert(start);
            visited.insert(b);
            visited.insert(c);
        }
    }
}

/// Eliminate zero-area collinear triangles `(a, b, c)` (longest edge `a-c`) by flipping
/// the shared edge `(a, c)` against its opposite neighbor `(c, a, d)` into `(a, b, d)`
/// and `(b, c, d)`. Preserves exact topology, volume, and watertightness with zero holes.
fn flip_collinear_slivers(mesh: &mut RawMesh) {
    const DEGEN_AREA_SQ: f64 = 1e-10;
    let n_tris = mesh.indices.len();
    for pass in 0..4 {
        let _ = pass;
        let mut flipped_any = false;
        // Build directed edge -> triangle map.
        let mut edge_to_tri: HashMap<(u32, u32), usize> = HashMap::with_capacity(n_tris * 3);
        for (ti, &[a, b, c]) in mesh.indices.iter().enumerate() {
            edge_to_tri.insert((a, b), ti);
            edge_to_tri.insert((b, c), ti);
            edge_to_tri.insert((c, a), ti);
        }
        let mut modified = vec![false; n_tris];
        for ti in 0..n_tris {
            if modified[ti] {
                continue;
            }
            let tri = mesh.indices[ti];
            let p = [
                mesh.positions[tri[0] as usize],
                mesh.positions[tri[1] as usize],
                mesh.positions[tri[2] as usize],
            ];
            let e1 = [
                f64::from(p[1][0] - p[0][0]),
                f64::from(p[1][1] - p[0][1]),
                f64::from(p[1][2] - p[0][2]),
            ];
            let e2 = [
                f64::from(p[2][0] - p[0][0]),
                f64::from(p[2][1] - p[0][1]),
                f64::from(p[2][2] - p[0][2]),
            ];
            let cx = e1[1] * e2[2] - e1[2] * e2[1];
            let cy = e1[2] * e2[0] - e1[0] * e2[2];
            let cz = e1[0] * e2[1] - e1[1] * e2[0];
            if cx * cx + cy * cy + cz * cz > DEGEN_AREA_SQ * 4.0 {
                continue;
            }
            // Pick the longest edge `(c, a)` opposite middle vertex `b`.
            let d2 = |i: usize, j: usize| {
                let dx = f64::from(p[i][0] - p[j][0]);
                let dy = f64::from(p[i][1] - p[j][1]);
                let dz = f64::from(p[i][2] - p[j][2]);
                dx * dx + dy * dy + dz * dz
            };
            let l01 = d2(0, 1);
            let l12 = d2(1, 2);
            let l20 = d2(2, 0);
            let (a, b, c) = if l20 >= l01 && l20 >= l12 {
                (tri[0], tri[1], tri[2])
            } else if l01 >= l12 {
                (tri[1], tri[2], tri[0])
            } else {
                (tri[2], tri[0], tri[1])
            };
            let Some(&ni) = edge_to_tri.get(&(a, c)) else {
                continue;
            };
            if ni == ti || modified[ni] {
                continue;
            }
            let ntri = mesh.indices[ni];
            let Some(&d) = ntri.iter().find(|&&v| v != a && v != c) else {
                continue;
            };
            if d == b {
                continue;
            }
            // Verify both replacement triangles have strictly larger non-degenerate area.
            let area4 = |i0: u32, i1: u32, i2: u32| {
                let q0 = mesh.positions[i0 as usize];
                let q1 = mesh.positions[i1 as usize];
                let q2 = mesh.positions[i2 as usize];
                let u = [
                    f64::from(q1[0] - q0[0]),
                    f64::from(q1[1] - q0[1]),
                    f64::from(q1[2] - q0[2]),
                ];
                let v = [
                    f64::from(q2[0] - q0[0]),
                    f64::from(q2[1] - q0[1]),
                    f64::from(q2[2] - q0[2]),
                ];
                let x = u[1] * v[2] - u[2] * v[1];
                let y = u[2] * v[0] - u[0] * v[2];
                let z = u[0] * v[1] - u[1] * v[0];
                x * x + y * y + z * z
            };
            if area4(a, b, d) > DEGEN_AREA_SQ * 4.0 && area4(b, c, d) > DEGEN_AREA_SQ * 4.0 {
                // Keep exact winding: original `ti` had `(a -> b -> c -> a)` and `ni` had `(c -> a -> d -> c)`.
                mesh.indices[ti] = [a, b, d];
                mesh.indices[ni] = [b, c, d];
                modified[ti] = true;
                modified[ni] = true;
                flipped_any = true;
            }
        }
        if !flipped_any {
            break;
        }
    }
}

fn append_strip_flank(
    src_closed: &RawMesh,
    dst: &mut RawMesh,
    flank_plane: &CutPlane,
    fu: [f32; 3],
    fv: [f32; 3],
    fn_dir: [f32; 3],
    face_neg_normal: bool,
) {
    let loops = extract_cut_loops(&src_closed.positions, &src_closed.indices, flank_plane, fu, fv);
    if loops.is_empty() {
        return;
    }
    let mut exact_xyz: HashMap<(u32, u32), [f32; 3]> = HashMap::new();
    let uvs: Vec<Vec<[f32; 2]>> = loops
        .iter()
        .map(|cl| {
            for (&uv, &xyz) in cl.uv.iter().zip(&cl.xyz) {
                exact_xyz.insert((uv[0].to_bits(), uv[1].to_bits()), xyz);
            }
            cl.uv.clone()
        })
        .collect();
    if let Some(poly) = triangulate_loops(&uvs) {
        // Note: `(fu, fv, fn_dir) = (v, n, u)` is right-handed because `(u, v, n)` is right-handed!
        append_cap_poly(dst, &poly, &exact_xyz, flank_plane, fu, fv, fn_dir, 0.0, face_neg_normal);
    }
}

fn append_raw_mesh(dst: &mut RawMesh, src: &RawMesh) {
    let base = dst.positions.len() as u32;
    dst.positions.extend_from_slice(&src.positions);
    for &[a, b, c] in &src.indices {
        dst.indices.push([base + a, base + b, base + c]);
    }
}

/// Subdivide only triangles of `raw` whose vertices touch `base_plane` where an edge on
/// `base_plane` crosses `split_plane`, producing bit-for-bit identical split points as
/// `clip_mesh_by_plane` with zero T-junctions anywhere in the mesh.
fn subdivide_raw_mesh_on_base_plane(
    raw: &RawMesh,
    base_plane: &CutPlane,
    split_plane: &CutPlane,
) -> RawMesh {
    let mut out = RawMesh::default();
    for &[i0, i1, i2] in &raw.indices {
        let p = [
            raw.positions[i0 as usize],
            raw.positions[i1 as usize],
            raw.positions[i2 as usize],
        ];
        let on = [
            base_plane.signed_distance_f64(p[0]).abs() <= CAP_EDGE_PLANE_EPS,
            base_plane.signed_distance_f64(p[1]).abs() <= CAP_EDGE_PLANE_EPS,
            base_plane.signed_distance_f64(p[2]).abs() <= CAP_EDGE_PLANE_EPS,
        ];
        let on_count = on.iter().filter(|&&b| b).count();
        if on_count < 2 {
            out.push_tri(p[0], p[1], p[2]);
            continue;
        }
        let du = [
            split_plane.signed_distance_f64(p[0]),
            split_plane.signed_distance_f64(p[1]),
            split_plane.signed_distance_f64(p[2]),
        ];
        let su = [
            if du[0] > PLANE_EPS {
                1_i8
            } else if du[0] < -PLANE_EPS {
                -1
            } else {
                0
            },
            if du[1] > PLANE_EPS {
                1_i8
            } else if du[1] < -PLANE_EPS {
                -1
            } else {
                0
            },
            if du[2] > PLANE_EPS {
                1_i8
            } else if du[2] < -PLANE_EPS {
                -1
            } else {
                0
            },
        ];

        if on_count == 2 {
            // Exactly one edge lies on `base_plane`; split it if it straddles `split_plane`.
            let Some(off_i) = on.iter().position(|&b| !b) else {
                out.push_tri(p[0], p[1], p[2]);
                continue;
            };
            let a = (off_i + 1) % 3;
            let b = (off_i + 2) % 3;
            if su[a] * su[b] < 0 {
                let mid = lerp_plane_cross(p[a], du[a], p[b], du[b]);
                out.push_tri(p[off_i], p[a], mid);
                out.push_tri(p[off_i], mid, p[b]);
            } else {
                out.push_tri(p[0], p[1], p[2]);
            }
        } else {
            // Coplanar triangle on `base_plane`: clip directly keeping both halves.
            let has_p = su.contains(&1);
            let has_n = su.contains(&-1);
            if has_p && has_n {
                let mut neg_tmp = RawMesh::default();
                super::clip_straddling_tri(p, du, su, &mut out, &mut neg_tmp);
                append_raw_mesh(&mut out, &neg_tmp);
            } else {
                out.push_tri(p[0], p[1], p[2]);
            }
        }
    }
    weld_raw_mesh(&out.positions, &out.indices)
}

fn choose_castellated_basis(
    u0: [f32; 3],
    v0: [f32; 3],
    uv_loops: &[Vec<[f32; 2]>],
    axis: CastellatedAxis,
    angle_deg: f32,
) -> ([f32; 3], [f32; 3]) {
    let base_angle = match axis {
        CastellatedAxis::AlongU => 0.0_f32,
        CastellatedAxis::AlongV => std::f32::consts::FRAC_PI_2,
        CastellatedAxis::Auto => {
            let mut min_uv = [f32::INFINITY; 2];
            let mut max_uv = [f32::NEG_INFINITY; 2];
            for ring in uv_loops {
                for &pt in ring {
                    min_uv[0] = min_uv[0].min(pt[0]);
                    min_uv[1] = min_uv[1].min(pt[1]);
                    max_uv[0] = max_uv[0].max(pt[0]);
                    max_uv[1] = max_uv[1].max(pt[1]);
                }
            }
            if (max_uv[1] - min_uv[1]) > (max_uv[0] - min_uv[0]) {
                std::f32::consts::FRAC_PI_2
            } else {
                0.0
            }
        }
    };
    let ang = base_angle + angle_deg.to_radians();
    let (s, c) = ang.sin_cos();
    let u = Vec3::from_array(u0) * c + Vec3::from_array(v0) * s;
    let v = -Vec3::from_array(u0) * s + Vec3::from_array(v0) * c;
    (u.normalize_or(Vec3::X).to_array(), v.normalize_or(Vec3::Y).to_array())
}

fn loop_bounds_in_basis(
    positions: &[[f32; 3]],
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
) -> (f32, f32, f32, f32) {
    let mut u_min = f32::INFINITY;
    let mut u_max = f32::NEG_INFINITY;
    let mut v_min = f32::INFINITY;
    let mut v_max = f32::NEG_INFINITY;
    for &p in positions {
        if plane.signed_distance_f64(p).abs() <= CAP_EDGE_PLANE_EPS * 2.0 {
            let uv = plane.project_2d(p, u, v);
            u_min = u_min.min(uv[0]);
            u_max = u_max.max(uv[0]);
            v_min = v_min.min(uv[1]);
            v_max = v_max.max(uv[1]);
        }
    }
    if !u_min.is_finite() {
        (0.0, 0.0, 0.0, 0.0)
    } else {
        (u_min, u_max, v_min, v_max)
    }
}

fn mesh_extent_along_normal(mesh: &TriMesh, plane: &CutPlane) -> (f32, f32) {
    let mut lo = f32::INFINITY;
    let mut hi = f32::NEG_INFINITY;
    for &p in &mesh.positions {
        let d = plane.signed_distance_f64(p) as f32;
        lo = lo.min(d);
        hi = hi.max(d);
    }
    (lo, hi)
}

/// Compute evenly distributed tooth boundaries centered across `[u_min, u_max]`.
fn compute_tooth_boundaries(u_min: f32, u_max: f32, tooth_width_mm: f32) -> Vec<f32> {
    let span = (u_max - u_min).max(0.0);
    if span <= 1e-3 || tooth_width_mm <= 1e-3 {
        return Vec::new();
    }
    let count = ((span / tooth_width_mm).round() as usize).max(1);
    let pitch = span / count as f32;
    (0..=count).map(|i| u_min + pitch * i as f32).collect()
}

/// Build shrunk tooth intervals `[lo, hi]` for one side of the castellated cut.
/// Outer ends extend past the mesh by `pad` so outer silhouette edges are never trimmed.
fn build_tooth_intervals(
    bounds: &[f32],
    half_tol: f32,
    flip_phase: bool,
    pad: f32,
) -> Vec<(f32, f32)> {
    let count = bounds.len().saturating_sub(1);
    let mut out = Vec::new();
    for i in 0..count {
        let is_tooth = (i % 2 == 0) != flip_phase;
        if !is_tooth {
            continue;
        }
        let lo = if i == 0 {
            bounds[i] - pad
        } else {
            bounds[i] + half_tol
        };
        let hi = if i + 1 == count {
            bounds[i + 1] + pad
        } else {
            bounds[i + 1] - half_tol
        };
        if hi > lo + 1e-3 {
            out.push((lo, hi));
        }
    }
    out
}

// ---------------------------------------------------------------------------
// 2D cross-section component classification, SDF & marching squares
// ---------------------------------------------------------------------------

struct CsComponent {
    outer: Vec<[f32; 2]>,
    holes: Vec<Vec<[f32; 2]>>,
}

fn classify_components(raw_loops: &[Vec<[f32; 2]>]) -> Vec<CsComponent> {
    let loops: Vec<&Vec<[f32; 2]>> = raw_loops
        .iter()
        .filter(|l| l.len() >= 3 && signed_area_2d(l).abs() > 1e-6)
        .collect();
    let n = loops.len();
    if n == 0 {
        return Vec::new();
    }
    let areas: Vec<f32> = loops.iter().map(|l| signed_area_2d(l).abs()).collect();
    let mut depths = vec![0usize; n];
    let mut parent = vec![None::<usize>; n];

    for i in 0..n {
        let probe = loops[i][0];
        let mut best_area = f32::INFINITY;
        for j in 0..n {
            if i == j || areas[j] <= areas[i] {
                continue;
            }
            if point_in_ring(probe, loops[j]) {
                depths[i] += 1;
                if areas[j] < best_area {
                    best_area = areas[j];
                    parent[i] = Some(j);
                }
            }
        }
    }

    let mut comps = Vec::new();
    for i in 0..n {
        if !depths[i].is_multiple_of(2) {
            continue;
        }
        let mut outer = loops[i].clone();
        if signed_area_2d(&outer) < 0.0 {
            outer.reverse();
        }
        let mut holes = Vec::new();
        for j in 0..n {
            if parent[j] == Some(i) && depths[j] % 2 == 1 {
                let mut hole = loops[j].clone();
                if signed_area_2d(&hole) > 0.0 {
                    hole.reverse();
                }
                holes.push(hole);
            }
        }
        comps.push(CsComponent { outer, holes });
    }
    comps
}

fn orient_loops_by_depth(raw_loops: &[Vec<[f32; 2]>]) -> Vec<Vec<[f32; 2]>> {
    let n = raw_loops.len();
    let areas: Vec<f32> = raw_loops.iter().map(|l| signed_area_2d(l).abs()).collect();
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        if raw_loops[i].len() < 3 {
            continue;
        }
        let probe = raw_loops[i][0];
        let mut depth = 0usize;
        for j in 0..n {
            if i != j && areas[j] > areas[i] && point_in_ring(probe, &raw_loops[j]) {
                depth += 1;
            }
        }
        let mut ring = raw_loops[i].clone();
        let a = signed_area_2d(&ring);
        if (depth.is_multiple_of(2) && a < 0.0) || (!depth.is_multiple_of(2) && a > 0.0) {
            ring.reverse();
        }
        out.push(ring);
    }
    out
}

fn comps_have_holes(comps: &[CsComponent]) -> bool {
    comps.iter().any(|c| !c.holes.is_empty())
}

fn step_loops_strictly_inside_components(step_loops: &[Vec<[f32; 2]>], comps: &[CsComponent]) -> bool {
    if step_loops.is_empty() {
        return false;
    }
    let all_loops: Vec<Vec<[f32; 2]>> = comps
        .iter()
        .flat_map(|c| {
            std::iter::once(c.outer.clone()).chain(c.holes.iter().cloned())
        })
        .collect();
    for ring in step_loops {
        for i in 0..ring.len() {
            let a = ring[i];
            let b = ring[(i + 1) % ring.len()];
            let mid = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
            for pt in [a, mid] {
                if !point_in_cross_section(pt, &all_loops) {
                    return false;
                }
                if min_dist_to_loops(pt, &all_loops) < STEP_CONFORMAL_MIN_GAP_MM {
                    return false;
                }
            }
        }
    }
    true
}

fn inner_holes_are_vertical(
    socket_mesh: &RawMesh,
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
    dir: [f32; 3],
    comps: &[CsComponent],
) -> bool {
    let dir_v = Vec3::from_array(dir);
    let mut hole_pts: Vec<[f32; 2]> = Vec::new();
    for c in comps {
        for h in &c.holes {
            hole_pts.extend_from_slice(h);
        }
    }
    if hole_pts.is_empty() {
        return true;
    }
    // Check triangles in the socket half that touch any hole loop vertex within a small band.
    let (_, _, n) = plane.basis();
    for &[i0, i1, i2] in &socket_mesh.indices {
        let p0 = socket_mesh.positions[i0 as usize];
        let p1 = socket_mesh.positions[i1 as usize];
        let p2 = socket_mesh.positions[i2 as usize];
        let d0 = plane.signed_distance_f64(p0).abs();
        let d1 = plane.signed_distance_f64(p1).abs();
        let d2 = plane.signed_distance_f64(p2).abs();
        if d0 > 1.0 && d1 > 1.0 && d2 > 1.0 {
            continue;
        }
        let uv0 = plane.project_2d(p0, u, v);
        let near_hole = comps.iter().any(|c| {
            c.holes
                .iter()
                .any(|h| min_dist_to_ring(uv0, h) < 0.15)
        });
        if !near_hole {
            continue;
        }
        let v0 = Vec3::from_array(p0);
        let tri_n = (Vec3::from_array(p1) - v0)
            .cross(Vec3::from_array(p2) - v0)
            .normalize_or_zero();
        if tri_n.length_squared() > 0.5 && tri_n.dot(dir_v).abs() > VERTICAL_HOLE_NORMAL_TOL {
            return false;
        }
    }
    let _ = n;
    true
}

fn filter_depth_sample_loops(
    loops: &[Vec<[f32; 2]>],
    comps: &[CsComponent],
) -> Vec<Vec<[f32; 2]>> {
    loops
        .iter()
        .map(|ring| {
            ring.iter()
                .copied()
                .filter(|&p| {
                    comps.iter().any(|c| {
                        point_in_ring(p, &c.outer) && min_dist_outside_holes(p, &c.holes) > 0.15
                    })
                })
                .collect::<Vec<_>>()
        })
        .filter(|r| !r.is_empty())
        .collect()
}

fn check_loops_depth_ok(
    loops: &[Vec<[f32; 2]>],
    socket_mesh: &RawMesh,
    plane: &CutPlane,
    u: [f32; 3],
    v: [f32; 3],
    dir: [f32; 3],
    req_depth: f32,
) -> bool {
    let Ok(socket_tri) = TriMesh::from_indexed(socket_mesh.positions.clone(), socket_mesh.indices.clone())
    else {
        return false;
    };
    let bvh = MeshBvh::build(&socket_tri);
    for ring in loops {
        let step = (ring.len() / 24).max(1);
        for (i, &uv) in ring.iter().enumerate() {
            if i % step != 0 {
                continue;
            }
            let p_plane = plane.lift_3d(uv, 0.0, u, v, dir);
            let origin = [
                p_plane[0] + dir[0] * 1e-3,
                p_plane[1] + dir[1] * 1e-3,
                p_plane[2] + dir[2] * 1e-3,
            ];
            let Some((hit, _)) = bvh.raycast(&socket_tri, origin, dir, 1e-4, f32::MAX, None) else {
                return false;
            };
            if hit < req_depth {
                return false;
            }
        }
    }
    true
}

/// Extract outer-only inward offset contours `d_outer(p) >= offset` for each component.
fn extract_step_outer_offsets(comps: &[CsComponent], offset_mm: f32) -> Vec<Vec<[f32; 2]>> {
    let mut out = Vec::new();
    for c in comps {
        let Some((mn, _mx, cell, nx, ny)) = build_grid_for_loops(std::slice::from_ref(&c.outer)) else {
            continue;
        };
        let mut field = vec![-1.0_f32; nx * ny];
        for iy in 0..ny {
            let py = mn[1] + iy as f32 * cell;
            for ix in 0..nx {
                let px = mn[0] + ix as f32 * cell;
                let p = [px, py];
                let d = signed_dist_to_ring(p, &c.outer);
                field[iy * nx + ix] = d - offset_mm;
            }
        }
        out.extend(marching_squares_contours(&field, nx, ny, mn, cell));
    }
    out
}

/// Extract the full 2D Step/Rabbet lip region `{ p ∈ CS : d_outer(p) >= offset }`.
fn extract_step_preview_loops(comps: &[CsComponent], offset_mm: f32) -> Vec<Vec<[f32; 2]>> {
    let mut out = Vec::new();
    for c in comps {
        let Some((mn, _mx, cell, nx, ny)) = build_grid_for_loops(std::slice::from_ref(&c.outer)) else {
            continue;
        };
        let mut field = vec![-1.0_f32; nx * ny];
        for iy in 0..ny {
            let py = mn[1] + iy as f32 * cell;
            for ix in 0..nx {
                let px = mn[0] + ix as f32 * cell;
                let p = [px, py];
                let d_out = signed_dist_to_ring(p, &c.outer) - offset_mm;
                let d_h = min_dist_outside_holes(p, &c.holes);
                field[iy * nx + ix] = d_out.min(d_h);
            }
        }
        out.extend(marching_squares_contours(&field, nx, ny, mn, cell));
    }
    out
}

/// Extract outer-only variable half-thickness Step/Rabbet contours (for conformal stitching
/// and raycast depth checks without inner hole loops).
fn extract_step_variable_outer_offsets(
    comps: &[CsComponent],
    tol_mm: f32,
    min_wall_mm: f32,
) -> Vec<Vec<[f32; 2]>> {
    let mut out = Vec::new();
    for c in comps {
        let Some((mn, _mx, cell, nx, ny)) = build_grid_for_loops(std::slice::from_ref(&c.outer)) else {
            continue;
        };
        let mut field = vec![-1.0_f32; nx * ny];
        if c.holes.is_empty() {
            let mut d_out_grid = vec![-1.0_f32; nx * ny];
            let mut d_max = 0.0_f32;
            for iy in 0..ny {
                let py = mn[1] + iy as f32 * cell;
                for ix in 0..nx {
                    let px = mn[0] + ix as f32 * cell;
                    let d = signed_dist_to_ring([px, py], &c.outer);
                    d_out_grid[iy * nx + ix] = d;
                    if d > d_max {
                        d_max = d;
                    }
                }
            }
            if d_max <= 0.2 || (min_wall_mm > 0.0 && 2.0 * d_max < min_wall_mm) {
                continue;
            }
            let offset = 0.5 * d_max + tol_mm;
            for i in 0..field.len() {
                field[i] = d_out_grid[i] - offset;
            }
        } else {
            let twice_tol = 2.0 * tol_mm;
            for iy in 0..ny {
                let py = mn[1] + iy as f32 * cell;
                for ix in 0..nx {
                    let px = mn[0] + ix as f32 * cell;
                    let p = [px, py];
                    let d_out = signed_dist_to_ring(p, &c.outer);
                    let d_h = min_dist_outside_holes(p, &c.holes);
                    let mut f = d_out - d_h - twice_tol;
                    if min_wall_mm > 0.0 {
                        f = f.min((d_out + d_h) - min_wall_mm);
                    }
                    field[iy * nx + ix] = f;
                }
            }
        }
        out.extend(marching_squares_contours(&field, nx, ny, mn, cell));
    }
    out
}

/// Extract a variable half-thickness Step/Rabbet lip region per component:
/// - **Hollow walls** (`!c.holes.is_empty()`): splits local wall thickness `T = d_out + d_h`
///   50/50 (`d_out >= d_h + 2 * tol_mm` so mating vertical walls have exact radial gap `tol_mm`).
///   Regions with `T < min_wall_mm` are omitted (left flat).
///   When `overshoot_holes` is true, pushes the inner loop slightly into the empty hole to avoid
///   coplanar grazing in boolean fallback mode.
/// - **Solid sections**: leaves a `0.5 * d_max` rim (50% of the component's inscribed thickness).
fn extract_step_variable_loops(
    comps: &[CsComponent],
    tol_mm: f32,
    min_wall_mm: f32,
    overshoot_holes: bool,
) -> Vec<Vec<[f32; 2]>> {
    let hole_pad = if overshoot_holes { 0.25 } else { 0.0 };
    let mut out = Vec::new();
    for c in comps {
        let Some((mn, _mx, cell, nx, ny)) = build_grid_for_loops(std::slice::from_ref(&c.outer)) else {
            continue;
        };
        let mut field = vec![-1.0_f32; nx * ny];
        if c.holes.is_empty() {
            let mut d_out_grid = vec![-1.0_f32; nx * ny];
            let mut d_max = 0.0_f32;
            for iy in 0..ny {
                let py = mn[1] + iy as f32 * cell;
                for ix in 0..nx {
                    let px = mn[0] + ix as f32 * cell;
                    let d = signed_dist_to_ring([px, py], &c.outer);
                    d_out_grid[iy * nx + ix] = d;
                    if d > d_max {
                        d_max = d;
                    }
                }
            }
            if d_max <= 0.2 || (min_wall_mm > 0.0 && 2.0 * d_max < min_wall_mm) {
                continue;
            }
            let offset = 0.5 * d_max + tol_mm;
            for i in 0..field.len() {
                field[i] = d_out_grid[i] - offset;
            }
        } else {
            let twice_tol = 2.0 * tol_mm;
            for iy in 0..ny {
                let py = mn[1] + iy as f32 * cell;
                for ix in 0..nx {
                    let px = mn[0] + ix as f32 * cell;
                    let p = [px, py];
                    let d_out = signed_dist_to_ring(p, &c.outer);
                    let d_h = min_dist_outside_holes(p, &c.holes);
                    let mut f = (d_out - d_h - twice_tol).min(d_h + hole_pad);
                    if min_wall_mm > 0.0 {
                        f = f.min((d_out + d_h) - min_wall_mm);
                    }
                    field[iy * nx + ix] = f;
                }
            }
        }
        out.extend(marching_squares_contours(&field, nx, ny, mn, cell));
    }
    out
}

/// Extract a variable half-thickness centered Tongue & Groove band per component:
/// - **Hollow walls** (`!c.holes.is_empty()`): 25% outer margin, 50% tongue, 25% inner margin
///   (`3 * d_min - d_max >= 4 * tol_mm`, giving exact radial gap `tol_mm` on both flanks).
///   Regions with `T < min_wall_mm` are omitted (left flat).
/// - **Solid sections**: perimeter band `d_out ∈ [0.25 * d_max + tol, 0.75 * d_max - tol]`.
fn extract_tongue_variable_loops(
    comps: &[CsComponent],
    tol_mm: f32,
    min_wall_mm: f32,
) -> Vec<Vec<[f32; 2]>> {
    let mut out = Vec::new();
    for c in comps {
        let Some((mn, _mx, cell, nx, ny)) = build_grid_for_loops(std::slice::from_ref(&c.outer)) else {
            continue;
        };
        let mut field = vec![-1.0_f32; nx * ny];
        if c.holes.is_empty() {
            let mut d_out_grid = vec![-1.0_f32; nx * ny];
            let mut d_max = 0.0_f32;
            for iy in 0..ny {
                let py = mn[1] + iy as f32 * cell;
                for ix in 0..nx {
                    let px = mn[0] + ix as f32 * cell;
                    let d = signed_dist_to_ring([px, py], &c.outer);
                    d_out_grid[iy * nx + ix] = d;
                    if d > d_max {
                        d_max = d;
                    }
                }
            }
            if min_wall_mm > 0.0 && 2.0 * d_max < min_wall_mm {
                continue;
            }
            let margin = 0.25 * d_max + tol_mm;
            let width = 0.50 * d_max - 2.0 * tol_mm;
            if width <= 0.15 {
                continue;
            }
            let inner_limit = margin + width;
            for i in 0..field.len() {
                let d_out = d_out_grid[i];
                field[i] = (d_out - margin).min(inner_limit - d_out);
            }
        } else {
            let four_tol = 4.0 * tol_mm;
            for iy in 0..ny {
                let py = mn[1] + iy as f32 * cell;
                for ix in 0..nx {
                    let px = mn[0] + ix as f32 * cell;
                    let p = [px, py];
                    let d_out = signed_dist_to_ring(p, &c.outer);
                    let d_h = min_dist_outside_holes(p, &c.holes);
                    let d_min = d_out.min(d_h);
                    let d_max = d_out.max(d_h);
                    let mut f = 3.0 * d_min - d_max - four_tol;
                    if min_wall_mm > 0.0 {
                        f = f.min((d_out + d_h) - min_wall_mm);
                    }
                    field[iy * nx + ix] = f;
                }
            }
        }
        out.extend(marching_squares_contours(&field, nx, ny, mn, cell));
    }
    out
}

/// Extract the centered Tongue & Groove band loops `{ p ∈ CS : margin <= d_cs(p) <= margin + width }`.
fn extract_tongue_loops(
    comps: &[CsComponent],
    outer_margin_mm: f32,
    width_mm: f32,
) -> Vec<Vec<[f32; 2]>> {
    let inner_limit = outer_margin_mm + width_mm;
    let mut out = Vec::new();
    for c in comps {
        let Some((mn, _mx, cell, nx, ny)) = build_grid_for_loops(std::slice::from_ref(&c.outer)) else {
            continue;
        };
        let mut field = vec![-1.0_f32; nx * ny];
        for iy in 0..ny {
            let py = mn[1] + iy as f32 * cell;
            for ix in 0..nx {
                let px = mn[0] + ix as f32 * cell;
                let p = [px, py];
                let d_out = signed_dist_to_ring(p, &c.outer);
                let d_h = min_dist_outside_holes(p, &c.holes);
                let d_cs = d_out.min(d_h);
                let f = (d_cs - outer_margin_mm).min(inner_limit - d_cs);
                field[iy * nx + ix] = f;
            }
        }
        out.extend(marching_squares_contours(&field, nx, ny, mn, cell));
    }
    out
}

fn build_grid_for_loops(loops: &[Vec<[f32; 2]>]) -> Option<([f32; 2], [f32; 2], f32, usize, usize)> {
    let mut min_uv = [f32::INFINITY; 2];
    let mut max_uv = [f32::NEG_INFINITY; 2];
    for ring in loops {
        for &p in ring {
            min_uv[0] = min_uv[0].min(p[0]);
            min_uv[1] = min_uv[1].min(p[1]);
            max_uv[0] = max_uv[0].max(p[0]);
            max_uv[1] = max_uv[1].max(p[1]);
        }
    }
    if !min_uv[0].is_finite() || !min_uv[1].is_finite() {
        return None;
    }
    let span_x = (max_uv[0] - min_uv[0]).max(0.5);
    let span_y = (max_uv[1] - min_uv[1]).max(0.5);
    let max_span = span_x.max(span_y);
    let cell = (max_span / (SDF_MAX_GRID_DIM as f32 - 6.0)).clamp(0.08, 0.60);
    let pad = cell * 2.0;
    let mn = [min_uv[0] - pad, min_uv[1] - pad];
    let mx = [max_uv[0] + pad, max_uv[1] + pad];
    let nx = (((mx[0] - mn[0]) / cell).ceil() as usize + 1).clamp(8, SDF_MAX_GRID_DIM);
    let ny = (((mx[1] - mn[1]) / cell).ceil() as usize + 1).clamp(8, SDF_MAX_GRID_DIM);
    let adj_cell = ((mx[0] - mn[0]) / (nx - 1) as f32).max((mx[1] - mn[1]) / (ny - 1) as f32);
    Some((mn, mx, adj_cell, nx, ny))
}

fn min_dist_to_ring(p: [f32; 2], ring: &[[f32; 2]]) -> f32 {
    let mut best = f32::INFINITY;
    let n = ring.len();
    for i in 0..n {
        let d = point_seg_dist_2d(p, ring[i], ring[(i + 1) % n]);
        if d < best {
            best = d;
        }
    }
    best
}

fn signed_dist_to_ring(p: [f32; 2], ring: &[[f32; 2]]) -> f32 {
    let d = min_dist_to_ring(p, ring);
    if point_in_ring(p, ring) { d } else { -d }
}

fn min_dist_outside_holes(p: [f32; 2], holes: &[Vec<[f32; 2]>]) -> f32 {
    if holes.is_empty() {
        return f32::INFINITY;
    }
    let mut best = f32::INFINITY;
    for h in holes {
        let d = min_dist_to_ring(p, h);
        let s = if point_in_ring(p, h) { -d } else { d };
        if s < best {
            best = s;
        }
    }
    best
}

/// Marching-squares contour extraction keeping positive regions on the left of directed edges.
/// Returns closed, RDP-simplified 2D loops.
fn marching_squares_contours(
    field: &[f32],
    nx: usize,
    ny: usize,
    origin: [f32; 2],
    cell: f32,
) -> Vec<Vec<[f32; 2]>> {
    // Key format: (axis, ix, iy) where axis 0 = horizontal edge, axis 1 = vertical edge.
    let mut vert_map: HashMap<(u8, usize, usize), usize> = HashMap::new();
    let mut verts: Vec<[f32; 2]> = Vec::new();
    let mut next_edge: HashMap<usize, usize> = HashMap::new();

    let mut get_edge_vert = |axis: u8, ix: usize, iy: usize, f0: f32, f1: f32| -> usize {
        if let Some(&idx) = vert_map.get(&(axis, ix, iy)) {
            return idx;
        }
        let denom = f0 - f1;
        let t = if denom.abs() > 1e-12 {
            (f0 / denom).clamp(1e-4, 1.0 - 1e-4)
        } else {
            0.5
        };
        let p = if axis == 0 {
            [origin[0] + (ix as f32 + t) * cell, origin[1] + iy as f32 * cell]
        } else {
            [origin[0] + ix as f32 * cell, origin[1] + (iy as f32 + t) * cell]
        };
        let idx = verts.len();
        verts.push(p);
        vert_map.insert((axis, ix, iy), idx);
        idx
    };

    for iy in 0..(ny - 1) {
        for ix in 0..(nx - 1) {
            let f00 = field[iy * nx + ix]; // BL
            let f10 = field[iy * nx + (ix + 1)]; // BR
            let f11 = field[(iy + 1) * nx + (ix + 1)]; // TR
            let f01 = field[(iy + 1) * nx + ix]; // TL

            let mask = (u8::from(f00 >= 0.0))
                | (u8::from(f10 >= 0.0) << 1)
                | (u8::from(f11 >= 0.0) << 2)
                | (u8::from(f01 >= 0.0) << 3);
            if mask == 0 || mask == 15 {
                continue;
            }

            let center_pos = 0.25 * (f00 + f10 + f11 + f01) >= 0.0;
            let mut segs: Vec<(usize, usize)> = Vec::with_capacity(2);
            match mask {
                1 => {
                    let v0 = get_edge_vert(0, ix, iy, f00, f10);
                    let v1 = get_edge_vert(1, ix, iy, f00, f01);
                    segs.push((v0, v1));
                }
                2 => {
                    let v0 = get_edge_vert(1, ix + 1, iy, f10, f11);
                    let v1 = get_edge_vert(0, ix, iy, f00, f10);
                    segs.push((v0, v1));
                }
                3 => {
                    let v0 = get_edge_vert(1, ix + 1, iy, f10, f11);
                    let v1 = get_edge_vert(1, ix, iy, f00, f01);
                    segs.push((v0, v1));
                }
                4 => {
                    let v0 = get_edge_vert(0, ix, iy + 1, f01, f11);
                    let v1 = get_edge_vert(1, ix + 1, iy, f10, f11);
                    segs.push((v0, v1));
                }
                5 if center_pos => {
                    let vt = get_edge_vert(0, ix, iy + 1, f01, f11);
                    let vl = get_edge_vert(1, ix, iy, f00, f01);
                    let vb = get_edge_vert(0, ix, iy, f00, f10);
                    let vr = get_edge_vert(1, ix + 1, iy, f10, f11);
                    segs.push((vt, vl));
                    segs.push((vb, vr));
                }
                5 => {
                    let vb = get_edge_vert(0, ix, iy, f00, f10);
                    let vl = get_edge_vert(1, ix, iy, f00, f01);
                    let vt = get_edge_vert(0, ix, iy + 1, f01, f11);
                    let vr = get_edge_vert(1, ix + 1, iy, f10, f11);
                    segs.push((vb, vl));
                    segs.push((vt, vr));
                }
                6 => {
                    let v0 = get_edge_vert(0, ix, iy + 1, f01, f11);
                    let v1 = get_edge_vert(0, ix, iy, f00, f10);
                    segs.push((v0, v1));
                }
                7 => {
                    let v0 = get_edge_vert(0, ix, iy + 1, f01, f11);
                    let v1 = get_edge_vert(1, ix, iy, f00, f01);
                    segs.push((v0, v1));
                }
                8 => {
                    let v0 = get_edge_vert(1, ix, iy, f00, f01);
                    let v1 = get_edge_vert(0, ix, iy + 1, f01, f11);
                    segs.push((v0, v1));
                }
                9 => {
                    let v0 = get_edge_vert(0, ix, iy, f00, f10);
                    let v1 = get_edge_vert(0, ix, iy + 1, f01, f11);
                    segs.push((v0, v1));
                }
                10 if center_pos => {
                    let vr = get_edge_vert(1, ix + 1, iy, f10, f11);
                    let vt = get_edge_vert(0, ix, iy + 1, f01, f11);
                    let vl = get_edge_vert(1, ix, iy, f00, f01);
                    let vb = get_edge_vert(0, ix, iy, f00, f10);
                    segs.push((vr, vt));
                    segs.push((vl, vb));
                }
                10 => {
                    let vr = get_edge_vert(1, ix + 1, iy, f10, f11);
                    let vb = get_edge_vert(0, ix, iy, f00, f10);
                    let vl = get_edge_vert(1, ix, iy, f00, f01);
                    let vt = get_edge_vert(0, ix, iy + 1, f01, f11);
                    segs.push((vr, vb));
                    segs.push((vl, vt));
                }
                11 => {
                    let v0 = get_edge_vert(1, ix + 1, iy, f10, f11);
                    let v1 = get_edge_vert(0, ix, iy + 1, f01, f11);
                    segs.push((v0, v1));
                }
                12 => {
                    let v0 = get_edge_vert(1, ix, iy, f00, f01);
                    let v1 = get_edge_vert(1, ix + 1, iy, f10, f11);
                    segs.push((v0, v1));
                }
                13 => {
                    let v0 = get_edge_vert(0, ix, iy, f00, f10);
                    let v1 = get_edge_vert(1, ix + 1, iy, f10, f11);
                    segs.push((v0, v1));
                }
                14 => {
                    let v0 = get_edge_vert(1, ix, iy, f00, f01);
                    let v1 = get_edge_vert(0, ix, iy, f00, f10);
                    segs.push((v0, v1));
                }
                _ => {}
            }
            for (u_i, v_i) in segs {
                if u_i != v_i {
                    next_edge.insert(u_i, v_i);
                }
            }
        }
    }

    let mut visited = vec![false; verts.len()];
    let mut loops = Vec::new();
    let max_steps = verts.len() + 1;

    for start in 0..verts.len() {
        if visited[start] || !next_edge.contains_key(&start) {
            continue;
        }
        let mut ring = Vec::new();
        let mut cur = start;
        let mut closed = false;
        for _ in 0..max_steps {
            if visited[cur] {
                closed = cur == start;
                break;
            }
            visited[cur] = true;
            ring.push(verts[cur]);
            let Some(&nxt) = next_edge.get(&cur) else {
                break;
            };
            cur = nxt;
        }
        if !closed || ring.len() < 4 {
            continue;
        }
        let simplified = simplify_closed_ring_rdp(&ring, CONTOUR_RDP_EPS_MM);
        if simplified.len() >= 3 && signed_area_2d(&simplified).abs() > 0.05 {
            loops.push(simplified);
        }
    }

    loops
}

/// Closed-ring Ramer-Douglas-Peucker simplification that preserves sharp corners and
/// avoids collapsing a loop below 3 vertices.
fn simplify_closed_ring_rdp(ring: &[[f32; 2]], eps: f32) -> Vec<[f32; 2]> {
    let n = ring.len();
    if n <= 4 {
        return ring.to_vec();
    }
    // Split ring at the two farthest vertices so both halves simplify symmetrically.
    let mut best_d = -1.0_f32;
    let mut split_b = n / 2;
    for (i, &p) in ring.iter().enumerate().skip(1) {
        let d = dist_sq_2d(ring[0], p);
        if d > best_d {
            best_d = d;
            split_b = i;
        }
    }
    let half1 = &ring[..=split_b];
    let mut half2 = ring[split_b..].to_vec();
    half2.push(ring[0]);

    let mut s1 = rdp_open(half1, eps);
    let mut s2 = rdp_open(&half2, eps);
    s1.pop();
    s2.pop();
    s1.extend(s2);
    if s1.len() >= 3 { s1 } else { ring.to_vec() }
}

fn rdp_open(pts: &[[f32; 2]], eps: f32) -> Vec<[f32; 2]> {
    if pts.len() <= 2 {
        return pts.to_vec();
    }
    let a = pts[0];
    let b = pts[pts.len() - 1];
    let mut max_d = -1.0_f32;
    let mut max_i = 0usize;
    for (i, &p) in pts.iter().enumerate().take(pts.len() - 1).skip(1) {
        let d = point_seg_dist_2d(p, a, b);
        if d > max_d {
            max_d = d;
            max_i = i;
        }
    }
    if max_d > eps {
        let mut left = rdp_open(&pts[..=max_i], eps);
        let right = rdp_open(&pts[max_i..], eps);
        left.pop();
        left.extend(right);
        left
    } else {
        vec![a, b]
    }
}
