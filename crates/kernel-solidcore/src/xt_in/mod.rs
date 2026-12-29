//! Native Parasolid XT text transmit file (`.x_t` / `.p_t`) import.
//!
//! Parses the XT stream with [`xt::read_text_transmit`] and assembles each region directly into a
//! portable B-rep record ([`solidcore_record::brep::Brep`]) via
//! [`solidcore_step::assembly::Assembly`], with no intermediate STEP text. The resulting
//! [`ImportRecords`] are handed to [`crate::step_in::records::records_import`] so bodies, face
//! provenance, warnings, and placements follow the exact same path as STEP imports.
//!
//! Geometry and orientation invariants are preserved from `CAD_converter` (`xt2step`):
//! - Face sense and surface sense are XORed into the face's orientation relative to its surface.
//! - Cones keep their XT axis un-negated so `R + t * tan(half_angle)` tapers correctly.
//! - Circular/elliptical arcs follow the XT curve-sense rule (`'-'` along curve, `'+'` against).
//! - Ring edges keep their curve direction with a synthesized seam vertex at `t = 0`.
//! - Rational B-spline poles are un-premultiplied (`w * xyz, w` -> `xyz` + weight) before passing
//!   to `solidcore_step::assembly::spline_curve` / `spline_surface`.
//! - Loops are oriented relative to the surface's natural normal as required by
//!   [`solidcore_step::assembly::Assembly::add_face`].

mod xt;

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::f64::consts::TAU;

use solidcore_record::brep::{Curve as BCurve, Frame, Surface as BSurface};
use solidcore_step::assembly::{Assembly, Bound, Kind, spline_curve, spline_surface};
use solidcore_step::topology::{MAX_BOUNDS, MAX_FACES, MAX_FIT_TOLERANCE as MAX_TOLERANCE, MAX_LOOP, MIN_TOLERANCE};

use crate::step_in::records::{ImportRecords, RecordBody, import_trims, records_import};
use crate::step_in::{StepImport, StepNode};
use crate::{KernelError, Result};
pub use xt::MAX_XT_BYTES;
use xt::{Model, Node, TextLexer};

/// Unit the coordinates inside a Parasolid XT file represent.
///
/// XT stores no unit record; Parasolid applications transmit metres by convention.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum XtUnit {
    #[default]
    Metre,
    Millimetre,
}

impl XtUnit {
    fn to_mm(self) -> f64 {
        match self {
            XtUnit::Metre => 1000.0,
            XtUnit::Millimetre => 1.0,
        }
    }
}

// XT node pointer slots, derived empirically (see CAD_converter/NOTES.md).
const FACE_LOOPS: usize = 3;
const FACE_SHELL: usize = 4;
const FACE_SURF: usize = 5;
const LOOP_FIN: usize = 1;
const LOOP_NEXT: usize = 3;
const FIN_NEXT: usize = 3;
const FIN_VERTEX: usize = 4;
const FIN_EDGE: usize = 6;
const FIN_CURVE: usize = 7;
const EDGE_CURVE: usize = 4;
const VERT_POINT: usize = 4;
const SHELL_REGION: usize = 6;

/// Default record tolerance (mm) when assembling XT geometry (matches xt2step's 1e-5 m).
const DEFAULT_XT_TOL_MM: f64 = 1e-2;
/// Maximum total expanded knot entries per B-spline curve or surface direction.
const MAX_EXPANDED_KNOTS: usize = 262_144;
/// Maximum control points in one B-spline curve or surface.
const MAX_SPLINE_POINTS: usize = 131_072;

/// Safely index `ptrs[]`, returning `0` (XT null index) if short or missing.
fn ptr_at(n: Option<&Node>, i: usize) -> i32 {
    n.and_then(|node| node.ptrs.get(i).copied()).unwrap_or(0)
}

fn node_at<'a>(model: &'a Model, idx: i32) -> Option<&'a Node> {
    if idx == 0 {
        return None;
    }
    model.by_index.get(&idx).and_then(|&i| model.nodes.get(i))
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn norm3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn finite3(a: [f64; 3]) -> bool {
    a.iter().all(|v| v.is_finite() && *v != TextLexer::NULL_DOUBLE)
}

fn unit3(a: [f64; 3], what: &str) -> std::result::Result<[f64; 3], String> {
    if !finite3(a) {
        return Err(format!("{what}: non-finite vector"));
    }
    let len = norm3(a);
    if !(len > 1e-12 && len.is_finite()) {
        return Err(format!("{what}: zero-length vector"));
    }
    Ok(scale3(a, 1.0 / len))
}

fn any_perp(z: [f64; 3]) -> [f64; 3] {
    let ref_v = if z[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let proj = sub3(ref_v, scale3(z, dot3(ref_v, z)));
    let len = norm3(proj);
    if len > 1e-12 { scale3(proj, 1.0 / len) } else { [1.0, 0.0, 0.0] }
}

/// Build a right-handed orthonormal [`Frame`] from XT `(origin, axis_z, ref_x)` in millimetres.
fn make_frame(origin_mm: [f64; 3], axis_z: [f64; 3], ref_x: [f64; 3], what: &str) -> std::result::Result<Frame, String> {
    if !origin_mm.iter().all(|v| v.is_finite()) {
        return Err(format!("{what}: non-finite origin"));
    }
    let z = unit3(axis_z, what)?;
    let x_raw = if finite3(ref_x) {
        let proj = sub3(ref_x, scale3(z, dot3(ref_x, z)));
        let l = norm3(proj);
        if l > 1e-12 && l.is_finite() { scale3(proj, 1.0 / l) } else { any_perp(z) }
    } else {
        any_perp(z)
    };
    let y = unit3(cross3(z, x_raw), what)?;
    Ok(Frame { origin: origin_mm, x_axis: x_raw, y_axis: y })
}

fn read_point_mm(r: &[f64], off: usize, s: f64) -> Option<[f64; 3]> {
    let x = *r.get(off)?;
    let y = *r.get(off + 1)?;
    let z = *r.get(off + 2)?;
    let p = [x, y, z];
    if !finite3(p) {
        return None;
    }
    let mm = [x * s, y * s, z * s];
    mm.iter().all(|v| v.is_finite()).then_some(mm)
}

fn read_vec3(r: &[f64], off: usize) -> Option<[f64; 3]> {
    let p = [*r.get(off)?, *r.get(off + 1)?, *r.get(off + 2)?];
    finite3(p).then_some(p)
}

/// Convert a float-stored XT integer field to `i64`, rejecting non-finite, null, fractional, or out-of-range values.
fn read_exact_int(v: f64, what: &str) -> std::result::Result<i64, String> {
    if !v.is_finite() || v == TextLexer::NULL_INT as f64 || v.fract() != 0.0 {
        return Err(format!("{what}: invalid integer value"));
    }
    if !(i32::MIN as f64..=i32::MAX as f64).contains(&v) {
        return Err(format!("{what}: integer out of range"));
    }
    Ok(v as i64)
}

/// Expand XT `KNOT_MULT` (127) and `KNOT_SET` (128) into a flat non-decreasing knot vector.
fn expand_knots(
    mult_node: &Node,
    knot_node: &Node,
    expected_len: Option<usize>,
) -> std::result::Result<Vec<f64>, String> {
    if mult_node.reals.len() != knot_node.reals.len() {
        return Err("XT B-spline knot multiplicity/value length mismatch".into());
    }
    if mult_node.reals.is_empty() {
        return Err("XT B-spline has empty knot vector".into());
    }
    let mut out = Vec::new();
    let mut prev_k: Option<f64> = None;
    for (&m_raw, &k) in mult_node.reals.iter().zip(&knot_node.reals) {
        if !m_raw.is_finite() || !k.is_finite() || m_raw.fract() != 0.0 || m_raw < 1.0 || m_raw > MAX_EXPANDED_KNOTS as f64 {
            return Err("XT B-spline invalid knot or multiplicity".into());
        }
        if prev_k.is_some_and(|pk| k < pk) {
            return Err("XT B-spline knot vector is not non-decreasing".into());
        }
        prev_k = Some(k);
        let m = m_raw as usize;
        if out.len().saturating_add(m) > MAX_EXPANDED_KNOTS {
            return Err("XT B-spline expanded knot vector exceeds limit".into());
        }
        out.extend(std::iter::repeat_n(k, m));
    }
    if let Some(want) = expected_len
        && out.len() != want
    {
        return Err(format!("XT B-spline knot count {} does not match expected {want}", out.len()));
    }
    Ok(out)
}

fn convert_bspline_surface(model: &Model, s: &Node, len_scale: f64) -> std::result::Result<BSurface, String> {
    let n = node_at(model, ptr_at(Some(s), 5)).ok_or("XT B_SURFACE missing NURBS_SURF node")?;
    if n.reals.len() < 10 || n.chars.len() < 5 {
        return Err("XT NURBS_SURF record truncated".into());
    }
    let udeg = usize::try_from(read_exact_int(n.reals[0], "XT B_SURFACE u degree")?).map_err(|_| "XT B_SURFACE invalid u degree")?;
    let vdeg = usize::try_from(read_exact_int(n.reals[1], "XT B_SURFACE v degree")?).map_err(|_| "XT B_SURFACE invalid v degree")?;
    let nu = usize::try_from(read_exact_int(n.reals[2], "XT B_SURFACE u count")?).map_err(|_| "XT B_SURFACE invalid u count")?;
    let nv = usize::try_from(read_exact_int(n.reals[3], "XT B_SURFACE v count")?).map_err(|_| "XT B_SURFACE invalid v count")?;
    let vdim = usize::try_from(read_exact_int(n.reals[9], "XT B_SURFACE vertex dim")?).map_err(|_| "XT B_SURFACE invalid vertex dim")?;
    if nu == 0 || nv == 0 || vdim < 3 || nu.checked_mul(nv).is_none_or(|c| c > MAX_SPLINE_POINTS) {
        return Err("XT B_SURFACE dimensions out of range".into());
    }
    let rational = n.chars[2] == b'T';
    if rational && vdim < 4 {
        return Err("XT B_SURFACE rational 3D surface requires vertex_dim >= 4".into());
    }
    let p_node = node_at(model, ptr_at(Some(n), 0)).ok_or("XT B_SURFACE missing control points")?;
    let um = node_at(model, ptr_at(Some(n), 1)).ok_or("XT B_SURFACE missing u knot multiplicities")?;
    let vm = node_at(model, ptr_at(Some(n), 2)).ok_or("XT B_SURFACE missing v knot multiplicities")?;
    let uk = node_at(model, ptr_at(Some(n), 3)).ok_or("XT B_SURFACE missing u knots")?;
    let vk = node_at(model, ptr_at(Some(n), 4)).ok_or("XT B_SURFACE missing v knots")?;

    let needed = nu.checked_mul(nv).and_then(|c| c.checked_mul(vdim)).ok_or("XT B_SURFACE control array overflow")?;
    if p_node.reals.len() < needed {
        return Err("XT B_SURFACE control point array truncated".into());
    }
    let u_expected = nu.checked_add(udeg).and_then(|c| c.checked_add(1)).ok_or("XT B_SURFACE u knot count overflow")?;
    let v_expected = nv.checked_add(vdeg).and_then(|c| c.checked_add(1)).ok_or("XT B_SURFACE v knot count overflow")?;
    let u_knots = expand_knots(um, uk, Some(u_expected))?;
    let v_knots = expand_knots(vm, vk, Some(v_expected))?;

    let mut points = Vec::with_capacity(nu);
    let mut weights = rational.then(|| Vec::with_capacity(nu));
    for i in 0..nu {
        let mut row = Vec::with_capacity(nv);
        let mut wrow = rational.then(|| Vec::with_capacity(nv));
        for j in 0..nv {
            let base = (i * nv + j) * vdim;
            let p = p_node.reals.get(base..base + vdim).ok_or("XT B_SURFACE pole index out of bounds")?;
            let w = if rational {
                let w_raw = p[3];
                if !(w_raw.is_finite() && w_raw > 0.0) {
                    return Err("XT B_SURFACE contains non-positive or non-finite rational weight".into());
                }
                w_raw
            } else {
                1.0
            };
            let xyz = [p[0] / w * len_scale, p[1] / w * len_scale, p[2] / w * len_scale];
            if !xyz.iter().all(|v| v.is_finite()) {
                return Err("XT B_SURFACE contains non-finite pole".into());
            }
            row.push(xyz);
            if let Some(wr) = &mut wrow {
                wr.push(w);
            }
        }
        points.push(row);
        if let (Some(ws), Some(wr)) = (&mut weights, wrow) {
            ws.push(wr);
        }
    }
    spline_surface([udeg, vdeg], [u_knots, v_knots], &points, weights.as_deref())
}

fn convert_surface(model: &Model, s: &Node, len_scale: f64, warnings: &mut Vec<String>) -> std::result::Result<(BSurface, bool), String> {
    let r = &s.reals;
    let natural_reversed = s.chars.first() == Some(&b'-');
    let surf = match s.type_id {
        50 if r.len() >= 10 => {
            let o = read_point_mm(r, 1, len_scale).ok_or("XT PLANE bad origin")?;
            let z = read_vec3(r, 4).ok_or("XT PLANE bad normal")?;
            let x = read_vec3(r, 7).unwrap_or_else(|| any_perp(z));
            let frame = make_frame(o, z, x, "XT PLANE")?;
            BSurface::Plane { origin: frame.origin, u_axis: frame.x_axis, v_axis: frame.y_axis }
        }
        51 if r.len() >= 11 => {
            let o = read_point_mm(r, 1, len_scale).ok_or("XT CYLINDER bad origin")?;
            let z = read_vec3(r, 4).ok_or("XT CYLINDER bad axis")?;
            let radius = r[7] * len_scale;
            if !(radius.is_finite() && radius > 0.0) {
                return Err("XT CYLINDER invalid radius".into());
            }
            let x = read_vec3(r, 8).unwrap_or_else(|| any_perp(z));
            let frame = make_frame(o, z, x, "XT CYLINDER")?;
            BSurface::Cylinder { frame, radius }
        }
        52 if r.len() >= 13 => {
            // Keep the axis un-negated so r(v) = R + v * tan(half_angle) tapers correctly.
            let o = read_point_mm(r, 1, len_scale).ok_or("XT CONE bad origin")?;
            let z = read_vec3(r, 4).ok_or("XT CONE bad axis")?;
            let radius_at_origin = r[7] * len_scale;
            let semi = r[8].atan2(r[9]);
            if !(radius_at_origin.is_finite() && radius_at_origin >= 0.0 && semi.is_finite()) {
                return Err("XT CONE invalid radius or half-angle".into());
            }
            let x = read_vec3(r, 10).unwrap_or_else(|| any_perp(z));
            let frame = make_frame(o, z, x, "XT CONE")?;
            BSurface::Cone { frame, radius_at_origin, half_angle: semi }
        }
        53 if r.len() >= 11 => {
            let o = read_point_mm(r, 1, len_scale).ok_or("XT SPHERE bad origin")?;
            let radius = r[4] * len_scale;
            if !(radius.is_finite() && radius > 0.0) {
                return Err("XT SPHERE invalid radius".into());
            }
            let z = read_vec3(r, 5).unwrap_or([0.0, 0.0, 1.0]);
            let x = read_vec3(r, 8).unwrap_or_else(|| any_perp(z));
            let frame = make_frame(o, z, x, "XT SPHERE")?;
            BSurface::Sphere { frame, radius }
        }
        54 if r.len() >= 12 => {
            let o = read_point_mm(r, 1, len_scale).ok_or("XT TORUS bad origin")?;
            let z = read_vec3(r, 4).ok_or("XT TORUS bad axis")?;
            let major_radius = r[7] * len_scale;
            let minor_radius = r[8] * len_scale;
            if !(major_radius.is_finite() && minor_radius.is_finite() && major_radius > 0.0 && minor_radius > 0.0) {
                return Err("XT TORUS invalid radii".into());
            }
            if major_radius <= minor_radius {
                warnings.push(format!("XT torus #{} is self-intersecting (major <= minor)", s.index));
            }
            let x = read_vec3(r, 9).unwrap_or_else(|| any_perp(z));
            let frame = make_frame(o, z, x, "XT TORUS")?;
            BSurface::Torus { frame, major_radius, minor_radius, tube_start: 0.0 }
        }
        61 | 124 => convert_bspline_surface(model, s, len_scale)?,
        other => return Err(format!("unsupported XT surface type {other}")),
    };
    Ok((surf, natural_reversed))
}

fn convert_bspline_curve(model: &Model, c: &Node, len_scale: f64) -> std::result::Result<BCurve, String> {
    let n = node_at(model, ptr_at(Some(c), 5)).ok_or("XT B_CURVE missing NURBS_CURVE node")?;
    if n.reals.len() < 6 || n.chars.len() < 3 {
        return Err("XT NURBS_CURVE record truncated".into());
    }
    let deg = usize::try_from(read_exact_int(n.reals[0], "XT B_CURVE degree")?).map_err(|_| "XT B_CURVE invalid degree")?;
    let nvtx = usize::try_from(read_exact_int(n.reals[1], "XT B_CURVE vertex count")?).map_err(|_| "XT B_CURVE invalid vertex count")?;
    let vdim = usize::try_from(read_exact_int(n.reals[2], "XT B_CURVE vertex dim")?).map_err(|_| "XT B_CURVE invalid vertex dim")?;
    if nvtx < 2 || vdim < 3 || nvtx > MAX_SPLINE_POINTS {
        return Err("XT B_CURVE dimensions out of range".into());
    }
    let rational = n.chars[2] == b'T';
    if rational && vdim < 4 {
        return Err("XT B_CURVE rational 3D curve requires vertex_dim >= 4".into());
    }
    let p_node = node_at(model, ptr_at(Some(n), 0)).ok_or("XT B_CURVE missing control points")?;
    let km = node_at(model, ptr_at(Some(n), 1)).ok_or("XT B_CURVE missing knot multiplicities")?;
    let ks = node_at(model, ptr_at(Some(n), 2)).ok_or("XT B_CURVE missing knots")?;

    let needed = nvtx.checked_mul(vdim).ok_or("XT B_CURVE control array overflow")?;
    if p_node.reals.len() < needed {
        return Err("XT B_CURVE control array truncated".into());
    }
    let expected = nvtx.checked_add(deg).and_then(|c| c.checked_add(1)).ok_or("XT B_CURVE knot count overflow")?;
    let knots = expand_knots(km, ks, Some(expected))?;

    let mut points = Vec::with_capacity(nvtx);
    let mut weights = rational.then(|| Vec::with_capacity(nvtx));
    for i in 0..nvtx {
        let base = i * vdim;
        let p = p_node.reals.get(base..base + vdim).ok_or("XT B_CURVE pole index out of bounds")?;
        let w = if rational {
            let w_raw = p[3];
            if !(w_raw.is_finite() && w_raw > 0.0) {
                return Err("XT B_CURVE contains non-positive or non-finite rational weight".into());
            }
            w_raw
        } else {
            1.0
        };
        let xyz = [p[0] / w * len_scale, p[1] / w * len_scale, p[2] / w * len_scale];
        if !xyz.iter().all(|v| v.is_finite()) {
            return Err("XT B_CURVE contains non-finite pole".into());
        }
        points.push(xyz);
        if let Some(ws) = &mut weights {
            ws.push(w);
        }
    }
    spline_curve(deg, knots, &points, weights.as_deref())
}

/// Signed distance and unit outward normal from `p` to an analytic surface.
/// Returns `None` for non-analytic surfaces (e.g. B-splines) or degenerate points.
fn analytic_dist_normal(s: &BSurface, p: [f64; 3]) -> Option<(f64, [f64; 3])> {
    match s {
        BSurface::Plane { origin, u_axis, v_axis } => {
            let n = unit3(cross3(*u_axis, *v_axis), "plane").ok()?;
            let d = dot3(sub3(p, *origin), n);
            d.is_finite().then_some((d, n))
        }
        BSurface::Cylinder { frame, radius } => {
            let z = unit3(cross3(frame.x_axis, frame.y_axis), "cyl").ok()?;
            let rel = sub3(p, frame.origin);
            let h = dot3(rel, z);
            let rad = sub3(rel, scale3(z, h));
            let len = norm3(rad);
            if !(len > 1e-12 && len.is_finite()) {
                return None;
            }
            let n = scale3(rad, 1.0 / len);
            Some((len - radius, n))
        }
        BSurface::Cone { frame, radius_at_origin, half_angle } => {
            let z = unit3(cross3(frame.x_axis, frame.y_axis), "cone").ok()?;
            let rel = sub3(p, frame.origin);
            let h = dot3(rel, z);
            let rad = sub3(rel, scale3(z, h));
            let r_p = norm3(rad);
            if !(r_p > 1e-12 && r_p.is_finite()) {
                return None;
            }
            let r_hat = scale3(rad, 1.0 / r_p);
            let (sh, ch) = half_angle.sin_cos();
            let r_c = radius_at_origin + h * (sh / ch);
            let dist = (r_p - r_c) * ch;
            let n = [
                r_hat[0] * ch - z[0] * sh,
                r_hat[1] * ch - z[1] * sh,
                r_hat[2] * ch - z[2] * sh,
            ];
            let n_u = unit3(n, "cone normal").ok()?;
            dist.is_finite().then_some((dist, n_u))
        }
        BSurface::Sphere { frame, radius } => {
            let rel = sub3(p, frame.origin);
            let len = norm3(rel);
            if !(len > 1e-12 && len.is_finite()) {
                return None;
            }
            let n = scale3(rel, 1.0 / len);
            Some((len - radius, n))
        }
        BSurface::Torus { frame, major_radius, minor_radius, .. } => {
            let z = unit3(cross3(frame.x_axis, frame.y_axis), "torus").ok()?;
            let rel = sub3(p, frame.origin);
            let h = dot3(rel, z);
            let rad = sub3(rel, scale3(z, h));
            let rho = norm3(rad);
            if !(rho > 1e-12 && rho.is_finite()) {
                return None;
            }
            let r_hat = scale3(rad, 1.0 / rho);
            let ring_pt = [
                frame.origin[0] + major_radius * r_hat[0],
                frame.origin[1] + major_radius * r_hat[1],
                frame.origin[2] + major_radius * r_hat[2],
            ];
            let tube = sub3(p, ring_pt);
            let tlen = norm3(tube);
            if !(tlen > 1e-12 && tlen.is_finite()) {
                return None;
            }
            let n = scale3(tube, 1.0 / tlen);
            Some((tlen - minor_radius, n))
        }
        _ => None,
    }
}

/// Project `seed` onto the intersection of two offset analytic surfaces
/// `dist(s1, p) = off1` and `dist(s2, p) = off2`.
fn project_onto_offset_pair(
    s1: &BSurface,
    off1: f64,
    s2: &BSurface,
    off2: f64,
    seed: [f64; 3],
    max_move: f64,
) -> Option<[f64; 3]> {
    let mut p = seed;
    for _ in 0..16 {
        let (d1_raw, n1) = analytic_dist_normal(s1, p)?;
        let (d2_raw, n2) = analytic_dist_normal(s2, p)?;
        let d1 = d1_raw - off1;
        let d2 = d2_raw - off2;
        if d1.abs().max(d2.abs()) < 1e-11 {
            return Some(p);
        }
        let g = dot3(n1, n2);
        let det = 1.0 - g * g;
        if !(det > 1e-6 && det.is_finite()) {
            return None;
        }
        let a = (d1 - g * d2) / det;
        let b = (d2 - g * d1) / det;
        let next = [
            p[0] - a * n1[0] - b * n2[0],
            p[1] - a * n1[1] - b * n2[1],
            p[2] - a * n1[2] - b * n2[2],
        ];
        if !next.iter().all(|v| v.is_finite()) {
            return None;
        }
        if norm3(sub3(next, seed)) > max_move {
            return None;
        }
        p = next;
    }
    let (d1_raw, _) = analytic_dist_normal(s1, p)?;
    let (d2_raw, _) = analytic_dist_normal(s2, p)?;
    ((d1_raw - off1).abs().max((d2_raw - off2).abs()) < 1e-6).then_some(p)
}

/// Project `seed` onto the intersection of two analytic surfaces via damped Newton steps
/// in the `(n1, n2)` plane (staying orthogonal to the intersection tangent `n1 × n2`).
fn project_onto_surface_pair(s1: &BSurface, s2: &BSurface, seed: [f64; 3], max_move: f64) -> Option<[f64; 3]> {
    project_onto_offset_pair(s1, 0.0, s2, 0.0, seed, max_move)
}

/// Evaluate a rational or polynomial B-spline curve in 2D (`[u, v]`) at parameter `t`
/// using Cox-de Boor / de Boor's algorithm on clamped or unclamped knot vectors.
fn eval_bspline_2d(deg: usize, knots: &[f64], poles: &[[f64; 2]], weights: Option<&[f64]>, t: f64) -> Option<[f64; 2]> {
    let n = poles.len();
    if n == 0 || knots.len() != n + deg + 1 {
        return None;
    }
    let u_lo = *knots.get(deg)?;
    let u_hi = *knots.get(n)?;
    let u = t.clamp(u_lo, u_hi);
    let span = if u >= u_hi {
        let mut s = n - 1;
        while s > deg && knots.get(s) == knots.get(n) {
            s -= 1;
        }
        s
    } else {
        let mut lo = deg;
        let mut hi = n;
        while lo < hi {
            let mid = (lo + hi) / 2;
            if knots.get(mid).is_some_and(|&kv| kv <= u) {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        lo.saturating_sub(1).clamp(deg, n - 1)
    };

    let mut d = Vec::with_capacity(deg + 1);
    for j in 0..=deg {
        let idx = span.checked_sub(deg)?.checked_add(j)?;
        let p = *poles.get(idx)?;
        let w = weights.and_then(|ws| ws.get(idx).copied()).unwrap_or(1.0);
        if !(w.is_finite() && w > 0.0) {
            return None;
        }
        d.push([p[0] * w, p[1] * w, w]);
    }
    for r in 1..=deg {
        for j in (r..=deg).rev() {
            let ki = knots.get(span.checked_sub(deg)?.checked_add(j)?)?;
            let kj = knots.get(span.checked_add(j + 1)?.checked_sub(r)?)?;
            let denom = kj - ki;
            let alpha = if denom.abs() > 1e-30 { (u - ki) / denom } else { 0.0 };
            let prev = d[j - 1];
            let cur = d[j];
            d[j] = [
                (1.0 - alpha) * prev[0] + alpha * cur[0],
                (1.0 - alpha) * prev[1] + alpha * cur[1],
                (1.0 - alpha) * prev[2] + alpha * cur[2],
            ];
        }
    }
    let out = d.get(deg)?;
    if !(out[2].is_finite() && out[2].abs() > 1e-30) {
        return None;
    }
    let uv = [out[0] / out[2], out[1] / out[2]];
    uv.iter().all(|v| v.is_finite()).then_some(uv)
}

/// Unwrap any `TRIMMED_CURVE` (`35` / `133`) wrappers around a curve node, tracking
/// whether the combined curve sense flips relative to the innermost basis curve.
fn unwrap_trimmed_curve<'a>(model: &'a Model, mut c: &'a Node) -> (&'a Node, bool) {
    let mut flip = false;
    for _ in 0..8 {
        if c.type_id != 35 && c.type_id != 133 {
            break;
        }
        // Per XT Format Reference p. 47, a TRIMMED_CURVE's sense is positive when
        // aligned with its basis curve; only '-' flips the orientation.
        if c.chars.first() == Some(&b'-') {
            flip = !flip;
        }
        let Some(inner) = node_at(model, ptr_at(Some(c), 5)) else {
            break;
        };
        c = inner;
    }
    (c, flip)
}

/// Evaluate an XT `SP_CURVE` (`34` / `137`) by sampling its 2D parameter-space curve
/// (`ptrs[6]`) onto its supporting surface (`ptrs[5]`), returning a clamped degree-1 3D spline.
fn convert_sp_curve(model: &Model, sp: &Node, len_scale: f64) -> std::result::Result<(BCurve, usize), String> {
    let s_node = node_at(model, ptr_at(Some(sp), 5)).ok_or("XT SP_CURVE missing surface")?;
    let p_node = node_at(model, ptr_at(Some(sp), 6)).ok_or("XT SP_CURVE missing pcurve")?;
    let mut dummy = Vec::new();
    // Evaluate the 2D pcurve in the surface's native XT units (len_scale = 1.0), then scale
    // the resulting 3D points to millimetres. This handles metres-parameterised planes,
    // height-parameterised cylinders/cones, radian angles, and dimensionless B-surfaces uniformly.
    let (surf, _) = convert_surface(model, s_node, 1.0, &mut dummy)?;
    let eval = solidcore_ops::eval_surface::ExactSurface::new(&surf).map_err(|e| format!("XT SP_CURVE surface eval: {e}"))?;

    let (p_node, _) = unwrap_trimmed_curve(model, p_node);
    let uvs: Vec<[f64; 2]> = match p_node.type_id {
        33 | 134 => {
            let n = node_at(model, ptr_at(Some(p_node), 5)).ok_or("XT SP_CURVE missing NURBS_CURVE")?;
            if n.reals.len() < 6 || n.chars.len() < 3 {
                return Err("XT SP_CURVE NURBS_CURVE truncated".into());
            }
            let deg = usize::try_from(read_exact_int(n.reals[0], "XT SP_CURVE degree")?).map_err(|_| "XT SP_CURVE invalid degree")?;
            let nvtx = usize::try_from(read_exact_int(n.reals[1], "XT SP_CURVE pole count")?).map_err(|_| "XT SP_CURVE invalid pole count")?;
            let vdim = usize::try_from(read_exact_int(n.reals[2], "XT SP_CURVE vdim")?).map_err(|_| "XT SP_CURVE invalid vdim")?;
            if nvtx < 2 || vdim < 2 || nvtx > MAX_SPLINE_POINTS {
                return Err("XT SP_CURVE dimensions out of range".into());
            }
            let rational = n.chars[2] == b'T';
            if rational && vdim < 3 {
                return Err("XT SP_CURVE rational 2D pcurve requires vertex_dim >= 3".into());
            }
            let pts_node = node_at(model, ptr_at(Some(n), 0)).ok_or("XT SP_CURVE missing poles")?;
            let km = node_at(model, ptr_at(Some(n), 1)).ok_or("XT SP_CURVE missing knot mults")?;
            let ks = node_at(model, ptr_at(Some(n), 2)).ok_or("XT SP_CURVE missing knots")?;
            let expected = nvtx.checked_add(deg).and_then(|c| c.checked_add(1)).ok_or("XT SP_CURVE knot count overflow")?;
            let knots = expand_knots(km, ks, Some(expected))?;
            let needed = nvtx.checked_mul(vdim).ok_or("XT SP_CURVE pole overflow")?;
            if pts_node.reals.len() < needed {
                return Err("XT SP_CURVE pole array truncated".into());
            }
            let mut poles = Vec::with_capacity(nvtx);
            let mut weights = rational.then(|| Vec::with_capacity(nvtx));
            for i in 0..nvtx {
                let base = i * vdim;
                let p = pts_node.reals.get(base..base + vdim).ok_or("XT SP_CURVE pole bounds")?;
                let w = if rational {
                    let w_raw = p[2];
                    if !(w_raw.is_finite() && w_raw > 0.0) {
                        return Err("XT SP_CURVE contains non-positive or non-finite rational weight".into());
                    }
                    w_raw
                } else {
                    1.0
                };
                poles.push([p[0] / w, p[1] / w]);
                if let Some(ws) = &mut weights {
                    ws.push(w);
                }
            }
            let (Some(&t0), Some(&t1)) = (knots.get(deg), knots.get(nvtx)) else {
                return Err("XT SP_CURVE knot range invalid".into());
            };
            let n_samples = if deg <= 1 && nvtx == 2 {
                // Keep curved surfaces accurately sampled even along linear (u, v) segments.
                if matches!(surf, BSurface::Plane { .. }) { 2 } else { 32 }
            } else {
                (nvtx * 8).clamp(16, 128)
            };
            let mut out = Vec::with_capacity(n_samples);
            for k in 0..n_samples {
                let t = t0 + (t1 - t0) * (k as f64 / (n_samples - 1) as f64);
                let uv = eval_bspline_2d(deg, &knots, &poles, weights.as_deref(), t).ok_or("XT SP_CURVE 2D eval failed")?;
                out.push(uv);
            }
            out
        }
        other => return Err(format!("unsupported XT SP_CURVE pcurve type {other}")),
    };

    let mut pts3 = Vec::with_capacity(uvs.len());
    for uv in uvs {
        let p = eval.point(uv).ok_or("XT SP_CURVE 3D surface eval failed")?;
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            return Err("XT SP_CURVE non-finite point".into());
        }
        pts3.push([p.x * len_scale, p.y * len_scale, p.z * len_scale]);
    }
    let m = pts3.len();
    if m < 2 {
        return Err("XT SP_CURVE produced fewer than 2 points".into());
    }
    let mut knots = Vec::with_capacity(m + 2);
    knots.push(0.0);
    for i in 0..m {
        knots.push(i as f64);
    }
    knots.push((m - 1) as f64);
    Ok((BCurve::Spline { knots, points: pts3 }, m))
}

/// Build an exact constant-radius rolling-ball fillet surface for an XT `BLENDED_EDGE` (`56`)
/// as a `BSurface::RationalSpline` (degree `(1, 2)` — exact circular cross-sections in `v`),
/// picking the unique offset sign pair `(sgn1, sgn2)` matching the face's boundary vertices.
fn convert_blended_edge_surface(
    model: &Model,
    s: &Node,
    face_pts_mm: &[[f64; 3]],
    len_scale: f64,
) -> std::result::Result<(BSurface, bool), String> {
    if s.chars.get(1) != Some(&b'R') {
        return Err("unsupported XT BLENDED_EDGE type (only rolling-ball 'R' supported)".into());
    }
    if s.reals.len() < 3 {
        return Err("XT BLENDED_EDGE record truncated".into());
    }
    let r1 = (s.reals[1] * len_scale).abs();
    let r2 = (s.reals[2] * len_scale).abs();
    if !(r1.is_finite() && r2.is_finite() && r1 > 0.0 && (r1 - r2).abs() <= 1e-6 * r1.max(1.0)) {
        return Err("XT BLENDED_EDGE variable or invalid radius unsupported".into());
    }
    let radius = 0.5 * (r1 + r2);
    let s1_node = node_at(model, ptr_at(Some(s), 5)).ok_or("XT BLENDED_EDGE missing s1")?;
    let s2_node = node_at(model, ptr_at(Some(s), 6)).ok_or("XT BLENDED_EDGE missing s2")?;
    let spine_node = node_at(model, ptr_at(Some(s), 7)).ok_or("XT BLENDED_EDGE missing spine")?;
    let mut dummy = Vec::new();
    let (s1, _) = convert_surface(model, s1_node, len_scale, &mut dummy)?;
    let (s2, _) = convert_surface(model, s2_node, len_scale, &mut dummy)?;
    let natural_reversed = s.chars.first() == Some(&b'-');

    // Collect seed spine points along the rolling-ball center curve.
    let (spine_unwrapped, _) = unwrap_trimmed_curve(model, spine_node);
    let raw_spine: Vec<[f64; 3]> = match spine_unwrapped.type_id {
        37 | 38 => {
            let ch = node_at(model, ptr_at(Some(spine_unwrapped), 7)).ok_or("XT BLENDED_EDGE spine missing CHART")?;
            let n_raw = ch.reals.get(2).copied().ok_or("XT BLENDED_EDGE spine CHART truncated")?;
            let n = usize::try_from(read_exact_int(n_raw, "XT BLENDED_EDGE spine count")?).map_err(|_| "bad spine count")?;
            if n < 2 || ch.reals.len() < 7 + 3 * n {
                return Err("XT BLENDED_EDGE spine CHART truncated".into());
            }
            let mut pts = Vec::with_capacity(n);
            for i in 0..n {
                pts.push(read_point_mm(&ch.reals, 7 + 3 * i, len_scale).ok_or("bad spine point")?);
            }
            pts
        }
        30 if spine_unwrapped.reals.len() >= 7 => {
            let o = read_point_mm(&spine_unwrapped.reals, 1, len_scale).ok_or("bad spine line")?;
            let d = unit3(read_vec3(&spine_unwrapped.reals, 4).ok_or("bad spine dir")?, "spine").map_err(|e| e)?;
            if face_pts_mm.len() < 2 {
                return Err("XT BLENDED_EDGE line spine has no face vertices".into());
            }
            let mut tmin = f64::INFINITY;
            let mut tmax = f64::NEG_INFINITY;
            for &p in face_pts_mm {
                let t = dot3(sub3(p, o), d);
                tmin = tmin.min(t);
                tmax = tmax.max(t);
            }
            let pad = radius * 0.5;
            vec![
                [o[0] + (tmin - pad) * d[0], o[1] + (tmin - pad) * d[1], o[2] + (tmin - pad) * d[2]],
                [o[0] + (tmax + pad) * d[0], o[1] + (tmax + pad) * d[1], o[2] + (tmax + pad) * d[2]],
            ]
        }
        other => return Err(format!("unsupported XT BLENDED_EDGE spine curve type {other}")),
    };

    // Determine which of the 4 offset sign pairs (sgn1, sgn2) places the rolling ball
    // tangent to both surfaces and passing through the fillet face's boundary vertices.
    let mut best_signs: Option<(f64, f64, f64)> = None;
    for (sg1, sg2) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
        let mut center_ok = true;
        let mut max_vtx_err = 0.0f64;
        for &c0 in &raw_spine {
            if project_onto_offset_pair(&s1, sg1 * radius, &s2, sg2 * radius, c0, radius * 4.0).is_none() {
                center_ok = false;
                break;
            }
        }
        if !center_ok {
            continue;
        }
        for &v in face_pts_mm {
            // Either v lies on s1, on s2, or within r of the spine center curve.
            let (Some((d1, _)), Some((d2, _))) = (analytic_dist_normal(&s1, v), analytic_dist_normal(&s2, v)) else {
                continue;
            };
            // Check distance from v to the closest spine segment's projected ball center.
            let mut min_ball_err = f64::INFINITY;
            for w in raw_spine.windows(2) {
                let ab = sub3(w[1], w[0]);
                let ab2 = dot3(ab, ab);
                let t = if ab2 > 1e-18 { (dot3(sub3(v, w[0]), ab) / ab2).clamp(0.0, 1.0) } else { 0.0 };
                let seed = [w[0][0] + t * ab[0], w[0][1] + t * ab[1], w[0][2] + t * ab[2]];
                if let Some(c) = project_onto_offset_pair(&s1, sg1 * radius, &s2, sg2 * radius, seed, radius * 4.0) {
                    min_ball_err = min_ball_err.min((norm3(sub3(v, c)) - radius).abs());
                }
            }
            let surf_err = d1.abs().min(d2.abs()).max(min_ball_err);
            max_vtx_err = max_vtx_err.max(surf_err);
        }
        if best_signs.is_none_or(|b| max_vtx_err < b.2) {
            best_signs = Some((sg1, sg2, max_vtx_err));
        }
    }
    let Some((sg1, sg2, err)) = best_signs else {
        return Err("XT BLENDED_EDGE could not solve rolling-ball offset signs".into());
    };
    if err > radius.max(0.5) * 0.5 {
        return Err(format!("XT BLENDED_EDGE rolling-ball fit error {err:.4} mm too large"));
    }

    // Refine spine curve points on offset(s1, sg1*r) ∩ offset(s2, sg2*r).
    let mut spine_pts = Vec::with_capacity(raw_spine.len());
    for &c0 in &raw_spine {
        let p = project_onto_offset_pair(&s1, sg1 * radius, &s2, sg2 * radius, c0, radius * 4.0).ok_or("spine proj")?;
        spine_pts.push(p);
    }
    let mut refined = Vec::with_capacity(spine_pts.len());
    if let Some(&first) = spine_pts.first() {
        refined.push(first);
    }
    fn subdiv_offset(
        s1: &BSurface,
        o1: f64,
        s2: &BSurface,
        o2: f64,
        a: [f64; 3],
        b: [f64; 3],
        tol: f64,
        depth: usize,
        out: &mut Vec<[f64; 3]>,
    ) {
        if depth >= 6 || out.len() >= 128 {
            out.push(b);
            return;
        }
        let mid = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), 0.5 * (a[2] + b[2])];
        let err = match (analytic_dist_normal(s1, mid), analytic_dist_normal(s2, mid)) {
            (Some((d1, _)), Some((d2, _))) => (d1 - o1).abs().max((d2 - o2).abs()),
            _ => {
                out.push(b);
                return;
            }
        };
        if err <= tol {
            out.push(b);
            return;
        }
        let seg_len = norm3(sub3(b, a));
        let Some(p) = project_onto_offset_pair(s1, o1, s2, o2, mid, seg_len.max(tol * 4.0)) else {
            out.push(b);
            return;
        };
        subdiv_offset(s1, o1, s2, o2, a, p, tol, depth + 1, out);
        subdiv_offset(s1, o1, s2, o2, p, b, tol, depth + 1, out);
    }
    for w in spine_pts.windows(2) {
        subdiv_offset(&s1, sg1 * radius, &s2, sg2 * radius, w[0], w[1], 0.002, 0, &mut refined);
    }

    // Check max sweep angle so we pick a single rational quadratic arc (<= 150 deg)
    // or a 2-span rational quadratic arc (> 150 deg).
    let mut rows = Vec::with_capacity(refined.len());
    let mut wrows = Vec::with_capacity(refined.len());
    let mut use_two_spans = false;
    let mut frames_data = Vec::with_capacity(refined.len());
    for &c in &refined {
        let (_, n1) = analytic_dist_normal(&s1, c).ok_or("blend n1")?;
        let (_, n2) = analytic_dist_normal(&s2, c).ok_or("blend n2")?;
        let u1 = scale3(n1, -sg1);
        let u2 = scale3(n2, -sg2);
        let cos_t = dot3(u1, u2).clamp(-1.0, 1.0);
        if cos_t < -0.86 {
            use_two_spans = true;
        }
        frames_data.push((c, u1, u2));
    }

    let add_arc = |c: [f64; 3], a: [f64; 3], b: [f64; 3], row: &mut Vec<[f64; 3]>, wrow: &mut Vec<f64>| -> Option<()> {
        let cos_h = ((1.0 + dot3(a, b).clamp(-1.0, 1.0)) * 0.5).max(0.0).sqrt();
        if !(cos_h > 1e-4 && cos_h.is_finite()) {
            return None;
        }
        let mid_raw = [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
        let mid_u = unit3(mid_raw, "arc mid").ok()?;
        let pole_dist = radius / cos_h;
        let p_mid = [c[0] + pole_dist * mid_u[0], c[1] + pole_dist * mid_u[1], c[2] + pole_dist * mid_u[2]];
        let p_end = [c[0] + radius * b[0], c[1] + radius * b[1], c[2] + radius * b[2]];
        row.push(p_mid);
        wrow.push(cos_h);
        row.push(p_end);
        wrow.push(1.0);
        Some(())
    };

    for (c, u1, u2) in frames_data {
        let mut row = Vec::new();
        let mut wrow = Vec::new();
        row.push([c[0] + radius * u1[0], c[1] + radius * u1[1], c[2] + radius * u1[2]]);
        wrow.push(1.0);
        if use_two_spans {
            let um = unit3([u1[0] + u2[0], u1[1] + u2[1], u1[2] + u2[2]], "blend mid").map_err(|e| e)?;
            add_arc(c, u1, um, &mut row, &mut wrow).ok_or("blend arc 1")?;
            add_arc(c, um, u2, &mut row, &mut wrow).ok_or("blend arc 2")?;
        } else {
            add_arc(c, u1, u2, &mut row, &mut wrow).ok_or("blend arc")?;
        }
        rows.push(row);
        wrows.push(wrow);
    }

    let nu = rows.len();
    let mut u_knots = Vec::with_capacity(nu + 2);
    u_knots.push(0.0);
    for i in 0..nu {
        u_knots.push(i as f64 / (nu - 1).max(1) as f64);
    }
    u_knots.push(1.0);
    let v_knots = if use_two_spans {
        vec![0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0]
    } else {
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]
    };
    let surf = spline_surface([1, 2], [u_knots, v_knots], &rows, Some(&wrows))?;
    Ok((surf, natural_reversed))
}

/// Subdivide sparse XT intersection-curve chart points onto the exact intersection of `(s1, s2)`
/// until every chord midpoint stays within `tol_mm` of both surfaces.
fn refine_intersection_points(s1: &BSurface, s2: &BSurface, pts: Vec<[f64; 3]>, tol_mm: f64) -> Vec<[f64; 3]> {
    const MAX_REFINED_POINTS: usize = 2048;
    const MAX_DEPTH: usize = 8;

    fn subdivide(
        s1: &BSurface,
        s2: &BSurface,
        a: [f64; 3],
        b: [f64; 3],
        tol_mm: f64,
        depth: usize,
        out: &mut Vec<[f64; 3]>,
    ) {
        if depth >= MAX_DEPTH || out.len() >= MAX_REFINED_POINTS {
            out.push(b);
            return;
        }
        let seg_len = norm3(sub3(b, a));
        let mid = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), 0.5 * (a[2] + b[2])];
        let err = match (analytic_dist_normal(s1, mid), analytic_dist_normal(s2, mid)) {
            (Some((d1, _)), Some((d2, _))) => d1.abs().max(d2.abs()),
            _ => {
                out.push(b);
                return;
            }
        };
        if err <= tol_mm {
            out.push(b);
            return;
        }
        let Some(proj) = project_onto_surface_pair(s1, s2, mid, seg_len.max(tol_mm * 4.0)) else {
            out.push(b);
            return;
        };
        subdivide(s1, s2, a, proj, tol_mm, depth + 1, out);
        subdivide(s1, s2, proj, b, tol_mm, depth + 1, out);
    }

    let Some(&first) = pts.first() else {
        return pts;
    };
    let mut out = Vec::with_capacity(pts.len());
    out.push(first);
    for w in pts.windows(2) {
        subdivide(s1, s2, w[0], w[1], tol_mm, 0, &mut out);
    }
    out
}

fn convert_intersection_polyline(model: &Model, c: &Node, len_scale: f64) -> std::result::Result<(BCurve, f64), String> {
    let ch = node_at(model, ptr_at(Some(c), 7)).ok_or("XT INTERSECTION curve missing CHART node")?;
    if ch.reals.len() < 7 {
        return Err("XT CHART node truncated".into());
    }
    let n = usize::try_from(read_exact_int(ch.reals[2], "XT CHART point count")?).map_err(|_| "XT CHART invalid point count")?;
    if n < 2 || n > MAX_SPLINE_POINTS {
        return Err("XT CHART point count out of range".into());
    }
    let needed = 7usize.checked_add(n.checked_mul(3).ok_or("XT CHART overflow")?).ok_or("XT CHART overflow")?;
    if ch.reals.len() < needed {
        return Err("XT CHART point array truncated".into());
    }
    let chordal_raw = ch.reals[3];
    let chordal_mm = if chordal_raw.is_finite() && chordal_raw != TextLexer::NULL_DOUBLE && chordal_raw > 0.0 {
        chordal_raw * len_scale
    } else {
        0.0
    };
    let mut raw_points = Vec::with_capacity(n);
    for i in 0..n {
        let p = read_point_mm(&ch.reals, 7 + 3 * i, len_scale).ok_or("XT CHART contains invalid point")?;
        raw_points.push(p);
    }

    // Refine sparse chart chords onto the exact intersection of the two underlying analytic
    // surfaces (ptrs[5], ptrs[6]) when both are available and supported.
    let mut dummy_warnings = Vec::new();
    let points = match (
        node_at(model, ptr_at(Some(c), 5)).and_then(|s| convert_surface(model, s, len_scale, &mut dummy_warnings).ok()),
        node_at(model, ptr_at(Some(c), 6)).and_then(|s| convert_surface(model, s, len_scale, &mut dummy_warnings).ok()),
    ) {
        (Some((s1, _)), Some((s2, _))) => refine_intersection_points(&s1, &s2, raw_points, DEFAULT_XT_TOL_MM * 0.5),
        _ => raw_points,
    };

    let m = points.len();
    let mut knots = Vec::with_capacity(m + 2);
    knots.push(0.0);
    for i in 0..m {
        knots.push(i as f64);
    }
    knots.push((m - 1) as f64);
    Ok((BCurve::Spline { knots, points }, chordal_mm))
}

fn curve_angle(frame: &Frame, rx: f64, ry: f64, p: [f64; 3]) -> f64 {
    let d = sub3(p, frame.origin);
    let u = dot3(d, frame.x_axis) / rx;
    let v = dot3(d, frame.y_axis) / ry;
    v.atan2(u)
}

fn vertex_point_mm(model: &Model, vtx: &Node, len_scale: f64) -> Option<[f64; 3]> {
    let pt = node_at(model, ptr_at(Some(vtx), VERT_POINT))?;
    read_point_mm(&pt.reals, 1, len_scale)
}

fn reverse_bound_uses(uses: &mut [(u32, bool)]) {
    uses.reverse();
    for (_, fwd) in uses {
        *fwd = !*fwd;
    }
}

struct SeamPlan {
    bottom_edge: i32,
    top_edge: i32,
    bottom_curve: i32,
    top_curve: i32,
    pb: [f64; 3],
    pt: [f64; 3],
    seam_dir: [f64; 3],
}

/// Add a wrapped angular interval `[lo, hi]` to `covered` (normalized into `[0, TAU)`).
fn push_wrapped_angle_interval(lo: f64, hi: f64, covered: &mut Vec<(f64, f64)>) {
    if !(lo.is_finite() && hi.is_finite()) {
        return;
    }
    let span = hi - lo;
    if span >= TAU {
        covered.push((0.0, TAU));
        return;
    }
    let a = lo.rem_euclid(TAU);
    let b = a + span.max(0.0);
    if b <= TAU {
        covered.push((a, b));
    } else {
        covered.push((a, TAU));
        covered.push((0.0, b - TAU));
    }
}

/// Record short angular sub-intervals connecting consecutive sampled 3D points on a periodic axis.
fn cover_polyline_angles(pts: &[[f64; 3]], theta: &dyn Fn([f64; 3]) -> f64, covered: &mut Vec<(f64, f64)>) {
    let half = 0.5 * TAU;
    for w in pts.windows(2) {
        let ta = theta(w[0]);
        let tb = theta(w[1]);
        if !(ta.is_finite() && tb.is_finite()) {
            continue;
        }
        let mut d = (tb - ta).rem_euclid(TAU);
        if d > half {
            d -= TAU;
        }
        let (lo, hi) = if d >= 0.0 { (ta, ta + d) } else { (ta + d, ta) };
        push_wrapped_angle_interval(lo, hi, covered);
    }
}

/// Find the midpoint of the largest uncovered gap in `[0, TAU)` outside `covered`.
fn largest_uncovered_angle(covered: &mut [(f64, f64)]) -> Option<f64> {
    if covered.is_empty() {
        return None;
    }
    covered.sort_by(|p, q| p.0.total_cmp(&q.0).then_with(|| p.1.total_cmp(&q.1)));
    let mut merged: Vec<(f64, f64)> = Vec::with_capacity(covered.len());
    for &(lo, hi) in covered.iter() {
        if let Some(last) = merged.last_mut()
            && lo <= last.1
        {
            last.1 = last.1.max(hi);
        } else {
            merged.push((lo, hi));
        }
    }
    let mut best = -1.0f64;
    let mut seam = 0.0f64;
    for k in 0..merged.len() {
        let end = merged[k].1;
        let next = if k + 1 < merged.len() { merged[k + 1].0 } else { merged[0].0 + TAU };
        if next - end > best {
            best = next - end;
            seam = 0.5 * (end + next);
        }
    }
    (best > 0.0).then_some(seam.rem_euclid(TAU))
}

fn plan_periodic_seam(
    model: &Model,
    fc: &Node,
    fins_of_edge: &BTreeMap<i32, Vec<&Node>>,
    len_scale: f64,
) -> Option<SeamPlan> {
    let s = node_at(model, ptr_at(Some(fc), FACE_SURF))?;
    if s.type_id != 51 && s.type_id != 52 {
        return None;
    }
    let xo = if s.type_id == 51 { 8 } else { 10 };
    if s.reals.len() < xo + 3 {
        return None;
    }
    let o = read_point_mm(&s.reals, 1, len_scale)?;
    let a = unit3(read_vec3(&s.reals, 4)?, "seam axis").ok()?;
    let x_raw = read_vec3(&s.reals, xo).unwrap_or_else(|| any_perp(a));
    let frame = make_frame(o, a, x_raw, "seam frame").ok()?;
    let theta = |p: [f64; 3]| -> f64 {
        let d = sub3(p, frame.origin);
        dot3(d, frame.y_axis).atan2(dot3(d, frame.x_axis))
    };
    let height = |p: [f64; 3]| -> f64 { dot3(sub3(p, frame.origin), a) };

    struct Rim {
        edge: i32,
        curve: i32,
        center: [f64; 3],
        radius: f64,
        h: f64,
    }
    let mut rims = Vec::new();
    let mut holes: Vec<(f64, f64)> = Vec::new();
    let mut covered: Vec<(f64, f64)> = Vec::new();
    let mut seen_loops = BTreeSet::new();
    let mut lp_idx = ptr_at(Some(fc), FACE_LOOPS);
    while lp_idx != 0 && seen_loops.insert(lp_idx) && seen_loops.len() <= MAX_BOUNDS {
        let Some(l_node) = node_at(model, lp_idx) else { break };
        if l_node.type_id != 15 {
            break;
        }
        let mut th = Vec::new();
        let mut loop_covered = Vec::new();
        let mut nf = 0usize;
        let mut ring_info: Option<(i32, i32, [f64; 3], f64)> = None;
        let mut seen_fins = BTreeSet::new();
        let mut fi = ptr_at(Some(l_node), LOOP_FIN);
        while fi != 0 && seen_fins.insert(fi) && nf <= MAX_LOOP {
            let Some(f_node) = node_at(model, fi) else { break };
            if f_node.type_id != 17 {
                break;
            }
            nf += 1;
            if let Some(v_node) = node_at(model, ptr_at(Some(f_node), FIN_VERTEX))
                && let Some(p) = vertex_point_mm(model, v_node, len_scale)
            {
                th.push(theta(p));
            }
            let fe = ptr_at(Some(f_node), FIN_EDGE);
            if let Some(e_node) = node_at(model, fe) {
                let ce = ptr_at(Some(e_node), EDGE_CURVE);
                let mut fin_curve_flip = false;
                let raw_c = if ce != 0 {
                    node_at(model, ce)
                } else {
                    fin_curve_flip = f_node.chars.first() == Some(&b'-');
                    node_at(model, ptr_at(Some(f_node), FIN_CURVE))
                };
                if let Some(raw_c) = raw_c {
                    let (c_node, trim_flip) = unwrap_trimmed_curve(model, raw_c);
                    let curve_flip = trim_flip != fin_curve_flip;
                    if c_node.type_id == 31
                        && c_node.reals.len() >= 11
                        && let Some(co) = read_point_mm(&c_node.reals, 1, len_scale)
                    {
                        ring_info = Some((fe, c_node.index, co, c_node.reals[10] * len_scale));
                    }
                    // Sample the actual edge curve so wide arcs spanning > 180 deg or crossing
                    // the default seam mark the true angular footprint of the hole loop.
                    let mut edge_pts: Vec<[f64; 3]> = Vec::new();
                    match c_node.type_id {
                        31 | 32 => {
                            let is_circle = c_node.type_id == 31;
                            let min_len = if is_circle { 11 } else { 12 };
                            if c_node.reals.len() >= min_len
                                && let Some(co) = read_point_mm(&c_node.reals, 1, len_scale)
                                && let Some(cz) = read_vec3(&c_node.reals, 4)
                                && let Ok(cf) = make_frame(co, cz, read_vec3(&c_node.reals, 7).unwrap_or_else(|| any_perp(cz)), "seam arc")
                            {
                                let rx = c_node.reals[10] * len_scale;
                                let ry = if is_circle { rx } else { c_node.reals[11] * len_scale };
                                if rx.is_finite() && ry.is_finite() && rx > 0.0 && ry > 0.0 {
                                    let (mut sv, mut ev) = (None, None);
                                    if let Some(fins) = fins_of_edge.get(&fe) {
                                        for &ef in fins {
                                            let Some(vtx) = node_at(model, ptr_at(Some(ef), FIN_VERTEX)) else { continue };
                                            if ef.chars.first() == Some(&b'+') {
                                                sv = Some(vtx);
                                            } else {
                                                ev = Some(vtx);
                                            }
                                        }
                                    }
                                    if let (Some(svn), Some(evn)) = (sv, ev)
                                        && svn.index != evn.index
                                        && let (Some(ps), Some(pe)) = (vertex_point_mm(model, svn, len_scale), vertex_point_mm(model, evn, len_scale))
                                    {
                                        let t_s = curve_angle(&cf, rx, ry, ps);
                                        let t_e = curve_angle(&cf, rx, ry, pe);
                                        let with_curve = (c_node.chars.first() == Some(&b'-')) != curve_flip;
                                        let (t0, mut t1) = if with_curve { (t_s, t_e) } else { (t_e, t_s) };
                                        while t1 <= t0 {
                                            t1 += TAU;
                                        }
                                        let n_seg = (((t1 - t0) / (std::f64::consts::PI / 16.0)).ceil() as usize).clamp(2, 64);
                                        edge_pts.reserve(n_seg + 1);
                                        for k in 0..=n_seg {
                                            let t = t0 + (t1 - t0) * (k as f64 / n_seg as f64);
                                            let (st, ct) = t.sin_cos();
                                            edge_pts.push([
                                                cf.origin[0] + rx * ct * cf.x_axis[0] + ry * st * cf.y_axis[0],
                                                cf.origin[1] + rx * ct * cf.x_axis[1] + ry * st * cf.y_axis[1],
                                                cf.origin[2] + rx * ct * cf.x_axis[2] + ry * st * cf.y_axis[2],
                                            ]);
                                        }
                                    }
                                }
                            }
                        }
                        30 => {
                            if let Some(fins) = fins_of_edge.get(&fe) {
                                let (mut sv, mut ev) = (None, None);
                                for &ef in fins {
                                    let Some(vtx) = node_at(model, ptr_at(Some(ef), FIN_VERTEX)) else { continue };
                                    if ef.chars.first() == Some(&b'+') {
                                        sv = Some(vtx);
                                    } else {
                                        ev = Some(vtx);
                                    }
                                }
                                if let (Some(svn), Some(evn)) = (sv, ev)
                                    && let (Some(ps), Some(pe)) = (vertex_point_mm(model, svn, len_scale), vertex_point_mm(model, evn, len_scale))
                                {
                                    for k in 0..=4 {
                                        let u = k as f64 / 4.0;
                                        edge_pts.push([
                                            ps[0] + (pe[0] - ps[0]) * u,
                                            ps[1] + (pe[1] - ps[1]) * u,
                                            ps[2] + (pe[2] - ps[2]) * u,
                                        ]);
                                    }
                                }
                            }
                        }
                        34 | 137 | 37 | 38 => {
                            let curve = match c_node.type_id {
                                34 | 137 => convert_sp_curve(model, c_node, len_scale).ok().map(|(c, _)| c),
                                37 | 38 => convert_intersection_polyline(model, c_node, len_scale).ok().map(|(c, _)| c),
                                _ => None,
                            };
                            if let Some(BCurve::Spline { points, .. }) = curve {
                                if th.is_empty() {
                                    for &p in &points {
                                        th.push(theta(p));
                                    }
                                }
                                edge_pts = points;
                            }
                        }
                        _ => {}
                    }
                    if edge_pts.len() >= 2 {
                        cover_polyline_angles(&edge_pts, &theta, &mut loop_covered);
                    }
                }
            }
            fi = ptr_at(Some(f_node), FIN_NEXT);
        }

        if nf == 1 && th.is_empty() {
            if let Some((edge, curve, center, radius)) = ring_info {
                rims.push(Rim { edge, curve, center, radius, h: height(center) });
            }
        } else if !loop_covered.is_empty() {
            covered.extend(loop_covered);
        } else if th.len() >= 2 {
            th.sort_by(f64::total_cmp);
            let Some(&last) = th.last() else { continue };
            let mut gap = th[0] + TAU - last;
            let mut at = th.len() - 1;
            for k in 0..th.len() - 1 {
                if th[k + 1] - th[k] > gap {
                    gap = th[k + 1] - th[k];
                    at = k;
                }
            }
            let lo = th[(at + 1) % th.len()];
            let mut hi = th[at];
            if hi < lo {
                hi += TAU;
            }
            holes.push((lo, hi));
        }
        lp_idx = ptr_at(Some(l_node), LOOP_NEXT);
    }

    if rims.len() != 2 || (holes.is_empty() && covered.is_empty()) {
        return None;
    }
    for (lo, hi) in holes {
        push_wrapped_angle_interval(lo, hi, &mut covered);
    }
    let seam = largest_uncovered_angle(&mut covered)?;
    let seam_dir = [
        seam.cos() * frame.x_axis[0] + seam.sin() * frame.y_axis[0],
        seam.cos() * frame.x_axis[1] + seam.sin() * frame.y_axis[1],
        seam.cos() * frame.x_axis[2] + seam.sin() * frame.y_axis[2],
    ];
    if rims[0].h > rims[1].h {
        rims.swap(0, 1);
    }
    let pb = [
        rims[0].center[0] + rims[0].radius * seam_dir[0],
        rims[0].center[1] + rims[0].radius * seam_dir[1],
        rims[0].center[2] + rims[0].radius * seam_dir[2],
    ];
    let pt = [
        rims[1].center[0] + rims[1].radius * seam_dir[0],
        rims[1].center[1] + rims[1].radius * seam_dir[1],
        rims[1].center[2] + rims[1].radius * seam_dir[2],
    ];
    Some(SeamPlan {
        bottom_edge: rims[0].edge,
        top_edge: rims[1].edge,
        bottom_curve: rims[0].curve,
        top_curve: rims[1].curve,
        pb,
        pt,
        seam_dir,
    })
}

struct EdgeInfo {
    id: u32,
    /// True when the stored record edge runs opposite the XT edge traversal (`sv -> ev`).
    flipped: bool,
    /// Recorded chordal approximation error (mm) for intersection-curve polylines.
    chordal_mm: f64,
    /// Seam vertex id for synthesized full-circle/ellipse ring edges.
    ring_vtx: Option<u32>,
}

fn assemble_region(
    model: &Model,
    region_id: i32,
    faces_in_region: &[&Node],
    fins_of_edge: &BTreeMap<i32, Vec<&Node>>,
    len_scale: f64,
    warnings: &mut Vec<String>,
) -> std::result::Result<(solidcore_step::assembly::Solid, bool), String> {
    let mut asm = Assembly::new(DEFAULT_XT_TOL_MM, Some(import_trims())).anchoring_lines();
    let mut vtx_map: HashMap<i32, u32> = HashMap::new();
    let mut edge_map: HashMap<i32, EdgeInfo> = HashMap::new();
    let mut face_entries: Vec<(u32, bool)> = Vec::new();
    let mut edge_use_counts: BTreeMap<i32, usize> = BTreeMap::new();
    let mut approx_count: usize = 0;
    let mut worst_chordal: f64 = 0.0;
    let mut skipped_faces: usize = 0;

    // Pre-plan seams for periodic cylinder/cone faces carrying holes (NOTES.md rule 7).
    let mut seam_plans: HashMap<i32, SeamPlan> = HashMap::new();
    let mut circle_ref_override: HashMap<i32, [f64; 3]> = HashMap::new();
    let mut ring_point_override: HashMap<i32, [f64; 3]> = HashMap::new();
    for &fc in faces_in_region {
        if let Some(plan) = plan_periodic_seam(model, fc, fins_of_edge, len_scale) {
            circle_ref_override.insert(plan.bottom_curve, plan.seam_dir);
            circle_ref_override.insert(plan.top_curve, plan.seam_dir);
            ring_point_override.entry(plan.bottom_edge).or_insert(plan.pb);
            ring_point_override.entry(plan.top_edge).or_insert(plan.pt);
            seam_plans.insert(fc.index, plan);
        }
    }

    let get_or_add_vtx = |asm: &mut Assembly<'_>, vtx_map: &mut HashMap<i32, u32>, v_node: &Node| -> std::result::Result<u32, String> {
        if let Some(&id) = vtx_map.get(&v_node.index) {
            return Ok(id);
        }
        let p = vertex_point_mm(model, v_node, len_scale).ok_or_else(|| format!("XT vertex #{} has no valid point", v_node.index))?;
        let id = asm.add_vertex(p)?;
        vtx_map.insert(v_node.index, id);
        Ok(id)
    };

    let get_or_add_edge = |asm: &mut Assembly<'_>,
                           vtx_map: &mut HashMap<i32, u32>,
                           edge_map: &mut HashMap<i32, EdgeInfo>,
                           e_idx: i32,
                           approx_count: &mut usize,
                           worst_chordal: &mut f64|
     -> std::result::Result<(u32, bool, f64, Option<u32>), String> {
        if let Some(info) = edge_map.get(&e_idx) {
            return Ok((info.id, info.flipped, info.chordal_mm, info.ring_vtx));
        }
        let e_node = node_at(model, e_idx).ok_or_else(|| format!("missing XT edge #{e_idx}"))?;
        let mut raw_curve = node_at(model, ptr_at(Some(e_node), EDGE_CURVE));
        let mut fin_curve_flip = false;
        if raw_curve.is_none()
            && let Some(fins) = fins_of_edge.get(&e_idx)
        {
            for &fn_node in fins {
                if let Some(fc_node) = node_at(model, ptr_at(Some(fn_node), FIN_CURVE)) {
                    raw_curve = Some(fc_node);
                    fin_curve_flip = fn_node.chars.first() == Some(&b'-');
                    break;
                }
            }
        }
        let raw_curve = raw_curve.ok_or_else(|| format!("XT edge #{e_idx} missing curve"))?;
        let (c_node, trim_flip) = unwrap_trimmed_curve(model, raw_curve);
        let curve_flip = trim_flip != fin_curve_flip;

        let mut sv_node: Option<&Node> = None;
        let mut ev_node: Option<&Node> = None;
        if let Some(fins) = fins_of_edge.get(&e_idx) {
            for &fn_node in fins {
                let Some(vtx) = node_at(model, ptr_at(Some(fn_node), FIN_VERTEX)) else {
                    continue;
                };
                if fn_node.chars.first() == Some(&b'+') {
                    sv_node = Some(vtx);
                } else {
                    ev_node = Some(vtx);
                }
            }
        }
        if sv_node.is_none() {
            sv_node = ev_node;
        }
        if ev_node.is_none() {
            ev_node = sv_node;
        }

        let origin = u64::try_from(e_idx.max(0)).unwrap_or(0);
        let (id, flipped, chordal_mm, ring_vtx) = match c_node.type_id {
            30 if c_node.reals.len() >= 7 => {
                let (Some(svn), Some(evn)) = (sv_node, ev_node) else {
                    return Err(format!("XT line edge #{e_idx} missing vertices"));
                };
                let sv = get_or_add_vtx(asm, vtx_map, svn)?;
                let ev = get_or_add_vtx(asm, vtx_map, evn)?;
                let p_s = asm.vertex_point(sv).ok_or("missing start vertex")?;
                let p_e = asm.vertex_point(ev).ok_or("missing end vertex")?;
                if sv == ev || norm3(sub3(p_e, p_s)) <= MIN_TOLERANCE {
                    let p0 = read_point_mm(&c_node.reals, 1, len_scale).ok_or("XT LINE bad origin")?;
                    let dir = unit3(read_vec3(&c_node.reals, 4).ok_or("XT LINE bad dir")?, "XT LINE")?;
                    let curve = BCurve::Line { start: p0, end: [p0[0] + dir[0], p0[1] + dir[1], p0[2] + dir[2]] };
                    let (id, along) = asm.add_edge_on(origin, curve, [sv, ev])?;
                    (id, !along, 0.0, None)
                } else {
                    let curve = BCurve::Line { start: p_s, end: p_e };
                    let (id, along) = asm.add_edge(origin, curve, [0.0, 1.0], [sv, ev])?;
                    (id, !along, 0.0, None)
                }
            }
            31 | 32 => {
                let r = &c_node.reals;
                let is_circle = c_node.type_id == 31;
                if (is_circle && r.len() < 11) || (!is_circle && r.len() < 12) {
                    return Err(format!("XT conic curve #{} truncated", c_node.index));
                }
                let o = read_point_mm(r, 1, len_scale).ok_or("XT conic bad origin")?;
                let z = read_vec3(r, 4).ok_or("XT conic bad axis")?;
                let x = if is_circle {
                    circle_ref_override.get(&c_node.index).copied().or_else(|| read_vec3(r, 7))
                } else {
                    read_vec3(r, 7)
                }
                .unwrap_or_else(|| any_perp(z));
                let frame = make_frame(o, z, x, "XT conic")?;
                let rx = r[10] * len_scale;
                let ry = if is_circle { rx } else { r[11] * len_scale };
                if !(rx.is_finite() && ry.is_finite() && rx > 0.0 && ry > 0.0) {
                    return Err(format!("XT conic #{} invalid radius", c_node.index));
                }
                let curve = if is_circle { BCurve::Circle { frame: frame.clone(), radius: rx } } else { BCurve::Ellipse { frame: frame.clone(), radii: [rx, ry] } };

                match (sv_node, ev_node) {
                    (None, None) => {
                        let p0 = ring_point_override.get(&e_idx).copied().unwrap_or([
                            frame.origin[0] + rx * frame.x_axis[0],
                            frame.origin[1] + rx * frame.x_axis[1],
                            frame.origin[2] + rx * frame.x_axis[2],
                        ]);
                        let v0 = asm.add_vertex(p0)?;
                        let (id, along) = asm.add_edge(origin, curve, [0.0, TAU], [v0, v0])?;
                        (id, !along, 0.0, Some(v0))
                    }
                    (Some(svn), Some(evn)) if svn.index == evn.index => {
                        let v0 = get_or_add_vtx(asm, vtx_map, svn)?;
                        let p0 = asm.vertex_point(v0).ok_or("missing ring vertex")?;
                        let t0 = curve_angle(&frame, rx, ry, p0);
                        let (id, along) = asm.add_edge(origin, curve, [t0, t0 + TAU], [v0, v0])?;
                        (id, !along, 0.0, Some(v0))
                    }
                    (Some(svn), Some(evn)) => {
                        let sv = get_or_add_vtx(asm, vtx_map, svn)?;
                        let ev = get_or_add_vtx(asm, vtx_map, evn)?;
                        let ps = asm.vertex_point(sv).ok_or("missing arc start")?;
                        let pe = asm.vertex_point(ev).ok_or("missing arc end")?;
                        let t_s = curve_angle(&frame, rx, ry, ps);
                        let t_e = curve_angle(&frame, rx, ry, pe);
                        // XT rule: curve sense '-' runs with increasing parameter, '+' runs against.
                        let with_curve = (c_node.chars.first() == Some(&b'-')) != curve_flip;
                        if with_curve {
                            let mut hi = t_e;
                            while hi <= t_s {
                                hi += TAU;
                            }
                            let (id, along) = asm.add_edge(origin, curve, [t_s, hi], [sv, ev])?;
                            (id, !along, 0.0, None)
                        } else {
                            let mut hi = t_s;
                            while hi <= t_e {
                                hi += TAU;
                            }
                            let (id, along) = asm.add_edge(origin, curve, [t_e, hi], [ev, sv])?;
                            (id, along, 0.0, None)
                        }
                    }
                    _ => return Err(format!("XT conic edge #{e_idx} has incomplete endpoints")),
                }
            }
            33 | 134 => {
                let (Some(svn), Some(evn)) = (sv_node, ev_node) else {
                    return Err(format!("XT B_CURVE edge #{e_idx} missing vertices"));
                };
                let sv = get_or_add_vtx(asm, vtx_map, svn)?;
                let ev = get_or_add_vtx(asm, vtx_map, evn)?;
                let curve = convert_bspline_curve(model, c_node, len_scale)?;
                // Trim the spline to where the edge's vertices lie on it (e.g. partial helix/thread).
                let with_curve = (c_node.chars.first() == Some(&b'-')) != curve_flip;
                let (id, along) = if with_curve {
                    asm.add_edge_on(origin, curve, [sv, ev])?
                } else {
                    let (id, along) = asm.add_edge_on(origin, curve, [ev, sv])?;
                    (id, !along)
                };
                (id, !along, 0.0, None)
            }
            34 | 137 => {
                let (mut curve, _) = convert_sp_curve(model, c_node, len_scale)?;
                match (sv_node, ev_node) {
                    (None, None) => {
                        let BCurve::Spline { ref knots, ref mut points } = curve else {
                            return Err(format!("XT SP_CURVE ring edge #{e_idx} expected spline curve"));
                        };
                        let (Some(first), Some(last), Some(&t0), Some(&t1)) = (points.first().copied(), points.last().copied(), knots.first(), knots.last()) else {
                            return Err(format!("XT SP_CURVE ring edge #{e_idx} empty spline curve"));
                        };
                        let gap = norm3(sub3(last, first));
                        if gap > 0.1 {
                            return Err(format!("XT SP_CURVE ring edge #{e_idx} curve is not closed (gap {gap:.4} mm)"));
                        }
                        if let Some(l) = points.last_mut() {
                            *l = first;
                        }
                        let v0 = asm.add_vertex(first)?;
                        let (id, along) = asm.add_edge(origin, curve, [t0, t1], [v0, v0])?;
                        (id, !along, 0.0, Some(v0))
                    }
                    (Some(svn), Some(evn)) => {
                        let sv = get_or_add_vtx(asm, vtx_map, svn)?;
                        let ev = get_or_add_vtx(asm, vtx_map, evn)?;
                        let (id, along) = asm.add_edge_on(origin, curve, [sv, ev])?;
                        (id, !along, 0.0, None)
                    }
                    _ => return Err(format!("XT SP_CURVE edge #{e_idx} missing vertices")),
                }
            }
            37 | 38 => {
                let (mut curve, chordal_mm) = convert_intersection_polyline(model, c_node, len_scale)?;
                *approx_count += 1;
                if chordal_mm > *worst_chordal {
                    *worst_chordal = chordal_mm;
                }
                match (sv_node, ev_node) {
                    (None, None) => {
                        let BCurve::Spline { ref knots, ref mut points } = curve else {
                            return Err(format!("XT INTERSECTION ring edge #{e_idx} expected spline curve"));
                        };
                        let (Some(first), Some(last), Some(&t0), Some(&t1)) = (points.first().copied(), points.last().copied(), knots.first(), knots.last()) else {
                            return Err(format!("XT INTERSECTION ring edge #{e_idx} empty spline curve"));
                        };
                        let gap = norm3(sub3(last, first));
                        if gap > 0.1 {
                            return Err(format!("XT INTERSECTION ring edge #{e_idx} curve is not closed (gap {gap:.4} mm)"));
                        }
                        if let Some(l) = points.last_mut() {
                            *l = first;
                        }
                        let v0 = asm.add_vertex(first)?;
                        let (id, along) = asm.add_edge(origin, curve, [t0, t1], [v0, v0])?;
                        (id, !along, chordal_mm, Some(v0))
                    }
                    (Some(svn), Some(evn)) => {
                        let sv = get_or_add_vtx(asm, vtx_map, svn)?;
                        let ev = get_or_add_vtx(asm, vtx_map, evn)?;
                        let (id, along) = asm.add_edge_on(origin, curve, [sv, ev])?;
                        (id, !along, chordal_mm, None)
                    }
                    _ => return Err(format!("XT INTERSECTION edge #{e_idx} missing vertices")),
                }
            }
            other => return Err(format!("unsupported XT curve type {other}")),
        };

        edge_map.insert(e_idx, EdgeInfo { id, flipped, chordal_mm, ring_vtx });
        Ok((id, flipped, chordal_mm, ring_vtx))
    };

    for &fc in faces_in_region {
        let Some(surf_node) = node_at(model, ptr_at(Some(fc), FACE_SURF)) else {
            skipped_faces += 1;
            continue;
        };
        let (mut surface, surf_reversed) = if surf_node.type_id == 56 {
            // Collect all vertex positions bounding this blend face so offset signs are exact.
            let mut face_pts_mm = Vec::new();
            let mut seen_l = BTreeSet::new();
            let mut lpi = ptr_at(Some(fc), FACE_LOOPS);
            while lpi != 0 && seen_l.insert(lpi) && seen_l.len() <= MAX_BOUNDS {
                let Some(ln) = node_at(model, lpi) else { break };
                if ln.type_id != 15 { break; }
                let mut seen_f = BTreeSet::new();
                let mut fii = ptr_at(Some(ln), LOOP_FIN);
                while fii != 0 && seen_f.insert(fii) && seen_f.len() <= MAX_LOOP {
                    let Some(fn_n) = node_at(model, fii) else { break };
                    if fn_n.type_id != 17 { break; }
                    if let Some(vn) = node_at(model, ptr_at(Some(fn_n), FIN_VERTEX))
                        && let Some(p) = vertex_point_mm(model, vn, len_scale)
                    {
                        face_pts_mm.push(p);
                    }
                    fii = ptr_at(Some(fn_n), FIN_NEXT);
                }
                lpi = ptr_at(Some(ln), LOOP_NEXT);
            }
            match convert_blended_edge_surface(model, surf_node, &face_pts_mm, len_scale) {
                Ok(pair) => pair,
                Err(e) => {
                    warnings.push(format!("XT face #{}: {e}", fc.index));
                    skipped_faces += 1;
                    continue;
                }
            }
        } else {
            match convert_surface(model, surf_node, len_scale, warnings) {
                Ok(pair) => pair,
                Err(e) => {
                    warnings.push(format!("XT face #{}: {e}", fc.index));
                    skipped_faces += 1;
                    continue;
                }
            }
        };
        let seam_plan = seam_plans.get(&fc.index);
        if let Some(plan) = seam_plan {
            match &mut surface {
                BSurface::Cylinder { frame, .. } | BSurface::Cone { frame, .. } => {
                    let z = cross3(frame.x_axis, frame.y_axis);
                    if let Ok(aligned) = make_frame(frame.origin, z, plan.seam_dir, "aligned seam") {
                        *frame = aligned;
                    }
                }
                _ => {}
            }
        }
        // STEP/record face sense: face normal relative to surface natural normal (XOR).
        let face_plus = fc.chars.first().is_none_or(|&b| b == b'+');
        let sense = face_plus != surf_reversed;

        let eff_plane_normal = match &surface {
            BSurface::Plane { u_axis, v_axis, .. } => {
                let n = cross3(*u_axis, *v_axis);
                Some(if sense { n } else { scale3(n, -1.0) })
            }
            _ => None,
        };

        struct XtLoop {
            uses: Vec<(u32, bool)>,
            pts: Vec<[f64; 3]>,
            ring_axis: Option<[f64; 3]>,
            ring_edge: i32,
            ring_vtx: Option<u32>,
            ext: f64,
            max_chordal: f64,
        }

        let mut loops: Vec<XtLoop> = Vec::new();
        let mut seen_loops = BTreeSet::new();
        let mut lp_idx = ptr_at(Some(fc), FACE_LOOPS);
        let mut face_bad = false;
        let mut cur_face_edges: BTreeMap<i32, usize> = BTreeMap::new();

        while lp_idx != 0 {
            if loops.len() >= MAX_BOUNDS || !seen_loops.insert(lp_idx) {
                break;
            }
            let Some(l_node) = node_at(model, lp_idx) else {
                break;
            };
            if l_node.type_id != 15 {
                break;
            }

            let mut uses = Vec::new();
            let mut pts = Vec::new();
            let mut ring_axis: Option<[f64; 3]> = None;
            let mut ring_edge: i32 = 0;
            let mut ring_vtx: Option<u32> = None;
            let mut mn = [f64::INFINITY; 3];
            let mut mx = [f64::NEG_INFINITY; 3];
            let mut grow = |p: [f64; 3]| {
                for k in 0..3 {
                    mn[k] = mn[k].min(p[k]);
                    mx[k] = mx[k].max(p[k]);
                }
            };
            let mut max_chordal = 0.0f64;
            let mut seen_fins = BTreeSet::new();
            let mut fi = ptr_at(Some(l_node), LOOP_FIN);

            while fi != 0 {
                if uses.len() >= MAX_LOOP || !seen_fins.insert(fi) {
                    break;
                }
                let Some(f_node) = node_at(model, fi) else {
                    break;
                };
                if f_node.type_id != 17 {
                    break;
                }
                let fe = ptr_at(Some(f_node), FIN_EDGE);
                let (edge_id, edge_flipped, chordal, rv) =
                    match get_or_add_edge(&mut asm, &mut vtx_map, &mut edge_map, fe, &mut approx_count, &mut worst_chordal) {
                        Ok(v) => v,
                        Err(e) => {
                            warnings.push(format!("XT face #{}: {e}", fc.index));
                            face_bad = true;
                            break;
                        }
                    };
                max_chordal = max_chordal.max(chordal);
                let fin_fwd = f_node.chars.first() == Some(&b'+');
                uses.push((edge_id, fin_fwd != edge_flipped));
                *cur_face_edges.entry(fe).or_insert(0) += 1;

                if let Some(v_node) = node_at(model, ptr_at(Some(f_node), FIN_VERTEX))
                    && let Some(p) = vertex_point_mm(model, v_node, len_scale)
                {
                    grow(p);
                    pts.push(p);
                } else if let Some(e_node) = node_at(model, fe)
                    && let Some(c_node) = node_at(model, ptr_at(Some(e_node), EDGE_CURVE))
                    && ((c_node.type_id == 31 && c_node.reals.len() >= 11) || (c_node.type_id == 32 && c_node.reals.len() >= 12))
                    && let Some(o) = read_point_mm(&c_node.reals, 1, len_scale)
                    && let Some(ax) = read_vec3(&c_node.reals, 4)
                {
                    let rad = if c_node.type_id == 31 {
                        c_node.reals[10] * len_scale
                    } else {
                        c_node.reals[10].max(c_node.reals[11]) * len_scale
                    };
                    grow([o[0] - rad, o[1] - rad, o[2] - rad]);
                    grow([o[0] + rad, o[1] + rad, o[2] + rad]);
                    ring_axis = Some(ax);
                    ring_edge = fe;
                    ring_vtx = rv;
                }

                fi = ptr_at(Some(f_node), FIN_NEXT);
            }

            if face_bad {
                break;
            }
            if uses.len() != 1 {
                ring_axis = None;
                ring_edge = 0;
                ring_vtx = None;
            }
            let mut ext = 0.0f64;
            for k in 0..3 {
                if mx[k] > mn[k] {
                    ext = ext.max(mx[k] - mn[k]);
                }
            }
            if !uses.is_empty() {
                loops.push(XtLoop { uses, pts, ring_axis, ring_edge, ring_vtx, ext, max_chordal });
            }
            lp_idx = ptr_at(Some(l_node), LOOP_NEXT);
        }

        if face_bad || loops.is_empty() {
            skipped_faces += 1;
            continue;
        }

        // Choose outer loop (NOTES.md rule 5).
        let mut outer = 0usize;
        for i in 1..loops.len() {
            if loops[i].ext > loops[outer].ext {
                outer = i;
            }
        }
        if eff_plane_normal.is_none() {
            let mut best_ring: Option<usize> = None;
            for (i, lo) in loops.iter().enumerate() {
                if lo.ring_axis.is_some() && best_ring.is_none_or(|b| lo.ext > loops[b].ext) {
                    best_ring = Some(i);
                }
            }
            if let Some(b) = best_ring {
                outer = b;
            }
        }

        // Orient loops relative to face normal (NOTES.md rule 2), then convert to
        // surface natural normal as required by Assembly::add_face.
        let mut bounds = Vec::with_capacity(loops.len());
        let mut max_face_chordal = 0.0f64;
        let mut rim_info: [Option<(u32, u32, [f64; 3], bool)>; 2] = [None, None];

        for (i, mut lo) in loops.into_iter().enumerate() {
            if let Some(plan) = seam_plan
                && lo.ring_axis.is_some()
                && (lo.ring_edge == plan.bottom_edge || lo.ring_edge == plan.top_edge)
                && let Some(ax) = lo.ring_axis
                && let Some(rv) = lo.ring_vtx
                && let Some(&(ec_id, _)) = lo.uses.first()
            {
                let slot = usize::from(lo.ring_edge != plan.bottom_edge);
                let edge_flipped = edge_map.get(&lo.ring_edge).is_some_and(|e| e.flipped);
                rim_info[slot] = Some((ec_id, rv, ax, edge_flipped));
                continue;
            }

            let is_outer = seam_plan.is_none() && i == outer;
            let reverse_for_face = if let (Some(eff), Some(r_ax)) = (eff_plane_normal, lo.ring_axis) {
                let d = dot3(r_ax, eff);
                let want_along = if is_outer { d > 0.0 } else { d < 0.0 };
                lo.uses.first().is_some_and(|&(_, fwd)| fwd != want_along)
            } else if let Some(eff) = eff_plane_normal
                && lo.pts.len() >= 3
            {
                let mut n = [0.0; 3];
                let m = lo.pts.len();
                for k in 0..m {
                    let a = lo.pts[k];
                    let b = lo.pts[(k + 1) % m];
                    n[0] += (a[1] - b[1]) * (a[2] + b[2]);
                    n[1] += (a[2] - b[2]) * (a[0] + b[0]);
                    n[2] += (a[0] - b[0]) * (a[1] + b[1]);
                }
                let d = dot3(n, eff);
                if is_outer { d < 0.0 } else { d > 0.0 }
            } else {
                lo.ring_axis.is_none()
            };

            if reverse_for_face {
                reverse_bound_uses(&mut lo.uses);
            }
            if !sense {
                reverse_bound_uses(&mut lo.uses);
            }
            max_face_chordal = max_face_chordal.max(lo.max_chordal);
            bounds.push(Bound::Edges(lo.uses));
        }

        let final_outer = if let (Some(plan), Some((ec_b, vb, ax_b, flip_b)), Some((ec_t, vt, ax_t, flip_t))) = (seam_plan, rim_info[0], rim_info[1]) {
            let surf_z = match &surface {
                BSurface::Cylinder { frame, .. } | BSurface::Cone { frame, .. } => cross3(frame.x_axis, frame.y_axis),
                _ => [0.0, 0.0, 1.0],
            };
            // In surface natural-normal coordinates, bottom rim runs +theta and top rim runs -theta.
            let dir_b = (dot3(ax_b, surf_z) >= 0.0) != flip_b;
            let dir_t = (dot3(ax_t, surf_z) < 0.0) != flip_t;
            let seam_curve = BCurve::Line { start: plan.pb, end: plan.pt };
            let seam_origin = u64::try_from(fc.index.max(0)).unwrap_or(0).saturating_add(1_000_000);
            match asm.add_edge(seam_origin, seam_curve, [0.0, 1.0], [vb, vt]) {
                Ok((seam_id, seam_along)) => {
                    let outer_idx = bounds.len();
                    bounds.push(Bound::Edges(vec![(ec_b, dir_b), (seam_id, seam_along), (ec_t, dir_t), (seam_id, !seam_along)]));
                    Some(outer_idx)
                }
                Err(e) => {
                    warnings.push(format!("XT face #{}: seam edge failed: {e}", fc.index));
                    face_bad = true;
                    None
                }
            }
        } else {
            Some(outer)
        };

        if face_bad || bounds.is_empty() {
            skipped_faces += 1;
            continue;
        }

        if max_face_chordal > MAX_TOLERANCE {
            warnings.push(format!("XT face #{}: intersection curve chart chordal bound {max_face_chordal:.4} mm exceeds {MAX_TOLERANCE} mm", fc.index));
        }

        let origin = u64::try_from(fc.index.max(0)).unwrap_or(0);
        match asm.add_face(origin, surface, bounds, final_outer, sense) {
            Ok(fid) => {
                face_entries.push((fid, sense));
                for (e, c) in cur_face_edges {
                    *edge_use_counts.entry(e).or_insert(0) += c;
                }
            }
            Err(e) => {
                warnings.push(format!("XT face #{}: {e}", fc.index));
                skipped_faces += 1;
            }
        }
    }

    if face_entries.is_empty() {
        return Err(format!("XT region {region_id}: no valid faces could be assembled"));
    }

    if approx_count > 0 {
        warnings.push(format!(
            "XT region {region_id}: {approx_count} intersection curve(s) approximated by chart polyline (max error {worst_chordal:.4} mm)"
        ));
    }
    if skipped_faces > 0 {
        warnings.push(format!("XT region {region_id}: skipped {skipped_faces} face(s)"));
    }

    let closed = skipped_faces == 0 && edge_use_counts.values().all(|&c| c == 2);
    let kind = if closed { Kind::Solid } else { Kind::Model };
    let item = u64::try_from(region_id.max(0)).unwrap_or(0).saturating_add(1);
    let solid = asm.finish(item, format!("Region {item}"), vec![face_entries], kind)?;
    warnings.extend(solid.notes.iter().cloned());
    Ok((solid, !closed))
}

/// Convert raw Parasolid XT text bytes into [`ImportRecords`] (no intermediate STEP text).
pub fn xt_to_records(bytes: &[u8], unit: XtUnit) -> Result<(ImportRecords, String)> {
    if bytes.is_empty() {
        return Err(KernelError::Invalid("XT file is empty".into()));
    }
    let model = xt::read_text_transmit(bytes).map_err(KernelError::Invalid)?;
    if let Some(err) = &model.error {
        return Err(KernelError::Invalid(err.clone()));
    }
    if !model.reached_terminator {
        return Err(KernelError::Invalid("XT stream ended before terminator".into()));
    }

    let len_scale = unit.to_mm();
    let mut fins_of_edge: BTreeMap<i32, Vec<&Node>> = BTreeMap::new();
    for n in &model.nodes {
        if n.type_id == 17 {
            let e = ptr_at(Some(n), FIN_EDGE);
            if e != 0 {
                fins_of_edge.entry(e).or_default().push(n);
            }
        }
    }

    let mut faces_by_region: BTreeMap<i32, Vec<&Node>> = BTreeMap::new();
    let mut total_faces = 0usize;
    for fc in &model.nodes {
        if fc.type_id != 14 {
            continue;
        }
        total_faces += 1;
        if total_faces > MAX_FACES {
            return Err(KernelError::Invalid(format!("XT file exceeds maximum face count ({MAX_FACES})")));
        }
        let mut region = 0;
        if let Some(sh) = node_at(&model, ptr_at(Some(fc), FACE_SHELL))
            && sh.type_id == 13
        {
            region = ptr_at(Some(sh), SHELL_REGION);
        }
        faces_by_region.entry(region).or_default().push(fc);
    }

    if faces_by_region.is_empty() {
        return Err(KernelError::Invalid("XT file contains no faces".into()));
    }

    let mut warnings = Vec::new();
    for (&type_id, msg) in &model.schema_mismatch {
        warnings.push(format!("XT schema mismatch on node type {type_id}: {msg}"));
    }
    let mut bodies = Vec::new();
    let mut body_indices = Vec::new();

    for (&region_id, faces) in &faces_by_region {
        match assemble_region(&model, region_id, faces, &fins_of_edge, len_scale, &mut warnings) {
            Ok((solid, is_sheet)) => {
                let idx = bodies.len();
                let name = if faces_by_region.len() == 1 { String::new() } else { format!("Body {}", idx + 1) };
                bodies.push(RecordBody {
                    name,
                    path: Vec::new(),
                    instance: None,
                    color: None,
                    paint: None,
                    hidden: false,
                    placement: None,
                    brep: Some(solid.brep),
                    face_origin: solid.face_origin,
                    mesh: None,
                    copy_of: None,
                    sheet: is_sheet || solid.sheet,
                    unchecked_faces: Vec::new(),
                });
                body_indices.push(idx);
            }
            Err(e) => {
                warnings.push(e);
            }
        }
    }

    if bodies.is_empty() {
        let detail = warnings.last().map(|w| format!(": {w}")).unwrap_or_default();
        return Err(KernelError::Invalid(format!("XT file produced no importable B-rep bodies{detail}")));
    }

    let tree = vec![StepNode {
        name: "XT Import".into(),
        occurrence: None,
        transform: [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
        metadata: crate::step_in::StepMetadata::default(),
        bodies: body_indices,
        items: Vec::new(),
        left_out: Vec::new(),
        children: Vec::new(),
    }];

    let schema = if model.header.schema.is_empty() { "PARASOLID-XT".to_owned() } else { model.header.schema.clone() };
    let records = ImportRecords::new(bodies, tree, warnings, model.header.modeller.clone());
    Ok((records, schema))
}

/// Read a Parasolid XT text transmit file (`.x_t` / `.p_t`) into a [`StepImport`],
/// assuming metres (the standard Parasolid transmit unit).
pub fn xt_import(bytes: &[u8]) -> Result<StepImport> {
    xt_import_with_unit(bytes, XtUnit::Metre)
}

/// Read a Parasolid XT text transmit file (`.x_t` / `.p_t`) with an explicit coordinate unit.
pub fn xt_import_with_unit(bytes: &[u8], unit: XtUnit) -> Result<StepImport> {
    let _span = solidcraft_profile::span("import", "xt.import");
    let (records, schema) = xt_to_records(bytes, unit)?;
    let mut imp = records_import(&records)?;
    imp.schema = schema;
    Ok(imp)
}

/// Read a Parasolid XT text transmit file without running post-import healing checks
/// (matching [`crate::step_import_unchecked`] for mesh/tessellation callers).
pub fn xt_import_unchecked(bytes: &[u8], unit: XtUnit) -> Result<StepImport> {
    xt_import_with_unit(bytes, unit)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unit_conversion_scales_correctly() {
        assert_eq!(XtUnit::Metre.to_mm(), 1000.0);
        assert_eq!(XtUnit::Millimetre.to_mm(), 1.0);
    }

    #[test]
    fn rejects_empty_and_invalid_bytes() {
        assert!(xt_import(b"").is_err());
        assert!(xt_import(b"not a parasolid file").is_err());
    }

    #[test]
    fn rejects_binary_xt_with_clear_message() {
        let bin = b"**PART1;\nFORMAT=binary;\n**END_OF_HEADER***\n";
        let err = xt_import(bin).err().map(|e| e.to_string()).unwrap_or_default();
        assert!(err.contains("binary"), "unexpected error: {err}");
    }

    #[test]
    fn largest_uncovered_angle_handles_wide_arc_crossing_zero() {
        // Simulate a 253 deg hole spanning [294.7 deg, 188.1 deg] across 0 deg:
        // the only uncovered gap is [188.1 deg, 294.7 deg], midpoint ~241.4 deg.
        let mut covered = Vec::new();
        push_wrapped_angle_interval(294.7_f64.to_radians(), (360.0_f64 + 188.1_f64).to_radians(), &mut covered);
        let seam = largest_uncovered_angle(&mut covered).expect("expected uncovered gap");
        let deg = seam.to_degrees();
        assert!((deg - 241.4).abs() < 0.2, "expected ~241.4 deg, got {deg}");
    }

    #[test]
    fn unwrap_trimmed_curve_only_flips_on_negative_sense() {
        let mut model = Model::default();
        model.nodes.push(Node { type_id: 31, index: 1, chars: vec![b'+'], ..Node::default() });
        model.by_index.insert(1, 0);
        model.nodes.push(Node { type_id: 133, index: 2, chars: vec![b'+'], ptrs: vec![0, 0, 0, 0, 0, 1], ..Node::default() });
        model.by_index.insert(2, 1);
        model.nodes.push(Node { type_id: 133, index: 3, chars: vec![b'-'], ptrs: vec![0, 0, 0, 0, 0, 2], ..Node::default() });
        model.by_index.insert(3, 2);

        let (inner_pos, flip_pos) = unwrap_trimmed_curve(&model, &model.nodes[1]);
        assert_eq!(inner_pos.index, 1);
        assert!(!flip_pos, "positive TRIMMED_CURVE must not flip its basis curve");

        let (inner_neg, flip_neg) = unwrap_trimmed_curve(&model, &model.nodes[2]);
        assert_eq!(inner_neg.index, 1);
        assert!(flip_neg, "negative TRIMMED_CURVE must flip its basis curve");
    }

    #[test]
    fn rejects_invalid_bspline_knots_and_weights() {
        let decreasing_k = Node { reals: vec![1.0, 0.0], ..Node::default() };
        let mults = Node { reals: vec![1.0, 1.0], ..Node::default() };
        assert!(expand_knots(&mults, &decreasing_k, None).is_err());

        let frac_m = Node { reals: vec![1.5, 1.0], ..Node::default() };
        let inc_k = Node { reals: vec![0.0, 1.0], ..Node::default() };
        assert!(expand_knots(&frac_m, &inc_k, None).is_err());

        assert!(expand_knots(&mults, &inc_k, Some(3)).is_err());
        assert!(expand_knots(&mults, &inc_k, Some(2)).is_ok());

        assert!(read_exact_int(f64::NAN, "t").is_err());
        assert!(read_exact_int(1.5, "t").is_err());
        assert!(read_exact_int(TextLexer::NULL_INT as f64, "t").is_err());
        assert_eq!(read_exact_int(3.0, "t").ok(), Some(3));

        // Rational B_CURVE with negative weight or vdim < 4 must be rejected.
        let mut model = Model::default();
        model.nodes.push(Node { type_id: 45, index: 1, reals: vec![0.0, 0.0, 0.0, -1.0, 1.0, 0.0, 0.0, 1.0], ..Node::default() });
        model.by_index.insert(1, 0);
        model.nodes.push(Node { type_id: 127, index: 2, reals: vec![2.0, 2.0], ..Node::default() });
        model.by_index.insert(2, 1);
        model.nodes.push(Node { type_id: 128, index: 3, reals: vec![0.0, 1.0], ..Node::default() });
        model.by_index.insert(3, 2);
        model.nodes.push(Node {
            type_id: 136,
            index: 4,
            reals: vec![1.0, 2.0, 4.0, 2.0, 0.0, 0.0],
            chars: vec![b'F', b'F', b'T'],
            ptrs: vec![1, 2, 3],
            ..Node::default()
        });
        model.by_index.insert(4, 3);
        let bcurve = Node { type_id: 134, index: 5, ptrs: vec![0, 0, 0, 0, 0, 4], ..Node::default() };
        assert!(convert_bspline_curve(&model, &bcurve, 1000.0).is_err());
    }

    #[test]
    fn real_sample_files_if_present() {
        let samples = [
            (r"C:\Users\Degamim-I9\Desktop\SLS_wiki\raw\Software\CAD_converter\Part2ForConverter.x_t", 8usize),
            (
                r"C:\Users\Degamim-I9\Desktop\SLS_wiki\raw\Software\CAD_converter\91251A420_Black-Oxide Alloy Steel Socket Head Screw.x_t",
                370usize,
            ),
        ];
        for (path, expected_faces) in samples {
            let Ok(bytes) = std::fs::read(path) else {
                continue;
            };
            let imp = match xt_import(&bytes) {
                Ok(i) => i,
                Err(e) => panic!("failed to import {path}: {e}"),
            };
            assert!(!imp.bodies.is_empty(), "{path} produced 0 bodies (warnings: {:?})", imp.warnings);
            let total_faces: usize = imp.bodies.iter().map(|b| b.body.face_count()).sum();
            assert!(total_faces >= expected_faces, "{path}: expected >= {expected_faces} faces, got {total_faces} (warnings: {:?})", imp.warnings);
            let closed = imp.bodies.iter().all(|b| b.closed);
            assert!(closed, "{path}: expected closed solid(s), warnings: {:?}", imp.warnings);
        }
    }
}
