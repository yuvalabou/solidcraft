//! Part shelling: a hollow shell (uniform skin, empty interior) or a TPMS shell
//! (the same skin with a gyroid or other triply periodic minimal surface infill).
//!
//! The lattice engine is the vendored `ferroform-core` crate (`vendor/ferroform-core`).

use std::sync::atomic::{AtomicBool, Ordering};

use ferroform_core::marching::{MeshData, extract_isosurface_cartesian};
use ferroform_core::{StlParams, bvh, csg, edt, manifold as ff_manifold};

pub use ferroform_core::grading::{GradingMode, GradingParams};
pub use ferroform_core::tpms::TpmsType;

use crate::manifold::repair_if_needed;
use crate::model::TriMesh;
use crate::{NestCraftError, Result};

/// What fills the inside of the skin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShellKind {
    /// Empty interior (sealed cavity).
    Hollow,
    /// Interior filled with a TPMS lattice (gyroid by default in the UI).
    Tpms(TpmsType),
    /// Keep the external geometry and drop every sealed internal cavity (mesh based).
    FillCavities,
}

/// Parameters for [`shell_mesh`]. Lengths are millimetres.
#[derive(Debug, Clone)]
pub struct ShellOptions {
    /// Hollow or TPMS infill.
    pub kind: ShellKind,
    /// Skin thickness.
    pub wall_mm: f32,
    /// TPMS unit-cell size.
    pub cell_mm: f32,
    /// TPMS sheet/strut thickness.
    pub strut_mm: f32,
    /// Target infill volume fraction (0 < p < 100), overriding `strut_mm` when set.
    pub infill_percent: Option<f32>,
    /// Skeletal (solid network) instead of sheet lattice.
    pub skeletal: bool,
    /// TPMS level-set bias in `[-1.4, 1.4]`.
    pub bias: f32,
    /// Voxel count along the longest axis.
    pub resolution: usize,
    /// Optional spatial grading of the lattice.
    pub grading: GradingParams,
}

impl Default for ShellOptions {
    fn default() -> Self {
        Self {
            kind: ShellKind::Tpms(TpmsType::Gyroid),
            wall_mm: 2.0,
            cell_mm: 8.0,
            strut_mm: 1.2,
            infill_percent: None,
            skeletal: false,
            bias: 0.0,
            resolution: 120,
            grading: GradingParams::default(),
        }
    }
}

fn invalid(msg: impl Into<String>) -> NestCraftError {
    NestCraftError::InvalidInput(msg.into())
}

/// Voxel pitch used for `part` at `resolution` (longest extent / resolution).
pub fn voxel_pitch(part: &TriMesh, resolution: usize) -> f32 {
    let ext = (0..3)
        .map(|a| part.bounds[1][a] - part.bounds[0][a])
        .fold(0.0_f32, f32::max);
    ext / resolution.max(1) as f32
}

/// Check the options against the part. Never panics; returns a readable error.
pub fn validate_shell(part: &TriMesh, opts: &ShellOptions) -> Result<()> {
    let finite_pos = |name: &str, v: f32| -> Result<()> {
        if v.is_finite() && v > 0.0 {
            Ok(())
        } else {
            Err(invalid(format!("{name} must be a positive number")))
        }
    };
    if opts.kind == ShellKind::FillCavities {
        return Ok(());
    }
    finite_pos("Wall thickness", opts.wall_mm)?;
    if !(10..=400).contains(&opts.resolution) {
        return Err(invalid("Resolution must be between 10 and 400"));
    }
    let pitch = voxel_pitch(part, opts.resolution);
    if !(pitch.is_finite() && pitch > 0.0) {
        return Err(invalid("Part has no extent"));
    }
    if opts.wall_mm < 1.5 * pitch {
        return Err(invalid(format!(
            "Wall {:.2} mm is thinner than the voxel resolution allows (min {:.2} mm); raise the resolution or the wall",
            opts.wall_mm,
            1.5 * pitch
        )));
    }
    let min_ext = (0..3)
        .map(|a| part.bounds[1][a] - part.bounds[0][a])
        .fold(f32::INFINITY, f32::min);
    if 2.0 * opts.wall_mm >= min_ext {
        return Err(invalid(format!(
            "Wall {:.2} mm leaves no interior in a {:.2} mm thick part",
            opts.wall_mm, min_ext
        )));
    }
    if let ShellKind::Tpms(_) = opts.kind {
        finite_pos("Cell size", opts.cell_mm)?;
        finite_pos("Strut thickness", opts.strut_mm)?;
        if !opts.bias.is_finite() || !(-1.4..=1.4).contains(&opts.bias) {
            return Err(invalid("Bias must be between -1.4 and 1.4"));
        }
        if let Some(p) = opts.infill_percent
            && !(p.is_finite() && p > 0.0 && p < 100.0)
        {
            return Err(invalid("Infill percent must be between 0 and 100"));
        }
        opts.grading.validate().map_err(invalid)?;
    }
    Ok(())
}

fn to_mesh_data(mesh: &TriMesh) -> (Vec<[f64; 3]>, Vec<[u32; 3]>) {
    (
        mesh.positions
            .iter()
            .map(|p| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])])
            .collect(),
        mesh.indices.clone(),
    )
}

fn hollow_mesh_data(
    part: &TriMesh,
    opts: &ShellOptions,
    cancel: &AtomicBool,
    progress: &mut impl FnMut(i32, &str),
) -> Result<MeshData> {
    let (verts, faces) = to_mesh_data(part);
    let ext: Vec<f64> = (0..3)
        .map(|a| f64::from(part.bounds[1][a] - part.bounds[0][a]))
        .collect();
    let max_dim = ext.iter().copied().fold(0.0, f64::max);
    let res = opts.resolution as f64;
    let pad = 2.0 * max_dim / res;
    let lo: Vec<f64> = (0..3).map(|a| f64::from(part.bounds[0][a]) - pad).collect();
    let hi: Vec<f64> = (0..3).map(|a| f64::from(part.bounds[1][a]) + pad).collect();
    let n: Vec<usize> = (0..3)
        .map(|a| (res * (hi[a] - lo[a]) / max_dim).round().max(12.0) as usize)
        .collect();
    let axis = |a: usize| -> Vec<f64> {
        let step = (hi[a] - lo[a]) / (n[a] - 1) as f64;
        (0..n[a]).map(|i| lo[a] + step * i as f64).collect()
    };
    let (xs, ys, zs) = (axis(0), axis(1), axis(2));
    let d: Vec<f64> = (0..3).map(|a| (hi[a] - lo[a]) / (n[a] - 1) as f64).collect();

    progress(15, "Testing volume containment...");
    let inside = bvh::compute_containment_grid(&verts, &faces, &xs, &ys, &zs);
    if cancel.load(Ordering::Relaxed) {
        return Err(invalid("Cancelled"));
    }
    progress(40, "Computing wall distance transform...");
    let dist = edt::edt_3d(&inside, n[0], n[1], n[2], d[0], d[1], d[2]);
    if cancel.load(Ordering::Relaxed) {
        return Err(invalid("Cancelled"));
    }
    let wall = f64::from(opts.wall_mm);
    let field: Vec<f64> = inside
        .iter()
        .zip(&dist)
        .map(|(&ins, &dd)| if ins { wall - dd } else { 1.0 })
        .collect();
    progress(65, "Extracting inner cavity...");
    let mut void = extract_isosurface_cartesian(&xs, &ys, &zs, &field);
    ff_manifold::ensure_positive_volume(&mut void);
    if void.faces.is_empty() {
        return Err(invalid("Wall thickness leaves no interior cavity"));
    }
    progress(85, "Subtracting cavity...");
    let outer = MeshData {
        points: part.positions.clone(),
        faces: part.indices.clone(),
    };
    Ok(csg::subtract_interior_void(&outer, &void))
}

fn tpms_mesh_data(
    part: &TriMesh,
    opts: &ShellOptions,
    kind: TpmsType,
    progress: &mut impl FnMut(i32, &str),
) -> Result<MeshData> {
    let (verts, faces) = to_mesh_data(part);
    let params = StlParams {
        tpms_type: kind,
        resolution: opts.resolution,
        cell_size: f64::from(opts.cell_mm),
        wall_thickness: f64::from(opts.strut_mm),
        bias: f64::from(opts.bias),
        flat_cap: false,
        preserve_shell: true,
        shell_thickness: f64::from(opts.wall_mm),
        is_skeletal: opts.skeletal,
        infill_percent: opts.infill_percent.map(f64::from),
        include_cavities: false,
        grading: opts.grading.clone(),
    };
    let out = ferroform_core::convert_stl(&verts, &faces, &params, |p, m| progress(p, m))
        .map_err(invalid)?;
    Ok(out.mesh)
}

/// Shell `part` (a closed, outward-wound mesh in world or local space) per `opts`.
///
/// `progress` receives `(percent, message)`; `cancel` is polled between phases.
pub fn shell_mesh(
    part: &TriMesh,
    opts: &ShellOptions,
    cancel: &AtomicBool,
    mut progress: impl FnMut(i32, &str),
) -> Result<TriMesh> {
    validate_shell(part, opts)?;
    if cancel.load(Ordering::Relaxed) {
        return Err(invalid("Cancelled"));
    }
    if opts.kind == ShellKind::FillCavities {
        let out = fill_cavities(part)?;
        progress(100, "Done");
        return Ok(out);
    }
    let data = match opts.kind {
        ShellKind::FillCavities => return Err(invalid("unreachable shell kind")),
        ShellKind::Hollow => hollow_mesh_data(part, opts, cancel, &mut progress)?,
        ShellKind::Tpms(kind) => tpms_mesh_data(part, opts, kind, &mut progress)?,
    };
    if cancel.load(Ordering::Relaxed) {
        return Err(invalid("Cancelled"));
    }
    let mesh = TriMesh::from_indexed(data.points, data.faces)?;
    let (mesh, _report, _repaired) = repair_if_needed(mesh, true);
    progress(100, "Done");
    Ok(mesh)
}

fn signed_volume(mesh: &TriMesh) -> f64 {
    let mut v6 = 0.0_f64;
    for &[i0, i1, i2] in &mesh.indices {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.positions.get(i0 as usize),
            mesh.positions.get(i1 as usize),
            mesh.positions.get(i2 as usize),
        ) else {
            continue;
        };
        v6 += crate::model::signed_tetra_vol6(a, b, c);
    }
    v6 / 6.0
}

/// Ray-parity point-in-mesh test (skewed +ray, Moller-Trumbore).
fn point_inside(mesh: &TriMesh, p: [f32; 3]) -> bool {
    let o = p.map(f64::from);
    let d = [0.577_350_3, 0.577_350_3 * 0.93, 0.577_350_3 * 0.61];
    let mut hits = 0_u32;
    for &[i0, i1, i2] in &mesh.indices {
        let (Some(a), Some(b), Some(c)) = (
            mesh.positions.get(i0 as usize),
            mesh.positions.get(i1 as usize),
            mesh.positions.get(i2 as usize),
        ) else {
            continue;
        };
        let (a, b, c) = (a.map(f64::from), b.map(f64::from), c.map(f64::from));
        let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let h = [
            d[1] * e2[2] - d[2] * e2[1],
            d[2] * e2[0] - d[0] * e2[2],
            d[0] * e2[1] - d[1] * e2[0],
        ];
        let det = e1[0] * h[0] + e1[1] * h[1] + e1[2] * h[2];
        if det.abs() < 1e-12 {
            continue;
        }
        let s = [o[0] - a[0], o[1] - a[1], o[2] - a[2]];
        let u = (s[0] * h[0] + s[1] * h[1] + s[2] * h[2]) / det;
        if !(0.0..=1.0).contains(&u) {
            continue;
        }
        let q = [
            s[1] * e1[2] - s[2] * e1[1],
            s[2] * e1[0] - s[0] * e1[2],
            s[0] * e1[1] - s[1] * e1[0],
        ];
        let v = (d[0] * q[0] + d[1] * q[1] + d[2] * q[2]) / det;
        if v < 0.0 || u + v > 1.0 {
            continue;
        }
        let t = (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]) / det;
        if t > 1e-9 {
            hits += 1;
        }
    }
    hits % 2 == 1
}

/// Split `part` into connected shells and classify external kept shells vs. sealed internal cavity shells.
///
/// Returns `(shells, keep_indices, cavity_indices)`. Cavities include both inward-wound voids
/// (opposite sign to the dominant outer shell) and nested shells fully enclosed inside a larger
/// outer shell.
pub(crate) fn classify_internal_cavity_shells(
    part: &TriMesh,
) -> Result<(Vec<TriMesh>, Vec<usize>, Vec<usize>)> {
    let shells = crate::manifold::split_shells(part)?;
    let vols: Vec<f64> = shells.iter().map(signed_volume).collect();
    let Some((dominant, _)) = vols
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
    else {
        return Err(invalid("Part has no shells"));
    };
    let outer_sign = vols[dominant].signum();
    let solid: Vec<usize> = (0..shells.len())
        .filter(|&i| vols[i].signum() == outer_sign)
        .collect();
    let keep: Vec<usize> = solid
        .iter()
        .copied()
        .filter(|&i| {
            let Some(&probe) = shells[i].positions.first() else {
                return false;
            };
            !solid.iter().any(|&j| {
                j != i && vols[j].abs() > vols[i].abs() && point_inside(&shells[j], probe)
            })
        })
        .collect();
    let cavities: Vec<usize> = (0..shells.len())
        .filter(|i| !keep.contains(i))
        .collect();
    Ok((shells, keep, cavities))
}

/// Keep only the external geometry: drop every sealed internal cavity shell (a shell wound
/// opposite to the dominant outer shell) and any solid shell lying inside another solid shell.
///
/// Mesh based and lossless: the surviving triangles are copied unchanged. Cavities open to
/// the outside are part of the outer surface and are left alone.
pub fn fill_cavities(part: &TriMesh) -> Result<TriMesh> {
    let (shells, keep, cavities) = classify_internal_cavity_shells(part)?;
    if cavities.is_empty() {
        return Err(invalid("No sealed internal cavities found"));
    }
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut indices: Vec<[u32; 3]> = Vec::new();
    for &i in &keep {
        let base = u32::try_from(positions.len())
            .map_err(|_| invalid("Mesh too large"))?;
        positions.extend_from_slice(&shells[i].positions);
        indices.extend(shells[i].indices.iter().map(|t| t.map(|v| v + base)));
    }
    TriMesh::from_indexed(positions, indices)
}

#[cfg(test)]
#[path = "tests/shell.rs"]
mod tests;
