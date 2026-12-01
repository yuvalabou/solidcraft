//! Parametric primitive mesh generators for the NestCraft Parts Library.

use std::f32::consts::TAU;

use serde::{Deserialize, Serialize};

use crate::model::TriMesh;
use crate::{NestCraftError, Result};

/// Minimum allowed linear dimension in millimetres.
const MIN_DIM_MM: f32 = 0.05;
/// Maximum allowed linear dimension in millimetres (10 m).
const MAX_DIM_MM: f32 = 10_000.0;

/// Supported parametric library shapes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ParametricShape {
    /// Axis-aligned rectangular box seated on `z = 0`.
    Box {
        width_mm: f32,
        depth_mm: f32,
        height_mm: f32,
    },
    /// Circular cylinder seated on `z = 0`.
    Cylinder {
        diameter_mm: f32,
        height_mm: f32,
        segments: u32,
    },
    /// Regular N-sided polygon prism seated on `z = 0`.
    Polygon {
        sides: u32,
        diameter_mm: f32,
        height_mm: f32,
    },
    /// Hollow cylindrical tube seated on `z = 0`.
    Tube {
        outer_diameter_mm: f32,
        inner_diameter_mm: f32,
        height_mm: f32,
        segments: u32,
    },
    /// UV sphere seated on `z = 0`.
    Sphere { diameter_mm: f32, segments: u32 },
}

impl ParametricShape {
    /// Human-readable default part name describing the shape and its key dimensions.
    #[must_use]
    pub fn default_name(&self) -> String {
        match *self {
            Self::Box {
                width_mm,
                depth_mm,
                height_mm,
            } => format!("Box {width_mm:.0}×{depth_mm:.0}×{height_mm:.0} mm"),
            Self::Cylinder {
                diameter_mm,
                height_mm,
                ..
            } => format!("Cylinder Ø{diameter_mm:.0}×{height_mm:.0} mm"),
            Self::Polygon {
                sides,
                diameter_mm,
                height_mm,
            } => {
                let kind = match sides {
                    3 => "Triangle",
                    4 => "Square",
                    5 => "Pentagon",
                    6 => "Hexagon",
                    8 => "Octagon",
                    _ => "Polygon",
                };
                format!("{kind} ({sides}s) Ø{diameter_mm:.0}×{height_mm:.0} mm")
            }
            Self::Tube {
                outer_diameter_mm,
                inner_diameter_mm,
                height_mm,
                ..
            } => format!("Tube Ø{outer_diameter_mm:.0}/Ø{inner_diameter_mm:.0}×{height_mm:.0} mm"),
            Self::Sphere { diameter_mm, .. } => format!("Sphere Ø{diameter_mm:.0} mm"),
        }
    }

    /// Generate a watertight [`TriMesh`] for this parametric shape.
    pub fn build_mesh(&self) -> Result<TriMesh> {
        generate_primitive_mesh(self)
    }
}

/// Generate a watertight [`TriMesh`] from a [`ParametricShape`].
pub fn generate_primitive_mesh(shape: &ParametricShape) -> Result<TriMesh> {
    match *shape {
        ParametricShape::Box {
            width_mm,
            depth_mm,
            height_mm,
        } => box_mesh(width_mm, depth_mm, height_mm),
        ParametricShape::Cylinder {
            diameter_mm,
            height_mm,
            segments,
        } => cylinder_mesh(diameter_mm, height_mm, segments),
        ParametricShape::Polygon {
            sides,
            diameter_mm,
            height_mm,
        } => polygon_prism_mesh(sides, diameter_mm, height_mm),
        ParametricShape::Tube {
            outer_diameter_mm,
            inner_diameter_mm,
            height_mm,
            segments,
        } => tube_mesh(outer_diameter_mm, inner_diameter_mm, height_mm, segments),
        ParametricShape::Sphere {
            diameter_mm,
            segments,
        } => sphere_mesh(diameter_mm, segments),
    }
}

fn validate_dim(name: &str, val: f32) -> Result<f32> {
    if !val.is_finite() || val < MIN_DIM_MM || val > MAX_DIM_MM {
        return Err(NestCraftError::InvalidInput(format!(
            "{name} must be finite and between {MIN_DIM_MM} and {MAX_DIM_MM} mm (got {val})"
        )));
    }
    Ok(val)
}

/// Generate a watertight axis-aligned box centered in XY with `z` in `[0, height_mm]`.
pub fn box_mesh(width_mm: f32, depth_mm: f32, height_mm: f32) -> Result<TriMesh> {
    let w = validate_dim("width", width_mm)?;
    let d = validate_dim("depth", depth_mm)?;
    let h = validate_dim("height", height_mm)?;
    let hx = 0.5 * w;
    let hy = 0.5 * d;
    let positions = vec![
        [-hx, -hy, 0.0],
        [hx, -hy, 0.0],
        [hx, hy, 0.0],
        [-hx, hy, 0.0],
        [-hx, -hy, h],
        [hx, -hy, h],
        [hx, hy, h],
        [-hx, hy, h],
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
    TriMesh::from_indexed(positions, indices)
}

/// Generate a watertight cylinder centered in XY with `z` in `[0, height_mm]`.
pub fn cylinder_mesh(diameter_mm: f32, height_mm: f32, segments: u32) -> Result<TriMesh> {
    if segments < 3 {
        return Err(NestCraftError::InvalidInput(format!(
            "cylinder segments must be at least 3 (got {segments})"
        )));
    }
    let segs = segments.min(256);
    polygon_prism_mesh(segs, diameter_mm, height_mm)
}

/// Generate a watertight regular N-sided polygon prism centered in XY with `z` in `[0, height_mm]`.
pub fn polygon_prism_mesh(sides: u32, diameter_mm: f32, height_mm: f32) -> Result<TriMesh> {
    if sides < 3 {
        return Err(NestCraftError::InvalidInput(format!(
            "polygon sides must be at least 3 (got {sides})"
        )));
    }
    let d = validate_dim("diameter", diameter_mm)?;
    let h = validate_dim("height", height_mm)?;
    let n = sides.min(256) as usize;
    let r = 0.5 * d;

    let mut positions = Vec::with_capacity(2 * n + 2);
    // 0..n: bottom ring, n..2n: top ring
    for i in 0..n {
        let angle = TAU * (i as f32) / (n as f32);
        positions.push([r * angle.cos(), r * angle.sin(), 0.0]);
    }
    for i in 0..n {
        let angle = TAU * (i as f32) / (n as f32);
        positions.push([r * angle.cos(), r * angle.sin(), h]);
    }
    let bc = positions.len() as u32;
    positions.push([0.0, 0.0, 0.0]);
    let tc = positions.len() as u32;
    positions.push([0.0, 0.0, h]);

    let mut indices = Vec::with_capacity(4 * n);
    for i in 0..n {
        let next = (i + 1) % n;
        let b0 = i as u32;
        let b1 = next as u32;
        let t0 = (n + i) as u32;
        let t1 = (n + next) as u32;
        // Bottom cap (-Z)
        indices.push([bc, b1, b0]);
        // Top cap (+Z)
        indices.push([tc, t0, t1]);
        // Side quad
        indices.push([b0, b1, t1]);
        indices.push([b0, t1, t0]);
    }

    TriMesh::from_indexed(positions, indices)
}

/// Generate a watertight hollow cylindrical tube centered in XY with `z` in `[0, height_mm]`.
pub fn tube_mesh(
    outer_diameter_mm: f32,
    inner_diameter_mm: f32,
    height_mm: f32,
    segments: u32,
) -> Result<TriMesh> {
    if segments < 3 {
        return Err(NestCraftError::InvalidInput(format!(
            "tube segments must be at least 3 (got {segments})"
        )));
    }
    let od = validate_dim("outer diameter", outer_diameter_mm)?;
    let id = validate_dim("inner diameter", inner_diameter_mm)?;
    if id >= od - 0.01 {
        return Err(NestCraftError::InvalidInput(format!(
            "inner diameter ({id} mm) must be smaller than outer diameter ({od} mm)"
        )));
    }
    let h = validate_dim("height", height_mm)?;
    let n = segments.min(256) as usize;
    let r_out = 0.5 * od;
    let r_in = 0.5 * id;

    let mut positions = Vec::with_capacity(4 * n);
    // 0..n: bottom outer, n..2n: bottom inner, 2n..3n: top outer, 3n..4n: top inner
    for i in 0..n {
        let a = TAU * (i as f32) / (n as f32);
        positions.push([r_out * a.cos(), r_out * a.sin(), 0.0]);
    }
    for i in 0..n {
        let a = TAU * (i as f32) / (n as f32);
        positions.push([r_in * a.cos(), r_in * a.sin(), 0.0]);
    }
    for i in 0..n {
        let a = TAU * (i as f32) / (n as f32);
        positions.push([r_out * a.cos(), r_out * a.sin(), h]);
    }
    for i in 0..n {
        let a = TAU * (i as f32) / (n as f32);
        positions.push([r_in * a.cos(), r_in * a.sin(), h]);
    }

    let mut indices = Vec::with_capacity(8 * n);
    for i in 0..n {
        let next = (i + 1) % n;
        let bo0 = i as u32;
        let bo1 = next as u32;
        let bi0 = (n + i) as u32;
        let bi1 = (n + next) as u32;
        let to0 = (2 * n + i) as u32;
        let to1 = (2 * n + next) as u32;
        let ti0 = (3 * n + i) as u32;
        let ti1 = (3 * n + next) as u32;

        // Bottom annulus (-Z)
        indices.push([bo0, bi0, bi1]);
        indices.push([bo0, bi1, bo1]);
        // Top annulus (+Z)
        indices.push([to0, to1, ti1]);
        indices.push([to0, ti1, ti0]);
        // Outer wall
        indices.push([bo0, bo1, to1]);
        indices.push([bo0, to1, to0]);
        // Inner wall (normals point inward toward axis)
        indices.push([bi0, ti1, bi1]);
        indices.push([bi0, ti0, ti1]);
    }

    TriMesh::from_indexed(positions, indices)
}

/// Generate a watertight UV sphere centered in XY with `z` in `[0, diameter_mm]`.
pub fn sphere_mesh(diameter_mm: f32, segments: u32) -> Result<TriMesh> {
    if segments < 6 {
        return Err(NestCraftError::InvalidInput(format!(
            "sphere segments must be at least 6 (got {segments})"
        )));
    }
    let d = validate_dim("diameter", diameter_mm)?;
    let r = 0.5 * d;
    let slices = segments.min(128) as usize;
    let stacks = (slices / 2).max(4);

    let mut positions = Vec::with_capacity(2 + (stacks - 1) * slices);
    let south_idx = 0u32;
    positions.push([0.0, 0.0, 0.0]);

    for st in 1..stacks {
        let v = (st as f32) / (stacks as f32);
        let phi = -std::f32::consts::FRAC_PI_2 + std::f32::consts::PI * v;
        let cos_phi = phi.cos();
        let z = r + r * phi.sin();
        for sl in 0..slices {
            let theta = TAU * (sl as f32) / (slices as f32);
            positions.push([r * cos_phi * theta.cos(), r * cos_phi * theta.sin(), z]);
        }
    }

    let north_idx = positions.len() as u32;
    positions.push([0.0, 0.0, d]);

    let ring_base = |st: usize| -> u32 { 1 + ((st - 1) * slices) as u32 };
    let mut indices = Vec::with_capacity(2 * slices * (stacks - 1));

    // South pole cap
    let first_ring = ring_base(1);
    for sl in 0..slices {
        let next = (sl + 1) % slices;
        indices.push([south_idx, first_ring + next as u32, first_ring + sl as u32]);
    }

    // Middle quads
    for st in 1..(stacks - 1) {
        let r0 = ring_base(st);
        let r1 = ring_base(st + 1);
        for sl in 0..slices {
            let next = (sl + 1) % slices;
            let a = r0 + sl as u32;
            let b = r0 + next as u32;
            let c = r1 + next as u32;
            let d_idx = r1 + sl as u32;
            indices.push([a, b, c]);
            indices.push([a, c, d_idx]);
        }
    }

    // North pole cap
    let last_ring = ring_base(stacks - 1);
    for sl in 0..slices {
        let next = (sl + 1) % slices;
        indices.push([north_idx, last_ring + sl as u32, last_ring + next as u32]);
    }

    TriMesh::from_indexed(positions, indices)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::manifold;

    #[test]
    fn all_parametric_primitives_are_watertight_and_match_volume() {
        let cases = [
            (
                ParametricShape::Box {
                    width_mm: 30.0,
                    depth_mm: 20.0,
                    height_mm: 25.0,
                },
                30.0 * 20.0 * 25.0,
                [30.0, 20.0, 25.0],
                0.01,
            ),
            (
                ParametricShape::Cylinder {
                    diameter_mm: 20.0,
                    height_mm: 30.0,
                    segments: 64,
                },
                std::f64::consts::PI * 10.0 * 10.0 * 30.0,
                [20.0, 20.0, 30.0],
                0.02,
            ),
            (
                ParametricShape::Polygon {
                    sides: 6,
                    diameter_mm: 24.0,
                    height_mm: 15.0,
                },
                // Regular hexagon area = (3*sqrt(3)/2) * R^2
                1.5 * 3.0_f64.sqrt() * 12.0 * 12.0 * 15.0,
                [24.0, 24.0 * (3.0_f32.sqrt() * 0.5), 15.0],
                0.01,
            ),
            (
                ParametricShape::Tube {
                    outer_diameter_mm: 30.0,
                    inner_diameter_mm: 16.0,
                    height_mm: 20.0,
                    segments: 64,
                },
                std::f64::consts::PI * (15.0 * 15.0 - 8.0 * 8.0) * 20.0,
                [30.0, 30.0, 20.0],
                0.02,
            ),
            (
                ParametricShape::Sphere {
                    diameter_mm: 24.0,
                    segments: 48,
                },
                (4.0 / 3.0) * std::f64::consts::PI * 12.0 * 12.0 * 12.0,
                [24.0, 24.0, 24.0],
                0.03,
            ),
        ];

        for (shape, expected_vol, expected_dims, rel_tol) in cases {
            let mesh = shape.build_mesh().expect("valid parametric primitive");
            let report = manifold::analyze_mesh(&mesh);
            assert!(
                report.is_watertight_manifold(),
                "{} should be watertight manifold: {report:?}",
                shape.default_name()
            );
            let vol = mesh.volume_mm3;
            let rel_err = (vol - expected_vol).abs() / expected_vol;
            assert!(
                rel_err < rel_tol,
                "{} volume {vol:.2} differed from {expected_vol:.2} by {rel_err:.4}",
                shape.default_name()
            );
            let size = [
                mesh.bounds[1][0] - mesh.bounds[0][0],
                mesh.bounds[1][1] - mesh.bounds[0][1],
                mesh.bounds[1][2] - mesh.bounds[0][2],
            ];
            for axis in 0..3 {
                assert!(
                    (size[axis] - expected_dims[axis]).abs() < 0.2,
                    "{} axis {axis} size {} != {}",
                    shape.default_name(),
                    size[axis],
                    expected_dims[axis]
                );
            }
            assert!(mesh.bounds[0][2].abs() < 1e-4);
        }
    }

    #[test]
    fn invalid_parametric_inputs_return_error_without_panic() {
        assert!(box_mesh(0.0, 10.0, 10.0).is_err());
        assert!(box_mesh(f32::NAN, 10.0, 10.0).is_err());
        assert!(cylinder_mesh(10.0, 10.0, 2).is_err());
        assert!(polygon_prism_mesh(2, 10.0, 10.0).is_err());
        assert!(tube_mesh(20.0, 20.0, 10.0, 32).is_err());
        assert!(tube_mesh(20.0, 25.0, 10.0, 32).is_err());
        assert!(sphere_mesh(-5.0, 24).is_err());
        assert!(sphere_mesh(10.0, 4).is_err());
    }
}
