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
        let mesh = generate_primitive_mesh(&shape).expect("valid parametric primitive");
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
    assert!(dogbone_mesh(150.0, 20.0, 10.0, 60.0, 60.0, 4.0).is_err());
    assert!(dogbone_mesh(50.0, 10.0, 20.0, 60.0, 60.0, 4.0).is_err());
}

#[test]
fn iso527_dogbone_presets_are_watertight_manifold_with_exact_bounds() {
    for (shape, expected_dims) in [
        (ParametricShape::dogbone_iso527_1b(), [150.0_f32, 20.0, 4.0]),
        (ParametricShape::dogbone_iso527_1a(), [170.0_f32, 20.0, 4.0]),
        (ParametricShape::dogbone_iso527_1ba(), [75.0_f32, 10.0, 2.0]),
    ] {
        let mesh = generate_primitive_mesh(&shape).expect("dogbone");
        let report = manifold::analyze_mesh(&mesh);
        assert!(
            report.is_watertight_manifold(),
            "{} must be watertight manifold: {report:?}",
            shape.default_name()
        );
        let size = [
            mesh.bounds[1][0] - mesh.bounds[0][0],
            mesh.bounds[1][1] - mesh.bounds[0][1],
            mesh.bounds[1][2] - mesh.bounds[0][2],
        ];
        for axis in 0..3 {
            assert!((size[axis] - expected_dims[axis]).abs() < 1e-3);
        }
        assert!(mesh.bounds[0][2].abs() < 1e-4);
    }
}
