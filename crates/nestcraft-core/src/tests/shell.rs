use super::*;
use crate::manifold::analyze_mesh;
use crate::primitives::box_mesh;

fn cube(side: f32) -> TriMesh {
    box_mesh(side, side, side).expect("box")
}

fn run(part: &TriMesh, opts: &ShellOptions) -> Result<TriMesh> {
    shell_mesh(part, opts, &AtomicBool::new(false), |_, _| {})
}

#[test]
fn hollow_cube_is_watertight_with_expected_volume() {
    let part = cube(30.0);
    let opts = ShellOptions {
        kind: ShellKind::Hollow,
        wall_mm: 3.0,
        resolution: 100,
        ..ShellOptions::default()
    };
    let out = run(&part, &opts).expect("hollow shell");
    assert!(analyze_mesh(&out).is_watertight_manifold());
    // 30^3 - 24^3 = 13176 mm^3, within voxel tolerance.
    assert!((out.volume_mm3 - 13_176.0).abs() < 1_800.0, "volume {}", out.volume_mm3);
}

#[test]
fn gyroid_shell_volume_between_hollow_and_solid() {
    let part = cube(30.0);
    let hollow = run(
        &part,
        &ShellOptions { kind: ShellKind::Hollow, wall_mm: 3.0, resolution: 80, ..ShellOptions::default() },
    )
    .expect("hollow");
    let gyroid = run(
        &part,
        &ShellOptions { wall_mm: 3.0, cell_mm: 10.0, strut_mm: 1.5, resolution: 80, ..ShellOptions::default() },
    )
    .expect("gyroid");
    assert!(gyroid.volume_mm3 > hollow.volume_mm3);
    assert!(gyroid.volume_mm3 < part.volume_mm3);
}

#[test]
fn invalid_options_are_errors_not_panics() {
    let part = cube(30.0);
    for wall in [0.0, -1.0, f32::NAN, f32::INFINITY, 15.0] {
        let opts = ShellOptions { wall_mm: wall, ..ShellOptions::default() };
        assert!(run(&part, &opts).is_err(), "wall {wall}");
    }
    let bad_res = ShellOptions { resolution: 3, ..ShellOptions::default() };
    assert!(run(&part, &bad_res).is_err());
    let bad_cell = ShellOptions { cell_mm: f32::NAN, ..ShellOptions::default() };
    assert!(run(&part, &bad_cell).is_err());
    let bad_bias = ShellOptions { bias: 5.0, ..ShellOptions::default() };
    assert!(run(&part, &bad_bias).is_err());
}

#[test]
fn cancel_flag_aborts() {
    let part = cube(30.0);
    let cancel = AtomicBool::new(true);
    assert!(shell_mesh(&part, &ShellOptions::default(), &cancel, |_, _| {}).is_err());
}

#[test]
fn fill_cavities_removes_internal_void_only() {
    let solid = cube(30.0);
    let hollow = run(
        &solid,
        &ShellOptions { kind: ShellKind::Hollow, wall_mm: 3.0, resolution: 80, ..ShellOptions::default() },
    )
    .expect("hollow");
    let filled = fill_cavities(&hollow).expect("fill");
    assert!((filled.volume_mm3 - 27_000.0).abs() < 1.0, "volume {}", filled.volume_mm3);
    assert!(analyze_mesh(&filled).is_watertight_manifold());
    // Nothing to fill on a solid part.
    assert!(fill_cavities(&solid).is_err());
    // Through the dialog path too.
    let opts = ShellOptions { kind: ShellKind::FillCavities, ..ShellOptions::default() };
    assert!(run(&hollow, &opts).is_ok());
}
