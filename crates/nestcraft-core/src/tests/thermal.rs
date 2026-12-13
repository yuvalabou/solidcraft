use super::*;
use crate::model::{MachineProfile, TriMesh};
use std::sync::Arc;

fn cube_mesh(side: f32) -> Arc<TriMesh> {
    let positions = vec![
        [0.0, 0.0, 0.0],
        [side, 0.0, 0.0],
        [side, side, 0.0],
        [0.0, side, 0.0],
        [0.0, 0.0, side],
        [side, 0.0, side],
        [side, side, side],
        [0.0, side, side],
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
    Arc::new(TriMesh::from_indexed(positions, indices).expect("cube"))
}

#[test]
fn open_mesh_does_not_flood_thermal_density() {
    // Two open parallel walls (y = 0 and y = 30), 40 mm wide and 40 mm tall, no caps.
    let positions = vec![
        [0.0, 0.0, 0.0],
        [40.0, 0.0, 0.0],
        [40.0, 0.0, 40.0],
        [0.0, 0.0, 40.0],
        [0.0, 30.0, 0.0],
        [40.0, 30.0, 0.0],
        [40.0, 30.0, 40.0],
        [0.0, 30.0, 40.0],
    ];
    let indices = vec![[0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6]];
    let mesh = Arc::new(TriMesh::from_indexed(positions, indices).expect("walls"));
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Walls", mesh);
    let tr = [[1.0, 0.0, 0.0, 20.0], [0.0, 1.0, 0.0, 20.0], [0.0, 0.0, 1.0, 0.0]];
    job.add_instance(pid, tr).expect("in");

    let rep = ThermalMapReport::compute(&job);
    assert_eq!(rep.parts.len(), 1);
    assert!(
        rep.peak_density_pct < 30.0,
        "open walls must not flood the air between them, got {}",
        rep.peak_density_pct
    );
}

#[test]
fn adjacent_small_parts_do_not_overwrite_each_others_thermal_stats() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Tiny", cube_mesh(4.0));
    let at = |x: f32| [[1.0, 0.0, 0.0, x], [0.0, 1.0, 0.0, 20.0], [0.0, 0.0, 1.0, 0.0]];
    job.add_instance(pid, at(20.0)).expect("a");
    job.add_instance(pid, at(25.5)).expect("b");
    let rep = ThermalMapReport::compute(&job);
    assert_eq!(rep.parts.len(), 2);
    for p in &rep.parts {
        assert!(p.peak_density_pct > 0.0, "{p:?}");
        assert!(p.mean_density_pct > 0.0, "{p:?}");
    }
}

#[test]
fn thermal_map_flags_solid_cube_hotspot() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("SolidBlock", cube_mesh(30.0));
    let tr = [[1.0, 0.0, 0.0, 20.0], [0.0, 1.0, 0.0, 20.0], [0.0, 0.0, 1.0, 0.0]];
    job.add_instance(pid, tr).expect("in");

    let rep = ThermalMapReport::compute(&job);
    assert_eq!(rep.parts.len(), 1);
    assert!(rep.peak_density_pct > 50.0, "expected hotspot > 50%, got {}", rep.peak_density_pct);
    assert_eq!(rep.hotspot_part_count, 1);
}

#[test]
fn thermal_cloud_weights_by_mass_and_cools_with_distance() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let big_id = job.add_part("Big", cube_mesh(40.0));
    let small_id = job.add_part("Small", cube_mesh(8.0));
    // Place far apart so their thermal halos don't overlap.
    job.add_instance(
        big_id,
        [[1.0, 0.0, 0.0, 20.0], [0.0, 1.0, 0.0, 20.0], [0.0, 0.0, 1.0, 0.0]],
    )
    .expect("big");
    job.add_instance(
        small_id,
        [[1.0, 0.0, 0.0, 150.0], [0.0, 1.0, 0.0, 180.0], [0.0, 0.0, 1.0, 0.0]],
    )
    .expect("small");

    let rep = ThermalMapReport::compute(&job);
    assert!((rep.cloud.pitch_mm - 2.0).abs() < 0.01, "expected ~2mm pitch, got {}", rep.cloud.pitch_mm);
    assert!(!rep.cloud.voxels.is_empty());

    let sample_near = |x: f32, y: f32, z: f32| -> f32 {
        rep.cloud
            .voxels
            .iter()
            .filter(|v| {
                (v.center_mm[0] - x).abs() <= 2.5
                    && (v.center_mm[1] - y).abs() <= 2.5
                    && (v.center_mm[2] - z).abs() <= 2.5
            })
            .map(|v| v.heat)
            .fold(0.0_f32, f32::max)
    };

    let big_core = sample_near(40.0, 40.0, 20.0);
    let small_core = sample_near(154.0, 184.0, 4.0);
    assert!(
        big_core > small_core + 0.15,
        "heavier part ({big_core}) must have higher thermal weight than small part ({small_core})"
    );

    // Powder void cooling outward from Big's +X face at x = 60.0 (y = 40, z = 20).
    let d2 = sample_near(62.0, 40.0, 20.0);
    let d6 = sample_near(66.0, 40.0, 20.0);
    let d12 = sample_near(72.0, 40.0, 20.0);
    assert!(
        big_core > d2 && d2 > d6 && d6 > d12,
        "powder void must cool gradually with distance: core={big_core}, 2mm={d2}, 6mm={d6}, 12mm={d12}"
    );
}

#[test]
fn empty_job_produces_empty_thermal_cloud() {
    let job = BuildJob::new(MachineProfile::FormigaP110);
    let rep = ThermalMapReport::compute(&job);
    assert!(rep.cloud.voxels.is_empty());
}

#[test]
fn thermal_color_helpers_handle_low_alpha_and_nan_without_panicking() {
    for a in 0..=5_u8 {
        let rgba = thermal_cloud_rgba(0.5, a);
        assert!(rgba[3] <= a);
    }
    let _ = thermal_cloud_rgba(f32::NAN, 2);
    let _ = thermal_rgba(f32::NAN);
}
