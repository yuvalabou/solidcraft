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
