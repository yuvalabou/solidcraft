use super::*;
use crate::model::{MachineProfile, TriMesh, transform_from_translation_euler_deg};
use std::sync::Arc;

fn box_mesh(wx: f32, wy: f32, wz: f32) -> Arc<TriMesh> {
    let positions = vec![
        [0.0, 0.0, 0.0],
        [wx, 0.0, 0.0],
        [wx, wy, 0.0],
        [0.0, wy, 0.0],
        [0.0, 0.0, wz],
        [wx, 0.0, wz],
        [wx, wy, wz],
        [0.0, wy, wz],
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
    Arc::new(TriMesh::from_indexed(positions, indices).expect("box"))
}

#[test]
fn slice_distribution_computes_exact_box_cross_section_and_excludes_oob() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Box20x10x10", box_mesh(20.0, 10.0, 10.0));
    let tr_in = [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]];
    let tr_out = [[1.0, 0.0, 0.0, 500.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]];
    job.add_instance(pid, tr_in).expect("in");
    job.add_instance(pid, tr_out).expect("out");

    let dist = SliceDistribution::compute(&job, 1.0);
    assert_eq!(dist.excluded_oob_count, 1);
    assert_eq!(dist.layers.len(), 10);
    assert!((dist.peak_area_mm2 - 200.0).abs() < 1e-3, "got {}", dist.peak_area_mm2);
    assert!((dist.mean_area_mm2 - 200.0).abs() < 1e-3, "got {}", dist.mean_area_mm2);
    assert!(dist.layers.iter().all(|l| l.part_count == 1));
}

#[test]
fn slice_distribution_parallel_matches_single_threaded_multi_part() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Box", box_mesh(12.0, 8.0, 6.0));
    for i in 0..20_u32 {
        let f = i as f32;
        let tr = transform_from_translation_euler_deg(
            [20.0 + (f % 5.0) * 30.0, 20.0 + (f / 5.0).floor() * 30.0, f * 2.5],
            [f * 7.0, f * 3.0, f * 17.0],
        );
        job.add_instance(pid, tr).expect("instance");
    }
    let a = SliceDistribution::compute(&job, 0.5);
    let seen = std::cell::Cell::new(0usize);
    let b = SliceDistribution::compute_with_progress(&job, 0.5, Some(&|d, _| seen.set(d)));
    assert_eq!(seen.get(), 20);
    assert_eq!(a.layers.len(), b.layers.len());
    assert!(!a.layers.is_empty());
    for (x, y) in a.layers.iter().zip(&b.layers) {
        assert!((x.area_mm2 - y.area_mm2).abs() < 1e-6);
        assert_eq!(x.part_count, y.part_count);
        assert!((x.z_mm - y.z_mm).abs() < 1e-6);
    }
    assert!((a.peak_area_mm2 - b.peak_area_mm2).abs() < 1e-6);
    assert!((a.peak_z_mm - b.peak_z_mm).abs() < 1e-6);
    assert!((a.mean_area_mm2 - b.mean_area_mm2).abs() < 1e-6);
}
