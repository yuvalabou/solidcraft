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
fn classifies_completed_partial_and_not_started_and_builds_reprint_job() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    let pid = job.add_part("Cube10", cube_mesh(10.0));
    // 1: Z 0..10 (completed at Z=15)
    job.add_instance(pid, [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]])
        .expect("c");
    // 2: Z 10..20 (partial 50% at Z=15)
    job.add_instance(pid, [[1.0, 0.0, 0.0, 30.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 10.0]])
        .expect("p");
    // 3: Z 20..30 (not started at Z=15)
    job.add_instance(pid, [[1.0, 0.0, 0.0, 50.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 20.0]])
        .expect("n");

    let rep = FailedPrintReport::classify(&job, 15.0);
    assert_eq!(rep.completed_count, 1);
    assert_eq!(rep.partial_count, 1);
    assert_eq!(rep.not_started_count, 1);
    assert_eq!(rep.reprint_instance_ids().len(), 2);
    assert!(rep.to_reprint_csv().contains("Partial (Reprint)"));
    assert!(rep.to_reprint_csv().contains("Not Started (Reprint)"));

    let reprint = build_reprint_job(&job, 15.0);
    assert_eq!(reprint.instances.len(), 2);

    let completed: std::collections::HashSet<_> = rep.completed_instance_ids().into_iter().collect();
    assert_eq!(completed.len(), 1);
    let sheet = crate::cleaning_sheet::CleaningSheet::collect(
        &job,
        &completed,
        "Successful".to_owned(),
        crate::cleaning_sheet::CleaningSheetConfig::default(),
    );
    assert_eq!(sheet.total_instances, 1);
    assert_eq!(sheet.items[0].name, "Cube10");
}

#[test]
fn build_reprint_job_preserves_quoting_groups_locks_and_metadata() {
    let mut job = BuildJob::new(MachineProfile::FormigaP110);
    job.metadata.order_number = "JOB-42".to_owned();
    let gid = job.create_group("Batch A");
    let pid = job.add_part("Bracket", cube_mesh(10.0));
    if let Some(p) = job.parts.iter_mut().find(|p| p.id == pid) {
        p.quoting.amt_blast = true;
    }
    let iid = job
        .add_instance(pid, [[1.0, 0.0, 0.0, 20.0], [0.0, 1.0, 0.0, 20.0], [0.0, 0.0, 1.0, 20.0]])
        .expect("inst");
    if let Some(inst) = job.instances.iter_mut().find(|i| i.id == iid) {
        inst.locked = true;
        inst.group_id = Some(gid);
    }

    let reprint = build_reprint_job(&job, 10.0);
    assert_eq!(reprint.metadata.order_number, "JOB-42");
    assert_eq!(reprint.groups.len(), 1);
    assert_eq!(reprint.groups[0].name, "Batch A");
    assert_eq!(reprint.instances.len(), 1);
    assert!(reprint.instances[0].locked);
    assert_eq!(reprint.instances[0].group_id, Some(reprint.groups[0].id));
    assert!(reprint.parts[0].quoting.amt_blast);
}
