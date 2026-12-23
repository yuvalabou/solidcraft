//! Tool handler implementations for the NestCraft MCP server.

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

use nestcraft_core::cleaning_sheet::{CleaningSheet, CleaningSheetConfig, CleaningSheetScope};
use nestcraft_core::collision;
use nestcraft_core::compact::{GravitySettleConfig, gravity_settle};
use nestcraft_core::interlock::{InterlockConfig, detect_interlocking};
use nestcraft_core::io::{nestc, stl, threemf};
use nestcraft_core::manifold;
use nestcraft_core::model::{
    BedOrigin, BuildJob, InstanceId, MachineProfile, PartId, RotationConstraint,
    transform_from_translation_euler_deg,
};
use nestcraft_core::nest2d::{Nest2dConfig, Nest2dTarget, nest_2d};
use nestcraft_core::nest3d::{Nest3dConfig, Nest3dPreset, nest_3d_with_callbacks};
use nestcraft_core::primitives::{ParametricShape, generate_primitive_mesh};
use nestcraft_core::report::{
    BuildReport, QuoteOptions, QuoteScope, QuotingConfig, material_by_id,
};
use nestcraft_core::slice::SliceDistribution;
use nestcraft_core::thermal::ThermalMapReport;
use nestcraft_core::voxel::min_bbox_orientation;
use serde_json::{Value, json};
use solidcraft_mcp_server::{ProgressReporter, text_result};

use crate::app::write_bytes_atomic;
use crate::ui_modals::open_file_in_default_app;
use crate::workflow::{
    ImportedPartAudit, NestingAudit, SkippedMaterial, WorkflowAuditLog, WorkflowDfmReport,
    WorkflowMachineSpec, WorkflowNestMode, WorkflowResult, WorkflowSpec, analyze_job_dfm,
    classify_materials, derive_quote_name, discover_quote_dir_inputs, format_explanation,
    lookup_part_quantity, parse_nest3d_preset, parse_quote_scope, quote_summary_json,
    select_machine_for_job,
};

use super::NestCraftMcp;

const MAX_IMPORT_QTY: usize = 500;
static WORKFLOW_TEMP_SEQ: AtomicU64 = AtomicU64::new(0);

fn ok_json(v: Value) -> Value {
    text_result(v.to_string(), false)
}

fn err_msg(msg: impl Into<String>) -> Value {
    text_result(msg.into(), true)
}

fn opt_f32(args: &Value, key: &str) -> Result<Option<f32>, String> {
    let Some(v) = args.get(key) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    let Some(n) = v.as_f64() else {
        return Err(format!("`{key}` must be a finite number"));
    };
    if !n.is_finite() {
        return Err(format!("`{key}` must be finite"));
    }
    Ok(Some(n as f32))
}

fn opt_bool(args: &Value, key: &str) -> Option<bool> {
    args.get(key).and_then(Value::as_bool)
}

fn opt_str<'a>(args: &'a Value, key: &str) -> Option<&'a str> {
    args.get(key).and_then(Value::as_str)
}

fn opt_u32(args: &Value, key: &str) -> Result<Option<u32>, String> {
    let Some(v) = args.get(key) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    let Some(n) = v.as_u64() else {
        return Err(format!("`{key}` must be a non-negative integer"));
    };
    u32::try_from(n)
        .map(Some)
        .map_err(|_| format!("`{key}` is out of range"))
}

fn opt_vec3(args: &Value, key: &str) -> Result<Option<[f32; 3]>, String> {
    let Some(v) = args.get(key) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    let Some(arr) = v.as_array() else {
        return Err(format!("`{key}` must be an array of 3 numbers"));
    };
    if arr.len() != 3 {
        return Err(format!("`{key}` must have exactly 3 elements"));
    }
    let mut out = [0.0_f32; 3];
    for (i, item) in arr.iter().enumerate() {
        let Some(n) = item.as_f64() else {
            return Err(format!("`{key}[{i}]` must be a finite number"));
        };
        if !n.is_finite() {
            return Err(format!("`{key}[{i}]` must be finite"));
        }
        out[i] = n as f32;
    }
    Ok(Some(out))
}

fn opt_instance_ids(args: &Value, key: &str) -> Result<Option<HashSet<InstanceId>>, String> {
    let Some(v) = args.get(key) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    let Some(arr) = v.as_array() else {
        return Err(format!("`{key}` must be an array of integer instance IDs"));
    };
    let mut set = HashSet::with_capacity(arr.len());
    for item in arr {
        let Some(n) = item.as_u64() else {
            return Err(format!("`{key}` must contain non-negative integer IDs"));
        };
        let id = u32::try_from(n).map_err(|_| format!("`{key}` contains out-of-range ID"))?;
        set.insert(InstanceId(id));
    }
    Ok(Some(set))
}

fn opt_part_ids(args: &Value, key: &str) -> Result<Option<Vec<PartId>>, String> {
    let Some(v) = args.get(key) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    let Some(arr) = v.as_array() else {
        return Err(format!("`{key}` must be an array of integer part IDs"));
    };
    let mut ids = Vec::with_capacity(arr.len());
    for item in arr {
        let Some(n) = item.as_u64() else {
            return Err(format!("`{key}` must contain non-negative integer IDs"));
        };
        let id = u32::try_from(n).map_err(|_| format!("`{key}` contains out-of-range ID"))?;
        ids.push(PartId(id));
    }
    Ok(Some(ids))
}

fn parse_machine(args: &Value) -> Result<Option<MachineProfile>, String> {
    let Some(kind) = opt_str(args, "machine") else {
        return Ok(None);
    };
    let profile = match kind {
        "formiga_p110" => MachineProfile::FormigaP110,
        "farsoon_ht403p" => MachineProfile::FarsoonHT403P,
        "custom" => {
            let name = opt_str(args, "name").unwrap_or("Custom Chamber");
            let size = opt_vec3(args, "size_mm")?.unwrap_or([200.0, 250.0, 330.0]);
            MachineProfile::custom(name, size)
        }
        other => return Err(format!("unknown machine profile `{other}`")),
    };
    Ok(Some(profile))
}

fn parse_bed_origin(args: &Value) -> Result<Option<BedOrigin>, String> {
    match opt_str(args, "bed_origin") {
        None => Ok(None),
        Some("front_left") => Ok(Some(BedOrigin::FrontLeft)),
        Some("center") => Ok(Some(BedOrigin::Center)),
        Some(other) => Err(format!("unknown bed_origin `{other}`")),
    }
}

fn sanitize_filename_stem(raw: &str) -> String {
    let cleaned: String = raw
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' || c == '.' {
                c
            } else {
                '_'
            }
        })
        .collect();
    let trimmed = cleaned.trim_matches(|c| c == '.' || c == '_');
    if trimmed.is_empty() {
        "part".to_owned()
    } else {
        trimmed.to_owned()
    }
}

/// Dispatch an MCP tool call to its handler.
pub(crate) fn dispatch(
    mcp: &mut NestCraftMcp,
    name: &str,
    args: &Value,
    progress: Option<&ProgressReporter>,
) -> Value {
    let result = match name {
        "job_new" => handle_job_new(mcp, args),
        "job_open" => handle_job_open(mcp, args),
        "job_save" => handle_job_save(mcp, args),
        "job_inspect" => handle_job_inspect(mcp, args),
        "configure_machine" => handle_configure_machine(mcp, args),
        "import_parts" => handle_import_parts(mcp, args),
        "add_primitive" => handle_add_primitive(mcp, args),
        "manage_parts" => handle_manage_parts(mcp, args),
        "nest_2d" => handle_nest_2d(mcp, args),
        "nest_3d" => handle_nest_3d(mcp, args, progress),
        "gravity_settle" => handle_gravity_settle(mcp, args),
        "check_manifold" => handle_check_manifold(mcp, args),
        "check_collisions" => handle_check_collisions(mcp, args),
        "check_interlocking" => handle_check_interlocking(mcp, args),
        "analyze_build" => handle_analyze_build(mcp, args),
        "generate_quote" => handle_generate_quote(mcp, args, progress),
        "generate_cleaning_sheet" => handle_generate_cleaning_sheet(mcp, args),
        "export_job" => handle_export_job(mcp, args),
        "undo" => handle_undo(mcp),
        "redo" => handle_redo(mcp),
        other => Err(format!("unknown tool `{other}`")),
    };
    match result {
        Ok(val) => ok_json(val),
        Err(msg) => err_msg(msg),
    }
}

fn handle_job_new(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let machine = parse_machine(args)?.unwrap_or(MachineProfile::FormigaP110);
    let mut job = BuildJob::new(machine);
    if let Some(origin) = parse_bed_origin(args)? {
        job.bed_origin = origin;
    } else if job.machine.is_farsoon() {
        job.bed_origin = BedOrigin::Center;
    }
    if let Some(c) = opt_f32(args, "clearance_mm")? {
        job.clearance_mm = c.clamp(0.0, 100.0);
    }
    if let Some(w) = opt_f32(args, "wall_margin_mm")? {
        job.wall_margin_mm = w.clamp(0.0, 100.0);
    }
    if let Some(z) = opt_f32(args, "min_z_mm")? {
        job.min_z_mm = z.clamp(0.0, 100.0);
    }

    if let Some(mat) = opt_str(args, "material_id") {
        job.material_id = mat.to_owned();
    }

    let quoting = QuotingConfig::for_job(&job);

    mcp.job = job;
    mcp.quoting = quoting;
    mcp.current_path = None;
    mcp.undo_stack.clear();
    mcp.redo_stack.clear();

    Ok(mcp.job_summary_json())
}

fn handle_job_open(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let raw = opt_str(args, "path").ok_or_else(|| "missing `path`".to_owned())?;
    let path = mcp.scope.resolve_read(raw)?;
    let bytes =
        std::fs::read(&path).map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
    let job = nestc::read_nestc(&bytes)
        .map_err(|e| format!("failed to parse `.nestc` `{}`: {e}", path.display()))?;
    mcp.quoting = QuotingConfig::for_job(&job);
    mcp.job = job;
    mcp.current_path = Some(path);
    mcp.undo_stack.clear();
    mcp.redo_stack.clear();
    Ok(mcp.job_summary_json())
}

fn handle_job_save(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let path = if let Some(raw) = opt_str(args, "path") {
        mcp.scope.resolve_write(raw)?
    } else if let Some(cur) = &mcp.current_path {
        mcp.scope.resolve_write(&cur.to_string_lossy())?
    } else {
        return Err("missing `path` (no current project path set)".to_owned());
    };
    let bytes = nestc::write_nestc(&mcp.job).map_err(|e| format!("failed to encode `.nestc`: {e}"))?;
    std::fs::write(&path, &bytes)
        .map_err(|e| format!("failed to write `{}`: {e}", path.display()))?;
    mcp.current_path = Some(path.clone());
    Ok(json!({
        "saved_path": path.display().to_string(),
        "bytes": bytes.len(),
        "part_prototypes": mcp.job.parts.len(),
        "total_instances": mcp.job.instances.len(),
    }))
}

fn handle_job_inspect(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let include_parts = opt_bool(args, "include_parts").unwrap_or(true);
    let mut out = mcp.job_summary_json();
    if include_parts && let Some(obj) = out.as_object_mut() {
        let details = mcp.job_parts_json();
        obj.insert("parts".to_owned(), details["parts"].clone());
        obj.insert("instances".to_owned(), details["instances"].clone());
    }
    Ok(out)
}

fn handle_configure_machine(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    mcp.push_undo();
    if let Some(machine) = parse_machine(args)? {
        mcp.job.machine = machine;
        mcp.quoting.apply_machine_defaults(&mcp.job.machine);
    }
    if let Some(origin) = parse_bed_origin(args)? {
        mcp.job.bed_origin = origin;
    }
    if let Some(c) = opt_f32(args, "clearance_mm")? {
        mcp.job.clearance_mm = c.clamp(0.0, 100.0);
    }
    if let Some(w) = opt_f32(args, "wall_margin_mm")? {
        mcp.job.wall_margin_mm = w.clamp(0.0, 100.0);
    }
    if let Some(z) = opt_f32(args, "min_z_mm")? {
        mcp.job.min_z_mm = z.clamp(0.0, 100.0);
    }
    if let Some(mat) = opt_str(args, "material_id") {
        mcp.job.material_id = mat.to_owned();
    }
    Ok(mcp.job_summary_json())
}

fn handle_import_parts(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let paths_val = args
        .get("paths")
        .and_then(Value::as_array)
        .ok_or_else(|| "`paths` must be a non-empty array of file paths".to_owned())?;
    if paths_val.is_empty() {
        return Err("`paths` must not be empty".to_owned());
    }
    let qty = opt_u32(args, "quantity")?.unwrap_or(1).clamp(1, MAX_IMPORT_QTY as u32) as usize;
    let auto_repair = opt_bool(args, "repair").unwrap_or(false);

    // Pre-validate and resolve every path before mutating the job.
    let mut resolved_paths = Vec::with_capacity(paths_val.len());
    for item in paths_val {
        let Some(raw) = item.as_str() else {
            return Err("each entry in `paths` must be a string".to_owned());
        };
        resolved_paths.push(mcp.scope.resolve_read(raw)?);
    }

    mcp.push_undo();
    let mut imported = Vec::new();
    for path in resolved_paths {
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .map(|s| s.to_ascii_lowercase())
            .unwrap_or_default();
        let bytes =
            std::fs::read(&path).map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
        let stem = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("Imported Part")
            .to_owned();

        let meshes: Vec<(String, Arc<nestcraft_core::model::TriMesh>)> = match ext.as_str() {
            "stl" => {
                let mesh = stl::parse_stl(&bytes)
                    .map_err(|e| format!("failed to parse STL `{}`: {e}", path.display()))?;
                vec![(stem, Arc::new(mesh))]
            }
            "3mf" => {
                let items = threemf::read_threemf(&bytes)
                    .map_err(|e| format!("failed to parse 3MF `{}`: {e}", path.display()))?;
                items
                    .into_iter()
                    .map(|it| {
                        let name = if it.name.trim().is_empty() {
                            stem.clone()
                        } else {
                            it.name
                        };
                        (name, it.mesh)
                    })
                    .collect()
            }
            "step" | "stp" => {
                let file_name = path
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or("part.step");
                let items = crate::step_import::read_step(&bytes, file_name)
                    .map_err(|e| format!("failed to parse STEP `{}`: {e}", path.display()))?;
                items
                    .into_iter()
                    .map(|it| {
                        let name = if it.name.trim().is_empty() {
                            stem.clone()
                        } else {
                            it.name
                        };
                        (name, it.mesh)
                    })
                    .collect()
            }
            _ => {
                return Err(format!(
                    "unsupported file extension `.{ext}` for `{}` (expected `.stl`, `.3mf`, `.step`, or `.stp`)",
                    path.display()
                ));
            }
        };

        for (name, mut mesh) in meshes {
            let mut report = manifold::analyze_mesh(&mesh);
            let mut repaired = false;
            if auto_repair
                && !report.is_watertight_manifold()
                && let Ok((fixed, _)) = manifold::repair_mesh(&mesh)
            {
                mesh = Arc::new(fixed);
                report = manifold::analyze_mesh(&mesh);
                repaired = true;
            }
            let dims = mesh.dimensions();
            let vol_cm3 = mesh.volume_mm3 / 1000.0;
            let (part_id, reused) = mcp.job.add_or_reuse_part(name.clone(), mesh);
            let part_color = crate::viewport::next_import_color(&mcp.job, part_id);
            let mut inst_ids = Vec::with_capacity(qty);
            for _ in 0..qty {
                let iid = mcp
                    .job
                    .add_instance_on_floor_next(part_id)
                    .map_err(|e| format!("failed to place instance for `{name}`: {e}"))?;
                mcp.job.set_instance_color(iid, Some(part_color));
                inst_ids.push(iid.0);
            }
            imported.push(json!({
                "name": name,
                "part_id": part_id.0,
                "reused_prototype": reused,
                "instance_ids": inst_ids,
                "dimensions_mm": dims,
                "volume_cm3": vol_cm3,
                "is_watertight": report.is_watertight_manifold(),
                "repaired": repaired,
            }));
        }
    }

    Ok(json!({
        "imported": imported,
        "total_instances": mcp.job.instances.len(),
    }))
}

fn handle_add_primitive(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let shape_kind = opt_str(args, "shape").ok_or_else(|| "missing `shape`".to_owned())?;
    let qty = opt_u32(args, "quantity")?.unwrap_or(1).clamp(1, MAX_IMPORT_QTY as u32) as usize;

    let shape = match shape_kind {
        "box" => ParametricShape::Box {
            width_mm: opt_f32(args, "width_mm")?.unwrap_or(40.0),
            depth_mm: opt_f32(args, "depth_mm")?.unwrap_or(30.0),
            height_mm: opt_f32(args, "height_mm")?.unwrap_or(20.0),
        },
        "cylinder" => ParametricShape::Cylinder {
            diameter_mm: opt_f32(args, "diameter_mm")?.unwrap_or(30.0),
            height_mm: opt_f32(args, "height_mm")?.unwrap_or(40.0),
            segments: opt_u32(args, "segments")?.unwrap_or(48).clamp(8, 128),
        },
        "polygon" => ParametricShape::Polygon {
            sides: opt_u32(args, "sides")?.unwrap_or(6).clamp(3, 64),
            diameter_mm: opt_f32(args, "diameter_mm")?.unwrap_or(30.0),
            height_mm: opt_f32(args, "height_mm")?.unwrap_or(20.0),
        },
        "tube" => ParametricShape::Tube {
            outer_diameter_mm: opt_f32(args, "diameter_mm")?.unwrap_or(30.0),
            inner_diameter_mm: opt_f32(args, "inner_diameter_mm")?.unwrap_or(16.0),
            height_mm: opt_f32(args, "height_mm")?.unwrap_or(40.0),
            segments: opt_u32(args, "segments")?.unwrap_or(48).clamp(8, 128),
        },
        "sphere" => ParametricShape::Sphere {
            diameter_mm: opt_f32(args, "diameter_mm")?.unwrap_or(30.0),
            segments: opt_u32(args, "segments")?.unwrap_or(32).clamp(8, 128),
        },
        "dogbone" => ParametricShape::Dogbone {
            length_mm: opt_f32(args, "width_mm")?.unwrap_or(150.0),
            gauge_width_mm: 10.0,
            tab_width_mm: opt_f32(args, "depth_mm")?.unwrap_or(20.0),
            gauge_length_mm: 60.0,
            shoulder_radius_mm: 25.0,
            thickness_mm: opt_f32(args, "height_mm")?.unwrap_or(4.0),
        },
        other => return Err(format!("unknown primitive shape `{other}`")),
    };

    let mesh = generate_primitive_mesh(&shape)
        .map_err(|e| format!("failed to generate primitive `{shape_kind}`: {e}"))?;
    let name = opt_str(args, "name")
        .map(str::to_owned)
        .unwrap_or_else(|| shape.default_name());
    let dims = mesh.dimensions();
    let vol_cm3 = mesh.volume_mm3 / 1000.0;

    mcp.push_undo();
    let (part_id, _) = mcp.job.add_or_reuse_part(name.clone(), Arc::new(mesh));
    let mut inst_ids = Vec::with_capacity(qty);
    for _ in 0..qty {
        let iid = mcp
            .job
            .add_instance_on_floor_next(part_id)
            .map_err(|e| format!("failed to place primitive instance: {e}"))?;
        inst_ids.push(iid.0);
    }

    Ok(json!({
        "name": name,
        "part_id": part_id.0,
        "instance_ids": inst_ids,
        "dimensions_mm": dims,
        "volume_cm3": vol_cm3,
    }))
}

fn handle_manage_parts(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let action = opt_str(args, "action").ok_or_else(|| "missing `action`".to_owned())?;
    match action {
        "duplicate" => {
            let id = InstanceId(
                opt_u32(args, "instance_id")?
                    .ok_or_else(|| "`duplicate` requires `instance_id`".to_owned())?,
            );
            let count = opt_u32(args, "count")?.unwrap_or(1).clamp(1, MAX_IMPORT_QTY as u32) as usize;
            mcp.push_undo();
            let created = mcp
                .job
                .duplicate_instance(id, count)
                .map_err(|e| format!("duplicate failed: {e}"))?;
            Ok(json!({
                "created_instance_ids": created.iter().map(|i| i.0).collect::<Vec<_>>(),
                "total_instances": mcp.job.instances.len(),
            }))
        }
        "remove" => {
            let ids = opt_instance_ids(args, "instance_ids")?
                .ok_or_else(|| "`remove` requires `instance_ids`".to_owned())?;
            mcp.push_undo();
            let mut removed = 0usize;
            for id in ids {
                if mcp.job.remove_instance(id) {
                    removed += 1;
                }
            }
            mcp.job.prune_unused_parts();
            mcp.job.remove_empty_groups();
            Ok(json!({
                "removed_count": removed,
                "total_instances": mcp.job.instances.len(),
            }))
        }
        "move" => {
            let id = InstanceId(
                opt_u32(args, "instance_id")?
                    .ok_or_else(|| "`move` requires `instance_id`".to_owned())?,
            );
            let pos = opt_vec3(args, "position_mm")?;
            let delta = opt_vec3(args, "delta_mm")?;
            if pos.is_none() && delta.is_none() {
                return Err("`move` requires either `position_mm` or `delta_mm`".to_owned());
            }
            if mcp.job.instance(id).is_none() {
                return Err(format!("instance {} not found", id.0));
            }
            mcp.push_undo();
            let mut new_pos = [0.0_f32; 3];
            if let Some(inst) = mcp.job.instances.iter_mut().find(|i| i.id == id) {
                let cur = inst.translation();
                new_pos = if let Some(p) = pos {
                    p
                } else if let Some(d) = delta {
                    [cur[0] + d[0], cur[1] + d[1], cur[2] + d[2]]
                } else {
                    cur
                };
                inst.set_translation(new_pos);
            }
            Ok(json!({
                "instance_id": id.0,
                "translation_mm": new_pos,
            }))
        }
        "rotate" => {
            let id = InstanceId(
                opt_u32(args, "instance_id")?
                    .ok_or_else(|| "`rotate` requires `instance_id`".to_owned())?,
            );
            let use_min_bbox = opt_bool(args, "min_bbox").unwrap_or(false);
            let euler = opt_vec3(args, "euler_deg")?;
            if !use_min_bbox && euler.is_none() {
                return Err("`rotate` requires `euler_deg` or `min_bbox: true`".to_owned());
            }
            let Some(inst_snapshot) = mcp.job.instance(id).cloned() else {
                return Err(format!("instance {} not found", id.0));
            };
            if inst_snapshot.constraint == RotationConstraint::Fixed {
                return Err(format!("instance {} has Fixed rotation constraint", id.0));
            }
            mcp.push_undo();
            if use_min_bbox {
                let Some(mesh) = mcp.job.part(inst_snapshot.part_id).map(|p| p.mesh.clone()) else {
                    return Err(format!("part prototype for instance {} not found", id.0));
                };
                let rot = min_bbox_orientation(&mesh);
                let old_wb = inst_snapshot.mesh_world_bounds(&mesh);
                let old_center = [
                    0.5 * (old_wb[0][0] + old_wb[1][0]),
                    0.5 * (old_wb[0][1] + old_wb[1][1]),
                    0.5 * (old_wb[0][2] + old_wb[1][2]),
                ];
                let mut tf = [
                    [rot[0][0], rot[0][1], rot[0][2], 0.0],
                    [rot[1][0], rot[1][1], rot[1][2], 0.0],
                    [rot[2][0], rot[2][1], rot[2][2], 0.0],
                ];
                let new_wb = mesh.world_bounds(&tf);
                let new_center = [
                    0.5 * (new_wb[0][0] + new_wb[1][0]),
                    0.5 * (new_wb[0][1] + new_wb[1][1]),
                    0.5 * (new_wb[0][2] + new_wb[1][2]),
                ];
                tf[0][3] = old_center[0] - new_center[0];
                tf[1][3] = old_center[1] - new_center[1];
                tf[2][3] = old_center[2] - new_center[2];
                if let Some(inst) = mcp.job.instances.iter_mut().find(|i| i.id == id) {
                    inst.transform = tf;
                }
            } else if let Some(e) = euler {
                let t = inst_snapshot.translation();
                let tf = transform_from_translation_euler_deg(t, e);
                if let Some(inst) = mcp.job.instances.iter_mut().find(|i| i.id == id) {
                    inst.transform = tf;
                }
            }
            let updated_euler = mcp
                .job
                .instance(id)
                .map(|i| i.euler_deg())
                .unwrap_or([0.0; 3]);
            Ok(json!({
                "instance_id": id.0,
                "euler_deg": updated_euler,
            }))
        }
        "scale" => {
            let id = InstanceId(
                opt_u32(args, "instance_id")?
                    .ok_or_else(|| "`scale` requires `instance_id`".to_owned())?,
            );
            let factors = opt_vec3(args, "factors")?
                .ok_or_else(|| "`scale` requires `factors: [sx, sy, sz]`".to_owned())?;
            mcp.push_undo();
            let new_part_id = mcp
                .job
                .scale_instance(id, factors)
                .map_err(|e| format!("scale failed: {e}"))?;
            Ok(json!({
                "instance_id": id.0,
                "part_id": new_part_id.0,
                "factors": factors,
            }))
        }
        "drop_to_floor" => {
            let target_ids: Vec<InstanceId> = match opt_instance_ids(args, "instance_ids")? {
                Some(set) => set.into_iter().collect(),
                None => mcp.job.instances.iter().map(|i| i.id).collect(),
            };
            mcp.push_undo();
            let mut moved = 0usize;
            for id in target_ids {
                if mcp.job.drop_instance_to_floor(id) {
                    moved += 1;
                }
            }
            Ok(json!({ "dropped_count": moved }))
        }
        "center_xy" => {
            let target_ids: Vec<InstanceId> = match opt_instance_ids(args, "instance_ids")? {
                Some(set) => set.into_iter().collect(),
                None => mcp.job.instances.iter().map(|i| i.id).collect(),
            };
            mcp.push_undo();
            let mut centered = 0usize;
            for id in target_ids {
                if mcp.job.center_instance_xy(id) {
                    centered += 1;
                }
            }
            Ok(json!({ "centered_count": centered }))
        }
        "set_constraint" => {
            let constraint = match opt_str(args, "constraint") {
                Some("free") => RotationConstraint::Free,
                Some("z_only") => RotationConstraint::ZOnly,
                Some("fixed") => RotationConstraint::Fixed,
                Some(other) => return Err(format!("unknown constraint `{other}`")),
                None => return Err("`set_constraint` requires `constraint`".to_owned()),
            };
            let filter = opt_instance_ids(args, "instance_ids")?;
            mcp.push_undo();
            let mut updated = 0usize;
            for inst in &mut mcp.job.instances {
                if filter.as_ref().is_none_or(|f| f.contains(&inst.id)) {
                    inst.constraint = constraint;
                    updated += 1;
                }
            }
            Ok(json!({
                "updated_count": updated,
                "constraint": format!("{constraint:?}"),
            }))
        }
        "repair" => {
            let filter = opt_part_ids(args, "part_ids")?;
            let target_ids: Vec<PartId> = match filter {
                Some(ids) => ids,
                None => mcp.job.parts.iter().map(|p| p.id).collect(),
            };
            mcp.push_undo();
            let mut repaired = Vec::new();
            for pid in target_ids {
                let Some(proto) = mcp.job.part(pid) else {
                    continue;
                };
                let before = manifold::analyze_mesh(&proto.mesh);
                if before.is_watertight_manifold() {
                    continue;
                }
                let name = proto.name.clone();
                let mesh_clone = proto.mesh.clone();
                match manifold::repair_mesh(&mesh_clone) {
                    Ok((fixed, summary)) => {
                        let after = manifold::analyze_mesh(&fixed);
                        mcp.job.replace_part_mesh(pid, Arc::new(fixed));
                        repaired.push(json!({
                            "part_id": pid.0,
                            "name": name,
                            "welded_vertices": summary.welded_vertices,
                            "removed_degenerate_tris": summary.removed_degenerate_tris,
                            "removed_non_manifold_tris": summary.removed_non_manifold_tris,
                            "is_watertight_after": after.is_watertight_manifold(),
                        }));
                    }
                    Err(e) => {
                        repaired.push(json!({
                            "part_id": pid.0,
                            "name": name,
                            "error": e.to_string(),
                        }));
                    }
                }
            }
            Ok(json!({ "repaired": repaired }))
        }
        other => Err(format!("unknown action `{other}`")),
    }
}

fn handle_nest_2d(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let mut cfg = Nest2dConfig {
        min_distance_mm: mcp.job.clearance_mm,
        wall_margin_mm: mcp.job.wall_margin_mm,
        selected_only: false,
        ..Nest2dConfig::default()
    };
    if let Some(v) = opt_f32(args, "min_distance_mm")? {
        cfg.min_distance_mm = v.clamp(0.0, 100.0);
    }
    if let Some(v) = opt_f32(args, "resolution_mm")? {
        cfg.resolution_mm = v.clamp(0.25, 10.0);
    }
    if let Some(v) = opt_f32(args, "wall_margin_mm")? {
        cfg.wall_margin_mm = v.clamp(0.0, 100.0);
    }
    if let Some(step) = opt_u32(args, "rotation_step_deg")? {
        cfg.rotation_step_deg = (step as u16).min(360);
    }
    if let Some(target) = opt_str(args, "target") {
        cfg.target = match target {
            "platform" => Nest2dTarget::ToPlatform,
            "in_place" => Nest2dTarget::InPlaceOutsidePlatform,
            other => return Err(format!("unknown target `{other}`")),
        };
    }
    if let Some(v) = opt_bool(args, "drop_to_min_z") {
        cfg.drop_to_min_z = v;
    }
    if let Some(v) = opt_bool(args, "avoid_no_build_zone") {
        cfg.avoid_no_build_zone = v;
    }
    if let Some(v) = opt_bool(args, "use_min_bbox") {
        cfg.use_min_bbox = v;
    }
    let subset = opt_instance_ids(args, "instance_ids")?;
    cfg.selected_only = subset.as_ref().is_some_and(|s| !s.is_empty());

    mcp.push_undo();
    let res = nest_2d(&mut mcp.job, &cfg, subset.as_ref())
        .map_err(|e| format!("2D nesting failed: {e}"))?;
    Ok(json!({
        "placed_count": res.placed_count,
        "overflow_count": res.overflow_count,
        "used_area_pct": res.used_area_pct,
        "elapsed_ms": res.elapsed_ms,
        "max_z_mm": mcp.job.max_z_mm(),
    }))
}

fn handle_nest_3d(
    mcp: &mut NestCraftMcp,
    args: &Value,
    progress: Option<&ProgressReporter>,
) -> Result<Value, String> {
    let mut cfg = Nest3dConfig::from_job(&mcp.job);
    cfg.selected_only = false;

    if let Some(preset) = opt_str(args, "preset") {
        let p = match preset {
            "fast" => Nest3dPreset::Fast,
            "balanced" => Nest3dPreset::Balanced,
            "refined" => Nest3dPreset::Refined,
            other => return Err(format!("unknown preset `{other}`")),
        };
        cfg.apply_preset(p);
    }
    if let Some(v) = opt_f32(args, "min_distance_mm")? {
        cfg.min_distance_mm = v.clamp(0.0, 100.0);
    }
    if let Some(v) = opt_f32(args, "resolution_mm")? {
        cfg.resolution_mm = v.clamp(1.0, 10.0);
    }
    if let Some(v) = opt_f32(args, "wall_margin_mm")? {
        cfg.wall_margin_mm = v.clamp(0.0, 100.0);
    }
    if let Some(v) = opt_f32(args, "min_z_mm")? {
        cfg.min_z_mm = v.clamp(0.0, 100.0);
    }
    if let Some(v) = opt_f32(args, "max_z_limit_mm")? {
        cfg.max_z_limit_mm = Some(v.clamp(1.0, 2000.0));
    }
    if let Some(v) = opt_bool(args, "prevent_interlocking") {
        cfg.prevent_interlocking = v;
    }
    if let Some(v) = opt_bool(args, "allow_open_cavities") {
        cfg.allow_open_cavities = v;
    }
    if let Some(v) = opt_bool(args, "avoid_no_build_zone") {
        cfg.avoid_no_build_zone = v;
    }
    if let Some(v) = opt_bool(args, "gravity_settle_after") {
        cfg.gravity_settle_after = v;
    }
    if let Some(v) = opt_bool(args, "keep_in_bounds_fixed") {
        cfg.keep_in_bounds_fixed = v;
    }
    if let Some(v) = opt_f32(args, "time_limit_secs")? {
        cfg.time_limit_secs = v.clamp(1.0, 300.0);
    }
    if let Some(v) = opt_f32(args, "part_time_limit_secs")? {
        cfg.part_time_limit_secs = if v <= 0.0 { 0.0 } else { v.clamp(0.5, 3600.0) };
    }
    let subset = opt_instance_ids(args, "instance_ids")?;
    cfg.selected_only = subset.as_ref().is_some_and(|s| !s.is_empty());

    mcp.push_undo();
    let cb = |p: nestcraft_core::nest3d::Nest3dProgress| {
        if let Some(rep) = progress {
            let total = p.total.max(1) as f64;
            rep.report(p.done as f64, Some(total), Some(&p.label));
        }
    };
    let progress_ref: Option<&(dyn Fn(nestcraft_core::nest3d::Nest3dProgress) + Sync)> =
        if progress.is_some() { Some(&cb) } else { None };

    let res = nest_3d_with_callbacks(&mut mcp.job, &cfg, subset.as_ref(), None, None, progress_ref)
        .map_err(|e| format!("3D nesting failed: {e}"))?;

    Ok(json!({
        "placed_count": res.placed_count,
        "overflow_count": res.overflow_count,
        "fixed_count": res.fixed_count,
        "max_z_mm": res.max_z_mm,
        "packing_density_pct": res.packing_density_pct,
        "interlock_rejected_attempts": res.interlock_rejected_attempts,
        "exact_gate_repairs": res.exact_gate_repairs,
        "stopped_early": res.stopped_early,
        "elapsed_ms": res.elapsed_ms,
    }))
}

fn handle_gravity_settle(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let mut cfg = GravitySettleConfig::from_job(&mcp.job);
    if let Some(v) = opt_f32(args, "min_distance_mm")? {
        cfg.min_distance_mm = v.clamp(0.0, 100.0);
    }
    if let Some(v) = opt_f32(args, "wall_margin_mm")? {
        cfg.wall_margin_mm = v.clamp(0.0, 100.0);
    }
    if let Some(v) = opt_f32(args, "min_z_mm")? {
        cfg.min_z_mm = v.clamp(0.0, 100.0);
    }
    if let Some(v) = opt_f32(args, "max_z_limit_mm")? {
        cfg.max_z_limit_mm = Some(v.clamp(1.0, 2000.0));
    }
    if let Some(v) = opt_bool(args, "allow_micro_rotations") {
        cfg.allow_micro_rotations = v;
    }
    let subset = opt_instance_ids(args, "instance_ids")?;
    cfg.selected_only = subset.as_ref().is_some_and(|s| !s.is_empty());

    mcp.push_undo();
    let res = gravity_settle(&mut mcp.job, &cfg, subset.as_ref(), None)
        .map_err(|e| format!("gravity settle failed: {e}"))?;

    Ok(json!({
        "initial_max_z_mm": res.max_z_before_mm,
        "final_max_z_mm": res.max_z_after_mm,
        "z_reduction_mm": res.max_z_before_mm - res.max_z_after_mm,
        "moved_count": res.moved_count,
        "elapsed_ms": res.elapsed_ms,
    }))
}

fn handle_check_manifold(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let filter = opt_part_ids(args, "part_ids")?;
    let mut reports = Vec::new();
    let mut all_watertight = true;
    for part in &mcp.job.parts {
        if let Some(ids) = &filter
            && !ids.contains(&part.id)
        {
            continue;
        }
        let r = manifold::analyze_mesh(&part.mesh);
        let ok = r.is_watertight_manifold();
        if !ok {
            all_watertight = false;
        }
        reports.push(json!({
            "part_id": part.id.0,
            "name": part.name,
            "is_watertight": ok,
            "triangles": r.triangle_count,
            "vertices": r.vertex_count,
            "shells": r.shell_count,
            "boundary_edges": r.boundary_edge_count,
            "non_manifold_edges": r.non_manifold_edge_count,
            "flipped_edges": r.flipped_edge_count,
            "degenerate_triangles": r.degenerate_triangle_count,
        }));
    }
    Ok(json!({
        "all_watertight": all_watertight,
        "parts": reports,
    }))
}

fn handle_check_collisions(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let exact_bvh = opt_bool(args, "exact_bvh").unwrap_or(false);
    if exact_bvh {
        let pairs = collision::detect_exact_bvh_bed_collisions(&mcp.job, None);
        let json_pairs: Vec<Value> = pairs
            .iter()
            .map(|p| {
                json!({
                    "a": p.a.0,
                    "b": p.b.0,
                    "is_hard_intersection": p.is_hard_intersection,
                })
            })
            .collect();
        return Ok(json!({
            "mode": "exact_bvh",
            "has_collisions": !pairs.is_empty(),
            "pair_count": pairs.len(),
            "pairs": json_pairs,
        }));
    }

    let pitch = opt_f32(args, "voxel_pitch_mm")?.unwrap_or(2.0).clamp(1.0, 10.0);
    let report = collision::detect_collisions(&mcp.job, None, pitch);
    let json_pairs: Vec<Value> = report
        .pairs
        .iter()
        .map(|p| {
            json!({
                "a": p.a.0,
                "b": p.b.0,
                "is_hard_intersection": p.is_hard_intersection,
            })
        })
        .collect();
    Ok(json!({
        "mode": "clearance",
        "clearance_mm": report.clearance_mm,
        "has_collisions": !report.pairs.is_empty(),
        "pair_count": report.pairs.len(),
        "pairs": json_pairs,
    }))
}

fn handle_check_interlocking(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let res_mm = opt_f32(args, "resolution_mm")?.unwrap_or(2.0).clamp(0.5, 5.0);
    let max_bfs = opt_u32(args, "max_bfs_states")?.unwrap_or(4096) as usize;
    let cfg = InterlockConfig {
        max_bfs_states: max_bfs.clamp(128, 65_536),
        use_diagonals: true,
    };
    let report = detect_interlocking(&mcp.job, res_mm, &cfg, None, None)
        .map_err(|e| format!("interlocking check failed: {e}"))?;
    let clusters: Vec<Vec<u32>> = report
        .trapped_clusters
        .iter()
        .map(|c| c.iter().map(|id| id.0).collect())
        .collect();
    Ok(json!({
        "has_interlocking": !report.trapped_ids.is_empty(),
        "trapped_count": report.trapped_ids.len(),
        "trapped_clusters": clusters,
        "peeling_order": report.peeling_order.iter().map(|id| id.0).collect::<Vec<_>>(),
        "checked_components": report.checked_components,
    }))
}

fn handle_analyze_build(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let kind = opt_str(args, "kind").ok_or_else(|| "missing `kind`".to_owned())?;
    match kind {
        "slices" => {
            let step = opt_f32(args, "layer_step_mm")?.unwrap_or(1.0).clamp(0.1, 20.0);
            let dist = SliceDistribution::compute(&mcp.job, step);
            Ok(json!({
                "kind": "slices",
                "layer_step_mm": dist.layer_step_mm,
                "z_min_mm": dist.z_min_mm,
                "z_max_mm": dist.z_max_mm,
                "bed_area_mm2": dist.bed_area_mm2,
                "peak_area_mm2": dist.peak_area_mm2,
                "peak_z_mm": dist.peak_z_mm,
                "mean_area_mm2": dist.mean_area_mm2,
                "excluded_oob_count": dist.excluded_oob_count,
                "layer_count": dist.layers.len(),
            }))
        }
        "thermal" => {
            let rep = ThermalMapReport::compute(&mcp.job);
            let hottest: Vec<Value> = rep
                .parts
                .iter()
                .take(20)
                .map(|p| {
                    json!({
                        "instance_id": p.instance_id.0,
                        "name": p.name,
                        "peak_density_pct": p.peak_density_pct,
                        "mean_density_pct": p.mean_density_pct,
                        "hotspot_xyz": p.hotspot_xyz,
                    })
                })
                .collect();
            Ok(json!({
                "kind": "thermal",
                "pitch_mm": rep.pitch_mm,
                "kernel_mm": rep.kernel_mm,
                "peak_density_pct": rep.peak_density_pct,
                "hotspot_xyz": rep.hotspot_xyz,
                "hotspot_part_count": rep.hotspot_part_count,
                "excluded_oob_count": rep.excluded_oob_count,
                "hottest_parts": hottest,
            }))
        }
        other => Err(format!("unknown analysis kind `{other}`")),
    }
}

fn opt_string_vec(args: &Value, key: &str) -> Result<Option<Vec<String>>, String> {
    let Some(v) = args.get(key) else {
        return Ok(None);
    };
    if v.is_null() {
        return Ok(None);
    }
    let Some(arr) = v.as_array() else {
        return Err(format!("`{key}` must be an array of strings"));
    };
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        let Some(s) = item.as_str() else {
            return Err(format!("each entry in `{key}` must be a string"));
        };
        out.push(s.to_owned());
    }
    Ok(Some(out))
}

fn opt_quantities_map(args: &Value) -> Result<HashMap<String, usize>, String> {
    let Some(v) = args.get("quantities") else {
        return Ok(HashMap::new());
    };
    if v.is_null() {
        return Ok(HashMap::new());
    }
    let Some(obj) = v.as_object() else {
        return Err("`quantities` must be an object mapping part name to positive integer".to_owned());
    };
    let mut out = HashMap::with_capacity(obj.len());
    for (k, val) in obj {
        let Some(n) = val.as_u64() else {
            return Err(format!("`quantities.{k}` must be a positive integer"));
        };
        out.insert(k.clone(), (n as usize).clamp(1, MAX_IMPORT_QTY));
    }
    Ok(out)
}

fn parse_workflow_machine(args: &Value, default_auto: bool) -> Result<WorkflowMachineSpec, String> {
    match opt_str(args, "machine") {
        None => Ok(if default_auto {
            WorkflowMachineSpec::Auto
        } else {
            WorkflowMachineSpec::Custom {
                name: String::new(),
                size_mm: [0.0; 3],
            }
        }),
        Some("auto") => Ok(WorkflowMachineSpec::Auto),
        Some("formiga_p110") => Ok(WorkflowMachineSpec::FormigaP110),
        Some("formiga_p100") => Ok(WorkflowMachineSpec::FormigaP100),
        Some("farsoon_ht403p") => Ok(WorkflowMachineSpec::FarsoonHT403P),
        Some("custom") => {
            let name = opt_str(args, "name").unwrap_or("Custom Chamber").to_owned();
            let size_mm = opt_vec3(args, "size_mm")?.unwrap_or([200.0, 250.0, 330.0]);
            Ok(WorkflowMachineSpec::Custom { name, size_mm })
        }
        Some(other) => Err(format!("unknown machine profile `{other}`")),
    }
}

fn parse_workflow_nest(args: &Value, default_nest_3d: bool) -> Result<WorkflowNestMode, String> {
    let preset = opt_str(args, "nest_preset").unwrap_or("balanced");
    // Validate preset early even if nest is overridden.
    let _ = parse_nest3d_preset(preset)?;
    match opt_str(args, "nest") {
        None => {
            if default_nest_3d {
                Ok(WorkflowNestMode::Nest3d {
                    preset: preset.to_owned(),
                })
            } else {
                Ok(WorkflowNestMode::None)
            }
        }
        Some("none") => Ok(WorkflowNestMode::None),
        Some("2d") => Ok(WorkflowNestMode::Nest2d),
        Some("3d") => Ok(WorkflowNestMode::Nest3d {
            preset: preset.to_owned(),
        }),
        Some(other) => Err(format!("unknown nest mode `{other}` (expected '3d', '2d', or 'none')")),
    }
}

fn import_files_into_job(
    job: &mut BuildJob,
    paths: &[PathBuf],
    default_qty: usize,
    quantities: &HashMap<String, usize>,
    auto_repair: bool,
    warnings: &mut Vec<String>,
) -> Result<Vec<ImportedPartAudit>, String> {
    let mut audits = Vec::new();
    for path in paths {
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .map(str::to_ascii_lowercase)
            .unwrap_or_default();
        let bytes =
            std::fs::read(path).map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
        let file_name = path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("part")
            .to_owned();
        let stem = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("Imported Part")
            .to_owned();

        if ext == "nestc" {
            let loaded = nestc::read_nestc(&bytes)
                .map_err(|e| format!("failed to parse `.nestc` `{}`: {e}", path.display()))?;
            *job = loaded;
            for proto in &job.parts {
                let mrep = manifold::analyze_mesh(&proto.mesh);
                let qty = job.instances.iter().filter(|i| i.part_id == proto.id).count();
                audits.push(ImportedPartAudit {
                    name: proto.name.clone(),
                    source: file_name.clone(),
                    qty,
                    dims_mm: proto.mesh.dimensions(),
                    volume_cm3: proto.mesh.volume_mm3 / 1000.0,
                    is_watertight: mrep.is_watertight_manifold(),
                    repaired: false,
                });
            }
            continue;
        }

        let meshes: Vec<(String, Arc<nestcraft_core::model::TriMesh>)> = match ext.as_str() {
            "stl" => {
                let mesh = stl::parse_stl(&bytes)
                    .map_err(|e| format!("failed to parse STL `{}`: {e}", path.display()))?;
                vec![(stem.clone(), Arc::new(mesh))]
            }
            "3mf" => {
                let items = threemf::read_threemf(&bytes)
                    .map_err(|e| format!("failed to parse 3MF `{}`: {e}", path.display()))?;
                items
                    .into_iter()
                    .map(|it| {
                        let name = if it.name.trim().is_empty() {
                            stem.clone()
                        } else {
                            it.name
                        };
                        (name, it.mesh)
                    })
                    .collect()
            }
            "step" | "stp" => {
                let items = crate::step_import::read_step(&bytes, &file_name)
                    .map_err(|e| format!("failed to parse STEP `{}`: {e}", path.display()))?;
                items
                    .into_iter()
                    .map(|it| {
                        let name = if it.name.trim().is_empty() {
                            stem.clone()
                        } else {
                            it.name
                        };
                        (name, it.mesh)
                    })
                    .collect()
            }
            _ => {
                return Err(format!(
                    "unsupported file extension `.{ext}` for `{}` (expected `.stl`, `.3mf`, `.step`, `.stp`, or `.nestc`)",
                    path.display()
                ));
            }
        };

        for (name, mut mesh) in meshes {
            let mut mrep = manifold::analyze_mesh(&mesh);
            let mut repaired = false;
            if auto_repair
                && !mrep.is_watertight_manifold()
                && let Ok((fixed, _)) = manifold::repair_mesh(&mesh)
            {
                mesh = Arc::new(fixed);
                mrep = manifold::analyze_mesh(&mesh);
                repaired = true;
            }
            if !mrep.is_watertight_manifold() {
                warnings.push(format!("Part `{name}` is non-manifold (check mesh integrity)"));
            }
            let qty = lookup_part_quantity(&name, default_qty, quantities)
                .max(lookup_part_quantity(&file_name, default_qty, quantities));
            let dims = mesh.dimensions();
            let vol_cm3 = mesh.volume_mm3 / 1000.0;
            let (part_id, _) = job.add_or_reuse_part(name.clone(), mesh);
            let part_color = crate::viewport::next_import_color(job, part_id);
            for _ in 0..qty {
                let iid = job
                    .add_instance_on_floor_next(part_id)
                    .map_err(|e| format!("failed to place instance for `{name}`: {e}"))?;
                job.set_instance_color(iid, Some(part_color));
            }
            audits.push(ImportedPartAudit {
                name,
                source: file_name.clone(),
                qty,
                dims_mm: dims,
                volume_cm3: vol_cm3,
                is_watertight: mrep.is_watertight_manifold(),
                repaired,
            });
        }
    }
    Ok(audits)
}

fn render_report_assets_headless(job: &BuildJob, cfg: &QuotingConfig, report: &mut BuildReport) {
    report.logo_png = cfg
        .logo_png_path
        .as_deref()
        .and_then(|p| std::fs::read(p).ok());
    report.views = crate::report_views::render_platform_views(job, None);
    report.part_thumbnails = crate::report_views::render_part_thumbnails(job, report, None);
}

fn write_report_file(report: &BuildReport, out_path: &Path, format: &str) -> Result<(), String> {
    match format {
        "pdf" => {
            let bytes = report
                .to_pdf()
                .map_err(|e| format!("failed to render PDF quote: {e}"))?;
            write_bytes_atomic(out_path, &bytes)
                .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))
        }
        "html" => write_bytes_atomic(out_path, report.to_html().as_bytes())
            .map_err(|e| format!("failed to write `{}`: {e}", out_path.display())),
        "csv" => write_bytes_atomic(out_path, report.to_csv().as_bytes())
            .map_err(|e| format!("failed to write `{}`: {e}", out_path.display())),
        "json" => {
            let summary = quote_summary_json(report, None);
            write_bytes_atomic(out_path, summary.to_string().as_bytes())
                .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))
        }
        other => Err(format!("unsupported quote format `{other}`")),
    }
}

struct PlannedQuoteJob {
    quote_dir: PathBuf,
    quote_name: String,
    output_stem: String,
    material_id: String,
    import_paths: Vec<PathBuf>,
    use_session_job: bool,
}

fn handle_generate_quote(
    mcp: &mut NestCraftMcp,
    args: &Value,
    progress: Option<&ProgressReporter>,
) -> Result<Value, String> {
    let headless = opt_bool(args, "headless").unwrap_or(true);
    let scope_str = opt_str(args, "scope").unwrap_or("on_bed_only");
    let scope = parse_quote_scope(Some(scope_str))?;

    let raw_quote_dir = opt_str(args, "quote_dir");
    let raw_quote_dirs = opt_string_vec(args, "quote_dirs")?;
    let raw_paths = opt_string_vec(args, "paths")?;
    let raw_materials = opt_string_vec(args, "materials")?;
    let raw_material_id = opt_str(args, "material_id");
    let raw_output_path = opt_str(args, "output_path");

    // 1. Classify requested materials (skipping non-SLS like SLA/FDM).
    let requested_materials: Vec<String> = if let Some(mats) = raw_materials {
        mats
    } else if let Some(mat) = raw_material_id {
        vec![mat.to_owned()]
    } else {
        Vec::new()
    };

    let (sls_materials, skipped_materials): (Vec<String>, Vec<SkippedMaterial>) =
        if requested_materials.is_empty() {
            (vec![mcp.job.material_id.clone()], Vec::new())
        } else {
            let res = classify_materials(&requested_materials, &mcp.quoting.materials);
            (res.sls_materials, res.skipped_non_sls)
        };

    // 2. Resolve target quote directories (if any).
    let mut target_quote_dirs: Vec<PathBuf> = Vec::new();
    if let Some(qdirs) = raw_quote_dirs {
        for raw in qdirs {
            target_quote_dirs.push(mcp.scope.resolve_dir(&raw)?);
        }
    }
    if let Some(qdir) = raw_quote_dir {
        let resolved = mcp.scope.resolve_dir(qdir)?;
        if !target_quote_dirs.contains(&resolved) {
            target_quote_dirs.push(resolved);
        }
    }

    // 3. If ALL requested materials were non-SLS, do not generate a bogus SLS quote.
    if sls_materials.is_empty() {
        let mut summary_paths = Vec::new();
        let mut explanations = Vec::new();
        let dirs_to_note: Vec<PathBuf> = if target_quote_dirs.is_empty() {
            vec![PathBuf::from(".")]
        } else {
            target_quote_dirs.clone()
        };
        for dir in &dirs_to_note {
            let qname = derive_quote_name(dir);
            let txt_path = if !target_quote_dirs.is_empty() {
                Some(dir.join(format!("{qname}.txt")))
            } else {
                None
            };
            let audit = WorkflowAuditLog {
                quote_name: qname.clone(),
                quote_dir: dir.clone(),
                mode_label: if headless { "Headless" } else { "Windowed GUI" }.to_owned(),
                machine_name: "None (skipped)".to_owned(),
                machine_size_mm: [0.0; 3],
                usable_envelope_mm: [0.0; 3],
                machine_reason: "No SLS material requested".to_owned(),
                material_label: "None (all requested materials were non-SLS)".to_owned(),
                scope_label: format!("{scope:?}"),
                skipped_materials: skipped_materials.clone(),
                imported_parts: Vec::new(),
                oversized_parts: Vec::new(),
                dfm: WorkflowDfmReport::default(),
                nesting: None,
                report_summary: None,
                report_path: None,
                nestc_path: None,
                summary_txt_path: txt_path.clone(),
                opened_in_browser: false,
                warnings: vec![
                    "No SLS materials found to quote; all requested materials were skipped."
                        .to_owned(),
                ],
            };
            let text = format_explanation(&audit);
            if let Some(p) = &txt_path {
                let _ = write_bytes_atomic(p, text.as_bytes());
                summary_paths.push(p.display().to_string());
            }
            explanations.push(text);
        }
        return Ok(json!({
            "mode": if headless { "headless" } else { "windowed" },
            "skipped": true,
            "reason": "All requested materials are non-SLS (SLA/FDM quoting not yet implemented)",
            "skipped_materials": skipped_materials,
            "summary_txt_paths": summary_paths,
            "explanation": explanations.join("\n\n"),
        }));
    }

    // 4. Legacy bare headless call (no quote_dir, no quote_dirs, no paths, no nest, headless == true).
    let has_workflow_opts = !target_quote_dirs.is_empty()
        || raw_paths.is_some()
        || !headless
        || opt_str(args, "nest").is_some()
        || opt_str(args, "machine").is_some()
        || sls_materials.len() > 1;

    if !has_workflow_opts {
        let cfg = mcp.quoting.clone();
        let mut job_for_report = mcp.job.clone();
        if let Some(mat) = sls_materials.first() {
            job_for_report.material_id = mat.clone();
        }
        if let Some(c) = opt_str(args, "customer") {
            job_for_report.metadata.customer = c.to_owned();
        }
        if let Some(p) = opt_str(args, "project") {
            job_for_report.metadata.bed_name = p.to_owned();
        }
        if let Some(o) = opt_str(args, "order_id") {
            job_for_report.metadata.order_number = o.to_owned();
        }
        let opts = QuoteOptions {
            scope,
            ..QuoteOptions::default()
        };
        let mut report = BuildReport::generate_with_options(&job_for_report, &cfg, &opts);
        let mut written_path: Option<String> = None;
        let open_in_browser = opt_bool(args, "open_in_browser").unwrap_or(false);
        let mut opened = false;
        if let Some(raw_out) = raw_output_path {
            let out_path = mcp.scope.resolve_write(raw_out)?;
            let format = opt_str(args, "format").unwrap_or_else(|| {
                match out_path
                    .extension()
                    .and_then(|e| e.to_str())
                    .map(str::to_ascii_lowercase)
                    .as_deref()
                {
                    Some("pdf") => "pdf",
                    Some("csv") => "csv",
                    Some("html" | "htm") => "html",
                    _ => "json",
                }
            });
            if matches!(format, "html" | "pdf") {
                render_report_assets_headless(&job_for_report, &cfg, &mut report);
            }
            write_report_file(&report, &out_path, format)?;
            if open_in_browser && open_file_in_default_app(&out_path).is_ok() {
                opened = true;
            }
            written_path = Some(out_path.display().to_string());
        }
        let mut summary = quote_summary_json(&report, written_path);
        if let Some(obj) = summary.as_object_mut() {
            obj.insert("mode".to_owned(), json!("headless"));
            obj.insert("opened_in_browser".to_owned(), json!(opened));
            if !skipped_materials.is_empty() {
                obj.insert("skipped_materials".to_owned(), json!(skipped_materials));
            }
        }
        return Ok(summary);
    }

    // 5. Full workflow mode (headless or windowed, single or parallel).
    let explicit_paths: Vec<PathBuf> = match raw_paths {
        Some(list) => {
            let mut resolved = Vec::with_capacity(list.len());
            for raw in list {
                resolved.push(mcp.scope.resolve_read(&raw)?);
            }
            resolved
        }
        None => Vec::new(),
    };

    // Derive fallback quote_dir from output_path if needed.
    let mut explicit_stem_override: Option<String> = None;
    if target_quote_dirs.is_empty() {
        if let Some(raw_out) = raw_output_path {
            let resolved_out = mcp.scope.resolve_write(raw_out)?;
            if let Some(parent) = resolved_out.parent() {
                target_quote_dirs.push(parent.to_path_buf());
            }
            if let Some(stem) = resolved_out.file_stem().and_then(|s| s.to_str()) {
                explicit_stem_override = Some(stem.to_owned());
            }
        } else if !headless {
            return Err(
                "windowed mode (`headless: false`) requires `quote_dir`, `quote_dirs`, or `output_path`"
                    .to_owned(),
            );
        }
    }

    let quantity = opt_u32(args, "quantity")?
        .unwrap_or(1)
        .clamp(1, MAX_IMPORT_QTY as u32) as usize;
    let quantities = opt_quantities_map(args)?;
    let repair = opt_bool(args, "repair").unwrap_or(false);
    let default_auto_machine = !target_quote_dirs.is_empty() || !explicit_paths.is_empty();
    let machine_spec = parse_workflow_machine(args, default_auto_machine)?;
    let default_nest = !headless || !target_quote_dirs.is_empty() || !explicit_paths.is_empty();
    let nest_mode = parse_workflow_nest(args, default_nest)?;
    let format = opt_str(args, "format").unwrap_or("html").to_owned();
    let open_in_browser =
        opt_bool(args, "open_in_browser").unwrap_or(!headless || !target_quote_dirs.is_empty());
    let write_summary_txt =
        opt_bool(args, "write_summary_txt").unwrap_or(!target_quote_dirs.is_empty() || !headless);
    let save_nestc = opt_bool(args, "save_nestc").unwrap_or(!target_quote_dirs.is_empty());

    let mut planned: Vec<PlannedQuoteJob> = Vec::new();
    let multi_sls = sls_materials.len() > 1;
    let dirs_iter: Vec<PathBuf> = if target_quote_dirs.is_empty() {
        vec![std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."))]
    } else {
        target_quote_dirs.clone()
    };

    for dir in &dirs_iter {
        let quote_name = explicit_stem_override
            .clone()
            .unwrap_or_else(|| derive_quote_name(dir));

        let (import_paths, use_session_job) = if !explicit_paths.is_empty() {
            (explicit_paths.clone(), false)
        } else if !target_quote_dirs.is_empty() {
            let discovered = discover_quote_dir_inputs(dir)?;
            if !discovered.mesh_paths.is_empty() {
                (discovered.mesh_paths, false)
            } else if let Some(nf) = discovered.fallback_nestc {
                (vec![nf], false)
            } else if !mcp.job.instances.is_empty() && dirs_iter.len() == 1 {
                (Vec::new(), true)
            } else {
                return Err(format!(
                    "no `.stl`, `.3mf`, `.step`/`.stp`, or `.nestc` files found in `{}`",
                    dir.display()
                ));
            }
        } else if !mcp.job.instances.is_empty() {
            (Vec::new(), true)
        } else {
            return Err("no parts in current session and no `paths` or `quote_dir` provided".to_owned());
        };

        for mat_id in &sls_materials {
            let output_stem = if multi_sls {
                let code = material_by_id(mat_id).short_code;
                format!("{quote_name}_{code}")
            } else {
                quote_name.clone()
            };
            planned.push(PlannedQuoteJob {
                quote_dir: dir.clone(),
                quote_name: quote_name.clone(),
                output_stem,
                material_id: mat_id.clone(),
                import_paths: import_paths.clone(),
                use_session_job,
            });
        }
    }

    if !headless {
        return run_windowed_quote_jobs(
            mcp,
            &planned,
            &skipped_materials,
            &machine_spec,
            &nest_mode,
            scope_str,
            &format,
            quantity,
            &quantities,
            repair,
            opt_str(args, "customer").map(str::to_owned),
            opt_str(args, "project").map(str::to_owned),
            opt_str(args, "order_id").map(str::to_owned),
            open_in_browser,
            write_summary_txt,
            save_nestc,
            progress,
        );
    }

    // Headless execution of planned jobs.
    let mut results = Vec::with_capacity(planned.len());
    let single_job = planned.len() == 1;
    for pj in &planned {
        let res = run_single_headless_quote_job(
            mcp,
            pj,
            &skipped_materials,
            &machine_spec,
            &nest_mode,
            scope,
            &format,
            quantity,
            &quantities,
            repair,
            opt_str(args, "customer"),
            opt_str(args, "project"),
            opt_str(args, "order_id"),
            open_in_browser,
            write_summary_txt,
            save_nestc,
            single_job,
            progress,
        )?;
        results.push(res);
    }

    if results.len() == 1 {
        Ok(results.remove(0))
    } else {
        Ok(json!({
            "mode": "headless",
            "parallel_count": results.len(),
            "skipped_materials": skipped_materials,
            "jobs": results,
        }))
    }
}

#[allow(clippy::too_many_arguments)]
fn run_single_headless_quote_job(
    mcp: &mut NestCraftMcp,
    pj: &PlannedQuoteJob,
    skipped_materials: &[SkippedMaterial],
    machine_spec: &WorkflowMachineSpec,
    nest_mode: &WorkflowNestMode,
    scope: QuoteScope,
    format: &str,
    quantity: usize,
    quantities: &HashMap<String, usize>,
    repair: bool,
    customer: Option<&str>,
    project: Option<&str>,
    order_id: Option<&str>,
    open_in_browser: bool,
    write_summary_txt: bool,
    save_nestc: bool,
    update_session: bool,
    progress: Option<&ProgressReporter>,
) -> Result<Value, String> {
    let mut warnings = Vec::new();
    let mut job = if pj.use_session_job {
        mcp.job.clone()
    } else {
        BuildJob::new(MachineProfile::FormigaP110)
    };
    job.material_id = pj.material_id.clone();

    let imported_audit = if pj.use_session_job {
        job.parts
            .iter()
            .map(|p| {
                let mrep = manifold::analyze_mesh(&p.mesh);
                let qty = job.instances.iter().filter(|i| i.part_id == p.id).count();
                ImportedPartAudit {
                    name: p.name.clone(),
                    source: "MCP session".to_owned(),
                    qty,
                    dims_mm: p.mesh.dimensions(),
                    volume_cm3: p.mesh.volume_mm3 / 1000.0,
                    is_watertight: mrep.is_watertight_manifold(),
                    repaired: false,
                }
            })
            .collect()
    } else {
        import_files_into_job(
            &mut job,
            &pj.import_paths,
            quantity,
            quantities,
            repair,
            &mut warnings,
        )?
    };

    if let Some(c) = customer {
        job.metadata.customer = c.to_owned();
    }
    job.metadata.bed_name = project
        .map(str::to_owned)
        .unwrap_or_else(|| pj.quote_name.clone());
    job.metadata.order_number = order_id
        .map(str::to_owned)
        .unwrap_or_else(|| pj.quote_name.clone());
    if job.metadata.quote_number.trim().is_empty() {
        job.metadata.quote_number = pj.quote_name.clone();
    }

    // Machine selection & oversize detection.
    let effective_machine_spec = match machine_spec {
        WorkflowMachineSpec::Custom { name, .. } if name.is_empty() => WorkflowMachineSpec::Custom {
            name: job.machine.name().to_owned(),
            size_mm: job.machine.size_mm(),
        },
        other => other.clone(),
    };
    let sel = select_machine_for_job(&job, &pj.material_id, &effective_machine_spec);
    job.machine = sel.profile.clone();
    job.wall_margin_mm = sel.wall_margin_mm;
    job.bed_origin = sel.bed_origin;

    for ov in &sel.oversized_parts {
        warnings.push(format!(
            "Oversized part `{}` ({:.1}×{:.1}×{:.1} mm) does not fit {} usable envelope ({:.0}×{:.0}×{:.0} mm) — excluded from nesting and kept off-bed",
            ov.name,
            ov.obb_dims_mm[0],
            ov.obb_dims_mm[1],
            ov.obb_dims_mm[2],
            sel.profile.name(),
            ov.usable_envelope_mm[0],
            ov.usable_envelope_mm[1],
            ov.usable_envelope_mm[2],
        ));
    }

    // DFM analysis (thin walls, solid blocks, suspected embossed/debossed text or logos).
    let dfm = analyze_job_dfm(&job);
    for tw in &dfm.thin_wall_parts {
        warnings.push(format!("{}: {}", tw.name, tw.note));
    }
    for sb in &dfm.solid_block_parts {
        warnings.push(format!("{}: {}", sb.name, sb.suggestion));
    }

    // Nest fitting parts only (excluding oversized parts).
    let has_fitting = !sel.fitting_instance_ids.is_empty();
    let subset_opt = if !sel.oversized_parts.is_empty() {
        Some(&sel.fitting_instance_ids)
    } else {
        None
    };

    let nesting_audit = if has_fitting {
        match nest_mode {
            WorkflowNestMode::Nest3d { preset } => {
                let mut cfg = Nest3dConfig::from_job(&job);
                cfg.apply_preset(parse_nest3d_preset(preset)?);
                cfg.selected_only = subset_opt.is_some();
                let cb = |p: nestcraft_core::nest3d::Nest3dProgress| {
                    if let Some(rep) = progress {
                        rep.report(p.done as f64, Some(p.total.max(1) as f64), Some(&p.label));
                    }
                };
                let pref: Option<&(dyn Fn(nestcraft_core::nest3d::Nest3dProgress) + Sync)> =
                    if progress.is_some() { Some(&cb) } else { None };
                let res = nest_3d_with_callbacks(&mut job, &cfg, subset_opt, None, None, pref)
                    .map_err(|e| format!("3D nesting failed: {e}"))?;
                let collision_pairs =
                    collision::detect_exact_bvh_bed_collisions(&job, subset_opt).len();
                if collision_pairs > 0 {
                    warnings.push(format!(
                        "Exact-BVH collision check detected {collision_pairs} colliding pair(s) after nesting"
                    ));
                }
                Some(NestingAudit {
                    algorithm: format!("3D Auto-Nest ({preset})"),
                    placed_count: res.placed_count,
                    overflow_count: res.overflow_count,
                    max_z_mm: res.max_z_mm,
                    density_pct: res.packing_density_pct,
                    elapsed_ms: res.elapsed_ms,
                    collision_pairs,
                })
            }
            WorkflowNestMode::Nest2d => {
                let cfg = Nest2dConfig {
                    min_distance_mm: job.clearance_mm,
                    wall_margin_mm: job.wall_margin_mm,
                    selected_only: subset_opt.is_some(),
                    drop_to_min_z: true,
                    ..Nest2dConfig::default()
                };
                let res = nest_2d(&mut job, &cfg, subset_opt)
                    .map_err(|e| format!("2D nesting failed: {e}"))?;
                let collision_pairs =
                    collision::detect_exact_bvh_bed_collisions(&job, subset_opt).len();
                let metrics = job.bed_metrics();
                Some(NestingAudit {
                    algorithm: "2D Auto-Nest".to_owned(),
                    placed_count: res.placed_count,
                    overflow_count: res.overflow_count,
                    max_z_mm: metrics.max_z_mm,
                    density_pct: metrics.packing_density_pct,
                    elapsed_ms: res.elapsed_ms,
                    collision_pairs,
                })
            }
            WorkflowNestMode::None => None,
        }
    } else {
        None
    };

    let mut cfg = mcp.quoting.clone();
    cfg.apply_machine_defaults(&job.machine);

    let mut nestc_path: Option<PathBuf> = None;
    if save_nestc {
        let target = pj.quote_dir.join(format!("{}.nestc", pj.output_stem));
        let bytes =
            nestc::write_nestc(&job).map_err(|e| format!("failed to encode `.nestc`: {e}"))?;
        write_bytes_atomic(&target, &bytes)
            .map_err(|e| format!("failed to write `{}`: {e}", target.display()))?;
        nestc_path = Some(target);
    }

    let mut report_opt: Option<BuildReport> = None;
    let mut report_path: Option<PathBuf> = None;
    let mut opened_in_browser = false;

    if has_fitting {
        let opts = QuoteOptions {
            scope,
            ..QuoteOptions::default()
        };
        let mut report = BuildReport::generate_with_options(&job, &cfg, &opts);
        if matches!(format, "html" | "pdf") {
            render_report_assets_headless(&job, &cfg, &mut report);
        }
        let ext = match format {
            "pdf" => "pdf",
            "csv" => "csv",
            "json" => "json",
            _ => "html",
        };
        let target = pj.quote_dir.join(format!("{}.{ext}", pj.output_stem));
        write_report_file(&report, &target, format)?;
        if open_in_browser {
            match open_file_in_default_app(&target) {
                Ok(()) => opened_in_browser = true,
                Err(e) => warnings.push(format!("Could not open report in browser: {e}")),
            }
        }
        report_path = Some(target);
        report_opt = Some(report);
    }

    let summary_txt_path = if write_summary_txt {
        Some(pj.quote_dir.join(format!("{}.txt", pj.output_stem)))
    } else {
        None
    };

    let material_label = report_opt
        .as_ref()
        .map(|r| format!("{} ({})", r.material.name, r.material.short_code))
        .unwrap_or_else(|| pj.material_id.clone());

    let audit = WorkflowAuditLog {
        quote_name: pj.quote_name.clone(),
        quote_dir: pj.quote_dir.clone(),
        mode_label: "Headless".to_owned(),
        machine_name: job.machine.name().to_owned(),
        machine_size_mm: job.machine.size_mm(),
        usable_envelope_mm: sel.usable_envelope_mm,
        machine_reason: sel.reason.clone(),
        material_label,
        scope_label: format!("{scope:?}"),
        skipped_materials: skipped_materials.to_vec(),
        imported_parts: imported_audit,
        oversized_parts: sel.oversized_parts.clone(),
        dfm: dfm.clone(),
        nesting: nesting_audit,
        report_summary: report_opt.clone(),
        report_path: report_path.clone(),
        nestc_path: nestc_path.clone(),
        summary_txt_path: summary_txt_path.clone(),
        opened_in_browser,
        warnings: warnings.clone(),
    };
    let explanation = format_explanation(&audit);
    if let Some(txt_path) = &summary_txt_path {
        write_bytes_atomic(txt_path, explanation.as_bytes())
            .map_err(|e| format!("failed to write `{}`: {e}", txt_path.display()))?;
    }

    if update_session {
        mcp.push_undo();
        mcp.job = job;
        mcp.quoting = cfg;
        if let Some(np) = &nestc_path {
            mcp.current_path = Some(np.clone());
        }
    }

    let mut out = report_opt
        .as_ref()
        .map(|r| quote_summary_json(r, report_path.as_ref().map(|p| p.display().to_string())))
        .unwrap_or_else(|| json!({}));

    if let Some(obj) = out.as_object_mut() {
        obj.insert("mode".to_owned(), json!("headless"));
        obj.insert("quote_name".to_owned(), json!(pj.quote_name));
        obj.insert("machine_name".to_owned(), json!(sel.profile.name()));
        obj.insert("machine_reason".to_owned(), json!(sel.reason));
        obj.insert("material_id".to_owned(), json!(pj.material_id));
        obj.insert(
            "report_path".to_owned(),
            json!(report_path.as_ref().map(|p| p.display().to_string())),
        );
        obj.insert(
            "summary_txt_path".to_owned(),
            json!(summary_txt_path.as_ref().map(|p| p.display().to_string())),
        );
        obj.insert(
            "nestc_path".to_owned(),
            json!(nestc_path.as_ref().map(|p| p.display().to_string())),
        );
        obj.insert("opened_in_browser".to_owned(), json!(opened_in_browser));
        obj.insert("skipped_materials".to_owned(), json!(skipped_materials));
        obj.insert("oversized_parts".to_owned(), json!(sel.oversized_parts));
        obj.insert("dfm".to_owned(), json!(dfm));
        obj.insert("warnings".to_owned(), json!(warnings));
        obj.insert("explanation".to_owned(), json!(explanation));
    }

    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn run_windowed_quote_jobs(
    mcp: &mut NestCraftMcp,
    planned: &[PlannedQuoteJob],
    skipped_materials: &[SkippedMaterial],
    machine_spec: &WorkflowMachineSpec,
    nest_mode: &WorkflowNestMode,
    scope_str: &str,
    format: &str,
    quantity: usize,
    quantities: &HashMap<String, usize>,
    repair: bool,
    customer: Option<String>,
    project: Option<String>,
    order_id: Option<String>,
    open_in_browser: bool,
    write_summary_txt: bool,
    save_nestc: bool,
    progress: Option<&ProgressReporter>,
) -> Result<Value, String> {
    let exe = std::env::current_exe()
        .map_err(|e| format!("failed to locate nestcraft executable: {e}"))?;
    let temp_dir = std::env::temp_dir();

    struct SpawnedWindow {
        quote_name: String,
        pid: u32,
        child: Child,
        spec_path: PathBuf,
        result_path: PathBuf,
        staged_nestc: Option<PathBuf>,
        result: Option<WorkflowResult>,
    }

    let mut windows: Vec<SpawnedWindow> = Vec::with_capacity(planned.len());

    for pj in planned {
        let seq = WORKFLOW_TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let pid = std::process::id();
        let spec_path = temp_dir.join(format!("nestcraft-wf-spec-{pid}-{seq}.json"));
        let result_path = temp_dir.join(format!("nestcraft-wf-res-{pid}-{seq}.json"));
        let staged_nestc = if pj.use_session_job {
            let p = temp_dir.join(format!("nestcraft-wf-stage-{pid}-{seq}.nestc"));
            let bytes = nestc::write_nestc(&mcp.job)
                .map_err(|e| format!("failed to stage current session to `.nestc`: {e}"))?;
            write_bytes_atomic(&p, &bytes)
                .map_err(|e| format!("failed to write staged `.nestc`: {e}"))?;
            Some(p)
        } else {
            None
        };

        let effective_machine = match machine_spec {
            WorkflowMachineSpec::Custom { name, .. } if name.is_empty() => {
                WorkflowMachineSpec::Auto
            }
            other => other.clone(),
        };

        let spec = WorkflowSpec {
            quote_dir: pj.quote_dir.clone(),
            quote_name: pj.quote_name.clone(),
            output_stem: pj.output_stem.clone(),
            format: format.to_owned(),
            machine: effective_machine,
            material_id: pj.material_id.clone(),
            skipped_materials: skipped_materials.to_vec(),
            clearance_mm: None,
            wall_margin_mm: None,
            min_z_mm: None,
            staged_nestc: staged_nestc.clone(),
            import_paths: pj.import_paths.clone(),
            quantity,
            quantities: quantities.clone(),
            repair,
            nest: nest_mode.clone(),
            scope: scope_str.to_owned(),
            customer: customer.clone(),
            project: project.clone(),
            order_id: order_id.clone(),
            open_in_browser,
            write_summary_txt,
            save_nestc,
            result_path: result_path.clone(),
        };

        let spec_bytes = serde_json::to_vec_pretty(&spec)
            .map_err(|e| format!("failed to serialize workflow spec: {e}"))?;
        write_bytes_atomic(&spec_path, &spec_bytes)
            .map_err(|e| format!("failed to write workflow spec `{}`: {e}", spec_path.display()))?;

        let child = Command::new(&exe)
            .arg("--run-workflow")
            .arg(&spec_path)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .map_err(|e| format!("failed to launch NestCraft window: {e}"))?;
        let child_pid = child.id();
        windows.push(SpawnedWindow {
            quote_name: pj.quote_name.clone(),
            pid: child_pid,
            child,
            spec_path,
            result_path,
            staged_nestc,
            result: None,
        });
    }

    // Poll all spawned windows concurrently until each writes its result file (or exits early).
    let timeout = Duration::from_secs(900);
    let started = Instant::now();
    let total = windows.len();

    loop {
        let mut done_count = 0usize;
        for w in &mut windows {
            if w.result.is_some() {
                done_count += 1;
                continue;
            }
            if w.result_path.is_file()
                && let Ok(bytes) = std::fs::read(&w.result_path)
                && let Ok(parsed) = serde_json::from_slice::<WorkflowResult>(&bytes)
            {
                w.result = Some(parsed);
                done_count += 1;
                continue;
            }
            if let Ok(Some(status)) = w.child.try_wait() {
                w.result = Some(WorkflowResult {
                    ok: false,
                    error: Some(format!(
                        "NestCraft window for `{}` exited early ({status}) before writing workflow result",
                        w.quote_name
                    )),
                    mode: "windowed".to_owned(),
                    quote_name: w.quote_name.clone(),
                    machine_name: String::new(),
                    machine_reason: String::new(),
                    material_id: String::new(),
                    report_path: None,
                    summary_txt_path: None,
                    nestc_path: None,
                    opened_in_browser: false,
                    skipped_materials: skipped_materials.to_vec(),
                    oversized_parts: Vec::new(),
                    dfm: WorkflowDfmReport::default(),
                    warnings: Vec::new(),
                    explanation: String::new(),
                    quote_summary: Value::Null,
                });
                done_count += 1;
            }
        }

        if let Some(rep) = progress {
            rep.report(
                done_count as f64,
                Some(total.max(1) as f64),
                Some(&format!(
                    "Windowed quote workflow: {done_count}/{total} finished"
                )),
            );
        }

        if done_count >= total {
            break;
        }
        if started.elapsed() >= timeout {
            for w in &windows {
                let _ = std::fs::remove_file(&w.spec_path);
                let _ = std::fs::remove_file(&w.result_path);
                if let Some(st) = &w.staged_nestc {
                    let _ = std::fs::remove_file(st);
                }
            }
            return Err("timed out waiting for NestCraft window(s) to finish workflow".to_owned());
        }
        std::thread::sleep(Duration::from_millis(150));
    }

    // Clean up temporary files (leaving the GUI windows open for the user!).
    let mut json_results = Vec::with_capacity(windows.len());
    for mut w in windows {
        let _ = std::fs::remove_file(&w.spec_path);
        let _ = std::fs::remove_file(&w.result_path);
        if let Some(st) = &w.staged_nestc {
            let _ = std::fs::remove_file(st);
        }
        let Some(res) = w.result.take() else {
            continue;
        };
        if !res.ok && total == 1 {
            return Err(res
                .error
                .unwrap_or_else(|| "windowed quote workflow failed".to_owned()));
        }
        // For single-job runs, sync the saved .nestc back into the MCP session.
        if total == 1
            && let Some(np) = &res.nestc_path
            && let Ok(bytes) = std::fs::read(np)
            && let Ok(loaded) = nestc::read_nestc(&bytes)
        {
            mcp.push_undo();
            mcp.job = loaded;
            mcp.current_path = Some(PathBuf::from(np));
        }

        let mut val = serde_json::to_value(&res).unwrap_or_else(|_| json!({}));
        if let Some(obj) = val.as_object_mut() {
            obj.insert("window_pid".to_owned(), json!(w.pid));
        }
        json_results.push(val);
    }

    if json_results.len() == 1 {
        Ok(json_results.remove(0))
    } else {
        Ok(json!({
            "mode": "windowed",
            "parallel_count": json_results.len(),
            "skipped_materials": skipped_materials,
            "jobs": json_results,
        }))
    }
}

fn handle_generate_cleaning_sheet(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let raw_out = opt_str(args, "output_path").ok_or_else(|| "missing `output_path`".to_owned())?;
    let out_path = mcp.scope.resolve_write(raw_out)?;
    let title = opt_str(args, "job_title")
        .map(str::to_owned)
        .unwrap_or_else(|| {
            if !mcp.job.metadata.bed_name.trim().is_empty() {
                mcp.job.metadata.bed_name.clone()
            } else {
                "NestCraft Cleaning Sheet".to_owned()
            }
        });
    let mat_name = opt_str(args, "material_name");
    let cfg = CleaningSheetConfig {
        scope: CleaningSheetScope::InsideMachine,
        ..CleaningSheetConfig::default()
    };
    let empty_sel = HashSet::new();
    let sheet = CleaningSheet::collect_with_material_name(
        &mcp.job,
        &empty_sel,
        title,
        cfg,
        mat_name,
    );
    let html = sheet.to_html();
    std::fs::write(&out_path, &html)
        .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
    Ok(json!({
        "output_path": out_path.display().to_string(),
        "unique_items": sheet.items.len(),
        "total_instances": sheet.total_instances,
        "bytes": html.len(),
    }))
}

fn handle_export_job(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let format = opt_str(args, "format").ok_or_else(|| "missing `format`".to_owned())?;
    let raw_out = opt_str(args, "output_path").ok_or_else(|| "missing `output_path`".to_owned())?;
    let scope = opt_str(args, "scope").unwrap_or("on_bed");
    let check_collisions = opt_bool(args, "check_collisions").unwrap_or(true);

    let export_ids: HashSet<InstanceId> = match scope {
        "on_bed" => mcp
            .job
            .instances
            .iter()
            .filter(|inst| {
                mcp.job.is_instance_visible(inst)
                    && mcp
                        .job
                        .part(inst.part_id)
                        .is_some_and(|p| mcp.job.is_bounds_on_bed(inst.mesh_world_bounds(&p.mesh)))
            })
            .map(|inst| inst.id)
            .collect(),
        "all" => mcp
            .job
            .instances
            .iter()
            .filter(|inst| mcp.job.is_instance_visible(inst))
            .map(|inst| inst.id)
            .collect(),
        "instances" => opt_instance_ids(args, "instance_ids")?
            .ok_or_else(|| "`scope: \"instances\"` requires `instance_ids`".to_owned())?,
        other => return Err(format!("unknown export scope `{other}`")),
    };

    if export_ids.is_empty() {
        return Err("no visible instances matched the requested export scope".to_owned());
    }

    if check_collisions {
        let collisions = collision::detect_exact_bvh_bed_collisions(&mcp.job, Some(&export_ids));
        if !collisions.is_empty() {
            return Err(format!(
                "export refused: {} exact-BVH collision(s) detected among exported instances (re-nest or pass check_collisions: false)",
                collisions.len()
            ));
        }
    }

    match format {
        "3mf" => {
            let out_path = mcp.scope.resolve_write(raw_out)?;
            let bytes = threemf::write_threemf_subset(&mcp.job, Some(&export_ids))
                .map_err(|e| format!("failed to encode 3MF: {e}"))?;
            std::fs::write(&out_path, &bytes)
                .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
            Ok(json!({
                "format": "3mf",
                "output_path": out_path.display().to_string(),
                "exported_instances": export_ids.len(),
                "bytes": bytes.len(),
            }))
        }
        "stl" => {
            let out_dir = mcp.scope.resolve_dir(raw_out)?;
            let mut written = Vec::new();
            for inst in &mcp.job.instances {
                if !export_ids.contains(&inst.id) {
                    continue;
                }
                let Some(proto) = mcp.job.part(inst.part_id) else {
                    continue;
                };
                let bytes = stl::write_binary_stl(&proto.mesh, Some(&inst.transform))
                    .map_err(|e| format!("failed to encode STL for `{}`: {e}", proto.name))?;
                let file_name = format!(
                    "{}_{}.stl",
                    sanitize_filename_stem(&proto.name),
                    inst.id.0
                );
                let target = Path::new(&out_dir).join(file_name);
                std::fs::write(&target, &bytes)
                    .map_err(|e| format!("failed to write `{}`: {e}", target.display()))?;
                written.push(target.display().to_string());
            }
            Ok(json!({
                "format": "stl",
                "output_dir": out_dir.display().to_string(),
                "exported_files": written,
            }))
        }
        other => Err(format!("unsupported export format `{other}`")),
    }
}

fn handle_undo(mcp: &mut NestCraftMcp) -> Result<Value, String> {
    let undone = mcp.undo();
    Ok(json!({
        "undone": undone,
        "undo_depth": mcp.undo_stack.len(),
        "redo_depth": mcp.redo_stack.len(),
    }))
}

fn handle_redo(mcp: &mut NestCraftMcp) -> Result<Value, String> {
    let redone = mcp.redo();
    Ok(json!({
        "redone": redone,
        "undo_depth": mcp.undo_stack.len(),
        "redo_depth": mcp.redo_stack.len(),
    }))
}
