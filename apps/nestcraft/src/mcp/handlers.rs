//! Tool handler implementations for the NestCraft MCP server.

use std::collections::HashSet;
use std::path::Path;
use std::sync::Arc;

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
use nestcraft_core::report::{BuildReport, QuoteOptions, QuoteScope, QuotingConfig};
use nestcraft_core::slice::SliceDistribution;
use nestcraft_core::thermal::ThermalMapReport;
use nestcraft_core::voxel::min_bbox_orientation;
use serde_json::{Value, json};
use solidcraft_mcp_server::{ProgressReporter, text_result};

use super::NestCraftMcp;

const MAX_IMPORT_QTY: usize = 500;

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
        "generate_quote" => handle_generate_quote(mcp, args),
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

fn handle_generate_quote(mcp: &mut NestCraftMcp, args: &Value) -> Result<Value, String> {
    let cfg = mcp.quoting.clone();
    let scope = match opt_str(args, "scope") {
        None | Some("on_bed_only") => QuoteScope::OnBedOnly,
        Some("full_order_shared") => QuoteScope::FullOrderShared,
        Some("full_order_dedicated") => QuoteScope::FullOrderDedicated,
        Some(other) => return Err(format!("unknown quote scope `{other}`")),
    };

    let mut job_for_report = mcp.job.clone();
    if let Some(mat) = opt_str(args, "material_id") {
        job_for_report.material_id = mat.to_owned();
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
    let report = BuildReport::generate_with_options(&job_for_report, &cfg, &opts);

    let mut written_path: Option<String> = None;
    if let Some(raw_out) = opt_str(args, "output_path") {
        let out_path = mcp.scope.resolve_write(raw_out)?;
        let format = opt_str(args, "format").unwrap_or_else(|| {
            match out_path
                .extension()
                .and_then(|e| e.to_str())
                .map(|s| s.to_ascii_lowercase())
                .as_deref()
            {
                Some("pdf") => "pdf",
                Some("csv") => "csv",
                Some("html" | "htm") => "html",
                _ => "json",
            }
        });
        match format {
            "pdf" => {
                let bytes = report
                    .to_pdf()
                    .map_err(|e| format!("failed to render PDF quote: {e}"))?;
                std::fs::write(&out_path, bytes)
                    .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
            }
            "html" => {
                std::fs::write(&out_path, report.to_html())
                    .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
            }
            "csv" => {
                std::fs::write(&out_path, report.to_csv())
                    .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
            }
            "json" => {
                let summary = quote_summary_json(&report, None);
                std::fs::write(&out_path, summary.to_string())
                    .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
            }
            other => return Err(format!("unsupported quote format `{other}`")),
        }
        written_path = Some(out_path.display().to_string());
    }

    Ok(quote_summary_json(&report, written_path))
}

fn quote_summary_json(report: &BuildReport, output_path: Option<String>) -> Value {
    let rows: Vec<Value> = report
        .part_rows
        .iter()
        .map(|r| {
            json!({
                "part_id": r.part_id,
                "name": r.name,
                "qty": r.qty,
                "on_bed_qty": r.on_bed_qty,
                "overflow_qty": r.overflow_qty,
                "volume_cm3": r.volume_cm3,
                "is_manifold": r.is_manifold,
                "unit_price": r.unit_price,
                "line_total": r.line_total,
            })
        })
        .collect();
    json!({
        "created_at": report.created_at,
        "machine": report.machine_name,
        "material": report.material.short_code,
        "currency": report.config.currency_code,
        "order_part_count": report.order_part_count,
        "estimated_beds": report.estimated_beds,
        "build_max_z_mm": report.build_max_z_mm,
        "total_part_volume_cm3": report.total_part_volume_cm3,
        "platform_density_pct": report.platform_density_pct,
        "est_build_hours": report.est_build_hours,
        "total_build_cost": report.total_build_cost,
        "margin_build_price": report.margin_build_price,
        "total_parts_cost": report.total_parts_cost,
        "margin_parts_price": report.margin_parts_price,
        "parts_table_total": report.parts_table_total(),
        "excluded_oob_count": report.excluded_oob_count,
        "parts": rows,
        "output_path": output_path,
    })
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
