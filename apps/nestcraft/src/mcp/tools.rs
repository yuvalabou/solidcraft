//! Tool schema definitions for the NestCraft MCP server.

use serde_json::{Value, json};
use solidcraft_mcp_server::{Effect, object, string, tool};

fn number(desc: &str) -> Value {
    json!({"type": "number", "description": desc})
}

fn integer(desc: &str) -> Value {
    json!({"type": "integer", "description": desc})
}

fn boolean(desc: &str) -> Value {
    json!({"type": "boolean", "description": desc})
}

fn string_enum(desc: &str, values: &[&str]) -> Value {
    json!({"type": "string", "description": desc, "enum": values})
}

fn vec3(desc: &str) -> Value {
    json!({
        "type": "array",
        "description": desc,
        "items": {"type": "number"},
        "minItems": 3,
        "maxItems": 3
    })
}

fn id_array(desc: &str) -> Value {
    json!({
        "type": "array",
        "description": desc,
        "items": {"type": "integer"}
    })
}

/// Complete list of MCP tool definitions exposed by `nestcraft --mcp`.
pub(crate) fn definitions() -> Vec<Value> {
    vec![
        tool(
            "job_new",
            "New Build Job",
            "Create a fresh empty SLS build job, replacing the current in-memory job.",
            object(
                json!({
                    "machine": string_enum("Machine profile", &["formiga_p110", "farsoon_ht403p", "custom"]),
                    "name": string("Custom machine name (when machine is 'custom')"),
                    "size_mm": vec3("Custom machine build envelope [width_x, depth_y, height_z] in mm"),
                    "bed_origin": string_enum("Coordinate origin on the machine bed", &["front_left", "center"]),
                    "clearance_mm": number("Default part-to-part clearance in mm"),
                    "wall_margin_mm": number("Default margin from chamber X/Y walls in mm"),
                    "min_z_mm": number("Minimum Z height above bed floor in mm"),
                    "material_id": string("SLS material ID (e.g. 'pa2200', 'fs3300', 'pa2210fr', 'fs3401gb', 'pbt01', 'pa3200gb')")
                }),
                &[],
            ),
            Effect::Replaces,
        ),
        tool(
            "job_open",
            "Open Build Job",
            "Open a `.nestc` NestCraft project archive from an allowed directory, replacing the current job.",
            object(
                json!({
                    "path": string("Path to the `.nestc` file")
                }),
                &["path"],
            ),
            Effect::Files,
        ),
        tool(
            "job_save",
            "Save Build Job",
            "Save the current build job to a `.nestc` project archive inside an allowed directory.",
            object(
                json!({
                    "path": string("Destination `.nestc` file path (defaults to current_path if already opened/saved)")
                }),
                &[],
            ),
            Effect::Files,
        ),
        tool(
            "job_inspect",
            "Inspect Build Job",
            "Return the current build job summary (machine, height, density, build hours) and optionally all part prototypes and instances.",
            object(
                json!({
                    "include_parts": boolean("Include detailed part prototypes and placed instances (default: true)")
                }),
                &[],
            ),
            Effect::ReadOnly,
        ),
        tool(
            "configure_machine",
            "Configure Machine",
            "Update the active build job's machine profile, bed origin, clearance, margins, or SLS material.",
            object(
                json!({
                    "machine": string_enum("Machine profile", &["formiga_p110", "farsoon_ht403p", "custom"]),
                    "name": string("Custom machine name (when machine is 'custom')"),
                    "size_mm": vec3("Custom machine build envelope [width_x, depth_y, height_z] in mm"),
                    "bed_origin": string_enum("Coordinate origin on the machine bed", &["front_left", "center"]),
                    "clearance_mm": number("Default part-to-part clearance in mm"),
                    "wall_margin_mm": number("Default margin from chamber X/Y walls in mm"),
                    "min_z_mm": number("Minimum Z height above bed floor in mm"),
                    "material_id": string("SLS material ID (e.g. 'pa2200', 'fs3300')")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "import_parts",
            "Import Mesh Parts",
            "Import one or more `.stl`, `.3mf`, `.step`/`.stp`, or `.x_t`/`.p_t` (Parasolid XT) files from allowed directories into the build job.",
            object(
                json!({
                    "paths": {
                        "type": "array",
                        "description": "List of `.stl`, `.3mf`, `.step`/`.stp`, or `.x_t`/`.p_t` file paths to import",
                        "items": {"type": "string"}
                    },
                    "quantity": integer("Number of instances to place per imported part (default: 1, max: 500)"),
                    "repair": boolean("Automatically repair non-manifold meshes on import (default: false)")
                }),
                &["paths"],
            ),
            Effect::Files,
        ),
        tool(
            "add_primitive",
            "Add Parametric Primitive",
            "Generate a parametric solid mesh (box, cylinder, polygon, tube, sphere, or ISO 527 dogbone) and add it to the build job.",
            object(
                json!({
                    "shape": string_enum("Primitive type", &["box", "cylinder", "polygon", "tube", "sphere", "dogbone"]),
                    "name": string("Optional custom part name"),
                    "quantity": integer("Number of instances to place (default: 1, max: 500)"),
                    "width_mm": number("Box width X or dogbone total length in mm"),
                    "depth_mm": number("Box depth Y or dogbone grip width in mm"),
                    "height_mm": number("Height Z in mm (box, cylinder, polygon, tube) or dogbone thickness"),
                    "diameter_mm": number("Outer diameter in mm (cylinder, polygon, tube, sphere)"),
                    "inner_diameter_mm": number("Inner diameter in mm (tube)"),
                    "sides": integer("Number of sides for polygon prism (3..=64)"),
                    "segments": integer("Radial segments for cylinder/tube/sphere (8..=128)")
                }),
                &["shape"],
            ),
            Effect::Edits,
        ),
        tool(
            "manage_parts",
            "Manage Parts & Instances",
            "Perform placement, duplication, transform, orientation-constraint, removal, or mesh-repair actions on parts/instances.",
            object(
                json!({
                    "action": string_enum(
                        "Operation to run",
                        &[
                            "duplicate",
                            "remove",
                            "move",
                            "rotate",
                            "scale",
                            "drop_to_floor",
                            "center_xy",
                            "set_constraint",
                            "repair"
                        ]
                    ),
                    "instance_id": integer("Single target instance ID (for duplicate, move, rotate, scale)"),
                    "instance_ids": id_array("Target instance IDs (for remove, drop_to_floor, center_xy, set_constraint)"),
                    "part_ids": id_array("Target part prototype IDs (for repair; omit to repair all non-manifold parts)"),
                    "count": integer("Number of extra copies to create (for duplicate)"),
                    "position_mm": vec3("Absolute translation [x, y, z] in mm (for move)"),
                    "delta_mm": vec3("Relative translation [dx, dy, dz] in mm (for move)"),
                    "euler_deg": vec3("World-axis Euler rotation [rx, ry, rz] in degrees (for rotate)"),
                    "min_bbox": boolean("Rotate into minimum-bounding-box orientation (for rotate)"),
                    "factors": vec3("Anisotropic scale factors [sx, sy, sz] (for scale)"),
                    "constraint": string_enum("Orientation constraint (for set_constraint)", &["free", "z_only", "fixed"])
                }),
                &["action"],
            ),
            Effect::Edits,
        ),
        tool(
            "nest_2d",
            "2D Auto-Nest",
            "Pack parts onto the XY build platform using true-shape 2D Bottom-Left-Fill nesting.",
            object(
                json!({
                    "min_distance_mm": number("Minimum XY clearance between parts in mm"),
                    "resolution_mm": number("Raster grid resolution in mm (0.25..=10.0, default: 1.0)"),
                    "wall_margin_mm": number("Margin from chamber walls in mm"),
                    "rotation_step_deg": integer("Candidate Z-rotation step in degrees (0, 15, 30, 45, 90; default: 90)"),
                    "target": string_enum("Target placement region", &["platform", "in_place"]),
                    "instance_ids": id_array("Optional subset of instance IDs to pack (keeps others fixed)"),
                    "drop_to_min_z": boolean("Drop packed parts to min_z_mm (default: true)"),
                    "avoid_no_build_zone": boolean("Avoid enabled No-Build Zone (default: true)"),
                    "use_min_bbox": boolean("Use minimum XY bounding box instead of concave silhouette (default: false)")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "nest_3d",
            "3D Auto-Nest",
            "Pack parts in 3D inside the SLS build chamber using true-shape BLBF, optional interlocking rejection, and optional gravity compaction.",
            object(
                json!({
                    "preset": string_enum("Quality/speed preset", &["fast", "balanced", "refined"]),
                    "min_distance_mm": number("Minimum 3D part-to-part clearance in mm"),
                    "resolution_mm": number("Voxel pitch in mm (2.0..=5.0)"),
                    "wall_margin_mm": number("Margin from chamber X/Y walls in mm"),
                    "min_z_mm": number("Minimum Z height above bed floor in mm"),
                    "max_z_limit_mm": number("Optional Z-ceiling cap in mm"),
                    "prevent_interlocking": boolean("Reject topologically interlocking placements (default: true)"),
                    "allow_open_cavities": boolean("Allow nesting small parts inside open cavities (default: true)"),
                    "avoid_no_build_zone": boolean("Avoid enabled No-Build Zone (default: true)"),
                    "gravity_settle_after": boolean("Run physics gravity compaction after constructive packing (default: true)"),
                    "keep_in_bounds_fixed": boolean("Keep parts already inside the machine fixed in place (default: false)"),
                    "time_limit_secs": number("Soft time budget in seconds (1.0..=300.0)"),
                    "part_time_limit_secs": number("Per-part BLBF timeout in seconds before setting the part aside (0 disables, default: 20.0)"),
                    "instance_ids": id_array("Optional subset of instance IDs to nest (keeps others fixed)")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "gravity_settle",
            "Gravity Settle",
            "Run standalone physics-based gravity compaction to tighten Z-height without violating part clearances.",
            object(
                json!({
                    "min_distance_mm": number("Minimum clearance between parts in mm"),
                    "wall_margin_mm": number("Margin from chamber walls in mm"),
                    "min_z_mm": number("Minimum Z height above floor in mm"),
                    "max_z_limit_mm": number("Optional Z-ceiling cap in mm"),
                    "allow_micro_rotations": boolean("Allow small tilt adjustments during settling (default: false)"),
                    "instance_ids": id_array("Optional subset of instance IDs to settle")
                }),
                &[],
            ),
            Effect::Edits,
        ),
        tool(
            "check_manifold",
            "Check Mesh Manifold",
            "Analyze part meshes for watertightness, shell count, open boundary edges, non-manifold edges, flipped winding, and degenerate triangles.",
            object(
                json!({
                    "part_ids": id_array("Optional part prototype IDs to inspect (omit to inspect all parts)")
                }),
                &[],
            ),
            Effect::ReadOnly,
        ),
        tool(
            "check_collisions",
            "Check Collisions",
            "Check placed on-bed parts for hard mesh intersections and clearance violations.",
            object(
                json!({
                    "exact_bvh": boolean("If true, run fast exact-BVH hard collision/touch gate only; if false, run full clearance check (default: false)"),
                    "voxel_pitch_mm": number("Overlap voxel pitch in mm for full clearance check (default: 2.0)")
                }),
                &[],
            ),
            Effect::ReadOnly,
        ),
        tool(
            "check_interlocking",
            "Check Interlocking",
            "Verify that all visible on-bed parts can be sequentially depowdered/extracted without topological interlocking.",
            object(
                json!({
                    "resolution_mm": number("Voxel pitch in mm (0.5..=5.0, default: 2.0)"),
                    "max_bfs_states": integer("Maximum voxel BFS escape states (default: 4096)")
                }),
                &[],
            ),
            Effect::ReadOnly,
        ),
        tool(
            "analyze_build",
            "Analyze Build",
            "Run SLS build analysis: Z-slice sintered area distribution (`slices`) or 3D sliding-box thermal density map (`thermal`).",
            object(
                json!({
                    "kind": string_enum("Analysis type", &["slices", "thermal"]),
                    "layer_step_mm": number("Z sampling step in mm for `slices` (0.1..=20.0, default: 1.0)")
                }),
                &["kind"],
            ),
            Effect::ReadOnly,
        ),
        tool(
            "generate_quote",
            "Generate SLS Quote & Report",
            "Compute Pentaho-compatible SLS build & part quotation. Supports both headless in-process execution (default) and interactive windowed GUI execution (`headless: false`) that visually imports, auto-selects Formiga vs. Farsoon, checks DFM (oversize, thin walls, solid blocks, suspected text/logos), nests, saves `<quote_name>.html`/`.txt`/`.nestc` to `quote_dir`, opens in browser, and stays open. Supports parallel quotes via `quote_dirs` and multi-material filtering via `materials` (non-SLS materials like SLA/FDM are skipped and noted).",
            object(
                json!({
                    "headless": boolean("Run headless in-process (default: true). Set false to launch live NestCraft GUI window(s) that import, nest, generate GPU-rendered report(s), open in browser, and stay open."),
                    "quote_dir": string("Quote directory inside allowed paths. Auto-discovers .stl/.3mf/.step/.stp (or .nestc) if `paths` is omitted and saves `<quote_name>.html`, `<quote_name>.txt`, and `<quote_name>.nestc` here."),
                    "quote_dirs": {
                        "type": "array",
                        "description": "Optional list of multiple quote directories to process in parallel (spawning one NestCraft window per folder when `headless: false`).",
                        "items": {"type": "string"}
                    },
                    "paths": {
                        "type": "array",
                        "description": "Optional explicit `.stl`, `.3mf`, `.step`/`.stp`, or `.nestc` file paths to import before nesting and quoting.",
                        "items": {"type": "string"}
                    },
                    "quantity": integer("Default quantity per imported part (default: 1, max: 500)"),
                    "quantities": {
                        "type": "object",
                        "description": "Optional map of part filename or stem to integer quantity override",
                        "additionalProperties": {"type": "integer"}
                    },
                    "repair": boolean("Automatically repair non-manifold meshes on import (default: false)"),
                    "machine": string_enum("Machine profile (`auto` selects Formiga vs. Farsoon by part OBB size and material)", &["auto", "formiga_p110", "formiga_p100", "farsoon_ht403p", "custom"]),
                    "name": string("Custom machine name (when machine is 'custom')"),
                    "size_mm": vec3("Custom machine build envelope [width_x, depth_y, height_z] in mm (when machine is 'custom')"),
                    "nest": string_enum("Nesting step to run before quoting (default: '3d' when importing/windowed, else 'none')", &["3d", "2d", "none"]),
                    "nest_preset": string_enum("3D nesting preset when `nest` is '3d' (default: 'balanced')", &["fast", "balanced", "refined"]),
                    "material_id": string("Optional single SLS material ID or name (non-SLS materials are skipped with an explanation)"),
                    "materials": {
                        "type": "array",
                        "description": "Optional list of requested materials. Non-SLS materials (SLA, FDM, etc.) are skipped and explained; multiple SLS materials generate one report (and window) each.",
                        "items": {"type": "string"}
                    },
                    "customer": string("Optional customer name for report metadata"),
                    "project": string("Optional project name for report metadata"),
                    "order_id": string("Optional order / SO / PQ identifier"),
                    "scope": string_enum("Quoting scope", &["on_bed_only", "full_order_shared", "full_order_dedicated"]),
                    "format": string_enum("Output file format (default: 'html' when quote_dir is set)", &["json", "html", "csv", "pdf"]),
                    "output_path": string("Optional explicit destination file path inside an allowed directory"),
                    "open_in_browser": boolean("Open generated report in default browser/viewer (default: true when `headless: false` or `quote_dir` is set, else false)"),
                    "write_summary_txt": boolean("Write `<quote_name>.txt` explaining everything performed alongside the report (default: true when `quote_dir` is set)"),
                    "save_nestc": boolean("Save nested build job as `<quote_name>.nestc` in `quote_dir` (default: true when `quote_dir` is set)")
                }),
                &[],
            ),
            Effect::Files,
        ),
        tool(
            "generate_cleaning_sheet",
            "Generate Cleaning Sheet",
            "Generate a printable A4 HTML cleaning sheet grouping identical parts with quantities, dimensions, and finishing badges.",
            object(
                json!({
                    "output_path": string("Destination `.html` file path inside an allowed directory"),
                    "job_title": string("Optional title shown in the cleaning sheet header"),
                    "material_name": string("Optional material display name override")
                }),
                &["output_path"],
            ),
            Effect::Files,
        ),
        tool(
            "export_job",
            "Export Build Job",
            "Export placed parts to a production `.3mf` archive or individual `.stl` files (with optional exact-BVH collision safety gate).",
            object(
                json!({
                    "format": string_enum("Export format", &["3mf", "stl"]),
                    "output_path": string("Destination `.3mf` file path (for format '3mf') or destination directory (for format 'stl')"),
                    "scope": string_enum("Which instances to export (default: 'on_bed')", &["on_bed", "all", "instances"]),
                    "instance_ids": id_array("Explicit instance IDs when scope is 'instances'"),
                    "check_collisions": boolean("Refuse export if exact-BVH hard collisions exist among exported parts (default: true)")
                }),
                &["format", "output_path"],
            ),
            Effect::Files,
        ),
        tool(
            "undo",
            "Undo",
            "Undo the most recent build-job modification in this MCP session.",
            object(json!({}), &[]),
            Effect::Edits,
        ),
        tool(
            "redo",
            "Redo",
            "Redo the most recently undone build-job modification in this MCP session.",
            object(json!({}), &[]),
            Effect::Edits,
        ),
    ]
}
