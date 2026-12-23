//! Unit and protocol-level integration tests for the NestCraft MCP server.

use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

use serde_json::{Value, json};
use solidcraft_mcp_server::{Info, Server};

use super::{MAX_LINE_BYTES, McpCliConfig, NestCraftMcp, PathScope, parse_cli_args};

static TEST_DIR_SEQ: AtomicU64 = AtomicU64::new(0);

struct TempDir(PathBuf);

impl TempDir {
    fn new(tag: &str) -> Self {
        let seq = TEST_DIR_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "nestcraft-mcp-test-{tag}-{}-{seq}",
            std::process::id()
        ));
        let _ = std::fs::create_dir_all(&dir);
        Self(dir)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn make_server(root: PathBuf) -> Server<NestCraftMcp> {
    let scope = PathScope::from_dirs([root]);
    let mcp = NestCraftMcp::new(scope);
    let info = Info {
        name: "nestcraft",
        title: "NestCraft",
        version: env!("CARGO_PKG_VERSION"),
        max_line: MAX_LINE_BYTES,
    };
    Server::new(info, mcp)
}

fn rpc(server: &mut Server<NestCraftMcp>, id: u64, method: &str, params: Value) -> Value {
    let req = json!({
        "jsonrpc": "2.0",
        "id": id,
        "method": method,
        "params": params,
    });
    let line = server
        .handle_line(&req.to_string())
        .expect("RPC request must return a reply");
    serde_json::from_str(&line).expect("reply must be valid JSON")
}

fn init_server(server: &mut Server<NestCraftMcp>) {
    let resp = rpc(
        server,
        1,
        "initialize",
        json!({
            "protocolVersion": solidcraft_mcp_server::PROTOCOL_VERSION,
            "capabilities": {},
            "clientInfo": {"name": "test-client", "version": "0.1.0"}
        }),
    );
    assert_eq!(resp["result"]["serverInfo"]["name"], "nestcraft");
    assert!(resp["result"]["capabilities"]["tools"].is_object());
    assert!(resp["result"]["capabilities"]["resources"].is_object());

    let notif = json!({"jsonrpc": "2.0", "method": "notifications/initialized"});
    assert!(server.handle_line(&notif.to_string()).is_none());
}

fn call_tool_ok(server: &mut Server<NestCraftMcp>, id: u64, name: &str, args: Value) -> Value {
    let resp = rpc(
        server,
        id,
        "tools/call",
        json!({"name": name, "arguments": args}),
    );
    assert!(
        resp.get("error").is_none(),
        "unexpected JSON-RPC error for {name}: {resp}"
    );
    let result = &resp["result"];
    assert_ne!(
        result.get("isError").and_then(Value::as_bool),
        Some(true),
        "tool {name} returned isError: {result}"
    );
    let text = result["content"][0]["text"]
        .as_str()
        .expect("tool result text");
    serde_json::from_str(text).expect("tool result JSON")
}

fn call_tool_err(server: &mut Server<NestCraftMcp>, id: u64, name: &str, args: Value) -> String {
    let resp = rpc(
        server,
        id,
        "tools/call",
        json!({"name": name, "arguments": args}),
    );
    let result = &resp["result"];
    assert_eq!(
        result.get("isError").and_then(Value::as_bool),
        Some(true),
        "expected tool {name} to return isError, got: {resp}"
    );
    result["content"][0]["text"]
        .as_str()
        .expect("error text")
        .to_owned()
}

#[test]
fn cli_arg_parsing() {
    assert!(parse_cli_args(&[]).is_none());
    assert!(parse_cli_args(&["some_file.nestc".into()]).is_none());

    let parsed = parse_cli_args(&[
        "--mcp".into(),
        "--allow-path".into(),
        "C:/jobs".into(),
        "--allow-path=C:/exports".into(),
        "--open".into(),
        "C:/jobs/test.nestc".into(),
    ])
    .expect("should detect --mcp")
    .expect("valid flags");
    assert_eq!(
        parsed,
        McpCliConfig {
            allow_paths: vec![PathBuf::from("C:/jobs"), PathBuf::from("C:/exports")],
            open_path: Some(PathBuf::from("C:/jobs/test.nestc")),
        }
    );

    assert!(parse_cli_args(&["--mcp".into(), "--allow-path".into()])
        .expect("detects --mcp")
        .is_err());
    assert!(parse_cli_args(&["--mcp".into(), "--bogus".into()])
        .expect("detects --mcp")
        .is_err());
}

#[test]
fn path_scope_blocks_traversal_and_unc() {
    let dir = TempDir::new("scope");
    let scope = PathScope::from_dirs([dir.0.clone()]);

    // Allowed write inside root
    let ok = scope.resolve_write("out.nestc");
    assert!(ok.is_ok(), "relative write inside root should succeed: {ok:?}");

    // Traversal escaping root
    assert!(scope.resolve_write("../escape.nestc").is_err());
    assert!(scope.resolve_read("../escape.nestc").is_err());

    // UNC and device paths
    assert!(scope.resolve_read(r"\\server\share\file.stl").is_err());
    assert!(scope.resolve_write(r"\\?\C:\Windows\temp.stl").is_err());
    assert!(scope.resolve_write("").is_err());
}

#[test]
fn mcp_initialize_list_tools_and_resources() {
    let dir = TempDir::new("init");
    let mut server = make_server(dir.0.clone());
    init_server(&mut server);

    let list = rpc(&mut server, 2, "tools/list", json!({}));
    let tools = list["result"]["tools"].as_array().expect("tools array");
    assert_eq!(tools.len(), 20);

    let res_list = rpc(&mut server, 3, "resources/list", json!({}));
    let resources = res_list["result"]["resources"]
        .as_array()
        .expect("resources array");
    assert_eq!(resources.len(), 3);

    let summary = rpc(
        &mut server,
        4,
        "resources/read",
        json!({"uri": "nestcraft://job/summary"}),
    );
    let summary_text = summary["result"]["contents"][0]["text"]
        .as_str()
        .expect("summary text");
    let summary_json: Value = serde_json::from_str(summary_text).expect("summary json");
    assert_eq!(summary_json["machine"]["name"], "EOS Formiga P110");

    let machines = rpc(
        &mut server,
        5,
        "resources/read",
        json!({"uri": "nestcraft://machines"}),
    );
    assert!(machines["result"]["contents"][0]["text"]
        .as_str()
        .expect("machines text")
        .contains("farsoon_ht403p"));
}

#[test]
fn mcp_end_to_end_sls_workflow() {
    let dir = TempDir::new("e2e");
    let mut server = make_server(dir.0.clone());
    init_server(&mut server);

    // 1. Start a new job on Formiga P110
    let job = call_tool_ok(
        &mut server,
        10,
        "job_new",
        json!({"machine": "formiga_p110", "clearance_mm": 2.5, "material_id": "pa2200"}),
    );
    assert_eq!(job["machine"]["name"], "EOS Formiga P110");

    // 2. Add primitives
    let p1 = call_tool_ok(
        &mut server,
        11,
        "add_primitive",
        json!({"shape": "box", "name": "Housing", "width_mm": 30.0, "depth_mm": 25.0, "height_mm": 20.0, "quantity": 2}),
    );
    let inst_ids = p1["instance_ids"].as_array().expect("inst ids");
    assert_eq!(inst_ids.len(), 2);

    let _p2 = call_tool_ok(
        &mut server,
        12,
        "add_primitive",
        json!({"shape": "cylinder", "name": "Boss", "diameter_mm": 20.0, "height_mm": 25.0, "quantity": 1}),
    );

    // 3. Check manifold
    let mf = call_tool_ok(&mut server, 13, "check_manifold", json!({}));
    assert_eq!(mf["all_watertight"], true);

    // 4. Run 2D nesting
    let n2 = call_tool_ok(
        &mut server,
        14,
        "nest_2d",
        json!({"min_distance_mm": 3.0, "resolution_mm": 1.0, "rotation_step_deg": 90}),
    );
    assert_eq!(n2["placed_count"], 3);
    assert_eq!(n2["overflow_count"], 0);

    // 5. Run 3D nesting (fast preset, short time limit)
    let n3 = call_tool_ok(
        &mut server,
        15,
        "nest_3d",
        json!({"preset": "fast", "resolution_mm": 3.0, "gravity_settle_after": false, "time_limit_secs": 5.0, "part_time_limit_secs": 20.0}),
    );
    assert_eq!(n3["placed_count"], 3);
    assert_eq!(n3["overflow_count"], 0);

    // 6. Verify zero collisions and zero interlocking
    let col = call_tool_ok(&mut server, 16, "check_collisions", json!({"exact_bvh": true}));
    assert_eq!(col["has_collisions"], false);

    let il = call_tool_ok(&mut server, 17, "check_interlocking", json!({"resolution_mm": 2.5}));
    assert_eq!(il["has_interlocking"], false);

    // 7. Run slice & thermal analysis
    let slices = call_tool_ok(
        &mut server,
        18,
        "analyze_build",
        json!({"kind": "slices", "layer_step_mm": 2.0}),
    );
    assert!(slices["peak_area_mm2"].as_f64().unwrap_or(0.0) > 0.0);

    let thermal = call_tool_ok(&mut server, 19, "analyze_build", json!({"kind": "thermal"}));
    assert!(thermal["peak_density_pct"].as_f64().unwrap_or(0.0) > 0.0);

    // 8. Generate quote (HTML + PDF) and cleaning sheet
    let quote = call_tool_ok(
        &mut server,
        20,
        "generate_quote",
        json!({"customer": "ACME", "order_id": "SO-1001", "format": "html", "output_path": "quote.html"}),
    );
    assert_eq!(quote["order_part_count"], 3);
    assert!(dir.0.join("quote.html").exists());

    let _quote_pdf = call_tool_ok(
        &mut server,
        21,
        "generate_quote",
        json!({"format": "pdf", "output_path": "quote.pdf"}),
    );
    assert!(dir.0.join("quote.pdf").exists());

    let sheet = call_tool_ok(
        &mut server,
        22,
        "generate_cleaning_sheet",
        json!({"output_path": "cleaning.html", "job_title": "Batch 1"}),
    );
    assert_eq!(sheet["total_instances"], 3);
    assert!(dir.0.join("cleaning.html").exists());

    // 9. Export 3MF & STL, then save & reopen `.nestc`
    let exp_3mf = call_tool_ok(
        &mut server,
        23,
        "export_job",
        json!({"format": "3mf", "output_path": "build.3mf", "scope": "on_bed"}),
    );
    assert_eq!(exp_3mf["exported_instances"], 3);
    assert!(dir.0.join("build.3mf").exists());

    let stl_dir = dir.0.join("stls");
    std::fs::create_dir_all(&stl_dir).expect("create stl dir");
    let exp_stl = call_tool_ok(
        &mut server,
        24,
        "export_job",
        json!({"format": "stl", "output_path": "stls", "scope": "on_bed"}),
    );
    assert_eq!(
        exp_stl["exported_files"].as_array().expect("files").len(),
        3
    );

    let saved = call_tool_ok(&mut server, 25, "job_save", json!({"path": "job.nestc"}));
    assert_eq!(saved["total_instances"], 3);

    // Reset job and re-open
    let _ = call_tool_ok(&mut server, 26, "job_new", json!({}));
    let reopened = call_tool_ok(&mut server, 27, "job_open", json!({"path": "job.nestc"}));
    assert_eq!(reopened["total_instances"], 3);

    // Re-import exported 3MF into a fresh job
    let _ = call_tool_ok(&mut server, 28, "job_new", json!({}));
    let imported = call_tool_ok(
        &mut server,
        29,
        "import_parts",
        json!({"paths": ["build.3mf"], "quantity": 1}),
    );
    assert_eq!(imported["total_instances"], 3);

    // Undo / redo
    let u = call_tool_ok(&mut server, 30, "undo", json!({}));
    assert_eq!(u["undone"], true);
    let inspect = call_tool_ok(&mut server, 31, "job_inspect", json!({"include_parts": false}));
    assert_eq!(inspect["total_instances"], 0);

    let r = call_tool_ok(&mut server, 32, "redo", json!({}));
    assert_eq!(r["redone"], true);
    let inspect2 = call_tool_ok(&mut server, 33, "job_inspect", json!({"include_parts": false}));
    assert_eq!(inspect2["total_instances"], 3);
}

#[test]
fn mcp_collision_gate_and_hostile_inputs() {
    let dir = TempDir::new("hostile");
    let mut server = make_server(dir.0.clone());
    init_server(&mut server);

    // Place two overlapping boxes at the same position
    let p = call_tool_ok(
        &mut server,
        10,
        "add_primitive",
        json!({"shape": "box", "width_mm": 30.0, "depth_mm": 30.0, "height_mm": 30.0, "quantity": 2}),
    );
    let ids = p["instance_ids"].as_array().expect("ids");
    let id0 = ids[0].as_u64().expect("id0");
    let id1 = ids[1].as_u64().expect("id1");

    let _ = call_tool_ok(
        &mut server,
        11,
        "manage_parts",
        json!({"action": "move", "instance_id": id0, "position_mm": [50.0, 50.0, 0.0]}),
    );
    let _ = call_tool_ok(
        &mut server,
        12,
        "manage_parts",
        json!({"action": "move", "instance_id": id1, "position_mm": [55.0, 50.0, 0.0]}),
    );

    // Export should be refused by the collision safety gate
    let msg = call_tool_err(
        &mut server,
        13,
        "export_job",
        json!({"format": "3mf", "output_path": "bad.3mf", "scope": "on_bed"}),
    );
    assert!(msg.contains("collision"), "expected collision refusal: {msg}");

    // Path traversal refused through MCP
    let trav = call_tool_err(
        &mut server,
        14,
        "job_save",
        json!({"path": "../outside.nestc"}),
    );
    assert!(trav.contains("outside"), "expected scope refusal: {trav}");

    // Non-existent instance ID refused cleanly
    let bad_move = call_tool_err(
        &mut server,
        15,
        "manage_parts",
        json!({"action": "move", "instance_id": 999_999, "position_mm": [0.0, 0.0, 0.0]}),
    );
    assert!(bad_move.contains("not found"));
}

#[test]
fn mcp_import_step_file() {
    use cad_values::Vec3;
    use solidcraft_kernel::{ExportBody, ExportProduct, StepHeader, box_solid, step_export_products};

    let dir = TempDir::new("step_import");
    let body = box_solid(Vec3::ZERO, Vec3::new(25.0, 20.0, 12.0)).expect("box");
    let products = vec![ExportProduct {
        part_number: String::new(),
        revision: String::new(),
        name: "Housing".into(),
        bodies: vec![ExportBody {
            name: "Body1".into(),
            body: &body,
            color: None,
        }],
        children: Vec::new(),
    }];
    let step_text = step_export_products(&products, 0, &StepHeader::default()).expect("step export");
    let step_path = dir.0.join("housing.step");
    std::fs::write(&step_path, step_text.as_bytes()).expect("write step");

    let mut server = make_server(dir.0.clone());
    let imported = call_tool_ok(
        &mut server,
        1,
        "import_parts",
        json!({"paths": ["housing.step"], "quantity": 2}),
    );
    assert_eq!(imported["total_instances"], 2);
    assert_eq!(imported["imported"][0]["name"], "Housing");
    assert_eq!(imported["imported"][0]["is_watertight"], true);
}

fn write_box_stl(path: &std::path::Path, w: f32, d: f32, h: f32) {
    let shape = nestcraft_core::primitives::ParametricShape::Box {
        width_mm: w,
        depth_mm: d,
        height_mm: h,
    };
    let mesh = nestcraft_core::primitives::generate_primitive_mesh(&shape).expect("box mesh");
    let bytes = nestcraft_core::io::stl::write_binary_stl(&mesh, None).expect("encode stl");
    std::fs::write(path, bytes).expect("write stl");
}

#[test]
fn workflow_cli_arg_parsing() {
    use crate::workflow::parse_cli_args as parse_wf;

    assert!(parse_wf(&[]).is_none());
    assert!(parse_wf(&["--mcp".into()]).is_none());

    let p1 = parse_wf(&["--run-workflow".into(), "spec.json".into()])
        .expect("some")
        .expect("ok");
    assert_eq!(p1, PathBuf::from("spec.json"));

    let p2 = parse_wf(&["--run-workflow=C:/tmp/a.json".into()])
        .expect("some")
        .expect("ok");
    assert_eq!(p2, PathBuf::from("C:/tmp/a.json"));

    assert!(parse_wf(&["--run-workflow".into()]).expect("some").is_err());
    assert!(parse_wf(&["--run-workflow=".into()]).expect("some").is_err());
    assert!(
        parse_wf(&["--run-workflow".into(), "a.json".into(), "--bogus".into()])
            .expect("some")
            .is_err()
    );
}

#[test]
fn generate_quote_headless_quote_dir_workflow() {
    let root = TempDir::new("quote_dir_wf");
    let quote_dir = root.0.join("PQ-2026-0099");
    std::fs::create_dir_all(&quote_dir).expect("mkdir");
    write_box_stl(&quote_dir.join("bracket.stl"), 40.0, 30.0, 20.0);

    let mut server = make_server(root.0.clone());
    init_server(&mut server);

    let res = call_tool_ok(
        &mut server,
        2,
        "generate_quote",
        json!({
            "quote_dir": quote_dir.display().to_string(),
            "headless": true,
            "open_in_browser": false,
            "nest_preset": "fast"
        }),
    );

    assert_eq!(res["mode"], "headless");
    assert_eq!(res["quote_name"], "PQ-2026-0099");
    assert_eq!(res["opened_in_browser"], false);
    assert!(
        res["machine_name"]
            .as_str()
            .expect("machine_name")
            .contains("Formiga"),
        "small part should auto-select Formiga: {res}"
    );

    let html_path = quote_dir.join("PQ-2026-0099.html");
    let txt_path = quote_dir.join("PQ-2026-0099.txt");
    let nestc_path = quote_dir.join("PQ-2026-0099.nestc");
    assert!(html_path.is_file(), "HTML report must exist");
    assert!(txt_path.is_file(), "explanation .txt must exist");
    assert!(nestc_path.is_file(), "saved .nestc must exist");

    let html = std::fs::read_to_string(&html_path).expect("read html");
    assert!(
        html.contains("data:image/png;base64,"),
        "HTML report should embed rendered platform views"
    );

    let txt = std::fs::read_to_string(&txt_path).expect("read txt");
    assert!(txt.contains("PQ-2026-0099"));
    assert!(txt.contains("bracket"));
    assert!(txt.contains("3D Auto-Nest"));
    assert!(txt.contains("Quote Summary"));

    let nestc_bytes = std::fs::read(&nestc_path).expect("read nestc");
    let loaded = nestcraft_core::io::nestc::read_nestc(&nestc_bytes).expect("parse nestc");
    assert_eq!(loaded.instances.len(), 1);
}

#[test]
fn generate_quote_path_scope_enforced_and_windowed_requires_dir() {
    let root = TempDir::new("scope_wf");
    let outside = TempDir::new("outside_wf");
    let mut server = make_server(root.0.clone());

    let err_outside = call_tool_err(
        &mut server,
        1,
        "generate_quote",
        json!({
            "quote_dir": outside.0.display().to_string(),
            "headless": true,
            "open_in_browser": false
        }),
    );
    assert!(err_outside.contains("outside"), "expected scope refusal: {err_outside}");

    let err_no_dir = call_tool_err(
        &mut server,
        2,
        "generate_quote",
        json!({
            "headless": false
        }),
    );
    assert!(
        err_no_dir.contains("quote_dir"),
        "expected missing quote_dir error: {err_no_dir}"
    );
}

#[test]
fn material_filtering_skips_non_sls_and_handles_multi_sls() {
    let root = TempDir::new("mat_filter");
    let quote_dir = root.0.join("PQ-2026-MAT");
    std::fs::create_dir_all(&quote_dir).expect("mkdir");
    write_box_stl(&quote_dir.join("clip.stl"), 35.0, 25.0, 15.0);

    let mut server = make_server(root.0.clone());

    // 1. All non-SLS materials -> skipped cleanly, writes explanation .txt, no .html
    let skipped = call_tool_ok(
        &mut server,
        1,
        "generate_quote",
        json!({
            "quote_dir": quote_dir.display().to_string(),
            "materials": ["SLA Clear", "ABS (FDM)", "PLA"],
            "headless": true,
            "open_in_browser": false
        }),
    );
    assert_eq!(skipped["skipped"], true);
    assert_eq!(skipped["skipped_materials"].as_array().expect("arr").len(), 3);
    assert!(!quote_dir.join("PQ-2026-MAT.html").exists());
    let skip_txt = std::fs::read_to_string(quote_dir.join("PQ-2026-MAT.txt")).expect("read txt");
    assert!(skip_txt.contains("SLA Clear"));
    assert!(skip_txt.contains("ABS (FDM)"));

    // 2. Mixed SLS + non-SLS -> quotes both SLS materials, skips SLA/FDM
    let mixed = call_tool_ok(
        &mut server,
        2,
        "generate_quote",
        json!({
            "quote_dir": quote_dir.display().to_string(),
            "materials": ["PA2200", "SLA Tough 1500", "ABS (FDM)", "PA3200GB"],
            "headless": true,
            "open_in_browser": false,
            "nest_preset": "fast"
        }),
    );
    assert_eq!(mixed["parallel_count"], 2);
    assert_eq!(mixed["skipped_materials"].as_array().expect("arr").len(), 2);
    assert!(quote_dir.join("PQ-2026-MAT_PA2200.html").is_file());
    assert!(quote_dir.join("PQ-2026-MAT_PA3200GB.html").is_file());
    assert!(quote_dir.join("PQ-2026-MAT_PA2200.txt").is_file());
    assert!(quote_dir.join("PQ-2026-MAT_PA3200GB.txt").is_file());
}

#[test]
fn auto_machine_selection_picks_formiga_vs_farsoon_and_flags_oversized() {
    use crate::workflow::{
        FitResult, WorkflowMachineSpec, fits_usable_envelope, select_machine_for_job,
    };

    // Diagonal/vertical fit check: 420×40×30 slender bar fits Farsoon usable [362, 362, 450].
    assert_ne!(
        fits_usable_envelope([30.0, 40.0, 420.0], [362.0, 362.0, 450.0]),
        FitResult::Oversized {
            excess_mm: [0.0, 0.0, 0.0]
        }
    );
    // 480×30×20 fits diagonally in Farsoon XY ( (480+30)/sqrt(2) = 360.6 <= 362, z=20 <= 450 ).
    assert_eq!(
        fits_usable_envelope([20.0, 30.0, 480.0], [362.0, 362.0, 450.0]),
        FitResult::FitsDiagonal
    );

    // Medium-large part (280×250×100) exceeds Formiga (175×220×300) and auto-upgrades to Farsoon.
    let mut big_job = nestcraft_core::model::BuildJob::new(
        nestcraft_core::model::MachineProfile::FormigaP110,
    );
    let big_mesh = nestcraft_core::primitives::generate_primitive_mesh(
        &nestcraft_core::primitives::ParametricShape::Box {
            width_mm: 280.0,
            depth_mm: 250.0,
            height_mm: 100.0,
        },
    )
    .expect("big box");
    let (pid, _) = big_job.add_or_reuse_part("large_cover", std::sync::Arc::new(big_mesh));
    big_job.add_instance_on_floor_next(pid).expect("inst");
    let sel = select_machine_for_job(&big_job, "pa2200", &WorkflowMachineSpec::Auto);
    assert!(sel.profile.is_farsoon(), "expected Farsoon upgrade: {}", sel.reason);
    assert!(sel.oversized_parts.is_empty());

    // End-to-end mixed fitting + oversized part in quote_dir.
    let root = TempDir::new("oversize_wf");
    let quote_dir = root.0.join("PQ-2026-OVERSIZE");
    std::fs::create_dir_all(&quote_dir).expect("mkdir");
    write_box_stl(&quote_dir.join("small_ok.stl"), 40.0, 30.0, 20.0);
    write_box_stl(&quote_dir.join("huge_frame.stl"), 600.0, 400.0, 300.0);

    let mut server = make_server(root.0.clone());
    let res = call_tool_ok(
        &mut server,
        1,
        "generate_quote",
        json!({
            "quote_dir": quote_dir.display().to_string(),
            "headless": true,
            "open_in_browser": false,
            "nest_preset": "fast"
        }),
    );
    assert!(
        res["machine_name"]
            .as_str()
            .expect("machine_name")
            .contains("Farsoon")
    );
    let oversized = res["oversized_parts"].as_array().expect("oversized array");
    assert_eq!(oversized.len(), 1);
    assert_eq!(oversized[0]["name"], "huge_frame");
    // Fitting part was still quoted & saved!
    assert!(quote_dir.join("PQ-2026-OVERSIZE.html").is_file());
    let txt = std::fs::read_to_string(quote_dir.join("PQ-2026-OVERSIZE.txt")).expect("read txt");
    assert!(txt.contains("OVERSIZED PARTS"));
    assert!(txt.contains("huge_frame"));
    assert!(txt.contains("Split Part"));
}

#[test]
fn dfm_checks_flag_thin_walls_solid_blocks_and_suspected_text() {
    use crate::workflow::{analyze_job_dfm, detect_suspected_text_or_logo};
    use nestcraft_core::model::{BuildJob, MachineProfile, TriMesh};
    use nestcraft_core::primitives::{ParametricShape, generate_primitive_mesh};

    let mut job = BuildJob::new(MachineProfile::FormigaP110);

    // 1. Thin wall slab (0.4 mm < 0.6 mm threshold)
    let thin = generate_primitive_mesh(&ParametricShape::Box {
        width_mm: 40.0,
        depth_mm: 40.0,
        height_mm: 0.4,
    })
    .expect("thin slab");
    let (p_thin, _) = job.add_or_reuse_part("thin_fin", std::sync::Arc::new(thin));
    job.add_instance_on_floor_next(p_thin).expect("inst");

    // 2. Solid bulky cube (60×60×60 mm = 216 cm³)
    let cube = generate_primitive_mesh(&ParametricShape::Box {
        width_mm: 60.0,
        depth_mm: 60.0,
        height_mm: 60.0,
    })
    .expect("cube");
    let (p_cube, _) = job.add_or_reuse_part("heavy_block", std::sync::Arc::new(cube));
    job.add_instance_on_floor_next(p_cube).expect("inst");

    let dfm = analyze_job_dfm(&job);
    assert!(
        dfm.thin_wall_parts.iter().any(|p| p.name == "thin_fin"),
        "expected thin_fin in thin_wall_parts: {dfm:?}"
    );
    assert!(
        dfm.solid_block_parts.iter().any(|p| p.name == "heavy_block"),
        "expected heavy_block in solid_block_parts: {dfm:?}"
    );

    // 3. Suspected embossed text/logo: host planar plate + 3 disconnected 4-tri glyph islands at +0.5 mm.
    let mut positions = vec![
        // Host face at z = 0 (20 × 20 mm = 400 mm²)
        [0.0_f32, 0.0, 0.0],
        [20.0, 0.0, 0.0],
        [20.0, 20.0, 0.0],
        [0.0, 20.0, 0.0],
    ];
    let mut indices = vec![[0u32, 1, 2], [0, 2, 3]];

    let add_glyph_island = |pos: &mut Vec<[f32; 3]>, idx: &mut Vec<[u32; 3]>, x0: f32, y0: f32| {
        let b = pos.len() as u32;
        // 4 triangles forming a 2×3 mm diamond/letter patch at z = 0.5 mm
        pos.push([x0, y0, 0.5]);
        pos.push([x0 + 2.0, y0, 0.5]);
        pos.push([x0 + 2.0, y0 + 3.0, 0.5]);
        pos.push([x0, y0 + 3.0, 0.5]);
        pos.push([x0 + 1.0, y0 + 1.5, 0.5]);
        idx.push([b, b + 1, b + 4]);
        idx.push([b + 1, b + 2, b + 4]);
        idx.push([b + 2, b + 3, b + 4]);
        idx.push([b + 3, b, b + 4]);
    };

    // Single boss -> should NOT trigger (minimal false positives).
    add_glyph_island(&mut positions, &mut indices, 2.0, 5.0);
    let single_boss = TriMesh::from_indexed(positions.clone(), indices.clone()).expect("mesh");
    assert!(
        detect_suspected_text_or_logo(&single_boss, 1, "one_boss").is_none(),
        "single boss must not trigger suspected text"
    );

    // Add 2 more islands (total 3) -> should trigger suspected embossed text/logo!
    add_glyph_island(&mut positions, &mut indices, 6.0, 5.0);
    add_glyph_island(&mut positions, &mut indices, 10.0, 5.0);
    let marked = TriMesh::from_indexed(positions, indices).expect("mesh");
    let detected = detect_suspected_text_or_logo(&marked, 2, "labeled_plate")
        .expect("3 glyph islands at +0.5 mm should trigger suspected text");
    assert_eq!(detected.relief_kind, "embossed");
    assert_eq!(detected.island_count, 3);
    assert!((detected.step_depth_mm - 0.5).abs() < 0.05);
}
