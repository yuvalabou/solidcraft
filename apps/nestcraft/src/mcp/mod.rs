//! Headless NestCraft MCP server (`nestcraft --mcp`) over JSON-RPC 2.0 stdio.
//!
//! Built on the shared [`solidcraft_mcp_server`] protocol crate, exposing NestCraft's
//! pure-Rust SLS build preparation, 2D/3D nesting, collision/interlock QA, slicing,
//! thermal analysis, quoting, and cleaning-sheet workflows to coding agents and ERP pipelines.

mod handlers;
#[cfg(test)]
mod tests;
mod tools;

use std::io;
use std::path::{Component, Path, PathBuf};

use nestcraft_core::io::nestc;
use nestcraft_core::model::{BuildJob, MachineProfile};
use nestcraft_core::report::{QuotingConfig, SLS_MATERIALS};
use serde_json::{Value, json};
use solidcraft_mcp_server::{Contents, Info, ProgressReporter, Server, Tools};

/// Maximum JSON-RPC request line length (4 MiB).
const MAX_LINE_BYTES: usize = 4 * 1024 * 1024;

/// Maximum undo snapshots retained in memory per headless MCP session.
const MAX_UNDO_DEPTH: usize = 32;

/// Parsed CLI configuration for `nestcraft --mcp`.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct McpCliConfig {
    /// Allowed filesystem directories for file-reading and file-writing tools.
    pub allow_paths: Vec<PathBuf>,
    /// Optional `.nestc` project file to open on startup.
    pub open_path: Option<PathBuf>,
}

/// Parse `--mcp` CLI flags from process arguments (excluding `argv[0]`).
///
/// Returns `None` when `--mcp` is not present so the desktop GUI launches normally.
pub fn parse_cli_args(args: &[String]) -> Option<Result<McpCliConfig, String>> {
    if !args.iter().any(|a| a == "--mcp") {
        return None;
    }

    let mut cfg = McpCliConfig::default();
    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        if arg == "--mcp" {
            i += 1;
        } else if arg == "--allow-path" {
            let Some(val) = args.get(i + 1) else {
                return Some(Err("missing directory after --allow-path".to_owned()));
            };
            cfg.allow_paths.push(PathBuf::from(val));
            i += 2;
        } else if let Some(val) = arg.strip_prefix("--allow-path=") {
            if val.is_empty() {
                return Some(Err("empty directory in --allow-path=".to_owned()));
            }
            cfg.allow_paths.push(PathBuf::from(val));
            i += 1;
        } else if arg == "--open" {
            let Some(val) = args.get(i + 1) else {
                return Some(Err("missing file path after --open".to_owned()));
            };
            cfg.open_path = Some(PathBuf::from(val));
            i += 2;
        } else if let Some(val) = arg.strip_prefix("--open=") {
            if val.is_empty() {
                return Some(Err("empty file path in --open=".to_owned()));
            }
            cfg.open_path = Some(PathBuf::from(val));
            i += 1;
        } else {
            return Some(Err(format!(
                "unknown --mcp option `{arg}` (usage: nestcraft --mcp [--allow-path DIR]... [--open FILE.nestc])"
            )));
        }
    }

    Some(Ok(cfg))
}

/// Directory allow-list enforcing that MCP file tools cannot escape approved folders.
#[derive(Debug, Clone)]
pub struct PathScope {
    roots: Vec<PathBuf>,
}

impl PathScope {
    /// Build a path scope from canonicalized directory roots.
    pub fn from_dirs(dirs: impl IntoIterator<Item = PathBuf>) -> Self {
        let mut roots = Vec::new();
        for dir in dirs {
            if let Ok(canon) = std::fs::canonicalize(&dir)
                && canon.is_dir()
                && !roots.contains(&canon)
            {
                roots.push(canon);
            }
        }
        Self { roots }
    }

    /// Reject empty strings, NUL bytes, and Windows UNC/device paths.
    fn validate_raw_path(raw: &str) -> Result<&Path, String> {
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            return Err("path must not be empty".to_owned());
        }
        if trimmed.contains('\0') {
            return Err("path must not contain NUL bytes".to_owned());
        }
        if trimmed.starts_with(r"\\") || trimmed.starts_with("//") {
            return Err("UNC and device paths are not allowed".to_owned());
        }
        Ok(Path::new(trimmed))
    }

    fn is_within_roots(&self, canonical: &Path) -> bool {
        self.roots.iter().any(|root| canonical.starts_with(root))
    }

    fn anchor(&self, path: &Path) -> Result<PathBuf, String> {
        if path.is_absolute() {
            Ok(path.to_path_buf())
        } else if let Some(first) = self.roots.first() {
            Ok(first.join(path))
        } else {
            Err("no allowed directories configured (pass --allow-path DIR)".to_owned())
        }
    }

    /// Resolve an existing file path for reading, refusing anything outside allowed roots.
    pub fn resolve_read(&self, raw: &str) -> Result<PathBuf, String> {
        let path = Self::validate_raw_path(raw)?;
        let candidate = self.anchor(path)?;
        let canon = std::fs::canonicalize(&candidate)
            .map_err(|e| format!("cannot access `{}`: {e}", candidate.display()))?;
        if !self.is_within_roots(&canon) {
            return Err(format!(
                "path `{}` is outside the allowed directories",
                path.display()
            ));
        }
        Ok(canon)
    }

    /// Resolve a file path for writing, refusing traversal or targets outside allowed roots.
    pub fn resolve_write(&self, raw: &str) -> Result<PathBuf, String> {
        let path = Self::validate_raw_path(raw)?;
        let candidate = self.anchor(path)?;

        let file_name = match candidate.components().next_back() {
            Some(Component::Normal(name)) => name.to_os_string(),
            _ => return Err(format!("invalid output file name `{}`", path.display())),
        };
        let Some(parent) = candidate.parent() else {
            return Err(format!("output path `{}` has no parent directory", path.display()));
        };
        let canon_parent = std::fs::canonicalize(parent)
            .map_err(|e| format!("output directory `{}` does not exist: {e}", parent.display()))?;
        if !self.is_within_roots(&canon_parent) {
            return Err(format!(
                "output path `{}` is outside the allowed directories",
                path.display()
            ));
        }
        let target = canon_parent.join(file_name);
        if target.exists() {
            let canon_target = std::fs::canonicalize(&target)
                .map_err(|e| format!("cannot resolve existing file `{}`: {e}", target.display()))?;
            if !self.is_within_roots(&canon_target) {
                return Err(format!(
                    "output path `{}` resolves outside the allowed directories",
                    path.display()
                ));
            }
        }
        Ok(target)
    }

    /// Resolve an existing directory for multi-file output (e.g. STL batch export).
    pub fn resolve_dir(&self, raw: &str) -> Result<PathBuf, String> {
        let path = Self::validate_raw_path(raw)?;
        let candidate = self.anchor(path)?;
        let canon = std::fs::canonicalize(&candidate)
            .map_err(|e| format!("cannot access directory `{}`: {e}", candidate.display()))?;
        if !canon.is_dir() {
            return Err(format!("`{}` is not a directory", path.display()));
        }
        if !self.is_within_roots(&canon) {
            return Err(format!(
                "directory `{}` is outside the allowed directories",
                path.display()
            ));
        }
        Ok(canon)
    }
}

/// Stateful headless NestCraft session backing the MCP server.
pub struct NestCraftMcp {
    pub(crate) job: BuildJob,
    pub(crate) quoting: QuotingConfig,
    pub(crate) current_path: Option<PathBuf>,
    pub(crate) undo_stack: Vec<BuildJob>,
    pub(crate) redo_stack: Vec<BuildJob>,
    pub(crate) scope: PathScope,
}

impl NestCraftMcp {
    /// Create a new headless MCP session with an empty Formiga P110 build job and explicit path scope.
    pub fn new(scope: PathScope) -> Self {
        let job = BuildJob::new(MachineProfile::FormigaP110);
        let quoting = QuotingConfig::for_job(&job);
        Self {
            job,
            quoting,
            current_path: None,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            scope,
        }
    }

    /// Build a session from CLI options, defaulting path scope to CWD if no `--allow-path` was given.
    pub fn from_cli(cfg: McpCliConfig) -> Result<Self, String> {
        let mut dirs = cfg.allow_paths;
        if dirs.is_empty()
            && let Ok(cwd) = std::env::current_dir()
        {
            dirs.push(cwd);
        }
        if let Some(open) = &cfg.open_path
            && let Some(parent) = open.parent()
            && !parent.as_os_str().is_empty()
        {
            dirs.push(parent.to_path_buf());
        }
        let scope = PathScope::from_dirs(dirs);
        let mut session = Self::new(scope);
        if let Some(cfg_dir) = crate::app::nestcraft_data_dir()
            && let Some(persisted) = crate::app::load_quoting_config_from_dir(&cfg_dir)
        {
            session.quoting = persisted;
        }

        if let Some(open) = cfg.open_path {
            let resolved = session.scope.resolve_read(&open.to_string_lossy())?;
            let bytes = std::fs::read(&resolved)
                .map_err(|e| format!("failed to read `{}`: {e}", resolved.display()))?;
            let job = nestc::read_nestc(&bytes)
                .map_err(|e| format!("failed to open `{}`: {e}", resolved.display()))?;
            session.quoting.apply_machine_defaults(&job.machine);
            session.job = job;
            session.current_path = Some(resolved);
        }
        Ok(session)
    }

    /// Snapshot the current job onto the undo stack before a mutating operation.
    pub(crate) fn push_undo(&mut self) {
        if self.undo_stack.len() >= MAX_UNDO_DEPTH {
            self.undo_stack.remove(0);
        }
        self.undo_stack.push(self.job.clone());
        self.redo_stack.clear();
    }

    /// Undo the most recent job mutation.
    pub(crate) fn undo(&mut self) -> bool {
        if let Some(prev) = self.undo_stack.pop() {
            self.redo_stack.push(self.job.clone());
            self.job = prev;
            true
        } else {
            false
        }
    }

    /// Redo the most recently undone job mutation.
    pub(crate) fn redo(&mut self) -> bool {
        if let Some(next) = self.redo_stack.pop() {
            self.undo_stack.push(self.job.clone());
            self.job = next;
            true
        } else {
            false
        }
    }

    /// Build a compact JSON summary of the current build job.
    pub(crate) fn job_summary_json(&self) -> Value {
        let metrics = self.job.bed_metrics();
        let size = self.job.machine.size_mm();
        let on_bed = self
            .job
            .instances
            .iter()
            .filter(|inst| {
                self.job.is_instance_visible(inst)
                    && self
                        .job
                        .part(inst.part_id)
                        .is_some_and(|p| self.job.is_bounds_on_bed(inst.mesh_world_bounds(&p.mesh)))
            })
            .count();
        let est_hours = nestcraft_core::report::estimate_build_hours(
            f64::from(metrics.max_z_mm),
            &self.quoting,
        );
        json!({
            "machine": {
                "name": self.job.machine.name(),
                "size_mm": size,
                "bed_origin": format!("{:?}", self.job.bed_origin),
                "clearance_mm": self.job.clearance_mm,
                "wall_margin_mm": self.job.wall_margin_mm,
                "min_z_mm": self.job.min_z_mm,
            },
            "material_id": self.job.material_id,
            "current_path": self.current_path.as_ref().map(|p| p.display().to_string()),
            "part_prototypes": self.job.parts.len(),
            "total_instances": self.job.instances.len(),
            "on_bed_instances": on_bed,
            "off_bed_instances": self.job.instances.len().saturating_sub(on_bed),
            "group_count": self.job.groups.len(),
            "max_z_mm": metrics.max_z_mm,
            "total_part_volume_cm3": metrics.volume_mm3 / 1000.0,
            "packing_density_pct": metrics.packing_density_pct,
            "estimated_build_hours": est_hours,
            "undo_depth": self.undo_stack.len(),
            "redo_depth": self.redo_stack.len(),
        })
    }

    /// Build a JSON listing of all part prototypes and placed instances.
    pub(crate) fn job_parts_json(&self) -> Value {
        let parts: Vec<Value> = self
            .job
            .parts
            .iter()
            .map(|p| {
                json!({
                    "part_id": p.id.0,
                    "name": p.name,
                    "dimensions_mm": p.mesh.dimensions(),
                    "volume_cm3": p.mesh.volume_mm3 / 1000.0,
                    "surface_area_cm2": p.mesh.surface_area_mm2 / 100.0,
                    "triangles": p.mesh.indices.len(),
                })
            })
            .collect();
        let instances: Vec<Value> = self
            .job
            .instances
            .iter()
            .map(|inst| {
                let (wb, on_bed, in_bounds) = self
                    .job
                    .part(inst.part_id)
                    .map(|p| {
                        let wb = inst.mesh_world_bounds(&p.mesh);
                        (Some(wb), self.job.is_bounds_on_bed(wb), self.job.is_instance_in_bounds(inst.id))
                    })
                    .unwrap_or((None, false, false));
                json!({
                    "instance_id": inst.id.0,
                    "part_id": inst.part_id.0,
                    "translation_mm": inst.translation(),
                    "euler_deg": inst.euler_deg(),
                    "world_bounds_mm": wb,
                    "rotation_constraint": format!("{:?}", inst.constraint),
                    "hidden": inst.hidden,
                    "locked": inst.locked,
                    "group_id": inst.group_id.map(|g| g.0),
                    "on_bed": on_bed,
                    "in_bounds": in_bounds,
                })
            })
            .collect();
        json!({
            "parts": parts,
            "instances": instances,
        })
    }

    fn machines_catalog_json(&self) -> Value {
        let materials: Vec<Value> = SLS_MATERIALS
            .iter()
            .map(|m| {
                json!({
                    "id": m.id,
                    "short_code": m.short_code,
                    "name": m.name,
                    "bulk_density_g_cm3": m.bulk_density_g_cm3,
                    "sintered_density_g_cm3": m.sintered_density_g_cm3,
                    "powder_price_per_kg": m.powder_price_per_kg,
                    "recovery_rate": m.recovery_rate,
                })
            })
            .collect();
        json!({
            "machines": [
                {"id": "formiga_p110", "name": "EOS Formiga P110", "size_mm": [200.0, 250.0, 330.0], "default_origin": "front_left"},
                {"id": "farsoon_ht403p", "name": "Farsoon HT403P", "size_mm": [400.0, 400.0, 450.0], "default_origin": "center"},
                {"id": "custom", "name": "Custom", "size_mm": [200.0, 250.0, 330.0], "default_origin": "front_left"}
            ],
            "materials": materials,
        })
    }
}

impl Tools for NestCraftMcp {
    fn instructions(&self) -> String {
        "NestCraft SLS powder-bed 3D nesting & build-preparation MCP server. \
         Start with `job_inspect` to see the active machine and parts, `job_new` or `job_open` to \
         initialize a build, `import_parts` or `add_primitive` to load meshes, `check_manifold` / \
         `manage_parts` (action: \"repair\") to ensure watertightness, `nest_2d` / `nest_3d` / \
         `gravity_settle` to pack parts, `check_collisions` and `check_interlocking` to verify \
         print safety, and `export_job`, `generate_quote` (supports `headless: false` for live \
         windowed GUI execution, `quote_dir`/`quote_dirs` for auto-discovery and parallel quotes, \
         auto Formiga/Farsoon machine selection, non-SLS material filtering, and DFM notes), or \
         `generate_cleaning_sheet` to write production outputs."
            .to_owned()
    }

    fn list(&mut self) -> Vec<Value> {
        tools::definitions()
    }

    fn call(&mut self, name: &str, args: &Value) -> Value {
        self.call_with_progress(name, args, None)
    }

    fn call_with_progress(
        &mut self,
        name: &str,
        args: &Value,
        progress: Option<&ProgressReporter>,
    ) -> Value {
        handlers::dispatch(self, name, args, progress)
    }

    fn resources(&self) -> Vec<Value> {
        vec![
            json!({
                "uri": "nestcraft://job/summary",
                "name": "Build Job Summary",
                "description": "Active machine profile, build height, volume, packing density, and estimated build hours.",
                "mimeType": "application/json",
            }),
            json!({
                "uri": "nestcraft://job/parts",
                "name": "Build Job Parts & Instances",
                "description": "All part prototypes and placed instances with transforms, bounding boxes, and on-bed status.",
                "mimeType": "application/json",
            }),
            json!({
                "uri": "nestcraft://machines",
                "name": "Machines & SLS Materials Catalog",
                "description": "Built-in SLS machine profiles and powder material properties.",
                "mimeType": "application/json",
            }),
        ]
    }

    fn read_resource(&mut self, uri: &str) -> Option<Result<Contents, String>> {
        match uri {
            "nestcraft://job/summary" => Some(Ok(Contents::json(&self.job_summary_json()))),
            "nestcraft://job/parts" => Some(Ok(Contents::json(&self.job_parts_json()))),
            "nestcraft://machines" => Some(Ok(Contents::json(&self.machines_catalog_json()))),
            _ => None,
        }
    }
}

/// Run the NestCraft MCP JSON-RPC 2.0 server over stdio until EOF.
pub fn run_stdio(cfg: McpCliConfig) -> io::Result<()> {
    let session = NestCraftMcp::from_cli(cfg).map_err(io::Error::other)?;
    let info = Info {
        name: "nestcraft",
        title: "NestCraft",
        version: env!("CARGO_PKG_VERSION"),
        max_line: MAX_LINE_BYTES,
    };
    let mut server = Server::new(info, session);
    let stdin = io::stdin();
    let stdout = io::stdout();
    server.serve(stdin.lock(), stdout.lock())
}
