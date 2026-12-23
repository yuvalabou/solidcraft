//! End-to-end quote & report workflow automation (shared between headless MCP and windowed GUI).
//!
//! Supports:
//! - `--run-workflow <SPEC.json>` CLI mode for launching a live NestCraft GUI window that
//!   imports, auto-selects the SLS machine, checks DFM (oversize, thin walls, solid blocks,
//!   suspected embossed/debossed text or logos), nests, generates a GPU-rendered report,
//!   saves `.html`/`.txt`/`.nestc` into the quote directory, opens the report in the browser,
//!   and stays open for interactive inspection.
//! - Shared material filtering (skipping non-SLS materials like SLA/FDM), automatic
//!   Formiga vs. Farsoon machine selection, oversize-part handling, and DFM analysis for both
//!   headless and windowed MCP runs.

use std::collections::{HashMap, HashSet, VecDeque};
use std::path::{Path, PathBuf};

use nestcraft_core::collision;
use nestcraft_core::io::nestc;
use nestcraft_core::manifold;
use nestcraft_core::measure::{IMPORT_THIN_WALL_THRESHOLD_MM, detect_thin_walls_below};
use nestcraft_core::model::{
    BedOrigin, BuildJob, IDENTITY_TRANSFORM, InstanceId, MachineProfile, PartId, TriMesh,
};
use nestcraft_core::nest2d::Nest2dConfig;
use nestcraft_core::nest3d::{Nest3dConfig, Nest3dPreset};
use nestcraft_core::report::{
    BuildReport, MaterialEntry, QuoteScope, SLS_MATERIALS, format_money_1dp,
};
use nestcraft_core::voxel::min_bbox_orientation;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use crate::app::{
    FARSOON_WALL_MARGIN_MM, FORMIGA_EFFECTIVE_SIZE_MM, FORMIGA_WALL_MARGIN_MM, NestCraftApp,
    write_bytes_atomic,
};
use crate::ui_modals::open_file_in_default_app;

/// Minimum OBB thickness (mm) to consider a part a solid bulky block.
const SOLID_BLOCK_MIN_DIM_MM: f32 = 15.0;
/// Minimum part volume (cm³) to consider a part a solid bulky block.
const SOLID_BLOCK_MIN_VOL_CM3: f64 = 25.0;
/// Minimum OBB fill ratio to flag a part as a solid bulky block.
const SOLID_BLOCK_MIN_FILL_RATIO: f64 = 0.60;
/// Minimum equivalent wall thickness `2V/A` (mm) to flag a part as a solid bulky block.
const SOLID_BLOCK_MIN_EQ_THICKNESS_MM: f64 = 12.0;

/// Parse `--run-workflow <SPEC.json>` CLI flag (excluding `argv[0]`).
///
/// Returns `None` when `--run-workflow` is not present.
pub fn parse_cli_args(args: &[String]) -> Option<Result<PathBuf, String>> {
    if !args
        .iter()
        .any(|a| a == "--run-workflow" || a.starts_with("--run-workflow="))
    {
        return None;
    }

    let mut spec_path: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        if arg == "--run-workflow" {
            let Some(val) = args.get(i + 1) else {
                return Some(Err("missing spec file path after --run-workflow".to_owned()));
            };
            spec_path = Some(PathBuf::from(val));
            i += 2;
        } else if let Some(val) = arg.strip_prefix("--run-workflow=") {
            if val.is_empty() {
                return Some(Err("empty spec file path in --run-workflow=".to_owned()));
            }
            spec_path = Some(PathBuf::from(val));
            i += 1;
        } else {
            return Some(Err(format!(
                "unknown --run-workflow option `{arg}` (usage: nestcraft --run-workflow SPEC.json)"
            )));
        }
    }

    match spec_path {
        Some(p) => Some(Ok(p)),
        None => Some(Err("missing spec file path for --run-workflow".to_owned())),
    }
}

/// Machine selection specification for a quote workflow.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum WorkflowMachineSpec {
    /// Automatically pick Formiga P110/P100 vs. Farsoon HT403P based on part OBB size & material.
    #[default]
    Auto,
    /// EOS Formiga P110 (`195 × 240 × 300 mm` effective, `10 mm` wall margin).
    FormigaP110,
    /// EOS Formiga P100 (`195 × 240 × 300 mm` effective, `10 mm` wall margin, PA3200GB).
    FormigaP100,
    /// Farsoon HT403P (`400 × 400 × 450 mm`, `19 mm` wall margin).
    FarsoonHT403P,
    /// Custom machine chamber envelope.
    Custom { name: String, size_mm: [f32; 3] },
}

/// Nesting step configuration for a quote workflow.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum WorkflowNestMode {
    None,
    Nest2d,
    Nest3d { preset: String },
}

/// Serializable workflow specification written by `nestcraft --mcp` and consumed by
/// `nestcraft --run-workflow <spec.json>`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorkflowSpec {
    pub quote_dir: PathBuf,
    pub quote_name: String,
    pub output_stem: String,
    pub format: String,
    pub machine: WorkflowMachineSpec,
    pub material_id: String,
    pub skipped_materials: Vec<SkippedMaterial>,
    pub clearance_mm: Option<f32>,
    pub wall_margin_mm: Option<f32>,
    pub min_z_mm: Option<f32>,
    pub staged_nestc: Option<PathBuf>,
    pub import_paths: Vec<PathBuf>,
    pub quantity: usize,
    pub quantities: HashMap<String, usize>,
    pub repair: bool,
    pub nest: WorkflowNestMode,
    pub scope: String,
    pub customer: Option<String>,
    pub project: Option<String>,
    pub order_id: Option<String>,
    pub open_in_browser: bool,
    pub write_summary_txt: bool,
    pub save_nestc: bool,
    pub result_path: PathBuf,
}

/// Result written atomically by the GUI window to `WorkflowSpec::result_path`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorkflowResult {
    pub ok: bool,
    pub error: Option<String>,
    pub mode: String,
    pub quote_name: String,
    pub machine_name: String,
    pub machine_reason: String,
    pub material_id: String,
    pub report_path: Option<String>,
    pub summary_txt_path: Option<String>,
    pub nestc_path: Option<String>,
    pub opened_in_browser: bool,
    pub skipped_materials: Vec<SkippedMaterial>,
    pub oversized_parts: Vec<OversizedPartInfo>,
    pub dfm: WorkflowDfmReport,
    pub warnings: Vec<String>,
    pub explanation: String,
    pub quote_summary: Value,
}

/// Non-SLS material skipped during quote generation.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SkippedMaterial {
    pub requested: String,
    pub reason: String,
}

/// Result of classifying requested material strings against the SLS catalog.
#[derive(Debug, Clone, Default)]
pub struct MaterialResolution {
    pub sls_materials: Vec<String>,
    pub skipped_non_sls: Vec<SkippedMaterial>,
}

fn normalize_material_key(raw: &str) -> String {
    raw.chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .map(|c| c.to_ascii_lowercase())
        .collect()
}

/// Known non-SLS process/material keywords that should always be skipped until SLA/FDM quoting exists.
const NON_SLS_KEYWORDS: &[&str] = &[
    "sla",
    "fdm",
    "fff",
    "dlp",
    "lcd",
    "mjf",
    "polyjet",
    "resin",
    "photopolymer",
    "pla",
    "abs",
    "petg",
    "asa",
    "pcabs",
    "ultem",
    "peek",
    "cnc",
    "aluminum",
    "aluminium",
    "steel",
    "brass",
    "titanium",
    "sheetmetal",
    "clear",
    "tough1500",
    "tough2000",
    "durable",
    "castable",
    "draft",
];

/// Match a single material string against the SLS catalog (custom + built-in) and common aliases.
/// Returns `Some(sls_material_id)` if it is a supported SLS material, or `None` if non-SLS/unknown.
pub fn match_sls_material(raw: &str, catalog: &[MaterialEntry]) -> Option<String> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return None;
    }
    let norm = normalize_material_key(trimmed);
    if norm.is_empty() {
        return None;
    }

    // Reject explicit non-SLS process/material tokens first (e.g. "SLA Tough", "FDM ABS").
    let lower_words: Vec<String> = trimmed
        .split(|c: char| !c.is_ascii_alphanumeric())
        .filter(|w| !w.is_empty())
        .map(|w| w.to_ascii_lowercase())
        .collect();
    for kw in NON_SLS_KEYWORDS {
        if norm == *kw || lower_words.iter().any(|w| w == kw) {
            return None;
        }
    }

    // 1. Exact or normalized match against user's editable catalog.
    for entry in catalog {
        if normalize_material_key(&entry.id) == norm
            || normalize_material_key(&entry.short_code) == norm
            || normalize_material_key(&entry.name) == norm
        {
            return Some(entry.id.clone());
        }
    }

    // 2. Exact or normalized match against built-in SLS_MATERIALS.
    for mat in SLS_MATERIALS {
        if normalize_material_key(mat.id) == norm
            || normalize_material_key(mat.short_code) == norm
            || normalize_material_key(mat.name) == norm
        {
            return Some(mat.id.to_owned());
        }
    }

    // 3. Common SLS powder aliases.
    let alias_id = match norm.as_str() {
        "pa12" | "nylon12" | "nylon" | "pa2200" | "eospa2200" | "sls" | "slspa12" => Some("pa2200"),
        "pa3200" | "pa3200gb" | "glassbead" | "pa12gb" | "nylon12gb" | "glassfilledpa12" => {
            Some("pa3200gb")
        }
        "fs3300" | "fs3300pa" | "farsoonpa12" => Some("fs3300"),
        "fs3401" | "fs3401gb" => Some("fs3401gb"),
        "pa2210" | "pa2210fr" | "pa12fr" | "flameretardant" => Some("pa2210fr"),
        "pbt" | "pbt01" => Some("pbt01"),
        _ => None,
    };
    alias_id.map(str::to_owned)
}

/// Classify a list of requested material names into supported SLS material IDs and skipped non-SLS entries.
pub fn classify_materials(requested: &[String], catalog: &[MaterialEntry]) -> MaterialResolution {
    let mut res = MaterialResolution::default();
    let mut seen_sls = HashSet::new();
    for raw in requested {
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            continue;
        }
        if let Some(id) = match_sls_material(trimmed, catalog) {
            if seen_sls.insert(id.clone()) {
                res.sls_materials.push(id);
            }
        } else {
            res.skipped_non_sls.push(SkippedMaterial {
                requested: trimmed.to_owned(),
                reason: "Non-SLS material skipped (only SLS quoting is implemented; SLA/FDM quoting is not yet supported)".to_owned(),
            });
        }
    }
    res
}

/// Fit status of a part against a machine's usable build envelope.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FitResult {
    /// Fits in an axis-aligned 90° orientation of its OBB.
    FitsAxisAligned,
    /// Fits diagonally in XY (e.g. 45° rotated) or vertically in Z.
    FitsDiagonal,
    /// Does not fit even after OBB & diagonal rotation checks.
    Oversized { excess_mm: [f32; 3] },
}

/// Detailed diagnosis of a part that does not fit inside the machine's usable envelope.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OversizedPartInfo {
    pub part_id: u32,
    pub name: String,
    pub obb_dims_mm: [f32; 3],
    pub usable_envelope_mm: [f32; 3],
    pub excess_mm: [f32; 3],
    pub instance_ids: Vec<u32>,
    pub suggestion: String,
}

/// Outcome of automatic or manual machine selection & fit validation.
#[derive(Debug, Clone)]
pub struct MachineSelection {
    pub profile: MachineProfile,
    pub wall_margin_mm: f32,
    pub bed_origin: BedOrigin,
    pub usable_envelope_mm: [f32; 3],
    pub reason: String,
    pub fitting_instance_ids: HashSet<InstanceId>,
    pub oversized_parts: Vec<OversizedPartInfo>,
}

/// Compute a part's sorted minimum-bounding-box (OBB) dimensions `[d_min, d_mid, d_max]` in mm.
pub fn part_obb_dims_mm(mesh: &TriMesh) -> [f32; 3] {
    let rot = min_bbox_orientation(mesh);
    let tf = [
        [rot[0][0], rot[0][1], rot[0][2], 0.0],
        [rot[1][0], rot[1][1], rot[1][2], 0.0],
        [rot[2][0], rot[2][1], rot[2][2], 0.0],
    ];
    let wb = mesh.world_bounds(&tf);
    let mut dims = [
        (wb[1][0] - wb[0][0]).max(0.0),
        (wb[1][1] - wb[0][1]).max(0.0),
        (wb[1][2] - wb[0][2]).max(0.0),
    ];
    dims.sort_by(|a, b| a.total_cmp(b));
    dims
}

/// Check whether a part with sorted OBB dims `[d0, d1, d2]` fits inside `usable_xyz`
/// (either axis-aligned in any 90° permutation, or rotated 45° diagonally in XY).
pub fn fits_usable_envelope(obb_sorted: [f32; 3], usable_xyz: [f32; 3]) -> FitResult {
    let eps = 0.25_f32;
    let mut env_sorted = usable_xyz;
    env_sorted.sort_by(|a, b| a.total_cmp(b));

    if obb_sorted[0] <= env_sorted[0] + eps
        && obb_sorted[1] <= env_sorted[1] + eps
        && obb_sorted[2] <= env_sorted[2] + eps
    {
        return FitResult::FitsAxisAligned;
    }

    // Check 45°-rotated diagonal fit in XY for each choice of vertical Z axis.
    let ux = usable_xyz[0];
    let uy = usable_xyz[1];
    let uz = usable_xyz[2];
    let inv_sqrt2 = std::f32::consts::FRAC_1_SQRT_2;

    let perms = [
        (obb_sorted[0], obb_sorted[1], obb_sorted[2]), // z = d0, xy = (d1, d2)
        (obb_sorted[1], obb_sorted[0], obb_sorted[2]), // z = d1, xy = (d0, d2)
        (obb_sorted[2], obb_sorted[0], obb_sorted[1]), // z = d2, xy = (d0, d1)
    ];
    for (dz, a, b) in perms {
        if dz <= uz + eps {
            // Projected width of an a×b rectangle rotated by 45° is (a + b) / sqrt(2) along both X and Y.
            let proj = (a + b) * inv_sqrt2;
            if proj <= ux + eps && proj <= uy + eps {
                return FitResult::FitsDiagonal;
            }
        }
    }

    FitResult::Oversized {
        excess_mm: [
            (obb_sorted[0] - env_sorted[0]).max(0.0),
            (obb_sorted[1] - env_sorted[1]).max(0.0),
            (obb_sorted[2] - env_sorted[2]).max(0.0),
        ],
    }
}

fn usable_envelope(size_mm: [f32; 3], wall_margin_mm: f32, min_z_mm: f32) -> [f32; 3] {
    [
        (size_mm[0] - 2.0 * wall_margin_mm).max(1.0),
        (size_mm[1] - 2.0 * wall_margin_mm).max(1.0),
        (size_mm[2] - min_z_mm).max(1.0),
    ]
}

fn is_farsoon_only_material(material_id: &str) -> bool {
    matches!(material_id, "fs3300" | "fs3401gb")
}

/// Select the SLS machine (Formiga vs. Farsoon vs. explicit) and partition instances into
/// fitting vs. oversized parts.
pub fn select_machine_for_job(
    job: &BuildJob,
    material_id: &str,
    requested: &WorkflowMachineSpec,
) -> MachineSelection {
    let formiga_size = FORMIGA_EFFECTIVE_SIZE_MM;
    let formiga_margin = FORMIGA_WALL_MARGIN_MM;
    let formiga_usable = usable_envelope(formiga_size, formiga_margin, job.min_z_mm);

    let farsoon_size = MachineProfile::FarsoonHT403P.size_mm();
    let farsoon_margin = FARSOON_WALL_MARGIN_MM;
    let farsoon_usable = usable_envelope(farsoon_size, farsoon_margin, job.min_z_mm);

    // Compute OBB dims once per unique part prototype.
    let part_obbs: Vec<(PartId, String, [f32; 3])> = job
        .parts
        .iter()
        .map(|p| (p.id, p.name.clone(), part_obb_dims_mm(&p.mesh)))
        .collect();

    let (profile, wall_margin_mm, bed_origin, reason) = match requested {
        WorkflowMachineSpec::FormigaP110 => (
            MachineProfile::custom("EOS Formiga P110", formiga_size),
            formiga_margin,
            BedOrigin::FrontLeft,
            "Explicitly requested EOS Formiga P110".to_owned(),
        ),
        WorkflowMachineSpec::FormigaP100 => (
            MachineProfile::custom("EOS Formiga P100", formiga_size),
            formiga_margin,
            BedOrigin::FrontLeft,
            "Explicitly requested EOS Formiga P100".to_owned(),
        ),
        WorkflowMachineSpec::FarsoonHT403P => (
            MachineProfile::FarsoonHT403P,
            farsoon_margin,
            BedOrigin::Center,
            "Explicitly requested Farsoon HT403P".to_owned(),
        ),
        WorkflowMachineSpec::Custom { name, size_mm } => (
            MachineProfile::custom(name, *size_mm),
            job.wall_margin_mm,
            job.bed_origin,
            format!("Explicitly requested custom machine `{name}`"),
        ),
        WorkflowMachineSpec::Auto => {
            if is_farsoon_only_material(material_id) {
                (
                    MachineProfile::FarsoonHT403P,
                    farsoon_margin,
                    BedOrigin::Center,
                    format!(
                        "Auto-selected Farsoon HT403P because material `{material_id}` is a Farsoon powder"
                    ),
                )
            } else {
                let exceeds_formiga: Vec<(&str, [f32; 3])> = part_obbs
                    .iter()
                    .filter(|(_, _, obb)| {
                        matches!(
                            fits_usable_envelope(*obb, formiga_usable),
                            FitResult::Oversized { .. }
                        )
                    })
                    .map(|(_, name, obb)| (name.as_str(), *obb))
                    .collect();

                if exceeds_formiga.is_empty() {
                    if material_id == "pa3200gb" {
                        (
                            MachineProfile::custom("EOS Formiga P100", formiga_size),
                            formiga_margin,
                            BedOrigin::FrontLeft,
                            format!(
                                "Auto-selected EOS Formiga P100 (all parts fit Formiga usable envelope {:.0}×{:.0}×{:.0} mm and material is PA3200GB)",
                                formiga_usable[0], formiga_usable[1], formiga_usable[2]
                            ),
                        )
                    } else {
                        (
                            MachineProfile::custom("EOS Formiga P110", formiga_size),
                            formiga_margin,
                            BedOrigin::FrontLeft,
                            format!(
                                "Auto-selected EOS Formiga P110 (all parts fit Formiga usable envelope {:.0}×{:.0}×{:.0} mm)",
                                formiga_usable[0], formiga_usable[1], formiga_usable[2]
                            ),
                        )
                    }
                } else {
                    let trigger_desc = exceeds_formiga
                        .iter()
                        .take(3)
                        .map(|(n, d)| format!("`{n}` ({:.1}×{:.1}×{:.1} mm)", d[0], d[1], d[2]))
                        .collect::<Vec<_>>()
                        .join(", ");
                    (
                        MachineProfile::FarsoonHT403P,
                        farsoon_margin,
                        BedOrigin::Center,
                        format!(
                            "Auto-upgraded to Farsoon HT403P (usable {:.0}×{:.0}×{:.0} mm) because {trigger_desc} exceeds Formiga P110 usable envelope ({:.0}×{:.0}×{:.0} mm)",
                            farsoon_usable[0],
                            farsoon_usable[1],
                            farsoon_usable[2],
                            formiga_usable[0],
                            formiga_usable[1],
                            formiga_usable[2],
                        ),
                    )
                }
            }
        }
    };

    let selected_usable = usable_envelope(profile.size_mm(), wall_margin_mm, job.min_z_mm);
    let mut oversized_part_ids = HashSet::new();
    let mut oversized_parts = Vec::new();

    for (pid, name, obb) in &part_obbs {
        if let FitResult::Oversized { excess_mm } = fits_usable_envelope(*obb, selected_usable) {
            oversized_part_ids.insert(*pid);
            let inst_ids: Vec<u32> = job
                .instances
                .iter()
                .filter(|i| i.part_id == *pid)
                .map(|i| i.id.0)
                .collect();
            let max_dim = obb[2];
            let suggestion = if max_dim > 2000.0 {
                "Part is very large (>2000 mm) — check CAD export units (e.g. mm vs. meters/inches) or split into sections using NestCraft's Split Part tool.".to_owned()
            } else {
                let splits = (obb[2] / selected_usable[2].max(1.0)).ceil().max(2.0) as u32;
                format!(
                    "Part exceeds {} usable envelope ({:.0}×{:.0}×{:.0} mm) by up to {:.1} mm — consider splitting into ~{splits} sections using NestCraft's Split Part tool (or check CAD units).",
                    profile.name(),
                    selected_usable[0],
                    selected_usable[1],
                    selected_usable[2],
                    excess_mm[0].max(excess_mm[1]).max(excess_mm[2]),
                )
            };
            oversized_parts.push(OversizedPartInfo {
                part_id: pid.0,
                name: name.clone(),
                obb_dims_mm: *obb,
                usable_envelope_mm: selected_usable,
                excess_mm,
                instance_ids: inst_ids,
                suggestion,
            });
        }
    }

    let fitting_instance_ids: HashSet<InstanceId> = job
        .instances
        .iter()
        .filter(|i| !oversized_part_ids.contains(&i.part_id))
        .map(|i| i.id)
        .collect();

    MachineSelection {
        profile,
        wall_margin_mm,
        bed_origin,
        usable_envelope_mm: selected_usable,
        reason,
        fitting_instance_ids,
        oversized_parts,
    }
}

/// DFM warning for a part with thin walls below `IMPORT_THIN_WALL_THRESHOLD_MM` (0.6 mm).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ThinWallPartInfo {
    pub part_id: u32,
    pub name: String,
    pub min_wall_mm: f32,
    pub threshold_mm: f32,
    pub note: String,
}

/// DFM warning for a heavy solid bulky block that would benefit from hollowing or balanced infill.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SolidBlockPartInfo {
    pub part_id: u32,
    pub name: String,
    pub volume_cm3: f64,
    pub obb_fill_pct: f64,
    pub equivalent_thickness_mm: f64,
    pub suggestion: String,
}

/// DFM note for a part containing suspected embossed/debossed text or logo relief islands.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SuspectedTextPartInfo {
    pub part_id: u32,
    pub name: String,
    pub relief_kind: String,
    pub island_count: usize,
    pub step_depth_mm: f32,
    pub face_direction: String,
    pub note: String,
}

/// Combined DFM analysis report across all part prototypes in a build job.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct WorkflowDfmReport {
    pub thin_wall_parts: Vec<ThinWallPartInfo>,
    pub solid_block_parts: Vec<SolidBlockPartInfo>,
    pub suspected_text_parts: Vec<SuspectedTextPartInfo>,
}

impl WorkflowDfmReport {
    pub fn is_empty(&self) -> bool {
        self.thin_wall_parts.is_empty()
            && self.solid_block_parts.is_empty()
            && self.suspected_text_parts.is_empty()
    }
}

/// Detect suspected embossed/debossed text or logo relief clusters on planar host faces.
///
/// Looks for a large host planar face (`>= 40 mm²`) with at least 3 disconnected glyph-sized
/// parallel islands (`0.4..=35.0 mm` extent, `>= 3` triangles each) sharing the same shallow
/// step height (`0.12..=2.0 mm`, within `0.08 mm` tolerance) inside the host face's 2D bounds.
pub fn detect_suspected_text_or_logo(
    mesh: &TriMesh,
    part_id: u32,
    name: &str,
) -> Option<SuspectedTextPartInfo> {
    if mesh.indices.len() < 12 || mesh.positions.is_empty() {
        return None;
    }

    // Quantize unit normals to buckets (0.05 step -> ~3° cone) so parallel triangles group cleanly.
    #[derive(Clone, Copy)]
    struct TriInfo {
        idx: usize,
        normal: [f32; 3],
        d: f32,
        area: f32,
        centroid: [f32; 3],
    }

    let mut buckets: HashMap<(i32, i32, i32), Vec<TriInfo>> = HashMap::new();
    for (ti, tri) in mesh.indices.iter().enumerate() {
        let (Some(&p0), Some(&p1), Some(&p2)) = (
            mesh.positions.get(tri[0] as usize),
            mesh.positions.get(tri[1] as usize),
            mesh.positions.get(tri[2] as usize),
        ) else {
            continue;
        };
        let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
        let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
        let cx = e1[1] * e2[2] - e1[2] * e2[1];
        let cy = e1[2] * e2[0] - e1[0] * e2[2];
        let cz = e1[0] * e2[1] - e1[1] * e2[0];
        let len = (cx * cx + cy * cy + cz * cz).sqrt();
        if len < 1e-6 {
            continue;
        }
        let n = [cx / len, cy / len, cz / len];
        let area = 0.5 * len;
        let d = n[0] * p0[0] + n[1] * p0[1] + n[2] * p0[2];
        let centroid = [
            (p0[0] + p1[0] + p2[0]) / 3.0,
            (p0[1] + p1[1] + p2[1]) / 3.0,
            (p0[2] + p1[2] + p2[2]) / 3.0,
        ];
        let key = (
            (n[0] * 20.0).round() as i32,
            (n[1] * 20.0).round() as i32,
            (n[2] * 20.0).round() as i32,
        );
        buckets.entry(key).or_default().push(TriInfo {
            idx: ti,
            normal: n,
            d,
            area,
            centroid,
        });
    }

    let mut best: Option<(usize, f32, [f32; 3], bool)> = None;

    for tris in buckets.values() {
        if tris.len() < 12 {
            continue;
        }
        // Group triangles by plane offset `d` (0.05 mm bins).
        let mut by_plane: HashMap<i32, Vec<&TriInfo>> = HashMap::new();
        for t in tris {
            let d_bin = (t.d * 20.0).round() as i32;
            by_plane.entry(d_bin).or_default().push(t);
        }
        if by_plane.len() < 2 {
            continue;
        }

        // Compute average normal and an orthonormal UV basis for this bucket.
        let mut avg_n = [0.0_f32; 3];
        for t in tris {
            avg_n[0] += t.normal[0] * t.area;
            avg_n[1] += t.normal[1] * t.area;
            avg_n[2] += t.normal[2] * t.area;
        }
        let n_len = (avg_n[0] * avg_n[0] + avg_n[1] * avg_n[1] + avg_n[2] * avg_n[2]).sqrt();
        if n_len < 1e-6 {
            continue;
        }
        let n = [avg_n[0] / n_len, avg_n[1] / n_len, avg_n[2] / n_len];
        let helper = if n[2].abs() < 0.9 {
            [0.0_f32, 0.0, 1.0]
        } else {
            [1.0_f32, 0.0, 0.0]
        };
        let ux = helper[1] * n[2] - helper[2] * n[1];
        let uy = helper[2] * n[0] - helper[0] * n[2];
        let uz = helper[0] * n[1] - helper[1] * n[0];
        let u_len = (ux * ux + uy * uy + uz * uz).sqrt().max(1e-6);
        let u = [ux / u_len, uy / u_len, uz / u_len];
        let v = [
            n[1] * u[2] - n[2] * u[1],
            n[2] * u[0] - n[0] * u[2],
            n[0] * u[1] - n[1] * u[0],
        ];
        let project_uv = |p: [f32; 3]| -> [f32; 2] {
            [
                p[0] * u[0] + p[1] * u[1] + p[2] * u[2],
                p[0] * v[0] + p[1] * v[1] + p[2] * v[2],
            ]
        };

        // Summarize each plane bin (total area, mean d, UV bounds).
        struct PlaneSummary<'a> {
            mean_d: f32,
            area: f32,
            uv_min: [f32; 2],
            uv_max: [f32; 2],
            tris: &'a Vec<&'a TriInfo>,
        }
        let mut planes: Vec<PlaneSummary<'_>> = Vec::with_capacity(by_plane.len());
        for group in by_plane.values() {
            let mut area = 0.0_f32;
            let mut d_sum = 0.0_f32;
            let mut uv_min = [f32::INFINITY; 2];
            let mut uv_max = [f32::NEG_INFINITY; 2];
            for t in group {
                area += t.area;
                d_sum += t.d * t.area;
                let tri = mesh.indices[t.idx];
                for &vi in &tri {
                    if let Some(&p) = mesh.positions.get(vi as usize) {
                        let uv = project_uv(p);
                        uv_min[0] = uv_min[0].min(uv[0]);
                        uv_min[1] = uv_min[1].min(uv[1]);
                        uv_max[0] = uv_max[0].max(uv[0]);
                        uv_max[1] = uv_max[1].max(uv[1]);
                    }
                }
            }
            if area > 1e-4 {
                planes.push(PlaneSummary {
                    mean_d: d_sum / area,
                    area,
                    uv_min,
                    uv_max,
                    tris: group,
                });
            }
        }

        // Check every large host plane (>= 40 mm²).
        for host in &planes {
            if host.area < 40.0 || host.tris.len() < 2 {
                continue;
            }
            // Look for relief planes at a shallow step (0.12..=2.0 mm) from host.
            for relief in &planes {
                let delta = relief.mean_d - host.mean_d;
                let depth = delta.abs();
                if !(0.12..=2.0).contains(&depth) || relief.tris.len() < 9 {
                    continue;
                }

                // Partition relief triangles lying inside host UV bounds into connected islands
                // using quantized vertex positions (so welded or unwelded STL triangles connect).
                let margin = 0.5_f32;
                let in_host: Vec<&TriInfo> = relief
                    .tris
                    .iter()
                    .copied()
                    .filter(|t| {
                        let uv = project_uv(t.centroid);
                        uv[0] >= host.uv_min[0] - margin
                            && uv[0] <= host.uv_max[0] + margin
                            && uv[1] >= host.uv_min[1] - margin
                            && uv[1] <= host.uv_max[1] + margin
                    })
                    .collect();
                if in_host.len() < 9 {
                    continue;
                }

                let mut vert_to_tris: HashMap<(i32, i32, i32), Vec<usize>> = HashMap::new();
                for (local_i, t) in in_host.iter().enumerate() {
                    let tri = mesh.indices[t.idx];
                    for &vi in &tri {
                        if let Some(&p) = mesh.positions.get(vi as usize) {
                            let vk = (
                                (p[0] * 100.0).round() as i32,
                                (p[1] * 100.0).round() as i32,
                                (p[2] * 100.0).round() as i32,
                            );
                            vert_to_tris.entry(vk).or_default().push(local_i);
                        }
                    }
                }

                let mut visited = vec![false; in_host.len()];
                let mut glyph_islands = 0usize;
                for start in 0..in_host.len() {
                    if visited[start] {
                        continue;
                    }
                    let mut queue = VecDeque::new();
                    visited[start] = true;
                    queue.push_back(start);
                    let mut tri_count = 0usize;
                    let mut isl_area = 0.0_f32;
                    let mut isl_min = [f32::INFINITY; 2];
                    let mut isl_max = [f32::NEG_INFINITY; 2];

                    while let Some(cur) = queue.pop_front() {
                        let t = in_host[cur];
                        tri_count += 1;
                        isl_area += t.area;
                        let tri = mesh.indices[t.idx];
                        for &vi in &tri {
                            if let Some(&p) = mesh.positions.get(vi as usize) {
                                let uv = project_uv(p);
                                isl_min[0] = isl_min[0].min(uv[0]);
                                isl_min[1] = isl_min[1].min(uv[1]);
                                isl_max[0] = isl_max[0].max(uv[0]);
                                isl_max[1] = isl_max[1].max(uv[1]);
                                let vk = (
                                    (p[0] * 100.0).round() as i32,
                                    (p[1] * 100.0).round() as i32,
                                    (p[2] * 100.0).round() as i32,
                                );
                                if let Some(neighbors) = vert_to_tris.get(&vk) {
                                    for &nb in neighbors {
                                        if !visited[nb] {
                                            visited[nb] = true;
                                            queue.push_back(nb);
                                        }
                                    }
                                }
                            }
                        }
                    }

                    let du = (isl_max[0] - isl_min[0]).max(0.0);
                    let dv = (isl_max[1] - isl_min[1]).max(0.0);
                    let max_side = du.max(dv);
                    if tri_count >= 3
                        && (0.4..=35.0).contains(&max_side)
                        && isl_area <= 250.0
                    {
                        glyph_islands += 1;
                    }
                }

                if glyph_islands >= 3 {
                    let embossed = delta > 0.0;
                    let better = best.is_none_or(|(cnt, _, _, _)| glyph_islands > cnt);
                    if better {
                        best = Some((glyph_islands, depth, n, embossed));
                    }
                }
            }
        }
    }

    let (island_count, step_depth_mm, normal, embossed) = best?;
    let relief_kind = if embossed {
        "embossed".to_owned()
    } else {
        "debossed".to_owned()
    };
    let face_direction = dominant_axis_label(normal);
    let depth_note = if step_depth_mm < 0.40 {
        format!(
            "shallow depth ({step_depth_mm:.2} mm < 0.40 mm) may blur or fill with powder in SLS; "
        )
    } else {
        String::new()
    };
    let note = format!(
        "Suspected {relief_kind} text or logo ({island_count} glyph-sized islands at {step_depth_mm:.2} mm step on {face_direction} face) — {depth_note}orient this face upward (+Z) or downward (-Z) for crisp SLS definition."
    );
    Some(SuspectedTextPartInfo {
        part_id,
        name: name.to_owned(),
        relief_kind,
        island_count,
        step_depth_mm,
        face_direction,
        note,
    })
}

fn dominant_axis_label(n: [f32; 3]) -> String {
    let ax = n[0].abs();
    let ay = n[1].abs();
    let az = n[2].abs();
    if az >= ax && az >= ay {
        if n[2] >= 0.0 { "+Z" } else { "-Z" }.to_owned()
    } else if ay >= ax {
        if n[1] >= 0.0 { "+Y" } else { "-Y" }.to_owned()
    } else if n[0] >= 0.0 {
        "+X".to_owned()
    } else {
        "-X".to_owned()
    }
}

/// Run DFM geometry checks (thin walls, solid bulky blocks, suspected text/logo) across all parts.
pub fn analyze_job_dfm(job: &BuildJob) -> WorkflowDfmReport {
    let mut report = WorkflowDfmReport::default();

    for proto in &job.parts {
        // 1. Thin walls (< 0.60 mm).
        if let Some(min_mm) =
            detect_thin_walls_below(&proto.mesh, &IDENTITY_TRANSFORM, IMPORT_THIN_WALL_THRESHOLD_MM)
        {
            report.thin_wall_parts.push(ThinWallPartInfo {
                part_id: proto.id.0,
                name: proto.name.clone(),
                min_wall_mm: min_mm,
                threshold_mm: IMPORT_THIN_WALL_THRESHOLD_MM,
                note: format!(
                    "Thin wall detected ({min_mm:.2} mm < {:.2} mm SLS minimum) — risk of warping, incomplete sintering, or breakage during depowdering.",
                    IMPORT_THIN_WALL_THRESHOLD_MM
                ),
            });
        }

        // 2. Solid bulky block check -> suggest hollowing / Shell & Lattice / balanced infill.
        let obb = part_obb_dims_mm(&proto.mesh);
        let obb_vol_cm3 = (f64::from(obb[0]) * f64::from(obb[1]) * f64::from(obb[2])) / 1000.0;
        let vol_cm3 = proto.mesh.volume_mm3 / 1000.0;
        let fill_ratio = if obb_vol_cm3 > 1e-6 {
            (vol_cm3 / obb_vol_cm3).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let eq_thickness_mm = if proto.mesh.surface_area_mm2 > 1e-6 {
            2.0 * proto.mesh.volume_mm3 / proto.mesh.surface_area_mm2
        } else {
            0.0
        };
        if obb[0] >= SOLID_BLOCK_MIN_DIM_MM
            && vol_cm3 >= SOLID_BLOCK_MIN_VOL_CM3
            && (fill_ratio >= SOLID_BLOCK_MIN_FILL_RATIO
                || eq_thickness_mm >= SOLID_BLOCK_MIN_EQ_THICKNESS_MM)
        {
            let fill_pct = fill_ratio * 100.0;
            report.solid_block_parts.push(SolidBlockPartInfo {
                part_id: proto.id.0,
                name: proto.name.clone(),
                volume_cm3: vol_cm3,
                obb_fill_pct: fill_pct,
                equivalent_thickness_mm: eq_thickness_mm,
                suggestion: format!(
                    "Solid bulky block ({vol_cm3:.1} cm³, {fill_pct:.0}% OBB fill, ~{eq_thickness_mm:.1} mm equivalent thickness) — high thermal mass and powder usage; consider hollowing with Shell & Lattice (with drain holes) or using a balanced shell/infill (contour + infill)."
                ),
            });
        }

        // 3. Suspected embossed/debossed text or logo.
        if let Some(text_info) =
            detect_suspected_text_or_logo(&proto.mesh, proto.id.0, &proto.name)
        {
            report.suspected_text_parts.push(text_info);
        }
    }

    report
}

/// Discovered CAD/project inputs inside a quote directory.
#[derive(Debug, Clone, Default)]
pub struct DiscoveredInputs {
    pub mesh_paths: Vec<PathBuf>,
    pub fallback_nestc: Option<PathBuf>,
}

/// Scan `quote_dir` (top-level files, sorted deterministically) for `.stl`/`.3mf`/`.step`/`.stp`
/// files, falling back to an existing `.nestc` if no raw mesh/CAD files are present.
pub fn discover_quote_dir_inputs(quote_dir: &Path) -> Result<DiscoveredInputs, String> {
    let entries = std::fs::read_dir(quote_dir)
        .map_err(|e| format!("failed to read quote_dir `{}`: {e}", quote_dir.display()))?;
    let mut mesh_paths = Vec::new();
    let mut nestc_paths = Vec::new();
    for entry in entries.flatten() {
        let Ok(ft) = entry.file_type() else {
            continue;
        };
        if !ft.is_file() {
            continue;
        }
        let path = entry.path();
        let file_name = entry.file_name().to_string_lossy().into_owned();
        if file_name.starts_with('.') || file_name.starts_with('~') {
            continue;
        }
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .map(str::to_ascii_lowercase)
            .unwrap_or_default();
        match ext.as_str() {
            "stl" | "3mf" | "step" | "stp" => mesh_paths.push(path),
            "nestc" => nestc_paths.push(path),
            _ => {}
        }
    }
    mesh_paths.sort();
    nestc_paths.sort();
    Ok(DiscoveredInputs {
        fallback_nestc: if mesh_paths.is_empty() {
            nestc_paths.into_iter().next()
        } else {
            None
        },
        mesh_paths,
    })
}

/// Derive a filename-safe quote stem from the quote directory's basename.
pub fn derive_quote_name(quote_dir: &Path) -> String {
    let raw = quote_dir
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("sls_quote");
    let cleaned: String = raw
        .trim()
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' || c == ' ' {
                c
            } else {
                '_'
            }
        })
        .collect();
    let trimmed = cleaned.trim().trim_matches('_').to_owned();
    if trimmed.is_empty() {
        "sls_quote".to_owned()
    } else {
        trimmed
    }
}

/// Parse a quote scope string (`on_bed_only` | `full_order_shared` | `full_order_dedicated`).
pub fn parse_quote_scope(raw: Option<&str>) -> Result<QuoteScope, String> {
    match raw {
        None | Some("on_bed_only") => Ok(QuoteScope::OnBedOnly),
        Some("full_order_shared") => Ok(QuoteScope::FullOrderShared),
        Some("full_order_dedicated") => Ok(QuoteScope::FullOrderDedicated),
        Some(other) => Err(format!("unknown quote scope `{other}`")),
    }
}

/// Parse a 3D nesting preset string (`fast` | `balanced` | `refined`).
pub fn parse_nest3d_preset(raw: &str) -> Result<Nest3dPreset, String> {
    match raw {
        "fast" => Ok(Nest3dPreset::Fast),
        "balanced" => Ok(Nest3dPreset::Balanced),
        "refined" => Ok(Nest3dPreset::Refined),
        other => Err(format!("unknown nest_preset `{other}`")),
    }
}

/// Build the structured JSON summary for a [`BuildReport`].
pub fn quote_summary_json(report: &BuildReport, output_path: Option<String>) -> Value {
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

/// Summary of an imported part for the plain-text explanation file.
#[derive(Debug, Clone)]
pub struct ImportedPartAudit {
    pub name: String,
    pub source: String,
    pub qty: usize,
    pub dims_mm: [f32; 3],
    pub volume_cm3: f64,
    pub is_watertight: bool,
    pub repaired: bool,
}

/// Summary of the nesting step for the plain-text explanation file.
#[derive(Debug, Clone)]
pub struct NestingAudit {
    pub algorithm: String,
    pub placed_count: usize,
    pub overflow_count: usize,
    pub max_z_mm: f32,
    pub density_pct: f64,
    pub elapsed_ms: u64,
    pub collision_pairs: usize,
}

/// Complete audit record used to format `<quote_name>.txt`.
#[derive(Debug, Clone)]
pub struct WorkflowAuditLog {
    pub quote_name: String,
    pub quote_dir: PathBuf,
    pub mode_label: String,
    pub machine_name: String,
    pub machine_size_mm: [f32; 3],
    pub usable_envelope_mm: [f32; 3],
    pub machine_reason: String,
    pub material_label: String,
    pub scope_label: String,
    pub skipped_materials: Vec<SkippedMaterial>,
    pub imported_parts: Vec<ImportedPartAudit>,
    pub oversized_parts: Vec<OversizedPartInfo>,
    pub dfm: WorkflowDfmReport,
    pub nesting: Option<NestingAudit>,
    pub report_summary: Option<BuildReport>,
    pub report_path: Option<PathBuf>,
    pub nestc_path: Option<PathBuf>,
    pub summary_txt_path: Option<PathBuf>,
    pub opened_in_browser: bool,
    pub warnings: Vec<String>,
}

/// Format a clear, human-readable plain-text explanation of everything performed.
pub fn format_explanation(log: &WorkflowAuditLog) -> String {
    use std::fmt::Write as _;
    let mut out = String::new();

    let _ = writeln!(out, "NestCraft Quote Report Summary — {}", log.quote_name);
    let _ = writeln!(out, "================================================================");
    let _ = writeln!(out, "Mode:            {}", log.mode_label);
    let _ = writeln!(out, "Quote Directory: {}", log.quote_dir.display());
    if let Some(rep) = &log.report_summary {
        let _ = writeln!(out, "Generated At:    {}", rep.created_at);
    }
    let _ = writeln!(out);

    let _ = writeln!(out, "1. Machine & Material Configuration");
    let _ = writeln!(out, "----------------------------------------------------------------");
    let _ = writeln!(
        out,
        "Machine:         {} ({:.0} × {:.0} × {:.0} mm; usable {:.0} × {:.0} × {:.0} mm)",
        log.machine_name,
        log.machine_size_mm[0],
        log.machine_size_mm[1],
        log.machine_size_mm[2],
        log.usable_envelope_mm[0],
        log.usable_envelope_mm[1],
        log.usable_envelope_mm[2],
    );
    let _ = writeln!(out, "Selection Note:  {}", log.machine_reason);
    let _ = writeln!(out, "SLS Material:    {}", log.material_label);
    let _ = writeln!(out, "Quote Scope:     {}", log.scope_label);
    if !log.skipped_materials.is_empty() {
        let _ = writeln!(out, "Skipped Non-SLS Materials:");
        for sk in &log.skipped_materials {
            let _ = writeln!(out, "  - {}: {}", sk.requested, sk.reason);
        }
    }
    let _ = writeln!(out);

    let _ = writeln!(out, "2. Parts Processed ({} prototype(s))", log.imported_parts.len());
    let _ = writeln!(out, "----------------------------------------------------------------");
    if log.imported_parts.is_empty() {
        let _ = writeln!(out, "  (No parts imported)");
    } else {
        for p in &log.imported_parts {
            let mesh_status = if p.repaired {
                "repaired -> watertight"
            } else if p.is_watertight {
                "watertight"
            } else {
                "NON-MANIFOLD"
            };
            let _ = writeln!(
                out,
                "  - {} (qty {}) — {:.1} × {:.1} × {:.1} mm, {:.2} cm³ [{}] (source: {})",
                p.name,
                p.qty,
                p.dims_mm[0],
                p.dims_mm[1],
                p.dims_mm[2],
                p.volume_cm3,
                mesh_status,
                p.source,
            );
        }
    }
    let _ = writeln!(out);

    if !log.oversized_parts.is_empty() || !log.dfm.is_empty() {
        let _ = writeln!(out, "3. Oversized Parts & DFM Notes");
        let _ = writeln!(out, "----------------------------------------------------------------");
        if !log.oversized_parts.is_empty() {
            let _ = writeln!(out, "OVERSIZED PARTS (excluded from nesting, kept off-bed for inspection/Split Part):");
            for ov in &log.oversized_parts {
                let _ = writeln!(
                    out,
                    "  * {} — OBB {:.1} × {:.1} × {:.1} mm vs usable {:.0} × {:.0} × {:.0} mm (excess: +{:.1}/+{:.1}/+{:.1} mm)",
                    ov.name,
                    ov.obb_dims_mm[0],
                    ov.obb_dims_mm[1],
                    ov.obb_dims_mm[2],
                    ov.usable_envelope_mm[0],
                    ov.usable_envelope_mm[1],
                    ov.usable_envelope_mm[2],
                    ov.excess_mm[0],
                    ov.excess_mm[1],
                    ov.excess_mm[2],
                );
                let _ = writeln!(out, "    Recommendation: {}", ov.suggestion);
            }
        }
        if !log.dfm.thin_wall_parts.is_empty() {
            let _ = writeln!(out, "Thin Walls:");
            for tw in &log.dfm.thin_wall_parts {
                let _ = writeln!(out, "  * {} — {}", tw.name, tw.note);
            }
        }
        if !log.dfm.solid_block_parts.is_empty() {
            let _ = writeln!(out, "Solid Bulky Blocks (Infill / Hollowing Suggestion):");
            for sb in &log.dfm.solid_block_parts {
                let _ = writeln!(out, "  * {} — {}", sb.name, sb.suggestion);
            }
        }
        if !log.dfm.suspected_text_parts.is_empty() {
            let _ = writeln!(out, "Suspected Embossed/Debossed Text or Logos:");
            for tx in &log.dfm.suspected_text_parts {
                let _ = writeln!(out, "  * {} — {}", tx.name, tx.note);
            }
        }
        let _ = writeln!(out);
    }

    let _ = writeln!(out, "4. Nesting & Collision Verification");
    let _ = writeln!(out, "----------------------------------------------------------------");
    if let Some(n) = &log.nesting {
        let _ = writeln!(out, "Algorithm:       {}", n.algorithm);
        let _ = writeln!(
            out,
            "Placement:       {} placed on bed, {} overflow",
            n.placed_count, n.overflow_count
        );
        let _ = writeln!(
            out,
            "Build Metrics:   max Z {:.1} mm, packing density {:.2}%, elapsed {:.2} s",
            n.max_z_mm,
            n.density_pct,
            n.elapsed_ms as f64 / 1000.0
        );
        let _ = writeln!(
            out,
            "Collision Gate:  {}",
            if n.collision_pairs == 0 {
                "PASS (0 exact-BVH hard collisions)".to_owned()
            } else {
                format!("WARNING ({} exact-BVH colliding pair(s))", n.collision_pairs)
            }
        );
    } else {
        let _ = writeln!(out, "Nesting:         Skipped");
    }
    let _ = writeln!(out);

    let _ = writeln!(out, "5. Quote Summary");
    let _ = writeln!(out, "----------------------------------------------------------------");
    if let Some(rep) = &log.report_summary {
        let cur = &rep.config.currency_code;
        let _ = writeln!(
            out,
            "Order Parts:     {} pcs (est. {:.2} bed(s))",
            rep.order_part_count, rep.estimated_beds
        );
        let _ = writeln!(
            out,
            "Build Height:    {:.1} mm | Density: {:.2}% | Est. Build Time: {:.1} h",
            rep.build_max_z_mm, rep.platform_density_pct, rep.est_build_hours
        );
        let _ = writeln!(
            out,
            "Build Cost/Price: {} / {} {cur}",
            format_money_1dp(rep.total_build_cost),
            format_money_1dp(rep.margin_build_price)
        );
        let _ = writeln!(
            out,
            "Parts Cost/Price: {} / {} {cur}",
            format_money_1dp(rep.total_parts_cost),
            format_money_1dp(rep.margin_parts_price)
        );
        let _ = writeln!(
            out,
            "Parts Table Total: {} {cur}",
            format_money_1dp(rep.parts_table_total())
        );
    } else {
        let _ = writeln!(out, "Quote:           Not generated (no fitting SLS parts)");
    }
    let _ = writeln!(out);

    let _ = writeln!(out, "6. Saved Files & Actions");
    let _ = writeln!(out, "----------------------------------------------------------------");
    if let Some(p) = &log.report_path {
        let _ = writeln!(out, "Report File:     {}", p.display());
    }
    if let Some(p) = &log.nestc_path {
        let _ = writeln!(out, "NestCraft Bed:   {}", p.display());
    }
    if let Some(p) = &log.summary_txt_path {
        let _ = writeln!(out, "Summary Text:    {}", p.display());
    }
    let _ = writeln!(
        out,
        "Browser Opened:  {}",
        if log.opened_in_browser { "Yes" } else { "No" }
    );

    if !log.warnings.is_empty() {
        let _ = writeln!(out);
        let _ = writeln!(out, "7. Warnings");
        let _ = writeln!(out, "----------------------------------------------------------------");
        for w in &log.warnings {
            let _ = writeln!(out, "  ! {w}");
        }
    }

    out
}

// =============================================================================
// Windowed GUI State Machine (`WorkflowRunner`)
// =============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RunnerStage {
    Init,
    WaitingForImport,
    StartNesting,
    WaitingForNesting,
    GenerateOutputs,
    Done,
}

/// Interactive GUI workflow runner driven on every egui frame by `NestCraftApp::tick_workflow`.
pub(crate) struct WorkflowRunner {
    spec: WorkflowSpec,
    stage: RunnerStage,
    selection: Option<MachineSelection>,
    dfm: WorkflowDfmReport,
    imported_audit: Vec<ImportedPartAudit>,
    nesting_audit: Option<NestingAudit>,
    warnings: Vec<String>,
}

impl WorkflowRunner {
    pub(crate) fn new(spec: WorkflowSpec) -> Self {
        Self {
            spec,
            stage: RunnerStage::Init,
            selection: None,
            dfm: WorkflowDfmReport::default(),
            imported_audit: Vec::new(),
            nesting_audit: None,
            warnings: Vec::new(),
        }
    }

    pub(crate) fn tick(&mut self, app: &mut NestCraftApp, ctx: &egui::Context) {
        if self.stage == RunnerStage::Done {
            return;
        }
        // Keep advancing frames smoothly even when the mouse is idle.
        ctx.request_repaint_after(std::time::Duration::from_millis(40));

        match self.stage {
            RunnerStage::Init => self.step_init(app, ctx),
            RunnerStage::WaitingForImport => self.step_wait_import(app, ctx),
            RunnerStage::StartNesting => self.step_start_nesting(app, ctx),
            RunnerStage::WaitingForNesting => self.step_wait_nesting(app),
            RunnerStage::GenerateOutputs => self.step_generate_outputs(app),
            RunnerStage::Done => {}
        }
    }

    fn fail(&mut self, app: &mut NestCraftApp, msg: String) {
        app.status = format!("Workflow error: {msg}");
        let res = WorkflowResult {
            ok: false,
            error: Some(msg.clone()),
            mode: "windowed".to_owned(),
            quote_name: self.spec.quote_name.clone(),
            machine_name: app.job.machine.name().to_owned(),
            machine_reason: self
                .selection
                .as_ref()
                .map(|s| s.reason.clone())
                .unwrap_or_default(),
            material_id: self.spec.material_id.clone(),
            report_path: None,
            summary_txt_path: None,
            nestc_path: None,
            opened_in_browser: false,
            skipped_materials: self.spec.skipped_materials.clone(),
            oversized_parts: self
                .selection
                .as_ref()
                .map(|s| s.oversized_parts.clone())
                .unwrap_or_default(),
            dfm: self.dfm.clone(),
            warnings: self.warnings.clone(),
            explanation: format!("Workflow failed: {msg}"),
            quote_summary: Value::Null,
        };
        if let Ok(bytes) = serde_json::to_vec_pretty(&res) {
            let _ = write_bytes_atomic(&self.spec.result_path, &bytes);
        }
        self.stage = RunnerStage::Done;
    }

    fn step_init(&mut self, app: &mut NestCraftApp, ctx: &egui::Context) {
        app.job.material_id = self.spec.material_id.clone();
        if let Some(c) = self.spec.clearance_mm {
            app.job.clearance_mm = c.clamp(0.0, 100.0);
        }
        if let Some(w) = self.spec.wall_margin_mm {
            app.job.wall_margin_mm = w.clamp(0.0, 100.0);
        }
        if let Some(z) = self.spec.min_z_mm {
            app.job.min_z_mm = z.clamp(0.0, 100.0);
        }

        if let Some(staged) = self.spec.staged_nestc.clone() {
            app.status = format!("Workflow: opening staged project {}...", staged.display());
            app.start_import_files(vec![staged], ctx);
            self.stage = RunnerStage::WaitingForImport;
        } else if !self.spec.import_paths.is_empty() {
            app.status = format!(
                "Workflow: importing {} file(s)...",
                self.spec.import_paths.len()
            );
            app.start_import_files(self.spec.import_paths.clone(), ctx);
            self.stage = RunnerStage::WaitingForImport;
        } else {
            self.fail(app, "no input files or staged job provided".to_owned());
        }
    }

    fn step_wait_import(&mut self, app: &mut NestCraftApp, _ctx: &egui::Context) {
        if app.load_task.is_some() {
            return;
        }
        // Dismiss any interactive below-zero modal automatically by dropping imported parts to floor.
        if !app.below_zero_import_dialog.is_empty() {
            let ids: Vec<InstanceId> = app
                .below_zero_import_dialog
                .drain(..)
                .map(|(id, _)| id)
                .collect();
            for id in ids {
                app.job.drop_instance_to_floor(id);
            }
        }

        if app.job.instances.is_empty() {
            self.fail(
                app,
                format!("import produced 0 parts (status: {})", app.status),
            );
            return;
        }

        // Apply requested metadata and material after any .nestc load.
        app.job.material_id = self.spec.material_id.clone();
        if let Some(c) = self.spec.clearance_mm {
            app.job.clearance_mm = c.clamp(0.0, 100.0);
        }
        if let Some(z) = self.spec.min_z_mm {
            app.job.min_z_mm = z.clamp(0.0, 100.0);
        }
        if let Some(c) = &self.spec.customer {
            app.job.metadata.customer = c.clone();
        }
        app.job.metadata.bed_name = self
            .spec
            .project
            .clone()
            .unwrap_or_else(|| self.spec.quote_name.clone());
        app.job.metadata.order_number = self
            .spec
            .order_id
            .clone()
            .unwrap_or_else(|| self.spec.quote_name.clone());
        if app.job.metadata.quote_number.trim().is_empty() {
            app.job.metadata.quote_number = self.spec.quote_name.clone();
        }

        // Apply quantity duplication when importing raw files (not staged .nestc).
        if self.spec.staged_nestc.is_none() {
            let existing_part_insts: Vec<(PartId, String, InstanceId)> = app
                .job
                .parts
                .iter()
                .filter_map(|p| {
                    let first = app.job.instances.iter().find(|i| i.part_id == p.id)?;
                    Some((p.id, p.name.clone(), first.id))
                })
                .collect();
            for (pid, pname, first_id) in existing_part_insts {
                let target_qty = lookup_part_quantity(
                    &pname,
                    self.spec.quantity,
                    &self.spec.quantities,
                );
                let current_qty = app
                    .job
                    .instances
                    .iter()
                    .filter(|i| i.part_id == pid)
                    .count();
                if target_qty > current_qty {
                    let _ = app
                        .job
                        .duplicate_instance(first_id, target_qty - current_qty);
                }
            }
        }

        // Optional mesh repair & audit log collection.
        let part_ids: Vec<PartId> = app.job.parts.iter().map(|p| p.id).collect();
        for pid in part_ids {
            let Some(proto) = app.job.part(pid) else {
                continue;
            };
            let name = proto.name.clone();
            let mut mesh = proto.mesh.clone();
            let mut mrep = manifold::analyze_mesh(&mesh);
            let mut repaired = false;
            if self.spec.repair
                && !mrep.is_watertight_manifold()
                && let Ok((fixed, _)) = manifold::repair_mesh(&mesh)
            {
                let arc_fixed = std::sync::Arc::new(fixed);
                app.job.replace_part_mesh(pid, arc_fixed.clone());
                mesh = arc_fixed;
                mrep = manifold::analyze_mesh(&mesh);
                repaired = true;
            }
            if !mrep.is_watertight_manifold() {
                self.warnings
                    .push(format!("Part `{name}` is non-manifold (check mesh integrity)"));
            }
            let qty = app
                .job
                .instances
                .iter()
                .filter(|i| i.part_id == pid)
                .count();
            self.imported_audit.push(ImportedPartAudit {
                name,
                source: if self.spec.staged_nestc.is_some() {
                    "MCP session".to_owned()
                } else {
                    self.spec.quote_dir.display().to_string()
                },
                qty,
                dims_mm: mesh.dimensions(),
                volume_cm3: mesh.volume_mm3 / 1000.0,
                is_watertight: mrep.is_watertight_manifold(),
                repaired,
            });
        }

        // Automatic (or explicit) machine selection + oversize check.
        let sel = select_machine_for_job(&app.job, &self.spec.material_id, &self.spec.machine);
        app.job.machine = sel.profile.clone();
        app.job.wall_margin_mm = self.spec.wall_margin_mm.unwrap_or(sel.wall_margin_mm);
        app.job.bed_origin = sel.bed_origin;
        app.sync_active_machine_slot_from_job();
        app.quoting_config.apply_machine_defaults(&app.job.machine);
        app.camera = app.default_camera_for_job();
        app.mark_dirty();

        for ov in &sel.oversized_parts {
            self.warnings.push(format!(
                "Oversized part `{}` ({:.1}×{:.1}×{:.1} mm) does not fit {} usable envelope ({:.0}×{:.0}×{:.0} mm) — excluded from nesting and left off-bed",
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

        // DFM geometry checks (thin walls, solid blocks, suspected text/logos).
        self.dfm = analyze_job_dfm(&app.job);
        for tw in &self.dfm.thin_wall_parts {
            self.warnings.push(format!("{}: {}", tw.name, tw.note));
        }
        for sb in &self.dfm.solid_block_parts {
            self.warnings.push(format!("{}: {}", sb.name, sb.suggestion));
        }

        let has_fitting = !sel.fitting_instance_ids.is_empty();
        self.selection = Some(sel);

        if !has_fitting || matches!(self.spec.nest, WorkflowNestMode::None) {
            self.stage = RunnerStage::GenerateOutputs;
        } else {
            self.stage = RunnerStage::StartNesting;
        }
    }

    fn step_start_nesting(&mut self, app: &mut NestCraftApp, ctx: &egui::Context) {
        let Some(sel) = &self.selection else {
            self.stage = RunnerStage::GenerateOutputs;
            return;
        };

        // Select only fitting instances so oversized parts stay off-bed and never block nesting.
        let use_subset = !sel.oversized_parts.is_empty();
        if use_subset {
            app.selected_set = sel.fitting_instance_ids.clone();
            app.selected = sel.fitting_instance_ids.iter().copied().next();
        } else {
            app.selected_set.clear();
            app.selected = None;
        }

        match &self.spec.nest {
            WorkflowNestMode::Nest3d { preset } => {
                let mut cfg = Nest3dConfig::from_job(&app.job);
                if let Ok(p) = parse_nest3d_preset(preset) {
                    cfg.apply_preset(p);
                }
                cfg.selected_only = use_subset;
                app.nest3d_config = cfg;
                app.nest3d_last_result = None;
                app.start_nest3d(ctx);
                self.stage = RunnerStage::WaitingForNesting;
            }
            WorkflowNestMode::Nest2d => {
                let mut cfg = Nest2dConfig {
                    min_distance_mm: app.job.clearance_mm,
                    wall_margin_mm: app.job.wall_margin_mm,
                    selected_only: use_subset,
                    ..Nest2dConfig::default()
                };
                cfg.drop_to_min_z = true;
                app.nest2d_config = cfg;
                app.nest2d_last_result = None;
                app.start_nest2d();
                self.stage = RunnerStage::WaitingForNesting;
            }
            WorkflowNestMode::None => {
                self.stage = RunnerStage::GenerateOutputs;
            }
        }
    }

    fn step_wait_nesting(&mut self, app: &mut NestCraftApp) {
        if app.nest3d_task.is_some() || app.calc_task.is_some() {
            return;
        }

        let collision_pairs = collision::detect_exact_bvh_bed_collisions(&app.job, None).len();
        if collision_pairs > 0 {
            self.warnings.push(format!(
                "Exact-BVH collision check detected {collision_pairs} colliding pair(s) after nesting"
            ));
        }

        match &self.spec.nest {
            WorkflowNestMode::Nest3d { preset } => {
                if let Some(res) = &app.nest3d_last_result {
                    self.nesting_audit = Some(NestingAudit {
                        algorithm: format!("3D Auto-Nest ({preset})"),
                        placed_count: res.placed_count,
                        overflow_count: res.overflow_count,
                        max_z_mm: res.max_z_mm,
                        density_pct: res.packing_density_pct,
                        elapsed_ms: res.elapsed_ms,
                        collision_pairs,
                    });
                }
            }
            WorkflowNestMode::Nest2d => {
                if let Some(res) = &app.nest2d_last_result {
                    let metrics = app.job.bed_metrics();
                    self.nesting_audit = Some(NestingAudit {
                        algorithm: "2D Auto-Nest".to_owned(),
                        placed_count: res.placed_count,
                        overflow_count: res.overflow_count,
                        max_z_mm: metrics.max_z_mm,
                        density_pct: metrics.packing_density_pct,
                        elapsed_ms: res.elapsed_ms,
                        collision_pairs,
                    });
                }
            }
            WorkflowNestMode::None => {}
        }

        app.selected_set.clear();
        app.selected = None;
        app.camera = app.default_camera_for_job();
        app.mark_dirty();
        self.stage = RunnerStage::GenerateOutputs;
    }

    fn step_generate_outputs(&mut self, app: &mut NestCraftApp) {
        let scope = parse_quote_scope(Some(self.spec.scope.as_str())).unwrap_or(QuoteScope::OnBedOnly);
        app.report_quote_options.scope = scope;

        let sel = self.selection.clone().unwrap_or_else(|| {
            select_machine_for_job(&app.job, &self.spec.material_id, &self.spec.machine)
        });
        let has_fitting = !sel.fitting_instance_ids.is_empty();

        // Save .nestc first so even all-oversized builds are preserved for inspection/Split Part.
        let mut nestc_path: Option<PathBuf> = None;
        if self.spec.save_nestc {
            let target = self
                .spec
                .quote_dir
                .join(format!("{}.nestc", self.spec.output_stem));
            match nestc::write_nestc(&app.job)
                .map_err(|e| e.to_string())
                .and_then(|bytes| write_bytes_atomic(&target, &bytes).map_err(|e| e.to_string()))
            {
                Ok(()) => {
                    app.current_bed_path = Some(target.clone());
                    nestc_path = Some(target);
                }
                Err(e) => self.warnings.push(format!("Failed to save .nestc: {e}")),
            }
        }

        let mut report_opt: Option<BuildReport> = None;
        let mut report_path: Option<PathBuf> = None;
        let mut opened_in_browser = false;

        if has_fitting {
            let rep = app.build_export_report();
            let ext = match self.spec.format.as_str() {
                "pdf" => "pdf",
                "csv" => "csv",
                "json" => "json",
                _ => "html",
            };
            let target = self
                .spec
                .quote_dir
                .join(format!("{}.{ext}", self.spec.output_stem));
            let write_res: Result<(), String> = match self.spec.format.as_str() {
                "pdf" => rep
                    .to_pdf()
                    .map_err(|e| format!("PDF render failed: {e}"))
                    .and_then(|b| write_bytes_atomic(&target, &b).map_err(|e| e.to_string())),
                "csv" => write_bytes_atomic(&target, rep.to_csv().as_bytes())
                    .map_err(|e| e.to_string()),
                "json" => write_bytes_atomic(
                    &target,
                    quote_summary_json(&rep, None).to_string().as_bytes(),
                )
                .map_err(|e| e.to_string()),
                _ => write_bytes_atomic(&target, rep.to_html().as_bytes())
                    .map_err(|e| e.to_string()),
            };
            if let Err(e) = write_res {
                self.fail(app, format!("failed to write report `{}`: {e}", target.display()));
                return;
            }
            if self.spec.open_in_browser {
                match open_file_in_default_app(&target) {
                    Ok(()) => opened_in_browser = true,
                    Err(e) => self
                        .warnings
                        .push(format!("Could not open report in browser: {e}")),
                }
            }
            report_path = Some(target);
            report_opt = Some(rep);
        }

        let summary_txt_path = if self.spec.write_summary_txt {
            Some(
                self.spec
                    .quote_dir
                    .join(format!("{}.txt", self.spec.output_stem)),
            )
        } else {
            None
        };

        let material_label = report_opt
            .as_ref()
            .map(|r| format!("{} ({})", r.material.name, r.material.short_code))
            .unwrap_or_else(|| self.spec.material_id.clone());

        let audit = WorkflowAuditLog {
            quote_name: self.spec.quote_name.clone(),
            quote_dir: self.spec.quote_dir.clone(),
            mode_label: "Windowed GUI".to_owned(),
            machine_name: app.job.machine.name().to_owned(),
            machine_size_mm: app.job.machine.size_mm(),
            usable_envelope_mm: sel.usable_envelope_mm,
            machine_reason: sel.reason.clone(),
            material_label,
            scope_label: format!("{scope:?}"),
            skipped_materials: self.spec.skipped_materials.clone(),
            imported_parts: self.imported_audit.clone(),
            oversized_parts: sel.oversized_parts.clone(),
            dfm: self.dfm.clone(),
            nesting: self.nesting_audit.clone(),
            report_summary: report_opt.clone(),
            report_path: report_path.clone(),
            nestc_path: nestc_path.clone(),
            summary_txt_path: summary_txt_path.clone(),
            opened_in_browser,
            warnings: self.warnings.clone(),
        };
        let explanation = format_explanation(&audit);

        if let Some(txt_path) = &summary_txt_path
            && let Err(e) = write_bytes_atomic(txt_path, explanation.as_bytes())
        {
            self.warnings
                .push(format!("Failed to write summary text `{}`: {e}", txt_path.display()));
        }

        let quote_summary = report_opt
            .as_ref()
            .map(|r| quote_summary_json(r, report_path.as_ref().map(|p| p.display().to_string())))
            .unwrap_or(Value::Null);

        let res = WorkflowResult {
            ok: true,
            error: None,
            mode: "windowed".to_owned(),
            quote_name: self.spec.quote_name.clone(),
            machine_name: app.job.machine.name().to_owned(),
            machine_reason: sel.reason,
            material_id: self.spec.material_id.clone(),
            report_path: report_path.as_ref().map(|p| p.display().to_string()),
            summary_txt_path: summary_txt_path.as_ref().map(|p| p.display().to_string()),
            nestc_path: nestc_path.as_ref().map(|p| p.display().to_string()),
            opened_in_browser,
            skipped_materials: self.spec.skipped_materials.clone(),
            oversized_parts: sel.oversized_parts,
            dfm: self.dfm.clone(),
            warnings: self.warnings.clone(),
            explanation,
            quote_summary,
        };

        if let Ok(bytes) = serde_json::to_vec_pretty(&res) {
            let _ = write_bytes_atomic(&self.spec.result_path, &bytes);
        }

        app.status = if let Some(p) = &report_path {
            if self.warnings.is_empty() {
                format!("Quote report saved & opened: {}", p.display())
            } else {
                format!(
                    "Quote report saved ({} warning(s) — see .txt): {}",
                    self.warnings.len(),
                    p.display()
                )
            }
        } else {
            format!(
                "Workflow complete: no fitting parts to quote (see {}.txt)",
                self.spec.output_stem
            )
        };
        self.stage = RunnerStage::Done;
    }
}

/// Look up requested quantity for a part by exact name, stem, or case-insensitive match.
pub fn lookup_part_quantity(
    part_name: &str,
    default_qty: usize,
    overrides: &HashMap<String, usize>,
) -> usize {
    if overrides.is_empty() {
        return default_qty.clamp(1, 500);
    }
    let lower = part_name.to_ascii_lowercase();
    let stem = Path::new(part_name)
        .file_stem()
        .and_then(|s| s.to_str())
        .map(str::to_ascii_lowercase)
        .unwrap_or_else(|| lower.clone());
    for (k, &v) in overrides {
        let kl = k.to_ascii_lowercase();
        let ks = Path::new(k)
            .file_stem()
            .and_then(|s| s.to_str())
            .map(str::to_ascii_lowercase)
            .unwrap_or_else(|| kl.clone());
        if kl == lower || ks == stem || kl == stem {
            return v.clamp(1, 500);
        }
    }
    default_qty.clamp(1, 500)
}
