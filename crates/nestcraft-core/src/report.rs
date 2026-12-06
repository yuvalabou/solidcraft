//! SLS quoting engine & printable A4 build report generation.
//!
//! Pricing formulas match the Pentaho `.prpt` quoting model in `tools/quoting_editor/`
//! (`data/machines.js`, `data/materials.js`, `data/prpt_presets.js`, `sample.pdf`):
//! dual **Build** (full platform cake & build time) vs. **Parts** (parts bounding box &
//! XY footprint-scaled print time) breakdown, power-law handling curve, separate build/part
//! commercial margins, and per-part minimum price floor.

use std::collections::{BTreeMap, HashMap};
use std::fmt::Write as _;

use serde::{Deserialize, Serialize};

use crate::cleaning_sheet::encode_base64;
use crate::manifold;
use crate::model::{Aabb, BuildJob, MachineProfile, PartQuotingParams};

/// SLS powder material properties (sourced from `quoting_editor/data/materials.js`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlsMaterial {
    /// Stable identifier (e.g. `"pa2200"`).
    pub id: &'static str,
    /// Short material code displayed on quote sheets (e.g. `"PA2200"`).
    pub short_code: &'static str,
    /// Human-readable material name.
    pub name: &'static str,
    /// Un-sintered cake bulk density in g/cm³.
    pub bulk_density_g_cm3: f64,
    /// Sintered part density in g/cm³.
    pub sintered_density_g_cm3: f64,
    /// Virgin powder price per kg (in configured currency, default ILS).
    pub powder_price_per_kg: f64,
    /// Powder refresh/virgin fraction (`0.0..=1.0`, e.g. `0.50` = 50% virgin refresh).
    pub recovery_rate: f64,
}

/// Built-in SLS material catalog.
pub const SLS_MATERIALS: &[SlsMaterial] = &[
    SlsMaterial {
        id: "pa2200",
        short_code: "PA2200",
        name: "PA 2200 (Nylon 12)",
        bulk_density_g_cm3: 0.45,
        sintered_density_g_cm3: 0.93,
        powder_price_per_kg: 227.5,
        recovery_rate: 0.50,
    },
    SlsMaterial {
        id: "fs3300",
        short_code: "FS3300PA",
        name: "FS3300PA",
        bulk_density_g_cm3: 0.48,
        sintered_density_g_cm3: 0.95,
        powder_price_per_kg: 175.0,
        recovery_rate: 0.50,
    },
    SlsMaterial {
        id: "pa2210fr",
        short_code: "PA2210FR",
        name: "PA2210FR (Flame Retardant)",
        bulk_density_g_cm3: 0.45,
        sintered_density_g_cm3: 1.06,
        powder_price_per_kg: 240.0,
        recovery_rate: 0.50,
    },
    SlsMaterial {
        id: "fs3401gb",
        short_code: "FS3401GB",
        name: "FS3401GB (Glass Bead PA12)",
        bulk_density_g_cm3: 0.75,
        sintered_density_g_cm3: 1.25,
        powder_price_per_kg: 210.0,
        recovery_rate: 0.70,
    },
    SlsMaterial {
        id: "pbt01",
        short_code: "PBT-01",
        name: "PBT-01",
        bulk_density_g_cm3: 0.68,
        sintered_density_g_cm3: 1.20,
        powder_price_per_kg: 290.0,
        recovery_rate: 0.30,
    },
    SlsMaterial {
        id: "pa3200gb",
        short_code: "PA3200GB",
        name: "PA3200GB (Glass Bead)",
        bulk_density_g_cm3: 0.75,
        sintered_density_g_cm3: 1.25,
        powder_price_per_kg: 210.0,
        recovery_rate: 0.70,
    },
];

/// Look up an SLS material by `id`, falling back to `PA 2200`.
pub fn material_by_id(id: &str) -> &'static SlsMaterial {
    SLS_MATERIALS
        .iter()
        .find(|m| m.id == id)
        .unwrap_or(&SLS_MATERIALS[0])
}

/// Machine-specific build & pricing defaults (from `quoting_editor/data/machines.js` & `prpt_presets.js`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MachinePricingSpec {
    /// Bottom powder pillow / warm-up height in mm.
    pub pillow_z_mm: f64,
    /// Hourly machine operating rate (`MACHINE_COST`, ILS/hr).
    pub machine_cost_per_hr: f64,
    /// Average vertical build speed in mm/hour.
    pub build_rate_mm_per_hr: f64,
    /// Setup + warm-up + turn-around hours added to `T_BUILD`.
    pub setup_hrs: f64,
    /// Full-build commercial markup multiplier (`M_MARGIN`, default `1.20`).
    pub build_margin: f64,
    /// Parts-basis commercial markup multiplier (`MARGIN`, default `1.30`).
    pub part_margin: f64,
    /// Minimum price per individual part (`PART_MIN`, default `30.0`).
    pub part_min_price: f64,
}

/// Return pricing defaults matched to the selected `MachineProfile`.
pub fn machine_pricing_spec(machine: &MachineProfile) -> MachinePricingSpec {
    let name = machine.name().to_ascii_lowercase();
    if name.contains("403") || name.contains("farsoon") {
        MachinePricingSpec {
            pillow_z_mm: 13.0,
            machine_cost_per_hr: 250.0,
            build_rate_mm_per_hr: 15.0,
            setup_hrs: 2.0,
            build_margin: 1.20,
            part_margin: 1.30,
            part_min_price: 30.0,
        }
    } else if name.contains("p100") {
        MachinePricingSpec {
            pillow_z_mm: 2.0,
            machine_cost_per_hr: 200.0,
            build_rate_mm_per_hr: 14.0,
            setup_hrs: 2.0,
            build_margin: 1.20,
            part_margin: 1.40,
            part_min_price: 30.0,
        }
    } else {
        MachinePricingSpec {
            pillow_z_mm: 2.0,
            machine_cost_per_hr: 200.0,
            build_rate_mm_per_hr: 16.0,
            setup_hrs: 2.0,
            build_margin: 1.20,
            part_margin: 1.30,
            part_min_price: 30.0,
        }
    }
}

/// Editable quoting configuration & persisted branding settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct QuotingConfig {
    /// Currency label shown on the quote sheet (default `"ILS"`).
    pub currency_code: String,
    /// Company / header title used when no logo PNG is configured.
    pub company_name: String,
    /// Optional path to a user-selected PNG logo embedded in the top-left of the quote sheet.
    pub logo_png_path: Option<String>,
    /// Hourly machine rate (`MACHINE_COST`).
    pub machine_cost_per_hr: f64,
    /// Linear vertical build speed (mm/hr).
    pub build_rate_mm_per_hr: f64,
    /// Setup & turnaround hours added to `T_BUILD`.
    pub setup_hrs: f64,
    /// Bottom powder pillow thickness (mm).
    pub pillow_z_mm: f64,
    /// Full-build commercial markup multiplier (`M_MARGIN`, e.g. `1.20`).
    pub build_margin: f64,
    /// Parts-basis commercial markup multiplier (`MARGIN`, e.g. `1.30`).
    pub part_margin: f64,
    /// Minimum price per part (`PART_MIN`, e.g. `30.0`).
    pub part_min_price: f64,
    /// Power-law handling coefficient (`200.0` in `200 * min(500, N)^-0.482`).
    pub handling_coeff: f64,
    /// Power-law handling exponent (`-0.482`).
    pub handling_exp: f64,
    /// Minimum handling charge per part (`10.0`).
    pub handling_min_per_part: f64,
    /// Quantity cap for the handling discount curve (`500`).
    pub handling_cap_qty: usize,
    /// AMT BLAST vapor smoothing base fee per part (default `20.0`).
    pub amt_base_fee: f64,
    /// AMT BLAST surface area rate per cm² (default `0.12`).
    pub amt_area_rate: f64,
    /// Dye dipping base fee per part (default `10.0`).
    pub dye_base_fee: f64,
    /// Dye dipping surface area rate per cm² (default `0.08`).
    pub dye_area_rate: f64,
    /// Spray paint / UV coating base fee per part (default `35.0`).
    pub paint_base_fee: f64,
    /// Spray paint / UV coating surface area rate per cm² (default `0.25`).
    pub paint_area_rate: f64,
}

impl Default for QuotingConfig {
    fn default() -> Self {
        let spec = machine_pricing_spec(&MachineProfile::FormigaP110);
        Self {
            currency_code: "ILS".to_owned(),
            company_name: "NestCraft SLS".to_owned(),
            logo_png_path: None,
            machine_cost_per_hr: spec.machine_cost_per_hr,
            build_rate_mm_per_hr: spec.build_rate_mm_per_hr,
            setup_hrs: spec.setup_hrs,
            pillow_z_mm: spec.pillow_z_mm,
            build_margin: spec.build_margin,
            part_margin: spec.part_margin,
            part_min_price: spec.part_min_price,
            handling_coeff: 200.0,
            handling_exp: -0.482,
            handling_min_per_part: 10.0,
            handling_cap_qty: 500,
            amt_base_fee: 20.0,
            amt_area_rate: 0.12,
            dye_base_fee: 10.0,
            dye_area_rate: 0.08,
            paint_base_fee: 35.0,
            paint_area_rate: 0.25,
        }
    }
}

impl QuotingConfig {
    /// Construct a config initialized from `job`'s active machine preset.
    pub fn for_job(job: &BuildJob) -> Self {
        let mut cfg = Self::default();
        cfg.apply_machine_defaults(&job.machine);
        cfg
    }

    /// Overwrite machine-dependent rate/margin fields with defaults for `machine`,
    /// preserving branding (`company_name`, `logo_png_path`, `currency_code`).
    pub fn apply_machine_defaults(&mut self, machine: &MachineProfile) {
        let spec = machine_pricing_spec(machine);
        self.machine_cost_per_hr = spec.machine_cost_per_hr;
        self.build_rate_mm_per_hr = spec.build_rate_mm_per_hr;
        self.setup_hrs = spec.setup_hrs;
        self.pillow_z_mm = spec.pillow_z_mm;
        self.build_margin = spec.build_margin;
        self.part_margin = spec.part_margin;
        self.part_min_price = spec.part_min_price;
    }

    /// Clamp all numeric parameters into safe, finite ranges.
    pub fn sanitized(&self) -> Self {
        let clamp = |v: f64, def: f64, lo: f64, hi: f64| {
            if v.is_finite() { v.clamp(lo, hi) } else { def }
        };
        let currency = self.currency_code.trim();
        let company = self.company_name.trim();
        Self {
            currency_code: if currency.is_empty() {
                "ILS".to_owned()
            } else {
                currency.to_owned()
            },
            company_name: if company.is_empty() {
                "NestCraft SLS".to_owned()
            } else {
                company.to_owned()
            },
            logo_png_path: self.logo_png_path.clone().filter(|p| !p.trim().is_empty()),
            machine_cost_per_hr: clamp(self.machine_cost_per_hr, 200.0, 0.0, 100_000.0),
            build_rate_mm_per_hr: clamp(self.build_rate_mm_per_hr, 16.0, 0.5, 500.0),
            setup_hrs: clamp(self.setup_hrs, 2.0, 0.0, 100.0),
            pillow_z_mm: clamp(self.pillow_z_mm, 2.0, 0.0, 200.0),
            build_margin: clamp(self.build_margin, 1.2, 1.0, 20.0),
            part_margin: clamp(self.part_margin, 1.3, 1.0, 20.0),
            part_min_price: clamp(self.part_min_price, 30.0, 0.0, 100_000.0),
            handling_coeff: clamp(self.handling_coeff, 200.0, 0.0, 100_000.0),
            handling_exp: clamp(self.handling_exp, -0.482, -5.0, 5.0),
            handling_min_per_part: clamp(self.handling_min_per_part, 10.0, 0.0, 100_000.0),
            handling_cap_qty: self.handling_cap_qty.clamp(1, 100_000),
            amt_base_fee: clamp(self.amt_base_fee, 20.0, 0.0, 10_000.0),
            amt_area_rate: clamp(self.amt_area_rate, 0.12, 0.0, 1_000.0),
            dye_base_fee: clamp(self.dye_base_fee, 10.0, 0.0, 10_000.0),
            dye_area_rate: clamp(self.dye_area_rate, 0.08, 0.0, 1_000.0),
            paint_base_fee: clamp(self.paint_base_fee, 35.0, 0.0, 10_000.0),
            paint_area_rate: clamp(self.paint_area_rate, 0.25, 0.0, 1_000.0),
        }
    }
}

/// Offscreen-rendered 4-view platform images embedded in the exported quote sheet.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ReportViews {
    /// Large 3/4 isometric platform view (PNG bytes).
    pub iso_png: Vec<u8>,
    /// Front orthographic elevation (XZ plane, PNG bytes).
    pub front_png: Vec<u8>,
    /// Top orthographic plan view (XY plane with bed grid, PNG bytes).
    pub top_png: Vec<u8>,
    /// Side orthographic elevation (YZ plane, PNG bytes).
    pub side_png: Vec<u8>,
}

impl ReportViews {
    /// Return `true` when at least one view PNG is populated.
    pub fn has_any(&self) -> bool {
        !self.iso_png.is_empty()
            || !self.front_png.is_empty()
            || !self.top_png.is_empty()
            || !self.side_png.is_empty()
    }
}

/// Return `true` when `wb` lies completely inside `job`'s machine build envelope.
pub fn is_bounds_inside_machine(job: &BuildJob, wb: Aabb) -> bool {
    job.is_bounds_on_bed(wb)
}

/// Per-instance line item in a generated build report.
#[derive(Debug, Clone, PartialEq)]
pub struct ReportPartRow {
    pub instance_id: u32,
    pub name: String,
    pub size_mm: [f32; 3],
    pub volume_cm3: f64,
    pub area_cm2: f64,
    pub min_z_mm: f32,
    pub max_z_mm: f32,
    pub is_manifold: bool,
    /// Human-readable finishing & insert badges (e.g. `"AMT BLAST"`, `"4x M3"`).
    pub finishing_badges: Vec<String>,
    /// Pre-margin finishing + threaded insert cost for this part instance.
    pub addons_cost: f64,
    /// Estimated per-unit quoted price (including part share of print + own add-ons × part margin).
    pub unit_price: f64,
}

/// Kind of consolidated line item in a generated build quotation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuoteLineKind {
    /// Consolidated part line (all visible in-bounds instances of one prototype).
    Part,
    /// Itemized finishing or threaded-insert add-on line belonging to the preceding part.
    Addon,
}

/// Consolidated per-part (or itemized per-finish-option) line item in a build report.
#[derive(Debug, Clone, PartialEq)]
pub struct QuoteLineItem {
    pub part_id: u32,
    pub kind: QuoteLineKind,
    pub name: String,
    pub qty: usize,
    pub size_mm: [f32; 3],
    pub volume_cm3: f64,
    pub area_cm2: f64,
    pub is_manifold: bool,
    /// Finishing / insert label for this line (e.g. `"AMT BLAST"`, `"Dye: Black"`, `"Base Print"`, or empty).
    pub finishing_label: String,
    /// Pre-margin add-on cost per part represented by this line (`0.0` for base-only part lines).
    pub addons_cost: f64,
    /// Quoted unit price per part for this line.
    pub unit_price: f64,
    /// Quoted line total (`unit_price * qty`).
    pub line_total: f64,
}

/// Aggregated post-processing / hardware add-on total across all included parts.
#[derive(Debug, Clone, PartialEq)]
pub struct PostProcessBreakdownRow {
    /// Process / add-on label (e.g. `"AMT BLAST"`, `"Dye: Black"`, `"Inserts: M3"`).
    pub label: String,
    /// Total number of part instances using this process.
    pub part_qty: usize,
    /// Total pre-margin cost across all included parts.
    pub cost: f64,
    /// Total quoted price (`cost * part_margin`) across all included parts.
    pub quoted_price: f64,
}

/// Complete SLS build report and Pentaho-compatible quotation generated from a `BuildJob`.
#[derive(Debug, Clone, PartialEq)]
pub struct BuildReport {
    pub created_at: String,
    pub machine_name: String,
    pub machine_size_mm: [f32; 3],
    pub material: SlsMaterial,
    pub config: QuotingConfig,
    pub included_parts: Vec<ReportPartRow>,
    /// Consolidated per-part quote lines (with post-process options itemized as add-on lines).
    pub quote_lines: Vec<QuoteLineItem>,
    /// Aggregated price breakdown for each post-processing / insert option across the build.
    pub post_process_breakdown: Vec<PostProcessBreakdownRow>,
    pub excluded_oob_count: usize,
    pub hidden_excluded_count: usize,
    /// Tight union bounding box `[dx, dy, dz]` (mm) of all included parts on the platform.
    pub outbox_mm: [f64; 3],
    pub total_part_volume_cm3: f64,
    pub total_surface_area_cm2: f64,
    pub build_max_z_mm: f64,
    pub total_build_height_mm: f64,
    /// Full machine cake volume (`M_BB`) in cm³.
    pub cake_volume_cm3: f64,
    /// Parts union bounding-box volume (`P_BB`) in cm³.
    pub parts_bbox_volume_cm3: f64,
    pub sintered_mass_g: f64,
    /// Total powder weight on the platform (`PLATFORM_WEIGHT`, kg) including pillow & cake.
    pub platform_weight_kg: f64,
    /// Platform packing density (`V_PARTS / M_BB × 100`, %).
    pub platform_density_pct: f64,
    /// Parts bounding-box density (`V_PARTS / P_BB × 100`, %).
    pub part_bbox_density_pct: f64,
    /// XY footprint utilization `(outbox_x × outbox_y) / (bed_x × bed_y)` clamped to `[0, 1]`.
    pub footprint_ratio: f64,
    /// Estimated build time (`T_BUILD + setup_hrs`) in hours.
    pub est_build_hours: f64,
    /// Power-law handling cost (`FIXED_PRICE_FOR_PARTS`), shared across Build & Parts.
    pub handling_cost: f64,
    /// Full-build printing cost `(T_BUILD + setup_hrs) × machine_cost_per_hr`.
    pub printing_build_cost: f64,
    /// Parts-basis printing cost (`printing_build_cost × footprint_ratio`).
    pub printing_parts_cost: f64,
    /// Full-build material cost (`platform_weight_kg × recovery × powder_price`).
    pub material_build_cost: f64,
    /// Parts-basis material cost (`parts_bbox_weight_kg × recovery × powder_price`).
    pub material_parts_cost: f64,
    /// Total surface finishing surcharge across all included parts (AMT BLAST + Dye + Paint).
    pub finishing_total_cost: f64,
    /// Total threaded insert hardware + labor surcharge across all included parts.
    pub inserts_total_cost: f64,
    /// Combined per-part add-ons (`finishing_total_cost + inserts_total_cost`).
    pub addons_total_cost: f64,
    /// Total number of threaded inserts across all included parts on the platform.
    pub total_inserts: u32,
    /// Aggregated batch hardware procurement counts (`(thread_label, total_qty)`).
    pub insert_procurement: Vec<(String, u32)>,
    /// Subtotal before margin (`Handling + Printing + Material + Add-ons`) for full build.
    pub total_build_cost: f64,
    /// Subtotal before margin (`Handling + Printing + Material`) for parts basis.
    pub total_parts_cost: f64,
    /// Quoted full-build price (`total_build_cost × build_margin`).
    pub margin_build_price: f64,
    /// Quoted parts-basis price (`total_parts_cost × part_margin`).
    pub margin_parts_price: f64,
    /// Final per-part unit price (`max(part_min_price, margin_parts_price / N)`).
    pub per_part_price: f64,
    /// Optional 4-view offscreen platform PNG renders.
    pub views: ReportViews,
    /// Optional raw PNG bytes for the top-left header logo.
    pub logo_png: Option<Vec<u8>>,
}

impl BuildReport {
    /// Generate a report using default machine/material quoting parameters for `job`.
    pub fn generate(job: &BuildJob) -> Self {
        let cfg = QuotingConfig::for_job(job);
        Self::generate_with_config(job, &cfg)
    }

    /// Generate a report for all visible parts inside `job`'s machine using `config`.
    pub fn generate_with_config(job: &BuildJob, raw_config: &QuotingConfig) -> Self {
        let config = raw_config.sanitized();
        let material = *material_by_id(&job.material_id);
        let machine_size_mm = job.machine.size_mm();

        let mut included_parts = Vec::new();
        let mut excluded_oob_count = 0usize;
        let mut hidden_excluded_count = 0usize;
        let mut total_part_volume_cm3 = 0.0_f64;
        let mut total_surface_area_cm2 = 0.0_f64;
        let mut build_max_z_mm = 0.0_f64;

        let mut union_min = [f64::INFINITY; 3];
        let mut union_max = [f64::NEG_INFINITY; 3];
        let mut finishing_total_cost = 0.0_f64;
        let mut inserts_total_cost = 0.0_f64;
        let mut insert_totals: BTreeMap<String, u32> = BTreeMap::new();

        struct PartGroup {
            part_id: u32,
            name: String,
            qty: usize,
            size_mm: [f32; 3],
            volume_cm3: f64,
            area_cm2: f64,
            is_manifold: bool,
            finishing_badges: Vec<String>,
            addon_items: Vec<(String, f64, bool)>,
            fin_cost_per_part: f64,
            ins_cost_per_part: f64,
        }

        let mut part_groups: Vec<PartGroup> = Vec::new();
        let mut group_index: HashMap<u32, usize> = HashMap::new();
        let mut included_part_group_indices: Vec<usize> = Vec::new();

        for inst in &job.instances {
            if !job.is_instance_visible(inst) {
                hidden_excluded_count += 1;
                continue;
            }
            let Some(proto) = job.part(inst.part_id) else {
                continue;
            };
            let wb = inst.mesh_world_bounds(&proto.mesh);
            if !is_bounds_inside_machine(job, wb) {
                excluded_oob_count += 1;
                continue;
            }

            let idx = if let Some(&existing_idx) = group_index.get(&inst.part_id.0) {
                if let Some(g) = part_groups.get_mut(existing_idx) {
                    g.qty += 1;
                }
                existing_idx
            } else {
                let vol_cm3 = proto.mesh.volume_mm3 / 1_000.0;
                let area_cm2 = proto.mesh.surface_area_mm2 / 100.0;
                let is_manifold = manifold::analyze_mesh(&proto.mesh).is_watertight_manifold();
                let addon_items = compute_part_addon_items(area_cm2, &proto.quoting, &config);
                let mut fin_cost_per_part = 0.0_f64;
                let mut ins_cost_per_part = 0.0_f64;
                for &(_, cost, is_insert) in &addon_items {
                    if is_insert {
                        ins_cost_per_part += cost;
                    } else {
                        fin_cost_per_part += cost;
                    }
                }
                let lb = proto.mesh.bounds;
                let new_idx = part_groups.len();
                group_index.insert(inst.part_id.0, new_idx);
                part_groups.push(PartGroup {
                    part_id: inst.part_id.0,
                    name: proto.name.clone(),
                    qty: 1,
                    size_mm: [
                        lb[1][0] - lb[0][0],
                        lb[1][1] - lb[0][1],
                        lb[1][2] - lb[0][2],
                    ],
                    volume_cm3: vol_cm3,
                    area_cm2,
                    is_manifold,
                    finishing_badges: proto.quoting.badges(),
                    addon_items,
                    fin_cost_per_part,
                    ins_cost_per_part,
                });
                new_idx
            };

            let Some(group) = part_groups.get(idx) else {
                continue;
            };
            let vol_cm3 = group.volume_cm3;
            let area_cm2 = group.area_cm2;
            let is_manifold = group.is_manifold;
            let fin_cost = group.fin_cost_per_part;
            let ins_cost = group.ins_cost_per_part;

            finishing_total_cost += fin_cost;
            inserts_total_cost += ins_cost;
            for ins in &proto.quoting.inserts {
                if ins.qty_per_part > 0 {
                    let key = if ins.thread.trim().is_empty() {
                        "Custom".to_owned()
                    } else {
                        ins.thread.trim().to_owned()
                    };
                    let entry = insert_totals.entry(key).or_insert(0);
                    *entry = entry.saturating_add(ins.qty_per_part);
                }
            }

            total_part_volume_cm3 += vol_cm3;
            total_surface_area_cm2 += area_cm2;
            build_max_z_mm = build_max_z_mm.max(f64::from(wb[1][2]));
            for k in 0..3 {
                union_min[k] = union_min[k].min(f64::from(wb[0][k]));
                union_max[k] = union_max[k].max(f64::from(wb[1][k]));
            }
            included_parts.push(ReportPartRow {
                instance_id: inst.id.0,
                name: proto.name.clone(),
                size_mm: [
                    wb[1][0] - wb[0][0],
                    wb[1][1] - wb[0][1],
                    wb[1][2] - wb[0][2],
                ],
                volume_cm3: vol_cm3,
                area_cm2,
                min_z_mm: wb[0][2],
                max_z_mm: wb[1][2],
                is_manifold,
                finishing_badges: group.finishing_badges.clone(),
                addons_cost: fin_cost + ins_cost,
                unit_price: 0.0,
            });
            included_part_group_indices.push(idx);
        }

        let n = included_parts.len();
        let outbox_mm = if n == 0 {
            [0.0, 0.0, 0.0]
        } else {
            [
                (union_max[0] - union_min[0]).max(0.0),
                (union_max[1] - union_min[1]).max(0.0),
                (union_max[2] - union_min[2]).max(0.0),
            ]
        };

        let pricing = compute_pentaho_pricing(
            n,
            outbox_mm,
            total_part_volume_cm3,
            [f64::from(machine_size_mm[0]), f64::from(machine_size_mm[1])],
            material,
            &config,
        );

        let addons_total_cost = finishing_total_cost + inserts_total_cost;
        let total_build_cost = pricing.total_build_cost + addons_total_cost;
        let total_parts_cost = pricing.total_parts_cost + addons_total_cost;
        let margin_build_price = total_build_cost * config.build_margin;
        let margin_parts_price = total_parts_cost * config.part_margin;
        let per_part_price = if n == 0 {
            0.0
        } else {
            (margin_parts_price / (n as f64)).max(config.part_min_price)
        };

        // Allocate base print cost across part prototypes using component-aware SLS weights:
        // - Handling: equal per part (1 / N)
        // - Material: effective powder weight `(bbox - vol) * rho_bulk + vol * rho_sintered`
        // - Printing: bounding-box cake volume `dx * dy * dz`
        let group_metrics: Vec<(usize, [f32; 3], f64)> = part_groups
            .iter()
            .map(|g| (g.qty, g.size_mm, g.volume_cm3))
            .collect();
        let group_base_costs = allocate_part_base_unit_costs(
            &group_metrics,
            pricing.handling_cost,
            pricing.material_parts_cost,
            pricing.printing_parts_cost,
            material,
        );
        for (row, &g_idx) in included_parts.iter_mut().zip(&included_part_group_indices) {
            let base_cost = group_base_costs.get(g_idx).copied().unwrap_or(0.0);
            row.unit_price = ((base_cost + row.addons_cost) * config.part_margin)
                .max(config.part_min_price);
        }

        // Consolidate quote lines per part prototype; always itemize each post-process / insert
        // option as its own add-on line so every post-process price is broken out clearly.
        let mut quote_lines = Vec::with_capacity(part_groups.len());
        let mut post_process_breakdown: Vec<PostProcessBreakdownRow> = Vec::new();
        let mut pp_index: HashMap<String, usize> = HashMap::new();
        for (g_idx, group) in part_groups.into_iter().enumerate() {
            let qty_f = group.qty as f64;
            let base_cost = group_base_costs.get(g_idx).copied().unwrap_or(0.0);
            let base_unit = (base_cost * config.part_margin).max(config.part_min_price);
            if group.addon_items.is_empty() {
                quote_lines.push(QuoteLineItem {
                    part_id: group.part_id,
                    kind: QuoteLineKind::Part,
                    name: group.name,
                    qty: group.qty,
                    size_mm: group.size_mm,
                    volume_cm3: group.volume_cm3,
                    area_cm2: group.area_cm2,
                    is_manifold: group.is_manifold,
                    finishing_label: String::new(),
                    addons_cost: 0.0,
                    unit_price: base_unit,
                    line_total: base_unit * qty_f,
                });
            } else {
                quote_lines.push(QuoteLineItem {
                    part_id: group.part_id,
                    kind: QuoteLineKind::Part,
                    name: group.name.clone(),
                    qty: group.qty,
                    size_mm: group.size_mm,
                    volume_cm3: group.volume_cm3,
                    area_cm2: group.area_cm2,
                    is_manifold: group.is_manifold,
                    finishing_label: "Base Print".to_owned(),
                    addons_cost: 0.0,
                    unit_price: base_unit,
                    line_total: base_unit * qty_f,
                });
                for (label, cost, is_insert) in group.addon_items {
                    let addon_unit = cost * config.part_margin;
                    let summary_label = if is_insert {
                        match label.split_once("x ") {
                            Some((_, thread)) if !thread.trim().is_empty() => {
                                format!("Inserts: {}", thread.trim())
                            }
                            _ => format!("Inserts: {label}"),
                        }
                    } else {
                        label.clone()
                    };
                    if let Some(&idx) = pp_index.get(&summary_label) {
                        if let Some(row) = post_process_breakdown.get_mut(idx) {
                            row.part_qty += group.qty;
                            row.cost += cost * qty_f;
                            row.quoted_price = row.cost * config.part_margin;
                        }
                    } else {
                        let idx = post_process_breakdown.len();
                        pp_index.insert(summary_label.clone(), idx);
                        let total_cost = cost * qty_f;
                        post_process_breakdown.push(PostProcessBreakdownRow {
                            label: summary_label,
                            part_qty: group.qty,
                            cost: total_cost,
                            quoted_price: total_cost * config.part_margin,
                        });
                    }
                    quote_lines.push(QuoteLineItem {
                        part_id: group.part_id,
                        kind: QuoteLineKind::Addon,
                        name: group.name.clone(),
                        qty: group.qty,
                        size_mm: group.size_mm,
                        volume_cm3: group.volume_cm3,
                        area_cm2: group.area_cm2,
                        is_manifold: group.is_manifold,
                        finishing_label: label,
                        addons_cost: cost,
                        unit_price: addon_unit,
                        line_total: addon_unit * qty_f,
                    });
                }
            }
        }

        let insert_procurement: Vec<(String, u32)> = insert_totals.into_iter().collect();
        let total_inserts: u32 = insert_procurement
            .iter()
            .fold(0u32, |acc, &(_, qty)| acc.saturating_add(qty));

        let total_build_height_mm = if n == 0 {
            0.0
        } else {
            outbox_mm[2] + config.pillow_z_mm
        };

        Self {
            created_at: current_timestamp_string(),
            machine_name: job.machine.name().to_owned(),
            machine_size_mm,
            material,
            config,
            included_parts,
            quote_lines,
            post_process_breakdown,
            excluded_oob_count,
            hidden_excluded_count,
            outbox_mm,
            total_part_volume_cm3,
            total_surface_area_cm2,
            build_max_z_mm,
            total_build_height_mm,
            cake_volume_cm3: pricing.cake_volume_cm3,
            parts_bbox_volume_cm3: pricing.parts_bbox_volume_cm3,
            sintered_mass_g: total_part_volume_cm3 * material.sintered_density_g_cm3,
            platform_weight_kg: pricing.platform_weight_kg,
            platform_density_pct: pricing.platform_density_pct,
            part_bbox_density_pct: pricing.part_bbox_density_pct,
            footprint_ratio: pricing.footprint_ratio,
            est_build_hours: pricing.est_build_hours,
            handling_cost: pricing.handling_cost,
            printing_build_cost: pricing.printing_build_cost,
            printing_parts_cost: pricing.printing_parts_cost,
            material_build_cost: pricing.material_build_cost,
            material_parts_cost: pricing.material_parts_cost,
            finishing_total_cost,
            inserts_total_cost,
            addons_total_cost,
            total_inserts,
            insert_procurement,
            total_build_cost,
            total_parts_cost,
            margin_build_price,
            margin_parts_price,
            per_part_price,
            views: ReportViews::default(),
            logo_png: None,
        }
    }

    /// Render a single-page A4 print-optimized HTML quote sheet modeled after `sample.pdf`.
    pub fn to_html(&self) -> String {
        let cur = escape_html(&self.config.currency_code);
        let header_brand = match &self.logo_png {
            Some(bytes) if !bytes.is_empty() => {
                let b64 = encode_base64(bytes);
                format!(
                    "<img class=\"brand-logo\" src=\"data:image/png;base64,{b64}\" alt=\"{}\">",
                    escape_html(&self.config.company_name)
                )
            }
            _ => format!(
                "<div class=\"brand-text\">{}</div>",
                escape_html(&self.config.company_name)
            ),
        };

        let views_html = if self.views.has_any() {
            let iso_tag = img_or_placeholder(&self.views.iso_png, "Isometric View", "view-iso");
            let front_tag = img_or_placeholder(&self.views.front_png, "Front View", "view-ortho");
            let top_tag = img_or_placeholder(&self.views.top_png, "Top View", "view-ortho");
            let side_tag = img_or_placeholder(&self.views.side_png, "Side View", "view-ortho");
            format!(
                "<section class=\"views-grid\">\
                   <div class=\"views-left\">{iso_tag}</div>\
                   <div class=\"views-right\">{front_tag}{top_tag}{side_tag}</div>\
                 </section>"
            )
        } else {
            String::new()
        };

        let mut parts_rows = String::new();
        for line in &self.quote_lines {
            match line.kind {
                QuoteLineKind::Part => {
                    let status = if line.is_manifold { "OK" } else { "Mesh Error" };
                    let label = if line.finishing_label.is_empty() {
                        "-".to_owned()
                    } else {
                        escape_html(&line.finishing_label)
                    };
                    let _ = writeln!(
                        parts_rows,
                        "<tr><td class=\"num\">{}</td><td>{}</td><td class=\"num\">{:.1} &times; {:.1} &times; {:.1}</td><td class=\"num\">{:.2}</td><td>{}</td><td class=\"num\">{}</td><td class=\"num\">{}</td><td>{}</td></tr>",
                        line.qty,
                        escape_html(&line.name),
                        line.size_mm[0],
                        line.size_mm[1],
                        line.size_mm[2],
                        line.volume_cm3,
                        label,
                        format_money_1dp(line.unit_price),
                        format_money_1dp(line.line_total),
                        status,
                    );
                }
                QuoteLineKind::Addon => {
                    let _ = writeln!(
                        parts_rows,
                        "<tr class=\"addon-row\"><td class=\"num\">{}</td><td class=\"addon-indent\">&rdsh; {}</td><td></td><td></td><td>{}</td><td class=\"num\">{}</td><td class=\"num\">{}</td><td></td></tr>",
                        line.qty,
                        escape_html(&line.name),
                        escape_html(&line.finishing_label),
                        format_money_1dp(line.unit_price),
                        format_money_1dp(line.line_total),
                    );
                }
            }
        }
        let addons_row_html = if self.addons_total_cost > 0.005 {
            format!(
                "<tr><td class=\"lbl\">Add-ons:</td><td class=\"handling-val\" colspan=\"2\">{}</td><td class=\"cur\">{cur}</td></tr>",
                format_money_1dp(self.addons_total_cost)
            )
        } else {
            String::new()
        };
        let total_inserts_row_html = if self.total_inserts > 0 {
            format!(
                "<tr><td class=\"lbl\" colspan=\"3\">Total Inserts:</td><td class=\"num\">{}</td></tr>",
                self.total_inserts
            )
        } else {
            String::new()
        };
        let procurement_html = if self.insert_procurement.is_empty() {
            String::new()
        } else {
            let items: Vec<String> = self
                .insert_procurement
                .iter()
                .map(|(thread, qty)| format!("<strong>{qty}&times; {}</strong>", escape_html(thread)))
                .collect();
            format!(
                "<p style=\"font-size:9pt;margin:8px 0;\">Hardware Procurement (<strong>{} total inserts</strong>): {}</p>",
                self.total_inserts,
                items.join(" &nbsp;|&nbsp; ")
            )
        };
        let parts_table_total: f64 = self.quote_lines.iter().map(|l| l.line_total).sum();
        let pp_breakdown_html = if self.post_process_breakdown.is_empty() {
            String::new()
        } else {
            let mut pp_rows = String::new();
            let mut pp_cost_sum = 0.0_f64;
            let mut pp_quoted_sum = 0.0_f64;
            for row in &self.post_process_breakdown {
                pp_cost_sum += row.cost;
                pp_quoted_sum += row.quoted_price;
                let _ = writeln!(
                    pp_rows,
                    "<tr><td>{}</td><td class=\"num\">{}</td><td class=\"num\">{}</td><td class=\"num\">{}</td></tr>",
                    escape_html(&row.label),
                    row.part_qty,
                    format_money_1dp(row.cost),
                    format_money_1dp(row.quoted_price),
                );
            }
            format!(
                "<div class=\"pp-breakdown\">\n\
                   <h3>Post-Processing Price Breakdown</h3>\n\
                   <table class=\"parts-tbl pp-tbl\">\n\
                     <thead><tr><th>Post-Process</th><th class=\"num\">Parts</th><th class=\"num\">Base Cost ({cur})</th><th class=\"num\">Quoted Price ({cur})</th></tr></thead>\n\
                     <tbody>{pp_rows}</tbody>\n\
                     <tfoot><tr><td colspan=\"2\">Total Post-Processing</td><td class=\"num\">{}</td><td class=\"num\">{} {cur}</td></tr></tfoot>\n\
                   </table>\n\
                 </div>",
                format_money_1dp(pp_cost_sum),
                format_money_1dp(pp_quoted_sum),
            )
        };
        let parts_appendix_html = if self.quote_lines.is_empty() {
            String::new()
        } else {
            let n = self.included_parts.len();
            let oob = self.excluded_oob_count;
            let total_str = format_money_1dp(parts_table_total);
            format!(
                "<section class=\"parts-appendix\">\n\
                   <h2>Included Parts &amp; Post-Processing ({n} inside machine, {oob} excluded out-of-bounds)</h2>\n\
                   {procurement_html}\n\
                   <table class=\"parts-tbl\">\n\
                     <thead><tr><th class=\"num\">Qty</th><th>Part</th><th class=\"num\">Dimensions (mm)</th><th class=\"num\">Volume (cm&sup3;)</th><th>Finishing / Inserts</th><th class=\"num\">Unit ({cur})</th><th class=\"num\">Total ({cur})</th><th>Mesh</th></tr></thead>\n\
                     <tbody>{parts_rows}</tbody>\n\
                     <tfoot><tr><td class=\"num\">{n}</td><td colspan=\"5\">Parts &amp; Post-Processing Total</td><td class=\"num\">{total_str} {cur}</td><td></td></tr></tfoot>\n\
                   </table>\n\
                   {pp_breakdown_html}\n\
                 </section>"
            )
        };

        format!(
            "<!DOCTYPE html>\n\
<html lang=\"en\">\n\
<head>\n\
<meta charset=\"utf-8\">\n\
<title>SLS Quote &mdash; {machine}</title>\n\
<style>\n\
  @page {{ size: A4 portrait; margin: 12mm; }}\n\
  * {{ box-sizing: border-box; }}\n\
  html, body {{\n\
    margin: 0; padding: 0; background: #ffffff; color: #111827;\n\
    font-family: Arial, \"Segoe UI\", -apple-system, sans-serif;\n\
    font-size: 10.5pt; line-height: 1.35;\n\
    -webkit-print-color-adjust: exact; print-color-adjust: exact;\n\
  }}\n\
  .toolbar {{\n\
    position: sticky; top: 0; z-index: 10;\n\
    display: flex; align-items: center; gap: 10px;\n\
    padding: 8px 16px; background: #f8fafc; border-bottom: 1px solid #cbd5e1;\n\
    font-size: 13px;\n\
  }}\n\
  .tb-btn {{\n\
    appearance: none; border: 1px solid #2563eb; background: #2563eb; color: #fff;\n\
    border-radius: 5px; padding: 6px 14px; font-weight: 600; cursor: pointer;\n\
  }}\n\
  .tb-btn:hover {{ background: #1d4ed8; }}\n\
  .page {{\n\
    max-width: 190mm; margin: 0 auto; padding: 8mm 4mm;\n\
  }}\n\
  .brand-row {{ margin-bottom: 10px; }}\n\
  .brand-logo {{ max-height: 46px; max-width: 180px; object-fit: contain; display: block; }}\n\
  .brand-text {{ font-size: 18pt; font-weight: 800; letter-spacing: 0.02em; color: #374151; }}\n\
  .date-row {{\n\
    display: flex; justify-content: space-between; align-items: baseline;\n\
    font-size: 9pt; color: #111827; margin-bottom: 10px;\n\
  }}\n\
  .summary-wrap {{\n\
    display: grid; grid-template-columns: 1fr 1fr;\n\
    border-collapse: collapse; margin-bottom: 18px;\n\
  }}\n\
  .summary-left {{\n\
    border-right: 1px solid #111827; padding-right: 8px;\n\
  }}\n\
  .summary-right {{ padding-left: 10px; }}\n\
  table.meta-tbl, table.cost-tbl {{\n\
    width: 100%; border-collapse: collapse; font-size: 10.5pt;\n\
  }}\n\
  table.meta-tbl th, table.cost-tbl th {{\n\
    font-weight: 400; text-align: center; padding: 3px 4px;\n\
    border-bottom: 1px solid #111827;\n\
  }}\n\
  table.meta-tbl td {{\n\
    padding: 5px 4px; border-bottom: 0.8px solid #111827;\n\
    font-variant-numeric: tabular-nums;\n\
  }}\n\
  table.meta-tbl td.num {{ text-align: right; }}\n\
  table.meta-tbl td.lbl {{ text-align: left; white-space: nowrap; }}\n\
  table.cost-tbl td {{\n\
    padding: 4px 5px; font-variant-numeric: tabular-nums;\n\
  }}\n\
  table.cost-tbl td.lbl {{ text-align: left; white-space: nowrap; }}\n\
  table.cost-tbl td.num {{ text-align: right; }}\n\
  table.cost-tbl td.cur {{ text-align: right; width: 32px; padding-left: 8px; }}\n\
  table.cost-tbl td.build-col {{ border-right: 0.8px solid #111827; padding-right: 8px; }}\n\
  table.cost-tbl th.build-col {{ border-right: 0.8px solid #111827; }}\n\
  table.cost-tbl td.handling-val {{ text-align: center; }}\n\
  .views-grid {{\n\
    display: grid; grid-template-columns: 1.85fr 1fr; gap: 10px;\n\
    align-items: center; margin-top: 10px;\n\
  }}\n\
  .views-left {{ display: flex; justify-content: center; align-items: center; }}\n\
  .views-right {{ display: flex; flex-direction: column; gap: 8px; align-items: center; }}\n\
  .view-iso {{ width: 100%; max-height: 120mm; object-fit: contain; display: block; }}\n\
  .view-ortho {{ width: 100%; max-height: 38mm; object-fit: contain; display: block; }}\n\
  .parts-appendix {{ margin-top: 18px; page-break-before: always; break-before: page; }}\n\
  .parts-appendix h2 {{ font-size: 11pt; margin: 0 0 8px 0; border-bottom: 1px solid #cbd5e1; padding-bottom: 4px; }}\n\
  .parts-appendix h3 {{ font-size: 10pt; margin: 14px 0 6px 0; color: #1f2937; }}\n\
  table.parts-tbl {{ width: 100%; border-collapse: collapse; font-size: 9pt; }}\n\
  table.parts-tbl thead {{ display: table-header-group; }}\n\
  table.parts-tbl tr {{ break-inside: avoid; page-break-inside: avoid; }}\n\
  table.parts-tbl th, table.parts-tbl td {{ border: 1px solid #d1d5db; padding: 4px 7px; text-align: left; }}\n\
  table.parts-tbl th {{ background: #f8fafc; }}\n\
  table.parts-tbl th.num, table.parts-tbl td.num {{ text-align: right; font-variant-numeric: tabular-nums; }}\n\
  table.parts-tbl tr.addon-row {{ color: #4b5563; background: #f9fafb; }}\n\
  table.parts-tbl td.addon-indent {{ padding-left: 18px; }}\n\
  table.parts-tbl tfoot td {{ font-weight: 700; background: #f1f5f9; border-top: 1.5px solid #94a3b8; }}\n\
  .pp-breakdown {{ margin-top: 12px; break-inside: avoid; page-break-inside: avoid; }}\n\
  table.pp-tbl {{ max-width: 135mm; }}\n\
  @media print {{\n\
    .no-print {{ display: none !important; }}\n\
    .page {{ max-width: none; padding: 0; }}\n\
  }}\n\
</style>\n\
</head>\n\
<body>\n\
  <div class=\"toolbar no-print\">\n\
    <span><strong>SLS Quote Sheet</strong> &mdash; {machine} ({mat_code})</span>\n\
    <button type=\"button\" class=\"tb-btn\" style=\"margin-left:auto\" onclick=\"window.print()\">Print / Save PDF</button>\n\
  </div>\n\
  <main class=\"page\">\n\
    <div class=\"brand-row\">{header_brand}</div>\n\
    <div class=\"date-row\">\n\
      <span>Report creation date:</span>\n\
      <span>{created_at}</span>\n\
    </div>\n\
    <section class=\"summary-wrap\">\n\
      <div class=\"summary-left\">\n\
        <table class=\"meta-tbl\">\n\
          <thead><tr><th></th><th>X</th><th>Y</th><th>Z</th></tr></thead>\n\
          <tbody>\n\
            <tr><td class=\"lbl\">Outbox Size:</td><td class=\"num\">{ox:.1}</td><td class=\"num\">{oy:.1}</td><td class=\"num\">{oz:.3}</td></tr>\n\
            <tr><td class=\"lbl\" colspan=\"3\">Parts on Platform:</td><td class=\"num\">{n}</td></tr>\n\
            <tr><td class=\"lbl\" colspan=\"2\">Platform Density:</td><td class=\"num\" colspan=\"2\">{dens:.2}</td></tr>\n\
            <tr><td class=\"lbl\">Machine:</td><td class=\"num\" colspan=\"3\">{machine}</td></tr>\n\
            <tr><td class=\"lbl\">Material:</td><td>{mat_code}</td><td class=\"num\">{weight:.2}</td><td class=\"num\">Kg</td></tr>\n\
            {total_inserts_row_html}\n\
          </tbody>\n\
        </table>\n\
      </div>\n\
      <div class=\"summary-right\">\n\
        <table class=\"cost-tbl\">\n\
          <thead><tr><th></th><th class=\"build-col\">Build:</th><th>Parts:</th><th></th></tr></thead>\n\
          <tbody>\n\
            <tr><td class=\"lbl\">Handling:</td><td class=\"handling-val\" colspan=\"2\">{handling}</td><td class=\"cur\">{cur}</td></tr>\n\
            <tr><td class=\"lbl\">Printing:</td><td class=\"num build-col\">{print_b}</td><td class=\"num\">{print_p}</td><td class=\"cur\">{cur}</td></tr>\n\
            <tr><td class=\"lbl\">Material:</td><td class=\"num build-col\">{mat_b}</td><td class=\"num\">{mat_p}</td><td class=\"cur\">{cur}</td></tr>\n\
            {addons_row_html}\n\
            <tr><td class=\"lbl\">Total:</td><td class=\"num build-col\">{tot_b}</td><td class=\"num\">{tot_p}</td><td class=\"cur\">{cur}</td></tr>\n\
            <tr><td class=\"lbl\">Margin:</td><td class=\"num build-col\">{mar_b}</td><td class=\"num\">{mar_p}</td><td class=\"cur\">{cur}</td></tr>\n\
            <tr><td class=\"lbl\">Part:</td><td></td><td class=\"num\">{per_part}</td><td class=\"cur\">{cur}</td></tr>\n\
          </tbody>\n\
        </table>\n\
      </div>\n\
    </section>\n\
    {views_html}\n\
    {parts_appendix_html}\n\
  </main>\n\
</body>\n\
</html>\n",
            machine = escape_html(&self.machine_name),
            mat_code = escape_html(self.material.short_code),
            header_brand = header_brand,
            created_at = escape_html(&self.created_at),
            ox = self.outbox_mm[0],
            oy = self.outbox_mm[1],
            oz = self.outbox_mm[2],
            n = self.included_parts.len(),
            dens = self.platform_density_pct,
            weight = self.platform_weight_kg,
            total_inserts_row_html = total_inserts_row_html,
            handling = format_money_1dp(self.handling_cost),
            print_b = format_money_1dp(self.printing_build_cost),
            print_p = format_money_1dp(self.printing_parts_cost),
            mat_b = format_money_1dp(self.material_build_cost),
            mat_p = format_money_1dp(self.material_parts_cost),
            addons_row_html = addons_row_html,
            tot_b = format_money_1dp(self.total_build_cost),
            tot_p = format_money_1dp(self.total_parts_cost),
            mar_b = format_money_1dp(self.margin_build_price),
            mar_p = format_money_1dp(self.margin_parts_price),
            per_part = format_money_1dp(self.per_part_price),
            cur = cur,
            views_html = views_html,
            parts_appendix_html = parts_appendix_html,
        )
    }

    /// Render a CSV build summary and consolidated part table.
    pub fn to_csv(&self) -> String {
        let mut out = format!(
            "Created At,{}\nMachine,{}\nMaterial,{}\nCurrency,{}\nParts Inside Machine,{}\nExcluded Out-of-Bounds,{}\nOutbox X (mm),{:.2}\nOutbox Y (mm),{:.2}\nOutbox Z (mm),{:.3}\nTotal Volume (cm3),{:.3}\nPlatform Density (%),{:.2}\nPlatform Weight (kg),{:.3}\nEst Build Time (h),{:.2}\nHandling,{:.2}\nPrinting Build,{:.2}\nPrinting Parts,{:.2}\nMaterial Build,{:.2}\nMaterial Parts,{:.2}\nFinishing Cost,{:.2}\nInserts Cost,{:.2}\nTotal Inserts,{}\nTotal Build,{:.2}\nTotal Parts,{:.2}\nMargin Build,{:.2}\nMargin Parts,{:.2}\nPer Part Price,{:.2}\n\nQty,Line Type,Part,Size X (mm),Size Y (mm),Size Z (mm),Volume (cm3),Area (cm2),Finishing / Inserts,Add-ons Cost,Unit Price,Line Total,Manifold\n",
            csv_cell(&self.created_at),
            csv_cell(&self.machine_name),
            csv_cell(self.material.name),
            csv_cell(&self.config.currency_code),
            self.included_parts.len(),
            self.excluded_oob_count,
            self.outbox_mm[0],
            self.outbox_mm[1],
            self.outbox_mm[2],
            self.total_part_volume_cm3,
            self.platform_density_pct,
            self.platform_weight_kg,
            self.est_build_hours,
            self.handling_cost,
            self.printing_build_cost,
            self.printing_parts_cost,
            self.material_build_cost,
            self.material_parts_cost,
            self.finishing_total_cost,
            self.inserts_total_cost,
            self.total_inserts,
            self.total_build_cost,
            self.total_parts_cost,
            self.margin_build_price,
            self.margin_parts_price,
            self.per_part_price,
        );
        for line in &self.quote_lines {
            match line.kind {
                QuoteLineKind::Part => {
                    let _ = writeln!(
                        out,
                        "{},Part,{},{:.2},{:.2},{:.2},{:.3},{:.3},{},{:.2},{:.2},{:.2},{}",
                        line.qty,
                        csv_cell(&line.name),
                        line.size_mm[0],
                        line.size_mm[1],
                        line.size_mm[2],
                        line.volume_cm3,
                        line.area_cm2,
                        csv_cell(&line.finishing_label),
                        line.addons_cost,
                        line.unit_price,
                        line.line_total,
                        if line.is_manifold { "OK" } else { "Error" },
                    );
                }
                QuoteLineKind::Addon => {
                    let _ = writeln!(
                        out,
                        "{},Option,{},,,,,,{},{:.2},{:.2},{:.2},",
                        line.qty,
                        csv_cell(&line.name),
                        csv_cell(&line.finishing_label),
                        line.addons_cost,
                        line.unit_price,
                        line.line_total,
                    );
                }
            }
        }
        if !self.post_process_breakdown.is_empty() {
            out.push_str("\nPost-Process,Parts,Base Cost,Quoted Price\n");
            for row in &self.post_process_breakdown {
                let _ = writeln!(
                    out,
                    "{},{},{:.2},{:.2}",
                    csv_cell(&row.label),
                    row.part_qty,
                    row.cost,
                    row.quoted_price,
                );
            }
        }
        out
    }
}

/// Enumerate individual pre-margin finishing & insert add-on items `(label, cost_per_part, is_insert)`
/// for one part with surface area `area_cm2`.
pub fn compute_part_addon_items(
    area_cm2: f64,
    quoting: &PartQuotingParams,
    cfg: &QuotingConfig,
) -> Vec<(String, f64, bool)> {
    let area = if area_cm2.is_finite() { area_cm2.max(0.0) } else { 0.0 };
    let mut items = Vec::new();
    if quoting.amt_blast {
        items.push((
            "AMT BLAST".to_owned(),
            cfg.amt_base_fee + area * cfg.amt_area_rate,
            false,
        ));
    }
    if quoting.dye_dipping {
        let color = quoting.dye_color.trim();
        let label = if color.is_empty() {
            "Dye Dip".to_owned()
        } else {
            format!("Dye: {color}")
        };
        items.push((label, cfg.dye_base_fee + area * cfg.dye_area_rate, false));
    }
    if quoting.paint_coating {
        let spec = quoting.paint_spec.trim();
        let label = if spec.is_empty() {
            "Paint/UV".to_owned()
        } else {
            format!("Paint: {spec}")
        };
        items.push((label, cfg.paint_base_fee + area * cfg.paint_area_rate, false));
    }
    for ins in &quoting.inserts {
        if ins.qty_per_part > 0 {
            let thread = ins.thread.trim();
            let label = if thread.is_empty() { "Insert" } else { thread };
            items.push((
                format!("{}x {label}", ins.qty_per_part),
                ins.cost_per_part(),
                true,
            ));
        }
    }
    items
}

/// Compute `(finishing_cost, inserts_cost)` for one part instance with surface area `area_cm2`.
pub fn compute_part_addons_cost(
    area_cm2: f64,
    quoting: &PartQuotingParams,
    cfg: &QuotingConfig,
) -> (f64, f64) {
    let mut finishing = 0.0;
    let mut inserts = 0.0;
    for (_, cost, is_insert) in compute_part_addon_items(area_cm2, quoting, cfg) {
        if is_insert {
            inserts += cost;
        } else {
            finishing += cost;
        }
    }
    (finishing, inserts)
}

/// Pure pricing calculation outputs (separated so formulas can be unit-tested directly).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PentahoPricing {
    pub cake_volume_cm3: f64,
    pub parts_bbox_volume_cm3: f64,
    pub platform_weight_kg: f64,
    pub platform_density_pct: f64,
    pub part_bbox_density_pct: f64,
    pub footprint_ratio: f64,
    pub est_build_hours: f64,
    pub handling_cost: f64,
    pub printing_build_cost: f64,
    pub printing_parts_cost: f64,
    pub material_build_cost: f64,
    pub material_parts_cost: f64,
    pub total_build_cost: f64,
    pub total_parts_cost: f64,
    pub margin_build_price: f64,
    pub margin_parts_price: f64,
    pub per_part_price: f64,
}

/// Compute each part group's pre-margin base cost per instance by allocating platform cost
/// pools according to their SLS physical drivers:
/// - `handling_cost`: fixed equal share per part (`1 / N`)
/// - `material_parts_cost`: weighted by effective powder mass `(bbox - vol) * bulk + vol * sintered`
/// - `printing_parts_cost`: weighted by bounding-box cake volume (`dx * dy * dz`)
///
/// Falls back cleanly to equal `1 / N` weighting for degenerate/zero-volume groups.
pub fn allocate_part_base_unit_costs(
    groups: &[(usize, [f32; 3], f64)],
    handling_cost: f64,
    material_parts_cost: f64,
    printing_parts_cost: f64,
    material: SlsMaterial,
) -> Vec<f64> {
    let total_qty: usize = groups.iter().map(|&(q, _, _)| q).sum();
    if total_qty == 0 {
        return vec![0.0; groups.len()];
    }
    let total_qty_f = total_qty as f64;
    let handling_per_part = if handling_cost.is_finite() {
        handling_cost / total_qty_f
    } else {
        0.0
    };

    let mut bbox_weights = Vec::with_capacity(groups.len());
    let mut mat_weights = Vec::with_capacity(groups.len());
    let mut sum_bbox = 0.0_f64;
    let mut sum_mat = 0.0_f64;

    for &(qty, size_mm, volume_cm3) in groups {
        let dx = if size_mm[0].is_finite() {
            f64::from(size_mm[0]).max(0.0)
        } else {
            0.0
        };
        let dy = if size_mm[1].is_finite() {
            f64::from(size_mm[1]).max(0.0)
        } else {
            0.0
        };
        let dz = if size_mm[2].is_finite() {
            f64::from(size_mm[2]).max(0.0)
        } else {
            0.0
        };
        let bbox_cm3 = (dx * dy * dz) / 1_000.0;
        let vol_cm3 = if volume_cm3.is_finite() {
            volume_cm3.max(0.0)
        } else {
            0.0
        };
        let unsintered_cm3 = (bbox_cm3 - vol_cm3).max(0.0);
        let mat_weight =
            unsintered_cm3 * material.bulk_density_g_cm3 + vol_cm3 * material.sintered_density_g_cm3;

        bbox_weights.push(bbox_cm3);
        mat_weights.push(mat_weight);
        let qf = qty as f64;
        sum_bbox += bbox_cm3 * qf;
        sum_mat += mat_weight * qf;
    }

    let safe_mat_pool = if material_parts_cost.is_finite() {
        material_parts_cost
    } else {
        0.0
    };
    let safe_print_pool = if printing_parts_cost.is_finite() {
        printing_parts_cost
    } else {
        0.0
    };

    (0..groups.len())
        .map(|i| {
            let mat_share = if sum_mat > 1e-9 {
                safe_mat_pool * (mat_weights[i] / sum_mat)
            } else {
                safe_mat_pool / total_qty_f
            };
            let print_share = if sum_bbox > 1e-9 {
                safe_print_pool * (bbox_weights[i] / sum_bbox)
            } else {
                safe_print_pool / total_qty_f
            };
            handling_per_part + mat_share + print_share
        })
        .collect()
}

/// Evaluate the Pentaho `.prpt` dual-column (`Build` vs. `Parts`) pricing model.
pub fn compute_pentaho_pricing(
    part_count: usize,
    outbox_mm: [f64; 3],
    total_part_volume_cm3: f64,
    bed_xy_mm: [f64; 2],
    material: SlsMaterial,
    cfg: &QuotingConfig,
) -> PentahoPricing {
    if part_count == 0 {
        return PentahoPricing {
            cake_volume_cm3: 0.0,
            parts_bbox_volume_cm3: 0.0,
            platform_weight_kg: 0.0,
            platform_density_pct: 0.0,
            part_bbox_density_pct: 0.0,
            footprint_ratio: 0.0,
            est_build_hours: 0.0,
            handling_cost: 0.0,
            printing_build_cost: 0.0,
            printing_parts_cost: 0.0,
            material_build_cost: 0.0,
            material_parts_cost: 0.0,
            total_build_cost: 0.0,
            total_parts_cost: 0.0,
            margin_build_price: 0.0,
            margin_parts_price: 0.0,
            per_part_price: 0.0,
        };
    }

    let bed_area_mm2 = (bed_xy_mm[0] * bed_xy_mm[1]).max(1.0);
    let outbox_z = outbox_mm[2].max(0.0);
    let m_bb_liters = (bed_area_mm2 * outbox_z) / 1_000_000.0;
    let p_bb_liters = (outbox_mm[0].max(0.0) * outbox_mm[1].max(0.0) * outbox_z) / 1_000_000.0;
    let v_parts_liters = total_part_volume_cm3.max(0.0) / 1_000.0;

    let platform_density_pct = if m_bb_liters > 1e-9 {
        (v_parts_liters / m_bb_liters) * 100.0
    } else {
        0.0
    };
    let part_bbox_density_pct = if p_bb_liters > 1e-9 {
        (v_parts_liters / p_bb_liters) * 100.0
    } else {
        0.0
    };

    // Pillow volume in liters (full bed XY * pillow Z).
    let pillow_liters = (bed_area_mm2 * cfg.pillow_z_mm.max(0.0)) / 1_000_000.0;
    let unsintered_bed_liters = (m_bb_liters - v_parts_liters).max(0.0);
    let platform_weight_kg = (pillow_liters + unsintered_bed_liters) * material.bulk_density_g_cm3
        + v_parts_liters * material.sintered_density_g_cm3;

    let unsintered_pbb_liters = (p_bb_liters - v_parts_liters).max(0.0);
    let parts_weight_kg = unsintered_pbb_liters * material.bulk_density_g_cm3
        + v_parts_liters * material.sintered_density_g_cm3;

    // Handling: MAX(min_per_part, FIXED(coeff * MIN(cap, N)^exp, 1)) * N
    let capped_n = part_count.min(cfg.handling_cap_qty.max(1)) as f64;
    let raw_per_part = cfg.handling_coeff * capped_n.powf(cfg.handling_exp);
    let rounded_per_part = (raw_per_part * 10.0).round() / 10.0;
    let handling_cost = rounded_per_part.max(cfg.handling_min_per_part) * (part_count as f64);

    // Build time: FIXED((Z / 10) / (rate / 10), 1) + setup_hrs
    let t_build_raw = outbox_z / cfg.build_rate_mm_per_hr.max(0.5);
    let t_build_rounded = (t_build_raw * 10.0).round() / 10.0;
    let est_build_hours = t_build_rounded + cfg.setup_hrs.max(0.0);

    let printing_build_cost = est_build_hours * cfg.machine_cost_per_hr;
    let footprint_ratio = ((outbox_mm[0].max(0.0) * outbox_mm[1].max(0.0)) / bed_area_mm2).clamp(0.0, 1.0);
    let printing_parts_cost = printing_build_cost * footprint_ratio;

    let material_build_cost = platform_weight_kg * material.recovery_rate * material.powder_price_per_kg;
    let material_parts_cost = parts_weight_kg * material.recovery_rate * material.powder_price_per_kg;

    let total_build_cost = handling_cost + printing_build_cost + material_build_cost;
    let total_parts_cost = handling_cost + printing_parts_cost + material_parts_cost;

    let margin_build_price = total_build_cost * cfg.build_margin;
    let margin_parts_price = total_parts_cost * cfg.part_margin;
    let per_part_price = (margin_parts_price / (part_count as f64)).max(cfg.part_min_price);

    PentahoPricing {
        cake_volume_cm3: m_bb_liters * 1_000.0,
        parts_bbox_volume_cm3: p_bb_liters * 1_000.0,
        platform_weight_kg,
        platform_density_pct,
        part_bbox_density_pct,
        footprint_ratio,
        est_build_hours,
        handling_cost,
        printing_build_cost,
        printing_parts_cost,
        material_build_cost,
        material_parts_cost,
        total_build_cost,
        total_parts_cost,
        margin_build_price,
        margin_parts_price,
        per_part_price,
    }
}

/// Format a number to 1 decimal place with comma thousands separators (e.g. `1,581.4`).
pub fn format_money_1dp(val: f64) -> String {
    let v = if val.is_finite() { val } else { 0.0 };
    let neg = v < 0.0;
    let abs = v.abs();
    let s = format!("{abs:.1}");
    let Some((int_part, frac_part)) = s.split_once('.') else {
        return s;
    };
    let mut grouped = String::with_capacity(int_part.len() + int_part.len() / 3 + 4);
    if neg {
        grouped.push('-');
    }
    for (i, ch) in int_part.chars().enumerate() {
        let rem = int_part.len() - i;
        if i > 0 && rem.is_multiple_of(3) {
            grouped.push(',');
        }
        grouped.push(ch);
    }
    grouped.push('.');
    grouped.push_str(frac_part);
    grouped
}

/// Return current UTC wall-clock timestamp formatted as `YYYY-MM-DD HH:MM`.
pub fn current_timestamp_string() -> String {
    match std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH) {
        Ok(d) => format_utc_timestamp(d.as_secs()),
        Err(_) => "2026-01-01 00:00".to_owned(),
    }
}

/// Convert Unix epoch seconds to UTC `YYYY-MM-DD HH:MM` (Howard Hinnant civil-from-days).
pub fn format_utc_timestamp(epoch_secs: u64) -> String {
    let days = (epoch_secs / 86_400) as i64;
    let secs_of_day = epoch_secs % 86_400;
    let hour = secs_of_day / 3_600;
    let minute = (secs_of_day % 3_600) / 60;

    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = if m <= 2 { y + 1 } else { y };
    format!("{year:04}-{m:02}-{d:02} {hour:02}:{minute:02}")
}

fn img_or_placeholder(png: &[u8], alt: &str, class: &str) -> String {
    if png.is_empty() {
        String::new()
    } else {
        let b64 = encode_base64(png);
        format!(
            "<img class=\"{class}\" src=\"data:image/png;base64,{b64}\" alt=\"{}\">",
            escape_html(alt)
        )
    }
}

fn escape_html(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

fn csv_cell(s: &str) -> String {
    if s.contains([',', '"', '\n']) {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::TriMesh;
    use std::sync::Arc;

    fn unit_cube_mesh() -> Arc<TriMesh> {
        let positions = vec![
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 10.0, 0.0],
            [0.0, 10.0, 0.0],
            [0.0, 0.0, 10.0],
            [10.0, 0.0, 10.0],
            [10.0, 10.0, 10.0],
            [0.0, 10.0, 10.0],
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
    fn pentaho_sample_pdf_math_matches_reference() {
        // Reproduces tools/quoting_editor/sample.pdf:
        // Formiga P110 (250x200), PA2200, 10 parts, Outbox 118.7 x 194.5 x 34.0 mm, Density 12.73%
        let cfg = QuotingConfig::default();
        let mat = *material_by_id("pa2200");
        let v_parts_cm3 = 0.1273 * (250.0 * 200.0 * 34.0 / 1000.0); // 216.41 cm³
        let p = compute_pentaho_pricing(
            10,
            [118.7, 194.5, 34.0],
            v_parts_cm3,
            [250.0, 200.0],
            mat,
            &cfg,
        );

        assert!((p.platform_density_pct - 12.73).abs() < 0.02);
        assert!((p.handling_cost - 659.0).abs() < 0.1);
        assert!((p.printing_build_cost - 820.0).abs() < 0.1);
        assert!((p.printing_parts_cost - 378.7).abs() < 0.5);
        assert!((p.platform_weight_kg - 0.91).abs() < 0.05);
        assert!((p.material_build_cost - 103.9).abs() < 3.0);
        assert!((p.total_build_cost - (p.handling_cost + p.printing_build_cost + p.material_build_cost)).abs() < 1e-6);
        assert!((p.margin_build_price - p.total_build_cost * 1.2).abs() < 1e-6);
        assert!((p.margin_parts_price - p.total_parts_cost * 1.3).abs() < 1e-6);
        assert!((p.per_part_price - (p.margin_parts_price / 10.0)).abs() < 1e-6);
    }

    #[test]
    fn report_excludes_out_of_bounds_parts_and_uses_material() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        job.material_id = "fs3300".to_owned();
        let pid = job.add_part("Cube", unit_cube_mesh());
        let tr_in = [[1.0, 0.0, 0.0, 20.0], [0.0, 1.0, 0.0, 20.0], [0.0, 0.0, 1.0, 0.0]];
        let tr_out = [[1.0, 0.0, 0.0, 500.0], [0.0, 1.0, 0.0, 20.0], [0.0, 0.0, 1.0, 0.0]];
        job.add_instance(pid, tr_in).expect("in");
        job.add_instance(pid, tr_out).expect("out");

        let rep = BuildReport::generate(&job);
        assert_eq!(rep.included_parts.len(), 1);
        assert_eq!(rep.excluded_oob_count, 1);
        assert_eq!(rep.material.id, "fs3300");
        assert!(rep.margin_build_price > rep.total_build_cost);
        assert!(rep.per_part_price >= rep.config.part_min_price);
        assert!(rep.to_html().contains("FS3300PA"));
        assert!(rep.to_csv().contains("Excluded Out-of-Bounds,1"));
    }

    #[test]
    fn handling_respects_cap_and_min_floor() {
        let cfg = QuotingConfig::default();
        let mat = *material_by_id("pa2200");
        let p_600 = compute_pentaho_pricing(600, [100.0, 100.0, 50.0], 100.0, [250.0, 200.0], mat, &cfg);
        // At cap=500: 200 * 500^-0.482 = 10.01 -> rounded 10.0 -> 600 * 10.0 = 6000.0
        assert!((p_600.handling_cost - 6000.0).abs() < 1.0);
    }

    #[test]
    fn format_money_and_timestamp_work() {
        assert_eq!(format_money_1dp(1581.4), "1,581.4");
        assert_eq!(format_money_1dp(659.0), "659.0");
        assert_eq!(format_money_1dp(140.86), "140.9");
        assert_eq!(format_utc_timestamp(0), "1970-01-01 00:00");
    }

    #[test]
    fn quoting_config_round_trip_serde() {
        let cfg = QuotingConfig {
            company_name: "Hirsh Prototypes".to_owned(),
            logo_png_path: Some("C:/logos/hirsh.png".to_owned()),
            part_margin: 1.35,
            ..QuotingConfig::default()
        };
        let json = serde_json::to_string(&cfg).expect("serialize");
        let parsed: QuotingConfig = serde_json::from_str(&json).expect("deserialize");
        assert_eq!(cfg, parsed);
    }

    #[test]
    fn part_finishing_and_inserts_flow_to_quote_nestc_and_cleaning_sheet() {
        use crate::cleaning_sheet::{CleaningSheet, CleaningSheetConfig, CleaningSheetScope};
        use crate::io::nestc::{read_nestc, write_nestc};
        use crate::model::{PartQuotingParams, ThreadedInsertSpec};
        use std::collections::HashSet;

        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let pid = job.add_part("Enclosure", unit_cube_mesh());
        if let Some(proto) = job.part_mut(pid) {
            proto.quoting = PartQuotingParams {
                amt_blast: true,
                dye_dipping: true,
                dye_color: "Black".to_owned(),
                paint_coating: false,
                paint_spec: String::new(),
                inserts: vec![ThreadedInsertSpec::from_catalog("m3", 4)],
                shop_notes: "Mask boss faces before dye".to_owned(),
            };
        }
        job.add_instance(
            pid,
            [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]],
        )
        .expect("inst1");
        job.add_instance(
            pid,
            [[1.0, 0.0, 0.0, 40.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]],
        )
        .expect("inst2");

        // Round-trip through .nestc archive.
        let buf = write_nestc(&job).expect("write nestc");
        let reloaded = read_nestc(&buf).expect("read nestc");
        let reloaded_proto = reloaded.part(pid).expect("proto");
        assert!(reloaded_proto.quoting.amt_blast);
        assert_eq!(reloaded_proto.quoting.dye_color, "Black");
        assert_eq!(reloaded_proto.quoting.total_inserts_per_part(), 4);

        // Quote report includes finishing + inserts and aggregates procurement across 2 instances.
        let rep = BuildReport::generate(&reloaded);
        assert!(rep.finishing_total_cost > 0.0);
        // 2 instances * 4 M3 inserts * (0.90 + 1.80) = 21.60 ILS
        assert!((rep.inserts_total_cost - 21.60).abs() < 1e-6);
        assert_eq!(rep.total_inserts, 8);
        assert_eq!(rep.insert_procurement, vec![("M3".to_owned(), 8)]);
        let html = rep.to_html();
        assert!(html.contains("Add-ons:"));
        assert!(html.contains("Total Inserts:"));
        assert!(html.contains("8 total inserts"));
        assert!(html.contains("8&times; M3"));
        let csv = rep.to_csv();
        assert!(csv.contains("Total Inserts,8"));
        assert!(csv.contains("AMT BLAST"));
        let pdf = rep.to_pdf().expect("pdf with addons");
        assert!(pdf.starts_with(b"%PDF-"));

        // Cleaning sheet prints finishing badges & shop notes.
        let sheet = CleaningSheet::collect(
            &reloaded,
            &HashSet::new(),
            "Enclosure Batch".to_owned(),
            CleaningSheetConfig {
                scope: CleaningSheetScope::AllVisible,
                ..Default::default()
            },
        );
        let cs_html = sheet.to_html();
        assert!(cs_html.contains("AMT BLAST"));
        assert!(cs_html.contains("Dye: Black"));
        assert!(cs_html.contains("4x M3"));
        assert!(cs_html.contains("Mask boss faces before dye"));
    }

    #[test]
    fn quote_lines_consolidate_instances_and_split_multi_finish_options() {
        use crate::model::{PartQuotingParams, ThreadedInsertSpec};

        let mut job = BuildJob::new(MachineProfile::FormigaP110);

        // Part A: 3 instances, no finishing -> 1 consolidated line (qty 3).
        let p_plain = job.add_part("Bracket", unit_cube_mesh());
        for i in 0..3 {
            job.add_instance(
                p_plain,
                [
                    [1.0, 0.0, 0.0, 10.0 + (i as f32) * 20.0],
                    [0.0, 1.0, 0.0, 10.0],
                    [0.0, 0.0, 1.0, 0.0],
                ],
            )
            .expect("plain inst");
        }

        // Part B: 2 instances, 1 finishing option -> 1 consolidated line (qty 2).
        let p_single = job.add_part("Cap", unit_cube_mesh());
        if let Some(proto) = job.part_mut(p_single) {
            proto.quoting.amt_blast = true;
        }
        for i in 0..2 {
            job.add_instance(
                p_single,
                [
                    [1.0, 0.0, 0.0, 10.0 + (i as f32) * 20.0],
                    [0.0, 1.0, 0.0, 40.0],
                    [0.0, 0.0, 1.0, 0.0],
                ],
            )
            .expect("single inst");
        }

        // Part C: 4 instances, 3 options (AMT BLAST + Dye: Black + 2x M3) -> 1 base line + 3 addon lines (each qty 4).
        let p_multi = job.add_part("Enclosure", unit_cube_mesh());
        if let Some(proto) = job.part_mut(p_multi) {
            proto.quoting = PartQuotingParams {
                amt_blast: true,
                dye_dipping: true,
                dye_color: "Black".to_owned(),
                paint_coating: false,
                paint_spec: String::new(),
                inserts: vec![ThreadedInsertSpec::from_catalog("m3", 2)],
                shop_notes: String::new(),
            };
        }
        for i in 0..4 {
            job.add_instance(
                p_multi,
                [
                    [1.0, 0.0, 0.0, 10.0 + (i as f32) * 20.0],
                    [0.0, 1.0, 0.0, 70.0],
                    [0.0, 0.0, 1.0, 0.0],
                ],
            )
            .expect("multi inst");
        }

        let rep = BuildReport::generate(&job);
        // 9 total instances on platform, consolidated into 1 + (1 + 1) + (1 + 3) = 7 quote lines.
        assert_eq!(rep.included_parts.len(), 9);
        assert_eq!(rep.quote_lines.len(), 7);

        // Part A: Bracket, qty 3, single line.
        assert_eq!(rep.quote_lines[0].kind, QuoteLineKind::Part);
        assert_eq!(rep.quote_lines[0].name, "Bracket");
        assert_eq!(rep.quote_lines[0].qty, 3);
        assert!(rep.quote_lines[0].finishing_label.is_empty());
        assert!(
            (rep.quote_lines[0].line_total - rep.quote_lines[0].unit_price * 3.0).abs() < 1e-9
        );

        // Part B: Cap, qty 2, base line + AMT BLAST add-on line.
        assert_eq!(rep.quote_lines[1].kind, QuoteLineKind::Part);
        assert_eq!(rep.quote_lines[1].name, "Cap");
        assert_eq!(rep.quote_lines[1].qty, 2);
        assert_eq!(rep.quote_lines[1].finishing_label, "Base Print");

        assert_eq!(rep.quote_lines[2].kind, QuoteLineKind::Addon);
        assert_eq!(rep.quote_lines[2].name, "Cap");
        assert_eq!(rep.quote_lines[2].qty, 2);
        assert_eq!(rep.quote_lines[2].finishing_label, "AMT BLAST");
        assert!(rep.quote_lines[2].unit_price > 0.0);
        assert!(
            (rep.quote_lines[2].line_total - rep.quote_lines[2].unit_price * 2.0).abs() < 1e-9
        );

        // Part C: Enclosure, qty 4, base line + 3 split option lines.
        assert_eq!(rep.quote_lines[3].kind, QuoteLineKind::Part);
        assert_eq!(rep.quote_lines[3].name, "Enclosure");
        assert_eq!(rep.quote_lines[3].qty, 4);
        assert_eq!(rep.quote_lines[3].finishing_label, "Base Print");

        let addon_labels: Vec<&str> = rep.quote_lines[4..7]
            .iter()
            .map(|l| {
                assert_eq!(l.kind, QuoteLineKind::Addon);
                assert_eq!(l.name, "Enclosure");
                assert_eq!(l.qty, 4);
                assert!((l.line_total - l.unit_price * 4.0).abs() < 1e-9);
                l.finishing_label.as_str()
            })
            .collect();
        assert_eq!(addon_labels, vec!["AMT BLAST", "Dye: Black", "2x M3"]);

        // Aggregated post-process breakdown combines AMT BLAST across Cap (2) + Enclosure (4) = 6 parts.
        assert_eq!(rep.post_process_breakdown.len(), 3);
        assert_eq!(rep.post_process_breakdown[0].label, "AMT BLAST");
        assert_eq!(rep.post_process_breakdown[0].part_qty, 6);
        assert_eq!(rep.post_process_breakdown[1].label, "Dye: Black");
        assert_eq!(rep.post_process_breakdown[1].part_qty, 4);
        assert_eq!(rep.post_process_breakdown[2].label, "Inserts: M3");
        assert_eq!(rep.post_process_breakdown[2].part_qty, 4);

        // HTML prints parts table (no `no-print` class on `.parts-appendix`) and post-process breakdown.
        let html = rep.to_html();
        assert!(!html.contains("parts-appendix no-print"));
        assert!(html.contains("<section class=\"parts-appendix\">"));
        assert!(html.contains("<th class=\"num\">Qty</th>"));
        assert!(html.contains("class=\"addon-row\""));
        assert!(html.contains("Base Print"));
        assert!(html.contains("Dye: Black"));
        assert!(html.contains("Post-Processing Price Breakdown"));
        assert!(html.contains("Inserts: M3"));

        let csv = rep.to_csv();
        assert!(csv.contains("Qty,Line Type,Part,"));
        assert!(csv.contains("3,Part,Bracket,"));
        assert!(csv.contains("2,Part,Cap,"));
        assert!(csv.contains("2,Option,Cap,,,,,,AMT BLAST,"));
        assert!(csv.contains("4,Part,Enclosure,"));
        assert!(csv.contains("4,Option,Enclosure,,,,,,AMT BLAST,"));
        assert!(csv.contains("4,Option,Enclosure,,,,,,Dye: Black,"));
        assert!(csv.contains("4,Option,Enclosure,,,,,,2x M3,"));
        assert!(csv.contains("Post-Process,Parts,Base Cost,Quoted Price"));
        assert!(csv.contains("AMT BLAST,6,"));
    }

    fn box_mesh(dx: f32, dy: f32, dz: f32) -> Arc<TriMesh> {
        let positions = vec![
            [0.0, 0.0, 0.0],
            [dx, 0.0, 0.0],
            [dx, dy, 0.0],
            [0.0, dy, 0.0],
            [0.0, 0.0, dz],
            [dx, 0.0, dz],
            [dx, dy, dz],
            [0.0, dy, dz],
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
    fn mixed_size_parts_allocate_base_price_proportionally_and_reconcile() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let p_big = job.add_part("Housing", box_mesh(80.0, 80.0, 60.0));
        let p_small = job.add_part("Clip", box_mesh(10.0, 10.0, 10.0));

        job.add_instance(
            p_big,
            [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]],
        )
        .expect("big");
        for i in 0..4 {
            job.add_instance(
                p_small,
                [
                    [1.0, 0.0, 0.0, 110.0 + (i as f32) * 20.0],
                    [0.0, 1.0, 0.0, 10.0],
                    [0.0, 0.0, 1.0, 0.0],
                ],
            )
            .expect("small");
        }

        let rep = BuildReport::generate(&job);
        assert_eq!(rep.quote_lines.len(), 2);
        let big_line = &rep.quote_lines[0];
        let small_line = &rep.quote_lines[1];
        assert_eq!(big_line.name, "Housing");
        assert_eq!(small_line.name, "Clip");

        // Housing (384 cm3) must be substantially more expensive than a tiny 1 cm3 clip.
        assert!(
            big_line.unit_price > small_line.unit_price * 2.5,
            "expected Housing ({:.2}) >> Clip ({:.2})",
            big_line.unit_price,
            small_line.unit_price
        );

        // Because neither part hits the 30 ILS floor (N=5 handling alone > 30 ILS),
        // the sum of Parts Table line totals must reconcile exactly with Page 1 margin_parts_price.
        let table_total: f64 = rep.quote_lines.iter().map(|l| l.line_total).sum();
        assert!(
            (table_total - rep.margin_parts_price).abs() < 1e-6,
            "table_total={table_total:.4} vs margin_parts_price={:.4}",
            rep.margin_parts_price
        );
    }

    #[test]
    fn identical_parts_preserve_equal_unit_pricing() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let pid = job.add_part("Bracket", box_mesh(30.0, 30.0, 30.0));
        for i in 0..5 {
            job.add_instance(
                pid,
                [
                    [1.0, 0.0, 0.0, 10.0 + (i as f32) * 40.0],
                    [0.0, 1.0, 0.0, 10.0],
                    [0.0, 0.0, 1.0, 0.0],
                ],
            )
            .expect("inst");
        }

        let rep = BuildReport::generate(&job);
        assert_eq!(rep.quote_lines.len(), 1);
        assert!(
            (rep.quote_lines[0].unit_price - rep.per_part_price).abs() < 1e-6,
            "identical batch should match flat per_part_price"
        );
    }

    #[test]
    fn zero_volume_and_degenerate_parts_fall_back_safely() {
        let mat = *material_by_id("pa2200");
        let costs = allocate_part_base_unit_costs(
            &[(2, [0.0, 0.0, 0.0], 0.0), (2, [f32::NAN, 0.0, 0.0], f64::NAN)],
            100.0,
            80.0,
            120.0,
            mat,
        );
        assert_eq!(costs.len(), 2);
        // Falls back cleanly to equal 1/4 share: (100 + 80 + 120) / 4 = 75.0
        for &c in &costs {
            assert!(c.is_finite());
            assert!((c - 75.0).abs() < 1e-9);
        }
    }
}
