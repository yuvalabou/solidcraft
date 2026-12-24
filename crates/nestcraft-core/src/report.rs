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
use crate::formula::{FormulaContext, FormulaTemplate};
use crate::manifold;
use crate::model::{
    Aabb, BedMetadata, BuildJob, InsertCatalogItem, MachineProfile, PartQuotingParams,
    default_insert_catalog,
};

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

/// Editable, serializable SLS material entry stored in [`QuotingConfig`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MaterialEntry {
    pub id: String,
    pub short_code: String,
    pub name: String,
    pub bulk_density_g_cm3: f64,
    pub sintered_density_g_cm3: f64,
    pub powder_price_per_kg: f64,
    pub recovery_rate: f64,
    pub enabled: bool,
}

impl Default for MaterialEntry {
    fn default() -> Self {
        Self {
            id: "custom_mat".to_owned(),
            short_code: "CUSTOM".to_owned(),
            name: "Custom SLS Powder".to_owned(),
            bulk_density_g_cm3: 0.45,
            sintered_density_g_cm3: 0.93,
            powder_price_per_kg: 220.0,
            recovery_rate: 0.50,
            enabled: true,
        }
    }
}

impl MaterialEntry {
    /// Convert to a [`SlsMaterial`] snapshot (using static fallback strings if needed).
    pub fn from_static(m: &SlsMaterial) -> Self {
        Self {
            id: m.id.to_owned(),
            short_code: m.short_code.to_owned(),
            name: m.name.to_owned(),
            bulk_density_g_cm3: m.bulk_density_g_cm3,
            sintered_density_g_cm3: m.sintered_density_g_cm3,
            powder_price_per_kg: m.powder_price_per_kg,
            recovery_rate: m.recovery_rate,
            enabled: true,
        }
    }
}

/// Build the default editable material catalog from [`SLS_MATERIALS`].
pub fn default_materials() -> Vec<MaterialEntry> {
    SLS_MATERIALS.iter().map(MaterialEntry::from_static).collect()
}

/// Editable, serializable per-machine pricing entry stored in [`QuotingConfig`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MachinePricingEntry {
    pub name: String,
    pub pillow_z_mm: f64,
    pub machine_cost_per_hr: f64,
    pub build_rate_mm_per_hr: f64,
    pub setup_hrs: f64,
    pub build_margin: f64,
    pub part_margin: f64,
    pub part_min_price: f64,
}

impl Default for MachinePricingEntry {
    fn default() -> Self {
        let spec = machine_pricing_spec(&MachineProfile::FormigaP110);
        Self {
            name: "Formiga P110".to_owned(),
            pillow_z_mm: spec.pillow_z_mm,
            machine_cost_per_hr: spec.machine_cost_per_hr,
            build_rate_mm_per_hr: spec.build_rate_mm_per_hr,
            setup_hrs: spec.setup_hrs,
            build_margin: spec.build_margin,
            part_margin: spec.part_margin,
            part_min_price: spec.part_min_price,
        }
    }
}

/// Default per-machine pricing presets.
pub fn default_machine_pricings() -> Vec<MachinePricingEntry> {
    let p100 = MachineProfile::custom("Formiga P100", [200.0, 250.0, 330.0]);
    [
        &MachineProfile::FormigaP110,
        &p100,
        &MachineProfile::FarsoonHT403P,
    ]
    .into_iter()
    .map(|m| {
        let spec = machine_pricing_spec(m);
        MachinePricingEntry {
            name: m.name().to_owned(),
            pillow_z_mm: spec.pillow_z_mm,
            machine_cost_per_hr: spec.machine_cost_per_hr,
            build_rate_mm_per_hr: spec.build_rate_mm_per_hr,
            setup_hrs: spec.setup_hrs,
            build_margin: spec.build_margin,
            part_margin: spec.part_margin,
            part_min_price: spec.part_min_price,
        }
    })
    .collect()
}

/// Configurable post-processing / finishing option row in the Quoting Database.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PostProcessOptionConfig {
    pub id: String,
    pub label: String,
    pub enabled: bool,
    pub base_fee: f64,
    pub area_rate: f64,
    #[serde(default)]
    pub volume_rate: f64,
    pub min_fee: f64,
    #[serde(default)]
    pub min_order_price: f64,
    pub formula: FormulaTemplate,
    pub qty_decay_enabled: bool,
}

impl Default for PostProcessOptionConfig {
    fn default() -> Self {
        Self {
            id: "custom".to_owned(),
            label: "Custom Process".to_owned(),
            enabled: true,
            base_fee: 10.0,
            area_rate: 0.10,
            volume_rate: 0.0,
            min_fee: 0.0,
            min_order_price: 0.0,
            formula: FormulaTemplate::Standard,
            qty_decay_enabled: false,
        }
    }
}

/// Default built-in post-processing options (`amt_blast`, `dye_dipping`, `paint_coating`, `laser_marking`).
pub fn default_post_processes() -> Vec<PostProcessOptionConfig> {
    vec![
        PostProcessOptionConfig {
            id: "amt_blast".to_owned(),
            label: "AMT BLAST".to_owned(),
            enabled: true,
            base_fee: 0.0,
            area_rate: 0.0,
            volume_rate: 0.10,
            min_fee: 0.0,
            min_order_price: 80.0,
            formula: FormulaTemplate::Standard,
            qty_decay_enabled: false,
        },
        PostProcessOptionConfig {
            id: "dye_dipping".to_owned(),
            label: "Dye Dipping".to_owned(),
            enabled: true,
            base_fee: 10.0,
            area_rate: 0.08,
            volume_rate: 0.0,
            min_fee: 0.0,
            min_order_price: 0.0,
            formula: FormulaTemplate::Standard,
            qty_decay_enabled: false,
        },
        PostProcessOptionConfig {
            id: "paint_coating".to_owned(),
            label: "Spray Paint / UV Coat".to_owned(),
            enabled: true,
            base_fee: 35.0,
            area_rate: 0.25,
            volume_rate: 0.0,
            min_fee: 0.0,
            min_order_price: 0.0,
            formula: FormulaTemplate::Standard,
            qty_decay_enabled: false,
        },
        PostProcessOptionConfig {
            id: "laser_marking".to_owned(),
            label: "Laser Marking".to_owned(),
            enabled: true,
            base_fee: 15.0,
            area_rate: 0.0,
            volume_rate: 0.0,
            min_fee: 0.0,
            min_order_price: 0.0,
            formula: FormulaTemplate::FlatPerPart,
            qty_decay_enabled: false,
        },
        PostProcessOptionConfig {
            id: "serviceability_tag".to_owned(),
            label: "Serviceability Tag".to_owned(),
            enabled: true,
            base_fee: 0.0,
            area_rate: 0.0,
            volume_rate: 0.0,
            min_fee: 0.0,
            min_order_price: 0.0,
            formula: FormulaTemplate::FlatPerPart,
            qty_decay_enabled: false,
        },
        PostProcessOptionConfig {
            id: "inspections".to_owned(),
            label: "Inspections".to_owned(),
            enabled: true,
            base_fee: 0.0,
            area_rate: 0.0,
            volume_rate: 0.0,
            min_fee: 0.0,
            min_order_price: 0.0,
            // `rate` = price per inspected dimension; `dims` = dimensions to check.
            formula: FormulaTemplate::Custom("base + dims * rate".to_owned()),
            qty_decay_enabled: false,
        },
    ]
}

/// Optional per-finish surcharge multipliers or flat fees for paint finishes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PaintFinishSurcharges {
    pub shiny_surcharge: f64,
    pub semi_gloss_surcharge: f64,
    pub matt_surcharge: f64,
    pub silk_matt_surcharge: f64,
}

impl Default for PaintFinishSurcharges {
    fn default() -> Self {
        Self {
            shiny_surcharge: 0.0,
            semi_gloss_surcharge: 0.0,
            matt_surcharge: 0.0,
            silk_matt_surcharge: 0.0,
        }
    }
}

/// Gradual quantity price decay curve mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum QtyDecayMode {
    /// No quantity discount (always `1.0×`).
    #[default]
    None,
    /// Smooth power-law curve: `max(min_multiplier, min(cap_qty, qty)^power_exp)`.
    PowerLaw,
    /// Smooth exponential decay: `min_multiplier + (1 - min_multiplier) * exp(-exp_rate * (qty - 1))`.
    Exponential,
    /// Stepped quantity break tiers.
    SteppedTiers,
}

impl QtyDecayMode {
    pub const ALL: [Self; 4] = [
        Self::None,
        Self::PowerLaw,
        Self::Exponential,
        Self::SteppedTiers,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            Self::None => "None (1.00×)",
            Self::PowerLaw => "Power-Law (smooth)",
            Self::Exponential => "Exponential (smooth)",
            Self::SteppedTiers => "Stepped Tiers",
        }
    }
}

/// Single quantity break tier for [`QtyDecayMode::SteppedTiers`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct QtyDecayTier {
    pub min_qty: usize,
    pub multiplier: f64,
}

impl Default for QtyDecayTier {
    fn default() -> Self {
        Self {
            min_qty: 10,
            multiplier: 0.90,
        }
    }
}

/// Gradual quantity price decay configuration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct QtyDecayConfig {
    pub mode: QtyDecayMode,
    /// Negative power-law exponent (e.g. `-0.12`).
    pub power_exp: f64,
    /// Exponential decay rate `k` (e.g. `0.025`).
    pub exp_rate: f64,
    /// Minimum multiplier floor (`0.10..=1.0`, e.g. `0.55`).
    pub min_multiplier: f64,
    /// Maximum quantity considered for power-law / exponential decay.
    pub cap_qty: usize,
    /// Quantity break tiers for [`QtyDecayMode::SteppedTiers`].
    pub tiers: Vec<QtyDecayTier>,
}

impl Default for QtyDecayConfig {
    fn default() -> Self {
        Self {
            mode: QtyDecayMode::None,
            power_exp: -0.12,
            exp_rate: 0.025,
            min_multiplier: 0.55,
            cap_qty: 500,
            tiers: vec![
                QtyDecayTier { min_qty: 1, multiplier: 1.00 },
                QtyDecayTier { min_qty: 10, multiplier: 0.92 },
                QtyDecayTier { min_qty: 25, multiplier: 0.85 },
                QtyDecayTier { min_qty: 50, multiplier: 0.78 },
                QtyDecayTier { min_qty: 100, multiplier: 0.70 },
            ],
        }
    }
}

impl QtyDecayConfig {
    /// Compute the multiplier in `[min_multiplier, 1.0]` for `qty`.
    pub fn multiplier_for_qty(&self, qty: usize) -> f64 {
        if qty <= 1 {
            return 1.0;
        }
        let floor = if self.min_multiplier.is_finite() {
            self.min_multiplier.clamp(0.05, 1.0)
        } else {
            0.55
        };
        let cap = self.cap_qty.max(1);
        let q = qty.min(cap) as f64;
        match self.mode {
            QtyDecayMode::None => 1.0,
            QtyDecayMode::PowerLaw => {
                let exp = if self.power_exp.is_finite() {
                    self.power_exp.clamp(-2.0, 0.0)
                } else {
                    -0.12
                };
                q.powf(exp).clamp(floor, 1.0)
            }
            QtyDecayMode::Exponential => {
                let k = if self.exp_rate.is_finite() {
                    self.exp_rate.clamp(0.0, 2.0)
                } else {
                    0.025
                };
                (floor + (1.0 - floor) * (-k * (q - 1.0)).exp()).clamp(floor, 1.0)
            }
            QtyDecayMode::SteppedTiers => {
                let mut best = 1.0;
                let mut best_min = 0usize;
                for t in &self.tiers {
                    if qty >= t.min_qty && t.min_qty >= best_min {
                        best_min = t.min_qty;
                        if t.multiplier.is_finite() {
                            best = t.multiplier.clamp(0.05, 1.0);
                        }
                    }
                }
                best.max(floor)
            }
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
    /// AMT BLAST vapor smoothing base fee per part (default `0.0`).
    pub amt_base_fee: f64,
    /// AMT BLAST surface area rate per cm² (default `0.0`).
    pub amt_area_rate: f64,
    /// Dye dipping base fee per part (default `10.0`).
    pub dye_base_fee: f64,
    /// Dye dipping surface area rate per cm² (default `0.08`).
    pub dye_area_rate: f64,
    /// Additional surcharge per part when dyeing any color other than Black (default `15.0`).
    pub dye_other_color_surcharge: f64,
    /// Spray paint / UV coating base fee per part (default `35.0`).
    pub paint_base_fee: f64,
    /// Spray paint / UV coating surface area rate per cm² (default `0.25`).
    pub paint_area_rate: f64,
    /// Laser marking fee per part (default `15.0`).
    pub laser_base_fee: f64,
    /// Include the itemized parts & post-processing table in exported HTML/PDF quotes (default `true`).
    pub include_parts_table: bool,
    /// Editable SLS material catalog (replaces hardcoded `SLS_MATERIALS`).
    #[serde(default)]
    pub materials: Vec<MaterialEntry>,
    /// Editable per-machine pricing presets (replaces hardcoded `machine_pricing_spec`).
    #[serde(default)]
    pub machines: Vec<MachinePricingEntry>,
    /// Editable threaded insert catalog (replaces hardcoded `THREADED_INSERT_CATALOG`).
    #[serde(default)]
    pub inserts: Vec<InsertCatalogItem>,
    /// Editable post-processing rules & formula templates.
    #[serde(default)]
    pub post_processes: Vec<PostProcessOptionConfig>,
    /// Optional per-finish surcharges for Spray Paint / UV Coat.
    pub paint_finish_surcharges: PaintFinishSurcharges,
    /// Configurable dye color presets shown in UI.
    pub dye_presets: Vec<String>,
    /// Configurable paint color presets shown in UI.
    pub paint_presets: Vec<String>,
    /// Gradual quantity price decay applied to part unit base pricing.
    pub part_qty_decay: QtyDecayConfig,
    /// Gradual quantity price decay applied to post-processing / inserts when enabled per option.
    pub addon_qty_decay: QtyDecayConfig,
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
            amt_base_fee: 0.0,
            amt_area_rate: 0.0,
            dye_base_fee: 10.0,
            dye_area_rate: 0.08,
            dye_other_color_surcharge: 15.0,
            paint_base_fee: 35.0,
            paint_area_rate: 0.25,
            laser_base_fee: 15.0,
            include_parts_table: true,
            materials: default_materials(),
            machines: default_machine_pricings(),
            inserts: default_insert_catalog(),
            post_processes: default_post_processes(),
            paint_finish_surcharges: PaintFinishSurcharges::default(),
            dye_presets: vec![
                "Black".to_owned(),
                "Grey".to_owned(),
                "Blue".to_owned(),
                "Red".to_owned(),
            ],
            paint_presets: vec![
                "Black".to_owned(),
                "White".to_owned(),
                "Grey".to_owned(),
                "Red".to_owned(),
                "Blue".to_owned(),
            ],
            part_qty_decay: QtyDecayConfig::default(),
            addon_qty_decay: QtyDecayConfig::default(),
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

    /// Look up a material by `id` from `self.materials`, falling back to `PA2200` / first entry.
    pub fn material_entry_by_id(&self, id: &str) -> MaterialEntry {
        if let Some(m) = self.materials.iter().find(|m| m.id.eq_ignore_ascii_case(id)) {
            return m.clone();
        }
        if let Some(m) = self.materials.first() {
            return m.clone();
        }
        MaterialEntry::from_static(material_by_id(id))
    }

    /// Look up a post-processing option config by `id`.
    pub fn post_process_by_id(&self, id: &str) -> Option<&PostProcessOptionConfig> {
        self.post_processes.iter().find(|p| p.id == id)
    }

    /// Look up an insert catalog item by `id` or `thread`.
    pub fn insert_item_by_key(&self, key: &str) -> Option<&InsertCatalogItem> {
        self.inserts
            .iter()
            .find(|i| i.id.eq_ignore_ascii_case(key) || i.thread.eq_ignore_ascii_case(key))
    }

    /// Overwrite machine-dependent rate/margin fields with the persisted machine entry
    /// (or built-in fallback), preserving branding and catalogs.
    pub fn apply_machine_defaults(&mut self, machine: &MachineProfile) {
        let m_name = machine.name();
        let m_lower = m_name.to_ascii_lowercase();
        if let Some(entry) = self
            .machines
            .iter()
            .find(|e| e.name.eq_ignore_ascii_case(m_name))
            .or_else(|| {
                self.machines.iter().find(|e| {
                    let en = e.name.to_ascii_lowercase();
                    (!en.is_empty() && m_lower.contains(&en)) || en.contains(&m_lower)
                })
            })
        {
            self.machine_cost_per_hr = entry.machine_cost_per_hr;
            self.build_rate_mm_per_hr = entry.build_rate_mm_per_hr;
            self.setup_hrs = entry.setup_hrs;
            self.pillow_z_mm = entry.pillow_z_mm;
            self.build_margin = entry.build_margin;
            self.part_margin = entry.part_margin;
            self.part_min_price = entry.part_min_price;
            return;
        }
        let spec = machine_pricing_spec(machine);
        self.machine_cost_per_hr = spec.machine_cost_per_hr;
        self.build_rate_mm_per_hr = spec.build_rate_mm_per_hr;
        self.setup_hrs = spec.setup_hrs;
        self.pillow_z_mm = spec.pillow_z_mm;
        self.build_margin = spec.build_margin;
        self.part_margin = spec.part_margin;
        self.part_min_price = spec.part_min_price;
    }

    /// Keep flat post-processing fee fields synchronized with `self.post_processes`.
    pub fn sync_flat_fees_from_post_processes(&mut self) {
        if let Some((b, r)) = self.post_process_by_id("amt_blast").map(|p| (p.base_fee, p.area_rate)) {
            self.amt_base_fee = b;
            self.amt_area_rate = r;
        }
        if let Some((b, r)) = self.post_process_by_id("dye_dipping").map(|p| (p.base_fee, p.area_rate)) {
            self.dye_base_fee = b;
            self.dye_area_rate = r;
        }
        if let Some((b, r)) = self.post_process_by_id("paint_coating").map(|p| (p.base_fee, p.area_rate)) {
            self.paint_base_fee = b;
            self.paint_area_rate = r;
        }
        if let Some(b) = self.post_process_by_id("laser_marking").map(|p| p.base_fee) {
            self.laser_base_fee = b;
        }
    }

    /// Clamp all numeric parameters into safe, finite ranges.
    pub fn sanitized(&self) -> Self {
        let clamp = |v: f64, def: f64, lo: f64, hi: f64| {
            if v.is_finite() { v.clamp(lo, hi) } else { def }
        };
        let currency = self.currency_code.trim();
        let company = self.company_name.trim();
        let materials = if self.materials.is_empty() {
            default_materials()
        } else {
            self.materials
                .iter()
                .map(|m| MaterialEntry {
                    id: m.id.trim().to_owned(),
                    short_code: m.short_code.trim().to_owned(),
                    name: m.name.trim().to_owned(),
                    bulk_density_g_cm3: clamp(m.bulk_density_g_cm3, 0.45, 0.05, 10.0),
                    sintered_density_g_cm3: clamp(m.sintered_density_g_cm3, 0.93, 0.05, 25.0),
                    powder_price_per_kg: clamp(m.powder_price_per_kg, 200.0, 0.0, 100_000.0),
                    recovery_rate: clamp(m.recovery_rate, 0.50, 0.0, 1.0),
                    enabled: m.enabled,
                })
                .collect()
        };
        let machines = if self.machines.is_empty() {
            default_machine_pricings()
        } else {
            self.machines
                .iter()
                .map(|m| MachinePricingEntry {
                    name: m.name.trim().to_owned(),
                    pillow_z_mm: clamp(m.pillow_z_mm, 2.0, 0.0, 200.0),
                    machine_cost_per_hr: clamp(m.machine_cost_per_hr, 200.0, 0.0, 100_000.0),
                    build_rate_mm_per_hr: clamp(m.build_rate_mm_per_hr, 16.0, 0.5, 500.0),
                    setup_hrs: clamp(m.setup_hrs, 2.0, 0.0, 100.0),
                    build_margin: clamp(m.build_margin, 1.2, 1.0, 20.0),
                    part_margin: clamp(m.part_margin, 1.3, 1.0, 20.0),
                    part_min_price: clamp(m.part_min_price, 30.0, 0.0, 100_000.0),
                })
                .collect()
        };
        let inserts = if self.inserts.is_empty() {
            default_insert_catalog()
        } else {
            let mut list: Vec<InsertCatalogItem> = self
                .inserts
                .iter()
                .map(|i| InsertCatalogItem {
                    id: i.id.trim().to_owned(),
                    thread: i.thread.trim().to_owned(),
                    name: i.name.trim().to_owned(),
                    unit_hw_cost: clamp(i.unit_hw_cost, 1.0, 0.0, 10_000.0),
                    unit_labor_cost: clamp(i.unit_labor_cost, 2.0, 0.0, 10_000.0),
                    enabled: i.enabled,
                    qty_decay_enabled: i.qty_decay_enabled,
                })
                .collect();
            // Backfill standard micro/fine insert sizes (M1.6, M2) into older saved configs.
            for def in default_insert_catalog() {
                let is_backfill =
                    def.id.eq_ignore_ascii_case("m1.6") || def.id.eq_ignore_ascii_case("m2");
                if is_backfill
                    && !list.iter().any(|i| {
                        i.id.eq_ignore_ascii_case(&def.id)
                            || i.thread.eq_ignore_ascii_case(&def.thread)
                    })
                {
                    let pos = if def.id.eq_ignore_ascii_case("m2") {
                        list.iter()
                            .position(|i| {
                                i.id.eq_ignore_ascii_case("m1.6")
                                    || i.thread.eq_ignore_ascii_case("M1.6")
                            })
                            .map(|idx| idx + 1)
                            .or_else(|| {
                                list.iter().position(|i| {
                                    i.id.eq_ignore_ascii_case("m2.5")
                                        || i.thread.eq_ignore_ascii_case("M2.5")
                                })
                            })
                            .unwrap_or(0)
                    } else {
                        0
                    };
                    list.insert(pos, def);
                }
            }
            list
        };
        let mut amt_base = clamp(self.amt_base_fee, 0.0, 0.0, 10_000.0);
        let mut amt_area = clamp(self.amt_area_rate, 0.0, 0.0, 1_000.0);
        let dye_base = clamp(self.dye_base_fee, 10.0, 0.0, 10_000.0);
        let dye_area = clamp(self.dye_area_rate, 0.08, 0.0, 1_000.0);
        let paint_base = clamp(self.paint_base_fee, 35.0, 0.0, 10_000.0);
        let paint_area = clamp(self.paint_area_rate, 0.25, 0.0, 1_000.0);
        let laser_base = clamp(self.laser_base_fee, 15.0, 0.0, 10_000.0);
        let post_processes = if self.post_processes.is_empty() {
            let mut defs = default_post_processes();
            if let Some(p) = defs.iter_mut().find(|p| p.id == "amt_blast") {
                p.base_fee = amt_base;
                p.area_rate = amt_area;
            }
            if let Some(p) = defs.iter_mut().find(|p| p.id == "dye_dipping") {
                p.base_fee = dye_base;
                p.area_rate = dye_area;
            }
            if let Some(p) = defs.iter_mut().find(|p| p.id == "paint_coating") {
                p.base_fee = paint_base;
                p.area_rate = paint_area;
            }
            if let Some(p) = defs.iter_mut().find(|p| p.id == "laser_marking") {
                p.base_fee = laser_base;
            }
            defs
        } else {
            let mut list: Vec<PostProcessOptionConfig> = self
                .post_processes
                .iter()
                .map(|p| {
                    let id = p.id.trim().to_owned();
                    let mut base_fee = clamp(p.base_fee, 0.0, 0.0, 10_000.0);
                    let mut area_rate = clamp(p.area_rate, 0.0, 0.0, 1_000.0);
                    let mut volume_rate = clamp(p.volume_rate, 0.0, 0.0, 1_000.0);
                    let mut min_order_price = clamp(p.min_order_price, 0.0, 0.0, 100_000.0);
                    // Migrate untouched legacy AMT BLAST defaults (20 base + 0.12/cm²) to volume-only (0.10/cm³).
                    if id == "amt_blast"
                        && (base_fee - 20.0).abs() < 1e-9
                        && (area_rate - 0.12).abs() < 1e-9
                        && (volume_rate == 0.0 || (volume_rate - 0.10).abs() < 1e-9)
                        && (min_order_price == 0.0 || (min_order_price - 80.0).abs() < 1e-9)
                    {
                        base_fee = 0.0;
                        area_rate = 0.0;
                        volume_rate = 0.10;
                        min_order_price = 80.0;
                        amt_base = 0.0;
                        amt_area = 0.0;
                    }
                    PostProcessOptionConfig {
                        id,
                        label: p.label.trim().to_owned(),
                        enabled: p.enabled,
                        base_fee,
                        area_rate,
                        volume_rate,
                        min_fee: clamp(p.min_fee, 0.0, 0.0, 10_000.0),
                        min_order_price,
                        formula: p.formula.clone(),
                        qty_decay_enabled: p.qty_decay_enabled,
                    }
                })
                .collect();
            // Configs saved before newer built-ins existed: add the missing ones.
            for def in default_post_processes() {
                if !list.iter().any(|p| p.id == def.id) {
                    list.push(def);
                }
            }
            list
        };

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
            amt_base_fee: amt_base,
            amt_area_rate: amt_area,
            dye_base_fee: dye_base,
            dye_area_rate: dye_area,
            dye_other_color_surcharge: clamp(self.dye_other_color_surcharge, 15.0, 0.0, 10_000.0),
            paint_base_fee: paint_base,
            paint_area_rate: paint_area,
            laser_base_fee: laser_base,
            include_parts_table: self.include_parts_table,
            materials,
            machines,
            inserts,
            post_processes,
            paint_finish_surcharges: PaintFinishSurcharges {
                shiny_surcharge: clamp(self.paint_finish_surcharges.shiny_surcharge, 0.0, 0.0, 10_000.0),
                semi_gloss_surcharge: clamp(
                    self.paint_finish_surcharges.semi_gloss_surcharge,
                    0.0,
                    0.0,
                    10_000.0,
                ),
                matt_surcharge: clamp(self.paint_finish_surcharges.matt_surcharge, 0.0, 0.0, 10_000.0),
                silk_matt_surcharge: clamp(self.paint_finish_surcharges.silk_matt_surcharge, 0.0, 0.0, 10_000.0),
            },
            dye_presets: self.dye_presets.clone(),
            paint_presets: self.paint_presets.clone(),
            part_qty_decay: self.part_qty_decay.clone(),
            addon_qty_decay: self.addon_qty_decay.clone(),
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
    /// Summary subtotal line for a part with add-ons (`Base Print` + all `Addon` lines).
    PartTotal,
}

impl QuoteLineKind {
    /// Returns `true` for billable lines (`Part` and `Addon`) and `false` for
    /// summary rows (`PartTotal`) so table totals never double-count.
    pub const fn contributes_to_total(self) -> bool {
        !matches!(self, Self::PartTotal)
    }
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
    /// Total insert count represented by this line (`qty_per_part * qty` for insert add-ons,
    /// sum across insert add-ons for `PartTotal`, `0` otherwise).
    pub total_inserts: u32,
}

impl QuoteLineItem {
    /// Display string for the `Finishing / Inserts` column, appending the multiplied insert sum
    /// (e.g. `"4x M3 (8 total)"`) on insert add-on rows.
    pub fn display_finishing_label(&self) -> String {
        if self.kind == QuoteLineKind::Addon && self.total_inserts > 0 {
            format!("{} ({} total)", self.finishing_label, self.total_inserts)
        } else {
            self.finishing_label.clone()
        }
    }
}

/// Controls how out-of-bounds (overflow) parts and multi-bed quantities are priced.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum QuoteScope {
    /// Quote only visible parts inside the machine build envelope (1 bed).
    #[default]
    OnBedOnly,
    /// Extrapolate to the full order assuming remainder parts share a mixed bed (fractional beds, e.g. `2.5 beds`).
    FullOrderShared,
    /// Extrapolate to the full order assuming dedicated builds (whole full beds + 1 partial bed with its own setup & pillow).
    FullOrderDedicated,
}

/// Optional quoting scope, per-row order quantity overrides, and pre-computed manifold flags
/// passed to [`BuildReport::generate_with_options`].
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct QuoteOptions {
    /// How overflow parts and multi-bed quantities are priced.
    pub scope: QuoteScope,
    /// Optional manual order quantity overrides keyed by a group's representative instance ID (`instance_ids[0]`).
    pub order_qty_overrides: HashMap<u32, usize>,
    /// Optional pre-computed watertight-manifold flags keyed by `PartId.0`, avoiding repeated
    /// full-mesh manifold analysis during interactive UI refreshes.
    pub manifold_by_part: HashMap<u32, bool>,
}

/// Consolidated single-row-per-part entry for the Page 2 quoting table (PDF, HTML, and UI).
#[derive(Debug, Clone, PartialEq)]
pub struct QuotePartRow {
    pub part_id: u32,
    /// Representative and member instance IDs belonging to this consolidated row.
    /// For Sinterbox groups, the cage instance ID is placed first.
    pub instance_ids: Vec<u32>,
    pub name: String,
    /// Billed/order quantity for this row (`on_bed_qty` in `OnBedOnly`, or full order / override in `FullOrder*`).
    pub qty: usize,
    /// Visible instances of this row currently inside the machine build envelope.
    pub on_bed_qty: usize,
    /// Visible instances of this row currently outside the machine build envelope (overflow).
    pub overflow_qty: usize,
    pub size_mm: [f32; 3],
    pub volume_cm3: f64,
    pub area_cm2: f64,
    pub is_manifold: bool,
    /// Concise comma-separated summary of all finishing processes & inserts for this part group.
    pub finish_summary: String,
    /// Per-part note (pre-filled from `PartQuotingParams.shop_notes`).
    pub notes: String,
    /// Quoted base print unit price (before add-ons).
    pub base_unit_price: f64,
    /// Quoted add-ons unit price per part.
    pub addons_unit_price: f64,
    /// Finished quoted unit price (`base_unit_price + addons_unit_price`).
    pub unit_price: f64,
    /// Finished quoted line total (`unit_price * qty`).
    pub line_total: f64,
    /// Total threaded insert count across `qty` copies of this part.
    pub total_inserts: u32,
}

/// Aggregated post-processing / hardware add-on total across all included parts.
#[derive(Debug, Clone, PartialEq)]
pub struct PostProcessBreakdownRow {
    /// Process / add-on label (e.g. `"AMT BLAST"`, `"Dye: Black"`, `"Inserts: M3"`).
    pub label: String,
    /// Total number of part instances using this process.
    pub part_qty: usize,
    /// Total number of inserts across all included parts for insert rows (`None` for non-insert processes).
    pub insert_qty: Option<u32>,
    /// Total pre-margin cost across all included parts.
    pub cost: f64,
    /// Total quoted price (`cost * part_margin`) across all included parts.
    pub quoted_price: f64,
}

/// Complete SLS build report and Pentaho-compatible quotation generated from a `BuildJob`.
#[derive(Debug, Clone, PartialEq)]
pub struct BuildReport {
    pub created_at: String,
    pub metadata: BedMetadata,
    pub machine_name: String,
    pub machine_size_mm: [f32; 3],
    pub material: MaterialEntry,
    pub config: QuotingConfig,
    pub included_parts: Vec<ReportPartRow>,
    /// Consolidated per-part quote lines (with post-process options itemized as add-on lines).
    pub quote_lines: Vec<QuoteLineItem>,
    /// Consolidated single-row-per-part entries rendered on Page 2 (PDF, HTML, and Report modal).
    pub part_rows: Vec<QuotePartRow>,
    /// Aggregated price breakdown for each post-processing / insert option across the build.
    pub post_process_breakdown: Vec<PostProcessBreakdownRow>,
    pub excluded_oob_count: usize,
    pub hidden_excluded_count: usize,
    /// Active quoting scope (`OnBedOnly`, `FullOrderShared`, or `FullOrderDedicated`).
    pub quote_scope: QuoteScope,
    /// Total billed part count across `part_rows` (equals `included_parts.len()` in `OnBedOnly`).
    pub order_part_count: usize,
    /// Estimated number of beds for the quoted order (`1.0` in `OnBedOnly`, e.g. `2.5` for 20 pcs at 8/bed).
    pub estimated_beds: f64,
    /// Number of full beds in the quoted order (`floor(estimated_beds)`).
    pub full_beds: usize,
    /// Remaining fractional bed (`0.0..1.0`, `0.0` when exact integer multiple).
    pub partial_bed_fraction: f64,
    /// Total physical builds required (`full_beds + usize::from(partial_bed_fraction > 0)`).
    pub total_builds: usize,
    /// Total estimated build hours across all builds in the quoted order (`est_build_hours` in `OnBedOnly`).
    pub order_est_build_hours: f64,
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
    /// Subtotal before margin (`Handling + Printing + Material`) for full build.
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
    /// Optional per-part isometric PNG thumbnails keyed by `part_id` for the Page 2 table.
    pub part_thumbnails: HashMap<u32, Vec<u8>>,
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
        Self::generate_with_options(job, raw_config, &QuoteOptions::default())
    }

    /// Generate a report with explicit [`QuoteOptions`] (scope and optional per-row order qty overrides).
    pub fn generate_with_options(
        job: &BuildJob,
        raw_config: &QuotingConfig,
        options: &QuoteOptions,
    ) -> Self {
        let config = raw_config.sanitized();
        let material = config.material_entry_by_id(&job.material_id);
        let machine_size_mm = job.machine.size_mm();
        let scope = options.scope;

        let mut included_parts = Vec::new();
        let mut excluded_oob_count = 0usize;
        let mut hidden_excluded_count = 0usize;
        let mut total_part_volume_cm3 = 0.0_f64;
        let mut total_surface_area_cm2 = 0.0_f64;
        let mut build_max_z_mm = 0.0_f64;

        let mut union_min = [f64::INFINITY; 3];
        let mut union_max = [f64::NEG_INFINITY; 3];
        let mut oob_union_min = [f64::INFINITY; 3];
        let mut oob_union_max = [f64::NEG_INFINITY; 3];
        let mut oob_part_volume_cm3 = 0.0_f64;
        let mut finishing_total_cost = 0.0_f64;
        let mut inserts_total_cost = 0.0_f64;
        let mut insert_totals: BTreeMap<String, u32> = BTreeMap::new();

        struct PartGroup {
            part_id: u32,
            instance_ids: Vec<u32>,
            name: String,
            qty: usize,
            on_bed_qty: usize,
            overflow_qty: usize,
            size_mm: [f32; 3],
            volume_cm3: f64,
            area_cm2: f64,
            is_manifold: bool,
            finishing_badges: Vec<String>,
            sinterbox_enclosed_badge: Option<String>,
            quoting: PartQuotingParams,
            addon_items: Vec<(String, f64, bool)>,
            fin_cost_per_part: f64,
            ins_cost_per_part: f64,
        }

        let sinterbox_groups = job.sinterbox_group_summaries();
        let group_names: HashMap<crate::model::GroupId, String> = job
            .groups
            .iter()
            .map(|g| (g.id, g.name.clone()))
            .collect();

        let mut part_groups: Vec<PartGroup> = Vec::new();
        let mut group_index: HashMap<u32, Vec<usize>> = HashMap::new();
        let mut sinterbox_index: HashMap<crate::model::GroupId, usize> = HashMap::new();
        let mut included_part_group_indices: Vec<usize> = Vec::new();
        let mut local_manifold_cache: HashMap<u32, bool> = options.manifold_by_part.clone();

        for inst in &job.instances {
            if !job.is_instance_visible(inst) {
                hidden_excluded_count += 1;
                continue;
            }
            let Some(proto) = job.part(inst.part_id) else {
                continue;
            };
            let wb = inst.mesh_world_bounds(&proto.mesh);
            let on_bed = is_bounds_inside_machine(job, wb);
            if !on_bed {
                excluded_oob_count += 1;
                if scope == QuoteScope::OnBedOnly {
                    continue;
                }
            }

            let eff_quoting = inst.quoting.as_ref().unwrap_or(&proto.quoting);
            let vol_cm3 = proto.mesh.volume_mm3 / 1_000.0;
            let area_cm2 = proto.mesh.surface_area_mm2 / 100.0;
            let is_manifold = *local_manifold_cache
                .entry(inst.part_id.0)
                .or_insert_with(|| manifold::analyze_mesh(&proto.mesh).is_watertight_manifold());
            let lb = proto.mesh.bounds;
            let inst_size = [
                lb[1][0] - lb[0][0],
                lb[1][1] - lb[0][1],
                lb[1][2] - lb[0][2],
            ];

            let sb_match = inst
                .group_id
                .and_then(|gid| sinterbox_groups.get(&gid).map(|sb| (gid, *sb)));

            let (idx, emit_row) = if let Some((gid, sb)) = sb_match {
                if let Some(&existing_idx) = sinterbox_index.get(&gid) {
                    if let Some(g) = part_groups.get_mut(existing_idx) {
                        g.volume_cm3 += vol_cm3;
                        g.area_cm2 += area_cm2;
                        g.is_manifold &= is_manifold;
                        if on_bed && g.on_bed_qty == 0 {
                            g.on_bed_qty = 1;
                            g.overflow_qty = 0;
                        }
                        if inst.id == sb.cage_instance_id {
                            g.part_id = inst.part_id.0;
                            g.instance_ids.insert(0, inst.id.0);
                            g.size_mm = inst_size;
                            g.quoting = eff_quoting.clone();
                            let enclosed_badge = format!("×{} enclosed", sb.enclosed_count);
                            let mut badges = eff_quoting.badges();
                            badges.push(enclosed_badge.clone());
                            g.finishing_badges = badges;
                            g.sinterbox_enclosed_badge = Some(enclosed_badge);
                        } else {
                            g.instance_ids.push(inst.id.0);
                        }
                    }
                    (existing_idx, false)
                } else {
                    let g_name = group_names
                        .get(&gid)
                        .cloned()
                        .unwrap_or_else(|| proto.name.clone());
                    let display_name = format!("{g_name} (×{})", sb.enclosed_count);
                    let enclosed_badge = format!("×{} enclosed", sb.enclosed_count);
                    let mut badges = eff_quoting.badges();
                    badges.push(enclosed_badge.clone());
                    let new_idx = part_groups.len();
                    sinterbox_index.insert(gid, new_idx);
                    part_groups.push(PartGroup {
                        part_id: inst.part_id.0,
                        instance_ids: vec![inst.id.0],
                        name: display_name,
                        qty: 1,
                        on_bed_qty: usize::from(on_bed),
                        overflow_qty: usize::from(!on_bed),
                        size_mm: inst_size,
                        volume_cm3: vol_cm3,
                        area_cm2,
                        is_manifold,
                        finishing_badges: badges,
                        sinterbox_enclosed_badge: Some(enclosed_badge),
                        quoting: eff_quoting.clone(),
                        addon_items: Vec::new(),
                        fin_cost_per_part: 0.0,
                        ins_cost_per_part: 0.0,
                    });
                    (new_idx, on_bed)
                }
            } else if let Some(&existing_idx) = group_index
                .get(&inst.part_id.0)
                .and_then(|indices| indices.iter().find(|&&i| part_groups[i].quoting == *eff_quoting))
            {
                if let Some(g) = part_groups.get_mut(existing_idx) {
                    if on_bed {
                        if g.on_bed_qty == 0 {
                            // Keep an on-bed instance ID first so override keys stay stable across scope toggles.
                            g.instance_ids.insert(0, inst.id.0);
                        } else {
                            g.instance_ids.push(inst.id.0);
                        }
                        g.on_bed_qty += 1;
                    } else {
                        g.instance_ids.push(inst.id.0);
                        g.overflow_qty += 1;
                    }
                    g.qty = g.on_bed_qty + g.overflow_qty;
                }
                (existing_idx, on_bed)
            } else {
                let new_idx = part_groups.len();
                group_index.entry(inst.part_id.0).or_default().push(new_idx);
                part_groups.push(PartGroup {
                    part_id: inst.part_id.0,
                    instance_ids: vec![inst.id.0],
                    name: proto.name.clone(),
                    qty: 1,
                    on_bed_qty: usize::from(on_bed),
                    overflow_qty: usize::from(!on_bed),
                    size_mm: inst_size,
                    volume_cm3: vol_cm3,
                    area_cm2,
                    is_manifold,
                    finishing_badges: eff_quoting.badges(),
                    sinterbox_enclosed_badge: None,
                    quoting: eff_quoting.clone(),
                    addon_items: Vec::new(),
                    fin_cost_per_part: 0.0,
                    ins_cost_per_part: 0.0,
                });
                (new_idx, on_bed)
            };

            if on_bed {
                total_part_volume_cm3 += vol_cm3;
                total_surface_area_cm2 += area_cm2;
                build_max_z_mm = build_max_z_mm.max(f64::from(wb[1][2]));
                for k in 0..3 {
                    union_min[k] = union_min[k].min(f64::from(wb[0][k]));
                    union_max[k] = union_max[k].max(f64::from(wb[1][k]));
                }
            } else {
                oob_part_volume_cm3 += vol_cm3;
                for k in 0..3 {
                    oob_union_min[k] = oob_union_min[k].min(f64::from(wb[0][k]));
                    oob_union_max[k] = oob_union_max[k].max(f64::from(wb[1][k]));
                }
            }
            if emit_row {
                let Some(group) = part_groups.get(idx) else {
                    continue;
                };
                included_parts.push(ReportPartRow {
                    instance_id: inst.id.0,
                    name: group.name.clone(),
                    size_mm: group.size_mm,
                    volume_cm3: vol_cm3,
                    area_cm2,
                    min_z_mm: wb[0][2],
                    max_z_mm: wb[1][2],
                    is_manifold,
                    finishing_badges: group.finishing_badges.clone(),
                    addons_cost: 0.0,
                    unit_price: 0.0,
                });
                included_part_group_indices.push(idx);
            }
        }

        // Apply quote scope and optional per-row order quantity overrides.
        for group in &mut part_groups {
            group.qty = match scope {
                QuoteScope::OnBedOnly => group.on_bed_qty,
                QuoteScope::FullOrderShared | QuoteScope::FullOrderDedicated => {
                    let default_qty = group.on_bed_qty + group.overflow_qty;
                    let override_qty = group
                        .instance_ids
                        .iter()
                        .find_map(|id| options.order_qty_overrides.get(id).copied());
                    override_qty.unwrap_or(default_qty).clamp(1, 100_000)
                }
            };
        }

        // Sync Sinterbox rows with their finalized group aggregates (size, volume, area, badges),
        // and tally hardware procurement from finalized groups so procurement matches pricing.
        for (row, &g_idx) in included_parts.iter_mut().zip(&included_part_group_indices) {
            if let Some(group) = part_groups.get(g_idx)
                && sinterbox_index.values().any(|&si| si == g_idx)
            {
                row.size_mm = group.size_mm;
                row.volume_cm3 = group.volume_cm3;
                row.area_cm2 = group.area_cm2;
                row.is_manifold = group.is_manifold;
                row.finishing_badges = group.finishing_badges.clone();
            }
        }
        for group in &part_groups {
            for ins in &group.quoting.inserts {
                if ins.qty_per_part > 0 {
                    let key = if ins.thread.trim().is_empty() {
                        "Custom".to_owned()
                    } else {
                        ins.thread.trim().to_owned()
                    };
                    let add = ins.qty_per_part.saturating_mul(group.qty as u32);
                    let entry = insert_totals.entry(key).or_insert(0);
                    *entry = entry.saturating_add(add);
                }
            }
        }

        let n_bed = included_parts.len();
        let order_part_count: usize = part_groups.iter().map(|g| g.qty).sum();
        for group in &mut part_groups {
            let addon_items = compute_part_addon_items_with_context(
                group.area_cm2,
                group.volume_cm3,
                group.size_mm,
                group.qty,
                order_part_count,
                &group.quoting,
                &config,
            );
            let mut fin_cost_per_part = 0.0_f64;
            let mut ins_cost_per_part = 0.0_f64;
            for &(_, cost, is_insert) in &addon_items {
                if is_insert {
                    ins_cost_per_part += cost;
                } else {
                    fin_cost_per_part += cost;
                }
            }
            group.addon_items = addon_items;
            group.fin_cost_per_part = fin_cost_per_part;
            group.ins_cost_per_part = ins_cost_per_part;
            let qf = group.qty as f64;
            finishing_total_cost += fin_cost_per_part * qf;
            inserts_total_cost += ins_cost_per_part * qf;
        }
        // Enforce batch-level minimum order price for every enabled post-process that sets one.
        for pp in &config.post_processes {
            if !pp.enabled || pp.min_order_price <= 0.0 {
                continue;
            }
            let mut batch_total = 0.0_f64;
            let mut batch_qty = 0usize;
            for g in &part_groups {
                if post_process_enabled_on_part(&pp.id, &g.quoting) {
                    let per_part: f64 = g
                        .addon_items
                        .iter()
                        .filter(|(lbl, _, is_ins)| {
                            !*is_ins && post_process_label_matches(&pp.id, lbl, &g.quoting)
                        })
                        .map(|(_, c, _)| *c)
                        .sum();
                    batch_total += per_part * (g.qty as f64);
                    batch_qty += g.qty;
                }
            }
            if batch_qty > 0 && batch_total < pp.min_order_price {
                let shortfall_per_part = (pp.min_order_price - batch_total) / (batch_qty as f64);
                for g in &mut part_groups {
                    if post_process_enabled_on_part(&pp.id, &g.quoting) {
                        if let Some(item) = g.addon_items.iter_mut().find(|(lbl, _, is_ins)| {
                            !*is_ins && post_process_label_matches(&pp.id, lbl, &g.quoting)
                        }) {
                            item.1 += shortfall_per_part;
                        }
                        g.fin_cost_per_part += shortfall_per_part;
                        finishing_total_cost += shortfall_per_part * (g.qty as f64);
                    }
                }
            }
        }
        for (row, &g_idx) in included_parts.iter_mut().zip(&included_part_group_indices) {
            if let Some(g) = part_groups.get(g_idx) {
                row.addons_cost = g.fin_cost_per_part + g.ins_cost_per_part;
            }
        }
        let outbox_mm = if n_bed > 0 {
            [
                (union_max[0] - union_min[0]).max(0.0),
                (union_max[1] - union_min[1]).max(0.0),
                (union_max[2] - union_min[2]).max(0.0),
            ]
        } else if order_part_count > 0 && oob_union_min[0].is_finite() {
            // Fallback when all visible parts are in overflow: clamp union to machine envelope.
            [
                (oob_union_max[0] - oob_union_min[0]).clamp(0.0, f64::from(machine_size_mm[0])),
                (oob_union_max[1] - oob_union_min[1]).clamp(0.0, f64::from(machine_size_mm[1])),
                (oob_union_max[2] - oob_union_min[2]).clamp(0.0, f64::from(machine_size_mm[2])),
            ]
        } else {
            [0.0, 0.0, 0.0]
        };

        let bed_vol_cm3 = if n_bed > 0 {
            total_part_volume_cm3
        } else {
            oob_part_volume_cm3
        };
        let bed_pricing = compute_pentaho_pricing_entry(
            if n_bed > 0 { n_bed } else { order_part_count },
            outbox_mm,
            bed_vol_cm3,
            [f64::from(machine_size_mm[0]), f64::from(machine_size_mm[1])],
            &material,
            &config,
        );

        // Compute bed multiplier from order vs. on-bed bounding-box volume (falls back to count ratio).
        let estimated_beds = if order_part_count == 0 {
            0.0
        } else if scope == QuoteScope::OnBedOnly {
            1.0
        } else {
            let mut on_bed_bbox_sum = 0.0_f64;
            let mut order_bbox_sum = 0.0_f64;
            for g in &part_groups {
                let bbox_cm3 = (f64::from(g.size_mm[0]).max(0.0)
                    * f64::from(g.size_mm[1]).max(0.0)
                    * f64::from(g.size_mm[2]).max(0.0))
                    / 1_000.0;
                on_bed_bbox_sum += bbox_cm3 * (g.on_bed_qty as f64);
                order_bbox_sum += bbox_cm3 * (g.qty as f64);
            }
            if on_bed_bbox_sum > 1e-9 {
                (order_bbox_sum / on_bed_bbox_sum).max(0.0)
            } else if n_bed > 0 {
                (order_part_count as f64) / (n_bed as f64)
            } else {
                1.0
            }
        };

        let rounded_beds = estimated_beds.round();
        let (full_beds, partial_bed_fraction, total_builds) = if estimated_beds <= 1e-6 {
            (0usize, 0.0, 0usize)
        } else if (estimated_beds - rounded_beds).abs() < 1e-6 {
            let fb = rounded_beds.max(0.0) as usize;
            (fb, 0.0, fb)
        } else {
            let fb = estimated_beds.floor().max(0.0) as usize;
            let rem = (estimated_beds - (fb as f64)).clamp(0.0, 1.0);
            (fb, rem, fb + 1)
        };

        let handling_cost = compute_handling_cost(order_part_count, &config);
        let (
            printing_build_cost,
            printing_parts_cost,
            material_build_cost,
            material_parts_cost,
            order_est_build_hours,
        ) = match scope {
            QuoteScope::OnBedOnly => (
                bed_pricing.printing_build_cost,
                bed_pricing.printing_parts_cost,
                bed_pricing.material_build_cost,
                bed_pricing.material_parts_cost,
                bed_pricing.est_build_hours,
            ),
            QuoteScope::FullOrderShared => (
                bed_pricing.printing_build_cost * estimated_beds,
                bed_pricing.printing_parts_cost * estimated_beds,
                bed_pricing.material_build_cost * estimated_beds,
                bed_pricing.material_parts_cost * estimated_beds,
                bed_pricing.est_build_hours * estimated_beds,
            ),
            QuoteScope::FullOrderDedicated => {
                let fb = full_beds as f64;
                let mut p_build = bed_pricing.printing_build_cost * fb;
                let mut p_parts = bed_pricing.printing_parts_cost * fb;
                let mut m_build = bed_pricing.material_build_cost * fb;
                let mut m_parts = bed_pricing.material_parts_cost * fb;
                let mut hours = bed_pricing.est_build_hours * fb;
                if partial_bed_fraction > 1e-6 {
                    let rem = partial_bed_fraction;
                    let rem_z = outbox_mm[2] * rem;
                    let rem_hours = if rem_z > 0.0 {
                        estimate_build_hours(rem_z, &config)
                    } else {
                        config.setup_hrs.max(0.0)
                    };
                    let rem_p_build = rem_hours * config.machine_cost_per_hr;
                    let rem_p_parts = rem_p_build * bed_pricing.footprint_ratio;
                    let bed_area_mm2 =
                        (f64::from(machine_size_mm[0]) * f64::from(machine_size_mm[1])).max(1.0);
                    let pillow_liters = (bed_area_mm2 * config.pillow_z_mm.max(0.0)) / 1_000_000.0;
                    let m_bb_liters = bed_pricing.cake_volume_cm3 / 1_000.0;
                    let v_parts_liters = bed_vol_cm3.max(0.0) / 1_000.0;
                    let unsintered_bed_liters = (m_bb_liters - v_parts_liters).max(0.0);
                    let rem_weight_kg = (pillow_liters + unsintered_bed_liters * rem)
                        * material.bulk_density_g_cm3
                        + (v_parts_liters * rem) * material.sintered_density_g_cm3;
                    let rem_m_build =
                        rem_weight_kg * material.recovery_rate * material.powder_price_per_kg;
                    let rem_m_parts = bed_pricing.material_parts_cost * rem;

                    p_build += rem_p_build;
                    p_parts += rem_p_parts;
                    m_build += rem_m_build;
                    m_parts += rem_m_parts;
                    hours += rem_hours;
                }
                (p_build, p_parts, m_build, m_parts, hours)
            }
        };

        let addons_total_cost = finishing_total_cost + inserts_total_cost;
        let total_build_cost = handling_cost + printing_build_cost + material_build_cost;
        let total_parts_cost = handling_cost + printing_parts_cost + material_parts_cost;
        let margin_build_price = total_build_cost * config.build_margin;
        let margin_parts_price = total_parts_cost * config.part_margin;
        let per_part_price = if order_part_count == 0 {
            0.0
        } else {
            (margin_parts_price / (order_part_count as f64)).max(config.part_min_price)
        };

        // Allocate base print cost across part prototypes using component-aware SLS weights:
        // - Handling: equal per part (1 / N_order)
        // - Material: effective powder weight `(bbox - vol) * rho_bulk + vol * rho_sintered`
        // - Printing: bounding-box cake volume `dx * dy * dz`
        let group_metrics: Vec<(usize, [f32; 3], f64)> = part_groups
            .iter()
            .map(|g| (g.qty, g.size_mm, g.volume_cm3))
            .collect();
        let group_base_costs = allocate_part_base_unit_costs_entry(
            &group_metrics,
            handling_cost,
            material_parts_cost,
            printing_parts_cost,
            &material,
        );
        for (row, &g_idx) in included_parts.iter_mut().zip(&included_part_group_indices) {
            let base_cost = group_base_costs.get(g_idx).copied().unwrap_or(0.0);
            let qty = part_groups.get(g_idx).map_or(1, |g| g.qty);
            let decay_mult = config.part_qty_decay.multiplier_for_qty(qty);
            let base_unit = ((base_cost * config.part_margin) * decay_mult).max(config.part_min_price);
            row.unit_price = base_unit + row.addons_cost * config.part_margin;
        }

        // Consolidate quote lines per part prototype; always itemize each post-process / insert
        // option as its own add-on line so every post-process price is broken out clearly.
        let mut quote_lines = Vec::with_capacity(part_groups.len());
        let mut part_rows = Vec::with_capacity(part_groups.len());
        let mut post_process_breakdown: Vec<PostProcessBreakdownRow> = Vec::new();
        let mut pp_index: HashMap<String, usize> = HashMap::new();
        for (g_idx, group) in part_groups.into_iter().enumerate() {
            let qty_f = group.qty as f64;
            let base_cost = group_base_costs.get(g_idx).copied().unwrap_or(0.0);
            let decay_mult = config.part_qty_decay.multiplier_for_qty(group.qty);
            let base_unit = ((base_cost * config.part_margin) * decay_mult).max(config.part_min_price);
            let notes = group.quoting.shop_notes.trim().to_owned();
            if group.addon_items.is_empty() {
                let finish_summary = group.sinterbox_enclosed_badge.unwrap_or_default();
                part_rows.push(QuotePartRow {
                    part_id: group.part_id,
                    instance_ids: group.instance_ids,
                    name: group.name.clone(),
                    qty: group.qty,
                    on_bed_qty: group.on_bed_qty,
                    overflow_qty: group.overflow_qty,
                    size_mm: group.size_mm,
                    volume_cm3: group.volume_cm3,
                    area_cm2: group.area_cm2,
                    is_manifold: group.is_manifold,
                    finish_summary,
                    notes,
                    base_unit_price: base_unit,
                    addons_unit_price: 0.0,
                    unit_price: base_unit,
                    line_total: base_unit * qty_f,
                    total_inserts: 0,
                });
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
                    total_inserts: 0,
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
                    total_inserts: 0,
                });
                let mut addons_unit_sum = 0.0_f64;
                let mut part_total_inserts = 0u32;
                let mut finish_parts: Vec<String> = Vec::with_capacity(group.addon_items.len() + 1);
                for (label, cost, is_insert) in group.addon_items {
                    let addon_unit = cost * config.part_margin;
                    addons_unit_sum += addon_unit;
                    let (summary_label, line_insert_qty) = if is_insert {
                        match label.split_once("x ") {
                            Some((qty_str, thread)) => {
                                let per_part = qty_str.trim().parse::<u32>().unwrap_or(0);
                                let total = per_part.saturating_mul(group.qty as u32);
                                let lbl = if !thread.trim().is_empty() {
                                    format!("Inserts: {}", thread.trim())
                                } else {
                                    format!("Inserts: {label}")
                                };
                                (lbl, Some(total))
                            }
                            None => (format!("Inserts: {label}"), Some(0)),
                        }
                    } else {
                        (label.clone(), None)
                    };
                    if let Some(ins_qty) = line_insert_qty {
                        part_total_inserts = part_total_inserts.saturating_add(ins_qty);
                        if ins_qty > 0 && group.qty > 1 {
                            finish_parts.push(format!("{label} ({ins_qty} total)"));
                        } else {
                            finish_parts.push(label.clone());
                        }
                    } else {
                        finish_parts.push(label.clone());
                    }
                    if let Some(&idx) = pp_index.get(&summary_label) {
                        if let Some(row) = post_process_breakdown.get_mut(idx) {
                            row.part_qty += group.qty;
                            if let Some(ins_qty) = line_insert_qty {
                                row.insert_qty = Some(
                                    row.insert_qty.unwrap_or(0).saturating_add(ins_qty),
                                );
                            }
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
                            insert_qty: line_insert_qty,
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
                        total_inserts: line_insert_qty.unwrap_or(0),
                    });
                }
                if let Some(sb_badge) = group.sinterbox_enclosed_badge {
                    finish_parts.push(sb_badge);
                }
                let finished_unit = base_unit + addons_unit_sum;
                part_rows.push(QuotePartRow {
                    part_id: group.part_id,
                    instance_ids: group.instance_ids,
                    name: group.name.clone(),
                    qty: group.qty,
                    on_bed_qty: group.on_bed_qty,
                    overflow_qty: group.overflow_qty,
                    size_mm: group.size_mm,
                    volume_cm3: group.volume_cm3,
                    area_cm2: group.area_cm2,
                    is_manifold: group.is_manifold,
                    finish_summary: finish_parts.join(", "),
                    notes,
                    base_unit_price: base_unit,
                    addons_unit_price: addons_unit_sum,
                    unit_price: finished_unit,
                    line_total: finished_unit * qty_f,
                    total_inserts: part_total_inserts,
                });
                quote_lines.push(QuoteLineItem {
                    part_id: group.part_id,
                    kind: QuoteLineKind::PartTotal,
                    name: group.name,
                    qty: group.qty,
                    size_mm: group.size_mm,
                    volume_cm3: group.volume_cm3,
                    area_cm2: group.area_cm2,
                    is_manifold: group.is_manifold,
                    finishing_label: "Finished Part".to_owned(),
                    addons_cost: group.fin_cost_per_part + group.ins_cost_per_part,
                    unit_price: finished_unit,
                    line_total: finished_unit * qty_f,
                    total_inserts: part_total_inserts,
                });
            }
        }

        let insert_procurement: Vec<(String, u32)> = insert_totals.into_iter().collect();
        let total_inserts: u32 = insert_procurement
            .iter()
            .fold(0u32, |acc, &(_, qty)| acc.saturating_add(qty));

        let total_build_height_mm = if n_bed == 0 && order_part_count == 0 {
            0.0
        } else {
            outbox_mm[2] + config.pillow_z_mm
        };

        Self {
            created_at: current_timestamp_string(),
            metadata: job.metadata.clone(),
            machine_name: job.machine.name().to_owned(),
            machine_size_mm,
            material: material.clone(),
            config,
            included_parts,
            quote_lines,
            part_rows,
            post_process_breakdown,
            excluded_oob_count,
            hidden_excluded_count,
            quote_scope: scope,
            order_part_count,
            estimated_beds,
            full_beds,
            partial_bed_fraction,
            total_builds,
            order_est_build_hours,
            outbox_mm,
            total_part_volume_cm3,
            total_surface_area_cm2,
            build_max_z_mm,
            total_build_height_mm,
            cake_volume_cm3: bed_pricing.cake_volume_cm3,
            parts_bbox_volume_cm3: bed_pricing.parts_bbox_volume_cm3,
            sintered_mass_g: total_part_volume_cm3 * material.sintered_density_g_cm3,
            platform_weight_kg: bed_pricing.platform_weight_kg,
            platform_density_pct: bed_pricing.platform_density_pct,
            part_bbox_density_pct: bed_pricing.part_bbox_density_pct,
            footprint_ratio: bed_pricing.footprint_ratio,
            est_build_hours: bed_pricing.est_build_hours,
            handling_cost,
            printing_build_cost,
            printing_parts_cost,
            material_build_cost,
            material_parts_cost,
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
            part_thumbnails: HashMap::new(),
            logo_png: None,
        }
    }

    /// Return `true` when this report quotes a multi-bed or quantity-overridden full order
    /// (as opposed to a single on-bed build).
    pub fn is_multi_bed_order(&self) -> bool {
        self.quote_scope != QuoteScope::OnBedOnly
            && (self.order_part_count != self.included_parts.len()
                || (self.estimated_beds - 1.0).abs() > 1e-3)
    }

    /// Concise bed/build breakdown label for Page 1 & Page 2 headers
    /// (e.g. `"20 pcs (8/bed · 2.5 beds)"` or `"20 pcs (8/bed · 3 builds (2 full + 1 partial))"`).
    pub fn order_scope_summary(&self) -> String {
        let on_bed = self.included_parts.len();
        let beds_str = match self.quote_scope {
            QuoteScope::OnBedOnly => "1 bed".to_owned(),
            QuoteScope::FullOrderShared => format!("{:.1} beds", self.estimated_beds),
            QuoteScope::FullOrderDedicated => {
                if self.partial_bed_fraction > 1e-6 && self.full_beds > 0 {
                    format!(
                        "{} builds ({} full + 1 partial)",
                        self.total_builds, self.full_beds
                    )
                } else if self.total_builds == 1 {
                    "1 build".to_owned()
                } else {
                    format!("{} builds", self.total_builds)
                }
            }
        };
        if on_bed > 0 {
            format!("{} pcs ({on_bed}/bed · {beds_str})", self.order_part_count)
        } else {
            format!("{} pcs ({beds_str})", self.order_part_count)
        }
    }

    /// Compact ASCII-safe order scope label for PDF Page 1 left column (e.g. `"20 pcs (2.5 beds)"`).
    pub fn order_scope_compact_pdf(&self) -> String {
        match self.quote_scope {
            QuoteScope::OnBedOnly => format!("{} pcs", self.order_part_count),
            QuoteScope::FullOrderShared => {
                format!("{} pcs ({:.1} beds)", self.order_part_count, self.estimated_beds)
            }
            QuoteScope::FullOrderDedicated => {
                let unit = if self.total_builds == 1 { "build" } else { "builds" };
                format!("{} pcs ({} {unit})", self.order_part_count, self.total_builds)
            }
        }
    }

    /// Filename-safe export stem derived from quote number / bed name, falling back to `"sls_quote"`.
    pub fn default_export_stem(&self) -> String {
        let mut parts = Vec::new();
        for raw in [&self.metadata.quote_number, &self.metadata.bed_name] {
            let clean: String = raw
                .trim()
                .chars()
                .map(|c| {
                    if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                        c
                    } else {
                        '_'
                    }
                })
                .collect();
            let clean = clean.trim_matches('_').to_owned();
            if !clean.is_empty() {
                parts.push(clean);
            }
        }
        if parts.is_empty() {
            "sls_quote".to_owned()
        } else {
            parts.join("_")
        }
    }

    /// Sum of all billable quote line totals (excluding `PartTotal` summary rows).
    pub fn parts_table_total(&self) -> f64 {
        self.quote_lines
            .iter()
            .filter(|l| l.kind.contributes_to_total())
            .map(|l| l.line_total)
            .sum()
    }

    /// Effective per-part price on the full-build (machine quote) basis (`margin_build_price / order_part_count`).
    pub fn per_part_build_price(&self) -> f64 {
        if self.order_part_count == 0 {
            0.0
        } else {
            self.margin_build_price / (self.order_part_count as f64)
        }
    }

    /// Render a single-page A4 print-optimized HTML quote sheet modeled after `sample.pdf`.
    pub fn to_html(&self) -> String {
        let cur = escape_xml(&self.config.currency_code);
        let header_brand = match &self.logo_png {
            Some(bytes) if !bytes.is_empty() => {
                let b64 = encode_base64(bytes);
                format!(
                    "<img class=\"brand-logo\" src=\"data:image/png;base64,{b64}\" alt=\"{}\">",
                    escape_xml(&self.config.company_name)
                )
            }
            _ => format!(
                "<div class=\"brand-text\">{}</div>",
                escape_xml(&self.config.company_name)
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

        let mut meta_items = Vec::new();
        if !self.metadata.quote_number.trim().is_empty() {
            meta_items.push(format!(
                "<span><strong>Quote #:</strong> {}</span>",
                escape_xml(self.metadata.quote_number.trim())
            ));
        }
        if !self.metadata.bed_name.trim().is_empty() {
            meta_items.push(format!(
                "<span><strong>Bed:</strong> {}</span>",
                escape_xml(self.metadata.bed_name.trim())
            ));
        }
        if !self.metadata.customer.trim().is_empty() {
            meta_items.push(format!(
                "<span><strong>Customer:</strong> {}</span>",
                escape_xml(self.metadata.customer.trim())
            ));
        }
        if !self.metadata.prepared_by.trim().is_empty() {
            meta_items.push(format!(
                "<span><strong>Prepared By:</strong> {}</span>",
                escape_xml(self.metadata.prepared_by.trim())
            ));
        }
        let meta_strip_html = if meta_items.is_empty() && self.metadata.notes.trim().is_empty() {
            String::new()
        } else {
            let notes_html = if self.metadata.notes.trim().is_empty() {
                String::new()
            } else {
                format!(
                    "<div class=\"job-notes\"><strong>Notes:</strong> {}</div>",
                    escape_xml(self.metadata.notes.trim())
                )
            };
            format!(
                "<div class=\"job-meta-bar\"><div class=\"job-meta-items\">{}</div>{notes_html}</div>",
                meta_items.join("")
            )
        };

        let mut parts_rows = String::new();
        for row in &self.part_rows {
            let thumb_html = match self.part_thumbnails.get(&row.part_id) {
                Some(png) if !png.is_empty() => {
                    let b64 = encode_base64(png);
                    format!(
                        "<img class=\"part-thumb\" src=\"data:image/png;base64,{b64}\" alt=\"{}\">",
                        escape_xml(&row.name)
                    )
                }
                _ => "<div class=\"part-thumb part-thumb-empty\"></div>".to_owned(),
            };
            let mesh_badge = if row.is_manifold {
                String::new()
            } else {
                " <span class=\"mesh-err\">[Mesh Err]</span>".to_owned()
            };
            let finish_html = if row.finish_summary.is_empty() {
                "<span class=\"muted\">-</span>".to_owned()
            } else {
                escape_xml(&row.finish_summary)
            };
            let notes_html = if row.notes.trim().is_empty() {
                "<div class=\"note-box\"></div>".to_owned()
            } else {
                format!(
                    "<div class=\"note-box\">{}</div>",
                    escape_xml(row.notes.trim())
                )
            };
            let qty_cell = if self.is_multi_bed_order() && row.qty != row.on_bed_qty {
                format!(
                    "{}<div class=\"part-sub\">{}/bed</div>",
                    row.qty, row.on_bed_qty
                )
            } else {
                format!("{}", row.qty)
            };
            let _ = writeln!(
                parts_rows,
                "<tr>\
                   <td class=\"num qty-cell\">{qty_cell}</td>\
                   <td class=\"part-cell\"><div class=\"part-cell-inner\">{thumb_html}<div class=\"part-info\"><div class=\"part-name\">{}</div><div class=\"part-sub\">{:.1} &times; {:.1} &times; {:.1} mm &middot; {:.1} cm&sup3;{mesh_badge}</div></div></div></td>\
                   <td class=\"finish-cell\">{finish_html}</td>\
                   <td class=\"num\">{}</td>\
                   <td class=\"num\"><strong>{}</strong></td>\
                   <td class=\"notes-cell\">{notes_html}</td>\
                 </tr>",
                escape_xml(&row.name),
                row.size_mm[0],
                row.size_mm[1],
                row.size_mm[2],
                row.volume_cm3,
                format_money_1dp(row.unit_price),
                format_money_1dp(row.line_total),
            );
        }
        let procurement_html = if self.insert_procurement.is_empty() {
            String::new()
        } else {
            let items: Vec<String> = self
                .insert_procurement
                .iter()
                .map(|(thread, qty)| format!("<strong>{qty}&times; {}</strong>", escape_xml(thread)))
                .collect();
            format!(
                "<p style=\"font-size:9pt;margin:8px 0;\">Hardware Procurement (<strong>{} total inserts</strong>): {}</p>",
                self.total_inserts,
                items.join(" &nbsp;|&nbsp; ")
            )
        };
        let parts_table_total = self.parts_table_total();
        let pp_breakdown_html = if self.post_process_breakdown.is_empty() {
            String::new()
        } else {
            let mut pp_rows = String::new();
            let mut pp_cost_sum = 0.0_f64;
            let mut pp_quoted_sum = 0.0_f64;
            let mut pp_inserts_sum = 0u32;
            for row in &self.post_process_breakdown {
                pp_cost_sum += row.cost;
                pp_quoted_sum += row.quoted_price;
                if let Some(ins_qty) = row.insert_qty {
                    pp_inserts_sum = pp_inserts_sum.saturating_add(ins_qty);
                }
                let ins_cell = row
                    .insert_qty
                    .map(|q| q.to_string())
                    .unwrap_or_else(|| "-".to_owned());
                let _ = writeln!(
                    pp_rows,
                    "<tr><td>{}</td><td class=\"num\">{}</td><td class=\"num\">{}</td><td class=\"num\">{}</td><td class=\"num\">{}</td></tr>",
                    escape_xml(&row.label),
                    row.part_qty,
                    ins_cell,
                    format_money_1dp(row.cost),
                    format_money_1dp(row.quoted_price),
                );
            }
            let pp_inserts_footer = if pp_inserts_sum > 0 {
                pp_inserts_sum.to_string()
            } else {
                "-".to_owned()
            };
            format!(
                "<div class=\"pp-breakdown\">\n\
                   <h3>Post-Processing Price Breakdown</h3>\n\
                   <table class=\"parts-tbl pp-tbl\">\n\
                     <thead><tr><th>Post-Process</th><th class=\"num\">Parts</th><th class=\"num\">Inserts</th><th class=\"num\">Base Cost ({cur})</th><th class=\"num\">Quoted Price ({cur})</th></tr></thead>\n\
                     <tbody>{pp_rows}</tbody>\n\
                     <tfoot><tr><td colspan=\"2\">Total Post-Processing</td><td class=\"num\">{pp_inserts_footer}</td><td class=\"num\">{}</td><td class=\"num\">{} {cur}</td></tr></tfoot>\n\
                   </table>\n\
                 </div>",
                format_money_1dp(pp_cost_sum),
                format_money_1dp(pp_quoted_sum),
            )
        };
        let parts_appendix_html = if !self.config.include_parts_table || self.part_rows.is_empty() {
            String::new()
        } else {
            let n_order = self.order_part_count;
            let heading = if self.is_multi_bed_order() {
                format!(
                    "Order Parts &amp; Post-Processing ({})",
                    escape_xml(&self.order_scope_summary())
                )
            } else {
                format!(
                    "Included Parts &amp; Post-Processing ({} inside machine, {} excluded out-of-bounds)",
                    self.included_parts.len(),
                    self.excluded_oob_count
                )
            };
            let total_str = format_money_1dp(parts_table_total);
            let inserts_footer = if self.total_inserts > 0 {
                format!("{} total inserts", self.total_inserts)
            } else {
                String::new()
            };
            format!(
                "<section class=\"parts-appendix\">\n\
                   <h2>{heading}</h2>\n\
                   {procurement_html}\n\
                   <table class=\"parts-tbl\">\n\
                     <thead><tr><th class=\"num\" style=\"width:44px\">Qty</th><th>Part</th><th style=\"width:24%\">Finish Summary</th><th class=\"num\" style=\"width:68px\">Unit ({cur})</th><th class=\"num\" style=\"width:72px\">Total ({cur})</th><th style=\"width:22%\">Notes</th></tr></thead>\n\
                     <tbody>{parts_rows}</tbody>\n\
                     <tfoot><tr><td class=\"num\">{n_order}</td><td>Parts &amp; Post-Processing Total</td><td>{inserts_footer}</td><td></td><td class=\"num\">{total_str} {cur}</td><td></td></tr></tfoot>\n\
                   </table>\n\
                   {pp_breakdown_html}\n\
                 </section>"
            )
        };
        let order_scope_row_html = if self.is_multi_bed_order() {
            format!(
                "            <tr><td class=\"lbl\">Order Scope:</td><td class=\"num\" colspan=\"3\"><strong>{}</strong></td></tr>\n",
                escape_xml(&self.order_scope_summary())
            )
        } else {
            String::new()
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
  .job-meta-bar {{ font-size: 9pt; background: #f8fafc; border: 1px solid #e2e8f0; border-radius: 4px; padding: 5px 8px; margin-bottom: 10px; }}\n\
  .job-meta-items {{ display: flex; flex-wrap: wrap; gap: 6px 18px; }}\n\
  .job-notes {{ margin-top: 3px; color: #374151; }}\n\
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
  table.parts-tbl th, table.parts-tbl td {{ border: 1px solid #d1d5db; padding: 5px 6px; text-align: left; vertical-align: middle; }}\n\
  table.parts-tbl th {{ background: #f8fafc; }}\n\
  table.parts-tbl th.num, table.parts-tbl td.num {{ text-align: right; font-variant-numeric: tabular-nums; white-space: nowrap; }}\n\
  table.parts-tbl td.qty-cell {{ font-weight: 600; }}\n\
  .part-cell-inner {{ display: flex; align-items: center; gap: 7px; }}\n\
  .part-thumb {{ width: 42px; height: 42px; flex: 0 0 42px; object-fit: contain; border: 1px solid #e2e8f0; border-radius: 3px; background: #ffffff; display: block; }}\n\
  .part-thumb-empty {{ background: #f8fafc; }}\n\
  .part-info {{ min-width: 0; }}\n\
  .part-name {{ font-weight: 600; color: #111827; word-break: break-word; }}\n\
  .part-sub {{ font-size: 7.5pt; color: #64748b; margin-top: 1px; }}\n\
  .mesh-err {{ color: #dc2626; font-weight: 700; }}\n\
  .muted {{ color: #94a3b8; }}\n\
  .finish-cell {{ font-size: 8.5pt; color: #1f2937; }}\n\
  .notes-cell {{ padding: 4px 5px !important; }}\n\
  .note-box {{ min-height: 36px; border: 1px solid #cbd5e1; border-radius: 3px; padding: 3px 5px; font-size: 8pt; color: #1f2937; background: #ffffff; white-space: pre-wrap; word-break: break-word; }}\n\
  table.parts-tbl tfoot td {{ font-weight: 700; background: #f1f5f9; border-top: 1.5px solid #94a3b8; }}\n\
  .pp-breakdown {{ margin-top: 12px; break-inside: avoid; page-break-inside: avoid; }}\n\
  table.pp-tbl {{ max-width: 155mm; }}\n\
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
    {meta_strip_html}\n\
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
{order_scope_row_html}          </tbody>\n\
        </table>\n\
      </div>\n\
      <div class=\"summary-right\">\n\
        <table class=\"cost-tbl\">\n\
          <thead><tr><th></th><th class=\"build-col\">Build:</th><th>Parts:</th><th></th></tr></thead>\n\
          <tbody>\n\
            <tr><td class=\"lbl\">Handling:</td><td class=\"handling-val\" colspan=\"2\">{handling}</td><td class=\"cur\">{cur}</td></tr>\n\
            <tr><td class=\"lbl\">Printing:</td><td class=\"num build-col\">{print_b}</td><td class=\"num\">{print_p}</td><td class=\"cur\">{cur}</td></tr>\n\
            <tr><td class=\"lbl\">Material:</td><td class=\"num build-col\">{mat_b}</td><td class=\"num\">{mat_p}</td><td class=\"cur\">{cur}</td></tr>\n\
            <tr><td class=\"lbl\">Total:</td><td class=\"num build-col\">{tot_b}</td><td class=\"num\">{tot_p}</td><td class=\"cur\">{cur}</td></tr>\n\
            <tr><td class=\"lbl\">Margin:</td><td class=\"num build-col\">{mar_b}</td><td class=\"num\">{mar_p}</td><td class=\"cur\">{cur}</td></tr>\n\
            <tr><td class=\"lbl\">Part:</td><td class=\"num build-col\">{per_part_b}</td><td class=\"num\">{per_part}</td><td class=\"cur\">{cur}</td></tr>\n\
          </tbody>\n\
        </table>\n\
      </div>\n\
    </section>\n\
    {views_html}\n\
    {parts_appendix_html}\n\
  </main>\n\
</body>\n\
</html>\n",
            machine = escape_xml(&self.machine_name),
            mat_code = escape_xml(&self.material.short_code),
            header_brand = header_brand,
            created_at = escape_xml(&self.created_at),
            meta_strip_html = meta_strip_html,
            ox = self.outbox_mm[0],
            oy = self.outbox_mm[1],
            oz = self.outbox_mm[2],
            n = self.included_parts.len(),
            dens = self.platform_density_pct,
            weight = self.platform_weight_kg,
            handling = format_money_1dp(self.handling_cost),
            print_b = format_money_1dp(self.printing_build_cost),
            print_p = format_money_1dp(self.printing_parts_cost),
            mat_b = format_money_1dp(self.material_build_cost),
            mat_p = format_money_1dp(self.material_parts_cost),
            tot_b = format_money_1dp(self.total_build_cost),
            tot_p = format_money_1dp(self.total_parts_cost),
            mar_b = format_money_1dp(self.margin_build_price),
            mar_p = format_money_1dp(self.margin_parts_price),
            per_part_b = format_money_1dp(self.per_part_build_price()),
            per_part = format_money_1dp(self.per_part_price),
            cur = cur,
            views_html = views_html,
            parts_appendix_html = parts_appendix_html,
            order_scope_row_html = order_scope_row_html,
        )
    }

    /// Render a CSV build summary and consolidated part table.
    pub fn to_csv(&self) -> String {
        let mut out = format!(
            "Created At,{}\n",
            csv_cell(&self.created_at),
        );
        if !self.metadata.quote_number.trim().is_empty() {
            let _ = writeln!(out, "Quote Number,{}", csv_cell(self.metadata.quote_number.trim()));
        }
        if !self.metadata.bed_name.trim().is_empty() {
            let _ = writeln!(out, "Bed Name,{}", csv_cell(self.metadata.bed_name.trim()));
        }
        if !self.metadata.customer.trim().is_empty() {
            let _ = writeln!(out, "Customer,{}", csv_cell(self.metadata.customer.trim()));
        }
        if !self.metadata.prepared_by.trim().is_empty() {
            let _ = writeln!(out, "Prepared By,{}", csv_cell(self.metadata.prepared_by.trim()));
        }
        if !self.metadata.notes.trim().is_empty() {
            let _ = writeln!(out, "Notes,{}", csv_cell(self.metadata.notes.trim()));
        }
        let scope_label = match self.quote_scope {
            QuoteScope::OnBedOnly => "On Build Plate",
            QuoteScope::FullOrderShared => "Full Order (Shared)",
            QuoteScope::FullOrderDedicated => "Full Order (Dedicated)",
        };
        let _ = write!(
            out,
            "Machine,{}\nMaterial,{}\nCurrency,{}\nQuote Scope,{}\nOrder Parts,{}\nEstimated Beds,{:.2}\nTotal Builds,{}\nParts Inside Machine,{}\nExcluded Out-of-Bounds,{}\nOutbox X (mm),{:.2}\nOutbox Y (mm),{:.2}\nOutbox Z (mm),{:.3}\nTotal Volume (cm3),{:.3}\nPlatform Density (%),{:.2}\nPlatform Weight (kg),{:.3}\nEst Build Time / Bed (h),{:.2}\nEst Build Time Total (h),{:.2}\nHandling,{:.2}\nPrinting Build,{:.2}\nPrinting Parts,{:.2}\nMaterial Build,{:.2}\nMaterial Parts,{:.2}\nFinishing Cost,{:.2}\nInserts Cost,{:.2}\nTotal Inserts,{}\nTotal Build,{:.2}\nTotal Parts,{:.2}\nMargin Build,{:.2}\nMargin Parts,{:.2}\nPer Part Build Price,{:.2}\nPer Part Price,{:.2}\n\nQty,Line Type,Part,Size X (mm),Size Y (mm),Size Z (mm),Volume (cm3),Area (cm2),Finishing / Inserts,Add-ons Cost,Unit Price,Line Total,Manifold\n",
            csv_cell(&self.machine_name),
            csv_cell(&self.material.name),
            csv_cell(&self.config.currency_code),
            scope_label,
            self.order_part_count,
            self.estimated_beds,
            self.total_builds,
            self.included_parts.len(),
            self.excluded_oob_count,
            self.outbox_mm[0],
            self.outbox_mm[1],
            self.outbox_mm[2],
            self.total_part_volume_cm3,
            self.platform_density_pct,
            self.platform_weight_kg,
            self.est_build_hours,
            self.order_est_build_hours,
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
            self.per_part_build_price(),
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
                QuoteLineKind::PartTotal => {
                    let _ = writeln!(
                        out,
                        "{},PartTotal,{},,,,,,{},{:.2},{:.2},{:.2},",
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
            out.push_str("\nPost-Process,Parts,Inserts,Base Cost,Quoted Price\n");
            let mut pp_cost_sum = 0.0_f64;
            let mut pp_quoted_sum = 0.0_f64;
            let mut pp_inserts_sum = 0u32;
            for row in &self.post_process_breakdown {
                pp_cost_sum += row.cost;
                pp_quoted_sum += row.quoted_price;
                if let Some(ins_qty) = row.insert_qty {
                    pp_inserts_sum = pp_inserts_sum.saturating_add(ins_qty);
                }
                let ins_cell = row
                    .insert_qty
                    .map(|q| q.to_string())
                    .unwrap_or_default();
                let _ = writeln!(
                    out,
                    "{},{},{},{:.2},{:.2}",
                    csv_cell(&row.label),
                    row.part_qty,
                    ins_cell,
                    row.cost,
                    row.quoted_price,
                );
            }
            let ins_tot = if pp_inserts_sum > 0 {
                pp_inserts_sum.to_string()
            } else {
                String::new()
            };
            let _ = writeln!(
                out,
                "Total Post-Processing,,{},{:.2},{:.2}",
                ins_tot, pp_cost_sum, pp_quoted_sum
            );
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
    compute_part_addon_items_with_context(area_cm2, 0.0, [0.0; 3], 1, 1, quoting, cfg)
}

/// Enumerate individual pre-margin finishing & insert add-on items `(label, cost_per_part, is_insert)`
/// with full part geometry, quantity, formula evaluation, and quantity decay support.
pub fn compute_part_addon_items_with_context(
    area_cm2: f64,
    volume_cm3: f64,
    size_mm: [f32; 3],
    part_qty: usize,
    build_qty: usize,
    quoting: &PartQuotingParams,
    cfg: &QuotingConfig,
) -> Vec<(String, f64, bool)> {
    let area = if area_cm2.is_finite() { area_cm2.max(0.0) } else { 0.0 };
    let vol = if volume_cm3.is_finite() { volume_cm3.max(0.0) } else { 0.0 };
    let dx = f64::from(size_mm[0]).max(0.0);
    let dy = f64::from(size_mm[1]).max(0.0);
    let dz = f64::from(size_mm[2]).max(0.0);
    let bbox_vol = (dx * dy * dz) / 1_000.0;
    let qty_f = part_qty.max(1) as f64;
    let build_qty_f = build_qty.max(1) as f64;
    let addon_decay = cfg.addon_qty_decay.multiplier_for_qty(part_qty.max(1));

    let eval_pp = |id: &str, def_base: f64, def_rate: f64| -> f64 {
        if let Some(pp) = cfg.post_process_by_id(id) {
            if !pp.enabled {
                return 0.0;
            }
            let uses_volume = formula_uses_volume(&pp.formula);
            let use_volume_rate = pp.volume_rate > 0.0
                && (matches!(
                    pp.formula,
                    FormulaTemplate::VolumeBased | FormulaTemplate::BoundingBoxVolume
                ) || (uses_volume && !formula_uses_area(&pp.formula)));
            let ctx = FormulaContext {
                base: pp.base_fee,
                rate: if use_volume_rate {
                    pp.volume_rate
                } else {
                    pp.area_rate
                },
                min_fee: pp.min_fee,
                area,
                volume: vol,
                bbox_vol,
                x: dx,
                y: dy,
                z: dz,
                qty: qty_f,
                build_qty: build_qty_f,
                hw: 0.0,
                labor: 0.0,
                dims: if id == "inspections" {
                    f64::from(quoting.inspection_dims.clamp(1, 1000))
                } else {
                    0.0
                },
            };
            let raw = if uses_volume {
                pp.formula.evaluate(&ctx)
            } else {
                pp.formula.evaluate(&ctx) + vol * pp.volume_rate.max(0.0)
            };
            let decayed = if pp.qty_decay_enabled {
                raw * addon_decay
            } else {
                raw
            };
            if pp.min_order_price > 0.0 && part_qty == build_qty {
                decayed.max(pp.min_order_price / qty_f)
            } else {
                decayed
            }
        } else {
            def_base + area * def_rate
        }
    };

    let mut items = Vec::new();
    if quoting.amt_blast {
        items.push((
            "AMT BLAST".to_owned(),
            eval_pp("amt_blast", cfg.amt_base_fee, cfg.amt_area_rate),
            false,
        ));
    }
    if quoting.dye_dipping {
        let color = quoting.dye_color.trim();
        let is_black = color.is_empty()
            || color.eq_ignore_ascii_case("black")
            || color.eq_ignore_ascii_case("ral 9005")
            || color.eq_ignore_ascii_case("ral9005");
        let label = if color.is_empty() {
            "Dye Dip".to_owned()
        } else {
            format!("Dye: {color}")
        };
        let dye_enabled = cfg.post_process_by_id("dye_dipping").is_none_or(|pp| pp.enabled);
        let mut cost = eval_pp("dye_dipping", cfg.dye_base_fee, cfg.dye_area_rate);
        if !is_black && dye_enabled {
            cost += cfg.dye_other_color_surcharge.max(0.0);
        }
        items.push((label, cost, false));
    }
    if quoting.paint_coating {
        // List paint color/finish in the breakdown, but exclude it from automated price calculations.
        items.push((quoting.paint_label(), 0.0, false));
    }
    if quoting.laser_marking {
        items.push((
            quoting.laser_label(),
            eval_pp("laser_marking", cfg.laser_base_fee, 0.0),
            false,
        ));
    }
    if quoting.serviceability_tag {
        items.push((
            "Serviceability Tag".to_owned(),
            eval_pp("serviceability_tag", 0.0, 0.0),
            false,
        ));
    }
    if quoting.inspections {
        items.push((
            "Inspections".to_owned(),
            eval_pp("inspections", 0.0, 0.0),
            false,
        ));
    }
    for ins in &quoting.inserts {
        if ins.qty_per_part > 0 {
            let thread = ins.thread.trim();
            let label = if thread.is_empty() { "Insert" } else { thread };
            let (unit_cost, decay_on) = if ins.use_db_pricing {
                if let Some(db_item) = cfg.insert_item_by_key(thread) {
                    (
                        db_item.unit_hw_cost.max(0.0) + db_item.unit_labor_cost.max(0.0),
                        db_item.qty_decay_enabled,
                    )
                } else {
                    (ins.unit_hw_cost.max(0.0) + ins.unit_labor_cost.max(0.0), false)
                }
            } else {
                (ins.unit_hw_cost.max(0.0) + ins.unit_labor_cost.max(0.0), false)
            };
            let mult = if decay_on { addon_decay } else { 1.0 };
            items.push((
                format!("{}x {label}", ins.qty_per_part),
                f64::from(ins.qty_per_part) * unit_cost * mult,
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
    let entry = MaterialEntry::from_static(&material);
    allocate_part_base_unit_costs_entry(
        groups,
        handling_cost,
        material_parts_cost,
        printing_parts_cost,
        &entry,
    )
}

/// Editable [`MaterialEntry`] variant of [`allocate_part_base_unit_costs`].
pub fn allocate_part_base_unit_costs_entry(
    groups: &[(usize, [f32; 3], f64)],
    handling_cost: f64,
    material_parts_cost: f64,
    printing_parts_cost: f64,
    material: &MaterialEntry,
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

/// Power-law handling cost (`MAX(min_per_part, ROUND(coeff * MIN(cap, N)^exp, 1)) * N`).
#[must_use]
pub fn compute_handling_cost(part_count: usize, cfg: &QuotingConfig) -> f64 {
    if part_count == 0 {
        return 0.0;
    }
    let capped_n = part_count.min(cfg.handling_cap_qty.max(1)) as f64;
    let raw_per_part = cfg.handling_coeff * capped_n.powf(cfg.handling_exp);
    let rounded_per_part = (raw_per_part * 10.0).round() / 10.0;
    rounded_per_part.max(cfg.handling_min_per_part) * (part_count as f64)
}

/// Estimate total build time in hours for a given Z height `z_mm`
/// (`ROUND(z_mm / build_rate_mm_per_hr, 1) + setup_hrs`, or `0.0` when `z_mm <= 0`).
#[must_use]
pub fn estimate_build_hours(z_mm: f64, cfg: &QuotingConfig) -> f64 {
    if !z_mm.is_finite() || z_mm <= 0.0 {
        return 0.0;
    }
    let t_build_raw = z_mm / cfg.build_rate_mm_per_hr.max(0.5);
    let t_build_rounded = (t_build_raw * 10.0).round() / 10.0;
    t_build_rounded + cfg.setup_hrs.max(0.0)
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
    let entry = MaterialEntry::from_static(&material);
    compute_pentaho_pricing_entry(
        part_count,
        outbox_mm,
        total_part_volume_cm3,
        bed_xy_mm,
        &entry,
        cfg,
    )
}

/// Editable [`MaterialEntry`] variant of [`compute_pentaho_pricing`].
pub fn compute_pentaho_pricing_entry(
    part_count: usize,
    outbox_mm: [f64; 3],
    total_part_volume_cm3: f64,
    bed_xy_mm: [f64; 2],
    material: &MaterialEntry,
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
    let handling_cost = compute_handling_cost(part_count, cfg);

    // Build time: FIXED((Z / 10) / (rate / 10), 1) + setup_hrs
    let est_build_hours = if outbox_z > 0.0 {
        estimate_build_hours(outbox_z, cfg)
    } else {
        cfg.setup_hrs.max(0.0)
    };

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

/// Return current UTC wall-clock timestamp formatted as `YYYY-MM-DD HH:MM UTC`.
pub fn current_timestamp_string() -> String {
    match std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH) {
        Ok(d) => format!("{} UTC", format_utc_timestamp(d.as_secs())),
        Err(_) => "2026-01-01 00:00 UTC".to_owned(),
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
            escape_xml(alt)
        )
    }
}

pub(crate) fn escape_xml(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&#39;")
}

fn post_process_enabled_on_part(id: &str, q: &PartQuotingParams) -> bool {
    match id {
        "amt_blast" => q.amt_blast,
        "dye_dipping" => q.dye_dipping,
        "paint_coating" => q.paint_coating,
        "laser_marking" => q.laser_marking,
        "serviceability_tag" => q.serviceability_tag,
        "inspections" => q.inspections,
        _ => false,
    }
}

fn post_process_label_matches(id: &str, label: &str, q: &PartQuotingParams) -> bool {
    match id {
        "amt_blast" => label == "AMT BLAST",
        "dye_dipping" => label == "Dye Dip" || label.starts_with("Dye: "),
        "paint_coating" => label == q.paint_label(),
        "laser_marking" => label == q.laser_label(),
        "serviceability_tag" => label == "Serviceability Tag",
        "inspections" => label == "Inspections",
        _ => false,
    }
}

fn formula_has_ident(expr: &str, targets: &[&str]) -> bool {
    expr.split(|c: char| !c.is_ascii_alphanumeric() && c != '_')
        .any(|tok| targets.iter().any(|t| tok.eq_ignore_ascii_case(t)))
}

fn formula_uses_volume(formula: &FormulaTemplate) -> bool {
    match formula {
        FormulaTemplate::VolumeBased | FormulaTemplate::BoundingBoxVolume => true,
        FormulaTemplate::Custom(expr) => {
            formula_has_ident(expr, &["volume", "vol", "bbox_vol", "bbox"])
        }
        _ => false,
    }
}

fn formula_uses_area(formula: &FormulaTemplate) -> bool {
    match formula {
        FormulaTemplate::Standard | FormulaTemplate::AreaOnly => true,
        FormulaTemplate::Custom(expr) => formula_has_ident(expr, &["area"]),
        _ => false,
    }
}

pub(crate) fn csv_cell(s: &str) -> String {
    let safe = if s.starts_with(['\t', '\r'])
        || s.trim_start().starts_with(['=', '+', '-', '@'])
    {
        format!("'{s}")
    } else {
        s.to_owned()
    };
    if safe.contains([',', '"', '\n', '\r']) {
        format!("\"{}\"", safe.replace('"', "\"\""))
    } else {
        safe
    }
}

/// Input geometry & options for live single-part / sample quoting preview.
#[derive(Debug, Clone, PartialEq)]
pub struct SamplePartQuoteInput {
    pub name: String,
    pub size_mm: [f32; 3],
    pub volume_cm3: f64,
    pub area_cm2: f64,
    pub qty: usize,
    pub quoting: PartQuotingParams,
}

impl Default for SamplePartQuoteInput {
    fn default() -> Self {
        Self {
            name: "Sample Bracket".to_owned(),
            size_mm: [50.0, 40.0, 30.0],
            volume_cm3: 25.0,
            area_cm2: 85.0,
            qty: 1,
            quoting: PartQuotingParams::default(),
        }
    }
}

/// Live breakdown returned by [`compute_sample_part_quote`].
#[derive(Debug, Clone, PartialEq)]
pub struct SamplePartQuotePreview {
    pub handling_per_part: f64,
    pub material_per_part: f64,
    pub printing_per_part: f64,
    pub base_print_quoted_before_decay: f64,
    pub part_qty_decay_multiplier: f64,
    pub base_print_quoted: f64,
    pub addon_items: Vec<(String, f64, bool)>,
    pub addons_quoted_per_part: f64,
    pub unit_price: f64,
    pub line_total: f64,
}

/// Compute a live quote breakdown for a single sample or imported part at `input.qty`.
pub fn compute_sample_part_quote(
    input: &SamplePartQuoteInput,
    bed_xy_mm: [f64; 2],
    material_id: &str,
    raw_cfg: &QuotingConfig,
) -> SamplePartQuotePreview {
    let cfg = raw_cfg.sanitized();
    let material = cfg.material_entry_by_id(material_id);
    let qty = input.qty.max(1);
    let qty_f = qty as f64;
    let dx = f64::from(input.size_mm[0]).max(1.0);
    let dy = f64::from(input.size_mm[1]).max(1.0);
    let dz = f64::from(input.size_mm[2]).max(1.0);
    // Estimate a realistic compact nesting footprint for `qty` copies on the bed.
    let cols = (bed_xy_mm[0] / dx).floor().max(1.0);
    let rows = (bed_xy_mm[1] / dy).floor().max(1.0);
    let per_layer = (cols * rows).max(1.0);
    let layers = (qty_f / per_layer).ceil().max(1.0);
    let outbox_x = (qty_f.min(cols) * dx).min(bed_xy_mm[0].max(dx));
    let outbox_y = (((qty_f / cols).ceil()).min(rows) * dy).min(bed_xy_mm[1].max(dy));
    let outbox_z = layers * dz;

    let pricing = compute_pentaho_pricing_entry(
        qty,
        [outbox_x, outbox_y, outbox_z],
        input.volume_cm3.max(0.0) * qty_f,
        bed_xy_mm,
        &material,
        &cfg,
    );

    let handling_per_part = pricing.handling_cost / qty_f;
    let material_per_part = pricing.material_parts_cost / qty_f;
    let printing_per_part = pricing.printing_parts_cost / qty_f;
    let base_cost = handling_per_part + material_per_part + printing_per_part;
    let base_before_decay = base_cost * cfg.part_margin;
    let decay_mult = cfg.part_qty_decay.multiplier_for_qty(qty);
    let base_print_quoted = (base_before_decay * decay_mult).max(cfg.part_min_price);

    let addon_items = compute_part_addon_items_with_context(
        input.area_cm2,
        input.volume_cm3,
        input.size_mm,
        qty,
        qty,
        &input.quoting,
        &cfg,
    );
    let addons_cost: f64 = addon_items.iter().map(|&(_, c, _)| c).sum();
    let addons_quoted_per_part = addons_cost * cfg.part_margin;
    let unit_price = (base_print_quoted + addons_quoted_per_part).max(cfg.part_min_price);

    SamplePartQuotePreview {
        handling_per_part,
        material_per_part,
        printing_per_part,
        base_print_quoted_before_decay: base_before_decay,
        part_qty_decay_multiplier: decay_mult,
        base_print_quoted,
        addon_items,
        addons_quoted_per_part,
        unit_price,
        line_total: unit_price * qty_f,
    }
}

#[cfg(test)]
#[path = "tests/report.rs"]
mod tests;
