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
use crate::sla_analysis::SlaPartQuoteMetrics;
use crate::studio::ProcessStudio;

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
        PostProcessOptionConfig {
            id: "cut_and_glued".to_owned(),
            label: "Cut & Glued".to_owned(),
            enabled: true,
            base_fee: 0.0,
            area_rate: 0.0,
            volume_rate: 0.0,
            min_fee: 0.0,
            min_order_price: 0.0,
            formula: FormulaTemplate::FlatPerPart,
            qty_decay_enabled: false,
        },
    ]
}

/// Editable SLA resin material entry stored in [`QuotingConfig`] (seeded from `SLA DEP MACHINES.xlsx`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SlaMaterialEntry {
    pub id: String,
    pub short_code: String,
    pub name: String,
    pub enabled: bool,
    pub density_g_cm3: f64,
    /// Resin purchase price per unit (`price_unit`: `"L"` or `"kg"`, TBD placeholder).
    pub resin_price_per_unit: f64,
    /// Pricing unit: `"L"` (per liter) or `"kg"` (per kilogram).
    pub price_unit: String,
    /// Rinse / drainage / vat waste multiplier (e.g. `1.10`).
    pub waste_factor: f64,
    /// Default layer height in millimetres (e.g. `0.10`).
    pub layer_height_mm: f32,
}

impl Default for SlaMaterialEntry {
    fn default() -> Self {
        Self {
            id: "sla_custom".to_owned(),
            short_code: "RESIN".to_owned(),
            name: "Custom SLA Resin".to_owned(),
            enabled: true,
            density_g_cm3: 1.13,
            resin_price_per_unit: 450.0,
            price_unit: "L".to_owned(),
            waste_factor: 1.10,
            layer_height_mm: 0.10,
        }
    }
}

impl SlaMaterialEntry {
    /// Convert resin price to cost per cm³ of cured part/support volume (including `waste_factor`).
    pub fn cost_per_cm3(&self) -> f64 {
        let price = if self.resin_price_per_unit.is_finite() {
            self.resin_price_per_unit.max(0.0)
        } else {
            0.0
        };
        let waste = if self.waste_factor.is_finite() {
            self.waste_factor.clamp(1.0, 5.0)
        } else {
            1.10
        };
        let density = if self.density_g_cm3.is_finite() {
            self.density_g_cm3.clamp(0.2, 5.0)
        } else {
            1.13
        };
        if self.price_unit.trim().eq_ignore_ascii_case("kg") {
            // 1 cm³ = density grams = density / 1000 kg.
            (density / 1_000.0) * price * waste
        } else {
            // 1 L = 1000 cm³.
            (price / 1_000.0) * waste
        }
    }

    /// Convert to a [`MaterialEntry`] view for unified report metadata display.
    pub fn to_material_entry(&self) -> MaterialEntry {
        MaterialEntry {
            id: self.id.clone(),
            short_code: self.short_code.clone(),
            name: self.name.clone(),
            bulk_density_g_cm3: self.density_g_cm3,
            sintered_density_g_cm3: self.density_g_cm3,
            powder_price_per_kg: self.resin_price_per_unit,
            recovery_rate: self.waste_factor,
            enabled: self.enabled,
        }
    }
}

/// Default SLA department resins seeded from `SLA DEP MACHINES.xlsx` (prices remain editable placeholders).
pub fn default_sla_materials() -> Vec<SlaMaterialEntry> {
    vec![
        SlaMaterialEntry {
            id: "sla_9120".to_owned(),
            short_code: "9120".to_owned(),
            name: "9120".to_owned(),
            enabled: true,
            density_g_cm3: 1.13,
            resin_price_per_unit: 450.0,
            price_unit: "L".to_owned(),
            waste_factor: 1.10,
            layer_height_mm: 0.10,
        },
        SlaMaterialEntry {
            id: "sla_18420".to_owned(),
            short_code: "18420".to_owned(),
            name: "18420".to_owned(),
            enabled: true,
            density_g_cm3: 1.16,
            resin_price_per_unit: 480.0,
            price_unit: "L".to_owned(),
            waste_factor: 1.10,
            layer_height_mm: 0.10,
        },
        SlaMaterialEntry {
            id: "sla_xmen".to_owned(),
            short_code: "XMEN".to_owned(),
            name: "XMEN".to_owned(),
            enabled: true,
            density_g_cm3: 1.13,
            resin_price_per_unit: 500.0,
            price_unit: "L".to_owned(),
            waste_factor: 1.10,
            layer_height_mm: 0.10,
        },
        SlaMaterialEntry {
            id: "sla_taurus".to_owned(),
            short_code: "TAURUS".to_owned(),
            name: "TAURUS".to_owned(),
            enabled: true,
            density_g_cm3: 1.13,
            resin_price_per_unit: 550.0,
            price_unit: "L".to_owned(),
            waste_factor: 1.10,
            layer_height_mm: 0.10,
        },
        SlaMaterialEntry {
            id: "sla_evolve".to_owned(),
            short_code: "EVOLVE".to_owned(),
            name: "EVOLVE".to_owned(),
            enabled: true,
            density_g_cm3: 1.12,
            resin_price_per_unit: 520.0,
            price_unit: "L".to_owned(),
            waste_factor: 1.10,
            layer_height_mm: 0.10,
        },
        SlaMaterialEntry {
            id: "sla_bio_clear".to_owned(),
            short_code: "BIO CLEAR".to_owned(),
            name: "BIO CLEAR".to_owned(),
            enabled: true,
            density_g_cm3: 1.12,
            resin_price_per_unit: 600.0,
            price_unit: "L".to_owned(),
            waste_factor: 1.10,
            layer_height_mm: 0.10,
        },
    ]
}

/// Editable per-machine SLA pricing entry stored in [`QuotingConfig`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SlaMachinePricingEntry {
    pub name: String,
    pub machine_cost_per_hr: f64,
    pub build_rate_mm_per_hr: f64,
    pub setup_hrs: f64,
    pub base_raft_z_mm: f64,
    pub support_fill_fraction: f64,
    pub build_margin: f64,
    pub part_margin: f64,
    pub part_min_price: f64,
}

impl Default for SlaMachinePricingEntry {
    fn default() -> Self {
        Self {
            name: "VIPER 1".to_owned(),
            machine_cost_per_hr: 180.0,
            build_rate_mm_per_hr: 14.0,
            setup_hrs: 0.5,
            base_raft_z_mm: 1.5,
            support_fill_fraction: 0.15,
            build_margin: 1.25,
            part_margin: 1.35,
            part_min_price: 35.0,
        }
    }
}

/// Default SLA machine pricing entries seeded for the 6 shop printers (rates remain editable TBD placeholders).
pub fn default_sla_machine_pricings() -> Vec<SlaMachinePricingEntry> {
    let mk = |name: &str, rate_hr: f64, build_mm_hr: f64| SlaMachinePricingEntry {
        name: name.to_owned(),
        machine_cost_per_hr: rate_hr,
        build_rate_mm_per_hr: build_mm_hr,
        setup_hrs: 0.5,
        base_raft_z_mm: 1.5,
        support_fill_fraction: 0.15,
        build_margin: 1.25,
        part_margin: 1.35,
        part_min_price: 35.0,
    };
    vec![
        mk("VIPER 1", 180.0, 14.0),
        mk("VIPER 2", 180.0, 14.0),
        mk("VIPER 3", 180.0, 14.0),
        mk("NEO E", 240.0, 18.0),
        mk("NEO S", 240.0, 18.0),
        mk("RAPLASS 700", 300.0, 20.0),
    ]
}

/// Editable formula templates driving SLA quoting (formulas remain TBD / editable in Quoting DB).
///
/// Hollowed parts carry no extra quoting fee (flagged only via the `"Hollow Part"` warning pill).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SlaQuoteTemplates {
    /// Part resin cost formula (context: `volume` cm³, `rate` = resin cost/cm³, `area` cm²).
    pub part_resin_formula: FormulaTemplate,
    /// Support resin cost formula (context: `support_vol` cm³, `shadow_area` cm², `rate` = resin cost/cm³).
    pub support_resin_formula: FormulaTemplate,
    /// Fallback build-time formula when RL estimate override is disabled.
    pub build_time_formula: FormulaTemplate,
    /// Per-part base quote formula override (empty / default uses standard allocation).
    pub part_price_formula: FormulaTemplate,
    /// Free-text estimator notes (e.g. TBD pricing notes).
    pub unit_notes: String,
}

impl Default for SlaQuoteTemplates {
    fn default() -> Self {
        Self {
            part_resin_formula: FormulaTemplate::Custom("volume * rate".to_owned()),
            support_resin_formula: FormulaTemplate::Custom("support_vol * rate".to_owned()),
            build_time_formula: FormulaTemplate::Custom("base + z / max(rate, 0.5)".to_owned()),
            part_price_formula: FormulaTemplate::Standard,
            unit_notes: "SLA quoting formulas are editable templates (pricing TBD). No extra fee for hollowed parts.".to_owned(),
        }
    }
}

/// Default SLA post-processing options (includes Laser Marking; excludes AMT BLAST & Dye Dipping).
pub fn default_sla_post_processes() -> Vec<PostProcessOptionConfig> {
    vec![
        PostProcessOptionConfig {
            id: "support_removal".to_owned(),
            label: "Support Removal".to_owned(),
            enabled: true,
            base_fee: 15.0,
            area_rate: 0.35,
            volume_rate: 0.0,
            min_fee: 0.0,
            min_order_price: 0.0,
            formula: FormulaTemplate::Custom("base + shadow_area * rate".to_owned()),
            qty_decay_enabled: false,
        },
        PostProcessOptionConfig {
            id: "wash_and_cure".to_owned(),
            label: "IPA Wash & UV Cure".to_owned(),
            enabled: true,
            base_fee: 10.0,
            area_rate: 0.0,
            volume_rate: 0.05,
            min_fee: 0.0,
            min_order_price: 0.0,
            formula: FormulaTemplate::VolumeBased,
            qty_decay_enabled: false,
        },
        PostProcessOptionConfig {
            id: "wet_sand_polish".to_owned(),
            label: "Wet Sand / Polish".to_owned(),
            enabled: true,
            base_fee: 30.0,
            area_rate: 0.25,
            volume_rate: 0.0,
            min_fee: 0.0,
            min_order_price: 0.0,
            formula: FormulaTemplate::Standard,
            qty_decay_enabled: false,
        },
        PostProcessOptionConfig {
            id: "clear_coat".to_owned(),
            label: "Clear Coat".to_owned(),
            enabled: true,
            base_fee: 25.0,
            area_rate: 0.20,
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
            formula: FormulaTemplate::Custom("base + dims * rate".to_owned()),
            qty_decay_enabled: false,
        },
        PostProcessOptionConfig {
            id: "cut_and_glued".to_owned(),
            label: "Cut & Glued".to_owned(),
            enabled: true,
            base_fee: 0.0,
            area_rate: 0.0,
            volume_rate: 0.0,
            min_fee: 0.0,
            min_order_price: 0.0,
            formula: FormulaTemplate::FlatPerPart,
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

/// Language & direction used for exported HTML quote sheets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum QuoteLanguage {
    #[default]
    English,
    Hebrew,
}

impl QuoteLanguage {
    pub const ALL: [Self; 2] = [Self::English, Self::Hebrew];

    pub const fn label(self) -> &'static str {
        match self {
            Self::English => "EN (LTR)",
            Self::Hebrew => "HE (RTL)",
        }
    }
}

const fn default_true() -> bool {
    true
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
    /// Include internal direct costs, markups, and the compact 2022 calculation basis block
    /// on Page 2 (HTML/PDF). Controlled by checkbox in the Quote modal & Quoting DB.
    #[serde(default = "default_true")]
    pub include_calculation_sheet: bool,
    /// Optional markup multiplier applied to post-processing & inserts.
    /// `None` keeps legacy behavior (inherits `part_margin`). Set `Some(1.0)` for no markup.
    #[serde(default)]
    pub post_process_margin: Option<f64>,
    /// Output language/direction for exported HTML quote sheets (default English LTR).
    #[serde(default)]
    pub quote_language: QuoteLanguage,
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
    /// Editable SLA resin catalog (seeded from `SLA DEP MACHINES.xlsx`).
    #[serde(default = "default_sla_materials")]
    pub sla_materials: Vec<SlaMaterialEntry>,
    /// Editable SLA machine pricing presets (seeded for shop SLA printers).
    #[serde(default = "default_sla_machine_pricings")]
    pub sla_machines: Vec<SlaMachinePricingEntry>,
    /// Editable SLA post-processing rules & formula templates (excludes AMT BLAST & Dye Dipping).
    #[serde(default = "default_sla_post_processes")]
    pub sla_post_processes: Vec<PostProcessOptionConfig>,
    /// Editable SLA quoting formula templates (pricing TBD).
    #[serde(default)]
    pub sla_quote_templates: SlaQuoteTemplates,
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
            include_calculation_sheet: true,
            post_process_margin: None,
            quote_language: QuoteLanguage::English,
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
            sla_materials: default_sla_materials(),
            sla_machines: default_sla_machine_pricings(),
            sla_post_processes: default_sla_post_processes(),
            sla_quote_templates: SlaQuoteTemplates::default(),
        }
    }
}

impl QuotingConfig {
    /// Construct a config initialized from `job`'s active studio and machine preset.
    pub fn for_job(job: &BuildJob) -> Self {
        let mut cfg = Self::default();
        cfg.apply_machine_defaults_for_studio(job.studio, &job.machine);
        cfg
    }

    /// Effective markup multiplier applied to post-processing & inserts.
    /// Returns `post_process_margin` when explicitly set, otherwise inherits `part_margin`.
    pub fn effective_post_process_margin(&self) -> f64 {
        match self.post_process_margin {
            Some(m) if m.is_finite() => m.clamp(1.0, 20.0),
            _ => if self.part_margin.is_finite() {
                self.part_margin.clamp(1.0, 20.0)
            } else {
                1.3
            },
        }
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

    /// Look up a post-processing option config by `id` (SLS catalog).
    pub fn post_process_by_id(&self, id: &str) -> Option<&PostProcessOptionConfig> {
        self.post_processes.iter().find(|p| p.id == id)
    }

    /// Look up an SLA resin material by `id` from `self.sla_materials`, falling back to `9120`.
    pub fn sla_material_by_id(&self, id: &str) -> SlaMaterialEntry {
        if let Some(m) = self
            .sla_materials
            .iter()
            .find(|m| m.id.eq_ignore_ascii_case(id) || m.short_code.eq_ignore_ascii_case(id))
        {
            return m.clone();
        }
        if let Some(m) = self.sla_materials.first() {
            return m.clone();
        }
        default_sla_materials()
            .into_iter()
            .next()
            .unwrap_or_default()
    }

    /// Look up an SLA post-processing option config by `id`.
    pub fn sla_post_process_by_id(&self, id: &str) -> Option<&PostProcessOptionConfig> {
        self.sla_post_processes.iter().find(|p| p.id == id)
    }

    /// Studio-aware post-processing lookup.
    pub fn post_process_for_studio(
        &self,
        studio: ProcessStudio,
        id: &str,
    ) -> Option<&PostProcessOptionConfig> {
        match studio {
            ProcessStudio::Sls => self.post_process_by_id(id),
            ProcessStudio::Sla => self.sla_post_process_by_id(id),
        }
    }

    /// Studio-aware material display name lookup.
    pub fn material_name_for_studio(&self, studio: ProcessStudio, id: &str) -> String {
        match studio {
            ProcessStudio::Sls => self.material_entry_by_id(id).name,
            ProcessStudio::Sla => self.sla_material_by_id(id).name,
        }
    }

    /// Overwrite machine-dependent rate/margin fields for `studio` and `machine`.
    pub fn apply_machine_defaults_for_studio(
        &mut self,
        studio: ProcessStudio,
        machine: &MachineProfile,
    ) {
        match studio {
            ProcessStudio::Sls => self.apply_machine_defaults(machine),
            ProcessStudio::Sla => {
                let m_name = machine.name();
                let m_lower = m_name.to_ascii_lowercase();
                if let Some(entry) = self
                    .sla_machines
                    .iter()
                    .find(|e| e.name.eq_ignore_ascii_case(m_name))
                    .or_else(|| {
                        self.sla_machines.iter().find(|e| {
                            let en = e.name.to_ascii_lowercase();
                            (!en.is_empty() && m_lower.contains(&en)) || en.contains(&m_lower)
                        })
                    })
                {
                    self.machine_cost_per_hr = entry.machine_cost_per_hr;
                    self.build_rate_mm_per_hr = entry.build_rate_mm_per_hr;
                    self.setup_hrs = entry.setup_hrs;
                    self.pillow_z_mm = entry.base_raft_z_mm;
                    self.build_margin = entry.build_margin;
                    self.part_margin = entry.part_margin;
                    self.part_min_price = entry.part_min_price;
                    return;
                }
                let def = SlaMachinePricingEntry::default();
                self.machine_cost_per_hr = def.machine_cost_per_hr;
                self.build_rate_mm_per_hr = def.build_rate_mm_per_hr;
                self.setup_hrs = def.setup_hrs;
                self.pillow_z_mm = def.base_raft_z_mm;
                self.build_margin = def.build_margin;
                self.part_margin = def.part_margin;
                self.part_min_price = def.part_min_price;
            }
        }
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

        let sla_materials = if self.sla_materials.is_empty() {
            default_sla_materials()
        } else {
            self.sla_materials
                .iter()
                .map(|m| SlaMaterialEntry {
                    id: m.id.trim().to_owned(),
                    short_code: m.short_code.trim().to_owned(),
                    name: m.name.trim().to_owned(),
                    enabled: m.enabled,
                    density_g_cm3: clamp(m.density_g_cm3, 1.13, 0.2, 5.0),
                    resin_price_per_unit: clamp(m.resin_price_per_unit, 450.0, 0.0, 100_000.0),
                    price_unit: if m.price_unit.trim().eq_ignore_ascii_case("kg") {
                        "kg".to_owned()
                    } else {
                        "L".to_owned()
                    },
                    waste_factor: clamp(m.waste_factor, 1.10, 1.0, 5.0),
                    layer_height_mm: if m.layer_height_mm.is_finite() {
                        m.layer_height_mm.clamp(0.02, 0.5)
                    } else {
                        0.10
                    },
                })
                .collect()
        };
        let sla_machines = if self.sla_machines.is_empty() {
            default_sla_machine_pricings()
        } else {
            self.sla_machines
                .iter()
                .map(|m| SlaMachinePricingEntry {
                    name: m.name.trim().to_owned(),
                    machine_cost_per_hr: clamp(m.machine_cost_per_hr, 180.0, 0.0, 100_000.0),
                    build_rate_mm_per_hr: clamp(m.build_rate_mm_per_hr, 14.0, 0.5, 500.0),
                    setup_hrs: clamp(m.setup_hrs, 0.5, 0.0, 100.0),
                    base_raft_z_mm: clamp(m.base_raft_z_mm, 1.5, 0.0, 50.0),
                    support_fill_fraction: clamp(m.support_fill_fraction, 0.15, 0.01, 1.0),
                    build_margin: clamp(m.build_margin, 1.25, 1.0, 20.0),
                    part_margin: clamp(m.part_margin, 1.35, 1.0, 20.0),
                    part_min_price: clamp(m.part_min_price, 35.0, 0.0, 100_000.0),
                })
                .collect()
        };
        let sla_post_processes = if self.sla_post_processes.is_empty() {
            default_sla_post_processes()
        } else {
            let mut list: Vec<PostProcessOptionConfig> = self
                .sla_post_processes
                .iter()
                // Never include SLS-only AMT BLAST or Dye Dipping in SLA post-processing.
                .filter(|p| p.id != "amt_blast" && p.id != "dye_dipping")
                .map(|p| PostProcessOptionConfig {
                    id: p.id.trim().to_owned(),
                    label: p.label.trim().to_owned(),
                    enabled: p.enabled,
                    base_fee: clamp(p.base_fee, 0.0, 0.0, 10_000.0),
                    area_rate: clamp(p.area_rate, 0.0, 0.0, 1_000.0),
                    volume_rate: clamp(p.volume_rate, 0.0, 0.0, 1_000.0),
                    min_fee: clamp(p.min_fee, 0.0, 0.0, 10_000.0),
                    min_order_price: clamp(p.min_order_price, 0.0, 0.0, 100_000.0),
                    formula: p.formula.clone(),
                    qty_decay_enabled: p.qty_decay_enabled,
                })
                .collect();
            for def in default_sla_post_processes() {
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
            include_calculation_sheet: self.include_calculation_sheet,
            post_process_margin: self
                .post_process_margin
                .filter(|v| v.is_finite())
                .map(|v| v.clamp(1.0, 20.0)),
            quote_language: self.quote_language,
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
            sla_materials,
            sla_machines,
            sla_post_processes,
            sla_quote_templates: self.sla_quote_templates.clone(),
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

/// Optional quoting scope, per-row order quantity overrides, pre-computed manifold flags,
/// SLA support metrics, and RL build-time override passed to [`BuildReport::generate_with_options`].
#[derive(Debug, Clone, PartialEq, Default)]
pub struct QuoteOptions {
    /// How overflow parts and multi-bed quantities are priced.
    pub scope: QuoteScope,
    /// Optional manual order quantity overrides keyed by a group's representative instance ID (`instance_ids[0]`).
    pub order_qty_overrides: HashMap<u32, usize>,
    /// Optional pre-computed watertight-manifold flags keyed by `PartId.0`, avoiding repeated
    /// full-mesh manifold analysis during interactive UI refreshes.
    pub manifold_by_part: HashMap<u32, bool>,
    /// Optional per-part SLA support metrics keyed by `PartId.0` (`support_area`, `support_vol`, `shadow_area`).
    pub sla_summary_by_part: HashMap<u32, SlaPartQuoteMetrics>,
    /// Optional learned build-time override (hours) from [`crate::time_model::AdaptiveTimeModel`].
    pub estimated_build_hours_override: Option<f64>,
}

/// Per-part pre-markup cost allocation breakdown (single source of truth for Page 2 audit).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PartAllocationBreakdown {
    pub handling_per_part: f64,
    pub material_per_part: f64,
    pub printing_per_part: f64,
    pub pre_margin_base: f64,
    pub qty_decay_mult: f64,
    pub min_floor_applied: bool,
    pub base_unit_price: f64,
}

/// Exact numeric bridge tying Page 1 `margin_parts_price` to Page 2 `parts_table_total()`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct QuoteReconciliation {
    pub page1_print_parts: f64,
    pub qty_decay_delta: f64,
    pub min_floor_delta: f64,
    pub base_print_total: f64,
    pub addons_pre_markup_total: f64,
    pub addons_quoted_total: f64,
    pub min_order_shortfall_pre_markup: f64,
    pub min_order_shortfall_quoted: f64,
    pub page2_grand_total: f64,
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
    /// Exact pre-markup cost shares (`Handling`, `Material`, `Printing`), decay, and floor flag.
    pub allocation: PartAllocationBreakdown,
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
    /// Total pre-markup cost across all included parts (incl. any batch `min_order_price` shortfall).
    pub cost: f64,
    /// Total price after applying `QuotingConfig::effective_post_process_margin()`.
    pub quoted_price: f64,
    /// Concise human-readable active rule description (pre-markup).
    pub rule_summary: String,
    /// Pre-markup shortfall added to satisfy a batch `min_order_price`, if triggered (`0.0` otherwise).
    pub shortfall_pre_markup: f64,
}

/// Complete SLS/SLA build report and quotation generated from a `BuildJob`.
#[derive(Debug, Clone, PartialEq)]
pub struct BuildReport {
    pub studio: ProcessStudio,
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
    /// Parts bounding-box powder weight (`P_BB`, kg) used for the Parts material basis.
    pub parts_bbox_weight_kg: f64,
    /// Bottom powder pillow volume in liters.
    pub pillow_liters: f64,
    /// Unsintered bed cake volume in liters (`M_BB - V_PARTS`).
    pub unsintered_bed_liters: f64,
    /// Unsintered parts-bbox volume in liters (`P_BB - V_PARTS`).
    pub unsintered_pbb_liters: f64,
    /// Platform packing density (`V_PARTS / M_BB × 100`, %).
    pub platform_density_pct: f64,
    /// Parts bounding-box density (`V_PARTS / P_BB × 100`, %).
    pub part_bbox_density_pct: f64,
    /// XY footprint utilization `(outbox_x × outbox_y) / (bed_x × bed_y)` clamped to `[0, 1]`.
    pub footprint_ratio: f64,
    /// Unrounded vertical print time (`outbox_z / build_rate_mm_per_hr`) in hours.
    pub t_build_raw_hrs: f64,
    /// Rounded vertical print time before adding `setup_hrs`.
    pub t_build_rounded_hrs: f64,
    /// Estimated build time (`T_BUILD + setup_hrs`) in hours.
    pub est_build_hours: f64,
    /// Unrounded per-part handling value from the power-law curve.
    pub handling_per_part_raw: f64,
    /// Effective per-part handling value after rounding and `handling_min_per_part` floor.
    pub handling_per_part_effective: f64,
    /// `true` when `handling_min_per_part` clamped the power-law curve upward.
    pub handling_floor_hit: bool,
    /// Sum of pre-markup batch `min_order_price` shortfalls added across post-processes.
    pub min_order_shortfall_pre_markup: f64,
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
    /// Captured detail images and notes keyed by `part_id` for the dedicated Page 3 appendix.
    pub part_detail_images: HashMap<u32, Vec<crate::model::PartDetailImage>>,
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
        let studio = job.studio;
        let sla_material_opt = if studio == ProcessStudio::Sla {
            Some(config.sla_material_by_id(&job.material_id))
        } else {
            None
        };
        let material = match &sla_material_opt {
            Some(sla_m) => sla_m.to_material_entry(),
            None => config.material_entry_by_id(&job.material_id),
        };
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

        let sinterbox_groups = if studio.capabilities().sinterbox {
            job.sinterbox_group_summaries()
        } else {
            HashMap::new()
        };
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
                    finishing_badges: eff_quoting.badges_for_studio(studio),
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
            let sla_metrics = options
                .sla_summary_by_part
                .get(&group.part_id)
                .copied()
                .unwrap_or_default();
            let addon_items = compute_part_addon_items_for_studio(
                studio,
                group.area_cm2,
                group.volume_cm3,
                group.size_mm,
                group.qty,
                order_part_count,
                &group.quoting,
                &config,
                sla_metrics,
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
        let mut pp_shortfalls: HashMap<String, f64> = HashMap::new();
        let mut min_order_shortfall_pre_markup = 0.0_f64;
        let active_pp_list = match studio {
            ProcessStudio::Sls => &config.post_processes,
            ProcessStudio::Sla => &config.sla_post_processes,
        };
        for pp in active_pp_list {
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
                let shortfall_total = pp.min_order_price - batch_total;
                let shortfall_per_part = shortfall_total / (batch_qty as f64);
                *pp_shortfalls.entry(pp.id.clone()).or_insert(0.0) += shortfall_total;
                min_order_shortfall_pre_markup += shortfall_total;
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
        let mut bed_pricing = compute_pentaho_pricing_entry(
            if n_bed > 0 { n_bed } else { order_part_count },
            outbox_mm,
            bed_vol_cm3,
            [f64::from(machine_size_mm[0]), f64::from(machine_size_mm[1])],
            &material,
            &config,
        );
        // Apply optional RL build-time override when provided.
        if let Some(override_hrs) = options
            .estimated_build_hours_override
            .filter(|h| h.is_finite() && *h > 0.0)
            && (n_bed > 0 || order_part_count > 0)
        {
            bed_pricing.est_build_hours = override_hrs;
            bed_pricing.printing_build_cost = override_hrs * config.machine_cost_per_hr;
            bed_pricing.printing_parts_cost =
                bed_pricing.printing_build_cost * bed_pricing.footprint_ratio;
        }
        // In SLA Studio, evaluate editable resin & support formula templates (pricing TBD).
        if let Some(sla_mat) = &sla_material_opt
            && (n_bed > 0 || order_part_count > 0)
        {
            let rate = sla_mat.cost_per_cm3();
            let mut total_part_resin_cost = 0.0_f64;
            let mut total_support_resin_cost = 0.0_f64;
            for g in &part_groups {
                let m = options
                    .sla_summary_by_part
                    .get(&g.part_id)
                    .copied()
                    .unwrap_or_default();
                let ctx = FormulaContext {
                    base: 0.0,
                    rate,
                    min_fee: 0.0,
                    area: g.area_cm2,
                    volume: g.volume_cm3,
                    bbox_vol: (f64::from(g.size_mm[0])
                        * f64::from(g.size_mm[1])
                        * f64::from(g.size_mm[2]))
                        / 1_000.0,
                    x: f64::from(g.size_mm[0]),
                    y: f64::from(g.size_mm[1]),
                    z: f64::from(g.size_mm[2]),
                    qty: g.qty.max(1) as f64,
                    build_qty: order_part_count.max(1) as f64,
                    hw: 0.0,
                    labor: 0.0,
                    dims: 0.0,
                    support_area: m.support_area_cm2,
                    support_vol: m.support_vol_cm3,
                    shadow_area: m.shadow_area_cm2,
                };
                let on_bed_q = if n_bed > 0 { g.on_bed_qty } else { g.qty } as f64;
                total_part_resin_cost +=
                    config.sla_quote_templates.part_resin_formula.evaluate(&ctx) * on_bed_q;
                total_support_resin_cost +=
                    config.sla_quote_templates.support_resin_formula.evaluate(&ctx) * on_bed_q;
            }
            let sla_mat_cost = total_part_resin_cost + total_support_resin_cost;
            bed_pricing.material_build_cost = sla_mat_cost;
            bed_pricing.material_parts_cost = sla_mat_cost;
        }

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

        let pp_margin = config.effective_post_process_margin();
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
        let group_allocs = allocate_part_cost_components_entry(
            &group_metrics,
            handling_cost,
            material_parts_cost,
            printing_parts_cost,
            &material,
            &config,
        );
        for (row, &g_idx) in included_parts.iter_mut().zip(&included_part_group_indices) {
            let base_unit = group_allocs
                .get(g_idx)
                .map_or(0.0, |a| a.base_unit_price);
            row.unit_price = base_unit + row.addons_cost * pp_margin;
        }

        // Consolidate quote lines per part prototype; always itemize each post-process / insert
        // option as its own add-on line so every post-process price is broken out clearly.
        let mut quote_lines = Vec::with_capacity(part_groups.len());
        let mut part_rows = Vec::with_capacity(part_groups.len());
        let mut post_process_breakdown: Vec<PostProcessBreakdownRow> = Vec::new();
        let mut pp_index: HashMap<String, usize> = HashMap::new();
        for (g_idx, group) in part_groups.into_iter().enumerate() {
            let qty_f = group.qty as f64;
            let allocation = group_allocs.get(g_idx).copied().unwrap_or_default();
            let base_unit = allocation.base_unit_price;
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
                    allocation,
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
                    let addon_unit = cost * pp_margin;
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
                            row.quoted_price = row.cost * pp_margin;
                        }
                    } else {
                        let idx = post_process_breakdown.len();
                        pp_index.insert(summary_label.clone(), idx);
                        let total_cost = cost * qty_f;
                        let (rule_summary, shortfall_pre_markup) =
                            describe_breakdown_rule(
                                &summary_label,
                                is_insert,
                                &group.quoting,
                                &config,
                                &pp_shortfalls,
                            );
                        post_process_breakdown.push(PostProcessBreakdownRow {
                            label: summary_label,
                            part_qty: group.qty,
                            insert_qty: line_insert_qty,
                            cost: total_cost,
                            quoted_price: total_cost * pp_margin,
                            rule_summary,
                            shortfall_pre_markup,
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
                    allocation,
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

        let handling_capped_n = order_part_count.min(config.handling_cap_qty.max(1)) as f64;
        let handling_per_part_raw = if order_part_count == 0 {
            0.0
        } else {
            config.handling_coeff * handling_capped_n.powf(config.handling_exp)
        };
        let handling_rounded = (handling_per_part_raw * 10.0).round() / 10.0;
        let handling_per_part_effective = if order_part_count == 0 {
            0.0
        } else {
            handling_rounded.max(config.handling_min_per_part)
        };
        let handling_floor_hit = order_part_count > 0 && handling_rounded < config.handling_min_per_part;
        let t_build_raw_hrs = if outbox_mm[2] > 0.0 {
            outbox_mm[2] / config.build_rate_mm_per_hr.max(0.5)
        } else {
            0.0
        };
        let t_build_rounded_hrs = (t_build_raw_hrs * 10.0).round() / 10.0;

        let mut part_detail_images: HashMap<u32, Vec<crate::model::PartDetailImage>> = HashMap::new();
        for row in &part_rows {
            if part_detail_images.contains_key(&row.part_id) {
                continue;
            }
            if let Some(proto) = job.part(crate::model::PartId(row.part_id))
                && !proto.detail_images.is_empty()
            {
                part_detail_images.insert(row.part_id, proto.detail_images.clone());
            }
        }

        Self {
            studio,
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
            parts_bbox_weight_kg: bed_pricing.parts_bbox_weight_kg,
            pillow_liters: bed_pricing.pillow_liters,
            unsintered_bed_liters: bed_pricing.unsintered_bed_liters,
            unsintered_pbb_liters: bed_pricing.unsintered_pbb_liters,
            platform_density_pct: bed_pricing.platform_density_pct,
            part_bbox_density_pct: bed_pricing.part_bbox_density_pct,
            footprint_ratio: bed_pricing.footprint_ratio,
            t_build_raw_hrs,
            t_build_rounded_hrs,
            est_build_hours: bed_pricing.est_build_hours,
            handling_per_part_raw,
            handling_per_part_effective,
            handling_floor_hit,
            min_order_shortfall_pre_markup,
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
            part_detail_images,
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

    /// Share of `total_parts_cost` attributable to the handling curve (`0..=100`).
    pub fn handling_share_of_parts_pct(&self) -> f64 {
        if self.total_parts_cost > 1e-9 {
            (self.handling_cost / self.total_parts_cost) * 100.0
        } else {
            0.0
        }
    }

    /// Build the exact numeric reconciliation bridge between Page 1 `margin_parts_price`
    /// and Page 2 `parts_table_total()`.
    pub fn reconciliation(&self) -> QuoteReconciliation {
        let pp_margin = self.config.effective_post_process_margin();
        let mut qty_decay_delta = 0.0_f64;
        let mut min_floor_delta = 0.0_f64;
        let mut base_print_total = 0.0_f64;
        for row in &self.part_rows {
            let qf = row.qty as f64;
            let pre_decay = row.allocation.pre_margin_base * self.config.part_margin;
            let after_decay = pre_decay * row.allocation.qty_decay_mult;
            qty_decay_delta += (after_decay - pre_decay) * qf;
            if row.allocation.base_unit_price > after_decay + 1e-9 {
                min_floor_delta += (row.allocation.base_unit_price - after_decay) * qf;
            }
            base_print_total += row.base_unit_price * qf;
        }
        let addons_pre_markup_total = self.addons_total_cost;
        let addons_quoted_total = addons_pre_markup_total * pp_margin;
        let min_order_shortfall_pre_markup = self.min_order_shortfall_pre_markup;
        let min_order_shortfall_quoted = min_order_shortfall_pre_markup * pp_margin;
        QuoteReconciliation {
            page1_print_parts: self.margin_parts_price,
            qty_decay_delta,
            min_floor_delta,
            base_print_total,
            addons_pre_markup_total,
            addons_quoted_total,
            min_order_shortfall_pre_markup,
            min_order_shortfall_quoted,
            page2_grand_total: self.parts_table_total(),
        }
    }

    /// Render a print-optimized 2-page A4 HTML quote sheet (English LTR or Hebrew RTL).
    /// Page 1 fits strictly on one A4 sheet; Page 2 flows to Page 3+ only when parts overflow.
    pub fn to_html(&self) -> String {
        let is_he = self.config.quote_language == QuoteLanguage::Hebrew;
        let show_internal = self.config.include_calculation_sheet;
        let lang_attr = if is_he { "he" } else { "en" };
        let dir_attr = if is_he { "rtl" } else { "ltr" };
        let cur = escape_xml(&self.config.currency_code);
        let cur_disp = if is_he && self.config.currency_code.eq_ignore_ascii_case("ILS") {
            "₪".to_owned()
        } else {
            cur.clone()
        };
        let pp_margin = self.config.effective_post_process_margin();
        let recon = self.reconciliation();
        let unique_count = self.part_rows.len();
        let total_parts = self.order_part_count;
        let scope_pill = html_scope_pill(self, is_he);
        let unit_mm = if is_he { "מ״מ" } else { "mm" };
        let unit_kg = if is_he { "ק״ג" } else { "kg" };
        let unit_hr = if is_he { "שע׳" } else { "h" };
        let unit_cm3 = if is_he { "סמ״ק" } else { "cm³" };
        let unit_cm2 = if is_he { "סמ״ר" } else { "cm²" };

        let l = QuoteLabels::for_lang(is_he);
        let header_brand = match &self.logo_png {
            Some(bytes) if !bytes.is_empty() => {
                let b64 = encode_base64(bytes);
                format!(
                    "<img class=\"brand-logo\" src=\"data:image/png;base64,{b64}\" alt=\"{}\">",
                    escape_xml(&self.config.company_name)
                )
            }
            _ => {
                let mark: String = self
                    .config
                    .company_name
                    .split_whitespace()
                    .filter_map(|w| w.chars().next())
                    .take(2)
                    .collect();
                let mark = if mark.is_empty() { "NC".to_owned() } else { mark.to_uppercase() };
                format!(
                    "<div class=\"brand-mark\" aria-hidden=\"true\">{}</div>\
                     <div><div class=\"brand-name\"><span class=\"ltr-inline\">{}</span></div>\
                     <div class=\"brand-sub\">{}</div></div>",
                    escape_xml(&mark),
                    escape_xml(&self.config.company_name),
                    l.brand_sub,
                )
            }
        };

        let baseline_pill_html = if show_internal {
            format!("<span class=\"pill pill-baseline internal-only\">{}</span>", l.baseline_pill)
        } else {
            String::new()
        };
        let toolbar_toggle_html = if show_internal {
            format!(
                "<label><input type=\"checkbox\" checked onchange=\"document.body.classList.toggle('hide-internal', !this.checked)\"> {}</label>",
                l.toggle_calc
            )
        } else {
            String::new()
        };

        let mut meta_items = Vec::new();
        if !self.metadata.customer.trim().is_empty() {
            meta_items.push(format!(
                "<span><strong>{}:</strong> {}</span>",
                l.customer,
                escape_xml(self.metadata.customer.trim())
            ));
        }
        if !self.metadata.bed_name.trim().is_empty() {
            meta_items.push(format!(
                "<span><strong>{}:</strong> <span class=\"ltr\">{}</span></span>",
                l.bed,
                escape_xml(self.metadata.bed_name.trim())
            ));
        }
        if !self.metadata.prepared_by.trim().is_empty() {
            meta_items.push(format!(
                "<span><strong>{}:</strong> {}</span>",
                l.prepared_by,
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
                    "<span class=\"meta-note\"><strong>{}:</strong> {}</span>",
                    l.notes,
                    escape_xml(self.metadata.notes.trim())
                )
            };
            format!(
                "<section class=\"meta-bar\" aria-label=\"{}\">{}{notes_html}</section>",
                l.meta_aria,
                meta_items.join("")
            )
        };

        let quote_num_html = if self.metadata.quote_number.trim().is_empty() {
            String::new()
        } else {
            format!(
                "<span class=\"doc-tag\"><span class=\"ltr\">{}</span></span>",
                escape_xml(self.metadata.quote_number.trim())
            )
        };

        let display_hours = if self.is_multi_bed_order() {
            self.order_est_build_hours
        } else {
            self.est_build_hours
        };
        let time_sub = if self.is_multi_bed_order() {
            format!(
                "{} {} &middot; {} {}",
                format_money_1dp(self.est_build_hours),
                if is_he { "שע׳ למגש" } else { "h/bed" },
                self.total_builds,
                if is_he { "הדפסות" } else { "builds" },
            )
        } else if is_he {
            format!(
                "גובה <span class=\"ltr\">{:.1}</span> מ״מ + <span class=\"ltr\">{:.1}</span> שע׳ הכנה",
                self.outbox_mm[2], self.config.setup_hrs
            )
        } else {
            format!(
                "{:.1} mm @ {:.0} mm/h + {:.1} h setup",
                self.outbox_mm[2], self.config.build_rate_mm_per_hr, self.config.setup_hrs
            )
        };
        let order_scope_row_html = if self.is_multi_bed_order() {
            format!(
                "          <tr><td class=\"lbl\">{}</td><td class=\"val\">{}</td></tr>\n",
                l.order_scope,
                escape_xml(&self.order_scope_summary())
            )
        } else {
            String::new()
        };

        let internal_cost_rows_html = if show_internal {
            format!(
                "            <tr class=\"row-sub internal-only\"><td class=\"lbl\">{}</td><td class=\"num col-build\"><span class=\"ltr\">{}</span></td><td class=\"num\"><span class=\"ltr\">{}</span></td></tr>\n\
                 <tr class=\"row-mult internal-only\"><td class=\"lbl\">{}</td><td class=\"num col-build\"><span class=\"ltr\">&times;{:.2}</span></td><td class=\"num\"><span class=\"ltr\">&times;{:.2}</span></td></tr>\n",
                l.direct_cost_lbl,
                format_money_1dp(self.total_build_cost),
                format_money_1dp(self.total_parts_cost),
                l.markup_lbl,
                self.config.build_margin,
                self.config.part_margin,
            )
        } else {
            String::new()
        };

        let views_html = if self.views.has_any() {
            let iso_dim = format!(
                "{} <span class=\"ltr\">{:.1}</span> {unit_mm}",
                l.height_lbl, self.outbox_mm[2]
            );
            let front_dim = format!(
                "<span class=\"ltr\">{:.1} &times; {:.1}</span> {unit_mm}",
                self.outbox_mm[0], self.outbox_mm[2]
            );
            let top_dim = format!(
                "{} <span class=\"ltr\">{:.1}%</span>",
                l.util_short,
                self.footprint_ratio * 100.0
            );
            let side_dim = format!(
                "<span class=\"ltr\">{:.1} &times; {:.1}</span> {unit_mm}",
                self.outbox_mm[1], self.outbox_mm[2]
            );
            let fig = |png: &[u8], cap: &str, dim: &str| {
                let inner = if png.is_empty() {
                    String::new()
                } else {
                    let b64 = encode_base64(png);
                    format!(
                        "<img src=\"data:image/png;base64,{b64}\" alt=\"{}\">",
                        escape_xml(cap)
                    )
                };
                format!(
                    "<figure class=\"view-box\"><div class=\"view-canvas\">{inner}</div>\
                     <figcaption><span>{cap}</span><span class=\"dim\">{dim}</span></figcaption></figure>"
                )
            };
            format!(
                "<section class=\"views-section\" aria-label=\"{}\">\
                   <div class=\"views-section-head\">\
                     <span>{}</span>\
                     <span class=\"hint\">{} <span class=\"ltr\">{}</span> ({}: <span class=\"ltr\">20</span> {unit_mm})</span>\
                   </div>\
                   <div class=\"views-grid\">\
                     {}\
                     <div class=\"views-right\">{}{}{}</div>\
                   </div>\
                 </section>",
                l.views_title,
                l.views_title,
                l.views_hint_prefix,
                escape_xml(&self.machine_name),
                l.grid_lbl,
                fig(&self.views.iso_png, l.view_iso, &iso_dim),
                fig(&self.views.front_png, l.view_front, &front_dim),
                fig(&self.views.top_png, l.view_top, &top_dim),
                fig(&self.views.side_png, l.view_side, &side_dim),
            )
        } else {
            String::new()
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
            let finish_html = if row.finish_summary.trim().is_empty() {
                "<span class=\"muted\">&mdash;</span>".to_owned()
            } else {
                let chips: Vec<String> = row
                    .finish_summary
                    .split(", ")
                    .map(|chip| {
                        let is_manual = chip.starts_with("Paint:");
                        let cls = if is_manual { "ftag ftag-manual" } else { "ftag" };
                        format!("<span class=\"{cls}\">{}</span>", escape_xml(chip))
                    })
                    .collect();
                format!("<div class=\"finish-tags\">{}</div>", chips.join(""))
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
                    "<span class=\"qty-main\">{}</span><div class=\"part-sub\">{}/{}</div>",
                    row.qty,
                    row.on_bed_qty,
                    if is_he { "מגש" } else { "bed" }
                )
            } else {
                format!("<span class=\"qty-main\">{}</span>", row.qty)
            };
            let split_sub = if row.addons_unit_price > 1e-6 {
                format!(
                    "<div class=\"unit-split\"><span class=\"ltr\">{} + {}</span></div>",
                    format_money_1dp(row.base_unit_price),
                    format_money_1dp(row.addons_unit_price)
                )
            } else {
                String::new()
            };
            let hmp_sub = if show_internal {
                let floor_tag = if row.allocation.min_floor_applied {
                    if is_he { " &middot; מינ׳" } else { " &middot; min" }
                } else {
                    ""
                };
                format!(
                    "<div class=\"unit-hmp\">{} <span class=\"ltr\">{}</span> &middot; {} <span class=\"ltr\">{}</span> &middot; {} <span class=\"ltr\">{}</span>{floor_tag}</div>",
                    l.short_handling,
                    format_money_1dp(row.allocation.handling_per_part),
                    l.short_material,
                    format_money_1dp(row.allocation.material_per_part),
                    l.short_printing,
                    format_money_1dp(row.allocation.printing_per_part),
                )
            } else {
                String::new()
            };
            let _ = writeln!(
                parts_rows,
                "<tr>\
                   <td class=\"num\">{qty_cell}</td>\
                   <td><div class=\"part-inner\">{thumb_html}<div class=\"part-info\"><div class=\"part-name\">{}</div><div class=\"part-sub\"><span class=\"ltr\">{:.1}&times;{:.1}&times;{:.1}</span> {unit_mm} &middot; <span class=\"ltr\">{:.1}</span> {unit_cm3} &middot; <span class=\"ltr\">{:.0}</span> {unit_cm2}{mesh_badge}</div></div></div></td>\
                   <td>{finish_html}</td>\
                   <td class=\"num\"><div class=\"unit-main\"><span class=\"ltr\">{}</span></div>{split_sub}{hmp_sub}</td>\
                   <td class=\"num\"><span class=\"line-tot\"><span class=\"ltr\">{}</span></span></td>\
                   <td class=\"notes-cell\">{notes_html}</td>\
                 </tr>",
                escape_xml(&row.name),
                row.size_mm[0],
                row.size_mm[1],
                row.size_mm[2],
                row.volume_cm3,
                row.area_cm2,
                format_money_1dp(row.unit_price),
                format_money_1dp(row.line_total),
            );
        }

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
                    .unwrap_or_else(|| "&mdash;".to_owned());
                let warn_cls = if row.shortfall_pre_markup > 1e-6 {
                    " class=\"row-warn\""
                } else {
                    ""
                };
                let cost_td = if show_internal {
                    format!(
                        "<td class=\"num internal-only\"><span class=\"ltr\">{}</span></td>",
                        format_money_1dp(row.cost)
                    )
                } else {
                    String::new()
                };
                let _ = writeln!(
                    pp_rows,
                    "<tr{warn_cls}><td>{}</td><td class=\"num\">{}</td><td class=\"num\">{ins_cell}</td>\
                     <td class=\"rule\">{}</td>{cost_td}\
                     <td class=\"num\"><span class=\"ltr\">{}</span></td></tr>",
                    escape_xml(localize_post_process_label(&row.label, is_he)),
                    row.part_qty,
                    escape_xml(&row.rule_summary),
                    format_money_1dp(row.quoted_price),
                );
            }
            let pp_inserts_footer = if pp_inserts_sum > 0 {
                if is_he {
                    format!("{pp_inserts_sum} אינסרטים")
                } else {
                    format!("{pp_inserts_sum} inserts")
                }
            } else {
                "&mdash;".to_owned()
            };
            let pp_markup_note = if show_internal {
                if is_he {
                    format!(
                        "מקדם <span class=\"ltr\">&times;{pp_margin:.2}</span> (מוגדר במאגר התמחור; חל גם על מינימום ואינסרטים)"
                    )
                } else {
                    format!(
                        "Price = Cost &times; {pp_margin:.2} (configured in Quoting DB; applies to min order &amp; inserts)"
                    )
                }
            } else if is_he {
                "מחיר סופי (כלול בסיכום מעל)".to_owned()
            } else {
                "Final price (included in totals above)".to_owned()
            };
            let cost_th = if show_internal {
                format!(
                    "<th scope=\"col\" class=\"num internal-only\" style=\"width:13%\">{}</th>",
                    l.pp_col_cost
                )
            } else {
                String::new()
            };
            let cost_tfoot = if show_internal {
                format!(
                    "<td class=\"num internal-only\"><span class=\"ltr\">{}</span></td>",
                    format_money_1dp(pp_cost_sum)
                )
            } else {
                String::new()
            };
            let price_header = if show_internal {
                format!("{} (<span class=\"ltr\">&times;{pp_margin:.2}</span>)", l.pp_col_price)
            } else {
                l.pp_col_price.to_owned()
            };
            format!(
                "<table class=\"pp-tbl\">\n\
                   <caption>{} ({cur_disp} &middot; {})</caption>\n\
                   <thead><tr>\
                     <th scope=\"col\" style=\"width:22%\">{}</th>\
                     <th scope=\"col\" class=\"num\" style=\"width:7%\">{}</th>\
                     <th scope=\"col\" class=\"num\" style=\"width:10%\">{}</th>\
                     <th scope=\"col\" style=\"width:35%\">{}</th>{cost_th}\
                     <th scope=\"col\" class=\"num\" style=\"width:13%\">{price_header}</th>\
                   </tr></thead>\n\
                   <tbody>{pp_rows}</tbody>\n\
                   <tfoot><tr>\
                     <td colspan=\"2\">{}</td>\
                     <td class=\"num\">{pp_inserts_footer}</td>\
                     <td class=\"rule\">{pp_markup_note}</td>{cost_tfoot}\
                     <td class=\"num\"><span class=\"ltr\">{}</span> {cur_disp}</td>\
                   </tr></tfoot>\n\
                 </table>",
                l.pp_title,
                l.pp_included_note,
                l.pp_col_process,
                l.pp_col_parts,
                l.pp_col_total_qty,
                l.pp_col_rule,
                l.pp_total_row,
                format_money_1dp(pp_quoted_sum),
            )
        };

        let calc_card_html = if show_internal {
            let handling_share_pct = self.handling_share_of_parts_pct();
            let handling_badge = if handling_share_pct >= 40.0 {
                format!(
                    "<span class=\"tag tag-alert\">{:.1}% {}</span>",
                    handling_share_pct, l.of_parts_cost
                )
            } else {
                format!(
                    "<span class=\"tag\">{:.1}% {}</span>",
                    handling_share_pct, l.of_parts_cost
                )
            };
            let handling_floor_note = if self.handling_floor_hit {
                l.floor_active
            } else {
                l.floor_not_hit
            };
            let decay_badge = match self.config.part_qty_decay.mode {
                QtyDecayMode::None => l.decay_off.to_owned(),
                other => other.label().to_owned(),
            };
            let min_hit_any = self.part_rows.iter().any(|r| r.allocation.min_floor_applied);
            let min_part_note = if min_hit_any {
                l.floor_active
            } else {
                l.floor_not_hit
            };
            let (addons_chip_cls, addons_chip_note) = if recon.min_order_shortfall_quoted > 1e-6 {
                let note = if is_he {
                    format!(
                        " (כולל <span class=\"ltr\">+{}</span> השלמה למינ׳)",
                        format_money_1dp(recon.min_order_shortfall_quoted)
                    )
                } else {
                    format!(
                        " (incl. +{} min order)",
                        format_money_1dp(recon.min_order_shortfall_quoted)
                    )
                };
                ("b-chip b-warn", note)
            } else {
                ("b-chip", String::new())
            };
            let mult_note = if self.is_multi_bed_order() {
                format!(
                    " &middot; {}: <span class=\"ltr\">{:.2}</span> ({} {})",
                    l.est_beds_lbl,
                    self.estimated_beds,
                    self.total_builds,
                    if is_he { "מגשים" } else { "builds" }
                )
            } else {
                String::new()
            };
            format!(
                "<section class=\"calc-card internal-only\" aria-label=\"{}\">\n\
                   <div class=\"calc-card-head\">\n\
                     <span class=\"title\">{}</span>\n\
                     <span class=\"sub\">{}</span>\n\
                   </div>\n\
                   <div class=\"calc-grid\">\n\
                     <div class=\"calc-cell\">\n\
                       <div class=\"calc-title\"><span>{}</span>{handling_badge}</div>\n\
                       <div class=\"formula-eq\">MAX(min, ROUND(coeff &times; MIN(cap, N)^exp, 1)) &times; N</div>\n\
                       <div class=\"calc-eval\"><span class=\"ltr\">MAX({:.1}, ROUND({:.1} &times; {}^{:.3}, 1)) &times; {total_parts} = {} &times; {total_parts}</span> = <strong><span class=\"ltr\">{}</span> {cur_disp}</strong></div>\n\
                       <div class=\"calc-note\">{}: {} &middot; {}: <span class=\"ltr\">{:.1}</span> ({handling_floor_note})</div>\n\
                     </div>\n\
                     <div class=\"calc-cell\">\n\
                       <div class=\"calc-title\"><span>{}</span><span class=\"tag\">{} <span class=\"ltr\">{:.1}%</span></span></div>\n\
                       <div class=\"formula-eq\">T = ROUND(Z / speed, 1) + setup &middot; Print = T &times; rate</div>\n\
                       <div class=\"calc-eval\"><span class=\"ltr\">ROUND({:.1} / {:.1}, 1) + {:.1}</span> = <strong><span class=\"ltr\">{:.1}</span> {unit_hr}</strong> &times; <span class=\"ltr\">{:.0}</span> = <strong><span class=\"ltr\">{}</span></strong> ({}: <strong><span class=\"ltr\">{}</span></strong>)</div>\n\
                       <div class=\"calc-note\">{}: <span class=\"ltr\">{:.2}</span> {unit_hr} &middot; {}: <span class=\"ltr\">{:.0}</span> {unit_cm2} &middot; {}: <span class=\"ltr\">{:.0}</span> {unit_cm2}{mult_note}</div>\n\
                     </div>\n\
                     <div class=\"calc-cell\">\n\
                       <div class=\"calc-title\"><span>{}</span><span class=\"tag\">{:.0}% {}</span></div>\n\
                       <div class=\"formula-eq\">((pillow + unsint) &times; &rho;_bulk + V_s &times; &rho;_sint) &times; virgin &times; price</div>\n\
                       <div class=\"calc-eval\">{}: <span class=\"ltr\">{:.3}</span> {unit_kg} &rarr; <strong><span class=\"ltr\">{}</span></strong> &nbsp;|&nbsp; {}: <span class=\"ltr\">{:.3}</span> {unit_kg} &rarr; <strong><span class=\"ltr\">{}</span> {cur_disp}</strong></div>\n\
                       <div class=\"calc-note\">M_BB <span class=\"ltr\">{:.2}</span> L &middot; P_BB <span class=\"ltr\">{:.2}</span> L &middot; {}: <span class=\"ltr\">{:.1}</span> {unit_mm} &middot; &rho; <span class=\"ltr\">{:.2}/{:.2}</span> &middot; <span class=\"ltr\">{:.1}</span>/{unit_kg}</div>\n\
                     </div>\n\
                     <div class=\"calc-cell\">\n\
                       <div class=\"calc-title\"><span>{}</span><span class=\"tag\">{decay_badge}</span></div>\n\
                       <div class=\"formula-eq\">Unit = MAX(min_pc, (H + M + P) &times; margin &times; decay) + add-ons</div>\n\
                       <div class=\"calc-eval\">{} <strong><span class=\"ltr\">&times;{:.2}</span></strong> &middot; {} <strong><span class=\"ltr\">&times;{:.2}</span></strong> &middot; {} <strong><span class=\"ltr\">&times;{pp_margin:.2}</span></strong> &middot; {}: <strong><span class=\"ltr\">{:.1}</span></strong> ({min_part_note})</div>\n\
                       <div class=\"calc-note\">{}</div>\n\
                     </div>\n\
                   </div>\n\
                   <div class=\"bridge-bar\">\n\
                     <span class=\"bridge-label\">{}</span>\n\
                     <span class=\"b-chip\">{} <strong><span class=\"ltr\">{}</span></strong></span>\n\
                     <span class=\"b-op\">+</span>\n\
                     <span class=\"b-chip\">{} <strong><span class=\"ltr\">{}</span></strong></span>\n\
                     <span class=\"b-op\">+</span>\n\
                     <span class=\"b-chip\">{} <strong><span class=\"ltr\">{}</span></strong></span>\n\
                     <span class=\"b-op\">+</span>\n\
                     <span class=\"{addons_chip_cls}\">{} <strong><span class=\"ltr\">{}</span></strong>{addons_chip_note}</span>\n\
                     <span class=\"b-op\">=</span>\n\
                     <span class=\"b-chip b-total\">{} <span class=\"ltr\">{}</span> {cur_disp}</span>\n\
                   </div>\n\
                   <div class=\"review-foot\"><strong>{}</strong> {}</div>\n\
                 </section>",
                l.calc_title,
                l.calc_title,
                l.calc_sub,
                l.calc_c1_title,
                self.config.handling_min_per_part,
                self.config.handling_coeff,
                total_parts.min(self.config.handling_cap_qty.max(1)),
                self.config.handling_exp,
                format_money_1dp(self.handling_per_part_effective),
                format_money_1dp(self.handling_cost),
                l.cap_lbl,
                self.config.handling_cap_qty,
                l.min_floor_lbl,
                self.config.handling_min_per_part,
                l.calc_c2_title,
                l.util_short,
                self.footprint_ratio * 100.0,
                self.outbox_mm[2],
                self.config.build_rate_mm_per_hr,
                self.config.setup_hrs,
                self.est_build_hours,
                self.config.machine_cost_per_hr,
                format_money_1dp(self.printing_build_cost),
                l.col_parts,
                format_money_1dp(self.printing_parts_cost),
                l.raw_print_lbl,
                self.t_build_raw_hrs,
                l.bed_area_lbl,
                (f64::from(self.machine_size_mm[0]) * f64::from(self.machine_size_mm[1])) / 100.0,
                l.used_area_lbl,
                (self.outbox_mm[0] * self.outbox_mm[1]) / 100.0,
                l.calc_c3_title,
                self.material.recovery_rate * 100.0,
                l.virgin_lbl,
                l.col_build,
                self.platform_weight_kg,
                format_money_1dp(self.material_build_cost),
                l.col_parts,
                self.parts_bbox_weight_kg,
                format_money_1dp(self.material_parts_cost),
                self.cake_volume_cm3 / 1000.0,
                self.parts_bbox_volume_cm3 / 1000.0,
                l.pillow_lbl,
                self.config.pillow_z_mm,
                self.material.bulk_density_g_cm3,
                self.material.sintered_density_g_cm3,
                self.material.powder_price_per_kg,
                l.calc_c4_title,
                l.col_build,
                self.config.build_margin,
                l.col_parts,
                self.config.part_margin,
                l.pp_short,
                l.min_part_lbl,
                self.config.part_min_price,
                l.alloc_note,
                l.bridge_lbl,
                l.bridge_p1,
                format_money_1dp(recon.page1_print_parts),
                l.bridge_decay,
                format_money_1dp(recon.qty_decay_delta),
                l.bridge_floor,
                format_money_1dp(recon.min_floor_delta),
                l.bridge_addons,
                format_money_1dp(recon.addons_quoted_total),
                l.bridge_total,
                format_money_1dp(recon.page2_grand_total),
                l.review_title,
                l.review_body,
            )
        } else {
            String::new()
        };

        let mut detail_entries: Vec<(u32, &str, &crate::model::PartDetailImage)> = Vec::new();
        if self.config.include_parts_table && !self.part_rows.is_empty() {
            let mut seen_parts = std::collections::HashSet::new();
            for row in &self.part_rows {
                if !seen_parts.insert(row.part_id) {
                    continue;
                }
                if let Some(images) = self.part_detail_images.get(&row.part_id) {
                    for img in images {
                        if !img.png_bytes.is_empty() {
                            detail_entries.push((row.part_id, row.name.as_str(), img));
                        }
                    }
                }
            }
        }
        let has_parts_page = self.config.include_parts_table && !self.part_rows.is_empty();
        let has_detail_page = has_parts_page && !detail_entries.is_empty();
        let total_html_pages = 1 + usize::from(has_parts_page) + usize::from(has_detail_page);
        let format_page_label = |n: usize| -> String {
            if is_he {
                format!("עמוד {n} מתוך {total_html_pages}")
            } else {
                format!("Page {n} / {total_html_pages}")
            }
        };
        let p2_footer_label = format_page_label(2);
        let p3_footer_label = format_page_label(3);
        let detail_page_html = if has_detail_page {
            let meta_right = format!(
                "{} | {} | {} | {}",
                if self.metadata.quote_number.trim().is_empty() {
                    "SLS Quote"
                } else {
                    self.metadata.quote_number.trim()
                },
                self.machine_name,
                self.material.short_code,
                self.created_at
            );
            let mut cards_html = String::new();
            for (_pid, part_name, img) in &detail_entries {
                let b64 = encode_base64(&img.png_bytes);
                let note_html = if img.note.trim().is_empty() {
                    String::new()
                } else {
                    format!(
                        "<div class=\"detail-note\">{}</div>",
                        escape_xml(img.note.trim())
                    )
                };
                let _ = writeln!(
                    cards_html,
                    "<figure class=\"detail-card\">\
                       <figcaption class=\"detail-head\"><span class=\"detail-part\">{}</span><span class=\"detail-id\">#{}</span></figcaption>\
                       <div class=\"detail-img-wrap\"><img src=\"data:image/png;base64,{b64}\" alt=\"{}\"></div>\
                       {note_html}\
                     </figure>",
                    escape_xml(part_name),
                    img.id,
                    escape_xml(part_name),
                );
            }
            format!(
                "<section class=\"sheet sheet-flow detail-appendix\" aria-label=\"{}\">\n\
                   <header class=\"p2-head\">\n\
                     <h1>{}</h1>\n\
                     <div class=\"p2-meta\"><span class=\"ltr\">{}</span></div>\n\
                   </header>\n\
                   <div class=\"detail-sub\">{}</div>\n\
                   <div class=\"detail-grid\">{cards_html}</div>\n\
                   <footer class=\"page-foot\">\n\
                     <span><span class=\"ltr-inline\">{}</span> &middot; <span class=\"ltr\">{}</span></span>\n\
                     <span>{p3_footer_label}</span>\n\
                   </footer>\n\
                 </section>",
                l.detail_images_title,
                l.detail_images_title,
                escape_xml(&meta_right),
                l.detail_images_hint,
                escape_xml(&self.config.company_name),
                escape_xml(self.metadata.quote_number.trim()),
            )
        } else {
            String::new()
        };

        let parts_page_html = if !has_parts_page {
            String::new()
        } else {
            let caption = if self.is_multi_bed_order() {
                format!(
                    "{} &mdash; {}",
                    l.parts_caption_prefix,
                    escape_xml(&self.order_scope_summary())
                )
            } else if self.excluded_oob_count > 0 {
                format!(
                    "{} &mdash; {total_parts} {} ({unique_count} {}, {} {})",
                    l.parts_caption_prefix,
                    l.parts_word,
                    l.unique_word,
                    self.excluded_oob_count,
                    l.excluded_word,
                )
            } else {
                format!(
                    "{} &mdash; {total_parts} {} ({unique_count} {})",
                    l.parts_caption_prefix, l.parts_word, l.unique_word,
                )
            };
            let grand_total_str = format_money_1dp(recon.page2_grand_total);
            let split_footer = format!(
                "({} <span class=\"ltr\">{}</span> + {} <span class=\"ltr\">{}</span>)",
                l.print_short,
                format_money_1dp(recon.base_print_total),
                l.addons_short,
                format_money_1dp(recon.addons_quoted_total),
            );
            let meta_right = format!(
                "{} | {} | {} | {}",
                if self.metadata.quote_number.trim().is_empty() {
                    "SLS Quote"
                } else {
                    self.metadata.quote_number.trim()
                },
                self.machine_name,
                self.material.short_code,
                self.created_at
            );
            let p2_heading = if show_internal {
                l.p2_title
            } else if is_he {
                "פירוט חלקים וגימורים"
            } else {
                "Parts &amp; Post-Processing Breakdown"
            };
            format!(
                "<section class=\"sheet sheet-flow parts-appendix\" aria-label=\"{p2_heading}\">\n\
                   <header class=\"p2-head\">\n\
                     <h1>{p2_heading}</h1>\n\
                     <div class=\"p2-meta\"><span class=\"ltr\">{}</span></div>\n\
                   </header>\n\
                   <table class=\"parts-tbl\">\n\
                     <caption>{caption}</caption>\n\
                     <thead><tr>\
                       <th scope=\"col\" class=\"num\" style=\"width:40px\">{}</th>\
                       <th scope=\"col\" style=\"width:28%\">{}</th>\
                       <th scope=\"col\" style=\"width:19%\">{}</th>\
                       <th scope=\"col\" class=\"num\" style=\"width:20%\">{} ({cur_disp})</th>\
                       <th scope=\"col\" class=\"num\" style=\"width:10%\">{} ({cur_disp})</th>\
                       <th scope=\"col\" style=\"width:17%\">{}</th>\
                     </tr></thead>\n\
                     <tbody>{parts_rows}</tbody>\n\
                     <tfoot><tr>\
                       <td class=\"num\">{total_parts}</td>\
                       <td colspan=\"3\">{} <span class=\"tfoot-split\">{split_footer}</span></td>\
                       <td class=\"num\"><span class=\"ltr\">{grand_total_str}</span> {cur_disp}</td>\
                       <td class=\"tfoot-hint\">{}</td>\
                     </tr></tfoot>\n\
                   </table>\n\
                   {pp_breakdown_html}\n\
                   {calc_card_html}\n\
                   <footer class=\"page-foot\">\n\
                     <span><span class=\"ltr-inline\">{}</span> &middot; <span class=\"ltr\">{}</span></span>\n\
                     <span>{}</span>\n\
                   </footer>\n\
                 </section>",
                escape_xml(&meta_right),
                l.col_qty,
                l.col_part,
                l.col_finish,
                l.col_unit,
                l.col_total,
                l.col_notes,
                l.parts_total_lbl,
                l.unit_hint,
                escape_xml(&self.config.company_name),
                escape_xml(self.metadata.quote_number.trim()),
                p2_footer_label,
            )
        };

        let p1_footer_label = format_page_label(1);
        let doc_title_num = if self.metadata.quote_number.trim().is_empty() {
            self.machine_name.clone()
        } else {
            self.metadata.quote_number.trim().to_owned()
        };

        format!(
            "<!DOCTYPE html>\n\
<html lang=\"{lang_attr}\" dir=\"{dir_attr}\">\n\
<head>\n\
<meta charset=\"utf-8\">\n\
<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n\
<title>SLS Quote &mdash; {doc_title}</title>\n\
<style>\n\
  :root {{\n\
    --ink: #0f172a; --ink-2: #334155; --muted: #64748b;\n\
    --line: #cbd5e1; --line-soft: #e2e8f0;\n\
    --surface: #f8fafc; --surface-2: #f1f5f9;\n\
    --accent: #1d4ed8; --accent-soft: #eff6ff; --accent-border: #bfdbfe;\n\
    --warn-bg: #fffbeb; --warn-border: #fcd34d; --warn-ink: #92400e;\n\
    --paper: #ffffff; --canvas: #e2e8f0;\n\
  }}\n\
  @page {{ size: A4 portrait; margin: 9mm; }}\n\
  * {{ box-sizing: border-box; }}\n\
  html, body {{\n\
    margin: 0; padding: 0; background: var(--canvas); color: var(--ink);\n\
    font-family: \"Segoe UI\", Arial, \"Heebo\", \"Rubik\", -apple-system, sans-serif;\n\
    font-size: 9pt; line-height: 1.32;\n\
    -webkit-print-color-adjust: exact; print-color-adjust: exact;\n\
  }}\n\
  .ltr {{ direction: ltr; unicode-bidi: isolate; display: inline-block; }}\n\
  .ltr-inline {{ direction: ltr; unicode-bidi: isolate; }}\n\
  .toolbar {{\n\
    position: sticky; top: 0; z-index: 20;\n\
    display: flex; flex-wrap: wrap; align-items: center; gap: 10px;\n\
    padding: 9px 18px; background: #0f172a; color: #f8fafc; font-size: 12.5px;\n\
    border-bottom: 1px solid #334155;\n\
  }}\n\
  .toolbar label {{ display: inline-flex; align-items: center; gap: 5px; cursor: pointer; color: #e2e8f0; font-size: 12px; }}\n\
  .tb-btn {{\n\
    appearance: none; border: 1px solid #3b82f6; background: #2563eb; color: #fff;\n\
    border-radius: 5px; padding: 5px 12px; font-size: 12px; font-weight: 600; cursor: pointer; font-family: inherit;\n\
  }}\n\
  .tb-btn:hover {{ background: #1d4ed8; }}\n\
  .tb-spacer {{ flex: 1; }}\n\
  .sheet {{\n\
    width: 210mm; height: 297mm; margin: 14px auto; padding: 9mm 10mm;\n\
    background: var(--paper); box-shadow: 0 1px 4px rgba(15,23,42,0.08); border: 1px solid var(--line-soft);\n\
    display: flex; flex-direction: column; position: relative; overflow: hidden;\n\
  }}\n\
  .sheet.sheet-flow {{ height: auto; min-height: 297mm; overflow: visible; }}\n\
  .sheet + .sheet {{ page-break-before: always; break-before: page; }}\n\
  .page-head {{\n\
    display: flex; justify-content: space-between; align-items: flex-start; gap: 12px;\n\
    padding-bottom: 6px; border-bottom: 1.5px solid var(--ink); margin-bottom: 8px;\n\
  }}\n\
  .brand {{ display: flex; align-items: center; gap: 8px; }}\n\
  .brand-logo {{ max-height: 36px; max-width: 170px; object-fit: contain; display: block; }}\n\
  .brand-mark {{\n\
    width: 28px; height: 28px; border-radius: 4px; background: var(--ink); color: #fff;\n\
    display: grid; place-items: center; font-weight: 700; font-size: 10.5pt; direction: ltr; flex: 0 0 auto;\n\
  }}\n\
  .brand-name {{ font-size: 14pt; font-weight: 700; line-height: 1.08; }}\n\
  .brand-sub {{ font-size: 8pt; color: var(--muted); font-weight: 400; margin-top: 1px; }}\n\
  .head-side {{ text-align: end; font-size: 8.8pt; color: var(--ink-2); line-height: 1.35; }}\n\
  .head-title-row {{ display: flex; align-items: center; justify-content: flex-end; gap: 6px; margin-bottom: 1px; flex-wrap: wrap; }}\n\
  .doc-tag {{ font-size: 11.5pt; font-weight: 700; color: var(--ink); }}\n\
  .pill {{ display: inline-block; padding: 1px 6px; border-radius: 3px; font-size: 7.8pt; font-weight: 600; }}\n\
  .pill-baseline {{ background: var(--warn-bg); color: var(--warn-ink); border: 1px solid var(--warn-border); }}\n\
  .pill-scope {{ background: transparent; color: var(--accent); border: 1px solid var(--accent-border); }}\n\
  .meta-bar {{\n\
    display: flex; flex-wrap: wrap; gap: 4px 16px; background: var(--paper);\n\
    border: 1px solid var(--line-soft); border-radius: 4px; padding: 4px 8px;\n\
    margin-bottom: 7px; font-size: 8.8pt; color: var(--ink-2);\n\
  }}\n\
  .meta-bar strong {{ color: var(--ink); font-weight: 600; }}\n\
  .meta-note {{ flex-basis: 100%; border-top: 1px dashed var(--line); padding-top: 3px; margin-top: 2px; }}\n\
  .kpi-strip {{ display: grid; grid-template-columns: 1.25fr 1.1fr 0.9fr 0.95fr; gap: 7px; margin-bottom: 7px; }}\n\
  .kpi {{ border: 1px solid var(--line); border-radius: 4px; padding: 5px 9px; background: var(--paper); }}\n\
  .kpi.kpi-primary {{ background: var(--paper); border-color: var(--line); border-inline-start: 3px solid var(--accent); }}\n\
  .kpi-lbl {{ font-size: 8pt; font-weight: 600; color: var(--muted); }}\n\
  .kpi-primary .kpi-lbl {{ color: var(--accent); }}\n\
  .kpi-val {{ font-size: 14pt; font-weight: 700; color: var(--ink); font-variant-numeric: tabular-nums; line-height: 1.18; margin-top: 1px; }}\n\
  .kpi-val small {{ font-size: 8.8pt; font-weight: 400; color: var(--muted); }}\n\
  .kpi-sub {{ font-size: 7.8pt; color: var(--muted); margin-top: 1px; }}\n\
  .summary-grid {{ display: grid; grid-template-columns: 0.95fr 1.15fr; gap: 9px; margin-bottom: 7px; }}\n\
  .card {{ border: 1px solid var(--line); border-radius: 4px; overflow: hidden; background: var(--paper); }}\n\
  .card-head {{\n\
    background: var(--surface); border-bottom: 1px solid var(--line); padding: 3.5px 8px;\n\
    font-size: 8.5pt; font-weight: 600; color: var(--ink);\n\
    display: flex; justify-content: space-between; align-items: center; gap: 6px;\n\
  }}\n\
  .card-head .hint {{ font-weight: 400; font-size: 7.8pt; color: var(--muted); }}\n\
  table.spec-tbl, table.cost-tbl {{ width: 100%; border-collapse: collapse; font-size: 8.8pt; font-variant-numeric: tabular-nums; }}\n\
  table.spec-tbl td, table.cost-tbl th, table.cost-tbl td {{ padding: 3.2px 8px; border-bottom: 1px solid var(--line-soft); vertical-align: middle; }}\n\
  table.spec-tbl tr:last-child td, table.cost-tbl tr:last-child td {{ border-bottom: 0; }}\n\
  table.spec-tbl td.lbl {{ color: var(--ink-2); width: 42%; white-space: nowrap; text-align: start; font-weight: 400; }}\n\
  table.spec-tbl td.val {{ text-align: end; font-weight: 600; color: var(--ink); }}\n\
  table.spec-tbl td.val .sub {{ display: block; font-weight: 400; color: var(--muted); font-size: 7.8pt; white-space: nowrap; }}\n\
  table.spec-tbl tr.spec-key td {{ background: transparent; padding-top: 3.5px; padding-bottom: 3.5px; }}\n\
  table.spec-tbl tr.spec-key td.lbl {{ font-weight: 600; color: var(--ink); font-size: 8.8pt; }}\n\
  table.spec-tbl tr.spec-key td.val {{ font-size: 9.5pt; font-weight: 600; color: var(--ink); line-height: 1.2; white-space: nowrap; }}\n\
  table.spec-tbl tr.spec-key td.val .sub {{ font-size: 7.8pt; font-weight: 400; margin-top: 1px; }}\n\
  table.cost-tbl th {{ font-size: 7.8pt; font-weight: 600; color: var(--muted); background: transparent; border-bottom: 1px solid var(--line); text-align: end; padding: 3px 8px; }}\n\
  table.cost-tbl th:first-child {{ text-align: start; }}\n\
  table.cost-tbl th.col-build, table.cost-tbl td.col-build {{ border-inline-end: 1px solid var(--line-soft); }}\n\
  table.cost-tbl td.lbl {{ color: var(--ink-2); text-align: start; font-weight: 400; }}\n\
  table.cost-tbl td.lbl small {{ display: block; font-size: 7.6pt; color: var(--muted); line-height: 1.15; }}\n\
  table.cost-tbl td.num {{ text-align: end; white-space: nowrap; font-weight: 400; }}\n\
  table.cost-tbl td.shared {{ text-align: center; background: transparent; color: var(--ink); font-weight: 400; }}\n\
  table.cost-tbl tr.row-sub td {{ background: var(--surface); font-weight: 600; border-top: 1px solid var(--line); }}\n\
  table.cost-tbl tr.row-mult td {{ font-size: 8.2pt; color: var(--muted); }}\n\
  table.cost-tbl tr.row-quoted td {{ background: var(--surface); font-weight: 700; color: var(--ink); border-top: 1.5px solid var(--ink-2); border-bottom: 1px solid var(--line); }}\n\
  table.cost-tbl tr.row-quoted td.num {{ color: var(--accent); font-size: 9.4pt; font-weight: 700; }}\n\
  table.cost-tbl tr.row-avg td {{ font-weight: 400; color: var(--ink-2); font-size: 8.5pt; }}\n\
  .card-foot {{ padding: 3px 8px; background: var(--paper); border-top: 1px solid var(--line-soft); font-size: 7.8pt; color: var(--muted); }}\n\
  .views-section {{ flex: 1 1 0; display: flex; flex-direction: column; min-height: 0; }}\n\
  .views-section-head {{ display: flex; justify-content: space-between; align-items: baseline; font-size: 8.5pt; font-weight: 600; color: var(--ink); margin-bottom: 4px; }}\n\
  .views-section-head .hint {{ font-weight: 400; font-size: 7.8pt; color: var(--muted); }}\n\
  .views-grid {{ flex: 1 1 0; display: grid; grid-template-columns: 1.72fr 1fr; gap: 8px; min-height: 0; max-height: 132mm; }}\n\
  .views-right {{ display: grid; grid-template-rows: minmax(0, 1fr) minmax(0, 1.45fr) minmax(0, 1fr); gap: 6px; min-height: 0; }}\n\
  figure.view-box {{ margin: 0; border: 1px solid var(--line); border-radius: 4px; background: #fff; display: flex; flex-direction: column; overflow: hidden; min-height: 0; }}\n\
  .view-canvas {{ flex: 1 1 0; position: relative; min-height: 0; overflow: hidden; }}\n\
  .view-canvas img {{ position: absolute; inset: 4px; width: calc(100% - 8px); height: calc(100% - 8px); object-fit: contain; display: block; }}\n\
  figure.view-box figcaption {{ font-size: 7.8pt; font-weight: 600; color: var(--ink-2); background: var(--paper); border-top: 1px solid var(--line-soft); padding: 2.5px 7px; display: flex; justify-content: space-between; }}\n\
  figure.view-box figcaption .dim {{ font-weight: 400; color: var(--muted); font-variant-numeric: tabular-nums; }}\n\
  .p2-head {{ display: flex; justify-content: space-between; align-items: baseline; padding-bottom: 5px; border-bottom: 1.5px solid var(--ink); margin-bottom: 8px; }}\n\
  .p2-head h1 {{ margin: 0; font-size: 11.5pt; font-weight: 700; color: var(--ink); }}\n\
  .p2-meta {{ font-size: 8.3pt; color: var(--muted); font-variant-numeric: tabular-nums; }}\n\
  table.parts-tbl {{ width: 100%; border-collapse: collapse; font-size: 8.8pt; font-variant-numeric: tabular-nums; margin-bottom: 8px; }}\n\
  table.parts-tbl caption, table.pp-tbl caption {{ caption-side: top; text-align: start; font-size: 8.5pt; font-weight: 600; color: var(--ink); margin-bottom: 3px; }}\n\
  table.parts-tbl thead {{ display: table-header-group; }}\n\
  table.parts-tbl tr {{ break-inside: avoid; page-break-inside: avoid; }}\n\
  table.parts-tbl th {{ background: var(--surface); border: 1px solid var(--line); padding: 3.5px 5px; font-size: 7.8pt; font-weight: 600; color: var(--ink-2); text-align: start; }}\n\
  table.parts-tbl th.num, table.parts-tbl td.num {{ text-align: end; white-space: nowrap; }}\n\
  table.parts-tbl td {{ border: 1px solid var(--line-soft); padding: 4px 5px; vertical-align: middle; }}\n\
  .qty-main {{ font-weight: 700; font-size: 9.5pt; }}\n\
  .part-inner {{ display: flex; align-items: center; gap: 6px; }}\n\
  .part-thumb {{ width: 34px; height: 34px; flex: 0 0 34px; object-fit: contain; border: 1px solid var(--line-soft); border-radius: 3px; background: #fff; padding: 2px; display: block; }}\n\
  .part-thumb-empty {{ background: var(--surface); }}\n\
  .part-info {{ min-width: 0; }}\n\
  .part-name {{ font-weight: 600; color: var(--ink); font-size: 8.8pt; word-break: break-word; }}\n\
  .part-sub {{ font-size: 7.8pt; color: var(--muted); margin-top: 1px; }}\n\
  .mesh-err {{ color: #dc2626; font-weight: 600; }}\n\
  .muted {{ color: #94a3b8; }}\n\
  .finish-tags {{ display: flex; flex-wrap: wrap; gap: 2.5px; }}\n\
  .ftag {{ display: inline-block; padding: 1px 4.5px; border-radius: 3px; font-size: 7.8pt; background: var(--paper); color: var(--ink-2); border: 1px solid var(--line); white-space: nowrap; }}\n\
  .ftag-manual {{ background: var(--warn-bg); color: var(--warn-ink); border-color: var(--warn-border); }}\n\
  .unit-main {{ font-weight: 600; color: var(--ink); }}\n\
  .unit-split {{ font-size: 7.6pt; color: var(--muted); margin-top: 1px; }}\n\
  .unit-hmp {{ font-size: 7.3pt; color: #94a3b8; margin-top: 0.5px; }}\n\
  .line-tot {{ font-weight: 700; font-size: 8.8pt; color: var(--ink); }}\n\
  .notes-cell {{ padding: 4px !important; }}\n\
  .note-box {{ min-height: 28px; border: 1px solid var(--line); border-radius: 3px; padding: 3px 5px; font-size: 7.8pt; color: var(--ink-2); background: #fff; white-space: pre-wrap; word-break: break-word; }}\n\
  table.parts-tbl tfoot td {{ background: var(--surface); border: 1px solid var(--line); border-top: 1.5px solid var(--ink-2); font-weight: 700; padding: 4.5px 5px; }}\n\
  .tfoot-split {{ font-size: 7.8pt; font-weight: 400; color: var(--muted); margin-inline-start: 6px; }}\n\
  .tfoot-hint {{ font-weight: 400; font-size: 7.6pt; color: var(--muted); }}\n\
  table.pp-tbl {{ width: 100%; border-collapse: collapse; font-size: 8.3pt; font-variant-numeric: tabular-nums; margin-bottom: 8px; break-inside: avoid; page-break-inside: avoid; }}\n\
  table.pp-tbl th {{ background: var(--surface); border: 1px solid var(--line); padding: 3.5px 5px; font-size: 7.8pt; font-weight: 600; color: var(--ink-2); text-align: start; }}\n\
  table.pp-tbl th.num, table.pp-tbl td.num {{ text-align: end; white-space: nowrap; }}\n\
  table.pp-tbl td {{ border: 1px solid var(--line-soft); padding: 3px 5px; vertical-align: middle; }}\n\
  table.pp-tbl td.rule {{ font-size: 7.6pt; color: var(--ink-2); }}\n\
  table.pp-tbl tr.row-warn td.rule {{ color: var(--warn-ink); }}\n\
  table.pp-tbl tfoot td {{ background: var(--surface); border: 1px solid var(--line); font-weight: 600; padding: 3.5px 5px; }}\n\
  .calc-card {{ border: 1px solid var(--line); border-radius: 4px; overflow: hidden; background: var(--paper); break-inside: avoid; page-break-inside: avoid; }}\n\
  .calc-card-head {{ background: var(--surface); border-bottom: 1px solid var(--line); padding: 4px 8px; display: flex; justify-content: space-between; align-items: center; gap: 8px; }}\n\
  .calc-card-head .title {{ font-size: 8.3pt; font-weight: 600; color: var(--ink); }}\n\
  .calc-card-head .sub {{ font-size: 7.8pt; color: var(--muted); }}\n\
  .calc-grid {{ display: grid; grid-template-columns: 1fr 1fr; }}\n\
  .calc-cell {{ padding: 4.5px 8px; border-inline-end: 1px solid var(--line-soft); border-bottom: 1px solid var(--line-soft); font-size: 7.8pt; line-height: 1.3; }}\n\
  .calc-cell:nth-child(2n) {{ border-inline-end: 0; }}\n\
  .calc-title {{ font-weight: 600; color: var(--ink); font-size: 8pt; margin-bottom: 2px; display: flex; justify-content: space-between; gap: 6px; }}\n\
  .tag {{ font-size: 7.3pt; font-weight: 600; padding: 0.5px 4px; border-radius: 3px; background: var(--surface); color: var(--ink-2); border: 1px solid var(--line-soft); white-space: nowrap; }}\n\
  .tag-alert {{ background: var(--warn-bg); color: var(--warn-ink); border: 1px solid var(--warn-border); }}\n\
  .formula-eq {{ direction: ltr; unicode-bidi: isolate; text-align: left; font-family: Consolas, \"Courier New\", monospace; font-size: 7.4pt; color: var(--ink-2); background: var(--surface); padding: 2px 4px; border-radius: 3px; margin: 2px 0; }}\n\
  .calc-eval {{ color: var(--ink); font-variant-numeric: tabular-nums; }}\n\
  .calc-eval strong {{ color: var(--accent); font-weight: 600; }}\n\
  .calc-note {{ font-size: 7.3pt; color: var(--muted); margin-top: 1px; }}\n\
  .bridge-bar {{ display: flex; flex-wrap: wrap; align-items: center; gap: 4px 6px; padding: 4.5px 8px; background: var(--paper); border-bottom: 1px solid var(--line-soft); font-size: 7.8pt; font-variant-numeric: tabular-nums; }}\n\
  .bridge-label {{ font-weight: 600; font-size: 7.6pt; color: var(--ink-2); margin-inline-end: 2px; }}\n\
  .b-chip {{ background: #fff; border: 1px solid var(--line); border-radius: 3px; padding: 1.5px 5px; white-space: nowrap; }}\n\
  .b-chip.b-warn {{ border-color: var(--warn-border); background: var(--warn-bg); color: var(--warn-ink); }}\n\
  .b-chip.b-total {{ border-color: var(--accent-border); background: var(--paper); color: var(--accent); font-weight: 700; }}\n\
  .b-op {{ color: var(--muted); font-weight: 600; }}\n\
  .review-foot {{ padding: 4px 8px; background: #fff; font-size: 7.6pt; color: var(--ink-2); line-height: 1.3; }}\n\
  .page-foot {{ margin-top: auto; padding-top: 5px; border-top: 1px solid var(--line-soft); display: flex; justify-content: space-between; font-size: 7.8pt; color: var(--muted); }}\n\
  .detail-sub {{ font-size: 8.3pt; color: var(--muted); margin-bottom: 8px; }}\n\
  .detail-grid {{ display: grid; grid-template-columns: 1fr 1fr; gap: 10px; align-items: start; }}\n\
  .detail-card {{ margin: 0; border: 1px solid var(--line); border-radius: 4px; background: var(--paper); overflow: hidden; break-inside: avoid; page-break-inside: avoid; }}\n\
  .detail-head {{ display: flex; justify-content: space-between; align-items: center; gap: 8px; padding: 4px 8px; background: var(--surface); border-bottom: 1px solid var(--line-soft); font-size: 8.4pt; }}\n\
  .detail-part {{ font-weight: 600; color: var(--ink); word-break: break-word; }}\n\
  .detail-id {{ font-size: 7.6pt; color: var(--muted); flex-shrink: 0; }}\n\
  .detail-img-wrap {{ background: #fff; padding: 6px; display: flex; align-items: center; justify-content: center; min-height: 44mm; }}\n\
  .detail-img-wrap img {{ max-width: 100%; max-height: 76mm; width: auto; height: auto; object-fit: contain; display: block; }}\n\
  .detail-note {{ border-top: 1px solid var(--line-soft); padding: 6px 8px; font-size: 8.2pt; color: var(--ink-2); white-space: pre-wrap; word-break: break-word; line-height: 1.35; }}\n\
  body.hide-internal .internal-only {{ display: none !important; }}\n\
  body.hide-internal .unit-hmp {{ display: none !important; }}\n\
  @media print {{\n\
    html, body {{ background: #fff; }}\n\
    .no-print {{ display: none !important; }}\n\
    .sheet {{ width: auto; height: 276mm; max-height: 276mm; margin: 0; padding: 0; border: 0; box-shadow: none; overflow: hidden; }}\n\
    .sheet.sheet-flow {{ height: auto; min-height: 276mm; max-height: none; overflow: visible; }}\n\
  }}\n\
</style>\n\
</head>\n\
<body>\n\
  <div class=\"toolbar no-print\">\n\
    <strong>{toolbar_title}</strong>\n\
    {toolbar_toggle_html}\n\
    <span class=\"tb-spacer\"></span>\n\
    <button type=\"button\" class=\"tb-btn\" onclick=\"window.print()\">{print_btn}</button>\n\
  </div>\n\
  <main class=\"sheet\">\n\
    <header class=\"page-head\">\n\
      <div class=\"brand\">{header_brand}</div>\n\
      <div class=\"head-side\">\n\
        <div class=\"head-title-row\">\n\
          {quote_num_html}\n\
          <span class=\"pill pill-scope\">{scope_pill}</span>\n\
          {baseline_pill_html}\n\
        </div>\n\
        <div>{created_lbl}: <span class=\"ltr\">{created_at}</span></div>\n\
      </div>\n\
    </header>\n\
    {meta_strip_html}\n\
    <section class=\"kpi-strip\">\n\
      <div class=\"kpi kpi-primary\">\n\
        <div class=\"kpi-lbl\">{kpi_total}</div>\n\
        <div class=\"kpi-val\"><span class=\"ltr\">{grand_total}</span> <small>{cur_disp}</small></div>\n\
        <div class=\"kpi-sub\">{print_short} <span class=\"ltr\">{base_tot}</span> + {addons_short} <span class=\"ltr\">{addons_tot}</span></div>\n\
      </div>\n\
      <div class=\"kpi\">\n\
        <div class=\"kpi-lbl\">{kpi_build}</div>\n\
        <div class=\"kpi-val\"><span class=\"ltr\">{mar_b}</span> <small>{cur_disp}</small></div>\n\
        <div class=\"kpi-sub\">{kpi_build_sub} (<span class=\"ltr\">&times;{bm:.2}</span>)</div>\n\
      </div>\n\
      <div class=\"kpi\">\n\
        <div class=\"kpi-lbl\">{kpi_time}</div>\n\
        <div class=\"kpi-val\"><span class=\"ltr\">{display_hours:.1}</span> <small>{unit_hr}</small></div>\n\
        <div class=\"kpi-sub\">{time_sub}</div>\n\
      </div>\n\
      <div class=\"kpi\">\n\
        <div class=\"kpi-lbl\">{kpi_qty}</div>\n\
        <div class=\"kpi-val\">{total_parts} <small>{parts_word}</small></div>\n\
        <div class=\"kpi-sub\">{unique_count} {unique_word} &middot; {density_short} <span class=\"ltr\">{dens:.2}%</span> &middot; <span class=\"ltr\">{fp:.1}%</span> XY</div>\n\
      </div>\n\
    </section>\n\
    <section class=\"summary-grid\">\n\
      <div class=\"card\">\n\
        <div class=\"card-head\"><span>{specs_title}</span><span class=\"hint\">{specs_hint}</span></div>\n\
        <table class=\"spec-tbl\"><tbody>\n\
          <tr class=\"spec-key\"><td class=\"lbl\">{machine_lbl}</td><td class=\"val\"><span class=\"ltr\">{machine}</span><span class=\"sub\"><span class=\"ltr\">{mx:.0} &times; {my:.0} &times; {mz:.0}</span> {unit_mm}</span></td></tr>\n\
          <tr class=\"spec-key\"><td class=\"lbl\">{material_lbl}</td><td class=\"val\"><span class=\"ltr\">{mat_code}</span><span class=\"sub\">{mat_name}</span></td></tr>\n\
          <tr><td class=\"lbl\">{outbox_lbl} (<span class=\"ltr\">X&times;Y&times;Z</span>)</td><td class=\"val\"><span class=\"ltr\">{ox:.1} &times; {oy:.1} &times; {oz:.1}</span> {unit_mm}</td></tr>\n\
          <tr><td class=\"lbl\">{density_lbl}</td><td class=\"val\"><span class=\"ltr\">{dens:.2}%</span></td></tr>\n\
          <tr><td class=\"lbl\">{weight_lbl}</td><td class=\"val\"><span class=\"ltr\">{weight:.2}</span> {unit_kg}<span class=\"sub\">{pillow_note} <span class=\"ltr\">{pillow_z:.1}</span> {unit_mm}</span></td></tr>\n\
          <tr><td class=\"lbl\">{footprint_lbl}</td><td class=\"val\"><span class=\"ltr\">{fp:.1}%</span></td></tr>\n\
{order_scope_row_html}        </tbody></table>\n\
      </div>\n\
      <div class=\"card\">\n\
        <div class=\"card-head\"><span>{cost_title} ({cur_disp})</span><span class=\"hint\">{cost_hint}</span></div>\n\
        <table class=\"cost-tbl\">\n\
          <thead><tr><th scope=\"col\">{col_component}</th><th scope=\"col\" class=\"col-build\">{col_build}</th><th scope=\"col\">{col_parts}</th></tr></thead>\n\
          <tbody>\n\
            <tr><td class=\"lbl\">{handling_lbl}<small>{handling_sub}</small></td><td class=\"shared\" colspan=\"2\"><span class=\"ltr\">{handling}</span></td></tr>\n\
            <tr><td class=\"lbl\">{printing_lbl}<small><span class=\"ltr\">{bed_h:.1}</span> {unit_hr} &times; <span class=\"ltr\">{rate:.0}</span> ({col_parts}: <span class=\"ltr\">&times;{fp:.1}%</span> XY)</small></td><td class=\"num col-build\"><span class=\"ltr\">{print_b}</span></td><td class=\"num\"><span class=\"ltr\">{print_p}</span></td></tr>\n\
            <tr><td class=\"lbl\">{material_lbl}<small>{col_build} <span class=\"ltr\">{weight:.2}</span> {unit_kg} &middot; {col_parts} <span class=\"ltr\">{pwt:.2}</span> {unit_kg}</small></td><td class=\"num col-build\"><span class=\"ltr\">{mat_b}</span></td><td class=\"num\"><span class=\"ltr\">{mat_p}</span></td></tr>\n\
{internal_cost_rows_html}            <tr class=\"row-quoted\"><td class=\"lbl\">{quoted_print_lbl}</td><td class=\"num col-build\"><span class=\"ltr\">{mar_b}</span></td><td class=\"num\"><span class=\"ltr\">{mar_p}</span></td></tr>\n\
            <tr class=\"row-avg\"><td class=\"lbl\">{avg_part_lbl}</td><td class=\"num col-build\"><span class=\"ltr\">{per_part_b}</span></td><td class=\"num\"><span class=\"ltr\">{per_part}</span></td></tr>\n\
          </tbody>\n\
        </table>\n\
        <div class=\"card-foot\">{cost_foot} (<span class=\"ltr\">+{addons_tot}</span> {cur_disp})</div>\n\
      </div>\n\
    </section>\n\
    {views_html}\n\
    <footer class=\"page-foot\">\n\
      <span><span class=\"ltr-inline\">{company}</span> &middot; <span class=\"ltr\">{machine} / {mat_code}</span></span>\n\
      <span>{p1_footer_label}</span>\n\
    </footer>\n\
  </main>\n\
  {parts_page_html}\n\
  {detail_page_html}\n\
</body>\n\
</html>\n",
            doc_title = escape_xml(&doc_title_num),
            company = escape_xml(&self.config.company_name),
            toolbar_title = l.toolbar_title,
            print_btn = l.print_btn,
            created_lbl = l.created_lbl,
            created_at = escape_xml(&self.created_at),
            kpi_total = l.kpi_total,
            grand_total = format_money_1dp(recon.page2_grand_total),
            print_short = l.print_short,
            base_tot = format_money_1dp(recon.base_print_total),
            addons_short = l.addons_short,
            addons_tot = format_money_1dp(recon.addons_quoted_total),
            kpi_build = l.kpi_build,
            kpi_build_sub = l.kpi_build_sub,
            kpi_time = l.kpi_time,
            kpi_qty = l.kpi_qty,
            parts_word = l.parts_word,
            unique_word = l.unique_word,
            density_short = l.density_short,
            specs_title = l.specs_title,
            specs_hint = l.specs_hint,
            machine_lbl = l.machine_lbl,
            machine = escape_xml(&self.machine_name),
            mx = self.machine_size_mm[0],
            my = self.machine_size_mm[1],
            mz = self.machine_size_mm[2],
            material_lbl = l.material_lbl,
            mat_code = escape_xml(&self.material.short_code),
            mat_name = escape_xml(&self.material.name),
            outbox_lbl = l.outbox_lbl,
            ox = self.outbox_mm[0],
            oy = self.outbox_mm[1],
            oz = self.outbox_mm[2],
            density_lbl = l.density_lbl,
            dens = self.platform_density_pct,
            weight_lbl = l.weight_lbl,
            weight = self.platform_weight_kg,
            pwt = self.parts_bbox_weight_kg,
            pillow_note = l.pillow_note,
            pillow_z = self.config.pillow_z_mm,
            footprint_lbl = l.footprint_lbl,
            fp = self.footprint_ratio * 100.0,
            cost_title = l.cost_title,
            cost_hint = l.cost_hint,
            col_component = l.col_component,
            col_build = l.col_build,
            col_parts = l.col_parts,
            handling_lbl = l.handling_lbl,
            handling_sub = format!("{} {total_parts} {}", l.handling_sub_prefix, l.parts_word),
            handling = format_money_1dp(self.handling_cost),
            printing_lbl = l.printing_lbl,
            bed_h = self.est_build_hours,
            rate = self.config.machine_cost_per_hr,
            print_b = format_money_1dp(self.printing_build_cost),
            print_p = format_money_1dp(self.printing_parts_cost),
            mat_b = format_money_1dp(self.material_build_cost),
            mat_p = format_money_1dp(self.material_parts_cost),
            bm = self.config.build_margin,
            quoted_print_lbl = l.quoted_print_lbl,
            mar_b = format_money_1dp(self.margin_build_price),
            mar_p = format_money_1dp(self.margin_parts_price),
            avg_part_lbl = l.avg_part_lbl,
            per_part_b = format_money_1dp(self.per_part_build_price()),
            per_part = format_money_1dp(self.per_part_price),
            cost_foot = if show_internal {
                l.cost_foot
            } else if is_he {
                "עמוד זה מציג הדפסה בלבד. פירוט חלקים וגימורים בעמוד 2"
            } else {
                "Print-only summary. Itemized parts &amp; add-ons on Page 2"
            },
            p1_footer_label = p1_footer_label,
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
        let pp_margin = self.config.effective_post_process_margin();
        let recon = self.reconciliation();
        let _ = write!(
            out,
            "Machine,{}\nMaterial,{}\nCurrency,{}\nQuote Scope,{}\nOrder Parts,{}\nEstimated Beds,{:.2}\nTotal Builds,{}\nParts Inside Machine,{}\nExcluded Out-of-Bounds,{}\nOutbox X (mm),{:.2}\nOutbox Y (mm),{:.2}\nOutbox Z (mm),{:.3}\nTotal Volume (cm3),{:.3}\nPlatform Density (%),{:.2}\nPlatform Weight (kg),{:.3}\nParts BBox Weight (kg),{:.3}\nEst Build Time / Bed (h),{:.2}\nEst Build Time Total (h),{:.2}\nHandling,{:.2}\nPrinting Build,{:.2}\nPrinting Parts,{:.2}\nMaterial Build,{:.2}\nMaterial Parts,{:.2}\nFinishing Cost,{:.2}\nInserts Cost,{:.2}\nTotal Inserts,{}\nTotal Build,{:.2}\nTotal Parts,{:.2}\nBuild Markup,{:.2}\nParts Markup,{:.2}\nPost-Process Markup,{:.2}\nMargin Build,{:.2}\nMargin Parts,{:.2}\nPer Part Build Price,{:.2}\nPer Part Price,{:.2}\nQty Decay Delta,{:.2}\nMin Floor Delta,{:.2}\nMin Order Shortfall (pre-markup),{:.2}\nParts Table Grand Total,{:.2}\n\nQty,Line Type,Part,Size X (mm),Size Y (mm),Size Z (mm),Volume (cm3),Area (cm2),Finishing / Inserts,Add-ons Cost,Unit Price,Line Total,Manifold\n",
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
            self.parts_bbox_weight_kg,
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
            self.config.build_margin,
            self.config.part_margin,
            pp_margin,
            self.margin_build_price,
            self.margin_parts_price,
            self.per_part_build_price(),
            self.per_part_price,
            recon.qty_decay_delta,
            recon.min_floor_delta,
            recon.min_order_shortfall_pre_markup,
            recon.page2_grand_total,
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
/// with full part geometry, quantity, formula evaluation, and quantity decay support (SLS).
pub fn compute_part_addon_items_with_context(
    area_cm2: f64,
    volume_cm3: f64,
    size_mm: [f32; 3],
    part_qty: usize,
    build_qty: usize,
    quoting: &PartQuotingParams,
    cfg: &QuotingConfig,
) -> Vec<(String, f64, bool)> {
    compute_part_addon_items_for_studio(
        ProcessStudio::Sls,
        area_cm2,
        volume_cm3,
        size_mm,
        part_qty,
        build_qty,
        quoting,
        cfg,
        SlaPartQuoteMetrics::default(),
    )
}

/// Studio-aware add-on item evaluation supporting SLA finishing & support metrics (`support_area`,
/// `support_vol`, `shadow_area`). Hollowed parts carry no extra quoting fee.
#[allow(clippy::too_many_arguments)]
pub fn compute_part_addon_items_for_studio(
    studio: ProcessStudio,
    area_cm2: f64,
    volume_cm3: f64,
    size_mm: [f32; 3],
    part_qty: usize,
    build_qty: usize,
    quoting: &PartQuotingParams,
    cfg: &QuotingConfig,
    sla_metrics: SlaPartQuoteMetrics,
) -> Vec<(String, f64, bool)> {
    let caps = studio.capabilities();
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
        if let Some(pp) = cfg.post_process_for_studio(studio, id) {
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
                support_area: sla_metrics.support_area_cm2.max(0.0),
                support_vol: sla_metrics.support_vol_cm3.max(0.0),
                shadow_area: sla_metrics.shadow_area_cm2.max(0.0),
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
    if caps.amt_blast && quoting.amt_blast {
        items.push((
            "AMT BLAST".to_owned(),
            eval_pp("amt_blast", cfg.amt_base_fee, cfg.amt_area_rate),
            false,
        ));
    }
    if caps.dye_dipping && quoting.dye_dipping {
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
    if caps.sla_finishing {
        if quoting.support_removal {
            items.push((
                "Support Removal".to_owned(),
                eval_pp("support_removal", 15.0, 0.35),
                false,
            ));
        }
        if quoting.wash_and_cure {
            items.push((
                "Wash & Cure".to_owned(),
                eval_pp("wash_and_cure", 10.0, 0.0),
                false,
            ));
        }
        if quoting.wet_sand_polish {
            items.push((
                "Wet Sand / Polish".to_owned(),
                eval_pp("wet_sand_polish", 30.0, 0.25),
                false,
            ));
        }
        if quoting.clear_coat {
            items.push((
                "Clear Coat".to_owned(),
                eval_pp("clear_coat", 25.0, 0.20),
                false,
            ));
        }
    }
    if quoting.paint_coating {
        // List paint color/finish in the breakdown, but exclude it from automated price calculations.
        items.push((quoting.paint_label(), 0.0, false));
    }
    if caps.laser_marking && quoting.laser_marking {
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
    if quoting.cut_and_glued {
        items.push((
            "Cut & Glued".to_owned(),
            eval_pp("cut_and_glued", 0.0, 0.0),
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
    pub parts_bbox_weight_kg: f64,
    pub pillow_liters: f64,
    pub unsintered_bed_liters: f64,
    pub unsintered_pbb_liters: f64,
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
    let dummy_cfg = QuotingConfig {
        part_margin: 1.0,
        part_min_price: 0.0,
        ..QuotingConfig::default()
    };
    allocate_part_cost_components_entry(
        groups,
        handling_cost,
        material_parts_cost,
        printing_parts_cost,
        material,
        &dummy_cfg,
    )
    .into_iter()
    .map(|a| a.pre_margin_base)
    .collect()
}

/// Compute each part group's exact pre-markup cost shares (`Handling`, `Material`, `Printing`),
/// quantity decay multiplier, minimum floor flag, and final base print unit price.
pub fn allocate_part_cost_components_entry(
    groups: &[(usize, [f32; 3], f64)],
    handling_cost: f64,
    material_parts_cost: f64,
    printing_parts_cost: f64,
    material: &MaterialEntry,
    cfg: &QuotingConfig,
) -> Vec<PartAllocationBreakdown> {
    let total_qty: usize = groups.iter().map(|&(q, _, _)| q).sum();
    if total_qty == 0 {
        return vec![PartAllocationBreakdown::default(); groups.len()];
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
            let pre_margin_base = handling_per_part + mat_share + print_share;
            let qty_decay_mult = cfg.part_qty_decay.multiplier_for_qty(groups[i].0);
            let after_decay = pre_margin_base * cfg.part_margin * qty_decay_mult;
            let min_floor_applied = after_decay + 1e-9 < cfg.part_min_price;
            let base_unit_price = after_decay.max(cfg.part_min_price);
            PartAllocationBreakdown {
                handling_per_part,
                material_per_part: mat_share,
                printing_per_part: print_share,
                pre_margin_base,
                qty_decay_mult,
                min_floor_applied,
                base_unit_price,
            }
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
            parts_bbox_weight_kg: 0.0,
            pillow_liters: 0.0,
            unsintered_bed_liters: 0.0,
            unsintered_pbb_liters: 0.0,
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
        parts_bbox_weight_kg: parts_weight_kg,
        pillow_liters,
        unsintered_bed_liters,
        unsintered_pbb_liters,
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

fn html_scope_pill(rep: &BuildReport, is_he: bool) -> String {
    match rep.quote_scope {
        QuoteScope::OnBedOnly => {
            if is_he { "חלקים על המגש · מגש 1".to_owned() } else { "On Build Plate · 1 Bed".to_owned() }
        }
        QuoteScope::FullOrderShared => {
            if is_he {
                format!("הזמנה מלאה (משותף) · {:.1} מגשים", rep.estimated_beds)
            } else {
                format!("Full Order (Shared) · {:.1} beds", rep.estimated_beds)
            }
        }
        QuoteScope::FullOrderDedicated => {
            if is_he {
                format!("הזמנה מלאה (בלעדי) · {} מגשים", rep.total_builds)
            } else {
                format!("Full Order (Dedicated) · {} builds", rep.total_builds)
            }
        }
    }
}

struct QuoteLabels {
    brand_sub: &'static str,
    toolbar_title: &'static str,
    toggle_calc: &'static str,
    print_btn: &'static str,
    baseline_pill: &'static str,
    created_lbl: &'static str,
    meta_aria: &'static str,
    customer: &'static str,
    bed: &'static str,
    prepared_by: &'static str,
    notes: &'static str,
    kpi_total: &'static str,
    kpi_build: &'static str,
    kpi_build_sub: &'static str,
    kpi_time: &'static str,
    kpi_qty: &'static str,
    parts_word: &'static str,
    unique_word: &'static str,
    excluded_word: &'static str,
    density_short: &'static str,
    print_short: &'static str,
    addons_short: &'static str,
    specs_title: &'static str,
    specs_hint: &'static str,
    machine_lbl: &'static str,
    material_lbl: &'static str,
    outbox_lbl: &'static str,
    density_lbl: &'static str,
    weight_lbl: &'static str,
    pillow_note: &'static str,
    footprint_lbl: &'static str,
    order_scope: &'static str,
    cost_title: &'static str,
    cost_hint: &'static str,
    col_component: &'static str,
    col_build: &'static str,
    col_parts: &'static str,
    handling_lbl: &'static str,
    handling_sub_prefix: &'static str,
    printing_lbl: &'static str,
    direct_cost_lbl: &'static str,
    markup_lbl: &'static str,
    quoted_print_lbl: &'static str,
    avg_part_lbl: &'static str,
    cost_foot: &'static str,
    views_title: &'static str,
    views_hint_prefix: &'static str,
    grid_lbl: &'static str,
    height_lbl: &'static str,
    util_short: &'static str,
    view_iso: &'static str,
    view_front: &'static str,
    view_top: &'static str,
    view_side: &'static str,
    p2_title: &'static str,
    parts_caption_prefix: &'static str,
    col_qty: &'static str,
    col_part: &'static str,
    col_finish: &'static str,
    col_unit: &'static str,
    col_total: &'static str,
    col_notes: &'static str,
    short_handling: &'static str,
    short_material: &'static str,
    short_printing: &'static str,
    parts_total_lbl: &'static str,
    unit_hint: &'static str,
    pp_title: &'static str,
    pp_included_note: &'static str,
    pp_col_process: &'static str,
    pp_col_parts: &'static str,
    pp_col_total_qty: &'static str,
    pp_col_rule: &'static str,
    pp_col_cost: &'static str,
    pp_col_price: &'static str,
    pp_total_row: &'static str,
    calc_title: &'static str,
    calc_sub: &'static str,
    calc_c1_title: &'static str,
    calc_c2_title: &'static str,
    calc_c3_title: &'static str,
    calc_c4_title: &'static str,
    of_parts_cost: &'static str,
    cap_lbl: &'static str,
    min_floor_lbl: &'static str,
    floor_active: &'static str,
    floor_not_hit: &'static str,
    raw_print_lbl: &'static str,
    bed_area_lbl: &'static str,
    used_area_lbl: &'static str,
    est_beds_lbl: &'static str,
    virgin_lbl: &'static str,
    pillow_lbl: &'static str,
    decay_off: &'static str,
    pp_short: &'static str,
    min_part_lbl: &'static str,
    alloc_note: &'static str,
    bridge_lbl: &'static str,
    bridge_p1: &'static str,
    bridge_decay: &'static str,
    bridge_floor: &'static str,
    bridge_addons: &'static str,
    bridge_total: &'static str,
    review_title: &'static str,
    review_body: &'static str,
    detail_images_title: &'static str,
    detail_images_hint: &'static str,
}

impl QuoteLabels {
    const fn for_lang(is_he: bool) -> Self {
        if is_he {
            Self {
                brand_sub: "הדפסה בתלת-ממד · SLS",
                toolbar_title: "תצוגה מקדימה — הצעת מחיר",
                toggle_calc: "צרף פירוט חישוב להצעה",
                print_btn: "הדפסה / שמירה כ-PDF",
                baseline_pill: "מחירון 2022",
                created_lbl: "תאריך",
                meta_aria: "פרטי הזמנה",
                customer: "לקוח",
                bed: "מגש",
                prepared_by: "הוכן ע״י",
                notes: "הערות",
                kpi_total: "סה״כ להצעה (חלקים)",
                kpi_build: "מחיר מגש מלא",
                kpi_build_sub: "מגש שלם · הדפסה בלבד",
                kpi_time: "זמן הדפסה משוער",
                kpi_qty: "כמות וצפיפות",
                parts_word: "חלקים",
                unique_word: "דגמים",
                excluded_word: "הוחרגו",
                density_short: "צפיפות",
                print_short: "הדפסה",
                addons_short: "גימורים",
                specs_title: "נתוני הדפסה",
                specs_hint: "מידות ומשקלים",
                machine_lbl: "מכונה",
                material_lbl: "חומר",
                outbox_lbl: "מידות כלליות",
                density_lbl: "צפיפות מגש",
                weight_lbl: "משקל אבקה כולל",
                pillow_note: "כולל מצע",
                footprint_lbl: "ניצולת שטח (XY)",
                order_scope: "היקף הזמנה",
                cost_title: "פירוט עלויות",
                cost_hint: "מגש מלא לעומת חלקים במגש משותף",
                col_component: "רכיב",
                col_build: "מגש מלא",
                col_parts: "חלקים",
                handling_lbl: "טיפול",
                handling_sub_prefix: "תמחור טיפול ל-",
                printing_lbl: "הדפסה",
                direct_cost_lbl: "עלות ישירה (לפני תוספת רווח)",
                markup_lbl: "מקדם תמחור",
                quoted_print_lbl: "מחיר הדפסה סופי",
                avg_part_lbl: "מחיר ממוצע לחלק (הדפסה)",
                cost_foot: "עמוד זה מציג הדפסה בלבד. פירוט חלקים, גימורים והסבר החישוב בעמוד 2",
                views_title: "תצוגת המגש",
                views_hint_prefix: "פריסה בפועל על",
                grid_lbl: "רשת",
                height_lbl: "גובה",
                util_short: "ניצולת",
                view_iso: "מבט איזומטרי",
                view_front: "מבט חזית (XZ)",
                view_top: "מבט על (XY)",
                view_side: "מבט צד (YZ)",
                p2_title: "פירוט חלקים וגימורים",
                parts_caption_prefix: "פירוט החלקים במגש",
                col_qty: "כמות",
                col_part: "חלק",
                col_finish: "גימורים ותוספות",
                col_unit: "יחידה",
                col_total: "סה״כ",
                col_notes: "הערות לייצור",
                short_handling: "טיפול",
                short_material: "חומר",
                short_printing: "הדפסה",
                parts_total_lbl: "סה״כ להצעה",
                unit_hint: "מתחת למחיר: הדפסה + גימור",
                pp_title: "ריכוז גימורים ואינסרטים",
                pp_included_note: "כלול בטבלת החלקים מעל — פירוט בלבד, לא מתווסף",
                pp_col_process: "טיפול / רכיב",
                pp_col_parts: "חלקים",
                pp_col_total_qty: "כמות כוללת",
                pp_col_rule: "אופן החישוב",
                pp_col_cost: "עלות גולמית",
                pp_col_price: "מחיר סופי",
                pp_total_row: "סה״כ גימורים ואינסרטים",
                calc_title: "איך המחיר מחושב (מחירון 2022 — לבדיקת מנהל)",
                calc_sub: "כל התעריפים והנוסחאות ניתנים לעדכון במאגר התמחור",
                calc_c1_title: "1. עלות טיפול (לפי כמות)",
                calc_c2_title: "2. זמן עבודה ועלות הדפסה",
                calc_c3_title: "3. חומר ואבקה",
                calc_c4_title: "4. מקדמי רווח, מינימום וחלוקה לחלק",
                of_parts_cost: "מעלות החלקים",
                cap_lbl: "תקרה",
                min_floor_lbl: "מינימום לחלק",
                floor_active: "הופעל",
                floor_not_hit: "לא נדרש",
                raw_print_lbl: "הדפסה נטו",
                bed_area_lbl: "שטח מגש",
                used_area_lbl: "שטח בשימוש",
                est_beds_lbl: "מגשים משוערים",
                virgin_lbl: "אבקה חדשה",
                pillow_lbl: "מצע תחתון",
                decay_off: "הנחת כמות: לא פעילה",
                pp_short: "גימורים",
                min_part_lbl: "מינ׳ לחלק",
                alloc_note: "חלוקה בין החלקים: טיפול שווה · חומר לפי משקל · הדפסה לפי נפח חוסם",
                bridge_lbl: "מעבר עמ׳ 1 ← 2:",
                bridge_p1: "הדפסה עמ׳ 1",
                bridge_decay: "הנחת כמות",
                bridge_floor: "השלמת מינ׳",
                bridge_addons: "גימורים",
                bridge_total: "סה״כ עמ׳ 2:",
                review_title: "נתוני בסיס לבחינה מחדש (לא עודכנו מאז 2022):",
                review_body: "עלות שעת מכונה · קצב בנייה · חימום והכנה · מצע תחתון · % אבקה חדשה · מחיר אבקה · עקומת טיפול · מקדמי הדפסה וגימורים · מינימום הזמנה.",
                detail_images_title: "תמונות פרטים לחלקים",
                detail_images_hint: "צילומי תקריב והערות המצורפים לחלקים בהצעה",
            }
        } else {
            Self {
                brand_sub: "Additive Manufacturing Quotation",
                toolbar_title: "SLS Quote Preview",
                toggle_calc: "Include Calculation Basis in Quote",
                print_btn: "Print / Save PDF",
                baseline_pill: "2022 Baseline",
                created_lbl: "Created",
                meta_aria: "Order metadata",
                customer: "Customer",
                bed: "Bed",
                prepared_by: "Prepared by",
                notes: "Notes",
                kpi_total: "Quoted Parts Total",
                kpi_build: "Full Build Quote (Solo)",
                kpi_build_sub: "Full cake · print only",
                kpi_time: "Est. Build Time",
                kpi_qty: "Parts &amp; Density",
                parts_word: "parts",
                unique_word: "unique",
                excluded_word: "excluded OOB",
                density_short: "density",
                print_short: "Print",
                addons_short: "Add-ons",
                specs_title: "Build Specifications",
                specs_hint: "Platform geometry",
                machine_lbl: "Machine",
                material_lbl: "Material",
                outbox_lbl: "Outbox",
                density_lbl: "Platform Density",
                weight_lbl: "Platform Cake Weight",
                pillow_note: "incl. pillow",
                footprint_lbl: "Footprint Ratio",
                order_scope: "Order Scope",
                cost_title: "Cost Comparison",
                cost_hint: "Build = solo bed · Parts = shared bed",
                col_component: "Component",
                col_build: "Build",
                col_parts: "Parts",
                handling_lbl: "Handling",
                handling_sub_prefix: "Shared curve across",
                printing_lbl: "Printing",
                direct_cost_lbl: "Direct Cost (pre-margin)",
                markup_lbl: "Markup Multiplier",
                quoted_print_lbl: "Quoted Print Price",
                avg_part_lbl: "Avg. / Part (print only)",
                cost_foot: "Print-only summary. Itemized parts, add-ons &amp; formula review on Page 2",
                views_title: "Platform Layout Views",
                views_hint_prefix: "Visible parts inside",
                grid_lbl: "grid",
                height_lbl: "Z height",
                util_short: "Outbox",
                view_iso: "Isometric View",
                view_front: "Front (XZ)",
                view_top: "Top (XY)",
                view_side: "Side (YZ)",
                p2_title: "Parts Breakdown &amp; Calculation Basis",
                parts_caption_prefix: "Included Parts",
                col_qty: "Qty",
                col_part: "Part",
                col_finish: "Finish Summary",
                col_unit: "Unit",
                col_total: "Total",
                col_notes: "Notes",
                short_handling: "Handl",
                short_material: "Mat",
                short_printing: "Print",
                parts_total_lbl: "Parts &amp; Post-Processing Total",
                unit_hint: "Subline = Print + Add-on",
                pp_title: "Post-Processing &amp; Hardware Summary",
                pp_included_note: "Already included in the parts table above — breakdown only, not added",
                pp_col_process: "Process / Hardware",
                pp_col_parts: "Parts",
                pp_col_total_qty: "Total Qty",
                pp_col_rule: "Active Rule (pre-markup)",
                pp_col_cost: "Cost (pre-markup)",
                pp_col_price: "Price",
                pp_total_row: "Total Post-Processing &amp; Hardware",
                calc_title: "Calculation Basis — Legacy 2022 Pentaho Model (Supervisor Review)",
                calc_sub: "All rates &amp; formulas editable in Quoting Database",
                calc_c1_title: "1. Handling Power-Law Curve",
                calc_c2_title: "2. Build Time &amp; Machine Printing",
                calc_c3_title: "3. Material &amp; Powder Cake",
                calc_c4_title: "4. Margins, Floors &amp; Part Allocation",
                of_parts_cost: "of Parts cost",
                cap_lbl: "Cap",
                min_floor_lbl: "Min floor",
                floor_active: "active",
                floor_not_hit: "not hit",
                raw_print_lbl: "Raw print",
                bed_area_lbl: "Bed area",
                used_area_lbl: "Outbox XY",
                est_beds_lbl: "Est. beds",
                virgin_lbl: "virgin",
                pillow_lbl: "Pillow",
                decay_off: "Decay: Off",
                pp_short: "PP",
                min_part_lbl: "Min part",
                alloc_note: "Alloc: Handling = 1/N equal · Material = eff. powder wt · Printing = bbox vol (dx·dy·dz)",
                bridge_lbl: "P.1 → P.2 Reconciliation:",
                bridge_p1: "P.1 Print (Parts)",
                bridge_decay: "Decay",
                bridge_floor: "Min Floor",
                bridge_addons: "Add-ons",
                bridge_total: "P.2 Total",
                review_title: "Supervisor Review Levers (unchanged since 2022):",
                review_body: "Hourly machine rate · Build speed · Setup time · Powder pillow · Virgin refresh · Powder price · Handling curve · Print markups · Post-process markup (configurable in DB) · Min order floors.",
                detail_images_title: "Part Detail Images",
                detail_images_hint: "Captured callouts and notes attached to quoted parts",
            }
        }
    }
}

pub(crate) fn escape_xml(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&#39;")
}

fn describe_breakdown_rule(
    summary_label: &str,
    is_insert: bool,
    quoting: &PartQuotingParams,
    cfg: &QuotingConfig,
    pp_shortfalls: &HashMap<String, f64>,
) -> (String, f64) {
    if is_insert {
        let key = summary_label
            .strip_prefix("Inserts: ")
            .unwrap_or(summary_label)
            .trim();
        if let Some(item) = cfg.insert_item_by_key(key) {
            let decay = if item.qty_decay_enabled { " · decay" } else { "" };
            return (
                format!("{:.2} hw + {:.2} labor / insert{decay}", item.unit_hw_cost, item.unit_labor_cost),
                0.0,
            );
        }
        return ("Custom insert rate".to_owned(), 0.0);
    }
    if summary_label == quoting.paint_label() {
        return ("Manual quote (excluded)".to_owned(), 0.0);
    }
    let id = if summary_label == "AMT BLAST" {
        Some("amt_blast")
    } else if summary_label == "Dye Dip" || summary_label.starts_with("Dye: ") {
        Some("dye_dipping")
    } else if summary_label == quoting.laser_label() {
        Some("laser_marking")
    } else if summary_label == "Serviceability Tag" {
        Some("serviceability_tag")
    } else if summary_label == "Inspections" {
        Some("inspections")
    } else if summary_label == "Cut & Glued" {
        Some("cut_and_glued")
    } else {
        None
    };
    let Some(pp_id) = id else {
        return ("Custom rule".to_owned(), 0.0);
    };
    let shortfall = pp_shortfalls.get(pp_id).copied().unwrap_or(0.0);
    let Some(pp) = cfg.post_process_by_id(pp_id) else {
        return (String::new(), shortfall);
    };
    if !pp.enabled {
        return ("Disabled in DB".to_owned(), 0.0);
    }
    let mut parts = Vec::new();
    if pp.base_fee > 0.0 {
        parts.push(format!("{:.1} flat", pp.base_fee));
    }
    if pp.area_rate > 0.0 {
        parts.push(format!("{:.2}/cm2", pp.area_rate));
    }
    if pp.volume_rate > 0.0 {
        parts.push(format!("{:.2}/cm3", pp.volume_rate));
    }
    if pp_id == "inspections" {
        parts.push(format!("{} dims", quoting.inspection_dims.max(1)));
    }
    if pp_id == "dye_dipping" {
        let c = quoting.dye_color.trim();
        let is_black = c.is_empty()
            || c.eq_ignore_ascii_case("black")
            || c.eq_ignore_ascii_case("ral 9005")
            || c.eq_ignore_ascii_case("ral9005");
        if !is_black && cfg.dye_other_color_surcharge > 0.0 {
            parts.push(format!("+{:.1} color", cfg.dye_other_color_surcharge));
        }
    }
    let mut text = if parts.is_empty() {
        match &pp.formula {
            FormulaTemplate::Custom(expr) => expr.clone(),
            other => other.label().to_owned(),
        }
    } else {
        parts.join(" + ")
    };
    if pp.min_fee > 0.0 {
        text.push_str(&format!(" · min {:.1}/part", pp.min_fee));
    }
    if pp.min_order_price > 0.0 {
        if shortfall > 1e-6 {
            text.push_str(&format!(
                " · min order {:.1} (+{} shortfall)",
                pp.min_order_price,
                format_money_1dp(shortfall)
            ));
        } else {
            text.push_str(&format!(" · min order {:.1}", pp.min_order_price));
        }
    }
    if pp.qty_decay_enabled {
        text.push_str(" · decay");
    }
    (text, shortfall)
}

fn localize_post_process_label(label: &str, is_he: bool) -> &str {
    if is_he && label == "Cut & Glued" {
        "חתוך ומודבק"
    } else {
        label
    }
}

fn post_process_enabled_on_part(id: &str, q: &PartQuotingParams) -> bool {
    match id {
        "amt_blast" => q.amt_blast,
        "dye_dipping" => q.dye_dipping,
        "support_removal" => q.support_removal,
        "wash_and_cure" => q.wash_and_cure,
        "wet_sand_polish" => q.wet_sand_polish,
        "clear_coat" => q.clear_coat,
        "paint_coating" => q.paint_coating,
        "laser_marking" => q.laser_marking,
        "serviceability_tag" => q.serviceability_tag,
        "inspections" => q.inspections,
        "cut_and_glued" => q.cut_and_glued,
        _ => false,
    }
}

fn post_process_label_matches(id: &str, label: &str, q: &PartQuotingParams) -> bool {
    match id {
        "amt_blast" => label == "AMT BLAST",
        "dye_dipping" => label == "Dye Dip" || label.starts_with("Dye: "),
        "support_removal" => label == "Support Removal",
        "wash_and_cure" => label == "Wash & Cure",
        "wet_sand_polish" => label == "Wet Sand / Polish",
        "clear_coat" => label == "Clear Coat",
        "paint_coating" => label == q.paint_label(),
        "laser_marking" => label == q.laser_label(),
        "serviceability_tag" => label == "Serviceability Tag",
        "inspections" => label == "Inspections",
        "cut_and_glued" => label == "Cut & Glued",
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
    let addons_quoted_per_part = addons_cost * cfg.effective_post_process_margin();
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
