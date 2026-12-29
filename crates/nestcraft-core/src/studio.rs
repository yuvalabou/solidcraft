//! Top-level manufacturing process studio (`SLS Studio` vs. `SLA Studio`) and declarative
//! capability matrix gating UI bars, inspectors, analysis, quoting, and post-processing.

use serde::{Deserialize, Serialize};

/// Top-level additive manufacturing studio inside NestCraft.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ProcessStudio {
    /// Powder-bed Selective Laser Sintering (SLS).
    #[default]
    Sls,
    /// Resin Stereolithography (SLA).
    Sla,
}

impl ProcessStudio {
    /// All supported process studios in switcher display order.
    pub const ALL: [Self; 2] = [Self::Sls, Self::Sla];

    /// Compact switcher label (`"SLS"` or `"SLA"`).
    pub const fn label(self) -> &'static str {
        match self {
            Self::Sls => "SLS",
            Self::Sla => "SLA",
        }
    }

    /// Full studio display name (`"SLS Studio"` or `"SLA Studio"`).
    pub const fn full_name(self) -> &'static str {
        match self {
            Self::Sls => "SLS Studio",
            Self::Sla => "SLA Studio",
        }
    }

    /// Default build layer height in millimetres when the active machine preset does not override it.
    pub const fn default_layer_mm(self) -> f32 {
        match self {
            Self::Sls => 0.10,
            Self::Sla => 0.10,
        }
    }

    /// Default material identifier for a fresh build job in this studio.
    pub const fn default_material_id(self) -> &'static str {
        match self {
            Self::Sls => "pa2200",
            Self::Sla => "sla_9120",
        }
    }

    /// Default part-to-part clearance in millimetres for a fresh build job in this studio.
    pub const fn default_clearance_mm(self) -> f32 {
        match self {
            Self::Sls => 2.5,
            Self::Sla => 7.0,
        }
    }

    /// Default automatic thin-wall screening threshold in millimetres.
    pub const fn thin_wall_threshold_mm(self) -> f32 {
        match self {
            Self::Sls => 0.6,
            Self::Sla => 0.8,
        }
    }

    /// Declarative capability flags controlling which tools and options are shown for this studio.
    pub const fn capabilities(self) -> StudioCapabilities {
        match self {
            Self::Sls => StudioCapabilities {
                z_comp: true,
                firewall: true,
                nest_2d: true,
                nest_3d: true,
                gravity_settle: true,
                sinterbox: true,
                sprue_tree: true,
                amt_hanger: true,
                thermal_map: true,
                interlock_check: true,
                z_risk_zone: true,
                sla_cavities: false,
                sla_overhangs: false,
                sla_shadow_area: false,
                cleaning_sheet: true,
                amt_blast: true,
                dye_dipping: true,
                laser_marking: true,
                sla_finishing: false,
                sla_warning_pills: false,
                no_build_zone: true,
            },
            Self::Sla => StudioCapabilities {
                z_comp: true,
                firewall: false,
                nest_2d: true,
                nest_3d: false,
                gravity_settle: false,
                sinterbox: false,
                sprue_tree: false,
                amt_hanger: false,
                thermal_map: false,
                interlock_check: false,
                z_risk_zone: false,
                sla_cavities: true,
                sla_overhangs: true,
                sla_shadow_area: true,
                cleaning_sheet: true,
                amt_blast: false,
                dye_dipping: false,
                laser_marking: true,
                sla_finishing: true,
                sla_warning_pills: true,
                no_build_zone: true,
            },
        }
    }
}

/// Declarative per-studio feature availability matrix.
///
/// Unavailable features are hidden in toolbars, inspectors, and context menus.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StudioCapabilities {
    // Edit bar
    pub z_comp: bool,
    pub firewall: bool,
    // Nest / Prepare bar
    pub nest_2d: bool,
    pub nest_3d: bool,
    pub gravity_settle: bool,
    pub sinterbox: bool,
    pub sprue_tree: bool,
    pub amt_hanger: bool,
    // Analyze bar
    pub thermal_map: bool,
    pub interlock_check: bool,
    pub z_risk_zone: bool,
    pub sla_cavities: bool,
    pub sla_overhangs: bool,
    pub sla_shadow_area: bool,
    // Shared / Post-process / Chamber
    pub cleaning_sheet: bool,
    pub amt_blast: bool,
    pub dye_dipping: bool,
    pub laser_marking: bool,
    pub sla_finishing: bool,
    pub sla_warning_pills: bool,
    pub no_build_zone: bool,
}
