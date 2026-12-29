//! Parameter-based build-time estimator with online reinforcement learning.
//!
//! Models scanning-laser SLA and SLS build duration from physical laser & layer parameters —
//! including **scan time**, **contour time**, **hatch time**, and **minimum layer time** —
//! alongside Z height, layer count, slice area, volume, surface area, part count, and SLA
//! support shadow/volume. Works out of the box from parametric priors and continuously adapts
//! per `(studio, machine, material)` as actual print durations are logged.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::model::BuildJob;
use crate::sla_analysis::SlaAnalysisReport;
use crate::slice::SliceDistribution;
use crate::studio::ProcessStudio;

/// Number of features in [`BuildTimeFeatures`].
pub const TIME_FEATURE_COUNT: usize = 14;

/// Maximum experience-replay records retained in [`TimeModelStore`].
pub const MAX_TIME_HISTORY_RECORDS: usize = 500;

/// Human-readable display labels matching each slot in [`BuildTimeFeatures::to_array`].
pub const TIME_FEATURE_LABELS: [&str; TIME_FEATURE_COUNT] = [
    "Setup / Warm-up",
    "Z Height",
    "Layer Recoat",
    "Contour Time",
    "Hatch Time",
    "Scan / Jump Time",
    "Min Layer Time",
    "Part Volume",
    "Surface Area",
    "Part Count",
    "Peak Slice Area",
    "Mean Slice Area",
    "Support Volume",
    "Shadow Area",
];

/// Feature normalization scales used for stable, scale-balanced online RL updates.
const FEATURE_SCALES: [f64; TIME_FEATURE_COUNT] = [
    1.0,    // bias
    200.0,  // max_z_mm
    2000.0, // layers
    2.0,    // contour_time_hr
    4.0,    // hatch_time_hr
    1.0,    // scan_time_hr (jump/optical overhead)
    2.0,    // min_layer_time_hr
    500.0,  // part_volume_cm3
    2000.0, // surface_area_cm2
    20.0,   // part_count
    400.0,  // peak_slice_area_cm2
    200.0,  // mean_slice_area_cm2
    100.0,  // support_vol_cm3
    200.0,  // shadow_area_cm2
];

fn clean_non_neg(v: f64, default: f64, hi: f64) -> f64 {
    if v.is_finite() {
        v.clamp(0.0, hi)
    } else {
        default
    }
}

fn clean_pos(v: f64, default: f64, lo: f64, hi: f64) -> f64 {
    if v.is_finite() {
        v.clamp(lo, hi)
    } else {
        default
    }
}

/// Editable physical laser & layer timing priors used to compute day-1 parametric time estimates.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LaserTimePriors {
    /// Fixed warm-up, leveling, and turnaround overhead (hours).
    pub setup_hrs: f64,
    /// Laser border/contour scan speed (mm/s).
    pub contour_speed_mm_s: f64,
    /// Laser interior hatch fill scan speed (mm/s).
    pub hatch_speed_mm_s: f64,
    /// Laser hatch line spacing (mm).
    pub hatch_spacing_mm: f64,
    /// Minimum enforced duration per layer (seconds) for settling/cooling/recoating.
    pub min_layer_time_s: f64,
    /// Base recoater / wiper / Z-lift cycle time per layer (seconds).
    pub recoat_time_s: f64,
    /// Laser jump / skywriting / island-repositioning overhead per part per layer (seconds).
    pub jump_overhead_s_per_part: f64,
}

impl Default for LaserTimePriors {
    fn default() -> Self {
        Self::for_studio(ProcessStudio::Sla)
    }
}

impl LaserTimePriors {
    /// Reasonable physical defaults for SLS powder-bed vs. scanning-laser SLA.
    pub fn for_studio(studio: ProcessStudio) -> Self {
        match studio {
            ProcessStudio::Sls => Self {
                setup_hrs: 2.0,
                contour_speed_mm_s: 3000.0,
                hatch_speed_mm_s: 5000.0,
                hatch_spacing_mm: 0.25,
                min_layer_time_s: 16.0,
                recoat_time_s: 10.0,
                jump_overhead_s_per_part: 0.03,
            },
            ProcessStudio::Sla => Self {
                setup_hrs: 0.5,
                contour_speed_mm_s: 1200.0,
                hatch_speed_mm_s: 4000.0,
                hatch_spacing_mm: 0.10,
                min_layer_time_s: 12.0,
                recoat_time_s: 8.0,
                jump_overhead_s_per_part: 0.05,
            },
        }
    }

    /// Return a finite, range-clamped copy safe for hostile input.
    #[must_use]
    pub fn sanitized(self) -> Self {
        Self {
            setup_hrs: clean_non_neg(self.setup_hrs, 0.5, 48.0),
            contour_speed_mm_s: clean_pos(self.contour_speed_mm_s, 1200.0, 10.0, 50_000.0),
            hatch_speed_mm_s: clean_pos(self.hatch_speed_mm_s, 4000.0, 10.0, 50_000.0),
            hatch_spacing_mm: clean_pos(self.hatch_spacing_mm, 0.10, 0.01, 5.0),
            min_layer_time_s: clean_non_neg(self.min_layer_time_s, 12.0, 600.0),
            recoat_time_s: clean_non_neg(self.recoat_time_s, 8.0, 600.0),
            jump_overhead_s_per_part: clean_non_neg(self.jump_overhead_s_per_part, 0.05, 30.0),
        }
    }

    /// Construct default physical prior weights mapping [`BuildTimeFeatures`] directly to hours.
    pub fn default_prior_weights(self) -> [f64; TIME_FEATURE_COUNT] {
        let p = self.sanitized();
        let mut w = [0.0_f64; TIME_FEATURE_COUNT];
        w[0] = p.setup_hrs;               // bias (setup_hrs)
        w[2] = p.recoat_time_s / 3600.0;  // layers * recoat_time_s
        w[3] = 1.0;                       // contour_time_hr
        w[4] = 1.0;                       // hatch_time_hr
        w[5] = 1.0;                       // scan_time_hr (jump/optical overhead)
        w[6] = 1.0;                       // min_layer_time_hr (wait floor)
        w
    }
}

/// Extracted deterministic feature vector describing a single build job for time estimation.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct BuildTimeFeatures {
    pub bias: f64,
    pub max_z_mm: f64,
    pub layers: f64,
    /// Laser contour/border scan time (hours).
    pub contour_time_hr: f64,
    /// Laser interior hatch fill scan time (hours).
    pub hatch_time_hr: f64,
    /// Laser jump & scanner repositioning overhead time (hours).
    pub scan_time_hr: f64,
    /// Cumulative floor wait time enforcing `min_layer_time_s` across layers (hours).
    pub min_layer_time_hr: f64,
    pub part_volume_cm3: f64,
    pub surface_area_cm2: f64,
    pub part_count: f64,
    pub peak_slice_area_cm2: f64,
    pub mean_slice_area_cm2: f64,
    pub support_vol_cm3: f64,
    pub shadow_area_cm2: f64,
}

impl BuildTimeFeatures {
    /// Extract all 14 build-time features deterministically from `job` and optional analyses.
    pub fn extract(
        job: &BuildJob,
        layer_height_mm: f32,
        priors: LaserTimePriors,
        slice_opt: Option<&SliceDistribution>,
        sla_opt: Option<&SlaAnalysisReport>,
    ) -> Self {
        let p = priors.sanitized();
        let layer_mm = clean_pos(f64::from(layer_height_mm), 0.10, 0.01, 2.0);
        let metrics = job.bed_metrics();

        if metrics.on_bed_count == 0 {
            return Self::default();
        }

        let mut total_area_mm2 = 0.0_f64;
        for inst in &job.instances {
            if !job.is_instance_visible(inst) {
                continue;
            }
            let Some(proto) = job.part(inst.part_id) else {
                continue;
            };
            let wb = inst.mesh_world_bounds(&proto.mesh);
            if job.is_bounds_on_bed(wb) {
                total_area_mm2 += proto.mesh.surface_area_mm2.max(0.0);
            }
        }

        let max_z_mm = clean_non_neg(f64::from(metrics.max_z_mm), 0.0, 5000.0);
        let layers = (max_z_mm / layer_mm).max(1.0);
        let part_volume_mm3 = clean_non_neg(metrics.volume_mm3, 0.0, 1e12);
        let part_volume_cm3 = part_volume_mm3 / 1_000.0;
        let surface_area_cm2 = clean_non_neg(total_area_mm2 / 100.0, 0.0, 1e9);
        let part_count = metrics.on_bed_count as f64;

        let (support_vol_cm3, shadow_area_cm2) = match (job.studio, sla_opt) {
            (ProcessStudio::Sla, Some(sla)) => (
                clean_non_neg(sla.summary.total_support_volume_cm3, 0.0, 1e7),
                clean_non_neg(sla.summary.total_shadow_area_cm2, 0.0, 1e7),
            ),
            _ => (0.0, 0.0),
        };

        // Contour length proxy: total surface area divided by layer height gives cumulative
        // vertical wall perimeter across all slices (in mm); supports add perimeter proportional to shadow.
        let support_contour_mm = (shadow_area_cm2 * 100.0).sqrt() * 4.0 * layers * 0.25;
        let total_contour_mm = (total_area_mm2 / layer_mm) + support_contour_mm;
        let contour_time_s = total_contour_mm / p.contour_speed_mm_s;

        // Hatch length: cured cross-section area integrated over layers = volume / layer_height,
        // divided by hatch spacing gives total hatch vector length in mm.
        let total_cured_vol_mm3 = part_volume_mm3 + support_vol_cm3 * 1_000.0;
        let total_hatch_mm = (total_cured_vol_mm3 / layer_mm) / p.hatch_spacing_mm;
        let hatch_time_s = total_hatch_mm / p.hatch_speed_mm_s;

        // Scanner jump & island-repositioning overhead across layers.
        let jump_scan_s = layers * part_count * p.jump_overhead_s_per_part;

        // Compute slice area statistics & cumulative minimum-layer-time wait floor.
        let (peak_slice_area_cm2, mean_slice_area_cm2, min_layer_wait_s) =
            if let Some(slice) = slice_opt.filter(|s| !s.layers.is_empty()) {
                let sample_scale = (f64::from(slice.layer_step_mm) / layer_mm).max(0.0);
                let mut wait_s = 0.0_f64;
                for s in &slice.layers {
                    let area_mm2 = s.area_mm2.max(0.0);
                    let layer_hatch_s = (area_mm2 / p.hatch_spacing_mm) / p.hatch_speed_mm_s;
                    // Approximate slice perimeter from area & part count: 2*sqrt(pi * area * count).
                    let n_parts = s.part_count.max(1) as f64;
                    let approx_perim_mm =
                        2.0 * (std::f64::consts::PI * area_mm2 * n_parts).sqrt();
                    let layer_contour_s = approx_perim_mm / p.contour_speed_mm_s;
                    let layer_jump_s = n_parts * p.jump_overhead_s_per_part;
                    let active_s =
                        p.recoat_time_s + layer_hatch_s + layer_contour_s + layer_jump_s;
                    if active_s < p.min_layer_time_s {
                        wait_s += (p.min_layer_time_s - active_s) * sample_scale;
                    }
                }
                (
                    clean_non_neg(slice.peak_area_mm2 / 100.0, 0.0, 1e6),
                    clean_non_neg(slice.mean_area_mm2 / 100.0, 0.0, 1e6),
                    wait_s,
                )
            } else {
                let mean_area_mm2 = if max_z_mm > 1e-4 {
                    part_volume_mm3 / max_z_mm
                } else {
                    0.0
                };
                let avg_active_s = p.recoat_time_s
                    + (contour_time_s + hatch_time_s + jump_scan_s) / layers.max(1.0);
                let wait_s = (p.min_layer_time_s - avg_active_s).max(0.0) * layers;
                let mean_cm2 = clean_non_neg(mean_area_mm2 / 100.0, 0.0, 1e6);
                (mean_cm2, mean_cm2, wait_s)
            };

        Self {
            bias: 1.0,
            max_z_mm,
            layers,
            contour_time_hr: clean_non_neg(contour_time_s / 3600.0, 0.0, 1e5),
            hatch_time_hr: clean_non_neg(hatch_time_s / 3600.0, 0.0, 1e5),
            scan_time_hr: clean_non_neg(jump_scan_s / 3600.0, 0.0, 1e5),
            min_layer_time_hr: clean_non_neg(min_layer_wait_s / 3600.0, 0.0, 1e5),
            part_volume_cm3,
            surface_area_cm2,
            part_count,
            peak_slice_area_cm2,
            mean_slice_area_cm2,
            support_vol_cm3,
            shadow_area_cm2,
        }
    }

    /// Pack features in canonical order matching [`TIME_FEATURE_LABELS`].
    pub fn to_array(&self) -> [f64; TIME_FEATURE_COUNT] {
        [
            clean_non_neg(self.bias, 0.0, 1.0),
            clean_non_neg(self.max_z_mm, 0.0, 5000.0),
            clean_non_neg(self.layers, 0.0, 500_000.0),
            clean_non_neg(self.contour_time_hr, 0.0, 1e5),
            clean_non_neg(self.hatch_time_hr, 0.0, 1e5),
            clean_non_neg(self.scan_time_hr, 0.0, 1e5),
            clean_non_neg(self.min_layer_time_hr, 0.0, 1e5),
            clean_non_neg(self.part_volume_cm3, 0.0, 1e8),
            clean_non_neg(self.surface_area_cm2, 0.0, 1e8),
            clean_non_neg(self.part_count, 0.0, 1e6),
            clean_non_neg(self.peak_slice_area_cm2, 0.0, 1e6),
            clean_non_neg(self.mean_slice_area_cm2, 0.0, 1e6),
            clean_non_neg(self.support_vol_cm3, 0.0, 1e7),
            clean_non_neg(self.shadow_area_cm2, 0.0, 1e7),
        ]
    }

    /// Total parametric laser scan hours (`contour + hatch + jump/scan`).
    pub fn total_laser_scan_hr(&self) -> f64 {
        self.contour_time_hr + self.hatch_time_hr + self.scan_time_hr
    }
}

/// Composite key identifying a learned time model (`(studio, machine_name, material_id)`).
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct TimeModelKey {
    pub studio: ProcessStudio,
    pub machine_name: String,
    pub material_id: String,
}

impl TimeModelKey {
    pub fn new(
        studio: ProcessStudio,
        machine_name: impl Into<String>,
        material_id: impl Into<String>,
    ) -> Self {
        Self {
            studio,
            machine_name: machine_name.into().trim().to_owned(),
            material_id: material_id.into().trim().to_ascii_lowercase(),
        }
    }

    /// Canonical string key for JSON map serialization (`"sla|VIPER 1|sla_9120"`).
    pub fn storage_id(&self) -> String {
        format!(
            "{}|{}|{}",
            self.studio.label().to_ascii_lowercase(),
            self.machine_name,
            self.material_id
        )
    }

    /// Fallback key matching any material on the same machine (`material_id = "*"`).
    pub fn machine_fallback(&self) -> Self {
        Self {
            studio: self.studio,
            machine_name: self.machine_name.clone(),
            material_id: "*".to_owned(),
        }
    }

    /// Fallback key matching any machine/material in the same studio (`"*"`).
    pub fn studio_fallback(&self) -> Self {
        Self {
            studio: self.studio,
            machine_name: "*".to_owned(),
            material_id: "*".to_owned(),
        }
    }
}

/// Confidence tier displayed alongside the estimated print duration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimeConfidence {
    /// Zero logged runs; pure physical/parametric prior.
    Prior,
    /// 1..=4 logged runs; actively learning.
    Learning(u64),
    /// 5+ logged runs; calibrated against shop history.
    Calibrated(u64),
}

impl TimeConfidence {
    pub fn badge(self) -> String {
        match self {
            Self::Prior => "Prior".to_owned(),
            Self::Learning(n) => format!("Learning ({n})"),
            Self::Calibrated(n) => format!("Calibrated ({n})"),
        }
    }
}

/// Predicted build duration with uncertainty band and per-feature hour contributions.
#[derive(Debug, Clone, PartialEq)]
pub struct TimeEstimate {
    pub hours: f64,
    pub uncertainty_hours: f64,
    pub confidence: TimeConfidence,
    /// Per-feature contribution in hours matching [`TIME_FEATURE_LABELS`].
    pub contributions: [f64; TIME_FEATURE_COUNT],
    pub used_key: Option<TimeModelKey>,
}

/// Outcome returned when logging an actual completed print duration.
#[derive(Debug, Clone, PartialEq)]
pub struct TimeUpdateSummary {
    pub predicted_before_hr: f64,
    pub predicted_after_hr: f64,
    pub actual_hr: f64,
    pub error_before_hr: f64,
    pub error_after_hr: f64,
    pub reward: f64,
    pub sample_count: u64,
}

/// Single persisted experience-replay record in `time_history.json`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct BuildTimeRecord {
    pub id: u64,
    pub key: TimeModelKey,
    pub features: BuildTimeFeatures,
    pub predicted_hours: f64,
    pub actual_hours: f64,
    pub reward: f64,
    pub label: String,
    pub timestamp_utc: String,
    /// User-flagged outliers are skipped during `retrain_from_history`.
    pub excluded: bool,
}

impl Default for BuildTimeRecord {
    fn default() -> Self {
        Self {
            id: 0,
            key: TimeModelKey::new(ProcessStudio::Sls, "*", "*"),
            features: BuildTimeFeatures::default(),
            predicted_hours: 0.0,
            actual_hours: 0.0,
            reward: 0.0,
            label: String::new(),
            timestamp_utc: String::new(),
            excluded: false,
        }
    }
}

/// Single adaptive linear policy updated via clipped online RL gradient steps with L2 prior pull.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct AdaptiveTimeModel {
    pub key: TimeModelKey,
    pub priors: LaserTimePriors,
    pub prior_weights: [f64; TIME_FEATURE_COUNT],
    pub weights: [f64; TIME_FEATURE_COUNT],
    pub use_learned_weights: bool,
    pub sample_count: u64,
    pub learning_rate_base: f64,
    pub l2_prior_reg: f64,
    pub mae_hours: f64,
    pub mape_pct: f64,
    pub ema_abs_error: f64,
    pub cumulative_reward: f64,
}

impl Default for AdaptiveTimeModel {
    fn default() -> Self {
        Self::from_priors(
            TimeModelKey::new(ProcessStudio::Sla, "*", "*"),
            LaserTimePriors::for_studio(ProcessStudio::Sla),
        )
    }
}

impl AdaptiveTimeModel {
    /// Create a fresh model initialized to `priors`.
    pub fn from_priors(key: TimeModelKey, priors: LaserTimePriors) -> Self {
        let priors = priors.sanitized();
        let prior_weights = priors.default_prior_weights();
        Self {
            key,
            priors,
            prior_weights,
            weights: prior_weights,
            use_learned_weights: true,
            sample_count: 0,
            learning_rate_base: 0.15,
            l2_prior_reg: 0.02,
            mae_hours: 0.0,
            mape_pct: 0.0,
            ema_abs_error: 0.0,
            cumulative_reward: 0.0,
        }
    }

    /// Ensure all weights and statistics are finite and non-negative.
    pub fn sanitize(&mut self) {
        self.priors = self.priors.sanitized();
        for i in 0..TIME_FEATURE_COUNT {
            self.prior_weights[i] = clean_non_neg(self.prior_weights[i], 0.0, 1000.0);
            self.weights[i] = clean_non_neg(self.weights[i], self.prior_weights[i], 1000.0);
        }
        self.learning_rate_base = clean_pos(self.learning_rate_base, 0.15, 0.005, 1.0);
        self.l2_prior_reg = clean_non_neg(self.l2_prior_reg, 0.02, 0.5);
        self.mae_hours = clean_non_neg(self.mae_hours, 0.0, 1000.0);
        self.mape_pct = clean_non_neg(self.mape_pct, 0.0, 1000.0);
        self.ema_abs_error = clean_non_neg(self.ema_abs_error, 0.0, 1000.0);
        if !self.cumulative_reward.is_finite() {
            self.cumulative_reward = 0.0;
        }
    }

    /// Update physical priors and reset `prior_weights` accordingly (preserving learned delta if desired).
    pub fn apply_priors(&mut self, priors: LaserTimePriors) {
        let old_prior = self.prior_weights;
        self.priors = priors.sanitized();
        self.prior_weights = self.priors.default_prior_weights();
        for i in 0..TIME_FEATURE_COUNT {
            let delta = self.weights[i] - old_prior[i];
            self.weights[i] = (self.prior_weights[i] + delta).max(0.0);
        }
    }

    /// Reset learned weights and error metrics back to the parametric prior.
    pub fn reset_to_prior(&mut self) {
        self.weights = self.prior_weights;
        self.sample_count = 0;
        self.mae_hours = 0.0;
        self.mape_pct = 0.0;
        self.ema_abs_error = 0.0;
        self.cumulative_reward = 0.0;
    }

    /// Predict build duration and per-feature hour contributions.
    pub fn predict(&self, features: &BuildTimeFeatures) -> TimeEstimate {
        let x = features.to_array();
        if x[0] <= 0.0 && x[1] <= 0.0 {
            return TimeEstimate {
                hours: 0.0,
                uncertainty_hours: 0.0,
                confidence: TimeConfidence::Prior,
                contributions: [0.0; TIME_FEATURE_COUNT],
                used_key: Some(self.key.clone()),
            };
        }
        let active_w = if self.use_learned_weights && self.sample_count > 0 {
            &self.weights
        } else {
            &self.prior_weights
        };
        let mut contributions = [0.0_f64; TIME_FEATURE_COUNT];
        let mut sum = 0.0_f64;
        for i in 0..TIME_FEATURE_COUNT {
            let c = clean_non_neg(active_w[i] * x[i], 0.0, 1e5);
            contributions[i] = c;
            sum += c;
        }
        let hours = clean_non_neg(sum, 0.0, 1e5);
        let confidence = if !self.use_learned_weights || self.sample_count == 0 {
            TimeConfidence::Prior
        } else if self.sample_count < 5 {
            TimeConfidence::Learning(self.sample_count)
        } else {
            TimeConfidence::Calibrated(self.sample_count)
        };
        let uncertainty_hours = if self.use_learned_weights && self.sample_count >= 2 {
            self.mae_hours.max(hours * 0.03)
        } else {
            hours * 0.15
        };
        TimeEstimate {
            hours,
            uncertainty_hours,
            confidence,
            contributions,
            used_key: Some(self.key.clone()),
        }
    }

    /// Apply one clipped online reinforcement learning update from a logged actual duration.
    ///
    /// Returns `None` if `actual_hours` is non-finite or `<= 0.0`.
    pub fn observe(&mut self, features: &BuildTimeFeatures, actual_hours: f64) -> Option<TimeUpdateSummary> {
        if !actual_hours.is_finite() || actual_hours <= 0.0 || actual_hours > 1000.0 {
            return None;
        }
        self.sanitize();
        let before = self.predict(features).hours;
        let err = actual_hours - before;
        let abs_err = err.abs();
        let reward = -abs_err / actual_hours.max(0.5);

        let x = features.to_array();
        let mut x_norm = [0.0_f64; TIME_FEATURE_COUNT];
        let mut norm_sq = 0.0_f64;
        for i in 0..TIME_FEATURE_COUNT {
            let xn = x[i] / FEATURE_SCALES[i];
            x_norm[i] = xn;
            norm_sq += xn * xn;
        }
        let denom = norm_sq.max(1.0);
        let lr = self.learning_rate_base / (1.0 + 0.08 * self.sample_count as f64);
        let max_step = (actual_hours * 0.5).max(1.0);
        let clipped_err = err.clamp(-max_step, max_step);

        for i in 0..TIME_FEATURE_COUNT {
            let grad_step = lr * clipped_err * (x_norm[i] / denom) / FEATURE_SCALES[i];
            let reg_pull = lr * self.l2_prior_reg * (self.weights[i] - self.prior_weights[i]);
            let updated = self.weights[i] + grad_step - reg_pull;
            self.weights[i] = clean_non_neg(updated, self.prior_weights[i], 1000.0);
        }

        let n_prev = self.sample_count as f64;
        self.sample_count = self.sample_count.saturating_add(1);
        let n_new = self.sample_count as f64;
        self.mae_hours = (self.mae_hours * n_prev + abs_err) / n_new;
        let ape = (abs_err / actual_hours.max(0.1)) * 100.0;
        self.mape_pct = (self.mape_pct * n_prev + ape) / n_new;
        self.ema_abs_error = if self.sample_count == 1 {
            abs_err
        } else {
            0.7 * self.ema_abs_error + 0.3 * abs_err
        };
        self.cumulative_reward += reward;

        let after = self.predict(features).hours;
        Some(TimeUpdateSummary {
            predicted_before_hr: before,
            predicted_after_hr: after,
            actual_hr: actual_hours,
            error_before_hr: err,
            error_after_hr: actual_hours - after,
            reward,
            sample_count: self.sample_count,
        })
    }
}

/// Persistent collection of adaptive build-time models (`time_models.json`) and
/// experience-replay print logs (`time_history.json`).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TimeModelStore {
    pub models: BTreeMap<String, AdaptiveTimeModel>,
    pub history: Vec<BuildTimeRecord>,
    pub next_record_id: u64,
}

impl TimeModelStore {
    /// Sanitize all loaded models and history records.
    pub fn sanitize(&mut self) {
        for m in self.models.values_mut() {
            m.sanitize();
        }
        self.history
            .retain(|r| r.actual_hours.is_finite() && r.actual_hours > 0.0 && r.actual_hours <= 1000.0);
        if self.history.len() > MAX_TIME_HISTORY_RECORDS {
            let excess = self.history.len() - MAX_TIME_HISTORY_RECORDS;
            self.history.drain(0..excess);
        }
        let max_id = self.history.iter().map(|r| r.id).max().unwrap_or(0);
        if self.next_record_id <= max_id {
            self.next_record_id = max_id.saturating_add(1);
        }
    }

    /// Look up the effective laser/layer priors for `key` (or studio defaults).
    pub fn priors_for(&self, key: &TimeModelKey) -> LaserTimePriors {
        if let Some(m) = self.models.get(&key.storage_id()) {
            return m.priors.sanitized();
        }
        if let Some(m) = self.models.get(&key.machine_fallback().storage_id()) {
            return m.priors.sanitized();
        }
        if let Some(m) = self.models.get(&key.studio_fallback().storage_id()) {
            return m.priors.sanitized();
        }
        LaserTimePriors::for_studio(key.studio)
    }

    /// Ensure an [`AdaptiveTimeModel`] exists for `key` and return a mutable reference to it.
    pub fn model_mut(&mut self, key: &TimeModelKey) -> &mut AdaptiveTimeModel {
        let id = key.storage_id();
        if !self.models.contains_key(&id) {
            let priors = self.priors_for(key);
            self.models
                .insert(id.clone(), AdaptiveTimeModel::from_priors(key.clone(), priors));
        }
        // Key was just verified/inserted above; unreachable branch guarded safely.
        self.models
            .entry(id)
            .or_insert_with(|| AdaptiveTimeModel::from_priors(key.clone(), LaserTimePriors::for_studio(key.studio)))
    }

    /// Predict build duration using hierarchical fallback:
    /// 1. Exact `(studio, machine, material)` (if `sample_count >= 1`)
    /// 2. `(studio, machine, "*")`
    /// 3. `(studio, "*", "*")`
    /// 4. Physical parametric prior for `key`.
    pub fn predict(&self, key: &TimeModelKey, features: &BuildTimeFeatures) -> TimeEstimate {
        let candidates = [
            key.storage_id(),
            key.machine_fallback().storage_id(),
            key.studio_fallback().storage_id(),
        ];
        for id in &candidates {
            if let Some(model) = self.models.get(id)
                && model.use_learned_weights
                && model.sample_count > 0
            {
                return model.predict(features);
            }
        }
        // Fall back to exact model's prior (if configured) or studio default prior.
        if let Some(model) = self.models.get(&key.storage_id()) {
            return model.predict(features);
        }
        let priors = self.priors_for(key);
        let fallback = AdaptiveTimeModel::from_priors(key.clone(), priors);
        fallback.predict(features)
    }

    /// Record an actual completed print duration, updating the exact model plus machine/studio fallbacks.
    pub fn record_actual(
        &mut self,
        key: &TimeModelKey,
        features: BuildTimeFeatures,
        actual_hours: f64,
        label: String,
        timestamp_utc: String,
    ) -> Option<TimeUpdateSummary> {
        if !actual_hours.is_finite() || actual_hours <= 0.0 || actual_hours > 1000.0 {
            return None;
        }
        let summary = self.model_mut(key).observe(&features, actual_hours)?;
        // Also update machine-wide and studio-wide fallbacks so new resins/machines benefit.
        let mach_key = key.machine_fallback();
        let _ = self.model_mut(&mach_key).observe(&features, actual_hours);
        let studio_key = key.studio_fallback();
        let _ = self.model_mut(&studio_key).observe(&features, actual_hours);

        let id = self.next_record_id.max(1);
        self.next_record_id = id.saturating_add(1);
        self.history.push(BuildTimeRecord {
            id,
            key: key.clone(),
            features,
            predicted_hours: summary.predicted_before_hr,
            actual_hours,
            reward: summary.reward,
            label: label.trim().to_owned(),
            timestamp_utc,
            excluded: false,
        });
        if self.history.len() > MAX_TIME_HISTORY_RECORDS {
            let excess = self.history.len() - MAX_TIME_HISTORY_RECORDS;
            self.history.drain(0..excess);
        }
        Some(summary)
    }

    /// Replay all non-excluded history records matching `key` from a fresh prior.
    pub fn retrain_from_history(&mut self, key: &TimeModelKey) {
        let matching: Vec<(BuildTimeFeatures, f64)> = self
            .history
            .iter()
            .filter(|r| !r.excluded && r.key == *key)
            .map(|r| (r.features, r.actual_hours))
            .collect();
        let model = self.model_mut(key);
        model.reset_to_prior();
        for (feats, actual) in matching {
            let _ = model.observe(&feats, actual);
        }
    }

    /// Reset `key`'s learned weights back to its parametric prior (keeping history intact).
    pub fn reset_model(&mut self, key: &TimeModelKey) {
        self.model_mut(key).reset_to_prior();
    }

    /// Toggle whether a history record is excluded as an outlier and retrain its model.
    pub fn set_record_excluded(&mut self, record_id: u64, excluded: bool) -> bool {
        let Some(rec) = self.history.iter_mut().find(|r| r.id == record_id) else {
            return false;
        };
        rec.excluded = excluded;
        let key = rec.key.clone();
        self.retrain_from_history(&key);
        true
    }

    /// Permanently delete a history record and retrain its model.
    pub fn delete_record(&mut self, record_id: u64) -> bool {
        let Some(pos) = self.history.iter().position(|r| r.id == record_id) else {
            return false;
        };
        let key = self.history.remove(pos).key;
        self.retrain_from_history(&key);
        true
    }
}
