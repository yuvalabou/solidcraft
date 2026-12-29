# Implementation Plan: Multi-Studio Support (SLS Studio & SLA Studio)

## Goal Description

NestCraft currently assumes a single powder-bed **SLS** workflow everywhere: machine presets, powder materials, quoting formulas, Edit/Nest/Analyze toolbars, post-processing fields, time estimation, and background checks.

This plan introduces top-level **Process Studios** (`ProcessStudio::Sls` and `ProcessStudio::Sla`) switchable from the **upper-right** of the top bar:

1. Move all existing SLS functionality cleanly into **SLS Studio** with zero regression.
2. Add **SLA Studio** for resin stereolithography build preparation.
3. Give each studio its own **machines** (`machines_sls.json` / `machines_sla.json`), **materials**, **chamber defaults**, and **optional No-Build Zone** configuration.
4. Keep **separate in-memory workspace sessions per studio** so switching `SLS ↔ SLA` never disturbs either bed.
5. Gate **Edit**, **Nest / Prepare**, **Analyze**, **Inspector finishing**, **Context menus**, and **keyboard shortcuts** through a single declarative `StudioCapabilities` matrix — unavailable tools are **hidden**.
6. Keep **Cleaning Sheet**, **Z-Comp**, and **Laser Marking** available in **both** SLS and SLA studios (**Dye Dipping** and **AMT BLAST** remain SLS-only), and add SLA Cleaning Sheet warning pills (**Delicate**, **Drain Holes**, **Internal Supports**, **Hollow Part**).
7. Extend the **Quoting DB** using **editable placeholder catalogs and `FormulaTemplate`-based SLA templates** inside `quoting.json` (exact SLA pricing/formulas remain TBD; hollowed parts incur **no extra quoting fee**, only an optional `"Hollow Part"` warning pill).
8. Add **SLA printability analyses** that are **raised by default** on import and when part orientation changes — starting with **hollow/sealed cavities**, **support shadow area** (projected footprint + support volume estimate), and **overhangs / inside overhangs** (`<= 60°` from horizontal) — rendered with non-blocking viewport badges, a dedicated collapsible panel, and 3D overlays.
9. Replace the fixed Z-only build-time formula with a **parameter-based build-time estimator with online reinforcement learning** (`time_model.rs`) that models **scan time, contour time, hatch time, and minimum layer time** alongside Z height, layers, slice area, volume, surface area, part count, and support shadow/volume, starting from parametric priors and continuously learning from logged actual print durations per studio/machine/material.

> [!NOTE]
> Unrelated in-progress working-tree changes currently present on `sls-dev` (e.g. `step_import.rs`, `crates/kernel-solidcore/src/xt_in/`) and `workflow.rs` (SLS-only keyword filter) will be left untouched.

---

## Decisions Confirmed

| Item | Decision |
| :--- | :--- |
| Machine preset files | **`machines_sls.json`** (SLS) and **`machines_sla.json`** (SLA), with one-time read fallback from legacy `machines.json` when `machines_sls.json` does not exist yet. |
| Studio switching state | **Separate in-memory workspace sessions per studio** (`StudioWorkspaceSnapshot`: own `BuildJob`, selection, undo/redo, camera, overlays, active machine slot, bed path). |
| SLA machines & resins | **Seeded from `SLA DEP MACHINES.xlsx`** (`VIPER 1`, `VIPER 2`, `VIPER 3`, `NEO E`, `NEO S`, `RAPLASS 700` + `Custom SLA`; resins `9120`, `18420`, `XMEN`, `TAURUS`, `EVOLVE`, `BIO CLEAR` with real dimensions, densities, supported layer heights, `0,0,0` origin, and `7 mm` part-to-part clearance). Pricing, waste factors, wall margins, and IPs remain editable placeholders in `machines_sla.json` and `quoting.json`. |
| SLA quoting engine | **Template-driven (pricing TBD)** using existing `FormulaTemplate` / `Custom(expr)` + new `FormulaContext` variables (`support_area`, `support_vol`, `shadow_area`), stored backward-compatibly inside `quoting.json` via `#[serde(default)]`. Hollowed parts do **not** add an extra quoting fee (only a `"Hollow Part"` warning pill). |
| Unavailable tools | **Hidden** (not rendered disabled) based on `StudioCapabilities`. |
| Shared shop tools | **Z-Comp**, **Cleaning Sheet**, and **Laser Marking** are present in **both** SLS and SLA studios. **Dye Dipping** and **AMT BLAST** are **SLS-only**. |
| SLA warning pills | Per-part SLA Cleaning Sheet warning pills: **`Delicate`**, **`Drain Holes`**, **`Internal Supports`**, **`Hollow Part`** (manual toggle + auto-flagged from SLA analysis where applicable). |
| Overhang threshold & follow-ups | Default SLA overhang angle is **`60°`** from horizontal (`n.z < -cos(60°)`). **No Auto-Orient** tool. |
| Build-time estimation | **Parameter-based laser-scan estimator with online reinforcement learning** — explicitly models **scan time, contour time, hatch time, and minimum layer time** (plus Z, layers, slice area, volume, surface area, part count, supports) and learns continuously from actual logged print times per `(studio, machine, material)` with zero external ML dependencies. |

---

## Design Notes

> [!IMPORTANT]
> **Naming convention:** NestCraft already uses the word "studio" internally for isolated tool sub-views (`Measure Studio`, `Compare Studio`, `Edit Mesh Studio`, `Move Face Studio` via `close_active_studio()` / `studio_hud_rect`). To avoid collisions, the top-level manufacturing framework enum is named `ProcessStudio` (`Sls`, `Sla`) in code, while the UI presents **SLS Studio** / **SLA Studio** (`SLS | SLA`).

> [!IMPORTANT]
> **Upper-right switcher placement:** In `apps/nestcraft/src/ui_bars.rs` (`draw_top_bar`), the `Check for Updates` / `Update to X` button is currently pinned to the far right edge inside `Layout::right_to_left`. The `SLS | SLA` segmented switcher will be placed immediately to its left (upper right, always visible without horizontal scrolling) so both stay pinned regardless of window width.

> [!WARNING]
> **Backward compatibility & migration:**
> - **`.nestc` v2 archives:** Add `#[serde(default)] studio: ProcessStudio` to `NestcProject`. Existing archives load as `ProcessStudio::Sls`. Opening an `.nestc` saved in SLA automatically switches to **SLA Studio**.
> - **`machines.json` → `machines_sls.json`:** `load_machine_presets_for_studio(dir, ProcessStudio::Sls)` reads `machines_sls.json` first; if missing, falls back to reading legacy `machines.json` (running `normalize_machine_presets` as before). All subsequent saves write `machines_sls.json`. Existing `app.rs` legacy migration test continues to pass.
> - **`quoting.json`:** All SLA additions use `#[serde(default)]` (`sla_materials`, `sla_machines`, `sla_post_processes`, `sla_quote_templates`) so existing `quoting.json` files load untouched and auto-populate placeholder SLA defaults.
> - **`time_models.json` & `time_history.json`:** Optional new files in `nestcraft_data_dir()`. When absent, predictions fall back cleanly to the existing parametric prior (`setup_hrs + z / build_rate_mm_per_hr`).

---

## Architecture Overview

```mermaid
flowchart TD
    TopBar["Top Bar (ui_bars.rs)<br/>Upper-Right Switcher: SLS | SLA"] --> Switch["switch_studio(target)"]
    Switch --> Active["active_studio: ProcessStudio"]
    Switch --> Inactive["inactive_studio: StudioWorkspaceSnapshot<br/>(swaps full BuildJob, selection, undo, camera, caches)"]

    Active --> Caps["StudioCapabilities<br/>(single source of truth)"]
    Active --> Presets["machines_sls.json | machines_sla.json<br/>(legacy machines.json read fallback)"]

    Caps --> EditBar["Edit Toolbar (hide disallowed)"]
    Caps --> NestBar["Nest / Prepare Toolbar (hide disallowed)"]
    Caps --> AnalyzeBar["Analyze Toolbar (hide disallowed)"]
    Caps --> Inspector["Left/Right Inspector, Cleaning Sheet & Context Menus"]
    Caps --> Quoting["Quoting DB & Formula-Template Report"]

    Active --> SlsAuto["SLS Default Checks<br/>Manifold + Thin Wall (<0.6 mm)"]
    Active --> SlaAuto["SLA Default Checks (auto-raised)<br/>Manifold + Thin Wall (<0.8 mm)<br/>+ Hollow Cavities + Overhangs / Inside Overhangs<br/>+ Support Shadow Area"]
    SlaAuto --> Badges["Viewport Alert Badges & SLA Issues Panel"]
    SlaAuto --> Overlays["3D Viewport Overlays<br/>(Cavity shells, Overhang faces, Shadow footprint)"]

    JobFeatures["BuildTimeFeatures<br/>(scan, contour, hatch, min layer time,<br/>Z, layers, slice area, vol, area, count, support)"] --> TimeModel["AdaptiveTimeModel (time_model.rs)<br/>Parametric Prior + Online RL Update"]
    ActualLog["Log Actual Print Time<br/>(time_history.json)"] --> TimeModel
    TimeModel --> BottomBar["Status Bar Est. Time (±MAE) & Report Time Cost"]
```

---

## Proposed Feature Matrix: SLS Studio vs. SLA Studio

All gating flows through `StudioCapabilities::for_studio(studio)` — no ad-hoc `if is_sla` checks scattered through widgets. Unavailable items are **hidden**.

### Edit Bar (`draw_edit_bar`)

| Feature | SLS | SLA | Rationale |
| :--- | :---: | :---: | :--- |
| Move, Scale, Duplicate, Drop Z=0, Delete, Align Face | ✅ | ✅ | Universal part placement & orientation |
| Shells to Parts, Merge Parts, Repair Mesh | ✅ | ✅ | Universal mesh preparation |
| Labels, Boolean, Edit Mesh, Move Face, Reduce, Cut / Split | ✅ | ✅ | Universal geometry prep |
| **Shell** (Hollow / TPMS / Fill Cavities) | ✅ | ✅ | Essential in SLA to hollow thick parts & fill trapped cavities |
| **Z-Comp** (bottom over-cure compensation) | ✅ | ✅ | Needed in both SLS and SLA to compensate laser bottom over-cure |
| **Firewall** (Farsoon bed-edge thermal walls) | ✅ (Farsoon) | Hidden | Farsoon SLS thermal protection only |

### Nest / Prepare Bar (`draw_nest_bar`)

| Feature | SLS | SLA | Rationale |
| :--- | :---: | :---: | :--- |
| **2D Nesting** | ✅ | ✅ | Build-plate XY placement with clearance |
| **3D Nesting** | ✅ | Hidden | SLA parts cannot float/stack in 3D powder cake |
| **Gravity Settle** | ✅ | Hidden | Not valid for plate-anchored resin builds |
| **Sinterbox** | ✅ | Hidden | SLS powder-bed cage |
| **Sprue Tree** | ✅ | Hidden | SLS small-part powder runner |
| **AMT Hanger** | ✅ | Hidden | SLS AMT vapor-blast rack |
| *(Follow-up)* **Supports / Drain Holes** *(no Auto-Orient)* | Hidden | 🔜 | Clean slot in SLA Prepare bar |

### Analyze Bar (`draw_analyze_bar`)

| Feature | SLS | SLA | Default Behavior in SLA |
| :--- | :---: | :---: | :--- |
| **Collision Check** (`Ctrl+K`) | ✅ | ✅ | On demand |
| **Measure** & **Wall Thickness** | ✅ | ✅ | On demand (thin-wall screening auto-runs: `0.6 mm` SLS, `0.8 mm` SLA) |
| **Compare** | ✅ | ✅ | On demand |
| **Stair Highlight** | ✅ | ✅ | On demand (layer presets adjusted: `0.05–0.20 mm` SLA matching machine specs vs `0.06–0.15 mm` SLS) |
| **Slice Distribution** (XY area vs Z) | ✅ | ✅ | On demand (also feeds peak/mean slice area into the RL time estimator!) |
| **Thermal Map** (20 mm powder density) | ✅ | Hidden | Powder-bed sintering heat density only |
| **Interlock Check** | ✅ | Hidden | 3D powder-cake nesting trap check |
| **Z Risk Zone** | ✅ (Farsoon) | Hidden | Farsoon tall-bed risk zone |
| **Hollow / Sealed Cavities** | Hidden | ✅ | **Raised by default** (badge + panel + translucent shell highlight) |
| **Support Shadow Area** | Hidden | ✅ | **Raised by default** (projected footprint + cm² + est. support cm³) |
| **Overhangs & Inside Overhangs** (`<= 60°`) | Hidden | ✅ | **Raised by default** (external vs self-shadowed internal overhang colors) |
| *(Follow-up)* **Suction Cups / Islands** | Hidden | 🔜 | Module structured to add cleanly in `sla_analysis.rs` |

### Inspector Finishing (`PartQuotingParams`), Top Bar & Status Bar

| Feature | SLS | SLA |
| :--- | :---: | :---: |
| **Cleaning Sheet** button | ✅ | ✅ |
| **Failed Print?** button | ✅ | ✅ |
| Finishing: **AMT Blast**, **Dye Dipping** | ✅ | Hidden |
| Finishing: **Laser Marking** | ✅ | ✅ |
| Finishing: Paint/UV Coat, Serviceability Tag, Inspections, Cut & Glued, Inserts | ✅ | ✅ |
| Finishing: **Support Removal**, **IPA Wash & UV Cure**, **Wet Sand / Polish**, **Clear Coat** | Hidden | ✅ |
| Cleaning Sheet Warning Pills: **Delicate**, **Drain Holes**, **Internal Supports**, **Hollow Part** | Hidden | ✅ |
| Bottom status bar metrics | Cake density % @ 0.10 mm + RL Est. Time (±MAE) | Plate footprint % + Est. Support cm³ @ active layer (0.05–0.20 mm, default 0.10 mm) + RL Est. Time (±MAE) |

---

## Proposed Changes

Ordered by dependency layer (`nestcraft-core` first, then `apps/nestcraft`).

### 1. Core Studio Definitions & Capabilities (`crates/nestcraft-core`)

#### [NEW] [studio.rs](../crates/nestcraft-core/src/studio.rs)
Single source of truth for studio identity, defaults, and feature gating:

```rust
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ProcessStudio {
    #[default]
    Sls,
    Sla,
}

impl ProcessStudio {
    pub const ALL: [Self; 2] = [Self::Sls, Self::Sla];

    pub const fn label(self) -> &'static str { /* "SLS" | "SLA" */ }
    pub const fn full_name(self) -> &'static str { /* "SLS Studio" | "SLA Studio" */ }
    pub const fn default_layer_mm(self) -> f32 { /* 0.10 | 0.10 (active SLA machine preset overrides via layer_height_mm) */ }
    pub const fn default_material_id(self) -> &'static str { /* "pa2200" | "sla_9120" */ }
    pub const fn thin_wall_threshold_mm(self) -> f32 { /* 0.6 | 0.8 */ }
    pub const fn capabilities(self) -> StudioCapabilities { /* ... */ }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StudioCapabilities {
    // Edit
    pub z_comp: bool,   // true for BOTH SLS & SLA
    pub firewall: bool, // true for SLS (Farsoon) only
    // Nest / Prepare
    pub nest_2d: bool,
    pub nest_3d: bool,
    pub gravity_settle: bool,
    pub sinterbox: bool,
    pub sprue_tree: bool,
    pub amt_hanger: bool,
    // Analyze
    pub thermal_map: bool,
    pub interlock_check: bool,
    pub z_risk_zone: bool,
    pub sla_cavities: bool,
    pub sla_overhangs: bool,
    pub sla_shadow_area: bool,
    // Shared / Post-process / Chamber
    pub cleaning_sheet: bool,    // true for BOTH SLS & SLA
    pub amt_blast: bool,         // true for SLS only
    pub dye_dipping: bool,       // true for SLS only
    pub laser_marking: bool,     // true for BOTH SLS & SLA
    pub sla_finishing: bool,     // true for SLA only (Support Removal, Wash & Cure, Wet Sand, Clear Coat)
    pub sla_warning_pills: bool, // true for SLA only (Delicate, Drain Holes, Internal Supports, Hollow Part)
    pub no_build_zone: bool,
}
```

#### [MODIFY] [lib.rs](../crates/nestcraft-core/src/lib.rs)
- Export `pub mod sla_analysis;`, `pub mod studio;`, and `pub mod time_model;`.

---

### 2. Core Data Model, Cleaning Sheet & `.nestc` Persistence (`crates/nestcraft-core`)

#### [MODIFY] [model.rs](../crates/nestcraft-core/src/model.rs)
- Add `pub studio: ProcessStudio` to `BuildJob` (default `ProcessStudio::Sls`).
- Add `BuildJob::new_in_studio(studio: ProcessStudio, machine: MachineProfile) -> Self` (keeping `BuildJob::new(machine)` defaulting to `Sls`).
- Extend `PartQuotingParams` with `#[serde(default)]` SLA post-processing & warning-pill flags:
  - `pub support_removal: bool`
  - `pub wash_and_cure: bool`
  - `pub wet_sand_polish: bool`
  - `pub clear_coat: bool`
  - `pub warn_delicate: bool`
  - `pub warn_drain_holes: bool`
  - `pub warn_internal_supports: bool`
  - `pub warn_hollow_part: bool`
  - (`laser_marking`, `laser_spec` are shared by both studios; `dye_dipping`, `dye_color` remain SLS-only in UI & SLA reports.)
  - Update `PartQuotingParams::is_empty()` to include the new flags.

#### [MODIFY] [cleaning_sheet.rs](../crates/nestcraft-core/src/cleaning_sheet.rs)
- Emit SLA finishing badges in `finishing_badges` when set (`"Support Removal"`, `"Wash & Cure"`, `"Wet Sand / Polish"`, `"Clear Coat"`), alongside shared badges (`"Laser: ..."`, `"Paint: ..."`, threaded inserts; suppress `"Dye: ..."` and `"AMT BLAST"` in SLA).
- Emit distinct high-visibility **SLA warning pills** (`warning_pills: Vec<String>` or styled pill badges) for `"Delicate"`, `"Drain Holes"`, `"Internal Supports"`, and `"Hollow Part"` — populated from manual per-part checkboxes and auto-flagged from `SlaAnalysisReport` when a part has sealed cavities/hollowing or inside overhangs.
- Include `studio: ProcessStudio` on `CleaningSheet` so the printed A4 header displays `"SLS Cleaning Sheet"` vs `"SLA Wash & Cleaning Sheet"` cleanly (and suppresses `inside_sinterbox` badges in SLA).

#### [MODIFY] [nestc.rs](../crates/nestcraft-core/src/io/nestc.rs)
- Add `#[serde(default)] studio: ProcessStudio` to `NestcProject`.
- Write `job.studio` on save; restore `job.studio` on load (older archives load cleanly as `ProcessStudio::Sls`).

---

### 3. Shared Cavity Helper & SLA Printability Analysis (`crates/nestcraft-core`)

#### [MODIFY] [shell.rs](../crates/nestcraft-core/src/shell.rs)
- Extract `pub(crate) fn classify_internal_cavity_shells(part: &TriMesh) -> Result<(Vec<TriMesh>, Vec<usize>, Vec<usize>)>` returning `(shells, keep_indices, cavity_indices)` so `shell::fill_cavities` and `sla_analysis` share the exact same cavity detection implementation with zero duplication.

#### [NEW] [sla_analysis.rs](../crates/nestcraft-core/src/sla_analysis.rs)
Pure-Rust, parallel (`rayon`), panic-free analysis module reusing `shell::classify_internal_cavity_shells`, `voxel::MeshBvh`, and `stair::sample_smooth_gradient`:

- **`SlaAnalysisConfig`**: `overhang_angle_deg` (`60.0`), `min_cavity_volume_mm3` (`10.0`), `shadow_grid_pitch_mm` (`1.0`, auto-coarsened on huge beds), `floor_clearance_mm` (`0.2`), `support_fill_fraction` (`0.15`).
- **`analyze_sla_job(job, cfg) -> SlaAnalysisReport`** (deduplicated per `(PartId, quantized rotation)`):
  1. **Hollow / Sealed Cavities (`CavityFinding`)**: world-space cavity AABB, trapped resin volume (`mm³`/`cm³`), and triangle list for translucent viewport highlighting.
  2. **Overhangs & Inside Overhangs (`OverhangFace`, `OverhangKind`)**: downward triangles (`n.z < -cos(overhang_angle_deg)`) above `min_z_mm + floor_clearance_mm`; `-Z` raycast against `MeshBvh` classifies:
     - `OverhangKind::External`: unobstructed path to build plate.
     - `OverhangKind::Inside`: occluded by another surface of the same part (self-shadowed / internal overhang, highlighted with higher severity color).
  3. **Support Shadow Area & Estimated Support Volume (`SupportShadowReport`)**: XY rasterization of overhang triangles tracking `z_top` and `z_base` per cell; computes `external_shadow_area_mm2`, `internal_shadow_area_mm2`, `estimated_support_volume_cm3`, and compact `ShadowQuad` list projected at `Z = min_z_mm + 0.08`.
- **`SlaIssueSummary`**: aggregate counts driving the default-raised viewport alert badges.

---

### 4. Parameter-Based Build-Time Estimation with Online Reinforcement Learning (`crates/nestcraft-core`)

#### [NEW] [time_model.rs](../crates/nestcraft-core/src/time_model.rs)
Pure-Rust, crash-safe, wasm-friendly, zero external ML dependencies. Works immediately with zero training data and continuously improves from actual logged print times.

- **Key (`TimeModelKey`)**: `{ studio: ProcessStudio, machine_name: String, material_id: String }`.
  - Hierarchical fallback chain when predicting:
    1. Exact `(studio, machine_name, material_id)` (if `sample_count >= 1`)
    2. `(studio, machine_name, "*")`
    3. `(studio, "*", "*")`
    4. Parametric prior computed from `QuotingConfig` (`setup_hrs`, `build_rate_mm_per_hr`, `default_layer_mm`)
- **Physical Laser/Layer Priors (`LaserTimePriors`, stored per machine/material with editable defaults in Quoting DB)**:
  - `contour_speed_mm_s: f64` (border/contour scan speed, mm/s)
  - `hatch_speed_mm_s: f64` (interior hatch fill scan speed, mm/s)
  - `hatch_spacing_mm: f64` (laser hatch spacing, mm)
  - `min_layer_time_s: f64` (minimum enforced duration per layer for recoat/settle/cooling, s)
  - `recoat_time_s: f64` (base recoater/dip/blade cycle per layer, s)
  - `laser_jump_overhead_s_per_island: f64` (optical jump & skywriting delay proxy)
  - `setup_hrs: f64` (fixed warm-up/leveling/drain overhead, hr)
- **Feature Vector (`BuildTimeFeatures`, `TIME_FEATURE_COUNT = 14`)**:
  - `bias` (`1.0` — fixed setup/warm-up/drain overhead, hr)
  - `max_z_mm` (vertical height, mm)
  - `layers` (`max_z_mm / layer_height_mm` — recoater/blade cycle count)
  - **`contour_time_hr`** — estimated laser contour/border scan time from total slice perimeter length ÷ `contour_speed_mm_s` (using per-layer contour lengths from `SliceDistribution` when available, or analytical `surface_area_mm2 / layer_height_mm` fallback)
  - **`hatch_time_hr`** — estimated laser interior hatch fill time from total cured cross-section area ÷ (`hatch_spacing_mm * hatch_speed_mm_s`), i.e., `part_volume_mm3 / (layer_height_mm * hatch_spacing_mm * hatch_speed_mm_s)`
  - **`scan_time_hr`** — total laser scan & jump overhead (`contour_time_hr + hatch_time_hr` plus per-part/island jump delay proxy; lets RL calibrate overall scanner duty factor separately from contour/hatch split)
  - **`min_layer_time_hr`** — cumulative wait/floor time across all layers enforcing `min_layer_time_s`: `Σ_layer max(0.0, min_layer_time_s - (layer_scan_time_s + recoat_time_s)) / 3600.0` (computed across `SliceDistribution` bins when available, or mean-layer fallback — accurately captures tall thin builds dominated by minimum layer time!)
  - `part_volume_cm3` (sintered/cured part volume)
  - `surface_area_cm2` (raw surface area / contour proxy)
  - `part_count` (on-bed instance count — per-part jump/prep/layout factor)
  - `peak_slice_area_cm2` (from `SliceDistribution`; large-area peel/recoat hotspot)
  - `mean_slice_area_cm2` (from `SliceDistribution`)
  - `support_vol_cm3` (SLA only from `SlaAnalysisReport`, `0.0` in SLS — captures support hatch/scan time)
  - `shadow_area_cm2` (SLA only from `SlaAnalysisReport`, `0.0` in SLS — captures support contact/base scan)
  - `BuildTimeFeatures::extract(job, layer_mm, priors, slice_opt, sla_opt)` extracts all 14 features deterministically; `feature_scales` normalize every term to comparable magnitudes for stable online updates.
- **Model (`AdaptiveTimeModel`)**:
  - `prior_weights: [f64; 14]` — physical/parametric baseline (editable by user; defaults map directly to `setup_hrs`, `recoat_time_s`, `contour_time_hr`, `hatch_time_hr`, `scan_time_hr`, and `min_layer_time_hr` so day-1 predictions are physically grounded!).
  - `weights: [f64; 14]` — active learned weights (initialized to `prior_weights`, clamped `>= 0.0` so adding height/scan/volume/parts never predicts *less* time).
  - `use_learned_weights: bool` (default `true`; user can toggle back to pure prior anytime).
  - `sample_count: u64`, `learning_rate_base: f64` (default `0.15`), `l2_prior_reg: f64` (default `0.02`, shrinks weights smoothly toward `prior_weights` so 1–3 samples never overfit!).
  - `mae_hours: f64`, `mape_pct: f64`, `ema_abs_error: f64`.
- **Online Reinforcement Learning Update**:
  - Recording an actual completed print duration (`actual_hours > 0.0`) produces:
    - Predicted time `y_hat = model.predict(&features).hours`
    - Signed error `err = actual_hours - y_hat`
    - **Reward signal** `reward = -err.abs() / actual_hours.max(0.5)` (stored on history entry to track RL policy improvement over time)
    - Decayed step size `lr = learning_rate_base / (1.0 + 0.08 * sample_count as f64)`
    - Clipped normalized gradient step + L2 pull toward prior:
      `w[i] = (w[i] + lr * clamp(err, -max_step, max_step) * x_norm[i] - lr * l2_prior_reg * (w[i] - prior[i])).max(0.0)`
  - Persists bounded experience replay buffer (`Vec<BuildTimeRecord>`, capped at `500` records per store) in **`time_history.json`** and learned model parameters in **`time_models.json`**.
  - Supports:
    - `record_actual(key, features, actual_hours, label, timestamp_utc) -> TimeUpdateSummary`
    - `retrain_from_history(key)` (replays non-excluded history records cleanly after deleting an outlier or editing priors)
    - `reset_model(key)` (restores `weights = prior_weights` and clears accuracy stats while optionally keeping history)
- **Prediction Output (`TimeEstimate`)**:
  - `hours: f64`
  - `uncertainty_hours: f64` (derived from `mae_hours` when `sample_count >= 2`, or heuristic `15%` prior band)
  - `confidence: TimeConfidence` (`Prior`, `Learning(n)`, `Calibrated(n)`)
  - `contributions: [f64; 14]` (per-parameter hour breakdown — including **Contour Time**, **Hatch Time**, **Scan/Jump Time**, **Min Layer Time**, **Recoat**, **Support**, **Setup** — shown in tooltips & inspector!)
  - `used_key: Option<TimeModelKey>` (shows whether exact machine+material or fallback model was used).

---

### 5. Template-Driven SLA Quoting DB & Formula Extensions (`crates/nestcraft-core`)

#### [MODIFY] [formula.rs](../crates/nestcraft-core/src/formula.rs)
Extend `FormulaContext` with three backward-compatible SLA variables (all default `0.0`):
- `support_area` (`cm²`)
- `support_vol` (`cm³`)
- `shadow_area` (`cm²`)
Update `FormulaContext::lookup` and `validate_formula` test context accordingly.

#### [MODIFY] [report.rs](../crates/nestcraft-core/src/report.rs)
Extend `QuotingConfig` with backward-compatible `#[serde(default)]` SLA template sections:

- **`SlaMaterialEntry`** (seeded from `SLA DEP MACHINES.xlsx` with real densities & layer heights; editable placeholder pricing/waste: `id`, `short_code`, `name`, `enabled`, `density_g_cm3`, `resin_price_per_unit`, `price_unit` `"L"`/`"kg"`, `waste_factor`, `layer_height_mm`):
  - `sla_9120` — `9120` (`1.13 g/cm³`, `0.10 mm`)
  - `sla_18420` — `18420` (`1.16 g/cm³`, `0.10 mm`)
  - `sla_xmen` — `XMEN` (`1.13 g/cm³`, `0.10 mm`)
  - `sla_taurus` — `TAURUS` (`1.13 g/cm³`, `0.10 mm`)
  - `sla_evolve` — `EVOLVE` (`1.12 g/cm³`, `0.10 mm`)
  - `sla_bio_clear` — `BIO CLEAR` (`1.12 g/cm³`, `0.10 mm`)
- **`SlaMachinePricingEntry`** (seeded for `VIPER 1`, `VIPER 2`, `VIPER 3`, `NEO E`, `NEO S`, `RAPLASS 700` with editable placeholder `machine_cost_per_hr`, `build_rate_mm_per_hr`, `setup_hrs`, `base_raft_z_mm`, `support_fill_fraction`, `build_margin`, `part_margin`, `part_min_price`).
- **`SlaQuoteTemplates`** (editable `FormulaTemplate` fields: `part_resin_formula`, `support_resin_formula`, `build_time_formula`, `part_price_formula`, `unit_notes`).
- **`default_sla_post_processes() -> Vec<PostProcessOptionConfig>`** *(exact pricing TBD; no extra fee for hollowed parts)*:
  - `support_removal` (`Custom("base + shadow_area * rate")`)
  - `wash_and_cure` (`VolumeBased`)
  - `wet_sand_polish` (`Standard`)
  - `clear_coat` (`Standard`)
  - **`laser_marking`** (shared formula, editable separately for SLA; **`dye_dipping`** is excluded from SLA)
  - `paint_coating`, `serviceability_tag`, `inspections`, `cut_and_glued`
- **`QuoteOptions` additions**:
  - `#[serde(skip)] pub sla_summary_by_part: HashMap<u32, SlaPartQuoteMetrics>`
  - `#[serde(skip)] pub estimated_build_hours_override: Option<f64>` (wired directly from `AdaptiveTimeModel::predict` so quotes benefit from learned print times!).
- **`BuildReport::generate_with_options`**:
  - Branches cleanly on `job.studio` (SLS math stays 100% unchanged; SLA evaluates templates).

---

### 6. Per-Studio Sessions, Presets & Storage (`apps/nestcraft`)

#### [MODIFY] [storage.rs](../apps/nestcraft/src/app/storage.rs)
- Machine preset files:
  - `MACHINE_PRESETS_SLS_FILE: &str = "machines_sls.json"`
  - `MACHINE_PRESETS_SLA_FILE: &str = "machines_sla.json"`
  - `LEGACY_MACHINE_PRESETS_FILE: &str = "machines.json"` (read fallback only for SLS when `machines_sls.json` does not exist yet).
  - `load_machine_presets_for_studio(dir, studio)` & `save_machine_presets_for_studio(dir, studio, presets)`.
- Time model persistence:
  - `TIME_MODELS_FILE: &str = "time_models.json"`
  - `TIME_HISTORY_FILE: &str = "time_history.json"`
  - `load_time_store_from_dir(dir)` & `save_time_store_to_dir(dir, store)`.
- Dynamic studio preset list (`Vec<MachinePresetConfig>` instead of fixed `[MachinePresetConfig; 6]`, with `custom_slot_index = presets.len() - 1`):
  - SLS keeps its 6 slots (5 machines + `Custom SLS`).
  - SLA ships with **7 slots** (6 real shop machines from `SLA DEP MACHINES.xlsx` + `Custom SLA`).
- Backward-compatible `#[serde(default)]` layer-height fields on `MachinePresetConfig`:
  - `pub(crate) layer_height_mm: Option<f32>` — active/default layer height (`0.10 mm` across all 6 SLA printers; overrides `ProcessStudio::default_layer_mm()`).
  - `pub(crate) supported_layer_heights_mm: Vec<f32>` — selectable layer heights per machine (`[0.10]` on VIPERs; `[0.05, 0.10, 0.15]` on NEO E; `[0.05, 0.10, 0.15, 0.20]` on NEO S & RAPLASS 700).
- `default_sla_machine_presets()` seeded from `SLA DEP MACHINES.xlsx` (all `7.0 mm` part-to-part clearance, `0,0,0` origin → `BedOrigin::FrontLeft`, editable `5.0 mm` default wall margin until confirmed):

| Slot | Machine | Build Volume (`X × Y × Z mm`) | Default Layer (Supported mm) | Default Vat Resin (`material_id`) | Origin | Clearance |
| :---: | :--- | :---: | :---: | :--- | :---: | :---: |
| 0 | `VIPER 1` | `250 × 250 × 130` | `0.10` (`0.10`) | `9120` (`sla_9120`, `1.13 g/cm³`) | `0,0,0` (`FrontLeft`) | `7.0 mm` |
| 1 | `VIPER 2` | `250 × 250 × 60` | `0.10` (`0.10`) | `18420` (`sla_18420`, `1.16 g/cm³`) | `0,0,0` (`FrontLeft`) | `7.0 mm` |
| 2 | `VIPER 3` | `250 × 250 × 290` | `0.10` (`0.10`) | `XMEN` (`sla_xmen`, `1.13 g/cm³`) | `0,0,0` (`FrontLeft`) | `7.0 mm` |
| 3 | `NEO E` | `450 × 450 × 410` | `0.10` (`0.05, 0.10, 0.15`) | `TAURUS` (`sla_taurus`, `1.13 g/cm³`) | `0,0,0` (`FrontLeft`) | `7.0 mm` |
| 4 | `NEO S` | `450 × 450 × 210` | `0.10` (`0.05, 0.10, 0.15, 0.20`) | `EVOLVE` (`sla_evolve`, `1.12 g/cm³`) | `0,0,0` (`FrontLeft`) | `7.0 mm` |
| 5 | `RAPLASS 700` | `700 × 700 × 410` | `0.10` (`0.05, 0.10, 0.15, 0.20`) | `BIO CLEAR` (`sla_bio_clear`, `1.12 g/cm³`) | `0,0,0` (`FrontLeft`) | `7.0 mm` |
| 6 | `Custom SLA` | `250 × 250 × 250` *(editable)* | `0.10` (`0.05–0.20`) | `9120` *(selectable)* | `0,0,0` *(editable)* | `7.0 mm` |

- `no_build_zone_dir_for_studio_slot(studio, slot)`: preserves `no_build_zone/{p110,ht403p,ss403p,custom}` for SLS; uses `no_build_zone_sla/{viper_1,viper_2,viper_3,neo_e,neo_s,raplass_700,custom}` for SLA.
- `slot_fixed_material_id_for_studio` & `slot_supports_no_build_zone_for_studio`: maps each of the 6 SLA machine slots to its vat resin (`sla_9120`, `sla_18420`, `sla_xmen`, `sla_taurus`, `sla_evolve`, `sla_bio_clear`; hard-locked vs default-only configurable once SLA lead confirms).

#### [NEW] [studio_session.rs](../apps/nestcraft/src/app/studio_session.rs)
- `StudioWorkspaceSnapshot`: holds all per-studio bed/UI state (`job`, `selected*`, `camera`, `orthographic_view`, `undo_stack`, `redo_stack`, `current_bed_path`, `last_saved_config`, `active_machine_slot`, `machine_presets`, `manifold_cache`, thumbs, analysis states incl. `sla_analysis`, `report_preview`, `report_quote_options`, `status`).
- `NestCraftApp::switch_studio(&mut self, target: ProcessStudio)`: guards running tasks, closes isolated tool sub-views, swaps live state with `inactive_studio`, updates quoting defaults, resets GPU scene caches, and triggers default SLA analysis when switching into SLA with unanalyzed parts.

#### [MODIFY] [state.rs](../apps/nestcraft/src/app/state.rs) & [mod.rs](../apps/nestcraft/src/app/mod.rs)
- Add `active_studio`, `inactive_studio`, `sla_analysis: SlaAnalysisPanelState`, `time_store: TimeModelStore`, and `log_time_dlg: LogActualTimeDialogState` to `NestCraftApp`.
- Add `caps(&self) -> StudioCapabilities` and `estimate_current_build_time(&self) -> TimeEstimate` helpers.
- In `apply_loaded_bed`: auto-switch studio if loaded `.nestc` has `job.studio != self.active_studio`.

---

### 7. Upper-Right Switcher & Hidden Capability Gating (`apps/nestcraft`)

#### [MODIFY] [ui_bars.rs](../apps/nestcraft/src/ui_bars.rs)
- Add `draw_studio_switcher` inside the **upper-right pinned `right_to_left` layout** of `draw_top_bar`, immediately to the left of `Check for Updates` / `Update to X`.
- Update `draw_machine_selector` to derive short labels from the active studio's `machine_presets`.
- **Hide** unavailable buttons via `let caps = self.caps();`:
  - `draw_top_bar`: **`Cleaning Sheet`** stays visible in **both** SLS & SLA (tooltip adapts: `"cleaning sheet"` vs `"wash & cleaning sheet"`).
  - `draw_edit_bar`: keep `Z-Comp` visible in both SLS & SLA (`caps.z_comp`); hide `Firewall` (`!caps.firewall || !is_farsoon`).
  - `draw_nest_bar`: hide `3D Nesting`, `Gravity Settle`, `Sinterbox`, `Sprue Tree`, `AMT Hanger` when disallowed; hide empty `Prepare` section header.
  - `draw_analyze_bar`:
    - SLS: `Thermal Map`, `Interlock Check`, `Z Risk Zone`.
    - SLA: `SLA Analysis` (with live issue count) + quick toggles `Cavities`, `Overhangs`, `Shadow Area`.
  - `draw_bottom_bar`:
    - Uses `estimate_current_build_time()` to show `Est. Time: ~6h 25m (±18m) [Calibrated]` (clickable to open **Log Actual Time** dialog; hover tooltip shows top parameter hour contributions + reward/MAE stats!).
    - Shows cake density % @ 0.10 mm (SLS) vs footprint % & est. support cm³ @ active machine layer height (`0.05–0.20 mm`, default `0.10 mm`) (SLA).

---

### 8. Default-Raised SLA Analyses, Background Tasks & Viewport Overlays (`apps/nestcraft`)

#### [MODIFY] [tasks.rs](../apps/nestcraft/src/app/tasks.rs)
- Add `CalcOutcome::SlaAnalysis(SlaAnalysisReport)` and `start_sla_analysis(&mut self, show_progress: bool)`.
- Hook `mark_sla_dirty()` on geometry/transform/orientation/scale/shell/delete changes in SLA.
- Auto-run on import completion, drag/rotation release, align-face, drop-to-floor, boolean/shell/split, and studio switch into SLA.
- Thin-wall import check uses `self.active_studio.thin_wall_threshold_mm()` (`0.6 mm` SLS, `0.8 mm` SLA).

#### [MODIFY] [viewport.rs](../apps/nestcraft/src/viewport.rs) & [ui_viewport.rs](../apps/nestcraft/src/ui_viewport.rs)
- Extend `rebuild_analysis_overlay` to render SLA overlays: translucent cyan/blue cavity shells, amber→orange external overhangs, crimson/magenta inside overhangs, and semi-transparent support shadow footprint quads at `Z = min_z_mm + 0.08`.
- **Default-raised viewport alert badges** (stacked with `repair_badge_rect` in bottom-right corner, never overlapping `view_bar_rect` or `studio_hud_rect`):
  - `N sealed cavity(ies) (X.X cm³)`
  - `N inside overhang(s)`
  - `Shadow: XX.X cm² (~Y.Y cm³)`
  - Clicking selects affected parts & opens `SLA Analysis` panel; `×` dismisses until next geometry/orientation change.

#### [MODIFY] [ui_build_panel.rs](../apps/nestcraft/src/ui_build_panel.rs)
- Studio-aware `draw_inspector` Build Summary & Build Chamber (SLA resins vs SLS powders, per-machine **Layer Height** selector showing the active printer's `supported_layer_heights_mm` — fixed `0.10 mm` on VIPER 1–3, selectable `0.05 / 0.10 / 0.15 / 0.20 mm` on NEO E, NEO S, RAPLASS 700 — NBZ check, **Est. Build Time** row with confidence badge & `"Log Actual..."` button).
- New `draw_sla_analysis_panel` (angle slider, min cavity volume, shadow grid pitch, overlay toggles, clickable per-part issue list).

---

### 9. Time Learning Dialog, Quoting DB, Parts Panel & Context Menus (`apps/nestcraft`)

#### [NEW] [time_learning.rs](../apps/nestcraft/src/ui_modals/time_learning.rs)
Compact modal opened from the bottom-bar `Est. Time` readout, `Build Summary`, or `Quoting DB`:
- Shows current bed's extracted `BuildTimeFeatures`, predicted hours, `±MAE` confidence band, and **per-parameter hour contribution breakdown**.
- **Log Actual Print Time** form: actual duration (hours/minutes), optional job label/notes → updates RL model immediately, displays delta (`"Error dropped from +42m to +14m"`), saves `time_models.json` & `time_history.json`.
- History table of recent logged prints (predicted vs actual vs error vs reward), with outlier toggle/delete, **Retrain from History**, and **Reset to Prior**.

#### [MODIFY] [quoting_db.rs](../apps/nestcraft/src/ui_modals/quoting_db.rs)
- Add studio scope toggle (`SLS | SLA`) defaulting to `self.active_studio`:
  - **Materials tab**: SLS powders or SLA resins (`9120`, `18420`, `XMEN`, `TAURUS`, `EVOLVE`, `BIO CLEAR` with seeded densities and editable prices/waste).
  - **Machines tab**: SLS machines or SLA machines (base raft Z, support fill fraction).
  - **Post-Processing tab**: SLS or SLA options (both include **Laser Marking**; only SLS includes **AMT BLAST** and **Dye Dipping**; hollowed parts have no extra quoting fee).
  - **Qty Decay & Formulas tab**: in SLA scope, adds editable **SLA Quoting Formula Templates** (`part_resin_formula`, `support_resin_formula`, `build_time_formula`, `part_price_formula`) with live `validate_formula` feedback and documentation of `support_area`, `support_vol`, `shadow_area` *(pricing formulas remain TBD / editable)*.
  - **New "Time Model (RL)" tab** (or sub-section under General/Machines): edit laser/layer parametric priors (`contour_speed_mm_s`, `hatch_speed_mm_s`, `hatch_spacing_mm`, `min_layer_time_s`, `recoat_time_s`, `setup_hrs`), toggle `"Use Learned Weights"`, inspect MAE/MAPE/sample count & actual-vs-predicted error plot, link to `Log Actual Time` / `Reset` / `Retrain`.

#### [MODIFY] [inspector.rs](../apps/nestcraft/src/ui_parts_panel/inspector.rs) & [tree.rs](../apps/nestcraft/src/ui_parts_panel/tree.rs)
- Finishing controls gated via `caps`:
  - `AMT BLAST` → `caps.amt_blast` (SLS only)
  - `Dye Dipping` → `caps.dye_dipping` (SLS only)
  - `Laser Marking` → `caps.laser_marking` (both SLS & SLA)
  - `Support Removal`, `IPA Wash & UV Cure`, `Wet Sand / Polish`, `Clear Coat` → `caps.sla_finishing` (SLA only)
  - Cleaning Sheet Warning Pills (`Delicate`, `Drain Holes`, `Internal Supports`, `Hollow Part`) → `caps.sla_warning_pills` (SLA only)
  - `Paint/UV Coat`, `Serviceability Tag`, `Inspections`, `Cut & Glued`, `Inserts` → shared.
- Hide `OpenSinterboxGroup` and SLS-only context menu actions when `!caps.sinterbox`.

#### [MODIFY] [overlays.rs](../apps/nestcraft/src/ui_modals/overlays.rs), [report.rs](../apps/nestcraft/src/ui_modals/report.rs) & [main.rs](../apps/nestcraft/src/main.rs)
- `draw_custom_platform_modal` saves to `machines_sls.json` or `machines_sla.json` and lists the active studio's materials.
- `draw_report_modal` reflects SLS vs SLA breakdowns (support resin, shadow area, learned build-time estimate with `"Use RL Time"` toggle).
- `main.rs` calls `draw_sla_analysis_panel`, `draw_log_time_modal`, and debounced SLA auto-analysis polling.

---

## Phased Implementation Order

1. **Phase 1 — Core Foundation (`nestcraft-core`):** `studio.rs`, `BuildJob::studio`, `.nestc` serialization, `cleaning_sheet.rs` SLA badges & warning pills (`Delicate`, `Drain Holes`, `Internal Supports`, `Hollow Part`), `shell::classify_internal_cavity_shells`, `formula.rs` SLA variables, `report.rs` SLA catalogs + TBD formula templates (`Laser Marking` in both; `Dye Dipping` SLS-only).
2. **Phase 2 — Studio Switcher, Storage & Hidden Gating (`apps/nestcraft`):** `machines_sls.json` / `machines_sla.json` (legacy `machines.json` read fallback), `studio_session.rs` separate workspace sessions, upper-right `SLS | SLA` switcher, hidden gating across Edit/Nest/Analyze/Context menus/Inspector (keeping `Z-Comp`, `Cleaning Sheet`, and `Laser Marking` in both; hiding `Dye Dipping` & `AMT BLAST` in SLA).
3. **Phase 3 — SLA Default Analyses & Overlays:** `sla_analysis.rs` (cavities, external & inside overhangs at `60°`, support shadow area + est. volume), auto-run background hooks, `viewport.rs` overlays, default-raised alert badges in `ui_viewport.rs`, and `draw_sla_analysis_panel`.
4. **Phase 4 — Parameter-Based RL Time Estimator & UI:** `time_model.rs` (14-feature extraction including `contour_time_hr`, `hatch_time_hr`, `scan_time_hr`, `min_layer_time_hr`, laser/layer parametric prior, clipped online RL update, experience replay, fallback hierarchy), `time_models.json` / `time_history.json`, bottom-bar `Est. Time (±MAE)`, `time_learning.rs` modal (`Log Actual Time`, history/retrain/reset), and Quoting DB `"Time Model (RL)"` tab.
5. **Phase 5 — Quoting DB Templates & Report Integration:** SLA scope in `quoting_db.rs`, wire `SlaAnalysisReport` + `TimeEstimate` into `QuoteOptions` / `BuildReport`, verify save/load auto-switching across studios.

---

## Verification Plan

### Automated Tests
Add targeted unit tests in existing test modules (no per-bug files, per `AGENTS.md`):
- `crates/nestcraft-core/src/tests/model.rs`: `ProcessStudio` capabilities (`z_comp`, `cleaning_sheet`, `laser_marking` true in both; `amt_blast`, `dye_dipping` SLS only; `sla_warning_pills` SLA only), `BuildJob::new_in_studio`, `PartQuotingParams::is_empty`.
- `crates/nestcraft-core/src/tests/io/nestc.rs`: `.nestc` round-trip preserves `ProcessStudio::Sla`; legacy JSON defaults to `ProcessStudio::Sls`.
- `crates/nestcraft-core/src/tests/cleaning_sheet.rs`: SLA finishing badges (`Support Removal`, `Wash & Cure`, `Laser`) and warning pills (`Delicate`, `Drain Holes`, `Internal Supports`, `Hollow Part`) render cleanly, Dye/AMT badges are suppressed in SLA, and header reflects studio.
- `crates/nestcraft-core/src/tests/report.rs`: legacy `quoting.json` deserializes with seeded SLA resins/machines + shared Laser Marking (without Dye Dipping in SLA); SLA formula templates evaluate `support_area`, `support_vol`, `shadow_area`; SLS quote output is unchanged.
- `crates/nestcraft-core/src/tests/shell.rs` + SLA analysis tests: hollow box detects 1 sealed cavity; arch/bridge classifies `Inside` vs `External` overhangs at `60°`; shadow grid matches analytical slab area and updates on rotation.
- Time model tests (`crates/nestcraft-core/src/tests/time_model.rs` or in `tests/report.rs` / `tests/lib.rs` per area convention):
  - Zero-sample prediction matches laser/layer parametric prior (`contour_time_hr`, `hatch_time_hr`, `scan_time_hr`, `min_layer_time_hr`, setup/recoat).
  - Tall thin part activates `min_layer_time_hr` wait floor whereas wide bulky part is dominated by `hatch_time_hr` / `contour_time_hr`.
  - Logging repeated biased actual durations monotonically reduces MAE and converges weights safely.
  - Hostile inputs (`NaN`, negative hours, huge values) never panic or produce negative weights.
  - Fallback hierarchy resolves `(studio, machine, material)` → `(studio, machine, "*")` → `(studio, "*", "*")` → prior.
  - Deleting an outlier + `retrain_from_history` matches training without that record.
- `apps/nestcraft/src/tests/app.rs`:
  - Legacy `machines.json` read fallback populates SLS presets and saves to `machines_sls.json`.
  - Switching `SLS ↔ SLA` keeps separate beds, selections, undo stacks, and machine slots intact.
  - Opening an SLA `.nestc` while in SLS auto-switches studio without losing the SLS bed.

Run per `AGENTS.md`:
```powershell
cargo test -p nestcraft-core -p nestcraft
cargo build -p nestcraft
```

### Manual Verification
1. Launch NestCraft in **SLS Studio**; verify existing EOS/Farsoon machines (read from `machines.json` if present, saved to `machines_sls.json`), materials, and toolbars work unchanged.
2. Click **SLA** in the upper-right switcher (next to `Check for Updates`):
   - Confirm the 6 shop SLA machines (`VIPER 1`, `VIPER 2`, `VIPER 3`, `NEO E`, `NEO S`, `RAPLASS 700` + `Custom SLA` in `machines_sla.json`), their supported layer heights (`0.10 mm` on VIPERs; `0.05–0.20 mm` on NEOs/RAPLASS 700), `7 mm` part-to-part clearance, and resins (`9120`, `18420`, `XMEN`, `TAURUS`, `EVOLVE`, `BIO CLEAR`) appear.
   - Confirm SLS-only buttons (`Firewall`, `3D Nesting`, `Gravity Settle`, `Sinterbox`, `Sprue Tree`, `AMT Hanger`, `Thermal Map`, `Interlock Check`, `Z Risk Zone`, `AMT BLAST`, `Dye Dipping`) are **hidden**.
   - Confirm **Z-Comp**, **Cleaning Sheet** (with **Delicate**, **Drain Holes**, **Internal Supports**, **Hollow Part** warning pills), and **Laser Marking** remain visible and work in SLA.
3. Import a hollow box and an arch/bridge STL into **SLA Studio**:
   - Confirm **hollow cavity**, **support shadow area**, and **overhang / inside-overhang (`<= 60°`)** alerts are **raised automatically** (badges + 3D overlays + `SLA Analysis` panel).
   - Rotate the part 90°/180° and verify overlays and shadow area update automatically.
4. Click the bottom-bar `Est. Time` readout to open **Log Actual Time**:
   - Inspect per-parameter hour contributions (**Scan Time**, **Contour Time**, **Hatch Time**, **Min Layer Time**, **Recoat**, **Support**, **Setup**).
   - Log 3+ actual durations slightly higher than the prior; verify `Est. Time` adapts upward, confidence moves from `Prior` → `Learning`, MAE updates, and state persists across restart (`time_models.json` / `time_history.json`).
5. Open **Quoting DB** in SLA scope: verify seeded SLA resins (`9120`..`BIO CLEAR`), machine pricing entries (`VIPER 1`..`RAPLASS 700`), Laser Marking (no Dye Dipping), SLA formula templates (TBD), and `Time Model (RL)` tab (with scan/contour/hatch/min-layer-time priors).
6. Switch back to **SLS** and verify the SLS bed, parts, selection, and overlays are completely untouched; save & reopen an SLA `.nestc` from SLS and verify auto-switch.
