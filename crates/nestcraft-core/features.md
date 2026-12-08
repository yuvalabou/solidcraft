# NestCraft Feature Backlog

Refined feature list and bug fixes for **NestCraft** (`crates/nestcraft-core` + `apps/nestcraft`).

---

## Import, Export & File Lifecycle

- **Safe export defaults (`apps/nestcraft/src/app.rs`):** Default STL and 3MF exports to **Selected** or **Nested / Inside Machine** parts only—never "All Visible", so staging-area or off-bed parts are not exported accidentally.
- **Thin-wall warning on import:** Warn on STL/3MF import when a part has walls thinner than `0.6 mm` (surfacing a non-blocking warning and linking to Wall Heatmap in Measure Studio).
- **Staging area for imported parts:** Place newly imported parts in a dedicated off-bed staging area (using `(0, 0, 0)` only when the bed is empty, or offsetting clear of existing on-bed parts so imports never land on top of already-nested parts).
- **Date-aware Save As:** Trigger **Save As** (prompting for a new dated filename) whenever the calendar date has changed since the opened `.nestc` file's date—not only when machine/material parameters changed—so resuming a job on a later day with leftover parts does not overwrite the previous day's file.
- **Two-tier import/export progress bars:** Display stacked **Global** (overall batch) and **Per-File** progress bars during multi-file STL export and parallel part import (covering both import and manifold-check phases).
- **`.STEP` / `.STP` file support:** Import STEP CAD files into `TriMesh` (leveraging SolidCraft's STEP/kernel tessellation pipeline).

---

## Viewport, Selection & Navigation

- **World-axis rotation around centerpoint:** Selected models always rotate about the **world coordinate axes** (`X/Y/Z`), never local axes—spinning in place around **their own centerpoint** (never orbiting around the world origin `(0, 0, 0)`). When multiple models are selected, they rotate together as a single rigid group around the **shared group centerpoint**.
- **Require prior selection before dragging:** Dragging in the viewport must not move an unselected part directly—parts must be selected first, after which they can be moved by dragging either the selected part(s) or their centerpoint handle. Dragging starting on an unselected part initiates marquee selection instead, avoiding conflicts when selecting shadowed parts.
- **Enclosed-only marquee selection:** Selection drag box selects only parts **fully enclosed** within the drag rectangle, making it easy to select small parts shadowed by or nested inside larger parts.
- **Non-blocking No-Build Zone:** Ensure the `NoBuildZone` mesh never blocks click or marquee selection of parts behind/near it (only pickable when explicitly editing the NBZ).
- **"Select All Instances" context menu:** Add a **Select All Instances** action (selecting all instances of the clicked `PartId`) to both the 3D viewport and project tree context menus.
- **Less reflective, higher-contrast part shading (`apps/nestcraft/src/viewport.rs`):** Reduce excessive specular reflectivity on parts and make surfaces/edges more pronounced for clearer visual inspection.
- **Smoother color grading:** Replace stepped/banded color ramps with smooth continuous gradients across all analysis overlays (stair-step highlight, wall-thickness heatmap, thermal map, etc.).

---

## Mesh Editing, Repair & Analysis

- **Improved mesh error fixing (`crates/nestcraft-core/src/manifold.rs`):** Strengthen automated repair for complex non-manifold geometry, stubborn holes, and edge cases.
- **Firewall mesh & voxel merging fixes (`crates/nestcraft-core/src/firewall.rs`):** Fix mesh generation errors in Farsoon Firewalls and merge adjacent voxel columns into clean single planar walls.
- **Z-compensation (`crates/nestcraft-core/src/compensate.rs`):** Trim bottom-layer laser over-cure growth on down-facing surfaces.
- **Move Face for insert holes:** Add a **Move Face** tool with multi-hole selection to resize bores/bosses to standard threaded-insert table diameters.
- **M1.6 threaded insert:** Add `M1.6` to `ThreadedInsertCatalogEntry` in `crates/nestcraft-core/src/model.rs`.
- **Preview windows for Shell & Library/Primitives:**
  - Add an interactive 3D preview window inside the **Shell / TPMS** modal (`apps/nestcraft/src/ui_modals/shell.rs`).
  - Add a 3D mesh preview for **Primitives** and **Parts Library** entries (`apps/nestcraft/src/ui_modals/library.rs`).

---

## Nesting, Sinterboxes & Build Prep

- **Automatic Sinterbox grouping & quantity reporting:** Automatically group a Sinterbox cage and its enclosed parts as a single unit/part, and display the enclosed part quantity (`×Qty`) in quotes/reports and cleaning sheets.
- **Build time estimator:** Add an estimated build time readout to the bottom status bar alongside build height (`max_z_mm`) and layer count (`apps/nestcraft/src/ui_bars.rs`).
- **Configurable Z-height risk zone (red hatched shadow):** Add a per-machine configurable Z-height warning threshold (e.g., `520 mm` on Farsoon); when the build bed/height extends above this threshold, render a **red hatched shadow** across the upper Z zone in the 3D viewport to visually flag the risky print region.

---

## Post-Processing, Quoting & Cleaning Sheets

- **Per-instance post-process / finishing settings:** Allow different instances of the same part in the same batch to have distinct post-processing settings (e.g., 1 Black dye, 1 White/Natural) rather than forcing one `PartQuotingParams` per `PartPrototype`.
- **RAL & plain-word color preview for Dye Dipping (`apps/nestcraft/src/ui_parts_panel/inspector.rs`):** Show an inline color swatch preview (like `@palettebro/color-picker`) when entering a RAL code or plain color name (`black`, `green`, `blue`, `red`, etc.) in Dye Dipping; show no swatch if unrecognized.
- **Drop "Scope" from Cleaning Sheets:** Remove the `Scope` selector and `Scope:` header row from `apps/nestcraft/src/ui_modals/cleaning_sheet.rs` and `crates/nestcraft-core/src/cleaning_sheet.rs`.

---

## UI / UX Polish

- **Icons & UI aeration:** Refresh/unify icons (`apps/nestcraft/src/icons.rs`) and improve spacing/padding across panels, bars, and inspectors.
- **Unified pop-up style:** Standardize all modals and floating tool windows (`apps/nestcraft/src/ui_modals/`) to a single consistent layout, header, and button-bar style.

---

## Distribution & Licensing

- **Release pipeline & update notifications:** Set up a release pipeline with in-app update notifications (matching SolidCraft's updater) for deploying across multiple shop/job computers.
- **Per-machine licensing:** Add per-machine license binding to prevent unauthorized redistribution outside authorized computers.

---

## SLA Workshop

- **SLA quoting system:** Dedicated quoting engine for SLA resin builds (resin volume, support material/removal, and post-cure/finishing pricing).
