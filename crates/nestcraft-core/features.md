# NestCraft Feature Backlog

Refined feature list and bug fixes for **NestCraft** (`crates/nestcraft-core` + `apps/nestcraft`), ranked by shop-floor impact vs. implementation effort.

---

## P0 — Do First (High Impact, Prevent Mistakes & Daily Friction)

- [x] 1. **Safe export defaults (`apps/nestcraft/src/app.rs`):** Default STL and 3MF exports to **Selected** or **Nested / Inside Machine** parts only—never "All Visible", so staging-area or off-bed parts are not exported accidentally.
- [x] 2. **Date-aware Save As:** Trigger **Save As** (prompting for a new dated filename) whenever the calendar date has changed since the opened `.nestc` file's date—not only when machine/material parameters changed—so resuming a job on a later day with leftover parts does not overwrite the previous day's file.
- [x] 3. **Require prior selection before dragging:** Dragging in the viewport must not move an unselected part directly—parts must be selected first, after which they can be moved by dragging either the selected part(s) or their centerpoint handle. Dragging starting on an unselected part initiates marquee selection instead, avoiding conflicts when selecting shadowed parts.
- [x] 4. **Non-blocking No-Build Zone:** Ensure the `NoBuildZone` mesh never blocks click or marquee selection of parts behind/near it (only pickable when explicitly editing the NBZ).
- [x] 5. **World-axis rotation around centerpoint:** Selected models always rotate about the **world coordinate axes** (`X/Y/Z`), never local axes—spinning in place around **their own centerpoint** (never orbiting around the world origin `(0, 0, 0)`). When multiple models are selected, they rotate together as a single rigid group around the **shared group centerpoint**.
- [x] 6. **Enclosed-only marquee selection:** Selection drag box selects only parts **fully enclosed** within the drag rectangle, making it easy to select small parts shadowed by or nested inside larger parts.
- [x] 7. **Staging area for imported parts:** Place newly imported parts in a dedicated off-bed staging area (using `(0, 0, 0)` only when the bed is empty, or offsetting clear of existing on-bed parts so imports never land on top of already-nested parts).
- [x] 8. **Firewall mesh & voxel merging fixes (`crates/nestcraft-core/src/firewall.rs`):** Fix mesh generation errors in Farsoon Firewalls and merge adjacent voxel columns into clean single planar walls.
- [x] 9. **Improved mesh error fixing (`crates/nestcraft-core/src/manifold.rs`):** Strengthen automated repair for complex non-manifold geometry, stubborn holes, and edge cases.

---

## P1 — High-Value Shop Workflow & Quick Wins

- [x] 10. **M1.6 threaded insert:** Add `M1.6` to `ThreadedInsertCatalogEntry` in `crates/nestcraft-core/src/model.rs`.
- [x] 11. **Drop "Scope" from Cleaning Sheets:** Remove the `Scope` selector and `Scope:` header row from `apps/nestcraft/src/ui_modals/cleaning_sheet.rs` and `crates/nestcraft-core/src/cleaning_sheet.rs`.
- [x] 12. **Thin-wall warning on import:** Warn on STL/3MF import when a part has walls thinner than `0.6 mm` (surfacing a non-blocking warning and linking to Wall Heatmap in Measure Studio).
- [x] 13. **Build time estimator:** Add an estimated build time readout to the bottom status bar alongside build height (`max_z_mm`) and layer count (`apps/nestcraft/src/ui_bars.rs`).
- [x] 14. **Configurable Z-height risk zone (red hatched shadow):** Add a per-machine configurable Z-height warning threshold (e.g., `520 mm` on Farsoon); when the build bed/height extends above this threshold, render a **red hatched shadow** across the upper Z zone in the 3D viewport to visually flag the risky print region.
- [x] 15. **Automatic Sinterbox grouping & quantity reporting:** Automatically group a Sinterbox cage and its enclosed parts as a single unit/part, and display the enclosed part quantity (`×Qty`) in quotes/reports and cleaning sheets.
- [x] 16. **Per-instance post-process / finishing settings:** Allow different instances of the same part in the same batch to have distinct post-processing settings (e.g., 1 Black dye, 1 White/Natural) rather than forcing one `PartQuotingParams` per `PartPrototype`.
- [x] 17. **Post-process checkboxes for serviceability tag & inspections:** Add checkboxes in the post-process / finishing section for **Serviceability Tag** and **Inspections**.
- [x] 18. **Cleaning sheet for successful parts on failed print report:** When loading a failed print report, add an option to export a cleaning sheet covering only the successful parts.
- [x] 19. **"Select All Instances" context menu:** Add a **Select All Instances** action (selecting all instances of the clicked `PartId`) to both the 3D viewport and project tree context menus.
- [x] 20. **Less reflective, higher-contrast part shading (`apps/nestcraft/src/viewport.rs`):** Reduce excessive specular reflectivity on parts and make surfaces/edges more pronounced for clearer visual inspection.
- [x] 21. **Integrated directory searchbox for quotes/orders:** Add an integrated searchbox to search configured directories for quote/order folders and jump directly to or open the matching quote/order.
- [x] 22. **Recent jobs quick open:** Add a quick-open list/menu of recently opened `.nestc` jobs for fast one-click reopening.
- [x] 23. **Dogbone (ISO 527) tensile specimen generator:** Add a built-in dogbone specimen generator based on `C:\Users\Degamim-I9\Desktop\SLS_wiki\raw\tools\iso527_generator`.
- [x] 24. **Focus tree on selected part(s):** Automatically scroll/expand the project tree to reveal and highlight the currently selected part(s).
- [x] 25. **Minimum bounding-box orientation in context menu:** Add an action in the part context menu to rotate the selected part(s) into their minimum-volume/height bounding-box orientation.
- [x] 26. **AMT blast hanger generator:** Add an AMT blast hanger design tool similar to the sprue and Sinterbox generators.
- [x] 27. **AMT blast pricing & volume rules:** Update AMT blast cost calculations to account for part/batch volume and a minimum order price (not only per-part minimum).
- [x] 28. **Dye dipping color-based pricing:** Differentiate dye dipping pricing between **Black** and **any other color**.
- [x] 29. **Exclude paint color from automated pricing:** List paint color as a post-process item in the quote/order breakdown, but exclude it from automated price calculations since paint pricing is subjective.

---

## P2 — Medium-Term Capabilities & Polish

20. **Z-compensation (`crates/nestcraft-core/src/compensate.rs`):** Trim bottom-layer laser over-cure growth on down-facing surfaces.
21. **`.STEP` / `.STP` file support:** Import STEP CAD files into `TriMesh` (leveraging SolidCraft's STEP/kernel tessellation pipeline).
- [x] 22. **Two-tier import/export progress bars:** Display stacked **Global** (overall batch) and **Per-File** progress bars during multi-file STL export and parallel part import (covering both import and manifold-check phases).
- [x] 23. **RAL & plain-word color preview for Dye Dipping (`apps/nestcraft/src/ui_parts_panel/inspector.rs`):** Show an inline color swatch preview (like `@palettebro/color-picker`) when entering a RAL code or plain color name (`black`, `green`, `blue`, `red`, etc.) in Dye Dipping; show no swatch if unrecognized.
- [x] 24. **Smoother color grading:** Replace stepped/banded color ramps with smooth continuous gradients across all analysis overlays (stair-step highlight, wall-thickness heatmap, thermal map, etc.).
- [x] 25. **Preview windows for Shell & Library/Primitives:**
    - Add an interactive 3D preview window inside the **Shell / TPMS** modal (`apps/nestcraft/src/ui_modals/shell.rs`).
    - Add a 3D mesh preview for **Primitives** and **Parts Library** entries (`apps/nestcraft/src/ui_modals/library.rs`).
- [x] 26. **Unified pop-up style:** Standardize all modals and floating tool windows (`apps/nestcraft/src/ui_modals/`) to a single consistent layout, header, and button-bar style.
27. **Icons & UI aeration:** Refresh/unify icons (`apps/nestcraft/src/icons.rs`) and improve spacing/padding across panels, bars, and inspectors.

---

## P3 — Large / Strategic Initiatives

28. **Move Face for insert holes:** Add a **Move Face** tool with multi-hole selection to resize bores/bosses to standard threaded-insert table diameters.
29. **Per-machine licensing:** Add per-machine license binding to prevent unauthorized redistribution outside authorized computers.
30. **SLA quoting system:** Dedicated quoting engine for SLA resin builds (resin volume, support material/removal, and post-cure/finishing pricing).




---
# raw ideas

- ui changes
- improved context menu
- 