# NestCraft Feature Backlog

Refined feature list and bug fixes for **NestCraft** (`crates/nestcraft-core` + `apps/nestcraft`), ranked by shop-floor impact vs. implementation effort.

---

## P0 — Do First (High Impact, Prevent Mistakes & Daily Friction)

- [X] 1. **Safe export defaults (`apps/nestcraft/src/app.rs`):** Default STL and 3MF exports to **Selected** or **Nested / Inside Machine** parts only—never "All Visible", so staging-area or off-bed parts are not exported accidentally.
- [X] 2. **Date-aware Save As:** Trigger **Save As** (prompting for a new dated filename) whenever the calendar date has changed since the opened `.nestc` file's date—not only when machine/material parameters changed—so resuming a job on a later day with leftover parts does not overwrite the previous day's file.
- [X] 3. **Require prior selection before dragging:** Dragging in the viewport must not move an unselected part directly—parts must be selected first, after which they can be moved by dragging either the selected part(s) or their centerpoint handle. Dragging starting on an unselected part initiates marquee selection instead, avoiding conflicts when selecting shadowed parts.
- [X] 4. **Non-blocking No-Build Zone:** Ensure the `NoBuildZone` mesh never blocks click or marquee selection of parts behind/near it (only pickable when explicitly editing the NBZ).
- [X] 5. **World-axis rotation around centerpoint:** Selected models always rotate about the **world coordinate axes** (`X/Y/Z`), never local axes—spinning in place around **their own centerpoint** (never orbiting around the world origin `(0, 0, 0)`). When multiple models are selected, they rotate together as a single rigid group around the **shared group centerpoint**.
- [X] 6. **Enclosed-only marquee selection:** Selection drag box selects only parts **fully enclosed** within the drag rectangle, making it easy to select small parts shadowed by or nested inside larger parts.
- [X] 7. **Staging area for imported parts:** Place newly imported parts in a dedicated off-bed staging area (using `(0, 0, 0)` only when the bed is empty, or offsetting clear of existing on-bed parts so imports never land on top of already-nested parts).
- [X] 8. **Firewall mesh & voxel merging fixes (`crates/nestcraft-core/src/firewall.rs`):** Fix mesh generation errors in Farsoon Firewalls and merge adjacent voxel columns into clean single planar walls.
- [X] 9. **Improved mesh error fixing (`crates/nestcraft-core/src/manifold.rs`):** Strengthen automated repair for complex non-manifold geometry, stubborn holes, and edge cases.

---

## P1 — High-Value Shop Workflow & Quick Wins

- [X] 10. **M1.6 threaded insert:** Add `M1.6` to `ThreadedInsertCatalogEntry` in `crates/nestcraft-core/src/model.rs`.
- [X] 11. **Drop "Scope" from Cleaning Sheets:** Remove the `Scope` selector and `Scope:` header row from `apps/nestcraft/src/ui_modals/cleaning_sheet.rs` and `crates/nestcraft-core/src/cleaning_sheet.rs`.
- [X] 12. **Thin-wall warning on import:** Warn on STL/3MF import when a part has walls thinner than `0.6 mm` (surfacing a non-blocking warning and linking to Wall Heatmap in Measure Studio).
- [X] 13. **Build time estimator:** Add an estimated build time readout to the bottom status bar alongside build height (`max_z_mm`) and layer count (`apps/nestcraft/src/ui_bars.rs`).
- [X] 14. **Configurable Z-height risk zone (red hatched shadow):** Add a per-machine configurable Z-height warning threshold (e.g., `520 mm` on Farsoon); when the build bed/height extends above this threshold, render a **red hatched shadow** across the upper Z zone in the 3D viewport to visually flag the risky print region.
- [X] 15. **Automatic Sinterbox grouping & quantity reporting:** Automatically group a Sinterbox cage and its enclosed parts as a single unit/part, and display the enclosed part quantity (`×Qty`) in quotes/reports and cleaning sheets.
- [X] 16. **Per-instance post-process / finishing settings:** Allow different instances of the same part in the same batch to have distinct post-processing settings (e.g., 1 Black dye, 1 White/Natural) rather than forcing one `PartQuotingParams` per `PartPrototype`.
- [X] 17. **Post-process checkboxes for serviceability tag & inspections:** Add checkboxes in the post-process / finishing section for **Serviceability Tag** and **Inspections**.
- [X] 18. **Cleaning sheet for successful parts on failed print report:** When loading a failed print report, add an option to export a cleaning sheet covering only the successful parts.
- [X] 19. **"Select All Instances" context menu:** Add a **Select All Instances** action (selecting all instances of the clicked `PartId`) to both the 3D viewport and project tree context menus.
- [X] 20. **Less reflective, higher-contrast part shading (`apps/nestcraft/src/viewport.rs`):** Reduce excessive specular reflectivity on parts and make surfaces/edges more pronounced for clearer visual inspection.
- [X] 21. **Integrated directory searchbox for quotes/orders:** Add an integrated searchbox to search configured directories for quote/order folders and jump directly to or open the matching quote/order.
- [X] 22. **Recent jobs quick open:** Add a quick-open list/menu of recently opened `.nestc` jobs for fast one-click reopening.
- [X] 23. **Dogbone (ISO 527) tensile specimen generator:** Add a built-in dogbone specimen generator based on `C:\Users\Degamim-I9\Desktop\SLS_wiki\raw\tools\iso527_generator`.
- [X] 24. **Focus tree on selected part(s):** Automatically scroll/expand the project tree to reveal and highlight the currently selected part(s).
- [X] 25. **Minimum bounding-box orientation in context menu:** Add an action in the part context menu to rotate the selected part(s) into their minimum-volume/height bounding-box orientation.
- [X] 26. **AMT blast hanger generator:** Add an AMT blast hanger design tool similar to the sprue and Sinterbox generators.
- [X] 27. **AMT blast pricing & volume rules:** Update AMT blast cost calculations to account for part/batch volume and a minimum order price (not only per-part minimum).
- [X] 28. **Dye dipping color-based pricing:** Differentiate dye dipping pricing between **Black** and **any other color**.
- [X] 29. **Exclude paint color from automated pricing:** List paint color as a post-process item in the quote/order breakdown, but exclude it from automated price calculations since paint pricing is subjective.

---

## P2 — Medium-Term Capabilities & Polish

- [X] 20. **Z-compensation (`crates/nestcraft-core/src/compensate.rs`, `apps/nestcraft/src/ui_modals/compensate.rs`):** Trim bottom-layer laser over-cure growth on down-facing surfaces with `AllDownFacing`/`BottomOnly` scope, `Smooth`/`Uniform` falloff, thin-wall/anti-inversion protection, and a floating dialog.
- [ ] 21. **`.STEP` / `.STP` file support:** Import STEP CAD files into `TriMesh` (leveraging SolidCraft's STEP/kernel tessellation pipeline).

- [X] 22. **Two-tier import/export progress bars:** Display stacked **Global** (overall batch) and **Per-File** progress bars during multi-file STL export and parallel part import (covering both import and manifold-check phases).
- [X] 23. **RAL & plain-word color preview for Dye Dipping (`apps/nestcraft/src/ui_parts_panel/inspector.rs`):** Show an inline color swatch preview (like `@palettebro/color-picker`) when entering a RAL code or plain color name (`black`, `green`, `blue`, `red`, etc.) in Dye Dipping; show no swatch if unrecognized.
- [X] 24. **Smoother color grading:** Replace stepped/banded color ramps with smooth continuous gradients across all analysis overlays (stair-step highlight, wall-thickness heatmap, thermal map, etc.).
- [X] 25. **Preview windows for Shell & Library/Primitives:**
  - Add an interactive 3D preview window inside the **Shell / TPMS** modal (`apps/nestcraft/src/ui_modals/shell.rs`).
  - Add a 3D mesh preview for **Primitives** and **Parts Library** entries (`apps/nestcraft/src/ui_modals/library.rs`).
- [X] 26. **Unified pop-up style:** Standardize all modals and floating tool windows (`apps/nestcraft/src/ui_modals/`) to a single consistent layout, header, and button-bar style.
- [X] 27a. **Rotation gimbal & Fixed-rotation enforcement:** Fix 3D rotation gimbal ring picking (`start_pos` + axis tips), enforce `RotationConstraint::Fixed` across keyboard shortcuts, min-bbox, face-align, and auto-placement, and remove redundant Quick Place / Rotation / Step +90° rows from Selected Part.
- [X] 27b. **Multi-selection inclusion bbox & rigid group transforms:** Display the combined inclusion bounding box (3D wireframe + inspector metrics) for multi-selections, and keep grouped assemblies (AMT Hanger, Sinterbox, Sprue) moving and rotating together as rigid units.

- [ ] 27. **Icons & UI aeration:** Refresh/unify icons (`apps/nestcraft/src/icons.rs`) and improve spacing/padding across panels, bars, and inspectors.

---

## P3 — Large / Strategic Initiatives

- [X] 28. **Move Face for insert holes (`crates/nestcraft-core/src/move_face.rs`, `apps/nestcraft/src/ui_modals/move_face.rs`):** Isolated Move Face studio with multi-hole selection (`Shift+Click`, `Select Same Ø`), threaded-insert pilot-hole presets (`M1.6`–`M8`, UNC/UNF), exact/radial offset, and planar face normal offset.
- [ ] 29. **Per-machine licensing:** Add per-machine license binding to prevent unauthorized redistribution outside authorized computers.
- [ ] 30. **SLA quoting system:** Dedicated quoting engine for SLA resin builds (resin volume, support material/removal, and post-cure/finishing pricing).

---

## Recently Shipped (Beyond Original Backlog)

- **Curved & projected part labels (`crates/nestcraft-core/src/label.rs`, `apps/nestcraft/src/ui_modals/labels.rs`):** Curved cylinder wrap, coradial arc, and surface projection modes for embossed/debossed part labels.
- **Machine online status (`apps/nestcraft/src/machine_status.rs`):** Ping-based online/offline status indicators for machines in the top bar.
- **Quote search caching & SO/PQ filtering (`apps/nestcraft/src/ui_modals/quote_search.rs`):** Filtered SO/PQ folder search with persistent index cache, live counts, and a Rescan button.
- **Quote & pricing refinements:** Page 2 thumbnails, finish summary, per-part notes, M2 insert backfill with insert totals, volume-only AMT BLAST pricing (`0.10 ILS/cc`), inspection dims/formula + formula reset, decay graph, and virgin-fraction label.
- **In-app updater & release pipeline (`apps/nestcraft/src/update/`):** Automated release script and Windows x64 in-app update flow.
- **3D nesting exact-BVH fallback (`crates/nestcraft-core/src/nest3d.rs`):** Coarse-resolution half-voxel exact-BVH fallback for 3D nesting.

---

# raw ideas

- ui changes
- improved context menu
