# NestCraft — Ranked Feature Matrix & Roadmap

> **Naming & Scope Note:** **NestCraft** (formerly *SolidCraft SLS*) focuses on powder-bed SLS nesting & build preparation (project file format: **`.nestc`**) in workspace crates `crates/nestcraft-core` + `apps/nestcraft`.

Reference baseline: All 12 functional areas from the additive build-preparation reference manual, ranked for **powder-bed SLS manufacturing** (EOS Formiga P110 / P110 Velocis / P100 `200 × 250 × 330 mm`, Farsoon HT403P / SS403P `400 × 400 × 450 mm`, PA12) in **NestCraft** (`crates/nestcraft-core` + `apps/nestcraft`).

Related docs: [`docs/sls-3d-nesting-plan.md`](sls-3d-nesting-plan.md) · [`docs/sls-nesting-plan.md`](sls-nesting-plan.md) · [`docs/sls-nesting-migration.md`](sls-nesting-migration.md)

---

## Ranking Rubric

|       Rank       | Tier                                  | Criteria for SLS Powder-Bed Build Preparation                                                                                                                                                                            |
| :--------------: | :------------------------------------ | :----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **`P0`** | **Critical SLS Core**           | Mandatory for daily SLS build prep: mesh ingestion, manifold validation, manual & 3D true-shape nesting, exact collision/interlock safety, chamber/metrics overview, and 3MF export.                                     |
| **`P1`** | **High-Value Production**       | Major workflow accelerators for batch SLS runs: Sinterboxes / model packages, anisotropic shrinkage scaling, Z-compensation, CSV serial labeling, automatic mesh repair gate, report sheets, and headless `--mcp` API. |
| **`P2`** | **Secondary / Quality-of-Life** | Useful engineering utilities: part hollowing with drain holes, plane/polygon cuts, boolean ops, interactive Z-slice hatching & EOS `.sli` export, and 3D measurement tools.                                            |
| **`P3`** | **Deferred / Non-SLS**          | Redundant or irrelevant to powder-bed SLS (e.g., SLA/DLP resin support structures, Kinect depth scanning, UV color/texture painting).                                                                                    |

---

## Complete Ranked Feature Matrix (§1–§12)

> **Status Legend:** `Done` = implemented on `sls-dev` · `Partial` = core present, enhancements pending · `Planned` = not yet implemented.

### §1. Mesh Validity & Diagnostics

| Ref          | NestCraft Feature                                   |       Rank       |   Status   | Implementation Target                     |
| :----------- | :-------------------------------------------------- | :--------------: | :---------: | :---------------------------------------- |
| `1.1–1.2` | Watertight / closedness check (open boundary edges, non-manifold edges, degenerate tris & isolated error inspection viewport) | **`P0`** |  `Done`   | `crates/nestcraft-core/src/manifold.rs` + `apps/nestcraft` |
| `1.3`      | Consistent triangle orientation / winding check     | **`P0`** |  `Done`   | `crates/nestcraft-core/src/manifold.rs` |
| `1.4`      | Self-intersection detection & highlighting          | **`P1`** | `Planned` | `crates/nestcraft-core/src/manifold.rs` |

### §2. Workspace, Project Tree & Build Platform

| Ref               | NestCraft Feature                                                                                             |       Rank       |   Status   | Implementation Target                                                                |
| :---------------- | :------------------------------------------------------------------------------------------------------------ | :--------------: | :---------: | :----------------------------------------------------------------------------------- |
| `2.1, 5.7`      | Compact Project Tree & Split Sidebars (left: `Build Parts Browser` with 20×20 3D thumbnails, groups, hide/show, transparency, color picker, inline `Fix` repair button, `Put Aside` & context menu + `Selected Part` config/info with per-part finishing & threaded inserts; right: `Build Summary` on-bed metrics, `Build Chamber`, `No-Build Zone`; draggable pop-up modals) | **`P0`** |  `Done`   | `apps/nestcraft` |
| `2.2, 4.1–4.3` | 3D Viewport (`MovingLayer` fast multi-part grab drag & rotation, `Z=0` floor grid, bed envelope, Front-Left Isometric default view with `+X` right / `+Y` far, Isometric/Perspective toggle, Light/Dark theme, 360° orbit, middle-pan, marquee select, face hover highlight, centerpoint drag handle, toggleable world-axis `X/Y/Z` ring rotation gizmo, bottom-right Mesh Repair Gate badge, isolated Error / Labeling / Measure Studio viewports, model context menu, 3D View Compass) | **`P0`** |  `Done`  | `apps/nestcraft/src/{viewport,ui_viewport}.rs` |
| `2.4, 5.9`      | Machine Platform presets (5 predefined: `Formiga P110`, `P110 Velocis`, `P100` `200×250×330` Front-Left with locked P110/P100 materials; `Farsoon HT403P`, `SS403P` `400×400×450` Center; plus `Custom`) with configurable size, origin, wall distance, Min Z & per-machine persistent No-Build Zone (all slots except `P100`; exact 3D mesh-to-mesh distance check) | **`P0`** |  `Done`   | `crates/nestcraft-core/src/model.rs` + `apps/nestcraft`                              |
| `2.5`           | File formats: Binary/ASCII STL (read/write, exact BVH bed collision gate on STL job export), Production 3MF (read/write) & `.nestc` v2 project archive (SHA-256 content-addressed lossless binary `.nmesh` entries, per-part finishing & threaded inserts, dedup/pruning, async save progress, filename convention & quick-save; v1 readable) | **`P0`** |  `Done`  | `crates/nestcraft-core/src/io/{stl,threemf,nestc}.rs`                              |
| `2.6`           | Keyboard shortcuts (`Ctrl+A` select all, `Ctrl+Z`/`Ctrl+Y` unlimited undo/redo, `X`/`Y`/`Z` ±45° rotate, `Ctrl+Down` Z-snap, `R` +90°, `C` center XY, `H` hide, `L` lock, `M` move, `Ctrl+D` dup, `Ctrl+S` scale, `Ctrl+Shift+S` save bed, `Ctrl+K` collision check, `Del` delete, `Arrows`/`PgUp`/`PgDn` nudge, `Space` view cycle, `1`/`3`/`7`/`0`/`F` camera views, `Esc` cancel) | **`P1`** | `Partial` | `apps/nestcraft` (select-all/undo/redo/rotate/snap/center/view/move/nudge/dup/scale/del/hide/lock/save/collision done; Auto-Nest shortcut pending) |

### §3. Project Management, Reporting & Export

| Ref              | NestCraft Feature                                                                        |       Rank       |   Status   | Implementation Target                                                                             |
| :--------------- | :--------------------------------------------------------------------------------------- | :--------------: | :---------: | :------------------------------------------------------------------------------------------------ |
| `3.1–3.2.2`   | Project lifecycle (`.nestc` save/open), parallel multi-threaded STL/3MF import, model-location import with below-`Z=0` prompt, **Failed Print Recovery** (`Failed Print?` Z-height inspection, reprint CSV & reprint job extraction) | **`P0`** |  `Done`   | `crates/nestcraft-core/src/{io/nestc,recovery}.rs` + `apps/nestcraft`                             |
| `3.2.3`        | File Preview Browser (dimensions, triangle count, thumbnail before import)               | **`P2`** | `Planned` | `apps/nestcraft`                                                                                |
| `3.2.4, 6.2.4` | Split multi-shell STLs into separate parts (`Shells to Parts` with Keep/Delete Original prompt) | **`P1`** |  `Done`   | `crates/nestcraft-core/src/manifold.rs` + `apps/nestcraft` |
| `3.2.5`        | **Build Report Sheets & SLS Quoting** (Pentaho-style SLS quoting engine with native A4 `.pdf`, `.html` & `.csv` export, 4-view platform renders, consolidated part pricing allocated by SLS cost components, per-part finishing/post-processing & threaded inserts breakdown, total inserts summary, inside-machine filter, selected machine & Build Chamber material selector) | **`P1`** |  `Done`   | `crates/nestcraft-core/src/{report,report_pdf}.rs` + `apps/nestcraft/src/{report_views,ui_modals/report}.rs` |
| `3.2.6`        | **Printable A4 HTML Cleaning Sheet** (`Cleaning Sheet` top-bar button + viewport/tree context menus; groups identical parts with `×Qty`, per-part finishing & threaded inserts metadata, renders 512×512 px pure-white 3D thumbnails in printing orientation via GPU `Capturer` with 4× MSAA, AO, silhouette outlines & crease edges + CPU fallback; switchable Table View / 2–4-col Card Grid, Portrait/Landscape A4 `@page` print CSS, Dual Front+Back view, check-off boxes) | **`P1`** |  `Done`   | `crates/nestcraft-core/src/cleaning_sheet.rs` + `apps/nestcraft/src/cleaning_sheet.rs`                       |
| `3.3`          | Export build job to 3MF & export individual/selected parts to STL (with context menu, prefix/suffix & exact BVH bed collision gate on STL job export) | **`P0`** |  `Done`   | `crates/nestcraft-core/src/io/{threemf,stl}.rs` + `apps/nestcraft`                                |
| `3.4`          | High-resolution viewport screenshot capture                                              | **`P2`** | `Planned` | `apps/nestcraft`                                                                                |

### §4. Viewing & Visualization Options

| Ref          | NestCraft Feature                                                                              |       Rank       |    Status    | Implementation Target                                                                           |
| :----------- | :--------------------------------------------------------------------------------------------- | :--------------: | :----------: | :---------------------------------------------------------------------------------------------- |
| `4.1–4.2` | Standard views (`Space` cycle), View banner (`Zoom to All Parts`, `Zoom to Selected`, `Zoom to Platform`, `Zoom to All`, `Zoom to Selection` right-drag rect) | **`P0`** | `Done` | `apps/nestcraft/src/viewport.rs` + `apps/nestcraft/src/main.rs` |
| `4.3`      | Display modes (shaded, 50% per-part transparency, per-part RGB color picker, outbox brackets, coplanar face highlight, Z-clipping plane) | **`P1`** | `Partial` | `apps/nestcraft/src/viewport.rs` (50% transparency, RGB color, outbox & face highlight done; edges/Z-clip pending) |
| `4.4`      | Mesh vertex color & UV texture viewer                                                          | **`P3`** | `Deferred` | —                                                                                              |

### §5. Part Management, Alignment, Collision & 3D Packing

| Ref              | NestCraft Feature                                                                                                                               |       Rank       |   Status   | Implementation Target                                                                                       |
| :--------------- | :---------------------------------------------------------------------------------------------------------------------------------------------- | :--------------: | :---------: | :---------------------------------------------------------------------------------------------------------- |
| `5.1–5.2`     | Add/Remove parts, Multi-select (`Ctrl+A`, `Ctrl+Click`, `Shift+Click` tree range, marquee drag, `Put Aside`) & Metric Filter Selection | **`P1`** | `Partial` | `apps/nestcraft` (add/remove, multi-select & `Put Aside` done; metric filter selection pending)          |
| `5.3`          | **Parts Library** (parametric primitive generators: `Box`, `Cylinder`, `Polygon`, `Tube`, `Sphere` + permanent user STL storage) | **`P2`** |  `Done`   | `crates/nestcraft-core/src/primitives.rs` + `apps/nestcraft/src/{library,ui_modals/library}.rs`          |
| `5.4`          | Duplicate parts (`×N` grid `Nx × Ny × Nz` with configurable X/Y/Z gap & compact distribution)                                                 | **`P0`** |  `Done`   | `crates/nestcraft-core/src/model.rs` + `Duplicate Parts` popup in `apps/nestcraft`                          |
| `5.5.1–5.5.3` | Move (`Relative`/`Absolute`, multi-part `MovingLayer` grab drag), Rotate (centroid-preserving `±45°`/`±90°`/Euler), Align (`Align Face to -Z`, `Drop Min Z` incl. group floor drop, `Center XY`) | **`P0`** | `Done` | `crates/nestcraft-core/src/model.rs` + `apps/nestcraft` |
| `5.5.4`        | **Anisotropic X/Y/Z Scaling** (`Ctrl+S` popup: Uniform/Per-Axis, Percent/Absolute/Factor, `in ↔ mm` unit scale, Keep Open & Reset) | **`P0`** | `Done` | `crates/nestcraft-core/src/model.rs` (`scale_instance`) + `apps/nestcraft` |
| `5.5.5`        | Outbox 2D/3D Arrange Parts                                                                                                                      | **`P1`** | `Planned` | `crates/nestcraft-core/src/packer.rs`                                                                     |
| `5.6`          | 2D Planar True-Shape Placement (multi-threaded Bottom-Left-Fill with OBB orientation, optional `Use Minimum X/Y Bounding Box`, `To Platform` / `In Place (Outside)`, `Accurate ↔ Fast` resolution slider & NBZ avoidance) | **`P1`** | `Done` | `crates/nestcraft-core/src/nest2d.rs` + `apps/nestcraft` |
| `5.8`          | **Platform Overview Table (`F5`)** (ID, status, L×W×H, volume, area, tris, density % + CSV export)                                    | **`P0`** | `Planned` | `apps/nestcraft`                                                                                          |
| `5.10`         | **Collision Detection (`Ctrl+K`) & Incremental Overlap Highlight** (`1.0 mm` / `2.5 mm` configurable clearance, on-bed scope, incremental `CollisionCache`, exact mesh-to-mesh clearance check, yellow 3D overlap voxel/quad/seam viewport highlight & STL job export gate) | **`P0`** | `Done` | `crates/nestcraft-core/src/collision.rs` + `apps/nestcraft`                                                |
| `5.11.1`       | **3D True-Shape Packing & Gravity Settle** (Multi-order 3D BLBF over `u64` flood-fill, sparse masks, 3D bbox prefix-sum fast-pass, pocket/cavity nesting & Felzenszwalb-Huttenlocher 3D EDT masks with early-exit BVH clearance, live viewport streaming & live 3D Nesting Profiler sidebar, `2.0–5.0 mm` voxel range, `Per-Part` / `Override All` orientation mode with `XY Rotation` & `Z Rotation` step sliders including `0° (Locked)` + conditional `PCA / OBB Pre-Alignment`, anisotropic XY/Z & adaptive part-mass clearance, Z-ceiling, `+X` overflow, `selected_only` / `keep_in_bounds_fixed`, `sysinfo` RAM & CPU guardrails, Stage 3 & standalone `Gravity Settle` via `rapier3d`/`parry3d` V-HACD, non-blocking bottom progress bar & `Stop & Apply Best`) | **`P0`** | `Done` | `crates/nestcraft-core/src/{voxel,nest3d,compact}.rs` + `apps/nestcraft/src/ui_modals/{nest3d,nest3d_profiler,gravity_settle}.rs` |
| `5.11.1`       | **Interlocking Test** (open-cavity-safe AABB pre-filter + 6/14-dir swept escape + bounded voxel BFS + sequential peeling & NBZ handling integrated into 3D nesting & Gravity Settle, plus standalone `Interlock Check` button in `Analyze` banner with 3D cluster highlights) | **`P0`** | `Done` | `crates/nestcraft-core/src/interlock.rs` + `apps/nestcraft` |
| `5.11.2`       | **Model Packages / Sinterboxes & Sprue Studio** (`Box` & `Tight Fit` stepped cages, auto window sizing from min XYZ, adaptive `0.8–1.0 mm` bars, largest-panel 3D label, auto-grouping & single-part multiply suggestion; plus **Sprue Studio** tapered breakaway branches, radial Wheel & 1/2/4-way Tree runner clusters with auto-clearance, optional 3D ID tags & automatic `PartGroup` creation) | **`P1`** |  `Done`   | `crates/nestcraft-core/src/{sinterbox,sprue}.rs` + `apps/nestcraft/src/ui_modals/{sinterbox,sprue}.rs` |
| `5.11.2`       | Headless Data-API / ERP batch automation (`--mcp` server)                                                                                     | **`P1`** | `Planned` | `apps/nestcraft` + `solidcraft-mcp-server`                                                              |

### §6. Part Analysis & Mesh Editing

| Ref              | NestCraft Feature                                                                                    |       Rank       |    Status    | Implementation Target                             |
| :--------------- | :--------------------------------------------------------------------------------------------------- | :--------------: | :----------: | :------------------------------------------------ |
| `6.1.1`        | Standard Analysis & `Analyze` banner (volume, surface area, dimensions, watertightness, shell count, bottom-right Mesh Repair Gate badge; active `Slice Distribution`, `Thermal Map`, `Collision Check`, `Interlock Check`, `Stair Highlight`, `Measure` & `Wall Thickness`; placeholders: `Up / Downskin`, `Shadow Area`) | **`P0`** | `Partial` | `crates/nestcraft-core/src/{model,manifold,slice,thermal,collision,interlock,stair,measure}.rs` + `apps/nestcraft/src/{ui_bars,ui_build_panel,ui_viewport,ui_modals/measure}.rs` |
| `6.1.4–6.1.5` | **Wall Thickness Check** & Sintered Thermal/Shadow Area Density Heatmap (1-click BVH wall-thickness probing + parallel full-part 8-band heatmap in Measure Studio & `20×20×20 mm` sliding-box 3D Thermal Map done; `Shadow Area` pending) | **`P1`** | `Partial` | `crates/nestcraft-core/src/{measure,thermal}.rs` + `apps/nestcraft` |
| `6.1.2–6.1.3` | Upskin / Downskin surface analysis & Center of Gravity                                               | **`P2`** | `Planned` | `crates/nestcraft-core/src/analysis.rs`         |
| `6.2.1–6.2.5` | Simple Editing (`Edit` banner): Invert normals, Mirror, Convert Units (`mm`↔`in`), `Shells to Parts`, `Merge Parts` (with Keep/Delete Original prompt), `Repair Mesh`, `Labels`, `Sprue Tree`, `Boolean`, `Cut / Split`, plus placeholder buttons (`Shell`, `Offset`) | **`P1`** | `Partial` | `crates/nestcraft-core/src/model.rs` + `apps/nestcraft` (`Shells to Parts`, `Merge Parts`, `Repair Mesh`, `Labels`, `Sprue Tree`, `Boolean`, `Cut / Split` & `mm↔in` unit scale done; invert/mirror & 2 Edit banner placeholders pending) |
| `6.3`          | Create Shell: **Hollow** (uniform skin) and **TPMS / Gyroid shell** (skin + lattice infill, 6 TPMS types, grading) via vendored `ferroform-core`; powder drain holes pending | **`P2`** | `Partial` | `crates/nestcraft-core/src/shell.rs` + `apps/nestcraft/src/ui_modals/shell.rs` + `vendor/ferroform-core` |
| `6.4–6.5`     | **Plane Cut / Split** (World & Part-Local `X/Y/Z` + picked `Part Plane` with normal offset, Keep Both/+/-, conformal watertight capping & cylindrical alignment pins/sockets with configurable tolerance) & Free Polygon Cut | **`P2`** | `Partial` | `crates/nestcraft-core/src/cut.rs` + `apps/nestcraft/src/ui_modals/split.rs` (Plane Cut + alignment pins done; Free Polygon Cut pending) |
| `6.6`          | **Mesh Boolean Operations** (`Union`, `Subtract A \ B`, `Intersection`, multi-part fold, BVH-accelerated coplanar-safe & local boolean engine, optional auto-repair, live viewport Target/Tool highlights, Swap A↔B & Keep Originals) | **`P2`** |  `Done`   | `crates/nestcraft-core/src/boolean.rs` + `apps/nestcraft/src/ui_modals/boolean.rs` |
| `6.7.1, 6.7.3` | **3D Text Labeling Studio & Serial Labeling** (isolated viewport, multiline text & running serial templates `{serial}`, `{serial:03}`, `{n}`, `{part}`, `{id}`, global XYZ axis snapping & interactive surface picking, batch Extrude/Subtract via local booleans; CSV BOM import pending) | **`P1`** | `Partial` | `crates/nestcraft-core/src/{label,text_mesh}.rs` + `apps/nestcraft/src/ui_modals/labels.rs` |
| `6.7.2`        | Image-to-relief labeling                                                                             | **`P3`** | `Deferred` | —                                                |
| `6.8–6.11`    | Triangle Reduction, Mesh Smoothing, Remesh, Mesh Comparison                                          | **`P2`** | `Planned` | `crates/nestcraft-core/src/mesh_ops.rs`         |
| `6.12–6.13`   | Kinect depth scan import & color/texture imposing                                                    | **`P3`** | `Deferred` | —                                                |

### §7. Part Repair & SLS Compensation

| Ref              | NestCraft Feature                                                                                                                            |       Rank       |    Status    | Implementation Target                       |
| :--------------- | :------------------------------------------------------------------------------------------------------------------------------------------- | :--------------: | :----------: | :------------------------------------------ |
| `7.1–7.6`     | **Mesh Repair Pipeline** (7-pass pure-Rust repair: boundary-safe spatial vertex welding, degenerate & duplicate/opposing triangle removal, non-manifold fin resolution, local BFS winding consistency, hole filling with pinch-vertex decomposition & non-convex ear-clipping, global outward shell orientation via signed volume, vertex compaction; `Repair Mesh`, tree `Fix` button & isolated error inspection viewport) | **`P1`** |  `Done`   | `crates/nestcraft-core/src/manifold.rs` + `apps/nestcraft` |
| `7.7.3`        | **Z-Compensation** (trim bottom-layer laser over-cure growth on down-facing surfaces)                                                  | **`P1`** | `Planned` | `crates/nestcraft-core/src/compensate.rs` |
| `7.7.6`        | Offset Hole Edges (horizontal hole shrinkage compensation)                                                                                   | **`P2`** | `Planned` | `crates/nestcraft-core/src/compensate.rs` |
| `7.7.7–7.7.8` | Surface extrusion & 3D-extrude modeling                                                                                                      | **`P3`** | `Deferred` | —                                          |

### §8. Support Structures

| Ref          | NestCraft Feature                |       Rank       |      Status      | Implementation Target                                    |
| :----------- | :------------------------------- | :--------------: | :--------------: | :------------------------------------------------------- |
| `8.1–8.4` | SLA/DLP/Metal Support Structures | **`P3`** | `Out of Scope` | Powder-bed PA12 SLS is self-supporting in unfused powder |

### §9. Measuring & Quality Assurance

| Ref     | NestCraft Feature                                                                         |       Rank       |    Status    | Implementation Target                          |
| :------ | :---------------------------------------------------------------------------------------- | :--------------: | :----------: | :--------------------------------------------- |
| `9.1` | **3D Measuring Tool & Measure Studio** (isolated viewport with sharp feature-edge/vertex/midpoint/face-center snapping, Point-to-Point `dX`/`dY`/`dZ` & `XY`, Edge-to-Edge distance & angle, 1-click & 3-point Circular/Diameter, Face-to-Face distance & dihedral angle, 1-click Wall-Thickness probe & full-part Wall-Thickness Heatmap) | **`P2`** |  `Done`   | `crates/nestcraft-core/src/measure.rs` + `apps/nestcraft/src/ui_modals/measure.rs` |
| `9.2` | Predefined QA inspection test suites                                                      | **`P3`** | `Deferred` | —                                             |

### §10. Slice Commander

| Ref            | NestCraft Feature                                                                           |       Rank       |    Status    | Implementation Target                                        |
| :------------- | :------------------------------------------------------------------------------------------ | :--------------: | :----------: | :----------------------------------------------------------- |
| `10.1–10.4` | Interactive Z-Slice Inspector (`Slice Distribution` collapsible/widenable sidebar with exact XY sintered area at `0.1–5.0 mm` step done; viewport clip plane & playback pending) | **`P1`** | `Partial` | `crates/nestcraft-core/src/slice.rs` + `apps/nestcraft/src/ui_build_panel.rs` |
| `10.5–10.7` | 2D slice boolean/offset/hatch filling & **EOS `.sli` / CLI slice export**           | **`P3`** | `Deferred` | `crates/nestcraft-core/src/slice.rs`                       |

### §11–§12. Settings & Report Templates

| Ref            | NestCraft Feature                                                                           |       Rank       |   Status   | Implementation Target     |
| :------------- | :------------------------------------------------------------------------------------------ | :--------------: | :---------: | :------------------------ |
| `11.1–11.3` | Persistent preferences (default machine, clearance, wall margin, PA12 scale factors, theme) | **`P1`** | `Partial` | `apps/nestcraft` (`machines.json` all-slot presets for size/origin/wall margin/Min Z/clearance/material & per-machine No-Build Zone persistence done; default startup slot, PA12 scale factors & theme persistence pending) |
| `12.1–12.2` | Customizable report template parameters (text/image placeholders)                           | **`P2`** | `Planned` | `crates/nestcraft-core` |

---

## Ranked Execution Plan (Stages 2–5)

```mermaid
flowchart LR
    S1["Stage 1 (Done): Mesh I/O, Option C UI, 3D Viewport & Compass"] --> S2["Stage 2 (P0, Partial): 3D EDT BLBF, Profiler, Interlock, V-HACD Settle & Collision (F5 Overview Planned)"]
    S2 --> S3["Stage 3 (P1, Partial): Repair, Sinterbox/Sprue, Labels, Thermal, Slice, Wall Thickness, Cleaning Sheet & PDF/HTML/CSV Quotes Done; Z-Comp, CSV Labels & --mcp Planned"]
    S3 --> S4["Stage 4 (P2, Partial): Measure Studio, Parts Library, Boolean & Plane Cut Done; Hollowing, Polygon Cut & Mesh Ops Planned"]
```

### Stage 2 (`P0`) — Core Build-Prep, 3D EDT Packer, Collision & Interlock Engine

> See [`docs/sls-3d-nesting-plan.md`](sls-3d-nesting-plan.md) for the detailed 3D nesting & gravity compaction architecture.

1. **Mesh Diagnostics (`crates/nestcraft-core/src/manifold.rs` — `Done`):** Watertightness, consistent winding, shell counting, degenerate triangle count, error geometry collection & isolated error inspection viewport.
2. **3D EDT Voxelizer, Packer & Gravity Compaction (`voxel.rs`, `nest3d.rs`, `compact.rs` — `Done`):**
   - `u64`-bitpacked `solid_mask`, sparse masks, 3D bbox prefix-sum fast-pass, pocket/cavity nesting & pruning, and Felzenszwalb-Huttenlocher 3D EDT `clearance_mask` (`voxel.rs` — `Done`) with early-exit BVH clearance, anisotropic XY/Z & adaptive part-mass (`r_A + r_B`) clearance, PCA/OBB pre-alignment, coarse-first symmetry pruning, and CPU/RAM guardrails.
   - Multi-order parallel 3D Bottom-Left-Back-Fill (`nest3d.rs` — `Done`, `2.0–5.0 mm` voxel range) supporting `Per-Part` / `Override All` orientation mode with `XY Rotation` (`0° (Locked)`..`30°`) and `Z Rotation` (`0° (Locked)`..`15°`) step sliders and conditional `PCA / OBB Pre-Alignment`, `max_z_limit_mm` ceiling, `selected_only` + `keep_in_bounds_fixed`, `+X` overflow placement, live viewport streaming, and live 3D Nesting Profiler sidebar (`ui_modals/nest3d_profiler.rs` — `Done`).
   - Stage 3 & standalone `Gravity Settle` continuous physics compaction (`compact.rs` via `rapier3d` + `parry3d` V-HACD — `Done`) + non-blocking bottom progress bar with `Stop & Apply Best` / `Cancel` (`Done`).
   - 2D Planar nesting mode (`§5.6`, `nest2d.rs` — `Done`) & 3D grid duplicate (`Nx × Ny × Nz` with X/Y/Z spacing — `Done`).
3. **Exact Collision & Interlocking Tests (`collision.rs`, `interlock.rs` — `Done`):**
   - Exact mesh-to-mesh clearance verification (`collision.rs` incremental `CollisionCache`, on-bed scope, `Ctrl+K` yellow 3D overlap voxel/quad/seam highlight — `Done`) + final exact clearance gate before committing 3D nest/settle results & STL job export (`Done`).
   - Open-cavity-safe topological interlocking detector (`interlock.rs` AABB + 14-dir swept escape + bounded voxel BFS + sequential peeling & NBZ handling — `Done`) + standalone `Interlock Check` button in `Analyze` banner with 3D cluster highlights (`Done`).
4. **Build-Prep Workspace Upgrades (`apps/nestcraft` — `Partial`):**
   - **Platform Overview (`F5`)** modal/table with all part stats + CSV export (`Planned`).
   - **Anisotropic X/Y/Z Scaling** (`Done`), Custom Machine Platform dialog & 5 predefined SLS machines (`Done`), and Zoom to Selected (`Done`).

### Stage 3 (`P1`) — SLS Production Automation & Compensation

1. **Sinterbox / Model Packages & Sprue Studio (`sinterbox.rs`, `sprue.rs` — `Done`):** Auto-group small parts (`< vol / min_dim`) inside parametric perforated cages for depowdering + tapered breakaway branches and Wheel/Tree runner clusters with auto-clearance and optional 3D ID tags.
2. **Automatic Mesh Repair Gate (`manifold.rs` — `Done`; `Shells to Parts` & `Merge Parts` `Done`):** 7-pass pure-Rust mesh repair pipeline (vertex welding, degenerate/duplicate removal, non-manifold fin resolution, BFS winding fix, hole filling, outward shell orientation), `Repair Mesh` & tree `Fix` button, isolated error inspection viewport, and split/merge multi-shell STLs.
3. **SLS Geometric Compensation & Labeling (`label.rs`, `text_mesh.rs` — `Partial`; `compensate.rs` — `Planned`):**
   - **3D Part Text Labeling Studio** (`Done`: isolated viewport, multiline & running serial templates, global XYZ snapping & surface picking, Extrude/Subtract via local booleans; CSV BOM import `Planned`).
   - First-layer **Z-Compensation** (`§7.7.3`), Invert/Mirror (`Planned`; `mm↔in` unit conversion `Done`).
4. **Wall Thickness, Thermal Density Heatmap & Interactive Z-Slice (`measure.rs`, `thermal.rs`, `slice.rs` — `Partial`: Wall Thickness, 3D Thermal Map & Slice Distribution sidebar `Done`; viewport clip plane & Shadow Area `Planned`):** 1-click BVH wall-thickness probing & full-part heatmap + 3D sliding-box sintered density map (`20×20×20 mm`) + real-time Z-plane cross-section viewer.
5. **Report Sheets, Cleaning Sheet & Headless `--mcp` (`report.rs`, `report_pdf.rs`, `cleaning_sheet.rs` — `Partial`: Native A4 PDF/HTML/CSV Quote Reports & A4 Cleaning Sheet `Done`; `--mcp` `Planned`):**
   - Pentaho-style SLS quoting engine (`report.rs`, `report_pdf.rs`, `report_views.rs` — `Done`): inside-machine filtering, machine & Build Chamber material profiles (`PA 2200`, `FS3300PA`, `PA2210FR`, `FS3401GB`, `PBT-01`, `PA3200GB`), 4-view platform renders, consolidated part pricing by SLS cost components, per-part finishing/post-processing & threaded inserts breakdown, total inserts summary, and native A4 `.pdf` / `.html` / `.csv` export.
   - **Printable A4 HTML Cleaning Sheet** (`cleaning_sheet.rs` — `Done`): grouped `×Qty` table/grid with finishing & inserts metadata and 512×512 px pure-white GPU thumbnails in printing orientation.
   - Headless `--mcp` JSON-RPC automation (`load_job`, `nest_job`, `split_builds`, `export_3mf` — `Planned`).

### Stage 4 (`P2`) — Mesh Editing, Measurement & Direct Slicing

1. **3D Measuring Tool & Wall Thickness (`§9.1`, `measure.rs` — `Done`):** Isolated Measure Studio viewport with sharp feature snapping, point-to-point, edge-to-edge, 1-click/3-point circular/diameter, face-to-face, point wall-thickness probe, and full-part wall-thickness heatmap.
2. **Parts Library (`§5.3`, `primitives.rs` — `Done`):** Parametric primitive shapes (`Box`, `Cylinder`, `Polygon`, `Tube`, `Sphere`) + permanent user STL storage.
3. **Plane Cut & Mesh Booleans (`cut.rs`, `boolean.rs` — `Done`; Free Polygon Cut, Decimation & Smoothing `Planned`):** World/Local `X/Y/Z` & picked `Part Plane` split with alignment pins/sockets + BVH-accelerated coplanar-safe & local boolean engine (`Union`, `Subtract`, `Intersect`).
4. **Hollowing / Create Shell (`hollow.rs` — `Planned`):** Inner wall offset and powder drain holes.
5. **2D Slice Offsets, Hatching & EOS `.sli` Export (`§10.5–10.7` — `Deferred`).**

### Stage 5 (`P3`) — Deferred / Out-of-Scope

- SLA/DLP support structures (`§8`), Kinect scan capture (`§6.12`), UV texture/image imposing (`§4.4, §6.7.2, §6.13`), and standalone 3D surface modeling (`§7.7.7–7.7.8`).
