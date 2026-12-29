# NestCraft Standalone Repo & Slim Kernel Plan

Goal: move NestCraft into its own clean repository with a slim `crates/nestcraft-kernel` crate, pulling upstream `solidcore` and SolidCraft UI/viewport crates as pinned Cargo git dependencies with **zero SolidCraft fork patches** and **no upstream repo clutter** (`attribution/pending/`, docs, tests, `apps/solidcraft/`, etc.).

---

## Target Repository Layout (`nestcraft`)

```text
nestcraft/
├── Cargo.toml                  # workspace: apps/nestcraft, crates/nestcraft-core,
│                               #            crates/nestcraft-kernel, vendor/ferroform-core
├── Cargo.lock
├── apps/nestcraft/             # desktop app + MCP host
├── crates/
│   ├── nestcraft-core/         # pure-Rust nesting, voxels, booleans, mesh ops (unchanged)
│   └── nestcraft-kernel/       # slim CAD/mesh kernel (STEP, XT, tessellation, decimation)
├── vendor/ferroform-core/
├── docs/                       # NestCraft docs only
├── packaging/
├── scripts/release.ps1
└── .github/workflows/nestcraft-release.yml
```

---

## Current Coupling Audit

- `crates/nestcraft-core`: **zero** SolidCraft dependencies.
- `apps/nestcraft` uses `solidcraft-kernel` for only three production operations:
  1. STEP import + B-rep tessellation (`apps/nestcraft/src/step_import.rs`).
  2. Parasolid XT import (`crates/kernel-solidcore/src/xt_in/`, already authored on top of `solidcore-record` and `solidcore-step`).
  3. Mesh decimation (`solidcraft_kernel::reduce_mesh_with_cleanup` in `apps/nestcraft/src/ui_modals/reduce_mesh.rs`, which wraps `solidcore_ops::reduce_mesh`).
- The only non-kernel SolidCraft patch on this branch is two re-export lines in `crates/viewport/src/lib.rs` (`pub use cad_mesh::Mesh;` and `pub use cad_values::Vec3;`).

---

## Phase 1: Remove the `crates/viewport` Patch

Do this in the current branch first so no UI/viewport crate requires a fork:

1. Add `cad-mesh = { workspace = true }` to `apps/nestcraft/Cargo.toml` (`cad-values` is already present).
2. Import `cad_mesh::Mesh as TessMesh` and `cad_values::Vec3` directly in:
   - `apps/nestcraft/src/cleaning_sheet.rs`
   - `apps/nestcraft/src/report_views.rs`
3. Revert `crates/viewport/src/lib.rs` back to upstream.
4. Verify with `cargo test -p nestcraft`.

---

## Phase 2: Create `crates/nestcraft-kernel` (in this branch first)

Replace `apps/nestcraft`'s dependency on `solidcraft-kernel` with a small workspace crate that talks directly to `solidcore` crates.

### Public API

Expose only what NestCraft uses (no `solidcraft-kernel::Body` leaking into `apps/nestcraft`):

- `import_step(bytes: &[u8], on_progress) -> Result<Vec<ImportedPart>>`
- `import_xt(bytes: &[u8], unit: XtUnit, on_progress) -> Result<Vec<ImportedPart>>`
- `reduce_mesh(positions: &[[f32; 3]], indices: &[[u32; 3]], target_tris: usize) -> Result<ReducedMesh>`
- Replace the test-only `box_solid` + `step_export_products` usage in `apps/nestcraft/src/mcp/tests.rs` with a small inline STEP fixture string (or a `#[cfg(test)]` helper).

### Implementation Steps

1. Move `crates/kernel-solidcore/src/xt_in/` into `crates/nestcraft-kernel/src/xt_in/`.
2. Add `crates/nestcraft-kernel/src/brep_import.rs`:
   - Parse STEP text with `solidcore-step` into `solidcore_record::brep::Brep` records (same target representation as `xt_in`).
   - Build and tessellate each body directly via `solidcore` + `solidcore-tess` (chord mode with shaped fallback, matching `apps/nestcraft/src/step_import.rs`).
   - Return plain `Vec<ImportedPart>` (name, positions, triangles, transform).
3. Add `crates/nestcraft-kernel/src/reduce.rs`:
   - Call `solidcore_ops::reduce_mesh(&points, triangles.as_flattened(), None, target_tris)` directly without constructing a `solidcraft_kernel::Body`.
4. Switch `apps/nestcraft`:
   - Replace `solidcraft-kernel` with `nestcraft-kernel` in `apps/nestcraft/Cargo.toml`.
   - Update `apps/nestcraft/src/step_import.rs` and `apps/nestcraft/src/ui_modals/reduce_mesh.rs`.
   - Revert all edits to `crates/kernel-solidcore/` and `crates/kernel/`.
5. Verify:
   - `cargo build -p nestcraft`
   - `cargo test -p nestcraft-core -p nestcraft-kernel -p nestcraft`
   - Confirm `git diff origin/main...HEAD` touches **zero** upstream SolidCraft source files.

---

## Phase 3: Extract into Standalone `nestcraft` Repository

1. Create a new empty git repository `nestcraft` (fresh history, or `git filter-repo` if preserving NestCraft's commit history).
2. Copy only NestCraft's files:
   - `apps/nestcraft/`
   - `crates/nestcraft-core/`
   - `crates/nestcraft-kernel/`
   - `vendor/ferroform-core/`
   - `docs/nestcraft-releasing.md`, `docs/nestcraft-standalone-plan.md`, `docs/sls-feature-matrix.md`, `docs/sls-sli-export-plan.md`
   - `packaging/windows/build-helpers.ps1`, `packaging/windows/nestcraft-package.ps1`
   - `scripts/release.ps1`
   - `.github/workflows/nestcraft-release.yml`
3. Author the new root `Cargo.toml`:
   - Workspace members: `apps/nestcraft`, `crates/nestcraft-core`, `crates/nestcraft-kernel`, `vendor/ferroform-core`.
   - Pin all upstream crates to **the same** `git = "https://github.com/tangency-labs/solidcraft.git", rev = "<sha>"`:
     - Kernel crates (for `nestcraft-kernel`): `solidcore`, `solidcore-record`, `solidcore-step`, `solidcore-ops`, `solidcore-tess`.
     - UI/viewport crates (for `apps/nestcraft`): `cad-values`, `cad-mesh`, `solidcraft-look`, `solidcraft-theme`, `solidcraft-ui-kit`, `solidcraft-viewport`, `solidcraft-viewport-egui`, `solidcraft-viewport-gpu`, `solidcraft-mcp-server`.
   - **Important:** Keep both `solidcore-*` and `solidcraft-viewport*` pinned to the same `tangency-labs/solidcraft` `rev` so Cargo resolves a single `cad-values` / `cad-mesh` crate across both (mixing `tangency-labs/solidcore` and `tangency-labs/solidcraft` as separate git sources would produce duplicate `cad-values` types).
   - Copy required third-party dependency versions (`eframe`, `egui`, `rapier3d`, `rayon`, etc.) and `[workspace.lints]` into the new root `Cargo.toml`.

---

## Phase 4: Verify CI, Releases, and Update Workflow

1. In the standalone repo, run `cargo build -p nestcraft && cargo test --workspace` and commit `Cargo.lock`.
2. Update any repo- or branch-specific assumptions in `.github/workflows/nestcraft-release.yml` and `scripts/release.ps1`.
3. Day-to-day upstream updates become:
   - Bump `rev = "<new-sha>"` in `Cargo.toml`.
   - Run `cargo test --workspace` and adapt to any API changes.
   - Commit `Cargo.toml` + `Cargo.lock` as a single clean commit.

---

## Phase 5 (Optional, Later): Drop `tangency-labs/solidcraft` Completely

Once Phases 1–4 are complete, the only remaining dependency on `tangency-labs/solidcraft` (rather than the smaller `tangency-labs/solidcore` mirror) is the UI/viewport layer (`solidcraft-viewport*`, `solidcraft-ui-kit`, `solidcraft-theme`, `solidcraft-look`, `solidcraft-mcp-server`). If upstream UI churn becomes disruptive, those crates can be vendored or replaced later and `nestcraft-kernel` can point directly at `https://github.com/tangency-labs/solidcore.git`.
