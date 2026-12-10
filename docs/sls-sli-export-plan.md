# SLS `.sli` Format & Slicing Export Plan

## 1. Goal & Scope

Add pure-Rust **EOS `.sli` (Slice Layer Interface)** reading and writing to NestCraft, enabling direct export of sliced 3D build jobs in a format compatible with EOS PSW / EOSPRINT workflows (similar to RP-Tools).

### In Scope
- Pure-Rust `.sli` binary **reader** and **writer** (ported cleanly from the `.sli` subset of [`yuvalabou/EOS-Formats`](https://github.com/yuvalabou/EOS-Formats), MIT License, Copyright (c) 2014 Thomas Zeugner).
- Verification of unknown `.sli` header/layer fields against real RP-Tools `.sli` outputs.
- 2D mesh-to-contour slicing, winding classification (external vs. internal hole), 16-bit coordinate quantization, and `.sli` export from `nestcraft-core`.
- Hostile-input safety, unit tests, round-trip tests, and RP-Tools parity checks.

### Out of Scope (For Now)
- `.job` file parsing/generation (EOS PSW hierarchical job configuration).
- `.cli` (Common Layer Interface) ASCII/binary reader (`c#-sli-library/slicefiles/clCliFileReader.cs`).
- EOS-DB (IBM DB2) querying and Windows Forms demo UI.
- Full laser parameter / exposure-profile assignment beyond what `.sli` geometry records carry.

---

## 2. Architecture & SolidCraft Compliance

### Crate & Module Placement
- **Format Codec**: `crates/nestcraft-core/src/io/sli.rs` (exposed via `crates/nestcraft-core/src/io/mod.rs`), alongside `stl.rs`, `threemf.rs`, and `nestc.rs`.
- **2D Vector Slicing**: Extend `crates/nestcraft-core/src/slice.rs` (which already performs parallel Z-plane sampling over `ActivePart` meshes in `BuildJob`) or add `crates/nestcraft-core/src/slice_contours.rs` for segment extraction, loop stitching, winding, and quantization.
- **App Integration**: Export command / UI action in `apps/nestcraft` once the core pipeline is verified.

### Hard Rules & Constraints (`AGENTS.md`)
- **Crash safety**: `nestcraft-core` enforces `#![deny(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::unimplemented, clippy::todo, clippy::unreachable)]`. Zero `unsafe` in non-test code; all parsing/slicing errors return `Result<_, NestCraftError>`.
- **Hostile-input resilience**: All binary offsets, counts (`LayerCount`, polyline point count `n`, hatch count `n`), and `scaleFactor` values must be bounds-checked and overflow-checked (`checked_mul`) before allocating or seeking.
- **WASM compatibility**: Pure Rust only (no C/C++ FFI or `cc` build scripts), preserving `cargo xtask wasm`.
- **Attribution**: Add an MIT attribution entry for `EOS-Formats` (Thomas Zeugner, 2014) via `attribution/pending/` when code/format logic is landed.

---

## 3. `.sli` Binary Format Specification

Based on `source/clSliFile.cpp` and `source/clSliFile.h` in `EOS-Formats`:

### 3.1 File Header (160 bytes)
| Field | Size | Type | Notes |
|---|---:|---|---|
| `magic` | 40 B | ASCII | `"EOS 1993 SLI FILE                       "` (40 chars, space-padded) |
| `version` | 2 B | `u16`/`i16` | Version (`v / 100`) |
| `int02` | 2 B | `u16`/`i16` | Unknown ("Head count?") — verify on RP-Tools samples |
| `HeaderSize` | 4 B | `u32`/`i32` | Header size / base offset for index & slice offsets |
| `int05` | 4 B | `u32`/`i32` | Unknown — verify on RP-Tools samples |
| `int07` | 4 B | `u32`/`i32` | Unknown — verify on RP-Tools samples |
| `FileSliceDataOffset` | 4 B | `u32`/`i32` | Offset to slice data section |
| `FileIndexPos` | 4 B | `u32`/`i32` | Offset to layer index table (relative to `HeaderSize`) |
| `creator` | 40 B | ASCII | Creator string (space/null-padded) |
| `LayerCount` | 4 B | `u32`/`i32` | Number of layers |
| `PolylineCount` | 4 B | `u32`/`i32` | Total polyline count |
| `int14` | 4 B | `u32`/`i32` | Unknown — verify on RP-Tools samples |
| Reserved / unknown | 32 B | `8 × 4 B` | 8 unknown 32-bit words |
| `scaleFactor` | 4 B | `f32` | Scale factor converting integer coordinates to mm |
| `Dimension_x0..z1` | 24 B | `6 × f32` | Bounding box (`x0, x1, y0, y1, z0, z1`) |

> **Note on endianness**: `clSliFile.cpp` calls `clFile::readIntBE` and `readFloat`. Exact byte order of each field must be confirmed against `examples/Box.sli` and RP-Tools samples in Phase 1.

### 3.2 Layer Index Table (`LayerCount × 6` bytes, at `FileIndexPos + HeaderSize`)
Each entry:
- `layerPos` (`2 B` int): quantized Z height (`layerPos * scaleFactor` in mm), sorted ascending.
- `fileOffset` (`4 B` int): byte offset of layer data (`+ HeaderSize`).

### 3.3 Layer Data Opcodes
Each layer begins at its index `fileOffset` and runs until opcode `2`:
- **Opcode `1` (Layer Header)**:
  - `unknownLayerPos` (`2 B` int)
  - `unknownLayerThickness1` (`4 B` `f32`)
  - `unknownLayerThickness2` (`4 B` `f32`)
  - `1 B` padding (`0`)
- **Opcode `2` (End of Layer)**: terminates the current layer.
- **Opcode `3` (Polyline)**:
  - `1 B` `dir` / padding (`0` = clockwise / internal hole, `1` = counter-clockwise / external contour, `2` = open line — `clSliFile.cpp` currently rejects non-zero here; verify against RP-Tools!)
  - `2 B` point count `n`
  - `n × 2 × 2 B` integer XY coordinates (`x, y` scaled by `scaleFactor`)
- **Opcode `4` (Hatches / Support)**:
  - `1 B` padding (`0`)
  - `2 B` line count `n`
  - `n × 4 × 2 B` integer coordinates (`start_x, start_y, end_x, end_y` scaled by `scaleFactor`)

---

## 4. Phased Implementation Plan

### Phase 1: RP-Tools Sample Audit & Format Verification
1. Inspect `examples/Box.sli` (from `EOS-Formats`) alongside 2–3 representative `.sli` files exported by RP-Tools (simple primitive, part with internal hole, multi-layer part, and support/hatch part if applicable).
2. Confirm exact byte order (LE vs. BE) for every header, index, and layer record field.
3. Document exact values RP-Tools writes for:
   - Unknown header fields (`int02`, `int05`, `int07`, `int14`, the 8 reserved DWords).
   - Opcode `1` fields (`unknownLayerPos`, `unknownLayerThickness1/2`).
   - Opcode `3` `dir` byte (`0` vs `1` vs `2` for outer/inner/open contours).
   - Any additional opcodes beyond `1..4` emitted by RP-Tools.
   - Coordinate origin and `scaleFactor` conventions (signed vs. unsigned 16-bit, bed-centered vs. positive-quadrant).

### Phase 2: Pure-Rust `.sli` Codec (`crates/nestcraft-core/src/io/sli.rs`)
1. Define clean data structures:
   - `SliHeader`, `SliLayer`, `SliPolyline` (with `PolylineDir`), `SliHatch`, `SliDocument`.
2. Implement `read_sli(bytes: &[u8]) -> Result<SliDocument>` (and `read_sli_from_reader`):
   - Validate 40-byte magic, `HeaderSize`, `LayerCount`, file bounds, and `checked_mul` sizes.
   - Reject malformed/truncated records cleanly without panicking.
3. Implement `write_sli(doc: &SliDocument, writer: &mut impl Write) -> Result<()>`:
   - Compute `LayerCount`, `PolylineCount`, bounding box, and layer byte offsets deterministically.
   - Write header, layer data, and index table.
4. **Tests**:
   - Parse `Box.sli` and assert layer count, Z heights, bounding box, and polyline counts.
   - Round-trip `SliDocument -> write_sli -> read_sli` (byte-for-byte or semantic equality).
   - Hostile-input fuzz/unit tests (truncated header, huge `LayerCount`, out-of-bounds `FileOffset`, unknown opcodes, `n = u16::MAX`).

### Phase 3: 2D Mesh Slicing & Contour Extraction
Build on `crates/nestcraft-core/src/slice.rs`:
1. **Plane-Triangle Intersection**:
   - For each layer height `z_k = z_min + k * layer_thickness`, intersect triangles of each visible, in-bounds `ActivePart` whose `[min_z, max_z]` spans `z_k`.
   - Handle exact vertex hits (`v.z == z_k`) consistently using a standard half-open/perturbation rule (e.g., `z_k + eps` or symbolic perturbation) so shared vertices don't produce duplicate or missing segments.
2. **Segment Stitching into Closed Polylines**:
   - Quantize or spatially hash segment endpoints (within merge tolerance, e.g. `1e-5 mm`) to chain directed segments into closed loops.
   - Gracefully handle open chains / non-manifold STL artifacts (either close within tolerance, drop degenerate zero-length segments, or report diagnostics without panicking).
3. **Winding & Nesting Orientation**:
   - Compute signed 2D area (shoelace formula) for each closed loop.
   - Enforce CLI/SLI winding convention: counter-clockwise (`area > 0`) for external contours (`dir = 1`), clockwise (`area < 0`) for internal holes (`dir = 0`), or match whatever RP-Tools expects from Phase 1.
4. **Parallelism**:
   - Slice layers in parallel with `rayon` (matching `SliceDistribution::compute` in `slice.rs`).

### Phase 4: Quantization, Optimization & Hatching (Optional/Parity)
1. **16-bit Coordinate Quantization**:
   - Choose `scaleFactor` automatically from part/bed bounds so all `(x, y, z)` coordinates fit safely within 16-bit integer range without overflow, while maximizing resolution (e.g., `0.001 mm`–`0.01 mm` depending on build volume).
2. **Polyline Simplification**:
   - Optional collinear vertex merging / Douglas-Peucker simplification within a strict tolerance (e.g., `< 0.5 * scaleFactor`) to keep `.sli` file sizes compact like RP-Tools.
3. **Hatches (Opcode `4`)**:
   - If RP-Tools `.sli` output includes infill/support hatches rather than contours alone, add a scanline hatcher over the 2D layer polygons (respecting contour offsets / beam compensation and hatch spacing/angle rotation per layer).

### Phase 5: NestCraft Integration & End-to-End Verification
1. Wire `.sli` export into `nestcraft-core` (single-part `.sli` and/or per-part `.sli` export for a `BuildJob` with `Transform3x4` applied).
2. Add export trigger in `apps/nestcraft` (CLI and/or UI).
3. **Verification**:
   - Run `cargo build -p nestcraft` and `cargo test -p nestcraft-core -p nestcraft`.
   - Compare exported `.sli` layer contours, bounding boxes, and layer areas (`slice.rs`) against RP-Tools exports on test meshes (cube, hollow cylinder, nested multi-part build).
   - If possible, load exported `.sli` files in EOS PSW / EOSPRINT (or `EOS-Formats` Demo) to confirm real-world acceptance.

---

## 5. Key Risks & Open Questions
- **16-bit Precision vs. Large Build Beds**: Large SLS beds (e.g. 700 × 380 mm) at 16-bit signed/unsigned range limit `scaleFactor` to ~`0.01–0.02 mm`. Phase 1 must confirm whether RP-Tools uses signed `i16` or unsigned `u16` and whether coordinates are part-local or bed-global.
- **Dirty Input Meshes**: Real-world STLs often have flipped normals, T-junctions, or self-intersections; contour stitching needs robust tolerance handling and clear diagnostics.
- **Strictness of EOS PSW / EOSPRINT**: Unknown header bytes or `dir` flags might be ignored by `EOS-Formats` yet validated by EOS software — Phase 1 sample inspection resolves this early.
