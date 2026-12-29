//! STEP (`.step` / `.stp`) and Parasolid XT (`.x_t` / `.p_t`) CAD file import powered by
//! SolidCraft's kernel (`solidcraft-kernel`).
//!
//! Parses exact B-rep solids and assemblies with `solidcraft_kernel::step_import_unchecked` or
//! `solidcraft_kernel::xt_import_unchecked` (no intermediate STEP conversion for Parasolid) and
//! tessellates each body into a NestCraft [`TriMesh`] using SolidCraft's export mesher.

use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;

use nestcraft_core::io::threemf::ThreeMfLoadedItem;
use nestcraft_core::model::{IDENTITY_TRANSFORM, TriMesh};
use solidcraft_kernel::{
    CurvedFaces, FaceModes, MAX_XT_BYTES, MeshSpec, MeshTolerance, PlanarFaces, StepImport,
    XtUnit, step_import_unchecked, xt_import_unchecked,
};

/// Largest STEP file read by default (512 MiB, matching `solidcraft_io::MAX_STEP_BYTES`).
const MAX_STEP_BYTES: usize = 512 << 20;
/// Minimum chord tolerance in mm (1 µm, matching `solidcraft_io::MIN_CHORD`).
const MIN_CHORD_MM: f64 = 1e-3;
/// Maximum chord tolerance in mm (20 µm): keeps fillets and holes smooth for SLS printing on large parts.
const MAX_CHORD_MM: f64 = 0.02;

/// Return `true` when `ext` (lowercased, without leading dot) is a STEP file extension.
pub(crate) fn is_step_ext(ext: &str) -> bool {
    matches!(ext, "step" | "stp")
}

/// Return `true` when `ext` (lowercased, without leading dot) is a Parasolid XT text extension.
pub(crate) fn is_xt_ext(ext: &str) -> bool {
    matches!(ext, "x_t" | "p_t")
}

/// Return `true` when `ext` is any supported native CAD B-rep extension (STEP or Parasolid XT).
pub(crate) fn is_cad_ext(ext: &str) -> bool {
    is_step_ext(ext) || is_xt_ext(ext)
}

/// Read a STEP or Parasolid XT file into one or more tessellated [`ThreeMfLoadedItem`]s.
pub(crate) fn read_cad(
    bytes: &[u8],
    file_name: &str,
    ext: &str,
) -> Result<Vec<ThreeMfLoadedItem>, String> {
    read_cad_with_progress(bytes, file_name, ext, &|_, _| {})
}

/// Read a STEP or Parasolid XT file while reporting progress in `0.0..=1.0`.
pub(crate) fn read_cad_with_progress(
    bytes: &[u8],
    file_name: &str,
    ext: &str,
    on_progress: &(dyn Fn(f32, String) + Sync),
) -> Result<Vec<ThreeMfLoadedItem>, String> {
    if is_xt_ext(ext) {
        read_xt_with_progress(bytes, file_name, on_progress)
    } else {
        read_step_with_progress(bytes, file_name, on_progress)
    }
}

/// Read a STEP file into one or more tessellated [`ThreeMfLoadedItem`]s.
#[cfg(test)]
pub(crate) fn read_step(bytes: &[u8], file_name: &str) -> Result<Vec<ThreeMfLoadedItem>, String> {
    read_step_with_progress(bytes, file_name, &|_, _| {})
}

/// Read a STEP file into tessellated [`ThreeMfLoadedItem`]s while reporting progress in `0.0..=1.0`.
pub(crate) fn read_step_with_progress(
    bytes: &[u8],
    file_name: &str,
    on_progress: &(dyn Fn(f32, String) + Sync),
) -> Result<Vec<ThreeMfLoadedItem>, String> {
    if bytes.is_empty() {
        return Err("STEP file is empty".to_owned());
    }
    if bytes.len() > MAX_STEP_BYTES {
        return Err(format!(
            "STEP file exceeds maximum supported size ({} MiB)",
            MAX_STEP_BYTES >> 20
        ));
    }

    on_progress(0.20, format!("Decoding STEP {file_name}..."));
    let text = String::from_utf8_lossy(bytes);

    on_progress(0.30, format!("Parsing STEP geometry {file_name}..."));
    let imp = step_import_unchecked(&text)
        .map_err(|e| format!("STEP parse failed: {e}"))?;

    tessellate_import(&imp, file_name, "STEP", on_progress)
}

/// Read a Parasolid XT text file (`.x_t` / `.p_t`) directly into tessellated
/// [`ThreeMfLoadedItem`]s without converting through STEP.
pub(crate) fn read_xt_with_progress(
    bytes: &[u8],
    file_name: &str,
    on_progress: &(dyn Fn(f32, String) + Sync),
) -> Result<Vec<ThreeMfLoadedItem>, String> {
    if bytes.is_empty() {
        return Err("Parasolid XT file is empty".to_owned());
    }
    if bytes.len() > MAX_XT_BYTES {
        return Err(format!(
            "Parasolid XT file exceeds maximum supported size ({} MiB)",
            MAX_XT_BYTES >> 20
        ));
    }

    on_progress(0.25, format!("Parsing Parasolid XT {file_name}..."));
    let imp = xt_import_unchecked(bytes, XtUnit::Metre)
        .map_err(|e| format!("Parasolid XT import failed: {e}"))?;

    tessellate_import(&imp, file_name, "Parasolid XT", on_progress)
}

fn tessellate_import(
    imp: &StepImport,
    file_name: &str,
    label: &str,
    on_progress: &(dyn Fn(f32, String) + Sync),
) -> Result<Vec<ThreeMfLoadedItem>, String> {
    if imp.bodies.is_empty() {
        let detail = imp
            .warnings
            .first()
            .map(|w| format!(": {w}"))
            .unwrap_or_default();
        return Err(format!("{label} file contains no importable solid bodies{detail}"));
    }

    let stem = Path::new(file_name)
        .file_stem()
        .and_then(|s| s.to_str())
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("CAD Part")
        .to_owned();

    let any_visible = imp.bodies.iter().any(|b| !b.hidden);
    let selected_bodies: Vec<_> = imp
        .bodies
        .iter()
        .filter(|b| !any_visible || !b.hidden)
        .collect();

    let chord_modes = FaceModes {
        planar: PlanarFaces::Compact,
        curved: CurvedFaces::Chord,
    };
    let shaped_modes = FaceModes {
        planar: PlanarFaces::Compact,
        curved: CurvedFaces::Shaped,
    };

    let total = selected_bodies.len().max(1);
    let mut items = Vec::with_capacity(selected_bodies.len());
    let mut errors = Vec::new();

    for (idx, imported) in selected_bodies.iter().enumerate() {
        let frac = 0.35 + 0.35 * ((idx + 1) as f32 / total as f32);
        on_progress(
            frac,
            format!("Tessellating {label} body ({file_name} {}/{total})...", idx + 1),
        );

        let body_size = imported.body.size();
        let chord = (body_size * 2e-4).clamp(MIN_CHORD_MM, MAX_CHORD_MM);
        let spec = MeshSpec::chord(chord);
        let sc_mesh = match imported.body.export_mesh_with(&spec, chord_modes) {
            Ok((m, _)) if !m.triangles.is_empty() => m,
            Ok(_) | Err(_) => match imported.body.mesh(&MeshTolerance::export_of(body_size)) {
                Ok(m) if !m.triangles.is_empty() => m,
                Ok(_) => {
                    errors.push(format!("body {} produced 0 triangles", idx + 1));
                    continue;
                }
                Err(e) => {
                    errors.push(format!("body {} tessellation failed: {e}", idx + 1));
                    continue;
                }
            },
        };

        let mut tri_mesh = match weld_sc_mesh(&sc_mesh.positions, &sc_mesh.triangles) {
            Ok(tm) => tm,
            Err(e) => {
                errors.push(format!("body {} mesh conversion failed: {e}", idx + 1));
                continue;
            }
        };

        // Keep clean strip meshes from `CurvedFaces::Chord`, but fall back to `Shaped` when
        // a tricky curved/threaded face produces open or non-manifold edges.
        let report = nestcraft_core::manifold::analyze_mesh(&tri_mesh);
        if !report.is_watertight_manifold()
            && let Ok((shaped, _)) = imported.body.export_mesh_with(&spec, shaped_modes)
            && !shaped.triangles.is_empty()
            && let Ok(shaped_tm) = weld_sc_mesh(&shaped.positions, &shaped.triangles)
        {
            let shaped_report = nestcraft_core::manifold::analyze_mesh(&shaped_tm);
            let chord_defects = report.boundary_edge_count + report.non_manifold_edge_count;
            let shaped_defects =
                shaped_report.boundary_edge_count + shaped_report.non_manifold_edge_count;
            if shaped_report.is_watertight_manifold() || shaped_defects < chord_defects {
                tri_mesh = shaped_tm;
            }
        }

        let name = choose_body_name(imported, &stem);
        items.push(ThreeMfLoadedItem {
            name,
            mesh: Arc::new(tri_mesh),
            transform: IDENTITY_TRANSFORM,
        });
    }

    if items.is_empty() {
        let detail = errors
            .first()
            .map(|e| format!(" ({e})"))
            .unwrap_or_default();
        return Err(format!("{label} file produced no valid meshes{detail}"));
    }

    let mut import_notes: Vec<&str> = Vec::with_capacity(imp.warnings.len() + errors.len());
    import_notes.extend(imp.warnings.iter().map(String::as_str));
    import_notes.extend(errors.iter().map(String::as_str));
    if let Some(&first) = import_notes.first() {
        let count = import_notes.len();
        on_progress(
            0.71,
            format!("{label} imported with {count} warning(s): {first}"),
        );
        for msg in &import_notes {
            eprintln!("[nestcraft] {label} import warning ({file_name}): {msg}");
        }
    }

    Ok(items)
}

fn weld_sc_mesh(raw_positions: &[cad_values::Vec3], triangles: &[[u32; 3]]) -> Result<TriMesh, String> {
    // SolidCraft's mesher splits vertices across B-rep face seams (for sharp display normals).
    // Weld coincident quantized f32 vertices so closed solids import as watertight manifolds.
    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(raw_positions.len());
    let mut intern: HashMap<[u32; 3], u32> = HashMap::with_capacity(raw_positions.len());
    let mut remap: Vec<u32> = Vec::with_capacity(raw_positions.len());

    for p in raw_positions {
        if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
            return Err("tessellated CAD mesh contains non-finite vertex".to_owned());
        }
        let v = [
            if p.x as f32 == 0.0 { 0.0 } else { p.x as f32 },
            if p.y as f32 == 0.0 { 0.0 } else { p.y as f32 },
            if p.z as f32 == 0.0 { 0.0 } else { p.z as f32 },
        ];
        let key = [v[0].to_bits(), v[1].to_bits(), v[2].to_bits()];
        let idx = if let Some(&existing) = intern.get(&key) {
            existing
        } else {
            let next = u32::try_from(positions.len())
                .map_err(|_| "tessellated CAD mesh exceeds u32 vertex limit".to_owned())?;
            positions.push(v);
            intern.insert(key, next);
            next
        };
        remap.push(idx);
    }

    let mut indices = Vec::with_capacity(triangles.len());
    for tri in triangles {
        let Some(&i0) = remap.get(tri[0] as usize) else {
            return Err("tessellated CAD triangle index out of bounds".to_owned());
        };
        let Some(&i1) = remap.get(tri[1] as usize) else {
            return Err("tessellated CAD triangle index out of bounds".to_owned());
        };
        let Some(&i2) = remap.get(tri[2] as usize) else {
            return Err("tessellated CAD triangle index out of bounds".to_owned());
        };
        if i0 != i1 && i1 != i2 && i2 != i0 {
            indices.push([i0, i1, i2]);
        }
    }

    TriMesh::from_indexed(positions, indices).map_err(|e| e.to_string())
}

fn choose_body_name(body: &solidcraft_kernel::ImportedBody, fallback_stem: &str) -> String {
    let usable = |s: &str| {
        let t = s.trim();
        !t.is_empty() && !is_generic_step_name(t)
    };

    if usable(&body.name) {
        return body.name.trim().to_owned();
    }
    if let Some(part) = body.path.iter().rev().find(|p| usable(p)) {
        return part.trim().to_owned();
    }
    if let Some(inst) = body.instance.as_deref().filter(|s| usable(s)) {
        return inst.trim().to_owned();
    }
    if let Some(face) = body.common_face_name.as_deref().filter(|s| usable(s)) {
        return face.trim().to_owned();
    }
    fallback_stem.to_owned()
}

fn is_generic_step_name(name: &str) -> bool {
    let lower = name.trim().to_ascii_lowercase();
    if lower.is_empty() || lower == "none" || lower.starts_with("=>[") {
        return true;
    }
    if lower.contains("step translator") || lower.contains("step processor") {
        return true;
    }
    for prefix in ["body", "solid", "shell", "brep", "manifold_solid_brep"] {
        if let Some(rest) = lower.strip_prefix(prefix) {
            let trimmed = rest.trim_matches(|c: char| c.is_ascii_whitespace() || c == '_' || c == '-');
            if trimmed.is_empty() || trimmed.chars().all(|c| c.is_ascii_digit()) {
                return true;
            }
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_values::Vec3;
    use nestcraft_core::manifold;
    use solidcraft_kernel::{ExportBody, ExportProduct, StepHeader, box_solid, step_export_products};

    fn make_single_box_step() -> Vec<u8> {
        let body = box_solid(Vec3::ZERO, Vec3::new(20.0, 15.0, 10.0)).expect("box solid");
        let products = vec![ExportProduct {
            part_number: String::new(),
            revision: String::new(),
            name: "Bracket".into(),
            bodies: vec![ExportBody {
                name: "Body1".into(),
                body: &body,
                color: None,
            }],
            children: Vec::new(),
        }];
        step_export_products(&products, 0, &StepHeader::default())
            .expect("step export")
            .into_bytes()
    }

    fn make_assembly_step() -> Vec<u8> {
        let plate = box_solid(Vec3::ZERO, Vec3::new(10.0, 10.0, 2.0)).expect("plate");
        let post = box_solid(Vec3::ZERO, Vec3::new(2.0, 2.0, 8.0)).expect("post");
        let at = |x: f64| {
            [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [x, 0.0, 0.0, 1.0],
            ]
        };
        let products = vec![
            ExportProduct {
                part_number: String::new(),
                revision: String::new(),
                name: "Frame".into(),
                bodies: Vec::new(),
                children: vec![
                    (1, at(0.0), "Plate-1".into()),
                    (2, at(20.0), "Post-1".into()),
                    (2, at(35.0), "Post-2".into()),
                ],
            },
            ExportProduct {
                part_number: String::new(),
                revision: String::new(),
                name: "Plate".into(),
                bodies: vec![ExportBody {
                    name: "Body1".into(),
                    body: &plate,
                    color: None,
                }],
                children: Vec::new(),
            },
            ExportProduct {
                part_number: String::new(),
                revision: String::new(),
                name: "Post".into(),
                bodies: vec![ExportBody {
                    name: "Body1".into(),
                    body: &post,
                    color: None,
                }],
                children: Vec::new(),
            },
        ];
        step_export_products(&products, 0, &StepHeader::default())
            .expect("assembly step export")
            .into_bytes()
    }

    #[test]
    fn step_extension_detection() {
        assert!(is_step_ext("step"));
        assert!(is_step_ext("stp"));
        assert!(!is_step_ext("stl"));
        assert!(!is_step_ext("3mf"));
        assert!(!is_step_ext("x_t"));
        assert!(is_xt_ext("x_t"));
        assert!(is_xt_ext("p_t"));
        assert!(!is_xt_ext("x_b"));
        assert!(is_cad_ext("step"));
        assert!(is_cad_ext("x_t"));
        assert!(!is_cad_ext("stl"));
    }

    #[test]
    fn read_single_solid_step() {
        let bytes = make_single_box_step();
        let items = read_step(&bytes, "bracket.step").expect("read single STEP");
        assert_eq!(items.len(), 1);
        let item = &items[0];
        assert_eq!(item.name, "Bracket");
        let dims = item.mesh.dimensions();
        assert!((dims[0] - 20.0).abs() < 1e-2, "dx={}", dims[0]);
        assert!((dims[1] - 15.0).abs() < 1e-2, "dy={}", dims[1]);
        assert!((dims[2] - 10.0).abs() < 1e-2, "dz={}", dims[2]);
        assert!(
            (item.mesh.volume_mm3 - 3000.0).abs() < 1.0,
            "volume={}",
            item.mesh.volume_mm3
        );
        let report = manifold::analyze_mesh(&item.mesh);
        assert!(report.is_watertight_manifold(), "STEP box should be watertight manifold");
    }

    #[test]
    fn read_multi_body_assembly_step() {
        let bytes = make_assembly_step();
        let items = read_step(&bytes, "frame.stp").expect("read assembly STEP");
        assert_eq!(items.len(), 3);
        let names: Vec<&str> = items.iter().map(|i| i.name.as_str()).collect();
        assert_eq!(names, vec!["Plate", "Post", "Post"]);
        // Verify relative assembly placements along X are preserved.
        let min_xs: Vec<f32> = items.iter().map(|i| i.mesh.bounds[0][0]).collect();
        assert!((min_xs[0] - 0.0).abs() < 1e-2);
        assert!((min_xs[1] - 20.0).abs() < 1e-2);
        assert!((min_xs[2] - 35.0).abs() < 1e-2);
    }

    #[test]
    fn rejects_empty_and_invalid_step() {
        assert!(read_step(b"", "empty.step").is_err());
        assert!(read_step(b"not a step file", "bad.step").is_err());
    }

    #[test]
    fn rejects_empty_invalid_and_binary_xt() {
        assert!(read_cad(b"", "empty.x_t", "x_t").is_err());
        assert!(read_cad(b"not a parasolid file", "bad.x_t", "x_t").is_err());
        let bin = b"**PART1;\nFORMAT=binary;\n**END_OF_HEADER***\n";
        let err = read_cad(bin, "bin.x_t", "x_t").err().unwrap_or_default();
        assert!(err.contains("binary"), "unexpected error: {err}");
    }

    #[test]
    fn read_real_parasolid_samples_if_present() {
        let samples = [
            r"C:\Users\Degamim-I9\Desktop\SLS_wiki\raw\Software\CAD_converter\Part2ForConverter.x_t",
            r"C:\Users\Degamim-I9\Desktop\SLS_wiki\raw\Software\CAD_converter\91251A420_Black-Oxide Alloy Steel Socket Head Screw.x_t",
        ];
        for path in samples {
            let Ok(bytes) = std::fs::read(path) else {
                continue;
            };
            let items = read_cad(&bytes, path, "x_t").expect("import real Parasolid XT");
            assert_eq!(items.len(), 1, "{path}: expected 1 solid body");
            let mesh = &items[0].mesh;
            let dims = mesh.dimensions();
            println!(
                "XT sample OK: {} -> {} tris, dims={:.2}x{:.2}x{:.2} mm, vol={:.2} mm^3",
                path,
                mesh.indices.len(),
                dims[0],
                dims[1],
                dims[2],
                mesh.volume_mm3
            );
            assert!(!mesh.indices.is_empty(), "{path}: empty mesh");
            let report = manifold::analyze_mesh(mesh);
            assert!(
                report.is_watertight_manifold(),
                "{path}: expected watertight manifold mesh (open={}, non_manifold={})",
                report.boundary_edge_count,
                report.non_manifold_edge_count
            );
            assert!(mesh.volume_mm3 > 0.0, "{path}: expected positive volume, got {}", mesh.volume_mm3);
        }
    }
}
