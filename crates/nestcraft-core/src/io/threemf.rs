//! Pure-mesh 3MF reader and writer (including Production Extension `p:path` build items).

use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;
use std::io::{Cursor, Write};
use std::sync::Arc;

use quick_xml::Reader;
use quick_xml::events::Event;
use zip::write::SimpleFileOptions;
use zip::{ZipArchive, ZipWriter};

use crate::model::{BuildJob, IDENTITY_TRANSFORM, Transform3x4, TriMesh};
use crate::{NestCraftError, Result};

const MAX_3MF_XML_BYTES: u64 = 128 * 1024 * 1024;
const MAX_3MF_TOTAL_XML_BYTES: u64 = 512 * 1024 * 1024;
const MAX_3MF_COMPONENT_DEPTH: usize = 64;
const MAX_3MF_ITEMS: usize = 100_000;

/// One object + placement extracted from a 3MF archive.
#[derive(Debug, Clone)]
pub struct ThreeMfLoadedItem {
    /// Part name.
    pub name: String,
    /// Triangle mesh in part-local coordinates.
    pub mesh: Arc<TriMesh>,
    /// Rigid/affine placement transform from the `<build><item>` (or identity).
    pub transform: Transform3x4,
}

/// Read all mesh build items from a `.3mf` archive.
pub fn read_threemf(bytes: &[u8]) -> Result<Vec<ThreeMfLoadedItem>> {
    let mut archive = ZipArchive::new(Cursor::new(bytes))
        .map_err(|e| NestCraftError::InvalidInput(format!("invalid 3MF zip: {e}")))?;

    let root_path = find_root_model_path(&mut archive)?;
    let mut model_cache: HashMap<String, ParsedModel> = HashMap::new();
    let mut total_xml_bytes = 0_u64;
    let root_xml = read_zip_text(&mut archive, &root_path, &mut total_xml_bytes)?;
    let root_model = parse_model_xml(&root_xml)?;
    model_cache.insert(normalize_part_path(&root_path), root_model.clone());

    let mut items = Vec::new();
    let mut active = HashSet::new();
    for build_item in &root_model.build_items {
        let model_key = build_item
            .path
            .as_deref()
            .map(normalize_part_path)
            .unwrap_or_else(|| normalize_part_path(&root_path));
        ensure_model_cached(&model_key, &mut archive, &mut model_cache, &mut total_xml_bytes)?;
        if let Some(model) = model_cache.get(&model_key).cloned() {
            collect_object_meshes(
                &model,
                &model_key,
                build_item.object_id,
                build_item.transform,
                &mut archive,
                &mut model_cache,
                &mut total_xml_bytes,
                &mut active,
                0,
                &mut items,
            )?;
        }
    }

    if items.is_empty() {
        for obj in root_model.objects.values() {
            if let Some(mesh) = &obj.mesh {
                items.push(ThreeMfLoadedItem {
                    name: obj.name.clone(),
                    mesh: mesh.clone(),
                    transform: IDENTITY_TRANSFORM,
                });
            }
        }
    }

    if items.is_empty() {
        return Err(NestCraftError::InvalidInput("3MF contains no mesh objects".to_owned()));
    }
    Ok(items)
}

/// Write a [`BuildJob`] to a `.3mf` archive with `<build><item>` transforms.
pub fn write_threemf(job: &BuildJob) -> Result<Vec<u8>> {
    write_threemf_subset(job, None)
}

/// Like [`write_threemf`] but only writes build items whose instance id is in `only` (when set).
pub fn write_threemf_subset(job: &BuildJob, only: Option<&std::collections::HashSet<crate::model::InstanceId>>) -> Result<Vec<u8>> {
    let mut buf = Cursor::new(Vec::new());
    {
        let mut zip = ZipWriter::new(&mut buf);
        let opts = SimpleFileOptions::default();

        zip.start_file("[Content_Types].xml", opts)
            .map_err(|e| NestCraftError::InvalidInput(format!("3MF zip write failed: {e}")))?;
        zip.write_all(CONTENT_TYPES_XML.as_bytes())
            .map_err(|e| NestCraftError::InvalidInput(format!("3MF zip write failed: {e}")))?;

        zip.start_file("_rels/.rels", opts)
            .map_err(|e| NestCraftError::InvalidInput(format!("3MF zip write failed: {e}")))?;
        zip.write_all(ROOT_RELS_XML.as_bytes())
            .map_err(|e| NestCraftError::InvalidInput(format!("3MF zip write failed: {e}")))?;

        let model_xml = build_model_xml(job, only);
        zip.start_file("3D/3dmodel.model", opts)
            .map_err(|e| NestCraftError::InvalidInput(format!("3MF zip write failed: {e}")))?;
        zip.write_all(model_xml.as_bytes())
            .map_err(|e| NestCraftError::InvalidInput(format!("3MF zip write failed: {e}")))?;

        zip.finish()
            .map_err(|e| NestCraftError::InvalidInput(format!("3MF zip finish failed: {e}")))?;
    }
    Ok(buf.into_inner())
}

#[derive(Clone)]
struct ParsedModel {
    objects: HashMap<u32, ParsedObject>,
    build_items: Vec<ObjectRef>,
}

#[derive(Clone)]
struct ParsedObject {
    name: String,
    mesh: Option<Arc<TriMesh>>,
    components: Vec<ObjectRef>,
}

#[derive(Clone)]
struct ObjectRef {
    object_id: u32,
    path: Option<String>,
    transform: Transform3x4,
}

fn ensure_model_cached(
    path: &str,
    archive: &mut ZipArchive<Cursor<&[u8]>>,
    cache: &mut HashMap<String, ParsedModel>,
    total_xml_bytes: &mut u64,
) -> Result<()> {
    if !cache.contains_key(path) {
        let xml = read_zip_text(archive, path, total_xml_bytes)?;
        let parsed = parse_model_xml(&xml)?;
        cache.insert(path.to_owned(), parsed);
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn collect_object_meshes(
    model: &ParsedModel,
    current_path: &str,
    object_id: u32,
    parent_xform: Transform3x4,
    archive: &mut ZipArchive<Cursor<&[u8]>>,
    cache: &mut HashMap<String, ParsedModel>,
    total_xml_bytes: &mut u64,
    active: &mut HashSet<(String, u32)>,
    depth: usize,
    out: &mut Vec<ThreeMfLoadedItem>,
) -> Result<()> {
    if depth > MAX_3MF_COMPONENT_DEPTH {
        return Err(NestCraftError::InvalidInput(format!(
            "3MF component nesting exceeds max depth ({MAX_3MF_COMPONENT_DEPTH})"
        )));
    }
    let key = (normalize_part_path(current_path), object_id);
    if !active.insert(key.clone()) {
        return Err(NestCraftError::InvalidInput(format!(
            "cyclic 3MF component reference on object {object_id} in '{}'",
            key.0
        )));
    }
    let res = (|| -> Result<()> {
        let Some(obj) = model.objects.get(&object_id) else {
            return Ok(());
        };
        if let Some(mesh) = &obj.mesh {
            if out.len() >= MAX_3MF_ITEMS {
                return Err(NestCraftError::InvalidInput(format!(
                    "3MF expanded item count exceeds limit ({MAX_3MF_ITEMS})"
                )));
            }
            out.push(ThreeMfLoadedItem {
                name: obj.name.clone(),
                mesh: mesh.clone(),
                transform: parent_xform,
            });
        }
        for comp in &obj.components {
            let target_path = comp
                .path
                .as_deref()
                .map(normalize_part_path)
                .unwrap_or_else(|| current_path.to_owned());
            ensure_model_cached(&target_path, archive, cache, total_xml_bytes)?;
            let child_xform = mul_3x4(&parent_xform, &comp.transform);
            if !child_xform.iter().flatten().all(|v| v.is_finite()) {
                return Err(NestCraftError::InvalidInput(
                    "composed 3MF component transform is non-finite".to_owned(),
                ));
            }
            if let Some(target_model) = cache.get(&target_path).cloned() {
                collect_object_meshes(
                    &target_model,
                    &target_path,
                    comp.object_id,
                    child_xform,
                    archive,
                    cache,
                    total_xml_bytes,
                    active,
                    depth + 1,
                    out,
                )?;
            }
        }
        Ok(())
    })();
    active.remove(&key);
    res
}

fn root_model_target_from_rels(rels_xml: &str) -> Option<String> {
    let mut reader = Reader::from_str(rels_xml);
    reader.config_mut().trim_text(true);
    loop {
        match reader.read_event() {
            Ok(Event::Start(ref e) | Event::Empty(ref e))
                if e.local_name().as_ref() == b"Relationship" =>
            {
                let mut is_3dmodel = false;
                let mut target: Option<String> = None;
                for attr in e.attributes().flatten() {
                    match attr.key.local_name().as_ref() {
                        b"Type" => {
                            if let Ok(t) = std::str::from_utf8(&attr.value) {
                                is_3dmodel = t.trim().to_ascii_lowercase().ends_with("/3dmodel");
                            }
                        }
                        b"Target" => {
                            if let Ok(v) = std::str::from_utf8(&attr.value) {
                                target = Some(normalize_part_path(v.trim()));
                            }
                        }
                        _ => {}
                    }
                }
                if is_3dmodel && let Some(t) = target.filter(|s| !s.is_empty()) {
                    return Some(t);
                }
            }
            Ok(Event::Eof) | Err(_) => break,
            _ => {}
        }
    }
    None
}

fn find_root_model_path(archive: &mut ZipArchive<Cursor<&[u8]>>) -> Result<String> {
    let rels_target = {
        archive
            .by_name("_rels/.rels")
            .ok()
            .and_then(|rels_entry| {
                super::read_zip_entry_capped(rels_entry, 1024 * 1024, "3MF _rels/.rels").ok()
            })
            .and_then(|bytes| String::from_utf8(bytes).ok())
            .and_then(|xml| root_model_target_from_rels(&xml))
    };
    if let Some(target) = rels_target
        && archive.by_name(&target).is_ok()
    {
        return Ok(target);
    }
    if archive.by_name("3D/3dmodel.model").is_ok() {
        return Ok("3D/3dmodel.model".to_owned());
    }
    for i in 0..archive.len() {
        let entry = archive
            .by_index(i)
            .map_err(|e| NestCraftError::InvalidInput(format!("3MF zip index error: {e}")))?;
        let name = entry
            .name()
            .map_err(|e| NestCraftError::InvalidInput(format!("3MF zip entry name error: {e}")))?
            .into_owned();
        if name.ends_with(".model") {
            return Ok(name);
        }
    }
    Err(NestCraftError::InvalidInput("3MF archive contains no .model part".to_owned()))
}

fn normalize_part_path(path: &str) -> String {
    path.trim_start_matches('/').to_owned()
}

fn read_zip_text(
    archive: &mut ZipArchive<Cursor<&[u8]>>,
    path: &str,
    total_xml_bytes: &mut u64,
) -> Result<String> {
    let norm = normalize_part_path(path);
    let file = archive
        .by_name(&norm)
        .map_err(|e| NestCraftError::InvalidInput(format!("missing 3MF part '{norm}': {e}")))?;
    let remaining = MAX_3MF_TOTAL_XML_BYTES.saturating_sub(*total_xml_bytes);
    let cap = MAX_3MF_XML_BYTES.min(remaining);
    let buf = super::read_zip_entry_capped(file, cap, &format!("3MF part '{norm}'"))?;
    *total_xml_bytes = total_xml_bytes.saturating_add(buf.len() as u64);
    String::from_utf8(buf)
        .map_err(|e| NestCraftError::InvalidInput(format!("3MF part '{norm}' is not valid UTF-8: {e}")))
}

fn unit_scale_to_mm(unit: &str) -> f32 {
    match unit.trim().to_ascii_lowercase().as_str() {
        "micron" => 0.001,
        "millimeter" | "" => 1.0,
        "centimeter" => 10.0,
        "inch" => 25.4,
        "foot" => 304.8,
        "meter" => 1000.0,
        _ => 1.0,
    }
}

fn parse_model_xml(xml: &str) -> Result<ParsedModel> {
    let mut reader = Reader::from_str(xml);
    reader.config_mut().trim_text(true);

    let mut objects: HashMap<u32, ParsedObject> = HashMap::new();
    let mut build_items = Vec::new();
    let mut unit_scale = 1.0_f32;

    let mut cur_obj_id: Option<u32> = None;
    let mut cur_obj_name = String::new();
    let mut cur_positions: Vec<[f32; 3]> = Vec::new();
    let mut cur_indices: Vec<[u32; 3]> = Vec::new();
    let mut cur_components: Vec<ObjectRef> = Vec::new();
    let mut in_mesh = false;

    loop {
        match reader.read_event() {
            Ok(ev @ (Event::Start(_) | Event::Empty(_))) => {
                let is_empty = matches!(ev, Event::Empty(_));
                let (Event::Start(ref e) | Event::Empty(ref e)) = ev else {
                    continue;
                };
                let local = e.local_name();
                match local.as_ref() {
                    b"model" => {
                        for attr in e.attributes().flatten() {
                            if attr.key.local_name().as_ref() == b"unit"
                                && let Ok(u) = std::str::from_utf8(&attr.value)
                            {
                                unit_scale = unit_scale_to_mm(u);
                            }
                        }
                    }
                    b"object" if !is_empty => {
                        let mut id: Option<u32> = None;
                        let mut name = None;
                        for attr in e.attributes().flatten() {
                            match attr.key.local_name().as_ref() {
                                b"id" => id = std::str::from_utf8(&attr.value).ok().and_then(|s| s.parse().ok()),
                                b"name" => name = std::str::from_utf8(&attr.value).ok().map(str::to_owned),
                                _ => {}
                            }
                        }
                        if let Some(oid) = id {
                            cur_obj_id = Some(oid);
                            cur_obj_name = name.unwrap_or_else(|| format!("part_{oid}"));
                            cur_positions.clear();
                            cur_indices.clear();
                            cur_components.clear();
                        }
                    }
                    b"mesh" if !is_empty => {
                        in_mesh = true;
                    }
                    b"vertex" if in_mesh => {
                        let mut x: Option<f32> = None;
                        let mut y: Option<f32> = None;
                        let mut z: Option<f32> = None;
                        for attr in e.attributes().flatten() {
                            let val = std::str::from_utf8(&attr.value).ok().and_then(|s| s.parse::<f32>().ok());
                            match attr.key.local_name().as_ref() {
                                b"x" => x = val,
                                b"y" => y = val,
                                b"z" => z = val,
                                _ => {}
                            }
                        }
                        let (Some(x), Some(y), Some(z)) = (x, y, z) else {
                            return Err(NestCraftError::InvalidInput(
                                "3MF <vertex> missing or invalid x/y/z coordinate".to_owned(),
                            ));
                        };
                        cur_positions.push([x * unit_scale, y * unit_scale, z * unit_scale]);
                    }
                    b"triangle" if in_mesh => {
                        let mut v1: Option<u32> = None;
                        let mut v2: Option<u32> = None;
                        let mut v3: Option<u32> = None;
                        for attr in e.attributes().flatten() {
                            let val = std::str::from_utf8(&attr.value).ok().and_then(|s| s.parse::<u32>().ok());
                            match attr.key.local_name().as_ref() {
                                b"v1" => v1 = val,
                                b"v2" => v2 = val,
                                b"v3" => v3 = val,
                                _ => {}
                            }
                        }
                        let (Some(v1), Some(v2), Some(v3)) = (v1, v2, v3) else {
                            return Err(NestCraftError::InvalidInput(
                                "3MF <triangle> missing or invalid v1/v2/v3 index".to_owned(),
                            ));
                        };
                        cur_indices.push([v1, v2, v3]);
                    }
                    b"component" if cur_obj_id.is_some() => {
                        if let Some(mut obj_ref) = parse_object_ref(e)? {
                            obj_ref.transform[0][3] *= unit_scale;
                            obj_ref.transform[1][3] *= unit_scale;
                            obj_ref.transform[2][3] *= unit_scale;
                            cur_components.push(obj_ref);
                        }
                    }
                    b"item" => {
                        if let Some(mut obj_ref) = parse_object_ref(e)? {
                            obj_ref.transform[0][3] *= unit_scale;
                            obj_ref.transform[1][3] *= unit_scale;
                            obj_ref.transform[2][3] *= unit_scale;
                            build_items.push(obj_ref);
                        }
                    }
                    _ => {}
                }
            }
            Ok(Event::End(ref e)) => match e.local_name().as_ref() {
                b"mesh" => in_mesh = false,
                b"object" => {
                    if let Some(oid) = cur_obj_id.take() {
                        let mesh = if !cur_indices.is_empty() {
                            Some(Arc::new(TriMesh::from_indexed(
                                std::mem::take(&mut cur_positions),
                                std::mem::take(&mut cur_indices),
                            )?))
                        } else {
                            None
                        };
                        objects.insert(
                            oid,
                            ParsedObject {
                                name: std::mem::take(&mut cur_obj_name),
                                mesh,
                                components: std::mem::take(&mut cur_components),
                            },
                        );
                    }
                }
                _ => {}
            },
            Ok(Event::Eof) => break,
            Err(e) => return Err(NestCraftError::InvalidInput(format!("3MF XML parse error: {e}"))),
            _ => {}
        }
    }

    Ok(ParsedModel { objects, build_items })
}

fn parse_object_ref(e: &quick_xml::events::BytesStart<'_>) -> Result<Option<ObjectRef>> {
    let mut oid: Option<u32> = None;
    let mut path: Option<String> = None;
    let mut transform = IDENTITY_TRANSFORM;
    for attr in e.attributes().flatten() {
        match attr.key.local_name().as_ref() {
            b"objectid" => oid = std::str::from_utf8(&attr.value).ok().and_then(|s| s.parse().ok()),
            b"path" => path = std::str::from_utf8(&attr.value).ok().map(str::to_owned),
            b"transform" => {
                let s = std::str::from_utf8(&attr.value).map_err(|_| {
                    NestCraftError::InvalidInput("3MF transform attribute is not valid UTF-8".to_owned())
                })?;
                transform = parse_threemf_transform(s)?;
            }
            _ => {}
        }
    }
    Ok(oid.map(|object_id| ObjectRef { object_id, path, transform }))
}

/// 3MF `transform` attribute has 12 floats in column-major 4x3 order:
/// `m00 m10 m20 m01 m11 m21 m02 m12 m22 m03 m13 m23`.
fn parse_threemf_transform(s: &str) -> Result<Transform3x4> {
    let mut vals = [0.0_f32; 12];
    let mut count = 0_usize;
    for tok in s.split_whitespace() {
        if count >= 12 {
            return Err(NestCraftError::InvalidInput("3MF transform has >12 values".to_owned()));
        }
        let v: f32 = tok
            .parse()
            .map_err(|_| NestCraftError::InvalidInput(format!("invalid 3MF transform float '{tok}'")))?;
        if !v.is_finite() {
            return Err(NestCraftError::InvalidInput("3MF transform contains non-finite value".to_owned()));
        }
        vals[count] = v;
        count += 1;
    }
    if count != 12 {
        return Err(NestCraftError::InvalidInput("3MF transform requires 12 values".to_owned()));
    }
    Ok([
        [vals[0], vals[3], vals[6], vals[9]],
        [vals[1], vals[4], vals[7], vals[10]],
        [vals[2], vals[5], vals[8], vals[11]],
    ])
}

fn format_threemf_transform(m: &Transform3x4) -> String {
    format!(
        "{} {} {} {} {} {} {} {} {} {} {} {}",
        m[0][0], m[1][0], m[2][0],
        m[0][1], m[1][1], m[2][1],
        m[0][2], m[1][2], m[2][2],
        m[0][3], m[1][3], m[2][3],
    )
}

fn mul_3x4(a: &Transform3x4, b: &Transform3x4) -> Transform3x4 {
    use rapier3d::glamx::{Affine3A, Vec3};
    let to_aff = |m: &Transform3x4| {
        Affine3A::from_mat3_translation(
            crate::model::linear_mat3(m),
            Vec3::new(m[0][3], m[1][3], m[2][3]),
        )
    };
    let r = to_aff(a) * to_aff(b);
    [
        [r.x_axis.x, r.y_axis.x, r.z_axis.x, r.translation.x],
        [r.x_axis.y, r.y_axis.y, r.z_axis.y, r.translation.y],
        [r.x_axis.z, r.y_axis.z, r.z_axis.z, r.translation.z],
    ]
}

fn build_model_xml(job: &BuildJob, only: Option<&std::collections::HashSet<crate::model::InstanceId>>) -> String {
    let filtered_instances: Vec<_> = job
        .instances
        .iter()
        .filter(|i| only.is_none_or(|s| s.contains(&i.id)))
        .collect();
    let used_parts: Option<std::collections::HashSet<crate::model::PartId>> = only.map(|_| {
        filtered_instances.iter().map(|i| i.part_id).collect()
    });
    let mut xml = String::from(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
         <model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n\
         <resources>\n",
    );
    for part in job
        .parts
        .iter()
        .filter(|p| used_parts.as_ref().is_none_or(|s| s.contains(&p.id)))
    {
        let _ = writeln!(xml, "  <object id=\"{}\" name=\"{}\" type=\"model\">", part.id.0, crate::report::escape_xml(&part.name));
        xml.push_str("    <mesh>\n      <vertices>\n");
        for v in &part.mesh.positions {
            let _ = writeln!(xml, "        <vertex x=\"{}\" y=\"{}\" z=\"{}\"/>", v[0], v[1], v[2]);
        }
        xml.push_str("      </vertices>\n      <triangles>\n");
        for t in &part.mesh.indices {
            let _ = writeln!(xml, "        <triangle v1=\"{}\" v2=\"{}\" v3=\"{}\"/>", t[0], t[1], t[2]);
        }
        xml.push_str("      </triangles>\n    </mesh>\n  </object>\n");
    }
    xml.push_str("</resources>\n<build>\n");
    for inst in filtered_instances {
        let xform = format_threemf_transform(&inst.transform);
        let _ = writeln!(xml, "  <item objectid=\"{}\" transform=\"{}\"/>", inst.part_id.0, xform);
    }
    xml.push_str("</build>\n</model>\n");
    xml
}

const CONTENT_TYPES_XML: &str = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">\n\
  <Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>\n\
  <Default Extension=\"model\" ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/>\n\
</Types>\n";

const ROOT_RELS_XML: &str = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n\
  <Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>\n\
</Relationships>\n";

#[cfg(test)]
#[path = "../tests/io/threemf.rs"]
mod tests;
