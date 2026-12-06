//! `.nestc` project archive reader and writer.
//!
//! Version 2 stores compact human-readable `project.json` metadata alongside
//! separate content-addressed, lossless binary mesh entries (`meshes/<sha256>.nmesh`)
//! inside a Deflate ZIP container. Version 1 inline-JSON archives remain readable.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt::Write as _;
use std::io::{Cursor, Read, Write};
use std::sync::Arc;

use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use zip::write::SimpleFileOptions;
use zip::{CompressionMethod, ZipArchive, ZipWriter};

use crate::model::{
    BedOrigin, BuildJob, GroupId, InstanceId, MachineProfile, NoBuildZone, PartGroup, PartId,
    PartInstance, PartPrototype, PartQuotingParams, RotationConstraint, Transform3x4, TriMesh,
};
use crate::{NestCraftError, Result};

const PROJECT_ENTRY: &str = "project.json";
const NESTC_FORMAT_VERSION: u32 = 2;
const MAX_NESTC_JSON_BYTES: u64 = 64 * 1024 * 1024;
const MAX_NESTC_MESH_BYTES: u64 = 256 * 1024 * 1024;

const NMESH_MAGIC: [u8; 4] = *b"NME1";
const NMESH_VERSION: u16 = 1;
const NMESH_FLAG_POS_SHUFFLED: u16 = 0x0001;
const NMESH_FLAG_IDX_DELTA_VARINT: u16 = 0x0002;
const NMESH_DEFAULT_FLAGS: u16 = NMESH_FLAG_POS_SHUFFLED | NMESH_FLAG_IDX_DELTA_VARINT;
const NMESH_KNOWN_FLAGS: u16 = NMESH_FLAG_POS_SHUFFLED | NMESH_FLAG_IDX_DELTA_VARINT;
const NMESH_HEADER_BYTES: usize = 16;

#[derive(Debug, Serialize, Deserialize)]
struct NestcProject {
    version: u32,
    machine: NestcMachine,
    clearance_mm: f32,
    wall_margin_mm: f32,
    min_z_mm: f32,
    bed_origin: NestcBedOrigin,
    #[serde(default = "default_material_id")]
    material_id: String,
    parts: Vec<NestcPart>,
    groups: Vec<NestcGroup>,
    instances: Vec<NestcInstance>,
    no_build_zone: Option<NestcNoBuildZone>,
}

fn default_material_id() -> String {
    "pa2200".to_owned()
}

#[derive(Debug, Serialize, Deserialize)]
enum NestcMachine {
    FormigaP110,
    FarsoonHT403P,
    Custom { name: String, size_mm: [f32; 3] },
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
enum NestcBedOrigin {
    FrontLeft,
    Center,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
enum NestcRotationConstraint {
    Free,
    ZOnly,
    Fixed,
}

/// Summary geometry metadata stored in `project.json` so browsers/reports can inspect parts
/// without decompressing `.nmesh` geometry blobs.
#[derive(Debug, Clone, Serialize, Deserialize)]
struct NestcMeshMeta {
    vertex_count: u32,
    triangle_count: u32,
    bounds: [[f32; 3]; 2],
    volume_mm3: f64,
    surface_area_mm2: f64,
}

impl NestcMeshMeta {
    fn from_mesh(mesh: &TriMesh) -> Result<Self> {
        let vertex_count = u32::try_from(mesh.positions.len())
            .map_err(|_| NestCraftError::InvalidInput("mesh vertex count exceeds u32".to_owned()))?;
        let triangle_count = u32::try_from(mesh.indices.len())
            .map_err(|_| NestCraftError::InvalidInput("mesh triangle count exceeds u32".to_owned()))?;
        Ok(Self {
            vertex_count,
            triangle_count,
            bounds: mesh.bounds,
            volume_mm3: mesh.volume_mm3,
            surface_area_mm2: mesh.surface_area_mm2,
        })
    }
}

#[derive(Debug, Serialize, Deserialize)]
struct NestcPart {
    id: u32,
    name: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    positions: Vec<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    indices: Vec<[u32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    mesh_ref: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    mesh_meta: Option<NestcMeshMeta>,
    default_constraint: NestcRotationConstraint,
    #[serde(default, skip_serializing_if = "PartQuotingParams::is_empty")]
    quoting: PartQuotingParams,
}

#[derive(Debug, Serialize, Deserialize)]
struct NestcGroup {
    id: u32,
    name: String,
    hidden: bool,
}

#[derive(Debug, Serialize, Deserialize)]
struct NestcInstance {
    id: u32,
    part_id: u32,
    transform: Transform3x4,
    constraint: NestcRotationConstraint,
    locked: bool,
    hidden: bool,
    #[serde(default)]
    transparent: bool,
    #[serde(default)]
    color: Option<[u8; 3]>,
    group_id: Option<u32>,
}

#[derive(Debug, Serialize, Deserialize)]
struct NestcNoBuildZone {
    name: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    positions: Vec<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    indices: Vec<[u32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    mesh_ref: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    mesh_meta: Option<NestcMeshMeta>,
    position: [f32; 3],
    rotation_deg: [f32; 3],
    clearance_mm: f32,
    enabled: bool,
    visible: bool,
    locked: bool,
}

fn to_nestc_constraint(c: RotationConstraint) -> NestcRotationConstraint {
    match c {
        RotationConstraint::Free => NestcRotationConstraint::Free,
        RotationConstraint::ZOnly => NestcRotationConstraint::ZOnly,
        RotationConstraint::Fixed => NestcRotationConstraint::Fixed,
    }
}

fn from_nestc_constraint(c: NestcRotationConstraint) -> RotationConstraint {
    match c {
        NestcRotationConstraint::Free => RotationConstraint::Free,
        NestcRotationConstraint::ZOnly => RotationConstraint::ZOnly,
        NestcRotationConstraint::Fixed => RotationConstraint::Fixed,
    }
}

/// Encode a [`TriMesh`] into a lossless `.nmesh` binary blob using the default filters
/// (byte-lane shuffled IEEE-754 positions + delta zigzag varint triangle indices).
pub fn encode_nmesh(mesh: &TriMesh) -> Result<Vec<u8>> {
    encode_nmesh_with_flags(mesh, NMESH_DEFAULT_FLAGS)
}

fn encode_nmesh_with_flags(mesh: &TriMesh, flags: u16) -> Result<Vec<u8>> {
    if (flags & !NMESH_KNOWN_FLAGS) != 0 {
        return Err(NestCraftError::InvalidInput(format!("unsupported nmesh flags: {flags:#x}")));
    }
    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        return Err(NestCraftError::InvalidInput("cannot encode empty mesh".to_owned()));
    }
    let v_count = u32::try_from(mesh.positions.len())
        .map_err(|_| NestCraftError::InvalidInput("mesh vertex count exceeds u32".to_owned()))?;
    let t_count = u32::try_from(mesh.indices.len())
        .map_err(|_| NestCraftError::InvalidInput("mesh triangle count exceeds u32".to_owned()))?;

    let pos_bytes = mesh.positions.len().saturating_mul(12);
    let idx_est = if (flags & NMESH_FLAG_IDX_DELTA_VARINT) != 0 {
        mesh.indices.len().saturating_mul(6)
    } else {
        mesh.indices.len().saturating_mul(12)
    };
    let mut out = Vec::with_capacity(NMESH_HEADER_BYTES + pos_bytes + idx_est);

    out.extend_from_slice(&NMESH_MAGIC);
    out.extend_from_slice(&NMESH_VERSION.to_le_bytes());
    out.extend_from_slice(&flags.to_le_bytes());
    out.extend_from_slice(&v_count.to_le_bytes());
    out.extend_from_slice(&t_count.to_le_bytes());

    if (flags & NMESH_FLAG_POS_SHUFFLED) != 0 {
        let v = mesh.positions.len();
        let start = out.len();
        out.resize(start + v * 12, 0);
        let region = &mut out[start..];
        let (xs, rest) = region.split_at_mut(v * 4);
        let (ys, zs) = rest.split_at_mut(v * 4);
        let [x0, x1, x2, x3] = split4(xs, v);
        let [y0, y1, y2, y3] = split4(ys, v);
        let [z0, z1, z2, z3] = split4(zs, v);
        for (i, p) in mesh.positions.iter().enumerate() {
            let bx = p[0].to_bits().to_le_bytes();
            let by = p[1].to_bits().to_le_bytes();
            let bz = p[2].to_bits().to_le_bytes();
            x0[i] = bx[0];
            x1[i] = bx[1];
            x2[i] = bx[2];
            x3[i] = bx[3];
            y0[i] = by[0];
            y1[i] = by[1];
            y2[i] = by[2];
            y3[i] = by[3];
            z0[i] = bz[0];
            z1[i] = bz[1];
            z2[i] = bz[2];
            z3[i] = bz[3];
        }
    } else {
        for p in &mesh.positions {
            for c in p {
                out.extend_from_slice(&c.to_bits().to_le_bytes());
            }
        }
    }

    if (flags & NMESH_FLAG_IDX_DELTA_VARINT) != 0 {
        let mut prev: i64 = 0;
        for tri in &mesh.indices {
            for &idx in tri {
                let cur = i64::from(idx);
                let delta = cur - prev;
                let zz = ((delta << 1) ^ (delta >> 63)) as u64;
                write_uvarint(zz, &mut out);
                prev = cur;
            }
        }
    } else {
        for tri in &mesh.indices {
            for &idx in tri {
                out.extend_from_slice(&idx.to_le_bytes());
            }
        }
    }

    Ok(out)
}

/// Split a `4 * v` byte region into four byte planes of length `v`.
fn split4(region: &mut [u8], v: usize) -> [&mut [u8]; 4] {
    let (a, rest) = region.split_at_mut(v);
    let (b, rest) = rest.split_at_mut(v);
    let (c, d) = rest.split_at_mut(v);
    [a, b, c, d]
}

fn write_uvarint(mut v: u64, out: &mut Vec<u8>) {
    loop {
        let byte = (v & 0x7f) as u8;
        v >>= 7;
        if v == 0 {
            out.push(byte);
            break;
        }
        out.push(byte | 0x80);
    }
}

fn read_uvarint(bytes: &[u8], cursor: &mut usize) -> Result<u64> {
    let mut result = 0_u64;
    let mut shift = 0_u32;
    for step in 0..10 {
        let b = *bytes
            .get(*cursor)
            .ok_or_else(|| NestCraftError::InvalidInput("truncated varint in .nmesh".to_owned()))?;
        *cursor += 1;
        if step == 9 && (b & 0xfe) != 0 {
            return Err(NestCraftError::InvalidInput("overflowing varint in .nmesh".to_owned()));
        }
        result |= u64::from(b & 0x7f) << shift;
        if (b & 0x80) == 0 {
            return Ok(result);
        }
        shift += 7;
    }
    Err(NestCraftError::InvalidInput("overlong varint in .nmesh".to_owned()))
}

/// Decode a lossless `.nmesh` binary blob back into a validated [`TriMesh`].
pub fn decode_nmesh(bytes: &[u8]) -> Result<TriMesh> {
    let header = bytes
        .get(..NMESH_HEADER_BYTES)
        .ok_or_else(|| NestCraftError::InvalidInput("truncated .nmesh header".to_owned()))?;
    if header[0..4] != NMESH_MAGIC {
        return Err(NestCraftError::InvalidInput("invalid .nmesh magic".to_owned()));
    }
    let version = u16::from_le_bytes([header[4], header[5]]);
    if version != NMESH_VERSION {
        return Err(NestCraftError::InvalidInput(format!("unsupported .nmesh version {version}")));
    }
    let flags = u16::from_le_bytes([header[6], header[7]]);
    if (flags & !NMESH_KNOWN_FLAGS) != 0 {
        return Err(NestCraftError::InvalidInput(format!("unknown .nmesh flags {flags:#x}")));
    }
    let v_count = u32::from_le_bytes([header[8], header[9], header[10], header[11]]) as usize;
    let t_count = u32::from_le_bytes([header[12], header[13], header[14], header[15]]) as usize;
    if v_count == 0 || t_count == 0 {
        return Err(NestCraftError::InvalidInput(".nmesh has zero vertices or triangles".to_owned()));
    }

    let pos_bytes = v_count
        .checked_mul(12)
        .ok_or_else(|| NestCraftError::InvalidInput(".nmesh vertex count overflow".to_owned()))?;
    let body = bytes
        .get(NMESH_HEADER_BYTES..)
        .ok_or_else(|| NestCraftError::InvalidInput("truncated .nmesh body".to_owned()))?;
    let pos_slice = body
        .get(..pos_bytes)
        .ok_or_else(|| NestCraftError::InvalidInput("truncated .nmesh vertex payload".to_owned()))?;
    let idx_slice = body
        .get(pos_bytes..)
        .ok_or_else(|| NestCraftError::InvalidInput("truncated .nmesh index payload".to_owned()))?;

    if (flags & NMESH_FLAG_IDX_DELTA_VARINT) != 0 {
        let min_idx_bytes = t_count
            .checked_mul(3)
            .ok_or_else(|| NestCraftError::InvalidInput(".nmesh triangle count overflow".to_owned()))?;
        if idx_slice.len() < min_idx_bytes {
            return Err(NestCraftError::InvalidInput("truncated .nmesh varint index payload".to_owned()));
        }
    } else {
        let exact_idx_bytes = t_count
            .checked_mul(12)
            .ok_or_else(|| NestCraftError::InvalidInput(".nmesh triangle count overflow".to_owned()))?;
        if idx_slice.len() != exact_idx_bytes {
            return Err(NestCraftError::InvalidInput("invalid .nmesh raw index payload length".to_owned()));
        }
    }

    let mut positions = Vec::new();
    positions
        .try_reserve_exact(v_count)
        .map_err(|_| NestCraftError::InvalidInput(".nmesh vertex allocation failed".to_owned()))?;
    if (flags & NMESH_FLAG_POS_SHUFFLED) != 0 {
        let axis_stride = v_count * 4;
        let (x_planes, rest) = pos_slice.split_at(axis_stride);
        let (y_planes, z_planes) = rest.split_at(axis_stride);
        let (x0, xr) = x_planes.split_at(v_count);
        let (x1, xr) = xr.split_at(v_count);
        let (x2, x3) = xr.split_at(v_count);
        let (y0, yr) = y_planes.split_at(v_count);
        let (y1, yr) = yr.split_at(v_count);
        let (y2, y3) = yr.split_at(v_count);
        let (z0, zr) = z_planes.split_at(v_count);
        let (z1, zr) = zr.split_at(v_count);
        let (z2, z3) = zr.split_at(v_count);
        for i in 0..v_count {
            let x = f32::from_le_bytes([x0[i], x1[i], x2[i], x3[i]]);
            let y = f32::from_le_bytes([y0[i], y1[i], y2[i], y3[i]]);
            let z = f32::from_le_bytes([z0[i], z1[i], z2[i], z3[i]]);
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                return Err(NestCraftError::InvalidInput(".nmesh contains non-finite vertex".to_owned()));
            }
            positions.push([x, y, z]);
        }
    } else {
        for chunk in pos_slice.as_chunks::<12>().0 {
            let x = f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
            let y = f32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]);
            let z = f32::from_le_bytes([chunk[8], chunk[9], chunk[10], chunk[11]]);
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                return Err(NestCraftError::InvalidInput(".nmesh contains non-finite vertex".to_owned()));
            }
            positions.push([x, y, z]);
        }
    }

    let mut indices = Vec::new();
    indices
        .try_reserve_exact(t_count)
        .map_err(|_| NestCraftError::InvalidInput(".nmesh index allocation failed".to_owned()))?;
    let v_limit = i64::from(
        u32::try_from(v_count)
            .map_err(|_| NestCraftError::InvalidInput(".nmesh vertex count exceeds u32".to_owned()))?,
    );
    if (flags & NMESH_FLAG_IDX_DELTA_VARINT) != 0 {
        let mut cursor = 0_usize;
        let mut prev: i64 = 0;
        for _ in 0..t_count {
            let mut tri = [0_u32; 3];
            for slot in &mut tri {
                let zz = read_uvarint(idx_slice, &mut cursor)?;
                let delta = ((zz >> 1) as i64) ^ -((zz & 1) as i64);
                let cur = prev
                    .checked_add(delta)
                    .ok_or_else(|| NestCraftError::InvalidInput(".nmesh index delta overflow".to_owned()))?;
                if cur < 0 || cur >= v_limit {
                    return Err(NestCraftError::InvalidInput(".nmesh triangle index out of range".to_owned()));
                }
                *slot = u32::try_from(cur)
                    .map_err(|_| NestCraftError::InvalidInput(".nmesh index conversion error".to_owned()))?;
                prev = cur;
            }
            indices.push(tri);
        }
        if cursor != idx_slice.len() {
            return Err(NestCraftError::InvalidInput("trailing bytes in .nmesh index stream".to_owned()));
        }
    } else {
        for chunk in idx_slice.as_chunks::<12>().0 {
            let i0 = u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
            let i1 = u32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]);
            let i2 = u32::from_le_bytes([chunk[8], chunk[9], chunk[10], chunk[11]]);
            if (i0 as usize) >= v_count || (i1 as usize) >= v_count || (i2 as usize) >= v_count {
                return Err(NestCraftError::InvalidInput(".nmesh raw triangle index out of range".to_owned()));
            }
            indices.push([i0, i1, i2]);
        }
    }

    TriMesh::from_indexed(positions, indices)
}

fn sha256_hex(bytes: &[u8]) -> String {
    let digest = Sha256::digest(bytes);
    let mut hex = String::with_capacity(64);
    for b in digest {
        let _ = write!(hex, "{b:02x}");
    }
    hex
}

fn validate_mesh_ref(path: &str) -> Result<()> {
    if !path.starts_with("meshes/")
        || !path.ends_with(".nmesh")
        || path.contains("..")
        || path.contains('\\')
    {
        return Err(NestCraftError::InvalidInput(format!("invalid .nestc mesh_ref '{path}'")));
    }
    Ok(())
}

/// Serialize a [`BuildJob`] into a compressed `.nestc` v2 project archive.
pub fn write_nestc(job: &BuildJob) -> Result<Vec<u8>> {
    write_nestc_with_progress(job, None)
}

/// Serialize a [`BuildJob`] into a compressed `.nestc` v2 project archive, reporting `(done, total, stage)`.
pub fn write_nestc_with_progress(
    job: &BuildJob,
    progress: Option<&dyn Fn(usize, usize, &str)>,
) -> Result<Vec<u8>> {
    const TOTAL: usize = 1000;
    if let Some(cb) = progress {
        cb(0, TOTAL, "Preparing parts...");
    }

    let referenced_parts: HashSet<PartId> = job.instances.iter().map(|i| i.part_id).collect();
    let active_parts: Vec<&PartPrototype> = job
        .parts
        .iter()
        .filter(|p| referenced_parts.contains(&p.id))
        .collect();

    // Collect unique Arc<TriMesh> pointers to avoid encoding shared meshes twice.
    let mut unique_meshes: Vec<(usize, Arc<TriMesh>)> = Vec::new();
    let mut seen_ptrs: HashSet<usize> = HashSet::new();
    for p in &active_parts {
        let ptr = Arc::as_ptr(&p.mesh) as usize;
        if seen_ptrs.insert(ptr) {
            unique_meshes.push((ptr, Arc::clone(&p.mesh)));
        }
    }
    if let Some(z) = &job.no_build_zone {
        let ptr = Arc::as_ptr(&z.mesh) as usize;
        if seen_ptrs.insert(ptr) {
            unique_meshes.push((ptr, Arc::clone(&z.mesh)));
        }
    }

    if let Some(cb) = progress {
        cb(150, TOTAL, "Encoding binary meshes...");
    }

    let encoded_items: Vec<(usize, String, Vec<u8>)> = encode_unique_meshes(&unique_meshes)?;
    let mut ptr_to_ref: HashMap<usize, String> = HashMap::with_capacity(encoded_items.len());
    let mut blobs_by_ref: BTreeMap<String, Vec<u8>> = BTreeMap::new();
    for (ptr, mesh_ref, blob) in encoded_items {
        ptr_to_ref.insert(ptr, mesh_ref.clone());
        blobs_by_ref.entry(mesh_ref).or_insert(blob);
    }

    if let Some(cb) = progress {
        cb(300, TOTAL, "Serializing project metadata...");
    }

    let machine = match &job.machine {
        MachineProfile::FormigaP110 => NestcMachine::FormigaP110,
        MachineProfile::FarsoonHT403P => NestcMachine::FarsoonHT403P,
        MachineProfile::Custom { name, size_mm } => NestcMachine::Custom {
            name: name.clone(),
            size_mm: *size_mm,
        },
    };
    let bed_origin = match job.bed_origin {
        BedOrigin::FrontLeft => NestcBedOrigin::FrontLeft,
        BedOrigin::Center => NestcBedOrigin::Center,
    };

    let mut parts = Vec::with_capacity(active_parts.len());
    for p in active_parts {
        let ptr = Arc::as_ptr(&p.mesh) as usize;
        let mesh_ref = ptr_to_ref
            .get(&ptr)
            .cloned()
            .ok_or_else(|| NestCraftError::InvalidInput("missing encoded mesh ref".to_owned()))?;
        parts.push(NestcPart {
            id: p.id.0,
            name: p.name.clone(),
            positions: Vec::new(),
            indices: Vec::new(),
            mesh_ref: Some(mesh_ref),
            mesh_meta: Some(NestcMeshMeta::from_mesh(&p.mesh)?),
            default_constraint: to_nestc_constraint(p.default_constraint),
            quoting: p.quoting.clone(),
        });
    }
    let groups = job
        .groups
        .iter()
        .map(|g| NestcGroup {
            id: g.id.0,
            name: g.name.clone(),
            hidden: g.hidden,
        })
        .collect();
    let instances = job
        .instances
        .iter()
        .map(|i| NestcInstance {
            id: i.id.0,
            part_id: i.part_id.0,
            transform: i.transform,
            constraint: to_nestc_constraint(i.constraint),
            locked: i.locked,
            hidden: i.hidden,
            transparent: i.transparent,
            color: i.color,
            group_id: i.group_id.map(|g| g.0),
        })
        .collect();
    let no_build_zone = match &job.no_build_zone {
        Some(z) => {
            let ptr = Arc::as_ptr(&z.mesh) as usize;
            let mesh_ref = ptr_to_ref
                .get(&ptr)
                .cloned()
                .ok_or_else(|| NestCraftError::InvalidInput("missing encoded NBZ mesh ref".to_owned()))?;
            Some(NestcNoBuildZone {
                name: z.name.clone(),
                positions: Vec::new(),
                indices: Vec::new(),
                mesh_ref: Some(mesh_ref),
                mesh_meta: Some(NestcMeshMeta::from_mesh(&z.mesh)?),
                position: z.position,
                rotation_deg: z.rotation_deg,
                clearance_mm: z.clearance_mm,
                enabled: z.enabled,
                visible: z.visible,
                locked: z.locked,
            })
        }
        None => None,
    };

    let project = NestcProject {
        version: NESTC_FORMAT_VERSION,
        machine,
        clearance_mm: job.clearance_mm,
        wall_margin_mm: job.wall_margin_mm,
        min_z_mm: job.min_z_mm,
        bed_origin,
        material_id: job.material_id.clone(),
        parts,
        groups,
        instances,
        no_build_zone,
    };

    let json = serde_json::to_vec(&project)
        .map_err(|e| NestCraftError::InvalidInput(format!("failed to serialize .nestc project: {e}")))?;

    if let Some(cb) = progress {
        cb(450, TOTAL, "Compressing archive...");
    }

    let total_bytes: usize = json.len() + blobs_by_ref.values().map(Vec::len).sum::<usize>();
    let total_bytes = total_bytes.max(1);
    let mut written = 0usize;

    let mut out = Cursor::new(Vec::new());
    {
        let mut zip = ZipWriter::new(&mut out);
        let opts = SimpleFileOptions::default()
            .compression_method(CompressionMethod::Deflated)
            .compression_level(Some(3));

        write_zip_entry_chunked(
            &mut zip,
            PROJECT_ENTRY,
            &json,
            opts,
            &mut written,
            total_bytes,
            progress,
        )?;
        for (mesh_ref, blob) in &blobs_by_ref {
            write_zip_entry_chunked(
                &mut zip,
                mesh_ref,
                blob,
                opts,
                &mut written,
                total_bytes,
                progress,
            )?;
        }

        zip.finish()
            .map_err(|e| NestCraftError::InvalidInput(format!("failed to finalize .nestc archive: {e}")))?;
    }
    if let Some(cb) = progress {
        cb(950, TOTAL, "Finalizing archive...");
    }
    Ok(out.into_inner())
}

fn encode_unique_meshes(unique_meshes: &[(usize, Arc<TriMesh>)]) -> Result<Vec<(usize, String, Vec<u8>)>> {
    unique_meshes
        .par_iter()
        .map(|(ptr, mesh)| {
            let blob = encode_nmesh(mesh)?;
            let mesh_ref = format!("meshes/{}.nmesh", sha256_hex(&blob));
            Ok((*ptr, mesh_ref, blob))
        })
        .collect()
}

fn write_zip_entry_chunked(
    zip: &mut ZipWriter<&mut Cursor<Vec<u8>>>,
    entry_name: &str,
    data: &[u8],
    opts: SimpleFileOptions,
    written: &mut usize,
    total_bytes: usize,
    progress: Option<&dyn Fn(usize, usize, &str)>,
) -> Result<()> {
    zip.start_file(entry_name, opts)
        .map_err(|e| NestCraftError::InvalidInput(format!("failed to write .nestc archive entry {entry_name}: {e}")))?;
    for chunk in data.chunks(64 * 1024) {
        zip.write_all(chunk)
            .map_err(|e| NestCraftError::InvalidInput(format!("failed to write .nestc payload: {e}")))?;
        *written += chunk.len();
        if let Some(cb) = progress {
            let pct = 450 + ((*written * 500) / total_bytes).min(500);
            cb(pct, 1000, "Compressing archive...");
        }
    }
    Ok(())
}

fn read_zip_entry_capped<R: Read>(reader: R, max_bytes: u64, label: &str) -> Result<Vec<u8>> {
    let mut buf = Vec::new();
    reader
        .take(max_bytes + 1)
        .read_to_end(&mut buf)
        .map_err(|e| NestCraftError::InvalidInput(format!("failed to read {label}: {e}")))?;
    if (buf.len() as u64) > max_bytes {
        return Err(NestCraftError::InvalidInput(format!(
            "{label} exceeds size limit ({max_bytes} bytes)"
        )));
    }
    Ok(buf)
}

/// Deserialize a `.nestc` project archive (v1 inline JSON or v2 hybrid binary) into a [`BuildJob`].
pub fn read_nestc(bytes: &[u8]) -> Result<BuildJob> {
    let mut archive = ZipArchive::new(Cursor::new(bytes))
        .map_err(|e| NestCraftError::InvalidInput(format!("invalid .nestc archive: {e}")))?;
    let mut entry = archive
        .by_name(PROJECT_ENTRY)
        .map_err(|e| NestCraftError::InvalidInput(format!("missing {PROJECT_ENTRY} in .nestc: {e}")))?;
    let json = read_zip_entry_capped(&mut entry, MAX_NESTC_JSON_BYTES, ".nestc project payload")?;
    drop(entry);

    let project: NestcProject = serde_json::from_slice(&json)
        .map_err(|e| NestCraftError::InvalidInput(format!("invalid .nestc project JSON: {e}")))?;
    if project.version == 0 || project.version > NESTC_FORMAT_VERSION {
        return Err(NestCraftError::InvalidInput(format!(
            "unsupported .nestc version {}",
            project.version
        )));
    }
    if !project.clearance_mm.is_finite()
        || project.clearance_mm < 0.0
        || !project.wall_margin_mm.is_finite()
        || project.wall_margin_mm < 0.0
        || !project.min_z_mm.is_finite()
    {
        return Err(NestCraftError::InvalidInput(
            "invalid non-finite or negative chamber parameter in .nestc".to_owned(),
        ));
    }

    let mut unique_refs_set: HashSet<String> = HashSet::new();
    for p in &project.parts {
        if let Some(ref path) = p.mesh_ref {
            validate_mesh_ref(path)?;
            unique_refs_set.insert(path.clone());
        }
    }
    if let Some(ref z) = project.no_build_zone
        && let Some(ref path) = z.mesh_ref
    {
        validate_mesh_ref(path)?;
        unique_refs_set.insert(path.clone());
    }
    let unique_refs: Vec<String> = unique_refs_set.into_iter().collect();
    let decoded_meshes = decode_unique_mesh_refs(bytes, &mut archive, &unique_refs)?;

    let machine = match project.machine {
        NestcMachine::FormigaP110 => MachineProfile::FormigaP110,
        NestcMachine::FarsoonHT403P => MachineProfile::FarsoonHT403P,
        NestcMachine::Custom { name, size_mm } => {
            if !size_mm.iter().all(|v| v.is_finite() && *v > 0.0) {
                return Err(NestCraftError::InvalidInput(
                    "invalid custom machine dimensions in .nestc".to_owned(),
                ));
            }
            MachineProfile::custom(name, size_mm)
        }
    };
    let mut job = BuildJob::new(machine);
    job.clearance_mm = project.clearance_mm;
    job.wall_margin_mm = project.wall_margin_mm;
    job.min_z_mm = project.min_z_mm;
    job.bed_origin = match project.bed_origin {
        NestcBedOrigin::FrontLeft => BedOrigin::FrontLeft,
        NestcBedOrigin::Center => BedOrigin::Center,
    };
    job.material_id = project.material_id;

    let mut max_part_id = 0_u32;
    let mut part_ids = HashSet::with_capacity(project.parts.len());
    for p in project.parts {
        max_part_id = max_part_id.max(p.id);
        let mesh = match p.mesh_ref {
            Some(ref path) => decoded_meshes
                .get(path)
                .cloned()
                .ok_or_else(|| NestCraftError::InvalidInput(format!("missing decoded mesh '{path}'")))?,
            None => Arc::new(TriMesh::from_indexed(p.positions, p.indices)?),
        };
        let pid = PartId(p.id);
        part_ids.insert(pid).then_some(()).ok_or_else(|| {
            NestCraftError::InvalidInput(format!("duplicate part id {} in .nestc", p.id))
        })?;
        job.parts.push(PartPrototype {
            id: pid,
            name: p.name,
            mesh,
            default_constraint: from_nestc_constraint(p.default_constraint),
            quoting: p.quoting,
        });
    }

    let mut max_group_id = 0_u32;
    let mut group_ids = HashSet::with_capacity(project.groups.len());
    for g in project.groups {
        max_group_id = max_group_id.max(g.id);
        let gid = GroupId(g.id);
        if !group_ids.insert(gid) {
            return Err(NestCraftError::InvalidInput(format!("duplicate group id {} in .nestc", g.id)));
        }
        job.groups.push(PartGroup {
            id: gid,
            name: g.name,
            hidden: g.hidden,
        });
    }

    let mut max_inst_id = 0_u32;
    let mut inst_ids = HashSet::with_capacity(project.instances.len());
    for i in project.instances {
        if !inst_ids.insert(i.id) {
            return Err(NestCraftError::InvalidInput(format!("duplicate instance id {} in .nestc", i.id)));
        }
        max_inst_id = max_inst_id.max(i.id);
        let pid = PartId(i.part_id);
        if !part_ids.contains(&pid) {
            return Err(NestCraftError::InvalidInput(format!(
                "instance {} references unknown part {}",
                i.id, i.part_id
            )));
        }
        if !i.transform.iter().flat_map(|row| row.iter()).all(|v| v.is_finite()) {
            return Err(NestCraftError::InvalidInput(format!(
                "instance {} has non-finite transform in .nestc",
                i.id
            )));
        }
        job.instances.push(PartInstance {
            id: InstanceId(i.id),
            part_id: pid,
            transform: i.transform,
            constraint: from_nestc_constraint(i.constraint),
            locked: i.locked,
            hidden: i.hidden,
            transparent: i.transparent,
            color: i.color,
            group_id: i.group_id.map(GroupId).filter(|gid| group_ids.contains(gid)),
        });
    }

    if let Some(z) = project.no_build_zone {
        if !z.position.iter().all(|v| v.is_finite())
            || !z.rotation_deg.iter().all(|v| v.is_finite())
            || !z.clearance_mm.is_finite()
            || z.clearance_mm < 0.0
        {
            return Err(NestCraftError::InvalidInput(
                "invalid no-build zone parameters in .nestc".to_owned(),
            ));
        }
        let mesh = match z.mesh_ref {
            Some(ref path) => decoded_meshes
                .get(path)
                .cloned()
                .ok_or_else(|| NestCraftError::InvalidInput(format!("missing decoded NBZ mesh '{path}'")))?,
            None => Arc::new(TriMesh::from_indexed(z.positions, z.indices)?),
        };
        job.no_build_zone = Some(NoBuildZone {
            name: z.name,
            mesh,
            position: z.position,
            rotation_deg: z.rotation_deg,
            clearance_mm: z.clearance_mm,
            enabled: z.enabled,
            visible: z.visible,
            locked: z.locked,
        });
    }

    job.next_part_id = max_part_id.saturating_add(1).max(1);
    job.next_instance_id = max_inst_id.saturating_add(1).max(1);
    job.next_group_id = max_group_id.saturating_add(1).max(1);
    Ok(job)
}

fn read_and_decode_mesh_entry(archive: &mut ZipArchive<Cursor<&[u8]>>, path: &str) -> Result<Arc<TriMesh>> {
    let mut entry = archive
        .by_name(path)
        .map_err(|e| NestCraftError::InvalidInput(format!("missing mesh entry '{path}' in .nestc: {e}")))?;
    let buf = read_zip_entry_capped(&mut entry, MAX_NESTC_MESH_BYTES, &format!("mesh entry '{path}'"))?;
    Ok(Arc::new(decode_nmesh(&buf)?))
}

fn decode_unique_mesh_refs(
    bytes: &[u8],
    archive: &mut ZipArchive<Cursor<&[u8]>>,
    unique_refs: &[String],
) -> Result<HashMap<String, Arc<TriMesh>>> {
    if unique_refs.is_empty() {
        return Ok(HashMap::new());
    }
    if unique_refs.len() == 1 {
        let path = &unique_refs[0];
        let mesh = read_and_decode_mesh_entry(archive, path)?;
        let mut map = HashMap::with_capacity(1);
        map.insert(path.clone(), mesh);
        return Ok(map);
    }

    let pairs: Vec<(String, Arc<TriMesh>)> = unique_refs
        .par_iter()
        .map_init(
            || ZipArchive::new(Cursor::new(bytes)),
            |local_archive, path| {
                let local_archive = local_archive
                    .as_mut()
                    .map_err(|e| NestCraftError::InvalidInput(format!("invalid .nestc archive: {e}")))?;
                let mesh = read_and_decode_mesh_entry(local_archive, path)?;
                Ok((path.clone(), mesh))
            },
        )
        .collect::<Result<_>>()?;
    Ok(pairs.into_iter().collect())
}

#[cfg(test)]
#[path = "../tests/io/nestc.rs"]
mod tests;
