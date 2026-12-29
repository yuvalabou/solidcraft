//! Core NestCraft data model: triangle meshes, machine profiles, part instances, and build jobs.

use std::collections::HashSet;
use std::sync::Arc;

use serde::{Deserialize, Serialize};

use crate::studio::ProcessStudio;
use crate::{NestCraftError, Result};

/// Clamp `v` into `[lo, hi]`, returning `default` if `v` is non-finite (`NaN` or `±inf`).
pub(crate) fn clamp_finite(v: f32, default: f32, lo: f32, hi: f32) -> f32 {
    if v.is_finite() { v.clamp(lo, hi) } else { default }
}

/// Axis-aligned bounding box `[min, max]` in millimetres.
pub type Aabb = [[f32; 3]; 2];

/// Row-major 3x4 rigid/affine transform matrix (`[row][col]`).
pub type Transform3x4 = [[f32; 4]; 3];

/// Identity 3x4 transform.
pub const IDENTITY_TRANSFORM: Transform3x4 = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
];

/// Unique identifier for a part prototype in a [`BuildJob`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PartId(pub u32);

/// Unique identifier for a placed part instance in a [`BuildJob`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct InstanceId(pub u32);

/// Summary of a Sinterbox group: its cage instance ID and enclosed part count.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SinterboxGroupSummary {
    pub cage_instance_id: InstanceId,
    pub enclosed_count: usize,
}

/// Which placed instances receive a replacement mesh in [`BuildJob::replace_part_geometry`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ReplaceScope {
    /// Update the prototype in place for every instance referencing it.
    AllInstances,
    /// Replace only the listed instances; forks a new prototype if sibling instances remain.
    Instances(Vec<InstanceId>),
}

/// Local-space alignment applied when substituting a revised mesh for an existing part.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum ReplaceAlignment {
    /// Keep raw local coordinates 1:1 (default for exports sharing the same CAD origin).
    #[default]
    OriginToOrigin,
    /// Translate the replacement mesh so its local bounding-box center matches the old mesh.
    BBoxCenter,
    /// Explicit local-space relative transform (`new_local -> old_local`), e.g. from Compare Studio.
    RelativeTransform(Transform3x4),
}

/// Options for [`BuildJob::replace_part_geometry`].
#[derive(Debug, Clone)]
pub struct ReplacePartOptions {
    /// Which instances of the source prototype are updated.
    pub scope: ReplaceScope,
    /// Local-space alignment applied relative to the old mesh.
    pub alignment: ReplaceAlignment,
    /// Optional replacement prototype name (`None` or blank preserves the existing name).
    pub new_name: Option<String>,
}

/// Outcome summary returned by [`BuildJob::replace_part_geometry`].
#[derive(Debug, Clone)]
pub struct ReplacePartResult {
    /// Target prototype ID (original when updated in place, or newly forked ID for partial replacement).
    pub part_id: PartId,
    /// Every instance ID updated to the replacement mesh.
    pub replaced_instance_ids: Vec<InstanceId>,
    /// `true` when a new prototype was created because other instances kept the original mesh.
    pub forked_prototype: bool,
    /// Replaced instances lying outside the build envelope / wall margin.
    pub out_of_bounds_ids: Vec<InstanceId>,
    /// Replaced instances extending below `min_z_mm`.
    pub below_floor_ids: Vec<InstanceId>,
    /// Replaced instances intersecting an active No-Build Zone.
    pub in_nbz_ids: Vec<InstanceId>,
}

/// Unique identifier for a hierarchical project tree group in a [`BuildJob`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct GroupId(pub u32);

/// Named group organizing part instances in the project tree.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PartGroup {
    /// Group identifier.
    pub id: GroupId,
    /// Display name.
    pub name: String,
    /// Whether all instances in this group are hidden from the viewport.
    pub hidden: bool,
}

/// Per-part orientation constraint for nesting.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum RotationConstraint {
    /// Any 3D orientation is allowed.
    #[default]
    Free,
    /// Only rotation around the Z (build) axis is allowed (preserves XY strength / surface finish).
    ZOnly,
    /// Orientation is locked.
    Fixed,
}

/// Where world `(0, 0, 0)` sits on the machine bed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum BedOrigin {
    /// `(0, 0, 0)` is at the front-left corner (`X in [0, W]`, `Y in [0, D]`).
    #[default]
    FrontLeft,
    /// `(0, 0, 0)` is at the bed center (`X in [-W/2, W/2]`, `Y in [-D/2, D/2]`).
    Center,
}

/// Target machine build-volume profile.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum MachineProfile {
    /// EOS Formiga P110 (`200 x 250 x 330 mm`).
    FormigaP110,
    /// Farsoon HT403P (`400 x 400 x 450 mm`).
    FarsoonHT403P,
    /// Custom rectangular build volume in millimetres.
    Custom { name: String, size_mm: [f32; 3] },
}

impl MachineProfile {
    /// Human-readable machine name.
    pub fn name(&self) -> &str {
        match self {
            Self::FormigaP110 => "EOS Formiga P110",
            Self::FarsoonHT403P => "Farsoon HT403P",
            Self::Custom { name, .. } => name.as_str(),
        }
    }

    /// Build envelope dimensions `[width_x, depth_y, height_z]` in millimetres.
    pub fn size_mm(&self) -> [f32; 3] {
        match self {
            Self::FormigaP110 => [200.0, 250.0, 330.0],
            Self::FarsoonHT403P => [400.0, 400.0, 450.0],
            Self::Custom { size_mm, .. } => *size_mm,
        }
    }

    /// Total build-chamber volume in cubic millimetres.
    pub fn volume_mm3(&self) -> f64 {
        let [x, y, z] = self.size_mm();
        f64::from(x) * f64::from(y) * f64::from(z)
    }

    /// Return `true` when this profile represents a Farsoon build platform.
    pub fn is_farsoon(&self) -> bool {
        matches!(self, Self::FarsoonHT403P)
            || matches!(self, Self::Custom { name, .. } if name.to_ascii_lowercase().contains("farsoon"))
    }

    /// Construct a validated custom machine profile with dimensions clamped to at least `10 mm`.
    pub fn custom(name: impl Into<String>, size_mm: [f32; 3]) -> Self {
        let raw_name = name.into();
        let trimmed = raw_name.trim();
        let clean_name = if trimmed.is_empty() {
            "Custom Chamber".to_owned()
        } else {
            trimmed.to_owned()
        };
        let clamped = [
            clamp_finite(size_mm[0], 200.0, 10.0, 2000.0),
            clamp_finite(size_mm[1], 200.0, 10.0, 2000.0),
            clamp_finite(size_mm[2], 200.0, 10.0, 2000.0),
        ];
        Self::Custom {
            name: clean_name,
            size_mm: clamped,
        }
    }
}

/// Thread-safe bounded cache of tight rotated AABBs (before translation) keyed by normalized 3×3 matrix bits.
#[derive(Default)]
struct RotBoundsCache(std::sync::Mutex<Vec<([u32; 9], Aabb)>>);

impl std::fmt::Debug for RotBoundsCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RotBoundsCache").finish_non_exhaustive()
    }
}

impl Clone for RotBoundsCache {
    fn clone(&self) -> Self {
        Self::default()
    }
}

fn is_axis_aligned_linear(m: &Transform3x4) -> bool {
    (0..3).all(|r| m[r][..3].iter().filter(|v| v.abs() <= 1e-7).count() >= 2)
}

fn rotation_cache_key(m: &Transform3x4) -> [u32; 9] {
    let norm = |v: f32| if v == 0.0 { 0.0_f32.to_bits() } else { v.to_bits() };
    [
        norm(m[0][0]),
        norm(m[0][1]),
        norm(m[0][2]),
        norm(m[1][0]),
        norm(m[1][1]),
        norm(m[1][2]),
        norm(m[2][0]),
        norm(m[2][1]),
        norm(m[2][2]),
    ]
}

/// Pure-Rust indexed triangle mesh in part-local coordinates (millimetres).
#[derive(Debug, Clone)]
pub struct TriMesh {
    /// Vertex positions `(x, y, z)`.
    pub positions: Vec<[f32; 3]>,
    /// Triangle vertex indices.
    pub indices: Vec<[u32; 3]>,
    /// Unit face normals (one per triangle).
    pub tri_normals: Vec<[f32; 3]>,
    /// Local axis-aligned bounding box `[min, max]`.
    pub bounds: Aabb,
    /// Signed mesh volume in cubic millimetres (positive for outward-wound closed meshes).
    pub volume_mm3: f64,
    /// Total triangle surface area in square millimetres.
    pub surface_area_mm2: f64,
    rot_bounds_cache: RotBoundsCache,
}

impl TriMesh {
    /// Construct a [`TriMesh`] from positions and triangle indices, validating finiteness and bounds.
    pub fn from_indexed(positions: Vec<[f32; 3]>, indices: Vec<[u32; 3]>) -> Result<Self> {
        if positions.is_empty() || indices.is_empty() {
            return Err(NestCraftError::InvalidInput("mesh has no triangles".to_owned()));
        }

        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        for p in &positions {
            if !p.iter().all(|v| v.is_finite()) {
                return Err(NestCraftError::InvalidInput("mesh contains non-finite vertex coordinate".to_owned()));
            }
            for k in 0..3 {
                min[k] = min[k].min(p[k]);
                max[k] = max[k].max(p[k]);
            }
        }

        let n_verts = positions.len();
        let mut tri_normals = Vec::with_capacity(indices.len());
        let mut signed_vol6 = 0.0_f64;
        let mut surface_area_mm2 = 0.0_f64;

        for tri in &indices {
            let [i0, i1, i2] = *tri;
            if i0 as usize >= n_verts || i1 as usize >= n_verts || i2 as usize >= n_verts {
                return Err(NestCraftError::InvalidInput("triangle index out of range".to_owned()));
            }
            let a = positions[i0 as usize];
            let b = positions[i1 as usize];
            let c = positions[i2 as usize];
            tri_normals.push(compute_face_normal(a, b, c));
            signed_vol6 += signed_tetra_vol6(a, b, c);
            surface_area_mm2 += triangle_area(a, b, c);
        }

        Ok(Self {
            positions,
            indices,
            tri_normals,
            bounds: [min, max],
            volume_mm3: (signed_vol6 / 6.0).abs(),
            surface_area_mm2,
            rot_bounds_cache: RotBoundsCache::default(),
        })
    }

    /// Bounding box dimensions `[dx, dy, dz]` in millimetres.
    pub fn dimensions(&self) -> [f32; 3] {
        [
            self.bounds[1][0] - self.bounds[0][0],
            self.bounds[1][1] - self.bounds[0][1],
            self.bounds[1][2] - self.bounds[0][2],
        ]
    }

    /// Compute the exact tight world-space AABB of this mesh under transform `m`.
    pub fn world_bounds(&self, m: &Transform3x4) -> Aabb {
        if self.positions.is_empty() || is_axis_aligned_linear(m) {
            return transform_aabb(self.bounds, m);
        }

        let key = rotation_cache_key(m);
        if let Ok(guard) = self.rot_bounds_cache.0.lock()
            && let Some((_, cached)) = guard.iter().find(|(k, _)| *k == key)
        {
            let rot_aabb = *cached;
            drop(guard);
            return translate_aabb(rot_aabb, [m[0][3], m[1][3], m[2][3]]);
        }

        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        for p in &self.positions {
            let rx = m[0][0] * p[0] + m[0][1] * p[1] + m[0][2] * p[2];
            let ry = m[1][0] * p[0] + m[1][1] * p[1] + m[1][2] * p[2];
            let rz = m[2][0] * p[0] + m[2][1] * p[1] + m[2][2] * p[2];
            min[0] = min[0].min(rx);
            min[1] = min[1].min(ry);
            min[2] = min[2].min(rz);
            max[0] = max[0].max(rx);
            max[1] = max[1].max(ry);
            max[2] = max[2].max(rz);
        }
        let rot_aabb = [min, max];

        if let Ok(mut guard) = self.rot_bounds_cache.0.lock()
            && !guard.iter().any(|(k, _)| *k == key)
        {
            if guard.len() >= 32 {
                guard.remove(0);
            }
            guard.push((key, rot_aabb));
        }

        translate_aabb(rot_aabb, [m[0][3], m[1][3], m[2][3]])
    }

    /// Return a new [`TriMesh`] with all vertices transformed into world coordinates by `m`.
    ///
    /// Preserves outward triangle winding when `m` has negative determinant (mirror).
    pub fn transformed(&self, m: &Transform3x4) -> Result<Self> {
        let positions: Vec<[f32; 3]> = self
            .positions
            .iter()
            .map(|&p| transform_point(m, p))
            .collect();
        let det = linear_mat3(m).determinant();
        let indices = if det < 0.0 {
            self.indices.iter().map(|&[a, b, c]| [a, c, b]).collect()
        } else {
            self.indices.clone()
        };
        Self::from_indexed(positions, indices)
    }
}

fn translate_aabb(aabb: Aabb, t: [f32; 3]) -> Aabb {
    [
        [aabb[0][0] + t[0], aabb[0][1] + t[1], aabb[0][2] + t[2]],
        [aabb[1][0] + t[0], aabb[1][1] + t[1], aabb[1][2] + t[2]],
    ]
}

/// Return `true` when `a` and `b` have identical vertex bit patterns and triangle index lists.
pub fn meshes_bit_equal(a: &TriMesh, b: &TriMesh) -> bool {
    a.positions.len() == b.positions.len()
        && a.indices.len() == b.indices.len()
        && a.positions.iter().zip(&b.positions).all(|(pa, pb)| {
            pa[0].to_bits() == pb[0].to_bits()
                && pa[1].to_bits() == pb[1].to_bits()
                && pa[2].to_bits() == pb[2].to_bits()
        })
        && a.indices == b.indices
}

pub(crate) fn compute_face_normal(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> [f32; 3] {
    use rapier3d::glamx::Vec3;
    let n = (Vec3::from(b) - Vec3::from(a)).cross(Vec3::from(c) - Vec3::from(a));
    let len = n.length();
    if len > 1e-12 {
        (n / len).into()
    } else {
        [0.0, 0.0, 1.0]
    }
}

pub(crate) fn tri_unit_normal_f64(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> Option<[f64; 3]> {
    use rapier3d::glamx::DVec3;
    let a = DVec3::new(a[0] as f64, a[1] as f64, a[2] as f64);
    let b = DVec3::new(b[0] as f64, b[1] as f64, b[2] as f64);
    let c = DVec3::new(c[0] as f64, c[1] as f64, c[2] as f64);
    let n = (b - a).cross(c - a);
    let len = n.length();
    (len > 1e-18).then(|| (n / len).into())
}

pub(crate) fn signed_tetra_vol6(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> f64 {
    use rapier3d::glamx::DVec3;
    let a = DVec3::new(a[0] as f64, a[1] as f64, a[2] as f64);
    let b = DVec3::new(b[0] as f64, b[1] as f64, b[2] as f64);
    let c = DVec3::new(c[0] as f64, c[1] as f64, c[2] as f64);
    a.dot(b.cross(c))
}

pub(crate) fn triangle_area(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> f64 {
    use rapier3d::glamx::DVec3;
    let a = DVec3::new(a[0] as f64, a[1] as f64, a[2] as f64);
    let b = DVec3::new(b[0] as f64, b[1] as f64, b[2] as f64);
    let c = DVec3::new(c[0] as f64, c[1] as f64, c[2] as f64);
    0.5 * (b - a).cross(c - a).length()
}

/// Built-in heat-set threaded insert catalog entry (from `quoting_editor/data/inserts_catalog.js`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThreadedInsertCatalogEntry {
    /// Stable catalog identifier (e.g. `"m3"`, `"unc_1_4_20"`).
    pub id: &'static str,
    /// Short thread label (e.g. `"M3"`, `"1/4\"-20 UNC"`).
    pub thread: &'static str,
    /// Human-readable display name.
    pub name: &'static str,
    /// Hardware unit cost in default currency (ILS).
    pub unit_hw_cost: f64,
    /// Heat-staking labor cost per insert in default currency (ILS).
    pub unit_labor_cost: f64,
}

/// Built-in Metric ISO, Imperial UNC/UNF, and Custom heat-set insert catalog.
pub const THREADED_INSERT_CATALOG: &[ThreadedInsertCatalogEntry] = &[
    ThreadedInsertCatalogEntry { id: "m1.6", thread: "M1.6", name: "M1.6 (Micro)", unit_hw_cost: 2.20, unit_labor_cost: 4.50 },
    ThreadedInsertCatalogEntry { id: "m2", thread: "M2", name: "M2 (Fine Precision)", unit_hw_cost: 1.60, unit_labor_cost: 3.20 },
    ThreadedInsertCatalogEntry { id: "m2.5", thread: "M2.5", name: "M2.5 (Compact)", unit_hw_cost: 1.30, unit_labor_cost: 2.60 },
    ThreadedInsertCatalogEntry { id: "m3", thread: "M3", name: "M3 (Standard SLS)", unit_hw_cost: 0.90, unit_labor_cost: 1.80 },
    ThreadedInsertCatalogEntry { id: "m4", thread: "M4", name: "M4 (Medium Structural)", unit_hw_cost: 1.10, unit_labor_cost: 2.00 },
    ThreadedInsertCatalogEntry { id: "m5", thread: "M5", name: "M5 (Heavy Duty)", unit_hw_cost: 1.40, unit_labor_cost: 2.40 },
    ThreadedInsertCatalogEntry { id: "m6", thread: "M6", name: "M6 (Large Thread)", unit_hw_cost: 1.90, unit_labor_cost: 2.90 },
    ThreadedInsertCatalogEntry { id: "m8", thread: "M8", name: "M8 (High Load)", unit_hw_cost: 2.80, unit_labor_cost: 3.80 },
    ThreadedInsertCatalogEntry { id: "unc_2_56", thread: "#2-56 UNC", name: "#2-56 UNC (Micro)", unit_hw_cost: 2.10, unit_labor_cost: 3.60 },
    ThreadedInsertCatalogEntry { id: "unc_4_40", thread: "#4-40 UNC", name: "#4-40 UNC (Electronics)", unit_hw_cost: 1.20, unit_labor_cost: 2.20 },
    ThreadedInsertCatalogEntry { id: "unc_6_32", thread: "#6-32 UNC", name: "#6-32 UNC (Chassis)", unit_hw_cost: 1.30, unit_labor_cost: 2.00 },
    ThreadedInsertCatalogEntry { id: "unc_8_32", thread: "#8-32 UNC", name: "#8-32 UNC (Structural)", unit_hw_cost: 1.50, unit_labor_cost: 2.20 },
    ThreadedInsertCatalogEntry { id: "unc_10_24", thread: "#10-24 UNC", name: "#10-24 UNC (Coarse)", unit_hw_cost: 1.70, unit_labor_cost: 2.40 },
    ThreadedInsertCatalogEntry { id: "unf_10_32", thread: "#10-32 UNF", name: "#10-32 UNF (Fine)", unit_hw_cost: 1.75, unit_labor_cost: 2.50 },
    ThreadedInsertCatalogEntry { id: "unc_1_4_20", thread: "1/4\"-20 UNC", name: "1/4\"-20 UNC (Tripod)", unit_hw_cost: 2.20, unit_labor_cost: 2.80 },
    ThreadedInsertCatalogEntry { id: "unc_5_16_18", thread: "5/16\"-18 UNC", name: "5/16\"-18 UNC (Heavy)", unit_hw_cost: 2.90, unit_labor_cost: 3.50 },
    ThreadedInsertCatalogEntry { id: "unc_3_8_16", thread: "3/8\"-16 UNC", name: "3/8\"-16 UNC (Heavy Mount)", unit_hw_cost: 3.60, unit_labor_cost: 4.20 },
    ThreadedInsertCatalogEntry { id: "custom", thread: "Custom", name: "Custom / Special Insert", unit_hw_cost: 3.50, unit_labor_cost: 5.50 },
];

/// Look up a threaded insert catalog entry by `id` or `thread` label, falling back to `M3`.
pub fn insert_catalog_entry(key: &str) -> &'static ThreadedInsertCatalogEntry {
    THREADED_INSERT_CATALOG
        .iter()
        .find(|e| e.id.eq_ignore_ascii_case(key) || e.thread.eq_ignore_ascii_case(key))
        .unwrap_or(&THREADED_INSERT_CATALOG[3])
}

/// Editable, serializable threaded insert catalog item stored in `QuotingConfig`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct InsertCatalogItem {
    /// Stable catalog identifier (e.g. `"m3"`, `"unc_1_4_20"`).
    pub id: String,
    /// Short thread label (e.g. `"M3"`, `"1/4\"-20 UNC"`).
    pub thread: String,
    /// Human-readable display name.
    pub name: String,
    /// Hardware unit cost in configured currency.
    pub unit_hw_cost: f64,
    /// Heat-staking labor cost per insert in configured currency.
    pub unit_labor_cost: f64,
    /// Whether this insert option is shown in part selectors.
    pub enabled: bool,
    /// Whether quantity decay applies to this insert's unit cost.
    pub qty_decay_enabled: bool,
}

impl Default for InsertCatalogItem {
    fn default() -> Self {
        Self {
            id: "custom".to_owned(),
            thread: "Custom".to_owned(),
            name: "Custom Insert".to_owned(),
            unit_hw_cost: 3.50,
            unit_labor_cost: 5.50,
            enabled: true,
            qty_decay_enabled: false,
        }
    }
}

/// Build the default editable insert catalog from [`THREADED_INSERT_CATALOG`].
pub fn default_insert_catalog() -> Vec<InsertCatalogItem> {
    THREADED_INSERT_CATALOG
        .iter()
        .map(|e| InsertCatalogItem {
            id: e.id.to_owned(),
            thread: e.thread.to_owned(),
            name: e.name.to_owned(),
            unit_hw_cost: e.unit_hw_cost,
            unit_labor_cost: e.unit_labor_cost,
            enabled: true,
            qty_decay_enabled: false,
        })
        .collect()
}

fn default_true() -> bool {
    true
}

/// Threaded heat-set insert specification attached to a [`PartPrototype`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ThreadedInsertSpec {
    /// Thread size label (e.g. `"M3"`, `"1/4\"-20 UNC"`, `"Custom"`).
    pub thread: String,
    /// Number of inserts of this size installed per part.
    pub qty_per_part: u32,
    /// Hardware unit cost per insert (in configured currency, default ILS).
    pub unit_hw_cost: f64,
    /// Installation labor cost per insert (in configured currency, default ILS).
    pub unit_labor_cost: f64,
    /// When `true`, quoting resolves `unit_hw_cost` + `unit_labor_cost` live from the Quoting DB.
    #[serde(default = "default_true")]
    pub use_db_pricing: bool,
}

impl ThreadedInsertSpec {
    /// Construct a new spec pre-filled from [`THREADED_INSERT_CATALOG`].
    pub fn from_catalog(key: &str, qty_per_part: u32) -> Self {
        let entry = insert_catalog_entry(key);
        Self {
            thread: entry.thread.to_owned(),
            qty_per_part,
            unit_hw_cost: entry.unit_hw_cost,
            unit_labor_cost: entry.unit_labor_cost,
            use_db_pricing: true,
        }
    }
}

/// Per-part post-processing, hardware assembly, and shop-floor instructions.
///
/// Surface finish options for spray paint / UV coating.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PaintFinish {
    Shiny,
    SemiGloss,
    Matt,
    SilkMatt,
}

impl PaintFinish {
    /// All supported paint finish options in display order.
    pub const ALL: [Self; 4] = [Self::Shiny, Self::SemiGloss, Self::Matt, Self::SilkMatt];

    /// Human-readable label for UI checkboxes, badges, and reports.
    pub const fn label(self) -> &'static str {
        match self {
            Self::Shiny => "Shiny",
            Self::SemiGloss => "Semi Gloss",
            Self::Matt => "Matt",
            Self::SilkMatt => "Silk Matt",
        }
    }
}

/// Flows into per-part & batch quote pricing (`report.rs`) as well as printable
/// A4 cleaning sheets (`cleaning_sheet.rs`).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PartQuotingParams {
    /// Enable AMT BLAST chemical vapor smoothing.
    pub amt_blast: bool,
    /// Enable TCN / GTD liquid dye dipping.
    pub dye_dipping: bool,
    /// Optional dye color label (e.g. `"Black"`, `"Grey"`).
    pub dye_color: String,
    /// Enable industrial spray paint / UV barrier coating.
    pub paint_coating: bool,
    /// Selected paint finish options (`Shiny`, `Matt`, `Silk Matt`).
    pub paint_finishes: Vec<PaintFinish>,
    /// Multi-color paint entries (e.g. `["Black", "Red"]`).
    pub paint_colors: Vec<String>,
    /// Optional paint / coating specification (e.g. `"Matte Black UV"`).
    pub paint_spec: String,
    /// Enable laser marking on each part.
    pub laser_marking: bool,
    /// Optional laser marking specification (e.g. `"Logo + S/N"`).
    pub laser_spec: String,
    /// Attach a serviceability / traceability tag.
    #[serde(default)]
    pub serviceability_tag: bool,
    /// Perform post-build quality / dimensional inspections.
    #[serde(default)]
    pub inspections: bool,
    /// Number of dimensions to check when `inspections` is on (`dims` in formulas).
    #[serde(default)]
    pub inspection_dims: u32,
    /// Part is cut/split and glued back together in post-processing ("חתוך ומודבק").
    #[serde(default)]
    pub cut_and_glued: bool,
    /// SLA: manual support removal required.
    #[serde(default)]
    pub support_removal: bool,
    /// SLA: IPA wash & UV post-cure required.
    #[serde(default)]
    pub wash_and_cure: bool,
    /// SLA: wet sand / polish finishing required.
    #[serde(default)]
    pub wet_sand_polish: bool,
    /// SLA: clear coat finishing required.
    #[serde(default)]
    pub clear_coat: bool,
    /// SLA Cleaning Sheet warning pill: handle delicately.
    #[serde(default)]
    pub warn_delicate: bool,
    /// SLA Cleaning Sheet warning pill: inspect/flush drain holes.
    #[serde(default)]
    pub warn_drain_holes: bool,
    /// SLA Cleaning Sheet warning pill: part contains internal supports.
    #[serde(default)]
    pub warn_internal_supports: bool,
    /// SLA Cleaning Sheet warning pill: part is hollow (no extra quoting fee).
    #[serde(default)]
    pub warn_hollow_part: bool,
    /// Heat-set threaded inserts installed on each part.
    pub inserts: Vec<ThreadedInsertSpec>,
    /// Optional shop-floor / finishing notes printed on the cleaning sheet.
    pub shop_notes: String,
}

impl PartQuotingParams {
    /// Return `true` when no finishing, hardware, warning pills, or shop notes are configured.
    pub fn is_empty(&self) -> bool {
        !self.amt_blast
            && !self.dye_dipping
            && !self.paint_coating
            && !self.laser_marking
            && !self.serviceability_tag
            && !self.inspections
            && !self.cut_and_glued
            && !self.support_removal
            && !self.wash_and_cure
            && !self.wet_sand_polish
            && !self.clear_coat
            && !self.warn_delicate
            && !self.warn_drain_holes
            && !self.warn_internal_supports
            && !self.warn_hollow_part
            && self.inserts.iter().all(|ins| ins.qty_per_part == 0)
            && self.shop_notes.trim().is_empty()
    }

    /// Format the active paint finishes, multi-color entries, and optional spec into one label.
    pub fn paint_label(&self) -> String {
        let mut parts: Vec<String> = Vec::new();
        if !self.paint_finishes.is_empty() {
            let finishes: Vec<&str> = self.paint_finishes.iter().map(|f| f.label()).collect();
            parts.push(finishes.join(", "));
        }
        let colors: Vec<&str> = self
            .paint_colors
            .iter()
            .map(|c| c.trim())
            .filter(|c| !c.is_empty())
            .collect();
        if !colors.is_empty() {
            parts.push(colors.join(" + "));
        }
        let spec = self.paint_spec.trim();
        if !spec.is_empty() {
            parts.push(spec.to_owned());
        }
        if parts.is_empty() {
            "Paint/UV".to_owned()
        } else {
            format!("Paint: {}", parts.join(" | "))
        }
    }

    /// Format the laser marking label including optional specification.
    pub fn laser_label(&self) -> String {
        let spec = self.laser_spec.trim();
        if spec.is_empty() {
            "Laser Marking".to_owned()
        } else {
            format!("Laser: {spec}")
        }
    }

    /// Human-readable summary badges for quote tables and A4 cleaning sheets (SLS default).
    pub fn badges(&self) -> Vec<String> {
        self.badges_for_studio(ProcessStudio::Sls)
    }

    /// Studio-aware summary badges for quote tables and A4 cleaning sheets.
    pub fn badges_for_studio(&self, studio: ProcessStudio) -> Vec<String> {
        let caps = studio.capabilities();
        let mut out = Vec::new();
        if caps.amt_blast && self.amt_blast {
            out.push("AMT BLAST".to_owned());
        }
        if caps.dye_dipping && self.dye_dipping {
            let color = self.dye_color.trim();
            if color.is_empty() {
                out.push("Dye Dip".to_owned());
            } else {
                out.push(format!("Dye: {color}"));
            }
        }
        if caps.sla_finishing {
            if self.support_removal {
                out.push("Support Removal".to_owned());
            }
            if self.wash_and_cure {
                out.push("Wash & Cure".to_owned());
            }
            if self.wet_sand_polish {
                out.push("Wet Sand / Polish".to_owned());
            }
            if self.clear_coat {
                out.push("Clear Coat".to_owned());
            }
        }
        if self.paint_coating {
            out.push(self.paint_label());
        }
        if caps.laser_marking && self.laser_marking {
            out.push(self.laser_label());
        }
        if self.serviceability_tag {
            out.push("Serviceability Tag".to_owned());
        }
        if self.inspections {
            out.push("Inspections".to_owned());
        }
        if self.cut_and_glued {
            out.push("Cut & Glued".to_owned());
        }
        for ins in &self.inserts {
            if ins.qty_per_part > 0 {
                let thread = ins.thread.trim();
                let label = if thread.is_empty() { "Insert" } else { thread };
                out.push(format!("{}x {label}", ins.qty_per_part));
            }
        }
        out
    }

    /// High-visibility SLA Cleaning Sheet warning pills configured on this part.
    pub fn warning_pills(&self) -> Vec<String> {
        let mut out = Vec::new();
        if self.warn_delicate {
            out.push("Delicate".to_owned());
        }
        if self.warn_drain_holes {
            out.push("Drain Holes".to_owned());
        }
        if self.warn_internal_supports {
            out.push("Internal Supports".to_owned());
        }
        if self.warn_hollow_part {
            out.push("Hollow Part".to_owned());
        }
        out
    }
}

/// A captured screen-region detail image and note attached to a [`PartPrototype`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PartDetailImage {
    /// Identifier unique within the owning [`PartPrototype`].
    pub id: u32,
    /// Lossless PNG bytes of the captured region (`Arc` keeps `BuildJob` clones O(1)).
    pub png_bytes: Arc<[u8]>,
    /// Optional note / caption rendered alongside the image in quotes and cleaning sheets.
    pub note: String,
}

/// A unique imported part mesh shared across one or more placed instances.
#[derive(Debug, Clone)]
pub struct PartPrototype {
    /// Prototype identifier.
    pub id: PartId,
    /// Display name (typically derived from filename or 3MF object).
    pub name: String,
    /// Shared triangle mesh.
    pub mesh: Arc<TriMesh>,
    /// Default orientation constraint for new instances.
    pub default_constraint: RotationConstraint,
    /// Per-part post-processing, threaded inserts, and shop-floor instructions.
    pub quoting: PartQuotingParams,
    /// Captured detail images & notes nested under this part prototype.
    pub detail_images: Vec<PartDetailImage>,
}

/// One placed instance of a [`PartPrototype`] in the build chamber.
#[derive(Debug, Clone)]
pub struct PartInstance {
    /// Instance identifier.
    pub id: InstanceId,
    /// Referenced prototype.
    pub part_id: PartId,
    /// Rigid 3x4 row-major placement transform in build-chamber coordinates (mm).
    pub transform: Transform3x4,
    /// Orientation constraint.
    pub constraint: RotationConstraint,
    /// Whether manual lock prevents the packer from moving this instance.
    pub locked: bool,
    /// Whether this instance is hidden in the 3D viewport.
    pub hidden: bool,
    /// Whether this instance is rendered 50% transparent in the 3D viewport.
    pub transparent: bool,
    /// Optional custom RGB display color (`None` uses the active theme color).
    pub color: Option<[u8; 3]>,
    /// Optional project-tree group membership.
    pub group_id: Option<GroupId>,
    /// Optional per-instance post-processing / quoting override (`None` inherits prototype's `quoting`).
    pub quoting: Option<PartQuotingParams>,
}

impl PartInstance {
    /// Return the `[x, y, z]` translation component of `transform`.
    pub fn translation(&self) -> [f32; 3] {
        [self.transform[0][3], self.transform[1][3], self.transform[2][3]]
    }

    /// Set the `[x, y, z]` translation component of `transform`.
    pub fn set_translation(&mut self, xyz: [f32; 3]) {
        self.transform[0][3] = xyz[0];
        self.transform[1][3] = xyz[1];
        self.transform[2][3] = xyz[2];
    }

    /// Extract `[rx, ry, rz]` Euler angles (degrees) from `transform` (`R = Rz * Ry * Rx`).
    pub fn euler_deg(&self) -> [f32; 3] {
        let m = &self.transform;
        let sy = (-m[2][0]).clamp(-1.0, 1.0);
        let ry = sy.asin();
        let (rx, rz) = if ry.cos().abs() > 1e-5 {
            (m[2][1].atan2(m[2][2]), m[1][0].atan2(m[0][0]))
        } else {
            ((-m[1][2]).atan2(m[1][1]), 0.0)
        };
        [rx.to_degrees(), ry.to_degrees(), rz.to_degrees()]
    }

    /// Compute the transformed world-space AABB for a local bounding box.
    pub fn world_bounds(&self, local: Aabb) -> Aabb {
        transform_aabb(local, &self.transform)
    }

    /// Compute the exact tight world-space AABB of `mesh` under this instance's transform.
    pub fn mesh_world_bounds(&self, mesh: &TriMesh) -> Aabb {
        mesh.world_bounds(&self.transform)
    }
}

/// Apply a row-major 3x4 transform to a 3D point.
pub fn transform_point(m: &Transform3x4, p: [f32; 3]) -> [f32; 3] {
    [
        m[0][0] * p[0] + m[0][1] * p[1] + m[0][2] * p[2] + m[0][3],
        m[1][0] * p[0] + m[1][1] * p[1] + m[1][2] * p[2] + m[1][3],
        m[2][0] * p[0] + m[2][1] * p[1] + m[2][2] * p[2] + m[2][3],
    ]
}

/// Rotate a 3D vector by the linear 3x3 part of a rigid 3x4 transform.
#[inline]
pub(crate) fn rot_vec(m: &Transform3x4, v: [f32; 3]) -> [f32; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

/// Apply the inverse of a rigid 3x4 transform (`R^T * (p - t)`) to a 3D point.
#[inline]
pub(crate) fn inv_rigid_point(m: &Transform3x4, p: [f32; 3]) -> [f32; 3] {
    inv_rigid_vec(m, [p[0] - m[0][3], p[1] - m[1][3], p[2] - m[2][3]])
}

/// Apply the inverse rotation (`R^T * v`) of a rigid 3x4 transform to a 3D vector.
#[inline]
pub(crate) fn inv_rigid_vec(m: &Transform3x4, v: [f32; 3]) -> [f32; 3] {
    [
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2],
    ]
}

/// Build an arbitrary right-handed orthonormal basis `(u, v)` perpendicular to unit normal `n`.
#[inline]
pub(crate) fn orthonormal_basis(n: [f32; 3]) -> ([f32; 3], [f32; 3]) {
    let nv = rapier3d::glamx::Vec3::from_array(n).normalize_or(rapier3d::glamx::Vec3::Z);
    let helper = if nv.z.abs() < 0.9 {
        rapier3d::glamx::Vec3::Z
    } else {
        rapier3d::glamx::Vec3::X
    };
    let u = helper.cross(nv).normalize_or(rapier3d::glamx::Vec3::X);
    let v = nv.cross(u);
    (u.to_array(), v.to_array())
}

/// Build a right-handed `f64` orthonormal basis `(u, v)` perpendicular to unit normal `n`.
#[inline]
pub(crate) fn orthonormal_basis_f64(n: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let nv = rapier3d::glamx::DVec3::from_array(n).normalize_or(rapier3d::glamx::DVec3::Z);
    let helper = if nv.z.abs() < 0.9 {
        rapier3d::glamx::DVec3::Z
    } else {
        rapier3d::glamx::DVec3::X
    };
    let u = helper.cross(nv).normalize_or(rapier3d::glamx::DVec3::X);
    let v = nv.cross(u);
    (u.to_array(), v.to_array())
}

pub(crate) fn linear_mat3(m: &Transform3x4) -> rapier3d::glamx::Mat3 {
    use rapier3d::glamx::Vec3;
    rapier3d::glamx::Mat3::from_cols(
        Vec3::new(m[0][0], m[1][0], m[2][0]),
        Vec3::new(m[0][1], m[1][1], m[2][1]),
        Vec3::new(m[0][2], m[1][2], m[2][2]),
    )
}

/// Build a rigid 3x4 transform from translation (mm) and XYZ Euler angles (degrees).
pub fn transform_from_translation_euler_deg(translation: [f32; 3], euler_deg: [f32; 3]) -> Transform3x4 {
    let r = rapier3d::glamx::Mat3::from_euler(
        rapier3d::glamx::EulerRot::ZYX,
        euler_deg[2].to_radians(),
        euler_deg[1].to_radians(),
        euler_deg[0].to_radians(),
    );
    [
        [r.x_axis.x, r.y_axis.x, r.z_axis.x, translation[0]],
        [r.x_axis.y, r.y_axis.y, r.z_axis.y, translation[1]],
        [r.x_axis.z, r.y_axis.z, r.z_axis.z, translation[2]],
    ]
}

/// User-configured STL keep-out / no-build zone in build-chamber coordinates.
#[derive(Debug, Clone)]
pub struct NoBuildZone {
    /// Display name (typically derived from the imported STL file name).
    pub name: String,
    /// Keep-out volume mesh in local coordinates (millimetres).
    pub mesh: Arc<TriMesh>,
    /// Translation `[x, y, z]` in millimetres.
    pub position: [f32; 3],
    /// Euler rotation `[rx, ry, rz]` in degrees.
    pub rotation_deg: [f32; 3],
    /// Extra safety clearance around the no-build zone in millimetres.
    pub clearance_mm: f32,
    /// Whether parts are checked against this zone.
    pub enabled: bool,
    /// Whether the zone mesh is rendered in the 3D viewport.
    pub visible: bool,
    /// Whether viewport dragging of the no-build zone is locked.
    pub locked: bool,
}

impl NoBuildZone {
    /// Construct a new enabled & visible no-build zone at the origin.
    pub fn new(name: impl Into<String>, mesh: Arc<TriMesh>) -> Self {
        Self {
            name: name.into(),
            mesh,
            position: [0.0, 0.0, 0.0],
            rotation_deg: [0.0, 0.0, 0.0],
            clearance_mm: 0.0,
            enabled: true,
            visible: true,
            locked: true,
        }
    }

    /// Rigid 3x4 world transform for this no-build zone.
    pub fn transform(&self) -> Transform3x4 {
        transform_from_translation_euler_deg(self.position, self.rotation_deg)
    }

    /// World-space axis-aligned bounding box of the transformed no-build zone.
    pub fn world_bounds(&self) -> Aabb {
        self.mesh.world_bounds(&self.transform())
    }
}

#[inline]
pub fn transform_aabb(bounds: Aabb, m: &Transform3x4) -> Aabb {
    let [lo, hi] = bounds;
    if lo[0] > hi[0]
        || lo[1] > hi[1]
        || lo[2] > hi[2]
        || !lo.iter().all(|v| v.is_finite())
        || !hi.iter().all(|v| v.is_finite())
    {
        return [[f32::INFINITY; 3], [f32::NEG_INFINITY; 3]];
    }
    let mut min = [m[0][3], m[1][3], m[2][3]];
    let mut max = min;
    for r in 0..3 {
        for c in 0..3 {
            let a = m[r][c] * lo[c];
            let b = m[r][c] * hi[c];
            min[r] += a.min(b);
            max[r] += a.max(b);
        }
    }
    [min, max]
}

/// Summary metrics for visible part instances lying inside the machine build envelope.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BedMetrics {
    /// Number of visible instances lying inside the machine envelope.
    pub on_bed_count: usize,
    /// Number of unique part prototypes represented among `on_bed_count`.
    pub on_bed_unique: usize,
    /// Number of visible instances lying outside the machine envelope.
    pub outside_count: usize,
    /// Number of hidden instances excluded from on-bed and outside counts.
    pub hidden_count: usize,
    /// Total sintered volume (mm³) of on-bed visible instances.
    pub volume_mm3: f64,
    /// Highest Z coordinate (mm) reached by any on-bed visible instance (`0.0` if none).
    pub max_z_mm: f32,
    /// Occupied cake density (%) on the bed: `volume_mm3 / (W * D * max_z_mm) * 100`.
    pub packing_density_pct: f64,
}

/// Per-bed / per-quote metadata shown on reports and persisted with `.nestc` projects.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct BedMetadata {
    /// Human-readable bed / build identifier (e.g. `"Bed-04 / PA2200"`).
    pub bed_name: String,
    /// Commercial quote number (e.g. `"Q-2026-0142"`).
    pub quote_number: String,
    /// Shop-floor / production order number for cleaning sheets (e.g. `"ORD-1042"`).
    pub order_number: String,
    /// Customer or project name.
    pub customer: String,
    /// Requested delivery / completion date (displayed bold on cleaning sheets).
    pub requested_date: String,
    /// Operator or estimator name.
    pub prepared_by: String,
    /// Optional short quote / build note.
    pub notes: String,
}

impl BedMetadata {
    /// Returns `true` when all metadata fields are empty or whitespace.
    pub fn is_empty(&self) -> bool {
        self.bed_name.trim().is_empty()
            && self.quote_number.trim().is_empty()
            && self.order_number.trim().is_empty()
            && self.customer.trim().is_empty()
            && self.requested_date.trim().is_empty()
            && self.prepared_by.trim().is_empty()
            && self.notes.trim().is_empty()
    }
}

/// Complete NestCraft build job state.
#[derive(Debug, Clone)]
pub struct BuildJob {
    /// Active manufacturing process studio (`Sls` or `Sla`).
    pub studio: ProcessStudio,
    /// Target machine build volume.
    pub machine: MachineProfile,
    /// Minimum required part-to-part clearance in millimetres.
    pub clearance_mm: f32,
    /// Minimum required margin from X/Y chamber walls and top Z in millimetres.
    pub wall_margin_mm: f32,
    /// Minimum allowed Z coordinate (floor height) in millimetres (default `0.0`).
    pub min_z_mm: f32,
    /// Where world `(0, 0, 0)` sits on the machine bed.
    pub bed_origin: BedOrigin,
    /// Selected material identifier (SLS powder or SLA resin).
    pub material_id: String,
    /// Per-bed / per-quote metadata (bed name, quote number, customer, notes).
    pub metadata: BedMetadata,
    /// Unique part prototypes.
    pub parts: Vec<PartPrototype>,
    /// Placed part instances.
    pub instances: Vec<PartInstance>,
    /// Project-tree groups.
    pub groups: Vec<PartGroup>,
    /// Optional STL keep-out / no-build zone.
    pub no_build_zone: Option<NoBuildZone>,
    pub(crate) next_part_id: u32,
    pub(crate) next_instance_id: u32,
    pub(crate) next_group_id: u32,
}

impl Default for BuildJob {
    fn default() -> Self {
        Self::new(MachineProfile::FormigaP110)
    }
}

impl BuildJob {
    /// Create an empty SLS build job for `machine` with `2.5 mm` clearance and `5.0 mm` wall margin.
    pub fn new(machine: MachineProfile) -> Self {
        Self::new_in_studio(ProcessStudio::Sls, machine)
    }

    /// Create an empty build job initialized with defaults for `studio` and `machine`.
    pub fn new_in_studio(studio: ProcessStudio, machine: MachineProfile) -> Self {
        let bed_origin = match (studio, &machine) {
            (ProcessStudio::Sls, MachineProfile::FarsoonHT403P) => BedOrigin::Center,
            _ => BedOrigin::FrontLeft,
        };
        Self {
            studio,
            machine,
            clearance_mm: studio.default_clearance_mm(),
            wall_margin_mm: 5.0,
            min_z_mm: 0.0,
            bed_origin,
            material_id: studio.default_material_id().to_owned(),
            metadata: BedMetadata::default(),
            parts: Vec::new(),
            instances: Vec::new(),
            groups: Vec::new(),
            no_build_zone: None,
            next_part_id: 1,
            next_instance_id: 1,
            next_group_id: 1,
        }
    }

    /// Reference bed XY bounds `([min_x, min_y], [max_x, max_y])` in world coordinates.
    pub fn bed_xy_bounds(&self) -> ([f32; 2], [f32; 2]) {
        let [w, d, _] = self.machine.size_mm();
        match self.bed_origin {
            BedOrigin::FrontLeft => ([0.0, 0.0], [w, d]),
            BedOrigin::Center => ([-w * 0.5, -d * 0.5], [w * 0.5, d * 0.5]),
        }
    }

    /// Return `true` when `wb` overlaps this job's machine build envelope (parts completely
    /// outside the bed, e.g. in the staging or `+X` overflow area, are excluded).
    pub fn bounds_overlap_machine(&self, wb: Aabb) -> bool {
        const EPS: f32 = 1e-3;
        let ([min_x, min_y], [max_x, max_y]) = self.bed_xy_bounds();
        let max_z = self.machine.size_mm()[2];
        let min_z = self.min_z_mm.max(0.0);
        wb[1][0] > min_x + EPS
            && wb[0][0] < max_x - EPS
            && wb[1][1] > min_y + EPS
            && wb[0][1] < max_y - EPS
            && wb[1][2] >= min_z - EPS
            && wb[0][2] <= max_z + EPS
    }

    /// World XY coordinates of the bed center.
    pub fn bed_center_xy(&self) -> [f32; 2] {
        let [w, d, _] = self.machine.size_mm();
        match self.bed_origin {
            BedOrigin::FrontLeft => [w * 0.5, d * 0.5],
            BedOrigin::Center => [0.0, 0.0],
        }
    }

    /// Add a new part prototype and return its [`PartId`].
    pub fn add_part(&mut self, name: impl Into<String>, mesh: Arc<TriMesh>) -> PartId {
        let id = PartId(self.next_part_id);
        self.next_part_id += 1;
        self.parts.push(PartPrototype {
            id,
            name: name.into(),
            mesh,
            default_constraint: RotationConstraint::Free,
            quoting: PartQuotingParams::default(),
            detail_images: Vec::new(),
        });
        id
    }

    /// Add a detail image and optional note under `part_id`, returning its new per-part detail ID.
    pub fn add_part_detail_image(
        &mut self,
        part_id: PartId,
        png_bytes: Vec<u8>,
        note: String,
    ) -> Option<u32> {
        if png_bytes.is_empty() {
            return None;
        }
        let proto = self.part_mut(part_id)?;
        let next_id = proto
            .detail_images
            .iter()
            .map(|d| d.id)
            .max()
            .unwrap_or(0)
            .saturating_add(1)
            .max(1);
        proto.detail_images.push(PartDetailImage {
            id: next_id,
            png_bytes: Arc::from(png_bytes),
            note: note.trim().to_owned(),
        });
        Some(next_id)
    }

    /// Update the note and/or PNG image of an existing detail image under `part_id`.
    pub fn update_part_detail_image(
        &mut self,
        part_id: PartId,
        detail_id: u32,
        png_bytes: Option<Vec<u8>>,
        note: String,
    ) -> bool {
        let Some(proto) = self.part_mut(part_id) else {
            return false;
        };
        let Some(item) = proto.detail_images.iter_mut().find(|d| d.id == detail_id) else {
            return false;
        };
        if let Some(bytes) = png_bytes
            && !bytes.is_empty()
        {
            item.png_bytes = Arc::from(bytes);
        }
        item.note = note.trim().to_owned();
        true
    }

    /// Remove a detail image by `detail_id` under `part_id`.
    pub fn remove_part_detail_image(&mut self, part_id: PartId, detail_id: u32) -> bool {
        let Some(proto) = self.part_mut(part_id) else {
            return false;
        };
        let before = proto.detail_images.len();
        proto.detail_images.retain(|d| d.id != detail_id);
        proto.detail_images.len() != before
    }

    /// Look up a mutable [`PartPrototype`] by [`PartId`].
    pub fn part_mut(&mut self, id: PartId) -> Option<&mut PartPrototype> {
        self.parts.iter_mut().find(|p| p.id == id)
    }

    /// Replace the mesh of part prototype `part_id`, returning `true` if found.
    pub fn replace_part_mesh(&mut self, part_id: PartId, mesh: Arc<TriMesh>) -> bool {
        if let Some(proto) = self.part_mut(part_id) {
            proto.mesh = mesh;
            true
        } else {
            false
        }
    }

    /// Replace a part prototype's geometry in place (or fork a new prototype for a subset of
    /// instances) while preserving transforms, visibility/lock/color/group state, and quoting
    /// metadata.
    pub fn replace_part_geometry(
        &mut self,
        source_part_id: PartId,
        new_mesh: Arc<TriMesh>,
        opts: ReplacePartOptions,
    ) -> Result<ReplacePartResult> {
        let src_proto = self
            .part(source_part_id)
            .cloned()
            .ok_or_else(|| NestCraftError::InvalidInput(format!("unknown part id {}", source_part_id.0)))?;

        let all_src_ids: Vec<InstanceId> = self
            .instances
            .iter()
            .filter(|i| i.part_id == source_part_id)
            .map(|i| i.id)
            .collect();
        if all_src_ids.is_empty() {
            return Err(NestCraftError::InvalidInput(format!(
                "part '{}' has no placed instances",
                src_proto.name
            )));
        }

        let target_ids: Vec<InstanceId> = match opts.scope {
            ReplaceScope::AllInstances => all_src_ids.clone(),
            ReplaceScope::Instances(ref requested) => {
                let req_set: HashSet<InstanceId> = requested.iter().copied().collect();
                let matched: Vec<InstanceId> = all_src_ids
                    .iter()
                    .copied()
                    .filter(|id| req_set.contains(id))
                    .collect();
                if matched.is_empty() {
                    return Err(NestCraftError::InvalidInput(format!(
                        "none of the requested instances belong to part '{}'",
                        src_proto.name
                    )));
                }
                matched
            }
        };

        let rel_tf = match opts.alignment {
            ReplaceAlignment::OriginToOrigin => IDENTITY_TRANSFORM,
            ReplaceAlignment::BBoxCenter => {
                let old_b = src_proto.mesh.bounds;
                let new_b = new_mesh.bounds;
                [
                    [1.0, 0.0, 0.0, 0.5 * (old_b[0][0] + old_b[1][0]) - 0.5 * (new_b[0][0] + new_b[1][0])],
                    [0.0, 1.0, 0.0, 0.5 * (old_b[0][1] + old_b[1][1]) - 0.5 * (new_b[0][1] + new_b[1][1])],
                    [0.0, 0.0, 1.0, 0.5 * (old_b[0][2] + old_b[1][2]) - 0.5 * (new_b[0][2] + new_b[1][2])],
                ]
            }
            ReplaceAlignment::RelativeTransform(tf) => {
                let finite = tf.iter().all(|row| row.iter().all(|v| v.is_finite()));
                if !finite {
                    return Err(NestCraftError::InvalidInput(
                        "replacement alignment transform contains non-finite values".to_owned(),
                    ));
                }
                tf
            }
        };

        let clean_new_name = opts
            .new_name
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned);

        let replace_all = target_ids.len() == all_src_ids.len();
        let target_set: HashSet<InstanceId> = target_ids.iter().copied().collect();

        let (part_id, forked_prototype) = if replace_all {
            let _ = self.replace_part_mesh(source_part_id, new_mesh);
            if let Some(name) = clean_new_name {
                let _ = self.rename_part(source_part_id, name);
            }
            (source_part_id, false)
        } else {
            let new_name = clean_new_name.unwrap_or_else(|| src_proto.name.clone());
            let new_pid = self.add_part(new_name, new_mesh);
            if let Some(new_proto) = self.part_mut(new_pid) {
                new_proto.default_constraint = src_proto.default_constraint;
                new_proto.quoting = src_proto.quoting.clone();
                new_proto.detail_images = src_proto.detail_images.clone();
            }
            (new_pid, true)
        };

        let apply_rel = opts.alignment != ReplaceAlignment::OriginToOrigin;
        for inst in &mut self.instances {
            if !target_set.contains(&inst.id) {
                continue;
            }
            inst.part_id = part_id;
            if apply_rel {
                inst.transform = compose_transform(&inst.transform, &rel_tf);
            }
        }

        if forked_prototype {
            self.prune_unused_parts();
        }

        let mut out_of_bounds_ids = Vec::new();
        let mut below_floor_ids = Vec::new();
        let mut in_nbz_ids = Vec::new();
        for &id in &target_ids {
            if !self.is_instance_in_bounds(id) {
                out_of_bounds_ids.push(id);
            }
            if !self.is_instance_above_floor(id) {
                below_floor_ids.push(id);
            }
            if self.is_instance_in_no_build_zone(id) {
                in_nbz_ids.push(id);
            }
        }

        Ok(ReplacePartResult {
            part_id,
            replaced_instance_ids: target_ids,
            forked_prototype,
            out_of_bounds_ids,
            below_floor_ids,
            in_nbz_ids,
        })
    }

    /// Rename part prototype `part_id`. Returns `false` if not found, empty after trimming, or unchanged.
    pub fn rename_part(&mut self, part_id: PartId, name: impl Into<String>) -> bool {
        let raw = name.into();
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            return false;
        }
        let Some(proto) = self.part_mut(part_id) else {
            return false;
        };
        if proto.name == trimmed {
            return false;
        }
        proto.name = trimmed.to_owned();
        true
    }

    /// Reuse an existing prototype with matching `name` and bit-identical geometry, or
    /// create a new prototype sharing the existing `Arc<TriMesh>` if only geometry matches.
    ///
    /// Returns `(part_id, created_new_prototype)`.
    pub fn add_or_reuse_part(&mut self, name: impl Into<String>, mesh: Arc<TriMesh>) -> (PartId, bool) {
        let name = name.into();
        let mut matched_mesh = None;
        for p in &self.parts {
            if Arc::ptr_eq(&p.mesh, &mesh) || meshes_bit_equal(&p.mesh, &mesh) {
                if p.name == name {
                    return (p.id, false);
                }
                if matched_mesh.is_none() {
                    matched_mesh = Some(Arc::clone(&p.mesh));
                }
            }
        }
        let pid = self.add_part(name, matched_mesh.unwrap_or(mesh));
        (pid, true)
    }

    /// Remove any [`PartPrototype`] no longer referenced by any [`PartInstance`], returning their IDs.
    pub fn prune_unused_parts(&mut self) -> Vec<PartId> {
        let referenced: std::collections::HashSet<PartId> =
            self.instances.iter().map(|i| i.part_id).collect();
        let mut removed = Vec::new();
        self.parts.retain(|p| {
            if referenced.contains(&p.id) {
                true
            } else {
                removed.push(p.id);
                false
            }
        });
        removed
    }

    /// Look up a prototype by [`PartId`].
    pub fn part(&self, id: PartId) -> Option<&PartPrototype> {
        self.parts.iter().find(|p| p.id == id)
    }

    /// Remove an instance by [`InstanceId`], returning `true` if found and removed.
    pub fn remove_instance(&mut self, id: InstanceId) -> bool {
        let before = self.instances.len();
        self.instances.retain(|i| i.id != id);
        if self.instances.len() < before {
            self.prune_unused_parts();
            true
        } else {
            false
        }
    }

    /// Place a new instance of `part_id` with `transform`.
    pub fn add_instance(&mut self, part_id: PartId, transform: Transform3x4) -> Result<InstanceId> {
        let constraint = self
            .part(part_id)
            .ok_or_else(|| NestCraftError::InvalidInput(format!("unknown part id {}", part_id.0)))?
            .default_constraint;
        let id = InstanceId(self.next_instance_id);
        self.next_instance_id += 1;
        self.instances.push(PartInstance {
            id,
            part_id,
            transform,
            constraint,
            locked: false,
            hidden: false,
            transparent: false,
            color: None,
            group_id: None,
            quoting: None,
        });
        Ok(id)
    }

    /// Place a new instance centered in XY at `z = 0` (bottom-aligned to build floor).
    pub fn add_instance_centered_on_floor(&mut self, part_id: PartId) -> Result<InstanceId> {
        let mesh = self
            .part(part_id)
            .ok_or_else(|| NestCraftError::InvalidInput(format!("unknown part id {}", part_id.0)))?
            .mesh
            .clone();
        let [lo, hi] = mesh.bounds;
        let [cx, cy] = self.bed_center_xy();
        let tx = cx - (lo[0] + hi[0]) * 0.5;
        let ty = cy - (lo[1] + hi[1]) * 0.5;
        let tz = self.min_z_mm.max(0.0) - lo[2];
        let mut transform = IDENTITY_TRANSFORM;
        transform[0][3] = tx;
        transform[1][3] = ty;
        transform[2][3] = tz;
        self.add_instance(part_id, transform)
    }

    /// Place a new instance on `Z = 0` side-by-side with existing parts so it does not overlap.
    ///
    /// When no instances exist yet, this places the part centered on the reference bed at `Z = 0`.
    /// Otherwise it places the part to the right (`+X`) of the rightmost existing instance with
    /// `self.clearance_mm` spacing, without restricting placement to the reference bed size.
    pub fn add_instance_on_floor_next(&mut self, part_id: PartId) -> Result<InstanceId> {
        if self.instances.is_empty() {
            return self.add_instance_centered_on_floor(part_id);
        }
        let mesh = self
            .part(part_id)
            .ok_or_else(|| NestCraftError::InvalidInput(format!("unknown part id {}", part_id.0)))?
            .mesh
            .clone();
        let [lo, hi] = mesh.bounds;
        let [cx, cy] = self.bed_center_xy();

        let mut max_x = f32::NEG_INFINITY;
        for inst in &self.instances {
            if let Some(proto) = self.part(inst.part_id) {
                let wb = inst.mesh_world_bounds(&proto.mesh);
                max_x = max_x.max(wb[1][0]);
            }
        }

        let tx = if max_x.is_finite() {
            max_x + self.clearance_mm.max(0.0) - lo[0]
        } else {
            cx - (lo[0] + hi[0]) * 0.5
        };
        let ty = cy - (lo[1] + hi[1]) * 0.5;
        let tz = self.min_z_mm.max(0.0) - lo[2];
        let mut transform = IDENTITY_TRANSFORM;
        transform[0][3] = tx;
        transform[1][3] = ty;
        transform[2][3] = tz;
        self.add_instance(part_id, transform)
    }

    /// Duplicate an existing instance `count` times with a small X-step offset.
    pub fn duplicate_instance(&mut self, source_id: InstanceId, count: usize) -> Result<Vec<InstanceId>> {
        self.duplicate_instance_grid(source_id, [count.saturating_add(1), 1, 1], [self.clearance_mm; 3], None)
    }

    /// Duplicate an existing instance into a compact 3D grid of `counts = [nx, ny, nz]`
    /// total cells (skipping `(0, 0, 0)` which is the source instance), spaced by
    /// `world_dims[axis] + gap_mm[axis]`.
    ///
    /// When `max_new` is `Some(n)`, stops after creating `n` new instances.
    pub fn duplicate_instance_grid(
        &mut self,
        source_id: InstanceId,
        counts: [usize; 3],
        gap_mm: [f32; 3],
        max_new: Option<usize>,
    ) -> Result<Vec<InstanceId>> {
        self.duplicate_instances_grid(&[source_id], counts, gap_mm, max_new)
    }

    /// Duplicate a slice of existing instances together as a group into a compact 3D grid of
    /// `counts = [nx, ny, nz]` cells (skipping `(0, 0, 0)` which holds the source instances),
    /// spaced by their combined `world_dims[axis] + gap_mm[axis]`.
    ///
    /// When `max_new_sets` is `Some(n)`, stops after creating `n` duplicated sets.
    pub fn duplicate_instances_grid(
        &mut self,
        source_ids: &[InstanceId],
        counts: [usize; 3],
        gap_mm: [f32; 3],
        max_new_sets: Option<usize>,
    ) -> Result<Vec<InstanceId>> {
        if source_ids.is_empty() {
            return Ok(Vec::new());
        }
        let mut sources = Vec::with_capacity(source_ids.len());
        let mut combined_min = [f32::INFINITY; 3];
        let mut combined_max = [f32::NEG_INFINITY; 3];
        for &source_id in source_ids {
            let src = self
                .instances
                .iter()
                .find(|i| i.id == source_id)
                .cloned()
                .ok_or_else(|| NestCraftError::InvalidInput(format!("unknown instance id {}", source_id.0)))?;
            let wb = self
                .part(src.part_id)
                .map(|p| src.mesh_world_bounds(&p.mesh))
                .unwrap_or_else(|| src.world_bounds([[0.0; 3], [10.0; 3]]));
            for k in 0..3 {
                combined_min[k] = combined_min[k].min(wb[0][k]);
                combined_max[k] = combined_max[k].max(wb[1][k]);
            }
            sources.push(src);
        }
        let dims = [
            (combined_max[0] - combined_min[0]).max(0.1),
            (combined_max[1] - combined_min[1]).max(0.1),
            (combined_max[2] - combined_min[2]).max(0.1),
        ];
        let steps = [
            dims[0] + gap_mm[0].max(0.0),
            dims[1] + gap_mm[1].max(0.0),
            dims[2] + gap_mm[2].max(0.0),
        ];
        let nx = counts[0].max(1);
        let ny = counts[1].max(1);
        let nz = counts[2].max(1);
        let grid_max = nx.saturating_mul(ny).saturating_mul(nz).saturating_sub(1);
        let target_new_sets = max_new_sets.map_or(grid_max, |m| m.min(grid_max));
        // Clone groups when all members of a multi-part group are duplicated together
        // (e.g. Sinterbox, AMT Hanger, Sprue, Firewall, or user groups).
        let mut seen_src: HashSet<InstanceId> = HashSet::with_capacity(source_ids.len());
        let mut src_group_counts: std::collections::HashMap<GroupId, usize> =
            std::collections::HashMap::new();
        for src in &sources {
            if seen_src.insert(src.id)
                && let Some(gid) = src.group_id
            {
                *src_group_counts.entry(gid).or_insert(0) += 1;
            }
        }
        let cloned_groups: Vec<(GroupId, String, bool)> = self
            .groups
            .iter()
            .filter_map(|g| {
                let &selected_n = src_group_counts.get(&g.id)?;
                let total_n = self.instances.iter().filter(|i| i.group_id == Some(g.id)).count();
                (total_n >= 2 && selected_n == total_n).then(|| (g.id, g.name.clone(), g.hidden))
            })
            .collect();

        let mut created = Vec::with_capacity(target_new_sets.saturating_mul(sources.len()).min(65_536));
        let mut sets_created = 0usize;

        'outer: for iz in 0..nz {
            for iy in 0..ny {
                for ix in 0..nx {
                    if ix == 0 && iy == 0 && iz == 0 {
                        continue;
                    }
                    if sets_created >= target_new_sets {
                        break 'outer;
                    }
                    let dx = steps[0] * ix as f32;
                    let dy = steps[1] * iy as f32;
                    let dz = steps[2] * iz as f32;
                    let mut group_map: std::collections::HashMap<GroupId, GroupId> =
                        std::collections::HashMap::with_capacity(cloned_groups.len());
                    for &(old_gid, ref name, hidden) in &cloned_groups {
                        let new_gid = self.create_group(name.clone());
                        if hidden {
                            self.set_group_hidden(new_gid, true);
                        }
                        group_map.insert(old_gid, new_gid);
                    }
                    for src in &sources {
                        let mut transform = src.transform;
                        transform[0][3] += dx;
                        transform[1][3] += dy;
                        transform[2][3] += dz;
                        let id = self.add_instance(src.part_id, transform)?;
                        if let Some(inst) = self.instances.iter_mut().find(|i| i.id == id) {
                            inst.transparent = src.transparent;
                            inst.color = src.color;
                            inst.quoting = src.quoting.clone();
                            inst.group_id = src.group_id.and_then(|g| group_map.get(&g).copied());
                        }
                        self.clamp_instance_above_floor(id);
                        created.push(id);
                    }
                    sets_created += 1;
                }
            }
        }
        Ok(created)
    }

    /// Highest Z coordinate (mm) reached by any placed instance.
    pub fn max_z_mm(&self) -> f32 {
        let mut max_z = 0.0_f32;
        for inst in &self.instances {
            if let Some(proto) = self.part(inst.part_id) {
                let wb = inst.mesh_world_bounds(&proto.mesh);
                max_z = max_z.max(wb[1][2]);
            }
        }
        max_z
    }

    /// Total sintered volume of all placed instances in cubic millimetres.
    pub fn total_part_volume_mm3(&self) -> f64 {
        self.instances
            .iter()
            .filter_map(|inst| self.part(inst.part_id).map(|p| p.mesh.volume_mm3))
            .sum()
    }

    /// Sintered packing density (%) relative to the occupied build height (`W * D * max_Z`).
    pub fn packing_density_pct(&self) -> f64 {
        let max_z = f64::from(self.max_z_mm());
        if max_z <= 1e-6 || self.instances.is_empty() {
            return 0.0;
        }
        let [wx, wy, _] = self.machine.size_mm();
        let used_box_vol = f64::from(wx) * f64::from(wy) * max_z;
        (self.total_part_volume_mm3() / used_box_vol) * 100.0
    }

    /// Return `true` when `wb` lies completely inside the machine build envelope.
    pub fn is_bounds_on_bed(&self, wb: Aabb) -> bool {
        const EPS: f32 = 1e-2;
        let ([min_x, min_y], [max_x, max_y]) = self.bed_xy_bounds();
        let max_z = self.machine.size_mm()[2];
        wb[0][0] >= min_x - EPS
            && wb[1][0] <= max_x + EPS
            && wb[0][1] >= min_y - EPS
            && wb[1][1] <= max_y + EPS
            && wb[0][2] >= self.min_z_mm - EPS
            && wb[1][2] <= max_z + EPS
    }

    /// Compute build summary metrics for visible instances currently on the bed (inside the machine envelope),
    /// along with counts of visible instances outside the bed and hidden instances.
    pub fn bed_metrics(&self) -> BedMetrics {
        let mut on_bed_count = 0usize;
        let mut outside_count = 0usize;
        let mut hidden_count = 0usize;
        let mut unique_on_bed: HashSet<PartId> = HashSet::new();
        let mut volume_mm3 = 0.0_f64;
        let mut max_z_mm = 0.0_f32;

        for inst in &self.instances {
            if !self.is_instance_visible(inst) {
                hidden_count += 1;
                continue;
            }
            let Some(proto) = self.part(inst.part_id) else {
                continue;
            };
            let wb = inst.mesh_world_bounds(&proto.mesh);
            if self.is_bounds_on_bed(wb) {
                on_bed_count += 1;
                unique_on_bed.insert(inst.part_id);
                volume_mm3 += proto.mesh.volume_mm3;
                max_z_mm = max_z_mm.max(wb[1][2]);
            } else {
                outside_count += 1;
            }
        }

        let [wx, wy, _] = self.machine.size_mm();
        let packing_density_pct = if on_bed_count > 0 && max_z_mm > 1e-6 {
            let used_box_vol = f64::from(wx) * f64::from(wy) * f64::from(max_z_mm);
            if used_box_vol > 1e-6 {
                (volume_mm3 / used_box_vol) * 100.0
            } else {
                0.0
            }
        } else {
            0.0
        };

        BedMetrics {
            on_bed_count,
            on_bed_unique: unique_on_bed.len(),
            outside_count,
            hidden_count,
            volume_mm3,
            max_z_mm,
            packing_density_pct,
        }
    }

    /// Check whether an instance's world AABB lies inside the machine envelope with `wall_margin_mm`.
    pub fn is_instance_in_bounds(&self, id: InstanceId) -> bool {
        let Some(inst) = self.instances.iter().find(|i| i.id == id) else {
            return false;
        };
        let Some(proto) = self.part(inst.part_id) else {
            return false;
        };
        let [lo, hi] = inst.mesh_world_bounds(&proto.mesh);
        let ([x0, y0], [x1, y1]) = self.bed_xy_bounds();
        let [_, _, wz] = self.machine.size_mm();
        let m = self.wall_margin_mm.max(0.0);
        const EPS: f32 = 1e-3;
        lo[0] >= x0 + m - EPS
            && lo[1] >= y0 + m - EPS
            && lo[2] >= self.min_z_mm.max(0.0) - EPS
            && hi[0] <= x1 - m + EPS
            && hi[1] <= y1 - m + EPS
            && hi[2] <= wz - m + EPS
    }

    /// Check whether an instance's lowest world Z is on or above `self.min_z_mm` (default `0.0`).
    pub fn is_instance_above_floor(&self, id: InstanceId) -> bool {
        let Some(inst) = self.instances.iter().find(|i| i.id == id) else {
            return false;
        };
        let Some(proto) = self.part(inst.part_id) else {
            return false;
        };
        self.world_bounds_above_floor(inst.mesh_world_bounds(&proto.mesh))
    }

    /// Check whether a world-space bounding box rests on or above `self.min_z_mm` (default `0.0`).
    pub fn world_bounds_above_floor(&self, wb: Aabb) -> bool {
        const EPS: f32 = 1e-3;
        wb[0][2] >= self.min_z_mm.max(0.0) - EPS
    }

    fn with_instance_bounds_mut(
        &mut self,
        id: InstanceId,
        f: impl FnOnce(&mut PartInstance, Aabb) -> bool,
    ) -> bool {
        let Some(idx) = self.instances.iter().position(|i| i.id == id) else {
            return false;
        };
        let Some(mesh) = self.part(self.instances[idx].part_id).map(|p| Arc::clone(&p.mesh)) else {
            return false;
        };
        let inst = &mut self.instances[idx];
        let wb = inst.mesh_world_bounds(&mesh);
        f(inst, wb)
    }

    /// Lift an instance vertically if its lowest world Z is below `self.min_z_mm`.
    ///
    /// Returns `true` when the instance was adjusted.
    pub fn clamp_instance_above_floor(&mut self, id: InstanceId) -> bool {
        let floor_z = self.min_z_mm.max(0.0);
        self.with_instance_bounds_mut(id, |inst, wb| {
            if wb[0][2] < floor_z {
                inst.transform[2][3] += floor_z - wb[0][2];
                true
            } else {
                false
            }
        })
    }

    /// Return the lowest world-space Z coordinate of `id`, if found.
    pub fn instance_min_z(&self, id: InstanceId) -> Option<f32> {
        let inst = self.instances.iter().find(|i| i.id == id)?;
        let proto = self.part(inst.part_id)?;
        Some(inst.mesh_world_bounds(&proto.mesh)[0][2])
    }

    /// Shift `id` vertically so its lowest world-space Z is `0.0`, keeping X and Y unchanged.
    ///
    /// Returns `true` when the instance was found and adjusted.
    pub fn reset_instance_z_to_zero(&mut self, id: InstanceId) -> bool {
        self.with_instance_bounds_mut(id, |inst, wb| {
            let min_z = wb[0][2];
            if min_z.abs() > 1e-6 {
                inst.transform[2][3] -= min_z;
                true
            } else {
                false
            }
        })
    }

    /// Return `true` when `id` intersects the active [`NoBuildZone`] (including its `clearance_mm`).
    pub fn is_instance_in_no_build_zone(&self, id: InstanceId) -> bool {
        let Some(inst) = self.instances.iter().find(|i| i.id == id) else {
            return false;
        };
        self.instance_in_no_build_zone(inst)
    }

    /// Return `true` when `inst`'s exact triangle mesh intersects or comes within `clearance_mm`
    /// of the active [`NoBuildZone`] mesh (never using the part's AABB alone as a false positive).
    pub fn instance_in_no_build_zone(&self, inst: &PartInstance) -> bool {
        let Some(zone) = &self.no_build_zone else {
            return false;
        };
        if !zone.enabled {
            return false;
        }
        let Some(proto) = self.part(inst.part_id) else {
            return false;
        };
        let pad = zone.clearance_mm.max(0.0);
        let pad_sq = pad * pad;
        let wb = inst.mesh_world_bounds(&proto.mesh);
        let zb = zone.world_bounds();
        let wb_pad = [
            [wb[0][0] - pad, wb[0][1] - pad, wb[0][2] - pad],
            [wb[1][0] + pad, wb[1][1] + pad, wb[1][2] + pad],
        ];
        if !aabbs_overlap(wb_pad, zb) {
            return false;
        }

        let zb_pad = [
            [zb[0][0] - pad, zb[0][1] - pad, zb[0][2] - pad],
            [zb[1][0] + pad, zb[1][1] + pad, zb[1][2] + pad],
        ];
        let p_tf = inst.transform;
        let mut p_tris: Vec<([[f32; 3]; 3], Aabb)> = Vec::new();
        for tri in &proto.mesh.indices {
            let a = transform_point(&p_tf, proto.mesh.positions[tri[0] as usize]);
            let b = transform_point(&p_tf, proto.mesh.positions[tri[1] as usize]);
            let c = transform_point(&p_tf, proto.mesh.positions[tri[2] as usize]);
            let tb = tri_aabb(a, b, c);
            if aabbs_overlap(tb, zb_pad) {
                p_tris.push(([a, b, c], tb));
            }
        }

        let z_tf = zone.transform();
        let mut z_tris: Vec<([[f32; 3]; 3], Aabb)> = Vec::new();
        for tri in &zone.mesh.indices {
            let a = transform_point(&z_tf, zone.mesh.positions[tri[0] as usize]);
            let b = transform_point(&z_tf, zone.mesh.positions[tri[1] as usize]);
            let c = transform_point(&z_tf, zone.mesh.positions[tri[2] as usize]);
            let tb = tri_aabb(a, b, c);
            if aabbs_overlap(wb_pad, tb) {
                z_tris.push(([a, b, c], tb));
            }
        }

        for &(pt, pb) in &p_tris {
            let pb_pad = [
                [pb[0][0] - pad, pb[0][1] - pad, pb[0][2] - pad],
                [pb[1][0] + pad, pb[1][1] + pad, pb[1][2] + pad],
            ];
            for &(zt, zb_tri) in &z_tris {
                if !aabbs_overlap(pb_pad, zb_tri) {
                    continue;
                }
                if tri_tri_dist_sq(pt, zt) <= pad_sq + 1e-6 {
                    return true;
                }
            }
        }

        // Handle a part wholly contained inside a closed No-Build Zone.
        if let Some(first_local) = proto.mesh.positions.first() {
            let probe = transform_point(&p_tf, *first_local);
            if aabbs_overlap([probe, probe], zb) && point_inside_mesh_x_ray(probe, &zone.mesh, &z_tf) {
                return true;
            }
        }
        false
    }

    /// Drop an instance vertically so its lowest world Z rests at `self.min_z_mm`.
    pub fn drop_instance_to_floor(&mut self, id: InstanceId) -> bool {
        let floor_z = self.min_z_mm.max(0.0);
        self.with_instance_bounds_mut(id, |inst, wb| {
            inst.transform[2][3] += floor_z - wb[0][2];
            true
        })
    }

    /// Drop a group of instances together as a rigid unit so the lowest world Z across the
    /// entire group rests at `self.min_z_mm`, preserving relative Z offsets between parts.
    pub fn drop_instances_to_floor_as_group(&mut self, ids: &[InstanceId]) -> bool {
        let mut min_z = f32::INFINITY;
        let mut valid_ids = Vec::with_capacity(ids.len());
        for &id in ids {
            let Some(inst) = self.instances.iter().find(|i| i.id == id) else {
                continue;
            };
            let Some(proto) = self.part(inst.part_id) else {
                continue;
            };
            let wb = inst.mesh_world_bounds(&proto.mesh);
            min_z = min_z.min(wb[0][2]);
            valid_ids.push(id);
        }
        if valid_ids.is_empty() || !min_z.is_finite() {
            return false;
        }
        let floor_z = self.min_z_mm.max(0.0);
        let dz = floor_z - min_z;
        for id in valid_ids {
            if let Some(inst) = self.instances.iter_mut().find(|i| i.id == id) {
                inst.transform[2][3] += dz;
            }
        }
        true
    }

    /// Center an instance horizontally at the bed center without changing Z or rotation.
    pub fn center_instance_xy(&mut self, id: InstanceId) -> bool {
        let [tx_center, ty_center] = self.bed_center_xy();
        self.with_instance_bounds_mut(id, |inst, wb| {
            let cx = (wb[0][0] + wb[1][0]) * 0.5;
            let cy = (wb[0][1] + wb[1][1]) * 0.5;
            inst.transform[0][3] += tx_center - cx;
            inst.transform[1][3] += ty_center - cy;
            true
        })
    }

    /// Create a new project-tree group and return its [`GroupId`].
    pub fn create_group(&mut self, name: impl Into<String>) -> GroupId {
        let id = GroupId(self.next_group_id);
        self.next_group_id += 1;
        let raw = name.into();
        let trimmed = raw.trim();
        let clean = if trimmed.is_empty() {
            format!("Group {}", id.0)
        } else {
            trimmed.to_owned()
        };
        self.groups.push(PartGroup {
            id,
            name: clean,
            hidden: false,
        });
        id
    }

    /// Remove a group by [`GroupId`], ungrouping any member instances.
    pub fn remove_group(&mut self, id: GroupId) -> bool {
        let before = self.groups.len();
        self.groups.retain(|g| g.id != id);
        if self.groups.len() == before {
            return false;
        }
        for inst in &mut self.instances {
            if inst.group_id == Some(id) {
                inst.group_id = None;
            }
        }
        true
    }

    /// Remove all groups that currently contain zero instances. Returns the number removed.
    pub fn remove_empty_groups(&mut self) -> usize {
        let used: std::collections::HashSet<GroupId> = self.instances.iter().filter_map(|i| i.group_id).collect();
        let before = self.groups.len();
        self.groups.retain(|g| used.contains(&g.id));
        before - self.groups.len()
    }

    /// Toggle or set a group's `hidden` flag.
    pub fn set_group_hidden(&mut self, id: GroupId, hidden: bool) -> bool {
        let Some(group) = self.groups.iter_mut().find(|g| g.id == id) else {
            return false;
        };
        group.hidden = hidden;
        true
    }

    /// Identify groups that represent a Sinterbox cage enclosing one or more parts.
    ///
    /// A group qualifies when its name starts with `"Sinterbox"` (case-insensitive) and it
    /// contains a cage instance whose part name starts with `"Sinterbox"` plus at least one
    /// other non-cage instance.
    #[must_use]
    pub fn sinterbox_group_summaries(&self) -> std::collections::HashMap<GroupId, SinterboxGroupSummary> {
        let mut by_group: std::collections::HashMap<GroupId, (Option<InstanceId>, usize)> =
            self.groups.iter().map(|g| (g.id, (None, 0))).collect();
        if by_group.is_empty() {
            return std::collections::HashMap::new();
        }
        for inst in &self.instances {
            let Some(gid) = inst.group_id else {
                continue;
            };
            let Some((cage_id, enclosed)) = by_group.get_mut(&gid) else {
                continue;
            };
            let is_cage = self.part(inst.part_id).is_some_and(|p| {
                p.name.trim_start().to_ascii_lowercase().starts_with("sinterbox")
            });
            if is_cage && cage_id.is_none() {
                *cage_id = Some(inst.id);
            } else {
                *enclosed += 1;
            }
        }
        by_group
            .into_iter()
            .filter_map(|(gid, (cage_id, enclosed_count))| {
                let cage_instance_id = cage_id?;
                (enclosed_count > 0).then_some((
                    gid,
                    SinterboxGroupSummary {
                        cage_instance_id,
                        enclosed_count,
                    },
                ))
            })
            .collect()
    }

    /// Effective post-processing & quoting parameters for `inst` (instance override if set,
    /// otherwise its prototype's `quoting`).
    #[must_use]
    pub fn effective_instance_quoting<'a>(
        &'a self,
        inst: &'a PartInstance,
    ) -> Option<&'a PartQuotingParams> {
        inst.quoting
            .as_ref()
            .or_else(|| self.part(inst.part_id).map(|p| &p.quoting))
    }

    /// Assign or clear an instance's group membership.
    pub fn set_instance_group(&mut self, inst_id: InstanceId, group_id: Option<GroupId>) -> bool {
        if let Some(gid) = group_id
            && !self.groups.iter().any(|g| g.id == gid)
        {
            return false;
        }
        let Some(inst) = self.instances.iter_mut().find(|i| i.id == inst_id) else {
            return false;
        };
        inst.group_id = group_id;
        true
    }

    /// Set `hidden` on a single instance.
    pub fn set_instance_hidden(&mut self, inst_id: InstanceId, hidden: bool) -> bool {
        let Some(inst) = self.instances.iter_mut().find(|i| i.id == inst_id) else {
            return false;
        };
        inst.hidden = hidden;
        true
    }

    /// Set `transparent` (50% opacity) on a single instance.
    pub fn set_instance_transparent(&mut self, inst_id: InstanceId, transparent: bool) -> bool {
        let Some(inst) = self.instances.iter_mut().find(|i| i.id == inst_id) else {
            return false;
        };
        inst.transparent = transparent;
        true
    }

    /// Set or clear custom RGB display `color` on a single instance.
    pub fn set_instance_color(&mut self, inst_id: InstanceId, color: Option<[u8; 3]>) -> bool {
        let Some(inst) = self.instances.iter_mut().find(|i| i.id == inst_id) else {
            return false;
        };
        inst.color = color;
        true
    }

    fn rotate_instance_around_center(
        &mut self,
        inst_id: InstanceId,
        compute_next: impl FnOnce(&PartInstance) -> Option<Transform3x4>,
    ) -> bool {
        let Some(part_id) = self.instances.iter().find(|i| i.id == inst_id).map(|i| i.part_id) else {
            return false;
        };
        let Some(bounds) = self.part(part_id).map(|p| p.mesh.bounds) else {
            return false;
        };
        let local_center = [
            (bounds[0][0] + bounds[1][0]) * 0.5,
            (bounds[0][1] + bounds[1][1]) * 0.5,
            (bounds[0][2] + bounds[1][2]) * 0.5,
        ];
        let Some(inst) = self.instances.iter_mut().find(|i| i.id == inst_id) else {
            return false;
        };
        let Some(next) = compute_next(inst) else {
            return false;
        };
        let center_before = transform_point(&inst.transform, local_center);
        inst.transform = next;
        let center_after = transform_point(&inst.transform, local_center);
        inst.transform[0][3] += center_before[0] - center_after[0];
        inst.transform[1][3] += center_before[1] - center_after[1];
        inst.transform[2][3] += center_before[2] - center_after[2];
        true
    }

    /// Rotate `inst_id` so the face with `local_normal` points along `-Z` (`[0, 0, -1]`),
    /// keeping the instance's local bounding-box center fixed in world space.
    pub fn align_instance_face_to_neg_z(&mut self, inst_id: InstanceId, local_normal: [f32; 3]) -> bool {
        use rapier3d::glamx::{Mat3, Quat, Vec3};
        self.rotate_instance_around_center(inst_id, |inst| {
            let r_old = linear_mat3(&inst.transform);
            let wn = r_old * Vec3::from(local_normal);
            if wn.length() < 1e-6 {
                return None;
            }
            let wn = wn.normalize();
            let target = Vec3::new(0.0, 0.0, -1.0);
            let q = if wn.dot(target) < -0.999_999 {
                Mat3::from_rotation_x(std::f32::consts::PI)
            } else {
                Mat3::from_quat(Quat::from_rotation_arc(wn, target))
            };
            let r = q * r_old;
            Some([
                [r.x_axis.x, r.y_axis.x, r.z_axis.x, 0.0],
                [r.x_axis.y, r.y_axis.y, r.z_axis.y, 0.0],
                [r.x_axis.z, r.y_axis.z, r.z_axis.z, 0.0],
            ])
        })
    }

    /// Scale `inst_id`'s mesh by `factors = [sx, sy, sz]` (> 0) around its local bounding-box center.
    ///
    /// If other instances share the same `PartId`, a new `PartProto` is created for `inst_id`
    /// so un-selected siblings stay untouched. Returns the `PartId` holding the scaled mesh.
    pub fn scale_instance(&mut self, inst_id: InstanceId, factors: [f32; 3]) -> Result<PartId> {
        if factors.iter().any(|f| !f.is_finite() || *f <= 1e-6) {
            return Err(NestCraftError::InvalidInput(
                "Scale factors must be finite positive numbers".to_owned(),
            ));
        }
        let old_part_id = self
            .instances
            .iter()
            .find(|i| i.id == inst_id)
            .map(|i| i.part_id)
            .ok_or_else(|| NestCraftError::InvalidInput(format!("unknown instance id {}", inst_id.0)))?;
        let proto = self
            .part(old_part_id)
            .cloned()
            .ok_or_else(|| NestCraftError::InvalidInput(format!("unknown part id {}", old_part_id.0)))?;

        let b = proto.mesh.bounds;
        let lc = [
            (b[0][0] + b[1][0]) * 0.5,
            (b[0][1] + b[1][1]) * 0.5,
            (b[0][2] + b[1][2]) * 0.5,
        ];
        let scaled_positions: Vec<[f32; 3]> = proto
            .mesh
            .positions
            .iter()
            .map(|p| {
                [
                    lc[0] + (p[0] - lc[0]) * factors[0],
                    lc[1] + (p[1] - lc[1]) * factors[1],
                    lc[2] + (p[2] - lc[2]) * factors[2],
                ]
            })
            .collect();
        let scaled_mesh = Arc::new(TriMesh::from_indexed(scaled_positions, proto.mesh.indices.clone())?);
        let target_part_id = self.add_part(proto.name, scaled_mesh);
        if let Some(new_proto) = self.parts.iter_mut().find(|p| p.id == target_part_id) {
            new_proto.default_constraint = proto.default_constraint;
            new_proto.quoting = proto.quoting;
        }
        if let Some(inst) = self.instances.iter_mut().find(|i| i.id == inst_id) {
            inst.part_id = target_part_id;
        }
        self.prune_unused_parts();
        self.clamp_instance_above_floor(inst_id);
        Ok(target_part_id)
    }

    /// Split disconnected shells of `inst_id` into separate parts/instances, optionally keeping the source.
    pub fn split_instance_shells_with_options(
        &mut self,
        inst_id: InstanceId,
        keep_source: bool,
    ) -> Result<Vec<InstanceId>> {
        let src = self
            .instances
            .iter()
            .find(|i| i.id == inst_id)
            .cloned()
            .ok_or_else(|| NestCraftError::InvalidInput(format!("unknown instance id {}", inst_id.0)))?;
        let proto = self
            .part(src.part_id)
            .cloned()
            .ok_or_else(|| NestCraftError::InvalidInput(format!("unknown part id {}", src.part_id.0)))?;
        let shells = crate::manifold::split_shells(&proto.mesh)?;
        if shells.len() <= 1 {
            return Ok(Vec::new());
        }
        if !keep_source {
            self.remove_instance(inst_id);
        }
        let mut created = Vec::with_capacity(shells.len());
        for (idx, shell_mesh) in shells.into_iter().enumerate() {
            let name = format!("{} [Shell {}]", proto.name, idx + 1);
            let pid = self.add_part(name, Arc::new(shell_mesh));
            if let Some(new_proto) = self.parts.iter_mut().find(|p| p.id == pid) {
                new_proto.default_constraint = proto.default_constraint;
                new_proto.quoting = proto.quoting.clone();
            }
            let new_id = self.add_instance(pid, src.transform)?;
            if let Some(new_inst) = self.instances.iter_mut().find(|i| i.id == new_id) {
                new_inst.constraint = src.constraint;
                new_inst.locked = src.locked;
                new_inst.hidden = src.hidden;
                new_inst.transparent = src.transparent;
                new_inst.color = src.color;
                new_inst.group_id = src.group_id;
                new_inst.quoting = src.quoting.clone();
            }
            created.push(new_id);
        }
        Ok(created)
    }

    /// Merge 2 or more instances into a single combined part/instance in world coordinates,
    /// optionally keeping the source instances.
    pub fn merge_instances_with_options(&mut self, ids: &[InstanceId], keep_sources: bool) -> Result<InstanceId> {
        let id_set: std::collections::HashSet<InstanceId> = ids.iter().copied().collect();
        let sources: Vec<PartInstance> = self
            .instances
            .iter()
            .filter(|i| id_set.contains(&i.id))
            .cloned()
            .collect();
        if sources.len() < 2 {
            return Err(NestCraftError::InvalidInput(
                "Select at least 2 parts to merge".to_owned(),
            ));
        }

        let mut positions = Vec::new();
        let mut indices = Vec::new();
        let mut first_name = None;
        for src in &sources {
            let proto = self
                .part(src.part_id)
                .ok_or_else(|| NestCraftError::InvalidInput(format!("unknown part id {}", src.part_id.0)))?;
            if first_name.is_none() {
                first_name = Some(proto.name.clone());
            }
            let base = u32::try_from(positions.len())
                .map_err(|_| NestCraftError::InvalidInput("merged mesh vertex count overflow".to_owned()))?;
            for &p in &proto.mesh.positions {
                positions.push(transform_point(&src.transform, p));
            }
            for &[a, b, c] in &proto.mesh.indices {
                indices.push([a + base, b + base, c + base]);
            }
        }

        let merged_mesh = TriMesh::from_indexed(positions, indices)?;
        let name = format!("{} (Merged)", first_name.unwrap_or_else(|| "Part".to_owned()));
        let pid = self.add_part(name, Arc::new(merged_mesh));
        let new_id = self.add_instance(pid, IDENTITY_TRANSFORM)?;

        let shared_group = sources.first().and_then(|s| s.group_id).filter(|gid| {
            sources.iter().all(|s| s.group_id == Some(*gid))
        });
        let shared_color = sources.first().and_then(|s| s.color).filter(|col| {
            sources.iter().all(|s| s.color == Some(*col))
        });
        let all_transparent = sources.iter().all(|s| s.transparent);
        if let Some(new_inst) = self.instances.iter_mut().find(|i| i.id == new_id) {
            new_inst.group_id = shared_group;
            new_inst.color = shared_color;
            new_inst.transparent = all_transparent;
        }
        if !keep_sources {
            for src in &sources {
                self.remove_instance(src.id);
            }
        }
        Ok(new_id)
    }

    /// Look up a placed instance by [`InstanceId`].
    pub fn instance(&self, id: InstanceId) -> Option<&PartInstance> {
        self.instances.iter().find(|i| i.id == id)
    }

    /// Insert a world-space mesh produced by a boolean operation into the build job,
    /// optionally removing the participating source instances.
    pub fn apply_boolean_result(
        &mut self,
        source_ids: &[InstanceId],
        target_id: InstanceId,
        op_suffix: &str,
        mesh: TriMesh,
        keep_originals: bool,
    ) -> Result<InstanceId> {
        let target_inst = self.instance(target_id).cloned();
        let target_name = target_inst
            .as_ref()
            .and_then(|inst| self.part(inst.part_id))
            .map(|p| p.name.clone())
            .unwrap_or_else(|| "Part".to_owned());

        let sources: Vec<PartInstance> = self
            .instances
            .iter()
            .filter(|i| source_ids.contains(&i.id))
            .cloned()
            .collect();

        let name = format!("{target_name} ({op_suffix})");
        let pid = self.add_part(name, Arc::new(mesh));
        let new_id = self.add_instance(pid, IDENTITY_TRANSFORM)?;

        let shared_group = target_inst.as_ref().and_then(|t| t.group_id).or_else(|| {
            sources.first().and_then(|s| s.group_id).filter(|gid| {
                sources.iter().all(|s| s.group_id == Some(*gid))
            })
        });
        let inherited_color = target_inst.as_ref().and_then(|t| t.color);
        let inherited_transparent = target_inst.as_ref().is_some_and(|t| t.transparent);
        if let Some(new_inst) = self.instances.iter_mut().find(|i| i.id == new_id) {
            new_inst.group_id = shared_group;
            new_inst.color = inherited_color;
            new_inst.transparent = inherited_transparent;
        }

        if !keep_originals {
            for &id in source_ids {
                self.remove_instance(id);
            }
        }
        Ok(new_id)
    }

    /// Insert world-space positive (`+`) and/or negative (`-`) meshes produced by a plane split
    /// into the build job, optionally removing the source instances that were split.
    pub fn apply_split_results(
        &mut self,
        entries: Vec<(InstanceId, Option<TriMesh>, Option<TriMesh>)>,
        keep_originals: bool,
    ) -> Result<Vec<InstanceId>> {
        let mut created_ids: Vec<InstanceId> = Vec::new();
        let mut to_remove: Vec<InstanceId> = Vec::new();

        for (source_id, positive, negative) in entries {
            if positive.is_none() && negative.is_none() {
                continue;
            }
            let src_inst = self.instance(source_id).cloned();
            let base_name = src_inst
                .as_ref()
                .and_then(|inst| self.part(inst.part_id))
                .map(|p| p.name.clone())
                .unwrap_or_else(|| "Part".to_owned());
            let inherited_group = src_inst.as_ref().and_then(|s| s.group_id);
            let inherited_color = src_inst.as_ref().and_then(|s| s.color);
            let inherited_transparent = src_inst.as_ref().is_some_and(|s| s.transparent);
            let inherited_quoting = src_inst
                .as_ref()
                .and_then(|s| self.effective_instance_quoting(s).cloned())
                .unwrap_or_default();

            for (mesh_opt, suffix) in [(positive, "+"), (negative, "-")] {
                if let Some(mesh) = mesh_opt {
                    let name = format!("{base_name} ({suffix})");
                    let pid = self.add_part(name, Arc::new(mesh));
                    if let Some(part) = self.part_mut(pid) {
                        part.quoting = inherited_quoting.clone();
                        part.quoting.cut_and_glued = true;
                    }
                    let new_id = self.add_instance(pid, IDENTITY_TRANSFORM)?;
                    if let Some(new_inst) = self.instances.iter_mut().find(|i| i.id == new_id) {
                        new_inst.group_id = inherited_group;
                        new_inst.color = inherited_color;
                        new_inst.transparent = inherited_transparent;
                    }
                    created_ids.push(new_id);
                }
            }
            if !keep_originals {
                to_remove.push(source_id);
            }
        }

        for id in to_remove {
            self.remove_instance(id);
        }

        Ok(created_ids)
    }

    /// Return `true` when `inst` is visible (neither itself nor its group is hidden).
    pub fn is_instance_visible(&self, inst: &PartInstance) -> bool {
        if inst.hidden {
            return false;
        }
        if let Some(gid) = inst.group_id
            && let Some(group) = self.groups.iter().find(|g| g.id == gid)
        {
            return !group.hidden;
        }
        true
    }
}

pub fn aabbs_overlap(a: Aabb, b: Aabb) -> bool {
    a[0][0] <= b[1][0]
        && a[1][0] >= b[0][0]
        && a[0][1] <= b[1][1]
        && a[1][1] >= b[0][1]
        && a[0][2] <= b[1][2]
        && a[1][2] >= b[0][2]
}

pub(crate) fn tri_aabb(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> Aabb {
    [
        [a[0].min(b[0]).min(c[0]), a[1].min(b[1]).min(c[1]), a[2].min(b[2]).min(c[2])],
        [a[0].max(b[0]).max(c[0]), a[1].max(b[1]).max(c[1]), a[2].max(b[2]).max(c[2])],
    ]
}

#[inline]
fn parry_tri(tri: [[f32; 3]; 3]) -> rapier3d::parry::shape::Triangle {
    use rapier3d::glamx::Vec3;
    rapier3d::parry::shape::Triangle::new(
        Vec3::from_array(tri[0]),
        Vec3::from_array(tri[1]),
        Vec3::from_array(tri[2]),
    )
}

pub(crate) fn point_tri_dist_sq(p: [f32; 3], tri: [[f32; 3]; 3]) -> f32 {
    point_tri_closest(p, tri).1
}

pub(crate) fn point_tri_closest(p: [f32; 3], tri: [[f32; 3]; 3]) -> ([f32; 3], f32) {
    use rapier3d::glamx::Vec3;
    use rapier3d::parry::query::PointQuery;
    let pv = Vec3::from_array(p);
    let proj = parry_tri(tri).project_local_point(pv, true).point;
    (proj.to_array(), pv.distance_squared(proj))
}

pub(crate) fn seg_intersects_tri_point(p0: [f32; 3], p1: [f32; 3], tri: [[f32; 3]; 3]) -> Option<[f32; 3]> {
    use rapier3d::glamx::Vec3;
    use rapier3d::parry::query::{Ray, RayCast};
    let a = Vec3::from_array(p0);
    let dir = Vec3::from_array(p1) - a;
    if dir.length_squared() <= 1e-18 {
        return None;
    }
    let ray = Ray::new(a, dir);
    let t = parry_tri(tri).cast_local_ray(&ray, 1.0 + 1e-6, false)?;
    if t < -1e-6 {
        return None;
    }
    Some((a + dir * t.clamp(0.0, 1.0)).to_array())
}

pub(crate) fn tri_tri_closest_points(t1: [[f32; 3]; 3], t2: [[f32; 3]; 3]) -> ([f32; 3], [f32; 3], f32) {
    use rapier3d::parry::query::{ClosestPoints, closest_points};
    use rapier3d::prelude::Pose;
    let shape1 = parry_tri(t1);
    let shape2 = parry_tri(t2);
    match closest_points(&Pose::IDENTITY, &shape1, &Pose::IDENTITY, &shape2, f32::MAX) {
        Ok(ClosestPoints::Intersecting) => {
            for i in 0..3 {
                if let Some(p) = seg_intersects_tri_point(t1[i], t1[(i + 1) % 3], t2) {
                    return (p, p, 0.0);
                }
                if let Some(p) = seg_intersects_tri_point(t2[i], t2[(i + 1) % 3], t1) {
                    return (p, p, 0.0);
                }
            }
            let c = [
                (t1[0][0] + t1[1][0] + t1[2][0]) / 3.0,
                (t1[0][1] + t1[1][1] + t1[2][1]) / 3.0,
                (t1[0][2] + t1[1][2] + t1[2][2]) / 3.0,
            ];
            (c, c, 0.0)
        }
        Ok(ClosestPoints::WithinMargin(p1, p2)) => (p1.to_array(), p2.to_array(), p1.distance_squared(p2)),
        Ok(ClosestPoints::Disjoint) | Err(_) => {
            let p1 = t1[0];
            let (p2, d2) = point_tri_closest(p1, t2);
            (p1, p2, d2)
        }
    }
}

pub(crate) fn tri_tri_intersect_segment(t1: [[f32; 3]; 3], t2: [[f32; 3]; 3]) -> Option<([f32; 3], [f32; 3])> {
    use rapier3d::glamx::Vec3;
    let mut pts = [[0.0_f32; 3]; 2];
    let mut count = 0usize;
    let mut push_pt = |p: [f32; 3]| -> Option<([f32; 3], [f32; 3])> {
        if count == 0 {
            pts[0] = p;
            count = 1;
        } else if count == 1 && Vec3::from_array(p).distance_squared(Vec3::from_array(pts[0])) > 1e-6 {
            pts[1] = p;
            count = 2;
            return Some((pts[0], pts[1]));
        }
        None
    };
    for i in 0..3 {
        if let Some(p) = seg_intersects_tri_point(t1[i], t1[(i + 1) % 3], t2)
            && let Some(seg) = push_pt(p)
        {
            return Some(seg);
        }
    }
    for i in 0..3 {
        if let Some(p) = seg_intersects_tri_point(t2[i], t2[(i + 1) % 3], t1)
            && let Some(seg) = push_pt(p)
        {
            return Some(seg);
        }
    }
    None
}

pub(crate) fn tri_tri_dist_sq(t1: [[f32; 3]; 3], t2: [[f32; 3]; 3]) -> f32 {
    tri_tri_closest_points(t1, t2).2
}

pub(crate) fn point_inside_mesh_x_ray(p: [f32; 3], mesh: &TriMesh, tf: &Transform3x4) -> bool {
    use rapier3d::glamx::Vec3;
    use rapier3d::parry::query::{Ray, RayCast};
    let ray = Ray::new(Vec3::from_array(p), Vec3::X);
    let mut hits = 0usize;
    for tri in &mesh.indices {
        let a = transform_point(tf, mesh.positions[tri[0] as usize]);
        let b = transform_point(tf, mesh.positions[tri[1] as usize]);
        let c = transform_point(tf, mesh.positions[tri[2] as usize]);
        if let Some(t) = parry_tri([a, b, c]).cast_local_ray(&ray, f32::MAX, false)
            && t > 1e-6
        {
            hits += 1;
        }
    }
    hits % 2 == 1
}

/// Compose two 3x4 affine transforms (`a * b`).
#[inline]
pub fn compose_transform(a: &Transform3x4, b: &Transform3x4) -> Transform3x4 {
    let mut out = [[0.0_f32; 4]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
        out[r][3] = a[r][0] * b[0][3] + a[r][1] * b[1][3] + a[r][2] * b[2][3] + a[r][3];
    }
    out
}

#[inline]
fn translation_transform(t: [f32; 3]) -> Transform3x4 {
    [
        [1.0, 0.0, 0.0, t[0]],
        [0.0, 1.0, 0.0, t[1]],
        [0.0, 0.0, 1.0, t[2]],
    ]
}

/// Mapping from a single merged proxy instance back to all original member instances of a group.
#[derive(Debug, Clone)]
pub(crate) struct RigidGroupProxy {
    pub(crate) proxy_instance_id: InstanceId,
    pub(crate) origin: [f32; 3],
    /// `(orig_instance_index, orig_instance_id, orig_transform)` for every member in the group.
    pub(crate) members: Vec<(usize, InstanceId, Transform3x4)>,
}

impl RigidGroupProxy {
    /// Compute a member's new world transform given the proxy's current world transform.
    #[inline]
    pub(crate) fn member_transform(
        &self,
        proxy_tf: &Transform3x4,
        orig_member_tf: &Transform3x4,
    ) -> Transform3x4 {
        let neg_origin = translation_transform([-self.origin[0], -self.origin[1], -self.origin[2]]);
        let delta = compose_transform(proxy_tf, &neg_origin);
        compose_transform(&delta, orig_member_tf)
    }
}

/// Mapping metadata paired with a [`RigidGroupProxyJob`] so live callbacks and final transform
/// write-back can borrow the mapping immutably while `proxy_job` is mutated by the nester.
pub(crate) struct RigidGroupProxyMap {
    /// Non-proxied `(orig_instance_index, proxy_instance_id)` pairs.
    pub(crate) direct_instances: Vec<(usize, InstanceId)>,
    /// Merged multi-member groups.
    pub(crate) groups: Vec<RigidGroupProxy>,
}

/// Temporary proxy [`BuildJob`] where every movable multi-part group is merged into a single
/// rigid assembly so 2D and 3D auto-nesting move grouped parts together instead of splitting them.
pub(crate) struct RigidGroupProxyJob {
    pub(crate) proxy_job: BuildJob,
    pub(crate) proxy_selected: Option<std::collections::HashSet<InstanceId>>,
    pub(crate) map: RigidGroupProxyMap,
}

impl RigidGroupProxyJob {
    /// Build a proxy job when `job` has at least one movable multi-member group.
    /// Returns `None` when no grouping proxy is needed (zero overhead fast path).
    pub(crate) fn build(
        job: &BuildJob,
        selected_only: bool,
        selected: Option<&std::collections::HashSet<InstanceId>>,
    ) -> Option<Self> {
        use std::collections::{HashMap, HashSet};

        if job.groups.is_empty() {
            return None;
        }
        let sel_filter = selected_only
            .then_some(selected)
            .flatten()
            .filter(|s| !s.is_empty());

        let mut visible_by_group: HashMap<GroupId, Vec<usize>> = HashMap::new();
        for (idx, inst) in job.instances.iter().enumerate() {
            if !job.is_instance_visible(inst) {
                continue;
            }
            if let Some(gid) = inst.group_id {
                visible_by_group.entry(gid).or_default().push(idx);
            }
        }

        let mut movable_groups: Vec<(GroupId, Vec<usize>)> = Vec::new();
        let mut locked_group_ids: HashSet<GroupId> = HashSet::new();
        let mut proxied_member_indices: HashSet<usize> = HashSet::new();

        for group in &job.groups {
            let Some(members) = visible_by_group.get(&group.id) else {
                continue;
            };
            if members.len() < 2 {
                continue;
            }
            let any_locked = members.iter().any(|&i| job.instances[i].locked);
            if any_locked {
                locked_group_ids.insert(group.id);
                continue;
            }
            let group_selected = sel_filter
                .is_none_or(|sel| members.iter().any(|&i| sel.contains(&job.instances[i].id)));
            if group_selected {
                for &i in members {
                    proxied_member_indices.insert(i);
                }
                movable_groups.push((group.id, members.clone()));
            }
        }

        if movable_groups.is_empty() {
            return None;
        }

        let mut proxy_job = BuildJob::new(job.machine.clone());
        proxy_job.clearance_mm = job.clearance_mm;
        proxy_job.wall_margin_mm = job.wall_margin_mm;
        proxy_job.min_z_mm = job.min_z_mm;
        proxy_job.bed_origin = job.bed_origin;
        proxy_job.material_id = job.material_id.clone();
        proxy_job.no_build_zone = job.no_build_zone.clone();

        let mut part_id_map: HashMap<PartId, PartId> = HashMap::with_capacity(job.parts.len());
        for part in &job.parts {
            let new_pid = proxy_job.add_part(part.name.clone(), Arc::clone(&part.mesh));
            part_id_map.insert(part.id, new_pid);
        }

        let mut direct_instances = Vec::new();
        let mut proxy_selected_set: HashSet<InstanceId> = HashSet::new();

        for (idx, inst) in job.instances.iter().enumerate() {
            if proxied_member_indices.contains(&idx) || !job.is_instance_visible(inst) {
                continue;
            }
            let Some(&mapped_pid) = part_id_map.get(&inst.part_id) else {
                continue;
            };
            let Ok(new_iid) = proxy_job.add_instance(mapped_pid, inst.transform) else {
                continue;
            };
            if let Some(pinst) = proxy_job.instances.last_mut() {
                let force_locked = inst
                    .group_id
                    .is_some_and(|gid| locked_group_ids.contains(&gid));
                pinst.locked = inst.locked || force_locked;
                pinst.constraint = inst.constraint;
                pinst.hidden = false;
            }
            if sel_filter.is_some_and(|sel| sel.contains(&inst.id)) {
                proxy_selected_set.insert(new_iid);
            }
            direct_instances.push((idx, new_iid));
        }

        let mut groups = Vec::with_capacity(movable_groups.len());
        for (gid, members) in movable_groups {
            let mut min = [f32::INFINITY; 3];
            let mut max = [f32::NEG_INFINITY; 3];
            let mut total_verts = 0usize;
            let mut total_tris = 0usize;
            for &idx in &members {
                let inst = &job.instances[idx];
                if let Some(proto) = job.part(inst.part_id) {
                    let wb = inst.mesh_world_bounds(&proto.mesh);
                    for k in 0..3 {
                        min[k] = min[k].min(wb[0][k]);
                        max[k] = max[k].max(wb[1][k]);
                    }
                    total_verts = total_verts.saturating_add(proto.mesh.positions.len());
                    total_tris = total_tris.saturating_add(proto.mesh.indices.len());
                }
            }
            if !min.iter().all(|v| v.is_finite()) || !max.iter().all(|v| v.is_finite()) || total_tris == 0 {
                continue;
            }
            let origin = [(min[0] + max[0]) * 0.5, (min[1] + max[1]) * 0.5, min[2]];
            let mut positions: Vec<[f32; 3]> = Vec::with_capacity(total_verts);
            let mut indices: Vec<[u32; 3]> = Vec::with_capacity(total_tris);
            let mut member_records = Vec::with_capacity(members.len());
            let mut merged_constraint = RotationConstraint::Free;

            for &idx in &members {
                let inst = &job.instances[idx];
                let Some(proto) = job.part(inst.part_id) else {
                    continue;
                };
                let Ok(base_v) = u32::try_from(positions.len()) else {
                    continue;
                };
                for p in &proto.mesh.positions {
                    let wp = transform_point(&inst.transform, *p);
                    positions.push([wp[0] - origin[0], wp[1] - origin[1], wp[2] - origin[2]]);
                }
                for &[a, b, c] in &proto.mesh.indices {
                    if let (Some(na), Some(nb), Some(nc)) =
                        (a.checked_add(base_v), b.checked_add(base_v), c.checked_add(base_v))
                    {
                        indices.push([na, nb, nc]);
                    }
                }
                merged_constraint = match (merged_constraint, inst.constraint) {
                    (RotationConstraint::Fixed, _) | (_, RotationConstraint::Fixed) => {
                        RotationConstraint::Fixed
                    }
                    (RotationConstraint::ZOnly, _) | (_, RotationConstraint::ZOnly) => {
                        RotationConstraint::ZOnly
                    }
                    (RotationConstraint::Free, RotationConstraint::Free) => {
                        RotationConstraint::Free
                    }
                };
                member_records.push((idx, inst.id, inst.transform));
            }
            if member_records.is_empty() {
                continue;
            }
            let Ok(merged_mesh) = TriMesh::from_indexed(positions, indices) else {
                continue;
            };
            let proxy_pid = proxy_job.add_part(format!("__rigid_group_{}", gid.0), Arc::new(merged_mesh));
            let Ok(proxy_iid) = proxy_job.add_instance(proxy_pid, translation_transform(origin)) else {
                continue;
            };
            if let Some(pinst) = proxy_job.instances.last_mut() {
                pinst.constraint = merged_constraint;
            }
            if sel_filter.is_some() {
                proxy_selected_set.insert(proxy_iid);
            }
            groups.push(RigidGroupProxy {
                proxy_instance_id: proxy_iid,
                origin,
                members: member_records,
            });
        }

        if groups.is_empty() {
            return None;
        }

        Some(Self {
            proxy_job,
            proxy_selected: sel_filter.map(|_| proxy_selected_set),
            map: RigidGroupProxyMap {
                direct_instances,
                groups,
            },
        })
    }
}

impl RigidGroupProxyMap {
    /// Expand a live `(proxy_instance_id, transform)` list into original `job` instance transforms.
    pub(crate) fn map_live_transforms(
        &self,
        orig_job: &BuildJob,
        live: &[(InstanceId, Transform3x4)],
    ) -> Vec<(InstanceId, Transform3x4)> {
        let mut out = Vec::with_capacity(live.len());
        for &(pid, tf) in live {
            if let Some(group) = self.groups.iter().find(|g| g.proxy_instance_id == pid) {
                for &(_, orig_id, orig_tf) in &group.members {
                    out.push((orig_id, group.member_transform(&tf, &orig_tf)));
                }
            } else if let Some(&(orig_idx, _)) = self.direct_instances.iter().find(|&&(_, p)| p == pid)
                && let Some(orig_inst) = orig_job.instances.get(orig_idx)
            {
                out.push((orig_inst.id, tf));
            }
        }
        out
    }

    /// Write all final transforms from `proxy_job` back into `orig_job`.
    /// Returns `(placed_extra, overflow_extra)` adjustment counts for multi-member groups.
    pub(crate) fn apply_back(
        &self,
        proxy_job: &BuildJob,
        orig_job: &mut BuildJob,
        is_placed: impl Fn(&BuildJob, &PartInstance) -> bool,
    ) -> (usize, usize) {
        for &(orig_idx, proxy_iid) in &self.direct_instances {
            if let Some(pinst) = proxy_job.instance(proxy_iid)
                && let Some(orig) = orig_job.instances.get_mut(orig_idx)
            {
                orig.transform = pinst.transform;
            }
        }
        let mut placed_extra = 0usize;
        let mut overflow_extra = 0usize;
        for group in &self.groups {
            let Some(pinst) = proxy_job.instance(group.proxy_instance_id) else {
                continue;
            };
            let extra = group.members.len().saturating_sub(1);
            if is_placed(proxy_job, pinst) {
                placed_extra += extra;
            } else {
                overflow_extra += extra;
            }
            for &(orig_idx, _, orig_tf) in &group.members {
                if let Some(orig) = orig_job.instances.get_mut(orig_idx) {
                    orig.transform = group.member_transform(&pinst.transform, &orig_tf);
                }
            }
        }
        (placed_extra, overflow_extra)
    }
}

#[cfg(test)]
#[path = "tests/model.rs"]
mod tests;
