//! Parts Library: parametric shape builder and permanent STL storage.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use nestcraft_core::io::stl;
use nestcraft_core::model::TriMesh;
use nestcraft_core::primitives::ParametricShape;

use crate::app::{NestCraftApp, nestcraft_data_dir};

/// Metadata for a permanently stored STL part in the NestCraft Parts Library.
#[derive(Debug, Clone)]
pub(crate) struct LibraryPartEntry {
    pub(crate) name: String,
    pub(crate) path: PathBuf,
    pub(crate) dims_mm: [f32; 3],
    pub(crate) triangle_count: usize,
}

/// UI and persistent cache state for the Parts Library modal.
#[derive(Debug)]
pub(crate) struct LibraryState {
    pub(crate) open: bool,
    pub(crate) tab_idx: usize,
    pub(crate) shape_idx: usize,
    pub(crate) custom_name: String,
    // Box
    pub(crate) box_w: f32,
    pub(crate) box_d: f32,
    pub(crate) box_h: f32,
    // Cylinder
    pub(crate) cyl_d: f32,
    pub(crate) cyl_h: f32,
    pub(crate) cyl_segments: u32,
    // Polygon prism
    pub(crate) poly_sides: u32,
    pub(crate) poly_d: f32,
    pub(crate) poly_h: f32,
    // Tube
    pub(crate) tube_outer_d: f32,
    pub(crate) tube_inner_d: f32,
    pub(crate) tube_h: f32,
    pub(crate) tube_segments: u32,
    // Sphere
    pub(crate) sphere_d: f32,
    pub(crate) sphere_segments: u32,
    // Dogbone (ISO 527)
    pub(crate) dogbone_length: f32,
    pub(crate) dogbone_gauge_w: f32,
    pub(crate) dogbone_tab_w: f32,
    pub(crate) dogbone_gauge_l: f32,
    pub(crate) dogbone_radius: f32,
    pub(crate) dogbone_thickness: f32,
    // Saved STLs
    pub(crate) entries: Vec<LibraryPartEntry>,
    pub(crate) selected_entry_idx: Option<usize>,
    pub(crate) cached_stl_preview: Option<(PathBuf, Arc<TriMesh>)>,
    pub(crate) preview: crate::ui_modals::preview::MeshPreviewState,
    pub(crate) loaded: bool,
    pub(crate) scan_gen: u64,
    pub(crate) scan_rx: Option<std::sync::mpsc::Receiver<(u64, Vec<LibraryPartEntry>)>>,
    pub(crate) last_error: Option<String>,
}

impl Default for LibraryState {
    fn default() -> Self {
        Self {
            open: false,
            tab_idx: 0,
            shape_idx: 0,
            custom_name: String::new(),
            box_w: 30.0,
            box_d: 20.0,
            box_h: 25.0,
            cyl_d: 20.0,
            cyl_h: 30.0,
            cyl_segments: 48,
            poly_sides: 6,
            poly_d: 25.0,
            poly_h: 15.0,
            tube_outer_d: 25.0,
            tube_inner_d: 15.0,
            tube_h: 20.0,
            tube_segments: 48,
            sphere_d: 25.0,
            sphere_segments: 32,
            dogbone_length: 150.0,
            dogbone_gauge_w: 10.0,
            dogbone_tab_w: 20.0,
            dogbone_gauge_l: 60.0,
            dogbone_radius: 60.0,
            dogbone_thickness: 4.0,
            entries: Vec::new(),
            selected_entry_idx: None,
            cached_stl_preview: None,
            preview: crate::ui_modals::preview::MeshPreviewState::default(),
            loaded: false,
            scan_gen: 0,
            scan_rx: None,
            last_error: None,
        }
    }
}

impl LibraryState {
    /// Build the [`ParametricShape`] currently configured in the modal.
    pub(crate) fn current_shape(&self) -> ParametricShape {
        match self.shape_idx {
            1 => ParametricShape::Cylinder {
                diameter_mm: self.cyl_d,
                height_mm: self.cyl_h,
                segments: self.cyl_segments,
            },
            2 => ParametricShape::Polygon {
                sides: self.poly_sides,
                diameter_mm: self.poly_d,
                height_mm: self.poly_h,
            },
            3 => ParametricShape::Tube {
                outer_diameter_mm: self.tube_outer_d,
                inner_diameter_mm: self.tube_inner_d,
                height_mm: self.tube_h,
                segments: self.tube_segments,
            },
            4 => ParametricShape::Sphere {
                diameter_mm: self.sphere_d,
                segments: self.sphere_segments,
            },
            5 => ParametricShape::Dogbone {
                length_mm: self.dogbone_length,
                gauge_width_mm: self.dogbone_gauge_w,
                tab_width_mm: self.dogbone_tab_w,
                gauge_length_mm: self.dogbone_gauge_l,
                shoulder_radius_mm: self.dogbone_radius,
                thickness_mm: self.dogbone_thickness,
            },
            _ => ParametricShape::Box {
                width_mm: self.box_w,
                depth_mm: self.box_d,
                height_mm: self.box_h,
            },
        }
    }

    /// Resolve the display name for the current parametric shape.
    pub(crate) fn effective_name(&self) -> String {
        let trimmed = self.custom_name.trim();
        if trimmed.is_empty() {
            self.current_shape().default_name()
        } else {
            trimmed.to_owned()
        }
    }
}

/// Directory for permanently stored NestCraft library STLs.
pub(crate) fn library_dir() -> Option<PathBuf> {
    nestcraft_data_dir().map(|d| d.join("library"))
}

fn sanitize_library_stem(name: &str) -> String {
    let cleaned: String = name
        .trim()
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | ' ' | '.') {
                c
            } else {
                '_'
            }
        })
        .collect();
    let trimmed = cleaned.trim_matches([' ', '.']);
    if trimmed.is_empty() {
        "library_part".to_owned()
    } else {
        trimmed.to_owned()
    }
}

fn unique_stl_path(dir: &Path, stem: &str) -> PathBuf {
    let base = sanitize_library_stem(stem);
    let candidate = dir.join(format!("{base}.stl"));
    if !candidate.exists() {
        return candidate;
    }
    for n in 2..10_000 {
        let numbered = dir.join(format!("{base}_{n}.stl"));
        if !numbered.exists() {
            return numbered;
        }
    }
    dir.join(format!("{base}_new.stl"))
}

/// Scan `dir` for `.stl` files and return sorted [`LibraryPartEntry`] metadata.
pub(crate) fn load_library_entries_from_dir(dir: &Path) -> Vec<LibraryPartEntry> {
    let Ok(read_dir) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut entries = Vec::new();
    for item in read_dir.flatten() {
        let path = item.path();
        let is_stl = path
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("stl"));
        if !is_stl || !path.is_file() {
            continue;
        }
        let Ok(bytes) = std::fs::read(&path) else {
            continue;
        };
        let Ok(mesh) = stl::parse_stl(&bytes) else {
            continue;
        };
        let name = path
            .file_stem()
            .and_then(|s| s.to_str())
            .map_or_else(|| "Library Part".to_owned(), str::to_owned);
        entries.push(LibraryPartEntry {
            name,
            path,
            dims_mm: mesh.dimensions(),
            triangle_count: mesh.indices.len(),
        });
    }
    entries.sort_by_key(|a| a.name.to_lowercase());
    entries
}

/// Save `mesh` permanently as a binary STL in `dir`.
pub(crate) fn save_mesh_to_library_dir(
    dir: &Path,
    name: &str,
    mesh: &TriMesh,
) -> Result<LibraryPartEntry, String> {
    std::fs::create_dir_all(dir)
        .map_err(|e| format!("Failed to create library folder {}: {e}", dir.display()))?;
    let bytes = stl::write_binary_stl(mesh, None)
        .map_err(|e| format!("Failed to encode STL: {e}"))?;
    let out_path = unique_stl_path(dir, name);
    std::fs::write(&out_path, &bytes)
        .map_err(|e| format!("Failed to write {}: {e}", out_path.display()))?;
    let saved_name = out_path
        .file_stem()
        .and_then(|s| s.to_str())
        .map_or_else(|| name.to_owned(), str::to_owned);
    Ok(LibraryPartEntry {
        name: saved_name,
        path: out_path,
        dims_mm: mesh.dimensions(),
        triangle_count: mesh.indices.len(),
    })
}

/// Validate an external STL file and copy it permanently into `dir`.
pub(crate) fn import_stl_to_library_dir(
    dir: &Path,
    src_path: &Path,
) -> Result<LibraryPartEntry, String> {
    let bytes = std::fs::read(src_path)
        .map_err(|e| format!("Failed to read {}: {e}", src_path.display()))?;
    let mesh = stl::parse_stl(&bytes)
        .map_err(|e| format!("Invalid STL {}: {e}", src_path.display()))?;
    let stem = src_path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("library_part");
    save_mesh_to_library_dir(dir, stem, &mesh)
}

/// Remove a permanently stored STL entry from disk.
pub(crate) fn delete_library_entry(entry: &LibraryPartEntry) -> Result<(), String> {
    std::fs::remove_file(&entry.path)
        .map_err(|e| format!("Failed to delete {}: {e}", entry.path.display()))
}

impl NestCraftApp {
    /// Open the Parts Library modal and refresh saved entries in the background if needed.
    pub(crate) fn open_library_dialog(&mut self) {
        self.library.open = true;
        self.library.last_error = None;
    }

    /// Start a background scan of the permanent library directory on disk.
    pub(crate) fn refresh_library_entries(&mut self, ctx: &egui::Context) {
        let Some(dir) = library_dir() else {
            self.library.entries.clear();
            self.library.loaded = true;
            self.library.scan_rx = None;
            return;
        };
        self.library.scan_gen = self.library.scan_gen.wrapping_add(1);
        let scan_id = self.library.scan_gen;
        let (tx, rx) = std::sync::mpsc::channel();
        self.library.scan_rx = Some(rx);
        self.library.loaded = true;
        let ctx_bg = ctx.clone();
        if std::thread::Builder::new()
            .name("nestcraft-library-scan".into())
            .spawn(move || {
                let entries = load_library_entries_from_dir(&dir);
                let _ = tx.send((scan_id, entries));
                ctx_bg.request_repaint();
            })
            .is_err()
        {
            self.library.scan_rx = None;
            self.library.entries = library_dir()
                .map(|d| load_library_entries_from_dir(&d))
                .unwrap_or_default();
        }
    }

    /// Poll any in-flight background library scan and apply its results.
    pub(crate) fn poll_library_scan(&mut self) {
        let Some(rx) = &self.library.scan_rx else {
            return;
        };
        match rx.try_recv() {
            Ok((scan_id, entries)) => {
                if scan_id == self.library.scan_gen {
                    self.library.entries = entries;
                    self.library.scan_rx = None;
                }
            }
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                self.library.scan_rx = None;
            }
            Err(std::sync::mpsc::TryRecvError::Empty) => {}
        }
    }

    /// Insert a mesh from the Library onto the build floor with undo support.
    pub(crate) fn insert_library_mesh(&mut self, name: String, mesh: TriMesh) {
        self.push_undo();
        let pid = self.job.add_part(name.clone(), Arc::new(mesh));
        if let Ok(iid) = self.job.add_instance_on_floor_next(pid) {
            self.select_instance(Some(iid));
            self.status = format!("Added {name}");
            self.mark_dirty();
        }
    }

    /// Build the currently configured parametric shape and insert it into the chamber.
    pub(crate) fn add_current_parametric_part(&mut self) {
        let shape = self.library.current_shape();
        let name = self.library.effective_name();
        match nestcraft_core::primitives::generate_primitive_mesh(&shape) {
            Ok(mesh) => {
                self.library.last_error = None;
                self.insert_library_mesh(name, mesh);
            }
            Err(e) => {
                let msg = e.to_string();
                self.library.last_error = Some(msg.clone());
                self.status = msg;
            }
        }
    }

    fn save_to_library(&mut self, op: impl FnOnce(&Path) -> Result<LibraryPartEntry, String>) {
        let Some(dir) = library_dir() else {
            self.library.last_error = Some("No local data directory available".to_owned());
            return;
        };
        match op(&dir) {
            Ok(entry) => {
                self.library.last_error = None;
                self.status = format!("Saved {} to Library", entry.name);
                // Mark stale so the modal rescans on a background thread next frame.
                self.library.loaded = false;
            }
            Err(err) => self.library.last_error = Some(err),
        }
    }

    /// Build the currently configured parametric shape and save it permanently to the library.
    pub(crate) fn save_current_parametric_to_library(&mut self) {
        let shape = self.library.current_shape();
        let name = self.library.effective_name();
        match nestcraft_core::primitives::generate_primitive_mesh(&shape) {
            Ok(mesh) => self.save_to_library(|dir| save_mesh_to_library_dir(dir, &name, &mesh)),
            Err(e) => self.library.last_error = Some(e.to_string()),
        }
    }

    /// Import an STL file into permanent library storage.
    pub(crate) fn import_stl_to_library(&mut self, src_path: &Path) {
        self.save_to_library(|dir| import_stl_to_library_dir(dir, src_path));
    }

    /// Save the currently selected chamber part permanently to the library.
    pub(crate) fn save_selected_part_to_library(&mut self) {
        let Some(inst_id) = self.selected else {
            return;
        };
        let Some(inst) = self.job.instances.iter().find(|i| i.id == inst_id) else {
            return;
        };
        let Some(part) = self.job.part(inst.part_id) else {
            return;
        };
        let (name, mesh) = (part.name.clone(), part.mesh.clone());
        self.save_to_library(|dir| save_mesh_to_library_dir(dir, &name, &mesh));
    }

    /// Insert a saved library STL entry into the chamber.
    pub(crate) fn insert_library_entry(&mut self, entry: &LibraryPartEntry) {
        match std::fs::read(&entry.path)
            .map_err(|e| format!("Failed to read {}: {e}", entry.path.display()))
            .and_then(|bytes| {
                stl::parse_stl(&bytes)
                    .map_err(|e| format!("Invalid STL {}: {e}", entry.path.display()))
            }) {
            Ok(mesh) => {
                self.library.last_error = None;
                self.insert_library_mesh(entry.name.clone(), mesh);
            }
            Err(err) => {
                self.library.last_error = Some(err);
            }
        }
    }
}
