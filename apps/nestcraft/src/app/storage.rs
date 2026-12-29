//! Machine presets, atomic file persistence, slug/date formatting, thumbnails, and rotation math.

#[allow(unused_imports)]
use super::*;

pub(crate) fn default_true() -> bool {
    true
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub(crate) struct NoBuildZoneConfig {
    pub(crate) name: String,
    pub(crate) position: [f32; 3],
    pub(crate) rotation_deg: [f32; 3],
    pub(crate) clearance_mm: f32,
    pub(crate) enabled: bool,
    pub(crate) visible: bool,
    #[serde(default = "default_true")]
    pub(crate) locked: bool,
}

impl From<&NoBuildZone> for NoBuildZoneConfig {
    fn from(z: &NoBuildZone) -> Self {
        Self {
            name: z.name.clone(),
            position: z.position,
            rotation_deg: z.rotation_deg,
            clearance_mm: z.clearance_mm,
            enabled: z.enabled,
            visible: z.visible,
            locked: z.locked,
        }
    }
}

pub(crate) const MACHINE_SLOT_COUNT: usize = 6;
pub(crate) const P100_MACHINE_SLOT: usize = 2;
#[cfg(test)]
pub(crate) const CUSTOM_MACHINE_SLOT: usize = 5;
pub(crate) const MACHINE_PRESETS_SLS_FILE: &str = "machines_sls.json";
pub(crate) const MACHINE_PRESETS_SLA_FILE: &str = "machines_sla.json";
pub(crate) const LEGACY_MACHINE_PRESETS_FILE: &str = "machines.json";
pub(crate) const TIME_MODELS_FILE: &str = "time_models.json";
pub(crate) const TIME_HISTORY_FILE: &str = "time_history.json";
/// Effective Formiga P110 / P110 Velocis / P100 build envelope after scaling (`mm`).
pub(crate) const FORMIGA_EFFECTIVE_SIZE_MM: [f32; 3] = [195.0, 240.0, 300.0];
pub(crate) const FORMIGA_WALL_MARGIN_MM: f32 = 10.0;
pub(crate) const FARSOON_WALL_MARGIN_MM: f32 = 19.0;
pub(crate) const SLA_DEFAULT_WALL_MARGIN_MM: f32 = 5.0;
pub(crate) const SLA_DEFAULT_CLEARANCE_MM: f32 = 7.0;
pub(crate) const CURRENT_MACHINE_PRESET_VERSION: u32 = 6;
pub(crate) const CURRENT_SLA_MACHINE_PRESET_VERSION: u32 = 1;

/// Default network IP address for each built-in machine slot (from shop wiki).
pub(crate) fn default_ip_for_slot(slot: usize) -> Option<&'static str> {
    match slot {
        0 => Some("192.115.0.101"),
        1 => Some("192.115.0.105"),
        2 => Some("192.115.0.100"),
        3 => Some("192.115.0.180"),
        4 => Some("192.115.0.169"),
        _ => None,
    }
}

pub(crate) fn slot_supports_no_build_zone(slot: usize) -> bool {
    slot != P100_MACHINE_SLOT
}

pub(crate) fn slot_supports_no_build_zone_for_studio(
    studio: nestcraft_core::studio::ProcessStudio,
    slot: usize,
) -> bool {
    match studio {
        nestcraft_core::studio::ProcessStudio::Sls => slot_supports_no_build_zone(slot),
        nestcraft_core::studio::ProcessStudio::Sla => true,
    }
}

/// Fixed material ID for machines locked to a single powder (SLS), or `None` when selectable.
pub(crate) fn slot_fixed_material_id(slot: usize) -> Option<&'static str> {
    match slot {
        0 | 1 => Some("pa2200"),
        P100_MACHINE_SLOT => Some("pa3200gb"),
        _ => None,
    }
}

/// Studio-aware fixed material ID. SLA presets default to their vat resin but remain selectable.
pub(crate) fn slot_fixed_material_id_for_studio(
    studio: nestcraft_core::studio::ProcessStudio,
    slot: usize,
) -> Option<&'static str> {
    match studio {
        nestcraft_core::studio::ProcessStudio::Sls => slot_fixed_material_id(slot),
        nestcraft_core::studio::ProcessStudio::Sla => None,
    }
}

fn normalize_sls_presets_slice(presets: &mut [MachinePresetConfig]) {
    for (slot, preset) in presets.iter_mut().enumerate() {
        if let Some(fixed) = slot_fixed_material_id(slot) {
            preset.material_id = fixed.to_owned();
        }
        if preset.version < 2 && matches!(slot, 0 | 1 | P100_MACHINE_SLOT) {
            preset.size_mm = FORMIGA_EFFECTIVE_SIZE_MM;
        }
        if preset.version < 3 {
            match slot {
                0 | 1 | P100_MACHINE_SLOT => preset.wall_margin_mm = FORMIGA_WALL_MARGIN_MM,
                3 | 4 => preset.wall_margin_mm = FARSOON_WALL_MARGIN_MM,
                _ => {}
            }
        }
        if preset.version < 4 && matches!(slot, 3 | 4) && preset.z_warning_threshold_mm.is_none() {
            preset.z_warning_threshold_mm = Some(520.0);
        }
        if preset.version < 5 && preset.ip_address.is_none() {
            preset.ip_address = default_ip_for_slot(slot).map(str::to_owned);
        }
        if preset.version < 6 && matches!(slot, 3 | 4) && (preset.wall_margin_mm - 17.0).abs() < 1e-3 {
            preset.wall_margin_mm = FARSOON_WALL_MARGIN_MM;
        }
        if preset.layer_height_mm.is_none() {
            preset.layer_height_mm = Some(0.10);
        }
        preset.version = CURRENT_MACHINE_PRESET_VERSION;
    }
}

#[cfg(test)]
fn normalize_machine_presets(presets: &mut [MachinePresetConfig; MACHINE_SLOT_COUNT]) {
    normalize_sls_presets_slice(presets);
}

fn normalize_sla_presets_vec(presets: &mut Vec<MachinePresetConfig>) {
    let defaults = default_sla_machine_presets();
    if presets.len() < defaults.len() {
        for missing in defaults.into_iter().skip(presets.len()) {
            presets.push(missing);
        }
    }
    let defaults = default_sla_machine_presets();
    for (slot, preset) in presets.iter_mut().enumerate() {
        if preset.supported_layer_heights_mm.is_empty()
            && let Some(def) = defaults.get(slot)
        {
            preset.supported_layer_heights_mm = def.supported_layer_heights_mm.clone();
        }
        let lh = preset
            .layer_height_mm
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or(0.10)
            .clamp(0.02, 0.50);
        preset.layer_height_mm = Some(lh);
        preset.version = CURRENT_SLA_MACHINE_PRESET_VERSION;
    }
}

fn default_preset_material_id() -> String {
    "pa2200".to_owned()
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub(crate) struct MachinePresetConfig {
    pub(crate) name: String,
    pub(crate) size_mm: [f32; 3],
    pub(crate) wall_margin_mm: f32,
    pub(crate) min_z_mm: f32,
    pub(crate) clearance_mm: f32,
    #[serde(default)]
    pub(crate) bed_origin: BedOrigin,
    #[serde(default = "default_preset_material_id")]
    pub(crate) material_id: String,
    #[serde(default)]
    pub(crate) z_warning_threshold_mm: Option<f32>,
    #[serde(default)]
    pub(crate) ip_address: Option<String>,
    #[serde(default)]
    pub(crate) layer_height_mm: Option<f32>,
    #[serde(default)]
    pub(crate) supported_layer_heights_mm: Vec<f32>,
    #[serde(default)]
    pub(crate) version: u32,
}

impl MachinePresetConfig {
    /// Active layer height in millimetres (clamped to a safe finite range).
    pub(crate) fn effective_layer_height_mm(
        &self,
        studio: nestcraft_core::studio::ProcessStudio,
    ) -> f32 {
        self.layer_height_mm
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or_else(|| studio.default_layer_mm())
            .clamp(0.02, 0.50)
    }

    /// Short display label for the top-bar segmented machine selector.
    pub(crate) fn short_label(&self, is_custom_slot: bool) -> String {
        if is_custom_slot {
            return "Custom".to_owned();
        }
        let n = self.name.trim();
        if let Some(rest) = n.strip_prefix("EOS Formiga ") {
            return rest.to_owned();
        }
        if let Some(rest) = n.strip_prefix("Farsoon ") {
            return rest.to_owned();
        }
        if n.is_empty() {
            "Machine".to_owned()
        } else {
            n.to_owned()
        }
    }
}

pub(crate) fn default_machine_presets() -> [MachinePresetConfig; MACHINE_SLOT_COUNT] {
    [
        MachinePresetConfig {
            name: "EOS Formiga P110".to_owned(),
            size_mm: FORMIGA_EFFECTIVE_SIZE_MM,
            wall_margin_mm: FORMIGA_WALL_MARGIN_MM,
            min_z_mm: 0.0,
            clearance_mm: 2.5,
            bed_origin: BedOrigin::FrontLeft,
            material_id: "pa2200".to_owned(),
            z_warning_threshold_mm: None,
            ip_address: default_ip_for_slot(0).map(str::to_owned),
            layer_height_mm: Some(0.10),
            supported_layer_heights_mm: vec![0.10],
            version: CURRENT_MACHINE_PRESET_VERSION,
        },
        MachinePresetConfig {
            name: "EOS Formiga P110 Velocis".to_owned(),
            size_mm: FORMIGA_EFFECTIVE_SIZE_MM,
            wall_margin_mm: FORMIGA_WALL_MARGIN_MM,
            min_z_mm: 0.0,
            clearance_mm: 2.5,
            bed_origin: BedOrigin::FrontLeft,
            material_id: "pa2200".to_owned(),
            z_warning_threshold_mm: None,
            ip_address: default_ip_for_slot(1).map(str::to_owned),
            layer_height_mm: Some(0.10),
            supported_layer_heights_mm: vec![0.10],
            version: CURRENT_MACHINE_PRESET_VERSION,
        },
        MachinePresetConfig {
            name: "EOS Formiga P100".to_owned(),
            size_mm: FORMIGA_EFFECTIVE_SIZE_MM,
            wall_margin_mm: FORMIGA_WALL_MARGIN_MM,
            min_z_mm: 0.0,
            clearance_mm: 2.5,
            bed_origin: BedOrigin::FrontLeft,
            material_id: "pa3200gb".to_owned(),
            z_warning_threshold_mm: None,
            ip_address: default_ip_for_slot(2).map(str::to_owned),
            layer_height_mm: Some(0.10),
            supported_layer_heights_mm: vec![0.10],
            version: CURRENT_MACHINE_PRESET_VERSION,
        },
        MachinePresetConfig {
            name: "Farsoon HT403P".to_owned(),
            size_mm: MachineProfile::FarsoonHT403P.size_mm(),
            wall_margin_mm: FARSOON_WALL_MARGIN_MM,
            min_z_mm: 0.0,
            clearance_mm: 2.5,
            bed_origin: BedOrigin::Center,
            material_id: "pa2200".to_owned(),
            z_warning_threshold_mm: Some(520.0),
            ip_address: default_ip_for_slot(3).map(str::to_owned),
            layer_height_mm: Some(0.10),
            supported_layer_heights_mm: vec![0.10],
            version: CURRENT_MACHINE_PRESET_VERSION,
        },
        MachinePresetConfig {
            name: "Farsoon SS403P".to_owned(),
            size_mm: MachineProfile::FarsoonHT403P.size_mm(),
            wall_margin_mm: FARSOON_WALL_MARGIN_MM,
            min_z_mm: 0.0,
            clearance_mm: 2.5,
            bed_origin: BedOrigin::Center,
            material_id: "fs3300".to_owned(),
            z_warning_threshold_mm: Some(520.0),
            ip_address: default_ip_for_slot(4).map(str::to_owned),
            layer_height_mm: Some(0.10),
            supported_layer_heights_mm: vec![0.10],
            version: CURRENT_MACHINE_PRESET_VERSION,
        },
        MachinePresetConfig {
            name: "Custom SLS".to_owned(),
            size_mm: [250.0, 250.0, 300.0],
            wall_margin_mm: 5.0,
            min_z_mm: 0.0,
            clearance_mm: 2.5,
            bed_origin: BedOrigin::FrontLeft,
            material_id: "pa2200".to_owned(),
            z_warning_threshold_mm: None,
            ip_address: None,
            layer_height_mm: Some(0.10),
            supported_layer_heights_mm: vec![0.06, 0.10, 0.12, 0.15],
            version: CURRENT_MACHINE_PRESET_VERSION,
        },
    ]
}

/// Default SLA department machine presets imported from `SLA DEP MACHINES.xlsx` (6 printers + Custom SLA).
pub(crate) fn default_sla_machine_presets() -> Vec<MachinePresetConfig> {
    let mk = |name: &str,
              size_mm: [f32; 3],
              material_id: &str,
              layers: Vec<f32>|
     -> MachinePresetConfig {
        MachinePresetConfig {
            name: name.to_owned(),
            size_mm,
            wall_margin_mm: SLA_DEFAULT_WALL_MARGIN_MM,
            min_z_mm: 0.0,
            clearance_mm: SLA_DEFAULT_CLEARANCE_MM,
            bed_origin: BedOrigin::FrontLeft,
            material_id: material_id.to_owned(),
            z_warning_threshold_mm: None,
            ip_address: None,
            layer_height_mm: Some(0.10),
            supported_layer_heights_mm: layers,
            version: CURRENT_SLA_MACHINE_PRESET_VERSION,
        }
    };
    vec![
        mk("VIPER 1", [250.0, 250.0, 130.0], "sla_9120", vec![0.10]),
        mk("VIPER 2", [250.0, 250.0, 60.0], "sla_18420", vec![0.10]),
        mk("VIPER 3", [250.0, 250.0, 290.0], "sla_xmen", vec![0.10]),
        mk("NEO E", [450.0, 450.0, 410.0], "sla_taurus", vec![0.05, 0.10, 0.15]),
        mk("NEO S", [450.0, 450.0, 210.0], "sla_evolve", vec![0.05, 0.10, 0.15, 0.20]),
        mk(
            "RAPLASS 700",
            [700.0, 700.0, 410.0],
            "sla_bio_clear",
            vec![0.05, 0.10, 0.15, 0.20],
        ),
        mk(
            "Custom SLA",
            [250.0, 250.0, 250.0],
            "sla_9120",
            vec![0.05, 0.10, 0.15, 0.20],
        ),
    ]
}

pub(crate) fn default_machine_presets_for_studio(
    studio: nestcraft_core::studio::ProcessStudio,
) -> Vec<MachinePresetConfig> {
    match studio {
        nestcraft_core::studio::ProcessStudio::Sls => default_machine_presets().to_vec(),
        nestcraft_core::studio::ProcessStudio::Sla => default_sla_machine_presets(),
    }
}

pub(crate) const RECENT_JOBS_FILE: &str = "recent_jobs.json";
pub(crate) const MAX_RECENT_JOBS: usize = 12;

pub(crate) fn load_recent_jobs_from_dir(dir: &Path) -> Vec<PathBuf> {
    let Ok(bytes) = std::fs::read(dir.join(RECENT_JOBS_FILE)) else {
        return Vec::new();
    };
    serde_json::from_slice::<Vec<PathBuf>>(&bytes).unwrap_or_default()
}

/// Write `bytes` to `path` via a sibling temporary file and atomic rename so a mid-write failure never truncates an existing file.
pub(crate) fn write_bytes_atomic(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    use std::io::Write as _;
    let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) else {
        return std::fs::write(path, bytes);
    };
    let stem = path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| "file".to_owned());
    let tmp = parent.join(format!(".{stem}.tmp.{}", std::process::id()));
    let write_res = (|| -> std::io::Result<()> {
        let mut f = std::fs::File::create(&tmp)?;
        f.write_all(bytes)?;
        f.sync_all()?;
        Ok(())
    })();
    if let Err(e) = write_res {
        let _ = std::fs::remove_file(&tmp);
        return Err(e);
    }
    let mut rename_res = std::fs::rename(&tmp, path);
    #[cfg(windows)]
    if rename_res.is_err() {
        // Retry briefly for transient antivirus/indexer locks without ever deleting `path`.
        for delay_ms in [5_u64, 15, 30, 60] {
            std::thread::sleep(std::time::Duration::from_millis(delay_ms));
            rename_res = std::fs::rename(&tmp, path);
            if rename_res.is_ok() {
                break;
            }
        }
    }
    if let Err(err) = rename_res {
        let _ = std::fs::remove_file(&tmp);
        return Err(err);
    }
    Ok(())
}

/// Serialize `value` as pretty JSON and write it atomically to `dir/filename`.
pub(crate) fn save_json_atomic<T: serde::Serialize + ?Sized>(
    dir: &Path,
    filename: &str,
    value: &T,
) -> Result<(), String> {
    std::fs::create_dir_all(dir)
        .map_err(|e| format!("Failed to create {}: {e}", dir.display()))?;
    let json = serde_json::to_string_pretty(value)
        .map_err(|e| format!("Failed to serialize {filename}: {e}"))?;
    write_bytes_atomic(&dir.join(filename), json.as_bytes())
        .map_err(|e| format!("Failed to write {filename}: {e}"))
}

/// Serialize `value` as compact JSON (no pretty whitespace) and write it atomically.
pub(crate) fn save_json_compact_atomic<T: serde::Serialize + ?Sized>(
    dir: &Path,
    filename: &str,
    value: &T,
) -> Result<(), String> {
    std::fs::create_dir_all(dir)
        .map_err(|e| format!("Failed to create {}: {e}", dir.display()))?;
    let json = serde_json::to_vec(value)
        .map_err(|e| format!("Failed to serialize {filename}: {e}"))?;
    write_bytes_atomic(&dir.join(filename), &json)
        .map_err(|e| format!("Failed to write {filename}: {e}"))
}

/// Read and deserialize JSON from `dir/filename`, returning `None` if missing or invalid.
pub(crate) fn load_json_from_dir<T: serde::de::DeserializeOwned>(
    dir: &Path,
    filename: &str,
) -> Option<T> {
    let bytes = std::fs::read(dir.join(filename)).ok()?;
    serde_json::from_slice(&bytes).ok()
}

pub(crate) fn save_recent_jobs_to_dir(dir: &Path, paths: &[PathBuf]) -> Result<(), String> {
    save_json_atomic(dir, RECENT_JOBS_FILE, paths)
}

pub(crate) fn nestcraft_data_dir() -> Option<PathBuf> {
    #[cfg(target_os = "windows")]
    let base = std::env::var_os("LOCALAPPDATA").or_else(|| std::env::var_os("APPDATA"));
    #[cfg(not(target_os = "windows"))]
    let base = std::env::var_os("XDG_DATA_HOME").or_else(|| {
        std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/share").into_os_string())
    });
    base.map(|b| PathBuf::from(b).join("NestCraft"))
}

#[cfg(test)]
pub(crate) fn save_machine_presets_to_dir(
    dir: &Path,
    presets: &[MachinePresetConfig; MACHINE_SLOT_COUNT],
) -> Result<(), String> {
    save_json_atomic(dir, LEGACY_MACHINE_PRESETS_FILE, presets)
}

pub(crate) fn save_machine_presets_for_studio(
    dir: &Path,
    studio: nestcraft_core::studio::ProcessStudio,
    presets: &[MachinePresetConfig],
) -> Result<(), String> {
    let filename = match studio {
        nestcraft_core::studio::ProcessStudio::Sls => MACHINE_PRESETS_SLS_FILE,
        nestcraft_core::studio::ProcessStudio::Sla => MACHINE_PRESETS_SLA_FILE,
    };
    save_json_atomic(dir, filename, presets)
}

pub(crate) fn save_quoting_config_to_dir(
    dir: &Path,
    cfg: &nestcraft_core::report::QuotingConfig,
) -> Result<(), String> {
    save_json_atomic(dir, "quoting.json", cfg)
}

pub(crate) fn load_quoting_config_from_dir(
    dir: &Path,
) -> Option<nestcraft_core::report::QuotingConfig> {
    load_json_from_dir::<nestcraft_core::report::QuotingConfig>(dir, "quoting.json")
        .map(|c| c.sanitized())
}

#[cfg(test)]
pub(crate) fn load_machine_presets_from_dir(
    dir: &Path,
) -> Option<[MachinePresetConfig; MACHINE_SLOT_COUNT]> {
    let mut presets = load_json_from_dir::<[MachinePresetConfig; MACHINE_SLOT_COUNT]>(
        dir,
        MACHINE_PRESETS_SLS_FILE,
    )
    .or_else(|| {
        load_json_from_dir::<[MachinePresetConfig; MACHINE_SLOT_COUNT]>(
            dir,
            LEGACY_MACHINE_PRESETS_FILE,
        )
    })?;
    normalize_machine_presets(&mut presets);
    Some(presets)
}

pub(crate) fn load_machine_presets_for_studio(
    dir: &Path,
    studio: nestcraft_core::studio::ProcessStudio,
) -> Option<Vec<MachinePresetConfig>> {
    match studio {
        nestcraft_core::studio::ProcessStudio::Sls => {
            let mut presets = load_json_from_dir::<Vec<MachinePresetConfig>>(
                dir,
                MACHINE_PRESETS_SLS_FILE,
            )
            .or_else(|| {
                load_json_from_dir::<Vec<MachinePresetConfig>>(dir, LEGACY_MACHINE_PRESETS_FILE)
            })?;
            let defs = default_machine_presets();
            if presets.len() < MACHINE_SLOT_COUNT {
                for missing in defs.into_iter().skip(presets.len()) {
                    presets.push(missing);
                }
            }
            normalize_sls_presets_slice(&mut presets);
            Some(presets)
        }
        nestcraft_core::studio::ProcessStudio::Sla => {
            let mut presets =
                load_json_from_dir::<Vec<MachinePresetConfig>>(dir, MACHINE_PRESETS_SLA_FILE)?;
            normalize_sla_presets_vec(&mut presets);
            Some(presets)
        }
    }
}

pub(crate) fn load_time_store_from_dir(dir: &Path) -> nestcraft_core::time_model::TimeModelStore {
    let mut store = nestcraft_core::time_model::TimeModelStore::default();
    if let Some(models) = load_json_from_dir::<
        std::collections::BTreeMap<String, nestcraft_core::time_model::AdaptiveTimeModel>,
    >(dir, TIME_MODELS_FILE)
    {
        store.models = models;
    }
    if let Some(history) =
        load_json_from_dir::<Vec<nestcraft_core::time_model::BuildTimeRecord>>(dir, TIME_HISTORY_FILE)
    {
        store.history = history;
    }
    store.sanitize();
    store
}

pub(crate) fn save_time_store_to_dir(
    dir: &Path,
    store: &nestcraft_core::time_model::TimeModelStore,
) -> Result<(), String> {
    save_json_atomic(dir, TIME_MODELS_FILE, &store.models)?;
    save_json_atomic(dir, TIME_HISTORY_FILE, &store.history)?;
    Ok(())
}

#[cfg(test)]
pub(crate) fn no_build_zone_dir_for_slot(slot: usize) -> Option<PathBuf> {
    no_build_zone_dir_for_studio_slot(nestcraft_core::studio::ProcessStudio::Sls, slot)
}

pub(crate) fn no_build_zone_dir_for_studio_slot(
    studio: nestcraft_core::studio::ProcessStudio,
    slot: usize,
) -> Option<PathBuf> {
    match studio {
        nestcraft_core::studio::ProcessStudio::Sls => {
            let subdir = match slot {
                0 | 1 => "p110",
                2 => return None,
                3 => "ht403p",
                4 => "ss403p",
                _ => "custom",
            };
            nestcraft_data_dir().map(|d| d.join("no_build_zone").join(subdir))
        }
        nestcraft_core::studio::ProcessStudio::Sla => {
            let subdir = match slot {
                0 => "viper_1",
                1 => "viper_2",
                2 => "viper_3",
                3 => "neo_e",
                4 => "neo_s",
                5 => "raplass_700",
                _ => "custom",
            };
            nestcraft_data_dir().map(|d| d.join("no_build_zone_sla").join(subdir))
        }
    }
}

pub(crate) fn load_no_build_zone_for_studio_slot(
    studio: nestcraft_core::studio::ProcessStudio,
    slot: usize,
) -> Option<NoBuildZone> {
    if !slot_supports_no_build_zone_for_studio(studio, slot) {
        return None;
    }
    let dir = no_build_zone_dir_for_studio_slot(studio, slot)?;
    load_no_build_zone_from_dir(&dir)
}

pub(crate) fn sanitize_ascii_filename_part(s: &str) -> String {
    s.chars()
        .filter(|c| c.is_ascii())
        .map(|c| if c.is_ascii_alphanumeric() || matches!(c, '-' | '_') { c } else { '_' })
        .collect()
}

pub(crate) fn export_part_menu_label(selected_count: usize) -> &'static str {
    if selected_count > 1 {
        "Export Parts..."
    } else {
        "Export Part..."
    }
}

/// Format an elapsed duration in milliseconds using adaptive units:
/// `< 1 s` in ms (`"420 ms"`), `1 s .. < 1 min` in seconds (`"12.3 s"`),
/// and `>= 1 min` in minutes and seconds (`"2m 05s"`).
pub(crate) fn format_elapsed_ms(ms: u64) -> String {
    if ms < 1_000 {
        return format!("{ms} ms");
    }
    let tenths = ms.saturating_add(50) / 100;
    if tenths < 600 {
        let secs = tenths / 10;
        let frac = tenths % 10;
        format!("{secs}.{frac} s")
    } else {
        let total_secs = ms.saturating_add(500) / 1_000;
        let mins = total_secs / 60;
        let secs = total_secs % 60;
        format!("{mins}m {secs:02}s")
    }
}

#[derive(Clone, Copy)]
pub(crate) enum ColorMenuChoice {
    OpenPicker,
    AssignUnique,
    Set(Option<[u8; 3]>),
}

pub(crate) fn show_submenu(ui: &mut egui::Ui, label: &str, body: impl FnOnce(&mut egui::Ui)) {
    let btn = ui.add(egui::Button::new(format!("{label} ▸")));
    Container::new(ui.ctx(), Surface::Popup).submenu().show(ui, &btn, body);
}

pub(crate) fn show_color_submenu(ui: &mut egui::Ui) -> Option<ColorMenuChoice> {
    const PRESETS: &[(&str, [u8; 3])] = &[
        ("Red", [224, 72, 72]),
        ("Orange", [235, 140, 52]),
        ("Yellow", [235, 200, 56]),
        ("Green", [72, 188, 108]),
        ("Cyan", [56, 188, 212]),
        ("Blue", [72, 136, 236]),
        ("Purple", [168, 104, 232]),
        ("White", [232, 234, 238]),
    ];
    let mut choice = None;
    show_submenu(ui, "Color", |ui| {
        if ui.button("Assign Colors (Unique)").clicked() {
            choice = Some(ColorMenuChoice::AssignUnique);
            ui.close();
        }
        if ui.button("Color Picker...").clicked() {
            choice = Some(ColorMenuChoice::OpenPicker);
            ui.close();
        }
        ui.separator();
        for &(label, rgb) in PRESETS {
            let swatch = egui::RichText::new("■").color(egui::Color32::from_rgb(rgb[0], rgb[1], rgb[2]));
            ui.horizontal(|ui| {
                ui.label(swatch);
                if ui.button(label).clicked() {
                    choice = Some(ColorMenuChoice::Set(Some(rgb)));
                    ui.close();
                }
            });
        }
        ui.separator();
        if ui.button("Reset Default").clicked() {
            choice = Some(ColorMenuChoice::Set(None));
            ui.close();
        }
    });
    choice
}

pub(crate) const THUMB_PX: usize = 48;

pub(crate) fn render_part_thumbnail(mesh: &TriMesh) -> egui::ColorImage {
    let mut rgba = vec![0_u8; THUMB_PX * THUMB_PX * 4];
    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        return egui::ColorImage::from_rgba_unmultiplied([THUMB_PX, THUMB_PX], &rgba);
    }
    let right = [0.707_106_77_f32, -0.707_106_77, 0.0];
    let up = [-0.408_248_3_f32, -0.408_248_3, 0.816_496_6];
    let fwd = [0.577_350_26_f32, 0.577_350_26, 0.577_350_26];
    let light = [0.35_f32, -0.25, 0.90];
    let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

    let mut min_u = f32::INFINITY;
    let mut max_u = f32::NEG_INFINITY;
    let mut min_v = f32::INFINITY;
    let mut max_v = f32::NEG_INFINITY;
    let p_step = (mesh.positions.len() / 2000).max(1);
    for p in mesh.positions.iter().step_by(p_step) {
        let u = dot(*p, right);
        let v = dot(*p, up);
        min_u = min_u.min(u);
        max_u = max_u.max(u);
        min_v = min_v.min(v);
        max_v = max_v.max(v);
    }
    let span = (max_u - min_u).max(max_v - min_v).max(1e-4);
    let pad = (THUMB_PX as f32 * 0.06).max(1.5);
    let usable = THUMB_PX as f32 - 2.0 * pad;
    let scale = usable / span;
    let cx = (min_u + max_u) * 0.5;
    let cy = (min_v + max_v) * 0.5;
    let half = THUMB_PX as f32 * 0.5;
    let project = |p: [f32; 3]| -> [f32; 3] {
        [
            half + (dot(p, right) - cx) * scale,
            half - (dot(p, up) - cy) * scale,
            dot(p, fwd),
        ]
    };

    let mut zbuf = [f32::NEG_INFINITY; THUMB_PX * THUMB_PX];
    let t_step = (mesh.indices.len() / 500).max(1);
    for (tri_i, tri) in mesh.indices.iter().enumerate().step_by(t_step) {
        let Some(&p0) = mesh.positions.get(tri[0] as usize) else { continue };
        let Some(&p1) = mesh.positions.get(tri[1] as usize) else { continue };
        let Some(&p2) = mesh.positions.get(tri[2] as usize) else { continue };
        let a = project(p0);
        let b = project(p1);
        let c = project(p2);
        let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        if area.abs() < 1e-4 {
            continue;
        }
        let inv_area = 1.0 / area;
        let n = mesh.tri_normals.get(tri_i).copied().unwrap_or([0.0, 0.0, 1.0]);
        let shade = (0.38 + 0.62 * dot(n, light).abs()).clamp(0.0, 1.0);
        let lum = (shade * 255.0).round() as u8;

        let x0 = (a[0].min(b[0]).min(c[0]).floor() as isize).clamp(0, THUMB_PX as isize - 1) as usize;
        let x1 = (a[0].max(b[0]).max(c[0]).ceil() as isize).clamp(0, THUMB_PX as isize - 1) as usize;
        let y0 = (a[1].min(b[1]).min(c[1]).floor() as isize).clamp(0, THUMB_PX as isize - 1) as usize;
        let y1 = (a[1].max(b[1]).max(c[1]).ceil() as isize).clamp(0, THUMB_PX as isize - 1) as usize;
        for py in y0..=y1 {
            let fy = py as f32 + 0.5;
            for px in x0..=x1 {
                let fx = px as f32 + 0.5;
                let w0 = ((b[0] - fx) * (c[1] - fy) - (b[1] - fy) * (c[0] - fx)) * inv_area;
                let w1 = ((c[0] - fx) * (a[1] - fy) - (c[1] - fy) * (a[0] - fx)) * inv_area;
                let w2 = 1.0 - w0 - w1;
                if w0 >= -1e-3 && w1 >= -1e-3 && w2 >= -1e-3 {
                    let z = w0 * a[2] + w1 * b[2] + w2 * c[2];
                    let idx = py * THUMB_PX + px;
                    if z > zbuf[idx] {
                        zbuf[idx] = z;
                        let off = idx * 4;
                        rgba[off] = lum;
                        rgba[off + 1] = lum;
                        rgba[off + 2] = lum;
                        rgba[off + 3] = 255;
                    }
                }
            }
        }
    }
    egui::ColorImage::from_rgba_unmultiplied([THUMB_PX, THUMB_PX], &rgba)
}

pub(crate) fn format_export_stl_stem(
    prefix: &str,
    part_name: &str,
    instance_id: u32,
    include_id: bool,
    suffix: &str,
) -> String {
    let clean_prefix = sanitize_ascii_filename_part(prefix);
    let clean_suffix = sanitize_ascii_filename_part(suffix);
    let clean_name = sanitize_ascii_filename_part(part_name);
    let base = if include_id {
        format!("{clean_prefix}{clean_name}_{instance_id}{clean_suffix}")
    } else {
        format!("{clean_prefix}{clean_name}{clean_suffix}")
    };
    if base.is_empty() {
        format!("part_{instance_id}")
    } else {
        base
    }
}

pub(crate) fn save_no_build_zone_config_to_dir(dir: &Path, zone: &NoBuildZone) -> Result<(), String> {
    let cfg = NoBuildZoneConfig::from(zone);
    save_json_atomic(dir, "config.json", &cfg)
}

pub(crate) fn load_no_build_zone_from_dir(dir: &Path) -> Option<NoBuildZone> {
    let stl_bytes = std::fs::read(dir.join("zone.stl")).ok()?;
    let mesh = stl::parse_stl(&stl_bytes).ok()?;
    let cfg_bytes = std::fs::read(dir.join("config.json")).ok()?;
    let cfg: NoBuildZoneConfig = serde_json::from_slice(&cfg_bytes).ok()?;
    Some(NoBuildZone {
        name: cfg.name,
        mesh: Arc::new(mesh),
        position: cfg.position,
        rotation_deg: cfg.rotation_deg,
        clearance_mm: cfg.clearance_mm,
        enabled: cfg.enabled,
        visible: cfg.visible,
        locked: cfg.locked,
    })
}

pub(crate) const VIEW_CYCLE: [StandardView; 7] = [
    StandardView::Iso,
    StandardView::Top,
    StandardView::Bottom,
    StandardView::Front,
    StandardView::Back,
    StandardView::Right,
    StandardView::Left,
];

pub(crate) fn view_label(view: StandardView) -> &'static str {
    match view {
        StandardView::Iso => "Iso",
        StandardView::Top => "Top",
        StandardView::Bottom => "Bottom",
        StandardView::Front => "Front",
        StandardView::Back => "Back",
        StandardView::Right => "Right",
        StandardView::Left => "Left",
    }
}

pub(crate) fn distribute_compact_grid(total: usize, enabled: [bool; 3]) -> [usize; 3] {
    let total = total.max(1);
    let active: Vec<usize> = (0..3).filter(|&k| enabled[k]).collect();
    let mut out = [1usize; 3];
    match active.as_slice() {
        [] => out[0] = total,
        &[a] => out[a] = total,
        &[a, b] => {
            let mut best = (total, 1usize, total, total - 1);
            let limit = (total as f64).sqrt().ceil() as usize + 1;
            for x in 1..=limit {
                let y = total.div_ceil(x);
                let prod = x * y;
                let spread = x.abs_diff(y);
                let score = (prod, spread);
                if score < (best.2, best.3) {
                    best = (x.max(y), x.min(y), prod, spread);
                }
            }
            out[a] = best.0;
            out[b] = best.1;
        }
        _ => {
            let mut best = (total, 1usize, 1usize, total, total - 1);
            let limit = (total as f64).cbrt().ceil() as usize + 2;
            for z in 1..=limit {
                let rem = total.div_ceil(z);
                let y_lim = (rem as f64).sqrt().ceil() as usize + 1;
                for y in 1..=y_lim {
                    let x = total.div_ceil(y * z);
                    let prod = x * y * z;
                    let max_d = x.max(y).max(z);
                    let min_d = x.min(y).min(z);
                    let spread = max_d - min_d;
                    if (prod, spread) < (best.3, best.4) {
                        let mut dims = [x, y, z];
                        dims.sort_unstable_by(|a, b| b.cmp(a));
                        best = (dims[0], dims[1], dims[2], prod, spread);
                    }
                }
            }
            out = [best.0, best.1, best.2];
        }
    }
    out
}


pub(crate) fn civil_from_days(days_since_epoch: i64) -> (i64, u32, u32) {
    let z = days_since_epoch + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = y + i64::from(m <= 2);
    (year, m as u32, d as u32)
}

pub(crate) fn today_yyyymmdd() -> String {
    yyyymmdd_from_system_time(std::time::SystemTime::now())
}

pub(crate) fn yyyymmdd_from_system_time(t: std::time::SystemTime) -> String {
    let secs = t
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    let days = (secs / 86_400) as i64;
    let (year, month, day) = civil_from_days(days);
    format!("{year:04}{month:02}{day:02}")
}

/// Extract a leading `YYYYMMDD` or `YYYY-MM-DD` date prefix from a `.nestc` filename, if present.
pub(crate) fn yyyymmdd_from_filename(path: &Path) -> Option<String> {
    let stem = path.file_stem()?.to_str()?;
    let bytes = stem.as_bytes();
    if bytes.len() >= 8 && bytes[..8].iter().all(u8::is_ascii_digit) {
        let month: u32 = stem[4..6].parse().ok()?;
        let day: u32 = stem[6..8].parse().ok()?;
        if (1..=12).contains(&month) && (1..=31).contains(&day) {
            return Some(stem[..8].to_owned());
        }
    }
    if bytes.len() >= 10
        && bytes[4] == b'-'
        && bytes[7] == b'-'
        && bytes[..4].iter().all(u8::is_ascii_digit)
        && bytes[5..7].iter().all(u8::is_ascii_digit)
        && bytes[8..10].iter().all(u8::is_ascii_digit)
    {
        let month: u32 = stem[5..7].parse().ok()?;
        let day: u32 = stem[8..10].parse().ok()?;
        if (1..=12).contains(&month) && (1..=31).contains(&day) {
            return Some(format!("{}{}{}", &stem[..4], &stem[5..7], &stem[8..10]));
        }
    }
    None
}

fn sanitize_slug(s: &str, fallback: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut prev_underscore = false;
    for ch in s.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
            prev_underscore = false;
        } else if !out.is_empty() && !prev_underscore {
            out.push('_');
            prev_underscore = true;
        }
    }
    while out.ends_with('_') {
        out.pop();
    }
    if out.is_empty() {
        fallback.to_owned()
    } else {
        out
    }
}

fn short_bed_slug(machine_name: &str) -> String {
    let lower = machine_name.to_ascii_lowercase();
    if lower.contains("ht403") {
        "ht403".to_owned()
    } else if lower.contains("ss403") {
        "ss403".to_owned()
    } else if lower.contains("velocis") {
        "p110v".to_owned()
    } else if lower.contains("p100") {
        "p100".to_owned()
    } else if lower.contains("p110") || lower.contains("formiga") {
        "p110".to_owned()
    } else {
        sanitize_slug(machine_name, "bed")
    }
}

fn short_material_slug(material_id: &str) -> String {
    match material_id.trim().to_ascii_lowercase().as_str() {
        "pa2200" => "2200".to_owned(),
        "fs3300" => "3300".to_owned(),
        "pa2210fr" => "2210fr".to_owned(),
        "fs3401gb" => "3401gb".to_owned(),
        "pbt01" => "pbt01".to_owned(),
        "pa3200gb" => "3200gb".to_owned(),
        _ => sanitize_slug(material_id, "mat"),
    }
}

pub(crate) fn format_job_save_filename(
    date_yyyymmdd: &str,
    machine_name: &str,
    material_id: &str,
    ext: &str,
) -> String {
    let bed = short_bed_slug(machine_name);
    let mat = short_material_slug(material_id);
    format!("{date_yyyymmdd}_{bed}_{mat}.{ext}")
}

pub(crate) fn world_axis(axis: usize) -> [f32; 3] {
    match axis {
        0 => [1.0, 0.0, 0.0],
        1 => [0.0, 1.0, 0.0],
        _ => [0.0, 0.0, 1.0],
    }
}

fn rodrigues_3x3(axis: [f32; 3], angle_rad: f32) -> Option<[[f32; 3]; 3]> {
    let len = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
    if len < 1e-6 || angle_rad.abs() < 1e-6 {
        return None;
    }
    let (ux, uy, uz) = (axis[0] / len, axis[1] / len, axis[2] / len);
    let (s, c) = angle_rad.sin_cos();
    let t = 1.0 - c;
    Some([
        [t * ux * ux + c, t * ux * uy - s * uz, t * ux * uz + s * uy],
        [t * ux * uy + s * uz, t * uy * uy + c, t * uy * uz - s * ux],
        [t * ux * uz - s * uy, t * uy * uz + s * ux, t * uz * uz + c],
    ])
}

pub(crate) fn rotation_matrix_4x4_col_major(pivot: [f32; 3], axis: [f32; 3], angle_rad: f32) -> [[f32; 4]; 4] {
    let Some(r) = rodrigues_3x3(axis, angle_rad) else {
        return [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ];
    };
    let tx = pivot[0] - (r[0][0] * pivot[0] + r[0][1] * pivot[1] + r[0][2] * pivot[2]);
    let ty = pivot[1] - (r[1][0] * pivot[0] + r[1][1] * pivot[1] + r[1][2] * pivot[2]);
    let tz = pivot[2] - (r[2][0] * pivot[0] + r[2][1] * pivot[1] + r[2][2] * pivot[2]);
    [
        [r[0][0], r[1][0], r[2][0], 0.0],
        [r[0][1], r[1][1], r[2][1], 0.0],
        [r[0][2], r[1][2], r[2][2], 0.0],
        [tx, ty, tz, 1.0],
    ]
}

pub(crate) fn rotate_transform_around_pivot(
    orig: [[f32; 4]; 3],
    pivot: [f32; 3],
    axis: [f32; 3],
    angle_rad: f32,
) -> [[f32; 4]; 3] {
    let Some(r) = rodrigues_3x3(axis, angle_rad) else {
        return orig;
    };
    let mut out = [[0.0; 4]; 3];
    for row in 0..3 {
        for col in 0..3 {
            out[row][col] = r[row][0] * orig[0][col] + r[row][1] * orig[1][col] + r[row][2] * orig[2][col];
        }
        let dx = orig[0][3] - pivot[0];
        let dy = orig[1][3] - pivot[1];
        let dz = orig[2][3] - pivot[2];
        out[row][3] = pivot[row] + r[row][0] * dx + r[row][1] * dy + r[row][2] * dz;
    }
    out
}

