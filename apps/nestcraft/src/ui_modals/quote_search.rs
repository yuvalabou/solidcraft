use std::cmp::Ordering as CmpOrdering;
use std::collections::{HashMap, HashSet, VecDeque};
use std::ffi::OsStr;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use super::centered_modal_window;
use crate::app::*;
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::{Button, StatusTone, button, status_line};

const DEFAULT_SEARCH_DEPTH: usize = 4;
const DEEP_SEARCH_DEPTH: usize = 6;
const MAX_VISITED_DIRS: usize = 100_000;
const MAX_DISPLAY_RESULTS: usize = 80;
const SCAN_WORKERS: usize = 8;
const NESTC_WORKERS: usize = 6;
const NESTC_DEBOUNCE: Duration = Duration::from_millis(120);
const PROGRESS_FLUSH_STRIDE: usize = 32;
const STREAM_BATCH_SIZE: usize = 256;
const SCAN_FINISHED_BANNER_TTL: Duration = Duration::from_secs(8);
const QUOTE_SEARCH_INDEX_VERSION: u32 = 2;

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct QuoteFolderMatch {
    pub(crate) name: String,
    pub(crate) path: PathBuf,
    pub(crate) nestc_files: Vec<PathBuf>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct IndexedQuoteFolder {
    pub(crate) name: String,
    pub(crate) name_lower: String,
    pub(crate) rel_path: String,
    pub(crate) rel_path_lower: String,
    pub(crate) path: PathBuf,
    pub(crate) root_idx: usize,
    pub(crate) depth: usize,
}

#[derive(serde::Serialize)]
struct PersistedQuoteDirIndexRef<'a> {
    version: u32,
    dirs: &'a [PathBuf],
    folders: Vec<PersistedFolderRef<'a>>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    leaf_mtimes: Vec<PersistedDirMtimeRef<'a>>,
}

#[derive(serde::Serialize)]
struct PersistedFolderRef<'a> {
    r: usize,
    p: &'a str,
    d: usize,
}

#[derive(serde::Serialize)]
struct PersistedDirMtimeRef<'a> {
    r: usize,
    p: &'a str,
    m: u64,
}

#[derive(serde::Deserialize)]
struct PersistedQuoteDirIndexV2 {
    version: u32,
    dirs: Vec<PathBuf>,
    folders: Vec<PersistedFolder>,
    #[serde(default)]
    leaf_mtimes: Vec<PersistedDirMtime>,
}

#[derive(serde::Deserialize)]
struct PersistedFolder {
    r: usize,
    p: String,
    d: usize,
}

#[derive(serde::Deserialize)]
struct PersistedDirMtime {
    r: usize,
    p: String,
    m: u64,
}

#[derive(serde::Deserialize)]
struct LegacyPersistedQuoteDirIndex {
    dirs: Vec<PathBuf>,
    folders: Vec<LegacyIndexedQuoteFolder>,
}

#[derive(serde::Deserialize)]
struct LegacyIndexedQuoteFolder {
    name: String,
    rel_path_lower: String,
    path: PathBuf,
    depth: usize,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct QuoteDirIndex {
    pub(crate) folders: Vec<IndexedQuoteFolder>,
    /// Modified times (unix seconds) of directories whose direct children were
    /// only files and matched `SO*`/`PQ*` folders (no nested non-match subdirs).
    pub(crate) leaf_mtimes: HashMap<(usize, String), u64>,
    pub(crate) missing_roots: Vec<PathBuf>,
    pub(crate) truncated_scan: bool,
}

#[derive(Default)]
pub(crate) struct IndexScanProgress {
    pub(crate) scanned_dirs: AtomicUsize,
    pub(crate) found_dirs: AtomicUsize,
}

pub(crate) enum IndexScanMsg {
    Batch {
        generation: u64,
        folders: Vec<IndexedQuoteFolder>,
    },
    Done {
        generation: u64,
        index: QuoteDirIndex,
    },
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct ScanOptions {
    pub(crate) max_depth: usize,
    pub(crate) descend_into_matches: bool,
    pub(crate) incremental: bool,
}

impl Default for ScanOptions {
    fn default() -> Self {
        Self {
            max_depth: DEFAULT_SEARCH_DEPTH,
            descend_into_matches: false,
            incremental: false,
        }
    }
}

impl ScanOptions {
    pub(crate) fn for_ui(deep_scan: bool, incremental: bool) -> Self {
        Self {
            max_depth: if deep_scan {
                DEEP_SEARCH_DEPTH
            } else {
                DEFAULT_SEARCH_DEPTH
            },
            descend_into_matches: deep_scan && !incremental,
            incremental: incremental && !deep_scan,
        }
    }
}

#[derive(Default)]
pub(crate) struct QuoteSearchState {
    pub(crate) open: bool,
    pub(crate) focus_query: bool,
    pub(crate) query: String,
    pub(crate) deep_scan: bool,
    pub(crate) dirs: Vec<PathBuf>,
    pub(crate) index: QuoteDirIndex,
    pub(crate) index_loaded: bool,
    pub(crate) index_load_rx: Option<std::sync::mpsc::Receiver<Option<QuoteDirIndex>>>,
    pub(crate) index_dirty: bool,
    pub(crate) index_generation: u64,
    pub(crate) index_cancel: Option<Arc<AtomicBool>>,
    pub(crate) index_progress: Option<Arc<IndexScanProgress>>,
    pub(crate) index_rx: Option<std::sync::mpsc::Receiver<IndexScanMsg>>,
    pub(crate) streaming_first_scan: bool,
    pub(crate) scan_finished_banner: Option<(usize, Instant)>,
    pub(crate) filter_dirty: bool,
    pub(crate) filter_debounce_nestc: bool,
    pub(crate) results: Vec<QuoteFolderMatch>,
    pub(crate) total_matches: usize,
    pub(crate) nestc_cache: HashMap<PathBuf, Vec<PathBuf>>,
    pub(crate) pending_nestc_paths: Vec<PathBuf>,
    pub(crate) nestc_debounce_until: Option<Instant>,
    pub(crate) nestc_generation: u64,
    pub(crate) nestc_cancel: Option<Arc<AtomicBool>>,
    pub(crate) nestc_rx: Option<std::sync::mpsc::Receiver<(u64, Vec<(PathBuf, Vec<PathBuf>)>)>>,
}

const QUOTE_SEARCH_DIRS_FILE: &str = "quote_search_dirs.json";
const QUOTE_SEARCH_INDEX_FILE: &str = "quote_search_index.json";

pub(crate) fn load_quote_search_dirs_from_dir(dir: &Path) -> Vec<PathBuf> {
    load_json_from_dir(dir, QUOTE_SEARCH_DIRS_FILE).unwrap_or_default()
}

pub(crate) fn save_quote_search_dirs_to_dir(dir: &Path, dirs: &[PathBuf]) -> Result<(), String> {
    save_json_atomic(dir, QUOTE_SEARCH_DIRS_FILE, dirs)
}

pub(crate) fn load_quote_search_index_from_dir(
    dir: &Path,
    expected_dirs: &[PathBuf],
) -> Option<QuoteDirIndex> {
    if expected_dirs.is_empty() {
        return None;
    }
    let bytes = std::fs::read(dir.join(QUOTE_SEARCH_INDEX_FILE)).ok()?;
    if let Ok(persisted) = serde_json::from_slice::<PersistedQuoteDirIndexV2>(&bytes) {
        if persisted.version != QUOTE_SEARCH_INDEX_VERSION || persisted.dirs != expected_dirs {
            return None;
        }
        let mut folders = Vec::with_capacity(persisted.folders.len());
        for entry in persisted.folders {
            let Some(root) = expected_dirs.get(entry.r) else {
                continue;
            };
            let path = root.join(&entry.p);
            let name = path
                .file_name()
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_default();
            if !is_quote_or_order_dir_name(&name) {
                continue;
            }
            folders.push(IndexedQuoteFolder {
                name_lower: name.to_lowercase(),
                rel_path_lower: entry.p.to_lowercase(),
                name,
                rel_path: entry.p,
                path,
                root_idx: entry.r,
                depth: entry.d,
            });
        }
        let mut leaf_mtimes = HashMap::with_capacity(persisted.leaf_mtimes.len());
        for lm in persisted.leaf_mtimes {
            if lm.r < expected_dirs.len() {
                leaf_mtimes.insert((lm.r, lm.p), lm.m);
            }
        }
        return Some(QuoteDirIndex {
            folders,
            leaf_mtimes,
            missing_roots: Vec::new(),
            truncated_scan: false,
        });
    }

    // Seamless fallback for v1 index files written by older builds.
    let legacy = serde_json::from_slice::<LegacyPersistedQuoteDirIndex>(&bytes).ok()?;
    if legacy.dirs != expected_dirs {
        return None;
    }
    let mut folders = Vec::with_capacity(legacy.folders.len());
    for f in legacy.folders {
        if !is_quote_or_order_dir_name(&f.name) {
            continue;
        }
        let (root_idx, rel_path) = expected_dirs
            .iter()
            .enumerate()
            .find_map(|(idx, root)| {
                f.path
                    .strip_prefix(root)
                    .ok()
                    .map(|rel| (idx, rel.to_string_lossy().into_owned()))
            })
            .unwrap_or((0, f.rel_path_lower.clone()));
        folders.push(IndexedQuoteFolder {
            name_lower: f.name.to_lowercase(),
            rel_path_lower: rel_path.to_lowercase(),
            name: f.name,
            rel_path,
            path: f.path,
            root_idx,
            depth: f.depth,
        });
    }
    Some(QuoteDirIndex {
        folders,
        leaf_mtimes: HashMap::new(),
        missing_roots: Vec::new(),
        truncated_scan: false,
    })
}

pub(crate) fn save_quote_search_index_to_dir(
    dir: &Path,
    dirs: &[PathBuf],
    index: &QuoteDirIndex,
) -> Result<(), String> {
    let folders: Vec<PersistedFolderRef<'_>> = index
        .folders
        .iter()
        .filter(|f| f.root_idx < dirs.len())
        .map(|f| PersistedFolderRef {
            r: f.root_idx,
            p: &f.rel_path,
            d: f.depth,
        })
        .collect();
    let leaf_mtimes: Vec<PersistedDirMtimeRef<'_>> = index
        .leaf_mtimes
        .iter()
        .filter(|((r, _), _)| *r < dirs.len())
        .map(|((r, p), m)| PersistedDirMtimeRef {
            r: *r,
            p: p.as_str(),
            m: *m,
        })
        .collect();
    let payload = PersistedQuoteDirIndexRef {
        version: QUOTE_SEARCH_INDEX_VERSION,
        dirs,
        folders,
        leaf_mtimes,
    };
    save_json_compact_atomic(dir, QUOTE_SEARCH_INDEX_FILE, &payload)
}

#[inline]
fn is_quote_or_order_dir_bytes(bytes: &[u8]) -> bool {
    if bytes.len() < 2 {
        return false;
    }
    let b0 = bytes[0];
    let b1 = bytes[1];
    (b0.eq_ignore_ascii_case(&b'S') && b1.eq_ignore_ascii_case(&b'O'))
        || (b0.eq_ignore_ascii_case(&b'P') && b1.eq_ignore_ascii_case(&b'Q'))
}

/// Only directories whose name starts with `SO` or `PQ` (case-insensitive) are relevant.
pub(crate) fn is_quote_or_order_dir_name(name: &str) -> bool {
    is_quote_or_order_dir_bytes(name.as_bytes())
}

#[inline]
fn is_quote_or_order_dir_os_name(name: &OsStr) -> bool {
    is_quote_or_order_dir_bytes(name.as_encoded_bytes())
}

#[inline]
fn should_skip_dir_os_name(name: &OsStr) -> bool {
    name.as_encoded_bytes()
        .first()
        .is_some_and(|b| *b == b'.' || *b == b'$')
}

fn modified_unix_secs(meta: &std::fs::Metadata) -> Option<u64> {
    meta.modified()
        .ok()
        .and_then(|t: SystemTime| t.duration_since(UNIX_EPOCH).ok())
        .map(|d| d.as_secs())
}

fn dir_modified_unix_secs(path: &Path) -> Option<u64> {
    std::fs::metadata(path)
        .ok()
        .and_then(|m| modified_unix_secs(&m))
}

fn join_rel_path(parent_rel: &str, name: &str) -> String {
    if parent_rel.is_empty() {
        name.to_owned()
    } else {
        let mut s = String::with_capacity(parent_rel.len() + 1 + name.len());
        s.push_str(parent_rel);
        s.push(std::path::MAIN_SEPARATOR);
        s.push_str(name);
        s
    }
}

fn parent_rel_of(rel_path: &str) -> &str {
    match rel_path.rfind(['\\', '/']) {
        Some(idx) => &rel_path[..idx],
        None => "",
    }
}

struct WorkItem {
    root_idx: usize,
    dir: PathBuf,
    rel_path: String,
    depth: usize,
    mtime: Option<u64>,
}

struct ScanQueue {
    items: VecDeque<WorkItem>,
    in_flight: usize,
    stopped: bool,
}

#[derive(Default)]
struct WorkerOutput {
    folders: Vec<IndexedQuoteFolder>,
    leaf_mtimes: Vec<((usize, String), u64)>,
    reused_parents: Vec<(usize, String)>,
}

/// Walk configured `dirs` in parallel and collect all `SO*`/`PQ*` folders.
#[cfg(test)]
pub(crate) fn index_quote_order_dirs_cancellable(
    dirs: &[PathBuf],
    cancel: Option<&AtomicBool>,
) -> QuoteDirIndex {
    index_quote_order_dirs_with_options(dirs, ScanOptions::default(), None, cancel, None, None)
}

pub(crate) fn index_quote_order_dirs_with_options(
    dirs: &[PathBuf],
    options: ScanOptions,
    prev_index: Option<&QuoteDirIndex>,
    cancel: Option<&AtomicBool>,
    progress: Option<&IndexScanProgress>,
    mut on_batch: Option<&mut (dyn FnMut(Vec<IndexedQuoteFolder>) + Send)>,
) -> QuoteDirIndex {
    let mut index = QuoteDirIndex::default();
    let mut initial_items = VecDeque::new();
    let mut reused_root_parents: Vec<(usize, String)> = Vec::new();
    let cached_mtimes = if options.incremental {
        prev_index.map(|p| &p.leaf_mtimes)
    } else {
        None
    };

    for (root_idx, root) in dirs.iter().enumerate() {
        if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
            break;
        }
        let Ok(meta) = std::fs::metadata(root) else {
            index.missing_roots.push(root.clone());
            continue;
        };
        if !meta.is_dir() {
            index.missing_roots.push(root.clone());
            continue;
        }
        let root_mtime = modified_unix_secs(&meta);
        if let (Some(prev), Some(mt)) = (cached_mtimes, root_mtime)
            && prev.get(&(root_idx, String::new())) == Some(&mt)
        {
            reused_root_parents.push((root_idx, String::new()));
            index.leaf_mtimes.insert((root_idx, String::new()), mt);
            continue;
        }
        initial_items.push_back(WorkItem {
            root_idx,
            dir: root.clone(),
            rel_path: String::new(),
            depth: 0,
            mtime: root_mtime,
        });
    }

    let mut reused_parents: HashSet<(usize, String)> = reused_root_parents.into_iter().collect();

    if !initial_items.is_empty() {
        let worker_count = SCAN_WORKERS.max(1);
        let queue = Mutex::new(ScanQueue {
            items: initial_items,
            in_flight: 0,
            stopped: false,
        });
        let cvar = Condvar::new();
        let visited_dirs = AtomicUsize::new(0);
        let truncated = AtomicBool::new(false);
        let stream_tx = on_batch.as_mut().map(Mutex::new);

        let worker_outputs: Vec<WorkerOutput> = std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(worker_count);
            for _ in 0..worker_count {
                handles.push(scope.spawn(|| {
                    let mut out = WorkerOutput::default();
                    let mut pending_batch: Vec<IndexedQuoteFolder> = Vec::new();
                    let mut local_visited: usize = 0;
                    let mut local_found: usize = 0;
                    let mut child_items: Vec<WorkItem> = Vec::new();

                    loop {
                        let item = {
                            let mut guard = queue
                                .lock()
                                .unwrap_or_else(std::sync::PoisonError::into_inner);
                            loop {
                                if guard.stopped
                                    || cancel.is_some_and(|c| c.load(Ordering::Relaxed))
                                {
                                    guard.stopped = true;
                                    cvar.notify_all();
                                    break None;
                                }
                                if let Some(next) = guard.items.pop_front() {
                                    guard.in_flight += 1;
                                    break Some(next);
                                }
                                if guard.in_flight == 0 {
                                    guard.stopped = true;
                                    cvar.notify_all();
                                    break None;
                                }
                                guard = cvar
                                    .wait(guard)
                                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                            }
                        };
                        let Some(item) = item else {
                            break;
                        };

                        if item.depth < options.max_depth {
                            let total_visited = visited_dirs.fetch_add(1, Ordering::Relaxed);
                            if total_visited >= MAX_VISITED_DIRS {
                                truncated.store(true, Ordering::Relaxed);
                                let mut guard = queue
                                    .lock()
                                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                                guard.in_flight = guard.in_flight.saturating_sub(1);
                                guard.stopped = true;
                                cvar.notify_all();
                                break;
                            }
                            local_visited += 1;
                            if local_visited >= PROGRESS_FLUSH_STRIDE
                                && let Some(p) = progress
                            {
                                p.scanned_dirs.fetch_add(local_visited, Ordering::Relaxed);
                                local_visited = 0;
                            }

                            let mut has_non_leaf_child = false;
                            let mut cancelled_mid_dir = false;
                            if let Ok(entries) = std::fs::read_dir(&item.dir) {
                                child_items.clear();
                                for (entry_idx, entry) in entries.flatten().enumerate() {
                                    if entry_idx & 255 == 0
                                        && cancel.is_some_and(|c| c.load(Ordering::Relaxed))
                                    {
                                        cancelled_mid_dir = true;
                                        break;
                                    }
                                    let Ok(ft) = entry.file_type() else {
                                        continue;
                                    };
                                    if !ft.is_dir() {
                                        continue;
                                    }
                                    let file_name = entry.file_name();
                                    if should_skip_dir_os_name(&file_name) {
                                        continue;
                                    }
                                    let is_match = is_quote_or_order_dir_os_name(&file_name);
                                    let should_descend = item.depth + 1 < options.max_depth
                                        && (!is_match || options.descend_into_matches);

                                    if !is_match || options.descend_into_matches {
                                        has_non_leaf_child = true;
                                    }

                                    if !is_match && !should_descend {
                                        continue;
                                    }

                                    let name_owned = file_name.to_string_lossy().into_owned();
                                    let child_rel = join_rel_path(&item.rel_path, &name_owned);
                                    let child_path = entry.path();

                                    if is_match {
                                        let folder = if should_descend {
                                            child_items.push(WorkItem {
                                                root_idx: item.root_idx,
                                                dir: child_path.clone(),
                                                rel_path: child_rel.clone(),
                                                depth: item.depth + 1,
                                                mtime: None,
                                            });
                                            IndexedQuoteFolder {
                                                name_lower: name_owned.to_lowercase(),
                                                rel_path_lower: child_rel.to_lowercase(),
                                                name: name_owned,
                                                rel_path: child_rel,
                                                path: child_path,
                                                root_idx: item.root_idx,
                                                depth: item.depth + 1,
                                            }
                                        } else {
                                            IndexedQuoteFolder {
                                                name_lower: name_owned.to_lowercase(),
                                                rel_path_lower: child_rel.to_lowercase(),
                                                name: name_owned,
                                                rel_path: child_rel,
                                                path: child_path,
                                                root_idx: item.root_idx,
                                                depth: item.depth + 1,
                                            }
                                        };
                                        if stream_tx.is_some() {
                                            pending_batch.push(folder.clone());
                                        }
                                        out.folders.push(folder);
                                        local_found += 1;
                                        if local_found >= PROGRESS_FLUSH_STRIDE {
                                            if let Some(p) = progress {
                                                p.found_dirs
                                                    .fetch_add(local_found, Ordering::Relaxed);
                                            }
                                            local_found = 0;
                                        }
                                        if pending_batch.len() >= STREAM_BATCH_SIZE
                                            && let Some(cb) = &stream_tx
                                        {
                                            let mut cb_guard = cb
                                                .lock()
                                                .unwrap_or_else(std::sync::PoisonError::into_inner);
                                            cb_guard(std::mem::take(&mut pending_batch));
                                        }
                                    } else {
                                        // Non-matching directory: check incremental mtime cache before descending.
                                        let child_mtime = if cached_mtimes.is_some() {
                                            #[cfg(windows)]
                                            {
                                                entry
                                                    .metadata()
                                                    .ok()
                                                    .and_then(|m| modified_unix_secs(&m))
                                            }
                                            #[cfg(not(windows))]
                                            {
                                                cached_mtimes
                                                    .filter(|prev| {
                                                        prev.contains_key(&(
                                                            item.root_idx,
                                                            child_rel.clone(),
                                                        ))
                                                    })
                                                    .and_then(|_| {
                                                        dir_modified_unix_secs(&child_path)
                                                    })
                                            }
                                        } else {
                                            None
                                        };

                                        if let (Some(prev), Some(mt)) =
                                            (cached_mtimes, child_mtime)
                                            && prev.get(&(item.root_idx, child_rel.clone()))
                                                == Some(&mt)
                                        {
                                            out.reused_parents
                                                .push((item.root_idx, child_rel.clone()));
                                            out.leaf_mtimes
                                                .push(((item.root_idx, child_rel), mt));
                                            continue;
                                        }

                                        if should_descend {
                                            child_items.push(WorkItem {
                                                root_idx: item.root_idx,
                                                dir: child_path,
                                                rel_path: child_rel,
                                                depth: item.depth + 1,
                                                mtime: child_mtime,
                                            });
                                        }
                                    }
                                }
                            }

                            if !cancelled_mid_dir
                                && !has_non_leaf_child
                                && let Some(mt) =
                                    item.mtime.or_else(|| dir_modified_unix_secs(&item.dir))
                            {
                                out.leaf_mtimes
                                    .push(((item.root_idx, item.rel_path), mt));
                            }
                        }

                        let mut guard = queue
                            .lock()
                            .unwrap_or_else(std::sync::PoisonError::into_inner);
                        guard.in_flight = guard.in_flight.saturating_sub(1);
                        let pushed = !child_items.is_empty();
                        for ci in child_items.drain(..) {
                            guard.items.push_back(ci);
                        }
                        if pushed || (guard.items.is_empty() && guard.in_flight == 0) {
                            cvar.notify_all();
                        }
                    }

                    if local_visited > 0
                        && let Some(p) = progress
                    {
                        p.scanned_dirs.fetch_add(local_visited, Ordering::Relaxed);
                    }
                    if local_found > 0
                        && let Some(p) = progress
                    {
                        p.found_dirs.fetch_add(local_found, Ordering::Relaxed);
                    }
                    if !pending_batch.is_empty()
                        && let Some(cb) = &stream_tx
                    {
                        let mut cb_guard = cb
                            .lock()
                            .unwrap_or_else(std::sync::PoisonError::into_inner);
                        cb_guard(std::mem::take(&mut pending_batch));
                    }
                    out
                }));
            }
            handles
                .into_iter()
                .filter_map(|h| h.join().ok())
                .collect()
        });

        index.truncated_scan = truncated.load(Ordering::Relaxed);
        for wo in worker_outputs {
            index.folders.extend(wo.folders);
            for (k, v) in wo.leaf_mtimes {
                index.leaf_mtimes.insert(k, v);
            }
            reused_parents.extend(wo.reused_parents);
        }
    }

    if !reused_parents.is_empty()
        && let Some(prev) = prev_index
    {
        let mut reused_count = 0usize;
        for f in &prev.folders {
            let parent = parent_rel_of(&f.rel_path);
            if reused_parents.contains(&(f.root_idx, parent.to_owned())) {
                index.folders.push(f.clone());
                reused_count += 1;
            }
        }
        if reused_count > 0
            && let Some(p) = progress
        {
            p.found_dirs.fetch_add(reused_count, Ordering::Relaxed);
        }
    }

    index.folders.sort_by(|a, b| {
        a.name_lower
            .cmp(&b.name_lower)
            .then_with(|| a.path.cmp(&b.path))
    });
    index.folders.dedup_by(|a, b| a.path == b.path);
    index
}

/// Filter and rank an indexed list of `SO*`/`PQ*` folders against `query`.
/// Returns `(top_matches, total_matching_count)`.
pub(crate) fn filter_indexed_quote_dirs(
    index: &QuoteDirIndex,
    query: &str,
    max_results: usize,
) -> (Vec<QuoteFolderMatch>, usize) {
    let query_trimmed = query.trim().to_lowercase();
    let tokens: Vec<&str> = query_trimmed.split_whitespace().collect();

    let mut ranked: Vec<(u8, &IndexedQuoteFolder)> = Vec::new();
    for folder in &index.folders {
        if tokens.is_empty() {
            ranked.push((3, folder));
            continue;
        }
        if !tokens.iter().all(|tok| folder.rel_path_lower.contains(tok)) {
            continue;
        }
        let rank = if folder.name_lower == query_trimmed {
            0
        } else if folder.name_lower.starts_with(&query_trimmed) {
            1
        } else if tokens.iter().all(|tok| folder.name_lower.contains(tok)) {
            2
        } else {
            3
        };
        ranked.push((rank, folder));
    }

    let total = ranked.len();
    let cmp_ranked = |(r_a, a): &(u8, &IndexedQuoteFolder), (r_b, b): &(u8, &IndexedQuoteFolder)| -> CmpOrdering {
        r_a.cmp(r_b)
            .then_with(|| a.depth.cmp(&b.depth))
            .then_with(|| a.name_lower.cmp(&b.name_lower))
    };
    if max_results == 0 {
        return (Vec::new(), total);
    }
    if ranked.len() > max_results {
        ranked.select_nth_unstable_by(max_results - 1, cmp_ranked);
        ranked.truncate(max_results);
    }
    ranked.sort_by(cmp_ranked);

    let matches = ranked
        .into_iter()
        .map(|(_, f)| QuoteFolderMatch {
            name: f.name.clone(),
            path: f.path.clone(),
            nestc_files: Vec::new(),
        })
        .collect();
    (matches, total)
}

/// Search configured `dirs` for `SO*`/`PQ*` quote/order folders matching `query`.
#[cfg(test)]
pub(crate) fn search_quote_order_dirs(
    dirs: &[PathBuf],
    query: &str,
    max_results: usize,
) -> Vec<QuoteFolderMatch> {
    let index = index_quote_order_dirs_cancellable(dirs, None);
    let (mut matches, _) = filter_indexed_quote_dirs(&index, query, max_results);
    for m in &mut matches {
        m.nestc_files = find_nestc_files_in_dir(&m.path);
    }
    matches
}

fn find_nestc_files_in_dir(dir: &Path) -> Vec<PathBuf> {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut files: Vec<PathBuf> = entries
        .flatten()
        .filter_map(|e| {
            let ft = e.file_type().ok()?;
            if !ft.is_file() {
                return None;
            }
            let p = e.path();
            p.extension()
                .and_then(|s| s.to_str())
                .is_some_and(|ext| ext.eq_ignore_ascii_case("nestc"))
                .then_some(p)
        })
        .collect();
    files.sort();
    files
}

impl NestCraftApp {
    pub(crate) fn open_quote_search_dialog(&mut self) {
        self.quote_search.open = true;
        self.quote_search.focus_query = true;
        self.quote_search.scan_finished_banner = None;
        if !self.quote_search.dirs.is_empty()
            && !self.quote_search.index_loaded
            && self.quote_search.index_rx.is_none()
            && self.quote_search.index_load_rx.is_none()
        {
            self.quote_search.index_dirty = true;
        }
        self.quote_search.filter_dirty = true;
        self.quote_search.filter_debounce_nestc = false;
    }

    pub(crate) fn trigger_quote_search_rescan(&mut self, ctx: &egui::Context) {
        self.trigger_quote_search_scan_inner(ctx, false);
    }

    pub(crate) fn trigger_quote_search_quick_rescan(&mut self, ctx: &egui::Context) {
        self.trigger_quote_search_scan_inner(ctx, true);
    }

    fn trigger_quote_search_scan_inner(&mut self, ctx: &egui::Context, incremental: bool) {
        self.quote_search.nestc_cache.clear();
        self.quote_search.pending_nestc_paths.clear();
        self.quote_search.nestc_debounce_until = None;
        self.quote_search.scan_finished_banner = None;
        self.quote_search.index_dirty = true;
        if !self.quote_search.dirs.is_empty() {
            self.quote_search.open = false;
            self.status = if incremental {
                "Quick-refreshing quote/order directories in background...".to_owned()
            } else {
                "Rescanning quote/order directories in background...".to_owned()
            };
        }
        self.start_quote_index_with_mode(ctx, incremental);
    }

    fn start_quote_index(&mut self, ctx: &egui::Context) {
        self.start_quote_index_with_mode(ctx, false);
    }

    fn start_quote_index_with_mode(&mut self, ctx: &egui::Context, incremental: bool) {
        self.quote_search.index_dirty = false;
        if let Some(prev_cancel) = self.quote_search.index_cancel.take() {
            prev_cancel.store(true, Ordering::Relaxed);
        }
        self.quote_search.index_generation = self.quote_search.index_generation.wrapping_add(1);
        let index_gen = self.quote_search.index_generation;
        if self.quote_search.dirs.is_empty() {
            self.quote_search.index = QuoteDirIndex::default();
            self.quote_search.index_loaded = false;
            self.quote_search.results.clear();
            self.quote_search.total_matches = 0;
            self.quote_search.nestc_cache.clear();
            self.quote_search.pending_nestc_paths.clear();
            self.quote_search.nestc_debounce_until = None;
            self.quote_search.index_rx = None;
            self.quote_search.index_progress = None;
            if let Some(cfg_dir) = nestcraft_data_dir() {
                let _ = save_quote_search_index_to_dir(
                    &cfg_dir,
                    &self.quote_search.dirs,
                    &self.quote_search.index,
                );
            }
            return;
        }
        let dirs = self.quote_search.dirs.clone();
        let options = ScanOptions::for_ui(self.quote_search.deep_scan, incremental);
        let prev_snapshot = if options.incremental && self.quote_search.index_loaded {
            Some(self.quote_search.index.clone())
        } else {
            None
        };
        let stream_live = !self.quote_search.index_loaded;
        self.quote_search.streaming_first_scan = stream_live;
        let cache_dir = nestcraft_data_dir();
        let ctx_bg = ctx.clone();
        let cancel = Arc::new(AtomicBool::new(false));
        let cancel_bg = cancel.clone();
        self.quote_search.index_cancel = Some(cancel);
        let progress = Arc::new(IndexScanProgress::default());
        let progress_bg = progress.clone();
        self.quote_search.index_progress = Some(progress);
        let (tx, rx) = std::sync::mpsc::channel();
        self.quote_search.index_rx = Some(rx);
        if std::thread::Builder::new()
            .name("nestcraft-quote-index".into())
            .spawn(move || {
                let tx_stream = tx.clone();
                let ctx_stream = ctx_bg.clone();
                let mut stream_cb = move |folders: Vec<IndexedQuoteFolder>| {
                    let _ = tx_stream.send(IndexScanMsg::Batch {
                        generation: index_gen,
                        folders,
                    });
                    ctx_stream.request_repaint();
                };
                let idx = index_quote_order_dirs_with_options(
                    &dirs,
                    options,
                    prev_snapshot.as_ref(),
                    Some(&cancel_bg),
                    Some(&progress_bg),
                    stream_live.then_some(&mut stream_cb as &mut (dyn FnMut(_) + Send)),
                );
                if !cancel_bg.load(Ordering::Relaxed) {
                    if let Some(cfg_dir) = cache_dir {
                        let _ = save_quote_search_index_to_dir(&cfg_dir, &dirs, &idx);
                    }
                    let _ = tx.send(IndexScanMsg::Done {
                        generation: index_gen,
                        index: idx,
                    });
                    ctx_bg.request_repaint();
                }
            })
            .is_err()
        {
            self.quote_search.index_rx = None;
            self.quote_search.index_cancel = None;
            self.quote_search.index_progress = None;
            self.quote_search.streaming_first_scan = false;
            self.quote_search.index = index_quote_order_dirs_with_options(
                &self.quote_search.dirs,
                options,
                if options.incremental && self.quote_search.index_loaded {
                    Some(&self.quote_search.index)
                } else {
                    None
                },
                None,
                None,
                None,
            );
            self.quote_search.index_loaded = true;
            if let Some(cfg_dir) = nestcraft_data_dir() {
                let _ = save_quote_search_index_to_dir(
                    &cfg_dir,
                    &self.quote_search.dirs,
                    &self.quote_search.index,
                );
            }
            self.quote_search.filter_dirty = true;
            self.quote_search.filter_debounce_nestc = false;
        }
    }

    pub(crate) fn poll_quote_index(&mut self, ctx: &egui::Context) {
        if let Some(rx) = &self.quote_search.index_load_rx {
            ctx.request_repaint_after(Duration::from_millis(80));
            match rx.try_recv() {
                Ok(Some(index)) => {
                    self.quote_search.index_load_rx = None;
                    if !self.quote_search.index_loaded && self.quote_search.index_rx.is_none() {
                        self.quote_search.index = index;
                        self.quote_search.index_loaded = true;
                        self.quote_search.filter_dirty = true;
                        self.quote_search.filter_debounce_nestc = false;
                    }
                }
                Ok(None) | Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    self.quote_search.index_load_rx = None;
                    if self.quote_search.open
                        && !self.quote_search.dirs.is_empty()
                        && !self.quote_search.index_loaded
                        && self.quote_search.index_rx.is_none()
                    {
                        self.quote_search.index_dirty = true;
                    }
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {}
            }
        }

        let Some(rx) = &self.quote_search.index_rx else {
            return;
        };
        ctx.request_repaint_after(Duration::from_millis(80));
        loop {
            match rx.try_recv() {
                Ok(IndexScanMsg::Batch {
                    generation,
                    folders,
                }) => {
                    if generation == self.quote_search.index_generation
                        && self.quote_search.streaming_first_scan
                    {
                        self.quote_search.index.folders.extend(folders);
                        self.quote_search.filter_dirty = true;
                        self.quote_search.filter_debounce_nestc = true;
                    }
                }
                Ok(IndexScanMsg::Done { generation, index }) => {
                    if generation == self.quote_search.index_generation {
                        let found_count = index.folders.len();
                        self.quote_search.index = index;
                        self.quote_search.index_loaded = true;
                        self.quote_search.index_rx = None;
                        self.quote_search.index_cancel = None;
                        self.quote_search.index_progress = None;
                        self.quote_search.streaming_first_scan = false;
                        self.quote_search.filter_dirty = true;
                        self.quote_search.filter_debounce_nestc = false;
                        if !self.quote_search.open {
                            self.quote_search.scan_finished_banner =
                                Some((found_count, Instant::now()));
                        }
                        self.status = format!(
                            "Directory rescan finished: {found_count} SO / PQ folder(s) indexed"
                        );
                        break;
                    }
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => break,
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    self.quote_search.index_rx = None;
                    self.quote_search.index_cancel = None;
                    self.quote_search.index_progress = None;
                    self.quote_search.streaming_first_scan = false;
                    break;
                }
            }
        }
    }

    fn apply_quote_filter(&mut self, ctx: &egui::Context) {
        self.quote_search.filter_dirty = false;
        let debounce = self.quote_search.filter_debounce_nestc;
        self.quote_search.filter_debounce_nestc = false;
        let (mut matches, total) = filter_indexed_quote_dirs(
            &self.quote_search.index,
            &self.quote_search.query,
            MAX_DISPLAY_RESULTS,
        );
        let mut uncached: Vec<PathBuf> = Vec::new();
        for m in &mut matches {
            if let Some(files) = self.quote_search.nestc_cache.get(&m.path) {
                m.nestc_files = files.clone();
            } else {
                uncached.push(m.path.clone());
            }
        }
        self.quote_search.results = matches;
        self.quote_search.total_matches = total;

        if let Some(prev) = self.quote_search.nestc_cancel.take() {
            prev.store(true, Ordering::Relaxed);
        }
        self.quote_search.nestc_rx = None;

        if uncached.is_empty() {
            self.quote_search.pending_nestc_paths.clear();
            self.quote_search.nestc_debounce_until = None;
        } else if debounce {
            self.quote_search.pending_nestc_paths = uncached;
            self.quote_search.nestc_debounce_until = Some(Instant::now() + NESTC_DEBOUNCE);
            ctx.request_repaint_after(NESTC_DEBOUNCE);
        } else {
            self.quote_search.pending_nestc_paths.clear();
            self.quote_search.nestc_debounce_until = None;
            self.start_nestc_lookup(uncached, ctx);
        }
    }

    fn start_nestc_lookup(&mut self, paths: Vec<PathBuf>, ctx: &egui::Context) {
        if let Some(prev) = self.quote_search.nestc_cancel.take() {
            prev.store(true, Ordering::Relaxed);
        }
        self.quote_search.nestc_generation = self.quote_search.nestc_generation.wrapping_add(1);
        let lookup_gen = self.quote_search.nestc_generation;
        let cancel = Arc::new(AtomicBool::new(false));
        let cancel_bg = cancel.clone();
        self.quote_search.nestc_cancel = Some(cancel);
        let ctx_bg = ctx.clone();
        let (tx, rx) = std::sync::mpsc::channel();
        self.quote_search.nestc_rx = Some(rx);

        if std::thread::Builder::new()
            .name("nestcraft-quote-nestc".into())
            .spawn(move || {
                let worker_count = NESTC_WORKERS.min(paths.len()).max(1);
                let next_idx = AtomicUsize::new(0);
                let chunks: Vec<Vec<(PathBuf, Vec<PathBuf>)>> = std::thread::scope(|scope| {
                    let mut handles = Vec::with_capacity(worker_count);
                    for _ in 0..worker_count {
                        handles.push(scope.spawn(|| {
                            let mut local = Vec::new();
                            loop {
                                if cancel_bg.load(Ordering::Relaxed) {
                                    break;
                                }
                                let idx = next_idx.fetch_add(1, Ordering::Relaxed);
                                let Some(p) = paths.get(idx) else {
                                    break;
                                };
                                let files = find_nestc_files_in_dir(p);
                                local.push((p.clone(), files));
                            }
                            local
                        }));
                    }
                    handles.into_iter().filter_map(|h| h.join().ok()).collect()
                });
                if !cancel_bg.load(Ordering::Relaxed) {
                    let mut found = Vec::with_capacity(paths.len());
                    for c in chunks {
                        found.extend(c);
                    }
                    let _ = tx.send((lookup_gen, found));
                    ctx_bg.request_repaint();
                }
            })
            .is_err()
        {
            self.quote_search.nestc_rx = None;
            self.quote_search.nestc_cancel = None;
        }
    }

    fn poll_nestc_lookup(&mut self, ctx: &egui::Context) {
        if let Some(deadline) = self.quote_search.nestc_debounce_until {
            let now = Instant::now();
            if now >= deadline {
                self.quote_search.nestc_debounce_until = None;
                let paths = std::mem::take(&mut self.quote_search.pending_nestc_paths);
                if !paths.is_empty() {
                    self.start_nestc_lookup(paths, ctx);
                }
            } else {
                ctx.request_repaint_after(deadline - now);
            }
        }
        let Some(rx) = &self.quote_search.nestc_rx else {
            return;
        };
        ctx.request_repaint_after(Duration::from_millis(80));
        match rx.try_recv() {
            Ok((lookup_gen, entries)) => {
                if lookup_gen == self.quote_search.nestc_generation {
                    for (path, files) in entries {
                        self.quote_search.nestc_cache.insert(path, files);
                    }
                    for m in &mut self.quote_search.results {
                        if let Some(files) = self.quote_search.nestc_cache.get(&m.path) {
                            m.nestc_files = files.clone();
                        }
                    }
                    self.quote_search.nestc_rx = None;
                    self.quote_search.nestc_cancel = None;
                }
            }
            Err(std::sync::mpsc::TryRecvError::Empty) => {}
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                self.quote_search.nestc_rx = None;
                self.quote_search.nestc_cancel = None;
            }
        }
    }

    fn draw_quote_search_scan_banner(&mut self, ctx: &egui::Context) {
        let is_indexing = self.quote_search.index_rx.is_some();
        let finished_info = if !is_indexing {
            match self.quote_search.scan_finished_banner {
                Some((count, since)) => {
                    let elapsed = since.elapsed();
                    if elapsed >= SCAN_FINISHED_BANNER_TTL {
                        self.quote_search.scan_finished_banner = None;
                        None
                    } else {
                        ctx.request_repaint_after(SCAN_FINISHED_BANNER_TTL - elapsed);
                        Some(count)
                    }
                }
                None => None,
            }
        } else {
            None
        };

        if !is_indexing && finished_info.is_none() {
            return;
        }

        let t = Tokens::get();
        let screen = ctx.content_rect();
        let offset = match self.viewport_rect {
            Some(vp) if vp.width() > 0.0 && vp.height() > 0.0 => [
                (vp.left() + 12.0) - screen.left(),
                (vp.bottom() - 10.0) - screen.bottom(),
            ],
            _ => [12.0, -40.0],
        };
        let mut reopen = false;
        let mut dismiss = false;

        egui::Area::new(egui::Id::NULL.with("sls_quote_search_scan_banner"))
            .anchor(egui::Align2::LEFT_BOTTOM, offset)
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                egui::Frame::NONE
                    .fill(t.dialog_footer)
                    .stroke(egui::Stroke::new(1.5, t.accent))
                    .corner_radius(6.0)
                    .inner_margin(egui::Margin::symmetric(12, 8))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            if is_indexing {
                                let (scanned, found) = self
                                    .quote_search
                                    .index_progress
                                    .as_ref()
                                    .map(|p| {
                                        (
                                            p.scanned_dirs.load(Ordering::Relaxed),
                                            p.found_dirs.load(Ordering::Relaxed),
                                        )
                                    })
                                    .unwrap_or((0, 0));
                                ui.spinner();
                                ui.label(
                                    egui::RichText::new(format!(
                                        "Rescanning directories: {scanned} checked · {found} SO / PQ found"
                                    ))
                                    .size(t.font_small)
                                    .color(t.form_ink)
                                    .strong(),
                                );
                                ui.add_space(6.0);
                                if button(ui, "Open", Button::Small).clicked() {
                                    reopen = true;
                                }
                            } else if let Some(found) = finished_info {
                                ui.label(
                                    egui::RichText::new(format!(
                                        "Directory rescan finished — {found} SO / PQ folder(s) indexed"
                                    ))
                                    .size(t.font_small)
                                    .color(t.form_ink)
                                    .strong(),
                                );
                                ui.add_space(6.0);
                                if button(ui, "Open", Button::Primary).clicked() {
                                    reopen = true;
                                }
                                if button(ui, "Dismiss", Button::Small).clicked() {
                                    dismiss = true;
                                }
                            }
                        });
                    });
            });

        if reopen {
            self.open_quote_search_dialog();
        } else if dismiss {
            self.quote_search.scan_finished_banner = None;
        }
    }

    pub(crate) fn draw_quote_search_modal(&mut self, ctx: &egui::Context) {
        self.poll_quote_index(ctx);
        if self.quote_search.index_dirty {
            self.start_quote_index(ctx);
        }
        if !self.quote_search.open {
            self.draw_quote_search_scan_banner(ctx);
            return;
        }
        self.poll_nestc_lookup(ctx);
        if self.quote_search.filter_dirty {
            self.apply_quote_filter(ctx);
        }

        let mut open = self.quote_search.open;
        let mut add_dir = false;
        let mut remove_dir_idx: Option<usize> = None;
        let mut open_folder: Option<PathBuf> = None;
        let mut open_nestc: Option<PathBuf> = None;
        let mut quick_rescan_now = false;
        let mut rescan_now = false;
        let mut close_now = false;
        let is_indexing = self.quote_search.index_rx.is_some();
        let can_quick = self.quote_search.index_loaded
            && !self.quote_search.index.leaf_mtimes.is_empty()
            && !self.quote_search.deep_scan;

        centered_modal_window(ctx, "Find Quote / Order Folder", &mut open)
            .default_width(600.0)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label("Search:");
                    let resp = ui.add(
                        egui::TextEdit::singleline(&mut self.quote_search.query)
                            .hint_text("SO / PQ #, customer name, or folder...")
                            .desired_width(300.0),
                    );
                    if self.quote_search.focus_query {
                        resp.request_focus();
                        self.quote_search.focus_query = false;
                    }
                    if resp.changed() {
                        self.quote_search.filter_dirty = true;
                        self.quote_search.filter_debounce_nestc = true;
                    }
                    if can_quick
                        && button(ui, "Quick", Button::Small)
                            .on_hover_text("Skip unchanged folders using modified timestamps")
                            .clicked()
                    {
                        quick_rescan_now = true;
                    }
                    if button(ui, "Rescan", Button::Small)
                        .on_hover_text("Run a full parallel scan of configured directories for SO / PQ folders")
                        .clicked()
                    {
                        rescan_now = true;
                    }
                    if is_indexing {
                        ui.spinner();
                    }
                });

                ui.add_space(4.0);
                egui::CollapsingHeader::new(format!(
                    "Configured Directories ({})",
                    self.quote_search.dirs.len()
                ))
                .default_open(self.quote_search.dirs.is_empty())
                .show(ui, |ui| {
                    for (idx, d) in self.quote_search.dirs.iter().enumerate() {
                        ui.horizontal(|ui| {
                            ui.label(d.display().to_string());
                            if button(ui, "✕", Button::Small).clicked() {
                                remove_dir_idx = Some(idx);
                            }
                        });
                    }
                    if button(ui, "+ Add Directory...", Button::Small).clicked() {
                        add_dir = true;
                    }
                    ui.checkbox(
                        &mut self.quote_search.deep_scan,
                        "Deep scan (include nested SO / PQ, depth 6 — slower)",
                    );
                });

                if !self.quote_search.index.missing_roots.is_empty() {
                    let missing = self
                        .quote_search
                        .index
                        .missing_roots
                        .iter()
                        .map(|p| p.display().to_string())
                        .collect::<Vec<_>>()
                        .join(", ");
                    status_line(
                        ui,
                        &format!("Unavailable folder(s): {missing}"),
                        StatusTone::Warning,
                    );
                }

                ui.separator();
                if !self.quote_search.dirs.is_empty() {
                    let indexed_total = self.quote_search.index.folders.len();
                    let query_empty = self.quote_search.query.trim().is_empty();
                    if is_indexing {
                        let (scanned, found) = self
                            .quote_search
                            .index_progress
                            .as_ref()
                            .map(|p| {
                                (
                                    p.scanned_dirs.load(Ordering::Relaxed),
                                    p.found_dirs.load(Ordering::Relaxed),
                                )
                            })
                            .unwrap_or((0, 0));
                        ui.horizontal(|ui| {
                            ui.spinner();
                            ui.label(format!(
                                "Scanning: {scanned} directories checked · {found} SO / PQ found"
                            ));
                        });
                    } else {
                        let shown = self.quote_search.results.len();
                        let matched = self.quote_search.total_matches;
                        let summary = if query_empty {
                            if matched > shown {
                                format!(
                                    "Showing {shown} of {indexed_total} indexed SO / PQ directories — refine your search."
                                )
                            } else {
                                format!("{indexed_total} SO / PQ directories indexed")
                            }
                        } else if matched > shown {
                            format!(
                                "Showing {shown} of {matched} matching ({indexed_total} SO / PQ indexed)"
                            )
                        } else {
                            format!("{matched} matching ({indexed_total} SO / PQ indexed)")
                        };
                        status_line(ui, &summary, StatusTone::Dim);
                    }
                    if self.quote_search.index.truncated_scan {
                        status_line(
                            ui,
                            "Directory scan hit safety limit; some deeper folders may not be shown.",
                            StatusTone::Warning,
                        );
                    }
                }

                if self.quote_search.dirs.is_empty() {
                    status_line(
                        ui,
                        "Add one or more quote/order root folders above to search (SO / PQ folders).",
                        StatusTone::Dim,
                    );
                } else if self.quote_search.results.is_empty() && !is_indexing {
                    status_line(
                        ui,
                        "No matching SO / PQ folders found. Click Rescan to check for new folders.",
                        StatusTone::Dim,
                    );
                } else if !self.quote_search.results.is_empty() {
                    egui::ScrollArea::vertical()
                        .max_height(300.0)
                        .show(ui, |ui| {
                            for m in &self.quote_search.results {
                                ui.group(|ui| {
                                    ui.horizontal(|ui| {
                                        ui.strong(&m.name);
                                        ui.with_layout(
                                            egui::Layout::right_to_left(egui::Align::Center),
                                            |ui| {
                                                if button(ui, "Open Folder", Button::Small).clicked()
                                                {
                                                    open_folder = Some(m.path.clone());
                                                }
                                                for nf in m.nestc_files.iter().take(2) {
                                                    let fname = nf
                                                        .file_name()
                                                        .and_then(|s| s.to_str())
                                                        .unwrap_or("bed.nestc");
                                                    if button(
                                                        ui,
                                                        &format!("Open {fname}"),
                                                        Button::Primary,
                                                    )
                                                    .clicked()
                                                    {
                                                        open_nestc = Some(nf.clone());
                                                    }
                                                }
                                            },
                                        );
                                    });
                                    ui.small(m.path.display().to_string());
                                });
                            }
                        });
                }

                ui.separator();
                if button(ui, "Close", Button::Small).clicked() {
                    close_now = true;
                }
            });

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            close_now = true;
        }

        if quick_rescan_now {
            self.trigger_quote_search_quick_rescan(ctx);
        } else if rescan_now {
            self.trigger_quote_search_rescan(ctx);
        } else if add_dir
            && let Some(folder) = rfd::FileDialog::new().pick_folder()
        {
            if !self.quote_search.dirs.contains(&folder) {
                self.quote_search.dirs.push(folder);
                if let Some(cfg_dir) = nestcraft_data_dir()
                    && let Err(e) = save_quote_search_dirs_to_dir(&cfg_dir, &self.quote_search.dirs)
                {
                    self.status = format!("Warning: failed to save search folders: {e}");
                }
            }
            self.quote_search.nestc_cache.clear();
            self.quote_search.index_dirty = true;
        } else if let Some(idx) = remove_dir_idx
            && idx < self.quote_search.dirs.len()
        {
            self.quote_search.dirs.remove(idx);
            if let Some(cfg_dir) = nestcraft_data_dir()
                && let Err(e) = save_quote_search_dirs_to_dir(&cfg_dir, &self.quote_search.dirs)
            {
                self.status = format!("Warning: failed to save search folders: {e}");
            }
            self.quote_search.nestc_cache.clear();
            self.quote_search.index_dirty = true;
        } else if let Some(folder) = open_folder {
            match super::open_file_in_default_app(&folder) {
                Ok(()) => self.status = format!("Opened folder {}", folder.display()),
                Err(e) => self.status = format!("Failed to open folder: {e}"),
            }
        } else if let Some(nf) = open_nestc {
            self.quote_search.open = false;
            self.start_import_files(vec![nf], ctx);
        } else if close_now || !open {
            self.quote_search.open = false;
        }
    }
}
