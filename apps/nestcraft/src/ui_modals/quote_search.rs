use std::collections::{HashMap, HashSet, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use super::centered_modal_window;
use crate::app::*;
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::{Button, StatusTone, button, status_line};

const MAX_SEARCH_DEPTH: usize = 6;
const MAX_VISITED_DIRS: usize = 100_000;
const MAX_DISPLAY_RESULTS: usize = 80;
const SCAN_FINISHED_BANNER_TTL: Duration = Duration::from_secs(8);

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct QuoteFolderMatch {
    pub(crate) name: String,
    pub(crate) path: PathBuf,
    pub(crate) nestc_files: Vec<PathBuf>,
}

#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub(crate) struct IndexedQuoteFolder {
    pub(crate) name: String,
    pub(crate) name_lower: String,
    pub(crate) rel_path_lower: String,
    pub(crate) path: PathBuf,
    pub(crate) depth: usize,
}

#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
struct PersistedQuoteDirIndex {
    dirs: Vec<PathBuf>,
    folders: Vec<IndexedQuoteFolder>,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct QuoteDirIndex {
    pub(crate) folders: Vec<IndexedQuoteFolder>,
    pub(crate) missing_roots: Vec<PathBuf>,
    pub(crate) truncated_scan: bool,
}

#[derive(Default)]
pub(crate) struct IndexScanProgress {
    pub(crate) scanned_dirs: AtomicUsize,
    pub(crate) found_dirs: AtomicUsize,
}

#[derive(Default)]
pub(crate) struct QuoteSearchState {
    pub(crate) open: bool,
    pub(crate) focus_query: bool,
    pub(crate) query: String,
    pub(crate) dirs: Vec<PathBuf>,
    pub(crate) index: QuoteDirIndex,
    pub(crate) index_loaded: bool,
    pub(crate) index_dirty: bool,
    pub(crate) index_generation: u64,
    pub(crate) index_cancel: Option<Arc<AtomicBool>>,
    pub(crate) index_progress: Option<Arc<IndexScanProgress>>,
    pub(crate) index_rx: Option<std::sync::mpsc::Receiver<(u64, QuoteDirIndex)>>,
    pub(crate) scan_finished_banner: Option<(usize, Instant)>,
    pub(crate) filter_dirty: bool,
    pub(crate) results: Vec<QuoteFolderMatch>,
    pub(crate) total_matches: usize,
    pub(crate) nestc_cache: HashMap<PathBuf, Vec<PathBuf>>,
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
    let persisted = load_json_from_dir::<PersistedQuoteDirIndex>(dir, QUOTE_SEARCH_INDEX_FILE)?;
    if persisted.dirs != expected_dirs {
        return None;
    }
    let folders = persisted
        .folders
        .into_iter()
        .filter(|f| is_quote_or_order_dir_name(&f.name))
        .collect();
    Some(QuoteDirIndex {
        folders,
        missing_roots: Vec::new(),
        truncated_scan: false,
    })
}

pub(crate) fn save_quote_search_index_to_dir(
    dir: &Path,
    dirs: &[PathBuf],
    index: &QuoteDirIndex,
) -> Result<(), String> {
    let payload = PersistedQuoteDirIndex {
        dirs: dirs.to_vec(),
        folders: index.folders.clone(),
    };
    save_json_atomic(dir, QUOTE_SEARCH_INDEX_FILE, &payload)
}

/// Only directories whose name starts with `SO` or `PQ` (case-insensitive) are relevant.
pub(crate) fn is_quote_or_order_dir_name(name: &str) -> bool {
    let mut chars = name.chars();
    let Some(c0) = chars.next() else {
        return false;
    };
    let Some(c1) = chars.next() else {
        return false;
    };
    (c0.eq_ignore_ascii_case(&'S') && c1.eq_ignore_ascii_case(&'O'))
        || (c0.eq_ignore_ascii_case(&'P') && c1.eq_ignore_ascii_case(&'Q'))
}

fn should_skip_dir_name(name: &str) -> bool {
    name.starts_with('.') || name.starts_with('$')
}

/// Walk configured `dirs` (BFS up to `MAX_SEARCH_DEPTH`) and collect all `SO*`/`PQ*` folders.
pub(crate) fn index_quote_order_dirs_cancellable(
    dirs: &[PathBuf],
    cancel: Option<&AtomicBool>,
) -> QuoteDirIndex {
    index_quote_order_dirs_with_progress(dirs, cancel, None)
}

fn index_quote_order_dirs_with_progress(
    dirs: &[PathBuf],
    cancel: Option<&AtomicBool>,
    progress: Option<&IndexScanProgress>,
) -> QuoteDirIndex {
    let mut index = QuoteDirIndex::default();
    let mut seen_paths: HashSet<PathBuf> = HashSet::new();
    let mut visited_dirs: usize = 0;

    for root in dirs {
        if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
            break;
        }
        if !root.is_dir() {
            index.missing_roots.push(root.clone());
            continue;
        }
        let mut queue: VecDeque<(PathBuf, usize)> = VecDeque::new();
        queue.push_back((root.clone(), 0));

        while let Some((dir, depth)) = queue.pop_front() {
            if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
                break;
            }
            if depth >= MAX_SEARCH_DEPTH {
                continue;
            }
            if visited_dirs >= MAX_VISITED_DIRS {
                index.truncated_scan = true;
                break;
            }
            visited_dirs += 1;
            if let Some(p) = progress {
                p.scanned_dirs.store(visited_dirs, Ordering::Relaxed);
            }

            let Ok(entries) = std::fs::read_dir(&dir) else {
                continue;
            };
            for entry in entries.flatten() {
                if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
                    break;
                }
                let Ok(ft) = entry.file_type() else {
                    continue;
                };
                if !ft.is_dir() {
                    continue;
                }
                let name = entry.file_name().to_string_lossy().into_owned();
                if should_skip_dir_name(&name) {
                    continue;
                }
                let path = entry.path();
                if is_quote_or_order_dir_name(&name) && seen_paths.insert(path.clone()) {
                    let rel = path.strip_prefix(root).unwrap_or(&path);
                    index.folders.push(IndexedQuoteFolder {
                        name_lower: name.to_lowercase(),
                        rel_path_lower: rel.to_string_lossy().to_lowercase(),
                        name,
                        path: path.clone(),
                        depth: depth + 1,
                    });
                    if let Some(p) = progress {
                        p.found_dirs.store(index.folders.len(), Ordering::Relaxed);
                    }
                }
                if depth + 1 < MAX_SEARCH_DEPTH {
                    queue.push_back((path, depth + 1));
                }
            }
        }
    }

    index
        .folders
        .sort_by(|a, b| a.name_lower.cmp(&b.name_lower).then_with(|| a.path.cmp(&b.path)));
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
    ranked.sort_by(|(r_a, a), (r_b, b)| {
        r_a.cmp(r_b)
            .then_with(|| a.depth.cmp(&b.depth))
            .then_with(|| a.name_lower.cmp(&b.name_lower))
    });

    let matches = ranked
        .into_iter()
        .take(max_results)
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
        {
            self.quote_search.index_dirty = true;
        }
        self.quote_search.filter_dirty = true;
    }

    pub(crate) fn trigger_quote_search_rescan(&mut self, ctx: &egui::Context) {
        self.quote_search.nestc_cache.clear();
        self.quote_search.scan_finished_banner = None;
        self.quote_search.index_dirty = true;
        if !self.quote_search.dirs.is_empty() {
            self.quote_search.open = false;
            self.status = "Rescanning quote/order directories in background...".to_owned();
        }
        self.start_quote_index(ctx);
    }

    fn start_quote_index(&mut self, ctx: &egui::Context) {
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
                let idx = index_quote_order_dirs_with_progress(
                    &dirs,
                    Some(&cancel_bg),
                    Some(&progress_bg),
                );
                if !cancel_bg.load(Ordering::Relaxed) {
                    if let Some(cfg_dir) = cache_dir {
                        let _ = save_quote_search_index_to_dir(&cfg_dir, &dirs, &idx);
                    }
                    let _ = tx.send((index_gen, idx));
                    ctx_bg.request_repaint();
                }
            })
            .is_err()
        {
            self.quote_search.index_rx = None;
            self.quote_search.index_cancel = None;
            self.quote_search.index_progress = None;
            self.quote_search.index =
                index_quote_order_dirs_cancellable(&self.quote_search.dirs, None);
            self.quote_search.index_loaded = true;
            if let Some(cfg_dir) = nestcraft_data_dir() {
                let _ = save_quote_search_index_to_dir(
                    &cfg_dir,
                    &self.quote_search.dirs,
                    &self.quote_search.index,
                );
            }
            self.quote_search.filter_dirty = true;
        }
    }

    pub(crate) fn poll_quote_index(&mut self, ctx: &egui::Context) {
        let Some(rx) = &self.quote_search.index_rx else {
            return;
        };
        ctx.request_repaint_after(Duration::from_millis(80));
        match rx.try_recv() {
            Ok((index_gen, index)) => {
                if index_gen == self.quote_search.index_generation {
                    let found_count = index.folders.len();
                    self.quote_search.index = index;
                    self.quote_search.index_loaded = true;
                    self.quote_search.index_rx = None;
                    self.quote_search.index_cancel = None;
                    self.quote_search.index_progress = None;
                    self.quote_search.filter_dirty = true;
                    if !self.quote_search.open {
                        self.quote_search.scan_finished_banner = Some((found_count, Instant::now()));
                    }
                    self.status = format!(
                        "Directory rescan finished: {found_count} SO / PQ folder(s) indexed"
                    );
                }
            }
            Err(std::sync::mpsc::TryRecvError::Empty) => {}
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                self.quote_search.index_rx = None;
                self.quote_search.index_cancel = None;
                self.quote_search.index_progress = None;
            }
        }
    }

    fn apply_quote_filter(&mut self, ctx: &egui::Context) {
        self.quote_search.filter_dirty = false;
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

        if !uncached.is_empty() {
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
                let mut found = Vec::with_capacity(paths.len());
                for p in paths {
                    if cancel_bg.load(Ordering::Relaxed) {
                        return;
                    }
                    let files = find_nestc_files_in_dir(&p);
                    found.push((p, files));
                }
                if !cancel_bg.load(Ordering::Relaxed) {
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
        let mut rescan_now = false;
        let mut close_now = false;
        let is_indexing = self.quote_search.index_rx.is_some();

        centered_modal_window(ctx, "Find Quote / Order Folder", &mut open)
            .default_width(600.0)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label("Search:");
                    let resp = ui.add(
                        egui::TextEdit::singleline(&mut self.quote_search.query)
                            .hint_text("SO / PQ #, customer name, or folder...")
                            .desired_width(340.0),
                    );
                    if self.quote_search.focus_query {
                        resp.request_focus();
                        self.quote_search.focus_query = false;
                    }
                    if resp.changed() {
                        self.quote_search.filter_dirty = true;
                    }
                    if button(ui, "Rescan", Button::Small)
                        .on_hover_text("Scan configured directories in the background for new SO / PQ folders")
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

        if rescan_now {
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
