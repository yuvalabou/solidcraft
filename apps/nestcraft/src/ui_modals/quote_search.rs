use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use super::centered_modal_window;
use crate::app::*;
use solidcraft_ui_kit::{Button, StatusTone, button, status_line};

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct QuoteFolderMatch {
    pub(crate) name: String,
    pub(crate) path: PathBuf,
    pub(crate) nestc_files: Vec<PathBuf>,
}

#[derive(Default)]
pub(crate) struct QuoteSearchState {
    pub(crate) open: bool,
    pub(crate) query: String,
    pub(crate) dirs: Vec<PathBuf>,
    pub(crate) results: Vec<QuoteFolderMatch>,
    pub(crate) dirty: bool,
    pub(crate) dirty_since: Option<Instant>,
    pub(crate) generation: u64,
    pub(crate) cancel: Option<Arc<AtomicBool>>,
    pub(crate) rx: Option<std::sync::mpsc::Receiver<(u64, Vec<QuoteFolderMatch>)>>,
}

const QUOTE_SEARCH_DIRS_FILE: &str = "quote_search_dirs.json";

pub(crate) fn load_quote_search_dirs_from_dir(dir: &Path) -> Vec<PathBuf> {
    let path = dir.join(QUOTE_SEARCH_DIRS_FILE);
    let Ok(bytes) = std::fs::read(path) else {
        return Vec::new();
    };
    serde_json::from_slice::<Vec<PathBuf>>(&bytes).unwrap_or_default()
}

pub(crate) fn save_quote_search_dirs_to_dir(dir: &Path, dirs: &[PathBuf]) -> Result<(), String> {
    std::fs::create_dir_all(dir).map_err(|e| format!("Failed to create config dir: {e}"))?;
    let json = serde_json::to_string_pretty(dirs)
        .map_err(|e| format!("Failed to serialize quote search dirs: {e}"))?;
    write_bytes_atomic(&dir.join(QUOTE_SEARCH_DIRS_FILE), json.as_bytes())
        .map_err(|e| format!("Failed to save quote search dirs: {e}"))
}

/// Search configured `dirs` (up to 3 levels deep) for quote/order folders matching `query`.
pub(crate) fn search_quote_order_dirs(
    dirs: &[PathBuf],
    query: &str,
    max_results: usize,
) -> Vec<QuoteFolderMatch> {
    search_quote_order_dirs_cancellable(dirs, query, max_results, None)
}

fn search_quote_order_dirs_cancellable(
    dirs: &[PathBuf],
    query: &str,
    max_results: usize,
    cancel: Option<&AtomicBool>,
) -> Vec<QuoteFolderMatch> {
    let tokens: Vec<String> = query
        .split_whitespace()
        .map(|s| s.to_ascii_lowercase())
        .filter(|s| !s.is_empty())
        .collect();
    let mut matches = Vec::new();
    for root in dirs {
        if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
            break;
        }
        if !root.is_dir() {
            continue;
        }
        collect_matching_folders(root, 0, 3, &tokens, max_results, cancel, &mut matches);
        if matches.len() >= max_results {
            break;
        }
    }
    matches.sort_by(|a, b| a.name.to_lowercase().cmp(&b.name.to_lowercase()));
    matches
}

fn collect_matching_folders(
    dir: &Path,
    depth: usize,
    max_depth: usize,
    tokens: &[String],
    max_results: usize,
    cancel: Option<&AtomicBool>,
    out: &mut Vec<QuoteFolderMatch>,
) {
    if depth >= max_depth
        || out.len() >= max_results
        || cancel.is_some_and(|c| c.load(Ordering::Relaxed))
    {
        return;
    }
    let Ok(entries) = std::fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        if out.len() >= max_results || cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
            break;
        }
        let path = entry.path();
        if !path.is_dir() {
            continue;
        }
        let name = entry.file_name().to_string_lossy().into_owned();
        let path_lower = path.to_string_lossy().to_ascii_lowercase();
        let is_match = tokens.is_empty() || tokens.iter().all(|tok| path_lower.contains(tok));
        if is_match {
            let nestc_files = find_nestc_files_in_dir(&path);
            out.push(QuoteFolderMatch {
                name,
                path: path.clone(),
                nestc_files,
            });
        }
        collect_matching_folders(&path, depth + 1, max_depth, tokens, max_results, cancel, out);
    }
}

fn find_nestc_files_in_dir(dir: &Path) -> Vec<PathBuf> {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut files: Vec<PathBuf> = entries
        .flatten()
        .map(|e| e.path())
        .filter(|p| {
            p.is_file()
                && p.extension()
                    .and_then(|s| s.to_str())
                    .is_some_and(|ext| ext.eq_ignore_ascii_case("nestc"))
        })
        .collect();
    files.sort();
    files
}

impl NestCraftApp {
    pub(crate) fn open_quote_search_dialog(&mut self) {
        self.quote_search.open = true;
        self.quote_search.dirty = true;
    }

    fn start_quote_search(&mut self, ctx: &egui::Context) {
        self.quote_search.dirty = false;
        self.quote_search.dirty_since = None;
        if let Some(prev_cancel) = self.quote_search.cancel.take() {
            prev_cancel.store(true, Ordering::Relaxed);
        }
        self.quote_search.generation = self.quote_search.generation.wrapping_add(1);
        let search_gen = self.quote_search.generation;
        if self.quote_search.dirs.is_empty() {
            self.quote_search.results.clear();
            self.quote_search.rx = None;
            return;
        }
        let dirs = self.quote_search.dirs.clone();
        let query = self.quote_search.query.clone();
        let ctx_bg = ctx.clone();
        let cancel = Arc::new(AtomicBool::new(false));
        let cancel_bg = cancel.clone();
        self.quote_search.cancel = Some(cancel);
        let (tx, rx) = std::sync::mpsc::channel();
        self.quote_search.rx = Some(rx);
        if std::thread::Builder::new()
            .name("nestcraft-quote-search".into())
            .spawn(move || {
                let res = search_quote_order_dirs_cancellable(&dirs, &query, 80, Some(&cancel_bg));
                if !cancel_bg.load(Ordering::Relaxed) {
                    let _ = tx.send((search_gen, res));
                    ctx_bg.request_repaint();
                }
            })
            .is_err()
        {
            self.quote_search.rx = None;
            self.quote_search.cancel = None;
            self.quote_search.results =
                search_quote_order_dirs(&self.quote_search.dirs, &self.quote_search.query, 80);
        }
    }

    fn poll_quote_search(&mut self, ctx: &egui::Context) {
        let Some(rx) = &self.quote_search.rx else {
            return;
        };
        ctx.request_repaint_after(Duration::from_millis(80));
        match rx.try_recv() {
            Ok((search_gen, results)) => {
                if search_gen == self.quote_search.generation {
                    self.quote_search.results = results;
                    self.quote_search.rx = None;
                    self.quote_search.cancel = None;
                }
            }
            Err(std::sync::mpsc::TryRecvError::Empty) => {}
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                self.quote_search.rx = None;
                self.quote_search.cancel = None;
            }
        }
    }

    pub(crate) fn draw_quote_search_modal(&mut self, ctx: &egui::Context) {
        if !self.quote_search.open {
            return;
        }
        self.poll_quote_search(ctx);
        if self.quote_search.dirty {
            let ready = self
                .quote_search
                .dirty_since
                .is_none_or(|t| t.elapsed() >= Duration::from_millis(150));
            if ready {
                self.start_quote_search(ctx);
            } else {
                ctx.request_repaint_after(Duration::from_millis(50));
            }
        }
        let mut open = self.quote_search.open;
        let mut add_dir = false;
        let mut remove_dir_idx: Option<usize> = None;
        let mut open_folder: Option<PathBuf> = None;
        let mut open_nestc: Option<PathBuf> = None;
        let mut close_now = false;

        centered_modal_window(ctx, "Find Quote / Order Folder", &mut open)
            .default_width(600.0)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label("Search:");
                    let resp = ui.add(
                        egui::TextEdit::singleline(&mut self.quote_search.query)
                            .hint_text("Quote #, customer name, or folder...")
                            .desired_width(340.0),
                    );
                    if resp.changed() {
                        self.quote_search.dirty = true;
                        self.quote_search.dirty_since = Some(Instant::now());
                    }
                    if button(ui, "Refresh", Button::Small).clicked() {
                        self.quote_search.dirty = true;
                        self.quote_search.dirty_since = None;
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

                ui.separator();
                if self.quote_search.dirs.is_empty() {
                    status_line(
                        ui,
                        "Add one or more quote/order root folders above to search.",
                        StatusTone::Dim,
                    );
                } else if self.quote_search.rx.is_some() && self.quote_search.results.is_empty() {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label("Searching folders...");
                    });
                } else if self.quote_search.results.is_empty() {
                    status_line(ui, "No matching quote/order folders found.", StatusTone::Dim);
                } else {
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
                                                if button(ui, "Open Folder", Button::Small).clicked() {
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

        if add_dir
            && let Some(folder) = rfd::FileDialog::new().pick_folder()
        {
            if !self.quote_search.dirs.contains(&folder) {
                self.quote_search.dirs.push(folder);
                if let Some(cfg_dir) = nestcraft_data_dir() {
                    let _ = save_quote_search_dirs_to_dir(&cfg_dir, &self.quote_search.dirs);
                }
            }
            self.quote_search.dirty = true;
        } else if let Some(idx) = remove_dir_idx
            && idx < self.quote_search.dirs.len()
        {
            self.quote_search.dirs.remove(idx);
            if let Some(cfg_dir) = nestcraft_data_dir() {
                let _ = save_quote_search_dirs_to_dir(&cfg_dir, &self.quote_search.dirs);
            }
            self.quote_search.dirty = true;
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
