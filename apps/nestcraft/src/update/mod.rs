//! In-app update notifications, verification, and one-click self-update for NestCraft.

pub mod http;
pub mod install;

#[cfg(test)]
mod tests;

use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::mpsc::{Receiver, TryRecvError};

use serde::{Deserialize, Serialize};
use serde_json::Value;

use http::{FetchError, MAX_RELEASE_BYTES};

pub const RELEASES_API: &str =
    "https://api.github.com/repos/yuvalabou/solidcraft/releases?per_page=50";
pub const RELEASES_PAGE: &str = "https://github.com/yuvalabou/solidcraft/releases";
pub const TAG_PREFIX: &str = "nestcraft-v";
const RELEASE_URL_PREFIX: &str = "https://github.com/yuvalabou/solidcraft/releases/";

pub const CHECK_INTERVAL_S: f64 = 24.0 * 3600.0;
pub const REMIND_DELAY_S: f64 = 3.0 * 24.0 * 3600.0;
pub const MANUAL_COOLDOWN_S: f64 = 30.0;
pub const RETRY_AFTER_FAILURE_S: f64 = 3600.0;

const UPDATE_MEMO_FILE: &str = "update.json";
const MAX_NOTES: usize = 64 * 1024;
const MAX_ASSETS: usize = 200;

pub fn unix_now() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

// ---- versions ----------------------------------------------------------------------------------

pub fn parse_version(v: &str) -> Option<semver::Version> {
    let v = v.trim();
    let stripped = v
        .strip_prefix(TAG_PREFIX)
        .or_else(|| v.strip_prefix('v'))
        .unwrap_or(v);
    semver::Version::parse(stripped).ok()
}

pub fn comparable(v: &semver::Version) -> semver::Version {
    let mut v = v.clone();
    if v.pre.as_str().starts_with("nightly") {
        v.pre = semver::Prerelease::EMPTY;
    }
    v.build = semver::BuildMetadata::EMPTY;
    v
}

pub fn is_newer(latest: &str, current: &str) -> bool {
    let (Some(latest), Some(current)) = (parse_version(latest), parse_version(current)) else {
        return false;
    };
    latest.pre.is_empty() && latest > comparable(&current)
}

pub fn current_version() -> &'static str {
    option_env!("NESTCRAFT_VERSION")
        .filter(|v| !v.is_empty())
        .unwrap_or(env!("CARGO_PKG_VERSION"))
}

pub fn release_build() -> bool {
    option_env!("NESTCRAFT_VERSION").is_some_and(|v| !v.is_empty()) && !cfg!(debug_assertions)
}

// ---- installation kind -------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum InstallKind {
    Dev,
    WindowsPortable,
    WindowsExe,
    Other,
}

impl InstallKind {
    pub fn checks(&self) -> bool {
        !matches!(self, Self::Dev)
    }
}

pub fn detect(
    os: &str,
    is_release: bool,
    exe: Option<&Path>,
    exists: &dyn Fn(&Path) -> bool,
) -> InstallKind {
    if !is_release {
        return InstallKind::Dev;
    }
    if os == "windows" {
        if let Some(exe_path) = exe
            && let Some(dir) = exe_path.parent()
            && (exists(&dir.join("LICENSE"))
                || exists(&dir.join("THIRD-PARTY-LICENSES.txt"))
                || exists(&dir.join("PORTABLE")))
        {
            return InstallKind::WindowsPortable;
        }
        return InstallKind::WindowsExe;
    }
    InstallKind::Other
}

pub fn this_install() -> InstallKind {
    let exe = std::env::current_exe().ok();
    detect(
        std::env::consts::OS,
        release_build(),
        exe.as_deref(),
        &|p| p.exists(),
    )
}

// ---- releases ----------------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Asset {
    pub name: String,
    pub url: String,
    pub size: u64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Release {
    pub tag: String,
    pub version: String,
    pub notes: String,
    pub html_url: String,
    pub assets: Vec<Asset>,
}

fn is_loopback_http(url: &str) -> bool {
    let Some(rest) = url.strip_prefix("http://") else {
        return false;
    };
    let authority = rest.split('/').next().unwrap_or("");
    let host = if let Some(after) = authority.strip_prefix('[') {
        after.split(']').next().unwrap_or("")
    } else {
        authority.split(':').next().unwrap_or("")
    };
    matches!(host, "localhost" | "127.0.0.1" | "::1")
}

fn is_allowed_url(url: &str, custom_feed_url: Option<&str>) -> bool {
    if url.starts_with(RELEASE_URL_PREFIX)
        || url.starts_with("https://api.github.com/repos/yuvalabou/solidcraft/releases/")
    {
        return true;
    }
    if let Some(feed) = custom_feed_url.map(str::trim).filter(|s| !s.is_empty()) {
        // Require HTTPS for remote custom feeds; allow HTTP only on loopback for local testing.
        if !feed.starts_with("https://") && !is_loopback_http(feed) {
            return false;
        }
        // Allow assets hosted under the same scheme+authority as the custom feed.
        if let Some((scheme, rest)) = feed.split_once("://")
            && let Some((authority, _)) = rest.split_once('/')
        {
            let prefix = format!("{scheme}://{authority}/");
            return url.starts_with(&prefix);
        }
    }
    false
}

impl Release {
    pub fn from_json_value(v: &Value, custom_feed_url: Option<&str>) -> Option<Self> {
        let tag = v.get("tag_name")?.as_str()?.trim().to_owned();
        let parsed = parse_version(&tag)?;
        let html_url = v
            .get("html_url")
            .and_then(Value::as_str)
            .filter(|u| is_allowed_url(u, custom_feed_url))
            .unwrap_or(RELEASES_PAGE)
            .to_owned();
        let notes = v
            .get("body")
            .and_then(Value::as_str)
            .unwrap_or_default()
            .chars()
            .take(MAX_NOTES)
            .collect();
        let assets = v
            .get("assets")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .take(MAX_ASSETS)
                    .filter_map(|a| {
                        let name = a.get("name")?.as_str()?.trim().to_owned();
                        let url = a.get("browser_download_url")?.as_str()?.trim().to_owned();
                        let size = a.get("size")?.as_u64()?;
                        if name.is_empty() || !is_allowed_url(&url, custom_feed_url) {
                            return None;
                        }
                        Some(Asset { name, url, size })
                    })
                    .collect()
            })
            .unwrap_or_default();
        Some(Self {
            tag,
            version: parsed.to_string(),
            notes,
            html_url,
            assets,
        })
    }

    pub fn parse_single(bytes: &[u8], custom_feed_url: Option<&str>) -> Result<Self, FetchError> {
        let v: Value =
            serde_json::from_slice(bytes).map_err(|e| FetchError::Failed(e.to_string()))?;
        Self::from_json_value(&v, custom_feed_url)
            .ok_or_else(|| FetchError::Failed("invalid release JSON".into()))
    }

    pub fn parse_github_list(bytes: &[u8]) -> Result<Option<Self>, FetchError> {
        let arr: Vec<Value> =
            serde_json::from_slice(bytes).map_err(|e| FetchError::Failed(e.to_string()))?;
        let mut best: Option<(semver::Version, Self)> = None;
        for item in &arr {
            if item.get("draft").and_then(Value::as_bool).unwrap_or(false) {
                continue;
            }
            if item
                .get("prerelease")
                .and_then(Value::as_bool)
                .unwrap_or(false)
            {
                continue;
            }
            let Some(tag) = item.get("tag_name").and_then(Value::as_str) else {
                continue;
            };
            if !tag.starts_with(TAG_PREFIX) {
                continue;
            }
            let Some(ver) = parse_version(tag) else {
                continue;
            };
            if !ver.pre.is_empty() {
                continue;
            }
            let Some(rel) = Self::from_json_value(item, None) else {
                continue;
            };
            if best.as_ref().is_none_or(|(b, _)| ver > *b) {
                best = Some((ver, rel));
            }
        }
        Ok(best.map(|(_, rel)| rel))
    }

    pub fn asset_for(&self, kind: &InstallKind, arch: &str) -> Option<&Asset> {
        let arch_tag = match arch {
            "x86_64" => "x64",
            "aarch64" => "arm64",
            "x86" => "x86",
            other => other,
        };
        let zip_name = format!("nestcraft-{}-windows-{arch_tag}-portable.zip", self.version);
        let exe_name = format!("nestcraft-{}-windows-{arch_tag}.exe", self.version);
        match kind {
            InstallKind::WindowsPortable => self.assets.iter().find(|a| a.name == zip_name),
            InstallKind::WindowsExe | InstallKind::Dev | InstallKind::Other => self
                .assets
                .iter()
                .find(|a| a.name == zip_name)
                .or_else(|| self.assets.iter().find(|a| a.name == exe_name)),
        }
    }
}

// ---- persistence -------------------------------------------------------------------------------

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct Memo {
    pub check_on_startup: bool,
    pub auto_check: bool,
    pub last_checked: f64,
    pub rate_limited_until: f64,
    pub skipped_version: Option<String>,
    pub remind_after: f64,
    pub custom_feed_url: Option<String>,
}

impl Default for Memo {
    fn default() -> Self {
        Self {
            check_on_startup: true,
            auto_check: true,
            last_checked: 0.0,
            rate_limited_until: 0.0,
            skipped_version: None,
            remind_after: 0.0,
            custom_feed_url: None,
        }
    }
}

impl Memo {
    pub fn load_from_dir(dir: &Path) -> Self {
        let Ok(bytes) = std::fs::read(dir.join(UPDATE_MEMO_FILE)) else {
            return Self::default();
        };
        serde_json::from_slice(&bytes).unwrap_or_default()
    }

    pub fn save_to_dir(&self, dir: &Path) -> Result<(), String> {
        crate::app::save_json_atomic(dir, UPDATE_MEMO_FILE, self)
    }

    pub fn due(&self, now: f64, at_launch: bool) -> bool {
        if now < self.rate_limited_until {
            return false;
        }
        if at_launch {
            return self.check_on_startup;
        }
        self.auto_check && now - self.last_checked >= CHECK_INTERVAL_S
    }

    pub fn recorded(&mut self, now: f64, result: &Result<Option<Release>, FetchError>) {
        match result {
            Ok(_) => {
                self.last_checked = now;
                self.rate_limited_until = 0.0;
            }
            Err(FetchError::RateLimited { retry_after_s }) => {
                self.rate_limited_until = now + (*retry_after_s as f64);
                self.last_checked = now;
            }
            Err(FetchError::Failed(_)) => {
                self.last_checked = now - (CHECK_INTERVAL_S - RETRY_AFTER_FAILURE_S);
            }
        }
    }

    pub fn offers(&self, release: &Release, current: &str, now: f64) -> bool {
        if !is_newer(&release.tag, current) {
            return false;
        }
        if self
            .skipped_version
            .as_deref()
            .is_some_and(|s| s == release.version)
        {
            return false;
        }
        now >= self.remind_after
    }
}

// ---- running state -----------------------------------------------------------------------------

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum Status {
    #[default]
    Idle,
    Checking,
    UpToDate,
    Failed(String),
}

pub struct Updater {
    pub open: bool,
    pub kind: Option<InstallKind>,
    pub status: Status,
    pub release: Option<Release>,
    pub memo: Memo,
    pub feed_input: String,
    pub installed: Option<Result<install::Outcome, String>>,
    data_dir: Option<PathBuf>,
    rx: Option<(Receiver<Result<Option<Release>, FetchError>>, bool)>,
    job: Option<(Receiver<Result<install::Outcome, String>>, Arc<install::Progress>)>,
    started: bool,
    launch_checked: bool,
    off: bool,
    last_manual: f64,
    feed_file: Option<PathBuf>,
    relaunch: Option<PathBuf>,
}

impl Default for Updater {
    fn default() -> Self {
        Self {
            open: false,
            kind: None,
            status: Status::Idle,
            release: None,
            memo: Memo::default(),
            feed_input: String::new(),
            installed: None,
            data_dir: None,
            rx: None,
            job: None,
            started: false,
            launch_checked: false,
            off: false,
            last_manual: 0.0,
            feed_file: None,
            relaunch: None,
        }
    }
}

impl Updater {
    pub fn with_data_dir(data_dir: Option<PathBuf>) -> Self {
        let memo = data_dir
            .as_deref()
            .map(Memo::load_from_dir)
            .unwrap_or_default();
        let feed_input = memo.custom_feed_url.clone().unwrap_or_default();
        Self {
            memo,
            feed_input,
            data_dir,
            ..Default::default()
        }
    }

    pub fn kind(&mut self) -> &InstallKind {
        self.kind.get_or_insert_with(this_install)
    }

    pub fn save_memo(&self) {
        if let Some(dir) = &self.data_dir
            && let Err(e) = self.memo.save_to_dir(dir)
        {
            use std::io::Write as _;
            let _ = writeln!(std::io::stderr(), "nestcraft update memo save failed: {e}");
        }
    }

    pub fn available(&mut self) -> bool {
        !self.off && (self.feed_file.is_some() || self.kind().checks())
    }

    pub fn offered(&self) -> Option<&Release> {
        let r = self.release.as_ref()?;
        self.memo.offers(r, current_version(), unix_now()).then_some(r)
    }

    pub fn is_downloading(&self) -> bool {
        self.job.is_some()
    }

    pub fn progress(&self) -> Option<&Arc<install::Progress>> {
        self.job.as_ref().map(|(_, p)| p)
    }

    pub fn install_method(&mut self) -> Option<install::Method> {
        let exe = std::env::current_exe().ok();
        install::method(self.kind(), exe.as_deref())
    }

    pub fn take_relaunch(&mut self) -> Option<PathBuf> {
        self.relaunch.take()
    }

    pub fn tick(&mut self, ctx: &egui::Context) {
        self.poll_install();
        if !self.started {
            self.started = true;
            install::clean_up_after_update(std::env::current_exe().ok().as_deref());
            if std::env::var("NESTCRAFT_UPDATE_CHECK").is_ok_and(|v| v == "0") {
                self.off = true;
                return;
            }
            self.feed_file = std::env::var_os("NESTCRAFT_UPDATE_FEED").map(PathBuf::from);
        }
        self.poll_check();
        let now = unix_now();
        let at_launch = !self.launch_checked;
        if at_launch {
            self.launch_checked = true;
            if self.job.is_none()
                && self.rx.is_none()
                && self.memo.due(now, true)
                && self.available()
            {
                self.start_check(ctx, false);
                return;
            }
        }
        if self.job.is_none()
            && self.rx.is_none()
            && self.memo.due(now, false)
            && self.available()
        {
            self.start_check(ctx, false);
        }
    }

    pub fn check_now(&mut self, ctx: &egui::Context) {
        self.open = true;
        if self.job.is_some() || self.installed.as_ref().is_some_and(Result::is_ok) {
            return;
        }
        if let Some((_, manual)) = &mut self.rx {
            *manual = true;
            self.last_manual = unix_now();
            return;
        }
        if self.off {
            return;
        }
        let now = unix_now();
        if now - self.last_manual < MANUAL_COOLDOWN_S {
            return;
        }
        if now < self.memo.rate_limited_until {
            let wait = (self.memo.rate_limited_until - now).max(0.0) as u64;
            self.status =
                Status::Failed(FetchError::RateLimited { retry_after_s: wait }.to_string());
            return;
        }
        self.last_manual = now;
        self.start_check(ctx, true);
    }

    fn start_check(&mut self, ctx: &egui::Context, manual: bool) {
        let (tx, rx) = std::sync::mpsc::channel();
        self.status = Status::Checking;
        self.rx = Some((rx, manual));
        let feed_file = self.feed_file.clone();
        let custom_url = self
            .memo
            .custom_feed_url
            .clone()
            .filter(|s| !s.trim().is_empty());
        let ctx = ctx.clone();
        let spawned = std::thread::Builder::new()
            .name("nestcraft-update-check".into())
            .spawn(move || {
                let res = fetch_latest(feed_file.as_deref(), custom_url.as_deref());
                let _ = tx.send(res);
                ctx.request_repaint();
            });
        if let Err(e) = spawned {
            self.rx = None;
            self.status = if manual {
                Status::Failed(e.to_string())
            } else {
                Status::Idle
            };
        }
    }

    fn poll_check(&mut self) {
        let Some((rx, manual)) = &self.rx else { return };
        let manual = *manual;
        let result = match rx.try_recv() {
            Ok(r) => r,
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => Err(FetchError::Failed("the check stopped".into())),
        };
        self.rx = None;
        self.memo.recorded(unix_now(), &result);
        self.save_memo();
        match result {
            Ok(Some(release)) => {
                let newer = is_newer(&release.tag, current_version());
                self.status = if newer {
                    Status::Idle
                } else {
                    Status::UpToDate
                };
                if newer && manual {
                    self.memo.skipped_version = None;
                    self.memo.remind_after = 0.0;
                    self.save_memo();
                }
                if self.job.is_none()
                    && self
                        .release
                        .as_ref()
                        .is_none_or(|known| !is_newer(&known.tag, &release.tag))
                {
                    self.release = Some(release);
                }
            }
            Ok(None) => {
                self.status = Status::UpToDate;
            }
            Err(e) => {
                self.status = if manual {
                    Status::Failed(e.to_string())
                } else {
                    Status::Idle
                };
            }
        }
    }

    pub fn start_install(&mut self, ctx: &egui::Context) {
        let (Some(release), Some(method)) = (self.release.clone(), self.install_method()) else {
            return;
        };
        if self.job.is_some() {
            return;
        }
        let kind = self.kind().clone();
        let allow_http = self.feed_file.is_some()
            || self
                .memo
                .custom_feed_url
                .as_deref()
                .map(str::trim)
                .is_some_and(is_loopback_http);
        let progress = Arc::new(install::Progress::default());
        let (tx, rx) = std::sync::mpsc::channel();
        self.installed = None;
        self.job = Some((rx, progress.clone()));
        static STAGING_SEQ: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let seq = STAGING_SEQ.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let staging = std::env::temp_dir().join(format!(
            "nestcraft-update-{}-{seq}",
            std::process::id()
        ));
        let ctx = ctx.clone();
        let spawned = std::thread::Builder::new()
            .name("nestcraft-update-install".into())
            .spawn(move || {
                let res = install::run(
                    &release,
                    &kind,
                    &method,
                    std::env::consts::ARCH,
                    allow_http,
                    &staging,
                    &progress,
                );
                let _ = std::fs::remove_dir_all(&staging);
                let _ = tx.send(res);
                ctx.request_repaint();
            });
        if let Err(e) = spawned {
            self.job = None;
            self.installed = Some(Err(e.to_string()));
        }
    }

    pub fn cancel_install(&mut self) {
        if let Some((_, progress)) = &self.job {
            progress
                .cancel
                .store(true, std::sync::atomic::Ordering::Release);
        }
        self.installed = None;
    }

    fn poll_install(&mut self) {
        let Some((rx, _)) = &self.job else { return };
        let result = match rx.try_recv() {
            Ok(r) => r,
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => Err("the update stopped".into()),
        };
        self.job = None;
        if matches!(&result, Err(e) if e == "cancelled" || e.contains("cancelled")) {
            self.installed = None;
            return;
        }
        self.installed = Some(result);
    }

    pub fn restart_now(&mut self, ctx: &egui::Context) {
        if let Some(Ok(install::Outcome::Restart(program))) = &self.installed {
            self.relaunch = Some(program.clone());
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }

    pub fn skip_offered(&mut self) {
        if let Some(rel) = &self.release {
            self.memo.skipped_version = Some(rel.version.clone());
            self.save_memo();
        }
        self.open = false;
    }

    pub fn remind_later(&mut self) {
        self.memo.remind_after = unix_now() + REMIND_DELAY_S;
        self.save_memo();
        self.open = false;
    }
}

fn fetch_latest(
    feed_file: Option<&Path>,
    custom_url: Option<&str>,
) -> Result<Option<Release>, FetchError> {
    if let Some(path) = feed_file {
        let file = std::fs::File::open(path).map_err(|e| FetchError::Failed(e.to_string()))?;
        let mut body = Vec::new();
        file.take(MAX_RELEASE_BYTES as u64 + 1)
            .read_to_end(&mut body)
            .map_err(|e| FetchError::Failed(e.to_string()))?;
        if body.len() > MAX_RELEASE_BYTES {
            return Err(FetchError::Failed("feed file exceeds size limit".into()));
        }
        return Release::parse_single(&body, Some("http://localhost/")).map(Some);
    }
    if let Some(url) = custom_url {
        let trimmed = url.trim();
        let allow_http = is_loopback_http(trimmed);
        if !trimmed.starts_with("https://") && !allow_http {
            return Err(FetchError::Failed(
                "custom update feed URL must use https:// (http:// is only allowed for localhost)"
                    .into(),
            ));
        }
        let body = http::get(trimmed, allow_http)?;
        return Release::parse_single(&body, Some(trimmed)).map(Some);
    }
    let body = http::get(RELEASES_API, false)?;
    Release::parse_github_list(&body)
}
