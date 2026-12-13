//! Package verification and in-place Windows executable replacement.

use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

use sha2::{Digest, Sha256};

use super::http::{FetchError, MAX_PACKAGE};
use super::{InstallKind, Release};

pub const SUMS_FILE: &str = "SHA256SUMS.txt";
const MAX_UNZIPPED: u64 = 1 << 30;

/// How this installation can be updated in place.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Method {
    /// Extract `nestcraft.exe` from the portable zip and swap the running executable.
    PortableZip(PathBuf),
    /// Swap the running executable using the portable zip (if available) or standalone `.exe`.
    Exe(PathBuf),
}

/// Determine the in-place update method for `kind` and running `exe`.
pub fn method(kind: &InstallKind, exe: Option<&Path>) -> Option<Method> {
    match kind {
        InstallKind::WindowsPortable => exe.map(|e| Method::PortableZip(e.to_path_buf())),
        InstallKind::WindowsExe => exe.map(|e| Method::Exe(e.to_path_buf())),
        InstallKind::Dev | InstallKind::Other => None,
    }
}

/// Result of a completed download + verification + install.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// The new executable is in place; restart `program` after exiting.
    Restart(PathBuf),
}

/// Shared progress & cancellation state between the download thread and UI.
#[derive(Default)]
pub struct Progress {
    pub done: AtomicU64,
    pub total: AtomicU64,
    pub cancel: AtomicBool,
}

/// Parse `<hex>  <name>` or `<hex> *<name>` from `SHA256SUMS.txt`.
pub fn expected_sha256(sums: &str, name: &str) -> Option<String> {
    sums.lines().find_map(|line| {
        let (hash, file) = line.trim().split_once(char::is_whitespace)?;
        let file = file.trim_start().trim_start_matches('*');
        (file == name && hash.len() == 64 && hash.chars().all(|c| c.is_ascii_hexdigit()))
            .then(|| hash.to_ascii_lowercase())
    })
}

/// Compute lowercase hex SHA-256 of a file on disk.
pub fn sha256_file(path: &Path) -> Result<String, String> {
    let mut f = std::fs::File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut h = Sha256::new();
    let mut buf = vec![0u8; 64 * 1024];
    loop {
        let n = f.read(&mut buf).map_err(|e| format!("{}: {e}", path.display()))?;
        if n == 0 {
            break;
        }
        h.update(buf.get(..n).unwrap_or_default());
    }
    Ok(h.finalize().iter().map(|b| format!("{b:02x}")).collect())
}

/// Download, verify against `SHA256SUMS.txt`, and swap the executable in place.
pub fn run(
    release: &Release,
    kind: &InstallKind,
    method: &Method,
    arch: &str,
    allow_http: bool,
    staging: &Path,
    progress: &Progress,
) -> Result<Outcome, String> {
    if progress.cancel.load(Ordering::Relaxed) {
        return Err("cancelled".into());
    }
    let asset = release
        .asset_for(kind, arch)
        .ok_or_else(|| format!("release {} has no package for {arch}", release.version))?;
    if asset.size > MAX_PACKAGE {
        return Err(format!("{} is too large ({} bytes)", asset.name, asset.size));
    }

    let sums_asset = release
        .assets
        .iter()
        .find(|a| a.name == SUMS_FILE)
        .ok_or_else(|| format!("release {} has no {SUMS_FILE}", release.version))?;
    let sums_bytes = super::http::get(&sums_asset.url, allow_http).map_err(|e| match e {
        FetchError::RateLimited { .. } | FetchError::Failed(_) => format!("{SUMS_FILE}: {e}"),
    })?;
    if progress.cancel.load(Ordering::Relaxed) {
        return Err("cancelled".into());
    }
    let sums = String::from_utf8_lossy(&sums_bytes);
    let expected = expected_sha256(&sums, &asset.name)
        .ok_or_else(|| format!("{SUMS_FILE} does not list {}", asset.name))?;

    let part = match method {
        Method::Exe(exe) if !asset.name.to_ascii_lowercase().ends_with(".zip") => {
            sibling(exe, ".update")?
        }
        Method::PortableZip(_) | Method::Exe(_) => {
            std::fs::create_dir_all(staging).map_err(|e| format!("{}: {e}", staging.display()))?;
            staging.join(&asset.name)
        }
    };

    let cleanup = |e: String| {
        let _ = std::fs::remove_file(&part);
        e
    };

    progress.total.store(asset.size, Ordering::Relaxed);
    let report = |done: u64, total: Option<u64>| {
        progress.done.store(done, Ordering::Relaxed);
        if let Some(t) = total {
            progress.total.store(t, Ordering::Relaxed);
        }
        !progress.cancel.load(Ordering::Relaxed) && done <= MAX_PACKAGE
    };

    super::http::download(&asset.url, &part, allow_http, &report)
        .map_err(|e| cleanup(format!("{}: {e}", asset.name)))?;
    if progress.cancel.load(Ordering::Relaxed) {
        return Err(cleanup("cancelled".into()));
    }

    let actual = sha256_file(&part).map_err(cleanup)?;
    if progress.cancel.load(Ordering::Acquire) {
        return Err(cleanup("cancelled".into()));
    }
    if actual != expected {
        return Err(cleanup(format!(
            "{} failed SHA-256 verification (got {actual}, expected {expected}); deleted",
            asset.name
        )));
    }
    if progress.cancel.load(Ordering::Acquire) {
        return Err(cleanup("cancelled".into()));
    }

    apply(method, &part).map_err(cleanup)
}

/// Apply a verified package (zip or exe) to replace the running executable.
pub fn apply(method: &Method, package: &Path) -> Result<Outcome, String> {
    match method {
        Method::Exe(exe) if is_zip(package) => {
            apply_zip(exe, package, ".new", &["nestcraft.exe"], "the portable zip has no nestcraft.exe")
        }
        Method::Exe(exe) => {
            swap(exe, package)?;
            Ok(Outcome::Restart(exe.to_path_buf()))
        }
        Method::PortableZip(exe) => {
            let exe_name = exe
                .file_name()
                .map(|n| n.to_string_lossy().to_string())
                .unwrap_or_else(|| "nestcraft.exe".into());
            apply_zip(
                exe,
                package,
                ".update",
                &[&exe_name, "nestcraft.exe"],
                &format!("the portable zip has no {exe_name}"),
            )
        }
    }
}

fn apply_zip(
    exe: &Path,
    package: &Path,
    suffix: &str,
    candidates: &[&str],
    missing_err: &str,
) -> Result<Outcome, String> {
    let new = sibling(exe, suffix)?;
    let mut extracted = false;
    for name in candidates {
        if unzip_one(package, name, &new)? {
            extracted = true;
            break;
        }
    }
    if !extracted {
        return Err(missing_err.to_owned());
    }
    let _ = std::fs::remove_file(package);
    swap(exe, &new).inspect_err(|_| {
        let _ = std::fs::remove_file(&new);
    })?;
    Ok(Outcome::Restart(exe.to_path_buf()))
}

fn sibling(path: &Path, suffix: &str) -> Result<PathBuf, String> {
    let name = path
        .file_name()
        .ok_or_else(|| format!("{} has no file name", path.display()))?;
    Ok(path.with_file_name(format!("{}{suffix}", name.to_string_lossy())))
}

/// Rename `target` -> `target.old` and move `new` -> `target` (Windows permits renaming a running exe).
pub fn swap(target: &Path, new: &Path) -> Result<(), String> {
    let old = sibling(target, ".old")?;
    let _ = std::fs::remove_file(&old);
    let had = target.exists();
    if had {
        std::fs::rename(target, &old)
            .map_err(|e| format!("moving {} aside: {e}", target.display()))?;
    }
    if let Err(e) = std::fs::rename(new, target) {
        if had {
            let _ = std::fs::rename(&old, target);
        }
        return Err(format!("placing new {}: {e}", target.display()));
    }
    // If target wasn't running (e.g. in tests), remove .old immediately; otherwise cleaned on next start.
    let _ = std::fs::remove_file(&old);
    Ok(())
}

/// Remove leftover `.old` executable from a previous self-update.
pub fn clean_up_after_update(exe: Option<&Path>) {
    let Some(exe) = exe else { return };
    if let Ok(old) = sibling(exe, ".old") {
        let _ = std::fs::remove_file(old);
    }
}

fn is_zip(path: &Path) -> bool {
    let mut magic = [0u8; 4];
    std::fs::File::open(path)
        .and_then(|mut f| f.read_exact(&mut magic))
        .is_ok()
        && magic == *b"PK\x03\x04"
}

fn unzip_one(zip_path: &Path, name: &str, to: &Path) -> Result<bool, String> {
    use std::io::Write;
    let file = std::fs::File::open(zip_path).map_err(|e| format!("{}: {e}", zip_path.display()))?;
    let mut archive =
        zip::ZipArchive::new(file).map_err(|e| format!("{}: {e}", zip_path.display()))?;
    let index = (0..archive.len()).find(|&i| {
        archive
            .name_for_index(i)
            .and_then(Result::ok)
            .is_some_and(|n| {
                n.rsplit(['/', '\\'])
                    .next()
                    .is_some_and(|f| f.eq_ignore_ascii_case(name))
                    && !n.ends_with('/')
            })
    });
    let Some(index) = index else { return Ok(false) };
    let mut entry = archive
        .by_index(index)
        .map_err(|e| format!("{}: {e}", zip_path.display()))?;
    if entry.size() > MAX_UNZIPPED {
        return Err(format!("{name} in zip is too large"));
    }
    let copied = {
        let mut out = std::fs::File::create(to).map_err(|e| format!("{}: {e}", to.display()))?;
        let copied = std::io::copy(&mut (&mut entry).take(MAX_UNZIPPED + 1), &mut out)
            .map_err(|e| format!("{}: {e}", to.display()))?;
        out.flush().map_err(|e| format!("{}: {e}", to.display()))?;
        copied
    };
    if copied > MAX_UNZIPPED {
        let _ = std::fs::remove_file(to);
        return Err(format!("{name} in zip is too large"));
    }
    Ok(true)
}
