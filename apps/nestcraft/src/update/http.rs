//! Bounded HTTPS transport for NestCraft update checks and package downloads.

use std::fmt;
use std::io::{Read, Write};
use std::path::Path;
use std::sync::Arc;
use std::time::Duration;

/// Maximum JSON response size for release metadata (4 MiB).
pub const MAX_RELEASE_BYTES: usize = 4 * 1024 * 1024;
/// Maximum update package size (1 GiB).
pub const MAX_PACKAGE: u64 = 1 << 30;

const CONNECT_TIMEOUT: Duration = Duration::from_secs(10);
const CHECK_TIMEOUT: Duration = Duration::from_secs(15);
const DOWNLOAD_TIMEOUT: Duration = Duration::from_secs(300);

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FetchError {
    RateLimited { retry_after_s: u64 },
    Failed(String),
}

impl fmt::Display for FetchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::RateLimited { retry_after_s } => {
                let mins = (*retry_after_s).div_ceil(60).max(1);
                write!(f, "GitHub rate limit reached; try again in ~{mins} min")
            }
            Self::Failed(msg) => f.write_str(msg),
        }
    }
}

fn build_agent(timeout: Duration, https_only: bool) -> ureq::Agent {
    let tls = ureq::tls::TlsConfig::builder()
        .root_certs(ureq::tls::RootCerts::PlatformVerifier)
        .unversioned_rustls_crypto_provider(Arc::new(rustls::crypto::ring::default_provider()))
        .build();
    ureq::Agent::config_builder()
        .tls_config(tls)
        .https_only(https_only)
        .http_status_as_error(false)
        .timeout_global(Some(timeout))
        .timeout_connect(Some(CONNECT_TIMEOUT))
        .user_agent(format!("NestCraft/{}", super::current_version()))
        .build()
        .into()
}

fn check_status(response: &ureq::http::Response<ureq::Body>) -> Result<(), FetchError> {
    let status = response.status().as_u16();
    if status == 200 {
        return Ok(());
    }
    if status == 403 || status == 429 {
        let retry_after = response
            .headers()
            .get("retry-after")
            .and_then(|v| v.to_str().ok())
            .and_then(|s| s.parse::<u64>().ok())
            .or_else(|| {
                let remaining = response
                    .headers()
                    .get("x-ratelimit-remaining")
                    .and_then(|v| v.to_str().ok())
                    .and_then(|s| s.parse::<u64>().ok());
                if remaining == Some(0) {
                    let reset = response
                        .headers()
                        .get("x-ratelimit-reset")
                        .and_then(|v| v.to_str().ok())
                        .and_then(|s| s.parse::<u64>().ok())?;
                    let now = std::time::SystemTime::now()
                        .duration_since(std::time::UNIX_EPOCH)
                        .map_or(0, |d| d.as_secs());
                    Some(reset.saturating_sub(now).max(60))
                } else {
                    None
                }
            });
        if let Some(retry_after_s) = retry_after {
            return Err(FetchError::RateLimited { retry_after_s });
        }
    }
    Err(FetchError::Failed(format!("HTTP {status}")))
}

/// Perform a bounded GET request, returning up to `MAX_RELEASE_BYTES`.
pub fn get(url: &str, allow_http: bool) -> Result<Vec<u8>, FetchError> {
    let agent = build_agent(CHECK_TIMEOUT, !allow_http);
    let mut response = agent
        .get(url)
        .header("Accept", "application/vnd.github+json")
        .call()
        .map_err(|e| FetchError::Failed(e.to_string()))?;
    check_status(&response)?;
    let body = response
        .body_mut()
        .with_config()
        .limit(MAX_RELEASE_BYTES as u64)
        .read_to_vec()
        .map_err(|e| FetchError::Failed(e.to_string()))?;
    Ok(body)
}

/// Stream a download to `to`, calling `progress(done, total)` and aborting if it returns false.
pub fn download(
    url: &str,
    to: &Path,
    allow_http: bool,
    progress: &dyn Fn(u64, Option<u64>) -> bool,
) -> Result<(), FetchError> {
    let agent = build_agent(DOWNLOAD_TIMEOUT, !allow_http);
    let mut response = agent
        .get(url)
        .call()
        .map_err(|e| FetchError::Failed(e.to_string()))?;
    check_status(&response)?;
    let total = response
        .headers()
        .get("content-length")
        .and_then(|v| v.to_str().ok())
        .and_then(|s| s.parse::<u64>().ok());
    if total.is_some_and(|t| t > MAX_PACKAGE) {
        return Err(FetchError::Failed("package exceeds maximum allowed size".into()));
    }
    let mut file = std::fs::File::create(to).map_err(|e| FetchError::Failed(e.to_string()))?;
    let mut reader = response.body_mut().as_reader();
    let mut buf = [0u8; 64 * 1024];
    let mut done: u64 = 0;
    loop {
        let n = reader.read(&mut buf).map_err(|e| FetchError::Failed(e.to_string()))?;
        if n == 0 {
            break;
        }
        done = done.saturating_add(n as u64);
        if done > MAX_PACKAGE {
            return Err(FetchError::Failed("package exceeds maximum allowed size".into()));
        }
        let slice = buf.get(..n).unwrap_or_default();
        file.write_all(slice).map_err(|e| FetchError::Failed(e.to_string()))?;
        if !progress(done, total) {
            return Err(FetchError::Failed("cancelled".into()));
        }
    }
    file.flush().map_err(|e| FetchError::Failed(e.to_string()))?;
    Ok(())
}
