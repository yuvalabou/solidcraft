//! Background ICMP ping monitor for SLS machine online status in the top bar.

use std::net::IpAddr;
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::time::{Duration, Instant};

use crate::app::MACHINE_SLOT_COUNT;

/// Interval between automatic ping sweeps (`60` seconds).
pub(crate) const PING_INTERVAL_S: f64 = 60.0;
/// Per-host ICMP echo timeout in milliseconds.
pub(crate) const PING_TIMEOUT_MS: u32 = 1000;

/// Live reachability state for a single machine slot.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum PingState {
    /// No valid IP address configured for this slot.
    Unconfigured,
    /// Initial ping probe is in flight.
    Checking,
    /// Host responded to ICMP echo (`rtt_ms == Some(0)` represents `<1 ms`).
    Online { rtt_ms: Option<u32> },
    /// Host did not respond within the timeout or ping failed.
    Offline,
}

/// Parse and validate an IPv4 or IPv6 address string.
pub(crate) fn validate_ip(raw: &str) -> Option<IpAddr> {
    raw.trim().parse::<IpAddr>().ok()
}

/// Parse OS `ping` output to determine whether an ICMP echo reply was received
/// and extract the round-trip time in milliseconds when available.
///
/// Windows `ping.exe` can exit with status `0` even on `Destination host unreachable`,
/// and Windows IPv6 replies omit `TTL=`. We accept `ttl=`, `time=`, or `time<` while
/// explicitly rejecting unreachable/timeout messages.
pub(crate) fn parse_ping_reply(success: bool, stdout: &str) -> Option<Option<u32>> {
    if !success {
        return None;
    }
    let lower = stdout.to_ascii_lowercase();
    if lower.contains("unreachable")
        || lower.contains("timed out")
        || lower.contains("general failure")
    {
        return None;
    }
    if !lower.contains("ttl=") && !lower.contains("time=") && !lower.contains("time<") {
        return None;
    }
    let rtt_ms = extract_rtt_ms(&lower);
    Some(rtt_ms)
}

fn extract_rtt_ms(lower: &str) -> Option<u32> {
    // Match `time<1ms` / `time<1 ms` (common on Windows LAN pings).
    if lower.contains("time<1") {
        return Some(0);
    }
    // Match `time=12ms`, `time=1.42 ms`, etc.
    let idx = lower.find("time=")?;
    let rest = &lower[idx + 5..];
    let num_end = rest
        .find(|c: char| !c.is_ascii_digit() && c != '.')
        .unwrap_or(rest.len());
    let num_str = &rest[..num_end];
    if num_str.is_empty() {
        return None;
    }
    let ms = num_str.parse::<f64>().ok()?;
    if !ms.is_finite() || ms < 0.0 {
        return None;
    }
    Some(ms.round() as u32)
}

/// Ping a single validated IP address using the OS `ping` utility without flashing a console window.
pub(crate) fn ping_ip(ip: IpAddr, timeout_ms: u32) -> Option<Option<u32>> {
    let ip_str = ip.to_string();

    #[cfg(target_os = "windows")]
    let mut cmd = {
        use std::os::windows::process::CommandExt as _;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        let mut c = std::process::Command::new("ping");
        c.args(["-n", "1", "-w", &timeout_ms.to_string(), &ip_str]);
        c.creation_flags(CREATE_NO_WINDOW);
        c
    };

    #[cfg(target_os = "macos")]
    let mut cmd = {
        let mut c = std::process::Command::new("ping");
        c.args(["-c", "1", "-W", &timeout_ms.to_string(), &ip_str]);
        c
    };

    #[cfg(all(not(target_os = "windows"), not(target_os = "macos")))]
    let mut cmd = {
        let secs = timeout_ms.div_ceil(1000).max(1);
        let mut c = std::process::Command::new("ping");
        c.args(["-c", "1", "-W", &secs.to_string(), &ip_str]);
        c
    };

    let output = cmd.output().ok()?;
    let stdout = String::from_utf8_lossy(&output.stdout);
    parse_ping_reply(output.status.success(), &stdout)
}

/// Format hover tooltip text for a machine slot's status indicator.
pub(crate) fn tooltip_text(machine_name: &str, ip: Option<&str>, state: &PingState) -> String {
    let ip_label = ip.map(str::trim).filter(|s| !s.is_empty()).unwrap_or("—");
    match state {
        PingState::Online { rtt_ms: Some(0) } => {
            format!("{machine_name} — Online (<1 ms) · {ip_label}\nRight-click to refresh")
        }
        PingState::Online { rtt_ms: Some(ms) } => {
            format!("{machine_name} — Online ({ms} ms) · {ip_label}\nRight-click to refresh")
        }
        PingState::Online { rtt_ms: None } => {
            format!("{machine_name} — Online · {ip_label}\nRight-click to refresh")
        }
        PingState::Offline => {
            format!("{machine_name} — Offline · {ip_label}\nRight-click to refresh")
        }
        PingState::Checking => {
            format!("{machine_name} — Checking… · {ip_label}")
        }
        PingState::Unconfigured => {
            format!("{machine_name} — No IP configured (set in Configure…)")
        }
    }
}

struct SweepResult {
    ips: [Option<String>; MACHINE_SLOT_COUNT],
    states: [PingState; MACHINE_SLOT_COUNT],
}

/// Periodic, non-blocking ping monitor for all machine slots.
pub(crate) struct MachinePingMonitor {
    states: [PingState; MACHINE_SLOT_COUNT],
    last_ips: [Option<String>; MACHINE_SLOT_COUNT],
    last_sweep: Option<Instant>,
    in_flight: Option<Receiver<SweepResult>>,
    initialized: bool,
}

impl Default for MachinePingMonitor {
    fn default() -> Self {
        Self {
            states: std::array::from_fn(|_| PingState::Unconfigured),
            last_ips: std::array::from_fn(|_| None),
            last_sweep: None,
            in_flight: None,
            initialized: false,
        }
    }
}

impl MachinePingMonitor {
    /// Current ping state for a machine slot.
    pub(crate) fn state(&self, slot: usize) -> &PingState {
        self.states.get(slot).unwrap_or(&PingState::Unconfigured)
    }

    /// Request an immediate re-ping sweep on the next frame.
    pub(crate) fn force_refresh(&mut self) {
        self.last_sweep = None;
    }

    /// Poll any completed background sweep and schedule the next periodic sweep.
    pub(crate) fn tick(&mut self, ctx: &egui::Context, ips: &[Option<String>; MACHINE_SLOT_COUNT]) {
        // 1. Collect finished background sweep if ready.
        if let Some(rx) = &self.in_flight {
            match rx.try_recv() {
                Ok(result) => {
                    for ((state, (res_ip, res_state)), cur_ip) in self
                        .states
                        .iter_mut()
                        .zip(result.ips.iter().zip(result.states.into_iter()))
                        .zip(ips.iter())
                    {
                        // Only apply results for slots whose configured IP did not change mid-sweep.
                        if res_ip == cur_ip {
                            *state = res_state;
                        }
                    }
                    self.in_flight = None;
                    self.last_sweep = Some(Instant::now());
                    ctx.request_repaint();
                }
                Err(TryRecvError::Disconnected) => {
                    self.in_flight = None;
                    self.last_sweep = Some(Instant::now());
                }
                Err(TryRecvError::Empty) => {}
            }
        }

        // 2. Detect first run or IP edits in Configure modal.
        let ips_changed = !self.initialized || self.last_ips != *ips;
        if ips_changed {
            for ((state, last_ip), cur_ip) in self
                .states
                .iter_mut()
                .zip(self.last_ips.iter())
                .zip(ips.iter())
            {
                if !self.initialized || last_ip != cur_ip {
                    *state = match cur_ip.as_deref().and_then(validate_ip) {
                        Some(_) => PingState::Checking,
                        None => PingState::Unconfigured,
                    };
                }
            }
            self.last_ips = ips.clone();
            self.initialized = true;
            self.last_sweep = None;
        }

        // 3. Start a new sweep if idle and due.
        let has_any_valid_ip = ips.iter().any(|ip| ip.as_deref().and_then(validate_ip).is_some());
        if !has_any_valid_ip || self.in_flight.is_some() {
            return;
        }

        let interval = Duration::from_secs_f64(PING_INTERVAL_S);
        let due = match self.last_sweep {
            None => true,
            Some(prev) => {
                let elapsed = prev.elapsed();
                if elapsed >= interval {
                    true
                } else {
                    ctx.request_repaint_after(interval.saturating_sub(elapsed));
                    false
                }
            }
        };

        if due {
            self.start_sweep(ctx.clone(), ips.clone());
        }
    }

    fn start_sweep(&mut self, ctx: egui::Context, ips: [Option<String>; MACHINE_SLOT_COUNT]) {
        let (tx, rx) = mpsc::channel();
        self.in_flight = Some(rx);
        let _ = std::thread::Builder::new()
            .name("nestcraft-machine-ping".to_owned())
            .spawn(move || {
                let parsed: [Option<IpAddr>; MACHINE_SLOT_COUNT] =
                    std::array::from_fn(|i| ips[i].as_deref().and_then(validate_ip));
                let states: [PingState; MACHINE_SLOT_COUNT] = std::thread::scope(|s| {
                    let handles: Vec<_> = parsed
                        .iter()
                        .map(|&maybe_ip| {
                            s.spawn(move || match maybe_ip {
                                None => PingState::Unconfigured,
                                Some(ip) => match ping_ip(ip, PING_TIMEOUT_MS) {
                                    Some(rtt_ms) => PingState::Online { rtt_ms },
                                    None => PingState::Offline,
                                },
                            })
                        })
                        .collect();
                    let mut out: [PingState; MACHINE_SLOT_COUNT] =
                        std::array::from_fn(|_| PingState::Unconfigured);
                    for (slot, handle) in handles.into_iter().enumerate() {
                        if let Ok(state) = handle.join() {
                            out[slot] = state;
                        }
                    }
                    out
                });
                let _ = tx.send(SweepResult { ips, states });
                ctx.request_repaint();
            });
    }
}
