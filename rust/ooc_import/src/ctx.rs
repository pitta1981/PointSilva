//! Import context: logging, progress, cancellation and the resources the host
//! application decides (thread count, memory, open-file limit).
//!
//! The host passes those numbers in rather than this crate querying the OS
//! itself: the queries are platform calls (mach, sysctl, setrlimit) that would
//! need `unsafe` FFI here, and the C++ side already has them.

use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

pub type Result<T> = std::result::Result<T, String>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LogLevel {
    Info = 0,
    Warning = 1,
}

pub type LogFn = Box<dyn Fn(LogLevel, &str) + Send + Sync>;
/// (points done, points total) → false to cancel.
pub type ProgressFn = Box<dyn Fn(i64, i64) -> bool + Send + Sync>;
pub type PhaseFn = Box<dyn Fn(&str) + Send + Sync>;

pub struct Ctx {
    log: Option<LogFn>,
    progress: Option<ProgressFn>,
    phase: Option<PhaseFn>,
    cancelled: AtomicBool,
    pub threads: usize,
    pub file_limit: usize,
    /// "Available" physical memory (bytes), as CloudReader::availableSystemMemoryBytes; ≤0 = unknown.
    pub available_memory: i64,
    /// Including droppable file cache, as CloudReader::reclaimableSystemMemoryBytes; ≤0 = unknown.
    pub reclaimable_memory: i64,
}

impl Default for Ctx {
    fn default() -> Self {
        Ctx {
            log: None,
            progress: None,
            phase: None,
            cancelled: AtomicBool::new(false),
            threads: std::thread::available_parallelism().map(|n| n.get()).unwrap_or(1),
            file_limit: 128,
            available_memory: -1,
            reclaimable_memory: -1,
        }
    }
}

impl Ctx {
    pub fn with_log(mut self, f: LogFn) -> Self {
        self.log = Some(f);
        self
    }
    pub fn with_progress(mut self, f: ProgressFn) -> Self {
        self.progress = Some(f);
        self
    }
    pub fn with_phase(mut self, f: PhaseFn) -> Self {
        self.phase = Some(f);
        self
    }

    pub fn info(&self, msg: &str) {
        match &self.log {
            Some(f) => f(LogLevel::Info, msg),
            None => eprintln!("{msg}"),
        }
    }
    pub fn warn(&self, msg: &str) {
        match &self.log {
            Some(f) => f(LogLevel::Warning, msg),
            None => eprintln!("warning: {msg}"),
        }
    }
    pub fn phase(&self, name: &str) {
        if let Some(f) = &self.phase {
            f(name);
        }
    }
    /// Reports progress; returns Err once the host has asked to cancel.
    pub fn progress(&self, done: i64, total: i64) -> Result<()> {
        if let Some(f) = &self.progress {
            if !f(done, total) {
                self.cancelled.store(true, Ordering::Relaxed);
            }
        }
        self.check_cancel()
    }
    pub fn check_cancel(&self) -> Result<()> {
        if self.cancelled.load(Ordering::Relaxed) {
            Err("Import cancelled".into())
        } else {
            Ok(())
        }
    }
}

// ── JSON helpers ─────────────────────────────────────────────────────────────
//   serde_json's Map is ordered by key (no `preserve_order` feature), which is
//   also how QJsonObject serialises — so a blob written here lists its keys in
//   the same order as the C++ importer's.

pub fn json_blob(v: &serde_json::Value) -> Vec<u8> {
    serde_json::to_vec(v).unwrap_or_default()
}

// ── Time formatting (Qt::ISODate, UTC) ───────────────────────────────────────

/// "yyyy-MM-ddTHH:mm:ssZ" for a UNIX timestamp, as QDateTime::toString(Qt::ISODate)
/// prints a UTC date-time.
pub fn iso_utc(secs: i64) -> String {
    let days = secs.div_euclid(86_400);
    let sod = secs.rem_euclid(86_400);
    // Civil-from-days (Howard Hinnant), proleptic Gregorian.
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    format!(
        "{:04}-{:02}-{:02}T{:02}:{:02}:{:02}Z",
        y,
        m,
        d,
        sod / 3600,
        (sod % 3600) / 60,
        sod % 60
    )
}

pub fn system_time_secs(t: SystemTime) -> i64 {
    match t.duration_since(UNIX_EPOCH) {
        Ok(d) => d.as_secs() as i64,
        Err(e) => -(e.duration().as_secs() as i64),
    }
}

pub fn now_iso_utc() -> String {
    iso_utc(system_time_secs(SystemTime::now()))
}

#[cfg(test)]
mod tests {
    use super::iso_utc;
    #[test]
    fn iso_dates() {
        assert_eq!(iso_utc(0), "1970-01-01T00:00:00Z");
        assert_eq!(iso_utc(1_735_000_000), "2024-12-24T00:26:40Z");
        assert_eq!(iso_utc(951_782_400), "2000-02-29T00:00:00Z");
    }
}
