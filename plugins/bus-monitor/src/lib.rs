//! The bus as the ECU fills it: counts the frames the ECU sends, by identifier, and every
//! five seconds of ECU time logs how many it sent and its busiest identifiers.

use std::collections::BTreeMap;
use std::sync::Mutex;
use std::sync::atomic::{AtomicU64, Ordering};
use tc179x_plugin::{Frame, log, manifest};

manifest!(
    r#"{"name": "Bus monitor", "version": "1.0.0", "api": 1,
        "description": "Counts the frames the ECU sends, by identifier, and logs them every five seconds",
        "tick_us": 100000}"#
);

/// Frames heard, by identifier.
static HEARD: Mutex<BTreeMap<u32, u64>> = Mutex::new(BTreeMap::new());
/// ECU time of the last log line, microseconds.
static LOGGED: AtomicU64 = AtomicU64::new(0);

#[unsafe(no_mangle)]
pub extern "C" fn init() {
    log("bus monitor listening");
}

#[unsafe(no_mangle)]
pub extern "C" fn on_frame(id: i32, flags: i32, len: i32, data: i64) {
    let f = Frame::from_args(id, flags, len, data);
    if let Ok(mut h) = HEARD.lock() {
        *h.entry(f.id).or_default() += 1;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn tick(now_us: i64) {
    let now = now_us as u64;
    if now - LOGGED.load(Ordering::Relaxed) < 5_000_000 {
        return;
    }
    LOGGED.store(now, Ordering::Relaxed);
    let Ok(h) = HEARD.lock() else { return };
    let total: u64 = h.values().sum();
    let mut busiest: Vec<(&u32, &u64)> = h.iter().collect();
    busiest.sort_by(|a, b| b.1.cmp(a.1));
    let top: Vec<String> = busiest
        .iter()
        .take(4)
        .map(|(id, n)| format!("{id:03X}×{n}"))
        .collect();
    log(&format!(
        "{:.1} s: {total} frames from {} identifiers; busiest {}",
        now as f64 / 1e6,
        h.len(),
        top.join(" ")
    ));
}
