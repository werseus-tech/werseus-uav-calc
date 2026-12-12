// SPDX-License-Identifier: AGPL-3.0-or-later
//! Import checks against real, openly published flight logs. The logs are **not** part of the
//! repository: put the PX4 ULogs `sample.ulg` and `sample_log_small.ulg` and the ArduPilot
//! MethodicConfigurator Tarot_X4 DataFlash log `sample.bin` into one directory outside the
//! repository and run
//!
//! ```text
//! WERSEUS_LOG_DIR=/path/to/logs cargo test --test external_logs -- --ignored --nocapture
//! ```
//!
//! All tests are ignored, so a normal `cargo test` never needs the files.

use std::fs::File;
use std::io::BufReader;
use std::path::PathBuf;
use werseus_uav_calc::flightlog::binary::{Format, ImportError};

#[test]
#[ignore = "needs WERSEUS_LOG_DIR/sample_log_small.ulg, not in the repository"]
fn px4_ulog_sample_imports_cleanly() {
    check("sample_log_small.ulg", Format::ULog);
}

#[test]
#[ignore = "needs WERSEUS_LOG_DIR/sample.bin, not in the repository"]
fn ardupilot_dataflash_sample_imports_cleanly() {
    check("sample.bin", Format::DataFlash);
}

fn sample(name: &str) -> PathBuf {
    let dir = std::env::var_os("WERSEUS_LOG_DIR")
        .expect("set WERSEUS_LOG_DIR to the directory with both ULog samples and sample.bin");
    let path = PathBuf::from(dir).join(name);
    assert!(path.is_file(), "missing {}", path.display());
    path
}

fn check(name: &str, expected: Format) {
    let path = sample(name);
    assert_eq!(
        Format::from_path(&path),
        Some(expected),
        "{name}: extension"
    );
    let file = File::open(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let log = expected
        .read(BufReader::new(file))
        .unwrap_or_else(|e| panic!("{name}: import failed: {e:?}"));

    let n = log.t.len();
    assert!(n >= 2, "{name}: only {n} samples");
    // Time: starts at zero, finite and strictly increasing.
    assert_eq!(log.t[0], 0.0, "{name}: first time");
    assert!(
        log.t.iter().all(|t| t.is_finite()),
        "{name}: non-finite time"
    );
    assert!(
        log.t.windows(2).all(|w| w[1] > w[0]),
        "{name}: time not strictly increasing"
    );
    assert!(
        !log.time_assumed,
        "{name}: binary logs carry their own time"
    );
    // Voltage: one finite, positive reading per sample.
    assert_eq!(log.volt.len(), n, "{name}: voltage length");
    assert!(
        log.volt.iter().all(|v| v.is_finite() && *v > 0.0),
        "{name}: non-positive or non-finite voltage"
    );
    // Optional series: absent (empty) or one value per sample; gaps are NaN, never infinite.
    for (label, series) in [
        ("current", &log.cur),
        ("ground speed", &log.gs),
        ("altitude", &log.alt),
        ("throttle", &log.thr),
        ("rpm", &log.rpm),
    ] {
        assert!(
            series.is_empty() || series.len() == n,
            "{name}: {label} length {} vs {n}",
            series.len()
        );
        assert!(
            series.iter().all(|x| x.is_finite() || x.is_nan()),
            "{name}: infinite {label} value"
        );
        assert!(
            series.is_empty() || series.iter().any(|x| x.is_finite()),
            "{name}: {label} has no finite value"
        );
    }
    // Row summary: every counted row is either a sample or a rejected row.
    assert_eq!(log.total_rows, n + log.bad_rows, "{name}: row summary");
    let duration = log.t[n - 1];
    assert!(duration > 0.0, "{name}: duration {duration}");
    eprintln!(
        "{name}: {} rows ({} rejected{}), {n} samples, {duration:.1} s, first voltage {:.2} V",
        log.total_rows,
        log.bad_rows,
        if log.truncated { ", truncated" } else { "" },
        log.volt[0]
    );
}

#[test]
#[ignore = "needs WERSEUS_LOG_DIR/sample.bin, not in the repository"]
fn ardupilot_sample_keeps_complete_messages_before_cut_off_tail() {
    let log = Format::DataFlash.read(open("sample.bin")).unwrap();
    assert_eq!(log.volt.len(), 1419);
    assert_eq!(log.total_rows, 1419, "BAT rows");
    assert!(
        (log.volt[0] - 24.335781).abs() < 1e-5,
        "first voltage {}",
        log.volt[0]
    );
    assert!(log.partial_tail, "half-message warning expected");
}

#[test]
#[ignore = "needs WERSEUS_LOG_DIR/sample_log_small.ulg, not in the repository"]
fn px4_small_sample_first_voltage() {
    let log = Format::ULog.read(open("sample_log_small.ulg")).unwrap();
    assert_eq!(log.volt.len(), 21);
    assert!(
        (log.volt[0] - 23.348753).abs() < 1e-5,
        "first voltage {}",
        log.volt[0]
    );
    assert!(!log.partial_tail);
}

#[test]
#[ignore = "needs WERSEUS_LOG_DIR/sample.ulg, not in the repository"]
fn px4_sample_without_battery_status_reports_no_samples() {
    let result = Format::ULog.read(open("sample.ulg"));
    assert!(matches!(result, Err(ImportError::NoSamples)), "{result:?}");
}

fn open(name: &str) -> BufReader<File> {
    BufReader::new(File::open(sample(name)).unwrap())
}
