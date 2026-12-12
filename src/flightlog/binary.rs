// SPDX-License-Identifier: AGPL-3.0-or-later
//! Offline DataFlash and ULog import. Binary measurements use their native SI
//! columns, so a current of 0.1 A can never be guessed to be 0.1 mA.

use super::csv::{Log, MAX_ROWS};
use flightlog_core::{FlightLog, ReadOptions, Table};
use std::io::Read;
use std::path::Path;

const MAX_BYTES: u64 = 64 * 1024 * 1024;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Format {
    DataFlash,
    ULog,
}

impl Format {
    pub fn from_path(path: &Path) -> Option<Self> {
        match path.extension()?.to_str()?.to_ascii_lowercase().as_str() {
            "bin" => Some(Self::DataFlash),
            "ulg" => Some(Self::ULog),
            _ => None,
        }
    }

    pub fn read(self, reader: impl Read) -> Result<Log, ImportError> {
        // Both readers construct columnar tables. Bound the raw file first.
        let mut bytes = Vec::new();
        reader
            .take(MAX_BYTES + 1)
            .read_to_end(&mut bytes)
            .map_err(ImportError::Io)?;
        if bytes.len() as u64 > MAX_BYTES {
            return Err(ImportError::TooLarge);
        }
        let (prefix, topic, volts, amps) = match self {
            Self::DataFlash => (&[0xa3, 0x95, 0x80][..], "BAT", "Volt", "Curr"),
            Self::ULog => (
                &b"ULog\x01\x12\x35"[..],
                "battery_status",
                "voltage_v",
                "current_a",
            ),
        };
        if !bytes.starts_with(prefix) {
            return Err(ImportError::Invalid);
        }
        let options = ReadOptions {
            types: Some(
                ["BAT", "CTUN", "ESC", "GPS"]
                    .into_iter()
                    .map(str::to_owned)
                    .collect(),
            ),
            ..Default::default()
        };
        let decoded = FlightLog::read(&bytes, &options).map_err(|_| ImportError::Invalid)?;
        let integrity = decoded.integrity();
        let partial_tail = integrity.truncated_tail_bytes > 0;
        let accept_tail = self == Self::DataFlash
            && single_partial_message(&bytes, integrity.truncated_tail_bytes as usize);
        if !integrity.is_clean() || (partial_tail && !accept_tail) {
            return Err(ImportError::Invalid);
        }
        drop(bytes);
        let data = columns(&decoded, topic, &[volts, amps]).ok_or(ImportError::NoSamples)?;
        let (times, values) = data;
        let [Some(v), current] = values else {
            return Err(ImportError::NoSamples);
        };
        let mut log = Log {
            total_rows: times.len().min(MAX_ROWS),
            truncated: times.len() > MAX_ROWS,
            partial_tail,
            ..Default::default()
        };
        let mut stamp = Vec::new();
        for (i, ts) in times.iter().copied().take(MAX_ROWS).enumerate() {
            if !ts.is_finite()
                || ts < 0.0
                || stamp.last().is_some_and(|last| ts <= *last)
                || !v
                    .get(i)
                    .is_some_and(|value| value.is_finite() && *value > 0.0)
            {
                log.bad_rows += 1;
                continue;
            }
            stamp.push(ts);
            log.t.push((ts - stamp[0]) / 1e6);
            log.volt.push(v[i]);
            if let Some(series) = &current {
                let value = series.get(i).copied().unwrap_or(f64::NAN);
                log.cur
                    .push(if value.is_finite() { value } else { f64::NAN });
            }
        }
        if stamp.len() < 2 {
            return Err(ImportError::NoSamples);
        }
        if !log.cur.iter().any(|a| a.is_finite()) {
            log.cur.clear();
        }
        match self {
            Self::DataFlash => {
                if let Some((ts, [Some(x)])) = columns(&decoded, "GPS", &["Spd"]) {
                    log.gs = align(&stamp, &ts, &x);
                }
                if let Some((ts, [alt, tho, hover, nav_roll])) =
                    columns(&decoded, "CTUN", &["Alt", "ThO", "ThH", "NavRoll"])
                {
                    if let Some(x) = alt {
                        log.alt = align(&stamp, &ts, &x);
                    }
                    let (copter, plane) = (hover.is_some(), nav_roll.is_some());
                    if let Some(x) = tho.and_then(|x| ctun_throttle_percent(&x, copter, plane)) {
                        log.thr = align(&stamp, &ts, &x);
                    }
                }
                if let Some((ts, x)) = single_esc_rpm(&decoded) {
                    log.rpm = align(&stamp, &ts, &x);
                }
            }
            Self::ULog => {
                if let Some((ts, [z, vx, vy])) =
                    columns(&decoded, "vehicle_local_position", &["z", "vx", "vy"])
                {
                    if let Some(mut z) = z {
                        // PX4 local positions are positive down.
                        z.iter_mut().for_each(|v| *v = -*v);
                        log.alt = align(&stamp, &ts, &z);
                    }
                    if let (Some(vx), Some(vy)) = (vx, vy) {
                        let speed: Vec<_> =
                            vx.into_iter().zip(vy).map(|(x, y)| x.hypot(y)).collect();
                        log.gs = align(&stamp, &ts, &speed);
                    }
                }
            }
        }
        Ok(log)
    }
}

#[derive(Debug)]
pub enum ImportError {
    Io(std::io::Error),
    Invalid,
    TooLarge,
    NoSamples,
}

type Series<const N: usize> = (Vec<f64>, [Option<Vec<f64>>; N]);

/// Keep the lowest available instance separate from other sensors.
fn columns<const N: usize>(log: &FlightLog, topic: &str, names: &[&str; N]) -> Option<Series<N>> {
    let source = log.table(topic)?;
    let single = source
        .instances()
        .into_iter()
        .min()
        .map(|n| source.instance(n));
    let table: &Table = single.as_ref().unwrap_or(source);
    let time = table.f64s(log.time_column())?;
    Some((time, names.map(|name| table.f64s(name))))
}

/// A clean DataFlash log may stop inside its last message: the unread tail is
/// bounded by the one-byte length of a known message and starts with its header.
fn single_partial_message(bytes: &[u8], tail: usize) -> bool {
    (3..255).contains(&tail)
        && tail <= bytes.len()
        && bytes[bytes.len() - tail..].starts_with(&[0xa3, 0x95])
}

/// Do not extrapolate prior to the first reading or across gaps over one second.
fn align(target: &[f64], time: &[f64], values: &[f64]) -> Vec<f64> {
    if time.iter().any(|x| !x.is_finite()) || time.windows(2).any(|p| p[0] > p[1]) {
        return Vec::new();
    }
    let mut next = 0;
    let samples: Vec<_> = target
        .iter()
        .map(|ts| {
            while next < time.len() && time[next] <= *ts {
                next += 1;
            }
            if next > 0 && *ts - time[next - 1] <= 1e6 {
                values
                    .get(next - 1)
                    .copied()
                    .filter(|v| v.is_finite())
                    .unwrap_or(f64::NAN)
            } else {
                f64::NAN
            }
        })
        .collect();
    if samples.iter().any(|x| x.is_finite()) {
        samples
    } else {
        Vec::new()
    }
}

/// `CTUN.ThO` is a 0..1 fraction on Copter, which also logs `ThH`, and a
/// percentage on Plane, which also logs `NavRoll`. The unit is never guessed
/// from the values; without exactly one marker no throttle series is made.
/// Values outside the vehicle's 0..100 % range (e.g. reverse thrust) are gaps.
fn ctun_throttle_percent(tho: &[f64], copter: bool, plane: bool) -> Option<Vec<f64>> {
    let (scale, max) = match (copter, plane) {
        (true, false) => (100.0, 1.0),
        (false, true) => (1.0, 100.0),
        _ => return None,
    };
    Some(
        tho.iter()
            .map(|&x| {
                if x.is_finite() && (0.0..=max).contains(&x) {
                    x * scale
                } else {
                    f64::NAN
                }
            })
            .collect(),
    )
}

/// `ESC.RPM` is mechanical RPM per ESC instance. One series cannot stand for
/// several motors, so nothing is chosen or averaged when more than one ESC
/// is present; repeated timestamps mean interleaved, unlabelled instances.
fn single_esc_rpm(log: &FlightLog) -> Option<(Vec<f64>, Vec<f64>)> {
    let esc = log.table("ESC")?;
    if esc.instances().len() > 1 {
        return None;
    }
    // Without FMTU no instance field is declared, so check the column itself.
    if let Some(ids) = ["Instance", "Inst", "I"]
        .into_iter()
        .find_map(|name| esc.f64s(name))
    {
        let mut seen = None;
        for id in ids {
            if !id.is_finite() || id < 0.0 || id.fract() != 0.0 || seen.is_some_and(|s| s != id) {
                return None;
            }
            seen = Some(id);
        }
    }
    let (time, [rpm]) = columns(log, "ESC", &["RPM"])?;
    if time.windows(2).any(|p| p[0] >= p[1]) {
        return None;
    }
    let rpm = rpm?
        .into_iter()
        .map(|x| {
            if x.is_finite() && x >= 0.0 {
                x
            } else {
                f64::NAN
            }
        })
        .collect();
    Some((time, rpm))
}

#[cfg(test)]
mod tests {
    use super::*;

    // Minimal synthetic containers. No field recordings or user data.
    fn payload(us: u64) -> Vec<u8> {
        let mut data = us.to_le_bytes().to_vec();
        data.extend_from_slice(&12.5f32.to_le_bytes());
        data.extend_from_slice(&0.25f32.to_le_bytes());
        data
    }

    fn fmt_msg(id: u8, len: u8, name: &[u8], kinds: &[u8], labels: &[u8]) -> Vec<u8> {
        let mut bytes = vec![0u8; 89];
        bytes[..5].copy_from_slice(&[0xa3, 0x95, 0x80, id, len]);
        bytes[5..5 + name.len()].copy_from_slice(name);
        bytes[9..9 + kinds.len()].copy_from_slice(kinds);
        bytes[25..25 + labels.len()].copy_from_slice(labels);
        bytes
    }

    fn row(id: u8, stamp: u64, fields: &[u8]) -> Vec<u8> {
        let mut bytes = vec![0xa3, 0x95, id];
        bytes.extend_from_slice(&stamp.to_le_bytes());
        bytes.extend_from_slice(fields);
        bytes
    }

    fn floats(values: &[f32]) -> Vec<u8> {
        values.iter().flat_map(|v| v.to_le_bytes()).collect()
    }

    /// BAT at 3.0 s and 3.5 s; `aux` adds other messages at the same stamps.
    fn dataflash_with(formats: &[Vec<u8>], aux: impl Fn(u64) -> Vec<u8>) -> Vec<u8> {
        let mut bytes = fmt_msg(77, 19, b"BAT", b"Qff", b"TimeUS,Volt,Curr");
        formats.iter().for_each(|f| bytes.extend_from_slice(f));
        for stamp in [3_000_000, 3_500_000] {
            bytes.extend(aux(stamp));
            bytes.extend_from_slice(&[0xa3, 0x95, 77]);
            bytes.extend(payload(stamp));
        }
        bytes
    }

    fn dataflash() -> Vec<u8> {
        dataflash_with(&[], |_| Vec::new())
    }

    fn ulog() -> Vec<u8> {
        let mut bytes = b"ULog\x01\x12\x35\x01".to_vec();
        bytes.extend_from_slice(&0u64.to_le_bytes());
        let mut emit = |code: u8, record: &[u8]| {
            bytes.extend_from_slice(&(record.len() as u16).to_le_bytes());
            bytes.push(code);
            bytes.extend_from_slice(record);
        };
        emit(
            b'F',
            b"battery_status:uint64_t timestamp;float voltage_v;float current_a;",
        );
        emit(b'A', b"\x00\x07\x00battery_status");
        for stamp in [3_000_000, 3_500_000] {
            let mut record = vec![7, 0];
            record.extend(payload(stamp));
            emit(b'D', &record);
        }
        bytes
    }

    #[test]
    fn both_binary_formats_preserve_units_without_csv_guessing() {
        for (format, bytes) in [(Format::DataFlash, dataflash()), (Format::ULog, ulog())] {
            let log = format.read(&bytes[..]).unwrap();
            assert_eq!(log.t, vec![0.0, 0.5]);
            assert_eq!(log.volt, vec![12.5, 12.5]);
            assert_eq!(log.cur, vec![0.25, 0.25]);
            assert_eq!(log.power_at(0), 3.125);
            assert!(log.gs.is_empty() && log.alt.is_empty());
            assert!(log.thr.is_empty() && log.rpm.is_empty());
            assert!(!log.truncated && !log.time_assumed);
        }
    }

    #[test]
    fn invalid_headers_and_short_records_return_errors() {
        for (format, mut bytes) in [(Format::DataFlash, dataflash()), (Format::ULog, ulog())] {
            assert!(format.read(&b""[..]).is_err());
            assert!(format.read(&b"time,voltage\\n1,2"[..]).is_err());
            assert!(format.read(&bytes[..5]).is_err());
            bytes.pop();
            assert!(format.read(&bytes[..]).is_err());
        }
        assert!(Format::ULog.read(&dataflash()[..]).is_err());
        assert!(Format::DataFlash.read(&ulog()[..]).is_err());
    }

    #[test]
    fn dataflash_keeps_messages_before_one_cut_off_message() {
        let clean = Format::DataFlash.read(&dataflash()[..]).unwrap();
        assert!(!clean.partial_tail);
        let mut bytes = dataflash();
        bytes.extend_from_slice(&row(77, 4_000_000, &floats(&[12.0, 0.5]))[..10]);
        let log = Format::DataFlash.read(&bytes[..]).unwrap();
        assert_eq!(log.volt, vec![12.5, 12.5]);
        assert!(log.partial_tail && !log.truncated);
    }

    #[test]
    fn random_tails_and_cut_off_ulog_are_rejected() {
        let mut bytes = dataflash();
        bytes.extend_from_slice(&[0x5a, 0x01, 0xff, 0x13, 0x77, 0x00, 0x42]);
        assert!(Format::DataFlash.read(&bytes[..]).is_err());
        let mut bytes = ulog();
        bytes.extend_from_slice(&[20, 0, b'D', 7, 0]);
        assert!(Format::ULog.read(&bytes[..]).is_err());
    }

    #[test]
    fn extensions_and_delayed_auxiliary_samples() {
        assert_eq!(
            Format::from_path(Path::new("x.BIN")),
            Some(Format::DataFlash)
        );
        assert_eq!(Format::from_path(Path::new("x.Ulg")), Some(Format::ULog));
        assert_eq!(Format::from_path(Path::new("x.csv")), None);
        let x = align(&[1., 2., 3., 1_000_003.], &[2.], &[5.]);
        assert!(x[0].is_nan() && x[3].is_nan());
        assert_eq!(&x[1..3], &[5., 5.]);
    }

    #[test]
    fn ctun_throttle_follows_the_logged_vehicle_unit() {
        // Copter: ThH present, ThO is a 0..1 fraction.
        let copter = fmt_msg(78, 23, b"CTUN", b"Qfff", b"TimeUS,ThO,ThH,Alt");
        let bytes = dataflash_with(&[copter], |t: u64| row(78, t, &floats(&[0.5, 0.4, 10.0])));
        let log = Format::DataFlash.read(&bytes[..]).unwrap();
        assert_eq!(log.thr, vec![50.0, 50.0]);
        assert_eq!(log.alt, vec![10.0, 10.0]);
        // Plane: NavRoll present, ThO is a percentage; reverse thrust is a gap.
        let plane = fmt_msg(78, 19, b"CTUN", b"Qff", b"TimeUS,NavRoll,ThO");
        let bytes = dataflash_with(&[plane], |t: u64| {
            let tho = if t == 3_000_000 { 50.0 } else { -20.0 };
            row(78, t, &floats(&[0.0, tho]))
        });
        let log = Format::DataFlash.read(&bytes[..]).unwrap();
        assert_eq!(log.thr[0], 50.0);
        assert!(log.thr[1].is_nan());
        assert!(log.alt.is_empty());
        // No vehicle marker: the unit is unknown, so nothing is invented.
        let bare = fmt_msg(78, 15, b"CTUN", b"Qf", b"TimeUS,ThO");
        let bytes = dataflash_with(&[bare], |t: u64| row(78, t, &floats(&[0.5])));
        let log = Format::DataFlash.read(&bytes[..]).unwrap();
        assert!(log.thr.is_empty());
        assert_eq!(log.volt, vec![12.5, 12.5]);
    }

    #[test]
    fn esc_rpm_only_from_a_single_esc() {
        let esc = || fmt_msg(79, 16, b"ESC", b"QBf", b"TimeUS,Instance,RPM");
        let motor = |t: u64, instance: u8, rpm: f32| {
            let mut fields = vec![instance];
            fields.extend(floats(&[rpm]));
            row(79, t, &fields)
        };
        let bytes = dataflash_with(&[esc()], |t| motor(t, 0, 9000.0));
        let log = Format::DataFlash.read(&bytes[..]).unwrap();
        assert_eq!(log.rpm, vec![9000.0, 9000.0]);
        assert!(log.thr.is_empty());
        // Two motors: neither is picked nor averaged into one series.
        let both = |t| [motor(t, 0, 9000.0), motor(t, 1, 4000.0)].concat();
        let bytes = dataflash_with(&[esc()], both);
        let log = Format::DataFlash.read(&bytes[..]).unwrap();
        assert!(log.rpm.is_empty());
        assert_eq!(log.cur, vec![0.25, 0.25]);
    }

    #[test]
    fn esc_rpm_rejects_instances_logged_at_different_times() {
        let esc = || fmt_msg(79, 16, b"ESC", b"QBf", b"TimeUS,Instance,RPM");
        let motor = |t: u64, instance: u8, rpm: f32| {
            let mut fields = vec![instance];
            fields.extend(floats(&[rpm]));
            row(79, t, &fields)
        };
        // Each instance has its own stamp, so time stays monotonic.
        let staggered =
            |t: u64| [motor(t - 2_000, 0, 9000.0), motor(t - 1_000, 1, 4000.0)].concat();
        let log = Format::DataFlash
            .read(&dataflash_with(&[esc()], staggered)[..])
            .unwrap();
        assert!(log.rpm.is_empty());
        assert_eq!(log.volt, vec![12.5, 12.5]);
        // A second ESC that appears only partway through the log still blocks the series.
        let late = |t: u64| match t {
            3_000_000 => motor(t - 1_000, 0, 9000.0),
            _ => [motor(t - 2_000, 0, 9000.0), motor(t - 1_000, 1, 4000.0)].concat(),
        };
        let log = Format::DataFlash
            .read(&dataflash_with(&[esc()], late)[..])
            .unwrap();
        assert!(log.rpm.is_empty());
    }
}
