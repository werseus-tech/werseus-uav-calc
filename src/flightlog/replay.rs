// SPDX-License-Identifier: AGPL-3.0-or-later
//! Time-indexed flight-log replay trajectory (NED position, attitude, speed) with interpolation.
//!
//! Pure data API consumed later by the 3D simulator; contains no UI or simulator rendering code.

use super::csv::Log;
use std::f64::consts::PI;

/// Mean spherical Earth radius [m] for local tangent-plane NED conversion.
const EARTH_RADIUS_M: f64 = 6_371_000.0;

/// How the NED horizontal coordinates of a [`Trajectory`] were constructed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PositionSource {
    /// Converted from GPS latitude/longitude and altitude.
    GpsNed,
    /// Dead-reckoned by integrating groundspeed/airspeed (with yaw if available, else North).
    Integrated,
    /// No GPS or speed channel; horizontal position stays at origin, Down tracks altitude.
    AltitudeOnly,
}

/// One interpolated state sample on a flight-log replay trajectory.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ReplaySample {
    /// Time from log start [s].
    pub t: f64,
    /// NED North position relative to trajectory origin [m].
    pub north_m: f64,
    /// NED East position relative to trajectory origin [m].
    pub east_m: f64,
    /// NED Down position relative to trajectory origin [m] (`-altitude`).
    pub down_m: f64,
    /// Forward/ground speed [m/s].
    pub speed_ms: f64,
    /// Roll angle [rad] if present in the log.
    pub roll_rad: Option<f64>,
    /// Pitch angle [rad] if present in the log.
    pub pitch_rad: Option<f64>,
    /// Yaw/heading angle [rad] if present in the log (`0` = North, `+pi/2` = East).
    pub yaw_rad: Option<f64>,
}

/// Time-indexed flight trajectory built from an imported [`Log`].
#[derive(Clone, Debug)]
pub struct Trajectory {
    pub samples: Vec<ReplaySample>,
    pub source: PositionSource,
    pub origin_lat_deg: Option<f64>,
    pub origin_lon_deg: Option<f64>,
    pub origin_alt_m: f64,
}

fn lerp(a: f64, b: f64, alpha: f64) -> f64 {
    a + (b - a) * alpha
}

/// Wraps an angle difference into `[-pi, pi)` (constant time, also for huge inputs).
fn wrap_pi(d: f64) -> f64 {
    if !d.is_finite() {
        return 0.0;
    }
    (d + PI).rem_euclid(2.0 * PI) - PI
}

fn lerp_opt(a: Option<f64>, b: Option<f64>, alpha: f64) -> Option<f64> {
    match (a, b) {
        (Some(x), Some(y)) => Some(lerp(x, y, alpha)),
        (Some(x), None) => Some(x),
        (None, Some(y)) => Some(y),
        (None, None) => None,
    }
}

fn lerp_angle_opt(a: Option<f64>, b: Option<f64>, alpha: f64) -> Option<f64> {
    match (a, b) {
        (Some(x), Some(y)) => Some(wrap_pi(x + wrap_pi(y - x) * alpha)),
        (Some(x), None) => Some(x),
        (None, Some(y)) => Some(y),
        (None, None) => None,
    }
}

fn finite_opt(x: f64) -> Option<f64> {
    x.is_finite().then_some(x)
}

fn valid_gps(lat: f64, lon: f64) -> bool {
    lat.is_finite()
        && lon.is_finite()
        && (-90.0..=90.0).contains(&lat)
        && (-180.0..=180.0).contains(&lon)
        && (lat.abs() > 1e-6 || lon.abs() > 1e-6)
}

impl Trajectory {
    /// Builds a time-indexed NED trajectory from `log`. Returns `None` if `log` is empty.
    pub fn from_log(log: &Log) -> Option<Self> {
        if log.is_empty() {
            return None;
        }
        let n = log.len();
        if (0..n).all(|k| !log.t[k].is_finite()) {
            return None;
        }
        let origin_alt_m = (0..n)
            .filter_map(|k| finite_opt(log.alt_at(k)))
            .next()
            .unwrap_or(0.0);

        let gps_origin = (0..n).find_map(|k| {
            let lat = log.lat_at(k);
            let lon = log.lon_at(k);
            valid_gps(lat, lon).then_some((lat, lon))
        });
        let gps_count = if gps_origin.is_some() {
            (0..n)
                .filter(|&k| valid_gps(log.lat_at(k), log.lon_at(k)))
                .count()
        } else {
            0
        };

        let mut samples = Vec::with_capacity(n);
        let source;
        let (origin_lat_deg, origin_lon_deg);

        if let (true, Some((lat0, lon0))) = (gps_count >= 2, gps_origin) {
            source = PositionSource::GpsNed;
            origin_lat_deg = Some(lat0);
            origin_lon_deg = Some(lon0);
            let cos_lat0 = lat0.to_radians().cos();
            let mut last_n = 0.0;
            let mut last_e = 0.0;
            let mut last_alt = origin_alt_m;

            for k in 0..n {
                let lat = log.lat_at(k);
                let lon = log.lon_at(k);
                if valid_gps(lat, lon) {
                    last_n = (lat - lat0).to_radians() * EARTH_RADIUS_M;
                    last_e = wrap_pi((lon - lon0).to_radians()) * EARTH_RADIUS_M * cos_lat0;
                }
                let alt = finite_opt(log.alt_at(k)).unwrap_or(last_alt);
                last_alt = alt;
                let mut speed = finite_opt(log.gs_at(k)).unwrap_or(f64::NAN);
                if !speed.is_finite() && k > 0 {
                    let dt = log.t[k] - log.t[k - 1];
                    if dt > 1e-6 {
                        let prev: &ReplaySample = &samples[k - 1];
                        let dn = last_n - prev.north_m;
                        let de = last_e - prev.east_m;
                        speed = (dn * dn + de * de).sqrt() / dt;
                    }
                }
                if !speed.is_finite() {
                    speed = 0.0;
                }
                samples.push(ReplaySample {
                    t: log.t[k],
                    north_m: last_n,
                    east_m: last_e,
                    down_m: -(alt - origin_alt_m),
                    speed_ms: speed,
                    roll_rad: finite_opt(log.roll_at(k)),
                    pitch_rad: finite_opt(log.pitch_at(k)),
                    yaw_rad: finite_opt(log.yaw_at(k)),
                });
            }
        } else if log.has_speed() {
            source = PositionSource::Integrated;
            origin_lat_deg = None;
            origin_lon_deg = None;
            let mut north = 0.0;
            let mut east = 0.0;
            let mut last_alt = origin_alt_m;
            let mut prev_v = finite_opt(log.gs_at(0)).unwrap_or(0.0);
            let mut prev_yaw = finite_opt(log.yaw_at(0)).unwrap_or(0.0);

            for k in 0..n {
                let v = finite_opt(log.gs_at(k)).unwrap_or(0.0);
                let yaw_opt = finite_opt(log.yaw_at(k));
                let yaw = yaw_opt.unwrap_or(prev_yaw);
                if k > 0 {
                    let dt = log.t[k] - log.t[k - 1];
                    if dt > 0.0 && dt <= 5.0 {
                        let vx_prev = prev_v * prev_yaw.cos();
                        let vy_prev = prev_v * prev_yaw.sin();
                        let vx_cur = v * yaw.cos();
                        let vy_cur = v * yaw.sin();
                        north += 0.5 * (vx_prev + vx_cur) * dt;
                        east += 0.5 * (vy_prev + vy_cur) * dt;
                    }
                }
                prev_v = v;
                prev_yaw = yaw;
                let alt = finite_opt(log.alt_at(k)).unwrap_or(last_alt);
                last_alt = alt;
                samples.push(ReplaySample {
                    t: log.t[k],
                    north_m: north,
                    east_m: east,
                    down_m: -(alt - origin_alt_m),
                    speed_ms: v,
                    roll_rad: finite_opt(log.roll_at(k)),
                    pitch_rad: finite_opt(log.pitch_at(k)),
                    yaw_rad: yaw_opt,
                });
            }
        } else {
            source = PositionSource::AltitudeOnly;
            origin_lat_deg = None;
            origin_lon_deg = None;
            let mut last_alt = origin_alt_m;
            for k in 0..n {
                let alt = finite_opt(log.alt_at(k)).unwrap_or(last_alt);
                last_alt = alt;
                samples.push(ReplaySample {
                    t: log.t[k],
                    north_m: 0.0,
                    east_m: 0.0,
                    down_m: -(alt - origin_alt_m),
                    speed_ms: 0.0,
                    roll_rad: finite_opt(log.roll_at(k)),
                    pitch_rad: finite_opt(log.pitch_at(k)),
                    yaw_rad: finite_opt(log.yaw_at(k)),
                });
            }
        }

        // `sample` needs strictly increasing, finite times; logs built by hand may not be.
        samples.retain(|s| s.t.is_finite());
        samples.sort_by(|a, b| a.t.total_cmp(&b.t));
        samples.dedup_by(|b, a| b.t <= a.t);
        if samples.is_empty() {
            return None;
        }

        Some(Self {
            samples,
            source,
            origin_lat_deg,
            origin_lon_deg,
            origin_alt_m,
        })
    }

    pub fn len(&self) -> usize {
        self.samples.len()
    }

    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    pub fn start_time(&self) -> f64 {
        self.samples.first().map(|s| s.t).unwrap_or(0.0)
    }

    pub fn end_time(&self) -> f64 {
        self.samples.last().map(|s| s.t).unwrap_or(0.0)
    }

    pub fn duration_s(&self) -> f64 {
        (self.end_time() - self.start_time()).max(0.0)
    }

    /// Interpolates trajectory state at time `t` [s], clamping outside `[start_time, end_time]`.
    pub fn sample(&self, t: f64) -> Option<ReplaySample> {
        if self.samples.is_empty() || !t.is_finite() {
            return None;
        }
        let first = self.samples.first()?;
        let last = self.samples.last()?;
        if t <= first.t {
            return Some(*first);
        }
        if t >= last.t {
            return Some(*last);
        }
        let idx = self.samples.partition_point(|s| s.t <= t);
        let i0 = idx.saturating_sub(1);
        let i1 = idx.min(self.samples.len() - 1);
        let a = &self.samples[i0];
        let b = &self.samples[i1];
        let dt = b.t - a.t;
        if dt <= 1e-12 {
            return Some(*a);
        }
        let alpha = ((t - a.t) / dt).clamp(0.0, 1.0);
        Some(ReplaySample {
            t,
            north_m: lerp(a.north_m, b.north_m, alpha),
            east_m: lerp(a.east_m, b.east_m, alpha),
            down_m: lerp(a.down_m, b.down_m, alpha),
            speed_ms: lerp(a.speed_ms, b.speed_ms, alpha),
            roll_rad: lerp_opt(a.roll_rad, b.roll_rad, alpha),
            pitch_rad: lerp_opt(a.pitch_rad, b.pitch_rad, alpha),
            yaw_rad: lerp_angle_opt(a.yaw_rad, b.yaw_rad, alpha),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flightlog::csv::{guess_mapping, read_headers, read_log_str};

    #[test]
    fn empty_log_returns_none() {
        assert!(Trajectory::from_log(&Log::default()).is_none());
    }

    #[test]
    fn gps_ned_conversion_and_interpolation() {
        let mut log = Log::default();
        // Move ~111 m North and ~111 m East at 45 deg latitude, climbing 10 m
        let lat0 = 45.0_f64;
        let lon0 = 29.0_f64;
        let dlat = 100.0 / EARTH_RADIUS_M * 180.0 / PI;
        let dlon = 100.0 / (EARTH_RADIUS_M * lat0.to_radians().cos()) * 180.0 / PI;
        log.t = vec![0.0, 10.0, 20.0];
        log.lat = vec![lat0, lat0 + dlat, lat0 + dlat];
        log.lon = vec![lon0, lon0, lon0 + dlon];
        log.alt = vec![100.0, 110.0, 110.0];
        log.gs = vec![10.0, 10.0, 10.0];
        log.roll = vec![0.0, 0.2, 0.0];
        log.pitch = vec![0.05, 0.05, 0.0];
        // Yaw wraps across +pi / -pi boundary
        log.yaw = vec![170.0_f64.to_radians(), -170.0_f64.to_radians(), 0.0];

        let traj = Trajectory::from_log(&log).unwrap();
        assert_eq!(traj.source, PositionSource::GpsNed);
        assert!((traj.duration_s() - 20.0).abs() < 1e-9);

        let s0 = traj.sample(-5.0).unwrap();
        assert!((s0.north_m - 0.0).abs() < 1e-9);
        assert!((s0.down_m - 0.0).abs() < 1e-9);

        let smid = traj.sample(5.0).unwrap();
        assert!((smid.north_m - 50.0).abs() < 0.05);
        assert!((smid.east_m - 0.0).abs() < 0.05);
        assert!((smid.down_m - (-5.0)).abs() < 0.05);
        assert!((smid.roll_rad.unwrap() - 0.1).abs() < 1e-9);
        // Midpoint between +170 deg and -170 deg should be +-180 deg, not 0 deg!
        let yaw_mid = smid.yaw_rad.unwrap();
        assert!(yaw_mid.abs() > 3.0, "expected +-pi, got {yaw_mid}");

        let s1 = traj.sample(20.0).unwrap();
        assert!((s1.north_m - 100.0).abs() < 0.05);
        assert!((s1.east_m - 100.0).abs() < 0.05);
        assert!((s1.down_m - (-10.0)).abs() < 0.05);

        let send = traj.sample(99.0).unwrap();
        assert_eq!(send.t, 20.0);
    }

    #[test]
    fn unsorted_duplicate_and_nan_times_are_cleaned() {
        let mut log = Log::default();
        log.t = vec![10.0, f64::NAN, 0.0, 5.0, 5.0];
        log.alt = vec![30.0, 99.0, 10.0, 20.0, 77.0];
        let traj = Trajectory::from_log(&log).unwrap();
        assert_eq!(traj.source, PositionSource::AltitudeOnly);
        assert_eq!(traj.len(), 3);
        assert!(traj.samples.windows(2).all(|w| w[0].t < w[1].t));
        assert_eq!(traj.start_time(), 0.0);
        assert_eq!(traj.end_time(), 10.0);
        // Down is relative to the first logged altitude (row order), 30 m here.
        let s = traj.sample(2.5).unwrap();
        assert!(s.down_m.is_finite());
        assert!(traj.sample(f64::NAN).is_none());

        let mut all_nan = Log::default();
        all_nan.t = vec![f64::NAN, f64::NAN];
        assert!(Trajectory::from_log(&all_nan).is_none());
    }

    #[test]
    fn single_sample_and_out_of_range_queries_clamp() {
        let mut log = Log::default();
        log.t = vec![3.0];
        log.alt = vec![12.0];
        log.yaw = vec![1e12];
        let traj = Trajectory::from_log(&log).unwrap();
        assert_eq!(traj.duration_s(), 0.0);
        for t in [-1e9, 0.0, 3.0, 1e9] {
            let s = traj.sample(t).unwrap();
            assert_eq!(s.t, 3.0);
            assert_eq!(s.down_m, 0.0);
        }
        assert!(wrap_pi(1e12).abs() <= PI);
        assert_eq!(wrap_pi(f64::INFINITY), 0.0);
    }

    #[test]
    fn interpolated_yaw_stays_wrapped() {
        let mut log = Log::default();
        log.t = vec![0.0, 1.0];
        log.yaw = vec![170.0_f64.to_radians(), -170.0_f64.to_radians()];
        let traj = Trajectory::from_log(&log).unwrap();
        for k in 0..=10 {
            let y = traj.sample(k as f64 * 0.1).unwrap().yaw_rad.unwrap();
            assert!((-PI..=PI).contains(&y), "yaw {y}");
            assert!(y.abs() >= 170.0_f64.to_radians() - 1e-9, "yaw {y}");
        }
    }

    #[test]
    fn dead_reckoned_integration_without_gps() {
        let mut log = Log::default();
        // Fly East (yaw = +pi/2) at 12 m/s for 10 s, then North (yaw = 0) at 10 m/s
        log.t = vec![0.0, 5.0, 10.0];
        log.gs = vec![12.0, 12.0, 12.0];
        log.yaw = vec![PI / 2.0, PI / 2.0, PI / 2.0];
        log.alt = vec![10.0, 15.0, 20.0];

        let traj = Trajectory::from_log(&log).unwrap();
        assert_eq!(traj.source, PositionSource::Integrated);
        let s = traj.sample(10.0).unwrap();
        assert!((s.east_m - 120.0).abs() < 1e-6);
        assert!(s.north_m.abs() < 1e-6);
        assert!((s.down_m - (-10.0)).abs() < 1e-6);
        assert!(s.roll_rad.is_none());
    }

    #[test]
    fn csv_import_populates_gps_and_attitude_for_replay() {
        let csv = "\
Time (s),GPS.Lat,GPS.Lng,Alt (m),GPS.Spd,Roll (deg),Pitch (deg),Yaw (deg)
0,410000000,290000000,10,10,0,5,90
1,410000000,290001000,12,10,10,5,90
";
        let h = read_headers(std::io::Cursor::new(csv)).unwrap();
        let m = guess_mapping(&h);
        let log = read_log_str(csv, &m).unwrap();
        assert!(log.has_gps());
        assert!(log.has_attitude());
        let traj = Trajectory::from_log(&log).unwrap();
        assert_eq!(traj.source, PositionSource::GpsNed);
        let s = traj.sample(0.5).unwrap();
        assert!(s.east_m > 1.0);
        assert!((s.down_m - (-1.0)).abs() < 1e-6);
        assert!((s.roll_rad.unwrap() - 5.0_f64.to_radians()).abs() < 1e-6);
    }
}
