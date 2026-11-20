// SPDX-License-Identifier: AGPL-3.0-or-later
//! Flight-log replay in the simulator: the aircraft follows a logged path instead of the
//! physics.
//!
//! The log is read with the same CSV reader and automatic column mapping as the Flight log
//! tab and turned into a [`Trajectory`]. Each frame the playback time advances, the
//! trajectory is sampled once and the result is written into the simulator state (position,
//! attitude, telemetry), so the 3D view and the HUD draw it like a normal flight. The physics
//! is not stepped meanwhile; leaving replay resets the simulator.
use crate::flightlog::csv::Log;
use crate::flightlog::replay::{PositionSource, ReplaySample, Trajectory};
use crate::i18n::t;
use crate::sim::math::{Quat, V3, wrap_pi};
use crate::sim::{FlightStatus, Sim};

/// Playback speeds offered in the controls.
pub const SPEEDS: [f64; 4] = [0.5, 1.0, 2.0, 4.0];
/// Most points kept for drawing the logged path (decimated once at load time).
pub const PATH_POINTS: usize = 800;
/// Half window for the vertical-speed and track estimates [s].
const DIFF_HALF_S: f64 = 0.25;

/// Why a flight log cannot be replayed (shown to the user).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReplayError {
    /// No row with a valid time.
    Empty,
    /// No GPS, speed or altitude column: nothing moves.
    NoPosition,
}

impl ReplayError {
    pub fn message(self) -> &'static str {
        match self {
            ReplayError::Empty => t("flightsim.replay.err_empty"),
            ReplayError::NoPosition => t("flightsim.replay.err_no_position"),
        }
    }
}

/// Time series of one optional log channel (finite values only, increasing time).
#[derive(Clone, Debug, Default)]
struct Channel {
    t: Vec<f64>,
    v: Vec<f64>,
}

impl Channel {
    fn from_log(log: &Log, f: impl Fn(usize) -> f64) -> Self {
        let mut c = Channel::default();
        for (k, &tk) in log.t.iter().enumerate() {
            let vk = f(k);
            if tk.is_finite() && vk.is_finite() && c.t.last().is_none_or(|&l| tk > l) {
                c.t.push(tk);
                c.v.push(vk);
            }
        }
        c
    }

    /// Linear interpolation at `t` (clamped at the ends); `None` without data.
    fn at(&self, t: f64) -> Option<f64> {
        let (first, last) = (*self.t.first()?, *self.t.last()?);
        if t <= first {
            return self.v.first().copied();
        }
        if t >= last {
            return self.v.last().copied();
        }
        let i = self
            .t
            .partition_point(|&x| x <= t)
            .clamp(1, self.t.len() - 1);
        let (t0, t1) = (self.t[i - 1], self.t[i]);
        let a = ((t - t0) / (t1 - t0).max(1e-12)).clamp(0.0, 1.0);
        Some(self.v[i - 1] + (self.v[i] - self.v[i - 1]) * a)
    }
}

/// Values written into the simulator at the current playback time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReplayPose {
    /// NED position in the simulator world [m].
    pub pos: V3,
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
    pub speed: f64,
    pub vz_up: f64,
    /// Logged electrical power [W] and throttle [0..1], when the log has them.
    pub power: Option<f64>,
    pub throttle: Option<f64>,
}

/// A loaded flight log being replayed.
#[derive(Clone, Debug)]
pub struct Replay {
    traj: Trajectory,
    /// Heading along the track at each trajectory sample, used when the log has no yaw.
    track_yaw: Vec<f64>,
    power: Channel,
    throttle: Channel,
    has_attitude: bool,
    /// File name shown in the controls.
    pub name: String,
    /// Playback time from the log start [s], in `[0, duration]`.
    t: f64,
    playing: bool,
    speed_idx: usize,
    /// Simulator NED position the log start is placed at.
    origin: V3,
}

impl Replay {
    /// Builds a replay from a log read by the flight-log CSV reader.
    pub fn from_log(log: &Log, name: impl Into<String>) -> Result<Self, ReplayError> {
        let traj = Trajectory::from_log(log).ok_or(ReplayError::Empty)?;
        let has_alt = log.alt.iter().any(|a| a.is_finite());
        if traj.source == PositionSource::AltitudeOnly && !has_alt {
            return Err(ReplayError::NoPosition);
        }
        // Track heading from the horizontal motion; held while the aircraft barely moves.
        let mut track_yaw = Vec::with_capacity(traj.len());
        let mut last = 0.0;
        for k in 0..traj.len() {
            let a = &traj.samples[k.saturating_sub(1)];
            let b = &traj.samples[(k + 1).min(traj.len() - 1)];
            let (dn, de) = (b.north_m - a.north_m, b.east_m - a.east_m);
            if dn.hypot(de) > 0.2 {
                last = de.atan2(dn);
            }
            track_yaw.push(last);
        }
        let throttle = if log.thr.is_empty() {
            Channel::default()
        } else {
            Channel::from_log(log, |k| log.thr_at(k) / 100.0)
        };
        let power = if log.has_power() {
            Channel::from_log(log, |k| log.power_at(k))
        } else {
            Channel::default()
        };
        Ok(Self {
            traj,
            track_yaw,
            power,
            throttle,
            has_attitude: log.has_attitude(),
            name: name.into(),
            t: 0.0,
            playing: true,
            speed_idx: 1,
            origin: V3::ZERO,
        })
    }

    pub fn trajectory(&self) -> &Trajectory {
        &self.traj
    }

    /// Notes on missing columns (how the replay fills them in).
    pub fn notes(&self) -> Vec<&'static str> {
        let mut v = Vec::new();
        match self.traj.source {
            PositionSource::GpsNed => {}
            PositionSource::Integrated => v.push(t("flightsim.replay.note_integrated")),
            PositionSource::AltitudeOnly => v.push(t("flightsim.replay.note_alt_only")),
        }
        if !self.has_attitude {
            v.push(t("flightsim.replay.note_no_attitude"));
        }
        v
    }

    pub fn duration(&self) -> f64 {
        self.traj.duration_s()
    }

    pub fn time(&self) -> f64 {
        self.t
    }

    pub fn is_playing(&self) -> bool {
        self.playing
    }

    pub fn speed(&self) -> f64 {
        SPEEDS[self.speed_idx.min(SPEEDS.len() - 1)]
    }

    pub fn speed_index(&self) -> usize {
        self.speed_idx
    }

    pub fn set_speed_index(&mut self, i: usize) {
        self.speed_idx = i.min(SPEEDS.len() - 1);
    }

    pub fn set_origin(&mut self, origin: V3) {
        self.origin = origin;
    }

    pub fn origin(&self) -> V3 {
        self.origin
    }

    /// Play / pause; playing again at the end starts over.
    pub fn toggle_play(&mut self) {
        if !self.playing && self.t >= self.duration() {
            self.t = 0.0;
        }
        self.playing = !self.playing;
    }

    pub fn restart(&mut self) {
        self.t = 0.0;
    }

    /// Moves the playback time (clamped to the log).
    pub fn scrub(&mut self, t: f64) {
        self.t = if t.is_finite() {
            t.clamp(0.0, self.duration())
        } else {
            0.0
        };
    }

    /// Advances the playback by the frame time times the speed; stops at the end.
    pub fn advance(&mut self, dt: f64) {
        if !self.playing || !dt.is_finite() {
            return;
        }
        let d = self.duration();
        self.t = (self.t + dt.clamp(0.0, 0.1) * self.speed()).min(d);
        if self.t >= d {
            self.playing = false;
        }
    }

    /// Log sample at the playback time.
    pub fn sample_now(&self) -> Option<ReplaySample> {
        self.sample_at(self.t)
    }

    /// Log sample at playback time `t` [s from the log start].
    pub fn sample_at(&self, t: f64) -> Option<ReplaySample> {
        self.traj.sample(self.traj.start_time() + t)
    }

    /// Simulator NED position of a log sample.
    pub fn world_pos(&self, s: &ReplaySample) -> V3 {
        self.origin + V3::new(s.north_m, s.east_m, s.down_m)
    }

    /// Pose at playback time `t`.
    pub fn pose_at(&self, t: f64) -> Option<ReplayPose> {
        let s = self.sample_at(t)?;
        let t0 = self.traj.start_time();
        let abs_t = t0 + t;
        let yaw = s.yaw_rad.unwrap_or_else(|| {
            let i = self
                .traj
                .samples
                .partition_point(|x| x.t <= abs_t)
                .saturating_sub(1);
            self.track_yaw.get(i).copied().unwrap_or(0.0)
        });
        let (a, b) = (
            self.sample_at((t - DIFF_HALF_S).max(0.0))?,
            self.sample_at((t + DIFF_HALF_S).min(self.duration()))?,
        );
        let vz_up = if b.t > a.t {
            -(b.down_m - a.down_m) / (b.t - a.t)
        } else {
            0.0
        };
        Some(ReplayPose {
            pos: self.world_pos(&s),
            roll: s.roll_rad.unwrap_or(0.0),
            pitch: s.pitch_rad.unwrap_or(0.0),
            yaw: wrap_pi(yaw),
            speed: s.speed_ms,
            vz_up,
            power: self.power.at(abs_t),
            throttle: self.throttle.at(abs_t).map(|x| x.clamp(0.0, 1.0)),
        })
    }

    /// Writes the pose at the playback time into the simulator (no physics step).
    pub fn apply_to(&self, sim: &mut Sim) {
        let Some(p) = self.pose_at(self.t) else {
            return;
        };
        sim.state.pos = p.pos;
        sim.state.q = Quat::from_euler(p.roll, p.pitch, p.yaw);
        sim.state.w = V3::ZERO;
        sim.state.vel = V3::new(p.speed * p.yaw.cos(), p.speed * p.yaw.sin(), -p.vz_up);
        sim.t = self.t;
        let ground = sim.env.ground_height(p.pos.x, p.pos.y);
        let agl = -p.pos.z - ground;
        let airborne = agl > 0.5 || p.speed > 3.0;
        sim.status = if airborne {
            FlightStatus::Airborne
        } else {
            FlightStatus::OnGround
        };
        let duty = p.throttle.unwrap_or(if airborne { 0.6 } else { 0.0 });
        for n in sim.motor_n.iter_mut() {
            *n = duty;
        }
        for d in sim.duty.iter_mut() {
            *d = duty;
        }
        // Air data (pressure, temperature, density at this height), attitude and battery
        // from the simulator, then the logged speed and power on top.
        sim.update_telemetry();
        let tel = &mut sim.telemetry;
        tel.airspeed = p.speed;
        tel.groundspeed = p.speed;
        tel.vz_up = p.vz_up;
        tel.power = p.power.unwrap_or(0.0);
        tel.duty_avg = duty;
        tel.stall = 0.0;
        tel.alpha = 0.0;
        tel.beta = 0.0;
    }

    /// Logged path for drawing: (playback time [s], simulator NED position), at most
    /// [`PATH_POINTS`] points. Built once when the replay starts.
    pub fn path(&self) -> Vec<(f64, V3)> {
        let n = self.traj.len();
        let stride = n.div_ceil(PATH_POINTS).max(1);
        let t0 = self.traj.start_time();
        let mut v: Vec<(f64, V3)> = self
            .traj
            .samples
            .iter()
            .step_by(stride)
            .map(|s| (s.t - t0, self.world_pos(s)))
            .collect();
        if let Some(last) = self.traj.samples.last()
            && v.last().is_none_or(|(tt, _)| *tt < last.t - t0)
        {
            v.push((last.t - t0, self.world_pos(last)));
        }
        v
    }
}

/// `m:ss.s` time label.
pub fn fmt_time(s: f64) -> String {
    let s = if s.is_finite() { s.max(0.0) } else { 0.0 };
    // Round to tenths first, so 59.96 s reads "1:00.0" and not "0:60.0".
    let tenths = (s * 10.0).round() as u64;
    format!("{}:{:02}.{}", tenths / 600, (tenths / 10) % 60, tenths % 10)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flightlog::csv::{guess_mapping, read_headers, read_log_str};

    pub fn gps_log() -> Log {
        let csv = "\
Time (s),GPS.Lat,GPS.Lng,Alt (m),GPS.Spd,Roll (deg),Pitch (deg),Yaw (deg),Volt (V),Curr (A),Throttle (%)
0,410000000,290000000,0,0,0,0,90,16.0,1.0,0
2,410000000,290002000,10,12,10,5,90,15.8,12.0,60
4,410001000,290004000,20,12,-10,2,45,15.6,11.0,55
6,410002000,290004000,25,12,0,0,0,15.5,10.0,50
";
        let h = read_headers(std::io::Cursor::new(csv)).unwrap();
        read_log_str(csv, &guess_mapping(&h)).unwrap()
    }

    #[test]
    fn pose_follows_the_trajectory_sample() {
        let log = gps_log();
        let mut r = Replay::from_log(&log, "a.csv").unwrap();
        let origin = V3::new(1.0, -2.0, -0.3);
        r.set_origin(origin);
        let traj = Trajectory::from_log(&log).unwrap();
        for t in [0.0, 0.7, 2.0, 3.3, 5.9, 6.0] {
            let s = traj.sample(traj.start_time() + t).unwrap();
            let p = r.pose_at(t).unwrap();
            let want = origin + V3::new(s.north_m, s.east_m, s.down_m);
            assert!((p.pos - want).norm() < 1e-9, "t={t}");
            assert!((p.roll - s.roll_rad.unwrap()).abs() < 1e-12);
            assert!((p.speed - s.speed_ms).abs() < 1e-12);
        }
        assert!(r.pose_at(3.0).unwrap().power.unwrap() > 100.0);
        assert!((r.pose_at(2.0).unwrap().throttle.unwrap() - 0.6).abs() < 1e-9);
        assert!(r.notes().is_empty());
    }

    #[test]
    fn play_pause_speed_and_scrub() {
        let mut r = Replay::from_log(&gps_log(), "a.csv").unwrap();
        assert!(r.is_playing());
        r.advance(0.1);
        assert!((r.time() - 0.1).abs() < 1e-12);
        r.set_speed_index(3);
        assert_eq!(r.speed(), 4.0);
        r.advance(0.1);
        assert!((r.time() - 0.5).abs() < 1e-12);
        // Huge frame times are clamped like the physics.
        r.advance(10.0);
        assert!((r.time() - 0.9).abs() < 1e-12);
        r.toggle_play();
        assert!(!r.is_playing());
        r.advance(0.1);
        assert!((r.time() - 0.9).abs() < 1e-12);
        r.scrub(3.0);
        assert_eq!(r.time(), 3.0);
        r.scrub(1e9);
        assert_eq!(r.time(), r.duration());
        r.scrub(-5.0);
        assert_eq!(r.time(), 0.0);
        r.scrub(f64::NAN);
        assert_eq!(r.time(), 0.0);
        // Playing runs to the end and stops; playing again starts over.
        r.scrub(5.95);
        r.toggle_play();
        for _ in 0..10 {
            r.advance(0.1);
        }
        assert_eq!(r.time(), r.duration());
        assert!(!r.is_playing());
        r.toggle_play();
        assert!(r.is_playing());
        assert_eq!(r.time(), 0.0);
        r.set_speed_index(99);
        assert_eq!(r.speed(), 4.0);
    }

    #[test]
    fn missing_columns_give_a_user_error_or_a_note() {
        // Only time and battery: nothing to place in space.
        let csv = "Time (s),Volt (V),Curr (A)\n0,16,1\n1,15.9,5\n";
        let h = read_headers(std::io::Cursor::new(csv)).unwrap();
        let log = read_log_str(csv, &guess_mapping(&h)).unwrap();
        let e = Replay::from_log(&log, "x.csv").unwrap_err();
        assert_eq!(e, ReplayError::NoPosition);
        assert!(!e.message().is_empty() && !e.message().starts_with("flightsim."));
        assert_eq!(
            Replay::from_log(&Log::default(), "e.csv").unwrap_err(),
            ReplayError::Empty
        );
        // Altitude only, no attitude: replays with notes, level attitude, no panic.
        let csv = "Time (s),Alt (m)\n0,0\n1,5\n2,8\n";
        let h = read_headers(std::io::Cursor::new(csv)).unwrap();
        let log = read_log_str(csv, &guess_mapping(&h)).unwrap();
        let r = Replay::from_log(&log, "alt.csv").unwrap();
        assert_eq!(r.notes().len(), 2);
        let p = r.pose_at(1.0).unwrap();
        assert_eq!((p.roll, p.pitch), (0.0, 0.0));
        assert!((p.pos.z + 5.0).abs() < 1e-9);
        assert!(p.vz_up > 0.0);
        assert!(p.power.is_none() && p.throttle.is_none());
    }

    #[test]
    fn heading_falls_back_to_the_track() {
        // Speed and position without yaw: dead-reckoned north, so the track is 0.
        let mut log = Log::default();
        log.t = vec![0.0, 1.0, 2.0, 3.0];
        log.lat = vec![41.0, 41.0001, 41.0002, 41.0002];
        log.lon = vec![29.0, 29.0, 29.0, 29.0003];
        log.alt = vec![10.0; 4];
        let r = Replay::from_log(&log, "n.csv").unwrap();
        assert!(r.pose_at(0.5).unwrap().yaw.abs() < 1e-6);
        // Last leg goes east.
        let y = r.pose_at(3.0).unwrap().yaw;
        assert!((y - std::f64::consts::FRAC_PI_2).abs() < 0.2, "{y}");
    }

    #[test]
    fn path_is_decimated_and_ends_at_the_last_sample() {
        let mut log = Log::default();
        let n = 5000;
        log.t = (0..n).map(|k| k as f64 * 0.1).collect();
        log.alt = (0..n).map(|k| (k as f64 * 0.01).sin() * 10.0).collect();
        log.gs = vec![10.0; n];
        let r = Replay::from_log(&log, "big.csv").unwrap();
        let p = r.path();
        assert!(p.len() <= PATH_POINTS + 1, "{}", p.len());
        assert_eq!(p.last().unwrap().0, r.duration());
        assert!(p.windows(2).all(|w| w[0].0 < w[1].0));
    }

    #[test]
    fn time_label() {
        assert_eq!(fmt_time(0.0), "0:00.0");
        assert_eq!(fmt_time(75.24), "1:15.2");
        assert_eq!(fmt_time(59.96), "1:00.0");
        assert_eq!(fmt_time(119.97), "2:00.0");
        assert_eq!(fmt_time(3599.94), "59:59.9");
        assert_eq!(fmt_time(f64::NAN), "0:00.0");
        assert_eq!(fmt_time(-3.0), "0:00.0");
    }

    #[test]
    fn single_sample_log_has_zero_duration_and_stays_put() {
        let csv = "Time (s),GPS.Lat,GPS.Lng,Alt (m),GPS.Spd
3,410000000,290000000,12,0
";
        let h = read_headers(std::io::Cursor::new(csv)).unwrap();
        let log = read_log_str(csv, &guess_mapping(&h)).unwrap();
        let mut r = Replay::from_log(&log, "one.csv").unwrap();
        assert_eq!(r.duration(), 0.0);
        let p0 = r.pose_at(0.0).unwrap();
        assert!(p0.pos.x.is_finite() && p0.pos.y.is_finite() && p0.pos.z.is_finite());
        r.advance(1.0);
        assert_eq!(r.time(), 0.0);
        r.toggle_play();
        r.toggle_play();
        r.scrub(5.0);
        assert_eq!(r.time(), 0.0);
        assert!((r.pose_at(r.time()).unwrap().pos - p0.pos).norm() < 1e-12);
        assert_eq!(r.path().len(), 1);
        assert_eq!(fmt_time(r.duration()), "0:00.0");
    }
}
