// SPDX-License-Identifier: AGPL-3.0-or-later
//! The simulation world: 6-DoF rigid body integrated with RK4 at a fixed step, rotor and
//! servo dynamics, ground contact, battery and scenarios (wind, gust, payload drop, extra
//! mass, motor failure).
use super::aero::{self, AeroOut, Surfaces};
use super::control::{Actuators, Autopilot, ControlMode, CtrlContext, PilotInput, VtolPhase};
use super::env::{Wind, WindConfig};
use super::math::{Inertia, Quat, V3};
use super::terrain::EnvironmentKind;
use super::vehicle::{ContactKind, TakeoffMode, VehicleParams};
use crate::calc::atmosphere::{Atmo, G, density_altitude, isa_dt};
use crate::physics::winding;

/// Fixed physics step [s] (400 Hz).
pub const DT: f64 = 1.0 / 400.0;
const MAX_SPEED: f64 = 120.0;
const MAX_RATE: f64 = 40.0;
const SERVO_RATE: f64 = 6.0; // full travel (-1..1) in ~0.33 s
const FAILSAFE_DELAY: f64 = 0.2;
const GEAR_DEFLECTION: f64 = 0.01;
/// Upper bound of the trim solver's propeller speed relative to the static reference speed
/// (a propeller unloads and spins faster in forward flight).
const TRIM_N_MAX: f64 = 2.0;
/// ISA temperature offset range offered for hot / cold days [K].
pub const ISA_DT_RANGE: (f64, f64) = (-30.0, 30.0);
/// Spawn height above the terrain for an airborne start, and the clearance kept above the
/// highest ground along the initial flight path [m].
const AIR_START_AGL_WING: f64 = 60.0;
const AIR_START_AGL_ROTOR: f64 = 15.0;
const AIR_START_CLEARANCE: f64 = 40.0;
/// Seconds of initial flight path checked for terrain clearance on an airborne start.
const AIR_START_LOOKAHEAD: f64 = 60.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CrashReason {
    HardLanding,
    Structure,
    PropStrike,
    Overturned,
    Overload,
    Terrain,
    Building,
    Numerical,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlightStatus {
    OnGround,
    Airborne,
    Crashed(CrashReason),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidState {
    /// Position of the design CG reference, NED [m] (z = -altitude above the field).
    pub pos: V3,
    /// Velocity, NED [m/s].
    pub vel: V3,
    pub q: Quat,
    /// Body rates p, q, r [rad/s].
    pub w: V3,
}

impl Default for RigidState {
    fn default() -> Self {
        Self {
            pos: V3::ZERO,
            vel: V3::ZERO,
            q: Quat::IDENTITY,
            w: V3::ZERO,
        }
    }
}

#[derive(Clone, Copy)]
struct Deriv {
    dpos: V3,
    dvel: V3,
    dq: Quat,
    dw: V3,
}

impl RigidState {
    fn advanced(&self, d: &Deriv, h: f64) -> RigidState {
        RigidState {
            pos: self.pos + d.dpos * h,
            vel: self.vel + d.dvel * h,
            q: self.q.add_scaled(d.dq, h),
            w: self.w + d.dw * h,
        }
    }

    pub fn is_finite(&self) -> bool {
        self.pos.is_finite() && self.vel.is_finite() && self.q.is_finite() && self.w.is_finite()
    }
}

/// Switches used by tests to isolate parts of the model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimConfig {
    pub aero: bool,
    pub gravity: bool,
    pub ground: bool,
    pub seed: u64,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            aero: true,
            gravity: true,
            ground: true,
            seed: 0x5EED,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum StartPosition {
    /// On the runway / pad at rest.
    #[default]
    Ground,
    /// Airborne: trimmed cruise (fixed wing, VTOL) or hover (multirotor).
    Air,
}

/// Values shown on the HUD and used by tests.
#[derive(Clone, Copy, Debug, Default)]
pub struct Telemetry {
    pub t: f64,
    pub airspeed: f64,
    pub groundspeed: f64,
    pub agl: f64,
    pub vz_up: f64,
    pub roll: f64,
    pub pitch: f64,
    pub heading: f64,
    pub alpha: f64,
    pub beta: f64,
    pub cl: f64,
    pub stall: f64,
    pub load_factor: f64,
    pub soc: f64,
    pub voltage: f64,
    pub current: f64,
    pub power: f64,
    pub energy_used_wh: f64,
    /// Hottest motor winding temperature [degC].
    pub winding_c: f64,
    pub motor_avg: f64,
    pub wind: V3,
    /// Total rotor / propeller thrust [N].
    pub thrust: f64,
    /// Mean throttle (ESC duty) of the running motors in [0, 1].
    pub duty_avg: f64,
    /// Mean rotor speed of the running motors [rpm].
    pub rpm_avg: f64,
    /// Static pressure [Pa], temperature [K], density [kg/m^3] and density altitude [m] at
    /// the aircraft.
    pub pressure: f64,
    pub temperature: f64,
    pub rho: f64,
    pub density_altitude: f64,
    /// A discrete gust is active.
    pub gust: bool,
}

struct Forces {
    f_world: V3,
    m_body: V3,
    /// Power drawn from the cells (open-circuit voltage x battery current) [W].
    power: f64,
    /// Battery current [A].
    current: f64,
    thrust: f64,
    aero: AeroOut,
}

#[derive(Clone, Debug)]
pub struct Sim {
    pub params: VehicleParams,
    pub cfg: SimConfig,
    pub mass: f64,
    pub inertia: Inertia,
    /// Current CG relative to the design CG, body FRD [m].
    pub cg_offset: V3,
    pub state: RigidState,
    pub t: f64,
    /// Rotor speed of each motor relative to its reference speed (full throttle, static,
    /// design density, nominal voltage).
    pub motor_n: Vec<f64>,
    /// Throttle (ESC duty) applied to each motor in the last step.
    pub duty: Vec<f64>,
    /// Battery current of the last step [A] (pack voltage sag).
    i_batt: f64,
    /// ISA temperature offset [K] (hot / cold day).
    pub isa_dt: f64,
    motor_failed: Vec<bool>,
    fail_time: Option<f64>,
    pub surfaces: Surfaces,
    pub mode: ControlMode,
    pub phase: VtolPhase,
    phase_timer: f64,
    pub transition_aborted: bool,
    pub input: PilotInput,
    pub trim_elevator: f64,
    pub trim_throttle: f64,
    pub autopilot: Autopilot,
    pub wind: Wind,
    pub env: EnvironmentKind,
    /// Optional wheel brake command in [0, 1].
    pub brakes: f64,
    pub energy_used_wh: f64,
    /// Charge drawn from the pack [Ah]; the state of charge is `1 - charge / capacity`.
    pub charge_used_ah: f64,
    pub status: FlightStatus,
    pub failsafe: bool,
    pub payload_dropped: bool,
    pub extra_mass: f64,
    pub telemetry: Telemetry,
    last_cmd: Actuators,
    start: StartPosition,
    /// Spawn point (NED x, y) of the current run [m].
    spawn: (f64, f64),
    /// Ground roll of the last runway takeoff, from the start point to lift-off [m].
    pub takeoff_roll: Option<f64>,
}

impl Sim {
    pub fn new(params: VehicleParams, start: StartPosition) -> Sim {
        Sim::with_config(params, start, SimConfig::default())
    }

    pub fn with_config(params: VehicleParams, start: StartPosition, cfg: SimConfig) -> Sim {
        let n = params.rotors.len();
        let mut s = Sim {
            mass: params.mass,
            inertia: params.inertia,
            params,
            cfg,
            cg_offset: V3::ZERO,
            state: RigidState::default(),
            t: 0.0,
            motor_n: vec![0.0; n],
            duty: vec![0.0; n],
            i_batt: 0.0,
            isa_dt: 0.0,
            motor_failed: vec![false; n],
            fail_time: None,
            surfaces: Surfaces::default(),
            mode: ControlMode::Stabilized,
            phase: VtolPhase::Hover,
            phase_timer: 0.0,
            transition_aborted: false,
            input: PilotInput::default(),
            trim_elevator: 0.0,
            trim_throttle: 0.0,
            autopilot: Autopilot::default(),
            wind: Wind::new(WindConfig::default(), cfg.seed),
            env: EnvironmentKind::default(),
            brakes: 0.0,
            energy_used_wh: 0.0,
            charge_used_ah: 0.0,
            status: FlightStatus::OnGround,
            failsafe: false,
            payload_dropped: false,
            extra_mass: 0.0,
            telemetry: Telemetry::default(),
            last_cmd: Actuators::default(),
            start,
            spawn: (0.0, 0.0),
            takeoff_roll: None,
        };
        s.reset(start);
        s
    }

    /// Restores the initial condition (mass changes and failures are cleared too; the wind
    /// settings are kept).
    pub fn reset(&mut self, start: StartPosition) {
        let n = self.params.rotors.len();
        let wind_cfg = self.wind.cfg;
        self.start = start;
        self.mass = self.params.mass;
        self.inertia = self.params.inertia;
        self.cg_offset = V3::ZERO;
        self.t = 0.0;
        self.motor_n = vec![0.0; n];
        self.duty = vec![0.0; n];
        self.i_batt = 0.0;
        self.motor_failed = vec![false; n];
        self.fail_time = None;
        self.surfaces = Surfaces::default();
        self.phase_timer = 0.0;
        self.transition_aborted = false;
        self.autopilot.reset();
        self.wind = Wind::new(wind_cfg, self.cfg.seed);
        self.energy_used_wh = 0.0;
        self.charge_used_ah = 0.0;
        self.failsafe = false;
        self.payload_dropped = false;
        self.extra_mass = 0.0;
        self.trim_elevator = 0.0;
        self.trim_throttle = 0.0;
        self.input = PilotInput::default();
        self.brakes = 0.0;
        self.telemetry = Telemetry::default();
        let has_wing = self.params.wing.is_some();
        self.phase = if has_wing && self.params.takeoff == TakeoffMode::Runway {
            VtolPhase::Cruise
        } else {
            VtolPhase::Hover
        };
        let (sx, sy, sh) = self.env.spawn_position();
        self.spawn = (sx, sy);
        self.takeoff_roll = None;
        // Motors start cold (at the air temperature of the field).
        let t_field = isa_dt(self.params.field_elevation, self.isa_dt).t - 273.15;
        for r in &mut self.params.rotors {
            r.drive.set_winding_c(t_field);
        }
        match start {
            StartPosition::Ground => {
                let lowest = self
                    .params
                    .contacts
                    .iter()
                    .map(|c| c.pos.z)
                    .fold(0.0_f64, f64::max);
                self.state = RigidState {
                    pos: V3::new(sx, sy, -(sh + lowest - GEAR_DEFLECTION * 0.5)),
                    ..Default::default()
                };
                self.status = FlightStatus::OnGround;
                // Let the gear settle so the run starts from rest.
                let saved_mode = self.mode;
                for _ in 0..400 {
                    self.physics_step(&Actuators {
                        rotor: vec![0.0; n],
                        surfaces: Surfaces::default(),
                    });
                }
                self.state.vel = V3::ZERO;
                self.state.w = V3::ZERO;
                self.mode = saved_mode;
                self.t = 0.0;
                self.energy_used_wh = 0.0;
                self.charge_used_ah = 0.0;
                if has_wing {
                    // Trim values for manual flying (state is restored afterwards).
                    let (st, surf, motors) = (self.state, self.surfaces, self.motor_n.clone());
                    let duty = self.duty.clone();
                    self.trim_level(self.params.v_cruise);
                    self.state = st;
                    self.surfaces = surf;
                    self.motor_n = motors;
                    self.duty = duty;
                    self.i_batt = 0.0;
                }
            }
            StartPosition::Air => {
                let alt = self.air_start_height(sx, sy, sh, has_wing);
                self.state = RigidState {
                    pos: V3::new(sx, sy, -alt),
                    ..Default::default()
                };
                self.status = FlightStatus::Airborne;
                if has_wing {
                    self.phase = VtolPhase::Cruise;
                }
                self.settle_air_start();
                self.input.throttle = if has_wing { self.trim_throttle } else { 0.5 };
            }
        }
        // Force-derived values (load factor, CL, power) for the initial state too, so the
        // HUD never shows values from before the reset.
        let s = self.state;
        let f = self.forces(&s);
        self.record_forces(&s, &f);
        self.update_telemetry();
    }

    pub fn start_position(&self) -> StartPosition {
        self.start
    }

    /// Spawn height (up, above the datum) for an airborne start at `(x, y)` over ground
    /// height `h_ground`: the usual height above the spawn point, raised so that the initial
    /// flight path (heading north at cruise speed for [`AIR_START_LOOKAHEAD`] seconds, plus a
    /// margin to the sides) stays at least [`AIR_START_CLEARANCE`] above the terrain.
    fn air_start_height(&self, x: f64, y: f64, h_ground: f64, has_wing: bool) -> f64 {
        let agl = if has_wing {
            AIR_START_AGL_WING
        } else {
            AIR_START_AGL_ROTOR
        };
        let mut h = h_ground + agl;
        let reach = if has_wing {
            self.params.v_cruise.max(5.0) * AIR_START_LOOKAHEAD
        } else {
            // A hovering start drifts little; still keep the camera clear of nearby slopes.
            60.0
        };
        let steps = (reach / 10.0).ceil().max(1.0) as usize;
        for i in 0..=steps {
            let d = reach * i as f64 / steps as f64;
            for side in [-30.0, 0.0, 30.0] {
                let g = self.env.ground_height(x + d, y + side);
                // Only rising terrain matters; over flat ground the usual height is kept.
                if g > h_ground + 0.5 {
                    h = h.max(g + AIR_START_CLEARANCE);
                }
            }
        }
        h
    }

    /// Trim (fixed wing in cruise) or hover settle of an airborne start with the motor
    /// windings at the steady temperature of that flight condition: the trim depends on the
    /// winding resistance and the temperature on the trim, so both are iterated twice.
    fn settle_air_start(&mut self) {
        for _ in 0..2 {
            if self.params.wing.is_some() && self.phase == VtolPhase::Cruise {
                self.trim_level(self.params.v_cruise);
            } else {
                self.settle_hover();
            }
            self.update_windings(f64::INFINITY);
        }
        if self.params.wing.is_some() && self.phase == VtolPhase::Cruise {
            self.trim_level(self.params.v_cruise);
        } else {
            self.settle_hover();
        }
    }

    /// Advances every motor's winding temperature by `dt` seconds towards the steady state of
    /// its present loss and cooling (first order, [`crate::physics::winding`]); an infinite
    /// `dt` sets the steady state directly.
    fn update_windings(&mut self, dt: f64) {
        let rho = self.rho();
        let t_amb = self.atmosphere().t - 273.15;
        let v_air_b = self.air_velocity_body(&self.state);
        let airspeed = v_air_b.norm();
        for k in 0..self.params.rotors.len() {
            let (v_ax, v_ip) = self.rotor_inflow(&self.params.rotors[k], v_air_b);
            let dr = &self.params.rotors[k].drive;
            let n = if self.motor_failed[k] {
                0.0
            } else {
                self.motor_n[k] * dr.n_ref
            };
            let t_ss = dr.steady_winding_c(v_ax, v_ip, n, rho, airspeed, t_amb);
            let t = winding::step_temp(dr.temp_c, t_ss, dt, winding::WINDING_TAU_S);
            self.params.rotors[k].drive.set_winding_c(t);
        }
    }

    /// Hottest motor winding [degC] (the air temperature without motors).
    pub fn max_winding_c(&self) -> f64 {
        let t = self
            .params
            .rotors
            .iter()
            .map(|r| r.drive.temp_c)
            .fold(f64::NEG_INFINITY, f64::max);
        if t.is_finite() {
            t
        } else {
            self.atmosphere().t - 273.15
        }
    }

    /// Sets the lift rotors to the steady hover speed and throttle (airborne multirotor start).
    fn settle_hover(&mut self) {
        let lift: Vec<usize> = (0..self.params.rotors.len())
            .filter(|&k| self.params.rotors[k].lift)
            .collect();
        if lift.is_empty() {
            return;
        }
        let rho = self.rho();
        let v_bus = self.open_circuit_voltage();
        let t_each = self.mass * G / lift.len() as f64;
        for &k in &lift {
            let dr = &self.params.rotors[k].drive;
            // The static thrust coefficient at zero advance is CT0.
            let n = crate::physics::rotor::rpm_from_thrust(
                t_each / dr.share.max(1e-9),
                rho,
                dr.prop.diameter_m,
                dr.prop.ct0,
            )
            .unwrap_or(0.0)
                / 60.0;
            let duty = dr.duty_for_rps(n, 0.0, 0.0, rho, v_bus);
            let n = dr.steady_rps(duty * v_bus, 0.0, 0.0, rho, n);
            self.motor_n[k] = n / dr.n_ref;
            self.duty[k] = duty;
        }
    }

    /// Atmosphere at the aircraft (field elevation plus height above the field, with the ISA
    /// temperature offset).
    pub fn atmosphere(&self) -> Atmo {
        self.atmosphere_at(self.state.pos.z)
    }

    fn atmosphere_at(&self, z_ned: f64) -> Atmo {
        isa_dt(self.params.field_elevation + (-z_ned).max(0.0), self.isa_dt)
    }

    /// Field elevation [m] and ISA temperature offset [K]; restarts the flight (the trim and
    /// hover state depend on the air density). The aircraft hardware stays as designed.
    pub fn set_atmosphere(&mut self, field_elevation: f64, isa_dt: f64) {
        let fe = if field_elevation.is_finite() {
            field_elevation.clamp(0.0, 4500.0)
        } else {
            0.0
        };
        let dt = if isa_dt.is_finite() {
            isa_dt.clamp(ISA_DT_RANGE.0, ISA_DT_RANGE.1)
        } else {
            0.0
        };
        self.params.field_elevation = fe;
        self.isa_dt = dt;
        self.reset(self.start);
    }

    /// Sets the battery state of charge (energy already used) without restarting.
    pub fn set_soc(&mut self, soc: f64) {
        let soc = if soc.is_finite() {
            soc.clamp(0.0, 1.0)
        } else {
            1.0
        };
        let pack = self.params.battery.pack;
        self.charge_used_ah = (1.0 - soc) * pack.capacity_ah;
        self.energy_used_wh = pack.ocv_energy_wh(soc, 1.0);
        if self.status == FlightStatus::Airborne && self.t == 0.0 {
            // An airborne start is re-trimmed for the new pack voltage.
            if self.params.wing.is_some() && self.phase == VtolPhase::Cruise {
                self.settle_air_start();
                self.input.throttle = self.trim_throttle;
            } else if self.params.wing.is_none() {
                self.settle_air_start();
            }
        }
        self.update_telemetry();
    }

    pub fn set_wind(&mut self, cfg: WindConfig) {
        self.wind.cfg = cfg;
    }

    /// Changes the environment and restarts the flight there (the spawn point, the terrain and
    /// any crash belong to the old world).
    pub fn set_environment(&mut self, env: EnvironmentKind) {
        self.env = env;
        self.reset(self.start);
    }

    /// Hand or catapult launch from the ground for fixed-wing aircraft without wheels.
    pub fn hand_launch(&mut self) {
        if self.is_crashed()
            || self.params.wing.is_none()
            || self.params.takeoff != TakeoffMode::HandLaunch
            || self.status != FlightStatus::OnGround
        {
            return;
        }
        let h_g = self.env.ground_height(self.state.pos.x, self.state.pos.y);
        let gamma = self.params.gamma_launch_deg.to_radians().clamp(0.05, 0.45);
        let v = self
            .params
            .v_launch
            .max(1.15 * self.params.v_stall.max(8.0));
        self.state.pos.z = -(h_g + 1.6);
        self.state.vel = V3::new(v * gamma.cos(), 0.0, -v * gamma.sin());
        self.state.q = Quat::from_euler(0.0, gamma, 0.0);
        self.state.w = V3::ZERO;
        self.phase = VtolPhase::Cruise;
        self.status = FlightStatus::Airborne;
        self.input.throttle = 1.0;
        for (k, r) in self.params.rotors.iter().enumerate() {
            if !r.lift && !self.motor_failed[k] {
                self.motor_n[k] = 1.0;
            }
        }
        self.update_telemetry();
    }

    pub fn trigger_gust(&mut self) {
        self.wind.trigger_gust();
    }

    pub fn is_crashed(&self) -> bool {
        matches!(self.status, FlightStatus::Crashed(_))
    }

    pub fn motor_failed(&self, k: usize) -> bool {
        self.motor_failed.get(k).copied().unwrap_or(false)
    }

    /// Simulates a motor/ESC failure on rotor `k`.
    pub fn fail_motor(&mut self, k: usize) {
        if k < self.motor_failed.len() && !self.motor_failed[k] {
            self.motor_failed[k] = true;
            self.fail_time.get_or_insert(self.t);
        }
    }

    /// Drops the payload: mass and CG change instantly.
    pub fn drop_payload(&mut self) {
        if self.payload_dropped || self.params.payload_mass <= 0.0 {
            return;
        }
        self.payload_dropped = true;
        let mp = self.params.payload_mass;
        let m_old = self.mass;
        let m_new = (m_old - mp).max(0.2 * self.params.mass);
        self.cg_offset = (self.cg_offset * m_old - self.params.payload_pos * mp) / m_new;
        self.inertia = self.inertia.scaled(m_new / m_old);
        self.mass = m_new;
    }

    /// Adds `frac` of the design mass at the current CG (e.g. a heavier payload). A point
    /// mass at the CG has no moment arm, so the inertia about the CG is unchanged.
    pub fn add_mass(&mut self, frac: f64) {
        let dm = self.params.mass * frac.clamp(0.0, 1.0);
        if dm <= 0.0 {
            return;
        }
        self.mass += dm;
        self.extra_mass += dm;
    }

    /// Starts a forward transition (VTOL in hover) or a back transition (VTOL in cruise).
    pub fn toggle_transition(&mut self) {
        if self.params.wing.is_none() || self.params.lift_rotor_count() == 0 {
            return;
        }
        self.phase = match self.phase {
            VtolPhase::Hover | VtolPhase::BackTransition => VtolPhase::Transition,
            VtolPhase::Transition | VtolPhase::Cruise => VtolPhase::BackTransition,
        };
        self.phase_timer = 0.0;
        self.transition_aborted = false;
    }

    pub fn rho(&self) -> f64 {
        self.atmosphere().rho
    }

    /// Open-circuit pack voltage at the current state of charge [V] (the OCV curve of the
    /// cell chemistry, [`crate::physics::battery`]).
    pub fn open_circuit_voltage(&self) -> f64 {
        self.params.battery.pack.ocv(self.soc())
    }

    /// State of charge at which the open-circuit voltage equals the nominal pack voltage (the
    /// voltage the design calculations use for the operating point).
    pub fn soc_nominal_voltage(&self) -> f64 {
        self.params.battery.pack.nominal_soc()
    }

    /// Loaded bus voltage [V]: open-circuit voltage minus the sag over the pack resistance at
    /// the last step's current.
    fn bus_voltage(&self) -> f64 {
        let v_oc = self.open_circuit_voltage();
        (v_oc - self.i_batt * self.params.battery.r_ohm).max(0.5 * v_oc)
    }

    /// Available static full-throttle thrust of the lift rotors (or the propeller) relative to
    /// the design value: changes with battery voltage and air density.
    fn thrust_availability(&self) -> f64 {
        if self.soc() <= 0.0 {
            return 0.0;
        }
        let Some(r) = self
            .params
            .rotors
            .iter()
            .find(|r| r.lift)
            .or(self.params.rotors.first())
        else {
            return 1.0;
        };
        let (t, _) = r
            .drive
            .static_full_thrust(self.rho(), self.bus_voltage(), r.drive.n_ref);
        (t / r.t_max.max(1e-9)).clamp(0.0, 3.0)
    }

    pub fn soc(&self) -> f64 {
        (1.0 - self.charge_used_ah / self.params.battery.pack.capacity_ah.max(1e-9)).clamp(0.0, 1.0)
    }

    /// Loaded battery (bus) voltage [V].
    pub fn battery_voltage(&self) -> f64 {
        self.bus_voltage()
    }

    fn known_failed(&self) -> Vec<bool> {
        let detected = self
            .fail_time
            .is_some_and(|t0| self.t - t0 >= FAILSAFE_DELAY);
        if detected {
            self.motor_failed.clone()
        } else {
            vec![false; self.motor_failed.len()]
        }
    }

    /// One fixed physics step with autopilot. Does nothing after a crash.
    pub fn step(&mut self) {
        if self.is_crashed() {
            return;
        }
        let tel = self.telemetry;
        // Fail-safe engages once the failure is detected (stabilised mode only).
        let detected = self
            .fail_time
            .is_some_and(|t0| self.t - t0 >= FAILSAFE_DELAY)
            && self.mode == ControlMode::Stabilized;
        let vtol = self.params.wing.is_some() && self.params.lift_rotor_count() > 0;
        if detected && !self.failsafe {
            self.failsafe = true;
            // VTOL: an interrupted transition goes back to hover. In hover the lift rotors
            // already fly (the fail-safe descends straight away); in cruise a dead lift motor
            // is tolerated (the fail-safe is masked below) until the back transition, where
            // the re-allocation over the remaining motors takes over.
            if vtol && self.phase == VtolPhase::Transition {
                self.phase = VtolPhase::BackTransition;
                self.phase_timer = 0.0;
            }
        }
        if detected && vtol && matches!(self.phase, VtolPhase::Transition | VtolPhase::Cruise) {
            // A dead pusher means hover and land.
            let pusher_dead = self
                .params
                .rotors
                .iter()
                .zip(&self.motor_failed)
                .any(|(r, &f)| f && !r.lift);
            if pusher_dead {
                self.phase = VtolPhase::BackTransition;
                self.phase_timer = 0.0;
            }
        }
        self.update_vtol_phase(&tel);
        let known = self.known_failed();
        let (phi, theta, psi) = self.state.q.to_euler();
        let ctx = CtrlContext {
            params: &self.params,
            mass: self.mass,
            inertia: self.inertia,
            euler: (phi, theta, psi),
            rates: self.state.w,
            airspeed: tel.airspeed,
            alpha: tel.alpha,
            beta: tel.beta,
            vz_up: tel.vz_up,
            agl: tel.agl,
            on_ground: self.status == FlightStatus::OnGround,
            rho: self.rho(),
            k_avail: self.thrust_availability(),
            input: self.input,
            mode: self.mode,
            phase: self.phase,
            failsafe: self.failsafe && !(vtol && self.phase == VtolPhase::Cruise),
            known_failed: &known,
            trim_elevator: self.trim_elevator,
        };
        let cmd = self.autopilot.compute(&ctx, DT);
        self.physics_step(&cmd);
        self.last_cmd = cmd;
    }

    /// One physics step with all motors commanded off and surfaces centred (tests, settling).
    pub fn step_passive(&mut self) {
        let cmd = Actuators {
            rotor: vec![0.0; self.params.rotors.len()],
            surfaces: Surfaces::default(),
        };
        self.physics_step(&cmd);
    }

    fn update_vtol_phase(&mut self, tel: &Telemetry) {
        if self.params.wing.is_none() || self.params.lift_rotor_count() == 0 {
            return;
        }
        self.phase_timer += DT;
        let vs = self.params.v_stall.max(3.0);
        let v_trans = (1.3 * vs).max(0.75 * self.params.v_cruise);
        match self.phase {
            VtolPhase::Transition => {
                if tel.airspeed >= v_trans {
                    self.phase = VtolPhase::Cruise;
                    self.phase_timer = 0.0;
                    if self.trim_throttle <= 0.0 {
                        self.trim_throttle = 0.6;
                    }
                    self.input.throttle = self.trim_throttle.max(0.45);
                } else if self.phase_timer > 30.0 {
                    self.phase = VtolPhase::BackTransition;
                    self.phase_timer = 0.0;
                    self.transition_aborted = true;
                }
            }
            VtolPhase::BackTransition => {
                if tel.airspeed < 3.0 || self.phase_timer > 30.0 {
                    self.phase = VtolPhase::Hover;
                    self.phase_timer = 0.0;
                    self.input.throttle = 0.5;
                }
            }
            VtolPhase::Cruise => {
                // Stall protection: hand back to the lift rotors.
                if self.mode == ControlMode::Stabilized
                    && self.status == FlightStatus::Airborne
                    && tel.airspeed < 1.0 * vs
                    && self.phase_timer > 2.0
                {
                    self.phase = VtolPhase::BackTransition;
                    self.phase_timer = 0.0;
                }
            }
            VtolPhase::Hover => {}
        }
    }

    /// Integrates one step with the given actuator commands (no autopilot).
    fn physics_step(&mut self, cmd: &Actuators) {
        let dt = DT;
        // Actuators: servo rate limit and motor lag (exact first-order update).
        let target = cmd.surfaces.clamped();
        let rate = |cur: f64, tgt: f64| cur + (tgt - cur).clamp(-SERVO_RATE * dt, SERVO_RATE * dt);
        self.surfaces = Surfaces {
            elevator: rate(self.surfaces.elevator, target.elevator),
            aileron: rate(self.surfaces.aileron, target.aileron),
            rudder: rate(self.surfaces.rudder, target.rudder),
        };
        // Motors: the steady rotor speed for the commanded throttle at the current airspeed,
        // air density and bus voltage, followed with the spin-up lag.
        let rho = self.rho();
        let v_bus = self.bus_voltage();
        let empty = self.soc() <= 0.0;
        let v_air_b = self.air_velocity_body(&self.state);
        for (k, r) in self.params.rotors.iter().enumerate() {
            let u = cmd.rotor.get(k).copied().unwrap_or(0.0);
            let u = if u.is_finite() {
                u.clamp(0.0, 1.0)
            } else {
                0.0
            };
            let duty = if self.motor_failed[k] || empty {
                0.0
            } else {
                u
            };
            self.duty[k] = duty;
            let (v_ax, v_ip) = self.rotor_inflow(r, v_air_b);
            let n_ref = r.drive.n_ref;
            let n_ss = if duty > 0.0 {
                r.drive
                    .steady_rps(duty * v_bus, v_ax, v_ip, rho, self.motor_n[k] * n_ref)
            } else {
                0.0
            };
            let a = 1.0 - (-dt / r.tau).exp();
            self.motor_n[k] += (n_ss / n_ref - self.motor_n[k]) * a;
        }
        self.update_windings(dt);
        let airspeed = self.telemetry.airspeed;
        self.wind.update(dt, airspeed);

        let s0 = self.state;
        let f1 = self.forces(&s0);
        let k1 = self.deriv(&s0, &f1);
        let s2 = s0.advanced(&k1, 0.5 * dt);
        let k2 = self.deriv(&s2, &self.forces(&s2));
        let s3 = s0.advanced(&k2, 0.5 * dt);
        let k3 = self.deriv(&s3, &self.forces(&s3));
        let s4 = s0.advanced(&k3, dt);
        let k4 = self.deriv(&s4, &self.forces(&s4));
        let comb = |a: V3, b: V3, c: V3, d: V3| (a + (b + c) * 2.0 + d) * (dt / 6.0);
        let mut next = RigidState {
            pos: s0.pos + comb(k1.dpos, k2.dpos, k3.dpos, k4.dpos),
            vel: s0.vel + comb(k1.dvel, k2.dvel, k3.dvel, k4.dvel),
            q: s0
                .q
                .add_scaled(k1.dq, dt / 6.0)
                .add_scaled(k2.dq, dt / 3.0)
                .add_scaled(k3.dq, dt / 3.0)
                .add_scaled(k4.dq, dt / 6.0)
                .normalized(),
            w: s0.w + comb(k1.dw, k2.dw, k3.dw, k4.dw),
        };
        next.vel = next.vel.clamp_norm(MAX_SPEED);
        next.w = next.w.clamp_norm(MAX_RATE);
        if !next.is_finite() {
            self.status = FlightStatus::Crashed(CrashReason::Numerical);
            self.update_telemetry();
            return;
        }
        // Battery: charge and energy drawn from the cells over the step.
        self.energy_used_wh += f1.power.max(0.0) * dt / 3600.0;
        self.charge_used_ah += f1.current.max(0.0) * dt / 3600.0;
        self.i_batt = f1.current.max(0.0);
        self.record_forces(&s0, &f1);
        self.state = next;
        self.t += dt;
        let was_on_ground = self.status == FlightStatus::OnGround;
        self.update_ground_status(&s0);
        if was_on_ground
            && self.status == FlightStatus::Airborne
            && self.takeoff_roll.is_none()
            && self.start == StartPosition::Ground
            && self.params.takeoff == TakeoffMode::Runway
            && self.params.wing.is_some()
            && self.t > 0.5
        {
            let d = (self.state.pos.x - self.spawn.0).hypot(self.state.pos.y - self.spawn.1);
            self.takeoff_roll = Some(d);
        }
        self.update_telemetry();
    }

    /// Stores the force-derived telemetry (load factor, CL, stall, electrical power, thrust).
    fn record_forces(&mut self, s: &RigidState, f: &Forces) {
        let load =
            (f.f_world - V3::new(0.0, 0.0, self.mass * G * self.grav())) * (1.0 / (self.mass * G));
        self.telemetry.load_factor = -s.q.rotate_inv(load).z;
        self.telemetry.cl = f.aero.cl;
        self.telemetry.stall = f.aero.stall;
        self.telemetry.power = f.power;
        self.telemetry.current = f.current;
        self.telemetry.thrust = f.thrust;
    }

    /// Air-relative velocity in body axes [m/s] (including wind, gust and turbulence).
    fn air_velocity_body(&self, s: &RigidState) -> V3 {
        let agl = -s.pos.z - self.env.ground_height(s.pos.x, s.pos.y);
        s.q.rotate_inv(s.vel - self.wind.velocity(agl))
    }

    /// Axial (along the thrust axis, positive into the rotor's thrust direction) and in-plane
    /// airspeed through a rotor disk [m/s].
    fn rotor_inflow(&self, r: &super::vehicle::Rotor, v_air_b: V3) -> (f64, f64) {
        if !self.cfg.aero {
            return (0.0, 0.0);
        }
        let v_ax = v_air_b.dot(r.axis);
        (v_ax, (v_air_b - r.axis * v_ax).norm())
    }

    fn grav(&self) -> f64 {
        if self.cfg.gravity { 1.0 } else { 0.0 }
    }

    fn deriv(&self, s: &RigidState, f: &Forces) -> Deriv {
        let i = &self.inertia;
        let gyro = s.w.cross(i.apply(s.w));
        Deriv {
            dpos: s.vel,
            dvel: f.f_world / self.mass,
            dq: s.q.derivative(s.w),
            dw: i.solve(f.m_body - gyro),
        }
    }

    fn contact_stiffness(&self) -> (f64, f64) {
        // Load-bearing contacts: the wheels when there are any (belly skids above them carry
        // nothing and would make the gear springs too soft), otherwise skids.
        let wheels = self
            .params
            .contacts
            .iter()
            .filter(|c| matches!(c.kind, ContactKind::Wheel { .. }))
            .count();
        let n_support = if wheels > 0 {
            wheels
        } else {
            self.params
                .contacts
                .iter()
                .filter(|c| !matches!(c.kind, ContactKind::Structure))
                .count()
        }
        .max(3) as f64;
        let k = self.mass * G / (GEAR_DEFLECTION * n_support);
        let c = 2.0 * 0.6 * (k * self.mass / n_support).sqrt();
        (k, c)
    }

    fn forces(&self, s: &RigidState) -> Forces {
        let p = &self.params;
        let q = s.q;
        let h_ground = self.env.ground_height(s.pos.x, s.pos.y);
        let agl = -s.pos.z - h_ground;
        let rho = self.atmosphere_at(s.pos.z).rho;
        let wind = self.wind.velocity(agl);
        let v_air_b = q.rotate_inv(s.vel - wind);
        let mut f_b = V3::ZERO;
        let mut m_b = V3::ZERO;
        let lever = -self.cg_offset;
        let mut aero_out = AeroOut::default();

        if self.cfg.aero {
            if let Some(wa) = p.wing.as_ref() {
                let mixed = self.surfaces.mixed(wa.mixing);
                aero_out = aero::wing_forces(wa, v_air_b, s.w, mixed, rho);
                f_b += aero_out.force;
                m_b += aero_out.moment + lever.cross(aero_out.force);
            }
            if p.drag_area != V3::ZERO {
                let vmag = v_air_b.norm();
                let d = v_air_b.mul_elem(p.drag_area) * (-0.5 * rho * vmag);
                f_b += d;
            }
        }

        // Rotors: thrust, torque and electrical power from the motor / propeller model at the
        // current rotor speed, axial and in-plane airspeed and air density.
        let mut p_bus = 0.0;
        let mut thrust = 0.0;
        for (k, r) in p.rotors.iter().enumerate() {
            let n = self.motor_n[k] * r.drive.n_ref;
            if self.motor_n[k] <= 1e-4 {
                continue;
            }
            let (v_ax, v_ip) = self.rotor_inflow(r, v_air_b);
            let l = r.drive.loads(v_ax, v_ip, n, rho);
            let t = l.thrust;
            thrust += t;
            let mut f = r.axis * t;
            if self.cfg.aero {
                // In-plane (H) force of an edgewise rotor, scaled by the tip speed.
                let v_in = v_air_b - r.axis * v_ax;
                let v_tip = std::f64::consts::PI * n * r.diameter;
                f += v_in * (-t / v_tip.max(1.0));
            }
            let arm = r.pos - self.cg_offset;
            f_b += f;
            m_b += arm.cross(f);
            // Yaw reaction of lift rotors (the forward prop's roll torque is neglected).
            if r.lift {
                m_b += V3::new(0.0, 0.0, r.spin * l.torque);
            }
            p_bus += l.p_bus;
        }
        // VTOL: the lift motors' standby current is drawn while any lift rotor runs.
        let standby_lift = if p.battery.p_standby_lift != 0.0
            && p.rotors
                .iter()
                .zip(&self.motor_n)
                .any(|(r, n)| r.lift && *n > 1e-4)
        {
            p.battery.p_standby_lift
        } else {
            0.0
        };
        // Battery: hotel load on the bus; the cells deliver the open-circuit voltage times the
        // current (so the heat in the pack resistance is counted, as in the propcurves times).
        let (power, current) = if self.soc() > 0.0 {
            let v_bus = self.bus_voltage();
            let i = (p_bus + p.battery.p_hotel + standby_lift) / v_bus.max(0.1);
            (self.open_circuit_voltage() * i, i)
        } else {
            (0.0, 0.0)
        };

        // Gravity (world) and ground contact.
        let mut f_w = q.rotate(f_b) + V3::new(0.0, 0.0, self.mass * G * self.grav());
        if self.cfg.ground {
            let (kc, cc) = self.contact_stiffness();
            let fwd_b = |steer: f64| V3::new(steer.cos(), steer.sin(), 0.0);
            for c in &p.contacts {
                let r_b = c.pos - self.cg_offset;
                let r_w = q.rotate(r_b);
                let pt_w = s.pos + r_w;
                let h_g = self.env.ground_height(pt_w.x, pt_w.y);
                let pz = pt_w.z + h_g;
                if pz <= 0.0 {
                    continue;
                }
                let n_up = self.env.ground_normal_ned(pt_w.x, pt_w.y);
                let pen_n = pz * (-n_up.z).max(0.2);
                let v_pt = s.vel + q.rotate(s.w.cross(r_b));
                let v_into = -v_pt.dot(n_up);
                let normal = (kc * pen_n + cc * v_into).max(0.0);
                let vt = v_pt - n_up * v_pt.dot(n_up);
                let fric = match c.kind {
                    ContactKind::Wheel { steer } => {
                        let yaw_cmd = if p.wing.as_ref().is_some_and(|w| w.cn_dr > 1e-4) {
                            self.surfaces.rudder
                        } else {
                            self.input.yaw.clamp(-1.0, 1.0)
                        };
                        let st = if steer { yaw_cmd * 0.35 } else { 0.0 };
                        let fw3 = q.rotate(fwd_b(st));
                        let fw = (fw3 - n_up * fw3.dot(n_up)).normalized_or(V3::new(1.0, 0.0, 0.0));
                        let lat = n_up.cross(fw).normalized_or(V3::new(0.0, 1.0, 0.0));
                        let (vl, vs) = (vt.dot(fw), vt.dot(lat));
                        let mu_roll = self.env.rolling_mu(pt_w.x, pt_w.y)
                            + self.brakes.clamp(0.0, 1.0) * 0.45;
                        fw * (-mu_roll * normal * (vl / 0.2).tanh())
                            + lat * (-0.75 * normal * (vs / 0.15).tanh())
                    }
                    ContactKind::Skid | ContactKind::Structure => {
                        let mu = if p.lift_rotor_count() == 0 && c.kind == ContactKind::Skid {
                            0.3
                        } else {
                            0.5
                        };
                        let sp = vt.norm();
                        if sp > 1e-9 {
                            vt * (-mu * normal * (sp / 0.1).tanh() / sp)
                        } else {
                            V3::ZERO
                        }
                    }
                };
                let fc = n_up * normal + fric;
                f_w += fc;
                m_b += r_b.cross(q.rotate_inv(fc));
            }
        }
        Forces {
            f_world: f_w,
            m_body: m_b,
            power,
            current,
            thrust,
            aero: aero_out,
        }
    }

    fn update_ground_status(&mut self, before: &RigidState) {
        if !self.cfg.ground {
            self.status = FlightStatus::Airborne;
            return;
        }
        let s = self.state;
        let mut touching = false;
        let mut crash: Option<CrashReason> = None;
        for c in &self.params.contacts {
            let r_b = c.pos - self.cg_offset;
            let pt_w = s.pos + s.q.rotate(r_b);
            if self.env.building_hit(pt_w.x, pt_w.y, -pt_w.z).is_some() {
                crash = Some(CrashReason::Building);
                break;
            }
            let h_g = self.env.ground_height(pt_w.x, pt_w.y);
            let pz = pt_w.z + h_g;
            if pz <= 0.0 {
                continue;
            }
            let before_pt = before.pos + before.q.rotate(r_b);
            let was_in = before_pt.z + self.env.ground_height(before_pt.x, before_pt.y) > 0.0;
            let n_up = self.env.ground_normal_ned(pt_w.x, pt_w.y);
            let v_pt = before.vel + before.q.rotate(before.w.cross(r_b));
            let v_into = -v_pt.dot(n_up);
            let v_tan = (v_pt + n_up * v_into).norm();
            let mountain_hit = self.env == EnvironmentKind::Mountains && h_g > 1.0;
            match c.kind {
                ContactKind::Wheel { .. } | ContactKind::Skid => {
                    touching = true;
                    if !was_in && v_into > self.params.crash_sink {
                        crash = Some(if mountain_hit {
                            CrashReason::Terrain
                        } else {
                            CrashReason::HardLanding
                        });
                    }
                }
                ContactKind::Structure => {
                    let hard = v_into > 0.8 * self.params.crash_sink || v_tan > 6.0;
                    let spinning_rotor = self
                        .params
                        .rotors
                        .iter()
                        .enumerate()
                        .any(|(k, r)| (r.pos - c.pos).norm() < 1e-6 && self.motor_n[k] > 0.3);
                    if mountain_hit && hard && !was_in {
                        crash = Some(CrashReason::Terrain);
                    } else if spinning_rotor {
                        crash = Some(CrashReason::PropStrike);
                    } else if hard && !was_in {
                        crash = Some(CrashReason::Structure);
                    }
                    touching = true;
                }
            }
        }
        if crash.is_none() && self.env.building_hit(s.pos.x, s.pos.y, -s.pos.z).is_some() {
            crash = Some(CrashReason::Building);
        }
        let h_cg = self.env.ground_height(s.pos.x, s.pos.y);
        if crash.is_none() && s.pos.z + h_cg > 0.05 {
            touching = true;
            let was_in_cg =
                before.pos.z + self.env.ground_height(before.pos.x, before.pos.y) > 0.05;
            if !was_in_cg && before.vel.norm() > 4.0 {
                crash = Some(if self.env == EnvironmentKind::Mountains && h_cg > 1.0 {
                    CrashReason::Terrain
                } else {
                    CrashReason::Structure
                });
            }
        }
        if touching {
            // Upside down on the ground.
            let up_b = s.q.rotate(V3::new(0.0, 0.0, -1.0));
            if up_b.z > 0.3 {
                crash.get_or_insert(CrashReason::Overturned);
            }
        }
        if self.telemetry.load_factor.abs() > 20.0 {
            crash = Some(CrashReason::Overload);
        }
        self.status = match crash {
            Some(r) => FlightStatus::Crashed(r),
            None if touching => FlightStatus::OnGround,
            None => FlightStatus::Airborne,
        };
    }

    pub fn update_telemetry(&mut self) {
        let s = self.state;
        let agl = -s.pos.z - self.env.ground_height(s.pos.x, s.pos.y);
        let wind = self.wind.velocity(agl);
        let v_air_b = s.q.rotate_inv(s.vel - wind);
        let airspeed = v_air_b.norm();
        let (roll, pitch, heading) = s.q.to_euler();
        let (alpha, beta) = if airspeed > 0.5 {
            (
                v_air_b.z.atan2(v_air_b.x),
                (v_air_b.y / airspeed).clamp(-1.0, 1.0).asin(),
            )
        } else {
            (0.0, 0.0)
        };
        let n = self.motor_n.len().max(1) as f64;
        let soc = self.soc();
        let winding_max = self.max_winding_c();
        let v = self.battery_voltage();
        let atmo = self.atmosphere();
        let gust = self.wind.gust_active();
        let running: Vec<usize> = (0..self.motor_n.len())
            .filter(|&k| self.duty[k] > 0.0 && self.motor_n[k] > 1e-3)
            .collect();
        let n_run = running.len().max(1) as f64;
        let duty_avg = running.iter().map(|&k| self.duty[k]).sum::<f64>() / n_run;
        let rpm_avg = running
            .iter()
            .map(|&k| self.motor_n[k] * self.params.rotors[k].drive.n_ref * 60.0)
            .sum::<f64>()
            / n_run;
        let t = &mut self.telemetry;
        t.pressure = atmo.p;
        t.temperature = atmo.t;
        t.rho = atmo.rho;
        t.density_altitude = density_altitude(atmo.rho);
        t.gust = gust;
        t.duty_avg = duty_avg;
        t.rpm_avg = rpm_avg;
        t.t = self.t;
        t.airspeed = airspeed;
        t.groundspeed = V3::new(s.vel.x, s.vel.y, 0.0).norm();
        t.agl = agl;
        t.vz_up = -s.vel.z;
        t.roll = roll;
        t.pitch = pitch;
        t.heading = heading;
        t.alpha = alpha;
        t.beta = beta;
        t.wind = wind;
        t.energy_used_wh = self.energy_used_wh;
        t.winding_c = winding_max;
        t.motor_avg = self.motor_n.iter().sum::<f64>() / n;
        t.soc = soc;
        t.voltage = v;
    }

    /// Finds elevator, throttle and angle of attack for level flight at airspeed `v` and sets
    /// the state accordingly (fixed wing / VTOL cruise, heading north, flying with the local
    /// wind). Returns false if no trim was found.
    pub fn trim_level(&mut self, v: f64) -> bool {
        let Some(wa) = self.params.wing.clone() else {
            return false;
        };
        let pos = self.state.pos;
        let fwd: Vec<usize> = (0..self.params.rotors.len())
            .filter(|&k| !self.params.rotors[k].lift)
            .collect();
        let saved_cfg = self.cfg;
        self.cfg.ground = false;
        // Aerodynamic trim is solved in still air; the wind is added to the inertial
        // velocity afterwards so the airspeed is `v` with no sideslip.
        let saved_wind = std::mem::replace(&mut self.wind, Wind::new(WindConfig::default(), 0));
        let residual = |sim: &mut Sim, x: [f64; 3]| -> [f64; 3] {
            let (alpha, de, n) = (x[0], x[1], x[2]);
            sim.state = RigidState {
                pos,
                vel: V3::new(v, 0.0, 0.0),
                q: Quat::from_euler(0.0, alpha, 0.0),
                w: V3::ZERO,
            };
            sim.surfaces = Surfaces {
                elevator: de,
                ..Default::default()
            };
            for (k, m) in sim.motor_n.iter_mut().enumerate() {
                *m = if fwd.contains(&k) {
                    n.clamp(0.0, TRIM_N_MAX)
                } else {
                    0.0
                };
            }
            let f = sim.forces(&sim.state);
            let fb = sim.state.q.rotate_inv(f.f_world);
            [
                fb.x / (sim.mass * G),
                fb.z / (sim.mass * G),
                f.m_body.y / (sim.mass * G * wa.mac),
            ]
        };
        let mut x = [wa.alpha_w_trim - wa.i_w, 0.0, 0.85];
        let mut ok = false;
        for _ in 0..40 {
            let r = residual(self, x);
            if r.iter().map(|v| v.abs()).fold(0.0, f64::max) < 1e-7 {
                ok = true;
                break;
            }
            let mut j = [[0.0; 3]; 3];
            for c in 0..3 {
                let mut xp = x;
                let h = 1e-5;
                xp[c] += h;
                let rp = residual(self, xp);
                for row in 0..3 {
                    j[row][c] = (rp[row] - r[row]) / h;
                }
            }
            let Some(dx) = solve3(j, r) else {
                // Flat Jacobian (e.g. prop beyond its zero-thrust speed): more throttle.
                x[2] = (x[2] + 0.1).min(TRIM_N_MAX);
                continue;
            };
            for c in 0..3 {
                x[c] -= dx[c].clamp(-0.2, 0.2);
            }
            x[1] = x[1].clamp(-1.0, 1.0);
            x[2] = x[2].clamp(0.0, TRIM_N_MAX);
        }
        self.cfg = saved_cfg;
        self.wind = saved_wind;
        let (alpha, de, n) = (x[0], x[1], x[2]);
        self.state = RigidState {
            pos,
            vel: V3::new(v, 0.0, 0.0) + self.wind.velocity(-pos.z),
            q: Quat::from_euler(0.0, alpha, 0.0),
            w: V3::ZERO,
        };
        self.surfaces = Surfaces {
            elevator: de,
            ..Default::default()
        };
        // Throttle (ESC duty) that holds the trimmed rotor speed at this airspeed and density,
        // on the bus voltage sagged by the trimmed current.
        let rho = self.rho();
        for (k, m) in self.motor_n.iter_mut().enumerate() {
            *m = if fwd.contains(&k) { n } else { 0.0 };
        }
        for _ in 0..3 {
            let s = self.state;
            self.i_batt = self.forces(&s).current;
        }
        let v_bus = self.bus_voltage();
        let v_air_b = self.state.q.rotate_inv(V3::new(v, 0.0, 0.0));
        let mut duty = 0.0_f64;
        for &k in &fwd {
            let r = &self.params.rotors[k];
            let v_ax = v_air_b.dot(r.axis);
            let v_ip = (v_air_b - r.axis * v_ax).norm();
            let d = r
                .drive
                .duty_for_rps(n * r.drive.n_ref, v_ax, v_ip, rho, v_bus);
            self.duty[k] = d;
            duty = duty.max(d);
        }
        self.trim_elevator = de;
        self.trim_throttle = duty;
        ok
    }
}

fn solve3(a: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let det = |m: [[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    let d = det(a);
    if !(d.abs() > 1e-14 && d.is_finite()) {
        return None;
    }
    let mut out = [0.0; 3];
    for (c, o) in out.iter_mut().enumerate() {
        let mut m = a;
        for r in 0..3 {
            m[r][c] = b[r];
        }
        *o = det(m) / d;
    }
    Some(out)
}
