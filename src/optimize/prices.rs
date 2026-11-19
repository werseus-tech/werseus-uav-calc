// SPDX-License-Identifier: AGPL-3.0-or-later
//! Rough component price table used by the optimizer's cost objective.
//!
//! These are **rough example estimates** in US dollars for hobby-grade parts bought in small
//! quantities, not quotes. Prices vary a lot by shop, brand and country, so every value can be
//! edited in the optimizer tab. The table only needs to rank designs sensibly: a bigger battery,
//! motor or wing costs more. The fixed items (flight controller, radio, fuselage) do not change
//! between candidates but make the total comparable with a budget.

/// Editable price table [USD].
#[derive(Clone, Debug, PartialEq)]
pub struct PriceTable {
    /// Battery cells, per watt-hour of nominal energy (a 15 Wh 21700 cell is about 4.5 USD).
    pub cell_usd_per_wh: f64,
    /// Per pack: nickel strip, balance lead, connector, wrap.
    pub pack_assembly_usd: f64,
    /// Per motor, fixed part.
    pub motor_base_usd: f64,
    /// Per motor, per watt of rated electrical power.
    pub motor_usd_per_w: f64,
    /// Per ESC, fixed part.
    pub esc_base_usd: f64,
    /// Per ESC, per amp of current rating.
    pub esc_usd_per_a: f64,
    /// Per propeller, per inch of diameter.
    pub prop_usd_per_in: f64,
    /// Wing material and covering, per square metre of wing area (fixed wing).
    pub wing_usd_per_m2: f64,
    /// Carbon spar tube, per metre (fixed wing).
    pub spar_usd_per_m: f64,
    /// Multirotor frame, per kilogram of frame mass.
    pub frame_usd_per_kg: f64,
    /// Flight controller, GPS, receiver and wiring (every vehicle).
    pub electronics_usd: f64,
    /// Fuselage, tail and servos (fixed wing only).
    pub fuselage_usd: f64,
}

impl Default for PriceTable {
    fn default() -> Self {
        PriceTable {
            cell_usd_per_wh: 0.30,
            pack_assembly_usd: 8.0,
            motor_base_usd: 12.0,
            motor_usd_per_w: 0.04,
            esc_base_usd: 6.0,
            esc_usd_per_a: 0.6,
            prop_usd_per_in: 0.8,
            wing_usd_per_m2: 60.0,
            spar_usd_per_m: 15.0,
            frame_usd_per_kg: 120.0,
            electronics_usd: 80.0,
            fuselage_usd: 40.0,
        }
    }
}

/// Quantities the price table is applied to (all per vehicle unless noted).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CostInputs {
    pub pack_wh: f64,
    pub n_motors: u32,
    /// Rated electrical power of one motor [W].
    pub motor_power_w: f64,
    /// Current rating of one ESC [A].
    pub esc_current_a: f64,
    pub prop_d_in: f64,
    pub wing_area_m2: f64,
    pub spar_len_m: f64,
    pub frame_mass_kg: f64,
    /// True for the fixed-wing types (fuselage item applies).
    pub fixed_wing: bool,
}

/// Cost split into the groups shown in the UI.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CostBreakdown {
    pub battery: f64,
    pub propulsion: f64,
    pub airframe: f64,
    pub fixed: f64,
    pub total: f64,
}

impl PriceTable {
    pub fn cost(&self, c: &CostInputs) -> CostBreakdown {
        let n = c.n_motors.max(1) as f64;
        let pos = |x: f64| if x.is_finite() { x.max(0.0) } else { 0.0 };
        let battery = pos(c.pack_wh) * self.cell_usd_per_wh + self.pack_assembly_usd;
        let propulsion = n
            * (self.motor_base_usd
                + self.motor_usd_per_w * pos(c.motor_power_w)
                + self.esc_base_usd
                + self.esc_usd_per_a * pos(c.esc_current_a)
                + self.prop_usd_per_in * pos(c.prop_d_in));
        let airframe = if c.fixed_wing {
            self.wing_usd_per_m2 * pos(c.wing_area_m2) + self.spar_usd_per_m * pos(c.spar_len_m)
        } else {
            self.frame_usd_per_kg * pos(c.frame_mass_kg)
        };
        let fixed = self.electronics_usd + if c.fixed_wing { self.fuselage_usd } else { 0.0 };
        CostBreakdown {
            battery,
            propulsion,
            airframe,
            fixed,
            total: battery + propulsion + airframe + fixed,
        }
    }
}
