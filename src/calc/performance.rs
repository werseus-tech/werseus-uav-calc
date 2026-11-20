// SPDX-License-Identifier: AGPL-3.0-or-later
//! Elektrikli uçak havada kalma süresi ve menzil. Spec Bölüm 6.
use super::aero::{cd_total, cl_for};

#[derive(Clone, Debug)]
pub struct PerfIn {
    /// Battery pack model. With a pack the usable energy follows the open-circuit voltage
    /// curve of the cell chemistry over the depth of discharge and the time at a power
    /// includes the resistive loss in the pack ([`crate::physics::battery`]); without one
    /// the usable energy is the nominal `e_pack_wh * dod` (the old constant-voltage model).
    pub pack: Option<crate::physics::battery::PackModel>,
    pub e_pack_wh: f64,
    pub dod: f64,
    pub eta_esc: f64,
    pub eta_mot: f64,
    pub eta_prop: f64,
    /// Sabit (otel) yük: aviyonik + faydalı yük [W].
    pub p_hotel: f64,
    pub cd0: f64,
    pub k: f64,
    pub rho: f64,
    pub ws: f64,
    pub w: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct PerfPoint {
    pub v: f64,
    pub cl: f64,
    pub ld: f64,
    pub p_aero: f64,
    pub p_prop_elec: f64,
    pub p_total: f64,
    pub endurance_s: f64,
    pub range_m: f64,
}

impl PerfPoint {
    pub fn endurance_min(&self) -> f64 {
        self.endurance_s / 60.0
    }
    pub fn endurance_h(&self) -> f64 {
        self.endurance_s / 3600.0
    }
    pub fn range_km(&self) -> f64 {
        self.range_m / 1000.0
    }
}

pub fn eta_pt(i: &PerfIn) -> f64 {
    i.eta_esc * i.eta_mot * i.eta_prop
}

/// Usable open-circuit energy [J]: with a pack model the OCV curve integrated over the top
/// `dod` of the charge, otherwise the nominal `e_pack_wh * dod`.
pub fn e_usable_j(i: &PerfIn) -> f64 {
    match &i.pack {
        Some(pk) => pk.usable_ocv_wh(i.dod) * 3600.0,
        None => i.e_pack_wh * i.dod * 3600.0,
    }
}

/// Time [s] the battery can hold the constant total electrical power `p_total` [W]: with a
/// pack model the constant-power discharge over the OCV curve with the pack resistance,
/// otherwise usable energy over power.
pub fn endurance_s(i: &PerfIn, p_total: f64) -> f64 {
    match &i.pack {
        Some(pk) => pk.constant_power_hours(p_total, i.dod) * 3600.0,
        None => e_usable_j(i) / p_total,
    }
}

pub fn at_speed(v: f64, i: &PerfIn) -> PerfPoint {
    let cl = cl_for(i.ws, i.rho, v);
    let cd = cd_total(i.cd0, i.k, cl);
    let ld = cl / cd;
    let p_aero = i.w * v / ld;
    let p_prop_elec = p_aero / eta_pt(i);
    let p_total = p_prop_elec + i.p_hotel;
    let endurance_s = endurance_s(i, p_total);
    PerfPoint {
        v,
        cl,
        ld,
        p_aero,
        p_prop_elec,
        p_total,
        endurance_s,
        range_m: v * endurance_s,
    }
}

/// Kapalı form menzil (spec 6.2); `at_speed().range_m` ile aynı olmalıdır.
pub fn range_closed(v: f64, i: &PerfIn) -> f64 {
    let p = at_speed(v, i);
    // Energy actually delivered at this power (equals `e_usable_j` without a pack model).
    let e_del = p.endurance_s * p.p_total;
    (e_del / i.w) * p.ld * eta_pt(i) / (1.0 + i.p_hotel / p.p_prop_elec)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn near(a: f64, b: f64, tol: f64) {
        assert!(((a - b) / b).abs() < tol, "{a} vs {b}");
    }
    #[test]
    fn spec_endurance() {
        let i = PerfIn {
            pack: None,
            e_pack_wh: 121.0,
            dod: 0.8,
            eta_esc: 0.95,
            eta_mot: 0.85,
            eta_prop: 0.74,
            p_hotel: 14.0,
            cd0: 0.02678,
            k: 0.04878,
            rho: 1.16727,
            ws: 61.3,
            w: 19.6133,
        };
        near(eta_pt(&i), 0.598, 0.01);
        near(e_usable_j(&i), 3.48e5, 0.01);
        let p = at_speed(18.0, &i);
        near(p.p_aero, 34.7, 0.01);
        near(p.p_prop_elec, 58.1, 0.01);
        near(p.p_total, 72.1, 0.01);
        near(p.endurance_s, 4830.0, 0.01);
        near(p.endurance_h(), 1.34, 0.01);
        near(p.range_km(), 86.9, 0.01);
        near(range_closed(18.0, &i), p.range_m, 1e-9);
    }

    #[test]
    fn pack_model_endurance_is_the_constant_power_discharge() {
        use crate::library::Chemistry;
        use crate::physics::battery::PackModel;
        let base = PerfIn {
            pack: None,
            e_pack_wh: 121.0,
            dod: 0.8,
            eta_esc: 0.95,
            eta_mot: 0.85,
            eta_prop: 0.74,
            p_hotel: 14.0,
            cd0: 0.02678,
            k: 0.04878,
            rho: 1.16727,
            ws: 61.3,
            w: 19.6133,
        };
        // 3S2P of 3.6 V / 5.6 Ah cells is 121 Wh nominal.
        let pk = PackModel::new(Chemistry::LiIon, 3.0, 3.6, 11.2, 0.03);
        let with = PerfIn {
            pack: Some(pk),
            ..base.clone()
        };
        let p = at_speed(18.0, &with);
        let t_h = pk.constant_power_hours(p.p_total, 0.8);
        near(p.endurance_s, t_h * 3600.0, 1e-12);
        near(range_closed(18.0, &with), p.range_m, 1e-9);
        // The rested NMC curve over the top 80 % lies above the 3.6 V nominal: more usable
        // energy than the nominal model, the pack resistance takes a little back.
        assert!(e_usable_j(&with) > e_usable_j(&base));
        assert!(p.endurance_s > at_speed(18.0, &base).endurance_s);
        assert!(p.endurance_s < e_usable_j(&with) / p.p_total);
        // LiFePO4 at the same nominal energy: its curve sits close to its 3.2 V nominal.
        let lfp = PackModel::new(Chemistry::LiFePo4, 3.0, 3.2, 121.0 / 9.6, 0.03);
        let r = e_usable_j(&PerfIn {
            pack: Some(lfp),
            ..base.clone()
        }) / e_usable_j(&base);
        assert!((1.0..1.06).contains(&r), "{r}");
    }
}
