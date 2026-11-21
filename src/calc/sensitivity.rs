// SPDX-License-Identifier: AGPL-3.0-or-later
//! Tek seferde bir girdi (OAT) duyarlılığı: her ana girdi ±%10 oynatılır, seçilen çıktının
//! değişimi ölçülür ve etkisi büyükten küçüğe sıralanır (tornado grafiği için).
//!
//! Yeni fizik yoktur: her nokta `calc::evaluate` ile hesaplanır. Saf ve deterministiktir;
//! arayüz yalnız kullanıcı istediğinde çalıştırır (her karede değil).
use crate::calc::custom_battery::{BatterySourceKind, CustomCellData};
use crate::calc::{Library, Model, evaluate};
use crate::project::{DroneType, Project};

/// Varsayılan oynatma oranı (±%10).
pub const DEFAULT_STEP: f64 = 0.10;

/// Duyarlılığı incelenen çıktı.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SensOutput {
    /// Havada kalma süresi [dk] (multirotorda askı süresi; şeritteki değerle aynı).
    Endurance,
    /// Askı (hover) süresi [dk] — multirotor ve VTOL.
    HoverTime,
    /// Tutunma kaybı hızı [m/s] — kanatlı türler.
    StallSpeed,
    /// En iyi menzil [km].
    Range,
}

impl SensOutput {
    pub const ALL: [SensOutput; 4] = [
        SensOutput::Endurance,
        SensOutput::HoverTime,
        SensOutput::StallSpeed,
        SensOutput::Range,
    ];

    /// Bu tür için anlamlı mı?
    pub fn applies(self, dt: DroneType) -> bool {
        match self {
            SensOutput::Endurance | SensOutput::Range => true,
            SensOutput::HoverTime => dt.is_multirotor(),
            SensOutput::StallSpeed => dt.has_wing(),
        }
    }

    /// Bu tür için seçilebilen çıktılar (multirotorda "havada kalma" askı süresiyle aynı
    /// olduğundan yalnız askı süresi listelenir).
    pub fn for_type(dt: DroneType) -> Vec<SensOutput> {
        Self::ALL
            .into_iter()
            .filter(|o| o.applies(dt))
            .filter(|o| !(dt == DroneType::Multirotor && *o == SensOutput::Endurance))
            .collect()
    }

    /// "Artması iyi mi?" (V_stall düşükse iyi; diğerleri yüksekse iyi).
    pub fn higher_is_better(self) -> bool {
        self != SensOutput::StallSpeed
    }

    pub fn unit(self) -> &'static str {
        match self {
            SensOutput::Endurance | SensOutput::HoverTime => "min",
            SensOutput::StallSpeed => "m/s",
            SensOutput::Range => "km",
        }
    }

    /// Modelden çıktının değeri.
    pub fn value(self, p: &Project, m: &Model) -> f64 {
        let mr = p.drone_type == DroneType::Multirotor;
        match self {
            SensOutput::Endurance => {
                if mr {
                    m.mr.hover_endurance_min
                } else {
                    m.perf_end.endurance_min()
                }
            }
            SensOutput::HoverTime => m.mr.hover_endurance_min,
            SensOutput::StallSpeed => m.cons.v_stall,
            SensOutput::Range => {
                if mr {
                    m.mr.range_best_km
                } else {
                    m.perf_range.range_km()
                }
            }
        }
    }
}

/// Oynatılan girdi.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SensInput {
    /// Batarya boyutu: kapasite ve kütle birlikte (daha çok hücre gibi).
    Battery,
    Payload,
    Avionics,
    PropulsionMass,
    FuseTailMass,
    Span,
    WingArea,
    /// Toplam sıfır-taşıma sürüklemesi CD0 (ek sürükleme terimiyle oynatılır).
    Cd0,
    PropDiameter,
    PropPitch,
    PropEfficiency,
    HotelPower,
    MrFrameMass,
    MrMotorMass,
    MrMiscMass,
    MrPropDiameter,
    MrPropPitch,
    MrFlatPlate,
    FigureOfMerit,
}

impl SensInput {
    pub const ALL: [SensInput; 19] = [
        SensInput::Battery,
        SensInput::Payload,
        SensInput::Avionics,
        SensInput::PropulsionMass,
        SensInput::FuseTailMass,
        SensInput::Span,
        SensInput::WingArea,
        SensInput::Cd0,
        SensInput::PropDiameter,
        SensInput::PropPitch,
        SensInput::PropEfficiency,
        SensInput::HotelPower,
        SensInput::MrFrameMass,
        SensInput::MrMotorMass,
        SensInput::MrMiscMass,
        SensInput::MrPropDiameter,
        SensInput::MrPropPitch,
        SensInput::MrFlatPlate,
        SensInput::FigureOfMerit,
    ];

    /// Bu tür için girdi projede kullanılıyor mu?
    pub fn applies(self, dt: DroneType) -> bool {
        use SensInput::*;
        let wing = dt.has_wing();
        let mr = dt.is_multirotor();
        match self {
            Battery | Payload | HotelPower => true,
            Avionics | PropulsionMass | FuseTailMass | Span | WingArea | Cd0 | PropDiameter
            | PropPitch | PropEfficiency => wing,
            MrPropDiameter | FigureOfMerit => mr,
            MrFrameMass | MrMotorMass | MrMiscMass | MrPropPitch | MrFlatPlate => {
                dt == DroneType::Multirotor
            }
        }
    }

    /// Girdinin mevcut değeri (gösterim için; batarya için paket enerjisi [Wh], CD0 için toplam).
    pub fn current(self, p: &Project, m: &Model) -> f64 {
        use SensInput::*;
        match self {
            Battery => m.weight.pack_wh,
            Payload => p.m_payload,
            Avionics => p.m_avionics,
            PropulsionMass => p.m_propulsion,
            FuseTailMass => p.m_fuse_tail,
            Span => p.b,
            WingArea => p.s,
            Cd0 => m.aero.cd0,
            PropDiameter => p.d_prop,
            PropPitch => p.prop_pitch,
            PropEfficiency => p.eta_p_cr,
            HotelPower => p.p_hotel,
            MrFrameMass => p.mr_m_frame,
            MrMotorMass => p.mr_m_motor,
            MrMiscMass => p.mr_m_misc,
            MrPropDiameter => p.mr_d_prop,
            MrPropPitch => p.mr_prop_pitch,
            MrFlatPlate => p.mr_flat_plate_area,
            FigureOfMerit => p.fm,
        }
    }

    /// Girdiyi `factor` (ör. 0.9 / 1.1) ile ölçekler. Uygulanamıyorsa (değer sıfır/tanımsız)
    /// `false` döner. `base`: oynatılmamış tasarımın modeli.
    pub fn apply(self, p: &mut Project, base: &Model, factor: f64) -> bool {
        use SensInput::*;
        let scale = |v: &mut f64| {
            if v.is_finite() && *v > 0.0 {
                *v *= factor;
                true
            } else {
                false
            }
        };
        match self {
            Battery => scale_battery(p, base, factor),
            Payload => scale(&mut p.m_payload),
            Avionics => scale(&mut p.m_avionics),
            PropulsionMass => scale(&mut p.m_propulsion),
            FuseTailMass => scale(&mut p.m_fuse_tail),
            Span => scale(&mut p.b),
            WingArea => scale(&mut p.s),
            Cd0 => {
                let cd0 = base.aero.cd0;
                if cd0.is_finite() && cd0 > 0.0 {
                    p.cd_misc += (factor - 1.0) * cd0;
                    true
                } else {
                    false
                }
            }
            PropDiameter => scale(&mut p.d_prop),
            PropPitch => scale(&mut p.prop_pitch),
            PropEfficiency => {
                let ok = scale(&mut p.eta_p_cr);
                p.eta_p_cr = p.eta_p_cr.min(0.95);
                ok
            }
            HotelPower => scale(&mut p.p_hotel),
            MrFrameMass => scale(&mut p.mr_m_frame),
            MrMotorMass => scale(&mut p.mr_m_motor),
            MrMiscMass => scale(&mut p.mr_m_misc),
            MrPropDiameter => scale(&mut p.mr_d_prop),
            MrPropPitch => scale(&mut p.mr_prop_pitch),
            MrFlatPlate => scale(&mut p.mr_flat_plate_area),
            FigureOfMerit => {
                let ok = scale(&mut p.fm);
                p.fm = p.fm.min(0.95);
                ok
            }
        }
    }
}

/// Batarya kapasitesini ve kütlesini birlikte ölçekler (hazır pakette paket değerleri, diğer
/// kaynaklarda aynı hücrenin özel kopyası).
fn scale_battery(p: &mut Project, base: &Model, factor: f64) -> bool {
    if p.battery_source == BatterySourceKind::CustomPack {
        let pk = &mut p.custom_pack;
        if pk.capacity_mah > 0.0 && pk.pack_mass_g > 0.0 {
            pk.capacity_mah *= factor;
            pk.pack_mass_g *= factor;
            return true;
        }
        return false;
    }
    let c = &base.cell;
    if !(c.capacity_ah > 0.0 && c.mass_g > 0.0) {
        return false;
    }
    let r_int_mohm = match p.battery_source {
        BatterySourceKind::CustomCell => p.custom_cell.r_int_mohm,
        BatterySourceKind::GenericTemplate => p.generic_cell.r_int_mohm,
        BatterySourceKind::Library | BatterySourceKind::CustomPack => 0.0,
    };
    p.custom_cell = CustomCellData {
        name: c.name.clone(),
        chemistry: c.chemistry.clone(),
        nominal_v: c.nominal_v,
        capacity_ah: c.capacity_ah * factor,
        mass_g: c.mass_g * factor,
        max_cont_a: c.max_cont_a,
        r_int_mohm,
    };
    p.battery_source = BatterySourceKind::CustomCell;
    true
}

/// Bir girdinin tornado çubuğu.
#[derive(Clone, Debug, PartialEq)]
pub struct Bar {
    pub input: SensInput,
    /// Girdinin mevcut değeri (bkz. [`SensInput::current`]).
    pub input_value: f64,
    /// Girdi −adım iken çıktı.
    pub out_low: f64,
    /// Girdi +adım iken çıktı.
    pub out_high: f64,
}

impl Bar {
    /// Çıktıdaki toplam salınım (|yüksek − düşük|).
    pub fn swing(&self) -> f64 {
        (self.out_high - self.out_low).abs()
    }
}

/// Duyarlılık sonucu.
#[derive(Clone, Debug, PartialEq)]
pub struct Sensitivity {
    pub output: SensOutput,
    pub step: f64,
    /// Oynatılmamış tasarımda çıktı.
    pub base: f64,
    /// Etkisi olan girdiler, salınımı büyükten küçüğe (eşitlikte sabit girdi sırası).
    pub bars: Vec<Bar>,
}

impl Sensitivity {
    /// Çıktının yüzde değişimi (temele göre).
    pub fn pct(&self, v: f64) -> f64 {
        if self.base.abs() > 1e-12 {
            (v - self.base) / self.base * 100.0
        } else {
            0.0
        }
    }
}

/// Tek seferde bir girdi duyarlılığı. `step`: oran (0.10 = ±%10). Çıktı tanımsızsa (geçersiz
/// girdiler) ya da tür için anlamsızsa `None`. Çıktıyı değiştirmeyen girdiler listelenmez.
pub fn analyze(p: &Project, lib: &Library, output: SensOutput, step: f64) -> Option<Sensitivity> {
    if !output.applies(p.drone_type) || !(step > 0.0 && step < 1.0) {
        return None;
    }
    let base_m = evaluate(p, lib);
    let base = output.value(p, &base_m);
    if !base.is_finite() {
        return None;
    }
    let tol = 1e-9 * base.abs().max(1.0);
    let mut bars = Vec::new();
    for input in SensInput::ALL {
        if !input.applies(p.drone_type) {
            continue;
        }
        let mut out = [f64::NAN; 2];
        let mut ok = true;
        for (k, f) in [1.0 - step, 1.0 + step].into_iter().enumerate() {
            let mut q = p.clone();
            if !input.apply(&mut q, &base_m, f) {
                ok = false;
                break;
            }
            let m = evaluate(&q, lib);
            out[k] = output.value(&q, &m);
        }
        if !ok || !out.iter().all(|v| v.is_finite()) {
            continue;
        }
        let bar = Bar {
            input,
            input_value: input.current(p, &base_m),
            out_low: out[0],
            out_high: out[1],
        };
        if (bar.out_low - base).abs() <= tol && (bar.out_high - base).abs() <= tol {
            continue;
        }
        bars.push(bar);
    }
    // Kararlı sıralama: eşit salınımda `SensInput::ALL` sırası korunur.
    bars.sort_by(|a, b| b.swing().total_cmp(&a.swing()));
    Some(Sensitivity {
        output,
        step,
        base,
        bars,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lib() -> Library {
        Library::embedded()
    }

    fn bar(s: &Sensitivity, i: SensInput) -> &Bar {
        s.bars
            .iter()
            .find(|b| b.input == i)
            .unwrap_or_else(|| panic!("{i:?} missing"))
    }

    #[test]
    fn deterministic_and_sorted() {
        let p = Project::default();
        let a = analyze(&p, &lib(), SensOutput::Endurance, DEFAULT_STEP).unwrap();
        let b = analyze(&p, &lib(), SensOutput::Endurance, DEFAULT_STEP).unwrap();
        assert_eq!(a, b);
        assert!(a.bars.len() >= 5, "{:?}", a.bars);
        for w in a.bars.windows(2) {
            assert!(w[0].swing() >= w[1].swing());
        }
    }

    #[test]
    fn more_battery_more_endurance_for_every_type() {
        for dt in DroneType::ALL {
            let mut p = Project::default();
            p.set_drone_type(dt);
            for out in [SensOutput::Endurance, SensOutput::HoverTime] {
                if !out.applies(dt) {
                    continue;
                }
                let s = analyze(&p, &lib(), out, DEFAULT_STEP).unwrap();
                let b = bar(&s, SensInput::Battery);
                assert!(
                    b.out_high > s.base && s.base > b.out_low,
                    "{dt:?} {out:?}: {} {} {}",
                    b.out_low,
                    s.base,
                    b.out_high
                );
            }
        }
    }

    #[test]
    fn battery_mass_penalty_eventually_wins() {
        // Doubling the pack many times: endurance gain per step shrinks (mass penalty).
        let p = Project::default();
        let s = analyze(&p, &lib(), SensOutput::Endurance, DEFAULT_STEP).unwrap();
        let b = bar(&s, SensInput::Battery);
        let gain_up = b.out_high - s.base;
        let loss_down = s.base - b.out_low;
        assert!(
            gain_up < loss_down,
            "diminishing return: +{gain_up} vs -{loss_down}"
        );
    }

    #[test]
    fn physical_directions() {
        let p = Project::default();
        let e = analyze(&p, &lib(), SensOutput::Endurance, DEFAULT_STEP).unwrap();
        // More payload / more drag / more hotel power → less endurance.
        for i in [SensInput::Payload, SensInput::Cd0, SensInput::HotelPower] {
            let b = bar(&e, i);
            assert!(b.out_high < e.base && b.out_low > e.base, "{i:?}");
        }
        let v = analyze(&p, &lib(), SensOutput::StallSpeed, DEFAULT_STEP).unwrap();
        // Larger wing → lower stall speed; heavier → higher.
        let wa = bar(&v, SensInput::WingArea);
        assert!(wa.out_high < v.base);
        let pl = bar(&v, SensInput::Payload);
        assert!(pl.out_high > v.base);
        // Hotel power does not change stall speed: not listed.
        assert!(v.bars.iter().all(|b| b.input != SensInput::HotelPower));
    }

    #[test]
    fn multirotor_inputs_and_outputs() {
        let mut p = Project::default();
        p.set_drone_type(DroneType::Multirotor);
        assert_eq!(
            SensOutput::for_type(DroneType::Multirotor),
            vec![SensOutput::HoverTime, SensOutput::Range]
        );
        assert!(analyze(&p, &lib(), SensOutput::StallSpeed, DEFAULT_STEP).is_none());
        let s = analyze(&p, &lib(), SensOutput::HoverTime, DEFAULT_STEP).unwrap();
        assert!(
            s.bars
                .iter()
                .all(|b| b.input.applies(DroneType::Multirotor))
        );
        let f = bar(&s, SensInput::MrFrameMass);
        assert!(f.out_high < s.base);
    }

    #[test]
    fn custom_pack_battery_is_scaled() {
        let mut p = Project::default();
        p.battery_source = BatterySourceKind::CustomPack;
        let s = analyze(&p, &lib(), SensOutput::Endurance, DEFAULT_STEP).unwrap();
        let b = bar(&s, SensInput::Battery);
        assert!(b.out_high > s.base);
    }

    #[test]
    fn invalid_inputs_do_not_panic() {
        let mut p = Project::default();
        p.s = 0.0;
        p.b = f64::NAN;
        let _ = analyze(&p, &lib(), SensOutput::Endurance, DEFAULT_STEP);
        assert!(analyze(&Project::default(), &lib(), SensOutput::Endurance, 0.0).is_none());
    }

    #[test]
    fn vtol_hover_sensitivity_includes_figure_of_merit() {
        let mut p = Project::default();
        p.set_drone_type(DroneType::VtolQuadplane);
        assert!(SensInput::FigureOfMerit.applies(DroneType::VtolQuadplane));
        let s = analyze(&p, &lib(), SensOutput::HoverTime, DEFAULT_STEP).unwrap();
        let fm = bar(&s, SensInput::FigureOfMerit);
        assert!(fm.out_high > s.base && s.base > fm.out_low);
    }

    #[test]
    fn scale_battery_does_not_leak_stale_custom_cell_r_int_for_library() {
        let mut p = Project::default();
        p.battery_source = BatterySourceKind::Library;
        p.custom_cell.r_int_mohm = 500.0; // stale value from prior custom cell
        let base_m = evaluate(&p, &lib());
        let mut q = p.clone();
        assert!(scale_battery(&mut q, &base_m, 1.0));
        assert_eq!(q.custom_cell.r_int_mohm, 0.0);
        let scaled_m = evaluate(&q, &lib());
        assert!((scaled_m.battery.r_ohm - base_m.battery.r_ohm).abs() < 1e-12);
    }
}
