// SPDX-License-Identifier: AGPL-3.0-or-later
//! 'Neden bu sonuç çıktı?' statik ve Sokratik yapay zekâ açıklama motoru.
//! Hiçbir proje değerini değiştirmez; seviyeye göre derinlik sunar.

use crate::calc::Model;
use crate::formulas::{self, DetailLevel, detail_level_from_settings};
use crate::i18n::{Lang, t_lang, with_lang};
use crate::project::{DroneType, Project};
use crate::teach::lessons::lesson_for_id;
use crate::teach::state::StudentLevel;

/// Açıklanabilir kritik tasarım sonuçları.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResultMetric {
    VStall,
    LdMax,
    StaticMargin,
    HoverThrottle,
    DiskLoading,
    FlightTime,
    WingLoading,
    SparStress,
}

impl ResultMetric {
    pub fn name(&self, lang: Lang) -> &'static str {
        match (self, lang) {
            (ResultMetric::VStall, Lang::Tr) => "Tutunma Hızı (Stall Hızı - V_stall)",
            (ResultMetric::VStall, Lang::En) => "Stall Speed (V_stall)",
            (ResultMetric::LdMax, Lang::Tr) => "Azami Süzülme Oranı ((L/D)_max)",
            (ResultMetric::LdMax, Lang::En) => "Maximum Lift-to-Drag Ratio ((L/D)_max)",
            (ResultMetric::StaticMargin, Lang::Tr) => "Statik Marj (Static Margin - SM)",
            (ResultMetric::StaticMargin, Lang::En) => "Static Margin (SM)",
            (ResultMetric::HoverThrottle, Lang::Tr) => "Askı Gaz Yüzdesi (Hover Throttle)",
            (ResultMetric::HoverThrottle, Lang::En) => "Hover Throttle Percentage",
            (ResultMetric::DiskLoading, Lang::Tr) => "Disk Yüklemesi (Disk Loading - DL)",
            (ResultMetric::DiskLoading, Lang::En) => "Disk Loading (DL)",
            (ResultMetric::FlightTime, Lang::Tr) => "Havada Kalma Süresi (Uçuş Süresi)",
            (ResultMetric::FlightTime, Lang::En) => "Flight Endurance (Flight Time)",
            (ResultMetric::WingLoading, Lang::Tr) => "Kanat Yüklemesi (W/S)",
            (ResultMetric::WingLoading, Lang::En) => "Wing Loading (W/S)",
            (ResultMetric::SparStress, Lang::Tr) => "Kiriş / Kol Emniyet Marjı (MS)",
            (ResultMetric::SparStress, Lang::En) => "Spar / Arm Margin of Safety (MS)",
        }
    }

    pub fn related_lesson_id(&self) -> u8 {
        match self {
            ResultMetric::VStall => 7,
            ResultMetric::LdMax => 2,
            ResultMetric::StaticMargin => 3,
            ResultMetric::HoverThrottle => 5,
            ResultMetric::DiskLoading => 5,
            ResultMetric::FlightTime => 4,
            ResultMetric::WingLoading => 6,
            ResultMetric::SparStress => 8,
        }
    }

    /// Corresponding formula identifier in `crate::formulas`.
    pub fn formula_id(&self, drone_type: DroneType) -> &'static str {
        match self {
            ResultMetric::VStall => "f22",
            ResultMetric::LdMax => "f21",
            ResultMetric::StaticMargin => "f37",
            ResultMetric::HoverThrottle => "f47",
            ResultMetric::DiskLoading => "f46",
            ResultMetric::FlightTime => {
                if drone_type == DroneType::Multirotor {
                    "f48"
                } else {
                    "f28"
                }
            }
            ResultMetric::WingLoading => "f15",
            ResultMetric::SparStress => "f41",
        }
    }
}

/// Statik açıklama veri paketi.
#[derive(Clone, Debug, PartialEq)]
pub struct StaticExplanation {
    pub metric_name: String,
    pub current_value_str: String,
    pub formula: String,
    /// Textbook markup of the same formula (see `crate::formulas::markup`).
    pub formula_tex: String,
    pub intuition: String,
    pub input_effects: Vec<String>,
    pub related_lesson_id: u8,
    pub related_lesson_title: String,
}

fn intuition_from_registry(
    reg: &formulas::Formula,
    p: &Project,
    m: &Model,
    level: StudentLevel,
    lang: Lang,
) -> String {
    match detail_level_from_settings(level) {
        DetailLevel::Simple => t_lang(reg.plain_key, lang).to_string(),
        DetailLevel::Advanced => {
            let sub = with_lang(lang, || reg.substitute(p, m));
            let mut out = format!(
                "{}\n\n{}: {}",
                t_lang(reg.plain_key, lang),
                t_lang("formula.numeric_eval", lang),
                sub
            );
            if let Some(tip) = reg.tip_key {
                out.push_str(&format!(
                    "\n\n{}: {}",
                    t_lang("formula.ui.tip", lang),
                    t_lang(tip, lang)
                ));
            }
            out
        }
        DetailLevel::Expert => {
            let sub = with_lang(lang, || reg.substitute(p, m));
            let mut out = format!(
                "{}\n\n{}: {}\n{}: {}\n{}: {}",
                sub,
                t_lang("formula.ui.assumptions", lang),
                t_lang(reg.assumptions_key, lang),
                t_lang("formula.ui.limits", lang),
                t_lang(reg.limits_key, lang),
                t_lang("formula.ui.source", lang),
                t_lang(reg.source_key, lang)
            );
            for (label, key) in [
                ("formula.ui.tip", reg.tip_key),
                ("formula.ui.deep", reg.deep_key),
            ] {
                if let Some(key) = key {
                    out.push_str(&format!("\n{}: {}", t_lang(label, lang), t_lang(key, lang)));
                }
            }
            out
        }
    }
}

/// Yapay zekâ kapalıyken sunulan statik açıklama üreticisi.
pub fn explain_metric(
    metric: ResultMetric,
    p: &Project,
    m: &Model,
    level: StudentLevel,
    lang: Lang,
) -> StaticExplanation {
    let lesson_id = metric.related_lesson_id();
    let lesson_title = lesson_for_id(lesson_id, lang)
        .map(|l| l.title)
        .unwrap_or_else(|| format!("Ders {lesson_id}"));

    let metric_name = metric.name(lang).to_string();
    let reg = formulas::get(metric.formula_id(p.drone_type))
        .expect("ResultMetric must map to a registered formula");
    let formula = reg.formula.to_string();
    let formula_tex = reg.tex.to_string();
    let intuition = intuition_from_registry(reg, p, m, level, lang);

    let (current_value_str, input_effects) = match metric {
        ResultMetric::VStall => {
            let v_stall = m.aero.v_stall;
            let current_value_str = format!("{:.2} m/s ({:.1} km/h)", v_stall, v_stall * 3.6);
            let input_effects = match lang {
                Lang::Tr => vec![
                    format!(
                        "• Kalkış Kütlesi (MTOW = {:.2} kg): Kütle arttıkça kanat yükü artar ve stall hızı yükselir.",
                        m.weight.m_mtow
                    ),
                    format!(
                        "• Kanat Alanı (S = {:.3} m²): Kanat büyüdükçe kaldırma alanı genişler ve stall hızı düşer.",
                        p.s
                    ),
                    format!(
                        "• Uçuş İrtifası (h = {:.0} m): İrtifa arttıkça hava seyrekleşir (ρ = {:.3} kg/m³), bu da stall hızını artırır.",
                        p.h, m.aero.rho
                    ),
                    format!(
                        "• Kanat Profili (C_L,max = {:.3}): Daha kambur profil kaldırma üretir ve stall hızını düşürür.",
                        m.aero.cl_max
                    ),
                ],
                Lang::En => vec![
                    format!(
                        "• Takeoff Mass (MTOW = {:.2} kg): Higher mass increases wing loading and drives stall speed up.",
                        m.weight.m_mtow
                    ),
                    format!(
                        "• Wing Area (S = {:.3} m²): Larger wing lowers wing loading and reduces stall speed.",
                        p.s
                    ),
                    format!(
                        "• Flight Altitude (h = {:.0} m): Thinner air at higher altitudes (ρ = {:.3} kg/m³) increases stall speed.",
                        p.h, m.aero.rho
                    ),
                    format!(
                        "• Airfoil (C_L,max = {:.3}): Higher maximum lift coefficient allows slower flight.",
                        m.aero.cl_max
                    ),
                ],
            };
            (current_value_str, input_effects)
        }
        ResultMetric::LdMax => {
            let current_value_str = format!("{:.1}", m.aero.ld_max);
            let input_effects = match lang {
                Lang::Tr => vec![
                    format!(
                        "• Kanat Açıklığı (b = {:.2} m, AR = {:.1}): Kanat uzadıkça girdap kayıpları azalır, L/D artar.",
                        p.b, m.wing.ar
                    ),
                    format!(
                        "• Parazit Sürükleme (C_D0 = {:.4}): Gövde ve pürüzler arttıkça süzülme oranı düşer.",
                        m.aero.cd0
                    ),
                    format!(
                        "• İndüklenmiş Faktör (k = {:.4}): Düşük k değeri yüksek kanat verimliliği sağlar.",
                        m.aero.k
                    ),
                ],
                Lang::En => vec![
                    format!(
                        "• Wingspan (b = {:.2} m, AR = {:.1}): Longer wings suppress tip vortices and raise L/D.",
                        p.b, m.wing.ar
                    ),
                    format!(
                        "• Parasite Drag (C_D0 = {:.4}): Fuselage frontal area and skin friction reduce glide ratio.",
                        m.aero.cd0
                    ),
                    format!(
                        "• Induced Drag Factor (k = {:.4}): Lower k yields higher aerodynamic efficiency.",
                        m.aero.k
                    ),
                ],
            };
            (current_value_str, input_effects)
        }
        ResultMetric::StaticMargin => {
            let current_value_str = format!("%{:.1}", m.stab.sm * 100.0);
            let input_effects = match lang {
                Lang::Tr => vec![
                    format!(
                        "• Batarya Konumu (x_batt = {:.1} mm): Bataryayı öne çekmek CG'yi öne alır ve SM'i artırır.",
                        m.stab.batt_x_nose * 1000.0
                    ),
                    format!(
                        "• Yatay Kuyruk Alanı (S_h = {:.4} m²): Kuyruk büyüdükçe nötr nokta geriye gider, stabilite artar.",
                        p.s_h
                    ),
                    format!(
                        "• Kuyruk Kolu (l_h = {:.2} m): Uzun kuyruk gövdesi boyuna kararlılığı güçlendirir.",
                        p.l_h
                    ),
                ],
                Lang::En => vec![
                    format!(
                        "• Battery Position (x_batt = {:.1} mm): Moving battery forward shifts CG forward and raises SM.",
                        m.stab.batt_x_nose * 1000.0
                    ),
                    format!(
                        "• Horizontal Tail Area (S_h = {:.4} m²): Larger tail pushes neutral point rearward, boosting stability.",
                        p.s_h
                    ),
                    format!(
                        "• Tail Arm (l_h = {:.2} m): Longer tail moment arm increases restoring pitch damping.",
                        p.l_h
                    ),
                ],
            };
            (current_value_str, input_effects)
        }
        ResultMetric::HoverThrottle => {
            let current_value_str = format!("%{:.1}", m.mr.hover_throttle * 100.0);
            let prop_dia_in = p.mr_d_prop / 0.0254;
            let input_effects = match lang {
                Lang::Tr => vec![
                    format!(
                        "• İtki-Ağırlık Oranı (T/W = {:.2}): Yüksek T/W gaz kolunu aşağı çeker, motorları rahatlatır.",
                        m.mr.tw_ratio
                    ),
                    format!(
                        "• Multirotor Kütlesi (MTOW = {:.2} kg): Kütle arttıkça kol başına gereken itki artar.",
                        m.mr.m_mtow
                    ),
                    format!(
                        "• Pervane Çapı (D_prop = {:.1} inç): Büyük pervane daha düşük devirde aynı itkiyi verir.",
                        prop_dia_in
                    ),
                ],
                Lang::En => vec![
                    format!(
                        "• Thrust-to-Weight Ratio (T/W = {:.2}): Higher T/W lowers required hover throttle.",
                        m.mr.tw_ratio
                    ),
                    format!(
                        "• UAV Mass (MTOW = {:.2} kg): Heavier craft requires more thrust per motor.",
                        m.mr.m_mtow
                    ),
                    format!(
                        "• Propeller Diameter (D_prop = {:.1} in): Larger diameter delivers thrust at lower RPM.",
                        prop_dia_in
                    ),
                ],
            };
            (current_value_str, input_effects)
        }
        ResultMetric::DiskLoading => {
            let current_value_str = format!("{:.1} N/m²", m.mr.disk_loading);
            let prop_dia_in = p.mr_d_prop / 0.0254;
            let input_effects = match lang {
                Lang::Tr => vec![
                    format!(
                        "• Pervane Çapı ({:.1} inç): Çap büyüdükçe disk alanı karesel büyür, DL düşer.",
                        prop_dia_in
                    ),
                    format!(
                        "• Kol / Motor Sayısı (n = {}): Kol sayısı arttıkça rotor başına itki payı azalır.",
                        p.mr_arm_count
                    ),
                ],
                Lang::En => vec![
                    format!(
                        "• Propeller Diameter ({:.1} in): Expanding diameter squares disk area and cuts DL.",
                        prop_dia_in
                    ),
                    format!(
                        "• Rotor Count (n = {}): More rotors distribute total weight across more disk area.",
                        p.mr_arm_count
                    ),
                ],
            };
            (current_value_str, input_effects)
        }
        ResultMetric::FlightTime => {
            let t_min = if p.drone_type == DroneType::Multirotor {
                m.mr.hover_endurance_min
            } else {
                m.perf_range.endurance_min()
            };
            let current_value_str = format!("{:.1} dk", t_min);
            let input_effects = match lang {
                Lang::Tr => vec![
                    format!(
                        "• Batarya Kapasitesi (E = {:.1} Wh): Daha büyük batarya daha fazla enerji demektir.",
                        m.weight.pack_wh
                    ),
                    "• Boşalma Derinliği (DoD = %80): Batarya ömrü ve rezerv için %20 pay bırakılır."
                        .to_string(),
                    "• Boş Kütle: Yapı hafifletilirse uçuş için gereken güç düşer ve süre uzar."
                        .to_string(),
                ],
                Lang::En => vec![
                    format!(
                        "• Battery Capacity (E = {:.1} Wh): Larger pack stores more total energy.",
                        m.weight.pack_wh
                    ),
                    "• Depth of Discharge (DoD = 80%): 20% safety margin preserved for emergency go-arounds."
                        .to_string(),
                    "• Empty Mass: Lighter structural mass reduces power draw and extends endurance."
                        .to_string(),
                ],
            };
            (current_value_str, input_effects)
        }
        ResultMetric::WingLoading => {
            let current_value_str = format!("{:.1} N/m²", m.ws);
            let input_effects = match lang {
                Lang::Tr => vec![
                    format!(
                        "• Uçak Ağırlığı (W = {:.1} N): Kütle arttıkça kanat yükü artar.",
                        m.weight.m_mtow * crate::physics::constants::G0
                    ),
                    format!(
                        "• Kanat Alanı (S = {:.3} m²): Alan büyüdükçe yük azalır.",
                        p.s
                    ),
                ],
                Lang::En => vec![
                    format!(
                        "• Aircraft Weight (W = {:.1} N): Greater weight increases wing loading.",
                        m.weight.m_mtow * crate::physics::constants::G0
                    ),
                    format!(
                        "• Wing Area (S = {:.3} m²): Larger wing surface relieves loading.",
                        p.s
                    ),
                ],
            };
            (current_value_str, input_effects)
        }
        ResultMetric::SparStress => {
            let ms = if p.drone_type == DroneType::Multirotor {
                m.mr_st.ms
            } else {
                m.st.ms
            };
            let current_value_str = format!("MS = {:+.2}", ms);
            let input_effects = match lang {
                Lang::Tr => vec![
                    "• Limit Yük Katsayısı: Manevralarda taşıyıcı boruya binen G kuvvetini belirler."
                        .to_string(),
                    "• Boru Çapı ve Kalınlığı: Dış çap büyüdükçe kesit modülü kübik/dördüncü dereceden artar ve gerilme hızla düşer."
                        .to_string(),
                ],
                Lang::En => vec![
                    "• Limit Load Factor: Dictates G-forces experienced during pull-up maneuvers."
                        .to_string(),
                    "• Tube Diameter & Thickness: Section modulus scales with diameter to the fourth power."
                        .to_string(),
                ],
            };
            (current_value_str, input_effects)
        }
    };

    StaticExplanation {
        metric_name,
        current_value_str,
        formula,
        formula_tex,
        intuition,
        input_effects,
        related_lesson_id: lesson_id,
        related_lesson_title: lesson_title,
    }
}

/// Yapay zekâ AÇIKKEN Sokratik öğretmen sistem istemi ve kullanıcı istemini oluşturur.
/// KESİNLİKLE hiçbir değer değişikliği önermez veya uygulamaz (`changes: []`).
pub fn build_socratic_teacher_prompts(
    metric: ResultMetric,
    p: &Project,
    m: &Model,
    level: StudentLevel,
    lang: Lang,
) -> (String, String) {
    let expl = explain_metric(metric, p, m, level, lang);

    let system_prompt = match lang {
        Lang::Tr => format!(
            "Sen 'WerSeuS – UAV Calc' programının sabırlı, öğrenciyi düşündüren Sokratik İHA tasarımı öğretmenisin.\n\
             Öğrenci Seviyesi: {} ({})\n\n\
             PEDAGOJİK KURALLAR:\n\
             1. Doğrudan hazır formül veya ezber cevap verme. Sokratik yöntemle öğrenciye yönlendirici sorular sorarak sonuca kendisinin ulaşmasını sağla (örneğin: 'Sence kanat alanını büyütürsek tutunma hızımız sence nasıl etkilenir?').\n\
             2. KESİNLİKLE hiçbir proje değerini DEĞİŞTİRME ve değer değişikliği ÖNERME ('şunu şuna ayarla' deme). 'changes' dizisi DAİMA BOŞ olmalıdır ([]).\n\
             3. Sayı UYDURMA. Yalnızca bağlamda verilen doğrulanmış proje sayılarını kullan.\n\
             4. Çıktı formatı tam olarak şu JSON olmalıdır:\n\
             {{\n  \"explanation\": \"Sokratik öğretmen yönlendirmesi ve soru.\",\n  \"changes\": []\n}}\n",
            level.label(Lang::Tr),
            level.description(Lang::Tr)
        ),
        Lang::En => format!(
            "You are the patient, inquisitive Socratic UAV design teacher of 'WerSeuS – UAV Calc'.\n\
             Student Level: {} ({})\n\n\
             PEDAGOGICAL RULES:\n\
             1. Do NOT lecture with blunt formulas or give away direct answers. Guide the student using Socratic inquiry with thought-provoking questions (e.g. 'What do you expect happens to stall speed if we enlarge wing area?').\n\
             2. STRICTLY DO NOT propose or apply any project parameter modifications. The 'changes' array MUST BE EMPTY ([]).\n\
             3. DO NOT hallucinate numbers. Use only the exact calculated engineering data provided in context.\n\
             4. The output must strictly be JSON:\n\
             {{\n  \"explanation\": \"Socratic teacher guidance and question.\",\n  \"changes\": []\n}}\n",
            level.label(Lang::En),
            level.description(Lang::En)
        ),
    };

    let user_prompt = match lang {
        Lang::Tr => format!(
            "ÖĞRENCİ SORUSU: 'Neden {} sonucum {} çıktı?'\n\n\
             MEVCUT PROJE SAYILARI:\n\
             - Platform Türü: {:?}\n\
             - Kalkış Kütlesi (MTOW): {:.2} kg\n\
             - Kanat Alanı (S): {:.3} m², Açıklık (b): {:.2} m\n\
             - İrtifa: {:.0} m (Hava yoğunluğu: {:.3} kg/m³)\n\
             - İlgili Formül: {}\n\
             - İlgili Ders: {}\n\n\
             Lütfen öğrenci seviyesine ({:?}) uygun, Sokratik yönlendirici bir açıklama yap.",
            expl.metric_name,
            expl.current_value_str,
            p.drone_type,
            m.weight.m_mtow,
            p.s,
            p.b,
            p.h,
            m.aero.rho,
            expl.formula,
            expl.related_lesson_title,
            level
        ),
        Lang::En => format!(
            "STUDENT INQUIRY: 'Why did my {} evaluate to {}?'\n\n\
             CURRENT PROJECT NUMBERS:\n\
             - Platform Type: {:?}\n\
             - Takeoff Mass (MTOW): {:.2} kg\n\
             - Wing Area (S): {:.3} m², Wingspan (b): {:.2} m\n\
             - Altitude: {:.0} m (Air density: {:.3} kg/m³)\n\
             - Governing Formula: {}\n\
             - Associated Lesson: {}\n\n\
             Please provide Socratic guidance tailored to the student's level ({:?}).",
            expl.metric_name,
            expl.current_value_str,
            p.drone_type,
            m.weight.m_mtow,
            p.s,
            p.b,
            p.h,
            m.aero.rho,
            expl.formula,
            expl.related_lesson_title,
            level
        ),
    };

    (system_prompt, user_prompt)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calc::{Library, evaluate};

    #[test]
    fn test_explain_metric_and_immutability() {
        let p = Project::default();
        let lib = Library::embedded();
        let m = evaluate(&p, &lib);

        for level in StudentLevel::ALL {
            for lang in [Lang::Tr, Lang::En] {
                let expl = explain_metric(ResultMetric::VStall, &p, &m, level, lang);
                assert!(!expl.metric_name.is_empty());
                assert!(!expl.current_value_str.is_empty());
                assert!(!expl.formula.is_empty());
                assert!(!expl.intuition.is_empty());
                assert!(!expl.input_effects.is_empty());
                assert_eq!(expl.related_lesson_id, 7);

                let (sys, user) =
                    build_socratic_teacher_prompts(ResultMetric::VStall, &p, &m, level, lang);
                assert!(sys.contains("Sokratik") || sys.contains("Socratic"));
                assert!(sys.contains("\"changes\": []"));
                assert!(!user.is_empty());
            }
        }
    }

    #[test]
    fn level_changes_text_and_prompt_uses_only_project_numbers() {
        let p = Project::default();
        let m = evaluate(&p, &Library::embedded());
        for lang in [Lang::Tr, Lang::En] {
            let b = explain_metric(ResultMetric::VStall, &p, &m, StudentLevel::Beginner, lang);
            let a = explain_metric(ResultMetric::VStall, &p, &m, StudentLevel::Advanced, lang);
            assert_ne!(b.intuition, a.intuition, "seviye metni etkilemeli");
            let (sys, user) = build_socratic_teacher_prompts(
                ResultMetric::VStall,
                &p,
                &m,
                StudentLevel::Beginner,
                lang,
            );
            assert!(sys.contains("[]"));
            assert!(user.contains(&format!("{:.2}", m.weight.m_mtow)));
            assert!(user.contains(&b.current_value_str));
        }
    }

    #[test]
    fn teacher_settings_roundtrip_json_without_disk() {
        let mut t = crate::teach::TeacherSettings::default();
        t.level = StudentLevel::Advanced;
        t.set_lesson_completed(3, true);
        let json = serde_json::to_string(&t).unwrap();
        let back: crate::teach::TeacherSettings = serde_json::from_str(&json).unwrap();
        assert_eq!(t, back);
        // Eski ayar dosyası (teacher alanı yok) varsayılanla yüklenmeli
        let old: crate::teach::TeacherSettings = serde_json::from_str("{}").unwrap();
        assert!(old.student_name.is_empty());
    }
}
