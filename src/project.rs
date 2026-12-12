// SPDX-License-Identifier: AGPL-3.0-or-later
//! Tüm kullanıcı girdilerini tutan, JSON'a kaydedilebilen proje yapısı (SI birimleri).
//! Varsayılanlar: spec Bölüm 10 "2 kg, 1.6 m kanat açıklığı" referans tasarımı.
use crate::calc::constraint::RecCriterion;
use crate::calc::geometry::TailKind;
use crate::calc::multirotor::MultirotorLayout;
use serde::{Deserialize, Serialize};

/// Sihirbaz adımlarının tamamlanma ve güncellenme durumları.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum WizardStepState {
    #[default]
    NotVisited,
    NeedsUpdate,
    Completed,
}

/// Arayüz ve analiz derinlik seviyesi (tek doğruluk kaynağı).
///
/// - `Simple` (Basit): Çekirdek tasarım sekmeleri, günlük dil soruları ve ön-ayar türetmesi.
/// - `Advanced` (Gelişmiş): Çekirdek tasarım + mühendislik analiz sekmeleri ve ham katsayılar.
/// - `Expert` (Uzman): Tüm uzmanlık sekmeleri, varsayımlar, geçerlilik sınırları ve kaynaklar.
#[derive(
    Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug, Serialize, Deserialize, Default, Hash,
)]
pub enum UiLevel {
    #[default]
    Simple,
    Advanced,
    Expert,
}

impl UiLevel {
    pub const ALL: [UiLevel; 3] = [Self::Simple, Self::Advanced, Self::Expert];

    pub fn label(self) -> &'static str {
        match self {
            Self::Simple => crate::i18n::t("ui.level.simple"),
            Self::Advanced => crate::i18n::t("ui.level.advanced"),
            Self::Expert => crate::i18n::t("ui.level.expert"),
        }
    }

    pub fn label_lang(self, lang: crate::i18n::Lang) -> &'static str {
        match self {
            Self::Simple => crate::i18n::t_lang("ui.level.simple", lang),
            Self::Advanced => crate::i18n::t_lang("ui.level.advanced", lang),
            Self::Expert => crate::i18n::t_lang("ui.level.expert", lang),
        }
    }

    pub fn tooltip(self) -> &'static str {
        match self {
            Self::Simple => crate::i18n::t("ui.level.simple_tip"),
            Self::Advanced => crate::i18n::t("ui.level.advanced_tip"),
            Self::Expert => crate::i18n::t("ui.level.expert_tip"),
        }
    }

    pub fn teach_description(self, lang: crate::i18n::Lang) -> &'static str {
        match self {
            Self::Simple => crate::i18n::t_lang("ui.level.simple_tip", lang),
            Self::Advanced => crate::i18n::t_lang("ui.level.advanced_tip", lang),
            Self::Expert => crate::i18n::t_lang("ui.level.expert_tip", lang),
        }
    }
}

/// Desteklenen İHA / Drone platform türleri.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum DroneType {
    #[default]
    FixedWingConventional,
    FixedWingVTail,
    FlyingWing,
    Multirotor,
    VtolQuadplane,
}

#[allow(dead_code)]
impl DroneType {
    pub const ALL: [DroneType; 5] = [
        DroneType::FixedWingConventional,
        DroneType::FixedWingVTail,
        DroneType::FlyingWing,
        DroneType::Multirotor,
        DroneType::VtolQuadplane,
    ];

    pub fn label(&self) -> &'static str {
        match self {
            DroneType::FixedWingConventional => crate::i18n::t("drone_type.fixed_wing_conv.label"),
            DroneType::FixedWingVTail => crate::i18n::t("drone_type.fixed_wing_vtail.label"),
            DroneType::FlyingWing => crate::i18n::t("drone_type.flying_wing.label"),
            DroneType::Multirotor => crate::i18n::t("drone_type.multirotor.label"),
            DroneType::VtolQuadplane => crate::i18n::t("drone_type.vtol_quadplane.label"),
        }
    }

    pub fn description(&self) -> &'static str {
        match self {
            DroneType::FixedWingConventional => crate::i18n::t("drone_type.fixed_wing_conv.desc"),
            DroneType::FixedWingVTail => crate::i18n::t("drone_type.fixed_wing_vtail.desc"),
            DroneType::FlyingWing => crate::i18n::t("drone_type.flying_wing.desc"),
            DroneType::Multirotor => crate::i18n::t("drone_type.multirotor.desc"),
            DroneType::VtolQuadplane => crate::i18n::t("drone_type.vtol_quadplane.desc"),
        }
    }

    pub fn pros(&self) -> &'static str {
        match self {
            DroneType::FixedWingConventional => crate::i18n::t("drone_type.fixed_wing_conv.pros"),
            DroneType::FixedWingVTail => crate::i18n::t("drone_type.fixed_wing_vtail.pros"),
            DroneType::FlyingWing => crate::i18n::t("drone_type.flying_wing.pros"),
            DroneType::Multirotor => crate::i18n::t("drone_type.multirotor.pros"),
            DroneType::VtolQuadplane => crate::i18n::t("drone_type.vtol_quadplane.pros"),
        }
    }

    pub fn cons(&self) -> &'static str {
        match self {
            DroneType::FixedWingConventional => crate::i18n::t("drone_type.fixed_wing_conv.cons"),
            DroneType::FixedWingVTail => crate::i18n::t("drone_type.fixed_wing_vtail.cons"),
            DroneType::FlyingWing => crate::i18n::t("drone_type.flying_wing.cons"),
            DroneType::Multirotor => crate::i18n::t("drone_type.multirotor.cons"),
            DroneType::VtolQuadplane => crate::i18n::t("drone_type.vtol_quadplane.cons"),
        }
    }

    pub fn is_fixed_wing(&self) -> bool {
        matches!(
            self,
            DroneType::FixedWingConventional
                | DroneType::FixedWingVTail
                | DroneType::FlyingWing
                | DroneType::VtolQuadplane
        )
    }

    pub fn has_wing(&self) -> bool {
        self.is_fixed_wing()
    }

    pub fn is_multirotor(&self) -> bool {
        matches!(self, DroneType::Multirotor | DroneType::VtolQuadplane)
    }
}

/// Bileşen kütlesinin Ağırlık Dökümü'ne bağlanması.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Link {
    None,
    Payload,
    Avionics,
    Propulsion,
    Battery,
    Wing,
    FuseTail,
}

impl Link {
    pub const ALL: [Link; 7] = [
        Link::None,
        Link::Payload,
        Link::Avionics,
        Link::Propulsion,
        Link::Battery,
        Link::Wing,
        Link::FuseTail,
    ];
    pub fn label(&self) -> &'static str {
        match self {
            Link::None => crate::i18n::t("link.none"),
            Link::Payload => crate::i18n::t("link.payload"),
            Link::Avionics => crate::i18n::t("link.avionics"),
            Link::Propulsion => crate::i18n::t("link.propulsion"),
            Link::Battery => crate::i18n::t("link.battery"),
            Link::Wing => crate::i18n::t("link.wing"),
            Link::FuseTail => crate::i18n::t("link.fuse_tail"),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Component {
    pub name: String,
    pub link: Link,
    /// Elle girilen kütle [kg] (link = None ise kullanılır).
    pub mass: f64,
    /// Burundan geriye doğru [m]
    pub x: f64,
    /// Sağa doğru [m] (simetri ekseni = 0)
    pub y: f64,
    /// Yukarı doğru [m] (gövde ekseni = 0)
    pub z: f64,
}

fn comp(name: &str, link: Link, x: f64) -> Component {
    Component {
        name: name.into(),
        link,
        mass: 0.0,
        x,
        y: 0.0,
        z: 0.0,
    }
}

/// Multirotor için gövde merkezine göre tanımlanan bileşenler.
/// Datum: Çerçeve merkezi (0, 0), x: ileri (+), y: sağa (+) [m]
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct MrComponent {
    pub name: String,
    /// Kütle [kg]
    pub mass: f64,
    /// Çerçeve merkezinden ileri doğru [m] (x ileri +)
    pub x: f64,
    /// Çerçeve merkezinden sağa doğru [m] (y sağ +)
    pub y: f64,
}

impl MrComponent {
    pub fn new(name: impl Into<String>, mass: f64, x: f64, y: f64) -> Self {
        Self {
            name: name.into(),
            mass,
            x,
            y,
        }
    }
}

pub fn default_mr_components() -> Vec<MrComponent> {
    vec![
        MrComponent::new(crate::i18n::t("comp.default.battery"), 0.320, -0.035, 0.0),
        MrComponent::new(crate::i18n::t("comp.default.fc_gps"), 0.040, 0.0, 0.0),
        MrComponent::new(
            crate::i18n::t("comp.default.camera_payload"),
            0.300,
            0.040,
            0.0,
        ),
        MrComponent::new(crate::i18n::t("comp.default.esc_group"), 0.030, 0.0, 0.0),
        MrComponent::new(crate::i18n::t("comp.default.rx_vtx"), 0.020, -0.030, 0.0),
    ]
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Project {
    pub name: String,
    pub drone_type: DroneType,

    // --- Görev & atmosfer
    pub h: f64,
    pub v_cr: f64,

    // --- Kütleler (kg)
    pub m_payload: f64,
    pub m_avionics: f64,
    pub m_propulsion: f64,
    pub m_fuse_tail: f64,
    pub cell_name: String,
    pub n_series: u32,
    pub n_parallel: u32,
    pub pack_overhead: f64,

    // --- Yapı
    pub material_id: String,
    pub material_name: String,
    pub rho_mat: f64,
    pub t_wall: f64,
    pub k_infill: f64,
    pub rho_cf: f64,
    pub d_spar_o: f64,
    pub d_spar_i: f64,
    pub l_spar: f64,

    // --- Kanat
    pub b: f64,
    pub s: f64,
    pub taper: f64,
    pub sweep_le_deg: f64,
    pub tc_w: f64,
    pub airfoil: crate::cad::AirfoilProfile,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wing_dihedral_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wing_twist_deg: Option<f64>,

    // --- Kuyruk
    pub tail_kind: TailKind,
    pub s_h: f64,
    pub s_v: f64,
    pub s_vtail: f64,
    pub gamma_v_deg: f64,
    pub l_h: f64,
    pub l_v: f64,
    pub vh_target: f64,
    pub vv_target: f64,
    pub cla_h: f64,
    pub eta_h: f64,
    pub c_tail: f64,
    pub tc_t: f64,
    #[serde(default = "crate::cad::AirfoilProfile::default_tail_symmetric")]
    pub tail_airfoil_h: crate::cad::AirfoilProfile,
    #[serde(default = "crate::cad::AirfoilProfile::default_tail_symmetric")]
    pub tail_airfoil_v: crate::cad::AirfoilProfile,

    // --- Aerodinamik
    pub cl_alpha_2d: f64,
    pub cl_max_2d: f64,
    pub l_fuse: f64,
    pub d_fuse: f64,
    pub s_wet_fuse: f64,
    pub cd_misc: f64,
    pub q_tail: f64,
    /// Basit/Gelişmiş mod ve basit mod cevapları (yeni başlayanlar için türetme katmanı).
    pub aero_simple: crate::calc::aero_presets::AeroSimple,
    /// Diğer adımların basit mod cevapları ve özelleştirme durumu.
    pub simple: crate::calc::presets::SimpleState,

    // --- Kısıtlar
    pub v_stall_req: f64,
    pub rc: f64,
    pub v_y: f64,
    pub phi_turn_deg: f64,
    pub v_turn: f64,
    pub v_launch: f64,
    pub gamma_launch_deg: f64,
    pub a_launch: f64,
    pub eta_p_cr: f64,
    pub eta_p_climb: f64,
    pub eta_mot: f64,
    pub eta_esc: f64,
    pub pw_margin: f64,
    pub ws_margin: f64,
    /// Önerilen tasarım noktası seçim kriteri.
    pub rec_criterion: RecCriterion,

    // --- Havada kalma
    pub dod: f64,
    pub p_hotel: f64,

    // --- İtki
    pub tw_static: f64,
    pub d_prop: f64,
    pub m_tip_max: f64,
    pub fm: f64,
    pub p_max_elec: f64,
    pub motor_margin: f64,
    pub prop_pitch: f64,
    pub prop_slip: f64,
    /// Sabit kanat pervane pal sayısı (varsayılan 2; eski proje dosyalarında yoksa 2).
    #[serde(default = "default_fw_blades")]
    pub prop_blades: u32,

    // --- Stabilite
    pub components: Vec<Component>,
    pub x_root_le: f64,
    pub x_ac_frac: f64,
    pub sm_target: f64,

    // --- Yapı
    pub n_limit: f64,
    pub fs: f64,
    pub sigma_allow: f64,

    // --- Multirotor & VTOL kaldırma girdileri
    pub mr_frame_size: f64,
    pub mr_arm_count: u32,
    pub mr_layout: MultirotorLayout,
    pub mr_coaxial: bool,
    pub mr_prop_clearance: f64,
    pub mr_d_prop: f64,
    pub mr_r_plate: f64,
    pub mr_m_frame: f64,
    pub mr_m_motor: f64,
    pub mr_m_esc_tot: f64,
    pub mr_m_fc: f64,
    pub mr_m_misc: f64,
    pub mr_t_max_motor: f64,
    pub mr_v_cruise: f64,
    pub mr_components: Vec<MrComponent>,
    pub mr_h_lx: f64,
    pub mr_h_wy: f64,
    pub mr_coax_kappa: f64,
    pub mr_flat_plate_area: f64,
    pub mr_profile_power_ratio: f64,

    // --- Multirotor & VTOL Yapı (Kol) girdileri
    pub mr_arm_section: crate::calc::mr_structure::MrArmSectionType,
    pub mr_arm_material: crate::calc::mr_structure::MrArmMaterialPreset,
    pub mr_arm_d_o: f64,
    pub mr_arm_d_i: f64,
    pub mr_arm_l_override: f64,
    pub mr_arm_sigma_allow: f64,
    pub mr_arm_e_modulus: f64,
    pub mr_arm_rho: f64,
    pub mr_arm_n_limit: f64,
    pub mr_arm_fs: f64,
    pub mr_hover_rpm_override: f64,
    pub mr_prop_blades: u32,
    /// Multirotor pervane hatvesi [m] (0 veya negatifse model varsayılanı 0.5 × çap kullanılır).
    #[serde(default)]
    pub mr_prop_pitch: f64,
    /// Kullanıcının tasarım eniyileyiciye eklediği özel pervane boyutları.
    #[serde(default)]
    pub opt_user_props: Vec<crate::optimize::prop_catalog::UserProp>,

    // --- Batarya Kaynağı ve Özel Batarya girdileri
    pub battery_source: crate::calc::custom_battery::BatterySourceKind,
    pub generic_battery_template: crate::calc::custom_battery::GenericBatteryTemplate,
    pub generic_cell: crate::calc::custom_battery::CustomCellData,
    pub custom_cell: crate::calc::custom_battery::CustomCellData,
    pub custom_pack: crate::calc::custom_battery::CustomPackData,

    // --- Sihirbaz ve arayüz modu ayarları
    pub ui_level: UiLevel,
    pub expert_mode: bool,
    pub wizard_step: usize,
    pub step_states: Vec<WizardStepState>,

    // --- Yarışma kuralları ve özelleştirmeleri
    #[serde(default)]
    pub competition: crate::competition::ProjectCompetitionConfig,

    // --- Ölçüm tabanlı kalibrasyon
    #[serde(default)]
    pub calibration: crate::calibration::AppliedCalibration,

    // --- Kontrol yüzeyleri (boş = `defaults_for_project` varsayılanları)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub control_surfaces: Vec<crate::control_surface::ControlSurfaceSpec>,

    // --- Görev gereksinimleri ("Görevden başla"; boş = belirtilmedi, eski dosyalarla aynı)
    #[serde(default, skip_serializing_if = "DesignRequirements::is_empty")]
    pub requirements: DesignRequirements,

    // --- Adlandırılmış tasarım varyantları (A / B / C); boş = eski dosyalarla aynı
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub variants: Vec<DesignVariant>,

    /// Saved milestones, separate from the interchangeable design variants.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub revisions: Vec<ProjectRevision>,

    // --- Görev rüzgârı (gidiş-dönüş yarıçapı, `calc::mission_radius`)
    /// Steady wind speed for the out-and-back mission radius [m/s] (0 = still air).
    #[serde(skip_serializing_if = "is_zero")]
    pub mission_wind_ms: f64,
    /// Direction the wind blows from, relative to the outbound track [deg]
    /// (0 = headwind on the way out, 90 = crosswind, 180 = tailwind on the way out).
    #[serde(skip_serializing_if = "is_zero")]
    pub mission_wind_dir_deg: f64,
}

/// `skip_serializing_if` helper: leaves zero-valued optional fields out of saved files so
/// projects without them round-trip unchanged.
fn is_zero(x: &f64) -> bool {
    *x == 0.0
}

/// Görev gereksinimleri (0 = belirtilmedi). Sağlık karnesi ve rapor bunlara göre karşılaştırır.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DesignRequirements {
    /// İstenen havada kalma süresi [dk].
    pub endurance_min: f64,
    /// İstenen menzil [km].
    pub range_km: f64,
}

impl DesignRequirements {
    pub fn is_empty(&self) -> bool {
        let set = |v: f64| v.is_finite() && v > 0.0;
        !set(self.endurance_min) && !set(self.range_km)
    }
}

/// Proje içinde saklanan adlandırılmış tasarım anlık görüntüsü ("Varyant A: 4S").
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DesignVariant {
    pub name: String,
    /// Projenin JSON kopyası (varyant listesi boş olarak).
    pub json: String,
}

/// Bir projede saklanabilecek en çok varyant.
pub const MAX_VARIANTS: usize = 8;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ProjectRevision {
    pub name: String,
    pub note: String,
    pub created_utc: String,
    /// Compact project JSON with both collections removed.
    json: String,
}

fn default_fw_blades() -> u32 {
    2
}

impl Default for Project {
    fn default() -> Self {
        Project {
            name: crate::i18n::t("project.default_name").into(),
            drone_type: DroneType::FixedWingConventional,
            h: 500.0,
            v_cr: 18.0,
            m_payload: 0.350,
            m_avionics: 0.150,
            m_propulsion: 0.200,
            m_fuse_tail: 0.3385,
            cell_name: "Molicel P42A 21700".into(),
            n_series: 4,
            n_parallel: 2,
            pack_overhead: 1.16,
            material_id: "lw_pla_foamed".into(),
            material_name: "LW-PLA (köpük, akış %50-60)".into(),
            rho_mat: 600.0,
            t_wall: 0.0005,
            k_infill: 1.30,
            rho_cf: 1550.0,
            d_spar_o: 0.010,
            d_spar_i: 0.008,
            l_spar: 1.300,
            b: 1.6,
            s: 0.32,
            taper: 0.6,
            sweep_le_deg: 5.0,
            tc_w: 0.10,
            airfoil: crate::cad::AirfoilProfile::default(),
            wing_dihedral_deg: None,
            wing_twist_deg: None,
            tail_kind: TailKind::Conventional,
            s_h: 0.055,
            s_v: 0.028,
            s_vtail: 0.083,
            gamma_v_deg: 35.0,
            l_h: 0.65,
            l_v: 0.65,
            vh_target: 0.55,
            vv_target: 0.035,
            cla_h: 4.0,
            eta_h: 0.90,
            c_tail: 0.10,
            tc_t: 0.09,
            tail_airfoil_h: crate::cad::AirfoilProfile::default_tail_symmetric(),
            tail_airfoil_v: crate::cad::AirfoilProfile::default_tail_symmetric(),
            cl_alpha_2d: 5.95,
            cl_max_2d: 1.25,
            l_fuse: 0.9,
            d_fuse: 0.11,
            s_wet_fuse: 0.235,
            cd_misc: 0.004,
            q_tail: 1.05,
            aero_simple: Default::default(),
            simple: Default::default(),
            v_stall_req: 10.0,
            rc: 3.5,
            v_y: 12.5,
            phi_turn_deg: 30.0,
            v_turn: 16.0,
            v_launch: 11.0,
            gamma_launch_deg: 10.0,
            a_launch: 1.0,
            eta_p_cr: 0.74,
            eta_p_climb: 0.58,
            eta_mot: 0.85,
            eta_esc: 0.95,
            pw_margin: 1.15,
            ws_margin: 1.0,
            rec_criterion: RecCriterion::MinPower,
            dod: 0.80,
            p_hotel: 14.0,
            tw_static: 0.60,
            d_prop: 0.254,
            m_tip_max: 0.45,
            fm: 0.65,
            p_max_elec: 240.0,
            motor_margin: 1.10,
            prop_pitch: 0.1524,
            prop_slip: 0.20,
            prop_blades: 2,
            components: vec![
                comp(
                    crate::i18n::t("comp.default.payload_camera"),
                    Link::Payload,
                    0.090,
                ),
                comp(
                    crate::i18n::t("comp.default.avionics_fc"),
                    Link::Avionics,
                    0.200,
                ),
                comp(crate::i18n::t("comp.default.battery"), Link::Battery, 0.150),
                comp(crate::i18n::t("comp.default.wing_shell"), Link::Wing, 0.314),
                comp(
                    crate::i18n::t("comp.default.fuse_tail"),
                    Link::FuseTail,
                    0.600,
                ),
                comp(
                    crate::i18n::t("comp.default.pusher_prop"),
                    Link::Propulsion,
                    0.880,
                ),
            ],
            x_root_le: 0.200,
            x_ac_frac: 0.25,
            sm_target: 0.10,
            n_limit: 3.8,
            fs: 1.5,
            sigma_allow: 5.0e8,

            // Multirotor / VTOL varsayılanları (250 mm Quad X)
            mr_frame_size: 0.250,
            mr_arm_count: 4,
            mr_layout: MultirotorLayout::X,
            mr_coaxial: false,
            mr_prop_clearance: 0.010,
            mr_d_prop: 0.127, // 5 inç
            mr_r_plate: 0.035,
            mr_m_frame: 0.120,
            mr_m_motor: 0.030,
            mr_m_esc_tot: 0.030,
            mr_m_fc: 0.040,
            mr_m_misc: 0.050,
            mr_t_max_motor: 7.5,
            mr_v_cruise: 12.0,
            mr_components: default_mr_components(),
            mr_h_lx: 0.0,
            mr_h_wy: 0.0,
            mr_coax_kappa: 1.28,
            mr_flat_plate_area: 0.01,
            mr_profile_power_ratio: 0.15,

            // Multirotor Yapı varsayılanları (16mm OD, 14mm ID karbon boru)
            mr_arm_section: crate::calc::mr_structure::MrArmSectionType::Round,
            mr_arm_material: crate::calc::mr_structure::MrArmMaterialPreset::PultrudedCf,
            mr_arm_d_o: 0.016,
            mr_arm_d_i: 0.014,
            mr_arm_l_override: 0.0,
            mr_arm_sigma_allow: 600.0e6,
            mr_arm_e_modulus: 120.0e9,
            mr_arm_rho: 1550.0,
            mr_arm_n_limit: 2.0,
            mr_arm_fs: 1.5,
            mr_hover_rpm_override: 0.0,
            mr_prop_blades: 2,
            mr_prop_pitch: 0.0,
            opt_user_props: Vec::new(),

            // Batarya Kaynağı varsayılanları
            battery_source: crate::calc::custom_battery::BatterySourceKind::Library,
            generic_battery_template:
                crate::calc::custom_battery::GenericBatteryTemplate::LiIon21700,
            generic_cell: crate::calc::custom_battery::GenericBatteryTemplate::LiIon21700
                .default_cell(),
            custom_cell: crate::calc::custom_battery::CustomCellData::default(),
            custom_pack: crate::calc::custom_battery::CustomPackData::default(),

            // Sihirbaz modu varsayılanları
            ui_level: UiLevel::Simple,
            expert_mode: false,
            wizard_step: 0,
            step_states: Vec::new(),

            // Yarışma şablonu varsayılanları
            competition: crate::competition::ProjectCompetitionConfig::default(),
            calibration: crate::calibration::AppliedCalibration::default(),
            control_surfaces: Vec::new(),
            requirements: DesignRequirements::default(),
            variants: Vec::new(),
            revisions: Vec::new(),
            mission_wind_ms: 0.0,
            mission_wind_dir_deg: 0.0,
        }
    }
}

pub static EX_FIXED_WING: &str = include_str!("../examples/fixed_wing_2kg_1600mm.json");
pub static EX_FLYING_WING: &str = include_str!("../examples/flying_wing_1200mm.json");
pub static EX_QUAD_250: &str = include_str!("../examples/quad_250_x.json");
pub static EX_QUAD_275: &str = include_str!("../examples/quad_275_x.json");
pub static EX_HEXA_550: &str = include_str!("../examples/hexa_550_x.json");
pub static EX_VTOL: &str = include_str!("../examples/vtol_quadplane.json");

/// Örnek projeyi yükler (disk üzerindeki examples/ öncelikli, yoksa gömülü kopya).
pub fn load_example(filename: &str) -> Result<Project, String> {
    let on_disk_paths = [
        std::path::Path::new("examples").join(filename),
        if let Ok(exe) = std::env::current_exe() {
            exe.parent()
                .map(|p| p.join("examples").join(filename))
                .unwrap_or_default()
        } else {
            std::path::PathBuf::new()
        },
    ];

    for path in &on_disk_paths {
        if path.exists() {
            if let Ok(content) = std::fs::read_to_string(path) {
                if let Ok(proj) = Project::from_json(&content) {
                    return Ok(proj);
                }
            }
        }
    }

    let embedded = match filename {
        "fixed_wing_2kg_1600mm.json" => EX_FIXED_WING,
        "flying_wing_1200mm.json" => EX_FLYING_WING,
        "quad_250_x.json" => EX_QUAD_250,
        "quad_275_x.json" => EX_QUAD_275,
        "hexa_550_x.json" => EX_HEXA_550,
        "vtol_quadplane.json" => EX_VTOL,
        _ => return Err(format!("Bilinmeyen örnek dosya: {}", filename)),
    };

    Project::from_json(embedded)
}

impl Project {
    /// Etkin kanat dihedral açısı [°] (girilmemişse platform tipine göre varsayılan).
    pub fn effective_dihedral_deg(&self) -> f64 {
        if let Some(v) = self.wing_dihedral_deg.filter(|v| v.is_finite()) {
            return v.clamp(-15.0, 15.0);
        }
        match self.drone_type {
            DroneType::Multirotor => 0.0,
            DroneType::FlyingWing => 2.0,
            _ => 3.0,
        }
    }

    /// Etkin kanat burulma (washout) açısı [°] (negatif = uçta düşük hücum açısı).
    pub fn effective_twist_deg(&self) -> f64 {
        if let Some(v) = self.wing_twist_deg.filter(|v| v.is_finite()) {
            return v.clamp(-12.0, 6.0);
        }
        match self.drone_type {
            DroneType::Multirotor => 0.0,
            DroneType::FlyingWing => -3.0,
            _ => -2.0,
        }
    }

    /// Sabit kanat pervane pal sayısı (en az 1; varsayılan 2).
    pub fn effective_prop_blades(&self) -> u32 {
        if self.prop_blades > 0 {
            self.prop_blades
        } else {
            crate::propcurves::setup::FW_BLADES
        }
    }

    /// Multirotor pervane hatvesi [m] (girilmemişse model varsayılanı 0.5 × çap).
    pub fn effective_mr_pitch(&self) -> f64 {
        if self.mr_prop_pitch.is_finite() && self.mr_prop_pitch > 0.0 {
            self.mr_prop_pitch
        } else {
            crate::propcurves::setup::MR_PITCH_RATIO * self.mr_d_prop
        }
    }

    /// Kuyruk sürüklemesinde kullanılan t/c'nin profillerden otomatik değeri. Klasik kuyrukta
    /// yatay ve dikey yüzeyin profil t/c'leri alanla ağırlıklandırılır (S_h·tc_h + S_v·tc_v)/(S_h+S_v);
    /// V kuyrukta V profili; uçan kanatta mevcut değer korunur.
    pub fn tail_tc_from_profiles(&self) -> f64 {
        match self.tail_kind {
            TailKind::Conventional => {
                let (th, tv) = (
                    self.tail_airfoil_h.max_thickness(),
                    self.tail_airfoil_v.max_thickness(),
                );
                let (sh, sv) = (self.s_h.max(0.0), self.s_v.max(0.0));
                if sh + sv > 0.0 {
                    (sh * th + sv * tv) / (sh + sv)
                } else {
                    0.5 * (th + tv)
                }
            }
            TailKind::VTail => self.tail_airfoil_v.max_thickness(),
            TailKind::FlyingWing => self.tc_t,
        }
    }

    pub fn set_ui_level(&mut self, level: UiLevel) {
        self.ui_level = level;
        self.sync_ui_level_fields();
    }

    pub fn sync_ui_level_fields(&mut self) {
        self.aero_simple.simple_mode = self.ui_level == UiLevel::Simple;
        self.expert_mode = self.ui_level == UiLevel::Expert;
    }

    /// Görünüm alanlarını, varyantları ve revizyonları `src`
    /// projesinden kopyalar. Geri alma ve varyant geri yükleme bunları korur.
    pub fn copy_view_fields_from(&mut self, src: &Project) {
        self.ui_level = src.ui_level;
        self.expert_mode = src.expert_mode;
        self.aero_simple.simple_mode = src.aero_simple.simple_mode;
        self.wizard_step = src.wizard_step;
        self.step_states = src.step_states.clone();
        self.variants = src.variants.clone();
        self.revisions = src.revisions.clone();
    }

    /// A snapshot must never include previous snapshots, including those from the other list.
    pub(crate) fn snapshot_design(&self) -> Self {
        let mut p = self.clone();
        p.variants.clear();
        p.revisions.clear();
        p
    }

    /// Append rather than replace. The revision number disambiguates repeated names.
    pub fn save_revision(&mut self, name: &str, note: &str) -> Result<(), String> {
        let name = name.trim();
        if name.is_empty() {
            return Err("empty name".into());
        }
        let json = serde_json::to_string(&self.snapshot_design()).map_err(|e| e.to_string())?;
        // A non-finite floating point value would silently turn into null. Never replace
        // active work with a snapshot that could not be read back.
        serde_json::from_str::<Project>(&json).map_err(|e| e.to_string())?;
        let secs = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_err(|e| e.to_string())?
            .as_secs();
        self.revisions.push(ProjectRevision {
            name: name.into(),
            note: note.trim().into(),
            created_utc: crate::support::format_utc_timestamp(secs),
            json,
        });
        Ok(())
    }

    /// Read a standalone design. A damaged or nested snapshot is not a valid revision.
    pub fn revision_project(&self, idx: usize) -> Result<Project, String> {
        let rev = self.revisions.get(idx).ok_or("no such revision")?;
        let v: serde_json::Value = serde_json::from_str(&rev.json).map_err(|e| e.to_string())?;
        if v.get("name").is_none()
            || v.get("drone_type").is_none()
            || v.get("variants").is_some()
            || v.get("revisions").is_some()
        {
            return Err("invalid revision".into());
        }
        Project::from_json(&rev.json)
    }

    /// Restore the selected design in memory, retaining the current file's history and variants.
    /// Nothing changes if reading the target or protecting current work fails.
    pub fn restore_revision(&mut self, idx: usize, backup_name: &str) -> Result<(), String> {
        let mut selected = self.revision_project(idx)?;
        self.save_revision(backup_name, "")?;
        selected.set_ui_level(self.ui_level);
        selected.revisions = std::mem::take(&mut self.revisions);
        selected.variants = std::mem::take(&mut self.variants);
        *self = selected;
        Ok(())
    }

    /// Mevcut tasarımı adlandırılmış varyant olarak saklar (aynı adlı varyant güncellenir).
    /// Liste doluysa (`MAX_VARIANTS`) hata döner.
    pub fn save_variant(&mut self, name: &str) -> Result<(), String> {
        let name = name.trim();
        if name.is_empty() {
            return Err("empty name".into());
        }
        let json = self.snapshot_design().to_json()?;
        if let Some(v) = self.variants.iter_mut().find(|v| v.name == name) {
            v.json = json;
            return Ok(());
        }
        if self.variants.len() >= MAX_VARIANTS {
            return Err("full".into());
        }
        self.variants.push(DesignVariant {
            name: name.to_string(),
            json,
        });
        Ok(())
    }

    /// Varyantın tasarımı (görünüm alanları ve varyant listesi bu projeden).
    pub fn variant_project(&self, idx: usize) -> Result<Project, String> {
        let v = self.variants.get(idx).ok_or("no such variant")?;
        let mut p = Project::from_json(&v.json)?;
        p.copy_view_fields_from(self);
        Ok(p)
    }

    pub fn to_json(&self) -> Result<String, String> {
        serde_json::to_string_pretty(self).map_err(|e| e.to_string())
    }

    /// Kaydedilen içeriğin 64 bit parmak izi ([`crate::fingerprint`]): `to_json` ile aynı
    /// alanları görür ve aynı JSON'u üreten iki proje için aynıdır, ama metin üretmez (sayı
    /// biçimlendirme, kaçış, bellek ayırma yok). Kare başı "proje değişti mi?" sorusu için tam
    /// serileştirmeden çok daha ucuzdur.
    pub fn fingerprint(&self) -> u64 {
        crate::fingerprint::fingerprint(self)
    }

    pub fn from_json(s: &str) -> Result<Project, String> {
        let mut p: Project = serde_json::from_str(s).map_err(|e| e.to_string())?;
        let has_ui_level = serde_json::from_str::<serde_json::Value>(s)
            .ok()
            .and_then(|v| v.as_object().map(|o| o.contains_key("ui_level")))
            .unwrap_or(false);
        if !has_ui_level {
            p.ui_level = if p.expert_mode {
                UiLevel::Expert
            } else if p.aero_simple.simple_mode {
                UiLevel::Simple
            } else {
                UiLevel::Advanced
            };
        }
        p.sync_ui_level_fields();
        // Eski JSON dosyalarında drone_type yoksa ve tail_kind farklıysa uyum sağla:
        if !s.contains("drone_type") {
            match p.tail_kind {
                TailKind::VTail => p.drone_type = DroneType::FixedWingVTail,
                TailKind::FlyingWing => p.drone_type = DroneType::FlyingWing,
                _ => {}
            }
        }
        if p.mr_components.is_empty() {
            p.mr_components = default_mr_components();
        }
        if p.mr_coax_kappa <= 0.0 {
            p.mr_coax_kappa = 1.28;
        }
        if p.mr_flat_plate_area <= 0.0 {
            p.mr_flat_plate_area = 0.01;
        }
        if p.mr_profile_power_ratio <= 0.0 {
            p.mr_profile_power_ratio = 0.15;
        }
        if p.material_id.is_empty() {
            p.material_id = crate::calc::weight::resolve_material_id(&p.material_name).to_string();
        }
        p.mr_arm_count = match p.mr_arm_count {
            3 => 3,
            4 => 4,
            6 => 6,
            8 => 8,
            n if n < 4 => 3,
            n if n < 6 => 4,
            n if n < 8 => 6,
            _ => 8,
        };
        if p.mr_arm_count != 4 && p.mr_layout == MultirotorLayout::H {
            p.mr_layout = MultirotorLayout::X;
        }

        // Katı adım kilidi sıkıştırması: wizard_step = min(wizard_step, max_accessible_idx)
        let lib = crate::calc::Library::embedded();
        let model = crate::calc::evaluate(&p, &lib);
        crate::ui::wizard::clamp_wizard_step(&mut p, &model);

        Ok(p)
    }

    /// Drone türüne göre varsayılan konfigürasyon ayarlarını senkronize eder.
    /// Etkin kontrol yüzeyleri: kullanıcı listesi boşsa platform/kuyruk tipine göre ders
    /// kitabı varsayılanları ([`crate::control_surface::defaults_for_project`]).
    pub fn effective_control_surfaces(&self) -> Vec<crate::control_surface::ControlSurfaceSpec> {
        if self.control_surfaces.is_empty() {
            crate::control_surface::defaults_for_project(self)
        } else {
            self.control_surfaces.clone()
        }
    }

    pub fn set_drone_type(&mut self, dt: DroneType) {
        self.drone_type = dt;
        self.wizard_step = 0;
        self.step_states.clear();
        match dt {
            DroneType::FixedWingConventional => {
                self.tail_kind = TailKind::Conventional;
            }
            DroneType::FixedWingVTail => {
                self.tail_kind = TailKind::VTail;
            }
            DroneType::FlyingWing => {
                self.tail_kind = TailKind::FlyingWing;
            }
            DroneType::Multirotor => {
                if self.mr_components.is_empty() {
                    self.mr_components = default_mr_components();
                }
                // Multirotor bileşenleri tablosunu kontrol et
                if self.components.is_empty() {
                    self.components = vec![
                        comp(crate::i18n::t("comp.default.fc_rx"), Link::Avionics, 0.0),
                        comp(crate::i18n::t("comp.default.battery"), Link::Battery, 0.0),
                        comp(
                            crate::i18n::t("comp.default.fpv_camera_gimbal"),
                            Link::Payload,
                            0.04,
                        ),
                    ];
                }
            }
            DroneType::VtolQuadplane => {
                self.tail_kind = TailKind::Conventional;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn json_roundtrip() {
        let p = Project::default();
        let s = p.to_json().unwrap();
        let q = Project::from_json(&s).unwrap();
        assert_eq!(q.components.len(), p.components.len());
        assert!((q.b - 1.6).abs() < 1e-12);
        assert_eq!(q.drone_type, DroneType::FixedWingConventional);
        assert_eq!(q.mr_arm_count, 4);
        assert!(!q.expert_mode);
        assert_eq!(q.wizard_step, 0);
    }

    #[test]
    fn mission_wind_is_omitted_when_zero_and_round_trips() {
        let mut p = Project::default();
        let s = p.to_json().unwrap();
        assert!(!s.contains("mission_wind"), "zero wind must not be saved");
        assert_eq!(Project::from_json(&s).unwrap().mission_wind_ms, 0.0);
        p.mission_wind_ms = 6.5;
        p.mission_wind_dir_deg = 45.0;
        let q = Project::from_json(&p.to_json().unwrap()).unwrap();
        assert_eq!((q.mission_wind_ms, q.mission_wind_dir_deg), (6.5, 45.0));
    }

    #[test]
    fn expert_mode_and_wizard_serde() {
        let mut p = Project::default();
        p.set_ui_level(UiLevel::Expert);
        p.wizard_step = 4;
        p.step_states = vec![
            WizardStepState::Completed,
            WizardStepState::Completed,
            WizardStepState::NeedsUpdate,
        ];
        let s = p.to_json().unwrap();
        let q = Project::from_json(&s).unwrap();
        assert_eq!(q.ui_level, UiLevel::Expert);
        assert!(q.expert_mode);
        assert!(!q.aero_simple.simple_mode);
        assert_eq!(q.wizard_step, 4);
        assert_eq!(q.step_states.len(), 3);
        assert_eq!(q.step_states[0], WizardStepState::Completed);
        assert_eq!(q.step_states[1], WizardStepState::Completed);
        assert_eq!(q.step_states[2], WizardStepState::NeedsUpdate);

        // Eski JSON dosyalarında expert_mode yoksa varsayılan Simple olmalı
        let old_json = r#"{"name": "Eski JSON"}"#;
        let old_p = Project::from_json(old_json).unwrap();
        assert_eq!(old_p.ui_level, UiLevel::Simple);
        assert!(
            !old_p.expert_mode,
            "Eski JSON için varsayılan uzman modu kapalı (Basit) olmalı"
        );
        assert!(old_p.aero_simple.simple_mode);
        assert_eq!(old_p.wizard_step, 0);
        assert!(old_p.step_states.is_empty());
    }

    #[test]
    fn ui_level_migration_from_old_bools() {
        // 1. expert_mode=true -> Expert (regardless of simple_mode)
        for simple in [true, false] {
            let json =
                format!(r#"{{"expert_mode": true, "aero_simple": {{"simple_mode": {simple}}}}}"#);
            let p = Project::from_json(&json).unwrap();
            assert_eq!(p.ui_level, UiLevel::Expert);
            assert!(p.expert_mode);
            assert!(!p.aero_simple.simple_mode);
        }

        // 2. expert_mode=false, simple_mode=true -> Simple
        let json = r#"{"expert_mode": false, "aero_simple": {"simple_mode": true}}"#;
        let p = Project::from_json(json).unwrap();
        assert_eq!(p.ui_level, UiLevel::Simple);
        assert!(!p.expert_mode);
        assert!(p.aero_simple.simple_mode);

        // 3. expert_mode=false, simple_mode=false -> Advanced
        let json = r#"{"expert_mode": false, "aero_simple": {"simple_mode": false}}"#;
        let p = Project::from_json(json).unwrap();
        assert_eq!(p.ui_level, UiLevel::Advanced);
        assert!(!p.expert_mode);
        assert!(!p.aero_simple.simple_mode);
    }

    #[test]
    fn simple_level_keeps_presets_sync_identical_on_examples() {
        let lib = crate::calc::Library::embedded();
        for file in [
            "fixed_wing_2kg_1600mm.json",
            "flying_wing_1200mm.json",
            "quad_250_x.json",
            "quad_275_x.json",
            "hexa_550_x.json",
            "vtol_quadplane.json",
        ] {
            let mut p = load_example(file).unwrap();
            assert_eq!(p.ui_level, UiLevel::Simple, "{file}");
            assert!(p.aero_simple.simple_mode, "{file}");
            let m_before = crate::calc::evaluate(&p, &lib);
            // The level migration touches only interface fields: the project with the two old
            // flags exactly as saved in the file gives bit-identical results.
            let raw: serde_json::Value = serde_json::from_str(
                &std::fs::read_to_string(std::path::Path::new("examples").join(file))
                    .expect("example file"),
            )
            .unwrap();
            let mut plain = p.clone();
            plain.expert_mode = raw["expert_mode"].as_bool().unwrap_or(false);
            plain.aero_simple.simple_mode =
                raw["aero_simple"]["simple_mode"].as_bool().unwrap_or(true);
            let m_plain = crate::calc::evaluate(&plain, &lib);
            for (a, b, what) in [
                (m_plain.weight.m_mtow, m_before.weight.m_mtow, "MTOW"),
                (m_plain.mr.m_mtow, m_before.mr.m_mtow, "MR MTOW"),
                (
                    m_plain.perf_end.endurance_s,
                    m_before.perf_end.endurance_s,
                    "endurance",
                ),
                (m_plain.cons.v_stall, m_before.cons.v_stall, "V_stall"),
                (m_plain.stab.sm, m_before.stab.sm, "SM"),
            ] {
                assert_eq!(a.to_bits(), b.to_bits(), "{file} {what}");
            }
            let ctx = crate::calc::presets::Ctx::from_model(&p, &m_before, &lib.materials);
            let _ = crate::calc::presets::sync(&mut p, &ctx);
            let m_after = crate::calc::evaluate(&p, &lib);
            assert!(
                (m_before.weight.m_mtow - m_after.weight.m_mtow).abs() < 1e-12,
                "{file} MTOW changed"
            );
            assert!(
                (m_before.mr.m_mtow - m_after.mr.m_mtow).abs() < 1e-12,
                "{file} MR MTOW changed"
            );
            assert!(
                (m_before.perf_end.endurance_s - m_after.perf_end.endurance_s).abs() < 1e-12,
                "{file} endurance changed"
            );
        }
    }

    #[test]
    fn partial_json_uses_defaults() {
        let q = Project::from_json("{\"b\": 1.8}").unwrap();
        assert!((q.b - 1.8).abs() < 1e-12);
        assert!((q.s - 0.32).abs() < 1e-12);
        assert_eq!(q.drone_type, DroneType::FixedWingConventional);
        assert!((q.mr_frame_size - 0.250).abs() < 1e-12);
    }

    #[test]
    fn old_json_without_drone_type_compatibility() {
        let json = r#"{"name": "Eski Proje", "tail_kind": "VTail"}"#;
        let p = Project::from_json(json).unwrap();
        assert_eq!(p.tail_kind, TailKind::VTail);
        assert_eq!(p.drone_type, DroneType::FixedWingVTail);
    }

    #[test]
    fn drone_type_switching() {
        let mut p = Project::default();
        p.set_drone_type(DroneType::FlyingWing);
        assert_eq!(p.tail_kind, TailKind::FlyingWing);
        p.set_drone_type(DroneType::Multirotor);
        assert!(p.drone_type.is_multirotor());
        assert!(!p.drone_type.is_fixed_wing());
    }

    #[test]
    fn generate_and_verify_example_projects() {
        // Verify each distributed example file can be loaded and evaluated without calculation errors
        for filename in &[
            "examples/fixed_wing_2kg_1600mm.json",
            "examples/quad_250_x.json",
            "examples/quad_275_x.json",
            "examples/flying_wing_1200mm.json",
            "examples/vtol_quadplane.json",
        ] {
            let s = std::fs::read_to_string(filename).unwrap();
            let parsed = Project::from_json(&s).unwrap();
            let lib = crate::calc::Library::embedded();
            let model = crate::calc::evaluate(&parsed, &lib);
            for w in &model.warnings {
                if w.sev == crate::calc::Sev::Err {
                    eprintln!("{} ERROR [{}]: {}", filename, w.area_key, w.msg_key);
                }
            }
            assert!(
                model
                    .warnings
                    .iter()
                    .all(|w| w.sev != crate::calc::Sev::Err),
                "Example {} produced calculation errors!",
                filename
            );
        }
    }

    #[test]
    fn test_wizard_step_clamped_on_load_with_invalid_step() {
        // Proje JSON'unda adım 1 (Weight: m_avionics = 0) geçersiz ve wizard_step = 4 kaydedilmiş olsun.
        let mut p = Project::default();
        p.m_avionics = 0.0;
        p.wizard_step = 4;
        let json = p.to_json().unwrap();

        // Yüklendiğinde adım kilitli sınıra (1) düşmeli
        let loaded = Project::from_json(&json).unwrap();
        assert_eq!(
            loaded.wizard_step, 1,
            "Geçersiz adım 1 varken wizard_step 4'ten 1'e sıkıştırılmalıdır"
        );
    }

    #[test]
    fn test_arm_count_sanitized_and_h_layout_restricted() {
        // arm_count 0 olunca 3'e sıkıştırılmalı
        let mut p = Project::default();
        p.mr_arm_count = 0;
        let json = p.to_json().unwrap();
        let loaded = Project::from_json(&json).unwrap();
        assert_eq!(loaded.mr_arm_count, 3);

        // 6 kol ile H düzeni seçilirse X'e düşmeli
        let mut p_h = Project::default();
        p_h.mr_arm_count = 6;
        p_h.mr_layout = MultirotorLayout::H;
        let json_h = p_h.to_json().unwrap();
        let loaded_h = Project::from_json(&json_h).unwrap();
        assert_eq!(loaded_h.mr_arm_count, 6);
        assert_eq!(loaded_h.mr_layout, MultirotorLayout::X);
    }

    #[test]
    fn test_material_name_to_id_backwards_compatibility() {
        let json = r#"{"material_name": "LW-PLA (köpük, akış %50-60)"}"#;
        let p = Project::from_json(json).unwrap();
        assert_eq!(p.material_id, "lw_pla_foamed");
    }

    #[test]
    fn test_wing_airfoil_mutation_does_not_mutate_tail_and_vice_versa() {
        let mut p = Project::default();

        // Başlangıç kuyruk durumunu kaydet
        let orig_tail_kind = p.tail_kind;
        let orig_s_h = p.s_h;
        let orig_s_v = p.s_v;
        let orig_s_vtail = p.s_vtail;
        let orig_l_h = p.l_h;
        let orig_l_v = p.l_v;
        let orig_tc_t = p.tc_t;
        let orig_tail_h_code = p.tail_airfoil_h.naca_code.clone();
        let orig_tail_v_code = p.tail_airfoil_v.naca_code.clone();

        // Kanat profilini ve kalınlığını değiştir
        crate::ui::aero_simple::select_naca_for_wing(&mut p, "4412");
        assert_eq!(p.airfoil.naca_code, "4412");
        assert_eq!(p.tc_w, 0.12);

        // Kuyruk alanlarının ve profilinin ASLA değişmediğini doğrula
        assert_eq!(p.tail_kind, orig_tail_kind);
        assert_eq!(p.s_h, orig_s_h);
        assert_eq!(p.s_v, orig_s_v);
        assert_eq!(p.s_vtail, orig_s_vtail);
        assert_eq!(p.l_h, orig_l_h);
        assert_eq!(p.l_v, orig_l_v);
        assert_eq!(p.tc_t, orig_tc_t);
        assert_eq!(p.tail_airfoil_h.naca_code, orig_tail_h_code);
        assert_eq!(p.tail_airfoil_v.naca_code, orig_tail_v_code);

        // Başlangıç kanat durumunu kaydet
        let orig_b = p.b;
        let orig_s = p.s;
        let orig_taper = p.taper;
        let orig_tc_w = p.tc_w;
        let orig_wing_code = p.airfoil.naca_code.clone();

        // Kuyruk profilini ve kalınlığını değiştir
        crate::ui::aero_simple::select_naca_for_tail(&mut p, "0012");
        assert_eq!(p.tail_airfoil_h.naca_code, "0012");
        assert_eq!(p.tail_airfoil_v.naca_code, "0012");
        assert_eq!(p.tc_t, 0.12);

        // Kanat alanlarının ve profilinin ASLA değişmediğini doğrula
        assert_eq!(p.b, orig_b);
        assert_eq!(p.s, orig_s);
        assert_eq!(p.taper, orig_taper);
        assert_eq!(p.tc_w, orig_tc_w);
        assert_eq!(p.airfoil.naca_code, orig_wing_code);
    }

    #[test]
    fn test_old_project_json_without_tail_airfoils_backwards_compatible() {
        // Eski proje JSON formatı: tail_airfoil_h ve tail_airfoil_v alanları yok
        let old_json = r#"{
            "name": "Eski Tasarım",
            "drone_type": "FixedWingConventional",
            "b": 1.4,
            "s": 0.28,
            "tc_w": 0.12,
            "tc_t": 0.09,
            "airfoil": {
                "name": "NACA 2412",
                "is_naca": true,
                "naca_code": "2412",
                "closed_te": true,
                "num_points": 100,
                "points": []
            }
        }"#;

        let p = Project::from_json(old_json).expect("Eski JSON geriye uyumlu yüklenmeli");
        assert_eq!(p.name, "Eski Tasarım");
        assert_eq!(p.airfoil.naca_code, "2412");
        assert_eq!(p.tc_t, 0.09);
        assert_eq!(p.tail_airfoil_h.naca_code, "0009");
        assert_eq!(p.tail_airfoil_v.naca_code, "0009");
        assert!(!p.tail_airfoil_h.points.is_empty());
        assert!(!p.tail_airfoil_v.points.is_empty());
    }

    #[test]
    fn vtol_tail_kind_roundtrips_through_json() {
        for kind in TailKind::ALL {
            let mut p = load_example("vtol_quadplane.json").unwrap();
            p.tail_kind = kind;
            let json = p.to_json().unwrap();
            let loaded = Project::from_json(&json).unwrap();
            assert_eq!(loaded.drone_type, DroneType::VtolQuadplane);
            assert_eq!(loaded.tail_kind, kind);
        }
    }

    #[test]
    fn revisions_roundtrip_without_nesting_variants_or_other_revisions() {
        let mut p = Project::from_json(r#"{"name":"Eski proje"}"#).unwrap();
        assert!(p.revisions.is_empty());
        assert!(!p.to_json().unwrap().contains("\"revisions\""));
        assert!(p.save_revision("  ", "").is_err());
        p.save_variant("A").unwrap();
        p.save_revision("  Başlangıç  ", " İkinci satır\nöğrenci ")
            .unwrap();
        p.name = "İkinci".into();
        p.save_revision("Başlangıç", "").unwrap();
        p.save_variant("B").unwrap();
        let loaded = Project::from_json(&p.to_json().unwrap()).unwrap();
        assert_eq!(loaded.revisions, p.revisions);
        assert_eq!(loaded.revisions.len(), 2);
        assert_eq!(loaded.revisions[0].name, "Başlangıç");
        assert_eq!(loaded.revisions[0].note, "İkinci satır\nöğrenci");
        assert!(loaded.revisions[0].created_utc.ends_with(" UTC"));
        assert_eq!(loaded.revision_project(0).unwrap().name, "Eski proje");
        assert_eq!(loaded.revision_project(1).unwrap().name, "İkinci");
        assert_eq!(loaded.variant_project(0).unwrap().revisions, p.revisions);
        for json in p
            .revisions
            .iter()
            .map(|r| &r.json)
            .chain(p.variants.iter().map(|v| &v.json))
        {
            let value: serde_json::Value = serde_json::from_str(json).unwrap();
            assert!(value.get("variants").is_none() && value.get("revisions").is_none());
        }
    }

    #[test]
    fn restoring_a_revision_protects_unsaved_edits_and_rejects_bad_data_atomically() {
        let mut p = Project::default();
        let first = p.name.clone();
        p.save_revision("a", "").unwrap();
        p.save_variant("b").unwrap();
        p.name = "unsaved".into();
        p.set_ui_level(UiLevel::Expert);
        p.restore_revision(0, "backup").unwrap();
        assert_eq!(p.name, first);
        assert_eq!(p.ui_level, UiLevel::Expert);
        assert_eq!(p.revisions.len(), 2);
        assert_eq!(p.revision_project(1).unwrap().name, "unsaved");
        assert_eq!(p.variants.len(), 1);
        let before = p.to_json().unwrap();
        assert!(p.restore_revision(20, "backup").is_err());
        assert!(p.restore_revision(1, " ").is_err());
        assert_eq!(before, p.to_json().unwrap());
        for bad in [
            "{",
            "{}",
            r#"{"name":"oops","drone_type":null,"revisions":[]}"#,
        ] {
            p.revisions[0].json = bad.to_owned();
            let before = p.to_json().unwrap();
            assert!(p.restore_revision(0, "backup").is_err());
            assert_eq!(before, p.to_json().unwrap());
        }
    }

    #[test]
    fn variants_save_restore_and_stay_out_of_old_files() {
        let mut p = Project::default();
        // Empty list is not written: old files stay byte-identical.
        assert!(!p.to_json().unwrap().contains("\"variants\""));
        p.save_variant("A 4S").unwrap();
        p.n_series = 6;
        p.save_variant("B 6S").unwrap();
        assert_eq!(p.variants.len(), 2);
        // Snapshots never nest the variant list.
        assert!(p.variants.iter().all(|v| !v.json.contains("\"variants\"")));
        p.wizard_step = 4;
        let a = p.variant_project(0).unwrap();
        assert_eq!(a.n_series, 4);
        assert_eq!(a.variants.len(), 2, "restore keeps the list");
        assert_eq!(a.wizard_step, 4, "restore keeps the wizard position");
        // Same name updates in place; the list is bounded.
        p.n_series = 3;
        p.save_variant("A 4S").unwrap();
        assert_eq!(p.variant_project(0).unwrap().n_series, 3);
        for i in 0..MAX_VARIANTS {
            let _ = p.save_variant(&format!("v{i}"));
        }
        assert_eq!(p.variants.len(), MAX_VARIANTS);
        assert!(p.save_variant("extra").is_err());
        assert!(p.save_variant("  ").is_err());
        let back = Project::from_json(&p.to_json().unwrap()).unwrap();
        assert_eq!(back.variants, p.variants);
    }

    #[test]
    fn competition_config_roundtrips_and_old_json_defaults() {
        let mut p = Project::default();
        p.competition.selected_template_id = "sae_aero_micro".into();
        p.competition
            .set_rule_override("sae_aero_micro", "sae_mic_mtow", 2.5, None, true);
        p.competition.add_custom_rule(
            "sae_aero_micro",
            crate::competition::CompetitionRule {
                id: "custom_1".into(),
                desc_tr: "Özel".into(),
                desc_en: "Custom".into(),
                metric: crate::competition::RuleMetric::PayloadKg,
                comparison: crate::competition::Comparison::Min,
                limit: 0.4,
                limit_max: None,
                severity: crate::competition::Severity::Should,
                enabled: true,
            },
        );
        let json = p.to_json().unwrap();
        let loaded = Project::from_json(&json).unwrap();
        assert_eq!(loaded.competition, p.competition);

        let old = Project::from_json(r#"{"name": "Old"}"#).unwrap();
        assert_eq!(old.competition.selected_template_id, "teknofest_fixed_wing");
        assert!(old.competition.customizations.is_empty());
    }

    #[test]
    fn wing_dihedral_and_twist_defaults_clamp_and_roundtrip() {
        let mut p = Project::default();
        assert!(p.wing_dihedral_deg.is_none());
        assert!(p.wing_twist_deg.is_none());
        assert_eq!(p.effective_dihedral_deg(), 3.0);
        assert_eq!(p.effective_twist_deg(), -2.0);
        let json = p.to_json().unwrap();
        assert!(!json.contains("wing_dihedral_deg"));
        assert!(!json.contains("wing_twist_deg"));

        p.set_drone_type(DroneType::FlyingWing);
        assert_eq!(p.effective_dihedral_deg(), 2.0);
        assert_eq!(p.effective_twist_deg(), -3.0);

        p.set_drone_type(DroneType::Multirotor);
        assert_eq!(p.effective_dihedral_deg(), 0.0);
        assert_eq!(p.effective_twist_deg(), 0.0);

        p.wing_dihedral_deg = Some(25.0);
        p.wing_twist_deg = Some(-20.0);
        assert_eq!(p.effective_dihedral_deg(), 15.0);
        assert_eq!(p.effective_twist_deg(), -12.0);

        p.wing_dihedral_deg = Some(f64::NAN);
        p.wing_twist_deg = Some(f64::INFINITY);
        assert_eq!(p.effective_dihedral_deg(), 0.0);
        assert_eq!(p.effective_twist_deg(), 0.0);

        p.wing_dihedral_deg = Some(4.5);
        p.wing_twist_deg = Some(-2.5);
        let loaded = Project::from_json(&p.to_json().unwrap()).unwrap();
        assert_eq!(loaded.wing_dihedral_deg, Some(4.5));
        assert_eq!(loaded.wing_twist_deg, Some(-2.5));
    }
}
