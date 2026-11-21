// SPDX-License-Identifier: AGPL-3.0-or-later
//! Proje düzenlemeleri için geri al / yinele (Ctrl+Z / Ctrl+Y).
//!
//! Anlık görüntü tabanlıdır: her kayıt projenin bir JSON kopyasıdır (`Project::to_json`). Kare
//! döngüsü projeyi her karede serileştirmez: [`ChangeTracker`] önce ucuz bir parmak izine bakar,
//! tam JSON'u yalnız değişiklik olan karelerde üretir. Sürekli düzenlemeler (kaydırıcıyı sürüklemek, bir sayıyı yazmak) tek adımda
//! birleştirilir: etkileşim sürerken ya da son değişiklikten bu yana `window` saniye geçmeden
//! gelen değişiklik yeni adım açmaz. Yığın `cap` kayıtla sınırlıdır; proje açılınca temizlenir.
use std::collections::VecDeque;

/// Varsayılan en çok geri alma adımı.
pub const DEFAULT_CAP: usize = 64;
/// Varsayılan birleştirme penceresi [s].
pub const DEFAULT_WINDOW_S: f64 = 0.8;

/// Geri al / yinele yığını (saf veri yapısı; arayüzden bağımsız test edilir).
#[derive(Clone, Debug)]
pub struct History {
    undo: VecDeque<String>,
    redo: Vec<String>,
    cap: usize,
    window_s: f64,
    /// Son kaydedilen değişikliğin zamanı ve o andaki etkileşimin kimliği.
    last_edit: Option<(f64, Option<u64>)>,
}

impl Default for History {
    fn default() -> Self {
        Self::new(DEFAULT_CAP, DEFAULT_WINDOW_S)
    }
}

impl History {
    pub fn new(cap: usize, window_s: f64) -> Self {
        Self {
            undo: VecDeque::new(),
            redo: Vec::new(),
            cap: cap.max(1),
            window_s: window_s.max(0.0),
            last_edit: None,
        }
    }

    /// Bir düzenleme gözlendi. `before`: düzenlemeden önceki anlık görüntü; `now`: zaman [s];
    /// `gesture`: süren etkileşimin kimliği (basılı tutulan fare tuşunun basılma anı ya da odaktaki
    /// metin kutusu); aynı kimlikle gelen değişiklikler, aradaki süre ne olursa olsun tek adımdır.
    /// Yeni adım açıldıysa `true` döner (birleştirildiyse `false`). Her düzenleme yinele yığınını
    /// temizler.
    pub fn record(&mut self, before: String, now: f64, gesture: Option<u64>) -> bool {
        self.redo.clear();
        let coalesce = match self.last_edit {
            Some((t, last)) => {
                (gesture.is_some() && gesture == last) || (now - t).abs() < self.window_s
            }
            None => false,
        };
        self.last_edit = Some((now, gesture));
        if coalesce && !self.undo.is_empty() {
            return false;
        }
        self.undo.push_back(before);
        while self.undo.len() > self.cap {
            self.undo.pop_front();
        }
        true
    }

    /// Bir sonraki düzenlemenin kesinlikle yeni adım açmasını sağlar (ör. menüden yapılan eylem).
    pub fn break_group(&mut self) {
        self.last_edit = None;
    }

    /// Geri al: `current` yinele yığınına gider, önceki anlık görüntü döner.
    pub fn undo(&mut self, current: String) -> Option<String> {
        let prev = self.undo.pop_back()?;
        self.redo.push(current);
        self.last_edit = None;
        Some(prev)
    }

    /// Yinele: `current` geri al yığınına gider, sonraki anlık görüntü döner.
    pub fn redo(&mut self, current: String) -> Option<String> {
        let next = self.redo.pop()?;
        self.undo.push_back(current);
        while self.undo.len() > self.cap {
            self.undo.pop_front();
        }
        self.last_edit = None;
        Some(next)
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }

    pub fn undo_len(&self) -> usize {
        self.undo.len()
    }

    pub fn redo_len(&self) -> usize {
        self.redo.len()
    }

    /// Proje yüklenince / yeni proje açılınca.
    pub fn clear(&mut self) {
        self.undo.clear();
        self.redo.clear();
        self.last_edit = None;
    }
}

/// Kare başı değişiklik gözlemcisinin sonucu.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Observed {
    /// İlk gözlem (açılış, proje yükleme, geçmiş sıfırlama): karşılaştırılacak önceki durum yok.
    First,
    /// Proje bir önceki gözlemden beri değişmedi.
    Unchanged,
    /// Proje değişti; `before` bir önceki gözlemdeki JSON anlık görüntüsüdür.
    Changed { before: String },
}

/// Projenin kare başında değişip değişmediğini ucuz bir parmak iziyle
/// ([`crate::project::Project::fingerprint`]) anlar. Tam JSON serileştirmesi yalnız proje
/// gerçekten değiştiğinde (ya da ilk gözlemde) yapılır; böylece boşta geçen karelerde metin
/// üretilmez ama geri al yığını yine bir önceki durumun tam anlık görüntüsünü alır.
#[derive(Clone, Debug, Default)]
pub struct ChangeTracker {
    json: String,
    hash: u64,
}

impl ChangeTracker {
    /// Projeyi gözlemler; değiştiyse önceki anlık görüntüyü döndürür ve yenisini saklar.
    pub fn observe(&mut self, p: &crate::project::Project) -> Observed {
        let hash = p.fingerprint();
        if self.json.is_empty() {
            self.sync_with(p, hash);
            return Observed::First;
        }
        if hash == self.hash {
            return Observed::Unchanged;
        }
        let before = std::mem::take(&mut self.json);
        self.sync_with(p, hash);
        Observed::Changed { before }
    }

    /// Projenin şu anki halini "görüldü" sayar (ör. geri alınan anlık görüntü yüklendiğinde).
    pub fn sync(&mut self, p: &crate::project::Project) {
        self.sync_with(p, p.fingerprint());
    }

    fn sync_with(&mut self, p: &crate::project::Project, hash: u64) {
        self.json = p.to_json().unwrap_or_default();
        self.hash = hash;
    }

    /// Bir sonraki gözlemi yeniden "ilk" yapar (yeni proje, proje açma).
    pub fn reset(&mut self) {
        self.json.clear();
        self.hash = 0;
    }

    /// Son gözlenen durumun parmak izi (sonuç önbelleklerinin eskiyip eskimediği için).
    pub fn hash(&self) -> u64 {
        self.hash
    }

    /// Son gözlenen durumun JSON anlık görüntüsü (boşsa henüz gözlem yok).
    pub fn json(&self) -> &str {
        &self.json
    }
}

/// Geri almanın görmezden geldiği görünüm alanları (sihirbaz konumu, arayüz seviyesi,
/// kayıtlı varyantlar) nötrlenmiş tasarım anahtarı. Yalnız düzenleme olan karelerde çağrılır.
pub fn design_key(p: &crate::project::Project) -> String {
    let mut c = p.clone();
    keep_view_fields(&mut c, &crate::project::Project::default());
    c.to_json().unwrap_or_default()
}

/// `dst` içindeki görünüm alanlarını ve varyant listesini `src` içindekilerle değiştirir (geri
/// alma bunları korur; varyant kaydetmek geri alma adımı değildir).
pub fn keep_view_fields(dst: &mut crate::project::Project, src: &crate::project::Project) {
    dst.copy_view_fields_from(src);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn s(x: &str) -> String {
        x.to_string()
    }

    #[test]
    fn separate_edits_make_separate_steps() {
        let mut h = History::new(10, 0.5);
        assert!(h.record(s("a"), 0.0, None));
        assert!(h.record(s("b"), 2.0, None));
        assert_eq!(h.undo_len(), 2);
        assert_eq!(h.undo(s("c")).as_deref(), Some("b"));
        assert_eq!(h.undo(s("b")).as_deref(), Some("a"));
        assert_eq!(h.undo(s("a")), None);
        assert_eq!(h.redo(s("a")).as_deref(), Some("b"));
        assert_eq!(h.redo(s("b")).as_deref(), Some("c"));
        assert!(!h.can_redo());
    }

    #[test]
    fn slider_drag_coalesces_into_one_step() {
        let mut h = History::new(10, 0.5);
        // A long drag: many changes, frames 16 ms apart, then pauses longer than the window
        // while the button is still held.
        assert!(h.record(s("v0"), 0.0, Some(7)));
        for i in 1..200 {
            let t = i as f64 * 0.016 + if i > 100 { 3.0 } else { 0.0 };
            assert!(!h.record(format!("v{i}"), t, Some(7)));
        }
        assert_eq!(h.undo_len(), 1);
        assert_eq!(h.undo(s("v200")).as_deref(), Some("v0"));
    }

    #[test]
    fn two_separate_drags_are_two_steps() {
        let mut h = History::new(10, 0.5);
        assert!(h.record(s("a"), 0.0, Some(1)));
        assert!(!h.record(s("b"), 0.1, Some(1)));
        // A new press (different gesture id) after the window: a new step.
        assert!(h.record(s("c"), 5.0, Some(2)));
        assert_eq!(h.undo_len(), 2);
    }

    #[test]
    fn quick_typing_coalesces_but_a_pause_splits() {
        let mut h = History::new(10, 0.5);
        assert!(h.record(s("1"), 0.0, None));
        assert!(!h.record(s("12"), 0.2, None));
        assert!(!h.record(s("123"), 0.4, None));
        assert!(h.record(s("1234"), 2.0, None));
        assert_eq!(h.undo_len(), 2);
    }

    #[test]
    fn undo_breaks_the_group() {
        let mut h = History::new(10, 10.0);
        h.record(s("a"), 0.0, Some(1));
        assert_eq!(h.undo(s("b")).as_deref(), Some("a"));
        // A new edit right after undo is a new step and drops the redo entry.
        assert!(h.record(s("a"), 0.1, Some(1)));
        assert!(!h.can_redo());
    }

    #[test]
    fn stack_is_bounded_and_drops_oldest() {
        let mut h = History::new(5, 0.0);
        for i in 0..20 {
            assert!(h.record(format!("s{i}"), i as f64, None));
        }
        assert_eq!(h.undo_len(), 5);
        let mut last = None;
        let mut cur = s("now");
        while let Some(prev) = h.undo(cur.clone()) {
            cur = prev.clone();
            last = Some(prev);
        }
        assert_eq!(last.as_deref(), Some("s15"));
        assert_eq!(h.redo_len(), 5);
        // Redo is bounded by the same cap when it refills the undo stack.
        for _ in 0..5 {
            cur = h.redo(cur).unwrap();
        }
        assert_eq!(cur, "now");
        assert_eq!(h.undo_len(), 5);
    }

    #[test]
    fn clear_empties_both_stacks() {
        let mut h = History::default();
        h.record(s("a"), 0.0, None);
        h.undo(s("b"));
        h.record(s("c"), 5.0, None);
        h.clear();
        assert!(!h.can_undo() && !h.can_redo());
    }

    /// The old frame loop compared full JSON strings; the tracker must flag exactly the same
    /// frames (changed / unchanged) and hand back the same "before" snapshot.
    #[test]
    fn tracker_flags_the_same_frames_as_full_json_comparison() {
        use crate::project::{DroneType, Project};
        let mut p = Project::default();
        let mut t = ChangeTracker::default();
        assert_eq!(t.observe(&p), Observed::First);
        assert_eq!(t.json(), p.to_json().unwrap());
        let mut prev_json = p.to_json().unwrap();
        // A scripted run of edits, view-only changes and idle frames.
        let edits: Vec<fn(&mut Project)> = vec![
            |_| {},
            |p| p.b += 0.1,
            |_| {},
            |p| p.wizard_step = 2,
            |p| p.name = "renamed".into(),
            |p| p.b -= 0.1,
            |p| p.m_payload = 0.35,
            |p| p.m_payload = 0.35,
            |p| p.set_drone_type(DroneType::FlyingWing),
            |p| p.control_surfaces = p.effective_control_surfaces(),
            |p| p.control_surfaces[0].chord_frac = 0.3,
            |p| p.v_cr = -0.0,
            |p| p.v_cr = 0.0,
            |_| {},
        ];
        for (i, edit) in edits.iter().enumerate() {
            edit(&mut p);
            let cur_json = p.to_json().unwrap();
            let got = t.observe(&p);
            if cur_json == prev_json {
                assert_eq!(got, Observed::Unchanged, "step {i}");
            } else {
                assert_eq!(
                    got,
                    Observed::Changed {
                        before: prev_json.clone()
                    },
                    "step {i}"
                );
            }
            assert_eq!(t.json(), cur_json, "step {i}");
            prev_json = cur_json;
        }
    }

    #[test]
    fn tracker_sync_and_reset() {
        let mut p = crate::project::Project::default();
        let mut t = ChangeTracker::default();
        assert_eq!(t.observe(&p), Observed::First);
        // An undo restores a snapshot and syncs: the next frame is not a new edit.
        p.b += 0.2;
        t.sync(&p);
        assert_eq!(t.observe(&p), Observed::Unchanged);
        assert_eq!(t.hash(), p.fingerprint());
        // Opening a project resets: the next observation is a first one, not an edit.
        t.reset();
        p.b += 0.2;
        assert_eq!(t.observe(&p), Observed::First);
        assert_eq!(t.observe(&p), Observed::Unchanged);
    }

    #[test]
    fn fingerprint_follows_saved_content_only() {
        let a = crate::project::Project::default();
        let mut b = a.clone();
        assert_eq!(a.fingerprint(), b.fingerprint());
        b.s += 1e-9;
        assert_ne!(a.fingerprint(), b.fingerprint());
        // Every example: the fingerprint agrees with JSON equality, both for two independent
        // loads of the same file and for a save/load round trip (which may normalise fields).
        for f in [
            "fixed_wing_2kg_1600mm.json",
            "flying_wing_1200mm.json",
            "hexa_550_x.json",
            "quad_250_x.json",
            "quad_275_x.json",
            "vtol_quadplane.json",
        ] {
            let p = crate::project::load_example(f).unwrap();
            let again = crate::project::load_example(f).unwrap();
            assert_eq!(p.to_json().unwrap(), again.to_json().unwrap(), "{f}");
            assert_eq!(p.fingerprint(), again.fingerprint(), "{f}");
            let q = crate::project::Project::from_json(&p.to_json().unwrap()).unwrap();
            assert_eq!(
                p.to_json().unwrap() == q.to_json().unwrap(),
                p.fingerprint() == q.fingerprint(),
                "{f}"
            );
        }
    }

    /// Per-frame cost of the change check, old path (pretty JSON + string compare every frame)
    /// versus the tracker, on an example and on a large project (the example with eight saved
    /// design variants). Prints the numbers; run with
    /// `cargo test --lib frame_change_check_cost -- --ignored --nocapture` (ideally with
    /// `CARGO_PROFILE_DEV_OPT_LEVEL=3`; the release test build does not compile the egui debug
    /// tests).
    #[test]
    #[ignore]
    fn frame_change_check_cost() {
        use std::time::Instant;
        let n = 2000;
        let per_frame = |t: Instant| t.elapsed().as_secs_f64() * 1e6 / n as f64;
        let mut p = crate::project::load_example("vtol_quadplane.json").unwrap();
        for size in ["example", "large"] {
            if size == "large" {
                for i in 0..8 {
                    p.b += 0.01;
                    p.save_variant(&format!("v{i}")).unwrap();
                }
            }
            let json_len = p.to_json().unwrap().len();
            let mut prev = p.to_json().unwrap();
            let mut same = 0usize;
            let t0 = Instant::now();
            for _ in 0..n {
                let cur = p.to_json().unwrap_or_default();
                same += usize::from(cur == prev);
                prev = cur;
            }
            let old_us = per_frame(t0);
            let mut t = ChangeTracker::default();
            t.observe(&p);
            let t1 = Instant::now();
            for _ in 0..n {
                same += usize::from(t.observe(&p) == Observed::Unchanged);
            }
            let idle_us = per_frame(t1);
            assert_eq!(same, 2 * n);
            // A frame right after an edit: fingerprint + one full JSON for the undo snapshot.
            let t2 = Instant::now();
            for i in 0..n {
                p.b += if i % 2 == 0 { 1e-6 } else { -1e-6 };
                std::hint::black_box(t.observe(&p));
            }
            let edit_us = per_frame(t2);
            eprintln!(
                "{size} ({json_len} B JSON): old {old_us:.1} us/frame; new idle frame {idle_us:.1} us ({:.0}x less), new edit frame {edit_us:.1} us",
                old_us / idle_us
            );
        }
    }

    #[test]
    fn design_key_ignores_view_fields() {
        let mut p = crate::project::Project::default();
        let k0 = design_key(&p);
        p.wizard_step = 3;
        p.set_ui_level(crate::project::UiLevel::Expert);
        assert_eq!(design_key(&p), k0);
        p.b += 0.1;
        assert_ne!(design_key(&p), k0);
    }
}
