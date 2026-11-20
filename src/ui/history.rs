// SPDX-License-Identifier: AGPL-3.0-or-later
//! Proje düzenlemeleri için geri al / yinele (Ctrl+Z / Ctrl+Y).
//!
//! Anlık görüntü tabanlıdır: her kayıt projenin bir JSON kopyasıdır (`Project::to_json`). Kare
//! döngüsü zaten her karede projeyi serileştirdiği için ek iş yalnızca değişiklik olan karelerde
//! yapılır. Sürekli düzenlemeler (kaydırıcıyı sürüklemek, bir sayıyı yazmak) tek adımda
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

/// Geri almanın görmezden geldiği görünüm alanları (sihirbaz konumu, arayüz seviyesi)
/// nötrlenmiş tasarım anahtarı. Yalnız düzenleme olan karelerde çağrılır.
pub fn design_key(p: &crate::project::Project) -> String {
    let mut c = p.clone();
    keep_view_fields(&mut c, &crate::project::Project::default());
    c.to_json().unwrap_or_default()
}

/// `dst` içindeki görünüm alanlarını `src` içindekilerle değiştirir (geri alma bunları korur).
pub fn keep_view_fields(dst: &mut crate::project::Project, src: &crate::project::Project) {
    dst.ui_level = src.ui_level;
    dst.expert_mode = src.expert_mode;
    dst.aero_simple.simple_mode = src.aero_simple.simple_mode;
    dst.wizard_step = src.wizard_step;
    dst.step_states = src.step_states.clone();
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
