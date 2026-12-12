// SPDX-License-Identifier: AGPL-3.0-or-later
//! Independent, verified snapshots. They never become the Save target.
use super::{App, Project, t};
use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const PERIOD: Duration = Duration::from_secs(60);
const KEEP: usize = 3;

fn stamp() -> String {
    format!(
        "{:020}-{}",
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_micros(),
        std::process::id()
    )
}

fn publish(path: &Path, text: &str, project: bool) -> Result<(), String> {
    let dir = path.parent().ok_or("Missing directory")?;
    fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    let tmp = dir.join(format!(".werseus-{}.tmp", stamp()));
    let mut f = File::create_new(&tmp).map_err(|e| e.to_string())?;
    let result = (|| {
        f.write_all(text.as_bytes())
            .and_then(|_| f.sync_all())
            .map_err(|e| e.to_string())?;
        drop(f);
        let checked = fs::read_to_string(&tmp).map_err(|e| e.to_string())?;
        if checked != text {
            return Err("Snapshot readback failed".to_string());
        }
        if project {
            Project::from_json(&checked)?;
        }
        fs::rename(&tmp, path).map_err(|e| e.to_string())?;
        #[cfg(unix)]
        File::open(dir)
            .and_then(|d| d.sync_all())
            .map_err(|e| e.to_string())?;
        Ok(())
    })();
    if result.is_err() {
        let _ = fs::remove_file(tmp);
    }
    result
}

pub(super) fn save_project(path: &Path, p: &Project) -> Result<(), String> {
    let json = p.to_json()?;
    Project::from_json(&json)?;
    if path.exists() {
        let prev = fs::read_to_string(path).map_err(|e| e.to_string())?;
        if prev != json && Project::from_json(&prev).is_ok() {
            let mut bak = path.as_os_str().to_os_string();
            bak.push(".bak");
            publish(Path::new(&bak), &prev, true)?;
        }
    }
    publish(path, &json, true)
}

#[derive(Default)]
pub(super) struct Recovery {
    root: Option<PathBuf>,
    session: String,
    recent: Vec<PathBuf>,
    available: Vec<(PathBuf, String)>,
    pub restored: Option<PathBuf>,
    last: Option<u64>,
    due: Option<Instant>,
    pub open: bool,
}

fn snapshots(dir: &Path) -> Vec<PathBuf> {
    let mut v: Vec<_> = fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter(|f| f.file_type().is_ok_and(|t| t.is_file()))
        .map(|f| f.path())
        .filter(|p| p.extension().is_some_and(|x| x == "json"))
        .collect();
    v.sort_by(|a, b| b.cmp(a));
    v
}

impl Recovery {
    pub fn start(root: PathBuf) -> Self {
        let recent = fs::read(root.join("recent.json"))
            .ok()
            .and_then(|b| serde_json::from_slice::<Vec<PathBuf>>(&b).ok())
            .unwrap_or_default();
        let mut r = Self {
            root: Some(root),
            recent,
            session: stamp(),
            ..Self::default()
        };
        r.refresh();
        r.open = !r.available.is_empty();
        r
    }

    fn refresh(&mut self) {
        let Some(root) = &self.root else { return };
        self.available.clear();
        for entry in fs::read_dir(root).into_iter().flatten().flatten() {
            if !entry.file_type().is_ok_and(|t| t.is_dir()) {
                continue;
            }
            let dir = entry.path();
            if dir.join("saved").exists() {
                continue;
            }
            for path in snapshots(&dir) {
                let Ok(text) = fs::read_to_string(&path) else {
                    continue;
                };
                let Ok(project) = Project::from_json(&text) else {
                    continue;
                };
                let secs = path
                    .metadata()
                    .ok()
                    .and_then(|m| m.modified().ok())
                    .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
                    .unwrap_or_default()
                    .as_secs();
                let label = format!(
                    "{} · {}",
                    project.name,
                    crate::support::format_utc_timestamp(secs)
                );
                self.available.push((path, label));
            }
        }
        self.available
            .sort_by(|a, b| b.0.file_name().cmp(&a.0.file_name()));
    }

    pub fn reset(&mut self, p: &Project) {
        self.restored = None;
        self.session = stamp();
        self.due = None;
        self.last = Some(p.fingerprint());
    }

    pub fn remember(&mut self, path: &Path) -> Result<(), String> {
        let Some(root) = &self.root else {
            return Ok(());
        };
        self.recent.retain(|p| p != path);
        self.recent.insert(0, path.to_owned());
        self.recent.truncate(8);
        publish(
            &root.join("recent.json"),
            &serde_json::to_string(&self.recent).map_err(|e| e.to_string())?,
            false,
        )
    }

    pub fn saved(&mut self, path: &Path, p: &Project) -> Result<(), String> {
        if let Some(root) = &self.root {
            let dir = root.join(&self.session);
            if dir.is_dir() {
                publish(&dir.join("saved"), "ok", false)?;
            }
            if let Some(old) = self.restored.as_ref().and_then(|p| p.parent()) {
                if old.parent() == Some(root.as_path()) && old.is_dir() {
                    publish(&old.join("saved"), "ok", false)?;
                }
            }
        }
        self.reset(p);
        self.remember(path)
    }

    fn snapshot(&mut self, p: &Project) -> Result<(), String> {
        let Some(root) = &self.root else {
            return Ok(());
        };
        let dir = root.join(&self.session);
        let file = dir.join(format!("{}.json", stamp()));
        publish(&file, &p.to_json()?, true)?;
        self.last = Some(p.fingerprint());
        let mut good = 0;
        for path in snapshots(&dir) {
            if fs::read_to_string(&path)
                .ok()
                .and_then(|s| Project::from_json(&s).ok())
                .is_some()
            {
                good += 1;
                if good > KEEP {
                    fs::remove_file(&path).map_err(|e| e.to_string())?;
                }
            }
        }
        Ok(())
    }

    pub fn flush(&mut self, p: &Project) -> Result<(), String> {
        if self.root.is_some() && self.last.is_some_and(|last| last != p.fingerprint()) {
            self.snapshot(p)?;
        }
        Ok(())
    }

    fn tick(&mut self, p: &Project, hash: u64, now: Instant) -> Result<Option<Duration>, String> {
        if self.root.is_none() {
            return Ok(None);
        }
        if *self.last.get_or_insert(hash) == hash {
            self.due = None;
            return Ok(None);
        }
        let deadline = *self.due.get_or_insert(now + PERIOD);
        if now >= deadline {
            self.due = Some(now + PERIOD);
            self.snapshot(p)?;
            self.due = None;
            return Ok(None);
        }
        Ok(Some(deadline - now))
    }
}

impl App {
    pub(super) fn project_files_menu(&mut self, ui: &mut egui::Ui) {
        ui.menu_button(t("recovery.recent"), |ui| {
            if self.recovery.recent.is_empty() {
                ui.weak(t("recovery.empty"));
            }
            for path in self.recovery.recent.clone() {
                if ui.button(path.display().to_string()).clicked() {
                    self.open_path(path, false);
                    ui.close();
                }
            }
        });
        if ui.button(t("recovery.title")).clicked() {
            self.recovery.refresh();
            self.recovery.open = true;
            ui.close();
        }
    }

    pub(super) fn recovery_window(&mut self, ctx: &egui::Context) {
        if !self.recovery.open {
            return;
        }
        let mut chosen = None;
        let mut open = true;
        egui::Window::new(t("recovery.title"))
            .open(&mut open)
            .resizable(true)
            .vscroll(true)
            .show(ctx, |ui| {
                ui.set_max_width(470.0);
                ui.label(t("recovery.hint"));
                if self.recovery.available.is_empty() {
                    ui.weak(t("recovery.empty"));
                }
                for (path, label) in &self.recovery.available {
                    if ui
                        .button(label.as_str())
                        .on_hover_text(path.display().to_string())
                        .clicked()
                    {
                        chosen = Some(path.clone());
                    }
                }
            });
        self.recovery.open = open;
        if let Some(path) = chosen {
            self.open_path(path, true);
        }
    }

    pub(super) fn autosave(&mut self, ctx: &egui::Context) {
        match self
            .recovery
            .tick(&self.project, self.changes.hash(), Instant::now())
        {
            Ok(Some(delay)) => ctx.request_repaint_after(delay),
            Ok(None) => (),
            Err(e) => {
                self.status = format!("{} {e}", t("recovery.failed"));
                ctx.request_repaint_after(PERIOD);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn only_dirty_projects_rotate_and_can_recover() {
        let dir = tempfile::tempdir().unwrap();
        let mut r = Recovery::start(dir.path().into());
        let mut p = Project::default();
        let now = Instant::now();
        assert_eq!(r.tick(&p, p.fingerprint(), now).unwrap(), None);
        for i in 0..5 {
            p.name = format!("demo {i}");
            assert_eq!(r.tick(&p, p.fingerprint(), now).unwrap(), Some(PERIOD));
            r.tick(&p, p.fingerprint(), now + PERIOD).unwrap();
        }
        let other = Recovery::start(dir.path().into());
        assert_eq!(other.available.len(), 3);
        assert!(other.open);
        assert_eq!(
            Project::from_json(&fs::read_to_string(&other.available[0].0).unwrap())
                .unwrap()
                .name,
            "demo 4"
        );
        r.saved(&dir.path().join("user.json"), &p).unwrap();
        assert!(!Recovery::start(dir.path().into()).open);
    }

    #[test]
    fn corrupt_snapshot_skipped_and_recovered_copy_retired_on_save() {
        let dir = tempfile::tempdir().unwrap();
        let mut r = Recovery::start(dir.path().into());
        let p = Project::default();
        r.snapshot(&p).unwrap();
        fs::write(dir.path().join(&r.session).join("bad.json"), "{").unwrap();
        let mut next = Recovery::start(dir.path().into());
        assert_eq!(next.available.len(), 1);
        next.restored = Some(next.available[0].0.clone());
        next.saved(&dir.path().join("manual.json"), &p).unwrap();
        assert!(!Recovery::start(dir.path().into()).open);
    }

    #[test]
    fn previous_manual_save_survives_and_invalid_data_cannot_replace_it() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("design.json");
        let mut p = Project::default();
        save_project(&path, &p).unwrap();
        let first = fs::read_to_string(&path).unwrap();
        p.name = "revision".into();
        save_project(&path, &p).unwrap();
        assert_eq!(
            fs::read_to_string(dir.path().join("design.json.bak")).unwrap(),
            first
        );
        assert!(publish(&path, "{", true).is_err());
        assert_eq!(fs::read_to_string(&path).unwrap(), p.to_json().unwrap());
    }
}
