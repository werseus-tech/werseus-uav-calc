// SPDX-License-Identifier: AGPL-3.0-or-later
//! Read-only project checks and report export without opening a native window.
use std::path::Path;
use werseus_uav_calc::{
    calc::{self, Library, Sev},
    i18n::{self, Lang},
    project::Project,
    report_pack::{self, ReportTemplate},
};
const HELP: &str = "werseus-uav-calc --check PROJECT.json [--lang tr|en] [--report DIRECTORY] [--template teknofest|sae|suas]";

pub fn run(args: &[String]) -> Result<String, String> {
    if args == ["--help"] || args == ["-h"] {
        return Ok(HELP.into());
    }
    let [cmd, input, rest @ ..] = args else {
        return Err(HELP.into());
    };
    if cmd != "--check" || rest.len() % 2 != 0 {
        return Err(HELP.into());
    }
    let mut lang = Lang::Tr;
    let mut output = None;
    let mut template = ReportTemplate::Teknofest;
    let (pairs, _) = rest.as_chunks::<2>();
    for [key, value] in pairs {
        match (key.as_str(), value.as_str()) {
            ("--lang", "tr") => lang = Lang::Tr,
            ("--lang", "en") => lang = Lang::En,
            ("--report", s) if !s.is_empty() => output = Some(Path::new(s)),
            ("--template", "teknofest") => template = ReportTemplate::Teknofest,
            ("--template", "sae") => template = ReportTemplate::SaeAero,
            ("--template", "suas") => template = ReportTemplate::Suas,
            _ => return Err(HELP.into()),
        }
    }
    let raw = std::fs::read_to_string(input).map_err(|e| format!("{input}: {e}"))?;
    let p = Project::from_json(&raw)?;
    let lib = Library::embedded();
    i18n::with_lang(lang, || {
        let model = calc::evaluate(&p, &lib);
        let messages: Vec<_> = model
            .warnings
            .iter()
            .map(|w| {
                serde_json::json!({
                    "level":match w.sev {Sev::Info=>"info",Sev::Warn=>"warning",Sev::Err=>"error"},
                    "area":w.area_name(),"message":w.text(),"key":w.msg_key
                })
            })
            .collect();
        let package = output
            .map(|dir| {
                std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
                report_pack::write_package_with_library(
                    &lib,
                    dir,
                    &p,
                    &model,
                    lang,
                    template,
                    &Default::default(),
                )
            })
            .transpose()?;
        Ok(serde_json::json!({
            "version":env!("CARGO_PKG_VERSION"),"project":p.name,"library":"embedded",
            "warnings":messages,"report":package,
            "has_errors":model.warnings.iter().any(|w|matches!(w.sev,Sev::Err))
        })
        .to_string())
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn examples_load_offline_and_do_not_change() {
        let mut count = 0;
        for entry in std::fs::read_dir("examples").unwrap() {
            let file = entry.unwrap().path();
            if file.extension().is_none_or(|x| x != "json") {
                continue;
            }
            let before = std::fs::read(&file).unwrap();
            for lang in ["en", "tr"] {
                let result = run(&[
                    "--check".into(),
                    file.display().to_string(),
                    "--lang".into(),
                    lang.into(),
                ])
                .unwrap();
                let doc: serde_json::Value = serde_json::from_str(&result).unwrap();
                assert!(doc["warnings"].is_array());
                assert!(doc["report"].is_null());
            }
            assert_eq!(std::fs::read(&file).unwrap(), before);
            count += 1;
        }
        assert!(count >= 6);
    }
    #[test]
    fn malformed_input_does_not_create_reports() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("broken.json");
        std::fs::write(&path, "{").unwrap();
        let output = dir.path().join("out");
        assert!(
            run(&[
                "--check".into(),
                path.display().to_string(),
                "--report".into(),
                output.display().to_string()
            ])
            .is_err()
        );
        assert!(!output.exists());
        assert!(
            run(&[
                "--check".into(),
                "missing".into(),
                "--lang".into(),
                "xx".into()
            ])
            .is_err()
        );
    }
}
