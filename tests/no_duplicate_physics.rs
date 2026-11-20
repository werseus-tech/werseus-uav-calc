// SPDX-License-Identifier: AGPL-3.0-or-later

use std::fs;
use std::path::{Path, PathBuf};

/// Legitimate exceptions to the duplicate-physics scan (`path_prefix`, `reason`).
const ALLOWLIST: &[(&str, &str)] = &[
    ("src/physics/", "canonical shared physics module"),
    (
        "src/export/xlsx.rs",
        "Excel formula strings and cell annotation text",
    ),
    (
        "src/ui/formulas.rs",
        "UI formula display text and unit conversion",
    ),
    (
        "src/formulas/registry.rs",
        "formula display text with substituted constants",
    ),
    ("src/ui/geometry.rs", "UI unit conversion N/m^2 to kg/m^2"),
    ("src/ui/propulsion.rs", "UI unit conversion N to gf"),
    (
        "src/ui/shell/analysis.rs",
        "UI unit conversion N/m^2 to kg/m^2",
    ),
    ("src/ui/simple_steps.rs", "UI unit conversion N to gf"),
];

fn collect_rs_files(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.is_dir() {
            collect_rs_files(&path, out);
        } else if path.extension().and_then(|e| e.to_str()) == Some("rs") {
            out.push(path);
        }
    }
}

fn is_allowlisted(rel_path: &str) -> bool {
    ALLOWLIST
        .iter()
        .any(|(prefix, _)| rel_path == *prefix || rel_path.starts_with(prefix))
}

/// Checks whether `needle` appears in `line` as a standalone numeric literal token.
fn contains_numeric_literal(line: &str, needle: &str) -> bool {
    let bytes = line.as_bytes();
    let n_bytes = needle.as_bytes();
    let mut start = 0;
    while let Some(pos) = line[start..].find(needle) {
        let abs = start + pos;
        let end = abs + n_bytes.len();
        let left_ok = abs == 0
            || !(bytes[abs - 1].is_ascii_alphanumeric()
                || bytes[abs - 1] == b'.'
                || bytes[abs - 1] == b'_');
        let right_ok = end == bytes.len() || !(bytes[end].is_ascii_digit() || bytes[end] == b'.');
        if left_ok && right_ok {
            return true;
        }
        start = abs + 1;
    }
    false
}

/// Strips `#[cfg(test)]` blocks (from `#[cfg(test)]` through the matching braces of its item)
/// and returns `(line_number_1_based, line_text)` pairs for production code lines.
fn production_lines(src: &str) -> Vec<(usize, &str)> {
    let mut out = Vec::new();
    let mut pending_cfg_test = false;
    let mut in_test_block = false;
    let mut brace_depth: i32 = 0;

    for (idx, line) in src.lines().enumerate() {
        let trimmed = line.trim();
        if in_test_block {
            for ch in line.chars() {
                if ch == '{' {
                    brace_depth += 1;
                } else if ch == '}' {
                    brace_depth -= 1;
                    if brace_depth <= 0 {
                        in_test_block = false;
                        brace_depth = 0;
                        break;
                    }
                }
            }
            continue;
        }
        if trimmed.starts_with("#[cfg(test)]") {
            pending_cfg_test = true;
            if let Some(pos) = line.find('{') {
                in_test_block = true;
                pending_cfg_test = false;
                brace_depth = 0;
                for ch in line[pos..].chars() {
                    if ch == '{' {
                        brace_depth += 1;
                    } else if ch == '}' {
                        brace_depth -= 1;
                    }
                }
                if brace_depth <= 0 {
                    in_test_block = false;
                    brace_depth = 0;
                }
            }
            continue;
        }
        if pending_cfg_test {
            if let Some(pos) = line.find('{') {
                in_test_block = true;
                pending_cfg_test = false;
                brace_depth = 0;
                for ch in line[pos..].chars() {
                    if ch == '{' {
                        brace_depth += 1;
                    } else if ch == '}' {
                        brace_depth -= 1;
                    }
                }
                if brace_depth <= 0 {
                    in_test_block = false;
                    brace_depth = 0;
                }
                continue;
            } else if trimmed.ends_with(';') {
                pending_cfg_test = false;
                continue;
            }
            continue;
        }
        if trimmed.starts_with("//") {
            continue;
        }
        out.push((idx + 1, line));
    }
    out
}

#[test]
fn no_duplicate_physics_outside_physics_module() {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let src_dir = manifest_dir.join("src");
    let mut files = Vec::new();
    collect_rs_files(&src_dir, &mut files);
    files.sort();

    let mut violations = Vec::new();

    for path in files {
        let rel = path
            .strip_prefix(manifest_dir)
            .unwrap()
            .to_string_lossy()
            .replace('\\', "/");
        if is_allowlisted(&rel) {
            continue;
        }
        // Standalone test files under src/ (e.g. src/structfea/tests.rs) are test-only.
        if rel.ends_with("/tests.rs") || rel.ends_with("_tests.rs") {
            continue;
        }
        let content = fs::read_to_string(&path).expect("read source file");
        for (line_no, line) in production_lines(&content) {
            for (lit, label) in [
                ("9.81", "gravity literal 9.81"),
                ("9.80665", "gravity literal 9.80665"),
                ("9.806_65", "gravity literal 9.806_65"),
                ("1.225", "sea-level density literal 1.225"),
                ("1.2250", "sea-level density literal 1.2250"),
                ("92f64.powf", "AWG diameter formula 92f64.powf"),
                ("1.724e-8", "copper resistivity literal 1.724e-8"),
            ] {
                if contains_numeric_literal(line, lit) {
                    violations.push(format!(
                        "{rel}:{line_no}: found {label} — use `crate::physics` instead"
                    ));
                }
            }
            if line.contains(".powi(4)") && line.contains("sqrt") {
                violations.push(format!(
                    "{rel}:{line_no}: found thrust-RPM formula (`.powi(4)` + `sqrt`) — use `crate::physics::rotor::rpm_from_thrust` instead"
                ));
            }
        }
    }

    assert!(
        violations.is_empty(),
        "Duplicate physics formulas/constants detected outside src/physics/:\n{}",
        violations.join("\n")
    );
}
