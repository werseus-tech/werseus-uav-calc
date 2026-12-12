// SPDX-License-Identifier: AGPL-3.0-or-later
//! Read-only catalogue index. v1 entries migrate in memory, leaving legacy files intact.
//! A source record documents provenance only. It never certifies numerical accuracy.
use super::{ALLOWED_DATA_FILES, DataFile, DbSource, Manifest};
use serde::{Deserialize, Serialize};
use std::path::Path;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SourceKind {
    ManufacturerDocument,
    Measurement,
    Estimate,
    StandardSize,
    Illustrative,
    #[default]
    #[serde(other)]
    Unconfirmed,
}

/// Shared metadata view. Catalogues retain their own category-specific data fields.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Entry {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub manufacturer: String,
    #[serde(default)]
    pub source: String,
    #[serde(default)]
    pub source_url: String,
    #[serde(default)]
    pub source_date: String,
    #[serde(default)]
    pub checked_on: String,
    #[serde(default)]
    pub source_kind: SourceKind,
    #[serde(flatten)]
    pub fields: std::collections::BTreeMap<String, serde_json::Value>,
}

impl Entry {
    pub fn has_document_link(&self) -> bool {
        self.source_url
            .trim()
            .strip_prefix("https://")
            .is_some_and(|tail| {
                !tail.is_empty() && !tail.starts_with('/') && !tail.contains(char::is_whitespace)
            })
    }

    /// Missing metadata remains explicit, even for an entry marked as reviewed by a contributor.
    pub fn missing(&self) -> bool {
        self.manufacturer.trim().is_empty()
            || self.source.trim().is_empty()
            || !self.has_document_link()
            || self.source_date.trim().is_empty()
            || self.checked_on.trim().is_empty()
            || self.source_kind == SourceKind::Unconfirmed
    }
}

pub struct Catalogue {
    pub source: DbSource,
    pub groups: Vec<(&'static str, Vec<Entry>)>,
}

/// Convert a complete v1 data file to v2 without dropping category fields or guessing a source.
pub fn migrate(mut file: DataFile<Entry>) -> Result<DataFile<Entry>, &'static str> {
    if !matches!(file.schema_version, 1 | 2) {
        return Err("unsupported catalogue format");
    }
    let mut ids = std::collections::HashSet::new();
    for item in &file.items {
        if item.id.trim().is_empty() || item.name.trim().is_empty() || !ids.insert(&item.id) {
            return Err("missing or duplicate catalogue identifier");
        }
    }
    file.schema_version = 2;
    Ok(file)
}

pub fn load_from(dir: &Path) -> Catalogue {
    let (_, _, info) = super::load_active_database_from_dir(dir);
    let embedded = [
        super::EMBEDDED_CELLS,
        super::EMBEDDED_PACKS,
        super::EMBEDDED_MOTORS,
        super::EMBEDDED_PROPS,
        super::EMBEDDED_ESCS,
    ];
    let manifest = if info.source == DbSource::Community {
        std::fs::read(dir.join("manifest.json"))
            .ok()
            .and_then(|b| serde_json::from_slice::<Manifest>(&b).ok())
    } else {
        None
    };
    let groups = ALLOWED_DATA_FILES
        .into_iter()
        .zip(embedded)
        .map(|(name, raw)| {
            let file = match info.source {
                DbSource::Embedded => serde_json::from_str::<DataFile<Entry>>(raw).ok(),
                DbSource::Community => manifest.as_ref().and_then(|m| {
                    let items = super::validate_and_load_file::<Entry>(dir, name, m)?;
                    Some(DataFile {
                        schema_version: m.files.get(name)?.schema_version,
                        updated: m.updated.clone(),
                        items,
                    })
                }),
            };
            let entries = file
                .and_then(|f| migrate(f).ok())
                .map(|f| f.items)
                .unwrap_or_default();
            (name, entries)
        })
        .collect();
    Catalogue {
        source: info.source,
        groups,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn v1_upgrade_preserves_values_and_does_not_invent_provenance() {
        let raw = r#"{"schema_version":1,"updated":"2026-01-01","items":[{"id":"a","name":"A","capacity_ah":1.5,"source":"example","verified_by":"maintainer"}]}"#;
        let old: DataFile<Entry> = serde_json::from_str(raw).unwrap();
        let upgraded = migrate(old).unwrap();
        assert_eq!(upgraded.schema_version, 2);
        let item = &upgraded.items[0];
        assert_eq!(item.source_kind, SourceKind::Unconfirmed);
        assert!(item.missing());
        assert_eq!(item.fields["capacity_ah"], 1.5);
        assert_eq!(item.fields["verified_by"], "maintainer");
        let mut bad = upgraded.clone();
        bad.items.push(item.clone());
        assert!(migrate(bad).is_err());
        let mut unsupported = upgraded;
        unsupported.schema_version = 99;
        assert!(migrate(unsupported).is_err());
    }

    #[test]
    fn source_index_matches_embedded_and_validated_files() {
        let tmp = tempfile::tempdir().unwrap();
        let embedded = load_from(tmp.path());
        assert_eq!(embedded.source, DbSource::Embedded);
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("data");
        let active = load_from(&data);
        assert_eq!(active.source, DbSource::Community);
        for ((key, a), (key2, b)) in active.groups.iter().zip(&embedded.groups) {
            assert_eq!(key, key2);
            assert_eq!(a.len(), b.len());
        }
        let cells = &active.groups[0].1;
        assert!(!cells.is_empty());
        assert!(cells.iter().any(|e| e.source_kind == SourceKind::ManufacturerDocument && e.has_document_link()));
        assert!(cells.iter().any(Entry::missing));
        assert!(!active.groups[3].1.is_empty());
    }
}
