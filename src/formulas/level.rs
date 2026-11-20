// SPDX-License-Identifier: AGPL-3.0-or-later
//! Formula explanation detail level and settings mapping.

use crate::teach::StudentLevel;
use serde::{Deserialize, Serialize};

/// Single detail level used by formula explanations across the application.
///
/// The application's mode or teaching level setting maps onto this enum via
/// [`detail_level_from_settings`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum DetailLevel {
    /// Plain-language intuition without symbols or equations.
    #[default]
    Simple,
    /// Formula, symbol definitions with units, and step-by-step substitution.
    Advanced,
    /// Everything in Advanced plus assumptions, validity limits, and textbook source.
    Expert,
}

impl DetailLevel {
    pub const ALL: [DetailLevel; 3] = [Self::Simple, Self::Advanced, Self::Expert];
}

/// Maps the active user setting (`StudentLevel`) onto [`DetailLevel`].
pub fn detail_level_from_settings(student_level: StudentLevel) -> DetailLevel {
    match student_level {
        StudentLevel::Beginner => DetailLevel::Simple,
        StudentLevel::Intermediate => DetailLevel::Advanced,
        StudentLevel::Advanced => DetailLevel::Expert,
    }
}
