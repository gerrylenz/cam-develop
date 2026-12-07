//! Machinability / feasibility status (Prompt 8).

use serde::{Deserialize, Serialize};

/// Prefix of the operation notes that say why the check limited its status
/// (replaced on every validation run).
pub const LIMIT_NOTE_PREFIX: &str = "Eingeschränkt: ";

/// Result of a geometric / tool / stock feasibility check.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum FeasibilityStatus {
    /// All required checks passed.
    Feasible,
    /// Possible with caveats (e.g. tool barely fits, long reach).
    Limited,
    /// Geometrically or tool-wise impossible with current selection.
    Infeasible,
    /// Required geometric or tool data missing — do not invent green.
    #[default]
    Unknown,
}

impl FeasibilityStatus {
    pub fn label(self) -> &'static str {
        match self {
            Self::Feasible => "bearbeitbar",
            Self::Limited => "eingeschränkt",
            Self::Infeasible => "nicht bearbeitbar",
            Self::Unknown => "Prüfung nicht möglich",
        }
    }

    /// Combine two statuses: Unknown stays unless other is Infeasible;
    /// Infeasible dominates; Limited beats Feasible.
    pub fn merge(self, other: Self) -> Self {
        use FeasibilityStatus::*;
        match (self, other) {
            (Infeasible, _) | (_, Infeasible) => Infeasible,
            (Unknown, x) | (x, Unknown) => {
                if matches!(x, Infeasible) {
                    Infeasible
                } else if matches!(x, Unknown) {
                    Unknown
                } else {
                    // One unknown + one known → keep known only if we treat
                    // unknown as non-blocking; plan says invent nothing green.
                    // Prefer Unknown when any input is Unknown and other isn't Infeasible.
                    Unknown
                }
            }
            (Limited, _) | (_, Limited) => Limited,
            (Feasible, Feasible) => Feasible,
        }
    }
}

/// Structured check result with human-readable reason.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FeasibilityReport {
    pub status: FeasibilityStatus,
    pub messages: Vec<String>,
    /// The messages that limited the status (pushed as `Limited` or
    /// `Infeasible`) — the reason the status shows.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub limits: Vec<String>,
}

impl Default for FeasibilityReport {
    fn default() -> Self {
        Self {
            status: FeasibilityStatus::Unknown,
            messages: Vec::new(),
            limits: Vec::new(),
        }
    }
}

impl FeasibilityReport {
    pub fn unknown(msg: impl AsRef<str>) -> Self {
        Self {
            status: FeasibilityStatus::Unknown,
            messages: vec![msg.as_ref().to_string()],
            limits: Vec::new(),
        }
    }

    pub fn ok() -> Self {
        Self {
            status: FeasibilityStatus::Feasible,
            messages: Vec::new(),
            limits: Vec::new(),
        }
    }

    pub fn push(&mut self, status: FeasibilityStatus, msg: impl AsRef<str>) {
        self.status = self.status.merge(status);
        self.messages.push(msg.as_ref().to_string());
        if matches!(status, FeasibilityStatus::Limited | FeasibilityStatus::Infeasible) {
            self.limits.push(msg.as_ref().to_string());
        }
    }

    /// Take over the messages, limiting reasons and status of `other`.
    pub fn absorb(&mut self, other: FeasibilityReport) {
        self.messages.extend(other.messages);
        self.limits.extend(other.limits);
        self.status = self.status.merge(other.status);
    }
}
