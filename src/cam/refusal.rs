//! Why a strategy was not planned for a feature.

/// One refused feature: shown as "feature: reason" in the status line and,
/// when nothing was planned, laid out in the notice window.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Refusal {
    /// Name of the feature; empty when the refusal is about no single one.
    pub feature: String,
    pub reason: String,
    /// Shorter reason for the window, where the advice stands below it.
    pub brief: Option<String>,
    /// What the user can do about it.
    pub advice: Vec<String>,
}

impl Refusal {
    pub fn new(feature: impl Into<String>, reason: impl Into<String>) -> Self {
        Self { feature: feature.into(), reason: reason.into(), ..Self::default() }
    }

    pub fn advise(mut self, advice: impl Into<String>) -> Self {
        self.advice.push(advice.into());
        self
    }

    pub fn list(refused: &[Refusal]) -> String {
        refused.iter().map(|r| r.to_string()).collect::<Vec<_>>().join(" · ")
    }

    /// Equal reasons together, in the order they came up.
    pub fn grouped(refused: &[Refusal]) -> Vec<RefusalGroup> {
        let mut out: Vec<RefusalGroup> = Vec::new();
        for r in refused {
            let reason = capitalized(r.brief.as_deref().unwrap_or(&r.reason));
            let advice: Vec<String> = r.advice.iter().map(|a| capitalized(a)).collect();
            let k = out.iter().position(|g| g.reason == reason && g.advice == advice).unwrap_or_else(|| {
                out.push(RefusalGroup { reason, advice, features: Vec::new() });
                out.len() - 1
            });
            if !r.feature.is_empty() && !out[k].features.contains(&r.feature) {
                out[k].features.push(r.feature.clone());
            }
        }
        out
    }
}

impl std::fmt::Display for Refusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.feature.is_empty() {
            f.write_str(&self.reason)
        } else {
            write!(f, "{}: {}", self.feature, self.reason)
        }
    }
}

/// The features refused for the same reason.
#[derive(Debug, Clone, PartialEq)]
pub struct RefusalGroup {
    pub reason: String,
    pub advice: Vec<String>,
    pub features: Vec<String>,
}

fn capitalized(s: &str) -> String {
    let mut c = s.chars();
    c.next().map(|f| f.to_uppercase().chain(c).collect()).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn equal_reasons_are_one_group() {
        let no_tool = |f: &str| Refusal::new(f, "kein Werkzeug").advise("anlegen");
        let r = [no_tool("A"), Refusal::new("B", "zu schmal"), no_tool("C"), Refusal::new("", "ohne Rohteil")];
        let g = Refusal::grouped(&r);
        assert_eq!(g.len(), 3);
        assert_eq!((g[0].reason.as_str(), g[0].advice[0].as_str()), ("Kein Werkzeug", "Anlegen"));
        assert_eq!(g[0].features, ["A", "C"]);
        assert!(g[2].features.is_empty());
        assert_eq!(Refusal::list(&r), "A: kein Werkzeug · B: zu schmal · C: kein Werkzeug · ohne Rohteil");
    }
}
