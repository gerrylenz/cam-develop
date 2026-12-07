//! User confirmation of real dimensions (tool mount, clamping).
//!
//! A confirmation holds the digest of exactly what was confirmed: any change of
//! those dimensions makes it void. It proves nothing by itself — the date goes
//! into the exported file.

use crate::cam::identity_hash::CanonicalHasher;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Confirmation {
    pub digest: String,
    /// UTC day, `YYYY-MM-DD`.
    pub date: String,
}

impl Confirmation {
    pub fn now(digest: String) -> Self {
        Self {
            digest,
            date: today_utc(),
        }
    }
}

/// Confirmed clamping of one setup.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ClampingConfirmation {
    /// `true`: nothing but the table is in reach; `false`: the fixtures shown.
    pub no_fixtures: bool,
    pub confirmation: Confirmation,
}

pub fn digest_of(domain: &str, text: &str) -> String {
    let mut h = CanonicalHasher::new(domain);
    h.str(text);
    h.finalize().to_hex()
}

/// Millimetres with a fixed number of digits: stable through save / load.
pub fn mm(v: f64) -> String {
    format!("{v:.6}")
}

pub fn today_utc() -> String {
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    let (y, m, d) = civil_from_days((secs / 86_400) as i64);
    format!("{y:04}-{m:02}-{d:02}")
}

/// Days since 1970-01-01 → (year, month, day), proleptic Gregorian
/// (H. Hinnant, "chrono-Compatible Low-Level Date Algorithms").
fn civil_from_days(z: i64) -> (i64, i64, i64) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (yoe + era * 400 + i64::from(m <= 2), m, d)
}

#[cfg(test)]
mod tests {
    #[test]
    fn civil_dates() {
        use super::civil_from_days as c;
        assert_eq!(c(0), (1970, 1, 1));
        assert_eq!(c(11_016), (2000, 2, 29));
        assert_eq!(c(20_783), (2026, 11, 26));
    }
}
