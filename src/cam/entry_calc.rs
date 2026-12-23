//! M81 — accepted formulas for ramp / helical entries and circular
//! interpolation (no ad-hoc proxies; see memory rule „accepted calculations“).
//!
//! Sources:
//! - Tungaloy, „Helical milling“ (tool-centre path Ø = Dh − Dc; travel per
//!   revolution = π·(Dh − Dc); helical pitch = travel · tan α; tool-centre
//!   command feed = feed · (Dh − Dc)/Dh for internal interpolation).
//! - Kennametal / MSC „Milling – Interpolation“: F2 = F1 · (D − d1)/D
//!   (tool-centre feed in ID interpolation).
//! - Limits are tool specific (data sheet): maximum ramping angle, helix Ø
//!   range. Assumptions when missing: see [`ToolEntryLimits`].

use crate::cam::tool::{CuttingToolSpec, ToolEntryLimits};

#[cfg(test)]
/// Helical pitch per revolution [mm] for a helix of outer Ø `dh` (= bore Ø)
/// with a cutter of Ø `dc` at ramping angle `alpha_deg`.
pub fn helix_pitch(dh: f64, dc: f64, alpha_deg: f64) -> f64 {
    std::f64::consts::PI * (dh - dc).max(0.0) * alpha_deg.to_radians().tan()
}

/// Tool-centre feed factor for internal circular / helical interpolation:
/// (Dh − Dc)/Dh, so the cutting edge runs at the programmed feed.
pub fn centre_feed_factor(dh: f64, dc: f64) -> f64 {
    if dh <= 1e-9 {
        return 1.0;
    }
    ((dh - dc) / dh).clamp(0.0, 1.0)
}

/// Same for a tool-centre circle of radius `path_r` and cutter radius `r`:
/// Dh = 2(path_r + r), Dc = 2r → path_r / (path_r + r).
pub fn centre_feed_factor_r(path_r: f64, r: f64) -> f64 {
    centre_feed_factor(2.0 * (path_r + r), 2.0 * r)
}

/// Effective entry slope (tan α) of an operation with this tool: the tool's
/// maximum ramping angle (data sheet, else the assumption); an own operation
/// slope is used when it is not steeper. Returns (slope, notes) — the notes
/// report a missing data sheet value or a capped operation slope.
pub fn effective_entry_slope(op_slope: Option<f64>, tool: &CuttingToolSpec) -> (f64, Vec<String>) {
    let (max_deg, assumed) = tool.entry_limits.max_ramp_deg();
    let max_tan = max_deg.to_radians().tan();
    let mut notes = Vec::new();
    if assumed {
        notes.push(t!(
            "entry.ramp_assumed",
            tool = tool.name,
            deg = format!("{:.1}", ToolEntryLimits::ASSUMED_MAX_RAMP_DEG)
        ));
    }
    let slope = match op_slope {
        Some(s) if s > max_tan + 1e-12 => {
            notes.push(t!(
                "entry.slope_limited",
                set = format!("{:.1}", s.atan().to_degrees()),
                max = format!("{max_deg:.1}")
            ));
            max_tan
        }
        Some(s) => s.max(1e-4),
        None => max_tan,
    };
    (slope, notes)
}

/// Prefix of the key-figure notes on an operation (reset on every run).
/// Language key of the prefix of key-figure notes; match notes with
/// `crate::i18n::starts_with_key`.
pub const KEY_FIGURE_PREFIX_KEY: &str = "entry.key_figure_prefix";

/// M81 — key-figure notes of an operation (user rule: point out every
/// exceeded or inconsistent figure and every assumed data sheet value).
/// `entries` = the operation enters by ramp / helix (not axial drilling).
pub fn key_figure_notes(
    op_slope: Option<f64>,
    stepdown: f64,
    tool: &CuttingToolSpec,
    entries: bool,
) -> Vec<String> {
    let mut out = Vec::new();
    if entries {
        let (_, notes) = effective_entry_slope(op_slope, tool);
        out.extend(notes);
        if tool.entry_limits.helix_min_ratio().1 {
            out.push(t!(
                "entry.helix_min_assumed",
                tool = tool.name,
                pct = format!("{:.0}", ToolEntryLimits::ASSUMED_HELIX_MIN_PCT)
            ));
        }
        if let Some(max) = tool.entry_limits.helix_max_pct {
            let (min, _) = tool.entry_limits.helix_min_ratio();
            if max / 100.0 < min {
                out.push(t!(
                    "entry.helix_range_bad",
                    tool = tool.name,
                    max = format!("{max:.0}"),
                    min = format!("{:.0}", min * 100.0)
                ));
            }
        }
    }
    let usable = tool.usable_depth();
    if usable > 0.0 && stepdown > usable + 1e-9 {
        out.push(t!(
            "entry.stepdown_over_flute",
            ap = format!("{stepdown:.2}"),
            usable = format!("{usable:.2}"),
            tool = tool.name
        ));
    }
    out.into_iter().map(|n| format!("{} {n}", crate::i18n::tr(KEY_FIGURE_PREFIX_KEY))).collect()
}

/// Smallest tool-centre helix radius allowed for `tool`: (Dh_min − Dc)/2
/// with Dh_min = min ratio · Dc (data sheet, else the assumption).
pub fn min_helix_path_r(tool: &CuttingToolSpec) -> f64 {
    let (ratio, _) = tool.entry_limits.helix_min_ratio();
    0.5 * (ratio - 1.0).max(0.0) * tool.diameter.max(0.0)
}

/// Preferred tool-centre helix Ø for entries with `tool`: outer Ø 1.5·Dc
/// (inside 110–200 % of Helical Solutions / Seco), at least 5 % above the
/// minimum and not above the data sheet maximum.
pub fn preferred_helix_path_d(tool: &CuttingToolSpec) -> f64 {
    let dc = tool.diameter.max(0.0);
    let (min_ratio, _) = tool.entry_limits.helix_min_ratio();
    let mut ratio = 1.5_f64.max(min_ratio * 1.05);
    if let Some(max) = tool.entry_limits.helix_max_pct.filter(|p| *p > 100.0).map(|p| p / 100.0) {
        ratio = ratio.min(max).max(min_ratio);
    }
    (ratio - 1.0) * dc
}

#[cfg(test)]
/// Check a helix of tool-centre radius `path_r` against the tool's helix Ø
/// range; returns a note when it is outside (or the range is assumed).
pub fn helix_diameter_note(path_r: f64, tool: &CuttingToolSpec) -> Option<String> {
    let dc = tool.diameter;
    if dc <= 0.0 {
        return None;
    }
    let dh = 2.0 * path_r + dc;
    let (min_ratio, assumed) = tool.entry_limits.helix_min_ratio();
    if dh + 1e-9 < min_ratio * dc {
        return Some(format!(
            "Hinweis: Helix-Ø {:.1} mm < min. {:.0} % von Ø{:.1}{}",
            dh,
            min_ratio * 100.0,
            dc,
            if assumed { " (Annahme, Herstellerwert fehlt)" } else { "" }
        ));
    }
    if let Some(max_pct) = tool.entry_limits.helix_max_pct {
        if dh > max_pct / 100.0 * dc + 1e-9 {
            return Some(format!(
                "Hinweis: Helix-Ø {:.1} mm > max. {:.0} % von Ø{:.1} (Datenblatt)",
                dh, max_pct, dc
            ));
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Tungaloy worked relations: pitch = π(Dh−Dc)tanα, centre feed factor.
    #[test]
    fn m81_accepted_helix_formulas() {
        // Dh 20, Dc 10, α 2.3° → π·10·tan(2.3°) ≈ 1.2620 mm
        let p = helix_pitch(20.0, 10.0, 2.3);
        assert!((p - std::f64::consts::PI * 10.0 * 2.3f64.to_radians().tan()).abs() < 1e-12);
        assert!((p - 1.2620).abs() < 1e-3, "{p}");
        // (Dh − Dc)/Dh = (20 − 10)/20 = 0.5
        assert!((centre_feed_factor(20.0, 10.0) - 0.5).abs() < 1e-12);
        assert!((centre_feed_factor_r(5.0, 5.0) - 0.5).abs() < 1e-12);
        // Missing data sheet value → assumption 2° + note; steeper op slope capped.
        let t = CuttingToolSpec::end_mill(crate::scene::object_id::ToolId(1), "EM12", 12.0);
        let (s, n) = effective_entry_slope(None, &t);
        assert!((s - 2f64.to_radians().tan()).abs() < 1e-12);
        assert!(n.iter().any(|x| x.contains("fehlt")));
        let (s2, n2) = effective_entry_slope(Some(0.1), &t);
        assert!((s2 - 2f64.to_radians().tan()).abs() < 1e-12, "capped");
        assert!(n2.iter().any(|x| x.contains("begrenzt")));
        // Helix Ø below the (assumed) 130 % of Dc is reported.
        assert!(helix_diameter_note(0.5, &t).is_some(), "Dh 13 < 15.6");
        assert!(helix_diameter_note(3.0, &t).is_none(), "Dh 18 ≥ 15.6");
    }
}
