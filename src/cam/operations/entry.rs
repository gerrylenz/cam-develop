//! M67 — entry (Eintauchen) options per operation: only the entries the
//! toolpath generator actually implements for that strategy are offered. A
//! vertical plunge into material is never offered for milling (binding rule:
//! ramp / helix / from outside / pre-drilled; axial only when drilling with
//! an axially cutting tool, M57).

use super::{LeadStrategy, OperationKind};
use crate::cam::tool::CuttingToolSpec;

/// One selectable (or the only, fixed) entry of an operation.
#[derive(Debug, Clone, PartialEq)]
pub struct EntryOption {
    /// Stored in `CamOperation::lead_in` (selectable entries only).
    pub lead: LeadStrategy,
    pub label: &'static str,
    pub detail: &'static str,
}

/// Entry choices of an operation kind. One entry = fixed by the strategy;
/// empty = no admissible entry (drilling with a tool that does not cut over
/// centre).
pub fn entry_options(kind: OperationKind, tool: Option<&CuttingToolSpec>) -> Vec<EntryOption> {
    use LeadStrategy as L;
    use OperationKind as K;
    let one = |label, detail| {
        vec![EntryOption {
            lead: L::Plunge,
            label,
            detail,
        }]
    };
    match kind {
        K::PocketMilling => vec![
            EntryOption {
                lead: L::Outside,
                label: "Von außen über die offene Seite, sonst Helix",
                detail: "Hat die Tasche eine offene Seite (Teilrand, tiefere Nachbartasche) mit freiem \
                         Gang davor, beginnt jede Ebene neben der Tasche: senkrecht durch Luft (neben dem \
                         Rohteil mit Sicherheitsabstand), waagerecht hinein. Sonst — oder wenn Spannmittel, \
                         Rohteil oder Bauteil im Weg sind — wie „Helix in der Taschenmitte“.",
            },
            EntryOption {
                lead: L::Helix,
                label: "Helix in der Taschenmitte",
                detail: "Erste Ebene per Helix in der Mitte, weitere Bahnstarts per Rampe/Helix. \
                         Mit Insel in der Mitte oder bei Spiralbahn: automatisch.",
            },
            EntryOption {
                lead: L::Ramp,
                label: "Rampe in der Taschenmitte",
                detail: "Erste Ebene per Rampe durch die Mitte, weitere Bahnstarts per Rampe/Helix. \
                         Mit Insel in der Mitte oder bei Spiralbahn: automatisch.",
            },
            EntryOption {
                lead: L::Plunge,
                label: "Automatisch",
                detail: "Jeder Bahnstart per Rampe entlang der Bahn oder Helix (≤ 1:10).",
            },
        ],
        K::ContourMilling => vec![
            EntryOption {
                lead: L::Ramp,
                label: "Rampe auf der Konturbahn",
                detail: "Abstieg je Ebene entlang der eigenen Kontur, nie durch das Bauteil.",
            },
            EntryOption {
                lead: L::Arc,
                label: "Bogen von außen (tangential)",
                detail: "Viertelkreis (Radius = Werkzeugradius) tangential auf die Kontur und \
                         tangential wieder weg — keine Ansatzmarke. Abgesenkt wird neben dem \
                         Rohteil mit Sicherheitsabstand: liegt der Bogenanfang näher, führt eine \
                         gerade Zufahrt quer zur Kontur dorthin (auf jeder Ebene dieselbe). \
                         Nur wo auch das nicht geht (Sperrzone im Weg): Rampe.",
            },
        ],
        K::SlotMilling => vec![
            EntryOption {
                lead: L::Plunge,
                label: "Pendelrampe in der Nut",
                detail: "Je Ebene hin und her entlang der Nut, dann voller Durchgang.",
            },
            EntryOption {
                lead: L::Ramp,
                label: "Rampe über die ganze Länge",
                detail: "Je Ebene eine Rampe über die ganze Nutlänge (flacher); ist die Nut \
                         dafür zu kurz, Pendelrampe.",
            },
            EntryOption {
                lead: L::Helix,
                label: "Helix am Nutanfang",
                detail: "Helix am Nutanfang — nur wenn die Nut deutlich breiter als das \
                         Werkzeug ist, sonst Pendelrampe.",
            },
        ],
        K::FaceMilling | K::StockClearing => vec![
            EntryOption {
                lead: L::Plunge,
                label: "Rampe entlang der Zeile",
                detail: "Je Ebene Rampe auf der Zeile, kurze Zeilen pendelnd.",
            },
            EntryOption {
                lead: L::Outside,
                label: "Von außen",
                detail: "Zeile beginnt außerhalb des Rohteils: senkrecht durch Luft, dann \
                         waagerecht ins Material. Liegt eine Sperrzone auf der Verlängerung: Rampe.",
            },
        ],
        K::AdaptiveClearing => vec![
            EntryOption {
                lead: L::Plunge,
                label: "Von außen, sonst Helix",
                detail: "Außerhalb des Rohteils senkrecht, sonst Helix (Radius ≥ 2,2 × Zustellung).",
            },
            EntryOption {
                lead: L::Helix,
                label: "Nur Helix",
                detail: "Jeder Bereich per Helix, auch am Rohteilrand.",
            },
            EntryOption {
                lead: L::Outside,
                label: "Nur von außen",
                detail: "Einstieg und jeder Wiedereinstieg nur von außerhalb des Rohteils — \
                         nie Helix oder Rampe im Material. Was nur von innen erreichbar ist, \
                         bleibt stehen.",
            },
        ],
        K::ThreadMilling => one(
            "Tangential auf der Gewinde-Helix",
            "Absenken in der Kernbohrung (innen) bzw. neben dem Zapfen (außen), dann ein Bogen, \
             der mit der Steigung tangential auf die Helix führt — nie radial ins Material.",
        ),
        K::Engraving => one(
            "Pendelrampe entlang des Strichs",
            "Je Ebene hin und her entlang der Strich-Mittellinie (≤ Rampenwinkel des Werkzeugs), \
             dann der ganze Zug — nie senkrecht.",
        ),
        K::Chamfering => one(
            "Rampe auf der Fasenbahn",
            "Abstieg je Ebene entlang der eigenen Bahn (≤ Rampenwinkel des Werkzeugs), nie senkrecht.",
        ),
        K::ThreeDFinishing => one(
            "Rampe entlang der Bahn",
            "Eilgang bis 2 mm über die Fläche, 1 mm Vorschub, Rampe 1:10 bis zum Bahnanfang; \
             Nachbarbahnen auf der Fläche verbunden.",
        ),
        K::Drilling => match tool {
            Some(t) if t.may_enter_axially() => one(
                "Senkrecht (Bohrzyklus)",
                "Axial mit Bohrer oder über Mitte schneidendem Fräser.",
            ),
            Some(_) => Vec::new(),
            None => one(
                "Senkrecht (Bohrzyklus)",
                "Nur mit Bohrer oder über Mitte schneidendem Fräser (kein Werkzeug gewählt).",
            ),
        },
    }
}

/// The option an operation currently uses (pockets: by `lead_in`, `None`
/// counts as automatic; others: their fixed entry).
pub fn current_entry(
    kind: OperationKind,
    lead_in: LeadStrategy,
    tool: Option<&CuttingToolSpec>,
) -> Option<EntryOption> {
    let opts = entry_options(kind, tool);
    let want = if lead_in == LeadStrategy::None {
        LeadStrategy::Plunge
    } else {
        lead_in
    };
    opts.iter()
        .find(|o| o.lead == want)
        .or(opts.first())
        .cloned()
}
