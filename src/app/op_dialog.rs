//! M56/M58 — operation window (modal, left navigation + grouped settings): edits a draft copy of one operation; nothing changes
//! in the plan until OK / Übernehmen. Applying marks the path of the edited
//! operation and of every later operation as outdated (later operations start
//! from the rest material the edited one leaves behind). Display state only —
//! no check is skipped or weakened, paths are rebuilt by „Bahnen“.

use crate::app::state::AppState;
use crate::cam::operations::{CamOperation, OperationKind};
use crate::scene::object_id::OperationId;

/// M58 — pages of the operation window (left navigation), in groups.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpPage {
    Uebersicht,
    Werkzeug,
    Schnittdaten,
    Hoehen,
    Durchgaenge,
    Anfahren,
    Aufspannung,
    Rohteil,
    Maschine,
    Sicherheit,
    Notizen,
    Diagnose,
}

impl OpPage {
    /// (group title, pages) in navigation order.
    pub const GROUPS: [(&'static str, &'static [OpPage]); 4] = [
        ("ALLGEMEIN", &[OpPage::Uebersicht]),
        (
            "BEARBEITUNG",
            &[
                OpPage::Werkzeug,
                OpPage::Schnittdaten,
                OpPage::Hoehen,
                OpPage::Durchgaenge,
                OpPage::Anfahren,
            ],
        ),
        ("UMFELD", &[OpPage::Aufspannung, OpPage::Rohteil, OpPage::Maschine]),
        ("PRÜFUNG", &[OpPage::Sicherheit, OpPage::Notizen, OpPage::Diagnose]),
    ];

    pub fn label(self) -> &'static str {
        match self {
            OpPage::Uebersicht => "Übersicht",
            OpPage::Werkzeug => "Werkzeug",
            OpPage::Schnittdaten => "Schnittdaten",
            OpPage::Hoehen => "Höhen",
            OpPage::Durchgaenge => "Durchgänge",
            OpPage::Anfahren => "Anfahren",
            OpPage::Aufspannung => "Aufspannung",
            OpPage::Rohteil => "Rohteil",
            OpPage::Maschine => "Maschine",
            OpPage::Sicherheit => "Sicherheit",
            OpPage::Notizen => "Notizen",
            OpPage::Diagnose => "Diagnose",
        }
    }

    pub fn subtitle(self) -> &'static str {
        match self {
            OpPage::Uebersicht => "Strategie, Name und Zustand der Operation.",
            OpPage::Werkzeug => "Werkzeug aus der Werkzeugtabelle und seine Daten.",
            OpPage::Schnittdaten => "Vorschub, Drehzahl, Zustellung und Schrittweite.",
            OpPage::Hoehen => "Sicherheitsabstand und Bearbeitungstiefe.",
            OpPage::Durchgaenge => "Schruppen / Schlichten und Reihenfolge.",
            OpPage::Anfahren => "Einfahren ins Material (Rampe / Helix / von außen).",
            OpPage::Aufspannung => "Aufspannung, Nullpunkt und Werkzeugachse.",
            OpPage::Rohteil => "Rohteil, aus dem die Operation Material abträgt.",
            OpPage::Maschine => "Maschinenachsen und Positionierung.",
            OpPage::Sicherheit => "Ergebnisse der zentralen Prüfungen (nur Anzeige).",
            OpPage::Notizen => "Begründungen des Planers und der Prüfungen.",
            OpPage::Diagnose => "Erweiterte Diagnose der Strategie.",
        }
    }

    /// Search words (label + the settings on the page).
    pub fn keywords(self) -> &'static str {
        match self {
            OpPage::Uebersicht => "übersicht strategie name aktiv feature status",
            OpPage::Werkzeug => "werkzeug tool durchmesser ø schneidenlänge l2 l3 hals über mitte tabelle",
            OpPage::Schnittdaten => "schnittdaten vorschub f drehzahl s zustellung schrittweite",
            OpPage::Hoehen => "höhen sicherheitsabstand tiefe oberkante",
            OpPage::Durchgaenge => "durchgänge schruppen schlichten reihenfolge position",
            OpPage::Anfahren => "anfahren eintauchen rampe helix austauchen",
            OpPage::Aufspannung => "aufspannung setup nullpunkt wcs g54 achse",
            OpPage::Rohteil => "rohteil stock material aufmaß",
            OpPage::Maschine => "maschine achsen rotation 3+1 positionierung",
            OpPage::Sicherheit => "sicherheit kollision freigabe export",
            OpPage::Notizen => "notizen planer begründung",
            OpPage::Diagnose => "diagnose erweitert 3d pocket engine strategieprüfung",
        }
    }

    pub fn matches(self, query: &str) -> bool {
        let q = query.trim().to_lowercase();
        q.is_empty()
            || self.label().to_lowercase().contains(&q)
            || self.keywords().contains(&q)
    }
}

#[derive(Debug, Clone)]
pub struct OpDialog {
    pub op_id: OperationId,
    pub draft: CamOperation,
    pub page: OpPage,
    /// Settings search (left navigation filter).
    pub search: String,
    /// M77 — clearing (adaptive / stock) over a planar face: requested state of the
    /// paired facing pass („Fläche danach planfräsen“); `None` = unchanged.
    pub face_after: Option<bool>,
}

/// Field-wise equality via serde (CamOperation has no PartialEq).
fn same_op(a: &CamOperation, b: &CamOperation) -> bool {
    serde_json::to_value(a).ok() == serde_json::to_value(b).ok()
}

/// Strategy change in the dialog: same defaults as the former property combo.
pub fn set_draft_kind(op: &mut CamOperation, kind: OperationKind) {
    if op.kind == kind {
        return;
    }
    op.kind = kind;
    op.name = kind.label().to_string();
    if kind == OperationKind::ThreeDFinishing {
        op.rough_finish = crate::cam::operations::RoughFinish::Finish;
        op.strategy_notes = vec![
            "3D Finishing: Z-Level (steil) + Parallel (flach) auf B-Rep".into(),
            "Winkelgrenzen / Parallelrichtung / Sehne über Zustellung·Schrittwärts·Safe-Z".into(),
        ];
    }
}

impl AppState {
    /// Open the dialog for `id` (draft = current operation). Selects it.
    pub fn open_op_dialog(&mut self, id: OperationId) -> bool {
        let Some(op) = self.cam_engine.operation(id).cloned() else {
            return false;
        };
        self.cam_engine.selected_operation = Some(id);
        self.op_dialog = Some(OpDialog {
            op_id: id,
            draft: op,
            page: OpPage::Uebersicht,
            search: String::new(),
            face_after: None,
        });
        true
    }

    /// True when the draft differs from the operation in the plan.
    pub fn op_dialog_dirty(&self) -> bool {
        let Some(d) = &self.op_dialog else {
            return false;
        };
        match self.cam_engine.operation(d.op_id) {
            Some(op) => !same_op(op, &d.draft) || d.face_after.is_some(),
            None => false,
        }
    }

    /// Write the draft into the plan (Übernehmen). Marks this and all later
    /// operations outdated when they have a path. Returns false when nothing
    /// changed or the operation no longer exists.
    pub fn apply_op_dialog(&mut self) -> bool {
        if !self.op_dialog_dirty() {
            return false;
        }
        let Some(d) = self.op_dialog.clone() else {
            return false;
        };
        let Some(dst) = self.cam_engine.operation_mut(d.op_id) else {
            return false;
        };
        *dst = d.draft.clone();
        // M77: add / remove the facing pass after an adaptive face clearing.
        if let Some(want) = d.face_after {
            self.set_face_after(d.op_id, want);
            if let Some(dlg) = self.op_dialog.as_mut() {
                dlg.face_after = None;
            }
        }
        self.cam_engine.recompute_order();
        let order = self.cam_engine.operation_order.clone();
        let start = order.iter().position(|id| *id == d.op_id).unwrap_or(0);
        let mut n = 0usize;
        for id in &order[start..] {
            // M79: invalid paths are removed from the viewport.
            if self.invalidate_path(*id) {
                n += 1;
            }
        }
        // Fresh draft from the stored operation (sequence may be renumbered).
        if let (Some(dlg), Some(op)) = (self.op_dialog.as_mut(), self.cam_engine.operation(d.op_id)) {
            dlg.draft = op.clone();
        }
        self.status = if n > 0 {
            format!(
                "{} übernommen · {n} Bahnen veraltet und entfernt — Planen → Bahnen",
                d.draft.name
            )
        } else {
            format!("{} übernommen", d.draft.name)
        };
        true
    }

    /// Browser drag & drop: operation `id` before `before` (`None`: end of
    /// its setup). Paths from the first changed position are outdated and
    /// removed; a broken dependency refuses with its reason.
    pub fn move_operation_in_order(
        &mut self,
        id: crate::scene::object_id::OperationId,
        before: Option<crate::scene::object_id::OperationId>,
    ) {
        match self.cam_engine.move_operation(id, before) {
            Ok(first) => {
                let n = self.invalidate_from(first);
                let name = self.cam_engine.operation(id).map(|o| o.name.clone()).unwrap_or_default();
                self.status = if n > 0 {
                    format!("{name} verschoben · {n} Bahnen veraltet und entfernt — Planen → Bahnen")
                } else {
                    format!("{name} verschoben")
                };
            }
            Err(e) => self.status = format!("Nicht verschoben: {e}"),
        }
    }

    /// Back to the computed order; paths from the first change are outdated.
    pub fn automatic_operation_order(&mut self) {
        let first = self.cam_engine.automatic_order();
        let n = self.invalidate_from(first);
        self.status = if n > 0 {
            format!("Reihenfolge automatisch · {n} Bahnen veraltet und entfernt — Planen → Bahnen")
        } else {
            "Reihenfolge automatisch".into()
        };
    }

    /// Removes the paths of the operations from position `first` of the
    /// order on; returns how many.
    fn invalidate_from(&mut self, first: usize) -> usize {
        let order = self.cam_engine.operation_order.clone();
        let mut n = 0;
        for id in order.iter().skip(first) {
            if self.invalidate_path(*id) {
                n += 1;
            }
        }
        self.meshes_dirty = true;
        n
    }

    /// Workpiece material of the stock: the tools take its cutting values
    /// and every operation is recalculated (tool values, then the formula);
    /// their paths are outdated and removed. Returns the number of
    /// recalculated operations (0: unchanged material).
    pub fn set_workpiece_material(&mut self, material: crate::cam::tool_library::Material) -> usize {
        if self.cam.library_material == material {
            return 0;
        }
        self.cam.library_material = material;
        self.tool_table.material = material;
        let _ = self.cam.sync_tools_from_library(&mut self.scene);
        let machine = self.cam.tool_library.machine.clone();
        let ids: Vec<_> = self.cam_engine.operations.iter().map(|o| o.id).collect();
        let mut n = 0usize;
        for id in ids {
            let Some(op) = self.cam_engine.operation_mut(id) else {
                continue;
            };
            let Some(tool) = op.tool_id.and_then(|t| self.cam.tools.get(&t)) else {
                continue;
            };
            crate::cam::planning::apply_tool_defaults(op, tool);
            crate::cam::cutting_data::apply_formula_cut(op, tool, &machine, material);
            n += 1;
            self.invalidate_path(id);
        }
        self.meshes_dirty = true;
        n
    }

    /// „Werkzeugwerte übernehmen“: F, S, Zustellung, Schrittweite from the
    /// draft's tool (draft only; nothing is applied until Anwenden / OK).
    pub fn op_dialog_tool_defaults(&mut self) -> bool {
        let Some(d) = self.op_dialog.as_mut() else {
            return false;
        };
        let Some(tool) = d.draft.tool_id.and_then(|t| self.cam.tools.get(&t)) else {
            return false;
        };
        crate::cam::planning::apply_tool_defaults(&mut d.draft, tool);
        crate::cam::cutting_data::apply_formula_cut(
            &mut d.draft,
            tool,
            &self.cam.tool_library.machine,
            self.cam.library_material,
        );
        true
    }

    /// M79 — an invalid path leaves the viewport: the toolpath of `id` is
    /// removed (scene object, caches) and the operation is marked outdated
    /// („Bahn veraltet — Planen → Bahnen“ until the paths are rebuilt).
    pub fn invalidate_path(&mut self, id: OperationId) -> bool {
        let Some(op) = self.cam_engine.operation_mut(id) else {
            return false;
        };
        // „Nichts zu fräsen“ is a result of the old inputs as well.
        let had_note = crate::cam::session::nothing_to_cut_note(op).is_some();
        op.strategy_notes.retain(|n| {
            !n.starts_with(crate::cam::session::NOTHING_TO_CUT_NOTE)
                && !n.starts_with(crate::cam::engagement_angle::NOTE_PREFIX)
        });
        let tid = op.toolpath_id.take();
        self.cam.engagement_reports.remove(&id);
        if tid.is_none() && !had_note {
            return false;
        }
        if let Some(tid) = tid {
            self.cam.remove_toolpath(&mut self.scene, tid);
        }
        self.cam.outdated_ops.insert(id);
        self.meshes_dirty = true;
        true
    }

    /// M79 — paths whose inputs changed since their generation (stock, tool
    /// table, setup / WCS, operation, or any earlier operation) leave the
    /// viewport: the first changed operation in machining order and every
    /// later one with a path. Returns the number of removed paths.
    pub fn check_path_inputs(&mut self) -> usize {
        if self.cam.path_inputs.is_empty() {
            return 0;
        }
        let now = self.cam.path_input_fingerprints(&self.cam_engine);
        let order: Vec<_> = if self.cam_engine.operation_order.is_empty() {
            self.cam_engine.operations.iter().map(|o| o.id).collect()
        } else {
            self.cam_engine.operation_order.clone()
        };
        let first_changed = order.iter().position(|id| {
            self.cam_engine.operation(*id).is_some_and(|o| {
                o.toolpath_id.is_some() || crate::cam::session::nothing_to_cut_note(o).is_some()
            })
                && self.cam.path_inputs.get(id) != now.get(id)
        });
        let Some(p) = first_changed else {
            return 0;
        };
        let mut n = 0;
        for id in &order[p..] {
            if self.invalidate_path(*id) {
                self.cam.path_inputs.remove(id);
                n += 1;
            }
        }
        if n > 0 {
            self.status = format!("Eingaben geändert · {n} Bahnen veraltet und entfernt — Planen → Bahnen");
        }
        n
    }

    /// M77 — the facing pass (FaceMilling on the same planar face) that
    /// follows an adaptive or stock clearing, if any.
    pub fn face_after_op(&self, adaptive: OperationId) -> Option<OperationId> {
        let op = self.cam_engine.operation(adaptive)?;
        if !matches!(op.kind, OperationKind::AdaptiveClearing | OperationKind::StockClearing) {
            return None;
        }
        self.cam_engine
            .operations
            .iter()
            .find(|o| o.kind == OperationKind::FaceMilling && o.feature_id == op.feature_id)
            .map(|o| o.id)
    }

    /// M77 — switch the facing pass after an adaptive face clearing on / off:
    /// off deletes it (with its path, M76); on adds it with the clearing's
    /// tool and setup (tool defaults), placed right after the clearing.
    pub fn set_face_after(&mut self, adaptive: OperationId, want: bool) {
        let existing = self.face_after_op(adaptive);
        match (want, existing) {
            (false, Some(fid)) => {
                self.delete_operation(fid);
            }
            (true, None) => {
                let Some(op) = self.cam_engine.operation(adaptive).cloned() else {
                    return;
                };
                let nid = self.cam_engine.add_operation(
                    op.feature_id,
                    OperationKind::FaceMilling,
                    op.tool_id,
                    op.setup_id,
                );
                let tool = op.tool_id.and_then(|t| self.cam.tools.get(&t)).cloned();
                let machine = self.cam.tool_library.machine.clone();
                let material = self.cam.library_material;
                if let Some(face) = self.cam_engine.operation_mut(nid) {
                    if let Some(t) = &tool {
                        crate::cam::planning::apply_tool_defaults(face, t);
                        crate::cam::cutting_data::apply_face_cut(face, t, &machine, material);
                    }
                    face.name = format!(
                        "{} — {}",
                        OperationKind::FaceMilling.label(),
                        op.name.split(" — ").nth(1).unwrap_or("")
                    );
                    face.sequence = op.sequence + 1;
                }
                self.cam_engine.recompute_order();
                self.status = "Planfräsen nach dem Räumen hinzugefügt — Planen → Bahnen".into();
            }
            _ => {}
        }
    }

    /// M76 — delete an operation with everything that belongs to it: its
    /// toolpath (scene object, caches) and an open dialog on it. Every later
    /// operation that has a path is marked outdated — it was computed on the
    /// rest material the deleted one left behind.
    pub fn delete_operation(&mut self, id: crate::scene::object_id::OperationId) -> bool {
        let Some(op) = self.cam_engine.operation(id).cloned() else {
            return false;
        };
        let order = self.cam_engine.operation_order.clone();
        let pos = order.iter().position(|o| *o == id);
        if self.op_dialog.as_ref().is_some_and(|d| d.op_id == id) {
            self.op_dialog = None;
        }
        if !self.cam_engine.remove_operation(id) {
            return false;
        }
        self.cam.outdated_ops.remove(&id);
        self.cam.pocket_diagnoses.remove(&id);
        self.cam.engagement_reports.remove(&id);
        if let Some(tid) = op.toolpath_id {
            self.cam.remove_toolpath(&mut self.scene, tid);
        }
        let mut outdated = 0usize;
        if let Some(p) = pos {
            for later in order.iter().skip(p + 1) {
                // M79: invalid paths are removed from the viewport.
                if self.invalidate_path(*later) {
                    outdated += 1;
                }
            }
        }
        self.meshes_dirty = true;
        self.status = if outdated > 0 {
            format!("{} gelöscht · {outdated} Bahnen veraltet und entfernt — Planen → Bahnen", op.name)
        } else {
            format!("{} gelöscht", op.name)
        };
        true
    }

    /// Delete several operations (browser multi-selection), each as
    /// [`Self::delete_operation`]; one status line for all.
    pub fn delete_operations(&mut self, ids: &[crate::scene::object_id::OperationId]) -> usize {
        let before: std::collections::HashSet<_> = self
            .cam_engine
            .operations
            .iter()
            .filter(|o| o.toolpath_id.is_some())
            .map(|o| o.id)
            .collect();
        let deleted = ids.iter().filter(|id| self.delete_operation(**id)).count();
        if deleted > 1 {
            let lost = before
                .iter()
                .filter(|id| !ids.contains(id))
                .filter(|id| self.cam_engine.operation(**id).is_some_and(|o| o.toolpath_id.is_none()))
                .count();
            self.status = if lost > 0 {
                format!("{deleted} Operationen gelöscht · {lost} Bahnen veraltet und entfernt — Planen → Bahnen")
            } else {
                format!("{deleted} Operationen gelöscht")
            };
        }
        deleted
    }

    /// Close the dialog; `apply` = OK, otherwise Abbrechen (draft dropped).
    pub fn close_op_dialog(&mut self, apply: bool) {
        if apply {
            self.apply_op_dialog();
        } else if self.op_dialog_dirty() {
            self.status = "Änderungen verworfen".into();
        }
        self.op_dialog = None;
    }
}
