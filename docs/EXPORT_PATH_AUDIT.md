# EXPORT_PATH_AUDIT — Phase 13.29 / aktualisiert 13.30–13.35

Inventur aller Wege, über die G-Code erzeugt, vorbereitet, gespeichert oder exportiert wird.

Welche Prüfung wofür zuständig ist und in welcher Reihenfolge sie laufen, steht
im [Prüfvertrag](PRUEFVERTRAG.md). Diese Seite hält den Stand der Phase 13 fest.

## Aufrufgraph (produktiv)

```
Toolbar export_toolpath
  → resolve_toolbar_prepared_export
       ├─ Rest-Preflight (same path + matching WCS)
       │    → issue_rest_export_permit(status, CoverageVerdict, PreparedExport)
       │    → save_prepared_export(path, prep, permit)
       └─ Klassisch (kein Rest-Match)
            → PreparedExport::prepare + validate_roundtrip
            → CamSession::assess_classical_export_prepared
            → assess_swept_assembly_collision(world_toolpath)
            → evaluate_classical_export_safety / Coverage
            → issue_classical_export_permit_from_diagnosis
            → save_prepared_export(path, prep, permit)

GUI-Automation (application.rs Rest-Demo)
  → issue_rest_export_permit
  → save_prepared_export(path, prep, permit)

Direkte produktive Save-API
  → save_prepared_export
       → ExportSafetyPermit::require_gcode_export (Unrestricted only)
       → ExportSafetyPermit::assert_matches_prepared(prep)
       → atomare Dateischreibe (tmp → rename)
```

## Geschlossen in Phase 13.36: `save_toolpath_file*`

`save_toolpath_file` / `_with_origin` / `_with_frame` sind **`cfg(test)` only** und nicht mehr in der produktiven `pub use`-Fläche.

- Produktiver Schreibpfad: ausschließlich `save_prepared_export` + `assert_matches_prepared`.
- Release-Builds exportieren die generischen Toolpath-Writer nicht.

Diagnose/Test (kein produktiver Export):

- `format_toolpath_gcode*` / `format_prepared_export` / `PreparedExport::format_gcode` — Serialisierung ohne Datei
- `save_prepared_export_diagnostic_unchecked` — `cfg(test)` only
- Phase-Tests, die `fs::write` für Artefakte nutzen (nicht G-Code-Produktion)

## Pfadtabelle

| Eigenschaft | Rest-CAM-Export | Klassischer Nicht-Rest-Export | Toolbar | Direkte Save-API |
|---|---|---|---|---|
| Einstiegspunkt | `issue_rest_export_permit` + `save_prepared_export` | `assess_classical_export_prepared` + Permit | `export_toolpath` / `resolve_toolbar_prepared_export` | **`save_prepared_export`** (produktiv) |
| Toolpath-Quelle | Preflight `PreparedExport` | Session → `PreparedExport::prepare` | aktiv / erste Bahn | PreparedExport |
| Maschinenmodell | Preflight Accessibility / CAD | Session-Tisch/CAD; sonst Coverage Unknown | wie Rest oder klassisch | über Bewertung |
| Werkzeugmodell | Coverage-Eintrag / CAD | gebundenes Op-Werkzeug (Pflicht) | wie links | über Bewertung |
| Fixture-Modell | Preflight Fixtures/KeepOuts | Session-Fixtures/CAD | wie links | über Bewertung |
| Kollisionsprüfung | Rest-Preflight (Swept) | **Swept auf PreparedExport-World** (ab 13.30) | Rest oder klassisch Swept | keine eigene |
| Coverage-Bewertung | `CoverageVerdict` im Package | `evaluate_classical_export_safety` | dieselbe Policy | Permit Unrestricted |
| Freigabeentscheidung | Rest-Status + Verdict | Classical Diagnosis | `ExportSafetyPermit` | `require_gcode_export` + Match |
| Dateischreiben | `write_gcode_atomic` nach Gate | nach Gate | nach Gate | nach Gate |

## Sicherheitsbewertung klassischer Nicht-Rest-Export (Stand 13.35)

1. Toolbar-Klassik: 3-Achs-Check, Tool-Profil, PreparedExport-Roundtrip, **Swept** (`assess_classical_export_prepared`), Coverage, Permit.
2. Unrestricted nur bei Exact/proven Conservative Tool-CAD, geprüftem Tisch/Fixture-Kontext, `machine_axis_ok`, Clear/CuttingContact.
3. Heuristik-Katalog → höchstens Limited → kein G-Code.
4. Fehlender Stock / Unproven / Kollision → Unknown oder Rejected → kein Permit.
5. GUI und API teilen dieselbe Freigabekette; produktiver Schreibpfad nur `save_prepared_export`.

## Policy (zentral)

| Freigabeklasse | G-Code-Export |
|---|---|
| Unrestricted | zulässig (innerhalb 3-Achs-/Maschinenlimits) |
| AcceptedLimitedCoverage | gesperrt |
| Rejected | gesperrt |

Keine zweite Freigabetypologie — `ReleaseClass` aus Phase 13.28.  
