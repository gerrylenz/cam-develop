# Prüfvertrag: Welche Prüfung wofür zuständig ist

Für Entwickler. Keine einzelne Prüfung gibt eine Bahn allein frei: Jede ist
für eine Frage zuständig, und erst alle zusammen geben das Programm frei. Wer
eine davon ändert, hält sich an die Regeln am Ende.

## Die vier Prüfungen

| Prüfung | Frage | Material und Geometrie | Kann nicht sehen |
|---|---|---|---|
| Fertigteil: `PartGougeChecker` ([part_gouge.rs](../src/cam/part_gouge.rs)) | Schneidet das Werkzeug in das fertige Teil? | Rechennetz jedes Teilkörpers ([calc_mesh.rs](../src/cad/calc_mesh.rs)); nur ein Objekt ohne CAD-Körper bringt sein geladenes Netz mit | Verletzungen unterhalb von `PART_LATERAL_TOL_MM` und `PART_AXIAL_TOL_MM` |
| Restmaterial: `check_path_against_rest` ([rest_motion_check.rs](../src/cam/rest_motion_check.rs)) | Trifft ein Eilgang oder der Schaft/Halter stehendes Material? | `RestVolume3D`, abgetragen in der Reihenfolge des Plans | Streifkontakte unter einer halben Zelle |
| Baugruppe: `check_toolpath_3d` ([collision/engine.rs](../src/cam/collision/engine.rs)) | Trifft das ganze Werkzeug samt Halter ein Hindernis? | die Körper, die der Aufrufer übergibt: Spannmittel, bei gedrehtem Teil der Tisch | was nicht übergeben wurde |
| Überstrichenes Volumen: `assess_swept_assembly_collision` ([accessibility.rs](../src/cam/rest_machining/accessibility.rs)) | Ist die Baugruppe gegen Maschine und Aufspannung nachgewiesen, und wie gut ist die Geometrie belegt? | Tisch (nur bei aufrechtem Teil), Spannmittel, Werkzeugmodell | Lage am gedrehten Tisch (dafür: Baugruppe) |

## Wann geprüft wird

**Beim Planen** (`CamSession::generate_planned_toolpaths`). Eine abgelehnte
Bahn wird verworfen, der Grund steht als „Bahn verworfen: …“ an der Operation:

1. Eingriff: Eintauchen, Zustellung und Reichweite des Werkzeugs gegen das
   Höhenfeld. Das Höhenfeld ist ein Planungsmodell; es gibt nichts zum Export
   frei. Abgewickelte Bahnen prüft hier ihre eigene Strategie.
2. Fertigteil.
3. Taschen: Materialbilanz mit `RestVolume3D`. Nur eine vollständig
   bearbeitete Tasche darf später exportiert werden.

**Beim Export** (`resolve_toolbar_prepared_export` in
[commands.rs](../src/app/commands.rs), für eine Bahn ebenso wie für jeden
Abschnitt des Programms). Die erste Ablehnung beendet den Export:

1. `export_prechecks`: Rollen aller Körper bekannt, Features seit dem Planen
   unverändert, Achslage und Werkzeugform ausführbar.
2. Bahn gehört zum geprüften Werkzeug, Bohrungen haben ihr Maß, Taschen sind
   vollständig bearbeitet.
3. `PreparedExport`: Die Punkte werden so gerundet, wie sie in der Datei
   stehen, und zurückgelesen. Alle folgenden Prüfungen sehen diese Punkte.
4. `assert_export_motion_safe`: Arbeitsraum, Opferplatte, gedrehter Tisch
   (Baugruppe), Restmaterial, Spannmittel (Baugruppe).
5. `assert_part_intact`: Fertigteil, mit denselben Ausnahmen wie beim Planen.
6. `assess_classical_export_prepared`: überstrichenes Volumen und
   Nachweisgüte.
7. `ExportSafetyPermit`: nur aus Schritt 6 oder aus der Vorprüfung der
   Restbearbeitung, gebunden an den Inhalt der Bahn.
8. Anfahrt zum Startpunkt: `checked_approach_height` gegen Restmaterial und
   Spannmittel.
9. Schreiben: Der Text entsteht nur mit passendem Permit. Das
   NC-Programm aus mehreren Bahnen liest `verify_program` zurück; was das
   Postprozessor-Skript schreibt, wird ebenfalls zurückgelesen und verglichen.

## Abweichende Wege

| Weg | Fertigteilprüfung | Was sonst anders ist |
|---|---|---|
| Restbearbeitung mit Vorprüfung | gleiche Prüfung | Die Vorprüfung ersetzt Schritt 6; sie gilt nur, solange Auftrag und Restmaterial unverändert sind |
| 4-Achs-simultan (Abwickeln, Rundum) | gleiche Prüfung; bei Profildrehfräsen und Rundum 3D stattdessen die der Strategie (`has_own_part_check`) | Tisch und Arbeitsraum werden in der Lage jedes Punktes geprüft |
| Plasma | eigene Prüfung der Konturen | eigener Weg `build_plasma_program`: Features unverändert, Fahrweg, Programm zurückgelesen; keine Restmaterial- und keine Halterprüfung |

## Regeln für Änderungen

1. **Unbekannt sperrt.** Fehlendes Netz, fehlende Höhe, offene Kante, kein
   Rohteil oder kein Werkzeug sind nie „frei“.
2. **`RestVolume3D` entscheidet über Material.** Höhenfelder und
   Anzeigenetze entscheiden nichts.
3. **Keine Prüfung ersetzt eine andere.** Wer eine weglässt, muss zeigen,
   welche die Frage beantwortet, und es in die Tabelle oben eintragen.
4. **Planen und Prüfen teilen sich die Toleranzen** in
   [tolerances.rs](../src/geometry/tolerances.rs). Eine eigene Zahl an einer
   Stelle führt zu Bahnen, die geplant und danach abgelehnt werden.
5. **Kein Weg an der Freigabe vorbei.** Geschrieben wird nur mit
   `ExportSafetyPermit` (Plasma: nur über `build_plasma_program`).
