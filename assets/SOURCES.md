# Herkunft der Dateien in `assets/`

Alle Modelle sind eigene Geometrie und stehen unter derselben Lizenz wie das
Repository (Apache-2.0). Die Schriften in `fonts/` sind fremd, siehe unten.

- `../appdata/fixtures/tisch.step` (seit 2026-12-21 dort) — T-Nuten-Tisch 600 × 900 × 20, erzeugt von
  `scripts/gen_t_slot_table_step.rs`.
- `../appdata/fixtures/futter_k11_100.step` (2026-12-06, seit 2026-12-18 in
  `appdata/fixtures`, siehe unten) — vereinfachtes Dreibackenfutter mit
  typischen K11-100-Maßen (Ø 100, Körperlänge 55, Backenüberstand 30 —
  Annahme, am eigenen Futter nachmessen), Backen auf die Bohrung Ø 22
  geschlossen. Erzeugt von `make_chuck_k11_100_step`
  (`src/cam/chuck_model.rs`, `cargo test --release make_chuck_k11_100_step
  -- --ignored`). Im Programm entsteht das Futter aus den Futterdaten im
  Setup; Setup → Achsen → „Futter als STEP speichern…“ schreibt es mit
  eigenen Maßen.
- `../appdata/fixtures/futter_k11_65…250.step` und `…_4backen.step`
  (2026-12-21) — weitere Futter, eigene vereinfachte Geometrie, erzeugt von
  `make_chuck_k11_series` (`src/cam/chuck_model.rs`). Körperlänge,
  Backenüberstand, Bohrung und Lochkreis der K11-160, -200 und -250 nach
  veröffentlichten Maßtabellen der Baureihe (Hersteller weichen um einige mm
  ab), das K11-100 wie das vorhandene Modell; das K11-65 und alle
  Backenbreiten sind angenommen. Die Vierbacken-Ausführung heißt im Handel
  K12.
- `icons/app_logo.svg` (2026-12-18) — App-Logo, eigene Zeichnung, erzeugt von
  `tools/icons/app_logo.py`. `icons/app_logo.png` (256 × 256, AppImage-Icon)
  ist daraus mit resvg gerendert (`cargo test --release make_app_logo_png --
  --ignored`) und danach verlustfrei mit zlib nachkomprimiert.
  `icons/app_logo.ico` (2026-12-19, Windows-Programm-Icon, 16 bis 256 px)
  ist ebenso gerendert (`cargo test --release make_app_logo_ico -- --ignored`).
- `../appdata/` (2026-12-18) — Dateien, die das Programm im Datenordner
  (`~/.config/cam-develop`) erwartet und beim Start von GitHub (Branch main) nachlädt:
  `tools/` (Fusion-Werkzeug- und Halterbibliotheken `tools.json`,
  `tools1.json`, `holder.json`) und `fixtures/` (Futter und
  `spannbacke.step`, Schraubstockbacke 20 × 100 × 40 mit Riffelung und zwei
  Senkbohrungen, eigene Geometrie, erzeugt von `make_vise_jaw_step` in
  `src/cam/machine.rs`). `appdata/manifest.json` listet sie mit Größe und
  SHA-256 — nach jeder Änderung `bash scripts/appdata-manifest.sh`.
- `fonts/single_line/` (2026-12-30) — Einlinien-Schriften zum Gravieren,
  unveränderte SVG-Dateien; Urheber und Lizenz stehen auch in jeder Datei:
  - `ReliefSingleLine.svg` — Relief SingleLine, © The Relief SingleLine
    Project Authors, <https://github.com/isdat-type/Relief-SingleLine>,
    SIL Open Font License 1.1 (`OFL.txt`)
  - `EMS*.svg` — EMS-Schriften von Sheldon B. Michaels, als SVG von Windell
    H. Oskay, <https://gitlab.com/oskay/svg-fonts>, SIL Open Font License 1.1
  - `TwinSans.svg` — Twin Sans von Keith Packard, gleiche Quelle, SIL Open
    Font License 1.1
  - `Hershey*.svg` — Hershey-Schriften, gleiche Quelle. The Hershey Fonts were
    originally created by Dr. A. V. Hershey while working at the U. S. National
    Bureau of Standards. The format of the Font data in this distribution was
    originally created by James Hurt, Cognition, Inc., 900 Technology Park
    Drive, Billerica, MA 01821. Frei nutzbar, auch gewerblich, wenn dieser
    Hinweis dabei bleibt.
