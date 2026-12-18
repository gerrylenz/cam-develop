# Herkunft der Dateien in `assets/`

Alle Modelle sind eigene Geometrie und stehen unter derselben Lizenz wie das
Repository (Apache-2.0).

- `tisch.step` — T-Nuten-Tisch 600 × 900 × 20, erzeugt von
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
- `icons/app_logo.svg` (2026-12-18) — App-Logo, eigene Zeichnung, erzeugt von
  `tools/icons/app_logo.py`. `icons/app_logo.png` (256 × 256, AppImage-Icon)
  ist daraus mit resvg gerendert (`cargo test --release make_app_logo_png --
  --ignored`) und danach verlustfrei mit zlib nachkomprimiert.
- `../appdata/` (2026-12-18) — Dateien, die das Programm im Datenordner
  (`~/.config/cam-develop`) erwartet und beim Start von GitHub (Branch main) nachlädt:
  `tools/` (Fusion-Werkzeug- und Halterbibliotheken `tools.json`,
  `tools1.json`, `holder.json`) und `fixtures/` (Futter und
  `spannbacke.step`, Schraubstockbacke 20 × 100 × 40 mit Riffelung und zwei
  Senkbohrungen, eigene Geometrie, erzeugt von `make_vise_jaw_step` in
  `src/cam/machine.rs`). `appdata/manifest.json` listet sie mit Größe und
  SHA-256 — nach jeder Änderung `bash scripts/appdata-manifest.sh`.
