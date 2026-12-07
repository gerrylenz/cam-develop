# Herkunft der Dateien in `assets/`

Alle Modelle sind eigene Geometrie und stehen unter derselben Lizenz wie das
Repository (Apache-2.0).

- `tisch.step` — T-Nuten-Tisch 600 × 900 × 20, erzeugt von
  `scripts/gen_t_slot_table_step.rs`.
- `futter_k11_100.step` (2026-12-06) — vereinfachtes Dreibackenfutter mit
  typischen K11-100-Maßen (Ø 100, Körperlänge 55, Backenüberstand 30 —
  Annahme, am eigenen Futter nachmessen), Backen auf die Bohrung Ø 22
  geschlossen. Erzeugt von `make_chuck_k11_100_step`
  (`src/cam/chuck_model.rs`, `cargo test --release make_chuck_k11_100_step
  -- --ignored`). Im Programm entsteht das Futter aus den Futterdaten im
  Setup; Setup → Achsen → „Futter als STEP speichern…“ schreibt es mit
  eigenen Maßen.
