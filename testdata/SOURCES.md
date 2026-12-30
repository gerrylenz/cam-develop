# Herkunft der Testmodelle direkt in `testdata/`

Diese Modelle brauchen die Tests in `src/app/pose_survey_tests.rs` und
`src/app/commands_tests.rs`. Sie sind eigene Testteile des Repo-Inhabers und
stehen unter derselben Lizenz wie das Repository (Apache-2.0). Bestätigt am
2026-12-05, auch für die Dateien, deren STEP-Kopf einen fremden Werkzeugnamen
trägt (`Milling-test.step`: ST-Developer; `bar_cross_holes.step`,
`hole_on_pocket_wall.step`).

- `baluster.step` — gedrechselte Säule 50 × 50 × 300 entlang X mit Vierkant
  an beiden Enden, Wülsten, Kehlen, Taille und Kugel. Erzeugt von
  `scripts/gen_baluster_step.rs`; Testteil für Profil drehfräsen (4-Achs-
  simultan).
- `bar_cross_holes.step` — Rundstab mit Querbohrungen, Testteil für die
  Drehachse (3+1).
- `engraved_cylinder.step` — Rundstab Ø50 × 100 entlang X mit vier
  eingravierten Wörtern (0,8 mm tief, 1 mm breit), je eines pro Drehlage:
  „CAM“ 0°, „4TH“ 90°, „AXIS“ 180°, „TEST“ 270° um X. Erzeugt von
  `make_engraved_cylinder` (`src/app/pose_survey_tests.rs`), Buchstaben aus
  geraden Strichen ohne Schriftart.
- `fig8.step` — Platte 85 × 196 × 20 mit Bohrungen Ø30 und Ø60.
- `hole_on_pocket_wall.step` — Bohrung in einer Taschenwand.
- `Milling-test.step` — kleines Frästeil für Plan und Bahnen.
- `wrap_cylinder.step` — Welle entlang X mit einer Ringnut, einer Tasche und
  einer schmalen Nut auf dem Mantel, Testteil für das Abwickeln. Erzeugt von
  `scripts/gen_wrap_cylinder_step.rs`.
- `stl/rund_45.step` — dünnes Rohr Ø50 × 0,5 entlang Y, 130 lang, ohne
  Ausschnitte, ein Ende unter 45° abgeschnitten. Beispielteil für den
  Plasmaschnitt am Rohr. Gezeichnet in SolidCraft.
- `stl/rund_45x2.step` — dasselbe Rohr, das Ende rund ausgeschnitten, passend
  auf ein quer liegendes Rohr Ø50. Gezeichnet in SolidCraft.

Weitere Testmodelle unter `testdata/models/` liegen nur lokal und gehören
nicht ins Repository.
