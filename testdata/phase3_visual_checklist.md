# Phase 3 — Manuelle visuelle Prüfliste (F5 Abschluss)

Automatisierte UI-Screenshots sind nicht vorhanden. Diese Schritte sind reproduzierbar in der Desktop-App (`cam-develop`).

## Voraussetzungen

- Binary: `CARGO_TARGET_DIR=$HOME/.cache/cam-develop/target cargo build --bin cam-develop`
- Testdaten unter `testdata/` (`box.step`, `bolted_flange.step`, `tasche.step`, …)

## Stock-Shape-Politik (Session)

| Situation | StockShape | Hinweis |
|-----------|------------|---------|
| `Rohteil aus Auswahl` + geschlossenes Körper-Mesh | **Occupancy** | `stock_aabb_fallback_reason = None` |
| Mesh offen / nicht manifold / Volumen unbrauchbar | **Aabb** | Grund in `stock_aabb_fallback_reason` |
| `set_stock_from_aabb` / Projekt ohne Occupancy | **Aabb** | explizit |
| Unit-Tests mit `from_oriented_box` | **OrientedBox** | nicht Session-Default |

Rohteil-Name in der Struktur enthält `[Occupancy]` bzw. `[Aabb]`.

## Szenario 1 — L-förmiges Rohteil

1. Occupancy-Stock aus zwei Quadern (oder CAD-L) erzeugen / laden.
2. HeightField / Restmaterial-Mesh einblenden.
3. **Erwartung:** Notch ohne Material; Abtrag nur in L-Armen.

## Szenario 2 — 30° Approach

1. Planare Fläche / Setup mit Approach ≈ `(0, 0.3, 0.95)`.
2. Face/StockClear erzeugen, Restmaterial anzeigen.
3. **Erwartung:** Rapids entlang Approach; kein Material außerhalb der Occupancy-/OBB-Silhouette.

## Szenario 3 — 45° Approach

Wie Szenario 2 mit Approach ≈ `(0.5, 0, 0.866)` bzw. 45°-OBB-Rohteil.

## Szenario 4 — CutFrame-Wechsel

1. Op1 Welt-Z abtragen, Op2 geneigt (30° oder 45°).
2. **Erwartung:** abgetragene Zone bleibt leer; ungeschnittenes Material bleibt; kein AABB-Luftschnitt.

## Szenario 5 — BallMill geneigt

1. BallMill, CutFrame = Approach der Bahn.
2. **Erwartung:** kugelförmiger Abtrag (Rand höher als Zentrum); bei Achse ≠ Feld-Z kein Abtrag (`ball_axis_rejected`).

## Einheitstests als geometrischer Ersatz

Wenn die UI nicht gestartet wird, gelten als Nachweis:

- `session_mesh_stock_occupancy_workflow`
- `solid_init_rotated_30_45_excludes_aabb_air`
- `remap_roundtrip_error_bounds`
- `ballmill_*` / `integration_oriented_stock_remap_and_ball`

Ausführung: `cargo test --bin cam-develop -- --test-threads=1`
