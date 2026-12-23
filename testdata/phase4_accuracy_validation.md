# Phase 4 — Genauigkeit & praktische Validierung

## Occupancy (Session-Default)

| Parameter | Default | Bedeutung |
|-----------|---------|-----------|
| `stock_occupancy_max_cell_mm` | **1.0 mm** | Ziel-Zellkante |
| `stock_occupancy_resolution` | **96** | Hard-Cap Zellen/Achse (Legacy: feste n, wenn max_cell≤0) |
| `heightfield_max_cell_mm` | **1.0 mm** | HF-Zielzelle |
| `heightfield_resolution` | abgeleitet | `ceil(extent/max_cell)`, Cap = Occupancy-Cap |

Beispiel 20×20×10 mm Quader: Occupancy **1.0×1.0×1.0 mm**, n=(20,20,10), `capped=false`.  
Beispiel 100 mm Envelope bei Cap 96: Zelle ≈ **1.04 mm**, `capped=true` (erkennbar in `last_occupancy_report`).

Mesh: Body-Display-Mesh, Weld 1e-4 mm, Near-Closed-Toleranz (≤2 % Boundary-Edges). Tessellation für Stock-Tests: **0.05 mm** Lineardeflection (`phase4_step_box_…`). UI-Default oft Medium=0.1 mm.

## Remapping (vor → nach)

| | Phase 3 (res=40, SDF) | Phase 4 (res=64, bilinear + adaptive Z) |
|--|----------------------|------------------------------------------|
| Einzel-Roundtrip Z↔45° | — | **&lt; 0.6 mm** (`remap_single_hop_…`) |
| Multi-Hop (3) | ~**2.5 mm** | **&lt; 1.2 mm** |
| Ziel-Tol Roundtrip | — | `max(0.75, 0.75·cell_xy)` mm |

Keine zweite Materialverwaltung. Abfrage über `remaining_contains_world` (bilinear), nicht SDF.

## HF ↔ Occupancy

Beide über `*_max_cell_mm` gekoppelt; Session ruft `sync_heightfield_resolution_from_stock` nach Occupancy-Build.

## Praktische STEP-Prüfung

**Automatisiert (geometrisch, kein Viewport-Screenshot):**

- Test `phase4_step_box_occupancy_and_remap_validation`
- Lädt `testdata/box.step`, Occupancy aus Body-Mesh, Mill + Remap Z→30°→Z
- Assert: Occupancy aktiv, Zelle ≤~1 mm, Remap-Fehler &lt; Tol

**Manuell im Programm** (Checklist): siehe `phase3_visual_checklist.md`, ergänzt um:

1. Tessellation auf Fein (0.01–0.05) stellen vor „Rohteil aus Auswahl“.
2. Rohteil-Name muss `[Occupancy]` zeigen; bei Cap: Zellgröße in Log/`last_occupancy_report` prüfen.
3. Szenarien L / 30° / 45° / Frame-Wechsel / BallMill wie zuvor.

Viewport-Screenshots wurden in dieser Agent-Session **nicht** erzeugt (native egui/wgpu, keine UI-Automatisierung). Die STEP-Pipeline-Validierung ist der verbindliche geometrische Nachweis.

## Regression

```bash
CARGO_TARGET_DIR=$HOME/.cache/cam-develop/target \
  cargo test --bin cam-develop -- --test-threads=1
CARGO_TARGET_DIR=$HOME/.cache/cam-develop/target \
  cargo build --bin cam-develop
```
