# Werkzeugbahn-Begrenzung (FaceMilling / StockClearing)

## Ursache

`face_xy_half_extents` bildete ein Cut-Frame-Rechteck aus Feature∪Stock-AABB-Ecken.
Bei geneigtem Cut-Frame überschätzt das die Quader-Silhouette. Face und StockClear
teilten dieselbe XY-Region; Feed-Segmente ohne Materialkontaktprüfung.

## Korrektur (Scope: nur FaceMilling + StockClearing)

- **Region:** projizierte Polygonkontur (Stock = Konvexhülle der 8 Box-Ecken; Feature = Boundary/Bounds)
- **Face XY:** Feature-Silhouette ⊕ Lead(+R); Stock nur für Z-Overhang
- **StockClear XY:** Stock-Silhouette; nicht Feature-Union
- **Engagement-Filter:** Feed→Feed kürzen; Rapid/Anfahrt/Rückzug unverändert

## Kontaktprüfung — kein Kollisionscheck / keine Abtragssimulation

Die Prüfung stellt nur fest, ob entlang eines Feed-Segments voraussichtlich
**Materialkontakt** besteht. Sie ersetzt weder Maschinen-Kollisionsprüfung noch
exakte Restmaterialsimulation.

| Werkzeugtyp | Modell | Zuverlässigkeit |
|-------------|--------|-----------------|
| EndMill, FaceMill | Endlicher Zylinder: Spitze → Spitze+Approach·flute_length, Radius D/2 | Zuverlässig für diesen Filter |
| BallMill | Kugel Radius D/2 an der Spitze | Näherung (für Kugel sinnvoll) |
| BullNose | Zylinder (Eckenradius ignoriert) | Näherung |
| Chamfer/Taper/Drill | Zylinder D/2 × flute_length | Nur Näherung |

Abtastung: Schrittweite `≤ clamp(0.5·R, 0.25, 1.0) mm`; Sample-Anzahl skaliert mit Segmentlänge (kein festes Low-Cap, das die Schrittweite vergrößert).

## Kumulative Restmaterial-Übergabe (Face / StockClear)

In `CamSession::generate_planned_toolpaths`:

1. `HeightField::from_stock` einmal vor dem Ops-Loop
2. Face/StockClear: `generate_with_rest(job, id, Some(&hf))`
3. Nach Erfolg: `hf.apply_toolpath_append(&tp, 1.0, …)` — **kein** Reset
4. Adaptive/Pocket/Contour/Slot: weiter `rest=None`

`apply_toolpath` setzt weiterhin zurück (Playback/Sim einer einzelnen Bahn).  
`apply_toolpath_append` erhält den Zustand für die Generierungskette.

## Dateien

- `src/cam/toolpath_gen/region.rs`
- `src/cam/toolpath_gen/mod.rs` (Region-API, Filter, Rest-Engagement)
- `src/cam/toolpath_gen/strategies.rs` (`face_zigzag`, `stock_clear_zigzag`)
- `src/cam/heightfield.rs` (`apply_toolpath_append`)
- `src/cam/session.rs` (`generate_planned_toolpaths`)
