# Nutzerdaten

Die App liest und schreibt ihre Daten im Benutzerordner `~/.config/cambene`
(vorher `cam-develop` dort oder in `~/.local/share` — wird beim ersten Start übernommen).
Dieser Ordner im Repo ist die Kopie zum Mitnehmen:

- `cam_tools.json` — Werkzeugbibliothek und Maschinenprofil (Spindelleistung, Steifigkeit Portal %).
- `app.ron` — Einstellungen der App (Fenster, Ansicht, letzte Rohteil-Werte).
- `projects/` — Projekte (`*.camproj`) und ihre STEP-Dateien.

Sichern (Benutzerordner → Repo): `bash scripts/userdata.sh save`, dann committen.
Auf einem anderen Rechner nach dem Klonen: `bash scripts/userdata.sh restore`.
