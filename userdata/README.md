# Nutzerdaten

Die App liest und schreibt ihre Daten im Benutzerordner `~/.config/cam-develop`
(vorher `~/.local/share/cam-develop` — wird beim ersten Start übernommen).
Dieser Ordner im Repo ist die Kopie zum Mitnehmen:

- `cam_tools.json` — Werkzeugbibliothek und Maschinenprofil (Spindelleistung, Steifigkeit Portal %).
- `app.ron` — Einstellungen der App (Fenster, Ansicht, letzte Rohteil-Werte).
- `projects/` — Projekte (`*.camproj`) und ihre STEP-Dateien.

Sichern (Benutzerordner → Repo): `bash scripts/userdata.sh save`, dann committen.
Auf einem anderen Rechner nach dem Klonen: `bash scripts/userdata.sh restore`.

## Erinnerungen von Claude

`claude-memory/` im Klon ist das Gedächtnis von Claude für dieses Projekt. Es
liegt nur lokal und gehört nicht ins Repository.
In einem neuen Klon einmal `bash scripts/claude-memory-setup.sh` ausführen:
es trägt den Pfad dieses Ordners als `autoMemoryDirectory` in
`.claude/settings.local.json` ein (persönlich, nicht eingecheckt). Claude Code
liest und schreibt seine Erinnerungen dann direkt im Klon — ohne Symlink.
