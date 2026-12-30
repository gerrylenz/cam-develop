#!/usr/bin/env bash
# Tool library, machine profile and app settings of CAMbene between this
# repository (userdata/) and the data folder of the machine.
#   bash scripts/userdata.sh save      data folder → userdata/ (then commit)
#   bash scripts/userdata.sh restore   userdata/ → data folder (after a pull)
# Project files (*.camproj) and their STEP files: keep them in
# userdata/projects/ — the app opens and saves them there directly.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$ROOT/userdata"
case "$(uname -s)" in
  Darwin) DATA="$HOME/Library/Application Support/cambene" ;;
  MINGW*|MSYS*|CYGWIN*) DATA="${LOCALAPPDATA}/cambene" ;;
  *) DATA="${XDG_CONFIG_HOME:-$HOME/.config}/cambene" ;;
esac
# Not taken over yet: the program up to 0.7.96 kept it as cam-develop.
[[ -d "$DATA" || ! -d "$(dirname "$DATA")/cam-develop" ]] || DATA="$(dirname "$DATA")/cam-develop"
FILES=(cam_tools.json app.ron)
case "${1:-}" in
  save)
    mkdir -p "$SRC"
    for f in "${FILES[@]}"; do
      [ -f "$DATA/$f" ] && cp -v "$DATA/$f" "$SRC/$f"
    done
    ;;
  restore)
    mkdir -p "$DATA"
    for f in "${FILES[@]}"; do
      if [ -f "$SRC/$f" ]; then
        [ -f "$DATA/$f" ] && cp "$DATA/$f" "$DATA/$f.bak"
        cp -v "$SRC/$f" "$DATA/$f"
      fi
    done
    echo "Vorige Dateien als *.bak im Datenordner: $DATA"
    ;;
  *)
    echo "Aufruf: $0 save|restore" >&2
    exit 2
    ;;
esac
