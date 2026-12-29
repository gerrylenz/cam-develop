#!/usr/bin/env bash
# Windows (Git Bash): builds the program (scripts/build.sh) and packs it as a
# portable ZIP — unpack anywhere, start cam-develop.exe:
#   ~/.cache/cam-develop/dist/cam-develop-<version>-windows-x86_64.zip
#
#   bash scripts/build-windows-zip.sh
#
# Like build-appimage.sh it always builds first and stops when the program
# does not carry the commit of HEAD. Next to the ZIP it writes <ZIP>.sha256.
# Upload both files to the GitHub release.
#
# The ZIP holds the program (libstdc++ linked in, no MinGW needed), the table
# STEP model, the Open CASCADE resource files (in `occt`, the program finds
# them itself), LICENSE, NOTICE and the OCCT licence texts.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
case "$(uname -s)" in
  MINGW* | MSYS* | CYGWIN*) ;;
  *) echo "Nur unter Windows (Git Bash); für Linux: scripts/build-appimage.sh" >&2; exit 1 ;;
esac
CACHE="${XDG_CACHE_HOME:-$HOME/.cache}/cam-develop"
DIST="$CACHE/dist"

# Above every published release, whichever machine built it.
# shellcheck source=release-number.sh
source "$ROOT/scripts/release-number.sh"
raise_build_number "$ROOT" "$CACHE"

# A release is built whole, without parts of earlier builds.
CARGO_INCREMENTAL=0 bash "$ROOT/scripts/build.sh"

BIN="$DIST/cam-develop.exe"
[[ -f "$BIN" ]] || { echo "Kein Build unter $BIN" >&2; exit 1; }
HEAD_SHA="$(git -C "$ROOT" rev-parse HEAD)"
if ! grep -aqF "$HEAD_SHA" "$BIN"; then
  echo "Das Programm unter $BIN stammt nicht von HEAD ($HEAD_SHA) — kein ZIP gebaut." >&2
  exit 1
fi
if [[ -n "$(git -C "$ROOT" status --porcelain --untracked-files=no)" ]]; then
  echo "Hinweis: nicht committete Änderungen sind im Programm enthalten." >&2
fi
# Runs without MinGW: no libstdc++ / libgcc / winpthread DLL imported.
if objdump -p "$BIN" | grep -qiE 'DLL Name: (libstdc|libgcc|libwinpthread)'; then
  echo "Das Programm braucht MinGW-DLLs — kein ZIP gebaut." >&2
  exit 1
fi

# Version as in the title bar: major.minor from Cargo.toml, build number.
VERSION_MM="$(sed -n 's/^version = "\([0-9]*\)\.\([0-9]*\)\..*/\1.\2/p' "$ROOT/Cargo.toml" | head -1)"
# Of the program just built (scripts/build.sh), not the counter.
BUILD="$(tr -cd '0-9' <"$DIST/cam-develop.build_number")"
[[ -n "$BUILD" ]] || { echo "Build-Nummer des Programms fehlt: $DIST/cam-develop.build_number" >&2; exit 1; }
VERSION="$VERSION_MM.$BUILD"

OCCT_INST="${OCCT_INST:-$CACHE/occt-V8_0_2}"
OCCT_RES="$OCCT_INST/share/opencascade/resources"
# The Windows install keeps the resources under src.
[[ -d "$OCCT_RES" ]] || OCCT_RES="$OCCT_INST/src"
OCCT_DOC="$OCCT_INST/share/doc/opencascade"

NAME="cam-develop-$VERSION-windows-x86_64"
STAGE="$CACHE/windows-zip/$NAME"
rm -rf "$CACHE/windows-zip"
mkdir -p "$STAGE/occt" "$STAGE/doc"

cp "$BIN" "$STAGE/cam-develop.exe"
# Table, chuck and vise jaw come from the fixtures folder of the data folder
# (src/app/appdata.rs: downloaded at the first start).
cp "$ROOT/LICENSE" "$ROOT/NOTICE" "$STAGE/doc/"
if [[ -d "$OCCT_RES" ]]; then
  for d in StdResource XSTEPResource XCAFResource SHMessage UnitsAPI XmlOcafResource Shaders; do
    [[ -d "$OCCT_RES/$d" ]] && cp -r "$OCCT_RES/$d" "$STAGE/occt/"
  done
else
  echo "Warnung: OCCT-Ressourcen nicht gefunden ($OCCT_RES)" >&2
fi
# The OCCT licence texts lie in the install root on Windows.
for f in LICENSE_LGPL_21.txt OCCT_LGPL_EXCEPTION.txt; do
  for src in "$OCCT_DOC/$f" "$OCCT_INST/$f"; do
    if [[ -f "$src" ]]; then
      cp "$src" "$STAGE/doc/OCCT-$f"
      break
    fi
  done
done

OUT="$DIST/$NAME.zip"
rm -f "$OUT" "$OUT.sha256"
# Git Bash has no zip; Windows' own tar writes ZIP archives.
( cd "$CACHE/windows-zip" && /c/Windows/System32/tar.exe -a -c -f "$(cygpath -w "$OUT")" "$NAME" )
( cd "$DIST" && sha256sum "$(basename "$OUT")" >"$OUT.sha256" )
ls -lh "$OUT" "$OUT.sha256"
