#!/usr/bin/env bash
# Builds the program (scripts/build.sh) and packs it into an AppImage:
#   ~/.cache/cam-develop/dist/CAMbene-<version>-x86_64.AppImage
#
#   bash scripts/build-appimage.sh
#
# It always builds first, so the AppImage holds the checked-out commit and the
# build number in its name is the program's own. (--build is still accepted
# and changes nothing.) After the build it checks that the program carries the
# commit of HEAD and stops otherwise. Needs appimagetool: on PATH, in
# $APPIMAGETOOL, or as ~/.cache/cam-develop/tools/appimagetool-x86_64.AppImage
# (https://github.com/AppImage/appimagetool/releases).
#
# Next to the AppImage it writes <AppImage>.zsync (delta updates with
# AppImageUpdate, via the update information embedded in the AppImage) and
# <AppImage>.sha256 (checked by the program's own update). scripts/release.sh
# publishes all three as a GitHub release.
#
# The AppImage holds the binary, the table STEP model, the Open
# CASCADE resource files, LICENSE, NOTICE and the icon. It runs on systems
# with at least the glibc of the build machine.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CACHE="${XDG_CACHE_HOME:-$HOME/.cache}/cam-develop"
DIST="$CACHE/dist"

# Above every published release, whichever machine built it.
# shellcheck source=release-number.sh
source "$ROOT/scripts/release-number.sh"
raise_build_number "$ROOT" "$CACHE"

# Always build: packing an older build under the current build number once
# shipped releases without the changes their notes announced.
bash "$ROOT/scripts/build.sh"

BIN="$DIST/cam-develop"
[[ -x "$BIN" ]] || { echo "Kein Build unter $BIN" >&2; exit 1; }
HEAD_SHA="$(git -C "$ROOT" rev-parse HEAD)"
if ! grep -aqF "$HEAD_SHA" "$BIN"; then
  echo "Das Programm unter $BIN stammt nicht von HEAD ($HEAD_SHA) — kein AppImage gebaut." >&2
  exit 1
fi
if [[ -n "$(git -C "$ROOT" status --porcelain --untracked-files=no)" ]]; then
  echo "Hinweis: nicht committete Änderungen sind im Programm enthalten." >&2
fi

TOOL="${APPIMAGETOOL:-}"
if [[ -z "$TOOL" ]]; then
  if command -v appimagetool >/dev/null; then
    TOOL="$(command -v appimagetool)"
  elif [[ -x "$CACHE/tools/appimagetool-x86_64.AppImage" ]]; then
    TOOL="$CACHE/tools/appimagetool-x86_64.AppImage"
  fi
fi
if [[ -z "$TOOL" ]]; then
  cat >&2 <<EOF
appimagetool fehlt. Einmal herunterladen:
  mkdir -p $CACHE/tools
  curl -L -o $CACHE/tools/appimagetool-x86_64.AppImage \\
    https://github.com/AppImage/appimagetool/releases/download/continuous/appimagetool-x86_64.AppImage
  chmod +x $CACHE/tools/appimagetool-x86_64.AppImage
EOF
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
OCCT_DOC="$OCCT_INST/share/doc/opencascade"

APPDIR="$CACHE/appimage/cam-develop.AppDir"
rm -rf "$APPDIR"
mkdir -p "$APPDIR/usr/bin" "$APPDIR/usr/share/occt" "$APPDIR/usr/share/doc/cam-develop"

cp "$BIN" "$APPDIR/usr/bin/cam-develop"
# Table, chuck and vise jaw come from the fixtures folder of the data folder
# (src/app/appdata.rs: downloaded at the first start).
cp "$ROOT/LICENSE" "$ROOT/NOTICE" "$APPDIR/usr/share/doc/cam-develop/"
if [[ -d "$OCCT_RES" ]]; then
  for d in StdResource XSTEPResource XCAFResource SHMessage UnitsAPI XmlOcafResource Shaders; do
    [[ -d "$OCCT_RES/$d" ]] && cp -r "$OCCT_RES/$d" "$APPDIR/usr/share/occt/"
  done
  [[ -f "$OCCT_DOC/LICENSE_LGPL_21.txt" ]] && cp "$OCCT_DOC/LICENSE_LGPL_21.txt" "$APPDIR/usr/share/doc/cam-develop/OCCT-LICENSE_LGPL_21.txt"
  [[ -f "$OCCT_DOC/OCCT_LGPL_EXCEPTION.txt" ]] && cp "$OCCT_DOC/OCCT_LGPL_EXCEPTION.txt" "$APPDIR/usr/share/doc/cam-develop/"
else
  echo "Warnung: OCCT-Ressourcen nicht gefunden ($OCCT_RES)" >&2
fi

# The app logo, rendered by resvg (tools/icons/app_logo.py, make_app_logo_png).
cp "$ROOT/assets/icons/app_logo.png" "$APPDIR/cam-develop.png"
ln -s cam-develop.png "$APPDIR/.DirIcon"

cat >"$APPDIR/cam-develop.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=CAMbene
Comment=CAM for milling machines (STEP → LinuxCNC)
Comment[de]=CAM für Fräsmaschinen (STEP → LinuxCNC)
Exec=cam-develop %f
Icon=cam-develop
Categories=Graphics;Engineering;
MimeType=model/step;application/step;
Terminal=false
EOF

cat >"$APPDIR/AppRun" <<'EOF'
#!/usr/bin/env bash
HERE="$(dirname "$(readlink -f "$0")")"
OCCT="$HERE/usr/share/occt"
export CSF_OCCTResourcePath="$OCCT"
export CSF_StandardDefaults="$OCCT/StdResource"
export CSF_PluginDefaults="$OCCT/StdResource"
export CSF_XCAFDefaults="$OCCT/XCAFResource"
export CSF_STEPDefaults="$OCCT/XSTEPResource"
export CSF_SHMessage="$OCCT/SHMessage"
export CSF_UnitsDefinition="$OCCT/UnitsAPI/Units.dat"
export CSF_XmlOcafResource="$OCCT/XmlOcafResource"
export CSF_ShadersDirectory="$OCCT/Shaders"
exec "$HERE/usr/bin/cam-develop" "$@"
EOF
chmod +x "$APPDIR/AppRun"

OUT="$DIST/CAMbene-$VERSION-x86_64.AppImage"
rm -f "$OUT" "$OUT.zsync" "$OUT.sha256"
# latest-all: the newest release, pre-releases included (AppImageUpdate).
UPDATE_INFO="gh-releases-zsync|gerrylenz|cam-develop|latest-all|CAMbene-*-x86_64.AppImage.zsync"
( cd "$DIST" && ARCH=x86_64 APPIMAGE_EXTRACT_AND_RUN=1 "$TOOL" --no-appstream -u "$UPDATE_INFO" "$APPDIR" "$OUT" )
[[ -f "$OUT.zsync" ]] || echo "Warnung: keine .zsync-Datei erzeugt ($OUT.zsync)" >&2
( cd "$DIST" && sha256sum "$(basename "$OUT")" >"$OUT.sha256" )
# A name that stays: always the last one built, for programs that start it
# (a CAD that sends its part).
ln -sfn "$(basename "$OUT")" "$DIST/CAMbene.AppImage"
# The earlier name, for a CAD that has it entered.
ln -sfn "$(basename "$OUT")" "$DIST/cam-develop.AppImage"
ls -lh "$OUT" "$OUT.sha256" "$OUT.zsync" 2>/dev/null
