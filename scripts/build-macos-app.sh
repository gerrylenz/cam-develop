#!/usr/bin/env bash
# macOS: builds the program (scripts/build.sh) and packs it as an app in a ZIP:
#   ~/.cache/cam-develop/dist/cam-develop-<version>-macos-<arm64|x86_64>.zip
#
#   bash scripts/build-macos-app.sh
#
# Needs the Xcode command line tools, CMake and Rust. It builds for the
# processor of the Mac it runs on. Like build-appimage.sh it always builds
# first and stops when the program does not carry the commit of HEAD. Next to
# the ZIP it writes <ZIP>.sha256.
#
# The app is signed ad hoc only (no Apple developer account, not notarized):
# macOS blocks a downloaded copy at the first start until it is allowed in
# System Settings, Privacy & Security.
#
# Written for the bash 3.2 that comes with macOS.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "$(uname -s)" != Darwin ]]; then
  echo "Nur unter macOS; für Linux: scripts/build-appimage.sh" >&2
  exit 1
fi
CACHE="${XDG_CACHE_HOME:-$HOME/.cache}/cam-develop"
DIST="$CACHE/dist"
# As in occt-env.sh; also goes into Info.plist.
export MACOSX_DEPLOYMENT_TARGET="${MACOSX_DEPLOYMENT_TARGET:-13.3}"

# build.sh lifts the build number above every published release.
bash "$ROOT/scripts/build.sh"

BIN="$DIST/cam-develop"
[[ -x "$BIN" ]] || { echo "Kein Build unter $BIN" >&2; exit 1; }
HEAD_SHA="$(git -C "$ROOT" rev-parse HEAD)"
if ! grep -aqF "$HEAD_SHA" "$BIN"; then
  echo "Das Programm unter $BIN stammt nicht von HEAD ($HEAD_SHA) — keine App gebaut." >&2
  exit 1
fi
if [[ -n "$(git -C "$ROOT" status --porcelain --untracked-files=no)" ]]; then
  echo "Hinweis: nicht committete Änderungen sind im Programm enthalten." >&2
fi
# Runs on other Macs: only libraries of the system itself.
FOREIGN="$(otool -L "$BIN" | tail -n +2 | awk '{print $1}' | grep -vE '^(/usr/lib/|/System/Library/)' || true)"
if [[ -n "$FOREIGN" ]]; then
  echo "Das Programm braucht Bibliotheken, die andere Macs nicht haben — keine App gebaut:" >&2
  echo "$FOREIGN" >&2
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

STAGE="$CACHE/macos-app"
APP="$STAGE/cam-develop.app"
RES="$APP/Contents/Resources"
rm -rf "$STAGE"
mkdir -p "$APP/Contents/MacOS" "$RES/occt" "$RES/doc"

cp "$BIN" "$APP/Contents/MacOS/cam-develop"
# Table, chuck and vise jaw come from the fixtures folder of the data folder
# (src/app/appdata.rs: downloaded at the first start).
cp "$ROOT/LICENSE" "$ROOT/NOTICE" "$RES/doc/"
if [[ -d "$OCCT_RES" ]]; then
  for d in StdResource XSTEPResource XCAFResource SHMessage UnitsAPI XmlOcafResource Shaders; do
    if [[ -d "$OCCT_RES/$d" ]]; then cp -R "$OCCT_RES/$d" "$RES/occt/"; fi
  done
else
  echo "Warnung: OCCT-Ressourcen nicht gefunden ($OCCT_RES)" >&2
fi
for f in LICENSE_LGPL_21.txt OCCT_LGPL_EXCEPTION.txt; do
  if [[ -f "$OCCT_DOC/$f" ]]; then
    cp "$OCCT_DOC/$f" "$RES/doc/OCCT-$f"
  else
    echo "Warnung: $f nicht gefunden ($OCCT_DOC)" >&2
  fi
done

# The app logo (256 px) in the sizes of an icon set.
ICONSET="$STAGE/app.iconset"
mkdir -p "$ICONSET"
for s in 16 32 128 256; do
  sips -z "$s" "$s" "$ROOT/assets/icons/app_logo.png" --out "$ICONSET/icon_${s}x${s}.png" >/dev/null
done
for s in 16 128; do
  sips -z "$((s * 2))" "$((s * 2))" "$ROOT/assets/icons/app_logo.png" --out "$ICONSET/icon_${s}x${s}@2x.png" >/dev/null
done
iconutil -c icns "$ICONSET" -o "$RES/cam-develop.icns"

cat >"$APP/Contents/Info.plist" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>CFBundleName</key><string>cam-develop</string>
  <key>CFBundleIdentifier</key><string>io.github.gerrylenz.cam-develop</string>
  <key>CFBundleExecutable</key><string>cam-develop</string>
  <key>CFBundleIconFile</key><string>cam-develop</string>
  <key>CFBundlePackageType</key><string>APPL</string>
  <key>CFBundleShortVersionString</key><string>$VERSION</string>
  <key>CFBundleVersion</key><string>$VERSION</string>
  <key>LSMinimumSystemVersion</key><string>$MACOSX_DEPLOYMENT_TARGET</string>
  <key>NSHighResolutionCapable</key><true/>
</dict>
</plist>
EOF
plutil -lint "$APP/Contents/Info.plist"
codesign --force --sign - "$APP"
codesign --verify --strict "$APP"

OUT="$DIST/cam-develop-$VERSION-macos-$(uname -m).zip"
rm -f "$OUT" "$OUT.sha256"
mkdir -p "$DIST"
# ditto keeps the signature and the executable bit.
ditto -c -k --keepParent "$APP" "$OUT"
( cd "$DIST" && shasum -a 256 "$(basename "$OUT")" >"$OUT.sha256" )
ls -lh "$OUT" "$OUT.sha256"
