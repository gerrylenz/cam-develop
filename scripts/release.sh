#!/usr/bin/env bash
# Publishes the newest AppImage built here as a GitHub release:
#
#   bash scripts/build-appimage.sh
#   bash scripts/release.sh --check          # checks only, publishes nothing
#   bash scripts/release.sh <notes.md>       # checks and publishes
#
# It stops when
#   - a release with the same or a higher number is already on GitHub (the
#     update search compares numbers only) or GitHub cannot be asked,
#   - HEAD is not the state of origin/main,
#   - the AppImage was not built from HEAD, or its checksum does not match.
#
# The release holds the AppImage, its .sha256 and .zsync, and two copies: one
# named after the system it was built on, with its .sha256
# (cam-develop-0.5.4-debian13-x86_64.AppImage), and one under the fixed name
# cam-develop-x86_64.AppImage (download link in the README). The plain name
# stays: the update search of every version out there asks for it. A Windows
# ZIP of the same version is added when it lies next to them.
# Needs gh, logged in.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DIST="${XDG_CACHE_HOME:-$HOME/.cache}/cam-develop/dist"
# shellcheck source=release-number.sh
source "$ROOT/scripts/release-number.sh"

fail() { echo "Kein Release: $*" >&2; exit 1; }

NOTES="${1:-}"
[[ $# -eq 1 ]] || { echo "Aufruf: release.sh --check | release.sh <notizen.md>" >&2; exit 2; }
[[ "$NOTES" == --check || -s "$NOTES" ]] || fail "Notizen fehlen oder sind leer ($NOTES)."

# The newest AppImage, not the counter: test builds count up as well.
SERIES="$(release_series "$ROOT")"
BUILD="$(find "$DIST" -maxdepth 1 -name "cam-develop-$SERIES.*-x86_64.AppImage" 2>/dev/null |
  sed -n "s#^.*/cam-develop-${SERIES/./\\.}\.\([0-9][0-9]*\)-x86_64\.AppImage\$#\1#p" | sort -n | tail -1)"
[[ -n "$BUILD" ]] || fail "kein AppImage $SERIES.x unter $DIST (scripts/build-appimage.sh)."
VERSION="$SERIES.$BUILD"
APPIMAGE="cam-develop-$VERSION-x86_64.AppImage"

# The system this machine builds on, as in debian13 or ubuntu24.04.
build_system() {
  local name
  name="$(. /etc/os-release 2>/dev/null && printf '%s%s' "${ID:-}" "${VERSION_ID:-}")" || name=""
  tr -cd 'a-z0-9.' <<<"$name"
}
SYSTEM="$(build_system)"
[[ -n "$SYSTEM" ]] || fail "Bausystem unbekannt (/etc/os-release)."
NAMED="cam-develop-$VERSION-$SYSTEM-x86_64.AppImage"

check_number() {
  local published
  published="$(published_build "$SERIES")" || fail "GitHub nicht erreichbar, Nummer nicht geprüft."
  if [[ -n "$published" ]] && ((BUILD <= published)); then
    fail "v$SERIES.$published ist schon veröffentlicht, das AppImage hier ist $VERSION. Neu bauen: scripts/build-appimage.sh"
  fi
}
check_number

HEAD_SHA="$(git -C "$ROOT" rev-parse HEAD)"
git -C "$ROOT" fetch -q origin main || fail "origin/main nicht abrufbar."
[[ "$HEAD_SHA" == "$(git -C "$ROOT" rev-parse FETCH_HEAD)" ]] ||
  fail "HEAD ist nicht der Stand von origin/main (erst pullen oder pushen)."

for f in "$APPIMAGE.sha256" "$APPIMAGE.zsync"; do
  [[ -s "$DIST/$f" ]] || fail "$f fehlt."
done
(cd "$DIST" && sha256sum --quiet -c "$APPIMAGE.sha256") || fail "Prüfsumme von $APPIMAGE stimmt nicht."

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
(cd "$TMP" && "$DIST/$APPIMAGE" --appimage-extract usr/bin/cam-develop >/dev/null) ||
  fail "$APPIMAGE lässt sich nicht entpacken."
grep -aqF "$HEAD_SHA" "$TMP/squashfs-root/usr/bin/cam-develop" ||
  fail "$APPIMAGE stammt nicht von HEAD ($HEAD_SHA). Neu bauen: scripts/build-appimage.sh"

FILES=("$DIST/$APPIMAGE" "$DIST/$APPIMAGE.sha256" "$DIST/$APPIMAGE.zsync")
ZIP="$DIST/cam-develop-$VERSION-windows-x86_64.zip"
[[ -s "$ZIP" && -s "$ZIP.sha256" ]] && FILES+=("$ZIP" "$ZIP.sha256")

echo "v$VERSION geprüft: Commit ${HEAD_SHA:0:7}, höher als alle Releases auf GitHub, gebaut unter $SYSTEM."
[[ "$NOTES" == --check ]] && exit 0

cp -f "$DIST/$APPIMAGE" "$TMP/cam-develop-x86_64.AppImage"
cp -f "$DIST/$APPIMAGE" "$TMP/$NAMED"
(cd "$TMP" && sha256sum "$NAMED" >"$NAMED.sha256")
FILES+=("$TMP/$NAMED" "$TMP/$NAMED.sha256" "$TMP/cam-develop-x86_64.AppImage")
# Once more right before publishing: another machine may have been faster.
check_number
gh release create "v$VERSION" --repo "$RELEASE_REPO" --latest --target "$HEAD_SHA" \
  --title "v$VERSION" --notes-file "$NOTES" "${FILES[@]}"
