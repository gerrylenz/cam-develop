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
# The release holds the AppImage, its .sha256 and .zsync, and a copy under the
# fixed name CAMbene-x86_64.AppImage (download link in the README). All of it
# is there under the earlier name cam-develop too: programs up to 0.7.96 look
# for their update by that name, and links to it are around. A Windows ZIP of the same version is added when it lies next to them.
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
BUILD="$(find "$DIST" -maxdepth 1 -name "CAMbene-$SERIES.*-x86_64.AppImage" 2>/dev/null |
  sed -n "s#^.*/CAMbene-${SERIES/./\\.}\.\([0-9][0-9]*\)-x86_64\.AppImage\$#\1#p" | sort -n | tail -1)"
[[ -n "$BUILD" ]] || fail "kein AppImage $SERIES.x unter $DIST (scripts/build-appimage.sh)."
VERSION="$SERIES.$BUILD"
APPIMAGE="CAMbene-$VERSION-x86_64.AppImage"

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
ZIP="$DIST/CAMbene-$VERSION-windows-x86_64.zip"
[[ -s "$ZIP" && -s "$ZIP.sha256" ]] && FILES+=("$ZIP" "$ZIP.sha256")

echo "v$VERSION geprüft: Commit ${HEAD_SHA:0:7}, höher als alle Releases auf GitHub."
[[ "$NOTES" == --check ]] && exit 0

OLD="cam-develop-$VERSION-x86_64.AppImage"
cp -f "$DIST/$APPIMAGE" "$TMP/CAMbene-x86_64.AppImage"
ln "$TMP/CAMbene-x86_64.AppImage" "$TMP/cam-develop-x86_64.AppImage"
ln "$TMP/CAMbene-x86_64.AppImage" "$TMP/$OLD"
sed "s/$APPIMAGE/$OLD/" "$DIST/$APPIMAGE.sha256" >"$TMP/$OLD.sha256"
# The .zsync names the file it belongs to (CAMbene-…), next to it in the release.
cp -f "$DIST/$APPIMAGE.zsync" "$TMP/$OLD.zsync"
FILES+=("$TMP/CAMbene-x86_64.AppImage" "$TMP/cam-develop-x86_64.AppImage"
  "$TMP/$OLD" "$TMP/$OLD.sha256" "$TMP/$OLD.zsync")
# Once more right before publishing: another machine may have been faster.
check_number
gh release create "v$VERSION" --repo "$RELEASE_REPO" --latest --target "$HEAD_SHA" \
  --title "v$VERSION" --notes-file "$NOTES" "${FILES[@]}"
