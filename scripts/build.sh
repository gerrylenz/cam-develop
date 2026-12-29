#!/usr/bin/env bash
# Release build for cam-develop (static OCCT 8, see build-occt.sh).
# Uses the RustChrome sysroot toolchain when system gcc/cmake are incomplete.
#
# Source stays in the project tree (may be NFS). Cargo/OCCT artifacts AND the
# install copy stay on the local machine disk (never /home/projekte).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=occt-env.sh
source "$SCRIPT_DIR/occt-env.sh"

cd "$ROOT"

# Build number (local cache only — never the NFS source tree): counts up with
# every build and starts again at 0 when major.minor in Cargo.toml changes
# (0.3.x → 0.4.0). build.rs counts the same way. First it moves up to
# the highest release published on GitHub, or a newer build would look older to
# the update search; offline it only warns.
BUILD_COUNTER_DIR="${XDG_CACHE_HOME:-$HOME/.cache}/cam-develop"
mkdir -p "$BUILD_COUNTER_DIR"
# shellcheck source=release-number.sh
source "$SCRIPT_DIR/release-number.sh"
raise_build_number "$ROOT" "$BUILD_COUNTER_DIR"
BUILD_COUNTER_FILE="$BUILD_COUNTER_DIR/build_number"
BUILD_STAMP_FILE="$BUILD_COUNTER_DIR/build_number.stamp"
BUILD_SERIES_FILE="$BUILD_COUNTER_DIR/build_number.series"
SERIES="$(sed -n 's/^version = "\([0-9]*\.[0-9]*\)\..*/\1/p' "$ROOT/Cargo.toml" | head -1)"
PREV=""
if [[ -f "$BUILD_COUNTER_FILE" ]]; then
  PREV="$(tr -cd '0-9' <"$BUILD_COUNTER_FILE" || true)"
fi
if [[ -z "$PREV" || "$(cat "$BUILD_SERIES_FILE" 2>/dev/null)" != "$SERIES" ]]; then
  CAM_BUILD_NUMBER=0
else
  CAM_BUILD_NUMBER=$((PREV + 1))
fi
# CAM_RELEASE_BUILD=61: exactly this number, so the Windows and macOS files of
# a release carry the number of the release (v0.6.61).
if [[ -n "${CAM_RELEASE_BUILD:-}" ]]; then
  [[ "$CAM_RELEASE_BUILD" =~ ^(0|[1-9][0-9]*)$ ]] || { echo "CAM_RELEASE_BUILD is no number: $CAM_RELEASE_BUILD" >&2; exit 2; }
  CAM_BUILD_NUMBER="$CAM_RELEASE_BUILD"
fi
printf '%s\n' "$SERIES" >"$BUILD_SERIES_FILE"
CAM_BUILD_TIME="$(date '+%d.%m.%Y %H:%M')"
export CAM_BUILD_NUMBER
export CAM_BUILD_TIME
printf '%s\n' "$CAM_BUILD_NUMBER" >"$BUILD_COUNTER_FILE"
printf '%s %s\n' "$CAM_BUILD_NUMBER" "$CAM_BUILD_TIME" >"$BUILD_STAMP_FILE"
echo "cam-develop: build #$CAM_BUILD_NUMBER ($CAM_BUILD_TIME)"
echo "cam-develop: CARGO_TARGET_DIR=$CARGO_TARGET_DIR"
# Windows: what did not change is taken from the build before (measured: 51 to
# 58 s instead of 72 s after a change, 31 s for a new commit id alone; the
# program calculates as fast). A release is built whole (build-windows-zip.sh).
if [[ "$CAM_WINDOWS" == 1 ]]; then
  export CARGO_INCREMENTAL="${CARGO_INCREMENTAL:-1}"
fi
cam_cargo build --release "$@"

EXE=""
[[ "$CAM_WINDOWS" == 1 ]] && EXE=".exe"
BIN_SRC="$CARGO_TARGET_DIR/release/cam-develop$EXE"
if [[ ! -x "$BIN_SRC" ]]; then
  echo "Build produced no executable at $BIN_SRC" >&2
  exit 1
fi

# Install copy on the build machine (ext4) only — never the NFS project tree.
# `run.sh` launches this path.
LOCAL_DIST="${XDG_CACHE_HOME:-$HOME/.cache}/cam-develop/dist"
mkdir -p "$LOCAL_DIST"
cp -f "$BIN_SRC" "$LOCAL_DIST/cam-develop$EXE"
chmod +x "$LOCAL_DIST/cam-develop$EXE"
# The number inside this program, for the packing scripts. The counter may have
# moved on by then: every cargo run without CAM_BUILD_NUMBER (an editor's
# check, for example) raises it.
printf '%s\n' "$CAM_BUILD_NUMBER" >"$LOCAL_DIST/cam-develop.build_number"
echo "Installed: $LOCAL_DIST/cam-develop$EXE (build #$CAM_BUILD_NUMBER · $CAM_BUILD_TIME)"
