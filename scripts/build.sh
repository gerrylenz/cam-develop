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

# Monotonic build number (local cache only — never the NFS source tree).
BUILD_COUNTER_DIR="${XDG_CACHE_HOME:-$HOME/.cache}/cam-develop"
mkdir -p "$BUILD_COUNTER_DIR"
BUILD_COUNTER_FILE="$BUILD_COUNTER_DIR/build_number"
BUILD_STAMP_FILE="$BUILD_COUNTER_DIR/build_number.stamp"
PREV=0
if [[ -f "$BUILD_COUNTER_FILE" ]]; then
  PREV="$(tr -cd '0-9' <"$BUILD_COUNTER_FILE" || true)"
  PREV="${PREV:-0}"
fi
CAM_BUILD_NUMBER=$((PREV + 1))
CAM_BUILD_TIME="$(date '+%d.%m.%Y %H:%M')"
export CAM_BUILD_NUMBER
export CAM_BUILD_TIME
printf '%s\n' "$CAM_BUILD_NUMBER" >"$BUILD_COUNTER_FILE"
printf '%s %s\n' "$CAM_BUILD_NUMBER" "$CAM_BUILD_TIME" >"$BUILD_STAMP_FILE"
echo "cam-develop: build #$CAM_BUILD_NUMBER ($CAM_BUILD_TIME)"
echo "cam-develop: CARGO_TARGET_DIR=$CARGO_TARGET_DIR"
cargo build --release "$@"

BIN_SRC="$CARGO_TARGET_DIR/release/cam-develop"
if [[ ! -x "$BIN_SRC" ]]; then
  echo "Build produced no executable at $BIN_SRC" >&2
  exit 1
fi

# Install copy on the build machine (ext4) only — never the NFS project tree.
# `run.sh` launches this path.
LOCAL_DIST="${XDG_CACHE_HOME:-$HOME/.cache}/cam-develop/dist"
mkdir -p "$LOCAL_DIST/assets"
cp -f "$BIN_SRC" "$LOCAL_DIST/cam-develop"
chmod +x "$LOCAL_DIST/cam-develop"
TISCH_STEP="$ROOT/assets/tisch.step"
if [[ -f "$TISCH_STEP" ]]; then
  cp -f "$TISCH_STEP" "$LOCAL_DIST/tisch.step"
  cp -f "$TISCH_STEP" "$LOCAL_DIST/assets/tisch.step"
else
  echo "Warning: missing $TISCH_STEP — generate with: cargo run --release --bin gen_t_slot_table_step" >&2
fi
echo "Installed: $LOCAL_DIST/cam-develop (build #$CAM_BUILD_NUMBER · $CAM_BUILD_TIME)"
