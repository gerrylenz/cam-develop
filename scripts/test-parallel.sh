#!/usr/bin/env bash
# Parallel test runner: one test per process (OCCT is process-global / not
# thread-safe, so tests never share a process). Same idea as cargo-nextest,
# using only the already built cargo test binary.
#
# Usage: scripts/test-parallel.sh [-j JOBS] [FILTER...]
#   FILTER: substring filters like `cargo test` (any match selects a test).
# Results: $XDG_CACHE_HOME/cam-develop/test-parallel/<timestamp>/
#   summary.txt, failed.txt, passed.txt, logs/<test>.log
#
# The serial runner (scripts/test.sh) stays the reference run.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=occt-env.sh
source "$SCRIPT_DIR/occt-env.sh"
cd "$ROOT"

JOBS="${JOBS:-12}"
if [[ "${1:-}" == "-j" ]]; then
  JOBS="$2"
  shift 2
fi

STAMP="$(date '+%Y%m%d-%H%M%S')"
OUT="${XDG_CACHE_HOME:-$HOME/.cache}/cam-develop/test-parallel/$STAMP"
mkdir -p "$OUT/logs"

# Windows: only what changed is compiled again (see build.sh).
if [[ "$CAM_WINDOWS" == 1 ]]; then
  export CARGO_INCREMENTAL="${CARGO_INCREMENTAL:-1}"
fi
echo "cam-develop: building test binary (release)…" >&2
BIN="$(cam_cargo test --release --no-run 2>&1 | sed -n 's/.*Executable unittests src[\\/]main.rs (\(.*\))$/\1/p' | tail -1)"
if [[ -z "$BIN" || ! -x "$BIN" ]]; then
  echo "test binary not found" >&2
  exit 2
fi

"$BIN" --list --format terse 2>/dev/null | sed -n 's/: test$//p' >"$OUT/all.txt"
if [[ $# -gt 0 ]]; then
  : >"$OUT/selected.txt"
  for f in "$@"; do
    grep -F -- "$f" "$OUT/all.txt" >>"$OUT/selected.txt" || true
  done
  sort -u -o "$OUT/selected.txt" "$OUT/selected.txt"
else
  cp "$OUT/all.txt" "$OUT/selected.txt"
fi
N="$(wc -l <"$OUT/selected.txt")"
echo "cam-develop: $N tests, $JOBS parallel processes → $OUT" >&2

export BIN OUT
export CARGO_MANIFEST_DIR="$ROOT"
START="$(date +%s)"
# Each test: own process, --exact, single thread. Status line: "<rc> <name>".
xargs -a "$OUT/selected.txt" -d '\n' -P "$JOBS" -I{} \
  bash -c 'name="$1"; log="$OUT/logs/${name//::/__}.log"; "$BIN" --exact "$name" --test-threads=1 >"$log" 2>&1; echo "$? $name"' _ {} \
  >"$OUT/status.txt" || true
END="$(date +%s)"

awk '$1==0 {print $2}' "$OUT/status.txt" | sort >"$OUT/passed.txt"
awk '$1!=0 {print $2}' "$OUT/status.txt" | sort >"$OUT/failed_parallel.txt"
DONE="$(wc -l <"$OUT/status.txt")"

# Some production helpers write BREP files to fixed shared paths
# (e.g. ~/.cache/cam-develop/phase13_10/brep_cache/tisch_prism.brep), so two
# test processes can disturb each other. Re-run every parallel failure alone:
# still failing → real failure; passing → parallel interference (reported).
: >"$OUT/failed.txt"
: >"$OUT/interference.txt"
RETRY_START="$(date +%s)"
while IFS= read -r name; do
  [[ -z "$name" ]] && continue
  log="$OUT/logs/${name//::/__}.serial.log"
  if "$BIN" --exact "$name" --test-threads=1 >"$log" 2>&1; then
    echo "$name" >>"$OUT/interference.txt"
  else
    echo "$name" >>"$OUT/failed.txt"
  fi
done <"$OUT/failed_parallel.txt"
RETRY_END="$(date +%s)"

PASS="$(wc -l <"$OUT/passed.txt")"
FAIL="$(wc -l <"$OUT/failed.txt")"
INTF="$(wc -l <"$OUT/interference.txt")"
{
  echo "tests=$N finished=$DONE passed=$PASS failed=$FAIL parallel_interference=$INTF jobs=$JOBS"
  echo "seconds_parallel=$((END - START)) seconds_serial_retry=$((RETRY_END - RETRY_START))"
  echo "binary=$BIN"
  echo "testdata_changes=$(git status --porcelain -- testdata | wc -l)"
} | tee "$OUT/summary.txt"
if [[ "$INTF" -gt 0 ]]; then
  echo "failed in parallel, passed alone (parallel interference):"
  sed 's/^/  /' "$OUT/interference.txt"
fi
if [[ "$FAIL" -gt 0 ]]; then
  echo "failed (also when run alone):"
  sed 's/^/  /' "$OUT/failed.txt"
fi
[[ "$FAIL" -eq 0 && "$DONE" -eq "$N" ]]
