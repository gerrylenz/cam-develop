#!/usr/bin/env bash
# One shard of the serial test run (scripts/test.sh), for CI: of the tests of
# an already built test binary, every N-th from the K-th (1-based, sorted by
# name), in one process on one thread as test.sh runs them (OCCT is
# process-global / not thread-safe).
#
# Usage: scripts/test-shard.sh BIN K N
set -euo pipefail

BIN="$1"
K="$2"
N="$3"
if ! [[ "$K" =~ ^[0-9]+$ && "$N" =~ ^[0-9]+$ && "$K" -ge 1 && "$K" -le "$N" ]]; then
  echo "usage: $0 BIN K N (1 <= K <= N)" >&2
  exit 2
fi

mapfile -t ALL < <("$BIN" --list --format terse 2>/dev/null | sed -n 's/: test$//p' | sort)
SEL=()
for i in "${!ALL[@]}"; do
  if ((i % N == K - 1)); then
    SEL+=("${ALL[$i]}")
  fi
done
echo "cam-develop: shard $K/$N: ${#SEL[@]} of ${#ALL[@]} tests" >&2
if [[ ${#SEL[@]} -eq 0 ]]; then
  exit 0
fi
exec "$BIN" --exact --test-threads=1 "${SEL[@]}"
