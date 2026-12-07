#!/usr/bin/env bash
# OCCT is process-global / not thread-safe — run tests single-threaded.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=occt-env.sh
source "$SCRIPT_DIR/occt-env.sh"

cd "$ROOT"
cargo test --release -- --test-threads=1 "$@"
