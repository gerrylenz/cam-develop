#!/usr/bin/env bash
# Claude Code keeps its memory of this project in claude-memory/ of this
# clone: writes "autoMemoryDirectory" (absolute path of this clone) into
# .claude/settings.local.json (personal, not committed). No symlinks.
# Run once per clone:  bash scripts/claude-memory-setup.sh
# Memories in Claude Code's default folder for this path are merged into
# claude-memory/ (files already in the repository are kept).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MEM="$ROOT/claude-memory"
mkdir -p "$MEM" "$ROOT/.claude"
python3 - "$ROOT/.claude/settings.local.json" "$MEM" <<'PY'
import json, os, sys
path, mem = sys.argv[1], sys.argv[2]
data = {}
if os.path.exists(path):
    with open(path) as f:
        data = json.load(f)
data["autoMemoryDirectory"] = mem
with open(path, "w") as f:
    json.dump(data, f, indent=2)
    f.write("\n")
PY
OLD="$HOME/.claude/projects/${ROOT//\//-}/memory"
if [ -d "$OLD" ] && [ ! -L "$OLD" ]; then
  cp -n "$OLD"/* "$MEM"/ 2>/dev/null || true
fi
echo "Claude-Gedächtnis: $MEM (eingetragen in .claude/settings.local.json)"
