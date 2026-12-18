#!/usr/bin/env bash
# Writes appdata/manifest.json: every file of appdata/tools and
# appdata/fixtures with its size and SHA-256. The program builds the list in
# (the files it expects next to the AppImage) and checks downloads from the
# main branch against the manifest there. Run after changing a file in
# appdata/, then commit both.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
python3 -I - "$ROOT/appdata" <<'PY'
import hashlib, json, os, sys
root = sys.argv[1]
files = []
for folder in ("tools", "fixtures"):
    d = os.path.join(root, folder)
    for name in sorted(os.listdir(d)):
        p = os.path.join(d, name)
        if not os.path.isfile(p) or name.startswith("."):
            continue
        data = open(p, "rb").read()
        files.append({"path": f"{folder}/{name}", "sha256": hashlib.sha256(data).hexdigest(), "size": len(data)})
with open(os.path.join(root, "manifest.json"), "w") as f:
    json.dump({"files": files}, f, indent=2)
    f.write("\n")
print(f"{len(files)} Dateien in appdata/manifest.json")
PY
