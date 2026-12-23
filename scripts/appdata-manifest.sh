#!/usr/bin/env bash
# Writes appdata/manifest.json: every file of appdata/tools,
# appdata/fixtures, appdata/lang, appdata/posts and appdata/standard with its size and SHA-256. The program
# builds the list in (the files it expects in its data folder) and compares
# the folder with the manifest on the main branch: missing files and newer
# versions are offered, downloads are checked against it. Run after changing a file in
# appdata/, then commit both.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
python3 -I - "$ROOT/appdata" <<'PY'
import hashlib, json, os, sys
root = sys.argv[1]
files = []
for folder in ("tools", "fixtures", "lang", "posts", "standard"):
    d = os.path.join(root, folder)
    if not os.path.isdir(d):
        continue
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
