#!/usr/bin/env bash
# Records the workflow as a GIF: model loaded → stock from the model →
# Auto-Plan → Bahnen → simulation. The app plays it by itself
# (--record-demo) and writes frames; ImageMagick turns them into a GIF.
#
#   bash scripts/record-demo.sh [model.step] [out.gif] [width] [delay]
#
# Defaults: testdata/fig8.step → docs/demo.gif, 960 px wide, 10/100 s per frame.
# Shaft on the 4th axis:
#   bash scripts/record-demo.sh testdata/wrap_cylinder.step docs/demo_wrap.gif 960 16
# Stock allowance on the chuck side [mm] (default 20), e.g. the baluster:
#   CAM_DEMO_CHUCK_STOCK=40 bash scripts/record-demo.sh testdata/baluster.step docs/demo_baluster.gif 960 16
# Only the lettering in the mantle of a shaft, with the V-bit of that diameter [mm]
# (the STL as a copy: loading it writes two files beside it):
#   CAM_DEMO_LETTERING=4 bash scripts/record-demo.sh /tmp/rundstab_berlin.stl docs/demo_berlin.gif
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODEL="${1:-$ROOT/testdata/fig8.step}"
OUT="${2:-$ROOT/docs/demo.gif}"
WIDTH="${3:-960}"
DELAY="${4:-10}"
FRAMES="$(mktemp -d "${TMPDIR:-/tmp}/cam-demo-XXXXXX")"
trap 'rm -rf "$FRAMES"' EXIT

command -v convert >/dev/null || { echo "ImageMagick (convert) fehlt" >&2; exit 1; }

echo "Aufnahme: $MODEL → $FRAMES"
bash "$ROOT/scripts/run.sh" --open "$MODEL" --record-demo "$FRAMES"

n=$(find "$FRAMES" -name 'frame_*.ppm' | wc -l)
[ "$n" -gt 0 ] || { echo "keine Bilder aufgenommen" >&2; exit 1; }
echo "$n Bilder → $OUT"
mkdir -p "$(dirname "$OUT")"
# Bilddauer in 1/100 s; letztes Bild 2 s stehen lassen.
convert -delay "$DELAY" -loop 0 "$FRAMES"/frame_*.ppm -resize "${WIDTH}x" \
  \( -clone -1 -set delay 200 \) -delete -2 \
  -fuzz 1.5% -layers Optimize "$OUT"
ls -lh "$OUT"
