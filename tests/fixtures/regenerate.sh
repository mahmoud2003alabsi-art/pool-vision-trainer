#!/usr/bin/env bash
# Regenerate the detection fixtures and rewrite manifest.txt.
#
#   tests/fixtures/regenerate.sh [seed...]      (default seeds: 1 2 3)
#   PV_BIN=/path/to/pool-trainer tests/fixtures/regenerate.sh
#
# What it does: renders one curated demo scene plus `pool-trainer demo --random
# --seed N` for each seed, keeps every generated image under tests/fixtures/,
# and records what the detector currently sees in each (felt rect, ball radius,
# ball numbers and pixel positions) into manifest.txt.
# tests/test_fixtures.cpp then re-runs the detector over the committed PNGs and
# fails when its output drifts from that record.
#
# The recorded numbers are the detector's CURRENT behaviour on seeded synthetic
# scenes, not a hand-verified ideal: synthetic renders are not a perfect oracle
# (pocket-corner felt blobs and balls whose hue is close to the felt can still
# be missed). They exist so that any change to the thresholds in src/vision.cpp
# shows up as a test failure and gets a deliberate decision instead of a silent
# regression.
#
# To pin a REAL capture instead (the thresholds in vision.hpp were calibrated on
# 8 Ball Pool window captures that are not in the repository):
#   1. drop the capture in as tests/fixtures/<name>.png,
#   2. run `pool-trainer tune tests/fixtures/<name>.png` and append a block for
#      it to manifest.txt (see the format the python step below writes:
#      fixture / w / h / felt / ballr / stick / balls N / ball NUM X Y ... / end),
#   3. commit both files - .gitignore explicitly allows tests/fixtures/*.png.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
BIN="${PV_BIN:-$ROOT/build/pool-trainer}"
SEEDS="${*:-1 2 3}"

if [[ ! -x "$BIN" ]]; then
  echo "[!] no pool-trainer binary at '$BIN'"
  echo "    build it first (cmake -S . -B build && cmake --build build)"
  echo "    or point PV_BIN at one"
  exit 2
fi
if ! command -v python3 >/dev/null 2>&1; then
  echo "[!] python3 missing (needed to write manifest.txt)"
  exit 2
fi

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

# name<TAB>extra demo args
CASES="table_demo"
for s in $SEEDS; do CASES="$CASES
table_seed$s	--random --seed $s"; done

while IFS=$'\t' read -r name args; do
  [[ -n "$name" ]] || continue
  echo "== $name ${args:-(curated demo)}"
  # shellcheck disable=SC2086
  "$BIN" demo --out "$TMP/$name" $args >/dev/null
  cp "$TMP/$name/table.png" "$HERE/$name.png"
done <<< "$CASES"

python3 - "$HERE" "$TMP" <<'PY'
import json, os, struct, sys

here, tmp = sys.argv[1], sys.argv[2]

def png_size(path):
    """Image dimensions straight from the IHDR chunk - no PIL needed."""
    with open(path, 'rb') as f:
        head = f.read(33)
    if head[:8] != b'\x89PNG\r\n\x1a\n' or head[12:16] != b'IHDR':
        raise SystemExit(f'{path} is not a PNG')
    return struct.unpack('>II', head[16:24])

out = []
out.append('# pool-vision-trainer detection fixtures - expectations for')
out.append('# tests/test_fixtures.cpp. Regenerate with:')
out.append('#   tests/fixtures/regenerate.sh')
out.append('# Recorded from the detector itself: these are its CURRENT numbers on')
out.append('# seeded synthetic scenes, not a hand-verified ideal. A failure here')
out.append('# means src/vision.cpp changed what the detector sees; decide whether')
out.append('# that is intended and regenerate, or revert it.')
out.append('')

names = sorted(n for n in os.listdir(tmp)
               if os.path.isdir(os.path.join(tmp, n)))
for name in names:
    png = os.path.join(here, name + '.png')
    res = os.path.join(tmp, name, 'table_result.json')
    w, h = png_size(png)
    j = json.load(open(res))
    d = j['detection']
    balls = j['balls']
    stick = j.get('cue_stick', {})
    out.append(f'fixture {name}.png')
    out.append(f'w {w}')
    out.append(f'h {h}')
    out.append('felt {:.1f} {:.1f} {:.1f} {:.1f}'.format(
        d['felt_rect_x0'], d['felt_rect_y0'],
        d['felt_rect_x1'], d['felt_rect_y1']))
    out.append('ballr {:.2f}'.format(d['ball_radius_px']))
    out.append(f'stick {"1" if stick.get("found") else "0"}')
    out.append(f'balls {len(balls)}')
    for b in sorted(balls, key=lambda b: (b['number'], b['px'][0])):
        out.append('ball {} {:.1f} {:.1f}'.format(
            b['number'], b['px'][0], b['px'][1]))
    out.append('end')
    out.append('')

manifest = os.path.join(here, 'manifest.txt')
with open(manifest, 'w') as f:
    f.write('\n'.join(out).rstrip() + '\n')
print(f'wrote {manifest} ({len(names)} fixture(s))')
PY

echo "done -> $HERE"
