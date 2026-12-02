#!/usr/bin/env bash
# Live browser test for pool-vision-trainer: renders the 8BP-like scene
# at four viewport sizes (simulating screen changes) plus the
# browser-about-the-game trap, screenshots each, and runs the full
# pipeline on every capture. Verifies the analyzer is screen-proof and
# that the trap capture is rejected by the coverage gate.
#
#   tests/live_test.sh [OUT_DIR]        (default /tmp/live_test)
#   PV_BIN=/path/to/pool-trainer tests/live_test.sh
#
# Exit codes: 0 = every case behaved, 1 = at least one case FAILED (the
# harness used to print PASS/REJECT and exit 0 no matter what, so it could
# never fail and was therefore useless as a gate), 2 = cannot run at all
# (missing agent-browser / python3 / pool-trainer binary).
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
OUT="${1:-/tmp/live_test}"
BIN="${PV_BIN:-$ROOT/build/pool-trainer}"
mkdir -p "$OUT"

FAILS=0
fail() { printf '   FAIL %s\n' "$*"; FAILS=$((FAILS + 1)); }
note() { printf '   %s\n' "$*"; }

if ! command -v agent-browser >/dev/null 2>&1; then
  echo "[!] agent-browser not found; npm i -g agent-browser && agent-browser install"
  exit 2
fi
if ! command -v python3 >/dev/null 2>&1; then echo "[!] python3 missing"; exit 2; fi
if [[ ! -x "$BIN" ]]; then
  echo "[!] no pool-trainer binary at '$BIN'"
  echo "    build it (cmake -S . -B build && cmake --build build) or set PV_BIN"
  exit 2
fi

# PIL is only used to reject blank screenshots; the coverage gate reads the PNG
# header itself so it works without it.
if python3 -c 'import PIL' >/dev/null 2>&1; then HAVE_PIL=1; else HAVE_PIL=0;
  echo "[!] PIL not available: blank-screenshot detection is skipped"; fi

# No HTTP server: the pages are plain canvas, so headless Chrome loads
# them straight from file:// (a server spawned inside this script got
# reaped with the process group mid-run and every screenshot came back
# white — file:// removes that whole failure class).

shot_stable() {  # url file: screenshot, retry while the frame is blank
  local url="$1" file="$2" try
  for try in 1 2 3 4; do
    agent-browser screenshot "$file" >/dev/null
    [[ "$HAVE_PIL" == 1 ]] || return 0
    if python3 - "$file" <<'PYEOF'
import sys
from PIL import Image
im = Image.open(sys.argv[1]).convert('RGB')
px = im.getpixel((im.size[0] // 2, im.size[1] // 2))
sys.exit(0 if px != (255, 255, 255) else 1)
PYEOF
    then return 0; fi
    agent-browser wait 900 >/dev/null
  done
  # Only reachable with PIL: four blank frames in a row means the page never
  # painted, so every later check would be measuring a white rectangle.
  return 1
}

# coverage PNG OUTDIR MODE MINCOV -> prints the felt coverage and exits 0 when
# the case behaved. MODE=accept: the table must be found and fill >= MINCOV of
# the frame (screen-proofing). MODE=reject: the capture must either be rejected
# outright or come in under MINCOV (the browser-about-the-game trap).
coverage() {
  python3 - "$1" "$2" "$3" "$4" <<'PYEOF'
import glob, json, os, struct, sys

png, outdir, mode, mincov = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])

with open(png, 'rb') as f:
    head = f.read(33)
if head[:8] != b'\x89PNG\r\n\x1a\n' or head[12:16] != b'IHDR':
    print(f'   {png} is not a PNG (the screenshot step failed)')
    sys.exit(1)
w, h = struct.unpack('>II', head[16:24])

js = glob.glob(os.path.join(outdir, '*_result.json'))
if not js:
    if mode == 'reject':
        print(f'   detection rejected entirely (no result JSON) -> gate REJECT')
        sys.exit(0)
    print(f'   no result JSON in {outdir}: detection failed on a real table')
    sys.exit(1)

d = json.load(open(js[0])).get('detection', {})
x0, y0, x1, y1 = (d.get('felt_rect_x0'), d.get('felt_rect_y0'),
                  d.get('felt_rect_x1'), d.get('felt_rect_y1'))
if None in (x0, y0, x1, y1):
    if mode == 'reject':
        print('   no felt rect recorded -> gate REJECT')
        sys.exit(0)
    print('   result JSON has no felt rect')
    sys.exit(1)

cov = (x1 - x0) * (y1 - y0) / float(w * h)
verdict = 'PASS' if cov >= mincov else f'REJECT (<{mincov:.2f})'
print(f'   felt coverage = {cov:.2f} of {w}x{h} -> probe gate {verdict}')
ok = (cov >= mincov) if mode == 'accept' else (cov < mincov)
sys.exit(0 if ok else 1)
PYEOF
}

run_case() {  # name w h page_file mode
  local name="$1" w="$2" h="$3" page="$4" mode="${5:-accept}"
  local url="file://$page"
  echo "== $name (${w}x${h}) [$mode]"
  agent-browser set viewport "$w" "$h" >/dev/null
  agent-browser open "$url" >/dev/null
  if ! agent-browser wait --fn "window.__drawn===true" --timeout 8000 >/dev/null; then
    agent-browser wait 1500 >/dev/null
    fail "$name: window.__drawn never became true (the page did not paint)"
  fi
  if ! shot_stable "$url" "$OUT/$name.png"; then
    fail "$name: screenshot still blank after 4 tries"
  fi

  local log="$OUT/$name.log" rc=0
  "$BIN" analyze "$OUT/$name.png" --out "$OUT/$name" >"$log" 2>&1 || rc=$?
  grep -E "table rect|cue stick|detected|detection failed" "$log" | sed 's/^/   /'

  if [[ "$mode" == accept ]]; then
    if [[ "$rc" != 0 ]]; then
      fail "$name: analyze exited $rc on a real table capture"
    else
      # Screen-proofing: whatever the viewport, the felt must be found and the
      # balls on it must be detected.
      local balls
      balls="$(sed -n 's/^detected \([0-9]*\) balls.*/\1/p' "$log" | head -1)"
      if [[ -z "$balls" ]]; then fail "$name: no 'detected N balls' line";
      elif [[ "$balls" -lt 1 ]]; then fail "$name: detected $balls balls";
      else note "detected $balls ball(s)"; fi
      coverage "$OUT/$name.png" "$OUT/$name" accept 0.30 \
        || fail "$name: felt coverage gate did not accept a real table"
    fi
  else
    # The trap: a browser window in front of the game. Either the detector
    # refuses the frame, or the coverage gate must reject it - what must NOT
    # happen is a confident full-frame table detection.
    if [[ "$rc" == 0 ]]; then
      coverage "$OUT/$name.png" "$OUT/$name" reject 0.30 \
        || fail "$name: trap capture was ACCEPTED as a table (coverage >= 0.30)"
    else
      note "analyze rejected the trap capture (exit $rc)"
    fi
  fi
}

SITE="$HERE/live_site/index.html"
run_case size_1371x770 1371 770  "$SITE" accept
run_case size_1920x1080 1920 1080 "$SITE" accept
run_case size_1280x720 1280 720  "$SITE" accept
run_case size_1024x576 1024 576  "$SITE" accept
run_case trap_browser   1920 1080 "$HERE/live_site/trap.html" reject
agent-browser close >/dev/null 2>&1 || true

echo
if [[ "$FAILS" != 0 ]]; then
  echo "live test: $FAILS case(s) FAILED -> $OUT"
  exit 1
fi
echo "live test: all cases passed -> $OUT"
