#!/bin/bash
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
# Quick check while working on a change: the boards that route in under a minute, in parallel, with our
# clearance check. The whole set (tools/cy_all.sh, tools/bench.sh, slow boards) only once a feature
# is done.
#   BIN=path_to_rb TAG=prefix JOBS=N SET=dev ARGS='--via-cost 4.2' tools/quick.sh [board.json ...]
# SET=dev: only the development set in tools/dev_boards.txt (public boards, a few minutes in all).
# Default boards: Cypress s1–s9, the bundled test_data boards except the slow ones, and local boards
# listed in out/quick_local.txt (one board.json per line; private boards stay out of the repo).
# Boards must be exported already (tools/cy_all.sh, tools/bench.sh do it). Output: out/quick/.
cd "$(dirname "$0")/.."
BIN=${BIN:-./target/release/rb}
JOBS=${JOBS:-$(sysctl -n hw.ncpu 2>/dev/null || nproc)}
SLOW="s10 ender3-loadcell ftdi-jtag-programmer dual-ipex-csi-interposer"
if [ $# -gt 0 ]; then
  boards="$*"
elif [ "${SET:-}" = dev ]; then
  boards=$(grep -v '^#' tools/dev_boards.txt)
else
  boards=""
  for n in 1 2 3 4 5 6 7 8 9; do boards="$boards out/cy/s$n.json"; done
  for p in $(python3 -c "
import json
for b in json.load(open('test_data/manifest.json'))['boards']:
    if b['bundled'] and b['category'] != 'cypress':
        print(b['name'])"); do
    [[ " $SLOW " == *" $p "* ]] || boards="$boards out/td/$p.json"
  done
  [ -f out/quick_local.txt ] && boards="$boards $(grep -v '^#' out/quick_local.txt)"
fi
mkdir -p out/quick
one() {
  src=$1; name=$(basename "$src" .json); out=out/quick/${TAG}$name.json
  rm -f "$out"
  if [ ! -f "$src" ]; then echo "$name MISSING $src"; return; fi
  if ! $BIN route "$src" "$out" $ARGS > "out/quick/${TAG}$name.log" 2>&1 || [ ! -s "$out" ]; then echo "$name ROUTER FAILED"; return; fi
  echo "$name $(python3 tools/route_stats.py "$out") $(.venv/bin/python tools/clearance.py "$src" "$out")"
}
export -f one; export BIN TAG ARGS
start=$(date +%s)
printf '%s\n' $boards | xargs -P "$JOBS" -I{} bash -c 'one {}' | sort > out/quick/${TAG}summary.txt
cat out/quick/${TAG}summary.txt | sed -E 's/, item pairs [0-9]+//; s/, worst [^,]*//'
awk '/places/ { for (i = 1; i <= NF; i++) { if ($i == "failed") f += $(i+1); if ($i == "places") p += $(i+1); if ($i == "deep(>0.05)") d += $(i+1); if ($i == "shorts") s += $(i+1); if ($i == "vias") v += $(i+1); if ($i == "copper") c += $(i+1); if ($i == "drawn") dr += $(i+1); if ($i == "alone") al += $(i+1) } }
  /FAILED|MISSING/ { bad++ }
  END { printf "TOTAL failed nets %d places %d deep %d shorts %d vias %d copper %.0f mm detour %.3f%s\n", f, p, d, s, v, c, al ? dr / al : 1, bad ? " BROKEN " bad : "" }' out/quick/${TAG}summary.txt
echo "$(( $(date +%s) - start )) s"
