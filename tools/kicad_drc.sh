#!/bin/bash
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
# KiCad's own DRC of routed copper, independent of our checks: kicad/drc_route.sh on each routing whose board file
# (`source` of the board JSON) is here, only what the original board has not counted.
#   tools/kicad_drc.sh OUTDIR [JOBS] < lists      lines "board.json route.json"
# Each routing's report in OUTDIR/<route>/, a line per routing on stdout (boards without their file named at the
# end on stderr, and the total). A routing KiCad could not check counts as bad.
cd "$(dirname "$0")/.."
export OUT=${1:?usage: tools/kicad_drc.sh OUTDIR [JOBS] < lists}
[ -x /Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli ] || { echo "no KiCad here: its DRC not run" >&2; exit 0; }
mkdir -p "$OUT"
one() {
  n=$(basename "$2" .json)
  pcb=$(python3 -c "import json, sys; print(json.load(open(sys.argv[1])).get('source', ''))" "$1")
  [ -f "$pcb" ] || { echo "$n - no board file"; return; }
  [ -s "$2" ] || { echo "$n NOT ROUTED"; return; }
  rm -f "$OUT/$n/drc.json"
  r=$(kicad/drc_route.sh "$pcb" "$2" "$OUT/$n" "$1" 2>&1 | tail -1)
  case $r in unconnected*) echo "$n $r" ;; *) echo "$n NOT CHECKED: $r" ;; esac
}
export -f one
xargs -P "${2:-4}" -L 1 bash -c 'one "$0" "$1"' | sort > "$OUT/summary.txt"
grep -v ' - no board file$' "$OUT/summary.txt"
awk '/ - no board file$/ { none = none " " $1; next }
  { n++; for (i = 1; i <= NF; i++) if ($i == "pairs)") p += $(i+1); if ($3 + 0 > 0) u += $3; if ($0 !~ / unconnected 0, .*places \(net pairs\) 0,/) bad = bad " " $1 }
  END { printf "KICAD DRC new places %d, unconnected %d in %d routings%s\n", p, u, n, bad ? ":" bad : ""; if (none) printf "no board file here:%s\n", none }' "$OUT/summary.txt" >&2
