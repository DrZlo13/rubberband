#!/bin/bash
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
# Independent placement check: Freerouting on an empty copy of the board, KiCad DRC, summary.
#   kicad/fr_check.sh board.kicad_pcb outdir [passes]
set -euo pipefail
src=$1; out=$2; passes=${3:-20}
here=$(cd "$(dirname "$0")" && pwd)
PY=/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3
KC=/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli
JAR=~/Documents/KiCad/10.0/3rdparty/plugins/freerouting/freerouting.jar
mkdir -p "$out"
"$PY" "$here/strip_dsn.py" "$src" "$out/empty.kicad_pcb" "$out/board.dsn" > "$out/strip.log" 2>&1
java -jar "$JAR" --gui.enabled=false -da --router.fanout.enabled=false -de "$out/board.dsn" -do "$out/board.ses" -mp "$passes" > "$out/fr.log" 2>&1
"$PY" "$here/strip_dsn.py" --import "$out/empty.kicad_pcb" "$out/board.ses" "$out/routed.kicad_pcb" > "$out/import.log" 2>&1
"$KC" pcb drc --refill-zones --format json -o "$out/drc.json" "$out/routed.kicad_pcb" > /dev/null 2>&1
"$PY" "$here/export_board.py" "$out/routed.kicad_pcb" "$out/routed.json" > /dev/null 2>&1
python3 - "$out" <<'EOF'
import json, sys, collections, math, re
out = sys.argv[1]
d = json.load(open(f'{out}/drc.json'))
r = json.load(open(f'{out}/routed.json'))
v = collections.Counter(x['type'] for x in d['violations'] if x['type'] not in ('lib_footprint_issues',) and not x['type'].startswith('silk'))
gnd = sum('[GND]' in u['items'][0]['description'] for u in d['unconnected_items'])
ln = sum(math.dist(t['start'], t['end']) for t in r['tracks'] if t['net'] != 'GND')
print(f"unconnected {len(d['unconnected_items'])} (GND {gnd}), copper DRC {dict(v)}, vias {len(r['vias'])}, length {ln:.0f} mm")
EOF
