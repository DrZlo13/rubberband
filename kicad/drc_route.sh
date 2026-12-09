#!/bin/bash
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
# Our routing -> a copy of the board -> KiCad DRC, summary of copper violations.
#   kicad/drc_route.sh board.kicad_pcb route.json outdir [board.json]  (board.json: via drills per class)
set -euo pipefail
src=$1; route=$2; out=$3; bj=${4:-}
here=$(cd "$(dirname "$0")" && pwd)
PY=/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3
KC=/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli
mkdir -p "$out"
"$PY" "$here/write_route.py" "$src" "$route" "$out/routed.kicad_pcb" $bj > "$out/write.log" 2>&1
"$KC" pcb drc --format json -o "$out/drc.json" "$out/routed.kicad_pcb" > /dev/null 2>&1 || true
python3 - "$out" <<'PYEOF'
import json, sys, collections
out = sys.argv[1]
d = json.load(open(f'{out}/drc.json'))
skip = ('lib_footprint_issues', 'lib_footprint_mismatch', 'text_thickness', 'text_height')
v = collections.Counter(x['type'] for x in d['violations'] if x['type'] not in skip and not x['type'].startswith('silk'))
import re
pairs = set(); worst = None
for x in d['violations']:
    if x['type'] in skip or x['type'].startswith('silk'):
        continue
    ns = tuple(sorted((re.search(r'\[(.*?)\]', i['description']) or re.search('(.{0,20})', i['description'])).group(1) for i in x['items']))
    pairs.add((x['type'],) + ns)
    m = re.search(r'actual ([\d.]+) mm', x['description'])
    if m:
        worst = min(worst or 9, float(m.group(1)))
print(f"unconnected {len(d['unconnected_items'])}, DRC {dict(v)}, places (net pairs) {len(pairs)}, worst {worst}")
PYEOF
