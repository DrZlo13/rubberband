#!/bin/bash
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
# Our routing -> a copy of the board -> KiCad DRC, summary of copper violations: only those the original
# board has not (real boards fail KiCad's DRC before any routing: pads by the edge and the like).
#   kicad/drc_route.sh board.kicad_pcb route.json outdir [board.json]  (board.json: via drills per class)
set -euo pipefail
src=$1; route=$2; out=$3; bj=${4:-}
here=$(cd "$(dirname "$0")" && pwd)
PY=/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3
KC=/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli
mkdir -p "$out"
"$PY" "$here/write_route.py" "$src" "$route" "$out/routed.kicad_pcb" $bj > "$out/write.log" 2>&1
"$KC" pcb drc --refill-zones --format json -o "$out/drc.json" "$out/routed.kicad_pcb" > /dev/null 2>&1 || true
"$KC" pcb drc --format json -o "$out/drc_base.json" "$src" > /dev/null 2>&1 || true
python3 - "$out" <<'PYEOF'
import json, sys, collections
out = sys.argv[1]
d = json.load(open(f'{out}/drc.json'))
skip = ('lib_footprint_issues', 'lib_footprint_mismatch', 'text_thickness', 'text_height')
# a check of one item names the rule area it ran under as a second item (its layers differ once the board
# has tracks on another layer): not part of the violation
key = lambda x: (x['type'], tuple(sorted(i['description'] for i in x['items'] if not i['description'].startswith('Rule Area'))))
base = {key(x) for x in json.load(open(f'{out}/drc_base.json'))['violations']}
# a solder mask opening that bridges nets on the original board (pads of several nets bared in a footprint's own
# opening) bridges any track to those pads too: the footprint's, not the routing's
bridging = {i['description'] for x in json.load(open(f'{out}/drc_base.json'))['violations'] if x['type'] == 'solder_mask_bridge'
            for i in x['items'] if i['description'].endswith(('on F.Mask', 'on B.Mask'))}
inherent = lambda x: x['type'] == 'solder_mask_bridge' and any(i['description'] in bridging for i in x['items'])
fresh = [x for x in d['violations'] if x['type'] not in skip and not x['type'].startswith('silk') and key(x) not in base and not inherent(x)]
# errors are the places; warnings (a sliver of pour, a dangling track) are counted apart
new = [x for x in fresh if x['severity'] == 'error']
v = collections.Counter(x['type'] for x in new)
warn = collections.Counter(x['type'] for x in fresh if x['severity'] != 'error')
import re
pairs = set(); worst = None
for x in new:
    ns = tuple(sorted((re.search(r'\[(.*?)\]', i['description']) or re.search('(.{0,20})', i['description'])).group(1) for i in x['items']))
    pairs.add((x['type'],) + ns)
    m = re.search(r'actual ([\d.]+) mm', x['description'])
    if m:
        worst = min(worst or 9, float(m.group(1)))
print(f"unconnected {len(d['unconnected_items'])}, DRC {dict(v)}, places (net pairs) {len(pairs)}, worst {worst}, warnings {dict(warn)}")
PYEOF
