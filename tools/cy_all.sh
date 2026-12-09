#!/bin/bash
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
# Routing of s1–s10 (out/cy/sN.json) and our own clearance check, summary of places.
#   BIN=path_to_rb TAG=prefix ARGS="extra flags" tools/cy_all.sh
# s10 runs with clearance 0.19 (at 0.2 the topology does not converge for the dense BGA, see README):
# a copy out/cy/s10_c0.19.json with class clearance 0.19, clearance tables recomputed by kicad/dru.py.
cd "$(dirname "$0")/.."
python3 - <<'PY'
import json
b = json.load(open('out/cy/s10.json'))
for k in b['classes'].values(): k['clearance'] = 0.19
json.dump(b, open('out/cy/s10_c0.19.json', 'w'))
PY
python3 kicad/dru.py out/cy/s10_c0.19.json > /dev/null
tp=0; td=0
for n in 1 2 3 4 5 6 7 8 9 10; do
  src=out/cy/s$n.json
  [ $n = 10 ] && src=out/cy/s10_c0.19.json
  ${BIN:-./target/release/rb} route $src out/cy/${TAG}rub_s$n.json $ARGS 2>/dev/null >/dev/null
  line=$(.venv/bin/python tools/clearance.py $src out/cy/${TAG}rub_s$n.json)
  p=$(echo "$line" | sed -E 's/places ([0-9]+).*/\1/'); d=$(echo "$line" | sed -E 's/.*deep\(>0.05\) ([0-9]+).*/\1/')
  tp=$((tp+p)); td=$((td+d)); echo "s$n $line"
done
echo "TOTAL places $tp deep $td"
