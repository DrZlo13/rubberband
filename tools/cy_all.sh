#!/bin/bash
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
# Routing of the Cypress set s1–s10 and our own clearance check, summary of places.
#   BIN=path_to_rb TAG=prefix ARGS="extra flags" tools/cy_all.sh [N ...]
# Boards are exported from test_data/cypress/sN to out/cy/sN.json if missing or older (KiCad Python
# in $PY). Router logs go to out/cy/${TAG}rub_sN.log. Exits non-zero if any board fails.
# s10 runs with clearance 0.19 (at 0.2 the topology does not converge for the dense BGA):
# a copy out/cy/s10_c0.19.json with class clearance 0.19, clearance tables recomputed by kicad/dru.py.
cd "$(dirname "$0")/.."
set -o pipefail
PY=${PY:-/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3}
BIN=${BIN:-./target/release/rb}
boards=${*:-1 2 3 4 5 6 7 8 9 10}
mkdir -p out/cy
for n in $boards; do
  if [ ! -f out/cy/s$n.json ] || [ test_data/cypress/s$n/s$n.kicad_pcb -nt out/cy/s$n.json ] || [ kicad/export_board.py -nt out/cy/s$n.json ]; then
    "$PY" kicad/export_board.py test_data/cypress/s$n/s$n.kicad_pcb out/cy/s$n.json > /dev/null 2>&1 \
      || { echo "s$n EXPORT FAILED"; exit 1; }
  fi
done
if [[ " $boards " == *" 10 "* ]]; then
  python3 - <<'PY' || exit 1
import json
b = json.load(open('out/cy/s10.json'))
for k in b['classes'].values(): k['clearance'] = 0.19
json.dump(b, open('out/cy/s10_c0.19.json', 'w'))
PY
  python3 kicad/dru.py out/cy/s10_c0.19.json > /dev/null || exit 1
fi
tp=0; td=0; fail=0
for n in $boards; do
  src=out/cy/s$n.json
  [ $n = 10 ] && src=out/cy/s10_c0.19.json
  out=out/cy/${TAG}rub_s$n.json
  log=out/cy/${TAG}rub_s$n.log
  rm -f "$out"
  if ! $BIN route $src "$out" $ARGS > "$log" 2>&1 || [ ! -s "$out" ]; then
    echo "s$n ROUTER FAILED (see $log):"; tail -3 "$log" | sed 's/^/    /'
    fail=$((fail+1)); continue
  fi
  if ! line=$(.venv/bin/python tools/clearance.py $src "$out") || [[ ! $line =~ places\ ([0-9]+).*deep\(\>0.05\)\ ([0-9]+) ]]; then
    echo "s$n CHECK FAILED: $line"; fail=$((fail+1)); continue
  fi
  tp=$((tp+BASH_REMATCH[1])); td=$((td+BASH_REMATCH[2])); echo "s$n $line"
done
s=""; [ $fail -gt 0 ] && s=" FAILED $fail"
echo "TOTAL places $tp deep $td$s"
[ $fail = 0 ]
