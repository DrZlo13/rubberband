#!/bin/bash
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
# Routing of the bundled test_data boards (all but Cypress: tools/cy_all.sh) and our own check.
#   BIN=path_to_rb TAG=prefix ARGS="extra flags" tools/bench.sh [path ...]
# Paths are manifest paths (e.g. 2layer/ecc83); default: every bundled non-Cypress board. Boards are
# exported to out/td/<name>.json if missing or older (KiCad Python in $PY). Router logs go to
# out/td/${TAG}rub_<name>.log. Per board: failed nets, clearance places, board edge. Exits non-zero if
# a board does not export, route or check.
cd "$(dirname "$0")/.."
PY=${PY:-/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3}
BIN=${BIN:-./target/release/rb}
if [ $# -gt 0 ]; then
  boards="$*"
else
  boards=$(python3 -c "
import json
for b in json.load(open('test_data/manifest.json'))['boards']:
    if b['bundled'] and b['category'] != 'cypress':
        print(b['path'])")
fi
mkdir -p out/td
tf=0; tp=0; td=0; te=0; fail=0
for p in $boards; do
  name=$(basename "$p")
  pcb=test_data/$p/$name.kicad_pcb
  src=out/td/$name.json
  intent=test_data/intent/$name.kicad_dru; [ -f $intent ] || intent=
  if [ ! -f "$src" ] || [ "$pcb" -nt "$src" ] || [ kicad/export_board.py -nt "$src" ] \
     || { [ -n "$intent" ] && [ $intent -nt "$src" ]; }; then
    "$PY" kicad/export_board.py "$pcb" "$src" $intent > /dev/null 2>&1 || { echo "$name EXPORT FAILED"; fail=$((fail+1)); continue; }
  fi
  out=out/td/${TAG}rub_$name.json
  log=out/td/${TAG}rub_$name.log
  rm -f "$out"
  if ! $BIN route "$src" "$out" $ARGS > "$log" 2>&1 || [ ! -s "$out" ]; then
    echo "$name ROUTER FAILED (see $log):"; tail -3 "$log" | sed 's/^/    /'
    fail=$((fail+1)); continue
  fi
  nf=$(python3 -c "import json,sys; print(len(json.load(open(sys.argv[1]))['stats']['failed']))" "$out")
  if ! line=$(.venv/bin/python tools/clearance.py "$src" "$out") \
      || [[ ! $line =~ places\ ([0-9]+).*deep\(\>0.05\)\ ([0-9]+).*edge\ ([0-9]+) ]]; then
    echo "$name CHECK FAILED: $line"; fail=$((fail+1)); continue
  fi
  tf=$((tf+nf)); tp=$((tp+BASH_REMATCH[1])); td=$((td+BASH_REMATCH[2])); te=$((te+BASH_REMATCH[3]))
  echo "$name failed nets $nf, $line"
done
s=""; [ $fail -gt 0 ] && s=" FAILED $fail"
echo "TOTAL failed nets $tf places $tp deep $td edge $te$s"
[ $fail = 0 ]
