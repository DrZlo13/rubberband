#!/bin/bash
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
# The whole regression on a remote Windows machine (PowerShell over ssh, Rust with its MSVC toolchain and Visual
# Studio's C++ build tools: the GPU runtime's dependencies do not build with the GNU one): sends the
# working tree and the exported boards, builds there, routes the boards a few at a time
# (tools/remote_run.ps1), fetches the routes and checks them here (tools/clearance.py; a single run also
# with KiCad's DRC, kicad/drc_route.sh, on the boards whose .kicad_pcb is here: only what the original
# board does not have counts).
#   REMOTE=user@host RDIR=rbr TAG=prefix ENVS='RB_X=1 RB_Y=2' VARIANTS='--a 1;--b 2' JOBS=16 PRIO=BelowNormal tools/remote.sh [board.json ...]
# Default boards: Cypress s1–s10 (s10 at clearance 0.19), every bundled test_data board, the fetched
# extended boards of tools/extended_boards.txt, and local boards from out/quick_local.txt and
# out/full_local.txt. Boards must be exported already (tools/cy_all.sh, tools/bench.sh), extended ones
# are exported here. Results: out/remote/.
cd "$(dirname "$0")/.."
set -e
REMOTE=${REMOTE:?set REMOTE=user@host}
RDIR=${RDIR:-rbr}
DIR="\$env:USERPROFILE\\$RDIR"
SSH="ssh -o BatchMode=yes -o LogLevel=ERROR $REMOTE"
if [ $# -gt 0 ]; then
  boards="$*"
else
  boards=$(ls out/cy/s[1-9].json out/cy/s10_c0.19.json)
  for p in $(python3 -c "
import json
for b in json.load(open('test_data/manifest.json'))['boards']:
    if b['bundled'] and b['category'] != 'cypress':
        print(b['name'])"); do boards="$boards out/td/$p.json"; done
  for f in out/quick_local.txt out/full_local.txt; do [ -f $f ] && boards="$boards $(grep -v '^#' $f)"; done
  # extended boards that are fetched, exported here if missing or older than the board or the exporter (KiCad's Python)
  PY=${PY:-/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3}
  for n in $(grep -v '^#' tools/extended_boards.txt); do
    pcb=$(ls test_data/extended/*/$n/$n.kicad_pcb 2>/dev/null | head -1)
    [ -n "$pcb" ] || continue
    intent=test_data/intent/$n.kicad_dru; [ -f $intent ] || intent=
    if [ ! -f out/td/$n.json ] || [ "$pcb" -nt out/td/$n.json ] || [ kicad/export_board.py -nt out/td/$n.json ] \
       || { [ -n "$intent" ] && [ $intent -nt out/td/$n.json ]; }; then
      "$PY" kicad/export_board.py "$pcb" out/td/$n.json $intent > /dev/null 2>&1 || { echo "$n EXPORT FAILED" >&2; continue; }
    fi
    boards="$boards out/td/$n.json"
  done
fi
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
# working tree (tracked files with local changes) and boards, flat in boards/
git ls-files -z | tar --null -T - -czf "$tmp/src.tgz"
mkdir "$tmp/boards"; for b in $boards; do cp "$b" "$tmp/boards/"; done
tar -C "$tmp" -czf "$tmp/boards.tgz" boards
$SSH "if (Test-Path $DIR) { Remove-Item -Recurse -Force $DIR\\src, $DIR\\boards, $DIR\\out -ErrorAction SilentlyContinue }; New-Item -ItemType Directory -Force $DIR | Out-Null" > /dev/null
scp -q -o BatchMode=yes -o LogLevel=ERROR "$tmp/src.tgz" "$tmp/boards.tgz" "$REMOTE:$RDIR/"
echo "building on $REMOTE"
$SSH "cd $DIR; New-Item -ItemType Directory -Force src, out | Out-Null; tar -xzf src.tgz -C src; tar -xzf boards.tgz; cd src; \$env:RB_VERSION = '$(git rev-parse --short HEAD)$(git status --porcelain --untracked-files=no | grep -q . && echo +)'; \$env:CARGO_TARGET_DIR = '..\\target'; & \$env:USERPROFILE\\.cargo\\bin\\cargo.exe +stable-x86_64-pc-windows-msvc build --release -q 2>&1 | Select-Object -Last 5" | tee "$tmp/build.txt"
# a failed build leaves no binary to route with: stop here
if grep -q "^error" "$tmp/build.txt"; then echo "build failed on $REMOTE"; exit 1; fi
# environment for the router (ENVS: space-separated NAME=value)
penv=""
for kv in ${ENVS:-}; do penv="$penv\$env:${kv%%=*} = '${kv#*=}'; "; done
# variants (VARIANTS: router arguments per variant, ';'-separated; one run of each): one job per board and variant,
# run by tools/remote_run.ps1 (JOBS at once, half the logical processors by default, at priority PRIO,
# BelowNormal by default: the machine is shared)
IFS=';' read -r -a vars <<< "${VARIANTS:-}"
[ ${#vars[@]} -eq 0 ] && vars=("")
nv=${#vars[@]}
# the longest jobs first (by a board's longest time in out/remote/; one never routed here before them all): a
# long board started late runs on alone at the end
for i in "${!vars[@]}"; do
  for b in $boards; do printf '%s\t%s\t%s\n' "$i" "$(basename "$b")" "${vars[$i]}"; done
done | python3 -c "
import glob, json, os, sys
jobs = [l.rstrip('\n') for l in sys.stdin if l.strip()]
took_by = {}
for f in glob.glob('out/remote/*.json'):
    try:
        took_by[os.path.basename(f)] = json.load(open(f))['stats']['seconds']
    except Exception:
        pass
def took(board):
    ts = [t for n, t in took_by.items() if n == board or n.endswith('_' + board)]
    return max(ts) if ts else float('inf')
print('\n'.join(sorted(jobs, key=lambda j: -took(j.split('\t')[1]))))
" > "$tmp/jobs.txt"
scp -q -o BatchMode=yes -o LogLevel=ERROR "$tmp/jobs.txt" "$REMOTE:$RDIR/"
# the machine is shared: its load before routing says whether the times mean anything
echo "remote load before routing: $($SSH '(Get-CimInstance Win32_Processor | Measure-Object -Property LoadPercentage -Average).Average' | tr -d '\r')%"
echo "routing $(echo $boards | wc -w | tr -d ' ') boards${ENVS:+ with $ENVS}${VARIANTS:+ in $nv variants}"
start=$(date +%s)
$SSH "cd $DIR; $penv& powershell -NoProfile -ExecutionPolicy Bypass -File src\\tools\\remote_run.ps1 -Jobs ${JOBS:-0} -Prio ${PRIO:-BelowNormal}; tar -czf out.tgz out"
echo "routed in $(( $(date +%s) - start )) s"
mkdir -p out/remote; rm -f out/remote/${TAG}*
scp -q -o BatchMode=yes -o LogLevel=ERROR "$REMOTE:$RDIR/out.tgz" "$tmp/"
tar -xzf "$tmp/out.tgz" -C "$tmp"
# one variant: out/remote/<TAG><board>; several: out/remote/<TAG>s<i>_<board>
pre() { if [ "$nv" -gt 1 ]; then echo "${TAG}s$1_"; else echo "$TAG"; fi; }
for i in $(seq 0 $((nv - 1))); do
  p=$(pre $i)
  for b in $boards; do
    n=$(basename "$b" .json)
    [ -f "$tmp/out/v$i/$n.json" ] && cp "$tmp/out/v$i/$n.json" "out/remote/$p$n.json"
    [ -f "$tmp/out/v$i/$n.log" ] && cp "$tmp/out/v$i/$n.log" "out/remote/$p$n.log"
  done
done
check() {
  src=$1; p=$2; n=$(basename "$src" .json); out=out/remote/$p$n.json
  if [ ! -s "$out" ]; then echo "$n ROUTER FAILED"; return; fi
  echo "$n $(python3 tools/route_stats.py "$out") $(.venv/bin/python tools/clearance.py "$src" "$out")"
}
export -f check
for i in $(seq 0 $((nv - 1))); do
  p=$(pre $i)
  printf '%s\n' $boards | xargs -P "$(sysctl -n hw.ncpu)" -I{} bash -c "check {} $p" | sort > out/remote/${p}summary.txt
done
[ "$nv" -gt 1 ] && exit 0
# KiCad's own DRC of the routed copper, independent of ours
kdrc() {
  src=$1; n=$(basename "$src" .json); out=out/remote/$TAG$n.json
  pcb=$(ls test_data/*/$n/$n.kicad_pcb test_data/extended/*/$n/$n.kicad_pcb boards/$n/$n.kicad_pcb 2>/dev/null | head -1)
  [ -s "$out" ] && [ -n "$pcb" ] || return 0
  echo "$n $(kicad/drc_route.sh "$pcb" "$out" "out/remote/${TAG}kicad/$n" "$src" 2>&1 | tail -1)"
}
export -f kdrc; export TAG
if [ -x /Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli ]; then
  printf '%s\n' $boards | xargs -P 4 -I{} bash -c "kdrc {}" | sort > out/remote/${TAG}kicad.txt
  awk '{ for (i = 1; i <= NF; i++) if ($i == "pairs)") p += $(i+1); if ($0 !~ /places \(net pairs\) 0,/) bad = bad " " $1 }
    END { printf "KICAD DRC new places %d on %d boards%s\n", p, NR, bad ? ":" bad : "" }' out/remote/${TAG}kicad.txt
fi
sed -E 's/, item pairs [0-9]+//; s/, worst [^,]*//' out/remote/${TAG}summary.txt
awk '/places/ { for (i = 1; i <= NF; i++) { if ($i == "failed") f += $(i+1); if ($i == "places") p += $(i+1); if ($i == "deep(>0.05)") d += $(i+1); if ($i == "shorts") s += $(i+1); if ($i == "vias") v += $(i+1); if ($i == "copper") c += $(i+1); if ($i == "drawn") dr += $(i+1); if ($i == "alone") al += $(i+1) } }
  /FAILED/ { bad++ }
  END { printf "TOTAL failed nets %d places %d deep %d shorts %d vias %d copper %.0f mm detour %.3f%s\n", f, p, d, s, v, c, al ? dr / al : 1, bad ? " BROKEN " bad : "" }' out/remote/${TAG}summary.txt
