#!/bin/bash
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
# A negotiation's outcome can move by chance with changes that should not matter, so a change to the search
# is judged over a spread: the dev set (or the boards given) routed in six variants of the via price and the
# growth of the congestion prices by a few per cent, then per board and in total the median and the range of
# failed nets, their connections left unmade, violations (places), vias, copper and detour.
#   BIN=path_to_rb TAG=prefix tools/spread.sh [board.json ...]
#   REMOTE=user@host TAG=prefix ENVS='RB_X=1' tools/spread.sh [board.json ...]  (the working tree, all
#   variants at once there, every board by default; minutes instead of an hour)
# Output: out/quick/<TAG>s<i>_* (out/remote/ with REMOTE), the table on stdout and in <TAG>spread.txt there.
cd "$(dirname "$0")/.."
TAG=${TAG:-}
VARIANTS=("" "--via-cost 3.8" "--via-cost 4.2" "--growth 1.17" "--growth 1.23" "--via-cost 3.9 --growth 1.22")
if [ -n "${REMOTE:-}" ]; then
  # all variants at once on the remote machine (tools/remote.sh: by default every board)
  dir=out/remote
  VARIANTS="$(IFS=';'; echo "${VARIANTS[*]}")" tools/remote.sh "$@" >&2
else
  dir=out/quick
  for i in "${!VARIANTS[@]}"; do
    echo "variant $i: ${VARIANTS[$i]:-default}" >&2
    SET=${SET:-dev} TAG="${TAG}s${i}_" ARGS="${VARIANTS[$i]}" tools/quick.sh "$@" > /dev/null
  done
fi
python3 - "$dir/$TAG" "${#VARIANTS[@]}" <<'PY' | tee "$dir/${TAG}spread.txt"
import statistics, sys
tag, n = sys.argv[1], int(sys.argv[2])
keys = ['failed', 'unconnected', 'places', 'vias', 'copper', 'drawn', 'alone']
runs = []
for i in range(n):
    boards = {}
    for line in open(f'{tag}s{i}_summary.txt'):
        t = line.replace(',', ' ').split()
        v = {k: float(t[t.index(k) + 1]) for k in keys if k in t}
        if len(v) == len(keys):
            boards[t[0]] = v
    runs.append(boards)
def fmt(xs, d=0):
    m = statistics.median(xs)
    return f"{m:.{d}f} ({min(xs):.{d}f}..{max(xs):.{d}f})" if min(xs) != max(xs) else f"{m:.{d}f}"
names = sorted(set().union(*runs))
print(f"{'board':40} {'failed':>12} {'unconnected':>14} {'places':>10} {'vias':>16} {'detour':>22}")
for b in names:
    vs = [r[b] for r in runs if b in r]
    print(f"{b:40} {fmt([v['failed'] for v in vs]):>12} {fmt([v['unconnected'] for v in vs]):>14} {fmt([v['places'] for v in vs]):>10} {fmt([v['vias'] for v in vs]):>16} "
          f"{fmt([v['drawn'] / v['alone'] if v['alone'] else 1 for v in vs], 3):>22}")
tot = [{k: sum(r[b][k] for b in r) for k in keys} for r in runs]
print(f"{'TOTAL':40} {fmt([t['failed'] for t in tot]):>12} {fmt([t['unconnected'] for t in tot]):>14} {fmt([t['places'] for t in tot]):>10} {fmt([t['vias'] for t in tot]):>16} "
      f"{fmt([t['drawn'] / t['alone'] for t in tot], 3):>22}  copper {fmt([t['copper'] for t in tot])} mm")
PY
