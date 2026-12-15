#!/bin/bash
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
# Appends the totals of a regression summary (tools/remote.sh, tools/quick.sh) to BENCH.md: date, commit,
# label, then totals over the public boards and, separately, over the local boards (counts only: local
# boards are private and are never named here) and over the extended boards (test_data/manifest.json,
# fetched, not bundled), if the run had any.
#   tools/history.sh out/remote/summary.txt 'label (e.g. RB_PIN_NECK=any)'
cd "$(dirname "$0")/.."
sum=${1:?summary file}
label=${2:-}
local_names=$(for f in out/quick_local.txt out/full_local.txt; do [ -f $f ] && grep -v '^#' $f; done | xargs -n1 basename 2>/dev/null | sed 's/\.json$//')
tot() {
  awk '{ for (i = 1; i <= NF; i++) { if ($i == "failed") f += $(i+1); if ($i == "places") p += $(i+1); if ($i == "deep(>0.05)") d += $(i+1); if ($i == "shorts") s += $(i+1); if ($i == "vias") v += $(i+1); if ($i == "copper") c += $(i+1); if ($i == "drawn") dr += $(i+1); if ($i == "alone") al += $(i+1) } n++ }
    /FAILED|MISSING/ { bad++ }
    END { printf "%d boards: failed nets %d, places %d, deep %d, shorts %d, vias %d, copper %.0f mm, detour %.3f%s", n, f, p, d, s, v, c, al ? dr / al : 1, bad ? ", broken " bad : "" }'
}
ext_names=$(python3 -c "
import json
for b in json.load(open('test_data/manifest.json'))['boards']:
    if not b['bundled']: print(b['name'])")
group() { while read -r line; do n=$(echo "$line" | awk '{print $1}'); g=pub; echo "$local_names" | grep -qx "$n" && g=loc; echo "$ext_names" | grep -qx "$n" && g=ext; [ $g = "$1" ] && echo "$line"; done < "$sum"; }
pub=$(group pub | tot)
loc=$(group loc | tot)
ext=$(group ext | tot)
[ -f BENCH.md ] || printf '# Benchmark history\n\nTotals of full regressions (tools/remote.sh), newest last. Places: net pairs with a clearance\nviolation (tools/clearance.py); deep: short by more than 0.05 mm or shorted.\n\n| date | commit | run | public boards | local boards | extended boards |\n|---|---|---|---|---|---|\n' > BENCH.md
[[ $ext == 0\ boards* ]] && ext=—
echo "| $(date +%Y-%m-%d) | $(git rev-parse --short HEAD) | $label | $pub | $loc | $ext |" >> BENCH.md
tail -1 BENCH.md
