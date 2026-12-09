# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""HPWL (mm) from a board export: sum of half-perimeters of pin bounding boxes over nets with >=2 pins.
    python rb/hpwl.py board.json [board2.json ...]"""
import json, sys
from collections import defaultdict

for f in sys.argv[1:]:
    b = json.load(open(f))
    nets = defaultdict(list)
    for p in b['pads']:
        if p['net']:
            nets[p['net']].append(p['pos'])
    h = sum(max(x for x, _ in v) - min(x for x, _ in v) + max(y for _, y in v) - min(y for _, y in v)
            for v in nets.values() if len(v) > 1)
    print(f'{f}: HPWL {h:.1f} mm')
