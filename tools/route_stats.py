#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""The route's totals for a summary line: failed nets, their connections left unmade, vias, copper (mm of tracks), and the nets' taut
length drawn and routed alone on the empty board (their ratio is the detour).
    tools/route_stats.py route.json"""
import json
import sys

s = json.load(open(sys.argv[1]))['stats']
print(f"failed {len(s['failed'])} unconnected {s.get('unconnected', 0)} vias {s['vias']} copper {s['tracks_length']:.1f} "
      f"drawn {s.get('detour_length', 0):.1f} alone {s.get('alone_length', 0):.1f}")
