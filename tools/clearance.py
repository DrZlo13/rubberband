# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""Our own exact clearance check of a routing (repeatable, and without the report truncation KiCad has):
copper of tracks, vias and pads of different nets on the same layer closer than the clearance.

    python tools/clearance.py board.json route.json [--list N]

Places are net pairs (as in the kicad/drc_route.sh summary). The clearance of a pair of items follows the board rules
(tables `b['clr']`, computed by kicad/dru.py from .kicad_dru and the classes: the same as the router sees).
"""
import argparse
import json
import os
import sys
from collections import defaultdict

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'kicad'))
from dru import lookup  # noqa: E402

from shapely.geometry import LineString, Point, Polygon
from shapely.strtree import STRtree

# maximum arc error in KiCad polygons (default m_MaxError), mm
ARC_ERR = 0.005


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('board')
    ap.add_argument('route')
    ap.add_argument('--list', type=int, default=0)
    a = ap.parse_args()
    b = json.load(open(a.board))
    r = json.load(open(a.route))
    if 'clr' not in b:
        sys.exit('the board has no clearance tables: re-export (export_board.py) or run kicad/dru.py board.json')
    c = b['clr']
    col = {n: i for i, n in enumerate(c['nets'])}
    nonet = len(c['nets'])
    layers = [l['name'] for l in b['layers']]

    def tab(l):
        return l if l in c['ww'] else '*'

    def need_of(x, y):
        """Clearance of a pair of items (layer, net, …, kind, pad index) from the tables."""
        if x[4] == 'pad':
            x, y = y, x
        L = tab(x[0])
        if y[4] == 'pad':
            t = 'V' if x[4] == 'via' else 'T'
            return lookup(c['pw'][L][t][y[5]], col.get(x[1], nonet))
        k = ('V' if x[4] == 'via' else 'T') + ('V' if y[4] == 'via' else 'T')
        if k == 'VT':
            x, y, k = y, x, 'TV'
        return lookup(c['ww'][L][k][col.get(x[1], nonet)], col.get(y[1], nonet))

    # (layer, net, geometry, radius, kind, pad index): a track or via is an axis and half-width
    # (exact distance: between axes minus radii), a pad is a polygon
    items = []
    for t in r['tracks']:
        g = LineString(t['pts']) if len(t['pts']) > 1 else Point(t['pts'][0])
        items.append((t['layer'], t['net'], g, t['width'] / 2, 'track', -1))
    for v in r['vias']:
        for l in layers:
            items.append((l, v['net'], Point(v['pos']), v['diameter'] / 2, 'via', -1))
    for pi, p in enumerate(b['pads']):
        for l, polys in p['shapes'].items():
            for poly in polys:
                # the contour is exported inscribed (ERROR_INSIDE): the KiCad arc extends beyond it by up to ARC_ERR
                items.append((l, p['net'], Polygon(poly[0], poly[1:]).buffer(ARC_ERR, quad_segs=4), 0, 'pad', pi))
    geoms = [it[2].buffer(it[3], quad_segs=4) if it[3] else it[2] for it in items]
    tree = STRtree(geoms)
    worst = {}
    for i, (l, n, g, ri, k, _) in enumerate(items):
        if k == 'pad':
            continue  # pads are not checked against each other: that is the board, not the routing
        for j in tree.query(geoms[i].buffer(0.5)):
            j = int(j)
            if j == i:
                continue
            l2, n2, g2, rj, k2, _ = items[j]
            if l2 != l or n2 == n or (k2 != 'pad' and j < i):
                continue
            need = need_of(items[i], items[j])
            d = max(g.distance(g2) - ri - rj, 0.0)
            if d < need - 1e-6:
                key = tuple(sorted([(n, k), (n2, k2)]))
                if key not in worst or d < worst[key][0]:
                    gi, gj = geoms[i], geoms[j]
                    p = gi.intersection(gj).centroid if d == 0 else gi.boundary.interpolate(gi.boundary.project(gj.centroid))
                    worst[key] = (d, need, (round(p.x, 3), round(p.y, 3)))
    places = {tuple(sorted([k[0][0], k[1][0]])) for k in worst}
    deep = sum(1 for v in worst.values() if v[0] < v[1] - 0.05)
    shorts = sum(1 for v in worst.values() if v[0] == 0)
    mn = min((v[0] for v in worst.values()), default=None)
    print(f"places {len(places)}, item pairs {len(worst)}, deep(>0.05) {deep}, shorts {shorts}, worst {mn}")
    for k, v in sorted(worst.items(), key=lambda kv: kv[1][0])[:a.list]:
        print(f"  {v[0]:.3f}/{v[1]:.2f} {k[0][0]}:{k[0][1]} — {k[1][0]}:{k[1][1]} at {v[2]}")


if __name__ == '__main__':
    main()
