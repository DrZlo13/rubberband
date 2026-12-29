# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""Our own exact clearance check of a routing (repeatable, and without the report truncation KiCad has):
copper of tracks, vias and pads of different nets on the same layer closer than the clearance, and
routed copper (tracks, vias) closer to the board edge than the edge clearance or outside the board
(cutouts and inner outlines included), and routed copper inside keepout areas that bar it.

    python tools/clearance.py board.json route.json [--list N]

Places are net pairs (as in the kicad/drc_route.sh summary). The clearance of a pair of items follows the board rules
(tables `b['clr']`, computed by kicad/dru.py from .kicad_dru and the classes: the same as the router sees).
"""
import argparse
import json
import math
import os
import sys
from collections import defaultdict

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'kicad'))
from dru import lookup  # noqa: E402

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import nearest_points, unary_union
from shapely.strtree import STRtree

# maximum arc error in KiCad polygons (default m_MaxError), mm
# KiCad's DRC tolerance (BOARD_DESIGN_SETTINGS::GetDRCEpsilon, 500 nm in KiCad 10): shortfalls below it pass, mm
DRC_EPS = 0.0005


def axis(t, sag=1e-6):
    """Axis of a track: its points, with the chords under each of its `arcs` replaced by points on the arc
    (chords bulging less than `sag` from it)."""
    pts = t['pts']
    arcs = {a['from']: a for a in t.get('arcs', [])}
    out = [pts[0]]
    k = 0
    while k < len(pts) - 1:
        a = arcs.get(k)
        if not a:
            out.append(pts[k + 1])
            k += 1
            continue
        (x0, y0), (xm, ym), (x1, y1) = a['start'], a['mid'], a['end']
        # circle through the three points
        d = 2 * (x0 * (ym - y1) + xm * (y1 - y0) + x1 * (y0 - ym))
        if abs(d) < 1e-15:
            out += [a['mid'], a['end']]
        else:
            q0, qm, q1 = x0 * x0 + y0 * y0, xm * xm + ym * ym, x1 * x1 + y1 * y1
            cx = (q0 * (ym - y1) + qm * (y1 - y0) + q1 * (y0 - ym)) / d
            cy = (q0 * (x1 - xm) + qm * (x0 - x1) + q1 * (xm - x0)) / d
            rad = math.hypot(x0 - cx, y0 - cy)
            a0 = math.atan2(y0 - cy, x0 - cx)
            turn = lambda p, q: (math.atan2(q[1] - cy, q[0] - cx) - math.atan2(p[1] - cy, p[0] - cx) + math.pi) % (2 * math.pi) - math.pi
            sw = turn(a['start'], a['mid']) + turn(a['mid'], a['end'])
            step = 2 * math.acos(max(0.0, 1 - sag / rad)) if rad > sag else math.pi
            n = max(1, math.ceil(abs(sw) / step))
            out += [[cx + rad * math.cos(a0 + sw * j / n), cy + rad * math.sin(a0 + sw * j / n)] for j in range(1, n)]
            out.append(a['end'])
        k = a['to']
    return out


def check(b, r):
    """Violations of a routing: (worst per item pair {key: (distance, need, point, layer)}, edge
    {net: (distance, point)}, edge clearance, keepout {(net, area): point}, hole {(net, ref): (distance to
    the wall, point)})."""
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

    hc = b.get('rules', {}).get('hole_clearance', 0.0) or 0.0

    def hole_of(x):
        """Clearance from a via's ring that keeps the hole clearance from its own hole (the tables know the hole of
        the class's via; a smaller one has a thinner ring)."""
        return hc + x[5] / 2 - x[3] if x[4] == 'via' else 0.0

    # (layer, net, geometry, radius, kind, pad index or via drill): a track or via is an axis and half-width
    # (exact distance: between axes minus radii), a pad is a polygon
    items = []
    for t in r['tracks']:
        g = LineString(axis(t)) if len(t['pts']) > 1 else Point(t['pts'][0])
        items.append((t['layer'], t['net'], g, t['width'] / 2, 'track', -1))
    for v in r['vias']:
        for l in layers:
            items.append((l, v['net'], Point(v['pos']), v['diameter'] / 2, 'via', v['drill']))
    for pi, p in enumerate(b['pads']):
        for l, polys in p['shapes'].items():
            for poly in polys:
                # the contour holds the copper (arcs exported by chords outside them)
                items.append((l, p['net'], Polygon(poly[0], poly[1:]), 0, 'pad', pi))
    geoms = [it[2].buffer(it[3], quad_segs=4) if it[3] else it[2] for it in items]

    # search window: the largest clearance in the tables (a fixed window misses larger rules)
    def floats(x):
        if isinstance(x, dict):
            for v in x.values():
                yield from floats(v)
        elif isinstance(x, (list, tuple)):
            for v in x:
                yield from floats(v)
        elif isinstance(x, (int, float)) and not isinstance(x, bool):
            yield float(x)
    window = max([0.0, *floats(c['ww']), *floats(c['pw']), hc]) + 0.01
    tree = STRtree(geoms)
    worst = {}
    for i, (l, n, g, ri, k, _) in enumerate(items):
        if k == 'pad':
            continue  # pads are not checked against each other: that is the board, not the routing
        for j in tree.query(geoms[i].buffer(window)):
            j = int(j)
            if j == i:
                continue
            l2, n2, g2, rj, k2, _ = items[j]
            if l2 != l or n2 == n or (k2 != 'pad' and j < i):
                continue
            need = max(need_of(items[i], items[j]), hole_of(items[i]), hole_of(items[j]))
            d = max(g.distance(g2) - ri - rj, 0.0)
            if d < need - DRC_EPS:
                key = tuple(sorted([(n, k), (n2, k2)]))
                if key not in worst or d < worst[key][0]:
                    p = nearest_points(g, g2)[0]
                    worst[key] = (d, need, (round(p.x, 3), round(p.y, 3)), l)
    # board edge: routed copper (pads are the board's) closer to the edge than edge_clearance or outside
    ec = b.get('rules', {}).get('edge_clearance', 0.0) or 0.0
    area = unary_union([Polygon(poly[0], poly[1:]) for poly in b['outline']])
    edge_line = area.boundary
    edge = {}
    for l, n, g, ri, k, _ in items:
        if k == 'pad':
            continue
        d = g.distance(edge_line) - ri
        if not area.contains(g):
            d = min(d, 0.0)
        if d < ec - DRC_EPS and (n not in edge or d < edge[n][0]):
            p = nearest_points(g, edge_line)[0]
            edge[n] = (d, (round(p.x, 3), round(p.y, 3)))
    # keepout areas: a track (no_tracks) or via (no_vias) on a layer of the area overlapping it, but for the
    # area's own net (a pad's solder mask opening with no copper under it bars only other nets)
    keep = {}
    for ko in b.get('keepouts', []):
        bar = {'track': ko.get('no_tracks'), 'via': ko.get('no_vias')}
        area_k = unary_union([Polygon(poly[0], poly[1:]) for poly in ko['poly']])
        for i, (l, n, g, ri, k, _) in enumerate(items):
            if k == 'pad' or not bar[k] or l not in ko['layers'] or (n, ko['name']) in keep or n is not None and n == ko.get('net'):
                continue
            x = geoms[i].intersection(area_k)
            if x.area > 1e-6:
                p = x.representative_point()
                keep[(n, ko['name'])] = (round(p.x, 3), round(p.y, 3))
    # holes where the pad has no copper (a mounting hole, an unflashed layer): routed copper of another net
    # closer to the hole's wall than hole_clearance, or than the pad's own clearance where that is larger
    holes = {}
    for j, p in enumerate(b['pads']):
        if not p.get('drill'):
            continue
        # the pad's own clearance on that layer
        pc = {L: max(max([row[0], *row[1].values()]) for t in c['pw'][L].values() for row in [t[j]]) for L in c['pw']}
        hole = Point(p['pos'])
        for i, (l, n, g, ri, k, _) in enumerate(items):
            if k == 'pad' or l in p['shapes'] or (p['net'] and n == p['net']):
                continue
            d = g.distance(hole) - ri - p['drill'] / 2
            key = (n, p['ref'])
            if d < max(hc, pc[tab(l)]) - DRC_EPS and (key not in holes or d < holes[key][0]):
                q = nearest_points(g, hole)[0]
                holes[key] = (d, (round(q.x, 3), round(q.y, 3)))
    return worst, edge, ec, keep, holes


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('board')
    ap.add_argument('route')
    ap.add_argument('--list', type=int, default=0)
    a = ap.parse_args()
    worst, edge, ec, keep, holes = check(json.load(open(a.board)), json.load(open(a.route)))
    places = {tuple(sorted([k[0][0], k[1][0]])) for k in worst}
    deep = sum(1 for v in worst.values() if v[0] < v[1] - 0.05 or v[0] == 0)  # a short is deep at any rule
    shorts = sum(1 for v in worst.values() if v[0] == 0)
    mn = min((v[0] for v in worst.values()), default=None)
    edge_deep = sum(1 for v in edge.values() if v[0] < ec - 0.05)
    print(f"places {len(places)}, item pairs {len(worst)}, deep(>0.05) {deep}, shorts {shorts}, worst {mn}, "
          f"edge {len(edge)}, edge deep {edge_deep}, keepout {len(keep)}, hole {len(holes)}")
    for k, v in sorted(worst.items(), key=lambda kv: kv[1][0])[:a.list]:
        print(f"  {v[0]:.3f}/{v[1]:.2f} {k[0][0]}:{k[0][1]} — {k[1][0]}:{k[1][1]} at {v[2]}")
    for n, v in sorted(edge.items(), key=lambda kv: kv[1][0])[:a.list]:
        print(f"  {v[0]:.3f}/{ec:.2f} {n} — board edge at {v[1]}")
    for (n, name), p in sorted(keep.items())[:a.list]:
        print(f"  {n} — keepout {name!r} at {p}")
    for (n, ref), v in sorted(holes.items(), key=lambda kv: kv[1][0])[:a.list]:
        print(f"  {v[0]:.3f} {n} — hole of {ref} at {v[1]}")


if __name__ == '__main__':
    main()
