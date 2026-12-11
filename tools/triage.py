# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""Why each clearance violation of a routing happened, by the theory's cut test in the route JSON
(`unsafe_cuts`, `band_crossings`, written by the router):

  crossing      two bands of the sketch cross there: no geometry can separate them (the router left a
                crossing, or the sketch lost the topology);

  topology      an unsafe cut (with our additions) passes the place: the content does not fit, the
                router's topology is at fault;
  addition      the cut fits only with our additions (neck-down, shared copper of one net, own copper
                at the ends): the geometry of an addition is at fault;
  runaway       no unsafe cut, and a track there is far from its rubber band: the construction went
                off its class;
  construction  no unsafe cut: the theory says it fits, the construction did not make it fit.

    python tools/triage.py board.json route.json [--list N]
    python tools/triage.py --summary board.json route.json [board.json route.json ...]
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from clearance import check  # noqa: E402

# a cut explains a violation this close to it, mm
NEAR = 0.5
# a track this far from its band has run away, mm
RUNAWAY = 1.0
CLASSES = ('crossing', 'topology', 'addition', 'runaway', 'construction')


def seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    t = 0.0 if l2 < 1e-18 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2))
    return math.hypot(a[0] + t * dx - p[0], a[1] + t * dy - p[1])


def poly_dist(p, pts):
    if len(pts) == 1:
        return math.hypot(p[0] - pts[0][0], p[1] - pts[0][1])
    return min(seg_dist(p, a, b) for a, b in zip(pts, pts[1:]))


def classify(b, r):
    """[(class, deep, key, value)] for every violating item pair."""
    worst, _, _ = check(b, r)
    cuts = r.get('unsafe_cuts', [])
    xs = r.get('band_crossings', [])
    out = []
    for key, v in worst.items():
        d, need, pt, layer = v
        nets = {key[0][0], key[1][0]}
        deep = d == 0 or d < need - 0.05
        near = [c for c in cuts if c['layer'] == layer and seg_dist(pt, c['p'], c['q']) < NEAR and nets & set(c['nets'])]
        if any(x['layer'] == layer and math.dist(pt, x['p']) < NEAR and nets & set(x['nets']) for x in xs):
            cls = 'crossing'
        elif any(c['short_add'] > 1e-6 for c in near):
            cls = 'topology'
        elif any(c['short'] > 1e-6 for c in near):
            cls = 'addition'
        else:
            cls = 'construction'
            for net in nets:
                tr = [t for t in r['tracks'] if t['net'] == net and t['layer'] == layer and poly_dist(pt, t['pts']) < 0.3]
                rb = [t['pts'] for t in r['rubber'] if t['net'] == net and t['layer'] == layer]
                if tr and rb and min(poly_dist(pt, p) for p in rb) > RUNAWAY:
                    cls = 'runaway'
        out.append((cls, deep, key, v))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('files', nargs='+')
    ap.add_argument('--list', type=int, default=0)
    ap.add_argument('--summary', action='store_true')
    a = ap.parse_args()
    if len(a.files) % 2:
        sys.exit('pairs of board.json route.json')
    tot = {c: [0, 0] for c in CLASSES}
    for bf, rf in zip(a.files[::2], a.files[1::2]):
        res = classify(json.load(open(bf)), json.load(open(rf)))
        cnt = {c: [0, 0] for c in CLASSES}
        for cls, deep, _, _ in res:
            cnt[cls][0] += 1
            cnt[cls][1] += deep
        for c in CLASSES:
            tot[c][0] += cnt[c][0]
            tot[c][1] += cnt[c][1]
        name = os.path.basename(bf).removesuffix('.json')
        print(name, ' '.join(f"{c} {cnt[c][0]}/{cnt[c][1]}" for c in CLASSES))
        if not a.summary:
            for cls, deep, key, v in sorted(res, key=lambda x: x[3][0])[:a.list]:
                print(f"  {cls:12s} {v[0]:.3f}/{v[1]:.2f} {key[0][0]}:{key[0][1]} — {key[1][0]}:{key[1][1]} at {v[2]} {v[3]}")
    if len(a.files) > 2:
        print('TOTAL (pairs/deep)', ' '.join(f"{c} {tot[c][0]}/{tot[c][1]}" for c in CLASSES))


if __name__ == '__main__':
    main()
