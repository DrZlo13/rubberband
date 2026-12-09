# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""Picture and check of a sketch from `rb route`: python -m rb.show board.json route.json out.png [--mesh]

Check: traces of different nets on the same layer must not intersect geometrically.
"""
import argparse
import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from shapely.geometry import LineString
from shapely.strtree import STRtree

from .viz import draw, LAYER_COLOR


def crossings(wires):
    lines = [LineString(w['pts']) for w in wires]
    tree = STRtree(lines)
    n = 0
    for i, li in enumerate(lines):
        for j in tree.query(li):
            j = int(j)
            if j > i and wires[i]['net'] != wires[j]['net'] and wires[i]['layer'] == wires[j]['layer'] \
                    and li.crosses(lines[j]):
                n += 1
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('board')
    ap.add_argument('route')
    ap.add_argument('png')
    ap.add_argument('--mesh', action='store_true')
    ap.add_argument('--rubber', action='store_true', help='rubber threads instead of the sketch')
    ap.add_argument('--tracks', action='store_true', help='tracks with width instead of the sketch')
    a = ap.parse_args()
    d = json.load(open(a.board))
    r = json.load(open(a.route))
    st = r['stats']
    if a.rubber:
        r['wires'] = r['rubber']
    if a.tracks:
        r['wires'] = r['tracks']
    geo = crossings(r['wires'])
    print(f"sketch geometric crossings: {geo}")
    fig, ax = plt.subplots(figsize=(6, 19))
    draw(dict(d, tracks=[], vias=[]), ax, tracks=False)
    if a.mesh:
        ax.add_collection(LineCollection(r['mesh_edges'], colors='#00000022', linewidths=0.3))
    for w in r['wires']:
        xs, ys = zip(*w['pts'])
        ax.plot(xs, ys, color=LAYER_COLOR[w['layer']], lw=w['width'] * 2.2, alpha=0.85, solid_capstyle='round')
    for v in r['vias']:
        ax.add_patch(plt.Circle(v['pos'], v['diameter'] / 2, fc='#555', ec='none'))
    for t in r['bad_tris']:
        ax.plot(*t['pos'], 'x', color='magenta', ms=6, mew=1.5)
    for e in r['bad_edges']:
        ax.plot([e['a'][0], e['b'][0]], [e['a'][1], e['b'][1]], color='orange', lw=2)
    ax.set_title(f"{st['nets']} nets, {st['seconds']:.1f} s, crossings {st['crossings']}, overflow {st['overflow']}, "
                 f"vias {st['vias'] - st['pour_vias']}+{st['pour_vias']}, geo crossings {geo}", fontsize=8)
    ax.autoscale_view()
    fig.savefig(a.png, dpi=170, bbox_inches='tight', facecolor='white')


if __name__ == '__main__':
    main()
