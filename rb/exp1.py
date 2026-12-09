# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""Experiment 1: topological routing of a board without GND. python -m rb.exp1 out/board.json out/exp1"""
import argparse
import json
import os
import time

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from shapely.geometry import LineString

from . import mesh as M
from .topo import Router
from .viz import draw, LAYER_COLOR


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('json')
    ap.add_argument('out')
    ap.add_argument('--iters', type=int, default=30)
    ap.add_argument('--site-step', type=float, default=1.0)
    ap.add_argument('--via-cost', type=float, default=4.0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    d = json.load(open(a.json))
    t0 = time.time()
    m = M.build(d, site_step=a.site_step)
    print(f'mesh: {len(m.xy)} vertices ({sum(k == M.SITE for k in m.kind)} via sites), '
          f'{len(m.tris)} triangles, {len(m.edges)} edges, {time.time() - t0:.1f} s')
    r = Router(m, d, via_cost=a.via_cost)
    print(f'nets to route: {len(r.nets)}')
    t0 = time.time()
    failed = r.run(a.iters)
    print(f'routing {time.time() - t0:.1f} s, failed: {sorted(failed)}')
    bad_t, bad_e, nets = r.conflicts()
    wires = r.sketch()
    geo = 0
    for i in range(len(wires)):
        for j in range(i + 1, len(wires)):
            if wires[i][0] != wires[j][0] and wires[i][1] == wires[j][1] and \
                    LineString(wires[i][2]).crosses(LineString(wires[j][2])):
                geo += 1
    print(f'sketch: geometric crossings {geo}, vias {len(r.vias)}, length {r.total_length():.0f} mm')

    d2 = dict(d, tracks=[], vias=[])
    for view in ('sketch', 'mesh'):
        fig, ax = plt.subplots(figsize=(6, 19))
        draw(d2, ax, tracks=False)
        if view == 'mesh':
            segs = [[m.xy[a_], m.xy[b_]] for a_, b_ in m.edges]
            ax.add_collection(LineCollection(segs, colors='#00000022', linewidths=0.3))
        for net, L, pts in wires:
            xs, ys = zip(*pts)
            ax.plot(xs, ys, color=LAYER_COLOR[L], lw=r.width[net] * 2.2, alpha=0.85, solid_capstyle='round')
        for v, n in r.vias.items():
            ax.add_patch(plt.Circle(m.xy[v], r.via_d[n] / 2, fc='#555', ec='none'))
        for (L, t) in bad_t:
            c = m.xy[m.tris[t]].mean(axis=0)
            ax.plot(*c, 'x', color='magenta', ms=6, mew=1.5)
        for (L, e) in bad_e:
            p, q = m.xy[m.edges[e][0]], m.xy[m.edges[e][1]]
            ax.plot([p[0], q[0]], [p[1], q[1]], color='orange', lw=2)
        ax.set_title(f'{len(r.nets)} nets, crossings {len(bad_t)}, overflow {len(bad_e)}, '
                     f'vias {len(r.vias)}, failed {len(failed)}', fontsize=8)
        ax.autoscale_view()
        fig.savefig(os.path.join(a.out, f'{view}.png'), dpi=170, bbox_inches='tight', facecolor='white')
        plt.close(fig)


if __name__ == '__main__':
    main()
