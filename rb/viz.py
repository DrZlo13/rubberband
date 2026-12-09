# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""Board picture from export_board.py JSON: python -m rb.viz out/board.json out/board.png [--no-tracks]"""
import argparse
import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle

LAYER_COLOR = {'F.Cu': '#c83434', 'B.Cu': '#3a6fd8'}


def draw(d, ax, tracks=True):
    for o in d['outline']:
        for c in o:
            ax.add_patch(Polygon(c, closed=True, fill=False, ec='#d0b000', lw=1))
    for z in d['zones']:
        for o in z['poly']:
            ax.add_patch(Polygon(o[0], closed=True, fc=LAYER_COLOR[z['layers'][0]], alpha=0.05, ec='none'))
    for k in d['keepouts']:
        for o in k['poly']:
            ax.add_patch(Polygon(o[0], closed=True, fill=False, ec='#888', ls='--', lw=0.6))
    for p in d['pads']:
        for layer, shp in p['shapes'].items():
            for o in shp:
                col = '#b8860b' if p['drill'] else LAYER_COLOR[layer]
                ax.add_patch(Polygon(o[0], closed=True, fc=col, alpha=0.6 if p['drill'] else 0.45, ec='none'))
        if p['drill']:
            ax.add_patch(Circle(p['pos'], p['drill'] / 2, fc='black', ec='none'))
    if tracks:
        for t in d['tracks']:
            ax.plot([t['start'][0], t['end'][0]], [t['start'][1], t['end'][1]],
                    color=LAYER_COLOR[t['layer']], lw=max(t['width'], 0.2) * 2.2, solid_capstyle='round', alpha=0.8)
        for v in d['vias']:
            ax.add_patch(Circle(v['pos'], v['diameter'] / 2, fc='#999', ec='none'))
            ax.add_patch(Circle(v['pos'], v['drill'] / 2, fc='black', ec='none'))
    ax.set_aspect('equal')
    ax.invert_yaxis()
    ax.autoscale_view()
    ax.axis('off')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('json')
    ap.add_argument('png')
    ap.add_argument('--no-tracks', action='store_true')
    a = ap.parse_args()
    d = json.load(open(a.json))
    fig, ax = plt.subplots(figsize=(5, 16))
    draw(d, ax, not a.no_tracks)
    fig.savefig(a.png, dpi=150, bbox_inches='tight', facecolor='white')


if __name__ == '__main__':
    main()
