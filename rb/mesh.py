# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""Board triangulation shared by all copper layers.

Vertices: pad corners, pad centers (pins), outline corners and a grid of via sites.
Pad and outline edges are triangulation constraints. A triangle inside a pad on its layer
belongs to the pad: only the pad's own net may enter it.
"""
import math
from dataclasses import dataclass, field

import numpy as np
import shapely
import triangle
from shapely.geometry import Polygon, Point
from shapely.strtree import STRtree

# vertex kinds
OUTLINE, PAD, CENTER, SITE = 'outline', 'pad', 'center', 'site'


@dataclass
class Pad:
    id: int
    ref: str
    num: str
    net: str
    layers: list
    poly: Polygon
    center: int = -1          # pin vertex
    clearance: float = 0.2


@dataclass
class Mesh:
    xy: np.ndarray            # (N, 2)
    kind: list                # vertex kind
    owner: list               # pad of the vertex (PAD/CENTER) or -1
    tris: np.ndarray          # (T, 3), counterclockwise in board coordinates
    tri_pad: list             # pad containing the triangle, or -1
    edges: list               # (a, b), a < b
    edge_tris: list           # [t1, t2] or [t1]
    tri_edges: np.ndarray     # (T, 3): edge i connects tris[t][i] and tris[t][(i+1)%3]
    vert_tris: list           # triangles around the vertex
    pads: list
    layers: list
    edge_clearance: float
    edge_id: dict = field(default_factory=dict)

    def other_tri(self, e, t):
        ts = self.edge_tris[e]
        if len(ts) < 2:
            return -1
        return ts[1] if ts[0] == t else ts[0]


def _simplify(poly, tol=0.04):
    p = poly.simplify(tol, preserve_topology=True)
    return p if p.is_valid and not p.is_empty else poly


def build(d, site_step=1.0, site_margin=0.55):
    layers = [l['name'] for l in d['layers']]
    xy, kind, owner, segs = [], [], [], []

    def add(p, k, o=-1):
        xy.append((float(p[0]), float(p[1])))
        kind.append(k)
        owner.append(o)
        return len(xy) - 1

    def ring(coords, k, o=-1):
        coords = list(coords)
        if coords[0] == coords[-1]:
            coords = coords[:-1]
        ids = [add(c, k, o) for c in coords]
        for i in range(len(ids)):
            segs.append((ids[i], ids[(i + 1) % len(ids)]))

    outline = Polygon(d['outline'][0][0])
    ring(outline.exterior.coords, OUTLINE)

    pot_refs = {r for r in {p['ref'] for p in d['pads']}
                if r.startswith('R') and sum(q['ref'] == r and q['drill'] > 0 for q in d['pads']) >= 3}
    pads = []
    for i, p in enumerate(d['pads']):
        shp = next(iter(p['shapes'].values()), None)
        if not shp:
            continue
        poly = _simplify(Polygon(shp[0][0]))
        clr = 0.3 if (p['ref'].startswith('XS') or p['ref'] in pot_refs) else 0.2
        pad = Pad(len(pads), p['ref'], p['num'], p['net'], list(p['shapes'].keys()), poly, clearance=clr)
        ring(poly.exterior.coords, PAD, pad.id)
        c = poly.representative_point() if not poly.contains(Point(p['pos'])) else Point(p['pos'])
        pad.center = add((c.x, c.y), CENTER, pad.id)
        pads.append(pad)

    # via sites: a grid, no closer than site_margin to pads and 0.8 mm to the edge
    allpads = shapely.union_all([p.poly for p in pads])
    keep = outline.buffer(-(d['rules']['edge_clearance'] + 0.4))
    x0, y0, x1, y1 = outline.bounds
    for x in np.arange(x0 + site_step / 2, x1, site_step):
        for y in np.arange(y0 + site_step / 2, y1, site_step):
            q = Point(x, y)
            if keep.contains(q) and q.distance(allpads) >= site_margin:
                add((x, y), SITE)

    tri = triangle.triangulate({'vertices': np.array(xy), 'segments': np.array(segs)}, 'p')
    V = tri['vertices']
    assert len(V) == len(xy), f'triangle added vertices: {len(V)} vs {len(xy)}'
    T = tri['triangles'].copy()
    P = np.array(xy)
    # counterclockwise in board axes (y down, but the sign matters to us only for consistency)
    for t in T:
        a, b, c = P[t]
        if (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) < 0:
            t[1], t[2] = t[2], t[1]
    # assign triangles to pads
    tree = STRtree([p.poly for p in pads])
    tri_pad = []
    for t in T:
        c = Point(P[t].mean(axis=0))
        hit = [int(i) for i in tree.query(c, predicate='within')]
        tri_pad.append(pads[hit[0]].id if hit else -1)

    edge_id, edges, edge_tris = {}, [], []
    tri_edges = np.zeros_like(T)
    vert_tris = [[] for _ in xy]
    for ti, t in enumerate(T):
        for i in range(3):
            a, b = int(t[i]), int(t[(i + 1) % 3])
            k = (min(a, b), max(a, b))
            if k not in edge_id:
                edge_id[k] = len(edges)
                edges.append(k)
                edge_tris.append([])
            e = edge_id[k]
            edge_tris[e].append(ti)
            tri_edges[ti, i] = e
            vert_tris[int(t[i])].append(ti)
    return Mesh(P, kind, owner, T, tri_pad, edges, edge_tris, tri_edges, vert_tris, pads, layers,
                d['rules']['edge_clearance'], edge_id)
