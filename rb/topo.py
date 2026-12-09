# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""Topological routing on a triangulation (experiment 1).

A trace is a sequence of crossings of triangulation edges on a layer, from vertex to vertex
(pad centers, vias). On an edge only the order of traces matters (a key in (0, 1) along the edge),
not the coordinate: geometry is computed later. Inside a triangle a trace is a chord between points
on its boundary; chords of different nets must not cross.

Negotiation scheme (like PathFinder): chord crossings and edge overflow are allowed with a penalty;
after a pass, nets with conflicts are ripped up and rerouted with the grown penalty history.
"""
import heapq
import math
from collections import defaultdict

import numpy as np

from .mesh import OUTLINE, PAD, CENTER, SITE

CLR = 0.2


def _between(x, a, b):
    """x strictly inside the arc of the triangle boundary from a to b counterclockwise (coordinates mod 3)."""
    d = (b - a) % 3.0
    y = (x - a) % 3.0
    return 1e-12 < y < d - 1e-12


def _same(a, b):
    return abs((a - b + 1.5) % 3.0 - 1.5) < 1e-12


def chords_cross(p1, p2, q1, q2):
    if _same(p1, q1) or _same(p1, q2) or _same(p2, q1) or _same(p2, q2):
        return False
    return _between(q1, p1, p2) != _between(q2, p1, p2)


class Router:
    def __init__(self, mesh, d, via_cost=1.5, pour_discount=0.2, pour_via_factor=0.25):
        self.m = mesh
        self.d = d
        self.via_cost = via_cost
        self.layers = mesh.layers
        self.net_pads = defaultdict(list)
        for p in mesh.pads:
            self.net_pads[p.net].append(p)
        # pour nets (they have a zone): routed with tracks, but after the signals, and moving inside
        # their own zone is almost free: there the track merges with the polygon
        self.pour_nets = {z['net'] for z in d['zones'] if z['net']}
        routable = [n for n, ps in self.net_pads.items()
                    if n and not n.startswith('unconnected') and len(ps) >= 2]
        self.nets = (sorted([n for n in routable if n not in self.pour_nets], key=self._net_size) +
                     sorted([n for n in routable if n in self.pour_nets], key=self._net_size))
        self.pour_tris = self._pour_tris(d)
        self.pour_discount = pour_discount
        self.pour_via_cost = via_cost * pour_via_factor
        self.width, self.nclr, self.via_d = {}, {}, {}
        for n in self.nets:
            c = d['classes'][d['nets'][n]['class']]
            self.width[n] = c['track_width']
            self.via_d[n] = c['via_diameter']
            self.nclr[n] = 0.3 if n in ('+12V', '-12V') else c['clearance']
        # pour nets are narrowed to the narrowest class width: the main current flows through the polygon
        neck = min(c['track_width'] for c in d['classes'].values())
        for n in self.nets:
            if n in self.pour_nets:
                self.width[n] = min(self.width[n], neck)
        self.crossings = defaultdict(list)     # (L, e) -> [(key, net)]
        self.chords = defaultdict(list)        # (L, t) -> [(net, c1, c2)]
        self.vias = {}                         # vertex -> net
        self.paths = defaultdict(list)         # net -> [list of states]
        self.hist_t = defaultdict(float)
        self.hist_e = defaultdict(float)
        self.p_cross = 4.0
        self.p_over = 2.0
        self.elen = np.linalg.norm(mesh.xy[[a for a, _ in mesh.edges]] - mesh.xy[[b for _, b in mesh.edges]], axis=1)

    def _pour_tris(self, d):
        """(net, layer) -> set of triangles whose center lies inside this net's zone on the layer."""
        from shapely.geometry import Polygon, Point
        from shapely.prepared import prep
        cent = self.m.xy[self.m.tris].mean(axis=1)
        out = defaultdict(set)
        for z in d['zones']:
            if not z['net']:
                continue
            for poly in z['poly']:
                pg = prep(Polygon(poly[0], poly[1:]))
                ins = {i for i, c in enumerate(cent) if pg.contains(Point(c))}
                for L in z['layers']:
                    out[(z['net'], L)] |= ins
        return out

    def _net_size(self, n):
        pts = np.array([self.m.xy[p.center] for p in self.net_pads[n]])
        return float(np.ptp(pts[:, 0]) + np.ptp(pts[:, 1]))

    # ---- triangle boundary geometry
    def coord_edge(self, t, e, key):
        i = int(np.where(self.m.tri_edges[t] == e)[0][0])
        a = self.m.tris[t][i]
        return i + (key if a == self.m.edges[e][0] else 1.0 - key)

    def coord_vert(self, t, v):
        return float(int(np.where(self.m.tris[t] == v)[0][0]))

    def coord(self, t, s):
        return self.coord_vert(t, s[2]) if s[0] in 'vV' else self.coord_edge(t, s[2], s[3])

    def pos(self, s):
        if s[0] in 'vV':
            return self.m.xy[s[2]]
        a, b = self.m.edges[s[2]]
        return self.m.xy[a] * (1 - s[3]) + self.m.xy[b] * s[3]

    # ---- rules
    def blocked(self, t, L, net):
        p = self.m.tri_pad[t]
        if p < 0:
            return False
        pad = self.m.pads[p]
        return L in pad.layers and pad.net != net

    def in_pad(self, t, L):
        p = self.m.tri_pad[t]
        return p >= 0 and L in self.m.pads[p].layers

    def usable(self, v, L, net):
        k = self.m.kind[v]
        if k == CENTER:
            pad = self.m.pads[self.m.owner[v]]
            return pad.net == net and L in pad.layers
        if k == SITE:
            return self.vias.get(v, net) == net
        return False

    def vclr(self, v, L):
        k = self.m.kind[v]
        if k == OUTLINE:
            return self.m.edge_clearance
        if k == PAD:
            pad = self.m.pads[self.m.owner[v]]
            return pad.clearance if L in pad.layers else 0.0
        if k == SITE and v in self.vias:
            return self.via_d[self.vias[v]] / 2 + CLR
        return 0.0

    def overflow(self, L, e, extra_net=None):
        """How much the traces overflow the edge (mm), including the net being added."""
        ws = {}
        for _, n in self.crossings[(L, e)]:
            ws[n] = self.width[n]
        if extra_net is not None:
            ws[extra_net] = self.width[extra_net]
        if not ws:
            return 0.0
        a, b = self.m.edges[e]
        free = self.elen[e] - self.vclr(a, L) - self.vclr(b, L)
        need = sum(ws.values()) + (len(ws) - 1) * CLR
        return max(0.0, need - free)

    def via_penalty(self, v, net):
        """Penalty for a via at site v: the via takes room from the traces on the edges around it."""
        if v in self.vias:
            return 0.0
        self.vias[v] = net
        pen = 0.0
        try:
            edges = {e for t in self.m.vert_tris[v] for e in self.m.tri_edges[t]
                     if v in self.m.edges[e]}
            for L in self.layers:
                for e in edges:
                    ts = self.m.edge_tris[e]
                    if any(self.in_pad(t, L) for t in ts):
                        continue
                    if any(n != net for _, n in self.crossings[(L, e)]):
                        over = self.overflow(L, e)
                        if over > 1e-9:
                            pen += self.p_over * (1 + self.hist_e[(L, e)]) * (1 + over / 0.5)
        finally:
            del self.vias[v]
        return pen

    def gaps(self, L, e):
        ks = sorted(k for k, _ in self.crossings[(L, e)])
        bounds = [0.0] + ks + [1.0]
        return [(bounds[i] + bounds[i + 1]) / 2 for i in range(len(bounds) - 1)]

    def crossing_cost(self, L, t, c1, c2, net):
        n = 0
        for (cn, a, b) in self.chords[(L, t)]:
            if cn != net and chords_cross(c1, c2, a, b):
                n += 1
        return n * self.p_cross * (1 + self.hist_t[(L, t)])

    # ---- search
    def neighbors(self, s, net):
        m = self.m
        L = s[1]
        if s[0] == 'v':
            # arrived at a vertex on a layer. At a via site, only change layer (passing straight through
            # on the same layer gives no order of traces around the vertex); own pin: continue anywhere.
            v = s[2]
            k = m.kind[v]
            if k == CENTER:
                yield ('V', L, v), None, 0.0
            for L2 in self.layers:
                if L2 == L:
                    continue
                if k == SITE:
                    yield ('V', L2, v), None, ((self.pour_via_cost if net in self.pour_nets else self.via_cost)
                                               + self.via_penalty(v, net))
                elif k == CENTER and L2 in m.pads[m.owner[v]].layers:
                    yield ('V', L2, v), None, 0.0
        elif s[0] == 'V':
            v = s[2]
            starts = [(t, self.coord_vert(t, v)) for t in m.vert_tris[v] if not self.blocked(t, L, net)]
            for t, c0 in starts:
                i = int(np.where(m.tris[t] == v)[0][0])
                # neighboring vertices along triangle edges
                for w in (m.tris[t][(i + 1) % 3], m.tris[t][(i + 2) % 3]):
                    if self.usable(w, L, net):
                        cw = self.coord_vert(t, w)
                        yield ('v', L, int(w)), t, self.crossing_cost(L, t, c0, cw, net)
                # opposite edge
                e = m.tri_edges[t][(i + 1) % 3]
                yield from self._cross(L, t, e, c0, net)
        else:
            _, L, e0, key0, t = s
            c0 = self.coord_edge(t, e0, key0)
            i0 = int(np.where(m.tri_edges[t] == e0)[0][0])
            w = m.tris[t][(i0 + 2) % 3]
            if self.usable(w, L, net):
                yield ('v', L, int(w)), t, self.crossing_cost(L, t, c0, self.coord_vert(t, w), net)
            for e in m.tri_edges[t]:
                if e != e0:
                    yield from self._cross(L, t, e, c0, net)

    def _cross(self, L, t, e, c0, net):
        t2 = self.m.other_tri(e, t)
        if t2 < 0 or self.blocked(t2, L, net):
            return
        skip_cap = self.in_pad(t, L) or self.in_pad(t2, L)
        over = 0.0 if skip_cap else self.overflow(L, e, net)
        pen_over = (self.p_over * (1 + self.hist_e[(L, e)]) * (1 + over / 0.5)) if over > 0 else 0.0
        for key in self.gaps(L, e):
            c1 = self.coord_edge(t, e, key)
            yield ('e', L, int(e), key, int(t2)), t, pen_over + self.crossing_cost(L, t, c0, c1, net)

    def route_connection(self, net, sources, targets, limit=400000):
        tpts = np.array([self.m.xy[v] for (_, _, v) in targets])

        hk = self.pour_discount if net in self.pour_nets else 1.0   # so the heuristic does not overestimate

        def h(s):
            return hk * float(np.min(np.linalg.norm(tpts - self.pos(s), axis=1)))

        g = {}
        parent = {}
        heap = []
        for s in sources:
            g[s] = 0.0
            parent[s] = None
            heapq.heappush(heap, (h(s), 0.0, s))
        tset = set(targets)
        n = 0
        while heap:
            f, gs, s = heapq.heappop(heap)
            if gs > g.get(s, math.inf) + 1e-12:
                continue
            if s in tset:
                path = [(s, None)]
                while parent[path[-1][0]] is not None:
                    prev, t = parent[path[-1][0]]
                    path.append((prev, t))
                path.reverse()
                return path, gs
            n += 1
            if n > limit:
                break
            p0 = self.pos(s)
            pt = self.pour_tris.get((net, s[1])) if net in self.pour_nets else None
            for s2, t, pen in self.neighbors(s, net):
                step = float(np.linalg.norm(self.pos(s2) - p0))
                if pt and t is not None and t in pt:
                    step *= self.pour_discount
                cost = gs + step + pen
                if cost < g.get(s2, math.inf) - 1e-12:
                    g[s2] = cost
                    parent[s2] = (s, t)
                    heapq.heappush(heap, (cost + h(s2), cost, s2))
        return None, math.inf

    def commit(self, net, path):
        """path: [(state, triangle to the next state)]."""
        states = [s for s, _ in path]
        for s in states:
            if s[0] == 'e':
                self.crossings[(s[1], s[2])].append((s[3], net))
        for (s0, t), (s1, _) in zip(path, path[1:]):
            if t is None:
                if self.m.kind[s0[2]] == SITE:
                    self.vias[s0[2]] = net
                continue
            self.chords[(s0[1], t)].append((net, self.coord(t, s0), self.coord(t, s1)))
        self.paths[net].append(states)

    def ripup(self, net):
        for k in list(self.crossings):
            self.crossings[k] = [c for c in self.crossings[k] if c[1] != net]
        for k in list(self.chords):
            self.chords[k] = [c for c in self.chords[k] if c[0] != net]
        for v in [v for v, n in self.vias.items() if n == net]:
            del self.vias[v]
        self.paths[net] = []

    def route_net(self, net):
        pads = list(self.net_pads[net])
        # start from the pad closest to the net's center of mass
        ctr = np.mean([self.m.xy[p.center] for p in pads], axis=0)
        pads.sort(key=lambda p: np.linalg.norm(self.m.xy[p.center] - ctr))
        tree = {pads[0].center}
        left = {p.center: p for p in pads[1:]}
        ok = True
        while left:
            sources = []
            for v in tree:
                ls = self.m.pads[self.m.owner[v]].layers if self.m.kind[v] == CENTER else self.layers
                sources += [('V', L, v) for L in ls]
            targets = [('v', L, v) for v, p in left.items() for L in p.layers]
            path, cost = self.route_connection(net, sources, targets)
            if path is None:
                ok = False
                break
            self.commit(net, path)
            for s, _ in path:
                if s[0] in 'vV':
                    tree.add(s[2])
                    left.pop(s[2], None)
        return ok

    # ---- conflicts
    def conflicts(self):
        bad_t, bad_e, nets = [], [], set()
        for (L, t), cs in self.chords.items():
            for i in range(len(cs)):
                for j in range(i + 1, len(cs)):
                    if cs[i][0] != cs[j][0] and chords_cross(cs[i][1], cs[i][2], cs[j][1], cs[j][2]):
                        bad_t.append((L, t))
                        nets.update((cs[i][0], cs[j][0]))
        for (L, e), cs in self.crossings.items():
            if cs and not (self.in_pad(self.m.edge_tris[e][0], L) or
                           (len(self.m.edge_tris[e]) > 1 and self.in_pad(self.m.edge_tris[e][1], L))):
                if self.overflow(L, e) > 1e-9:
                    bad_e.append((L, e))
                    nets.update(n for _, n in cs)
        return bad_t, bad_e, nets

    def run(self, iters=30, log=print):
        """Phase 1: signals until convergence. Phase 2: pour nets in the leftover space: signals are not ripped up,
        negotiation runs only among the pour nets."""
        signals = [n for n in self.nets if n not in self.pour_nets]
        pours = [n for n in self.nets if n in self.pour_nets]
        failed = set()
        for phase, nets in (('signals', signals), ('pour', pours), ('all', self.nets)):
            if not nets:
                continue
            if phase == 'all' and not self.conflicts()[2] and not failed:
                break
            self.p_cross, self.p_over = 4.0, 2.0
            todo = list(nets) if phase != 'all' else [n for n in nets if n in self.conflicts()[2] or n in failed]
            for it in range(iters):
                for n in todo:
                    self.ripup(n)
                    if not self.route_net(n):
                        failed.add(n)
                    else:
                        failed.discard(n)
                bad_t, bad_e, bad = self.conflicts()
                log(f'{phase} iter {it}: crossings {len(bad_t)}, overflow edges {len(bad_e)}, '
                    f'nets in conflict {len(bad)}, failed {len(failed)}, vias {len(self.vias)}, '
                    f'length {self.total_length():.0f} mm')
                todo = [n for n in nets if n in bad or n in failed]
                if not todo:
                    break
                for k in bad_t:
                    self.hist_t[k] += 1
                for k in bad_e:
                    self.hist_e[k] += 1
                self.p_cross *= 1.2
                self.p_over *= 1.2
        return failed

    def total_length(self):
        tot = 0.0
        for paths in self.paths.values():
            for st in paths:
                for a, b in zip(st, st[1:]):
                    tot += float(np.linalg.norm(self.pos(a) - self.pos(b)))
        return tot

    # ---- sketch: traces spread evenly over the free part of edges
    def sketch(self):
        place = {}
        for (L, e), cs in self.crossings.items():
            if not cs:
                continue
            a, b = self.m.edges[e]
            A, B = self.m.xy[a], self.m.xy[b]
            ln = self.elen[e]
            ca, cb = self.vclr(a, L), self.vclr(b, L)
            free = ln - ca - cb
            order = sorted(cs)
            for i, (k, n) in enumerate(order):
                if free > 0:
                    u = (ca + (i + 0.5) / len(order) * free) / ln
                else:
                    u = (i + 0.5) / len(order)
                place[(L, e, k)] = A + (B - A) * u
        wires = []
        for net, paths in self.paths.items():
            for st in paths:
                seg = []
                for s in st:
                    p = self.m.xy[s[2]] if s[0] in 'vV' else place[(s[1], s[2], s[3])]
                    if seg and seg[-1][0] != s[1]:
                        wires.append((net, seg[-1][0], [q for _, q in seg]))
                        seg = [seg[-1]]
                        seg = [(s[1], seg[0][1])]
                    seg.append((s[1], p))
                if len(seg) > 1:
                    wires.append((net, seg[-1][0], [q for _, q in seg]))
        return wires
