# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""Cypress global placement (bookshelf .gp.pl) -> targets for our footprints.

Bookshelf has the real names (R4054), the set's board has anonymized ones (COMP_…): the mapping
is recovered from the original (human) placement in the set's .pl: center = lower-left
corner + half the size (.nodes), in 0.1 mm, with an offset. The y axis is as in KiCad (pcb-util does not mirror).
The placement region (.scl) starts at (0, 0) -> the top-left corner of our outline.

    python rb/cypress_pl.py BENCH_DIR board.json result.gp.pl targets.json
"""
import glob
import json
import math
import sys


def read_pl(path):
    out = {}
    for line in open(path):
        s = line.split()
        if len(s) >= 5 and s[3] == ':' and not line.startswith(('UCLA', '#')):
            out[s[0]] = (float(s[1]), float(s[2]), s[4])
    return out


def read_nodes(path):
    out = {}
    for line in open(path):
        s = line.split()
        if len(s) >= 3 and not line.startswith(('UCLA', '#', 'Num')):
            try:
                out[s[0]] = (float(s[1]), float(s[2]))
            except ValueError:
                pass
    return out


def main(bench, board, gp, out):
    bs = glob.glob(f'{bench}/bookshelf/*')
    nodes = read_nodes([p for p in bs if p.endswith('.nodes')][0])
    human = read_pl([p for p in bs if p.endswith('.pl')][0])
    cyp = read_pl(gp)
    b = json.load(open(board))
    fps = {f['ref']: f for f in b['footprints']}
    npads = {f['ref']: len(f['pads']) for f in b['footprints']}
    ctr = lambda pl, n: ((pl[n][0] + nodes[n][0] / 2) / 10, (pl[n][1] + nodes[n][1] / 2) / 10)
    # pin count of a node comes from .nets
    pins = {n: 0 for n in nodes}
    for line in open([p for p in bs if p.endswith('.nets')][0]):
        s = line.split()
        if len(s) >= 2 and s[1] in ('I', 'O', 'B') and s[0] in pins:
            pins[s[0]] += 1

    def match(off):
        name, err, free = {}, [], set(fps)
        for n in sorted(nodes, key=lambda n: -nodes[n][0] * nodes[n][1]):
            c = ctr(human, n)
            p = (c[0] + off[0], c[1] + off[1])
            # same pin count, otherwise a penalty
            r = min(free, key=lambda r: math.dist(fps[r]['pos'], p) + (0 if npads[r] == pins[n] else 1000))
            name[n] = r
            err.append(math.dist(fps[r]['pos'], p))
            free.discard(r)
        return name, err

    # anchor pair: try large nodes and footprints with the same pin count
    best = None
    for big in sorted(nodes, key=lambda n: -nodes[n][0] * nodes[n][1])[:6]:
        hb = ctr(human, big)
        for ref in fps:
            if npads[ref] != pins[big]:
                continue
            off = (fps[ref]['pos'][0] - hb[0], fps[ref]['pos'][1] - hb[1])
            name, err = match(off)
            e = sorted(err)[len(err) // 2]
            if best is None or e < best[0]:
                best = (e, name, err, big, ref)
    _, name, err, big, ref = best
    worst = max(err)
    # check by nets: the parts of each bookshelf net under the mapping = the parts of the board net
    import collections
    fp_of = {pi: f['ref'] for f in b['footprints'] for pi in f['pads']}
    kn = collections.defaultdict(list)
    for pi, p in enumerate(b['pads']):
        if p['net']:
            kn[p['net']].append(fp_of[pi])
    knets = collections.Counter(tuple(sorted(v)) for v in kn.values() if len(v) > 1)
    bn, cur = [], None
    for line in open([p for p in bs if p.endswith('.nets')][0]):
        t = line.split()
        if line.startswith('NetDegree'):
            cur = []
            bn.append(cur)
        elif cur is not None and len(t) >= 2 and t[1] in ('I', 'O', 'B'):
            cur.append(name[t[0]])
    bnets = collections.Counter(tuple(sorted(v)) for v in bn if len(v) > 1)
    bad = sum((bnets - knets).values())
    o = b['outline'][0][0]
    x0, y0 = min(p[0] for p in o), min(p[1] for p in o)
    targets = {}
    for n, r in name.items():
        c = ctr(cyp, n)
        # rotation relative to the original: N 0, W 90, S 180, E 270 (sign is checked by HPWL)
        rot = {'N': 0, 'W': 90, 'S': 180, 'E': 270}.get(cyp[n][2].lstrip('F'), 0)
        targets[r] = [x0 + c[0], y0 + c[1], rot]
    json.dump(targets, open(out, 'w'), indent=1)
    rot = sorted({v[2] for v in cyp.values()})
    print(f'{len(targets)} parts, nets mismatched {bad} of {sum(bnets.values())}, name match worst {worst:.3f} mm (anchor {big}↔{ref}), orientations in gp.pl {rot}')


if __name__ == '__main__':
    main(*sys.argv[1:5])

