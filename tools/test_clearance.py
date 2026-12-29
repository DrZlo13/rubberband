# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""Regression tests of tools/clearance.py on tiny synthetic boards.

    python tools/test_clearance.py
"""
import json
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))


def board(clr, outline, edge=0.5):
    """Two nets A and B, one layer, every clearance `clr`, no pads."""
    row = [[clr, {}] for _ in range(3)]
    return {
        'layers': [{'name': 'F.Cu'}],
        'outline': outline,
        'rules': {'edge_clearance': edge},
        'pads': [],
        'clr': {'nets': ['A', 'B'], 'ww': {'*': {'TT': row, 'TV': row, 'VV': row}}, 'pw': {'*': {'T': [], 'V': []}}},
    }


def check(b, tracks, vias=()):
    with tempfile.TemporaryDirectory() as d:
        bp, rp = os.path.join(d, 'b.json'), os.path.join(d, 'r.json')
        json.dump(b, open(bp, 'w'))
        json.dump({'tracks': tracks, 'vias': list(vias)}, open(rp, 'w'))
        out = subprocess.run([sys.executable, os.path.join(HERE, 'clearance.py'), bp, rp], capture_output=True, text=True, check=True).stdout
    f = out.split()
    return {'places': int(f[1].rstrip(',')), 'edge': int(f[f.index('edge') + 1].rstrip(',')),
            'keepout': int(f[f.index('keepout') + 1].rstrip(',')), 'hole': int(f[f.index('hole') + 1])}


def track(net, pts, w=0.2):
    return {'net': net, 'layer': 'F.Cu', 'width': w, 'pts': pts}


RECT = [[[[0, 0], [20, 0], [20, 10], [0, 10]]]]


def test_large_rule():
    # 0.75 mm of copper gap against a 1 mm rule: beyond a fixed 0.5 mm search window
    r = check(board(1.0, RECT), [track('A', [[2, 4], [18, 4]]), track('B', [[2, 4.95], [18, 4.95]])])
    assert r['places'] == 1, r


def test_rule_met():
    r = check(board(0.2, RECT), [track('A', [[2, 4], [18, 4]]), track('B', [[2, 5], [18, 5]])])
    assert r == {'places': 0, 'edge': 0, 'keepout': 0, 'hole': 0}, r


def test_arc():
    # one chord of A 1.3 mm from B, drawn as an arc bulging 1 mm toward it: 0.1 mm of gap against 0.2
    straight = track('A', [[6, 5], [14, 5]])
    arc = dict(straight, arcs=[{'from': 0, 'to': 1, 'start': [6, 5], 'mid': [10, 6], 'end': [14, 5]}])
    b = track('B', [[2, 6.3], [18, 6.3]])
    assert check(board(0.2, RECT), [straight, b])['places'] == 0
    assert check(board(0.2, RECT), [arc, b])['places'] == 1


def test_hole():
    # a mounting hole of 3 mm at (10, 5), hole clearance 0.25: a track of 0.2 mm 1.8 mm from its centre is
    # 0.2 mm from the wall, too close; 1.9 mm away it is 0.3 mm from it
    b = board(0.2, RECT)
    b['rules']['hole_clearance'] = 0.25
    b['pads'] = [{'ref': 'H1', 'net': '', 'pos': [10, 5], 'shapes': {}, 'drill': 3.0}]
    b['clr']['pw']['*'] = {'T': [[0.2, {}]], 'V': [[0.2, {}]]}
    near = check(b, [track('A', [[2, 6.8], [18, 6.8]])])
    far = check(b, [track('A', [[2, 6.9], [18, 6.9]])])
    assert near['hole'] == 1 and far['hole'] == 0, (near, far)


def test_cutout():
    # a track straight through an inner cutout (8..12, 3..7)
    hole = [[8, 3], [12, 3], [12, 7], [8, 7]]
    r = check(board(0.2, [[RECT[0][0], hole]]), [track('A', [[2, 5], [18, 5]])])
    assert r['edge'] == 1, r


def test_edge():
    r = check(board(0.2, RECT, edge=0.5), [track('A', [[2, 0.4], [18, 0.4]])])
    assert r['edge'] == 1, r


def test_keepout():
    # keepout (8..12, 3..7) on F.Cu barring tracks only: a track through it counts, a via in it does
    # not, a track along its side does not
    b = board(0.2, RECT)
    b['keepouts'] = [{'name': 'K', 'layers': ['F.Cu'], 'poly': [[[[8, 3], [12, 3], [12, 7], [8, 7]]]],
                      'no_tracks': True, 'no_vias': False, 'no_pour': True}]
    assert check(b, [track('A', [[2, 5], [18, 5]])])['keepout'] == 1
    assert check(b, [track('A', [[2, 2.9], [18, 2.9]])])['keepout'] == 0
    assert check(b, [], [{'net': 'A', 'pos': [10, 5], 'diameter': 0.6, 'drill': 0.3}])['keepout'] == 0
    b['keepouts'][0]['no_vias'] = True
    assert check(b, [], [{'net': 'A', 'pos': [10, 5], 'diameter': 0.6, 'drill': 0.3}])['keepout'] == 1


def test_hole_of_a_small_via():
    # 0.2 mm off the ring as asked, but only 0.25 off the hole's wall where the board asks for 0.3
    b = board(0.2, RECT)
    b['rules']['hole_clearance'] = 0.3
    t, via = [track('A', [[2, 5], [18, 5]])], {'net': 'B', 'pos': [10, 5.5], 'diameter': 0.4, 'drill': 0.3}
    assert check(b, t, [via])['places'] == 1
    assert check(b, t, [dict(via, drill=0.2)])['places'] == 0


if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for t in tests:
        t()
        print('ok', t.__name__)
