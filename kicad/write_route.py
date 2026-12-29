#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""Tracks and vias from `rb route` into a copy of the board (KiCad Python).

    "$PY" kicad/write_route.py board.kicad_pcb route.json out.kicad_pcb [board.json]

Takes `tracks` (tracks with width; their `arcs` are written as arcs, the chords under them dropped); old tracks, vias and teardrops are removed, zones are refilled. Via drill comes from
the route (`drill`), else the net class (from board.json: in KiCad 10 the board settings are not accessible from Python). .kicad_pro/.kicad_dru
are copied alongside; with board.json its rules (intent included) are the .kicad_dru.
"""
import json
import os
import shutil
import sys

import pcbnew


def main():
    src, route, out = sys.argv[1:4]
    r = json.load(open(route))
    bj = json.load(open(sys.argv[4])) if len(sys.argv) > 4 else None
    b = pcbnew.LoadBoard(src)
    # the teardrops joined the old tracks to their pads and vias: gone with them. All found before any is removed:
    # after a removal KiCad 10's Python gives the zones without their type
    for x in list(b.GetTracks()) + [z for z in b.Zones() if z.IsTeardropArea()]:
        b.Remove(x)
    # to nm, rounded: pcbnew.FromMM truncates (0.1524 mm → 152399 nm, under a 0.1524 mm minimum)
    def mm(x):
        return int(round(x * 1e6))

    def v2(p):
        return pcbnew.VECTOR2I(mm(p[0]), mm(p[1]))

    def net(name):
        # GetNetsByName is broken in KiCad 10 (swig): look up by name
        return b.FindNet(name)

    ns = na = 0
    for t in r['tracks']:
        lid = b.GetLayerID(t['layer'])
        n = net(t['net'])
        pts = t['pts']
        arcs = {a['from']: a for a in t.get('arcs', [])}
        k = 0
        while k < len(pts) - 1:
            a = arcs.get(k)
            if a:
                s = pcbnew.PCB_ARC(b)
                s.SetStart(v2(a['start']))
                s.SetMid(v2(a['mid']))
                s.SetEnd(v2(a['end']))
                k = a['to']
                na += 1
            else:
                s = pcbnew.PCB_TRACK(b)
                s.SetStart(v2(pts[k]))
                s.SetEnd(v2(pts[k + 1]))
                k += 1
                ns += 1
            s.SetWidth(mm(t['width']))
            s.SetLayer(lid)
            if n:
                s.SetNet(n)
            b.Add(s)
    for v in r['vias']:
        n = net(v['net'])
        via = pcbnew.PCB_VIA(b)
        via.SetPosition(pcbnew.VECTOR2I(mm(v['pos'][0]), mm(v['pos'][1])))
        via.SetWidth(mm(v['diameter']))
        # the router's (a via where its class's does not fit is the board's smallest), else the net class's
        drill = v.get('drill')
        if not drill and bj and v['net'] in bj['nets']:
            drill = bj['classes'][bj['nets'][v['net']]['class']]['via_drill']
        elif not drill:
            try:
                drill = n.GetNetClass().GetViaDrill() * 1e-6 if n else None
            except Exception:
                drill = None
        via.SetDrill(mm(drill or 0.3))
        via.SetLayerPair(b.GetLayerID('F.Cu'), b.GetLayerID('B.Cu'))
        if n:
            via.SetNet(n)
        b.Add(via)
    # the pours are left as they were: refill them in KiCad (`kicad-cli pcb drc --refill-zones` does; the
    # filler crashes in KiCad 10's Python without its application)
    for ext in ('.kicad_pro', '.kicad_dru'):
        s = os.path.splitext(src)[0] + ext
        if os.path.exists(s):
            shutil.copy(s, os.path.splitext(out)[0] + ext)
    # the rules routed by (the board's own and the intent appended on export) are the ones checked
    if bj and bj.get('dru'):
        open(os.path.splitext(out)[0] + '.kicad_dru', 'w').write(bj['dru'])
    pcbnew.SaveBoard(out, b)
    print('tracks', ns, 'arcs', na, 'vias', len(r['vias']), '→', out)
    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    main()
