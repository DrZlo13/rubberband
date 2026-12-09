#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""New part positions from `rb place` (placement.json) -> a copy of the board (KiCad Python).

    "$PY" kicad/apply_placement.py board.kicad_pcb placement.json out.kicad_pcb

Tracks and vias are removed (they belong to the old placement). Zones are not refilled (a pour after
removing tracks crashes KiCad 10 Python): DRC with --refill-zones refills them itself.
.kicad_pro/.kicad_dru are copied next to the copy.
"""
import json
import os
import shutil
import sys

import pcbnew


def main(src, placement, dst):
    for ext in ('.kicad_pro', '.kicad_dru'):
        s = os.path.splitext(src)[0] + ext
        if os.path.exists(s):
            shutil.copy(s, os.path.splitext(dst)[0] + ext)
    b = pcbnew.LoadBoard(src)
    pl = json.load(open(placement))
    by_ref = {f.GetReference(): f for f in b.GetFootprints()}
    for item in pl['footprints']:
        f = by_ref[item['ref']]
        # side: flip in place, as in rb (mirror in x), then position and orientation
        side = 'B' if f.GetLayer() == pcbnew.B_Cu else 'F'
        if item.get('side', side) != side:
            f.Flip(f.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        f.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(item['pos'][0]), pcbnew.FromMM(item['pos'][1])))
        f.SetOrientationDegrees(item['orientation'])
    for t in list(b.GetTracks()):
        b.Remove(t)
    pcbnew.SaveBoard(dst, b)
    print(f"{len(pl['footprints'])} footprints moved → {dst}")
    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    main(*sys.argv[1:4])
