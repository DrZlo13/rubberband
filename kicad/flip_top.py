#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""A copy of the board with all bottom footprints flipped to the top (in place), tracks removed.
For comparison with "everything on top" placements (Cypress).

    "$PY" kicad/flip_top.py in.kicad_pcb out.kicad_pcb
"""
import os
import sys

import pcbnew


def main(src, dst):
    b = pcbnew.LoadBoard(src)
    n = 0
    for f in b.GetFootprints():
        if f.GetLayer() == pcbnew.B_Cu:
            try:
                f.Flip(f.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
            except (AttributeError, TypeError):
                f.Flip(f.GetPosition(), False)
            n += 1
    for t in list(b.GetTracks()):
        b.Remove(t)
    pcbnew.SaveBoard(dst, b)
    print(f'flipped {n} footprints → {dst}')
    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
