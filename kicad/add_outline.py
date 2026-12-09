#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""A copy of the board with a rectangular Edge.Cuts outline (KiCad Python), for boards without an outline
(the Cypress set). Size is W×H mm, centered on the bounding box of the footprints.

    "$PY" kicad/add_outline.py in.kicad_pcb out.kicad_pcb W H
"""
import os
import sys

import pcbnew


def main(src, dst, w, h):
    b = pcbnew.LoadBoard(src)
    xs, ys = [], []
    for f in b.GetFootprints():
        bb = f.GetBoundingBox(False)
        xs += [bb.GetLeft(), bb.GetRight()]
        ys += [bb.GetTop(), bb.GetBottom()]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    hw, hh = pcbnew.FromMM(w) / 2, pcbnew.FromMM(h) / 2
    r = pcbnew.PCB_SHAPE(b)
    r.SetShape(pcbnew.SHAPE_T_RECT)
    r.SetLayer(pcbnew.Edge_Cuts)
    r.SetWidth(pcbnew.FromMM(0.1))
    r.SetStart(pcbnew.VECTOR2I(int(cx - hw), int(cy - hh)))
    r.SetEnd(pcbnew.VECTOR2I(int(cx + hw), int(cy + hh)))
    b.Add(r)
    pcbnew.SaveBoard(dst, b)
    print(f'outline {w}×{h} mm at ({cx * 1e-6:.2f}, {cy * 1e-6:.2f}) → {dst}')
    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4]))
