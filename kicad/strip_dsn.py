#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""A copy of the board without tracks and vias -> Specctra DSN for third-party routers (KiCad Python).

    "$PY" kicad/strip_dsn.py board.kicad_pcb out/cmp/board_empty.kicad_pcb out/cmp/board.dsn
    "$PY" kicad/strip_dsn.py --import out/cmp/board_empty.kicad_pcb out/cmp/board.ses out/cmp/board_routed.kicad_pcb

.kicad_pro/.kicad_dru are copied next to the copy: net classes and rules come from them.
"""
import os
import shutil
import sys

import pcbnew


def copy_project(src, dst):
    for ext in ('.kicad_pro', '.kicad_dru'):
        s = os.path.splitext(src)[0] + ext
        if os.path.exists(s):
            shutil.copy(s, os.path.splitext(dst)[0] + ext)


def main():
    if sys.argv[1] == '--import':
        board, ses, out = sys.argv[2:5]
        b = pcbnew.LoadBoard(board)
        ok = pcbnew.ImportSpecctraSES(b, ses)
        filler = pcbnew.ZONE_FILLER(b)
        filler.Fill(b.Zones())
        copy_project(board, out)
        pcbnew.SaveBoard(out, b)
        print('import', ok, '→', out)
    else:
        src, dst, dsn = sys.argv[1:4]
        os.makedirs(os.path.dirname(os.path.abspath(dst)), exist_ok=True)
        copy_project(src, dst)
        b = pcbnew.LoadBoard(src)
        for t in list(b.GetTracks()):
            b.Remove(t)
        # a unique footprint name for each part: otherwise the export merges into one image parts
        # with identical geometry but different pin numbering (Cypress bottom parts),
        # and some of them get their pins swapped
        for f in b.GetFootprints():
            f.SetFPID(pcbnew.LIB_ID('rb', f.GetReference()))
        pcbnew.SaveBoard(dst, b)
        b = pcbnew.LoadBoard(dst)
        print('dsn', pcbnew.ExportSpecctraDSN(b, dsn), '→', dsn)
    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    main()
