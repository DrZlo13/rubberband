# rubberband

A topological PCB autorouter for KiCad.

Topology is solved first: which side of which obstacles each trace passes (PathFinder-style
negotiation on a triangulation of the board, with edge capacities and Leiserson–Maley critical cuts).
Geometry is then built from it: the shortest "rubber thread" in its topological class, inflated to
track width and clearances (channels after Gao et al.). There is also a part placer that scores
candidates by a full topological routing.

Status: research prototype. 2 layers, through vias, net classes and `.kicad_dru` rules, neck-down
at pins, pours.

## Build

    cargo build --release        # ./target/release/rb

KiCad I/O is done by the scripts in `kicad/`, run with KiCad's Python (needs `pcbnew`); the
clearance check is `tools/clearance.py` (Python 3.12, `shapely`).

    PY=/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3

## Routing a board

    "$PY" kicad/export_board.py board.kicad_pcb out/board.json        # board → JSON (with clearance tables)
    ./target/release/rb route out/board.json out/route.json           # routing
                                      # (--race 6: six variants at once, the best kept; ~2% fewer vias)
                                      # (--via-in-pad: vias inside surface pads that hold them whole; have
                                      # the board made with filled and capped vias, IPC-4761 type VII)
    python tools/clearance.py out/board.json out/route.json --list 10 # our own clearance check
    kicad/drc_route.sh board.kicad_pcb out/route.json out/kc out/board.json
                                      # → out/kc/routed.kicad_pcb + KiCad DRC (pours refilled; only what the
                                      # original board does not have counts)

The source board is not modified: the result is written to a copy. `rb route` prints a warning with every
clearance violation left in the built copper (it checks the copper it builds and routes again where one is
found; what is left after that has to be fixed by hand). The pours in `routed.kicad_pcb` are as they were:
refill them in KiCad.

`route.json` also holds the topology the search found and how it was made (code version, mesh step,
result-changing `RB_*` switches). To build and check that topology again without the search (after a
change to the core or construction, or to debug one wire):

    ./target/release/rb build out/board.json out/route.json out/rebuilt.json

## Placement

    ./target/release/rb place out/board.json out/place --fix 'XS*' --rounds 80
    "$PY" kicad/apply_placement.py board.kicad_pcb out/place/placement.json out/placed.kicad_pcb

## Layout

- `kicad/`: KiCad ↔ JSON (`export_board.py`, `write_route.py`, `apply_placement.py`),
  `.kicad_dru` rules → clearance tables (`dru.py`).
- `src/`: the Rust core, KiCad-agnostic: `mesh` (triangulation, via sites), `router`
  (topology, negotiation, cuts), `geometry` (rubber thread and channel), `pour` (pours),
  `place`, `global` (placement).
- `rb/`: the first Python version, kept as a reference for cross-checking.
- `test_data/`: test boards (see `test_data/README.md`).

The work plan is in `PLAN.md`.

## License

Copyright © 2026 Sergei Gavrilov.

rubberband is free software under the [GNU Affero General Public License v3](LICENSE)
(`AGPL-3.0-only`). If the AGPL does not suit you, contact the author and we'll work something out.

The boards in `test_data/` are third-party test data and are not covered by this license; each
bundled board carries its own `LICENSE`.

Contributions are accepted under the [Contributor License Agreement](CLA.md); see
[CONTRIBUTING.md](CONTRIBUTING.md).
