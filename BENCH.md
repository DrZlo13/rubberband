# Benchmark history

Totals of full regressions (tools/remote.sh), newest last. Places: net pairs with a clearance
violation (tools/clearance.py); deep: short by more than 0.05 mm or shorted.

| date | commit | run | public boards | local boards | extended boards |
|---|---|---|---|---|---|
| 2026-12-10 | ffa754e | default (tan) | 29 boards: failed nets 4, places 169, deep 47, shorts 18 | 5 boards: failed nets 0, places 21, deep 7, shorts 2 |
| 2026-12-10 | ffa754e | RB_GEOM=core | 29 boards: failed nets 4, places 142, deep 49, shorts 30 | 5 boards: failed nets 0, places 6, deep 1, shorts 0 |
| 2026-12-10 | 92bfeb1 | RB_GEOM=core | 29 boards: failed nets 4, places 119, deep 32, shorts 20 | 5 boards: failed nets 0, places 10, deep 2, shorts 0 |
| 2026-12-10 | c7a4add | RB_GEOM=core | 29 boards: failed nets 4, places 119, deep 32, shorts 20 | 5 boards: failed nets 0, places 6, deep 1, shorts 0 |
| 2026-12-10 | c584647 | RB_GEOM=core RB_ORACLE=3 | 29 boards: failed nets 4, places 120, deep 34, shorts 22 | 5 boards: failed nets 0, places 6, deep 1, shorts 0 |
| 2026-12-10 | f33ee5a | RB_GEOM=core (d636741) | 29 boards: failed nets 4, places 121, deep 35, shorts 19 | 5 boards: failed nets 0, places 7, deep 1, shorts 0 |
| 2026-12-10 | ab3c430 | RB_GEOM=core | 29 boards: failed nets 4, places 118, deep 31, shorts 19 | 5 boards: failed nets 0, places 6, deep 0, shorts 0 |
| 2026-12-10 | 9b154bf | core | 29 boards: failed nets 4, places 111, deep 24, shorts 11 | 5 boards: failed nets 0, places 6, deep 0, shorts 0 |
| 2026-12-10 | c34ef96 | core | 29 boards: failed nets 4, places 108, deep 21, shorts 11 | 5 boards: failed nets 0, places 5, deep 0, shorts 0 |
| 2026-12-10 | 23d1b7a | core, oracle default (= RB_ORACLE=3 run) | 29 boards: failed nets 4, places 101, deep 19, shorts 10 | 5 boards: failed nets 0, places 5, deep 0, shorts 0 |
| 2026-12-10 | c746fd4 | core, oracle, RB_CORE_OFF=share | 29 boards: failed nets 4, places 107, deep 26, shorts 14 | 5 boards: failed nets 0, places 5, deep 0, shorts 0 |
| 2026-12-10 | c746fd4 | core, oracle, RB_CORE_OFF=own | 29 boards: failed nets 4, places 201, deep 85, shorts 45 | 5 boards: failed nets 0, places 15, deep 9, shorts 8 |
| 2026-12-10 | c746fd4 | core, oracle, RB_CORE_OFF=neck | 29 boards: failed nets 4, places 101, deep 19, shorts 10 | 5 boards: failed nets 0, places 22, deep 23, shorts 16 |
| 2026-12-11 | a82a5bc | core, oracle | 29 boards: failed nets 4, places 101, deep 19, shorts 10 | 5 boards: failed nets 0, places 5, deep 0, shorts 0 |
| 2026-12-11 | 6fb06e1 | core, oracle | 29 boards: failed nets 4, places 99, deep 19, shorts 10 | 5 boards: failed nets 0, places 5, deep 0, shorts 0 |
| 2026-12-11 | 99903cb | core, oracle | 29 boards: failed nets 4, places 99, deep 19, shorts 10 (no change; the fix shows on the rules-based via grid) | 5 boards: failed nets 0, places 5, deep 0, shorts 0 |
| 2026-12-11 | 898fe5b | core, oracle | 29 boards: failed nets 4, places 99, deep 19, shorts 10 (hidden pad rings: no change on the old grid) | 5 boards: failed nets 0, places 5, deep 0, shorts 0 |
| 2026-12-11 | f334b7e | core, oracle, via sites by rules | 29 boards: failed nets 0, places 106, deep 18, shorts 12 | 5 boards: failed nets 0, places 11, deep 0, shorts 0 |
| 2026-12-11 | bc15acf | core, oracle, via sites by rules; dead code removed | 29 boards: failed nets 0, places 106, deep 18, shorts 12 (no change) | 5 boards: failed nets 0, places 11, deep 0, shorts 0 |
| 2026-12-11 | 66dec9d | core, oracle, via sites by rules; crossing nets failed | 29 boards: failed nets 3, places 103, deep 15, shorts 9 (astable only) | 5 boards: failed nets 0, places 11, deep 0, shorts 0 |
| 2026-12-11 | 36ec339 | core, oracle, via sites by rules; crossing and unsafe-cut nets failed | 29 boards: failed nets 15, places 83, deep 5, shorts 2 | 5 boards: failed nets 0, places 11, deep 0, shorts 0 |
| 2026-12-11 | 556de51 | core, oracle, via sites by rules; crossing and unsafe-cut nets failed; no protrusion at dropped nets | 29 boards: failed nets 15, places 75, deep 1, shorts 0 | 5 boards: failed nets 0, places 11, deep 0, shorts 0 |
| 2026-12-12 | ca40d76 | exact terminal model: fixed ends from the sketch, terminal zones, cut test with terminals, exact pad clearance | 29 boards: failed nets 13, places 36, deep 1, shorts 0 | 5 boards: failed nets 0, places 10, deep 0, shorts 0 |
| 2026-12-12 | 64294c8 | zones capped only at ends their passage reaches, zones at fixed ends; KiCad's DRC tolerance (500 nm) in the check | 29 boards: failed nets 13, places 11, deep 0, shorts 0 | 5 boards: failed nets 0, places 9, deep 0, shorts 0 |
| 2026-12-12 | 6fece09 | a pad outline's sag per ring edge and vertex | 29 boards: failed nets 13, places 5, deep 0, shorts 0 | 5 boards: failed nets 0, places 4, deep 0, shorts 0 |
| 2026-12-12 | d336884 | drawing: working width where it fits | 29 boards: failed nets 13, places 5, deep 0, shorts 0 | 5 boards: failed nets 0, places 1, deep 0, shorts 0 |
| 2026-12-12 | 6b6933c | zones with a narrow radius, misfits counted before the gap shrink | 29 boards: failed nets 13, places 5, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-12 | 53365ea | a wire sees a neighbour body by its end; an unholdable zone no longer stops the rest | 29 boards: failed nets 13, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-12 | b625cf5 | narrowing between zones only where a neck-down zone allows it | 29 boards: failed nets 13, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-12 | 295362d | board cutouts and every outline read | 29 boards: failed nets 13, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-12 | 0bee2a5 | keepout areas, full run | 29 boards: failed nets 13, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-13 | fe210c3 | edges as walls, mesh edges min, full run | 29 boards: failed nets 13, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-13 | 60dca33 | KiCad arcs | 29 boards: failed nets 13, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-13 | 1b739ec | holes, footprint areas, copper graphics, outlines outside arcs | 29 boards: failed nets 15, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-13 | a04cfb8 | negotiation yields every net in a conflict, lost zones hold no walls, full run | 29 boards: failed nets 15, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 1, deep 0, shorts 0 |
| 2026-12-13 | 3d848ba | cut test finds features by their sides, edge feet from keepouts, full run | 29 boards: failed nets 15, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 1, deep 0, shorts 0 |
| 2026-12-13 | 805b4d1 | cut test: neck-down as the construction lays it, full run | 29 boards: failed nets 15, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-13 | ab3100f | wire ends keep out of keepouts over their pad, warm start after a flip, full run | 29 boards: failed nets 15, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-13 | c02ff21 | via sites off thin-pad wire ends, no zone round own end, full run | 29 boards: failed nets 8, places 1, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-13 | f2b7884 | pinned path nodes dropped last, full run | 29 boards: failed nets 8, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-13 | ba8a457 | wire ends on copper as thin as the wire, full run | 29 boards: failed nets 8, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-13 | ba8a457 | RB_PIN_NECK=1, full run | 29 boards: failed nets 6, places 4, deep 0, shorts 0 | 5 boards: failed nets 0, places 1, deep 2, shorts 2 |
| 2026-12-13 | 74d58d3 | branch terminal-via: end in via copper is the via, ends aimed by the band side, full run | 29 boards: failed nets 6, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-13 | 74d58d3 | branch terminal-via, RB_PIN_NECK=1, full run | 29 boards: failed nets 4, places 4, deep 0, shorts 0 | 5 boards: failed nets 0, places 1, deep 2, shorts 2 |
| 2026-12-14 | a46b83a | RB_PIN_NECK=1, pin width less sag and EPS, full run | 29 boards: failed nets 4, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 1, deep 2, shorts 2 |
| 2026-12-14 | 32f0c1e | courtyard neck-down for every net of the rule, full run | 29 boards: failed nets 6, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-14 | 32f0c1e | same, RB_PIN_NECK=1, full run | 29 boards: failed nets 4, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-14 | 6b809e0 | pin neck-down on by default, full run | 29 boards: failed nets 4, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-14 | 69ac31f | route finished once, no construction round limit, full run | 29 boards: failed nets 4, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-14 | 783e327 | topology in route.json, rb build, full run | 29 boards: failed nets 4, places 0, deep 0, shorts 0 | 5 boards: failed nets 0, places 0, deep 0, shorts 0 |
| 2026-12-14 | cbc3acf | vias, copper, detour in the totals, full run | 29 boards: failed nets 4, places 0, deep 0, shorts 0, vias 905, copper 31799 mm, detour 1.066 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 260, copper 7262 mm, detour 1.102 |
| 2026-12-14 | 6939062 | zones by pieces of the half-cut, full run | 29 boards: failed nets 4, places 0, deep 0, shorts 0, vias 905, copper 31799 mm, detour 1.066 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 260, copper 7262 mm, detour 1.102 |
| 2026-12-14 | 1f3ed1e | construction holes from the spreads, full run | 29 boards: failed nets 4, places 0, deep 0, shorts 0, vias 905, copper 31799 mm, detour 1.066 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 260, copper 7262 mm, detour 1.102 |
| 2026-12-14 | 4f8d9ea | body zone round own end, no winding through a point, full run | 29 boards: failed nets 4, places 0, deep 0, shorts 0, vias 905, copper 31799 mm, detour 1.066 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 260, copper 7262 mm, detour 1.102 |
| 2026-12-14 | 0643b1f | vias tidied after routing at 8 mm a via, full run | 29 boards: failed nets 4, places 0, deep 0, shorts 0, vias 823, copper 32075 mm, detour 1.075 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 254, copper 7259 mm, detour 1.101 |
| 2026-12-14 | 2c1d8e1 | detours undone, neck-down by pad sag, full run | 29 boards: failed nets 4, places 0, deep 0, shorts 0, vias 813, copper 32022 mm, detour 1.074 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 249, copper 7271 mm, detour 1.103 |
| 2026-12-14 | 00685c7 | lassos as crossings, full run | 29 boards: failed nets 2, places 0, deep 0, shorts 0, vias 815, copper 32024 mm, detour 1.073 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 249, copper 7271 mm, detour 1.103 |
| 2026-12-15 | 92aa001 | built copper checked and held, full run | 29 boards: failed nets 2, places 0, deep 0, shorts 0, vias 815, copper 32024 mm, detour 1.073 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 249, copper 7271 mm, detour 1.103 |
| 2026-12-15 | 45af8b1 | via hole clearance in the tables, KiCad DRC in the run, full run | 29 boards: failed nets 6, places 0, deep 0, shorts 0, vias 813, copper 32011 mm, detour 1.074 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 249, copper 7271 mm, detour 1.103 |
| 2026-12-15 | 50fdc45 | branch exact-construction: body zones gone, full run | 29 boards: failed nets 6, places 0, deep 0, shorts 0, vias 813, copper 32011 mm, detour 1.074 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 249, copper 7271 mm, detour 1.103 |
| 2026-12-15 | f788e5a | sectors for cut-in zones, full run | 29 boards: failed nets 6, places 0, deep 0, shorts 0, vias 813, copper 32011 mm, detour 1.074 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 249, copper 7271 mm, detour 1.103 |
| 2026-12-15 | e49e352 | edge pads and repeated points in the mesh, 19 extended boards, full run | 29 boards: failed nets 6, places 0, deep 0, shorts 0, vias 813, copper 32011 mm, detour 1.074 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 249, copper 7271 mm, detour 1.103 | 19 boards: failed nets 2, places 15, deep 21, shorts 20, vias 874, copper 38678 mm, detour 1.059 |
| 2026-12-15 | f7d2b67 | Board minimums in class sizes, nm rounding in KiCad output, DRC base diff past rule areas | 29 boards: failed nets 6, places 0, deep 0, shorts 0, vias 813, copper 32011 mm, detour 1.074 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 249, copper 7271 mm, detour 1.103 | 19 boards: failed nets 2, places 15, deep 21, shorts 20, vias 865, copper 38731 mm, detour 1.060 |
| 2026-12-15 | ebca492 | Hole clearance from drilled pads and copperless holes (pad clearance), edge clearance past arc chords | 29 boards: failed nets 5, places 0, deep 0, shorts 0, vias 815, copper 32023 mm, detour 1.074 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 249, copper 7271 mm, detour 1.103 | 19 boards: failed nets 1, places 15, deep 21, shorts 20, vias 882, copper 38713 mm, detour 1.059 |
| 2026-12-15 | 6d86fa5 | Negotiation stops on a swing between two states | 29 boards: failed nets 5, places 0, deep 0, shorts 0, vias 815, copper 32023 mm, detour 1.074 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 249, copper 7271 mm, detour 1.103 | 19 boards: failed nets 1, places 15, deep 21, shorts 20, vias 882, copper 38713 mm, detour 1.059 |
| 2026-12-15 | 7f58337 | Cut test by sight: every cut through free space, no length bound | 29 boards: failed nets 5, places 0, deep 0, shorts 0, vias 815, copper 32023 mm, detour 1.074 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 249, copper 7271 mm, detour 1.103 | 19 boards: failed nets 1, places 0, deep 0, shorts 0, vias 891, copper 38665 mm, detour 1.060 |
| 2026-12-15 | fe3a482 | pad solder mask openings in the clearance tables; KiCad DRC new places 65 -> 10 (bm1 0) | 29 boards: failed nets 5, places 0, deep 0, shorts 0, vias 815, copper 32023 mm, detour 1.074 | 5 boards: failed nets 0, places 0, deep 0, shorts 0, vias 249, copper 7271 mm, detour 1.103 | 19 boards: failed nets 0, places 0, deep 0, shorts 0, vias 892, copper 39041 mm, detour 1.063 |
