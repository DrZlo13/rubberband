# Plan

Work top to bottom; when an item is done, move it to "Done" with its numbers in the same commit. Runs:
one board first, then the dev set (`SET=dev tools/quick.sh`), the full set (`tools/remote.sh`) once a
change is finished; totals go to BENCH.md. No dead code: a superseded path goes with its switches (old
states are in git; the router before the core is tag `pre-theory`).

## Where we are

Full run with vias tidied (BENCH.md, clearance check with KiCad's 500 nm DRC tolerance): 29 public
boards 4 failed nets / 0 places / 0 deep / 0 shorts, 823 vias, 32.1 m of copper, detour 1.075 (taut
length against each net routed alone); 5 local boards 0 / 0 / 0 / 0, 254 vias, 7.3 m, detour 1.101. Failed nets
are honest: nets left crossing or across unsafe cuts are dropped rather than shorted (astable 4; with pin
neck-down off, ftdi drops 2). One run is one draw: judge a change to the search by `tools/spread.sh`.
No board edge, cutout, keepout or hole violations either; KiCad's DRC on the dev boards agrees.
`main` before the core (tag `pre-theory`): 4 / 169 / 47 / 18 and 0 / 21 / 7 / 2.

## How it is built

The theory proves two things, and the code is split along them:

- **Routability** (Leiserson–Maley STOC85 Thm 2; Maley's thesis Thm 6c.1/6c.3, 8b.7; Gao et al.
  SoCG88 Thm 1a): a sketch can be laid out iff every critical cut is safe, flow ≤ capacity.
- **Construction** (Maley 5a–6c, 8b.8, Algorithm R; Gao88 Lemmas 1–4): given a safe sketch, a forbidden
  zone around every feature (radius from the content of the half-cut from the feature to the wire), each
  wire the shortest path around the zones; the zones are disjoint, so wires never collide.

So every violation is either an unsafe cut (topology admitted too much), a crossing the negotiation left,
or a construction bug; `tools/triage.py` sorts them (crossing / topology / addition / runaway /
construction).

1. **Core** (`src/theory.rs`): sketch of hairline rubber bands over the obstacle triangulation
   (`geometry::tan_runs`), the full critical-cut test (`check`: `unsafe_cuts`, `band_crossings`),
   construction by forbidden zones with sliding ends (`inflate_core`). Euclidean metric, arcs inscribed
   with the EPS band.
2. **Additions**, each with its model and a switch (`RB_CORE_OFF=share,own,neck`): spacing per pair of
   rules; wire ends anywhere in their own copper; neck-down (two widths along a wire); same-net pieces
   sharing copper; pours. Full set (c746fd4), all on 106/19/10: share off 112/26/14, own off 216/94/53,
   neck off 123/42/26: each pays for itself. `RB_PIN_NECK` (on by default, `=off` to turn off): neck-down to the pad's
   width at fine-pitch pins, `=any` below the board minimum as Freerouting does.
3. **Search** (`src/router.rs`, not in the theory): mesh with via sites by the board's rules
   (`src/mesh.rs`), PathFinder negotiation, straightening, the core's cut test as the oracle
   (`ORACLE_ROUNDS`); nets still crossing afterwards are ripped up and reported failed.

Multi-terminal nets are Steiner trees: each tree edge a two-terminal wire, each branch point a point
terminal shared by three wires. The theory applies as is (point terminals allowed, wires ending at a cut
end not counted, Maley pp. 310, 319).

## Open, in order

The goal: a router that routes boards without errors (KiCad's DRC clean on the full run), then the
router on the GPU. The features that shape the core come first (they decide its data), the port last.

1. **Errors on the full run** (first: KiCad's DRC clean there, with what item 2 lists of sizes and
   the solder mask; then the rest when touching that code): placement gradient of nested parts, `set_fp`
   orientation, a keepout barring only tracks keeps via sites a via radius off (a via inside is of no
   use but in a pad there) and its holes are barred (no board has either: only all-barring and
   pour-only keepouts, none with holes), `core_min` of a pad without a net, key precision after ~40
   bisections, via–via clearance from layer 0 only.
   The hairline sketch for a wire turning back past one corner with foreign wires between its legs (a
   lasso round its own end is counted as a crossing; a turn round a foreign pad is not yet).
   Spread variants at the first check (before `hold`), on the construction by the theory: only s9 at
   `--via-cost 4.2`, a wire turning back round a foreign pad (NET_3588 round a pad of NET_51) passes one
   pad corner twice with NET_179 and NET_51 between its legs, and the bands cross there (three places,
   `hold` clears them): the sketch above. The short on s10 (`--growth 1.17`), 0.156/0.2 on s9, the slack
   inner wire in a channel (s9 NET_1056/1059) and 4 µm on tht_db25 are gone.
   On the slow extended boards (by hand, KiCad's DRC): esp32-poe-e's +3.3VLAN turning back round a foreign
   via past LAN_CON1.1's corner ran off (8 places): a corner the band passes twice took one place along it
   for both passes, the nearest point of the whole band, and the second pass the first one's side; corners
   now take their places in the band's order. Its +3V3 passing a foreign via the other way (a change of
   homotopy) took the zone of the first piece of the passage, placed at the end of that piece's stretch,
   ahead of the corner before it: the path could not hold it there and the zone was lost (3 shorts); the
   piece holding the passage's nearest point takes it now. A keepout shut half-cuts across it like a pad
   (C12 short of Earth's clearance): it is no copper, a pad in it still needs its clearance. starved_thermal
   on esp32-poe-l (5) and -e (2): `hold` now raises the cost only along the spokes that do not land
   (lanes of the spoke's width), not over a disk round the pad; -l 7 -> 5. Where a pad's spokes cannot
   land (fine-pitch neighbours, a keepout, the zone's edge: U1.8, LAN_CON1.0) the original board lays a
   track of the net from the pad into the pour, which KiCad counts as a spoke; the build lays one along
   each spoke that lands, as many as are missing (none where it would break a clearance, none into an
   island). KiCad: esp32-poe-l 4 -> 1, esp32-poe-e 0. Left: U5.9 on -l, a heatsink zone of its own net
   that two foreign wires cut through (the original keeps them out), and on the full run a draw of
   interf_u's `hold` (U8.12, or U9.G2 the original shares): a pad whose only pour round it is an island
   other nets' wires cut off. Routing has to keep them off (pours taken into account while routing). The
   router prices a mesh edge across a spoke that lands on the empty board at 2 mm, for the pads whose every
   such spoke is needed (no more of them than `min_spokes`): esp32-poe-l starved 2-4 -> 1 over the six
   variants of a spread of the pour boards, vias 914 (884..932) -> 925 (908..943); on all spokes it was
   980 (955..985) for the same. `hold` rerouting the pour nets across the spokes too changed nothing.
   A pad whose spokes run only into pieces of pour one item reaches (single-connection islands: a heat
   sink pour under U5.9 with nothing else of its net; the In1 GND strip by C27.2 that the old GND zones
   round the pad cut off) is no matter of the bands: `hold` sets a stitching via of the net on a free site
   deep in the piece where on another layer it lands in the net's pour (rerouting first to join it cost
   castor-mainboard 15 vias and did not). A track from the pad into the piece passes KiCad's check too (two
   items) but joins the pad to itself: tried and dropped. Pour boards spread: vias 925 (908..943) -> 916
   (909..931), esp32-poe-l starved C27.2 x4, U5.9, MICRO_SD1.CH1 -> U5.9 (its lower piece too narrow for a
   via on the 1 mm site grid), MICRO_SD1.CH1 (spokes shut by two wires and a via: routing). Pour nets
   no longer neck down to the narrowest class width (our rule, not KiCad's; cm5-minima's +5V ran at 0.127
   for its class's 0.15): spread of the 11 boards it touches vias 683 -> 679, detour 1.084 -> 1.085, but
   interf_u starved 0 -> 1 in 2 of 6 (U3.10, U8.12: GND at its class's 0.5 into the pad shuts a spoke the
   empty board leaves three of, so no lane price holds the others: routing). Spokes as keepouts for other nets (the construction keeps off them) were tried and
   dropped: next to other nets' pads they shut those pads' exits, without them the starved pads move to
   the ones left out, and GND failed (esp32-poe-l). The spread showed a construction slip on a local board
   (one variant): a wire through a 1.3 um gap between a via's zone and a wide zone on its other side
   passed the via 3 um short. The wide zone was pinned (an earlier round's path entered it) and turned back
   a little, so it stayed as a kink, and the tangent into it cut the via's zone; the path past it cleared it
   by 2.8 um. A pinned node turned back a little now goes once the path past it clears it by a band (EPS):
   all-board spread places 0 (0..1) -> 0, all else unchanged. The pour model now matches KiCad on -l's routed boards
   (C27.2 found, EXT1.3 no longer): a piece touching an earlier pour of its net (old teardrop zones) is
   connected through it (KiCad's zone-to-zone connectivity), and a pad's or its footprint's own clearance
   overrides rules, net class and the zone's clearance (EvalRules' local override), so KiCad's spoke past
   a pad of 0.05 mm clearance lands. esp32-poe-e is a draw: on the
   latest run the oracle kept a state with 17 unsafe cuts, `drop_unsafe` took GND, +3V3 and one signal off
   and no `hold` round got back below 11 failed nets (the previous run: 1). Scoring the oracle's states by
   the nets the drops would take (instead of crossings first) changes nothing there: every round loses 3-7
   nets. The cause was the router's cut set: a cut walked from U8.21's thermal vias (inside the new
   mask-opening keepout) to C24 stopped at the keepout's triangles as at copper, so the router never saw
   the 0.38 mm gap one wire does not fit and every oracle round sent another net there. Cuts run across
   keepouts now: GND and +3V3 stay, starved 27 -> 2, 4 signal nets failed (left: the oracle's best state
   still has crossings and an overflowing via cut, plain non-convergence). The shorts on lumenpnp-mobo
   and esp32-poe-l are gone (a round pad grazing a square one dropped from the mesh; thermal vias along an
   exposed pad's edge with no ring of their own inside). interf_u's 15 places (nine wires between the rows of a
   DIP, 6 mm apart, past the 5 mm the cut test looked: it now looks as far as free space goes), the hole
   and edge clearance, cm5-minima's net and bm1's (no Default class exported) are gone.
2. **KiCad's design constraints**: what the board already says beyond clearance and width, checked by
   KiCad's own DRC. Intent comes from the board's rules (`.kicad_dru`) only, never guessed from names or
   classes: a pair is a pair where a `diff_pair_gap` rule holds it (KiCad pairs the names, `_P`/`_N` or
   `+`/`-`), its width is the `track_width` rule's opt; a layer kept whole is a `disallow track` rule on it.
   Test boards whose designers left that unsaid get it from `test_data/intent/<board>.kicad_dru`, appended
   to the board's rules on export and written next to the routed copy, so KiCad's DRC checks the same
   rules. Pairs are routed as two wires, the second kept beside the first at the pair's gap (a step off it
   costs more); once built, one track of each pair's neighbouring pair of tracks on a layer is laid along the
   other at the pitch (`pairs::couple`): stretch by stretch, crossing over from its own way by the shortest
   45-degree jog and back before whatever stands between the two (a foreign via), checked against all copper
   as built (`check::Layout`); put back where two relaid tracks come too near. Coupled length is reported:
   cm5-minima 43 -> 73 % (the original 90 %), dual-ipex 50 -> 77 %, ftdi 9 -> 47 %, argos-demo 1 -> 23 %.
   Left: USB-C's crossed pins (the pair must swap sides through vias), the pair's vias placed for coupling,
   a foreign wire or via the router lays between the two. Length and skew (`(constraint length
   ...)`, `(constraint skew ...)`): lengths are known after construction; meanders where the wire has slack.
   Only what KiCad expresses: decoupling caps by an IC, nets kept apart, ground guards are set by hand
   after a first run (locked parts are already honoured).
   Solder mask drawn as graphics (KiCad's solder mask bridge): an opening drawn on F.Mask / B.Mask that
   bares no pad is a keepout for tracks and vias (with the mask-to-copper clearance); one inside a footprint
   that already bridges its own pads on the original board (bm10's U50) is the footprint's, not counted.
   openair-max 38 -> 2: left are two strips the original covers with SW1 / SW2 tracks and vias (bare copper
   of that net); without them PGND's pour floods the strip next to SW's own zone. Which net an opening is
   for the board does not say beyond the copper drawn there; KiCad caps each check at 199 reports.
   The board's size constraints (drill_out_of_range, annular_width, via_diameter, track_width) hold on the
   full run and the slow boards. cm4-lvds-adapter's solder_mask_bridge (U3.65, an 8 mm GND exposed pad with
   mask margin -2.35, and a via and tracks 0.15-0.2 mm off its copper) is KiCad's test as written: it finds
   copper near a pad's copper with its R-tree within m_largestClearance (twice the largest mask expansion of
   the board's pads and graphics plus the web width, at least the mask-to-copper and silk clearances: 0.18
   there), then compares squared distances against mask-to-copper plus the pad's expansion, so a negative
   one bars as much as a positive one. A pad's mask need is now |mask-to-copper + expansion| within that
   reach: cm4-lvds-adapter is clean in KiCad's DRC.
   A pad's mask opening on a side with no copper (esp32-poe-e's U8.21, lumenpnp-mobo's apertures over an
   exposed pad) is such an opening too, a keepout for other nets: its pad's net, or for a netless aperture
   the one net of the copper it bares, may lie in it.
3. **Pours, stitching, spreading, routing quality** (first: pours taken into account while routing, stitching
   vias, traces spread in channels): ground integrity (cost of splitting a plane; a "largest ground piece, mm²"
   metric), stitching vias at ground pins, spreading traces in channels (maximum rather than minimum
   clearance), forbidding crossings of rail pairs (a net-pair constraint), intermediate stub widths.
   45/90° on top of the topology: the user's decision, not now.
   Thermal reliefs (KiCad's starved_thermal, the full run: castor-mainboard 5 pads, interf_u 3,
   sweep-bling-lp 1): the pour model (`src/pour.rs`) fills by polygons in KiCad 10's order (the net's
   overlapping pours as the start, spokes kept by their ends, clearance holes cut with arcs outside, the
   minimum width pruned before and after the other nets' pours, equal priorities by uuid, islands by the
   zone's mode) and counts as its DRC does (the board's min_resolved_spokes, a pad's own zone connection, gap
   and spoke width from the pad, a rule or its footprint, tracks to the pad on any layer). On our routes
   (KiCad refilling): all 9 found, 1 not KiCad's (rp2040-minimal U3.22, a spoke stub where two pours of the
   net meet; kept, it errs to the safe side); a tip of a spoke against the pad's outline turns on
   micrometres, matched to 0.1 um on castor. The base DRC of the original boards does not refill, so they
   are no measure. In `hold` (the full run): a starved pad is a place, the other nets' copper where its
   spokes would run routed again, and along the edge of a piece of pour its spokes reach that nothing else
   of the net does (the piece cut off from the rest), the vias tidied after each round; KiCad's starved pads
   9 -> 0, vias castor-mainboard 99 -> 125, interf_u 73 -> 69, rp2040-minimal 25 -> 32 (its U3.22, the
   model's one pad KiCad does not count). Left: castor's price; time (the model per hold round, 12 s on
   castor-mainboard); DRU zone rules with `(layer ...)` are an export error.
   Vias and length, in order (the spread and the metrics are done, below): (c) the via price, compared over the spread: above the cap of the congestion price,
   so a wire changes layer only if its one-layer way stays overfull at the highest price (WeaveEngine:
   1.7 times the cap, a third fewer vias, half the spread), against a price by the wire's span that
   rises through a negotiation cycle (TopoR); now a constant 4 mm. Measured and dropped: a price
   proportional to the span of the net's pads (4 mm at 16 mm) gives a fifth fewer vias on the dev set
   (s9, s2) but a sixth more on the local boards with detour 1.10 → 1.15 (spread of both); long nets
   kept on one layer push short ones across, so even a price never under 4 mm moves the vias onto
   short nets rather than removing them. A price rising through the negotiation left 14 places (7..30) on the dev set. WeaveEngine's (the congestion
   prices capped, a via at 1.7 times the cap; spread over every board): at a cap of 8 a quarter fewer
   vias for 1.2% more copper, but failed nets 3 → 16 and places 1 → 72, at 4 14 and 53, and five
   times the time: our negotiation settles by the growth of its prices, history alone does not; that
   price needs a negotiation that settles under a cap first. (d) tidying
   vias (done, below), left: per via rather than per net (Freerouting's optimisation pass rips up a via
   with the traces at it and routes that connection again, kept if the cost falls), a bound on the
   number of vias in the search instead of a price ladder; (d2) exact two-layer via minimisation on the
   topology as it is (CVM: layers of the wire pieces between vias chosen afresh, a maximum cut on a
   planar graph, Pinter 1983, Chang–Du), checked by the cut test; it drops vias the topology does not
   need without copper or a worth; (e) detours undone (done, below); (f) settings raced
   (done, below), left: a table of variants on the lower hull of (length, vias) with restarts from
   stored ones.
   Exact two-layer via minimisation on a combined topology (domain graph, Polubasov 2001) belongs to
   "Router, justify or replace". Later: vias slid toward the line between their neighbouring corners
   (a via is a mesh vertex: moving it changes the triangulation, as for branch points); acute meetings
   of one net's copper (acid traps) counted and blunted.
4. **The router moves parts**: the topology is invariant under moving a part while its pads pass no
   other net's thread; overfull cuts push parts apart, slack and thread tension pull them together.
   Loop: topology -> shifts -> new mesh with paths transferred by homotopy (the hard part: the mesh is
   built once now) -> negotiation. Initial placement from the placer (surrogate on the 5090, on request).
   First a mutable mesh, on a branch: a point inserted in a triangle's middle cell (the part no wire
   cuts off, so no wire's relation to another changes) and edge flips that keep the topology (wires
   keep the quadrilateral's outer edges; the order on the new diagonal follows from the corners they
   cut), with a log to undo; `index_drift` and random operations as the test (WeaveEngine's sites and
   `legalise`, design 12.2). The same primitive slides vias and branch points and may replace the
   fixed grid of via sites.
5. **Structure** (so that later changes stay local): the theory and geometry read
   the whole `Router` (an explicit problem and topology for them when a second search or editing needs
   it).
   For the GPU: the cut test, the construction and the copper check already run per item in parallel
   (rayon); flat arrays for the mesh, the bands and the cuts, not the whole `Router`.
6. **Router, justify or replace**: cuts on demand instead of the `CUT_R` (5 mm) cutoff, and zones of the
   construction from what a band sees instead of `REACH` (8 mm): every feature in sight costs it tenfold, a
   bound on a zone from the half-cut to the nearest point and the ends in the fan is too loose where one
   passage owns the whole band (and a bound on the path's reach missed a zone passed on the other side);
   straightening
   with batched flips and a termination proof instead of "the innermost one" and pass limits;
   `wrapped_by_other` (needed with cuts?); a PathFinder lower bound to compare against. A cut the core
   finds unsafe goes to the search's cut set as a constraint, not as history on the edges of the
   triangles under it; the oracle's budget an improvement window, not `ORACLE_ROUNDS`; which of the
   search's capacity estimates are bounds of the core's and which heuristics; rip up a branch, not the
   whole net. Nets dropped for crossings laid again over what is left with crossings forbidden (the
   search's state is already slots on edges and chords in triangles; only the price of a crossing is
   soft).
   astable's nets are the board's rules, as far as search tells: 0 of 240 random settings (via price 1-7, growth
   1.05-1.5, via sites 0.25-1 mm) routed it whole, at best one connection left (9 of 240; the six settings of the
   spread leave 1-2 nets). With the edge clearance looser than its 0.305 mm: 0 of 60 at 0.30, 3 of 60 at 0.28, 5 at
   0.275, 29 at 0.27. All 38 whole routings found break the board's own rules: 37 take a wire below J1 or J2 (5 um
   short of room there) and a via by the side edge, the last one wires between D1, D2 and the side edge (25 um
   short). Below J alone opened: 0 of 100; by D alone: 1 of 100. Not a proof: whole routings are rare even where
   there are some.
   Time: boards that take minutes to hours (tools/extended_boards.txt: xerxes, lumenpnp-mobo,
   esp32-poe, stickhub, coldfire 4-11 min, cm4-lvds-adapter 34 min, rp2350-pico2-bb48 83 min with 23
   nets left; corne-cherry, lily58-pro-v2, operacake, discretesim-hwtest, emberone, tinytapeout-demo and
   video not settled in 50 min to two hours): the negotiation does not settle there.
   Negotiation on a snapshot (before the GPU): every net searched at once on one state (rayon first, to
   see that it settles), the proposals merged one by one into the orders on the edges (cheap; the
   search is the cost), the overlaps priced as now. Risk: nets swinging between the same choices (damped
   prices, or a part of the nets per round).
7. **The router on the GPU** (CubeCL, or wgpu and WGSL): first what is data-parallel already (cut
   generation and test, segment crossings, clearance, forbidden zones, the PathFinder conflict count,
   scoring placements), then the search on a snapshot (item 6), then a wavefront search (delta-stepping,
   frontier relaxation) over the snapshot's state graph, materialised or generated there. The mesh's
   local edits (parts moving) stay on the CPU, their changes go up.
8. **Test set**: the extended boards that route in minutes are in the full run (`tools/extended_boards.txt`,
   16 of them from WeaveEngine's sweep list, fetched, not bundled; KiCad's DRC against the original
   board). Left: the slow ones there once the negotiation settles on them; inner planes as planes (an
   inner layer typed `power` or carrying a large zone: vias into the plane instead of routing; start
   from `trellis-core`, `dual-ipex-csi-interposer`); fine-pitch BGA boards of the sweep (fomu,
   upduino, solo, hackrf-one).

9. **Steiner trees**: growth already branches at any tree vertex (pads, vias, empty sites). Left: a branch
   in the middle of an edge (needs splitting a run) and moving branch points toward the Weber point
   without changing topology (UCSC-CRL-91-40); moving points change the triangulation.
   Low gain, measured elsewhere (WeaveEngine, design 11): a Euclidean Steiner tree is 0.9–1.8 % shorter
   than the spanning tree, while drawn copper is 12–46 % over it, which is detours, not the tree's shape.
## Done

Numbers are public boards failed / places / deep / shorts unless said otherwise; dev is the dev set.

Core and its integration:
- Construction you can trust (6): the built copper checked, board edge, keepouts and holes included, its
  places fed back to the negotiation and said aloud, KiCad's DRC in the full run. Construction by the
  theory (branch `exact-construction`, merged twice): a path segment matched to the band only over the
  stretch between its nodes' zones; a zone inside a held node's disk not inserted; any reverse turn drops
  the node; a half-cut through a pad holds nothing but its neighbours still do, a wire's end pad is that
  wire's copper; a cut-in zone sized by its sector (the ray through the path's nearest point, on to the
  band); body zones, the zone passes and the wires-inside bookkeeping removed. Walls stay (the pad edges
  as segments), pins and lost zones stay (they hold the zones' margin). Places at the first check 5 -> 3
  over the spread (one topology defect), totals unchanged.
- The built copper held (`check::copper`, `Router::hold`): tracks with their arcs as drawn, vias and the
  pads' true outlines checked pair by pair against the board's clearances (as `tools/clearance.py`, within
  KiCad's 500 nm), 0.5 s on s9; where a place is left, the history of the edges round it goes up and its
  nets are routed again (3 rounds), the best state kept with its copper; `--race` ranks by it right after
  failed nets. Spread over every board: places 0 (0..3) → 0 in all six variants; a construction hole
  is now a conflict the search goes round. The board edge (nearer than the edge clearance, or off the
  board), keepouts barring tracks or vias, and holes where the pad has no copper are in it too, as
  `tools/clearance.py` has them (matched on boards with the clearances raised and keepouts injected; the
  spread had none of them before and has none now).
- KiCad's own DRC in the full run (`tools/remote.sh`, `kicad/drc_route.sh`): the routed copper written into
  each board that has its `.kicad_pcb` here, pours refilled by `kicad-cli`, and only what the original
  board does not have counted (real boards fail it before routing: pads by the edge); warnings (a sliver
  of pour) apart. It found what neither check had: a track 0.20 mm from a via's drill where the hole
  clearance is 0.25 (astable: clearance 0.05, via 0.6 / 0.3). The board's hole clearance from a via's drill
  is now in the clearance tables (`kicad/dru.py`: with a via in the pair, at least hole clearance + drill/2 −
  diameter/2), so the search, the construction and both checks keep it; astable fails 6 (4..6) nets instead
  of 2 (2..5), which broke it. Places left after `hold` are printed by `rb route` as a warning, each with
  its nets, layer, point and shortfall.
- Nets lost where there was room, found on rp2350 (three causes): a round pad's ring stood 22 um off its copper
  (`SIMPLIFY` 0.04 -> 0.015: two wires between header pins have 25 um to spare); the search took a wire round its
  own via for all the room there, not the via's radius; the cut test read a wire's neck-down width at the first
  vertex of a pad's outline, not at the one the cut ends at. Five slow boards: failed nets 2 (0..3) -> 0 (0..1),
  connections left 2 (0..7) -> 0 (0..3), places 2 (2..6) -> 2 (0..2), detour 1.097 -> 1.088; of the usual ones
  only astable fails. Left: discretesim (P73-D, FABs).
- Circles on the two sides of a wire, with a gap between them, in the order the taut path touches them, not of
  their places along the band (`disk_path_keep`): aslant through a gap of 11 um between two vias the path turned
  back on both and one went (8 and 19 um short on rp2350). The 348 routings of a full spread built again: places
  8 -> 5, none new, 16 of them changed. The 5 left are 1-5 um, at pads (tinytapeout 3, corne 2).
- The room a wire needs, measured alike everywhere (discretesim lost FAAs to 0.25 um in a gap with 10 um to spare):
  - the graze of a pad's zone (5 um, `GRAZE`), which the construction gives up where it is short of room, is out of
    the pads' clearance in the search and the cut test; it is in the zone's radius alone (`vertex_core`);
  - the search prices a wire with its band `EPS`, as its conflicts count it: a gap that fits a wire exactly was
    free to enter and a conflict once entered (s9: 18 iterations -> 105);
  - the search has cuts from a vertex to the nearest point of a side of copper too (`CutEnd::E`), as the cut test
    does; with vertices alone it saw no conflict where the test then ripped a net up (lily58 +1V2, corne KEY17).
  In the construction: a wire that turns on copper of its own net and ends elsewhere takes room in the zones of the
  wires round it (177 um short on tinytapeout); of two circles that do not fit on the two sides of a wire, the one
  of bare copper keeps its need and the one with wires between, an estimate from above, gives way. The 348 routings
  built again with the construction alone: places 5 -> 2. Full spreads: five slow boards, 30 runs: failed nets
  2 -> 1 (discretesim whole in all 6; rp2350 GPIO45 in one), places 8 -> 3 (3, 9, 13 um), detour 1.088 -> 1.095;
  the usual boards as they were (vias 1977 -> 1998, detour 1.053 -> 1.051).
  Tried and dropped: a history of crossings per pair of nets (the crossing of two nets does move from triangle to
  triangle while no other net yields, but failed nets stayed as many, vias and detour went up); gaps with no slack
  at all open to the search (more vias, places on s9). (The history per pair came back later, for pairs that are
  stuck: below.)
- The time of tinytapeout: GND and +3V3 took 86% of the search, routed anew whole (a search per pad, 5-6 s for GND)
  in a hundred iterations and more, where the same two nets crossed up to 77 iterations in a row. The history of
  the triangles only moved their crossing on along the wires, and the nets round them, in no conflict, never
  yielded. Past `STUCK` (4) rounds of one phase the crossing of a pair now grows dearer wherever it is (`hist_x`),
  and a third net is crossed and yields. Mac, one run at a time: the default as it was (286 -> 285 s), `--growth
  1.17` 1261 -> 567 s. Full spreads: five slow boards, 30 runs: time in sum 23730 -> 17782 s (a shared machine),
  failed nets 1 -> 1, places 3 -> 3, vias 1240 -> 1214, detour 1.095 as it was; the usual boards as they were.
  Tried and dropped: only the paths in a conflict ripped up, the rest of the net left lying (an iteration costs
  half, but there are up to three times as many, with more places and failed nets: the rest of the tree holds the
  conflict where it is).
- A short on lily58 in those spreads: a wire going along an obstacle edge for a stretch (its keys on two mesh edges
  in a row right on the line) was counted as crossing it twice, coming and leaving; the odd crossing left a loop
  round a pad's corner in the taut band, over its neighbour. Such a stretch is one touch now, as a point is
  (`tan_runs`). The 348 routings built again: this one changed, the rest came out the same.
- Widths across a cut by one formula in the search, its conflicts and the cut test (`router::widths`): the search
  took each wire at the narrower of its two ends, all at once, where the construction lets one wire narrow and
  leaves those on either side of it at their width by their end (49 um apart over four wires on corne). A wire not
  in the cut yet is priced at its dearest place there (`Room::spare`). Full spreads: five slow boards, 30 runs:
  failed nets 1 -> 0, places 3 -> 3 (8, 8, 14 um), vias 1226 -> 1242 a set, length as it was, iterations 3643 ->
  3189 (tinytapeout by default 137 -> 248: 285 -> 1146 s on the Mac, two runs at once); the usual boards as they
  were. The test rips up as many nets after the search as it did (7 -> 6 there; on the usual boards
  36 -> 36, all of them astable, which has no room).
- One width of a wire where it passes a feature, whoever looks (`nearest_pass`, `Router::w_in`): the construction
  took all wires of a half-cut as wide as at the feature it starts from, so by a row of pins a wire was narrow for
  itself, by its own pin, and wide for the next one, or the other way round (14 and 8 um short on corne and
  tinytapeout). Now a wire is as narrow as the zones round the feature and those where it passes it nearest make
  it, the same for itself and for its neighbours. Second, corners of a pin beyond the band's end, inside the wire's
  own pad, have one place along the band and came in any order: they go by how far on they are (`Along::beyond`).
  Third, a zone cut short by the wire's end gives up the graze whole, as the neighbour counts on the need alone.
  The 348 routings built again: places 3 -> 2, both 2 um on tinytapeout, one of them new: the graze round a pin
  further on shifts a wire in the mouth of its own pin, and the neighbour does not see it (open). Full spreads:
  five slow boards, 30 runs: places 3 -> 0, failed nets 0 -> 0, vias 1242 -> 1245 a set, iterations 3189 -> 3051;
  the usual boards as they were (only astable fails).
  Tried and dropped: the width at each half-cut's own crossing point (neighbours saw one wire at different
  widths: six new places of 1-3 um on lily58, one of 25 um on corne).
- A net's connections found by one wave (`Wave`, `commit_on`): the search was begun anew for each pad, 271 times
  for GND of tinytapeout, 2.36 million steps over 139 thousand states. Now a wire laid, only the labels whose step
  it made dearer are dropped, with what came from them, and the wave goes over the places it changed again; the
  costs are those of a search from the start (`RB_CHECK=1` searches both ways; the test compares every state). The
  bounds in the queue are worked out again only when their turn comes. GND routed in 1.6 s, not 7.5. One Mac, three
  at once, as many iterations: lily58 178 -> 167 s, corne 243 -> 189 s, discretesim 257 -> 155 s. Full spreads
  (ties between equal paths fall otherwise): failed nets as they were (0; 12, all astable), five slow boards: places
  0 -> 0, starved 2 -> 5, vias 1245 -> 1230 a set, iterations 3051 -> 2843; the usual ones: places 0 -> 2, both on
  s9 with `--growth 1.17`, 62 and 42 um short, built so by the construction before too from that routing (gone, see
  below).
- A wire by its own end, the last two places (s9 above). (1) Two pins whose wires leave crosswise: one wire comes back
  past its own pin with the other's wire between, and its own end was no feature to it; now it is, for all passages
  but the one that leaves it. (2) A zone round a pad was cut down to the distance to the wire's start for its whole
  length, also beyond a turn that holds the wire farther off; now it may be as wide as the last turn before the
  stretch holds the wire anyway (`most`), and no wider. With it, the wires over a part of a zone: a wire round the
  pad counts only on the side it turns there (`wraps`), and a shut half-cut takes the wires crossing it. The 348
  routings built again: places 2 -> 0, nothing starved anew, copper changed on nine.
  Routed anew, all 348: places 2 -> 0, failed nets as they were (12, all astable).
  Tried and dropped, each good on s9 and bad in rows of pins: no cut to the start at all beyond the first part of the
  zone (52 places on 36 routings, the turn there is the next pin's corner and holds the wire no farther); parts
  with a shut half-cut left out (181 places on 348).
- One cut test for all the vias tidied (`tidy_vias`), not one after each net: it took 39 s of the phase's 59 on
  tinytapeout and 80 s on lily58, and found nothing on any of the boards. Were it to, the net at fault is found
  by halves and takes its next price (checked with faults seeded: the same copper as net by net, at up to four
  times the tests). Copper the same on 55 boards; one Mac: lily58 177 -> 103 s, tinytapeout 246 -> 185 s.
- A conflict makes dear what lies round it too (`remember`), and the net of a via at the end of an overfull cut or
  edge yields with the wires across it. Most of tinytapeout's iterations went to the pair at its USB socket (pins
  in turn, 0.5 mm apart): the price grew in one mesh triangle, the wire moved on to the next at the first price,
  and round again. Full spreads: five slow boards, 30 runs: iterations 2843 -> 1395 (tinytapeout 1210 -> 398, corne
  276 -> 153, rp2350 342 -> 144, discretesim 811 -> 535, lily58 204 -> 165), vias 1230 -> 1215 and copper 32394 ->
  32215 mm a set, failed nets 0 -> 0, starved 5 -> 0, places 0 -> 2 (1 and 2 um: the construction); the usual ones:
  iterations 5591 -> 5172, failed 12 -> 11 (all astable), vias 1995 -> 1982, copper 84532 -> 84273 mm, places 0,
  starved 5 -> 8. Six of them are one pad, U3.22 of rp2040-minimal, and the board's pours, not the routing: a scrap
  of the lower +3V3 pour, 0.2 x 0.09 mm, stays between the pad and the upper +3V3 pour, 0.11 mm off the pad; KiCad
  10 counts it as one spoke of two (all six settings), with the pad's own wires taken off too. The pad has two
  wires. The neighbours' pads leave no room for another spoke; before, another net's wire happened to clear the
  scrap away.
  Compared on 48 boards cut out round that socket, the mesh shifted and neighbours left out at random (the six
  settings of one board are nearly one run); iterations, 4150 before: the via's net yielding alone 3031, with
  history round the triangles 2218, round the edges too 1706. Dropped: the nets' order turned round every
  iteration (3221; a failed net on tinytapeout), all nets in conflict ripped up before the first is laid (8605,
  13 failed), a ceiling on the prices (3722..5739), few nets stuck laid together in every order (3872), via sites
  closer than 0.45 mm (no fewer iterations).
- A wire that just fits between a pad's side and another feature (rp2350, by a via, 1 um short). A pad's zone has
  the graze on it (5 um) and gives it up where short of room, but only corner against corner (`opposite_fit`); at a
  side the corners lie farther off and see no lack, the hull of the side's two zones held the wire at the full
  graze, and the via's zone was let go. Now the side gives it up before the path is built, where this wire alone
  lies between and the graze makes the room. A round pad of 24-36 sides with 1-8 um to spare: up to 0.7 um short
  -> none. The 348 routings built again: places 2 -> 1, nothing starved anew, copper changed on 41.
  Tried and dropped: slack at the side while the path is built (the graze given twice, up to 2 um short); given up
  by any zone across, with other wires between too (a new place, 1 um, on ender3-loadcell in all six settings: far
  zones overlap in a row of pins, and the path is not between them).
  Open: tinytapeout, `out6` by GND, 2 um in one setting of six. In a row of pins the neighbours' widths are taken
  where they pass nearest the corner, below the pin's tip, where they are wide already.
  Tried and dropped: a zone cut where a wire across, or this one, runs into its neck-down zone, each part with its
  widths. The zones by the mouth shrink as they should (1.143 -> 1.050 mm), the place stays at 2 um: the part below
  the tip, where the wires are wide, still holds its whole circle, and that reaches into the mouth; and by another
  row of the same board a wire went 15 um into a pad's clearance, two larger zones now holding it across the row.
  Not built on the other routings. It would take zones that are arcs, over their own stretch only.
- A via's hole by the via that stands there (`via_hold`). The clearance tables know the hole of the class's via; where
  that does not fit and the board's smallest goes in, its thinner ring let wires up to 0.09 mm too near the hole (57
  errors of KiCad on bm1, cvbs-mipi-bridge, openair-max, corne-cherry; neither of our checks saw them). Now the
  search, the construction, the check of the copper, the pour model and `tools/clearance.py` take the larger of the
  ring with its clearance and the hole with its own. One setting, 52 usual boards: failed nets, places and starved as
  they were, vias 1786 -> 1793, copper +0.03 %.
  Found by KiCad's DRC over the whole set, not run for a while (`write_route.py` crashed). Three boards of the set
  were stale exports (corne-cherry, lily58-pro-v2, discretesim-hwtest: no solder mask openings, no margin for the
  chords of the outline's arcs, no least ring of a via): exported anew. KiCad now, 52 boards with their files here,
  one setting: errors left on three, none the routing's: U3.22 of rp2040-minimal (above), two bridges of a drawing on
  the solder mask to a pour on openair-max, and s10_c0.19, routed at 0.19 mm on purpose and checked at the project's
  own clearance.
- Baseline over the whole set, six settings, every routing with its board file here through KiCad's DRC
  (`tools/kicad_drc.sh`, now part of every full run and spread). 318 usual: failed nets 12 (all astable), places 0,
  starved 8 (six U3.22 above, two on a local board), vias 1977 and copper 76542 mm a set, iterations 5114. 30 slow:
  failed 0, places 1 (tinytapeout, 2 um, above), vias 962, copper 29649 mm, iterations 1361. The slow ones had
  1215 vias a set before: most of the change is the right clearances in the exports of corne-cherry, rp2350 and
  discretesim. KiCad finds that one place of ours; the rest is the boards' (above), and one false alarm on
  openair-max: a via "in" a pour whose filled outline, as KiCad saved it, is 1.9 mm from the via's centre.
  Found so: nets named `unconnected-(...)` were never routed, though two pins of one number make such a net a net
  (SW2 of hubble-lens, unconnected in KiCad in all six settings). They are routed now.
- Work done over and over (one Mac, alone, whole run: lily58 130 -> 91 s, corne 144 -> 117 s, tinytapeout 124 -> 118 s; the copper bit for bit as
  it was: all 58 boards by default but corne-cherry, and the five slow ones on a second setting). The mesh tested each
  point of its fine grid against every outline and hole (`Polys`: by cells; all 58 meshes the same, lily58 19.6 -> 2.2 s).
  The cut test walked every vertex's view anew each time, though pads and edges stay (`Sight::view`: once). The nets
  laid alone for the statistics go at once, on layers they use.
  Tried and dropped: the pours of the layers filled at once (one pour is most of it, and one under another was filled
  twice: cm5-minima 16.9 -> 20.0 s). Of a pour, two thirds is the library's offset of a plane with thousands of holes.
- Nets of a pass searched at once: measured, not built (what each search reads and each wire changes written down, the
  passes of three slow boards replayed as if on 2, 4 and 8 threads; the copying of the state not counted). Taking a
  way found only where no net before it changed anything the search read (the same copper): 34-82 % of the searches
  begun anew. Taking it where the way itself still costs the same (other copper): tinytapeout 112 s -> 132 / 142 / 150,
  corne 55 -> 56 / 61 / 62, lily58 34.5 -> 28 / 31 / 36. Nets that yield to each other lie in each other's way.
  Where the time goes instead: the few nets of 20 pads and more, searched whole each time they yield: 57 % on
  tinytapeout (GND, 272 pads, 19 times: 41 %), 73 % on discretesim, 43 % on corne and lily58.
- A net ripped up only where it is in a conflict (its connections through one, those left hanging; each loose piece
  joined to the nearest other, the smallest first): built, measured, dropped. An iteration is a third cheaper, but
  more of them are needed: old places are kept that a net laid whole would leave. Five slow boards, against the whole
  net: nets of 4 pads and more, on three settings not used to choose the 4: time 0.88 (0.76-1.03), CPU 0.96
  (0.82-1.14), iterations 1.17 (0.89-1.55); no failed net, no clearance place either way. Of 20 pads and more: time
  0.89, CPU 1.01; every net two times of three: 0.88, 0.94; every second time: 1.00, 1.03 (all within the noise). Every
  net, never whole: two nets of three pads in one row of pins go on in turn (300 iterations of a test, 119 whole).
- Settings raced (`rb route --race N`, off by default so runs and spreads cost the same): up to six
  variants of the via price and the price growth a few per cent off, routed at once; kept the one with the
  fewest failed nets, band crossings, unsafe cuts with our additions and squeezed portals, then the least
  copper with a via at its worth. Full run at 6: vias 1064 → 1040, copper 39295 → 39099 mm, places 0.
  The race does not see a construction hole (no measure of it in the router).
- Lassos counted as crossings: a wire out of its via and back round it with another net's wire in the gap
  is no crossing on the mesh, but its band starts at that vertex and cannot hold the other wire inside its
  wrap, so the bands crossed (a short on a local board in a spread variant). Counted at that edge's
  triangle, negotiated away, and dropped like a crossing if left.
- Detours undone (`undo_detours`): of the nets longest beyond their way alone on the empty board (30, by
  more than 1 mm), each laid first with the wires in that way lifted and routed after it; kept when all
  route, no conflict or unsafe cut is added and their copper (a via at `via_worth`) falls. Spread over
  every board: copper 39406 → 39302 mm, vias 1080 → 1072. Pin neck-down width less the largest sag of the
  pads by the pin (rounded corners stick out of their simplified rings up to 0.018 mm, not RING_TOL): a
  trace 20 µm too wide was squeezed 0.75 µm into a neighbour's clearance on ftdi.
- Vias tidied after routing (`tidy_vias`): each net through vias routed again at the via price doubled
  one to four times, kept at the price that gains most when it has fewer vias, no new conflict or unsafe
  cut, and the copper it adds under `--via-worth` (8 mm) a via dropped. The passage a via bars (1.6 mm on
  two layers) is under the negotiation's 4 mm and drops none; a via all but barred trades vias for
  crossings. Full run: public vias 905 → 823, copper +0.9%; local 260 → 254, copper unchanged; at 16 mm
  782 and +1.9%.
- Empty loops cut out after routing (`drop_loops`): a path that changes layer at a via, goes round there,
  comes back into the same via and goes on along its first layer; the via goes too, the wire passes next to
  the free site. Seen in 6 of 30 runs of the slow boards, in none of 318 of the usual set.
- Keys of an edge spread anew when they crowd (`respace`): a wire put beside another halves the room there,
  and after many rounds two keys were nearer than the 1e-12 under which `same` takes them for one point;
  the wires crossed there unseen (one short on discretesim, found once `refit` went in).
- Failed nets put back (`refit`): with the nets in conflict ripped up, each is routed again on the clean
  board in a negotiation of its own, kept if fewer nets fail. With it, the wires of neighbouring pins share
  the room between them (their width in `Router::new`, their ends in `beside_pins`). Spreads: the usual
  boards 5 → 3 failed, places 0; the five slow ones 14 (10..16) → 10 (6..11), places 26 → 32, no shorts.
  Left then: two deep places in one tinytapeout run (a pin's corner zone lost in a tight row; there
  before), the USB pair at its connector there, VDD on discretesim.
- A circle that comes to lie inside the next one on its side when both shrink against the pin across is
  left out of the path, pinned or not (`disk_path_keep`): there is no tangent between them, and the wire
  went half round the inner one, through the next pin. Copper of 83 saved routes rebuilt: places 189 → 122.
- A via pays for the history of the edges and cuts it would be an end of (`via_penalty`), as a wire across
  them does: at the USB connector of tinytapeout two vias stood 1.5 mm apart with two wires between that
  need 1.66, and only the wires, with no other way out, paid. Spreads with both: the five slow boards
  10 (6..11) → 6 (4..9) failed, places 32 → 18, no shorts; the usual ones 3 failed, places 0, as before.
  Left: VDD and the FA nets on discretesim (gaps between a part's pins), the USB pair in 2 runs of 6.
- The rest of a failed net laid at the end (`connect_rest`): what conflicted at one pad took VDD's 77 pads
  off with it. From each piece in turn the cheapest way to another, a conflict dearer than any way round;
  what is unsafe or brings a new place comes off. `unconnected` in the statistics counts what is left. Spreads:
  the five slow boards 6 failed nets with 16 (13..23) connections unmade, the usual ones 3 with 4 (4..5);
  no new places. Tried for `refit` and left out: a swap of failed nets for ones with fewer pads, and gaps one
  wire alone does not fit forbidden there (28 failed over 12 runs, 26 with both).
- Via sites near pads by the room there (`mesh::build`): a 0.1 mm grid, the roomiest spots first, a site where
  none is in reach (`SITE_GAP` 0.45 mm and the room to spare, a clear way between). A via may touch a surface pad of
  its own net, its hole `PAD_HOLE` = 0.1 mm off it (JLCPCB: hole position +-0.075 mm, mask openings 1:1). The oracle
  reroutes the vias at the ends of an unsafe cut too (ftdi: one wire went to and fro between two such cuts).
  Spreads, before -> after: five slow boards failed 6 -> 2, unconnected 16 -> 2, detour 1.128 -> 1.096; usual 53
  boards failed 3 -> 2, unconnected 4 -> 4, detour 1.065 -> 1.053; no shorts. Usual boards take 1.5-2.4 times as long.
  Those are with 0.3 mm between sites; 0.45 does as well (slow 2 (0..3) failed, usual 2 (2..3)) with fewer sites.
- Via-in-pad (`rb route --via-in-pad`, off by default; `MeshOptions::via_in_pad`): one site by the centre of each
  surface pad that holds the whole via, for the pad's net. With the hole alone inside, the ring stuck out of narrow
  pads and wires passed by the pad's clearance (11 places and a short on rp2350). Such vias are marked `in_pad` in
  route.json. Spreads with it: discretesim failed 1 (6 runs) against 3, the rest as without; no shorts.
- Out of a row of pins the wires just fit (0.4 mm pitch, 0.2 mm wires and clearances) a wire runs straight to
  the pin's outline (`straight_out`) and only then to its path, and a zone shrunk to a wire's end no longer gives up
  2 um more: such wires were drawn 1-5 um off the axis. lily58 places 9 -> 1, the five slow boards 10 (6..15) -> 2 (2..6),
  the rest as before. Only where there is less than `GRAZE` to spare: with 10 um (corne) the path lost a pin's
  corner. Tried and left out: shrinking opposite zones before the path, a smaller gap between them, zones at their
  bare needs (all more places).
- Construction holes the via-price spreads exposed: a zone cleared by winding round its feature is as
  deep as that part of the path anywhere along the band; a wall is judged only over the stretch its
  zones own; a body half-cut is taken past the wrap where the hairline runs inside its radius; a
  terminal's own wire is left out of the wires across it only by its end segment (its other passes
  count). A body zone round the wire's own end is taken like any other (the wire may loop round its
  end pad outside the other wire's wrap: s9 NET_48 by NET_918); a loop through a point winds round it
  nowhere (the wire ends there). Default run unchanged.
- Zones by pieces of the half-cut: a zone is a disk of the need along its half-cut, and one half-cut from
  a feature to its nearest point of the wire held that need all round the feature. A wire turning on an
  end beside the feature (NET_112 round another wire's end, counted twice on the half-cut) made the disk
  0.06 mm wider than the copper away from the half-cut: on s9 that misplaced a zone and kinked the wire
  (0.6 µm inside, spread `--growth 1.17`), or squeezed it against a via (22 µm, `--via-cost 4.2`).
  Now a passage's stretch is cut where the half-cut sweeps over a corner or an end of a wire, each piece
  its own disk; a piece only drops wires of the nearest half-cut (a wire across a farther one lies away
  from the feature), keeps a wire turning on the feature's own copper (once), and keeps the whole when
  its half-cut runs through a pad. The pieces of one passage, a wire's body round the end it wraps and
  wires ending at one point are one node, the widest (concentric circles have no tangent between). Dev
  spread: places 0 in every variant (0..1 before), the rest unchanged.
- Spread and metrics: `tools/spread.sh` routes the dev set in six variants (via price 3.8 to 4.2,
  price growth 1.17 to 1.23, `--growth` new) and gives per board and in total the median and range;
  every route reports vias, copper and its detour (its nets' taut length against each routed alone on
  the empty board, `Router::alone_lengths`, the ten largest in `detours`), and summaries and BENCH carry
  vias, copper and detour; `run` in `route.json` holds the search's parameters too. Dev spread at
  f46adf1: failed 3 (2..4, all astable), places 0 (0..1: the s9 kink above), vias 578 (562..593),
  detour 1.054 (1.051..1.058), copper 26.7 m; the boards spread little but astable (vias 3..6, detour
  1.25..1.31) and 5x5_1206_led_matrix (vias 37..48).
- The topology in `route.json` (`Router::topology`: per net its paths and chord triangles, failed nets,
  mesh size) with how it was made (`run`: code version from `build.rs`, mesh step, `RB_CORE_OFF` and
  `RB_PIN_NECK`); `rb build` lays it on a fresh router (`set_topology`, the same replay as
  `index_drift`) and builds and checks it without the search, refusing other switches or another mesh.
  Same copper, vias and cuts as the route on s2, s8, s9, astable and a local board (s9: 5 s instead of
  45); every route test writes, reads and rebuilds its topology.
- Structure: the route is finished once (`theory::Finished`: sketch, cut test, construction) and the report
  only writes it, with seconds per stage (`mesh_s`, `check_s`, `build_s`); construction's round limit gone
  (every round moves one zone a step on: in the path, pinned, lost), unsettled zone passes reported
  (`build_unsettled`, none on the full set); `Router::index_drift` rebuilds the indexes from the paths
  and every route test asserts they agree (`RB_CHECK` prints it after straightening); cut contents of
  the empty board computed at the start, not left zero. Full set unchanged, 4 / 0 / 0 / 0, local 0 / 0 / 0 / 0.
- Pin neck-down on by default (`Params::pin_neck`; `RB_PIN_NECK=off` turns it off, `=any` goes below the
  board's minimum). Full set 6 / 0 / 0 / 0 -> 4 / 0 / 0 / 0 (ftdi routes every net), local 0 / 0 / 0 / 0.
- Width rules by courtyard (KiCad's `intersectsCourtyard`) narrow every net of the rule inside the
  courtyard; we narrowed a net only in the courtyards of parts with a pad of it, so a power wire passing a
  resistor's pad kept its full width there, and with `RB_PIN_NECK` its zone there and a via's zone at the
  narrow width overlapped across the wire, never shrunk against each other (test
  `neck_down_in_a_courtyard_of_another_part`). Full set 6 / 0 / 0 / 0 unchanged, local 0 / 0 / 0 / 0; with
  `RB_PIN_NECK` public 4 / 0 / 0 / 0, local 0 / 1 / 2 / 2 -> 0 / 0 / 0 / 0.
- Pin neck-down to the pin's width less a margin each side (the rings' sag, `RING_TOL`, and the band EPS):
  at the pin's own width a 0.3 mm wire on a 0.3 mm pin at 0.5 mm pitch had exactly its clearance to both
  neighbours, and their rounded corners' sag cost 1-6 um. With `RB_PIN_NECK`: public 4 / 4 / 0 / 0 ->
  4 / 0 / 0 / 0 (ftdi clean, every net routed). Before: terminals in a via's copper are that via (in the
  construction and the cut test) and ends are aimed past their first foreign corner on the band's side
  (branch `terminal-via`): full set 8 / 0 / 0 / 0 -> 6 / 0 / 0 / 0.
- Wire ends on copper as thin as the wire: only the copper's middle line holds the whole wire, and the
  end was sought on the way from the exit to the pad's centre, which meets that line only at the centre;
  the wire then ran to the centre between the neighbouring pins. The end is now the deep point nearest the
  exit (test `out_of_a_pin_as_thin_as_the_wire`). Full set unchanged (8 / 0 / 0 / 0, local 0 / 0 / 0 /
  0); ftdi with `RB_PIN_NECK` 11 places, 15 shorts -> 4 places of 1-6 um, 0 shorts.
- The last s10 place (0.148 of 0.19 mm): of the nodes a path does not wrap (an arc over half a turn), the
  one passed with the largest margin went first, and that was a zone the path had failed to hold before
  (pinned) while the neighbours that turned it back stayed; it was then lost, a silent misfit. Pinned
  nodes now go last, the most turned back first. Full set 8 / 1 / 0 / 0 -> 8 / 0 / 0 / 0, local 0 / 0 / 0 /
  0. Tried before and dropped: inserting a cut zone at the path's deepest cut instead of by rank (dev far
  worse); counting lost zones as misfits (the router does not read the construction).
- Failed nets on thin pads (s8, s5, s10): a via site by a pad whose wire ends at its centre left that
  wire no room on a pad thinner than the wire, so the net was dropped; a site now keeps a via's clearance
  off the end disk at a foreign netted pad's centre. A wire's own end wrapped by another wire's body got
  a body zone from it and ran away round it (s10); a body zone round this wire's end copper is no zone of
  it. Full set 15 / 0 / 0 / 0 -> 8 / 1 / 0 / 0 (the place: fixed next), local 0 / 0 / 0 / 0.
- Functional holes closed. A pad whose centre lies in a keepout barring tracks had its wire drawn on into
  the centre through the keepout: the copper a wire may end in is now the pad less the keepouts over it
  (end inset, placement, stub to the centre). The warm start matched vertices by coordinates alone, so a
  part flipped in place got its old paths back on the side it left: a vertex now also needs the same
  kind and the same pad layers. A test each; no board has either case, full set (ab3100f) unchanged,
  15 / 0 / 0 / 0, local 0 / 0 / 0 / 0.
- Cut test, neck-down as the construction lays it: with the additions the test let every wire across a
  cut narrow where either end allows it, the construction only the wire itself (a wire's zone from a
  feature holds the wires between them at their width at that feature, so every construction agrees on
  where they lie). A local board's ground wire passed a pad with a -12 V wire between it and a via: let
  through by the test, drawn 0.04 mm short. Narrowing the stack in the construction instead only moved
  the place (each wire assumed the others packed and narrow, they were not); the test now takes each
  wire's neighbours at their width at their end of the cut and the wire at the narrower of the two.
  Full set (805b4d1): 15 / 0 / 0 / 0, local 0 / 0 / 0 / 0, 328 s.
- Cut test by whole sides: it looked for the features near a point by their vertices in a CUT_R box, so
  a pad or board edge whose side passes near with both ends farther was never cut to; pads and edges are
  now binned by the cells their sides pass. The board edge gets feet from keepout areas (holes) too, not
  only from pads: a mounting hole near a long edge had no edge vertex near it (rp2040-minimal, 0.88 mm),
  and the mesh let a wire into a gap it does not fit (a test: the wire was 0.21 mm short there). On the
  public boards 112 such cuts were missed, none carrying a wire in the final routes: full set (3d848ba)
  unchanged, 15 / 0 / 0 / 0, local 0 / 1 / 0 / 0, 316 s.
- Negotiation: a phase renegotiated only its own nets, so a conflict with a net of an earlier phase was
  settled by this phase's nets alone, detouring round and round; the outcome hung on small changes of the
  mesh. Now every net in a conflict yields, of any phase. With the new topologies a local board's GND
  wire ran away in the construction: a zone the path could not hold even pinned (squeezed against a pad
  zone across the path) came back as a second wrap through a wall to its neighbour on the same pad, the
  squeezed node was dropped, and the two wraps, shrunk apart, met as concentric circles whose tangent runs
  through the centre. Walls with a lost end are skipped; adjacent wraps of one circle merge. Full set
  (a04cfb8): 15 / 0 / 0 / 0, local 0 / 1 / 0 / 0 (a -12V pad 0.264 of 0.3 from GND where the content does
  not fit); routing 1941 -> 318 s (ftdi 1268 -> 118 s, local boards 100-150 -> 5-20 s).
- Holes, footprint rule areas, copper graphics (found by KiCad's DRC on the dev boards, invisible to our
  check): a hole where its pad has no copper (a mounting hole) was no obstacle (rp2040-minimal ran GND
  through MH1, 0.69 mm into it; four public boards had copper in holes); it is now a keepout round the
  hole at the hole clearance, on the layers without its copper. Rule areas inside footprints are
  exported (rp2040's mounting holes). Copper graphics and text are pads of their net or none, one per
  outline (a text the area round it), never a wire's end (short_squeeze shorted to a drawn line, a
  pic-programmer track ran over copper text). Pad outlines are exported outside their arcs at the board's
  arc error: inscribed, plus a fixed 5 um, they missed 8 um of a round pad on a board with a 10 um arc
  error (complex_hierarchy 0.2967 of 0.3). The 5 um stays round pad zones as `GRAZE`, the depth a path
  may pass into a node it drops as only touched (without it trellis-core had six places 4 um short).
  Points closer than KiCad's 1 nm merge (a zero-length track on triangle_problem). The clearance check
  counts copper near holes. Found on the way: `disk_path_keep` shrank overlapping zones on opposite sides
  once, before dropping nodes; a node dropped from between two such zones left them overlapping and the
  wire ran 3.5 um into a pad's clearance (a local board): the shrink now runs before every tangent pass.
  KiCad's DRC on the 16 dev boards with a source: only the board's own items left (a pad too near the
  edge on 5x5, a pour sliver on trellis) and astable's failed nets. Full set (1b739ec): 15 / 0 / 0 / 0
  (astable 6 failed nets instead of 4), local 0 / 0 / 0 / 0. Slower: 1941 s of routing instead of 1506,
  939 -> 1268 s wall (ftdi, now with its mounting and USB holes as obstacles); three local boards take
  2-25 times longer (up to 150 s), ender3 102 -> 6 s. The outlines change the mesh a little and the
  negotiation on dense boards follows: pads exported inscribed give the old times (checked on a local
  board), outlines at 1 um are slower still (more vertices); the cause was the negotiation, below.
- KiCad arcs: tracks were written as polylines, every bend tens of chords, tight circles circumscribed
  (bulging up to EPS toward the next wire). The path marks each chord of an arc with its circle; the
  marks follow it through end stubs, dedup and the width split, and the chords of one circle are drawn as
  one arc on the circle itself (at most half a turn; ends projected on the circle, where a tight polygon's
  vertex lies off it). route.json carries them per track (`arcs`: from, to, start, mid, end); the KiCad
  writer makes `PCB_ARC`s, the clearance check and the end-to-end tests measure the arcs, the width split
  allows for an arc's bulge over its chord. KiCad's DRC on the 16 dev boards with a KiCad source is the
  same with arcs as with the chords (ecc83: 79 segments and 19 arcs). Full set unchanged (60dca33: 13 / 0 / 0 / 0, local 0 / 0 / 0 / 0).
- Unit tests, 38 (were 10): end to end on tiny boards built in the test (`tests/route.rs`: route, build
  the tracks, an exact check of their own by the board's rule tables, and that every routed net is
  connected) for a straight wire, round a foreign pad, squeezed between round pads, round a cutout and a
  keepout, a keepout across one layer, via sites out of a keepout barring vias, a gap for one wire of
  two (one fails, none squeezes in), neck-down inside a courtyard (and none without the rule), a rule
  between two nets in a channel, a net of five pads, top to bottom through a via, pads over each other on
  two layers, the same board twice bit for bit, pour spokes blocked by tracks or keepouts, and the checks
  themselves; `tangent`, `disk_path` (one disk, a dropped disk, a second wrap of a circle), the wall's
  hull depth and the notch at a pressed corner (numbers from a local board), `chords_cross`, `walk_cut`,
  `inner_pt`, segment distances, keepout clearance in the rules. Found on the way: a keepout drawn over
  the board edge broke the mesh (crossing constraints); areas are clipped to the board less half the
  edge clearance.
- Pad and board edges as walls between vertices in the construction, and one width rule everywhere: zones
  were disks at ring vertices, so a wire pressed against an edge by a zone on its other side dipped into
  the notch between two vertex disks (3 um at a pad corner on a local board once mesh edges took a
  wire's width as `min` over their ends, as cuts do). Two zones at the ends of an edge of a pad or the
  board now hold the hull of their disks: a segment of the path deeper into the hull than into either
  disk makes the path wrap the first end again next to the second (a second wrap of the same circle),
  once no zone is cut. Mesh edges now take `min`. Full set unchanged (fe210c3: 13 / 0 / 0 / 0, local 0 / 0 /
  0 / 0; three local boards route a little differently).
- Keepout areas (KiCad rule areas): `no_tracks` is a pad of no net on the area's layers (nothing enters,
  clearance 0; it never joins a group of pads, an overlap is the pad's), `no_vias` drops the via sites
  in it, `no_pour` comes off the pour model; the clearance check counts copper in an area that bars it.
  No board in the set bars tracks or vias: checked on boards with a keepout injected into the exported
  JSON (routes go round it, nothing inside but a wire's start in its own pad copper). Full set
  unchanged (0bee2a5: 13 / 0 / 0 / 0, local 0 / 0 / 0 / 0).
- Board cutouts and every outline (295362d): the mesh, via sites, pour checks and placement read only
  `outline[0][0]`, so cutouts did not exist (ender3-loadcell ran GND through a slot, 90 um past its
  edge). Every ring of every outline is now a constraint ring; on the board means inside an outline and
  outside its cutouts; the cut test takes each ring of the edge as its own feature. Full set unchanged
  otherwise, no edge violations left.
- One width rule for construction (gate): zones on the two sides of a wire shrink toward their radii for
  the minimum width only where one of them lies in a neck-down zone of the wire's net, as the cut test
  lets a wire narrow (min over a cut's ends); the misfit count follows. Full set unchanged (13 / 0 / 0 /
  0, local 0 / 0 / 0 / 0).
- Zones consistent round a feature by a wire's end (6b6933c..53365ea): a wire ending right after it wraps
  a feature was seen by its neighbours only as its end disk, and the half-cut from the feature to them ran
  through the pads the wires end on, so they cut the corner (s5 34 um, s8 four of 1-3 um). The
  construction runs in passes: each wire records the zone it wraps last by each end and the path round
  it; a wire whose half-cut from that feature crosses that path gets a zone of that radius plus the width
  and spacing. Also: a zone the path cannot hold even pinned no longer stops the insertion loop (it hid a
  neighbour's end disk on s10). Full set 13 / 5 / 0 / 0 -> 13 / 0 / 0 / 0, local 0 / 0 / 0 / 0, time
  unchanged. Tried before and dropped: the wire ends' disks as half-cut content (s9 3 deep, 2 shorts);
  zones round the centre of a rounded pad corner (bands wrap the ring's vertices, so passages, sides and
  end caps stopped matching: loops and shorts on through-hole and 1206 boards). Tight arcs bulged up to
  EPS toward the next wire, below KiCad's DRC tolerance; exact since KiCad arcs.
- Repeatability checked (the s9 note of 16 vs 21 places dated from before the core): the dev set run
  twice gives byte-identical output, s9 the same with 1, 3 and all threads. macOS and Windows differ only
  in the last bits of some coordinates (up to 6e-14 mm, the system libm's sin/atan2), never in topology,
  widths or places; a portable libm would make them identical if that ever starts to matter.
- Zones carry their radius for the wire at its minimum width; overlapping zones on the two sides of a
  wire shrink toward those (the wire narrows there) and only their overlap is a misfit, counted before
  the shrink that had hidden it (a 122 um overlap read 0: one zone took the wire at 1.0 by a via outside
  a courtyard, the other at 0.4 by a pad inside). Local 0 / 1 / 0 / 0 -> 0 / 0 / 0 / 0, public unchanged,
  no hidden squeeze left on any board.
- Drawing of necked nets: working width wherever the wide segment clears foreign copper and the tracks
  drawn so far, minimum elsewhere (d336884), replacing the guesses from courtyard contact (`w_seg`) and
  narrow vertices nearby: a wide arc ran into a zone capped for the narrow end. Local 0 / 4 / 0 / 0 ->
  0 / 1 / 0 / 0, public unchanged; power nets of local boards keep 1.7-2.4x more length at full width.
- A pad outline's sag (a rounded corner's chord sagitta) per ring edge and per vertex, not one per pad
  (6fece09): it closed fine-pitch exit lanes on straight sides by microns that are not there. Full set
  13 / 11 / 0 / 0 -> 13 / 5 / 0 / 0 (ftdi 4 -> 0, ender3 2 -> 0), local 0 / 9 / 0 / 0 -> 0 / 4 / 0 / 0.
- Construction fixes after the terminal model (05090bf..64294c8): a closed exit lane takes the end of
  most margin (ftdi 23 -> 4 places); a terminal is as wide as its wire at its own end (a neck-down at the
  other end made a wide wire's end narrow: two deep places on local boards); a zone is cut down only at
  the ends its passage reaches (s8 165 um); passages that reach a wire's fixed end get zones too. The
  clearance check takes KiCad's DRC tolerance (500 nm; KiCad's DRC passed the 0.24 um band misfits at
  exactly fitting BGA ends). Full set 13 / 36 / 1 / 0 -> 13 / 11 / 0 / 0, local 0 / 10 / 0 / 0 -> 0 / 9
  / 0 / 0.
- Exact terminal model (45d9067..ca40d76): a wire's end is fixed from the sketch (`Term`: the disk of
  its width at its own end, in its copper and clear of foreign pads and vias, else the point of most
  margin); other wires' terminals are forbidden zones like obstacles; the cut test runs between features
  and terminals (`End::{V,T}`); the core takes pads' exact clearance (`clr_for`, no wide-wire protrusion
  all round; the search keeps it in `vclr_for`); obstacle zones capped at the wire's ends by the exact
  need, tight arcs circumscribed. The dropped-net set and the zero-flow bulge went. An exit segment as
  part of the terminal was tried and dropped (it closed exit lanes: ender3 37 shorts). Full set 15 / 75
  / 1 / 0 -> 13 / 36 / 1 / 0, local 0 / 11 / 0 / 0 -> 0 / 10 / 0 / 0.
- Core cut test and construction fed by the router's topology (`src/theory.rs`); default since 44193ee.
  Full set: tan 190 / 54 / 20 -> core 124 / 31 / 19 (f33ee5a) -> 113 / 21 / 11 (c34ef96).
- Triage tool (`tools/triage.py`), with band crossings as their own class (898fe5b).
- The cut test as the negotiation oracle, on by default: 113/21/11 -> 106/19/10.
- Additions measured one at a time (see "How it is built").
- Bench history (`tools/history.sh` -> BENCH.md, local boards as counts only).
- Core into `main` (c11b491; old `main` is tag `pre-theory`): the previous geometries (`inflate_tan`,
  `inflate_channel`), their switches and `tan_runs`'s full-width mode removed; router knobs are constants
  (`HIST_UNIT`, `CUT_R`, `ORACLE_ROUNDS`); the route JSON's `rubber` is the sketch's bands. Full run
  unchanged by the cleanup.
- Via sites by the board's rules (f334b7e): a site keeps the largest via clear of pads (pad clearance or
  hole clearance) and of the edge; a quarter-step grid fills free spots near pads. Failed nets 4 -> 0,
  places 104 -> 117 (shallow, fine pitch), deep 19 -> 18.
- Nets still crossing after the oracle reported failed (66dec9d): astable (a Topola test, 5.8 x 7.3 mm;
  never 0 crossings with 300 iterations, cheap vias or a 0.5 mm site step; Freerouting leaves 5 of 16
  connections) 0 failed / 4 shorts -> 3 / 1; full run 0 / 106 / 18 / 12 -> 3 / 103 / 15 / 9.
- Nets across cuts unsafe after the oracle reported failed (36ec339): full run 3 / 103 / 15 / 9 ->
  15 / 83 / 5 / 2 (astable clean; ftdi 13 deep / 8 shorts -> 4 / 2 with 2 nets dropped; s8, s5, s9,
  s10 drop nets over cuts 14-38 um short).
- Dead `pub` code swept: the ray stack (`ray_stack`, `ray_xs`, `edge_stack`), `w_pt`, and the segment
  walk's own-chord mode that only they used; dev unchanged.
- No protrusion of a wide wire at the pads of a dropped net (it has no wire): ftdi 9 / 4 / 2 -> 4 / 0 / 0
  (the D+ loop over U2 was round VPLL's pads, VPLL dropped); dev places 70 -> 67.

Construction and sketch defects fixed (with the board that showed them):
- Zones per passage of a wire, not one disk per vertex (s9 NET_32).
- Zones from the cut test's widths (neck-down rounds started without it).
- A path clearing a zone by passing its feature on the other side: `winds_round` (s9 NET_913).
- A wire end inside a foreign zone moves to `free_end` (ftdi VBUS): ftdi 19/20/14 -> 15/16/8.
- Pad corners shared with another layer's pad ring are obstacles there (`group_on`; s9 NET_51).
- Penetration measured on the passage's stretch only (`part_dist`; s9 NET_32).
- The stub to a notched pad's centre only where its whole width stays in copper (pic-programmer JP1).
- Cancelled crossings cancel innermost first (s9, a82a5bc).
- Zones reach as far as the cut test looks (`CUT_R`; s9 NET_41).
- A half-cut counts the wire's own other passes (s9 NET_96): with the reach 106/19/10 -> 104/19/10.
- A portal circle is tested only against the path round its rank (5x5 ROW3, 99903cb).
- Pads hidden inside their group's outline get their own rings (rp2040 thermal vias, 91782e8).
- Two pieces of one net at the same key: `gap_keys` takes a doubly taken place once (s9 NET_924).
- A runaway wire turned back by zones whose half-cut ends at its terminal (s10 NET_1125).

Earlier (before the core; details in git history and tag `pre-theory`): the strict clearance check
(`tools/clearance.py`, tests in `tools/test_clearance.py`), the bundled test boards in the regression
(`tools/bench.sh`), the s9 ARC_ERR regression, mesh groups only on a shared layer with crossing rings
split, EPS bands per trace in topology and geometry, straightening and backtracks checked for room and
crossings, `cy_all.sh` failing loudly.
