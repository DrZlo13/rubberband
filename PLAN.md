# Plan

Work top to bottom; when an item is done, move it to "Done" with its numbers in the same commit. Runs:
one board first, then the dev set (`SET=dev tools/quick.sh`), the full set (`tools/remote.sh`) once a
change is finished; totals go to BENCH.md. No dead code: a superseded path goes with its switches (old
states are in git; the router before the core is tag `pre-theory`).

## Where we are

Full run 36ec339 (BENCH.md): 29 public boards 15 failed nets / 83 places / 5 deep / 2 shorts; 5 local
boards 0 / 11 / 0 / 0. Failed nets are honest now: nets left crossing or across unsafe cuts are dropped
rather than shorted (astable 4, s8 5, ftdi 2, s10 2, s5 1, s9 1; most over cuts 14-38 um short at fine
pitch, item 3). `main` before the core (tag `pre-theory`): 4 / 169 / 47 / 18
and 0 / 21 / 7 / 2.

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
   neck off 123/42/26: each pays for itself. `RB_PIN_NECK` (off by default): neck-down to the pad's
   width at fine-pitch pins, `=any` below the board minimum as Freerouting does.
3. **Search** (`src/router.rs`, not in the theory): mesh with via sites by the board's rules
   (`src/mesh.rs`), PathFinder negotiation, straightening, the core's cut test as the oracle
   (`ORACLE_ROUNDS`); nets still crossing afterwards are ripped up and reported failed.

Multi-terminal nets are Steiner trees: each tree edge a two-terminal wire, each branch point a point
terminal shared by three wires. The theory applies as is (point terminals allowed, wires ending at a cut
end not counted, Maley pp. 310, 319).

## Open, in order

1. **A wire leaving its own pad is not tested**: the cut test skips the half-cuts at a wire's terminal,
   while the construction's zones see them. On ftdi (before the dropped-net fix) the D+ exit between
   its pad's neighbours was 5 um short, no cut said so, and the construction, with two zones at the same
   place along the band (both project onto its start), wound a loop over two pads: 2 shorts. To do:
   test the exit (the terminal's own copper edge to the features beside it), and order zones at the same
   place so a misfit stays a shallow place, not a loop. ftdi now: 4 places of 1 um, 2 nets dropped.
2. **Zero slack at fine pitch** (s8 0.4 mm BGA, s5, s9; most of the remaining places, all shallow):
   microns short where a track leaves its own pad. Traced on s8 NET_4368 (pads 0.1 mm at 0.4 pitch, track
   0.2, clearance 0.2): the band leaves its pad 0.003 off the pad's centre line, so the wire's end lies
   inside the neighbour pad's corner zone (0.347 against 0.352). Dropping the corner zone's bulge near the
   ends is wrong (when the neighbour's track leaves parallel the bulge is real; tried: s8 54/1/0 ->
   58/11/6). The exact model: a terminal is its pad plus the disk at the wire's end plus the exit segment
   to its first turn, one element in construction and in the cut test; days of work on the core
   (`disk_path` over non-disk elements). `RB_PIN_NECK=any` clears s8 (54/1/0 -> 2/0/0) by breaking the
   board's minimum width.
3. **One width rule for neck-down**: a cut takes `min` over its ends (`cut_content`), a mesh edge `max`
   (`overflow`), construction each vertex (`w_at`). Pick one and use it everywhere.
4. **Nondeterminism** (s9 gave 16 and 21 places with the same settings): find the source (hash order,
   parallel reductions) and make runs repeatable.
5. **Unit tests**: 10 in the repo. Hand-made sketches with known answers for the core (cut test,
   construction), the audit cases (clearance window, cutout, keepout, warm start across layers), and
   `tangent`, `chords_cross`, `walk_cut`, `disk_path`.
6. **Functional holes**: inner board cutouts and second outlines (`outline[0][0]` everywhere), keepout
   zones (exported, not read), warm start keeps a path on the old layer after a pad flip, the board edge
   as a wall only at vertices. Smaller (take when touching that code): placement gradient of nested parts,
   `set_fp` orientation, `core_min` of a pad without a net, key precision after ~40 bisections, via–via
   clearance from layer 0 only.
7. **Steiner trees**: growth already branches at any tree vertex (pads, vias, empty sites). Left: a branch
   in the middle of an edge (needs splitting a run) and moving branch points toward the Weber point
   without changing topology (UCSC-CRL-91-40); moving points change the triangulation.
8. **Router, justify or replace**: cuts on demand instead of the `CUT_R` (5 mm) cutoff; straightening
    with batched flips and a termination proof instead of "the innermost one" and pass limits;
    `wrapped_by_other` (needed with cuts?); a PathFinder lower bound to compare against.
9. **Routing quality**: ground integrity (cost of splitting a plane; a "largest ground piece, mm²"
    metric), stitching vias at ground pins, spreading traces in channels (maximum rather than minimum
    clearance), forbidding crossings of rail pairs (a net-pair constraint), intermediate stub widths.
    45/90° on top of the topology: the user's decision, not now.
10. **The router moves parts**: the topology is invariant under moving a part while its pads pass no
    other net's thread; overfull cuts push parts apart, slack and thread tension pull them together.
    Loop: topology -> shifts -> new mesh with paths transferred by homotopy (the hard part: the mesh is
    built once now) -> negotiation. Initial placement from the placer (surrogate on the 5090, on request).
11. **Test set**: extended 2-layer boards (`bm*`, `discretesim-hwtest`, `stickhub`); multilayer signal
    (`bm9`, `bm10`, through vias only); inner planes (an inner layer typed `power` or carrying a large
    zone: vias into the plane instead of routing; start from `trellis-core`, `dual-ipex-csi-interposer`).

## Done

Numbers are public boards failed / places / deep / shorts unless said otherwise; dev is the dev set.

Core and its integration:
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
