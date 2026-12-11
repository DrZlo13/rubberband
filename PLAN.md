# Plan

Work top to bottom; when an item is done, strike it through (`~~…~~`) in the same commit. Runs: one
board first, the whole set (local test boards + `tools/cy_all.sh`)
only after it succeeds.

## Branch `theory`: a core that implements the theory, our additions on top

Why. The router on `main` implements the theory only in part, and our additions (own copper, two
widths, off-corridor circles) are woven into the cut count and the geometry, so a fix in one place
reshuffles results elsewhere. The theory proves two things we do not get today:

- **Routability** (Leiserson–Maley STOC85 Thm 2; Maley's thesis Thm 6c.1/6c.3, 8b.7; Gao et al.
  SoCG88 Thm 1a): a sketch can be laid out iff every critical cut is safe, flow ≤ capacity.
- **Construction** (Maley 5a–6c, 8b.8, Algorithm R; Gao88 Lemmas 1–4): given a safe sketch, the
  layout follows from the topology, widths and spacings alone: a forbidden zone around every feature
  (its radius from the content of the half-cut from the feature to the wire), each wire the shortest
  path around the zones; the zones are disjoint, so wires never collide.

So with a complete cut test and the proven construction there are no squeezes: every violation is
either an unsafe cut (topology admitted too much) or a bug in the construction. `main` stays as it
is (bug fixes only) and is the baseline: every step is compared with it on the full set.

Decisions: Euclidean metric (arcs, as Gao88). Multi-terminal nets as Steiner trees with explicit
branch points. No octilinear for now.

### Layers

0. **Kept from `main`:** board import, rules, KiCad export, `tools/clearance.py`, `quick.sh`,
   `remote.sh`, placement.
1. **Core (new), only what the theory proves, with its preconditions stated in the code:**
   - Features per layer: points and convex polygons (a non-convex pad is split into convex pieces),
     placed vias as points, the board outline. Each with a width/clearance.
   - Sketch: a wire is a two-terminal path, stored as its reduced crossing sequence over a
     triangulation of the features (immediate back-crossings cancel; Maley Prop 7a.8, Dayan TCS).
   - Canonical form: the rubber band, shortest path through the corridor (funnel, Algorithm W).
   - Cut test: critical cuts from each feature vertex to the closest point of every other feature
     (sides and outline included), shadowed ones dropped (Maley 1F), dominated ones dropped (Yu–Dai
     Cor 4); zero-flow cuts count (feature spacing). Flow = Σ width × entanglement, entanglement =
     minimum crossings over the homotopy class; a wire ending at a cut end is not counted; repeated
     necessary crossings count in full (Maley 4b, pp. 31–32, 114–120, 302–303). Output: unsafe cuts.
   - Construction: forbidden zones from every feature near a wire by its half-cut content, the wire
     the shortest path around them (Gao88; Maley 5a); arcs inscribed with the EPS band.
   - Each piece with unit tests whose answer is known: hand-made sketches, figures from the papers.
2. **Additions, each its own module with its model written down and a switch to turn it off:**
   - Spacing per pair of rules (capacity = length, congestion = Σ s(e_i, e_{i+1}); Maley p. 307,
     a conjecture there).
   - Wire ends inside the own pad (extended terminals: the theory is not finished, Maley pp. 320–326;
     our model: the end may lie anywhere in its copper, to be stated and justified).
   - Neck-down: two widths along one wire (no paper covers it; one rule everywhere, PLAN 0a.3).
   - Same-net pieces side by side sharing copper (stricter without it, so it is an optimisation).
   - Pours, planes.
3. **Search and negotiation** (not in the theory): PathFinder over the sketch, with the core's cut
   test as the oracle instead of the truncated cut set; layer choice and vias as now.

### Multi-terminal nets

A net is a Steiner tree: each tree edge is a two-terminal wire of the core, each branch point a
point terminal shared by three wires (a T-junction). The theory applies as is: point terminals are
allowed, wires ending at a cut end are not counted, degenerate cuts of merged terminals are dropped
(Maley pp. 310, 319). Two pieces of one net side by side count as two wires (stricter than needed,
never wrong). Initial tree: a Steiner tree over the terminals (MST as a fallback). A branch point
moves toward the Weber point of its three pieces without changing topology (UCSC-CRL-91-40);
negotiation may reconnect a piece to another branch. Moving points change the triangulation: the
hard part (SURF's moving points).

### Steps

1. ~~Core cut test and construction fed by the topology of the current router (paths converted to
   sketches). Measure on the full set: how many violations are unsafe cuts, how many construction.
   Compare with `main`.~~ `src/theory.rs`: sketch of hairline rubber bands, the full cut test
   (reported as `unsafe_cuts`, `band_crossings`), construction by forbidden zones with sliding ends
   (default since 44193ee; the previous layout is in tag `pre-theory`). Full set (BENCH.md): tan 190 places / 54
   deep / 20 shorts, core 124 / 31 / 19 (f33ee5a), 117 / 24 / 11 (9b154bf: ftdi and s9 fixes), 113 / 21 / 11
   (c34ef96: s9, s6, pic-programmer); what is left deep is ftdi's unroutable U2 exits, astable's
   unconverged negotiation and s7's topology (all from search), and s8's zero-slack microns, which
   KiCad DRC counts too; `main` before the branch 203 / 71 / 33. Core is worse only on ftdi-jtag-programmer
   (below).
2. ~~Triage tool over the full set~~ `tools/triage.py`. Core on the public boards: construction
   124 places (26 deep), addition 16 (10), topology 10 (1), runaway 13 (12, one wire on s10).
3. ~~The core cut test as the negotiation oracle~~ (`ORACLE_ROUNDS`): after negotiation, unsafe cuts
   raise the history of the triangles along them and their nets are renegotiated, the best state kept.
   Dev set 98/12/6 → 97/12/7 (s7 cleared). Full run (c584647): 126/35/22 vs 125/33/20 without it, so it
   stayed opt-in. After the construction fixes it is better on every board: 113/21/11 → 106/19/10 (s7
   cleared, s10, astable, 5x5_1206_led_matrix), so it is on by default (the switch to turn it off is gone).
   Stopping when a round does not better the state saved no time (ftdi's rounds are cheap) and lost
   5x5_1206_led_matrix, where the history of two rounds clears the cut in the third.
4. Steiner trees with branch points. Tree growth already branches at any tree vertex (pads, vias,
   empty via sites), so T-junctions at mesh vertices exist. Left: a branch in the middle of an edge
   (needs splitting a run) and moving branch points toward the Weber point.
5. Additions one at a time, a full run before and after each. Switches: `RB_CORE_OFF=share,own,neck`.
   Dev set, all on 98/12/6: share off 108/27/19, own off 158/46/27, neck off unchanged. Full set
   (c746fd4, oracle on), all on 106/19/10: share off 112/26/14 (ftdi, s7), own off 216/94/53 (most
   boards), neck off 123/42/26 (only the local boards, the ones with neck-down rules). Each addition
   pays for itself.
6. ~~Bench history~~ `tools/history.sh` → BENCH.md (local boards as counts only).
7. Theory into `main` (the old `main` is tag `pre-theory`, a17f95b). Before the fast-forward, no dead
   code: what the default run never executes goes, measurement switches stay. Found (2026-12-11):
   - ~~Remove~~ (9c4be52): `inflate_tan` and `inflate_channel` with `RB_GEOM` (the two previous geometries);
     `tan_runs`'s full-width mode (`hair = false`: circles of stack radii; only `inflate_tan` used it)
     with its `RB_REACH`, `RB_CH_STEP`, ghosts and squeeze bookkeeping if nothing else needs them; the
     neck-down retry loop in `inflate()` and `RB_NECK` (skipped under the core); `RB_OVERDIAG`
     (channel only).
   - Keep: `RB_CORE_OFF` (switches our additions off; costs nothing, measures each one);
     `RB_PIN_NECK` (neck-down to the pad at fine-pitch pins, `any` below the board minimum as
     Freerouting does on s8: a real mode, off by default because it changes the board's rules);
     `RB_DEBUG_*`, `RB_CHECK`.
   - ~~Decided~~: `RB_ORACLE=0` (negotiation without the cut-test oracle) removed; `RB_HIST_UNIT`,
     `RB_SITE_PAIR`, `RB_CUT_R` are constants (`HIST_UNIT`, `CUT_R` shared with the core,
     `ORACLE_ROUNDS`); `RB_NOSTRAIGHT` removed (straightening always runs).
   - ~~Done~~: the route JSON's `rubber` was the plain funnel (`geometry::rubber`), not the sketch's bands: on
     5x5 they differed at a via. Write the sketch's bands there, so triage (runaway) and pictures look
     at what construction used. Now the sketch's bands; the plain funnel (`rubber`, `funnel`) is gone.
   Dev and the full run unchanged after the cleanup (bc15acf: 0 / 106 / 18 / 12 public). Then
   fast-forward `main`, push with the tag.

Known construction defects (core):
- ~~One disk per vertex cannot hold a zone that belongs to one passage of a wire~~ (s9 NET_32 looping
  round a foreign via past its own pad with NET_3505 in between): zones per passage (each local minimum
  of the distance along the band, checked against the path over its stretch); a zone spares a wire end
  only in that end's own copper; removing a node is vetoed when the band and the bypass wind round it.
- ~~Zones from widths without neck-down while the cut test used them~~ (the neck-down rounds of
  `inflate` started with it off): the core lays out with the cut test's widths.
- ~~A path that clears a zone by passing its feature on the other side~~ (s9 NET_913 past the via
  NET_40 ends at: squeezed between two zones, the path jumped over the via, 0.72 from it with a zone of
  0.6, and crossed NET_40): penetration was the unsigned distance. Now a zone also counts as violated
  when the band and the path over its stretch wind round the feature (`winds_round`, the same test as
  the node-removal veto). Dev 88 / 11 / 5 -> 87 / 10 / 4 (s9 only).
- ~~A wire end where the band leaves its copper, inside a foreign zone~~ (ftdi VBUS leaving a USB-C pad
  through the corner 0.2 from the GND pad's: the path started inside that zone and looped round it,
  shorting GND): an end inside a foreign zone moves to the closest point of its copper at least w/2 deep
  and outside the zones (`free_end`). ftdi 19 / 20 / 14 -> 15 / 16 / 8; dev unchanged.
- ~~Pad corners shared with another layer's pad ring are not obstacles~~ (s9 NET_51 on B.Cu under NET_49
  on F.Cu, 0.004 apart: NET_51's corners lie on NET_49's ring, `owner` is the F.Cu pad, so no zones from
  them and NET_179 passed at 0.107): `is_obstacle` and `obstacle_edges` take the group with copper on
  the layer (`group_on`). Dev 85 / 8 / 3 -> 84 / 7 / 3 (s6, s9).
- ~~A path segment counted for a passage it is not over~~ (s9 NET_32 leaving its pad, round NET_3505's
  via and back past the pad: the segment start -> via ends past the return passage's start, so it
  counted for that passage whole, and the wire's start, inside the return passage's zones of its own
  pad by right, stuck the insertion; the zone that mattered never went in): penetration is measured on
  the part of a segment that falls on the passage's stretch of the band (`part_dist`). Dev 84 / 7 / 3 ->
  83 / 6 / 3 (s9 no deep places left).
- ~~The stub from a wire's end to its pad's centre sticks out of a notched pad~~ (pic-programmer JP1, a
  solder jumper: the centre is 0.15 from the notch, the track 0.5 wide): the stub was drawn where its
  centre line stays in the copper; now only where its whole width does (the end is in its copper
  already). Dev 83 / 6 / 3 -> 82 / 5 / 3.
- ~~Survivors of cancelled crossings in an order no plane picture has~~ (s9 with the rules-based via grid:
  NET_1072 and three nets snaking 20-25 times across one 98 mm obstacle edge through empty sites; the
  per-run stack kept each run's last crossing, NET_1072's at the far end, and the hair bands crossed at
  the via NET_1074): a pair cancels innermost first, once nothing live of another net lies between its
  crossings on the edge (a sibling run of the same net does not hold it). Dev 79 / 3 / 2 -> 78 / 3 / 2;
  full run unchanged (106 / 19 / 10).
- ~~No zone for a feature more than 3 mm from a band~~ (s9 NET_41 passing NET_780's pad at 3.10 with seven
  nets between, which need 3.155): zones reach as far as the cut test looks (`CUT_R`, 5 mm).
- ~~A half-cut that skips the wire's own other pass~~ (s9 NET_96 wrapping the corner of a 0.1 mm pad with
  NET_772 outside it, then passing the same corner again at 0.67: the stack was [NET_772] instead of
  [NET_96, NET_772], one track short): the stack counts every band across the half-cut. With the zone
  reach: dev 78 / 3 / 2 -> 76 / 3 / 2, full run 106 / 19 / 10 -> 104 / 19 / 10 (s9, trellis-core).
- ~~A circle entered by another pass of the same run~~ (5x5 LED matrix with the rules-based via grid: ROW3
  snakes down and back up along a pad, the second pass outside the first at rank 2; the first pass lay
  inside the second's circles, they were inserted, pulling taut dropped them with the foreign via behind
  and the band went round the via on the wrong side): a circle with a place along the run is tested
  against the path between its neighbours by rank only. Old grid unchanged; new grid dev 90 / 7 / 5 ->
  89 / 6 / 4.
- ~~Pads hidden inside their group's outline~~ (rp2040-minimal with the rules-based via grid: thermal vias
  of the exposed pad have back rings inside the front square, the group ring; on the back they were bare
  centres, a track passed 0.025 from a ring): such a pad gets its own ring where no other pad of the group
  covers it. Old grid unchanged; new grid dev 89 / 6 / 4 -> 88 / 5 / 4.
- Via sites by the board's rules (f334b7e): a site keeps the largest via clear of pads by their clearance
  or the hole clearance, and of the edge; a quarter-step grid fills free spots near pads. Full run: failed
  nets 4 -> 0, places 104 -> 117, deep 19 -> 18, shorts 10 -> 12 (astable +2 shorts: the router's
  crossings; ftdi 16 -> 13 deep). The new places are shallow construction on fine pitch (s8, s5, s9).
- ~~astable: negotiation ends with crossings~~ (Topola test, 5.8 x 7.3 mm; 300 iterations, cheaper vias,
  a 0.5 mm site step: never 0 crossings; Freerouting leaves 5 of 16 connections there): likely not
  routable under its rules. Nets still crossing after the oracle are ripped up and reported failed
  (66dec9d): astable 0 failed / 4 shorts -> 3 failed / 1 short; full run 0 / 106 / 18 / 12 -> 3 / 103 /
  15 / 9 public.
- Cuts still unsafe after the oracle (decided 2026-12-11: same rule as crossings). Their content does not
  fit, so the topology is not a routing there: rip up a net of each such cut (the one in most unsafe cuts,
  then the shorter) and report it failed, until every cut is safe. Full run today: 10 topology places
  (astable's last short among them); expect more failed nets and fewer shorts. Measure on dev, then the
  full set.
- (history) astable (Topola test, 5.8 x 7.3 mm, overlapping parts on both sides): the router's negotiation ends
  with crossings (old grid: 4 nets unrouted for lack of sites; new grid: all routed, 4 crossings; a
  0.5 mm step does not help). Triage now names such places `crossing`. A negotiation topic, left for later.
- Zero-slack fine pitch (s8, 0.4 mm BGA, s5): microns short where a track meets its own pad edge.
  `RB_PIN_NECK` necks a track down to the pad's width (not below the board minimum) next to pads
  narrower than it; `RB_PIN_NECK=any` goes below the minimum as well (breaks that rule, like
  Freerouting does on s8): s8 54 / 1 / 0 -> 2 / 0 / 0, 0.1 mm necks against a 0.2 minimum.
  The insertion loop's `break` on a pinned node that still overlaps stays: it stops at those microns.
  Traced on s8 NET_4368 (pads 0.1 mm at 0.4 pitch, track 0.2, clearance 0.2): the wire's end, where
  the band leaves its pad, is 0.003 off the pad's centre line (the band leaves it slanted), so it lies
  inside the corner zone of the neighbour pad (0.347 against 0.352). Giving up the corner zone's
  round-the-pad bulge near the ends (tried: zone radius down to the bulge-free one where an end needs
  it) is wrong: when the neighbour's track leaves its pad parallel to ours the bulge is real and the
  slack is exactly zero; the path then squeezes between the zones above and below its pad and
  cascades (s8 54 / 1 / 0 -> 58 / 11 / 6).
  Future, the exact model: a terminal is its pad plus the disk at the wire's end plus the wire's exit
  segment to its first turn, as one element in construction and in the cut test (needs the exit
  direction, known from the band); the bulge is then where the track really is, not round the pad.
  Days of work on the core (`disk_path` over non-disk elements); only worth it if fine pitch needs it.
- ~~s9 NET_1074 / NET_924: both router paths pass the same point; a topology defect that `conflicts()`
  misses (reported as a band crossing).~~ Two pieces of NET_924 crossed one edge at the same key; the
  midpoint of that key with itself is the key, so the next free place offered there was NET_924's own
  point, and a chord touching another one at an end does not count as crossing it. `gap_keys` takes a
  doubly taken place once. Dev 87 / 10 / 4 -> 85 / 8 / 3 (s9 8 / 4 / 1 -> 6 / 2 / 0, no band crossings).
- ftdi-jtag-programmer: 19 places / 20 deep / 14 shorts under U2 (default: 23 / 4 / 0). Addition
  cuts are all safe there, so it is construction. Traced: a GND wire leaves the exposed pad through a
  GND pin of the 0.5 mm row; the zones of the foreign pins either side (one with VPHY wrapped round
  it, radius 0.95) overlap by 0.06 where the wire leaves its pin, yet no cut reports it. To check: the
  cuts across that gap are blocked by the GND pin's own ring (a wire inside its own copper is not
  seen by cuts through it), and `vclr_for` adds the pad's own trace bulge to the zone.
- ~~s10: one wire (NET_1125) runs away, 13 places.~~ Zones whose half-cut ends at the wire's terminal
  turned it back; dropped (a wire ending at a cut end is not in its flow).

## 0. Finish current work

- ~~Strict check (`tools/clearance.py`) and commit: thread ends, pad side capsules, fan > π,
  ARC_ERR in the mesh, fan circles / cos(FAN/2), `write_route.py` and `export_board.py` for KiCad 10.~~
- s9 regression (Cypress 26/7 → 208/21, 15 shorts on s9): the ARC_ERR arc tolerance in the mesh changes
  the BGA topology (229 vias instead of 191).
  - ~~11 shorts: a thread touching a via site with collinear neighbours got a near-full-circle fan
    (noise sign of a zero turn vs the topology side). Now 197/10, s9 4 shorts.~~
  - ~~A 1 mm via cluster at (197.8, 73.3), NET_183/925/1075, 2 mm deficit: a ray from a pad to a
    thread point at a wrapped via's center crossed our pass twice (before and beyond the via) and took
    the far crossing, counting the via's own stack. Now the last own crossing before the via.
    Cypress 196/6, s9 1 short.~~
  - ~~Left there: 0.25 mm on NET_925 and a short below the vias: a ray to the thread's end at its own
    via center counted NET_1075 beyond it; a thread coming back through its own end's center lost that
    end's side; the via's own net was dropped from its stack even beyond a foreign trace; the stack cap
    by the distance to the thread's ends applied far from them. Cypress 194/4, s9 no shorts (KiCad DRC:
    0 unconnected, 8 clearance places, worst 0.104).~~
  - s10 worst place 0.190 → 0.155 (still not deep): check.
- ~~`tools/cy_all.sh` hides router crashes (`2>/dev/null`) and the check reads stale files: fail
  loudly, delete old output before a run.~~

## 0a. Causes before symptoms (audits 2026-12-09)

Two audits of the math and logic. The deep places fixed on s9 and a local board were real bugs, but the fixes
patch the same holes; and the measurements we judged them by are unreliable. Order:

1. Measurements.
   - ~~`tools/clearance.py`: search window by the largest rule clearance (was a fixed 0.5 mm);
     board edge clearance and copper outside the board; shorts count as deep at any rule; exact
     location (nearest points). Tests: `tools/test_clearance.py`.~~
   - ~~Bundled `test_data` boards into the regression: `tools/bench.sh`.~~ Baseline (f92ede4):
     failed nets 5 (all on `astable_multivibrator`), places 213, deep 101, edge 3. Shorts with no
     failed nets: ender3-loadcell 21, trellis-core 33, ftdi-jtag-programmer 14,
     5x5_1206_led_matrix 8, 3x4_tactswitch_ir_remote 4, pic-programmer 1: the router passes
     crossings silently. ~~Causes: straightening after negotiation checked neither room nor
     crossings; a thread running into its own copper was charged full width (fine-pitch pins never
     converged); the geometry (below).~~ Now the topology ends clean on every board but astable;
     what is left is geometry, counted in `squeezed`. Full set (72b87ee): failed nets 4, places 203,
     deep 71, shorts 33.
   - Unit tests: none in the repo. Start with the audit cases (clearance window, cutout,
     keepout, warm start across layers) and `funnel`, `tangent`, `chords_cross`, `walk_cut`.
   - Found on the bench: ~~(a) the mesh merges pads overlapping in plan into one group and ring
     whatever their layers and nets (an IC on B.Cu over LEDs on F.Cu): edges run through foreign
     pads, a neighbouring pin of another net counts as own. Cross-layer overlaps of different nets:
     s9 184, 5x5_1206_led_matrix 29, astable 6, ftdi 6, s10 2, s6 1. Fix: group only on a shared
     layer; split crossing rings at their intersections so both are constraints; per-layer owner of
     such a vertex.~~ ~~(b) The thread leaving its own pad is replaced by the pad center at the
     portals and can cut a foreign pad next to it (3x4_tactswitch: fine pitch, rounded corner).
     Going by the real own corners then fixes trellis-core (34 deep → 0) and part of ender3
     (29 → 18), but breaks a local board: the fan on two adjacent arc vertices of a rounded corner builds a
     wrong wall (a tiny loop in the corner). Fan first, then this.~~ The new geometry starts the
     trace anywhere in its own copper (a portal open on one side).
2. ~~Same margin in topology and geometry: the geometry adds `EPS` and `1/cos(FAN/2)` to stack
   radii, the topology overflows only at `need > free` (`cap_margin` 0). A cut filled exactly
   squeezes the channel: on s9, 124 of 126 places have a deficit of at most 0.005 mm. Give the
   topology the same margin so that the place count means something.~~ EPS bands per trace in both.
3. One width rule for neck-down: a cut takes `min` over its ends (`cut_content`), a mesh edge
   `max` (`overflow`), the geometry each vertex separately (`stack_radius`). Pick one and use it
   everywhere. Revisit f92ede4 (narrowing a squeezed cross line): it moves back only the wall
   that was decisive before narrowing, not the extremum over all walls, so it can open too much
   room; fix or drop it in favour of the single rule.
4. ~~Stacks from the topological order around the vertex instead of rays to a zero-width thread
   (section 2): `before`, `is_end`, `edge_stack`, `h < vertex_core` are all patches of that.~~
   New geometry (72b87ee): disks on an obstacle triangulation, stacks from the order on its edges.
   Left: vertices just off the corridor (wrap rule) and other obstacles near the path (own clearance
   only) are heuristics; worse than the channel on dual-ipex (6 shorts), two local boards, and deep
   places on Cypress s5, s7–s10 where the channel had none.
5. Functional holes: inner board cutouts and second outlines (`outline[0][0]` everywhere),
   keepout zones (exported, not read), warm start keeps a path on the old layer after a pad flip
   (no layer check of the end pad), vias near the edge (`edge_keep` hardcoded), board edge as a
   wall only at vertices.

Smaller audit items (placement gradient of nested parts, `set_fp` orientation, `core_min` of a
pad without a net, key precision after ~40 bisections, via–via clearance from layer 0 only):
take when touching that code.

## 1. ~~Router: honest deficit instead of the midpoint~~

Written for the previous geometries (channel, tan; removed, tag `pre-theory`). The core's cut test as the
negotiation oracle is that feedback now; what is below is history.

A squeezed portal (`tl < tr`) currently places the trace in the middle. Instead: feedback into the topology.
Squeeze classes (`RB_OVERDIAG`):
1. the topology itself is overfull (negotiation did not converge; straightening overfills cuts);
2. there is no cut (`nocut`: 5 mm cutoff, "blocked", touches a pad);
3. the cut exists and is free, but the channel is squeezed: the cut and channel models disagree.

Survey (2026-12-09, after the s9/s5 fixes): no class 1; class 3 is mostly the first inflate round
before neck-down (gone in the result); the deep ones left were geometry bugs (s9, s5), not missing cuts.
Feedback into topology would have hidden them: look at each remaining squeeze first.

- Collect squeezes as (layer, lv, rv) pairs; if there is no cut, add one (Arc::make_mut on the cutset),
  run another negotiation round from the current state; repeat until geometry finds no new ones.
- Class 3: investigate the discrepancy rather than papering over it with cuts.
- Straightening: check cuts on each flip (currently on a test board: "cuts 0 → 3" after straightening).

## 2. Router: remaining patches

- Cuts on demand instead of the 5 mm cutoff (`CUT_R`).
- Straightening: batched flips instead of requiring "the innermost one", prove termination;
  remove pass limits.
- `wrapped_by_other`: check whether it is needed with cuts.
- Channel constants (`REACH` 8 mm etc.): derive or justify.
- The rules "own vertex holds only through other nets' traces", replacing own portals with the pad
  center, cutting a loop at its own pad: justify (theorem) or replace.
- Stacks by a ray to a zero-width thread degenerate where the thread passes a vertex's center
  (U-turns, touching). Heuristics added for s9, to justify or replace with stacks taken from the
  topological order around the vertex: a ray through the copper of a wrapped vertex
  (`h < vertex_core`); truncating the stack only at our own end, the old fallback at a wrapped vertex
  (chosen after a regression on the local boards); the stack cap by the distance to the thread's
  ends only on cross lines nearer the end.
- PathFinder: a lower bound, compare against it.
- Shorts: s10 (2, topological crossing that negotiation does not remove), ~~s5 (1: a loop that
  reached a corner of its own end pad was not cut, only one through the pad center)~~, ~~s8 (1: a
  backtrack through an edge and straight back stayed in the path; now cancelled after straightening)~~.
  s10 shows no shorts now (at clearance 0.19).
- Nondeterminism (s9: 16 and 21 places with the same settings).

## 3. Routing quality (from another model's review of a test board)

- Ground integrity: cost of cutting the plane in negotiation (a track on a pour layer is expensive
  if it splits ground); a "largest ground piece, mm²" metric in the check.
- Stitching: a ground pin gets a via into the plane nearby; fewer GND tracks.
- Distributing room in channels: after the clearance check, spread traces apart (maximum rather than
  minimum clearance). This also removes squeezes cut to the bone.
- Forbid crossing of the rails (±12 V): a net-pair constraint in the topology.
- 45/90° on top of the topology: the user's decision, not doing it for now.
- Intermediate widths on stubs (currently two: working and necked-down): minor.

## 4. Router moves parts

Placement and routing together. The topology is invariant under moving a part as long as its pads
do not pass through other nets' threads; cuts give the direction: an overfull one pushes parts apart
along it, one with slack pulls them closer; thread tension pulls toward connected parts.

Loop: topology → shifts/rotations from deficits, slack and tension (no courtyard overlap, step
small enough that no pad jumps through a thread, otherwise a flip as in straightening) → new mesh
and transfer of paths preserving homotopy (a path is a sequence of obstacle sides) →
negotiation → repeat.

- Transferring paths to a new mesh (the main difficulty: the mesh is currently built once).
- Shifts from cuts and threads; placer constraints (`place`).
- Initial placement comes from the placer (surrogate on the 5090, on request).

## 5. Cypress

After 1–2: s9 (14 places), s7, s8, s2.

## 6. Test set (`test_data/`)

- 2-layer first: the bundled `1layer/`, `2layer/` and `cypress/` boards, then extended `bm*`,
  `discretesim-hwtest`, `stickhub`.
- Multilayer signal (`bm9`, `bm10`, extended): more than 2 layers, through vias only.
- Inner planes: treat an inner layer as a plane when it is typed `power` *or* carries a large
  zone (most real boards keep In1/In2 typed `signal` with a GND/supply pour); vias into the
  plane instead of routing. Start from `trellis-core`, `dual-ipex-csi-interposer`.
