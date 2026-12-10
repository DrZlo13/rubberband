# Plan

Work top to bottom; when an item is done, strike it through (`~~…~~`) in the same commit. Runs: one
board first, the whole set (local test boards + `tools/cy_all.sh`)
only after it succeeds.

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

## 1. Router: honest deficit instead of the midpoint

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

- Cuts on demand instead of the 5 mm cutoff (`RB_CUT_R`).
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
