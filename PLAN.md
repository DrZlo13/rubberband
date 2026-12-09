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
