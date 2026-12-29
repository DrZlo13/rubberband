// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Placement: component moves scored by a full topological routing.
//!
//! A candidate's cost is what the router achieved on it: unrouted nets, remaining conflicts,
//! vias, length. A move (shift, rotation, swap of identical packages) is checked for legality
//! (courtyard on its side, pad clearances, board edge, area rules) and then scored. Candidates
//! of one round are scored in parallel, each with its own mesh and router.

use crate::fm::Portable;
use crate::board::{Board, Pt};
use crate::geom::*;
use crate::mesh::{self, Mesh, MeshOptions};
use crate::router::{Params, Router};
use crate::rules;
use rayon::prelude::*;
use std::sync::Arc;

#[derive(Clone, Debug)]
pub enum Move {
    Shift { fp: usize, dx: f64, dy: f64 },
    Rotate { fp: usize, deg: f64 },
    Swap { a: usize, b: usize },
    /// flip to the other board side (in place, like "Flip" in KiCad: mirror in x)
    Flip { fp: usize },
}

impl Move {
    pub fn describe(&self, b: &Board) -> String {
        match *self {
            Move::Shift { fp, dx, dy } => format!("{} shift ({dx:+.2}, {dy:+.2})", b.footprints[fp].reference),
            Move::Rotate { fp, deg } => format!("{} rotate {deg:+.0}°", b.footprints[fp].reference),
            Move::Swap { a, b: c } => format!("{} ⇄ {}", b.footprints[a].reference, b.footprints[c].reference),
            Move::Flip { fp } => format!("{} to {}", b.footprints[fp].reference, if b.footprints[fp].side == "F" { "bottom" } else { "top" }),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Eval {
    pub score: f64,
    pub failed: usize,
    pub conflicts: usize,
    pub vias: usize,
    pub pour_vias: usize,
    pub length: f64,
    pub pour_length: f64,
    pub starved: usize,
}

impl Eval {
    pub fn line(&self) -> String {
        format!(
            "score {:.1}: failed {}, conflicts {}, starved {}, vias {}+{}, length {:.0}+{:.0} mm",
            self.score,
            self.failed,
            self.conflicts,
            self.starved,
            self.vias - self.pour_vias,
            self.pour_vias,
            self.length - self.pour_length,
            self.pour_length
        )
    }
}

pub fn glob(pat: &str, s: &str) -> bool {
    match pat.split_once('*') {
        None => pat == s,
        Some((head, rest)) => {
            if !s.starts_with(head) {
                return false;
            }
            let s = &s[head.len()..];
            if rest.is_empty() {
                return true;
            }
            (0..=s.len()).filter(|&i| s.is_char_boundary(i)).any(|i| glob(rest, &s[i..]))
        }
    }
}

/// Reposition a footprint: new position and orientation; pads and courtyard follow.
pub fn set_fp(b: &mut Board, i: usize, pos: Pt, orientation: f64) {
    let fp = &b.footprints[i];
    let (old, delta) = (fp.pos, orientation - fp.orientation);
    let tr = |p: Pt| -> Pt {
        let q = rotate_kicad(p, old, delta);
        [q[0] + pos[0] - old[0], q[1] + pos[1] - old[1]]
    };
    let pads = fp.pads.clone();
    for pi in pads {
        let pad = &mut b.pads[pi];
        pad.pos = tr(pad.pos);
        for polys in pad.shapes.values_mut() {
            for poly in polys.iter_mut() {
                for ring in poly.iter_mut() {
                    for p in ring.iter_mut() {
                        *p = tr(*p);
                    }
                }
            }
        }
    }
    let fp = &mut b.footprints[i];
    for poly in fp.courtyard.iter_mut() {
        for ring in poly.iter_mut() {
            for p in ring.iter_mut() {
                *p = tr(*p);
            }
        }
    }
    fp.pos = pos;
    let mut o = orientation % 360.0;
    if o > 180.0 {
        o -= 360.0;
    }
    if o <= -180.0 {
        o += 360.0;
    }
    fp.orientation = o;
}

fn swap_side(l: &str) -> String {
    if let Some(r) = l.strip_prefix("F.") {
        format!("B.{r}")
    } else if let Some(r) = l.strip_prefix("B.") {
        format!("F.{r}")
    } else {
        l.to_string()
    }
}

fn norm_deg(o: f64) -> f64 {
    let mut o = o % 360.0;
    if o > 180.0 {
        o -= 360.0;
    }
    if o <= -180.0 {
        o += 360.0;
    }
    o
}

/// Flip a footprint to the other side, like KiCad `Flip(pos, LEFT_RIGHT)`:
/// x' = 2·cx − x, layers F.* ↔ B.*, orientation θ' = 180° − θ (checked against pcbnew).
pub fn flip_fp(b: &mut Board, i: usize) {
    let c = b.footprints[i].pos;
    let mx = |p: Pt| -> Pt { [2.0 * c[0] - p[0], p[1]] };
    let pads = b.footprints[i].pads.clone();
    for pi in pads {
        let pad = &mut b.pads[pi];
        pad.pos = mx(pad.pos);
        pad.layers = pad.layers.iter().map(|l| swap_side(l)).collect();
        let shapes = std::mem::take(&mut pad.shapes);
        pad.shapes = shapes
            .into_iter()
            .map(|(l, polys)| {
                let polys = polys
                    .into_iter()
                    .map(|poly| poly.into_iter().map(|ring| ring.into_iter().rev().map(mx).collect()).collect())
                    .collect();
                (swap_side(&l), polys)
            })
            .collect();
        pad.orientation = norm_deg(180.0 - pad.orientation);
    }
    let fp = &mut b.footprints[i];
    for poly in fp.courtyard.iter_mut() {
        for ring in poly.iter_mut() {
            *ring = ring.iter().rev().map(|&p| mx(p)).collect();
        }
    }
    fp.side = if fp.side == "F" { "B".into() } else { "F".into() };
    fp.orientation = norm_deg(180.0 - fp.orientation);
}

pub fn apply(b: &Board, mv: &Move) -> Board {
    let mut nb = b.clone();
    match *mv {
        Move::Shift { fp, dx, dy } => {
            let f = &b.footprints[fp];
            set_fp(&mut nb, fp, [f.pos[0] + dx, f.pos[1] + dy], f.orientation);
        }
        Move::Rotate { fp, deg } => {
            let f = &b.footprints[fp];
            set_fp(&mut nb, fp, f.pos, f.orientation + deg);
        }
        Move::Swap { a, b: c } => {
            let (fa, fc) = (&b.footprints[a], &b.footprints[c]);
            set_fp(&mut nb, a, fc.pos, fc.orientation);
            set_fp(&mut nb, c, fa.pos, fa.orientation);
        }
        Move::Flip { fp } => flip_fp(&mut nb, fp),
    }
    nb
}

fn moved(mv: &Move) -> Vec<usize> {
    match *mv {
        Move::Shift { fp, .. } | Move::Rotate { fp, .. } | Move::Flip { fp } => vec![fp],
        Move::Swap { a, b } => vec![a, b],
    }
}

fn pad_ring(b: &Board, pi: usize) -> Option<&Vec<Pt>> {
    b.pads[pi].shapes.values().next().map(|p| &p[0][0])
}

/// Whether the positions of the moved footprints are legal.
pub fn legal(b: &Board, fps: &[usize], pad_clear: &[f64]) -> bool {
    let edge = b.edge_rings();
    for &i in fps {
        let fp = &b.footprints[i];
        for c in &fp.courtyard {
            if c[0].iter().any(|&p| !b.on_board(p)) {
                return false;
            }
        }
        // courtyard against others on the same side
        for (j, other) in b.footprints.iter().enumerate() {
            if j == i || other.side != fp.side {
                continue;
            }
            if fp.courtyard.iter().any(|c| other.courtyard.iter().any(|o| rings_overlap(&c[0], &o[0]))) {
                return false;
            }
        }
        // through-hole terminals must not fall into a courtyard on either side
        // (pth_inside_courtyard)
        for (j, other) in b.footprints.iter().enumerate() {
            if j == i {
                continue;
            }
            let tht_in = |f: &crate::board::Footprint, crt: &crate::board::Footprint| {
                f.pads.iter().filter(|&&pi| b.pads[pi].drill > 0.0).any(|&pi| {
                    // KiCad checks the hole, not the pad copper
                    let (c0, r) = (b.pads[pi].pos, b.pads[pi].drill / 2.0);
                    crt.courtyard.iter().any(|c| in_ring(c0, &c[0]) || ring_dist(c0, &c[0]) < r)
                })
            };
            if tht_in(other, fp) || tht_in(fp, other) {
                return false;
            }
        }
        // pads: board edge and foreign pads on shared layers
        for &pi in &fp.pads {
            let Some(ring) = pad_ring(b, pi) else { continue };
            if ring.iter().any(|&p| !b.on_board(p) || edge.iter().any(|e| ring_dist(p, e) < b.rules.edge_clearance)) {
                return false;
            }
            let pa = &b.pads[pi];
            let ba = bbox(ring);
            for (pj, pb) in b.pads.iter().enumerate() {
                if fp.pads.contains(&pj) || !pa.shapes.keys().any(|l| pb.shapes.contains_key(l)) {
                    continue;
                }
                if !pa.net.is_empty() && pa.net == pb.net {
                    continue;
                }
                let Some(rb) = pad_ring(b, pj) else { continue };
                let need = pad_clear[pi].max(pad_clear[pj]);
                let bb = bbox(rb);
                if ba[0] - need > bb[2] || bb[0] - need > ba[2] || ba[1] - need > bb[3] || bb[1] - need > ba[3] {
                    continue;
                }
                if rings_dist(ring, rb) < need {
                    return false;
                }
            }
        }
    }
    true
}

pub struct Evaluator {
    pub params: Params,
    pub mesh: MeshOptions,
    /// cost of a conflict and of an unrouted net, in mm of length
    pub conflict_cost: f64,
    pub fail_cost: f64,
    /// cost of a "starved" pad (the pour reaches it with a single spoke); 0: not counted
    pub starved_cost: f64,
}

impl Evaluator {
    pub fn route(&self, b: &Board) -> Option<(Arc<Mesh>, Router)> {
        self.route_bounded(b, None, None)
    }

    fn route_bounded(&self, b: &Board, bound: Option<f64>, parent: Option<&Router>) -> Option<(Arc<Mesh>, Router)> {
        let m = Arc::new(mesh::build(b, &self.mesh).ok()?);
        let mut r = Router::new(m.clone(), b, self.params.clone());
        r.abort_above = bound;
        if let Some(pr) = parent {
            r.warm(pr);
        }
        let _ = r.run(&mut |_| {});
        Some((m, r))
    }

    pub fn eval(&self, b: &Board) -> Option<Eval> {
        self.eval_bounded(b, None)
    }

    /// Scoring with a bound: a candidate that is certainly no better than `bound` is not scored
    /// to the end; the cost is then inexact but not below `bound`.
    pub fn eval_bounded(&self, b: &Board, bound: Option<f64>) -> Option<Eval> {
        self.eval_warm(b, bound, None).map(|x| x.0)
    }

    /// Scoring with a bound and a warm start from the `parent` routing; also returns the routing.
    pub fn eval_warm(&self, b: &Board, bound: Option<f64>, parent: Option<&Router>) -> Option<(Eval, Router)> {
        let (m, r) = self.route_bounded(b, bound, parent)?;
        let mut e = self.score(&r);
        if r.aborted {
            e.score = e.score.max(bound.unwrap_or(f64::INFINITY));
            return Some((e, r));
        }
        if self.starved_cost > 0.0 {
            e.starved = starved_count(b, &m, &r);
            e.score += e.starved as f64 * self.starved_cost;
        }
        Some((e, r))
    }

    pub fn score(&self, r: &Router) -> Eval {
        let c = r.conflicts();
        let failed = r.failed.len();
        let vias = r.vias.iter().flatten().count();
        let pour_vias = r.vias.iter().flatten().filter(|&&n| r.pour[n as usize]).count();
        let length = r.total_length();
        let pour_length: f64 = (0..r.pour.len()).filter(|&n| r.pour[n]).map(|n| r.net_length(n)).sum();
        let p = &self.params;
        let conflicts = c.tris.len() + c.edges.len() + c.cuts.len();
        let score = (length - pour_length)
            + pour_length * p.pour_discount
            + (vias - pour_vias) as f64 * p.via_cost
            + pour_vias as f64 * p.via_cost * p.pour_via_factor
            + conflicts as f64 * self.conflict_cost
            + failed as f64 * self.fail_cost;
        Eval { score, failed, conflicts, vias, pour_vias, length, pour_length, starved: 0 }
    }
}

/// "Starved" pads from a rough routing (the pour model, `crate::pour`).
pub fn starved_count(b: &Board, m: &Mesh, r: &Router) -> usize {
    let sk = r.sketch();
    let wires = sk.iter().map(|(n, l, pts)| (m.net_names[*n].as_str(), m.layers[*l].as_str(), r.width[*n], pts.clone())).collect();
    let vias = r.vias.iter().enumerate()
        .filter_map(|(v, n)| n.map(|n| (m.net_names[n as usize].as_str(), m.xy[v], r.via_size(v, n as usize))))
        .collect();
    crate::pour::check(b, &crate::pour::Copper { wires, vias }, &r.fills).starved.len()
}

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
    fn pick<T: Copy>(&mut self, v: &[T]) -> T {
        v[self.below(v.len())]
    }
}

#[derive(Clone)]
pub struct SearchOptions {
    pub fixed: Vec<String>,
    pub fixed_lib: Vec<String>,
    pub rounds: usize,
    pub candidates: usize,
    pub patience: usize,
    pub seed: u64,
    /// flipping to the other side is allowed
    pub flip: bool,
    /// abort scoring of candidates that are certainly losing
    pub bound: bool,
    /// warm start: a candidate inherits paths from the routing of the current placement
    pub warm: bool,
}

pub fn movable(b: &Board, o: &SearchOptions) -> Vec<usize> {
    (0..b.footprints.len())
        .filter(|&i| {
            let f = &b.footprints[i];
            !f.locked && !o.fixed.iter().any(|p| glob(p, &f.reference)) && !o.fixed_lib.iter().any(|p| glob(p, &f.lib))
        })
        .collect()
}

fn random_move(b: &Board, mov: &[usize], rng: &mut Rng, flip: bool) -> Move {
    const STEPS: [f64; 8] = [-2.0, -1.0, -0.5, -0.25, 0.25, 0.5, 1.0, 2.0];
    let fp = rng.pick(mov);
    match rng.below(10) {
        0..=5 => {
            let (dx, dy) = match rng.below(3) {
                0 => (rng.pick(&STEPS), 0.0),
                1 => (0.0, rng.pick(&STEPS)),
                _ => (rng.pick(&STEPS), rng.pick(&STEPS)),
            };
            Move::Shift { fp, dx, dy }
        }
        6..=7 => Move::Rotate { fp, deg: rng.pick(&[90.0, -90.0, 180.0]) },
        9 if flip => Move::Flip { fp },
        _ => {
            let same: Vec<usize> = mov
                .iter()
                .copied()
                .filter(|&j| j != fp && b.footprints[j].lib == b.footprints[fp].lib && b.footprints[j].side == b.footprints[fp].side)
                .collect();
            if same.is_empty() { Move::Rotate { fp, deg: 180.0 } } else { Move::Swap { a: fp, b: rng.pick(&same) } }
        }
    }
}

pub struct Outcome {
    pub board: Board,
    pub start: Eval,
    pub best: Eval,
    pub accepted: Vec<String>,
}

pub fn search(b0: &Board, ev: &Evaluator, o: &SearchOptions, log: &mut dyn FnMut(&str)) -> anyhow::Result<Outcome> {
    let pad_clear = rules::pad_clearances(b0);
    let mov = movable(b0, o);
    anyhow::ensure!(!mov.is_empty(), "nothing to move");
    log(&format!(
        "movable {} of {}; fixed: {}",
        mov.len(),
        b0.footprints.len(),
        b0.footprints.iter().enumerate().filter(|(i, _)| !mov.contains(i)).map(|(_, f)| f.reference.as_str()).collect::<Vec<_>>().join(" ")
    ));
    let (start, r0) = ev.eval_warm(b0, None, None).ok_or_else(|| anyhow::anyhow!("the initial placement does not route"))?;
    log(&format!("start {}", start.line()));
    let mut cur = b0.clone();
    let mut cur_ev = start.clone();
    let mut cur_r = r0;
    let mut accepted = Vec::new();
    let mut stall = 0;
    let mut rng = Rng(o.seed.max(1));
    for round in 0..o.rounds {
        let t0 = std::time::Instant::now();
        // candidates: legal moves
        let mut cands: Vec<(Move, Board)> = Vec::new();
        let mut tries = 0;
        while cands.len() < o.candidates && tries < o.candidates * 50 {
            tries += 1;
            let mv = random_move(&cur, &mov, &mut rng, o.flip);
            let nb = apply(&cur, &mv);
            if legal(&nb, &moved(&mv), &pad_clear) {
                cands.push((mv, nb));
            }
        }
        let te = std::time::Instant::now();
        let parent = o.warm.then_some(&cur_r);
        let timed: Vec<(Option<(Eval, Router)>, f64)> = cands
            .par_iter()
            .map(|(_, nb)| {
                let t = std::time::Instant::now();
                (ev.eval_warm(nb, o.bound.then_some(cur_ev.score), parent), t.elapsed().as_secs_f64())
            })
            .collect();
        if std::env::var("RB_PROF").is_ok() {
            let wall = te.elapsed().as_secs_f64();
            let sum: f64 = timed.iter().map(|x| x.1).sum();
            let mx = timed.iter().map(|x| x.1).fold(0.0, f64::max);
            log(&format!("prof: {} cand, wall {wall:.2}, cpu {sum:.2}, max {mx:.2}, eff {:.0}%", timed.len(), 100.0 * sum / (wall * rayon::current_num_threads() as f64)));
        }
        let mut evals: Vec<Option<(Eval, Router)>> = timed.into_iter().map(|x| x.0).collect();
        let best = evals
            .iter()
            .enumerate()
            .filter_map(|(i, e)| e.as_ref().map(|e| (i, &e.0)))
            .min_by(|a, b| a.1.score.total_cmp(&b.1.score));
        let secs = t0.elapsed().as_secs_f64();
        match best {
            Some((i, e)) if e.score < cur_ev.score - 0.05 => {
                let desc = cands[i].0.describe(&cur);
                log(&format!("round {round} ({} cand, {secs:.1} s): {desc} → {}", cands.len(), e.line()));
                accepted.push(desc);
                cur = cands[i].1.clone();
                cur_ev = e.clone();
                cur_r = evals[i].take().unwrap().1;
                stall = 0;
            }
            _ => {
                stall += 1;
                log(&format!("round {round} ({} cand, {secs:.1} s): no improvement ({stall}/{})", cands.len(), o.patience));
                if stall >= o.patience {
                    break;
                }
            }
        }
    }
    Ok(Outcome { board: cur, start, best: cur_ev, accepted })
}

/// Forces on footprints from the current routing: trace tension at terminals plus pressure
/// from overloaded edges (pushes parts apart on both sides of a narrow edge).
pub fn forces(b: &Board, m: &Mesh, r: &Router, pressure_weight: f64) -> Vec<Pt> {
    let by_ref: std::collections::HashMap<&str, usize> =
        b.footprints.iter().enumerate().map(|(i, f)| (f.reference.as_str(), i)).collect();
    let fp_of_pad: Vec<Option<usize>> = m.pads.iter().map(|p| by_ref.get(p.reference.as_str()).copied()).collect();
    let mut f = vec![[0.0, 0.0]; b.footprints.len()];
    for (pi, t) in r.pad_tension().iter().enumerate() {
        if let Some(i) = fp_of_pad[pi] {
            f[i][0] += t[0];
            f[i][1] += t[1];
        }
    }
    let owner_fp = |v: usize| m.owner[v].and_then(|p| fp_of_pad[p]);
    for (_, e, price) in r.edge_pressure(0.7) {
        let [a, c] = m.edges[e];
        let (pa, pc) = (m.xy[a], m.xy[c]);
        let d = dist(pa, pc).max(1e-6);
        let u = [(pc[0] - pa[0]) / d, (pc[1] - pa[1]) / d];
        let k = price * pressure_weight;
        let (fa, fc) = (owner_fp(a), owner_fp(c));
        if fa == fc {
            continue;
        }
        if let Some(i) = fa {
            f[i][0] -= u[0] * k;
            f[i][1] -= u[1] * k;
        }
        if let Some(i) = fc {
            f[i][0] += u[0] * k;
            f[i][1] += u[1] * k;
        }
    }
    f
}

/// Force phase: all movable parts step along the forces at once; the step size is tuned in
/// parallel (several scales) and the best variant is accepted if the cost dropped.
pub fn force_phase(
    b0: &Board,
    ev: &Evaluator,
    o: &SearchOptions,
    iters: usize,
    pressure_weight: f64,
    log: &mut dyn FnMut(&str),
) -> anyhow::Result<(Board, Eval, Eval)> {
    let pad_clear = rules::pad_clearances(b0);
    let mov = movable(b0, o);
    let start = ev.eval(b0).ok_or_else(|| anyhow::anyhow!("the initial placement does not route"))?;
    log(&format!("forces start {}", start.line()));
    let mut cur = b0.clone();
    let mut cur_ev = start.clone();
    let mut stall = 0;
    for it in 0..iters {
        let t0 = std::time::Instant::now();
        let Some((m, r)) = ev.route(&cur) else { break };
        let f = forces(&cur, &m, &r, pressure_weight);
        let fmax = mov.iter().map(|&i| f[i][0].phypot(f[i][1])).fold(0.0, f64::max);
        if fmax < 1e-9 {
            break;
        }
        let mut order = mov.clone();
        order.sort_by(|&a, &c| f[c][0].phypot(f[c][1]).total_cmp(&f[a][0].phypot(f[a][1])));
        let mut grid = Vec::new();
        for k in [3usize, 8, 20, usize::MAX] {
            for s in [0.1, 0.25, 0.5, 1.0] {
                grid.push((k.min(order.len()), s));
            }
        }
        grid.dedup();
        let cands: Vec<(f64, Board, usize)> = grid
            .par_iter()
            .map(|&(k, s): &(usize, f64)| {
                let mut nb = cur.clone();
                let mut moved = 0;
                for &i in &order[..k] {
                    let d = [f[i][0] / fmax * s, f[i][1] / fmax * s];
                    if d[0].phypot(d[1]) < 0.02 {
                        continue;
                    }
                    let pos0 = nb.footprints[i].pos;
                    let o0 = nb.footprints[i].orientation;
                    // legalization: shorten the step until the part lands in a legal position
                    for k in [1.0, 0.5, 0.25] {
                        set_fp(&mut nb, i, [pos0[0] + d[0] * k, pos0[1] + d[1] * k], o0);
                        if legal(&nb, &[i], &pad_clear) {
                            moved += 1;
                            break;
                        }
                        set_fp(&mut nb, i, pos0, o0);
                    }
                }
                (s, nb, moved)
            })
            .collect();
        let bound = o.bound.then_some(cur_ev.score);
        let evals: Vec<Option<Eval>> = cands.par_iter().map(|(_, nb, _)| ev.eval_bounded(nb, bound)).collect();
        let best = evals.iter().enumerate().filter_map(|(i, e)| e.as_ref().map(|e| (i, e))).min_by(|a, c| a.1.score.total_cmp(&c.1.score));
        let secs = t0.elapsed().as_secs_f64();
        match best {
            Some((i, e)) if e.score < cur_ev.score - 0.05 => {
                log(&format!("forces {it} ({secs:.1} s): top {} by force, step {:.2} mm, moved {} → {}",
                    grid[i].0, cands[i].0, cands[i].2, e.line()));
                cur = cands[i].1.clone();
                cur_ev = e.clone();
                stall = 0;
            }
            _ => {
                stall += 1;
                log(&format!("forces {it} ({secs:.1} s): no improvement ({stall}/3)"));
                if stall >= 3 {
                    break;
                }
            }
        }
    }
    Ok((cur, start, cur_ev))
}
