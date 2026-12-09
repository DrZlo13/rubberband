// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Global placement: a smooth cost over part positions and gradient descent, then legalization.
//! The idea follows Cypress/DREAMPlace, without a density grid: a board has hundreds of parts,
//! so overlaps are computed pairwise from courtyard boxes.
//!
//! Cost = Σ_net w·(LSE_γ(x) + LSE_γ(y))        connection length, smooth half-perimeter
//!      + λ  · Σ_pairs box overlap             same side; through-hole parts: both sides
//!      + λc · Σ_pairs segment crossing        segments are net MST edges, Cypress measure (B·B)
//!      + μ  · (boxes beyond the board edge)².
//! Rotation (0/90/180/270): greedy search per part every `rot_every` steps.

use crate::board::{Board, Pt};
use crate::geom::*;
use crate::place::{legal, set_fp};
use crate::rules;

pub struct GlobalOptions {
    pub iters: usize,
    /// clearance between boxes, mm
    pub gap: f64,
    /// weight of nets with a pour (they are routed with tracks after the signals)
    pub pour_weight: f64,
    /// final crossing weight, mm of length per crossing
    pub crossing: f64,
    /// try rotations every N steps (0: never rotate)
    pub rot_every: usize,
    /// random scatter of the initial positions, mm (0: start from the current placement)
    pub jitter: f64,
    pub seed: u64,
    /// parts may be flipped to the other side (along with rotation)
    pub flip: bool,
    /// overlap weight for parts on opposite sides (0: no interference, 1: as on the same side):
    /// both sides need room for traces
    pub opposite: f64,
    /// Via cost (mm) per MST edge between terminals on different sides, when trying rotation/side.
    pub via: f64,
    /// Fraction of iterations after which flips are allowed (before that, rotations only).
    pub flip_from: f64,
}

impl Default for GlobalOptions {
    fn default() -> Self {
        GlobalOptions { iters: 1500, gap: 0.5, pour_weight: 0.2, crossing: 10.0, rot_every: 100, jitter: 0.0, seed: 1, flip: false, opposite: 0.0, via: 0.0, flip_from: 0.0 }
    }
}

struct Part {
    /// courtyard box relative to pos in state k: rotation 90·(k mod 4), k ≥ 4: flipped
    rects: [[f64; 4]; 8],
    /// side mask (1: top, 2: bottom): [as is, flipped]
    sides: [u8; 2],
    movable: bool,
}

/// A net terminal: part, offsets from its pos at rotation 90·k, layers (1: top, 2: bottom).
struct Pin {
    part: usize,
    offs: [Pt; 8],
    /// terminal layers: [as is, part flipped]
    sides: [u8; 2],
}

struct Net {
    w: f64,
    pins: Vec<Pin>,
}

#[derive(Clone)]
struct State {
    pos: Vec<Pt>,
    rot: Vec<usize>,
}

impl State {
    fn pin(&self, p: &Pin) -> Pt {
        let o = p.offs[self.rot[p.part]];
        [self.pos[p.part][0] + o[0], self.pos[p.part][1] + o[1]]
    }
    fn part_sides(&self, parts: &[Part], i: usize) -> u8 {
        parts[i].sides[self.rot[i] / 4]
    }
    fn pin_sides(&self, p: &Pin) -> u8 {
        p.sides[self.rot[p.part] / 4]
    }
    fn rect(&self, parts: &[Part], i: usize) -> [f64; 4] {
        let r = &parts[i].rects[self.rot[i]];
        [self.pos[i][0] + r[0], self.pos[i][1] + r[1], self.pos[i][0] + r[2], self.pos[i][1] + r[3]]
    }
}

/// A connection segment: net and two of its terminals.
#[derive(Clone, Copy)]
struct Seg {
    net: usize,
    a: usize,
    b: usize,
    sides: u8,
}

struct Model {
    parts: Vec<Part>,
    nets: Vec<Net>,
    nets_of: Vec<Vec<usize>>,
}

fn model(b: &Board, mov: &[usize], o: &GlobalOptions) -> Model {
    // state k: flip first (mirror in x about pos, like KiCad Flip), then rotate
    let rot = |p: Pt, c: Pt, k: usize| -> Pt {
        let p = if k >= 4 { [2.0 * c[0] - p[0], p[1]] } else { p };
        let q = rotate_kicad(p, c, 90.0 * (k % 4) as f64);
        [q[0] - c[0], q[1] - c[1]]
    };
    let swap = |s: u8| ((s & 1) << 1) | ((s & 2) >> 1);
    let parts: Vec<Part> = b
        .footprints
        .iter()
        .enumerate()
        .map(|(i, f)| {
            let mut pts: Vec<Pt> = f.courtyard.iter().flat_map(|c| c[0].iter().copied()).collect();
            if pts.is_empty() {
                for &pi in &f.pads {
                    if let Some(s) = b.pads[pi].shapes.values().next() {
                        pts.extend(s[0][0].iter().copied());
                    }
                }
            }
            if pts.is_empty() {
                pts.push(f.pos);
            }
            let rects = [0, 1, 2, 3, 4, 5, 6, 7].map(|k| bbox(&pts.iter().map(|&p| rot(p, f.pos, k)).collect::<Vec<_>>()));
            let tht = f.pads.iter().any(|&pi| b.pads[pi].drill > 0.0);
            let sides = if tht { 3 } else if f.side.starts_with('B') { 2 } else { 1 };
            Part { rects, sides: [sides, swap(sides)], movable: mov.contains(&i) }
        })
        .collect();
    let mut fp_of_pad = vec![usize::MAX; b.pads.len()];
    for (i, f) in b.footprints.iter().enumerate() {
        for &pi in &f.pads {
            fp_of_pad[pi] = i;
        }
    }
    let pour: std::collections::HashSet<&str> = b.zones.iter().map(|z| z.net.as_str()).filter(|n| !n.is_empty()).collect();
    let mut by_net: std::collections::BTreeMap<&str, Vec<Pin>> = Default::default();
    for (pi, p) in b.pads.iter().enumerate() {
        if p.net.is_empty() || fp_of_pad[pi] == usize::MAX {
            continue;
        }
        let f = fp_of_pad[pi];
        let fp = &b.footprints[f];
        let mut sides = 0;
        for l in p.shapes.keys() {
            if l.starts_with("F.") {
                sides |= 1;
            } else if l.starts_with("B.") {
                sides |= 2;
            } else {
                sides |= 3; // inner layers: treated as reachable from both sides
            }
        }
        let offs = [0, 1, 2, 3, 4, 5, 6, 7].map(|k| rot(p.pos, fp.pos, k));
        let sides = if sides == 0 { 3 } else { sides };
        by_net.entry(&p.net).or_default().push(Pin { part: f, offs, sides: [sides, swap(sides)] });
    }
    let nets: Vec<Net> = by_net
        .into_iter()
        .filter(|(_, pins)| {
            let mut ps: Vec<usize> = pins.iter().map(|p| p.part).collect();
            ps.sort();
            ps.dedup();
            ps.len() > 1 && ps.iter().any(|&f| parts[f].movable)
        })
        .map(|(n, pins)| Net { w: if pour.contains(n) { o.pour_weight } else { 1.0 }, pins })
        .collect();
    let mut nets_of = vec![Vec::new(); parts.len()];
    for (ni, n) in nets.iter().enumerate() {
        for p in &n.pins {
            if nets_of[p.part].last() != Some(&ni) {
                nets_of[p.part].push(ni);
            }
        }
    }
    Model { parts, nets, nets_of }
}

/// LSE along one axis: value and (if a buffer is given) gradient w.r.t. terminal coordinates.
fn lse(xs: &[f64], g: f64, grad: Option<&mut [f64]>) -> f64 {
    let mx = xs.iter().copied().fold(f64::MIN, f64::max);
    let mn = xs.iter().copied().fold(f64::MAX, f64::min);
    let (mut sp, mut sn) = (0.0, 0.0);
    for &x in xs {
        sp += ((x - mx) / g).exp();
        sn += ((mn - x) / g).exp();
    }
    if let Some(grad) = grad {
        for (k, &x) in xs.iter().enumerate() {
            grad[k] = ((x - mx) / g).exp() / sp - ((mn - x) / g).exp() / sn;
        }
    }
    mx + g * sp.ln() - (mn - g * sn.ln())
}

fn net_wl(m: &Model, s: &State, ni: usize, gamma: f64, grad: Option<&mut [Pt]>) -> f64 {
    let n = &m.nets[ni];
    let xs: Vec<f64> = n.pins.iter().map(|p| s.pin(p)[0]).collect();
    let ys: Vec<f64> = n.pins.iter().map(|p| s.pin(p)[1]).collect();
    match grad {
        None => n.w * (lse(&xs, gamma, None) + lse(&ys, gamma, None)),
        Some(grad) => {
            let (mut gx, mut gy) = (vec![0.0; xs.len()], vec![0.0; xs.len()]);
            let v = n.w * (lse(&xs, gamma, Some(&mut gx)) + lse(&ys, gamma, Some(&mut gy)));
            for (k, p) in n.pins.iter().enumerate() {
                grad[p.part][0] += n.w * gx[k];
                grad[p.part][1] += n.w * gy[k];
            }
            v
        }
    }
}

/// Overlap of two boxes with clearance: (ox, oy); both > 0 means they overlap.
fn overlap(ri: [f64; 4], rj: [f64; 4], gap: f64) -> (f64, f64) {
    (ri[2].min(rj[2]) - ri[0].max(rj[0]) + gap, ri[3].min(rj[3]) - ri[1].max(rj[1]) + gap)
}

/// NTUPlace bell: 1 − 2x² up to 0.5, 2(|x| − 1)² up to 1, 0 beyond.
fn bell(x: f64) -> f64 {
    let a = x.abs();
    if a <= 0.5 {
        1.0 - 2.0 * a * a
    } else if a < 1.0 {
        2.0 * (a - 1.0) * (a - 1.0)
    } else {
        0.0
    }
}

/// Segment crossing measure (Cypress, eq. 3–4).
fn crossing(p1: Pt, p2: Pt, p3: Pt, p4: Pt) -> f64 {
    let d = (p1[0] - p2[0]) * (p3[1] - p4[1]) - (p1[1] - p2[1]) * (p3[0] - p4[0]);
    if d.abs() < 1e-9 {
        return 0.0;
    }
    let t = ((p1[0] - p3[0]) * (p3[1] - p4[1]) - (p1[1] - p3[1]) * (p3[0] - p4[0])) / d;
    let u = -((p1[0] - p2[0]) * (p1[1] - p3[1]) - (p1[1] - p2[1]) * (p1[0] - p3[0])) / d;
    bell(t - 0.5) * bell(u - 0.5)
}

/// MST edges of each net (except nets with a pour: those are routed last).
fn segments(m: &Model, s: &State) -> Vec<Seg> {
    let mut out = Vec::new();
    for (ni, n) in m.nets.iter().enumerate() {
        if n.w < 1.0 {
            continue;
        }
        let k = n.pins.len();
        let pts: Vec<Pt> = n.pins.iter().map(|p| s.pin(p)).collect();
        let mut inside = vec![false; k];
        let mut best = vec![(f64::MAX, 0usize); k];
        inside[0] = true;
        for j in 1..k {
            best[j] = (dist(pts[0], pts[j]), 0);
        }
        for _ in 1..k {
            let j = (0..k).filter(|&j| !inside[j]).min_by(|&a, &c| best[a].0.total_cmp(&best[c].0)).unwrap();
            inside[j] = true;
            let (a, b) = (best[j].1, j);
            let sides = s.pin_sides(&n.pins[a]) & s.pin_sides(&n.pins[b]);
            out.push(Seg { net: ni, a, b, sides: if sides == 0 { 3 } else { sides } });
            for q in 0..k {
                if !inside[q] {
                    let d = dist(pts[j], pts[q]);
                    if d < best[q].0 {
                        best[q] = (d, j);
                    }
                }
            }
        }
    }
    out
}

fn seg_pts(m: &Model, s: &State, g: &Seg) -> (Pt, Pt) {
    (s.pin(&m.nets[g.net].pins[g.a]), s.pin(&m.nets[g.net].pins[g.b]))
}

/// Box where the segment crossing measure can be nonzero (t ∈ (−0.5, 1.5)).
fn seg_box(a: Pt, b: Pt) -> [f64; 4] {
    let (p, q) = (lerp(a, b, -0.5), lerp(a, b, 1.5));
    [p[0].min(q[0]), p[1].min(q[1]), p[0].max(q[0]), p[1].max(q[1])]
}

/// Crossing sum and its gradient w.r.t. part positions (finite differences over contributing
/// pairs).
fn crossings(m: &Model, s: &State, segs: &[Seg], weight: f64, grad: Option<&mut [Pt]>) -> (f64, usize) {
    let ends: Vec<(Pt, Pt)> = segs.iter().map(|g| seg_pts(m, s, g)).collect();
    let boxes: Vec<[f64; 4]> = ends.iter().map(|&(a, b)| seg_box(a, b)).collect();
    let mut order: Vec<usize> = (0..segs.len()).collect();
    order.sort_by(|&a, &c| boxes[a][0].total_cmp(&boxes[c][0]));
    let mut total = 0.0;
    let mut hard = 0;
    let mut grad = grad;
    for (k, &i) in order.iter().enumerate() {
        for &j in &order[k + 1..] {
            if boxes[j][0] > boxes[i][2] {
                break;
            }
            if segs[i].net == segs[j].net || segs[i].sides & segs[j].sides == 0 {
                continue;
            }
            if boxes[i][1] > boxes[j][3] || boxes[j][1] > boxes[i][3] {
                continue;
            }
            let (p1, p2) = ends[i];
            let (p3, p4) = ends[j];
            let c = crossing(p1, p2, p3, p4);
            if c <= 0.0 {
                continue;
            }
            total += c;
            if segs_cross(p1, p2, p3, p4) {
                hard += 1;
            }
            let Some(g) = grad.as_deref_mut() else { continue };
            // gradient w.r.t. the four endpoints → parts of those terminals
            let pins = [
                &m.nets[segs[i].net].pins[segs[i].a],
                &m.nets[segs[i].net].pins[segs[i].b],
                &m.nets[segs[j].net].pins[segs[j].a],
                &m.nets[segs[j].net].pins[segs[j].b],
            ];
            let h = 1e-3;
            let mut pts = [p1, p2, p3, p4];
            for e in 0..4 {
                if !m.parts[pins[e].part].movable {
                    continue;
                }
                for a in 0..2 {
                    let v = pts[e][a];
                    pts[e][a] = v + h;
                    let cp = crossing(pts[0], pts[1], pts[2], pts[3]);
                    pts[e][a] = v - h;
                    let cm = crossing(pts[0], pts[1], pts[2], pts[3]);
                    pts[e][a] = v;
                    g[pins[e].part][a] += weight * (cp - cm) / (2.0 * h);
                }
            }
        }
    }
    (weight * total, hard)
}

struct Cost {
    wl: f64,
    overlap: f64,
    out: f64,
    cross: f64,
    hard: usize,
}

struct Weights {
    gamma: f64,
    lam: f64,
    mu: f64,
    cross: f64,
    gap: f64,
    opposite: f64,
    via: f64,
}

fn cost(m: &Model, s: &State, segs: &[Seg], area: [f64; 4], w: &Weights, grad: &mut [Pt]) -> Cost {
    for g in grad.iter_mut() {
        *g = [0.0, 0.0];
    }
    let mut c = Cost { wl: 0.0, overlap: 0.0, out: 0.0, cross: 0.0, hard: 0 };
    for ni in 0..m.nets.len() {
        c.wl += net_wl(m, s, ni, w.gamma, Some(grad));
    }
    // box overlaps: area (with clearance); the gradient pushes apart along both axes
    let parts = &m.parts;
    let rects: Vec<[f64; 4]> = (0..parts.len()).map(|i| s.rect(parts, i)).collect();
    let mut order: Vec<usize> = (0..parts.len()).collect();
    order.sort_by(|&a, &b| rects[a][0].total_cmp(&rects[b][0]));
    for (k, &i) in order.iter().enumerate() {
        let ri = rects[i];
        for &j in &order[k + 1..] {
            let rj = rects[j];
            if rj[0] >= ri[2] + w.gap {
                break;
            }
            if !parts[i].movable && !parts[j].movable {
                continue;
            }
            let k = if s.part_sides(parts, i) & s.part_sides(parts, j) == 0 { w.opposite } else { 1.0 };
            if k <= 0.0 {
                continue;
            }
            let (ox, oy) = overlap(ri, rj, w.gap);
            if ox <= 0.0 || oy <= 0.0 {
                continue;
            }
            c.overlap += k * ox * oy;
            // d(ox)/d(xi) = +1 if i is to the left (the right side of i bounds the overlap)
            let sx = if ri[0] + ri[2] < rj[0] + rj[2] { 1.0 } else { -1.0 };
            let sy = if ri[1] + ri[3] < rj[1] + rj[3] { 1.0 } else { -1.0 };
            let (gxv, gyv) = (k * w.lam * oy * sx, k * w.lam * ox * sy);
            grad[i][0] += gxv;
            grad[i][1] += gyv;
            grad[j][0] -= gxv;
            grad[j][1] -= gyv;
        }
    }
    // board edge
    for i in 0..parts.len() {
        if !parts[i].movable {
            continue;
        }
        let r = rects[i];
        let ex = [(area[0] - r[0]).max(0.0), (r[2] - area[2]).max(0.0)];
        let ey = [(area[1] - r[1]).max(0.0), (r[3] - area[3]).max(0.0)];
        c.out += ex[0] * ex[0] + ex[1] * ex[1] + ey[0] * ey[0] + ey[1] * ey[1];
        grad[i][0] += w.mu * 2.0 * (ex[1] - ex[0]);
        grad[i][1] += w.mu * 2.0 * (ey[1] - ey[0]);
    }
    if w.cross > 0.0 {
        let (v, hard) = crossings(m, s, segs, w.cross, Some(grad));
        c.cross = v;
        c.hard = hard;
    }
    c
}

/// Cost of part i for the rotation search: its nets, its overlaps, crossings of its segments.
fn part_cost(m: &Model, s: &State, segs: &[Seg], i: usize, area: [f64; 4], w: &Weights) -> f64 {
    let mut v: f64 = m.nets_of[i].iter().map(|&ni| net_wl(m, s, ni, w.gamma, None)).sum();
    let ri = s.rect(&m.parts, i);
    for j in 0..m.parts.len() {
        if j == i {
            continue;
        }
        let k = if s.part_sides(&m.parts, i) & s.part_sides(&m.parts, j) == 0 { w.opposite } else { 1.0 };
        if k <= 0.0 {
            continue;
        }
        let (ox, oy) = overlap(ri, s.rect(&m.parts, j), w.gap);
        if ox > 0.0 && oy > 0.0 {
            v += k * w.lam * ox * oy;
        }
    }
    let ex = (area[0] - ri[0]).max(0.0) + (ri[2] - area[2]).max(0.0);
    let ey = (area[1] - ri[1]).max(0.0) + (ri[3] - area[3]).max(0.0);
    v += w.mu * (ex * ex + ey * ey);
    if w.via > 0.0 {
        for g in segs.iter().filter(|g| m.nets_of[i].contains(&g.net)) {
            let n = &m.nets[g.net];
            if s.pin_sides(&n.pins[g.a]) & s.pin_sides(&n.pins[g.b]) == 0 {
                v += w.via * n.w;
            }
        }
    }
    if w.cross > 0.0 {
        let mine: Vec<usize> = (0..segs.len()).filter(|&k| m.nets_of[i].contains(&segs[k].net)).collect();
        for &a in &mine {
            let (p1, p2) = seg_pts(m, s, &segs[a]);
            for (b, sb) in segs.iter().enumerate() {
                if sb.net == segs[a].net || sb.sides & segs[a].sides == 0 || (mine.contains(&b) && b < a) {
                    continue;
                }
                let (p3, p4) = seg_pts(m, s, sb);
                v += w.cross * crossing(p1, p2, p3, p4);
            }
        }
    }
    v
}

/// Global placement and legalization. Returns a new board.
pub fn global_place(b0: &Board, mov: &[usize], o: &GlobalOptions, log: &mut dyn FnMut(&str)) -> Board {
    let m = model(b0, mov, o);
    let outline = open_ring(&b0.outline[0][0]);
    let ob = bbox(&outline);
    let mg = b0.rules.edge_clearance + 0.1;
    let area = [ob[0] + mg, ob[1] + mg, ob[2] - mg, ob[3] - mg];
    let mut s = State { pos: b0.footprints.iter().map(|f| f.pos).collect(), rot: vec![0; m.parts.len()] };
    if o.jitter > 0.0 {
        let mut z = o.seed.wrapping_mul(0x9E3779B97F4A7C15) | 1;
        let mut rnd = || {
            z ^= z << 13;
            z ^= z >> 7;
            z ^= z << 17;
            (z >> 11) as f64 / (1u64 << 53) as f64 - 0.5
        };
        let c = [(area[0] + area[2]) / 2.0, (area[1] + area[3]) / 2.0];
        for &i in mov {
            s.pos[i] = [c[0] + rnd() * o.jitter, c[1] + rnd() * o.jitter];
        }
    }
    let total_area: f64 = mov
        .iter()
        .map(|&i| {
            let r = &m.parts[i].rects[0];
            (r[2] - r[0] + o.gap) * (r[3] - r[1] + o.gap)
        })
        .sum();
    let diag = (area[2] - area[0]).hypot(area[3] - area[1]);
    let mut w = Weights { gamma: diag / 20.0, lam: 0.01, mu: 10.0, cross: 0.0, gap: o.gap, opposite: o.opposite, via: o.via };
    let mut grad = vec![[0.0; 2]; m.parts.len()];
    let (b1, b2, eps) = (0.9, 0.999, 1e-9);
    let mut mm = vec![[0.0; 2]; m.parts.len()];
    let mut vv = vec![[0.0; 2]; m.parts.len()];
    let lr0 = diag / 200.0;
    let mut segs = segments(&m, &s);
    for it in 0..o.iters {
        let frac = it as f64 / o.iters as f64;
        // crossings are enabled after the first third, once parts have spread out
        w.cross = o.crossing * ((frac - 0.3) / 0.5).clamp(0.0, 1.0);
        if it % 50 == 0 {
            segs = segments(&m, &s);
        }
        if o.rot_every > 0 && it > 0 && it % o.rot_every == 0 {
            let mut turned = 0;
            for &i in mov {
                let k0 = s.rot[i];
                let mut best = (part_cost(&m, &s, &segs, i, area, &w), k0);
                for k in 0..if o.flip && frac >= o.flip_from { 8 } else { 4 } {
                    if k == k0 {
                        continue;
                    }
                    s.rot[i] = k;
                    let v = part_cost(&m, &s, &segs, i, area, &w);
                    if v < best.0 - 1e-6 {
                        best = (v, k);
                    }
                }
                s.rot[i] = best.1;
                turned += (best.1 != k0) as usize;
            }
            if turned > 0 {
                segs = segments(&m, &s);
            }
        }
        let c = cost(&m, &s, &segs, area, &w, &mut grad);
        let rel = c.overlap / total_area.max(1e-9);
        let lr = lr0 * (1.0 - 0.9 * frac);
        for &i in mov {
            for a in 0..2 {
                mm[i][a] = b1 * mm[i][a] + (1.0 - b1) * grad[i][a];
                vv[i][a] = b2 * vv[i][a] + (1.0 - b2) * grad[i][a] * grad[i][a];
                let mh = mm[i][a] / (1.0 - b1.powi(it as i32 + 1));
                let vh = vv[i][a] / (1.0 - b2.powi(it as i32 + 1));
                s.pos[i][a] -= lr * mh / (vh.sqrt() + eps);
            }
        }
        if rel > 0.01 {
            w.lam *= 1.02;
        }
        w.gamma = (w.gamma * 0.997).max(0.3);
        if it % 250 == 0 || it + 1 == o.iters {
            log(&format!(
                "global {it}: wl {:.1}, overlap {:.1}%, out {:.2}, crossings {} ({:.1}), γ {:.2}, λ {:.3}",
                c.wl, rel * 100.0, c.out, c.hard, c.cross, w.gamma, w.lam
            ));
        }
    }
    // flipped parts get flipped on the board; the rotation applies on top of the
    // orientation after the flip
    let mut b1 = b0.clone();
    let mut flipped = 0;
    for &i in mov {
        if s.rot[i] >= 4 {
            crate::place::flip_fp(&mut b1, i);
            flipped += 1;
        }
    }
    log(&format!("global: flipped {flipped} of {}", mov.len()));
    let orient: Vec<f64> = b1.footprints.iter().enumerate().map(|(i, f)| f.orientation + 90.0 * (s.rot[i] % 4) as f64).collect();
    legalize(&b1, mov, &s.pos, &orient, log)
}

/// Legalization: parts are moved off the board, then, largest area first, each is placed at
/// the nearest legal point on a spiral around its target.
pub fn legalize(b0: &Board, mov: &[usize], target: &[Pt], orient: &[f64], log: &mut dyn FnMut(&str)) -> Board {
    let pad_clear = rules::pad_clearances(b0);
    let mut b = b0.clone();
    for (k, &i) in mov.iter().enumerate() {
        let f = &b.footprints[i];
        let p = [f.pos[0] + 10000.0 + 50.0 * k as f64, f.pos[1] + 10000.0];
        set_fp(&mut b, i, p, orient[i]);
    }
    let area = |i: usize| {
        let bb = bbox(&b0.footprints[i].courtyard.iter().flat_map(|c| c[0].iter().copied()).collect::<Vec<_>>());
        (bb[2] - bb[0]) * (bb[3] - bb[1])
    };
    let mut order = mov.to_vec();
    order.sort_by(|&a, &c| area(c).total_cmp(&area(a)));
    let step = 0.25;
    let mut total_disp = 0.0;
    let mut failed = Vec::new();
    for &i in &order {
        let t = target[i];
        let mut placed = false;
        'r: for r in 0..400i64 {
            let mut ring: Vec<Pt> = Vec::new();
            for dx in -r..=r {
                for dy in -r..=r {
                    if dx.abs().max(dy.abs()) == r {
                        ring.push([t[0] + dx as f64 * step, t[1] + dy as f64 * step]);
                    }
                }
            }
            ring.sort_by(|a, c| dist(*a, t).total_cmp(&dist(*c, t)));
            for p in ring {
                set_fp(&mut b, i, p, orient[i]);
                if legal(&b, &[i], &pad_clear) {
                    total_disp += dist(p, t);
                    placed = true;
                    break 'r;
                }
            }
        }
        if !placed {
            // no spot found: back to the original (it may be occupied; the search will sort it out)
            let f0 = &b0.footprints[i];
            set_fp(&mut b, i, f0.pos, f0.orientation);
            failed.push(b.footprints[i].reference.clone());
        }
    }
    log(&format!("legalize: mean displacement {:.2} mm, unplaced {:?}", total_disp / mov.len().max(1) as f64, failed));
    b
}
