// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! What a point sees on a layer through free space: the cells of a grid not hidden from it behind pads and the
//! board edge. A cut is critical only along a straight line through free space (Maley), of any length; this
//! finds the features it may end at without a bound on the length. Wires do not block a view.
//!
//! The cells are walked in rings outward. A pad or an edge segment hides the angle it spans from the point for
//! every cell farther than all of it; a cell whose whole angle is hidden is not seen. The walk ends with the
//! first ring hidden entirely (everything past it is behind the same blockers) or past the board. The grid's
//! step decides only how much is looked at, not what is seen: a cell is left out only when every line to it
//! is blocked.

use crate::fm::Portable;
use crate::board::Pt;
use crate::mesh::Mesh;
use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::f64::consts::{PI, TAU};

/// Grid step of the walk, mm.
const STEP: f64 = 4.0;

pub type Cell = (i64, i64);

/// The walk's cell of p.
pub fn cell(p: Pt) -> Cell {
    ((p[0] / STEP).floor() as i64, (p[1] / STEP).floor() as i64)
}

/// Blockers by cell, per layer: pads (index in the mesh) and board edge segments.
pub struct Sight {
    pads: Vec<HashMap<Cell, Vec<u32>>>,
    edges: HashMap<Cell, Vec<u32>>,
    edge_seg: Vec<(Pt, Pt)>,
    bbox: [f64; 4],
}

/// Angle span seen from p: (start, width), width under π, or none (p inside or the span half a turn or more).
fn span(p: Pt, pts: impl Iterator<Item = Pt> + Clone) -> Option<(f64, f64)> {
    let mut it = pts.clone();
    let first = it.next()?;
    let a0 = (first[1] - p[1]).patan2(first[0] - p[0]);
    let (mut lo, mut hi) = (0.0f64, 0.0f64);
    for q in pts {
        if (q[0] - p[0]).abs() < 1e-12 && (q[1] - p[1]).abs() < 1e-12 {
            return None;
        }
        let mut d = (q[1] - p[1]).patan2(q[0] - p[0]) - a0;
        while d > PI {
            d -= TAU;
        }
        while d <= -PI {
            d += TAU;
        }
        lo = lo.min(d);
        hi = hi.max(d);
    }
    (hi - lo < PI).then(|| ((a0 + lo).rem_euclid(TAU), hi - lo))
}

/// Disjoint covered angles in [0, 2π), merged.
#[derive(Default)]
struct Cover(Vec<(f64, f64)>);

impl Cover {
    fn add(&mut self, (a, w): (f64, f64)) {
        if a + w > TAU {
            self.0.push((a, TAU));
            self.0.push((0.0, a + w - TAU));
        } else {
            self.0.push((a, a + w));
        }
    }

    fn merge(&mut self) {
        self.0.sort_by(|x, y| x.0.total_cmp(&y.0));
        let mut out: Vec<(f64, f64)> = Vec::with_capacity(self.0.len());
        for &(a, b) in &self.0 {
            match out.last_mut() {
                Some(l) if a <= l.1 => l.1 = l.1.max(b),
                _ => out.push((a, b)),
            }
        }
        self.0 = out;
    }

    fn covers(&self, (a, w): (f64, f64)) -> bool {
        let inside = |x: f64, y: f64| {
            let i = self.0.partition_point(|s| s.0 <= x);
            i > 0 && self.0[i - 1].1 >= y
        };
        if a + w > TAU {
            inside(a, TAU) && inside(0.0, a + w - TAU)
        } else {
            inside(a, a + w)
        }
    }

    fn full(&self) -> bool {
        self.0.len() == 1 && self.0[0].0 <= 0.0 && self.0[0].1 >= TAU
    }
}

impl Sight {
    /// `edges`: the board's boundary segments (outline and cutouts).
    pub fn new(m: &Mesh, edges: &[(Pt, Pt)]) -> Sight {
        let nl = m.layers.len();
        let mut pads: Vec<HashMap<Cell, Vec<u32>>> = vec![HashMap::default(); nl];
        for (i, p) in m.pads.iter().enumerate() {
            let (c0, c1) = (cell([p.bbox[0], p.bbox[1]]), cell([p.bbox[2], p.bbox[3]]));
            for l in (0..nl).filter(|&l| p.on(l)) {
                for x in c0.0..=c1.0 {
                    for y in c0.1..=c1.1 {
                        pads[l].entry((x, y)).or_default().push(i as u32);
                    }
                }
            }
        }
        let mut cells: HashMap<Cell, Vec<u32>> = HashMap::default();
        let mut bbox = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for (i, &(a, b)) in edges.iter().enumerate() {
            let (c0, c1) = (cell([a[0].min(b[0]), a[1].min(b[1])]), cell([a[0].max(b[0]), a[1].max(b[1])]));
            for x in c0.0..=c1.0 {
                for y in c0.1..=c1.1 {
                    cells.entry((x, y)).or_default().push(i as u32);
                }
            }
            for q in [a, b] {
                bbox = [bbox[0].min(q[0]), bbox[1].min(q[1]), bbox[2].max(q[0]), bbox[3].max(q[1])];
            }
        }
        Sight { pads, edges: cells, edge_seg: edges.to_vec(), bbox }
    }

    /// Length of the board's diagonal: longer than any line on it.
    pub fn diagonal(&self) -> f64 {
        (self.bbox[2] - self.bbox[0]).phypot(self.bbox[3] - self.bbox[1])
    }

    /// Calls `f` with every cell of layer l seen from p that `wanted` asks about (whether a cell is seen is the
    /// dear part of the walk, and most cells hold nothing to see). Pads in `own` (the copper p is on) hide nothing.
    pub fn walk(&self, m: &Mesh, l: usize, p: Pt, own: &[usize], wanted: impl Fn(Cell) -> bool, mut f: impl FnMut(Cell)) {
        let c = cell(p);
        let reach = [p[0] - self.bbox[0], p[1] - self.bbox[1], self.bbox[2] - p[0], self.bbox[3] - p[1]].into_iter().fold(0.0f64, f64::max);
        let last = (reach / STEP).ceil() as i64 + 1;
        // blockers met so far, by how far they reach from p: a blocker hides cells past that only
        let mut pending: Vec<(f64, (f64, f64))> = Vec::new();
        let mut seen_pad: HashSet<u32> = HashSet::default();
        let mut seen_edge: HashSet<u32> = HashSet::default();
        let mut cover = Cover::default();
        let far = |pts: &mut dyn Iterator<Item = Pt>| pts.map(|q| crate::geom::dist(p, q)).fold(0.0, f64::max);
        for k in 0..=last {
            // the cells of ring k lie at least (k - 1) steps from p
            let near = (k - 1).max(0) as f64 * STEP;
            if pending.iter().any(|x| x.0 <= near) {
                for x in pending.iter().filter(|x| x.0 <= near) {
                    cover.add(x.1);
                }
                pending.retain(|x| x.0 > near);
                cover.merge();
            }
            if cover.full() {
                break;
            }
            let ring: Vec<Cell> = if k == 0 {
                vec![c]
            } else {
                let mut v = Vec::with_capacity(8 * k as usize);
                for i in -k..=k {
                    v.extend([(c.0 + i, c.1 - k), (c.0 + i, c.1 + k)]);
                }
                for i in -k + 1..k {
                    v.extend([(c.0 - k, c.1 + i), (c.0 + k, c.1 + i)]);
                }
                v
            };
            for x in ring {
                let (lo, hi) = ([x.0 as f64 * STEP, x.1 as f64 * STEP], [(x.0 + 1) as f64 * STEP, (x.1 + 1) as f64 * STEP]);
                if hi[0] < self.bbox[0] || hi[1] < self.bbox[1] || lo[0] > self.bbox[2] || lo[1] > self.bbox[3] {
                    continue;
                }
                if wanted(x) {
                    let corners = [lo, [hi[0], lo[1]], hi, [lo[0], hi[1]]];
                    let hidden = k > 0 && span(p, corners.into_iter()).is_some_and(|s| cover.covers(s));
                    if !hidden {
                        f(x);
                    }
                }
                for &i in self.pads[l].get(&x).into_iter().flatten() {
                    if own.contains(&(i as usize)) || !seen_pad.insert(i) {
                        continue;
                    }
                    let ring = &m.pads[i as usize].ring;
                    if let Some(s) = span(p, ring.iter().copied()) {
                        pending.push((far(&mut ring.iter().copied()), s));
                    }
                }
                for &i in self.edges.get(&x).into_iter().flatten() {
                    if !seen_edge.insert(i) {
                        continue;
                    }
                    let (a, b) = self.edge_seg[i as usize];
                    if let Some(s) = span(p, [a, b].into_iter()) {
                        pending.push((far(&mut [a, b].into_iter()), s));
                    }
                }
            }
        }
    }
}
