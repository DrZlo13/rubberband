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
use rustc_hash::FxHashSet as HashSet;
use std::f64::consts::{PI, TAU};

/// Grid step of the walk, mm.
const STEP: f64 = 4.0;

pub type Cell = (i64, i64);

/// The walk's cell of p.
pub fn cell(p: Pt) -> Cell {
    ((p[0] / STEP).floor() as i64, (p[1] / STEP).floor() as i64)
}

/// Blockers by cell, per layer: pads (index in the mesh) and board edge segments, in a dense grid over the board
/// (a cell past it is never walked).
pub struct Sight {
    /// The grid's first cell and its size in cells.
    origin: Cell,
    size: (i64, i64),
    /// Per layer, the pads of each cell: `items[start[i]..start[i + 1]]` for slot i.
    pads: Vec<Lists>,
    edges: Lists,
    edge_seg: Vec<(Pt, Pt)>,
    bbox: [f64; 4],
}

/// A list per slot of the grid.
struct Lists {
    start: Vec<u32>,
    items: Vec<u32>,
}

impl Lists {
    fn new(slots: usize, mut by_slot: Vec<(usize, u32)>) -> Lists {
        by_slot.sort_by_key(|x| x.0);
        let mut start = vec![0u32; slots + 1];
        for &(i, _) in &by_slot {
            start[i + 1] += 1;
        }
        for i in 0..slots {
            start[i + 1] += start[i];
        }
        Lists { start, items: by_slot.into_iter().map(|x| x.1).collect() }
    }

    fn get(&self, i: usize) -> &[u32] {
        &self.items[self.start[i] as usize..self.start[i + 1] as usize]
    }
}

/// Angle span seen from p: (start, width), width under π, or none (p inside or the span half a turn or more).
fn span(p: Pt, mut pts: impl Iterator<Item = Pt>) -> Option<(f64, f64)> {
    let first = pts.next()?;
    if (first[0] - p[0]).abs() < 1e-12 && (first[1] - p[1]).abs() < 1e-12 {
        return None;
    }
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

/// The busy cells of a layer of the grid (`Sight::busy`) found fast: per cell, the next busy one at or after it
/// in its row (x; `w` if none) and in its column (y; `h` if none).
pub struct Busy {
    row: Vec<u32>,
    col: Vec<u32>,
}

/// Disjoint covered angles in [0, 2π), merged (and room for the next merge).
#[derive(Default)]
struct Cover(Vec<(f64, f64)>, Vec<(f64, f64)>);

impl Cover {
    fn add(&mut self, (a, w): (f64, f64)) {
        if a + w > TAU {
            self.0.push((a, TAU));
            self.0.push((0.0, a + w - TAU));
        } else {
            self.0.push((a, a + w));
        }
    }

    /// Merges the spans added since the last merge (`old` of them merged before) into the cover: the union
    /// of them all, whatever their order.
    fn merge(&mut self, old: usize) {
        self.0[old..].sort_by(|x, y| x.0.total_cmp(&y.0));
        let (done, new) = self.0.split_at(old);
        let out = &mut self.1;
        out.clear();
        let (mut i, mut j) = (0, 0);
        while i < done.len() || j < new.len() {
            let (a, b) = if j == new.len() || i < done.len() && done[i].0 <= new[j].0 {
                i += 1;
                done[i - 1]
            } else {
                j += 1;
                new[j - 1]
            };
            match out.last_mut() {
                Some(l) if a <= l.1 => l.1 = l.1.max(b),
                _ => out.push((a, b)),
            }
        }
        std::mem::swap(&mut self.0, &mut self.1);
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
        let mut bbox = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for &(a, b) in edges {
            for q in [a, b] {
                bbox = [bbox[0].min(q[0]), bbox[1].min(q[1]), bbox[2].max(q[0]), bbox[3].max(q[1])];
            }
        }
        // every cell the walk may visit (one touching the board), and a cell more on each side
        let (lo, hi) = if edges.is_empty() { ((0, 0), (0, 0)) } else { (cell([bbox[0], bbox[1]]), cell([bbox[2], bbox[3]])) };
        let origin = (lo.0 - 1, lo.1 - 1);
        let size = (hi.0 - lo.0 + 3, hi.1 - lo.1 + 3);
        let slots = (size.0 * size.1) as usize;
        let slot = |c: Cell| -> Option<usize> {
            let (x, y) = (c.0 - origin.0, c.1 - origin.1);
            (x >= 0 && y >= 0 && x < size.0 && y < size.1).then(|| (y * size.0 + x) as usize)
        };
        let mut pads: Vec<Vec<(usize, u32)>> = vec![Vec::new(); nl];
        for (i, p) in m.pads.iter().enumerate() {
            let (c0, c1) = (cell([p.bbox[0], p.bbox[1]]), cell([p.bbox[2], p.bbox[3]]));
            for l in (0..nl).filter(|&l| p.on(l)) {
                for x in c0.0..=c1.0 {
                    for y in c0.1..=c1.1 {
                        if let Some(s) = slot((x, y)) {
                            pads[l].push((s, i as u32));
                        }
                    }
                }
            }
        }
        let mut cells: Vec<(usize, u32)> = Vec::new();
        for (i, &(a, b)) in edges.iter().enumerate() {
            let (c0, c1) = (cell([a[0].min(b[0]), a[1].min(b[1])]), cell([a[0].max(b[0]), a[1].max(b[1])]));
            for x in c0.0..=c1.0 {
                for y in c0.1..=c1.1 {
                    if let Some(s) = slot((x, y)) {
                        cells.push((s, i as u32));
                    }
                }
            }
        }
        Sight {
            origin,
            size,
            pads: pads.into_iter().map(|v| Lists::new(slots, v)).collect(),
            edges: Lists::new(slots, cells),
            edge_seg: edges.to_vec(),
            bbox,
        }
    }

    /// The grid's slot of a cell, none past it: `slots()` of them.
    pub fn slot(&self, c: Cell) -> Option<usize> {
        let (x, y) = (c.0 - self.origin.0, c.1 - self.origin.1);
        (x >= 0 && y >= 0 && x < self.size.0 && y < self.size.1).then(|| (y * self.size.0 + x) as usize)
    }

    pub fn slots(&self) -> usize {
        (self.size.0 * self.size.1) as usize
    }

    /// The cells of layer l a walk has to look at: those `wanted` asks about and those holding a blocker (most hold
    /// neither, and the walk passes them by).
    pub fn busy(&self, l: usize, wanted: impl Fn(usize) -> bool) -> Busy {
        let (w, h) = (self.size.0 as usize, self.size.1 as usize);
        let full = |i: usize| wanted(i) || !self.pads[l].get(i).is_empty() || !self.edges.get(i).is_empty();
        let (mut row, mut col) = (vec![0u32; w * h], vec![0u32; w * h]);
        for y in 0..h {
            let mut next = w as u32;
            for x in (0..w).rev() {
                if full(y * w + x) {
                    next = x as u32;
                }
                row[y * w + x] = next;
            }
        }
        for x in 0..w {
            let mut next = h as u32;
            for y in (0..h).rev() {
                if full(y * w + x) {
                    next = y as u32;
                }
                col[x * h + y] = next;
            }
        }
        Busy { row, col }
    }

    /// Length of the board's diagonal: longer than any line on it.
    pub fn diagonal(&self) -> f64 {
        (self.bbox[2] - self.bbox[0]).phypot(self.bbox[3] - self.bbox[1])
    }

    /// Calls `f` with the slot of every cell of layer l seen from p that `wanted` asks about (by slot; whether a cell is seen
    /// is the dear part of the walk, and most cells hold nothing to see). Pads in `own` (the copper p is on) hide
    /// nothing.
    pub fn walk(&self, m: &Mesh, l: usize, p: Pt, own: &[usize], busy: &Busy, wanted: impl Fn(usize) -> bool, mut f: impl FnMut(usize)) {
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
                let old = cover.0.len();
                for x in pending.iter().filter(|x| x.0 <= near) {
                    cover.add(x.1);
                }
                pending.retain(|x| x.0 > near);
                cover.merge(old);
            }
            if cover.full() {
                break;
            }
            let mut visit = |x: Cell| {
                let i = self.slot(x).unwrap();
                let (lo, hi) = ([x.0 as f64 * STEP, x.1 as f64 * STEP], [(x.0 + 1) as f64 * STEP, (x.1 + 1) as f64 * STEP]);
                if hi[0] < self.bbox[0] || hi[1] < self.bbox[1] || lo[0] > self.bbox[2] || lo[1] > self.bbox[3] {
                    return;
                }
                if wanted(i) {
                    let corners = [lo, [hi[0], lo[1]], hi, [lo[0], hi[1]]];
                    // nothing hides anything while nothing is covered
                    let hidden = k > 0 && !cover.0.is_empty() && span(p, corners.into_iter()).is_some_and(|s| cover.covers(s));
                    if !hidden {
                        f(i);
                    }
                }
                for &i in self.pads[l].get(i) {
                    if own.contains(&(i as usize)) || !seen_pad.insert(i) {
                        continue;
                    }
                    let ring = &m.pads[i as usize].ring;
                    if let Some(s) = span(p, ring.iter().copied()) {
                        pending.push((far(&mut ring.iter().copied()), s));
                    }
                }
                for &i in self.edges.get(i) {
                    if !seen_edge.insert(i) {
                        continue;
                    }
                    let (a, b) = self.edge_seg[i as usize];
                    if let Some(s) = span(p, [a, b].into_iter()) {
                        pending.push((far(&mut [a, b].into_iter()), s));
                    }
                }
            };
            // the ring's busy cells (a cell off the grid is off the board) in a fixed order, the order the caller
            // sees them in: its rows (y - k, y + k) by x, the lower first at each, then its columns (x - k,
            // x + k) between them by y, the left first at each
            let (o, (w, h)) = (self.origin, self.size);
            let (cx, cy) = (c.0 - o.0, c.1 - o.1);
            if k == 0 {
                if (0..w).contains(&cx) && (0..h).contains(&cy) && busy.row[(cy * w + cx) as usize] == cx as u32 {
                    visit(c);
                }
            } else {
                // two lines of cells, a and b, each from `from` to `to` (in grid coordinates) where on the grid,
                // their busy cells merged by position along them
                let both = |a: Option<i64>, b: Option<i64>, from: i64, to: i64, along_x: bool, visit: &mut dyn FnMut(Cell)| {
                    let (lo, hi) = (from.max(0), to.min(if along_x { w } else { h } - 1));
                    if lo > hi {
                        return;
                    }
                    let next = |line: Option<i64>, at: i64| -> i64 {
                        match line {
                            Some(q) if at <= hi => {
                                let n = if along_x { busy.row[(q * w + at) as usize] } else { busy.col[(q * h + at) as usize] } as i64;
                                if n <= hi { n } else { i64::MAX }
                            }
                            _ => i64::MAX,
                        }
                    };
                    let cell = |q: i64, at: i64| if along_x { (at + o.0, q + o.1) } else { (q + o.0, at + o.1) };
                    let (mut na, mut nb) = (next(a, lo), next(b, lo));
                    while na.min(nb) != i64::MAX {
                        let at = na.min(nb);
                        if na == at {
                            visit(cell(a.unwrap(), at));
                            na = next(a, at + 1);
                        }
                        if nb == at {
                            visit(cell(b.unwrap(), at));
                            nb = next(b, at + 1);
                        }
                    }
                };
                let on = |q: i64, n: i64| (0..n).contains(&q).then_some(q);
                both(on(cy - k, h), on(cy + k, h), cx - k, cx + k, true, &mut visit);
                both(on(cx - k, w), on(cx + k, w), cy - k + 1, cy + k - 1, false, &mut visit);
            }
        }
    }
}
