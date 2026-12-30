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
use crate::mesh::{Kind, Mesh};
use rustc_hash::FxHashSet as HashSet;
use std::f64::consts::{PI, TAU};
use std::sync::OnceLock;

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
    /// per layer and vertex (l * vertices + v): the cells it sees (`view`)
    views: Vec<OnceLock<Box<[u32]>>>,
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
fn span(p: Pt, pts: impl Iterator<Item = Pt>) -> Option<(f64, f64)> {
    let cross = |a: Pt, b: Pt| a[0] * b[1] - a[1] * b[0];
    // directions from p: the first point's, and of the others the farthest off it to either side (told by the turn
    // from one to the other: the angles are worked out for those only)
    let mut first: Option<Pt> = None;
    let (mut right, mut left): (Option<Pt>, Option<Pt>) = (None, None);
    for q in pts {
        let d = [q[0] - p[0], q[1] - p[1]];
        if d[0].abs() < 1e-12 && d[1].abs() < 1e-12 {
            return None;
        }
        let Some(f) = first else {
            first = Some(d);
            continue;
        };
        let turn = cross(f, d);
        if turn > 0.0 {
            if left.is_none_or(|x| cross(x, d) > 0.0) {
                left = Some(d);
            }
        } else if turn < 0.0 {
            if right.is_none_or(|x| cross(x, d) < 0.0) {
                right = Some(d);
            }
        } else if f[0] * d[0] + f[1] * d[1] < 0.0 {
            // straight behind p: half a turn
            return None;
        }
    }
    let first = first?;
    let a0 = first[1].patan2(first[0]);
    let off = |d: Option<Pt>| {
        d.map_or(0.0, |d| {
            let d = d[1].patan2(d[0]) - a0;
            if d > PI { d - TAU } else if d <= -PI { d + TAU } else { d }
        })
    };
    let (lo, hi) = (off(right).min(0.0), off(left).max(0.0));
    (hi - lo < PI).then(|| ((a0 + lo).rem_euclid(TAU), hi - lo))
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
    /// By the board's boundary segments (outline and cutouts) and its pads.
    pub fn new(m: &Mesh) -> Sight {
        let edges: Vec<(Pt, Pt)> = m.edges.iter().zip(&m.edge_tris).filter(|(_, t)| t.iter().any(|x| x.is_none())).map(|(&[a, b], _)| (m.xy[a], m.xy[b])).collect();
        let nl = m.layers.len();
        let mut bbox = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for &(a, b) in &edges {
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
            edge_seg: edges,
            bbox,
            views: (0..nl * m.xy.len()).map(|_| OnceLock::new()).collect(),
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

    /// Length of the board's diagonal: longer than any line on it.
    pub fn diagonal(&self) -> f64 {
        (self.bbox[2] - self.bbox[0]).phypot(self.bbox[3] - self.bbox[1])
    }

    /// The slots of the cells of layer l seen from p, a point on the copper of vertex v there (its pads hide nothing).
    /// Nothing that hides a cell moves while the board is routed: a view is worked out once.
    pub fn view(&self, m: &Mesh, l: usize, v: usize, p: Pt) -> std::borrow::Cow<'_, [u32]> {
        let own: &[usize] = if matches!(m.kind[v], Kind::Pad | Kind::Center) { &m.groups[m.group_on(v, l)] } else { &[] };
        if p == m.xy[v] {
            return std::borrow::Cow::Borrowed(self.views[l * m.xy.len() + v].get_or_init(|| self.walk(m, l, p, own).into()));
        }
        std::borrow::Cow::Owned(self.walk(m, l, p, own))
    }

    /// The slots of the cells of layer l seen from p, ring by ring. Pads in `own` (the copper p is on) hide nothing.
    fn walk(&self, m: &Mesh, l: usize, p: Pt, own: &[usize]) -> Vec<u32> {
        let mut out: Vec<u32> = Vec::new();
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
                let corners = [lo, [hi[0], lo[1]], hi, [lo[0], hi[1]]];
                // nothing hides anything while nothing is covered
                let hidden = k > 0 && !cover.0.is_empty() && span(p, corners.into_iter()).is_some_and(|s| cover.covers(s));
                if !hidden {
                    out.push(i as u32);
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
            // the ring's cells (one off the grid is off the board) in a fixed order, the order the caller sees them in:
            // its rows (y - k, y + k) by x, the lower first at each, then its columns (x - k, x + k) between them by
            // y, the left first at each
            let mut see = |x: Cell| if self.slot(x).is_some() { visit(x) };
            if k == 0 {
                see(c);
                continue;
            }
            for x in c.0 - k..=c.0 + k {
                see((x, c.1 - k));
                see((x, c.1 + k));
            }
            for y in c.1 - k + 1..c.1 + k {
                see((c.0 - k, y));
                see((c.0 + k, y));
            }
        }
        out
    }
}
