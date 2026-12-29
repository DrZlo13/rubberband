// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Clearance check of the built copper, as `tools/clearance.py` does it: tracks (their arcs as drawn), vias
//! and the true outlines of pads, each pair of foreign items on a layer against the board's clearance for
//! them; and tracks and vias against the board edge (nearer than the edge clearance, or off the board),
//! keepout areas barring them and holes where the pad has no copper (nearer than the hole clearance to
//! the wall). The construction should never miss one; where it does, the place goes back to the search.

use crate::fm::Portable;
use crate::geom::{dist, in_poly, ring_dist, seg_seg_dist};
use crate::board::Pt;
use crate::geometry::Track;
use crate::router::Router;
use crate::rules::It;
use std::collections::HashMap;

/// KiCad's DRC tolerance: shortfalls below it pass, mm.
pub const DRC_EPS: f64 = 5e-4;
/// Grid cell of the search, mm.
const CELL: f64 = 0.5;
/// How far an arc may bulge from the chords that stand for it in the check, mm (well under `DRC_EPS`).
const SAG: f64 = 1e-5;

/// A clearance violation: the worst place of one pair of items.
#[derive(Clone, Debug)]
pub struct Place {
    pub l: usize,
    pub p: Pt,
    pub nets: [Option<usize>; 2],
    pub d: f64,
    pub need: f64,
    /// what the second item is: "track", "via", "pad", "board edge", "keepout" or "hole"
    pub what: &'static str,
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Track(usize),
    Via(usize),
    Pad(usize),
    /// a side of the board edge
    Edge,
    /// a side of keepout area k
    Keep(usize),
    /// hole h (a point, `rad` its radius)
    Hole(usize),
}

struct Item {
    l: usize,
    net: Option<usize>,
    a: Pt,
    b: Pt,
    rad: f64,
    kind: Kind,
}

/// The axis of a track: its points, with the chords under its drawn arcs replaced by points on the arcs
/// (chords bulging less than `SAG` from them).
/// A track's middle line, arcs by chords.
pub fn axis(t: &Track) -> Vec<Pt> {
    let arcs = t.drawn_arcs();
    let mut out = vec![t.pts[0]];
    let mut k = 0;
    let mut ai = 0;
    while k + 1 < t.pts.len() {
        if let Some(a) = arcs.get(ai).filter(|a| a.from == k) {
            let step = if a.r > SAG { 2.0 * (1.0 - SAG / a.r).max(-1.0).pacos() } else { std::f64::consts::PI };
            let n = ((a.sw.abs() / step).ceil() as usize).max(1);
            out.extend((1..n).map(|j| a.at(j as f64 / n as f64)));
            out.push(t.pts[a.to]);
            k = a.to;
            ai += 1;
        } else {
            out.push(t.pts[k + 1]);
            k += 1;
        }
    }
    out
}

/// The point of segment ab nearest to segment cd (where they cross, the crossing).
fn closest(a: Pt, b: Pt, c: Pt, d: Pt) -> Pt {
    let on = |p: Pt, a: Pt, b: Pt| {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l2 = dx * dx + dy * dy;
        let u = if l2 > 0.0 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
        [a[0] + u * dx, a[1] + u * dy]
    };
    [(a, on(a, c, d)), (b, on(b, c, d)), (on(c, a, b), c), (on(d, a, b), d)]
        .into_iter()
        .min_by(|x, y| dist(x.0, x.1).total_cmp(&dist(y.0, y.1)))
        .map(|x| x.0)
        .unwrap()
}

/// Violations of the built copper: per pair of items (by kind and net) the worst place.
/// The built copper and the walls of the board, by layer and grid cell.
pub struct Layout<'a> {
    r: &'a Router,
    items: Vec<Item>,
    grid: HashMap<(usize, i64, i64), Vec<u32>>,
    /// the largest clearance any item asks
    window: f64,
}

fn cell(p: Pt) -> (i64, i64) {
    ((p[0] / CELL).floor() as i64, (p[1] / CELL).floor() as i64)
}

/// tracks and vias always have a net; a pad may have none
fn it(k: Kind) -> It {
    if matches!(k, Kind::Via(_)) { It::Via } else { It::Track }
}

impl<'a> Layout<'a> {
    pub fn new(r: &'a Router, tracks: &[Track]) -> Self {
        let m = &r.m;
        let mut items: Vec<Item> = Vec::new();
        for (ti, t) in tracks.iter().enumerate() {
            let ax = axis(t);
            if ax.len() == 1 {
                items.push(Item { l: t.layer, net: Some(t.net), a: ax[0], b: ax[0], rad: t.width / 2.0, kind: Kind::Track(ti) });
            }
            for w in ax.windows(2) {
                items.push(Item { l: t.layer, net: Some(t.net), a: w[0], b: w[1], rad: t.width / 2.0, kind: Kind::Track(ti) });
            }
        }
        for (v, n) in r.vias.iter().enumerate() {
            let Some(n) = n.map(|n| n as usize) else { continue };
            for l in 0..m.layers.len() {
                items.push(Item { l, net: Some(n), a: m.xy[v], b: m.xy[v], rad: r.via_dia(v, n) / 2.0, kind: Kind::Via(v) });
            }
        }
        for (pi, pad) in m.pads.iter().enumerate() {
            for (l, ring) in &pad.outline {
                for k in 0..ring.len() {
                    items.push(Item { l: *l, net: pad.net, a: ring[k], b: ring[(k + 1) % ring.len()], rad: 0.0, kind: Kind::Pad(pi) });
                }
            }
        }
        let w = &m.walls;
        let all: crate::mesh::LayerMask = (1 << m.layers.len()) - 1;
        let sides = |ring: &[Pt]| {
            let ring = crate::geom::open_ring(ring);
            (0..ring.len()).map(move |k| (ring[k], ring[(k + 1) % ring.len()])).collect::<Vec<_>>()
        };
        let mut walls = |mask: crate::mesh::LayerMask, a: Pt, b: Pt, rad: f64, kind: Kind| {
            items.extend((0..m.layers.len()).filter(|l| mask & 1 << l != 0).map(|l| Item { l, net: None, a, b, rad, kind }));
        };
        for (a, b) in w.outline.iter().flatten().flat_map(|r| sides(r)) {
            walls(all, a, b, 0.0, Kind::Edge);
        }
        for (k, (mask, _, area, _)) in w.keepouts.iter().enumerate() {
            for (a, b) in area.iter().flatten().flat_map(|r| sides(r)) {
                walls(*mask, a, b, 0.0, Kind::Keep(k));
            }
        }
        for (h, &(c, drill, mask, _)) in w.holes.iter().enumerate() {
            walls(mask, c, c, drill / 2.0, Kind::Hole(h));
        }
        let mut grid: HashMap<(usize, i64, i64), Vec<u32>> = HashMap::new();
        for (i, it) in items.iter().enumerate() {
            let e = it.rad;
            let (c0, c1) = (cell([it.a[0].min(it.b[0]) - e, it.a[1].min(it.b[1]) - e]), cell([it.a[0].max(it.b[0]) + e, it.a[1].max(it.b[1]) + e]));
            for x in c0.0..=c1.0 {
                for y in c0.1..=c1.1 {
                    grid.entry((it.l, x, y)).or_default().push(i as u32);
                }
            }
        }
        let window = m.pads.iter().map(|p| p.clearance).fold(r.clr.max_ww, f64::max).max(w.edge_clearance).max(w.hole_clearance);
        Layout { r, items, grid, window }
    }

    /// keepout k bars item x (its layer, its kind, a net other than the keepout's own)
    fn barred(&self, x: &Item, k: usize) -> bool {
        let w = &self.r.m.walls;
        w.keepouts[k].0 & 1 << x.l != 0 && w.keepouts[k].1[matches!(x.kind, Kind::Via(_)) as usize] && (x.net.is_none() || x.net != w.keepouts[k].3)
    }

    fn need(&self, x: &Item, y: &Item) -> f64 {
        let (r, w) = (self.r, &self.r.m.walls);
        // a via's hole keeps its own clearance from other copper, past the ring round it
        let hole = |i: &Item| match (i.kind, i.net) {
            (Kind::Via(v), Some(n)) => r.via_hold(v, n, 0.0) - i.rad,
            _ => 0.0,
        };
        let c = match y.kind {
            Kind::Pad(p) => r.clr.pad(x.l, r.m.pads[p].src, it(x.kind), r.cn[x.net.unwrap()]),
            Kind::Edge => w.edge_clearance,
            Kind::Keep(_) => 0.0,
            Kind::Hole(_) => w.hole_clearance,
            _ => r.clr.ww(x.l, (it(x.kind), r.cn[x.net.unwrap()]), (it(y.kind), r.cn[y.net.unwrap()])),
        };
        if matches!(y.kind, Kind::Pad(_) | Kind::Via(_) | Kind::Track(_)) { c.max(hole(x)).max(hole(y)) } else { c }
    }

    /// Track or via x off the board or inside a keepout barring it: (what, how far in as a negative distance,
    /// the clearance asked).
    fn outside(&self, x: &Item, mut f: impl FnMut(Kind, f64, f64)) {
        let w = &self.r.m.walls;
        if !w.outline.iter().any(|poly| in_poly(x.a, poly)) {
            let d = -w.outline.iter().flatten().map(|r| ring_dist(x.a, r)).fold(f64::INFINITY, f64::min);
            f(Kind::Edge, d, w.edge_clearance);
        }
        for k in (0..w.keepouts.len()).filter(|&k| self.barred(x, k) && w.keepouts[k].2.iter().any(|poly| in_poly(x.a, poly))) {
            let d = -w.keepouts[k].2.iter().flatten().map(|r| ring_dist(x.a, r)).fold(f64::INFINITY, f64::min) - x.rad;
            f(Kind::Keep(k), d, 0.0);
        }
    }

    /// The items nearer track or via x than their clearance from it: (index, item, distance, clearance).
    fn short(&self, x: &Item, mut f: impl FnMut(usize, &Item, f64, f64)) {
        let w = &self.r.m.walls;
        let e = self.window + x.rad;
        let (c0, c1) = (cell([x.a[0].min(x.b[0]) - e, x.a[1].min(x.b[1]) - e]), cell([x.a[0].max(x.b[0]) + e, x.a[1].max(x.b[1]) + e]));
        let mut seen: Vec<u32> = Vec::new();
        for cx in c0.0..=c1.0 {
            for cy in c0.1..=c1.1 {
                seen.extend(self.grid.get(&(x.l, cx, cy)).into_iter().flatten().copied());
            }
        }
        seen.sort_unstable();
        seen.dedup();
        for j in seen {
            let y = &self.items[j as usize];
            if y.net.is_some() && y.net == x.net || y.kind == x.kind {
                continue;
            }
            match y.kind {
                Kind::Keep(k) if !self.barred(x, k) => continue,
                Kind::Hole(h) if w.holes[h].3.is_some() && w.holes[h].3 == x.net => continue,
                _ => {}
            }
            let need = self.need(x, y);
            let raw = seg_seg_dist(x.a, x.b, y.a, y.b) - x.rad - y.rad;
            // a keepout is entered, not neared: how deep
            let d = if matches!(y.kind, Kind::Keep(_)) { raw } else { raw.max(0.0) };
            if d < need - DRC_EPS {
                f(j as usize, y, d, need);
            }
        }
    }

    /// Would a track of `net`, `width` wide, from a to b on layer l keep its clearance from all but the tracks
    /// of `beside`, if any (on the board, out of keepouts barring it)?
    pub fn clear(&self, l: usize, net: usize, width: f64, a: Pt, b: Pt, beside: Option<usize>) -> bool {
        let x = Item { l, net: Some(net), a, b, rad: width / 2.0, kind: Kind::Track(usize::MAX) };
        let mut ok = true;
        self.outside(&x, |_, _, _| ok = false);
        self.outside(&Item { a: b, ..x }, |_, _, _| ok = false);
        if ok {
            self.short(&x, |_, y, _, _| ok &= beside.is_some() && y.net == beside && matches!(y.kind, Kind::Track(_)));
        }
        ok
    }
}

/// Violations of the built copper: per pair of items (by kind and net) the worst place.
pub fn copper(r: &Router, tracks: &[Track]) -> Vec<Place> {
    let lay = Layout::new(r, tracks);
    let copper = |k: Kind| matches!(k, Kind::Track(_) | Kind::Via(_) | Kind::Pad(_));
    let mut worst: HashMap<(Option<usize>, u8, Option<usize>, u8, usize), Place> = HashMap::new();
    let code = |k: Kind| match k {
        Kind::Track(_) => (0u8, None),
        Kind::Via(_) => (1, None),
        Kind::Pad(_) => (2, None),
        Kind::Edge => (3, None),
        Kind::Keep(k) => (4, Some(k)),
        Kind::Hole(h) => (5, Some(h)),
    };
    let mut put = |x: &Item, y: &Item, at: Pt, d: f64, need: f64| {
        let (cx, cy) = (code(x.kind), code(y.kind));
        let (a, b) = ((x.net, cx.0), if copper(y.kind) { (y.net, cy.0) } else { (cy.1, cy.0) });
        let key = if a <= b || !copper(y.kind) { (a.0, a.1, b.0, b.1, x.l) } else { (b.0, b.1, a.0, a.1, x.l) };
        if worst.get(&key).is_none_or(|w| d < w.d) {
            let what = match y.kind {
                Kind::Track(_) => "track",
                Kind::Via(_) => "via",
                Kind::Pad(_) => "pad",
                Kind::Edge => "board edge",
                Kind::Keep(_) => "keepout",
                Kind::Hole(_) => "hole",
            };
            worst.insert(key, Place { l: x.l, p: at, nets: [x.net, y.net], d, need, what });
        }
    };
    for (i, x) in lay.items.iter().enumerate() {
        if !matches!(x.kind, Kind::Track(_) | Kind::Via(_)) {
            continue;
        }
        // wholly off the board, or inside a keepout barring it (its sides found by the search otherwise)
        lay.outside(x, |kind, d, need| put(x, &Item { kind, net: None, ..*x }, x.a, d, need));
        // anything within the window of its copper (a pair of tracks and vias once)
        lay.short(x, |j, y, d, need| {
            if !(j <= i && matches!(y.kind, Kind::Track(_) | Kind::Via(_))) {
                put(x, y, closest(x.a, x.b, y.a, y.b), d, need);
            }
        });
    }
    worst.into_values().collect()
}
