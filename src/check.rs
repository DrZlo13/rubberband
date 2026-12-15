// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Clearance check of the built copper, as `tools/clearance.py` does it: tracks (their arcs as drawn), vias
//! and the true outlines of pads, each pair of foreign items on a layer against the board's clearance for
//! them. The construction should never miss one; where it does, the place goes back to the search.

use crate::geom::{dist, seg_seg_dist};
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
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Track(usize),
    Via(usize),
    Pad(usize),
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
fn axis(t: &Track) -> Vec<Pt> {
    let arcs = t.drawn_arcs();
    let mut out = vec![t.pts[0]];
    let mut k = 0;
    let mut ai = 0;
    while k + 1 < t.pts.len() {
        if let Some(a) = arcs.get(ai).filter(|a| a.from == k) {
            let step = if a.r > SAG { 2.0 * (1.0 - SAG / a.r).max(-1.0).acos() } else { std::f64::consts::PI };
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
pub fn copper(r: &Router, tracks: &[Track]) -> Vec<Place> {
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
            items.push(Item { l, net: Some(n), a: m.xy[v], b: m.xy[v], rad: r.via_d[n] / 2.0, kind: Kind::Via(v) });
        }
    }
    for (pi, pad) in m.pads.iter().enumerate() {
        for (l, ring) in &pad.outline {
            for k in 0..ring.len() {
                items.push(Item { l: *l, net: pad.net, a: ring[k], b: ring[(k + 1) % ring.len()], rad: 0.0, kind: Kind::Pad(pi) });
            }
        }
    }
    let cell = |p: Pt| ((p[0] / CELL).floor() as i64, (p[1] / CELL).floor() as i64);
    let mut grid: HashMap<(usize, i64, i64), Vec<u32>> = HashMap::new();
    for (i, it) in items.iter().enumerate() {
        let (c0, c1) = (cell([it.a[0].min(it.b[0]), it.a[1].min(it.b[1])]), cell([it.a[0].max(it.b[0]), it.a[1].max(it.b[1])]));
        for x in c0.0..=c1.0 {
            for y in c0.1..=c1.1 {
                grid.entry((it.l, x, y)).or_default().push(i as u32);
            }
        }
    }
    // tracks and vias always have a net; a pad may have none
    let it = |k: Kind| if matches!(k, Kind::Via(_)) { It::Via } else { It::Track };
    let need = |x: &Item, y: &Item| -> f64 {
        match y.kind {
            Kind::Pad(p) => r.clr.pad(x.l, m.pads[p].src, it(x.kind), r.cn[x.net.unwrap()]),
            _ => r.clr.ww(x.l, (it(x.kind), r.cn[x.net.unwrap()]), (it(y.kind), r.cn[y.net.unwrap()])),
        }
    };
    let window = m.pads.iter().map(|p| p.clearance).fold(r.clr.max_ww, f64::max);
    let wide = items.iter().map(|x| x.rad).fold(0.0, f64::max);
    let mut worst: HashMap<(Option<usize>, u8, Option<usize>, u8, usize), Place> = HashMap::new();
    let code = |k: Kind| match k {
        Kind::Track(_) => 0u8,
        Kind::Via(_) => 1,
        Kind::Pad(_) => 2,
    };
    for (i, x) in items.iter().enumerate() {
        if matches!(x.kind, Kind::Pad(_)) {
            continue;
        }
        // anything within the window of its copper
        let e = window + x.rad + wide;
        let (c0, c1) = (cell([x.a[0].min(x.b[0]) - e, x.a[1].min(x.b[1]) - e]), cell([x.a[0].max(x.b[0]) + e, x.a[1].max(x.b[1]) + e]));
        let mut seen: Vec<u32> = Vec::new();
        for cx in c0.0..=c1.0 {
            for cy in c0.1..=c1.1 {
                seen.extend(grid.get(&(x.l, cx, cy)).into_iter().flatten().copied());
            }
        }
        seen.sort_unstable();
        seen.dedup();
        for j in seen {
            let y = &items[j as usize];
            if (j as usize) <= i && !matches!(y.kind, Kind::Pad(_)) || y.net.is_some() && y.net == x.net || y.kind == x.kind {
                continue;
            }
            let need = need(x, y);
            let d = (seg_seg_dist(x.a, x.b, y.a, y.b) - x.rad - y.rad).max(0.0);
            if d >= need - DRC_EPS {
                continue;
            }
            let at = closest(x.a, x.b, y.a, y.b);
            let (a, b) = ((x.net, code(x.kind)), (y.net, code(y.kind)));
            let key = if a <= b { (a.0, a.1, b.0, b.1, x.l) } else { (b.0, b.1, a.0, a.1, x.l) };
            if worst.get(&key).is_none_or(|w| d < w.d) {
                worst.insert(key, Place { l: x.l, p: at, nets: [x.net, y.net], d, need });
            }
        }
    }
    worst.into_values().collect()
}
