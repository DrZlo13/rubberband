// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! The rubber-band core: what the theory says about a topology, without our additions.
//!
//! Sketch (Leiserson–Maley 1985, Maley 1987): on each layer, features (pads as polygons, placed vias
//! as disks, the board outline) and two-terminal wires given up to homotopy. The router's topology
//! gives the wires: every run of a net path on a layer is a wire between its end copper.
//!
//! Rubber band (RBE): the shortest path of a wire in its homotopy class, zero width. Bands are found by
//! the funnel over the obstacle triangulation (`geometry::tan_runs`); bands sharing a
//! corner wrap it at radii HAIR * (rank + 1), so their order there is kept and cut contents can be read
//! off the geometry. A band is clipped where it leaves its own end copper (the wire may start anywhere
//! in it).
//!
//! Cut test (LM85 Thm 2, Maley 6c, Gao et al. 1988 Thm 1): a cut runs from a feature vertex p to the
//! closest point q of another feature. Its flow is the sum of the widths and spacings of the bands
//! crossing it (each crossing counted; free space minus convex obstacles is locally CAT(0), so taut
//! bands cross a segment the least number of times their classes allow). The topology is routable iff
//! no cut needs more room than its length. Strict: working widths, every crossing a separate wire.
//! With additions: neck-down widths, adjacent crossings of one net share copper, a net's own copper at
//! a cut end takes its wire.
//!
//! Construction (Maley 5a–6c, Gao et al. 1988): around every feature f near a wire, a forbidden zone
//! whose radius toward the wire is the clearance of f plus the content of the half-cut from f to the
//! nearest band point plus half the width. The wire is the shortest path around the zones, on the
//! sides its band passes them. Zones from one radius at the nearest point (Gao splits a feature into
//! sectors by rays): an approximation, exact for point features.

use crate::fm::Portable;
use rustc_hash::FxHashMap as HashMap;

use rayon::prelude::*;

use crate::board::Pt;
use crate::geom::{dist, in_ring};
use crate::geometry::{dedup_path, disk_path_keep, Arc, DUP, HAIR, is_obstacle, runs, stack_radius, tan_runs, tracks_from, InflateStats, Nd, Run, Track};
use crate::mesh::Kind;
use crate::router::{Router, EPS};
use crate::rules::It;

/// Grid cell for band segments and pads, mm.
const CELL: f64 = 0.5;
/// Features farther than this from a band get no zone for it, mm. A bound on cost alone, not on the board: a
/// zone's half-cut runs through free space and may be of any length, as a cut of `check` may, but taking every
/// feature a band sees costs the construction tenfold. A zone left out shows in the built copper, which is
/// checked (`check::copper`) and routed again where it misses (`hold`). The widest zone met so far: 3.9 mm (nine
/// wires between the rows of a DIP).
const REACH: f64 = 8.0;
/// Vertex of the zone of a terminal (not a vertex of the mesh).
const TERM: usize = usize::MAX - 2;

fn orient(a: Pt, b: Pt, c: Pt) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// A point in whole nanometres, where the crossing test is exact: a point on a line is on it, not a rounding
/// error away to either side (a band wrapping the vertex a cut starts from passes through it).
type Nm = [i64; 2];

fn nm(p: Pt) -> Nm {
    [(p[0] * 1e6).round() as i64, (p[1] * 1e6).round() as i64]
}

/// A point this close to a line is on it, nm: the step of `nm`, the most a point computed on the line (the
/// closest point of a feature on a band) is off it once rounded.
const ON: i128 = 1;

fn orient_nm(a: Nm, b: Nm, c: Nm) -> i128 {
    (b[0] - a[0]) as i128 * (c[1] - a[1]) as i128 - (b[1] - a[1]) as i128 * (c[0] - a[0]) as i128
}

/// Whether segment c-d crosses segment a-b: then the sides (orientations) of a and b to c-d, the crossing
/// at a where the first is 0, at b where the second is. An end of c-d on the line of a-b counts as being on
/// its left (symbolic perturbation), so a polyline passing through a vertex crosses once, and one touching
/// a-b from the left and turning back zero times (from the right, twice).
fn crossing(a: Nm, b: Nm, c: Nm, d: Nm) -> Option<(i128, i128)> {
    if (orient_nm(a, b, c) >= 0) == (orient_nm(a, b, d) >= 0) {
        return None;
    }
    let (oa, ob) = (orient_nm(c, d, a), orient_nm(c, d, b));
    if (oa >= 0) == (ob >= 0) {
        return None;
    }
    Some((oa, ob))
}

/// Room in half-nanometres: widths and clearances are whole nanometres (KiCad's), so their halves are exact, and a
/// cut's need is a sum of whole numbers, the same in any order and on any processor.
type Hn = i64;

fn hn(x: f64) -> Hn {
    (x * 2e6).round() as Hn
}

/// A cut is unsafe where its content needs more than this beyond its length, half-nanometres.
const SHORT: Hn = 2;

/// Where segment c-d crosses segment a-b (`crossing`): the parameter along a-b.
fn cross_t(a: Pt, b: Pt, c: Pt, d: Pt) -> Option<f64> {
    crossing(nm(a), nm(b), nm(c), nm(d)).map(|(oa, ob)| oa as f64 / (oa - ob) as f64)
}

/// Proper crossing of segments a-b and c-d away from their ends.
fn segs_cross(a: Pt, b: Pt, c: Pt, d: Pt) -> bool {
    let (oc, od, oa, ob) = (orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b));
    let la = dist(a, b).max(1e-12);
    let lc = dist(c, d).max(1e-12);
    let tol = 1e-9;
    oc * od < 0.0 && oa * ob < 0.0 && oc.abs() > tol * la && od.abs() > tol * la && oa.abs() > tol * lc && ob.abs() > tol * lc
}

pub(crate) fn closest_on_seg(p: Pt, a: Pt, b: Pt) -> Pt {
    let ab = [b[0] - a[0], b[1] - a[1]];
    let l2 = ab[0] * ab[0] + ab[1] * ab[1];
    let t = if l2 < 1e-18 { 0.0 } else { (((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / l2).clamp(0.0, 1.0) };
    [a[0] + t * ab[0], a[1] + t * ab[1]]
}

/// Grid cells a segment passes through, from a, walked exactly in whole nanometres (`nm`): where it passes
/// through a corner, the cells on both sides of it as well, so two segments crossing anywhere meet in a cell.
fn cells(a: Pt, b: Pt, mut f: impl FnMut((i64, i64))) {
    const C: i64 = (CELL * 1e6) as i64;
    let (a, b) = (nm(a), nm(b));
    let (mut x, mut y) = (a[0].div_euclid(C), a[1].div_euclid(C));
    let (x1, y1) = (b[0].div_euclid(C), b[1].div_euclid(C));
    let (dx, dy) = (((b[0] - a[0]).abs()) as i128, ((b[1] - a[1]).abs()) as i128);
    let (sx, sy) = (if b[0] > a[0] { 1 } else { -1 }, if b[1] > a[1] { 1 } else { -1 });
    // distance along each axis from a to the next cell edge ahead
    let mut nx = (if sx > 0 { (x + 1) * C - a[0] } else { a[0] - x * C }) as i128;
    let mut ny = (if sy > 0 { (y + 1) * C - a[1] } else { a[1] - y * C }) as i128;
    f((x, y));
    while (x, y) != (x1, y1) {
        // which edge comes first: nx / dx against ny / dy
        let order = if x == x1 { std::cmp::Ordering::Greater } else if y == y1 { std::cmp::Ordering::Less } else { (nx * dy).cmp(&(ny * dx)) };
        match order {
            std::cmp::Ordering::Less => {
                x += sx;
                nx += C as i128;
            }
            std::cmp::Ordering::Greater => {
                y += sy;
                ny += C as i128;
            }
            std::cmp::Ordering::Equal => {
                f((x + sx, y));
                f((x, y + sy));
                x += sx;
                y += sy;
                nx += C as i128;
                ny += C as i128;
            }
        }
        f((x, y));
    }
}

/// Band segments (band, index in its clipped polyline) by cell, in one array over the box of the cells used.
struct CellGrid {
    x0: i64,
    y0: i64,
    w: i64,
    h: i64,
    /// items of cell i: `items[start[i]..start[i + 1]]`, in the order they were put
    start: Vec<u32>,
    items: Vec<(u32, u32)>,
}

impl CellGrid {
    fn new(at: Vec<((i64, i64), (u32, u32))>) -> CellGrid {
        let (mut x0, mut y0, mut x1, mut y1) = (i64::MAX, i64::MAX, i64::MIN, i64::MIN);
        for &((x, y), _) in &at {
            (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
        }
        if at.is_empty() {
            return CellGrid { x0: 0, y0: 0, w: 0, h: 0, start: vec![0], items: Vec::new() };
        }
        let (w, h) = (x1 - x0 + 1, y1 - y0 + 1);
        let idx = |(x, y): (i64, i64)| ((y - y0) * w + (x - x0)) as usize;
        let mut start = vec![0u32; (w * h) as usize + 1];
        for &(c, _) in &at {
            start[idx(c) + 1] += 1;
        }
        for i in 0..start.len() - 1 {
            start[i + 1] += start[i];
        }
        let mut fill = start.clone();
        let mut items = vec![(0, 0); at.len()];
        for (c, it) in at {
            let i = idx(c);
            items[fill[i] as usize] = it;
            fill[i] += 1;
        }
        CellGrid { x0, y0, w, h, start, items }
    }

    fn get(&self, (x, y): (i64, i64)) -> &[(u32, u32)] {
        if x < self.x0 || y < self.y0 || x >= self.x0 + self.w || y >= self.y0 + self.h {
            return &[];
        }
        let i = ((y - self.y0) * self.w + (x - self.x0)) as usize;
        &self.items[self.start[i] as usize..self.start[i + 1] as usize]
    }
}

/// A wire's rubber band on its layer.
pub struct Band {
    pub net: usize,
    pub l: usize,
    /// from the start vertex to the end vertex
    pub pts: Vec<Pt>,
    /// clipped to outside its end copper (empty: the band never leaves it)
    pub clip: Vec<Pt>,
    /// circles of the taut hairline path (vertex, side by the sign of `s`)
    nodes: Vec<Nd>,
}

/// Terminal of a wire: where its end stands in its end copper. The disk of the wire's width there is the
/// copper the wire cannot avoid, what other wires see of it beside its pad (a wire wider than the pad sticks
/// out there; where it leaves is the construction's choice, kept clear by the zones of the features round
/// it). Fixed from the band before construction, so every wire sees the same ends the wires are built to.
#[derive(Clone, Copy, Debug)]
pub struct Term {
    pub band: usize,
    pub net: usize,
    pub l: usize,
    /// the end vertex
    pub v: usize,
    /// the wire's end point
    pub e: Pt,
    /// the wire's width there
    pub w: f64,
    /// at the pin's outline, the wire running to it along the pin's axis (`straight_out`)
    pub out: bool,
}

/// Pads of a layer binned by bounding box.
struct PadGrid {
    cells: HashMap<(i64, i64), Vec<usize>>,
}

impl PadGrid {
    fn new(r: &Router, l: usize) -> PadGrid {
        let mut cells: HashMap<(i64, i64), Vec<usize>> = HashMap::default();
        for (i, p) in r.m.pads.iter().enumerate() {
            if !p.on(l) {
                continue;
            }
            let b = p.bbox;
            for x in (b[0] / CELL).floor() as i64..=(b[2] / CELL).floor() as i64 {
                for y in (b[1] / CELL).floor() as i64..=(b[3] / CELL).floor() as i64 {
                    cells.entry((x, y)).or_default().push(i);
                }
            }
        }
        PadGrid { cells }
    }

    /// Pads whose cells meet the box.
    fn in_box(&self, x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<usize> {
        let mut v = Vec::new();
        for x in (x0 / CELL).floor() as i64..=(x1 / CELL).floor() as i64 {
            for y in (y0 / CELL).floor() as i64..=(y1 / CELL).floor() as i64 {
                if let Some(ps) = self.cells.get(&(x, y)) {
                    v.extend_from_slice(ps);
                }
            }
        }
        v.sort_unstable();
        v.dedup();
        v
    }

    /// Pads whose cells the segment passes.
    fn along(&self, a: Pt, b: Pt) -> Vec<usize> {
        let mut v = Vec::new();
        cells(a, b, |c| {
            if let Some(ps) = self.cells.get(&c) {
                v.extend_from_slice(ps);
            }
        });
        v.sort_unstable();
        v.dedup();
        v
    }
}

/// The sketch of a topology: wires, their bands, and per layer the band segments binned.
pub struct Sketch {
    runs: Vec<Run>,
    pub bands: Vec<Band>,
    /// terminals of the bands that leave their end copper; `ends[b]`: band b's start and end terminal
    pub terms: Vec<Term>,
    ends: Vec<[Option<usize>; 2]>,
    /// the terminals in the copper of each pad on each layer (`l * pads + pad`), in order
    pad_terms: Vec<Vec<usize>>,
    grid: Vec<CellGrid>,
    /// the corners and ends of the clipped bands by layer and cell
    corner_grid: Vec<HashMap<(i64, i64), Vec<Pt>>>,
    pads: Vec<PadGrid>,
    /// boundary edges of the board (the outline and cutouts)
    outline: Vec<(Pt, Pt, u32)>,
    outline_grid: HashMap<(i64, i64), Vec<u32>>,
    /// what a point sees through free space (pads and the board edge block)
    sight: crate::sight::Sight,
}

/// Is p in the copper at vertex v on layer l: its pad group there, or the via placed at it.
fn in_copper(r: &Router, v: usize, l: usize, p: Pt) -> bool {
    let m = &r.m;
    match m.kind[v] {
        Kind::Pad | Kind::Center => m.groups[m.group_on(v, l)].iter().any(|&i| m.pads[i].on(l) && m.pads[i].contains(p)),
        Kind::Site => r.vias[v].is_some_and(|n| dist(p, m.xy[v]) < r.via_dia(v, n as usize) / 2.0),
        Kind::Outline => false,
    }
}

/// Where the ray from vertex v toward p leaves v's copper on layer l (`or` if v has no copper there):
/// the end of a wire heading for p (on the axis of a pad when p is).
fn toward_edge(r: &Router, v: usize, l: usize, p: Pt, or: Pt) -> Pt {
    let c = r.m.xy[v];
    if !in_copper(r, v, l, c) {
        return or;
    }
    if in_copper(r, v, l, p) {
        return p;
    }
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..40 {
        let mid = (lo + hi) / 2.0;
        if in_copper(r, v, l, crate::geom::lerp(c, p, mid)) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    crate::geom::lerp(c, p, lo)
}

/// Distance from p to the edge of the copper at vertex v on layer l a wire may run on (0 outside it): a pad
/// less the keepouts barring tracks over it.
fn copper_depth(r: &Router, v: usize, l: usize, p: Pt) -> f64 {
    let m = &r.m;
    if !in_copper(r, v, l, p) {
        return 0.0;
    }
    match m.kind[v] {
        Kind::Pad | Kind::Center => {
            let pad = m.groups[m.group_on(v, l)].iter().filter(|&&i| m.pads[i].on(l) && in_ring(p, &m.pads[i].ring)).map(|&i| crate::geom::ring_dist(p, &m.pads[i].ring)).fold(0.0, f64::max);
            // the keepouts follow the board's pads in the mesh; only those nearer than the pad's edge count
            let near = |k: &&crate::mesh::Pad| k.on(l) && p[0] > k.bbox[0] - pad && p[0] < k.bbox[2] + pad && p[1] > k.bbox[1] - pad && p[1] < k.bbox[3] + pad;
            m.pads.iter().rev().take_while(|k| k.src == crate::mesh::KEEPOUT).filter(near).map(|k| if in_ring(p, &k.ring) { 0.0 } else { k.out_dist(p) }).fold(pad, f64::min)
        }
        Kind::Site => r.vias[v].map_or(0.0, |n| r.via_dia(v, n as usize) / 2.0 - dist(p, m.xy[v])),
        Kind::Outline => 0.0,
    }
}

/// A terminal whose end disk lies in its via's copper: that copper is the terminal (the via's own vertex is
/// the feature others see; a disk of its own beside the via's centre could fall on the other side of a wire
/// passing the via).
fn in_via(r: &Router, t: &Term) -> bool {
    r.m.kind[t.v] == Kind::Site && copper_depth(r, t.v, t.l, t.e) >= t.w / 2.0 - 1e-9
}

/// A point of v's copper at least `depth` inside its edge, on the way from q to the vertex: a wire end there
/// keeps its copper within the pad. Where that way reaches the depth only at the vertex (copper about as
/// thin as the wire: only its middle is deep enough), the deep point closest to q; the vertex if none.
fn inset(r: &Router, v: usize, l: usize, q: Pt, depth: f64) -> Pt {
    let m = &r.m;
    let c = m.xy[v];
    for k in 0..40 {
        let x = crate::geom::lerp(q, c, k as f64 / 40.0);
        if copper_depth(r, v, l, x) >= depth {
            return x;
        }
    }
    let b = match m.kind[v] {
        Kind::Pad | Kind::Center => m.groups[m.group_on(v, l)].iter().filter(|&&i| m.pads[i].on(l)).map(|&i| m.pads[i].bbox).fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |a, b| [a[0].min(b[0]), a[1].min(b[1]), a[2].max(b[2]), a[3].max(b[3])]),
        _ => return c,
    };
    let step = ((b[2] - b[0]).min(b[3] - b[1]) / 40.0).max(1e-4);
    let mut best: Option<(f64, Pt)> = None;
    let mut y = b[1];
    while y <= b[3] {
        let mut x = b[0];
        while x <= b[2] {
            let p = [x, y];
            if best.is_none_or(|e| dist(p, q) < e.0) && copper_depth(r, v, l, p) >= depth - 1e-9 {
                best = Some((dist(p, q), p));
            }
            x += step;
        }
        y += step;
    }
    best.map_or(c, |e| e.1)
}

/// The end q of a wire of net `net`, width w, in the pad at vertex v, moved back toward the pad's axis where it took
/// more than its share of the room beside the pins next to it: their wires end at their centers' height with a
/// clearance of their own, and of what the two leave between them each end may take half (none in a row of pins
/// the wires just fit; both ends placed independently, each sees the other's half free).
fn beside_pins(r: &Router, pads: &PadGrid, v: usize, l: usize, net: usize, w: f64, mut q: Pt) -> Pt {
    let m = &r.m;
    if m.kind[v] != Kind::Center {
        return q;
    }
    let c = m.xy[v];
    let reach = dist(c, q) * 2.0 + w + r.clr.max_ww + 0.5;
    for i in pads.in_box(c[0] - reach, c[1] - reach, c[0] + reach, c[1] + reach) {
        let p = &m.pads[i];
        let Some(o) = p.net.filter(|&o| o != net && r.net_pads[o].len() >= 2) else { continue };
        let x = m.xy[p.center];
        let d = dist(c, x);
        let free = ((d - r.cw(l, net, o) - (w + r.w_at(o, p.center)) / 2.0) / 2.0).max(0.0);
        let u = [(x[0] - c[0]) / d, (x[1] - c[1]) / d];
        let over = (q[0] - c[0]) * u[0] + (q[1] - c[1]) * u[1] - free;
        if over > 0.0 {
            q = [q[0] - over * u[0], q[1] - over * u[1]];
        }
    }
    q
}

/// The end of a wire of net `net`, width w, at the pin v of a row the wire just fits (pins either side of it whose
/// clearances meet at its axis): on the pin's axis at its outline, on the side of q. There is one way out of such a pin,
/// straight; an end deeper in it would leave the mouth of the row to a path between circles that touch, where what
/// the zones have to spare turns it microns off the axis. None elsewhere.
fn straight_out(r: &Router, pads: &PadGrid, v: usize, l: usize, net: usize, w: f64, q: Pt) -> Option<Pt> {
    let m = &r.m;
    if m.kind[v] != Kind::Center {
        return None;
    }
    let c = m.xy[v];
    let reach = w + r.clr.max_ww + 0.1;
    // how much wider than it needs the way to a pin beside is, with the way to it square to its flank
    let near: Vec<Pt> = pads
        .in_box(c[0] - reach, c[1] - reach, c[0] + reach, c[1] + reach)
        .into_iter()
        .filter(|&i| m.pads[i].net != Some(net))
        .filter_map(|i| {
            let ring = &m.pads[i].ring;
            let f = (0..ring.len()).map(|k| closest_on_seg(c, ring[k], ring[(k + 1) % ring.len()])).min_by(|a, b| dist(c, *a).total_cmp(&dist(c, *b)))?;
            let d = dist(c, f);
            (d - w / 2.0 - r.pad_clr(l, &m.pads[i], net) < crate::geometry::GRAZE).then(|| [(f[0] - c[0]) / d, (f[1] - c[1]) / d])
        })
        .collect();
    let u = *near.iter().find(|a| near.iter().any(|b| a[0] * b[0] + a[1] * b[1] < -0.999))?;
    let side = (q[0] - c[0]) * -u[1] + (q[1] - c[1]) * u[0];
    let b = m.pads[m.owner[v]?].bbox;
    let far = side.signum() * dist([b[0], b[1]], [b[2], b[3]]);
    Some(toward_edge(r, v, l, [c[0] - u[1] * far, c[1] + u[0] * far], c))
}

/// Where the end of a wire of net `net`, width w, stands in the copper at vertex v: q (the exit's axis, w/2
/// deep) if the wire's copper there keeps its clearance from the foreign pads and vias, else the closest
/// such point of the copper at least w/2 deep, else the one with the most margin. Only
/// fixed features count: other wires' ends are placed the same way, independently.
fn end_point(r: &Router, pads: &PadGrid, v: usize, l: usize, net: usize, w: f64, q: Pt) -> Pt {
    let m = &r.m;
    let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    match m.kind[v] {
        Kind::Pad | Kind::Center => {
            for &i in &m.groups[m.group_on(v, l)] {
                if m.pads[i].on(l) {
                    let b = m.pads[i].bbox;
                    (x0, y0, x1, y1) = (x0.min(b[0]), y0.min(b[1]), x1.max(b[2]), y1.max(b[3]));
                }
            }
        }
        Kind::Site => match r.vias[v] {
            Some(n) => {
                let (c, rv) = (m.xy[v], r.via_dia(v, n as usize) / 2.0);
                (x0, y0, x1, y1) = (c[0] - rv, c[1] - rv, c[0] + rv, c[1] + rv);
            }
            None => return q,
        },
        Kind::Outline => return q,
    }
    if x0 > x1 {
        return q;
    }
    let reach = w / 2.0 + r.clr.max_ww + 0.5;
    let fpads: Vec<usize> = pads.in_box(x0 - reach, y0 - reach, x1 + reach, y1 + reach).into_iter().filter(|&i| m.pads[i].net != Some(net)).collect();
    let vias: Vec<usize> = m.verts_near(x0 - reach, y0 - reach, x1 + reach, y1 + reach).into_iter().filter(|&s| m.kind[s] == Kind::Site && r.vias[s].is_some_and(|n| n as usize != net)).collect();
    // the smallest margin of the wire's end copper at p over the clearances to the foreign pads and vias
    let slack = |p: Pt| {
        let a = fpads.iter().map(|&i| {
            let pd = &m.pads[i];
            if in_ring(p, &pd.ring) { f64::NEG_INFINITY } else { pd.out_dist(p) - r.pad_clr(l, pd, net) - w / 2.0 }
        });
        let b = vias.iter().map(|&s| dist(p, m.xy[s]) - r.clr_for(s, l, net) - w / 2.0);
        a.chain(b).fold(f64::INFINITY, f64::min)
    };
    if slack(q) >= -1e-9 {
        return q;
    }
    // the clear point closest to q; with none, the point of the most margin
    let step = ((x1 - x0).max(y1 - y0) / 80.0).max(1e-3);
    let mut near: Option<(f64, Pt)> = None;
    let mut most: Option<(f64, Pt)> = None;
    let mut y = y0;
    while y <= y1 {
        let mut x = x0;
        while x <= x1 {
            let p = [x, y];
            if copper_depth(r, v, l, p) >= w / 2.0 {
                let s = slack(p);
                if s >= -1e-9 && near.is_none_or(|b| dist(p, q) < b.0) {
                    near = Some((dist(p, q), p));
                }
                if most.is_none_or(|b| s > b.0 + 1e-9 || s > b.0 - 1e-9 && dist(p, q) < dist(b.1, q)) {
                    most = Some((s, p));
                }
            }
            x += step;
        }
        y += step;
    }
    near.or(most).map_or(q, |b| b.1)
}

/// Part of a polyline outside the copper at its two end vertices: cut where it first leaves the start
/// copper and where it last enters the end copper (bisection to the boundary).
fn clip_band(r: &Router, l: usize, v0: usize, v1: usize, pts: &[Pt]) -> Vec<Pt> {
    let bisect = |a: Pt, b: Pt, inside: &dyn Fn(Pt) -> bool| -> Pt {
        // a inside, b outside
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..40 {
            let mid = (lo + hi) / 2.0;
            if inside(crate::geom::lerp(a, b, mid)) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        crate::geom::lerp(a, b, hi)
    };
    let in0 = |p: Pt| in_copper(r, v0, l, p);
    let in1 = |p: Pt| in_copper(r, v1, l, p);
    let n = pts.len();
    let Some(i) = (0..n).find(|&i| !in0(pts[i])) else { return Vec::new() };
    let Some(j) = (0..n).rev().find(|&j| !in1(pts[j])) else { return Vec::new() };
    let sp = if i > 0 { bisect(pts[i - 1], pts[i], &in0) } else { pts[0] };
    let ep = if j + 1 < n { bisect(pts[j + 1], pts[j], &in1) } else { pts[n - 1] };
    // the band leaves the start copper on segment i-1 -> i and enters the end copper on j -> j+1
    if j + 1 < i {
        return Vec::new();
    }
    if j + 1 == i {
        // both on one segment: in order along it, or the coppers overlap there
        let (a, b) = (pts[j], pts[i]);
        let t = |p: Pt| ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / dist(a, b).powi(2).max(1e-18);
        return if t(sp) < t(ep) { vec![sp, ep] } else { Vec::new() };
    }
    let mut out = Vec::with_capacity(j - i + 3);
    out.push(sp);
    out.extend_from_slice(&pts[i..=j]);
    out.push(ep);
    out.dedup_by(|a, b| dist(*a, *b) < 1e-12);
    out
}

impl Sketch {
    pub fn new(r: &Router) -> Sketch {
        Self::build(r)
    }

    /// Net of a band.
    pub fn net(&self, b: usize) -> usize {
        self.bands[b].net
    }

    fn build(r: &Router) -> Sketch {
        let m = &r.m;
        let runs = runs(r);
        let hair = tan_runs(r, &runs);
        let bands: Vec<Band> = runs
            .par_iter()
            .zip(hair)
            .map(|(run, (t, nodes))| {
                let clip = clip_band(r, run.l, run.v0, run.v1, &t.pts);
                Band { net: run.net, l: run.l, pts: t.pts, clip, nodes }
            })
            .collect();
        if let Ok(n) = std::env::var("RB_DEBUG_BAND") {
            for b in bands.iter().filter(|b| m.net_names[b.net] == n) {
                eprintln!("band {} l{} pts {:.3?} clip {:.3?}", n, b.l, b.pts, b.clip);
            }
        }
        let nl = m.layers.len();
        let pads: Vec<PadGrid> = (0..nl).map(|l| PadGrid::new(r, l)).collect();
        let mut terms: Vec<Term> = Vec::new();
        let mut ends: Vec<[Option<usize>; 2]> = vec![[None, None]; bands.len()];
        for (b, (band, run)) in bands.iter().zip(&runs).enumerate() {
            let k = band.clip.len();
            if k < 2 {
                continue;
            }
            for (i, (v, x, next)) in [(run.v0, band.clip[0], band.clip[1]), (run.v1, band.clip[k - 1], band.clip[k - 2])].into_iter().enumerate() {
                // the wire's width at this end (a neck-down at the other end does not reach here)
                let w = r.w_at(run.net, v);
                // the wire heads for the corner the band wraps first, and passes it by its clearance on the
                // band's side: toward that side of the corner (aimed at the corner itself, an end next to a
                // wide corner faces it and would have to wrap it by more than half a turn)
                let first = if i == 0 { band.nodes.iter().find(|nd| nd.v != usize::MAX) } else { band.nodes.iter().rev().find(|nd| nd.v != usize::MAX) };
                let aim = first.filter(|nd| dist(nd.c, next) < 2.0 * crate::geometry::HAIR && crate::geometry::vertex_core(r, nd.v, band.l, run.net) > 0.0).map_or(next, |nd| {
                    let (c, p) = (nd.c, m.xy[v]);
                    let rr = crate::geometry::vertex_core(r, nd.v, band.l, run.net) + r.w_at(run.net, nd.v) / 2.0;
                    let d = dist(p, c);
                    if d <= rr + 1e-9 {
                        return next;
                    }
                    let s = if i == 0 { nd.s } else { -nd.s };
                    let u = [(p[0] - c[0]) / d, (p[1] - c[1]) / d];
                    let a = (rr / d).pacos();
                    [a, -a].into_iter().map(|a| [c[0] + rr * (u[0] * a.pcos() - u[1] * a.psin()), c[1] + rr * (u[0] * a.psin() + u[1] * a.pcos())]).find(|&t| orient(p, t, c) * s > 0.0).unwrap_or(next)
                });
                let q = inset(r, v, band.l, toward_edge(r, v, band.l, aim, x), w / 2.0);
                let out = straight_out(r, &pads[band.l], v, band.l, run.net, w, q);
                let e = out.unwrap_or_else(|| end_point(r, &pads[band.l], v, band.l, run.net, w, beside_pins(r, &pads[band.l], v, band.l, run.net, w, q)));
                ends[b][i] = Some(terms.len());
                terms.push(Term { band: b, net: run.net, l: band.l, v, e, w, out: out.is_some() });
            }
        }
        let mut at: Vec<Vec<((i64, i64), (u32, u32))>> = vec![Vec::new(); nl];
        for (b, band) in bands.iter().enumerate() {
            for (k, w) in band.clip.windows(2).enumerate() {
                cells(w[0], w[1], |c| at[band.l].push((c, (b as u32, k as u32))));
            }
        }
        let grid: Vec<CellGrid> = at.into_iter().map(CellGrid::new).collect();
        let mut corner_grid: Vec<HashMap<(i64, i64), Vec<Pt>>> = vec![HashMap::default(); nl];
        for band in &bands {
            for e in &band.clip {
                corner_grid[band.l].entry(((e[0] / CELL).floor() as i64, (e[1] / CELL).floor() as i64)).or_default().push(*e);
            }
        }
        let outline: Vec<(Pt, Pt, u32)> = m.edges.iter().zip(&m.edge_tris).filter(|(_, t)| t.iter().any(|x| x.is_none())).map(|(&[a, b], _)| (m.xy[a], m.xy[b], m.edge_ring[a].min(m.edge_ring[b]))).collect();
        let mut outline_grid: HashMap<(i64, i64), Vec<u32>> = HashMap::default();
        for (i, &(a, b, _)) in outline.iter().enumerate() {
            cells(a, b, |c| outline_grid.entry(c).or_default().push(i as u32));
        }
        let sight = crate::sight::Sight::new(m, &outline.iter().map(|&(a, b, _)| (a, b)).collect::<Vec<_>>());
        let np = m.pads.len();
        let mut pad_terms = vec![Vec::new(); nl * np];
        for (ti, t) in terms.iter().enumerate() {
            if matches!(m.kind[t.v], Kind::Pad | Kind::Center) {
                for &pad in &m.groups[m.group_on(t.v, t.l)] {
                    let at: &mut Vec<usize> = &mut pad_terms[t.l * np + pad];
                    if at.last() != Some(&ti) {
                        at.push(ti);
                    }
                }
            }
        }
        Sketch { runs, bands, terms, ends, pad_terms, grid, corner_grid, pads, outline, outline_grid, sight }
    }

    /// Corners and ends of the clipped bands of layer l in the box lo-hi.
    fn corners_in(&self, l: usize, lo: Pt, hi: Pt) -> Vec<Pt> {
        let c = |v: f64| (v / CELL).floor() as i64;
        let mut out = Vec::new();
        for x in c(lo[0])..=c(hi[0]) {
            for y in c(lo[1])..=c(hi[1]) {
                out.extend(self.corner_grid[l].get(&(x, y)).into_iter().flatten());
            }
        }
        out
    }

    /// Bands crossing the open segment a-b of layer l, in order from a: (distance from a, band). Segment
    /// `skip` (band, index in its clipped polyline) is left out.
    fn crossings(&self, l: usize, a: Pt, b: Pt, skip: Option<(usize, u32)>) -> Vec<(f64, usize)> {
        let len = dist(a, b);
        // a segment in several cells of the cut is met in each: its crossing once (the same one every time)
        // (|oa|, |oa| + |ob|, band, segment): the crossing at the fraction |oa| / (|oa| + |ob|) of the way from a
        let mut out: Vec<(i128, i128, u32, u32)> = Vec::new();
        let (an, bn) = (nm(a), nm(b));
        cells(a, b, |c| {
            for &(bi, k) in self.grid[l].get(c) {
                if skip == Some((bi as usize, k)) {
                    continue;
                }
                let pl = &self.bands[bi as usize].clip;
                let (c, d) = (pl[k as usize], pl[k as usize + 1]);
                let (cn, dn) = (nm(c), nm(d));
                if let Some((oa, ob)) = crossing(an, bn, cn, dn) {
                    let cd2 = (dn[0] - cn[0]) as i128 * (dn[0] - cn[0]) as i128 + (dn[1] - cn[1]) as i128 * (dn[1] - cn[1]) as i128;
                    // a or b within a nanometre of the segment's line is on it (`ON`): the crossing is at that end
                    if oa * oa > ON * ON * cd2 && ob * ob > ON * ON * cd2 {
                        out.push((oa.abs(), oa.abs() + ob.abs(), bi, k));
                    }
                }
            }
        });
        // in exact order along the cut: bands through one point (wrapping one vertex) by number, not by rounding
        out.sort_by(|x, y| (x.0 * y.1).cmp(&(y.0 * x.1)).then((x.2, x.3).cmp(&(y.2, y.3))));
        out.dedup_by_key(|x| (x.2, x.3));
        out.into_iter().map(|(p, q, bi, _)| (p as f64 / q as f64 * len, bi as usize)).collect()
    }

    /// Proper crossings between clipped bands of different wires: (layer, point, band, band).
    fn band_crossings(&self) -> Vec<(usize, Pt, usize, usize)> {
        let mut out = Vec::new();
        for (bi, band) in self.bands.iter().enumerate() {
            for w in band.clip.windows(2) {
                let mut segs: Vec<(u32, u32)> = Vec::new();
                cells(w[0], w[1], |c| {
                    segs.extend_from_slice(self.grid[band.l].get(c));
                });
                segs.sort_unstable();
                segs.dedup();
                for (bj, k) in segs {
                    let bj = bj as usize;
                    if bj <= bi || self.bands[bj].net == band.net {
                        continue;
                    }
                    let pl = &self.bands[bj].clip;
                    let (c, d) = (pl[k as usize], pl[k as usize + 1]);
                    if segs_cross(w[0], w[1], c, d) {
                        let t = cross_t(w[0], w[1], c, d).unwrap_or(0.5);
                        out.push((band.l, crate::geom::lerp(w[0], w[1], t), bi, bj));
                    }
                }
            }
        }
        out
    }

    /// Does the open segment a-b of layer l pass through copper of a pad (other than at its ends) or
    /// leave the board.
    fn blocked(&self, r: &Router, l: usize, a: Pt, b: Pt, skip: &[usize]) -> bool {
        self.pads_across(r, l, a, b, skip).is_none_or(|p| !p.is_empty())
    }

    /// The pads (not in `skip`) whose copper the open segment a-b of layer l passes through, none if it leaves
    /// the board.
    fn pads_across(&self, r: &Router, l: usize, a: Pt, b: Pt, skip: &[usize]) -> Option<Vec<usize>> {
        let m = &r.m;
        let mut out = Vec::new();
        for p in self.pads[l].along(a, b) {
            // a keepout is no copper: it holds nothing beyond it, a pad in it still needs its clearance across it
            if skip.contains(&p) || m.pads[p].src == crate::mesh::KEEPOUT {
                continue;
            }
            let ring = &m.pads[p].ring;
            if (0..ring.len()).any(|k| {
                let (c, d) = (ring[k], ring[(k + 1) % ring.len()]);
                segs_cross(a, b, c, d) || runs_along(a, b, c, d)
            }) {
                out.push(p);
            }
        }
        let mut hit = false;
        cells(a, b, |c| {
            if let Some(v) = self.outline_grid.get(&c) {
                for &i in v {
                    let (c, d, _) = self.outline[i as usize];
                    hit |= segs_cross(a, b, c, d);
                }
            }
        });
        (!hit).then_some(out)
    }
}

/// Segment a→b runs along c→d (collinear, overlapping over a positive length): a cut lying on a pad's edge
/// passes that pad as much as one crossing it.
fn runs_along(a: Pt, b: Pt, c: Pt, d: Pt) -> bool {
    let ab = [b[0] - a[0], b[1] - a[1]];
    let len = ab[0].phypot(ab[1]);
    if len < 1e-12 {
        return false;
    }
    let off = |p: Pt| (ab[0] * (p[1] - a[1]) - ab[1] * (p[0] - a[0])) / len;
    if off(c).abs() > 1e-7 || off(d).abs() > 1e-7 {
        return false;
    }
    let t = |p: Pt| (ab[0] * (p[0] - a[0]) + ab[1] * (p[1] - a[1])) / len;
    let (t0, t1) = (t(c).min(t(d)), t(c).max(t(d)));
    t1.min(len) - t0.max(0.0) > 1e-6
}

/// A cut whose content does not fit.
#[derive(Clone, Debug)]
pub struct BadCut {
    pub l: usize,
    /// the vertex the cut starts at
    pub pv: usize,
    pub p: Pt,
    pub q: Pt,
    /// room the content needs beyond the cut's length `dist(p, q)`, mm (strict / with additions), and whether
    /// that is more than `SHORT` (the cut is unsafe)
    pub need: f64,
    pub need_add: f64,
    pub short: bool,
    pub short_add: bool,
    pub nets: Vec<usize>,
}

/// One cut of the test: from point p of end a to point q of end b on layer l.
#[derive(Clone, Copy)]
struct Cut {
    l: usize,
    p: Pt,
    a: End,
    q: Pt,
    b: End,
}

/// Where cuts start: an obstacle vertex on a layer, or the end of a terminal.
#[derive(Clone, Copy)]
enum Start {
    V(usize, usize),
    T(usize),
}

/// Starts whose cuts are listed and then tested together (few: a start on a big board has thousands of cuts, all
/// held until tested).
const RUN: usize = 64;

/// Result of the cut test.
#[derive(Clone, Default, Debug)]
pub struct CutReport {
    /// cuts tested (with content)
    pub tested: usize,
    /// unsafe cuts: strict, and with our additions
    pub bad: usize,
    pub bad_add: usize,
    /// worst shortfalls, mm
    pub worst: f64,
    pub worst_add: f64,
    pub cuts: Vec<BadCut>,
    /// crossings between bands of different wires (a sketch is planar: these are extraction errors)
    pub band_crossings: Vec<(usize, Pt, usize, usize)>,
}

/// Feature of an obstacle vertex: its pad group, its via, or the outline.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
enum Feat {
    Group(usize),
    Via(usize),
    /// a ring of the board edge (an outline or a cutout)
    Edge(u32),
}

fn feat(r: &Router, v: usize, l: usize) -> Feat {
    match r.m.kind[v] {
        Kind::Pad | Kind::Center => Feat::Group(r.m.group_on(v, l)),
        Kind::Site => Feat::Via(v),
        Kind::Outline => Feat::Edge(r.m.edge_ring[v]),
    }
}

/// End of a cut: an obstacle vertex (the cut starts at its copper), or a terminal (the cut starts at its
/// wire's end point: the wire's copper takes half its width of the cut).
#[derive(Clone, Copy)]
enum End {
    V(usize),
    T(usize),
}

impl End {
    /// The mesh vertex of the end (a terminal's end vertex).
    fn vertex(self, sk: &Sketch) -> usize {
        match self {
            End::V(v) => v,
            End::T(t) => sk.terms[t].v,
        }
    }

    /// Net of the end's copper.
    fn net(self, r: &Router, sk: &Sketch, l: usize) -> Option<usize> {
        match self {
            End::V(v) => r.vnet(v, l),
            End::T(t) => Some(sk.terms[t].net),
        }
    }

    /// Room from the end to the copper edge of a wire of net n next to it.
    fn clr(self, r: &Router, sk: &Sketch, l: usize, n: usize) -> Hn {
        match self {
            End::V(v) => hn(r.clr_for(v, l, n)),
            End::T(t) => {
                let t = &sk.terms[t];
                hn(t.w / 2.0) + if t.net == n { 0 } else { hn(r.cw(l, t.net, n)) }
            }
        }
    }
}

/// Room needed between the copper of the two ends of a cut with nothing across it: none between two
/// features (the board's own spacing), else the terminal's half width and the clearance to the other end.
fn need_empty(r: &Router, sk: &Sketch, l: usize, a: End, b: End) -> Hn {
    match (a, b) {
        (End::V(_), End::V(_)) => 0,
        (End::V(v), End::T(t)) | (End::T(t), End::V(v)) => {
            let t = &sk.terms[t];
            // the feature's clearance without its arc sag: the wire's side faces a flat side of the pad
            let sag = r.m.vsag[v];
            if r.vnet(v, l) == Some(t.net) { 0 } else { hn(t.w / 2.0) + hn(r.clr_for(v, l, t.net)) - hn(sag) }
        }
        (End::T(x), End::T(y)) => {
            let (x, y) = (&sk.terms[x], &sk.terms[y]);
            if x.net == y.net { 0 } else { hn(x.w / 2.0) + hn(r.cw(l, x.net, y.net)) + hn(y.w / 2.0) }
        }
    }
}

/// Room needed by the nets crossing a cut in order from end `a` to end `b`: clearance of each end to its
/// neighbour, widths, spacings between neighbours, a band EPS per wire. With the additions, neck-down as the
/// construction lays it: a wire's zone from each end holds the wires between it and that end at their width
/// there, and the wire narrows itself where either end allows; the cut needs the most of these over its wires.
fn need(r: &Router, sk: &Sketch, l: usize, a: End, b: End, nets: &[usize], add: bool) -> Hn {
    let mut list: Vec<usize> = nets.to_vec();
    let (va, vb) = (a.vertex(sk), b.vertex(sk));
    if add {
        list.dedup();
        let (na, nb) = (a.net(r, sk, l), b.net(r, sk, l));
        let s = list.iter().take_while(|&&n| Some(n) == na).count();
        list.drain(..s);
        while list.last().is_some_and(|&n| Some(n) == nb) {
            list.pop();
        }
    }
    let (Some(&first), Some(&last)) = (list.first(), list.last()) else { return need_empty(r, sk, l, a, b) };
    let mut s = a.clr(r, sk, l, first) + b.clr(r, sk, l, last) + list.len() as Hn * hn(EPS);
    for (k, &n) in list.iter().enumerate() {
        if k > 0 {
            s += hn(r.cw(l, list[k - 1], n));
        }
        if !add {
            s += hn(r.width[n]);
        }
    }
    if !add {
        return s;
    }
    let ws: Vec<(Hn, Hn)> = list.iter().map(|&n| (hn(r.w_at(n, va)), hn(r.w_at(n, vb)))).collect();
    s + crate::router::widths(&ws).0
}

/// Closest point of feature `f` (represented by its vertex `rep`) to p on layer l.
fn closest(r: &Router, sk: &Sketch, l: usize, f: Feat, rep: usize, p: Pt) -> Pt {
    let m = &r.m;
    match f {
        Feat::Via(v) => m.xy[v],
        Feat::Group(g) => {
            let mut best = (f64::INFINITY, m.xy[rep]);
            for &i in &m.groups[g] {
                if !m.pads[i].on(l) {
                    continue;
                }
                let ring = &m.pads[i].ring;
                for k in 0..ring.len() {
                    let q = closest_on_seg(p, ring[k], ring[(k + 1) % ring.len()]);
                    let d = dist(p, q);
                    if d < best.0 {
                        best = (d, q);
                    }
                }
            }
            best.1
        }
        Feat::Edge(k) => {
            let mut best = (f64::INFINITY, m.xy[rep]);
            for &(a, b, ring) in &sk.outline {
                if ring != k {
                    continue;
                }
                let q = closest_on_seg(p, a, b);
                let d = dist(p, q);
                if d < best.0 {
                    best = (d, q);
                }
            }
            best.1
        }
    }
}

/// The cut test on the sketch: every cut from an obstacle vertex to the closest point of another
/// feature it sees through free space (`crate::sight`, of any length); flow from the bands crossing it.
/// The sketch on a GPU for the cut test's screen (`crate::screen`): none where there is no device, or where the board
/// is beyond the screen's reach.
fn screen_of(r: &Router, sk: &Sketch) -> Option<crate::screen::Screen> {
    use crate::screen::REACH_NM;
    let m = &r.m;
    let inside = |p: Pt| nm(p).iter().all(|c| c.abs() < REACH_NM);
    if !m.xy.iter().all(|&p| inside(p)) || !sk.bands.iter().flat_map(|b| &b.clip).all(|&p| inside(p)) {
        return None;
    }
    let (nl, nets, nb) = (m.layers.len(), r.width.len(), r.clr.nb);
    // the most spacing a net keeps to any other on a layer (`Router::cw`)
    let mut gap = vec![0; nets];
    for (a, p) in r.partner.iter().enumerate() {
        if let &Some(b) = p {
            gap[a] = gap[a].max(hn(r.pair_gap[a]));
            gap[b] = gap[b].max(hn(r.pair_gap[a]));
        }
    }
    let share = (0..nl)
        .flat_map(|l| (0..nets).map(move |n| (l, n)))
        .map(|(l, n)| {
            let c = r.cn[n];
            let sp = (0..nb).map(|x| hn(r.clr.ww(l, (It::Track, c), (It::Track, x))).max(hn(r.clr.ww(l, (It::Track, x), (It::Track, c))))).max().unwrap_or(0);
            hn(r.width[n]) + hn(EPS) + sp.max(gap[n])
        })
        .collect();
    let mut g = crate::screen::Sketch {
        seg: Vec::new(),
        seg_band: Vec::new(),
        seg_root: Vec::new(),
        band_net: sk.bands.iter().map(|b| b.net as u32).collect(),
        grid_box: Vec::new(),
        start: Vec::new(),
        items: Vec::new(),
        share,
        nets: nets as u32,
    };
    // the first segment of each band
    let mut seg0 = Vec::with_capacity(sk.bands.len());
    for (bi, b) in sk.bands.iter().enumerate() {
        seg0.push(g.seg_band.len() as u32);
        for w in b.clip.windows(2) {
            let (c, d) = (nm(w[0]), nm(w[1]));
            g.seg.extend_from_slice(&[c[0], c[1], d[0], d[1]]);
            g.seg_band.push(bi as u32);
            g.seg_root.push((((d[0] - c[0]).pow(2) + (d[1] - c[1]).pow(2)) as u64).isqrt() as i64);
        }
    }
    for grid in &sk.grid {
        g.grid_box.extend_from_slice(&[grid.x0, grid.y0, grid.w, grid.h, g.start.len() as i64]);
        let base = g.items.len() as u32;
        g.start.extend(grid.start.iter().map(|&s| base + s));
        g.items.extend(grid.items.iter().map(|&(bi, k)| seg0[bi as usize] + k));
    }
    crate::screen::Screen::new(&g)
}

/// The most an end's clearance to a wire of any net can be (`End::clr`; with the other end, at least the room a cut
/// without content needs, `need_empty`), half-nanometres, by layer and vertex for the vertices.
fn end_bounds(r: &Router, sk: &Sketch) -> (Vec<Vec<Hn>>, Vec<Hn>) {
    let m = &r.m;
    let nb = r.clr.nb;
    let vertex = |v: usize, l: usize| -> Hn {
        let f = match m.kind[v] {
            Kind::Site => r.vias[v].map_or(0.0, |n| {
                let n = n as usize;
                r.via_dia(v, n) / 2.0 + (0..nb).map(|c| r.clr.ww(l, (It::Via, r.cn[n]), (It::Track, c))).fold(0.0, f64::max)
            }),
            Kind::Pad => {
                let g = m.group_on(v, l);
                m.groups[g].iter().map(|&p| &m.pads[p]).filter(|p| p.on(l)).map(|p| m.vsag[v] + (0..nb).map(|c| r.clr.pad(l, p.src, It::Track, c)).fold(0.0, f64::max)).fold(0.0, f64::max)
            }
            _ => r.vclr(v, l),
        };
        hn(f)
    };
    let verts: Vec<Vec<Hn>> = (0..m.layers.len()).map(|l| (0..m.xy.len()).into_par_iter().map(|v| vertex(v, l)).collect()).collect();
    let terms = sk
        .terms
        .iter()
        .map(|t| {
            let c = (0..nb).map(|c| hn(r.clr.ww(t.l, (It::Track, r.cn[t.net]), (It::Track, c)))).max().unwrap_or(0);
            hn(t.w / 2.0) + if r.partner[t.net].is_some() { c.max(hn(r.pair_gap[t.net])) } else { c }
        })
        .collect();
    (verts, terms)
}

/// The cut test of the routing as it is (its sketch built only for a routing not tested before).
pub fn check(r: &Router) -> CutReport {
    r.checked(|| test_cuts(r, &Sketch::new(r)))
}

/// `check` of the routing as it is (`sk` its sketch).
fn test_cuts(r: &Router, sk: &Sketch) -> CutReport {
    let m = &r.m;
    let nl = m.layers.len();
    // a terminal here is the disk of its wire's end at e: the copper a wire cannot avoid (where it leaves is the
    // construction's choice)
    // pads of the copper a terminal ends in (a cut may run through them to the terminal's axis)
    let tpads = |t: &Term| -> Vec<usize> {
        match m.kind[t.v] {
            Kind::Pad | Kind::Center => m.groups[m.group_on(t.v, t.l)].clone(),
            _ => Vec::new(),
        }
    };
    let tfeat = |t: &Term| feat(r, t.v, t.l);
    // the obstacle vertices of every pad group and board edge ring, by layer
    let mut verts: HashMap<(usize, Feat), Vec<usize>> = HashMap::default();
    for v in 0..m.xy.len() {
        if !matches!(m.kind[v], Kind::Pad | Kind::Outline) {
            continue;
        }
        for l in 0..nl {
            if is_obstacle(r, v, l) {
                verts.entry((l, feat(r, v, l))).or_default().push(v);
            }
        }
    }
    // the end of a cut at point q of feature f: its vertex nearest to q (a wire is as wide there as the vertex's
    // neck-down zones say, and the outline sticks out as far as at that vertex)
    let end_at = |l: usize, f: Feat, rep: usize, q: Pt| -> End {
        let near = verts.get(&(l, f)).and_then(|vs| vs.iter().copied().min_by(|&a, &b| dist(m.xy[a], q).total_cmp(&dist(m.xy[b], q))));
        End::V(near.unwrap_or(rep))
    };
    // features (one vertex of each) and terminals by layer and cell of the walk (`crate::sight`) their copper
    // meets: a feature is near a point by its sides, not by its vertices
    // (by the walk's slot of a cell: one past its grid is never walked)
    let mut by_cell: Vec<Vec<(Vec<(Feat, usize)>, Vec<usize>)>> = vec![vec![Default::default(); sk.sight.slots()]; nl];
    let mut put = |l: usize, lo: Pt, hi: Pt, f: Feat, w: usize| {
        let (c0, c1) = (crate::sight::cell(lo), crate::sight::cell(hi));
        for x in c0.0..=c1.0 {
            for y in c0.1..=c1.1 {
                let Some(i) = sk.sight.slot((x, y)) else { continue };
                let e = &mut by_cell[l][i].0;
                if !e.iter().any(|z| z.0 == f) {
                    e.push((f, w));
                }
            }
        }
    };
    for (i, pad) in m.pads.iter().enumerate() {
        for l in (0..nl).filter(|&l| pad.on(l)) {
            let f = Feat::Group(m.group_of[i]);
            if let Some(w) = verts.get(&(l, f)) {
                put(l, [pad.bbox[0], pad.bbox[1]], [pad.bbox[2], pad.bbox[3]], f, w[0]);
            }
        }
    }
    for &(a, b, k) in &sk.outline {
        for l in 0..nl {
            if let Some(w) = verts.get(&(l, Feat::Edge(k))) {
                put(l, [a[0].min(b[0]), a[1].min(b[1])], [a[0].max(b[0]), a[1].max(b[1])], Feat::Edge(k), w[0]);
            }
        }
    }
    for w in (0..m.xy.len()).filter(|&w| m.kind[w] == Kind::Site) {
        for l in (0..nl).filter(|&l| is_obstacle(r, w, l)) {
            put(l, m.xy[w], m.xy[w], Feat::Via(w), w);
        }
    }
    for (i, t) in sk.terms.iter().enumerate().filter(|(_, t)| !in_via(r, t)) {
        if let Some(s) = sk.sight.slot(crate::sight::cell(t.e)) {
            by_cell[t.l][s].1.push(i);
        }
    }
    let busy: Vec<crate::sight::Busy> = (0..nl).map(|l| sk.sight.busy(l, |i| !by_cell[l][i].0.is_empty() || !by_cell[l][i].1.is_empty())).collect();
    // the features and terminals p sees on layer l through free space, but `own`; `mine`: the pads of the copper
    // p is on (they hide nothing from it)
    let seen = |l: usize, p: Pt, own: Option<Feat>, mine: &[usize]| -> (HashMap<Feat, usize>, Vec<usize>) {
        let mut fs: HashMap<Feat, usize> = HashMap::default();
        let mut ts: Vec<usize> = Vec::new();
        let cells = &by_cell[l];
        sk.sight.walk(m, l, p, mine, &busy[l], |i| !cells[i].0.is_empty() || !cells[i].1.is_empty(), |i| {
            let (f, t) = &cells[i];
            for &(f, w) in f {
                fs.entry(f).or_insert(w);
            }
            ts.extend_from_slice(t);
        });
        if let Some(f) = own {
            fs.remove(&f);
        }
        ts.sort_unstable();
        ts.dedup();
        (fs, ts)
    };
    // the test of one cut: whether it is tested (it has content, or a terminal at an end), and a bad cut if the room
    // its content needs is more than its length
    let test = |c: &Cut| -> (bool, Option<BadCut>) {
        let &Cut { l, p: pa, a, q, b } = c;
        let (an, qn) = (nm(pa), nm(q));
        if an == qn {
            return (false, None);
        }
        let skip_bands: Vec<usize> = [a, b].iter().filter_map(|e| if let End::T(t) = e { Some(sk.terms[*t].band) } else { None }).collect();
        let nets: Vec<usize> = sk.crossings(l, pa, q, None).into_iter().filter(|x| !skip_bands.contains(&x.1)).map(|x| sk.bands[x.1].net).collect();
        if nets.is_empty() && matches!((a, b), (End::V(_), End::V(_))) {
            return (false, None);
        }
        let (ns, na) = (need(r, sk, l, a, b, &nets, false), need(r, sk, l, a, b, &nets, true));
        // the cut's length squared, half-nanometres
        let len2 = 4 * ((qn[0] - an[0]) as i128).pow(2) + 4 * ((qn[1] - an[1]) as i128).pow(2);
        let short = |n: Hn| n > SHORT && ((n - SHORT) as i128).pow(2) > len2;
        let (short, short_add) = (short(ns), short(na));
        // whether the cut runs through free space matters only for one over its room (the dearer test); the pads of
        // a terminal's copper it may run through to the terminal's axis
        let skip_pads: Vec<usize> = [a, b].iter().filter_map(|e| if let End::T(t) = e { Some(tpads(&sk.terms[*t])) } else { None }).flatten().collect();
        if !(short || short_add) || sk.blocked(r, l, pa, q, &skip_pads) {
            return (true, None);
        }
        let nets = if nets.is_empty() { [a, b].iter().filter_map(|e| if let End::T(t) = e { Some(sk.terms[*t].net) } else { None }).collect() } else { nets };
        let len = dist(pa, q);
        (true, Some(BadCut { l, pv: a.vertex(sk), p: pa, q, need: ns as f64 / 2e6 - len, need_add: na as f64 / 2e6 - len, short, short_add, nets }))
    };
    // the cuts from an obstacle vertex: to the closest point of every other feature, and to the end of every
    // terminal not in its own copper
    let from_vertex = |l: usize, p: usize| -> Vec<Cut> {
        let pp = m.xy[p];
        let fp = feat(r, p, l);
        let mut out = Vec::new();
        // a cut into the pad of p itself does not run through free space (a via is a point feature)
        let inward = |q: Pt| {
            let len = dist(pp, q).max(1e-12);
            let dir = [(q[0] - pp[0]) / len, (q[1] - pp[1]) / len];
            let step = (1e-4f64).min(len / 2.0);
            m.kind[p] == Kind::Pad && in_copper(r, p, l, [pp[0] + dir[0] * step, pp[1] + dir[1] * step])
        };
        let mine: Vec<usize> = if m.kind[p] == Kind::Pad { m.groups[m.group_on(p, l)].clone() } else { Vec::new() };
        let (fs, ts) = seen(l, pp, Some(fp), &mine);
        for (f, rep) in fs {
            let q = closest(r, sk, l, f, rep, pp);
            if !inward(q) {
                out.push(Cut { l, p: pp, a: End::V(p), q, b: end_at(l, f, rep, q) });
            }
        }
        for ti in ts {
            let t = &sk.terms[ti];
            if tfeat(t) == fp {
                continue;
            }
            if !inward(t.e) {
                out.push(Cut { l, p: pp, a: End::V(p), q: t.e, b: End::T(ti) });
            }
        }
        out
    };
    // the cuts from the end of a terminal: to the closest point of every feature but its own copper, and to the end
    // of every other terminal
    let from_term = |ti: usize| -> Vec<Cut> {
        let t = &sk.terms[ti];
        let mut out = Vec::new();
        if in_via(r, t) {
            return out;
        }
        let (l, own, mine) = (t.l, tfeat(t), tpads(t));
        let (fs, ts) = seen(l, t.e, Some(own), &mine);
        for (f, rep) in fs {
            let q = closest(r, sk, l, f, rep, t.e);
            out.push(Cut { l, p: t.e, a: End::T(ti), q, b: end_at(l, f, rep, q) });
        }
        for tj in ts {
            if tj != ti && tfeat(&sk.terms[tj]) != own {
                out.push(Cut { l, p: t.e, a: End::T(ti), q: sk.terms[tj].e, b: End::T(tj) });
            }
        }
        out
    };
    let starts: Vec<Start> = (0..nl)
        .flat_map(|l| (0..m.xy.len()).map(move |v| (l, v)))
        .filter(|&(l, v)| m.kind[v] != Kind::Center && is_obstacle(r, v, l))
        .map(|(l, v)| Start::V(l, v))
        .chain((0..sk.terms.len()).map(Start::T))
        .collect();
    let screen = screen_of(r, sk);
    let bounds = if screen.is_some() { end_bounds(r, sk) } else { Default::default() };
    let mut rep = CutReport::default();
    let mut tally = |out: Vec<(bool, Option<BadCut>)>| {
        for (t, c) in out {
            rep.tested += t as usize;
            let Some(c) = c else { continue };
            if c.short {
                rep.bad += 1;
                rep.worst = rep.worst.max(c.need);
            }
            if c.short_add {
                rep.bad_add += 1;
                rep.worst_add = rep.worst_add.max(c.need_add);
            }
            rep.cuts.push(c);
        }
    };
    // a run of starts at a time: their cuts listed, then tested together
    let list = |run: &[Start]| -> Vec<Cut> { run.par_iter().map(|&s| match s { Start::V(l, v) => from_vertex(l, v), Start::T(t) => from_term(t) }).collect::<Vec<_>>().concat() };
    match &screen {
        Some(sc) => {
            let submit = |cuts: Vec<Cut>| {
                let x = crate::screen::Cuts::of(cuts.par_iter().map(|c| {
                    let end = |e: End| -> (u32, bool, Hn) {
                        match e {
                            End::V(v) => (crate::screen::NONE, false, bounds.0[c.l][v]),
                            End::T(t) => (sk.terms[t].band as u32, true, bounds.1[t]),
                        }
                    };
                    let (a, b) = (end(c.a), end(c.b));
                    (c.l, nm(c.p), nm(c.q), [a.0, b.0], a.1 || b.1, a.2 + b.2)
                }));
                let p = sc.submit(&x);
                (cuts, p)
            };
            let settle = |(cuts, p): (Vec<Cut>, crate::screen::Pending)| -> Vec<(bool, Option<BadCut>)> {
                cuts.par_iter().zip(p.verdicts()).map(|(c, v)| match v {
                    crate::screen::UNTESTED => (false, None),
                    crate::screen::FITS => (true, None),
                    _ => test(c),
                }).collect()
            };
            // a run's cuts on the device while the next run's are listed
            let mut pending = None;
            for run in starts.chunks(RUN) {
                if let Some(prev) = pending.replace(submit(list(run))) {
                    tally(settle(prev));
                }
            }
            if let Some(prev) = pending {
                tally(settle(prev));
            }
        }
        None => {
            for run in starts.chunks(RUN) {
                tally(list(run).par_iter().map(test).collect());
            }
        }
    }
    rep.cuts.sort_by(|a, b| b.need_add.total_cmp(&a.need_add).then(b.need.total_cmp(&a.need)));
    rep.band_crossings = sk.band_crossings();
    rep
}

/// Our additions to the theory in the zone radius, each switchable off for measurements
/// (RB_CORE_OFF=share,own,neck).
#[derive(Clone, Copy, Default)]
struct Off {
    /// adjacent wires of one net in a half-cut share copper (one width, no spacing between)
    share: bool,
    /// wires of the feature's own net next to it leave its copper and take no room; our own net
    /// outermost takes none either
    own: bool,
    /// neck-down widths at the feature
    neck: bool,
}

impl Off {
    fn from_env() -> Off {
        let v = std::env::var("RB_CORE_OFF").unwrap_or_default();
        let has = |k: &str| v.split(',').any(|x| x == k);
        Off { share: has("share"), own: has("own"), neck: has("neck") }
    }
}

/// Does the band turn on the copper of feature vertex w (a corner of its pads, its via) and end elsewhere?
fn turns_on(r: &Router, sk: &Sketch, l: usize, b: usize, w: usize) -> bool {
    let m = &r.m;
    let pads = |v: usize| matches!(m.kind[v], Kind::Pad | Kind::Center) && !m.bare(v, l);
    let same = |v: usize| v == w || v != usize::MAX && pads(v) && pads(w) && m.group_on(v, l) == m.group_on(w, l);
    sk.bands[b].nodes.iter().any(|nd| same(nd.v)) && !sk.ends[b].iter().flatten().any(|&t| same(sk.terms[t].v))
}

/// Zone radius of feature vertex v for a wire of net `net` (Maley's construction): v's clearance to the
/// innermost wire, the widths of the wires of the half-cut `stack` (net and width, in order from v, without those
/// that run into its copper) and the spacings between them, half our width `wi`, `eps` per wire (the band EPS, or
/// 0 for the exact need). Our additions per `off` (see `Off`); with none of them off it equals
/// `geometry::stack_radius`.
fn zone_radius(r: &Router, v: usize, l: usize, (net, wi): (usize, f64), stack: &[(usize, f64)], off: Off, eps: f64) -> f64 {
    if !off.share && !off.own && !off.neck {
        return stack_radius(r, v, l, net, wi, stack.iter().copied(), eps);
    }
    let mut list = stack.to_vec();
    if !off.own {
        while list.last().is_some_and(|x| x.0 == net) {
            list.pop();
        }
    }
    if !off.share {
        list.dedup_by_key(|x| x.0);
    }
    let core = |n: usize| crate::geometry::vertex_core(r, v, l, n);
    let mut pos = 0.0;
    let mut prev: Option<usize> = None;
    for &(n, w) in &list {
        pos = match prev {
            None => core(n) + w,
            Some(p) => (core(n) + w).max(pos + eps + r.cw(l, p, n) + w),
        };
        prev = Some(n);
    }
    let rr = match prev {
        None => core(net) + wi / 2.0,
        Some(p) => (core(net) + wi / 2.0).max(pos + eps + r.cw(l, p, net) + wi / 2.0),
    };
    rr + eps
}

/// Zone radius of a terminal's end point (`e` or `x`) for a wire of net `net`: half the terminal wire's
/// width, then the wires of the half-cut `stack` (in order from the terminal; its own net next to it is its
/// copper) with their spacings, then the clearance to this wire and half its width; `eps` each (the band
/// EPS, or 0 for the exact need).
fn term_radius(r: &Router, t: &Term, l: usize, (net, wi): (usize, f64), stack: &[(usize, f64)], off: Off, eps: f64) -> f64 {
    let mut list = stack.to_vec();
    let k = list.iter().take_while(|x| x.0 == t.net).count();
    list.drain(..k);
    while list.last().is_some_and(|x| x.0 == net) {
        list.pop();
    }
    if !off.share {
        list.dedup_by_key(|x| x.0);
    }
    let (mut pos, mut prev) = (t.w / 2.0, t.net);
    for (n, w) in list {
        pos += eps + r.cw(l, prev, n) + w;
        prev = n;
    }
    pos + eps + r.cw(l, prev, net) + wi / 2.0 + eps
}

/// Point of the polyline at arc length `t`.
fn point_at(pl: &[Pt], t: f64) -> Pt {
    let mut acc = 0.0;
    for w in pl.windows(2) {
        let d = dist(w[0], w[1]);
        if acc + d >= t && d > 0.0 {
            let u = ((t - acc) / d).clamp(0.0, 1.0);
            return [w[0][0] + u * (w[1][0] - w[0][0]), w[0][1] + u * (w[1][1] - w[0][1])];
        }
        acc += d;
    }
    pl[pl.len() - 1]
}

/// How deep segment p–q goes into the hull of the disks (a, ra) and (b, rb), and where (0 at a, 1 at b): the
/// hull is the union of the disks along a–b with the radius in between, and the depth is concave along it.
fn hull_pen(a: Pt, ra: f64, b: Pt, rb: f64, p: Pt, q: Pt) -> (f64, f64) {
    let f = |t: f64| ra + t * (rb - ra) - crate::geometry::seg_dist(crate::geom::lerp(a, b, t), p, q);
    let (mut lo, mut hi) = (0.0f64, 1.0f64);
    for _ in 0..60 {
        let (m1, m2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
        if f(m1) < f(m2) {
            lo = m1;
        } else {
            hi = m2;
        }
    }
    let t = (lo + hi) / 2.0;
    (f(t), t)
}

/// Distance from c to the part of the path segment [a, b] that lies over the stretch [lo, hi] of the band
/// (see `parts_over`). Path segments are given to passages by the places of their nodes, and a segment
/// ending past a passage's start (a via the wire turns round) would otherwise count for that passage over
/// its whole length, the wire's own start included.
fn part_dist(c: Pt, a: Pt, b: Pt, bpts: &Along, lo: f64, hi: f64, follows: (f64, f64)) -> (f64, Pt) {
    parts_over(a, b, bpts, lo, hi, follows).into_iter().map(|(p, q)| crate::geom::seg_near(c, p, q)).map(|x| (dist(c, x), x)).fold((f64::INFINITY, c), |x, y| if y.0 < x.0 { y } else { x })
}

/// A band's points with the length of each of its segments and the place along it of each point (the lengths
/// summed in order).
struct Along<'a> {
    pts: &'a [Pt],
    len: Vec<f64>,
    place: Vec<f64>,
}

impl<'a> Along<'a> {
    fn new(pts: &'a [Pt]) -> Along<'a> {
        let len: Vec<f64> = pts.windows(2).map(|w| dist(w[0], w[1])).collect();
        let mut place = Vec::with_capacity(pts.len());
        let mut acc = 0.0;
        place.push(acc);
        for l in &len {
            acc += l;
            place.push(acc);
        }
        Along { pts, len, place }
    }

    /// `point_at` of the band: the first segment with length that ends at t or past it.
    fn point_at(&self, t: f64) -> Pt {
        let pl = self.pts;
        let k0 = self.place[1..].partition_point(|&x| x < t);
        for k in k0..self.len.len() {
            let (d, acc) = (self.len[k], self.place[k]);
            if d > 0.0 {
                let u = ((t - acc) / d).clamp(0.0, 1.0);
                return [pl[k][0] + u * (pl[k + 1][0] - pl[k][0]), pl[k][1] + u * (pl[k + 1][1] - pl[k][1])];
            }
        }
        pl[pl.len() - 1]
    }
}

impl Along<'_> {
    /// How far point p, whose place along the band is `a`, lies beyond the band's end as its end segment runs on (less
    /// than none before the start); none between the ends.
    fn beyond(&self, p: Pt, a: f64) -> f64 {
        let Some(k) = self.len.iter().position(|&x| x > 0.0) else { return 0.0 };
        let j = self.len.iter().rposition(|&x| x > 0.0).unwrap_or(k);
        let on = |k: usize, o: Pt| {
            let (a, b) = (self.pts[k], self.pts[k + 1]);
            ((p[0] - o[0]) * (b[0] - a[0]) + (p[1] - o[1]) * (b[1] - a[1])) / self.len[k]
        };
        if a <= 0.0 {
            on(k, self.pts[k]).min(0.0)
        } else if a >= self.place[self.place.len() - 1] {
            on(j, self.pts[j + 1]).max(0.0)
        } else {
            0.0
        }
    }
}

/// Place along the band `bpts` of its point nearest to p, within the stretch [wa, wb] only.
fn along_in(p: Pt, bpts: &Along, wa: f64, wb: f64) -> f64 {
    let mut best = (f64::INFINITY, wa.max(0.0));
    // a segment ending before wa or starting past wb (by more than rounding) has no point in the stretch: the
    // test below passes it over, so it is not visited
    const SLACK: f64 = 1e-6;
    let k0 = bpts.place.partition_point(|&x| x < wa - SLACK).saturating_sub(1);
    let k1 = bpts.place.partition_point(|&x| x <= wb + SLACK).min(bpts.len.len());
    for k in k0..k1 {
        let (w, l, acc) = (&bpts.pts[k..k + 2], bpts.len[k], bpts.place[k]);
        let (t0, t1) = (((wa - acc) / l.max(1e-18)).max(0.0), ((wb - acc) / l.max(1e-18)).min(1.0));
        if t0 <= t1 {
            let ab = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
            let t = if l < 1e-9 { t0 } else { (((p[0] - w[0][0]) * ab[0] + (p[1] - w[0][1]) * ab[1]) / (l * l)).clamp(t0, t1) };
            let d = dist(p, [w[0][0] + t * ab[0], w[0][1] + t * ab[1]]);
            if d < best.0 {
                best = (d, acc + t * l);
            }
        }
    }
    best.1
}

/// The place of each corner along the band, in the band's order: the band runs through each corner a hair off it,
/// the first such point after the corner before; a corner it passes twice (a wire turning back past it) has two
/// places, and the nearest point of the whole band would give both the same one. A corner the band does not run
/// through (cut off with the end copper, the wire's own end there) gets the nearest point after the corner before,
/// and says nothing of the place of the next: where the wire comes back past its own pad, that point is on the way
/// back.
fn corner_places(nodes: &[Nd], band: &Along) -> Vec<f64> {
    let (at, total) = (&band.place, band.place[band.place.len() - 1]);
    let mut prev = 0.0;
    nodes
        .iter()
        .map(|nd| {
            let Some(k) = (0..band.pts.len()).find(|&k| at[k] >= prev && dist(band.pts[k], nd.c) <= nd.s.abs() + 1e-6) else {
                return along_in(nd.c, band, prev, total);
            };
            prev = at[k];
            prev
        })
        .collect()
}

/// The parts of the segment a-b whose points lie over the stretch [lo, hi] of the band `bpts`: nearest to it
/// of the stretch `follows` the segment follows (between the places of its two nodes). The band nearest to
/// a point may be another stretch: where the band turns back on itself (a wire round the end of another),
/// its two strands lie a hair apart, and a point by one is as near the other.
fn parts_over(a: Pt, b: Pt, bpts: &Along, lo: f64, hi: f64, follows: (f64, f64)) -> Vec<(Pt, Pt)> {
    if lo == f64::NEG_INFINITY && hi == f64::INFINITY {
        return vec![(a, b)];
    }
    let at = |t: f64| crate::geom::lerp(a, b, t);
    let inr = |t: f64| {
        let x = along_in(at(t), bpts, follows.0, follows.1);
        lo <= x && x <= hi
    };
    // the place where the segment crosses into or out of the stretch, between t_in (inside) and t_out
    let edge = |mut t_in: f64, mut t_out: f64| {
        for _ in 0..30 {
            let mid = (t_in + t_out) / 2.0;
            if inr(mid) {
                t_in = mid;
            } else {
                t_out = mid;
            }
        }
        t_in
    };
    const K: usize = 16;
    let ins: Vec<bool> = (0..=K).map(|k| inr(k as f64 / K as f64)).collect();
    let mut out = Vec::new();
    for k in 0..K {
        let (t0, t1) = (k as f64 / K as f64, (k + 1) as f64 / K as f64);
        let (s, e) = match (ins[k], ins[k + 1]) {
            (true, true) => (t0, t1),
            (true, false) => (t0, edge(t0, t1)),
            (false, true) => (edge(t1, t0), t1),
            (false, false) => continue,
        };
        out.push((at(s), at(e)));
    }
    out
}

/// Whether the band over the stretch [ra, rb] (places along `bpts`, whose length is `total`) and the path
/// `pl` laid over that stretch, closed into a loop, wind round `c`: the path passes `c` on the other side.
fn winds_round(c: Pt, bpts: &[Pt], total: f64, ra: f64, rb: f64, pl: &[Pt]) -> bool {
    let (ra, rb) = (ra.max(0.0), rb.min(total));
    if rb <= ra || pl.len() < 2 {
        return false;
    }
    let mut band = vec![point_at(bpts, ra)];
    let mut acc = 0.0;
    for w in bpts.windows(2) {
        acc += dist(w[0], w[1]);
        if acc > ra && acc < rb {
            band.push(w[1]);
        }
    }
    band.push(point_at(bpts, rb));
    // a loop through `c` (the wire's own end) winds round it nowhere
    if band.iter().chain(pl).any(|&p| dist(p, c) < 1e-9) {
        return false;
    }
    let mut wind: f64 = band.windows(2).map(|w| subtend(c, w[0], w[1])).sum();
    wind += subtend(c, band[band.len() - 1], pl[pl.len() - 1]);
    wind += pl.windows(2).rev().map(|w| subtend(c, w[1], w[0])).sum::<f64>();
    wind += subtend(c, pl[0], band[0]);
    wind.abs() > std::f64::consts::PI
}

/// Signed angle the segment p→q subtends at c (counterclockwise positive).
fn subtend(c: Pt, p: Pt, q: Pt) -> f64 {
    let (u, v) = ([p[0] - c[0], p[1] - c[1]], [q[0] - c[0], q[1] - c[1]]);
    (u[0] * v[1] - u[1] * v[0]).patan2(u[0] * v[0] + u[1] * v[1])
}


/// Two minima of the distance from a feature to a band are separate passages when the band goes farther
/// than this between them.
const PASS_SEP: f64 = 0.1;

/// A passage of a band by a point: where the band comes closest, and the stretch of the band it owns.
#[derive(Clone, Copy, Debug)]
struct Passage {
    d: f64,
    q: Pt,
    k: usize,
    along: f64,
    lo: f64,
    hi: f64,
}

/// Passages of the polyline `pl` by the point c: local minima of the distance along it, each owning the
/// stretch up to the farthest vertex toward its neighbours (Maley 5a, Gao88: a zone is the half-cut from a
/// feature to a point of the wire; a wire that passes a feature twice has two half-cuts).
fn passages(c: Pt, pl: &[Pt]) -> Vec<Passage> {
    let mut seg: Vec<Passage> = Vec::new();
    let mut acc = 0.0;
    let mut at: Vec<f64> = vec![0.0];
    for (k, w) in pl.windows(2).enumerate() {
        let ab = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
        let l2 = ab[0] * ab[0] + ab[1] * ab[1];
        let t = if l2 < 1e-18 { 0.0 } else { (((c[0] - w[0][0]) * ab[0] + (c[1] - w[0][1]) * ab[1]) / l2).clamp(0.0, 1.0) };
        let q = [w[0][0] + t * ab[0], w[0][1] + t * ab[1]];
        seg.push(Passage { d: dist(c, q), q, k, along: acc + t * l2.sqrt(), lo: f64::NEG_INFINITY, hi: f64::INFINITY });
        acc += l2.sqrt();
        at.push(acc);
    }
    let n = seg.len();
    let mut mins: Vec<usize> = (0..n).filter(|&k| (k == 0 || seg[k].d <= seg[k - 1].d) && (k + 1 == n || seg[k].d < seg[k + 1].d)).collect();
    // farthest vertex of the polyline between two segments: (distance, along)
    let far = |a: usize, b: usize| (a + 1..=b).map(|i| (dist(c, pl[i]), at[i])).fold((f64::NEG_INFINITY, 0.0), |x, y| if y.0 > x.0 { y } else { x });
    // merge minima the band does not really leave between
    let mut i = 0;
    while i + 1 < mins.len() {
        let (a, b) = (mins[i], mins[i + 1]);
        if far(a, b).0 - seg[a].d.max(seg[b].d) < PASS_SEP {
            if seg[b].d < seg[a].d {
                mins.remove(i);
            } else {
                mins.remove(i + 1);
            }
        } else {
            i += 1;
        }
    }
    let mut out: Vec<Passage> = mins.iter().map(|&k| seg[k]).collect();
    for i in 1..out.len() {
        let cut = far(mins[i - 1], mins[i]).1;
        out[i - 1].hi = cut;
        out[i].lo = cut;
    }
    out
}

/// Where the polyline `pl` passes c nearest, on the passage its point x is on.
fn nearest_pass(pl: &[Pt], c: Pt, x: Pt) -> Pt {
    let ps = passages(c, pl);
    if ps.len() > 1 {
        let (mut acc, mut best) = (0.0, (f64::INFINITY, 0.0));
        for w in pl.windows(2) {
            let d = crate::geometry::seg_dist(x, w[0], w[1]);
            if d < best.0 {
                best = (d, acc + dist(w[0], closest_on_seg(x, w[0], w[1])));
            }
            acc += dist(w[0], w[1]);
        }
        if let Some(p) = ps.iter().find(|p| p.lo <= best.1 && best.1 <= p.hi) {
            return p.q;
        }
    }
    ps.first().map_or(x, |p| p.q)
}

/// The wires across the half-cut from c to p (bands, from c), none where it runs through a pad not in `pads`
/// (the pad's corners hold what lies beyond it) other than the end pad of a wire it crosses there (its band runs
/// on to the end inside), the wire wider than the pad: that is the wire's copper. (A pad its wire fits in holds by
/// itself: counted through, a row of pins summed the widths of their wires into a zone larger than the room by the
/// next pin, the wire narrowed at each.) `skip`: a wire's segment not counted (its end at c).
fn half_cut(sk: &Sketch, r: &Router, l: usize, c: Pt, p: Pt, skip: Option<(usize, u32)>, pads: &[usize]) -> Option<Vec<u32>> {
    let len = dist(c, p);
    let mut x: Vec<(f64, u32)> = sk.crossings(l, c, p, skip).into_iter().map(|x| (x.0, x.1 as u32)).collect();
    for pad in sk.pads_across(r, l, c, p, pads)? {
        let mut held = false;
        let bb = r.m.pads[pad].bbox;
        let across = (bb[2] - bb[0]).min(bb[3] - bb[1]);
        for &ti in &sk.pad_terms[l * r.m.pads.len() + pad] {
            let t = &sk.terms[ti];
            if t.w <= across + 1e-9 {
                continue;
            }
            let band = &sk.bands[t.band];
            let (pl, cl) = (&band.pts, &band.clip);
            // the band's run inside its end copper: from the clipped end to the end
            let run = if sk.ends[t.band][0] == Some(ti) { [pl[0], cl[0]] } else { [pl[pl.len() - 1], cl[cl.len() - 1]] };
            if let Some(u) = cross_t(c, p, run[0], run[1]) {
                held = true;
                if !x.iter().any(|y| y.1 == t.band as u32) {
                    x.push((u * len, t.band as u32));
                }
            }
        }
        if !held {
            return None;
        }
    }
    x.sort_by(|a, b| a.0.total_cmp(&b.0));
    Some(x.into_iter().map(|y| y.1).collect())
}

/// The pieces of a passage's stretch over which the wires across the half-cut from c to the band stay the same,
/// each (the wires across, from c; its stretch; its place along the band): the wires across change only where
/// the half-cut sweeps over a corner or an end of a wire. A zone is a disk, its radius the need along its
/// half-cut; one half-cut for the whole stretch would hold that need all round c, where a wire turning on an end
/// near c (and the wires ending inside its turn) lies across one half-cut and not beside it. A half-cut through a
/// pad (`pads` not skipped) keeps the passage's; `skip`: a wire's segment not counted (its end at c); `at_c`:
/// the vertices of c's own copper (a wire turning on one stays round c).
fn pieces(sk: &Sketch, r: &Router, l: usize, c: Pt, band: &Along, ps: &Passage, skip: Option<(usize, u32)>, pads: &[usize], at_c: &dyn Fn(usize) -> bool) -> Vec<(Vec<u32>, f64, f64, f64)> {
    let across = |p: Pt| half_cut(sk, r, l, c, p, skip, pads);
    // the nearest half-cut shut: the pieces whose own half-cut is free still hold
    let (near, shut_near) = match across(ps.q) {
        Some(x) => (x, false),
        None => (Vec::new(), true),
    };
    if near.is_empty() && !shut_near {
        return vec![(Vec::new(), ps.lo, ps.hi, ps.along)];
    }
    let (bpts, at) = (band.pts, &band.place);
    let (a, b) = (ps.lo.max(0.0), ps.hi.min(at[at.len() - 1]));
    // where the half-cut sweeps over a corner or an end of a wire: the half-line from c through it meets the stretch
    // (the segments ending past a and starting before b)
    let segs: Vec<usize> = (at.partition_point(|&x| x <= a).max(1) - 1..at.partition_point(|&x| x < b).min(bpts.len() - 1)).collect();
    let (mut lo, mut hi) = (c, c);
    for p in segs.iter().flat_map(|&k| [bpts[k], bpts[k + 1]]) {
        (lo, hi) = ([lo[0].min(p[0]), lo[1].min(p[1])], [hi[0].max(p[0]), hi[1].max(p[1])]);
    }
    let mut cuts: Vec<f64> = Vec::new();
    for e in sk.corners_in(l, lo, hi) {
        let de = dist(c, e);
        if de < 1e-9 {
            continue;
        }
        let far = [e[0] + (e[0] - c[0]) / de * sk.sight.diagonal(), e[1] + (e[1] - c[1]) / de * sk.sight.diagonal()];
        for &k in &segs {
            if let Some(t) = cross_t(bpts[k], bpts[k + 1], e, far) {
                let x = at[k] + t * (at[k + 1] - at[k]);
                if x > a + 1e-9 && x < b - 1e-9 {
                    cuts.push(x);
                }
            }
        }
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|x, y| *x - *y < 1e-9);
    let bounds: Vec<f64> = std::iter::once(a).chain(cuts).chain(std::iter::once(b)).collect();
    // a piece only drops wires of the passage's half-cut (those ending or turning off it beside c): the wires
    // across a farther half-cut and not the nearest lie away from c, round other features, not pressed on c
    let sub = |x: &[u32]| {
        let mut it = near.iter();
        x.iter().all(|b| it.any(|y| y == b))
    };
    // a wire turning on c's own copper wraps c: its sketch turns at corners beside c, its copper round c, from the
    // side it comes to it from round to the side it leaves by. Is it there toward p?
    let wraps = |b: u32, p: Pt| {
        let ns = &sk.bands[b as usize].nodes;
        let on = |n: &Nd| n.v < r.m.xy.len() && at_c(n.v);
        (1..ns.len().saturating_sub(1)).filter(|&i| on(&ns[i]) && !on(&ns[i - 1])).any(|i| {
            let j = (i..ns.len() - 1).find(|&j| !on(&ns[j + 1])).unwrap_or(ns.len() - 2);
            let (from, to) = if ns[i].s > 0.0 { (ns[i - 1].c, ns[j + 1].c) } else { (ns[j + 1].c, ns[i - 1].c) };
            let round = |q: Pt| subtend(c, from, q).rem_euclid(std::f64::consts::TAU);
            round(p) <= round(to)
        })
    };
    let last = bounds.len() - 2;
    let mut out: Vec<(Vec<u32>, f64, f64, f64)> = Vec::new();
    for (i, w) in bounds.windows(2).enumerate() {
        // the piece of the passage itself has its half-cut to the nearest point, as has one whose half-cut runs
        // through a pad (c's own among them); with the nearest shut, each piece its own or none
        let x = if shut_near {
            let Some(x) = across(band.point_at((w[0] + w[1]) / 2.0)) else { continue };
            x
        } else if w[0] <= ps.along && ps.along <= w[1] {
            near.clone()
        } else {
            let p = band.point_at((w[0] + w[1]) / 2.0);
            let x = across(p).unwrap_or_else(|| sk.crossings(l, c, p, skip).into_iter().map(|x| x.1 as u32).collect());
            if sub(&x) {
                // the passage's wires in order, those of x matched one by one; a wire round c lies round it once
                let (mut k, mut kept) = (0, Vec::new());
                near.iter()
                    .copied()
                    .filter(|&b| {
                        let keep = if x.get(k) == Some(&b) {
                            k += 1;
                            true
                        } else {
                            wraps(b, p) && !kept.contains(&b)
                        };
                        if keep {
                            kept.push(b);
                        }
                        keep
                    })
                    .collect()
            } else {
                near.clone()
            }
        };
        let (lo, hi) = (if i == 0 { ps.lo } else { w[0] }, if i == last { ps.hi } else { w[1] });
        match out.last_mut() {
            Some(m) if m.0 == x && m.2 == lo => m.2 = hi,
            _ => out.push((x, lo, hi, 0.0)),
        }
    }
    for m in &mut out {
        m.3 = ps.along.clamp(m.1, m.2);
    }
    out
}

/// What a zone is round: a mesh vertex, or the end of a wire (a terminal, by index).
#[derive(Clone, Copy)]
enum Src {
    Feat(usize),
    Term(usize),
}

/// How a zone was sized: what it is round, the wires across its half-cut (bands, from it), the wire's segment
/// left out of them (a terminal's own end) and whether its stretch runs to either end of the wire.
struct Sect {
    src: Src,
    stack: Vec<u32>,
    skip: Option<(usize, u32)>,
    /// where the band passes it nearest
    near: Pt,
    /// the widest it may be (by the wire's ends)
    most: f64,
    /// the piece holding the passage's nearest point: the passage's place along the band
    home: bool,
}

/// A zone: node, place along the band, the stretch of the band it owns.
type Zone = (Nd, f64, f64, f64);

/// A finished topology: its sketch, the cut test on it and the copper built from it, each once.
pub struct Finished {
    pub sk: Sketch,
    pub cuts: CutReport,
    pub tracks: Vec<Track>,
    pub stats: InflateStats,
    /// clearance violations of the built copper (`check::copper`)
    pub places: Vec<crate::check::Place>,
    /// thermal reliefs short of spokes in the pours round the built copper (`crate::pour`)
    pub starved: Vec<crate::pour::Starved>,
    /// how the differential pairs were kept (`crate::pairs`)
    pub pairs: Vec<crate::pairs::Kept>,
    /// seconds of the cut test and of the construction (with its check)
    pub check_s: f64,
    pub build_s: f64,
}

impl Finished {
    pub fn new(r: &Router, b: &crate::board::Board) -> Finished {
        let t = std::time::Instant::now();
        let sk = Sketch::new(r);
        let cuts = r.checked(|| test_cuts(r, &sk));
        let check_s = t.elapsed().as_secs_f64();
        let t = std::time::Instant::now();
        let (mut tracks, stats) = inflate_core(r, &sk);
        let pairs = crate::pairs::pairs(b);
        let undo = crate::pairs::couple(r, &pairs, &mut tracks);
        let mut places = crate::check::copper(r, &tracks);
        // a pair's track laid along its partner that comes nearer other copper than its clearance (a pad or a
        // via the channel's side leaves, a fan-out cutting a corner) keeps its taut way
        let widest = r.via_d.iter().chain(tracks.iter().map(|t| &t.width)).fold(0.0f64, |a, &b| a.max(b));
        let near = |pl: &crate::check::Place, t: &Track| pl.l == t.layer && pl.nets.contains(&Some(t.net)) && {
            let ax = crate::check::axis(t);
            // the place is on the other item's axis where that is a track or a via
            let reach = t.width / 2.0 + pl.need + widest / 2.0;
            ax.windows(2).any(|w| crate::geometry::seg_dist(pl.p, w[0], w[1]) <= reach + 1e-6)
        };
        // (one place per pair of nets on a layer: again until none comes back)
        let mut undo = undo;
        loop {
            let (back, keep): (Vec<(usize, Track)>, Vec<(usize, Track)>) = undo.into_iter().partition(|(k, _)| places.iter().any(|pl| near(pl, &tracks[*k])));
            undo = keep;
            if back.is_empty() {
                break;
            }
            for (k, t) in back {
                tracks[k] = t;
            }
            places = crate::check::copper(r, &tracks);
        }
        let mut starved = starved(r, b, &tracks);
        // a pad short of spokes where a spoke lands (not into an island): the net's track along it, from the
        // pad's centre into the pour, as a designer lays one (KiCad counts a track from the pad into the pour
        // as a spoke); one per spoke that lands and keeps its clearance as a track (where the pour's clearance
        // trims the spoke it may not), as many as are missing
        let m = &r.m;
        let stubs: Vec<Track> = {
            let lay = crate::check::Layout::new(r, &tracks);
            let lay = &lay;
            starved
                .iter()
                .filter_map(|s| Some((s, m.net_id(&b.pads[s.pad].net)?, m.layers.iter().position(|x| *x == s.layer)?)))
                .flat_map(|(s, net, layer)| {
                    let clear = s.landed.iter().filter(move |(ax, w)| lay.clear(layer, net, *w, ax[0], ax[1], None));
                    clear.take(b.rules.min_spokes.saturating_sub(s.spokes)).map(move |&(ax, w)| Track { net, layer, width: w, pts: ax.to_vec(), arcs: vec![None] })
                })
                .collect()
        };
        if !stubs.is_empty() {
            tracks.extend(stubs);
            places = crate::check::copper(r, &tracks);
            starved = self::starved(r, b, &tracks);
        }
        let pairs = {
            let tr: Vec<(&str, usize, Vec<Pt>)> = tracks.iter().map(|t| (m.net_names[t.net].as_str(), t.layer, crate::check::axis(t))).collect();
            let vs: Vec<(&str, Pt)> = r.vias.iter().enumerate().filter_map(|(v, n)| n.map(|n| (m.net_names[n as usize].as_str(), m.xy[v]))).collect();
            crate::pairs::kept(&pairs, &tr, &vs)
        };
        Finished { sk, cuts, tracks, stats, places, starved, pairs, check_s, build_s: t.elapsed().as_secs_f64() }
    }
}

/// The pour model over the built copper.
fn starved(r: &Router, b: &crate::board::Board, tracks: &[Track]) -> Vec<crate::pour::Starved> {
    if b.zones.is_empty() {
        return Vec::new();
    }
    let m = &r.m;
    let wires = tracks.iter().map(|t| (m.net_names[t.net].as_str(), m.layers[t.layer].as_str(), t.width, crate::check::axis(t))).collect();
    let vias = r.vias.iter().enumerate().filter_map(|(v, n)| n.map(|n| (m.net_names[n as usize].as_str(), m.xy[v], r.via_dia(v, n as usize)))).collect();
    crate::pour::check(b, &crate::pour::Copper { wires, vias }, &r.fills).starved
}

/// Construction: each wire pulled taut around the forbidden zones of the features near its band.
pub fn inflate_core(r: &Router, sk: &Sketch) -> (Vec<Track>, InflateStats) {
    let m = &r.m;
    let dbg = std::env::var("RB_DEBUG_NET").ok();
    let dbg_pt: Option<Pt> = std::env::var("RB_DEBUG_PT").ok().and_then(|x| {
        let v: Vec<f64> = x.split(',').filter_map(|t| t.parse().ok()).collect();
        (v.len() == 2).then(|| [v[0], v[1]])
    });
    let off = Off::from_env();
    let nv = m.xy.len();
    // one wire: its zones and its path round them
    let build = |bi: usize| -> (Track, usize, f64) {
        let run = &sk.runs[bi];
        let band = &sk.bands[bi];
        let (net, l) = (run.net, run.l);
        let show = dbg.as_deref() == Some(m.net_names[net].as_str());
        // how much less a zone needs for this wire at its minimum width than at `w` (none with neck-down off)
        let narrow = |w: f64| if off.neck { 0.0 } else { (w - r.w_min_net(net)).max(0.0) / 2.0 };
        let (p0, p1) = (m.xy[run.v0], m.xy[run.v1]);
        let own = |w: usize| in_copper(r, run.v0, l, m.xy[w]) || in_copper(r, run.v1, l, m.xy[w]) || w == run.v0 || w == run.v1 || r.vnet(w, l) == Some(net) && feat(r, w, l) == feat(r, run.v0, l) || r.vnet(w, l) == Some(net) && feat(r, w, l) == feat(r, run.v1, l);
        let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
        // pads of the end copper: a half-cut may pass over them (the end slides there)
        let end_pads: Vec<usize> = [run.v0, run.v1]
            .iter()
            .filter(|&&v| matches!(m.kind[v], Kind::Pad | Kind::Center))
            .flat_map(|&v| m.groups[m.group_on(v, l)].iter().copied())
            .collect();
        // zones look at the band outside its end copper (inside it the end slides)
        let bpts: &[Pt] = if band.clip.len() >= 2 { &band.clip } else { &band.pts };
        for p in bpts {
            (x0, y0, x1, y1) = (x0.min(p[0]), y0.min(p[1]), x1.max(p[0]), y1.max(p[1]));
        }
        let total: f64 = bpts.windows(2).map(|w| dist(w[0], w[1])).sum();
        let line = Along::new(bpts);
        if show {
            if let Some(p) = dbg_pt {
                for w in m.verts_near(p[0] - 0.8, p[1] - 0.8, p[0] + 0.8, p[1] + 0.8) {
                    eprintln!("  vert v{w} {:?} {:.4?} obst {} owner {:?}", m.kind[w], m.xy[w], is_obstacle(r, w, l), m.owner[w]);
                }
            }
        }
        let corner_at = corner_places(&band.nodes, &line);
        // the wire's ends, fixed with its terminals
        let end = |i: usize, or: Pt| sk.ends[bi][i].map_or(or, |t| sk.terms[t].e);
        let (s0, e0) = (end(0, p0), end(1, p1));
        // the most a zone round c may be: it may not swallow an end of the wire its passage `ps` reaches (a passage that
        // does not is cut off from it by the feature's other passes); down to the end, a misfit there stays. Where
        // the wire turns on a feature between that end and the zone's stretch lo..hi, it is held as far from c as
        // the turn holds it, the end inside or not
        let most = |c: Pt, side: f64, ps: &Passage, lo: f64, hi: f64| {
            let held = |on: &dyn Fn(f64, f64) -> bool| {
                let turns = band.nodes.iter().zip(&corner_at).filter(|x| x.0.v < nv && on(*x.1, x.0.s.abs()) && !own(x.0.v));
                turns.map(|(n, _)| {
                    let graze = if m.kind[n.v] == Kind::Pad { crate::geometry::GRAZE } else { 0.0 };
                    let w = if off.neck { r.width[net] } else { r.w_at(net, n.v) };
                    let rr = zone_radius(r, n.v, l, (net, w), &[], off, 0.0) - graze;
                    dist(c, n.c) + if n.s * side > 0.0 { rr } else { -rr }
                }).fold(f64::NEG_INFINITY, f64::max)
            };
            let at = |open: bool, e: Pt, held: f64| if open { (dist(c, e) - 1e-7).max(held) } else { f64::INFINITY };
            at(ps.lo == f64::NEG_INFINITY, s0, held(&|x, hair| x - hair <= lo)).min(at(ps.hi == f64::INFINITY, e0, held(&|x, hair| x + hair >= hi)))
        };
        // a zone's size for the wires across its half-cut, from c to q on the band, which passes c nearest at `near`:
        // (radius, tight, radius for the narrow wire, exact needs at the working width and at the minimum, no wire
        // between, the wire may narrow across the half-cut), none where it holds nothing (copper of this net with no
        // other wire between); no wider than `most`
        let size = |src: Src, c: Pt, (q, near): (Pt, Pt), bands: &[u32], skip: Option<(usize, u32)>, most: f64| -> Option<(f64, bool, f64, [f64; 2], bool, bool)> {
            // each wire as wide as in the neck-down zones round the feature, and in those where it passes it nearest: by
            // a pin of a row the wires of the pins beyond it are as narrow as each its own pin makes it. One width for
            // the whole passage, whoever looks: a wire taken for narrower by the next one than by itself is run into
            let wv = match src {
                Src::Feat(w) => w,
                Src::Term(ti) => sk.terms[ti].v,
            };
            let wide = |n: usize| !off.neck && r.w_at(n, wv) > r.w_min_net(n);
            let w_at = |n: usize, p: Option<Pt>| if off.neck { r.width[n] } else { p.map_or(f64::INFINITY, |p| r.w_in(n, p)).min(r.w_at(n, wv)) };
            let met = if bands.iter().any(|&b| wide(sk.bands[b as usize].net)) { sk.crossings(l, c, q, skip) } else { Vec::new() };
            let len = dist(c, q).max(1e-12);
            let stack: Vec<(usize, f64)> = bands
                .iter()
                .map(|&b| {
                    let n = sk.bands[b as usize].net;
                    (n, w_at(n, met.iter().find(|x| x.1 == b as usize).map(|x| nearest_pass(&sk.bands[b as usize].clip, c, crate::geom::lerp(c, q, x.0 / len)))))
                })
                .collect();
            let stack = &stack[..];
            let wi = w_at(net, wide(net).then_some(near));
            let me = (net, wi);
            let others = stack.iter().any(|x| x.0 != net);
            let (full, exact, bare) = match src {
                Src::Feat(w) => {
                    if own(w) && !others {
                        return None;
                    }
                    // the wires of the feature's own net next to it leave its copper and take no room, but one that
                    // turns on it and ends elsewhere: that one is wound round the copper
                    let leaves = |b: u32| !off.own && Some(sk.bands[b as usize].net) == r.vnet(w, l) && !turns_on(r, &sk, l, b as usize, w);
                    let stack = &stack[bands.iter().take_while(|&&b| leaves(b)).count()..];
                    (zone_radius(r, w, l, me, stack, off, EPS), zone_radius(r, w, l, me, stack, off, 0.0), stack.is_empty())
                }
                Src::Term(ti) => {
                    let t = &sk.terms[ti];
                    if t.net == net && !others {
                        return None;
                    }
                    (term_radius(r, t, l, me, stack, off, EPS), term_radius(r, t, l, me, stack, off, 0.0), stack.is_empty())
                }
            };
            // (the graze in a pad's zone is no need either: so far in its copper keeps its clearance)
            let graze = match src {
                Src::Feat(w) if m.kind[w] == Kind::Pad => crate::geometry::GRAZE,
                _ => 0.0,
            };
            let need = exact - graze;
            let mut rr = full.min(most);
            // short of room by the wire's end it gives up the graze whole: a wire next to it, held off the same feature
            // by its own end, has only the needs to go by
            if rr < full {
                rr = rr.min(full - graze);
            }
            (rr > 1e-6).then(|| (rr, rr < full - EPS, rr.min(full - narrow(wi)).max(0.0), [need, need - narrow(wi)], bare, wi < r.width[net]))
        };
        // the pads a zone's half-cut may pass over: the wire's end copper, and a terminal's own
        let cut_pads = |src: Src| -> Vec<usize> {
            let mut p = end_pads.clone();
            if let Src::Term(ti) = src {
                let v = sk.terms[ti].v;
                if matches!(m.kind[v], Kind::Pad | Kind::Center) {
                    p.extend_from_slice(&m.groups[m.group_on(v, l)]);
                }
            }
            p
        };
        // zones, one per passage of the band by a feature: (node, place along the band, stretch it owns), and
        // the wires across each one's half-cut
        let mut cand: Vec<Zone> = Vec::new();
        let mut sect: Vec<Sect> = Vec::new();
        for w in m.verts_near(x0 - REACH, y0 - REACH, x1 + REACH, y1 + REACH) {
            if m.kind[w] == Kind::Center || !is_obstacle(r, w, l) {
                continue;
            }
            let c = m.xy[w];
            for (pi, ps) in passages(c, bpts).into_iter().enumerate() {
                let Passage { d, q, k, .. } = ps;
                if d > REACH || d < 1e-12 {
                    continue;
                }
                let (a, b) = (bpts[k], bpts[k + 1]);
                let side = orient(a, b, c);
                if side.abs() < 1e-12 * dist(a, b).max(1e-9) {
                    continue;
                }
                // the half-cut must run through free space: not into w's own copper, not through other pads
                let dir = [(q[0] - c[0]) / d, (q[1] - c[1]) / d];
                let step = (1e-4f64).min(d / 2.0);
                if m.kind[w] == Kind::Pad && in_copper(r, w, l, [c[0] + dir[0] * step, c[1] + dir[1] * step]) {
                    continue;
                }
                // every wire across the half-cut, this one's other passes of the feature too (its copper lies there),
                // by the pieces of the stretch it stays the same over
                let at_c = |v: usize| v == w || m.kind[w] == Kind::Pad && m.kind[v] == Kind::Pad && m.group_on(v, l) == m.group_on(w, l);
                let parts = pieces(&sk, r, l, c, &line, &ps, None, &end_pads, &at_c);
                for (crossed, lo, hi, along) in parts {
                    let most = most(c, side, &ps, lo, hi);
                    let Some((rr, tight, nr, need, bare, neck)) = size(Src::Feat(w), c, (if along == ps.along { q } else { line.point_at(along) }, q), &crossed, None, most) else { continue };
                    if show && dbg_pt.is_some_and(|p| dist(p, c) < 1.5) {
                        eprintln!("  zone [{:.3},{:.3}] v{w}/{pi} {:?} {c:.3?} d {d:.4} along {along:.3} [{lo:.3}, {hi:.3}] side {} r {rr:.3} stack {:?}", p0[0], p0[1], m.kind[w], side > 0.0, crossed.iter().map(|&b| &m.net_names[sk.bands[b as usize].net]).collect::<Vec<_>>());
                    }
                    cand.push((Nd { c, s: if side > 0.0 { rr } else { -rr }, id: w + pi * nv, v: w, tight, n: nr, need, neck, bare }, along, lo, hi));
                    sect.push(Sect { src: Src::Feat(w), stack: crossed, skip: None, near: q, most, home: along == ps.along });
                }
            }
        }
        // terminals of wires (of this net too, with other wires between; its own, where it comes past it again): the
        // disk of a wire's end
        for (ti, t) in sk.terms.iter().enumerate() {
            if t.l != l {
                continue;
            }
            let tpads: Vec<usize> = match m.kind[t.v] {
                Kind::Pad | Kind::Center => m.groups[m.group_on(t.v, l)].clone(),
                _ => Vec::new(),
            };
            let skip: Vec<usize> = end_pads.iter().chain(&tpads).copied().collect();
            if !in_via(r, t) {
                let c = t.e;
                if c[0] < x0 - REACH || c[0] > x1 + REACH || c[1] < y0 - REACH || c[1] > y1 + REACH {
                    continue;
                }
                // terminals at one point (wires ending at one pad centre) are one zone: the first one's
                let at_point = sk.terms.iter().position(|x| x.l == l && dist(x.e, c) < 1e-9).unwrap_or(ti);
                for (pi, ps) in passages(c, bpts).into_iter().enumerate() {
                    let Passage { d, q, k, .. } = ps;
                    let leaves = t.band == bi && (sk.ends[bi][0] == Some(ti) && ps.lo == f64::NEG_INFINITY || sk.ends[bi][1] == Some(ti) && ps.hi == f64::INFINITY);
                    if d > REACH || d < 1e-12 || leaves {
                        continue;
                    }
                    let (a, b) = (bpts[k], bpts[k + 1]);
                    let side = orient(a, b, c);
                    if side.abs() < 1e-12 * dist(a, b).max(1e-9) {
                        continue;
                    }
                    let at_c = |v: usize| v == t.v || matches!(m.kind[t.v], Kind::Pad | Kind::Center) && matches!(m.kind[v], Kind::Pad | Kind::Center) && m.group_on(v, l) == m.group_on(t.v, l);
                    // the terminal's own wire leaves c by its end segment; its other passes by c lie across like any wire
                    let end_seg = if sk.ends[t.band][0] == Some(ti) { 0 } else { sk.bands[t.band].clip.len().saturating_sub(2) as u32 };
                    let parts = pieces(&sk, r, l, c, &line, &ps, Some((t.band, end_seg)), &skip, &at_c);
                    for (crossed, lo, hi, along) in parts {
                        let most = most(c, side, &ps, lo, hi);
                        // a terminal of this net is this wire's copper, unless other wires run between
                        let Some((rr, tight, nr, need, bare, neck)) = size(Src::Term(ti), c, (if along == ps.along { q } else { line.point_at(along) }, q), &crossed, Some((t.band, end_seg)), most) else { continue };
                        let z = Sect { src: Src::Term(ti), stack: crossed, skip: Some((t.band, end_seg)), near: q, most, home: along == ps.along };
                        if show && dbg_pt.is_some_and(|p| dist(p, c) < 1.5) {
                            eprintln!("  term zone {} {} {c:.3?} d {d:.4} along {along:.3} [{lo:.3}, {hi:.3}] side {} r {rr:.3} stack {:?}", m.net_names[t.net], "e", side > 0.0, z.stack.iter().map(|&b| &m.net_names[sk.bands[b as usize].net]).collect::<Vec<_>>());
                        }
                        // terminals at one point (wires ending at one pad centre): one zone, the widest
                        let s = if side > 0.0 { rr } else { -rr };
                        if let Some(zi) = cand.iter().position(|z| z.0.v == TERM && dist(z.0.c, c) < 1e-9 && z.0.s * s > 0.0 && z.2 == lo && z.3 == hi) {
                            if rr > cand[zi].0.s.abs() {
                                let x = &mut cand[zi].0;
                                (x.s, x.tight, x.n, x.need, x.bare, x.neck) = (s, tight, nr, need, bare, neck);
                                sect[zi] = z;
                            }
                            continue;
                        }
                        cand.push((Nd { c, s, id: nv * 1000 + at_point * 64 + pi, v: TERM, tight, n: nr, need, neck, bare }, along, lo, hi));
                        sect.push(z);
                    }
                }
            }
        }
        // pad and board edges are walls between their vertices too: two feature zones at the ends of a mesh edge
        // between blocked ground (copper on this layer, off the board) and free ground hold the hull of their
        // disks, not only the disks (a path squeezed between them dips into the notch; Maley's features are
        // whole polygons)
        let blocked = |t: Option<usize>| t.is_none_or(|t| m.pad_at(t, l).is_some());
        let mut walls: Vec<(usize, usize)> = Vec::new();
        let mut at_v: HashMap<usize, Vec<usize>> = HashMap::default();
        for (i, z) in cand.iter().enumerate() {
            if z.0.v < nv && z.0.id < nv * 1000 {
                at_v.entry(z.0.v).or_default().push(i);
            }
        }
        for (i, z) in cand.iter().enumerate() {
            let v = z.0.v;
            if v >= nv || z.0.id >= nv * 1000 || !matches!(m.kind[v], Kind::Pad | Kind::Outline) {
                continue;
            }
            for &t in &m.vert_tris[v] {
                for &e in &m.tri_edges[t] {
                    let [a, b] = m.edges[e];
                    let u = if a == v { b } else if b == v { a } else { continue };
                    let [t1, t2] = m.edge_tris[e];
                    if u < v || blocked(t1) == blocked(t2) {
                        continue;
                    }
                    // an edge of one ring: of one group of pads (its copper on the blocked side), or of the board edge
                    let ring = match (m.kind[v], m.kind[u]) {
                        (Kind::Pad, Kind::Pad) => {
                            let g = m.group_on(v, l);
                            m.in_group(u, g) && [t1, t2].into_iter().flatten().filter_map(|t| m.pad_at(t, l)).all(|p| m.group_of[p] == g)
                        }
                        (Kind::Outline, Kind::Outline) => m.edge_ring[v] == m.edge_ring[u] && [t1, t2].iter().any(|t| t.is_none()),
                        _ => false,
                    };
                    if !ring {
                        continue;
                    }
                    for &j in at_v.get(&u).into_iter().flatten() {
                        let y = &cand[j];
                        if y.0.s * z.0.s > 0.0 && y.2 < z.3 && z.2 < y.3 && !walls.contains(&(i, j)) {
                            walls.push((i, j));
                        }
                    }
                }
            }
        }
        // a pad's side short of room to a zone across the path, or to another side, gives up the graze whole, and so
        // does a pad across it: the corners at its ends lie farther off and see no lack of room (`opposite_fit`).
        // Only where this wire alone lies between and that makes room: the zones of features farther off, with other
        // wires between, overlap in rows of pins where the path does not pass between them
        let grazed = |i: usize| matches!(sect[i].src, Src::Feat(w) if !cand[i].0.tight && cand[i].0.bare && m.kind[w] == Kind::Pad);
        let mut give: Vec<usize> = Vec::new();
        let short = |d: f64, need: f64, both: bool| {
            let lack = need + 1e-3 - d;
            lack > 0.0 && lack <= if both { 2.0 } else { 1.0 } * crate::geometry::GRAZE
        };
        for &(i, j) in walls.iter().filter(|w| grazed(w.0) && grazed(w.1)) {
            let (a, b) = (&cand[i], &cand[j]);
            let (r1, lo, hi) = (a.0.s.abs().max(b.0.s.abs()), a.2.max(b.2), a.3.min(b.3));
            let across = |k: usize| cand[k].0.bare && cand[k].0.s * a.0.s < 0.0 && cand[k].2 < hi && lo < cand[k].3;
            for k in (0..cand.len()).filter(|&k| across(k)) {
                if short(crate::geometry::seg_dist(cand[k].0.c, a.0.c, b.0.c), r1 + cand[k].0.s.abs(), grazed(k)) {
                    give.extend([i, j, k]);
                }
            }
            for &(k, h) in walls.iter().filter(|w| across(w.0) && across(w.1)) {
                let need = r1 + cand[k].0.s.abs().max(cand[h].0.s.abs());
                if short(crate::geom::seg_seg_dist(cand[k].0.c, cand[h].0.c, a.0.c, b.0.c), need, grazed(k) && grazed(h)) {
                    give.extend([i, j, k, h]);
                }
            }
        }
        give.sort_unstable();
        give.dedup();
        give.retain(|&k| grazed(k));
        for k in give {
            let nd = &mut cand[k].0;
            let rr = nd.s.abs() - crate::geometry::GRAZE;
            (nd.s, nd.n, nd.tight) = (rr * nd.s.signum(), nd.n.min(rr), true);
        }
        // a corner of the band takes the zone of the passage it lies in
        let zone_at = |v: usize, a: f64| cand.iter().position(|x| x.0.v == v && x.2 <= a && a <= x.3);
        // start from the corners of the band, with their zones, on the sides the band wraps them
        // the ends slide over the end copper: they start where the band leaves it
        let mut nodes: Vec<Nd> = vec![Nd { c: s0, s: 0.0, id: usize::MAX - 1, v: usize::MAX, tight: false, n: 0.0, need: [0.0; 2], neck: false, bare: false }];
        let mut ranks: Vec<f64> = vec![f64::NEG_INFINITY];
        // the stretch of the band each node's circle holds over: its zone's (the piece its radius is of)
        const ALL: (f64, f64) = (f64::NEG_INFINITY, f64::INFINITY);
        let mut spans = vec![ALL];
        let mut corners: Vec<(Nd, f64, (f64, f64))> = band
            .nodes
            .iter()
            .zip(&corner_at)
            .filter(|(nd, _)| nd.v != usize::MAX)
            .filter_map(|(nd, &a)| match zone_at(nd.v, a) {
                Some(i) => Some((Nd { s: cand[i].0.s.abs() * nd.s.signum(), ..cand[i].0 }, cand[i].1, (cand[i].2, cand[i].3))),
                // a corner without a zone keeps the band's side; the wire's own end copper does not hold it
                // (the end slides over it)
                None => (!own(nd.v)).then(|| (Nd { s: HAIR * nd.s.signum(), id: nd.v, n: HAIR, ..*nd }, a, ALL)),
            })
            .collect();
        corners.sort_by(|a, b| a.1.total_cmp(&b.1));
        corners.dedup_by_key(|x| x.0.id);
        for (nd, a, span) in corners {
            nodes.push(nd);
            ranks.push(a);
            spans.push(span);
        }
        nodes.push(Nd { c: e0, s: 0.0, id: usize::MAX, v: usize::MAX, tight: false, n: 0.0, need: [0.0; 2], neck: false, bare: false });
        ranks.push(f64::INFINITY);
        spans.push(ALL);
        let mut pin: Vec<usize> = Vec::new();
        // zones the path cannot hold even pinned (the arc would turn back): left out, the others still go in
        let mut lost: Vec<usize> = Vec::new();
        let mut path: Vec<Pt>;
        let mut arcs: Vec<Option<Arc>>;
        let mut kept: Vec<Nd>;
        let mut rounds = 0;
        // ends: every round moves one zone (or a second wrap of one) a step on, none back: in the path's
        // nodes, then pinned, then lost; a lost one is not taken again
        loop {
            // removing a node may not change the homotopy: the band over the stretch between the
            // neighbours, closed by the bypass, may not wind round the node (a wire looping round a point)
            let keep = |ia: usize, ik: usize, ib: usize, a: Pt, b: Pt| winds_round(nodes[ik].c, bpts, total, ranks[ia], ranks[ib], &[a, b]);
            // the band passes between two nodes: it crosses the line of their centres over the stretch both zones hold
            let between = |i: usize, j: usize| {
                let (oi, oj) = (spans[i], spans[j]);
                let (lo, hi) = ((ranks[i] - 1e-6).max(oi.0).max(oj.0), (ranks[j] + 1e-6).min(oi.1).min(oj.1));
                let across = |k: usize| {
                    cross_t(bpts[k], bpts[k + 1], nodes[i].c, nodes[j].c).is_some_and(|t| {
                        let x = line.place[k] + t * (line.place[k + 1] - line.place[k]);
                        lo <= x && x <= hi
                    })
                };
                (0..bpts.len() - 1).filter(|&k| across(k)).count() % 2 == 1
            };
            let (p, owner, k, a) = disk_path_keep(&nodes, &pin, &keep, &between);
            path = p;
            arcs = a;
            kept = k;
            rounds += 1;
            let mut worst: Option<(f64, usize, Nd)> = None;
            for (i, &(mut nd, _, lo, hi)) in cand.iter().enumerate() {
                if kept.iter().any(|x| x.id == nd.id) || lost.contains(&nd.id) {
                    continue;
                }
                // a disk inside the disk of a zone the path holds, on its side and over no more of the band: the
                // path round that one keeps out of this one (a second circle in it would only turn the path into it)
                let inside = |x: &Nd| {
                    x.s * nd.s > 0.0
                        && dist(x.c, nd.c) + nd.s.abs() <= x.s.abs() + 1e-9
                        && cand.iter().any(|z| z.0.id == x.id & !DUP && z.2 <= lo && hi <= z.3)
                };
                if kept.iter().any(inside) {
                    continue;
                }
                // only the part of the path over the stretch of the band this passage owns (by the places of
                // the nodes along the band)
                let over: Vec<usize> = (0..path.len().saturating_sub(1))
                    .filter(|&j| {
                        let (a, b) = (ranks[owner[j]], ranks[owner[j + 1]]);
                        if a == b { lo < a && a < hi } else { b > lo + 1e-9 && a < hi - 1e-9 }
                    })
                    .collect();
                let (dmin, near) = over.iter().map(|&j| part_dist(nd.c, path[j], path[j + 1], &line, lo, hi, (ranks[owner[j]], ranks[owner[j + 1]]))).fold((f64::INFINITY, nd.c), |x, y| if y.0 < x.0 { y } else { x });
                // the zone by the wires across its half-cut toward the path (Gao88: the cut from the feature to the
                // wire, its sector): from the feature through the path's nearest point on to the band (the band
                // keeps the topology; the path, cutting in, would leave out the wires it cuts across). Fewer
                // where the band passed a wire's end beside that direction and not across it
                let z = &sect[i];
                let ray = |p: Pt| {
                    let d = dist(nd.c, p);
                    let far = [nd.c[0] + (p[0] - nd.c[0]) / d * sk.sight.diagonal(), nd.c[1] + (p[1] - nd.c[1]) / d * sk.sight.diagonal()];
                    let mut at = 0.0;
                    let mut hit: Option<(f64, Pt)> = None;
                    for w in bpts.windows(2) {
                        let len = dist(w[0], w[1]);
                        if let Some(t) = cross_t(w[0], w[1], nd.c, far) {
                            let x = at + t * len;
                            let q = crate::geom::lerp(w[0], w[1], t);
                            if lo <= x && x <= hi && hit.is_none_or(|h| dist(nd.c, q) < h.0) {
                                hit = Some((dist(nd.c, q), q));
                            }
                        }
                        at += len;
                    }
                    hit.map(|h| h.1)
                };
                if dmin < nd.s.abs() - 1e-4 && dmin > 1e-9 && !z.stack.is_empty() {
                    let fewer = |x: &Vec<u32>| x.len() < z.stack.len() && {
                        let mut it = z.stack.iter();
                        x.iter().all(|b| it.any(|y| y == b))
                    };
                    let cut = ray(near).and_then(|q| Some((q, half_cut(sk, r, l, nd.c, q, z.skip, &cut_pads(z.src))?)));
                    if let Some((q, x)) = cut.filter(|x| fewer(&x.1)) {
                        let Some((rr, tight, nr, need, bare, neck)) = size(z.src, nd.c, (q, z.near), &x, z.skip, z.most) else { continue };
                        (nd.s, nd.tight, nd.n, nd.need, nd.bare, nd.neck) = (rr * nd.s.signum(), tight, nr, need, bare, neck);
                    }
                }
                // two zones across the path both shrunk to the wire's end (it lies between them) that overlap: the
                // path shrinks them to leave a gap (that misfit is counted apart) and keeps out of this one only so
                // far. Only a zone the path holds shrinks this one: the others, farther along a row of pins, overlap
                // its circle too, and the path does not pass between them
                let rr = cand
                    .iter()
                    .map(|x| x.0)
                    .filter(|x| nd.tight && x.tight && kept.iter().any(|y| y.id & !DUP == x.id))
                    .filter_map(|x| crate::geometry::opposite_fit(nd, x))
                    .fold(nd.s.abs(), |r, f| r.min(f.0));
                // the path may also clear the zone by passing the feature on the other side: the band and
                // the path over that stretch then wind round the feature (a change of homotopy, as deep as
                // the zone and the distance together). That is the passage's, not a piece's: its piece at the
                // passage's place takes it (another piece, placed at the end of its stretch, would go in
                // among the nodes away from the feature and the path could not hold it there)
                // a bare pad's zone (no wire between) is larger by the graze a path may pass inside a zone it drops
                // as only touched (`geometry::GRAZE`): so far in its copper keeps its clearance
                let slack = match z.src {
                    Src::Feat(w) if !nd.tight && z.stack.is_empty() && m.kind[w] == Kind::Pad => crate::geometry::GRAZE,
                    _ => 0.0,
                };
                let pen = if dmin < rr - slack - 1e-4 {
                    rr - slack - dmin
                } else if z.home && !over.is_empty() && winds_round(nd.c, bpts, total, ranks[owner[over[0]]], ranks[owner[over[over.len() - 1] + 1]], &path[over[0]..=over[over.len() - 1] + 1]) {
                    // the distance of that part of the path, wherever along the band its points lie nearest
                    rr + over.iter().map(|&j| crate::geometry::seg_dist(nd.c, path[j], path[j + 1])).fold(f64::INFINITY, f64::min)
                } else {
                    0.0
                };
                if pen > 0.0 && worst.is_none_or(|w| pen > w.0) {
                    worst = Some((pen, i, nd));
                }
            }
            // a path segment into the hull of a wall's two disks deeper than into a disk it does not hold: the
            // notch between them, or a held disk cut again (once no zone is cut: on the path that holds them
            // all). Where the segment runs from one end of the wall, past other nodes, to the other end, the path
            // wraps the first end again next to the second (a second wrap of the same circle); a wall whose ends
            // the path does not hold takes the nearer end
            let mut notch: Option<(f64, usize, Option<(usize, f64)>)> = None;
            if worst.is_none() {
                let base = |x: usize| nodes[x].id & !DUP;
                let held = |id: usize| nodes.iter().position(|x| x.id == id);
                for &(i, j) in &walls {
                    let (za, zb) = (cand[i].0, cand[j].0);
                    // a zone the path could not hold even pinned (a misfit) holds no wall either
                    if lost.contains(&za.id) || lost.contains(&zb.id) {
                        continue;
                    }
                    let (lo, hi) = (cand[i].2.max(cand[j].2), cand[i].3.min(cand[j].3));
                    // as the path holds them (a pair of zones across it may have shrunk: that misfit is counted apart)
                    let held_r = |z: &Nd| kept.iter().find(|x| x.id == z.id).map_or(z.s.abs(), |x| x.s.abs());
                    let (ra, rb) = (held_r(&za), held_r(&zb));
                    // a fixed end of the wire inside the hull (between two disks shrunk to it) is where the wire
                    // must reach: the path there goes no deeper than the end does, not past the notch
                    let last = path.len() - 1;
                    let forced = |k: usize| [(k == 0).then_some(path[0]), (k + 1 == last).then_some(path[last])].into_iter().flatten().map(|e| hull_pen(za.c, ra, zb.c, rb, e, e).0).fold(0.0f64, f64::max);
                    for k in 0..path.len().saturating_sub(1) {
                        let (s0, s1) = (owner[k], owner[k + 1]);
                        // a segment from one end of the wall to the other is the side of the hull
                        if [base(s0), base(s1)].iter().all(|&x| x == za.id || x == zb.id) {
                            continue;
                        }
                        let (a, b) = (ranks[s0], ranks[s1]);
                        let on = if a == b { lo < a && a < hi } else { b > lo + 1e-9 && a < hi - 1e-9 };
                        if !on {
                            continue;
                        }
                        // only its parts over the stretch the wall's zones own, as for a zone by itself
                        let Some((pen, hull, t)) = parts_over(path[k], path[k + 1], &line, lo, hi, (a, b))
                            .into_iter()
                            .filter(|&(p, q)| crate::geom::seg_seg_dist(p, q, za.c, zb.c) < ra.max(rb))
                            .map(|(p, q)| {
                                let (hull, t) = hull_pen(za.c, ra, zb.c, rb, p, q);
                                // into a disk the path does not hold: that zone goes in by itself (a held one cut
                                // again here is the same case as the notch: the path wraps it again)
                                let cut = |z: &Nd, r: f64| if held(z.id).is_some() { 0.0 } else { r - crate::geometry::seg_dist(z.c, p, q) };
                                let hull = hull - forced(k);
                                (hull - cut(&za, ra).max(cut(&zb, rb)).max(0.0), hull, t)
                            })
                            .max_by(|x, y| x.0.total_cmp(&y.0))
                        else {
                            continue;
                        };
                        if hull <= 1e-4 || pen <= 1e-4 || notch.is_some_and(|w| pen <= w.0) {
                            continue;
                        }
                        let mut act = None;
                        for (x, y) in [(i, j), (j, i)] {
                            let (ix, iy) = (cand[x].0.id, cand[y].0.id);
                            // ... x … → y: x again just before y
                            if base(s1) == iy && held(ix).is_some_and(|h| h < s0) {
                                act = Some((x, Some((s1, ranks[s1 - 1].max(ranks[s0])))));
                            // x → … y …: y again just after x
                            } else if base(s0) == ix && held(iy).is_some_and(|h| h > s1) {
                                act = Some((y, Some((s0 + 1, ranks[s0]))));
                            }
                            if act.is_some() {
                                break;
                            }
                        }
                        if act.is_none() {
                            let e = if t > 0.5 { j } else { i };
                            if held(cand[e].0.id).is_none() {
                                act = Some((e, None));
                            }
                        }
                        let Some((e, at)) = act else { continue };
                        // a zone or second wrap that the path could not hold even pinned stays out
                        let id = cand[e].0.id;
                        if lost.contains(&if at.is_some() { id | DUP } else { id }) {
                            continue;
                        }
                        notch = Some((pen, e, at));
                    }
                }
                if let Some((pen, e, _)) = notch {
                    worst = Some((pen, e, cand[e].0));
                }
            }
            let Some((pen, i, nd)) = worst else { break };
            let a = cand[i].1;
            if let Some((_, _, Some((at, rank)))) = notch {
                let first = nodes.iter().position(|x| x.id == nd.id).unwrap();
                let dup = Nd { id: nd.id | DUP, ..nodes[first] };
                if show && std::env::var("RB_DEBUG_ROUNDS").is_ok() {
                    eprintln!("  round {rounds}: wall v{} again at {at} pen {pen:.5}", nd.v);
                }
                if nodes.iter().any(|x| x.id == dup.id) {
                    if pin.contains(&dup.id) {
                        lost.push(dup.id);
                    } else {
                        pin.push(dup.id);
                    }
                    continue;
                }
                nodes.insert(at, dup);
                ranks.insert(at, rank);
                spans.insert(at, spans[first]);
                continue;
            }
            if show && std::env::var("RB_DEBUG_ROUNDS").is_ok() {
                eprintln!("  round {rounds}: insert v{} pen {pen:.5} nodes {:?}", nd.v, nodes.iter().map(|x| (x.v as i64, format!("{:.3?} {:.3}", x.c, x.s))).collect::<Vec<_>>());
            }
            // by the places along the band; beyond its end, in the wire's own copper, by how far on the wire is there
            let later = |j: usize| ranks[j] > a || ranks[j] == a && nodes[j].v != usize::MAX && line.beyond(nodes[j].c, a) > line.beyond(nd.c, a);
            let pos = (0..nodes.len()).position(later).unwrap_or(nodes.len() - 1).clamp(1, nodes.len() - 1);
            // a zone round the centre of a node beside its place, on its side (another piece of one passage): one
            // circle, the widest; two would have no tangent between
            let same = [pos - 1, pos].into_iter().find(|&j| dist(nodes[j].c, nd.c) < 1e-9 && nodes[j].s * nd.s > 0.0);
            if let Some(j) = same.filter(|&j| nd.s.abs() > nodes[j].s.abs()) {
                let x = &mut nodes[j];
                (x.s, x.tight, x.n, x.need, x.bare, x.neck) = (nd.s, nd.tight, nd.n, nd.need, nd.bare, nd.neck);
                spans[j] = (cand[i].2, cand[i].3);
                continue;
            }
            if same.is_some() || nodes.iter().any(|x| x.id == nd.id) {
                if pin.contains(&nd.id) {
                    lost.push(nd.id);
                } else {
                    pin.push(nd.id);
                }
                continue;
            }
            nodes.insert(pos, nd);
            ranks.insert(pos, a);
            spans.insert(pos, (cand[i].2, cand[i].3));
        }
        // zones on opposite sides that overlap even for the narrow wire (where it may narrow): the content did
        // not fit there (by the zones' own radii: the path shrinks such pairs to leave a gap)
        let (mut over, mut deficit) = (0usize, 0.0f64);
        let zone = |x: &Nd| nodes.iter().find(|n| n.id == x.id).copied().unwrap_or(*x);
        for w in kept.windows(2) {
            let (a, b) = (zone(&w[0]), zone(&w[1]));
            if a.s * b.s < 0.0 {
                let (ra, rb) = if a.neck || b.neck { (a.n, b.n) } else { (a.s.abs(), b.s.abs()) };
                let x = ra + rb - dist(a.c, b.c);
                if x > 1e-4 {
                    over += 1;
                    deficit = deficit.max(x);
                }
            }
        }
        if show {
            eprintln!("core {} l{l}: zones {} nodes {} rounds {rounds} over {over}", m.net_names[net], cand.len(), kept.len());
            eprintln!("  band {:.3?}", band.pts);
            for (nd, &a) in band.nodes.iter().zip(&corner_at) {
                eprintln!("  hair v{} {:.3?} s {:.4} {:?} zone {:?}", nd.v, nd.c, nd.s, m.kind.get(nd.v), zone_at(nd.v, a).map(|i| cand[i].0.s));
            }
            for nd in &kept {
                eprintln!("  node v{} {:.3?} s {:.3}", nd.v, nd.c, nd.s);
            }
        }
        // on to the end vertices through their copper, where the whole width of the wire stays in it (the end
        // is in its copper already: a stub into a thin part, a notched pad's centre, would stick out)
        if path.len() >= 2 {
            let out = |i: usize| sk.ends[bi][i].is_some_and(|t| sk.terms[t].out);
            let inside = |v: usize, a: Pt, b: Pt| (1..=10).all(|k| copper_depth(r, v, l, crate::geom::lerp(a, b, k as f64 / 10.0)) >= r.w_at(net, v) / 2.0 - 1e-9);
            if path[0] != p0 && (out(0) || inside(run.v0, p0, path[0])) {
                path.insert(0, p0);
                arcs.insert(0, None);
            }
            let k = path.len();
            if path[k - 1] != p1 && (out(1) || inside(run.v1, path[k - 1], p1)) {
                path.push(p1);
                arcs.push(None);
            }
        }
        dedup_path(&mut path, &mut arcs);
        if path.len() < 2 {
            path = vec![p0, p1];
            arcs = vec![None];
        }
        (Track { net, layer: l, width: r.width[net], pts: path, arcs }, over, deficit)
    };
    let res: Vec<_> = (0..sk.runs.len()).into_par_iter().map(build).collect();
    let mut st = InflateStats::default();
    let mut out = Vec::with_capacity(res.len());
    for (t, o, d) in res {
        st.squeezed += o.min(1);
        st.deficit = st.deficit.max(d);
        out.push(Some(t));
    }
    (tracks_from(r, out), st)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crossing_through_a_vertex_counts_once() {
        let (a, b) = ([0.0, 0.0], [2.0, 0.0]);
        // polyline through (1, 0): segments (1,-1)-(1,0) and (1,0)-(1,1)
        let n = [([1.0, -1.0], [1.0, 0.0]), ([1.0, 0.0], [1.0, 1.0])].iter().filter(|(c, d)| cross_t(a, b, *c, *d).is_some()).count();
        assert_eq!(n, 1);
        // touching at (1, 0) and turning back: zero
        let n = [([0.5, 1.0], [1.0, 0.0]), ([1.0, 0.0], [1.5, 1.0])].iter().filter(|(c, d)| cross_t(a, b, *c, *d).is_some()).count();
        assert_eq!(n, 0);
        // touching from the right side: the vertex counts as on the left, so twice (parity is kept)
        let n = [([0.5, -1.0], [1.0, 0.0]), ([1.0, 0.0], [1.5, -1.0])].iter().filter(|(c, d)| cross_t(a, b, *c, *d).is_some()).count();
        assert_eq!(n, 2);
    }

    #[test]
    fn crossing_parameter() {
        let t = cross_t([0.0, 0.0], [4.0, 0.0], [1.0, -1.0], [1.0, 1.0]).unwrap();
        assert!((t - 0.25).abs() < 1e-12);
    }

    #[test]
    fn grid_walk_covers_segment() {
        let mut v = Vec::new();
        cells([0.1, 0.1], [1.4, 0.6], |c| v.push(c));
        assert_eq!(v.first(), Some(&(0, 0)));
        assert_eq!(v.last(), Some(&(2, 1)));
        for w in v.windows(2) {
            assert_eq!((w[0].0 - w[1].0).abs() + (w[0].1 - w[1].1).abs(), 1);
        }
    }

    #[test]
    fn segments_crossing_at_a_corner_meet_in_a_cell() {
        // both diagonals through the corner (0.5, 0.5) of four cells
        let (mut u, mut v) = (Vec::new(), Vec::new());
        cells([0.2, 0.2], [0.8, 0.8], |c| u.push(c));
        cells([0.2, 0.8], [0.8, 0.2], |c| v.push(c));
        assert!(u.iter().any(|c| v.contains(c)));
        assert_eq!(u, vec![(0, 0), (1, 0), (0, 1), (1, 1)]);
    }
}

#[cfg(test)]
mod clip_tests {
    #[test]
    fn segment_between_two_coppers_is_kept() {
        // the parameter logic of clip_band on one segment: start copper exits at t=0.2, end copper enters at t=0.9
        let (a, b) = ([0.0, 0.0], [10.0, 0.0]);
        let sp = [2.0, 0.0];
        let ep = [9.0, 0.0];
        let t = |p: [f64; 2]| ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / 100.0;
        assert!(t(sp) < t(ep));
    }
}

#[cfg(test)]
mod grid_tests {
    #[test]
    fn corners_past_the_end_of_a_band_keep_their_order() {
        // the band ends at (0, 2) in its own pad and the wire goes on up: the corners of a pin beside it, above that
        // end, have one place along the band, its end, and follow one another as the wire comes to them
        let pl = [[0.0, 0.0], [0.0, 2.0], [0.0, 2.0]];
        let band = Along::new(&pl);
        let (low, high) = ([0.4, 2.1], [0.3, 2.2]);
        let at = |p| along_in(p, &band, 0.0, 2.0);
        assert_eq!((at(low), at(high)), (2.0, 2.0));
        assert!((band.beyond(low, 2.0) - 0.1).abs() < 1e-12 && (band.beyond(high, 2.0) - 0.2).abs() < 1e-12);
        // before the start the farther one comes first, between the ends the place tells
        assert!(band.beyond([0.3, -0.2], 0.0) < band.beyond([0.4, -0.1], 0.0));
        assert_eq!(band.beyond([0.3, 1.0], 1.0), 0.0);
    }

    #[test]
    fn a_wire_passes_nearest_at_one_point_whoever_looks() {
        // out past the origin on the left, back on the right: each side has its own nearest point, the same from
        // wherever on that side the wire is met
        let pl = [[-1.0, -3.0], [-1.0, 3.0], [2.0, 3.0], [2.0, -3.0]];
        for (x, q) in [([-1.0, -2.0], [-1.0, 0.0]), ([-1.0, 1.5], [-1.0, 0.0]), ([2.0, 2.0], [2.0, 0.0]), ([2.0, -1.0], [2.0, 0.0])] {
            assert!(dist(nearest_pass(&pl, [0.0, 0.0], x), q) < 1e-9);
        }
    }

    #[test]
    fn passages_of_a_returning_wire() {
        // out from the origin to (0, 3), back down past (-0.1, 0): the point (-0.05, 0.2) is passed twice
        let pl = [[0.0, 0.0], [0.0, 3.0], [-0.1, 3.0], [-0.1, -1.0]];
        let ps = passages([-0.05, 0.2], &pl);
        assert_eq!(ps.len(), 2, "{ps:?}");
        assert!(ps[0].lo == f64::NEG_INFINITY && ps[1].hi == f64::INFINITY);
        assert!(ps[0].hi > ps[0].along && ps[1].lo < ps[1].along && ps[0].hi == ps[1].lo);
        // a wire passing once: one passage owning it all
        let ps = passages([1.0, 1.0], &[[0.0, 0.0], [0.0, 3.0]]);
        assert_eq!(ps.len(), 1);
        assert!(ps[0].lo == f64::NEG_INFINITY && ps[0].hi == f64::INFINITY);
    }

    #[test]
    fn cut_along_an_edge() {
        assert!(runs_along([0.0, 0.0], [2.0, 0.0], [0.5, 0.0], [1.0, 0.0]));
        assert!(!runs_along([0.0, 0.0], [2.0, 0.0], [0.5, 0.1], [1.0, 0.1]));
        assert!(!runs_along([0.0, 0.0], [1.0, 0.0], [1.0, 0.0], [2.0, 0.0]));
    }

    #[test]
    fn distance_over_a_stretch_only() {
        const ALL: (f64, f64) = (f64::NEG_INFINITY, f64::INFINITY);
        let band = Along::new(&[[0.0, 0.0], [2.0, 0.0]]);
        let c = [0.0, 0.5];
        // the whole segment passes through c; over the stretch from 1 on it is 1 away
        assert!((part_dist(c, [0.0, 0.5], [2.0, 0.5], &band, 1.0, f64::INFINITY, ALL).0 - 1.0).abs() < 1e-6);
        assert!(part_dist(c, [0.0, 0.5], [2.0, 0.5], &band, f64::NEG_INFINITY, f64::INFINITY, ALL).0 < 1e-12);
        // a segment entirely before the stretch is not over it
        assert_eq!(part_dist(c, [0.0, 0.5], [0.5, 0.5], &band, 1.0, f64::INFINITY, ALL).0, f64::INFINITY);
    }

    #[test]
    fn path_past_a_feature_on_the_other_side() {
        // the band runs straight along y = 0; a feature at (1, 0.5) above it
        let band = [[0.0, 0.0], [2.0, 0.0]];
        let c = [1.0, 0.5];
        // a path bending down keeps the feature on the band's side: no change of homotopy
        assert!(!winds_round(c, &band, 2.0, 0.0, 2.0, &[[0.0, 0.0], [1.0, -0.5], [2.0, 0.0]]));
        // a path bending up over the feature passes it on the other side, however far from it
        assert!(winds_round(c, &band, 2.0, 0.0, 2.0, &[[0.0, 0.0], [1.0, 2.0], [2.0, 0.0]]));
        // a stretch that does not reach the feature's place sees nothing
        assert!(!winds_round(c, &band, 2.0, 0.0, 0.2, &[[0.0, 0.0], [0.2, 0.0]]));
    }

    use super::*;
    #[test]
    fn long_segment_cells_reach_the_end() {
        let (a, b) = ([125.346, 94.102], [126.821, 86.322]);
        let mut v = Vec::new();
        cells(a, b, |c| v.push(c));
        assert_eq!(v.last(), Some(&((b[0] / CELL).floor() as i64, (b[1] / CELL).floor() as i64)));
        let target = ((126.548f64 / CELL).floor() as i64, (87.76f64 / CELL).floor() as i64);
        assert!(v.contains(&target), "{v:?}");
    }
}

#[cfg(test)]
mod wall_tests {
    use super::*;
    use crate::geometry::disk_path_pin;

    fn nd(c: Pt, s: f64, id: usize) -> Nd {
        Nd { c, s, id, v: id, tight: false, n: s.abs(), need: [s.abs(); 2], neck: false, bare: false }
    }

    #[test]
    fn hull_depth() {
        // two unit disks 1 apart: the hull is the stadium; a segment 0.9 from their axis is 0.1 deep in it
        // midway, where neither disk reaches that far
        let (a, b) = ([0.0, 0.0], [1.0, 0.0]);
        let (d, t) = hull_pen(a, 1.0, b, 1.0, [-2.0, 0.9], [3.0, 0.9]);
        assert!((d - 0.1).abs() < 1e-9 && (0.0..=1.0).contains(&t));
        // radii 1 and 0.5: the depth runs linearly between them along a segment parallel to the axis
        let (d, t) = hull_pen(a, 1.0, b, 0.5, [-2.0, 0.9], [3.0, 0.9]);
        assert!((d - 0.1).abs() < 1e-9 && t < 1e-6);
        // clear of the hull: negative
        assert!(hull_pen(a, 1.0, b, 1.0, [-2.0, 1.5], [3.0, 1.5]).0 < 0.0);
    }

    /// A wire round the rounded corner of a pad (vertex disks A and B 0.15 apart), pressed at A by a disk X on
    /// its other side (a local board, 3 um short): the tangent from X to B dips into the notch between A and
    /// B. X, pinned, now goes where the path past A and B clears it by more than a band.
    #[test]
    fn notch_at_a_pressed_corner() {
        let (s, e) = (nd([116.762, 93.022], 0.0, 0), nd([115.75, 98.639], 0.0, 9));
        let a = nd([115.985, 97.385], 0.52, 1);
        let b = nd([115.926, 97.526], 0.52, 3);
        // X just touches A's disk where the path wraps it
        let xc = [117.265, 97.700];
        let x = nd(xc, -(dist(xc, a.c) - 0.52), 2);
        // depth in the hull of A and B as the path holds them
        let depth = |pts: &[Pt], kept: &[Nd]| {
            let ra = kept.iter().filter(|n| n.id & !DUP == 1).map(|n| n.s.abs()).fold(0.52, f64::min);
            pts.windows(2).map(|w| hull_pen(a.c, ra, b.c, 0.52, w[0], w[1]).0).fold(f64::NEG_INFINITY, f64::max)
        };
        // X pinned, as the construction pins a zone the path cut again: the path past A and B clears it by more
        // than a band (A holds it off), so X goes, and no kink on it dips into the notch
        let (pts, _, kept, _) = disk_path_pin(&[s, a, x, b, e], &[2]);
        assert!(!kept.iter().any(|n| n.id == 2));
        assert!(depth(&pts, &kept) <= EPS, "{}", depth(&pts, &kept));
        assert!(pts.windows(2).all(|w| crate::geometry::seg_dist(xc, w[0], w[1]) >= x.s.abs()));
        // A wrapped again after X (as the construction does where X stays): one wrap with A, X gone
        let (pts, _, kept, _) = disk_path_pin(&[s, a, x, Nd { id: 1 | DUP, ..a }, b, e], &[2]);
        // within the band EPS of the arcs
        assert!(depth(&pts, &kept) <= EPS, "{}", depth(&pts, &kept));
    }

    /// A wire through the 1.3 um gap between a via's zone A and a wide zone B on its other side (a local board):
    /// B, pinned, turned back a little; the tangent into B passed A 2.5 um inside, the kink on B going back.
    #[test]
    fn pinned_kink_beside_a_near_touching_node() {
        let (s, e) = (nd([110.0, 108.0], 0.0, 0), nd([114.7, 127.75], 0.0, 9));
        let p = nd([111.568, 111.921], -0.52, 1);
        let b = nd([115.7, 117.75], -2.261, 2);
        let a = nd([112.7, 118.75], 0.9, 3);
        let q = nd([115.7, 123.75], -2.001, 4);
        let (pts, _, _, _) = disk_path_pin(&[s, p, b, a, q, e], &[2]);
        for z in [a, b] {
            let d = pts.windows(2).map(|w| crate::geometry::seg_dist(z.c, w[0], w[1])).fold(f64::INFINITY, f64::min);
            assert!(d >= z.s.abs() - EPS, "{:?}: {}", z.c, d);
        }
    }

    /// A wire that leaves its pad, turns round a corner and comes back past the pad (GND, lily58-pro-v2): the centre
    /// of the pad, cut off the band, is nearest to the way back; the corner after it is still at the start.
    #[test]
    fn a_wire_back_past_its_own_pad_keeps_its_corners_in_order() {
        let nd = |c: Pt, s: f64, v: usize| Nd { c, s, id: v, v, tight: false, n: s.abs(), need: [s.abs(); 2], neck: false, bare: false };
        // starts 1 off the centre (0, 0), out to x = -3, back along y = -0.5
        let pl = [[-1.0, 0.0], [-3.0, 0.0], [-3.0, -0.5], [3.0, -0.5]];
        let at = corner_places(&[nd([0.0, 0.0], 0.0, usize::MAX), nd([-3.0, 0.0], 1e-3, 1), nd([-3.0, -0.5], 1e-3, 2)], &Along::new(&pl));
        assert!((at[1] - 2.0).abs() < 1e-9 && (at[2] - 2.5).abs() < 1e-9, "{at:?}");
    }

    /// Two circles on one side of the path, one nearly in the other, in the wrong order (a pin of a row between the
    /// zones of the pins beside it, tinytapeout-demo): the path goes past both and does not loop round them.
    #[test]
    fn nearly_nested_circles_do_not_loop_the_path() {
        let nd = |c: Pt, s: f64, id: usize| Nd { c, s, id, v: id, tight: false, n: s.abs(), need: [s.abs(); 2], neck: false, bare: false };
        let (s, e) = (nd([85.996, 116.205], 0.0, 0), nd([87.875, 117.862], 0.0, 9));
        let (a, b, c) = (nd([86.405, 115.042], -1.1983, 1), nd([86.347, 115.1], -1.143, 2), nd([86.363, 116.5], 0.28, 3));
        let len = |ns: &[Nd]| disk_path_pin(ns, &[]).0.windows(2).map(|w| dist(w[0], w[1])).sum::<f64>();
        let one = len(&[s, b, c, e]);
        let both = len(&[s, a, b, c, e]);
        assert!(both < one + 0.05, "{both} over {one}");
    }

    /// Two circles of a row's pins, one inside the other as shrunk against the pin across: the path into the inner
    /// one, pinned, went half round it, through the next pin (shorts on tinytapeout).
    #[test]
    fn a_pinned_circle_inside_the_next_is_left_out() {
        let nd = |c: Pt, s: f64, id: usize| Nd { c, s, id, v: id, tight: false, n: s.abs(), need: [s.abs(); 2], neck: false, bare: false };
        let ns = [nd([85.996, 115.805], 0.0, 0), nd([86.405, 114.642], -1.233, 1), nd([86.347, 114.7], -1.122, 2), nd([86.363, 116.5], 0.677, 3), nd([87.85, 116.891], 0.0, 9)];
        let len = disk_path_pin(&ns, &[1, 2, 3]).0.windows(2).map(|w| dist(w[0], w[1])).sum::<f64>();
        assert!(len < dist(ns[0].c, ns[4].c) + 0.3, "{len}");
    }
}
