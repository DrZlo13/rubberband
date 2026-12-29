// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Pour model: where zone copper ends up and whether thermal reliefs get enough spokes, by polygons, as
//! KiCad 10's zone filler (`ZONE_FILLER::fillCopperZone`, with its iterative refill) and its DRC
//! (`DRC_TEST_PROVIDER_ZONE_CONNECTIONS`) do it:
//!
//! - the zone's outline within the board (edge clearance) and the net's pours that overlap it, less its
//!   thermal pads grown by their thermal gap (a pad's connection, gap and spoke width are its own, a rule's,
//!   its footprint's or the zone's: `Zone::pad`);
//! - spokes from each thermal pad's centre to its bounding box grown by the gap and half the minimum width,
//!   at the pad's spoke angle, kept where their end lands in the pour (less clearances, pruned to the
//!   minimum width) or in another spoke that lands in this one;
//! - less the clearances (foreign copper, holes, keepouts barring pours, the net's pads connected with
//!   none), pruned to the minimum width (shrunk and grown by half of it, pieces under it dropped), within
//!   the outline, less the thermal pads' holes;
//! - less the pours of other nets filled before this one (higher priority, or equal and a greater uuid),
//!   pruned again; less the outlines of the net's pours of higher priority;
//! - pieces no copper of the net reaches (pads, vias, track segments, pieces of the net's pours filled
//!   before it that touch it) dropped by the zone's island mode, unless none on any of its layers is
//!   reached; a piece one item alone reaches is a single-connection island.
//!
//! Clearance holes are cut as KiCad cuts them, arcs by chords outside, and the pruning grows back by
//! chords inside: at a spoke's tip the counts turn on micrometres.
//!
//! A pad's spokes are the crossings of the pour's outlines with the pad grown by half the gap; one into a
//! single-connection island does not count, a track (on any layer) from inside that outline into the pour
//! does, as does a via there; the board's `min_spokes` is the need.

use crate::fm::Portable;
use crate::board::{Board, Pt, Zone};
use crate::geom::*;
use crate::rules;
use geo::algorithm::buffer::{BufferStyle, LineCap, LineJoin};
use geo::algorithm::orient::{Direction, Orient};
use geo::{Area, BooleanOps, Buffer, Contains, Coord, Distance, Euclidean, LineString, MultiPolygon, Point, Polygon, Relate};
use std::collections::HashMap;
use std::sync::{Arc, Mutex};

/// KiCad's slack on the minimum width (features of exactly that width survive).
const EPS: f64 = 0.001;
/// Items of `Pour::reach` past this are pieces of the net's other pours.
const POUR_ITEM: usize = usize::MAX / 2;
/// KiCad's maximum error of arcs (5 um by default), added to the spokes' reach.
const MAX_ERROR: f64 = 0.005;
/// Join and cap angle of arcs in grown shapes (radians; the sagitta is under 1 um at 0.2 mm).
const ARC: f64 = 0.2;
/// KiCad's margin on every clearance hole (ADVANCED_CFG ExtraClearance, 0.5 um).
const EXTRA: f64 = 0.0005;
/// Copper this far beyond a zone's outline cannot reach into it (above any clearance on the boards).
const NEAR: f64 = 2.0;

/// Copper that blocks or helps the pour: (net, layer, width, points) for tracks, and vias (net, centre, diameter and drill).
pub struct Copper<'a> {
    pub wires: Vec<(&'a str, &'a str, f64, Vec<Pt>)>,
    pub vias: Vec<(&'a str, Pt, (f64, f64))>,
}

impl<'a> Copper<'a> {
    pub fn from_board(b: &'a Board) -> Copper<'a> {
        Copper {
            wires: b.tracks.iter().map(|t| (t.net.as_str(), t.layer.as_str(), t.width, vec![t.start, t.end])).collect(),
            vias: b.vias.iter().map(|v| (v.net.as_str(), v.pos, (v.diameter, v.drill))).collect(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct Starved {
    /// the pad (in `Board::pads`) and the zone (in `Board::zones`)
    pub pad: usize,
    pub zone: usize,
    /// outlines of the pieces of pour its spokes run into that nothing else of the net reaches
    pub islands: Vec<Vec<Pt>>,
    pub reference: String,
    pub num: String,
    pub layer: String,
    pub spokes: usize,
    /// axes of its spokes that do not reach the pour (from the pad's centre on past the spoke's end)
    pub blocked: Vec<[Pt; 2]>,
    /// those that do, from the pad's centre to the spoke's end in the pour as filled, with the spoke's width
    pub landed: Vec<([Pt; 2], f64)>,
}

#[derive(Debug)]
pub struct PourReport {
    pub starved: Vec<Starved>,
}

fn ls(r: &[Pt]) -> LineString<f64> {
    r.iter().map(|p| Coord { x: p[0], y: p[1] }).collect()
}

/// Outer ring counterclockwise, holes clockwise: the boolean operations read the winding.
fn poly(p: &[Vec<Pt>]) -> Polygon<f64> {
    Polygon::new(ls(&p[0]), p[1..].iter().map(|r| ls(r)).collect()).orient(Direction::Default)
}

fn ring(p: &Polygon<f64>) -> Vec<Pt> {
    p.exterior().coords().map(|c| [c.x, c.y]).collect()
}

fn grow(m: &MultiPolygon<f64>, d: f64) -> MultiPolygon<f64> {
    if d == 0.0 { m.clone() } else { m.buffer_with_style(BufferStyle::new(d).line_join(LineJoin::Round(ARC))) }
}

/// Shrunk as KiCad's filler shrinks a pour (corners chamfered).
fn shrink(m: &MultiPolygon<f64>, d: f64) -> MultiPolygon<f64> {
    m.buffer_with_style(BufferStyle::new(-d).line_join(LineJoin::Bevel))
}

/// A clearance of `d` as KiCad cuts it (ERROR_OUTSIDE): arcs by chords outside them, with its extra margin.
fn out(d: f64) -> f64 {
    (d + EXTRA) / (ARC / 2.0).pcos()
}

fn disk(c: Pt, r: f64) -> MultiPolygon<f64> {
    Point::new(c[0], c[1]).buffer_with_style(BufferStyle::new(r).line_cap(LineCap::Round(ARC)))
}

fn capsule(pts: &[Pt], r: f64) -> MultiPolygon<f64> {
    if pts.windows(2).all(|s| dist(s[0], s[1]) < 1e-9) {
        return disk(pts[0], r);
    }
    ls(pts).buffer_with_style(BufferStyle::new(r).line_cap(LineCap::Round(ARC)).line_join(LineJoin::Round(ARC)))
}

/// KiCad's minimum width: shrunk by half of it (corners chamfered), pieces then smaller than it on both axes
/// dropped, grown back (round).
fn prune(m: &MultiPolygon<f64>, width: f64) -> MultiPolygon<f64> {
    let half = width / 2.0 - EPS;
    if half <= EPS {
        return m.clone();
    }
    let shrunk = MultiPolygon(
        shrink(m, half)
            .0
            .into_iter()
            .filter(|p| {
                let x = bbox(&ring(p));
                (x[2] - x[0]).max(x[3] - x[1]) >= width
            })
            .collect(),
    );
    // grown round by chords inside the arcs, KiCad's maximum error off them
    let step = 2.0 * (1.0 - MAX_ERROR / half).max(-1.0).pacos();
    shrunk.buffer_with_style(BufferStyle::new(half).line_join(LineJoin::Round(step)))
}

fn union_all(ps: Vec<MultiPolygon<f64>>) -> MultiPolygon<f64> {
    let polys: Vec<Polygon<f64>> = ps.into_iter().flat_map(|m| m.0).collect();
    if polys.is_empty() {
        return MultiPolygon(vec![]);
    }
    geo::unary_union(&polys)
}

/// KiCad's RotatePoint: by `deg` counterclockwise on screen (y down).
fn rot(p: Pt, deg: f64) -> Pt {
    let (s, c) = deg.to_radians().psin_cos();
    [p[0] * c + p[1] * s, -p[0] * s + p[1] * c]
}

/// Points where two closed rings cross.
fn crossings(a: &[Pt], b: &[Pt]) -> usize {
    let bb = bbox(b);
    let mut out: Vec<Pt> = Vec::new();
    for i in 0..a.len() {
        let (p, q) = (a[i], a[(i + 1) % a.len()]);
        if p[0].max(q[0]) < bb[0] || p[0].min(q[0]) > bb[2] || p[1].max(q[1]) < bb[1] || p[1].min(q[1]) > bb[3] {
            continue;
        }
        for j in 0..b.len() {
            let (r, s) = (b[j], b[(j + 1) % b.len()]);
            let d = (q[0] - p[0]) * (s[1] - r[1]) - (q[1] - p[1]) * (s[0] - r[0]);
            if d.abs() < 1e-18 {
                continue;
            }
            let t = ((r[0] - p[0]) * (s[1] - r[1]) - (r[1] - p[1]) * (s[0] - r[0])) / d;
            let u = ((r[0] - p[0]) * (q[1] - p[1]) - (r[1] - p[1]) * (q[0] - p[0])) / d;
            if (0.0..1.0).contains(&t) && (0.0..1.0).contains(&u) {
                let x = [p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])];
                if !out.iter().any(|o| dist(*o, x) < 1e-6) {
                    out.push(x);
                }
            }
        }
    }
    out.len()
}

/// A zone's pour on a layer and what the DRC needs of it.
struct Pour {
    fill: MultiPolygon<f64>,
    /// pads with a thermal relief to it
    thermal: Vec<usize>,
    /// spokes whose end does not land in the pour: (pad, axis from the pad's centre to past the end)
    blocked: Vec<(usize, [Pt; 2])>,
    /// spokes that land: (pad, axis, width)
    landed: Vec<(usize, [Pt; 2], f64)>,
    /// per piece of the fill: the items of the net whose anchors are on it
    reach: Vec<Vec<usize>>,
}

/// Pours of one board filled before, by what each is filled from (`Ctx::raw_key`): the same zone and layer
/// with the same copper near it and the same pours filled before it is the same pour. A pour is known by a
/// number never given twice. And the wires' clearance holes cut before, by the wire's points and the
/// clearance, and the pours above others grown by a clearance: a pour whose copper changed somewhere cuts
/// again only round what changed. What a check did not use goes after it (`check`).
#[derive(Default)]
pub struct Fills(Mutex<FillsIn>);

#[derive(Default)]
struct FillsIn {
    /// the check under way
    check: u64,
    pours: Kept<Vec<u64>, (u64, Arc<Pour>)>,
    next: u64,
    /// the box of each zone's outline within the board (`None`: no outline there)
    boxes: HashMap<usize, Option<[f64; 4]>>,
    capsules: Kept<Vec<u64>, MultiPolygon<f64>>,
    /// (the pour's number, whether its zone is isolated, the clearance)
    grown: Kept<(u64, bool, u64), MultiPolygon<f64>>,
}

/// Values with the last check that used each.
struct Kept<K, V>(HashMap<K, (V, u64)>);

impl<K, V> Default for Kept<K, V> {
    fn default() -> Self {
        Kept(HashMap::new())
    }
}

impl<K: std::hash::Hash + Eq, V: Clone> Kept<K, V> {
    fn get(&mut self, k: &K, check: u64) -> Option<V> {
        self.0.get_mut(k).map(|x| {
            x.1 = check;
            x.0.clone()
        })
    }
    fn put(&mut self, k: K, v: V, check: u64) {
        self.0.insert(k, (v, check));
    }
    fn keep(&mut self, check: u64) {
        self.0.retain(|_, x| x.1 == check);
    }
}

fn put_str(k: &mut Vec<u64>, s: &str) {
    k.push(s.len() as u64);
    k.extend(s.bytes().map(u64::from));
}

struct Ctx<'a> {
    b: &'a Board,
    cu: &'a Copper<'a>,
    clr: rules::Clr,
    board: MultiPolygon<f64>,
    fills: &'a Fills,
    raw: HashMap<(usize, usize), (u64, Arc<Pour>)>,
    settled: HashMap<(usize, usize), Arc<Pour>>,
}

impl Ctx<'_> {
    /// The pour of zone `oi` above another on layer `li` (`settled`), grown by `by`, once for the same pour.
    fn grown(&mut self, oi: usize, li: usize, by: f64) -> MultiPolygon<f64> {
        let key = (self.raw_id(oi, li).0, self.isolated(oi), by.to_bits());
        let mut f = self.fills.0.lock().unwrap();
        let check = f.check;
        if let Some(g) = f.grown.get(&key, check) {
            return g;
        }
        drop(f);
        let g = grow(&self.settled(oi, li).fill, by);
        self.fills.0.lock().unwrap().grown.put(key, g.clone(), check);
        g
    }

    /// `capsule`, cut once for the same points and radius.
    fn capsule(&self, pts: &[Pt], r: f64) -> MultiPolygon<f64> {
        let mut key: Vec<u64> = pts.iter().flat_map(|p| [p[0].to_bits(), p[1].to_bits()]).collect();
        key.push(r.to_bits());
        let mut f = self.fills.0.lock().unwrap();
        let check = f.check;
        if let Some(c) = f.capsules.get(&key, check) {
            return c;
        }
        drop(f);
        let c = capsule(pts, r);
        self.fills.0.lock().unwrap().capsules.put(key, c.clone(), check);
        c
    }

    /// The zone's outline within the board.
    fn outline(&self, zi: usize) -> MultiPolygon<f64> {
        MultiPolygon(self.b.zones[zi].poly.iter().map(|p| poly(p)).collect()).intersection(&self.board)
    }

    /// What `pour` fills the zone on the layer from, but the board: the copper near the zone's outline (with
    /// where it is in `Copper`, which numbers the items of `Pour::reach`) and the pours of the zones above it it
    /// reads (`settled`: theirs on the layer, and whether any of theirs is reached).
    fn raw_key(&mut self, zi: usize, li: usize) -> Vec<u64> {
        let b = self.b;
        let z = &b.zones[zi];
        let ln = b.layers[li].name.as_str();
        let cu = self.cu;
        let mut k = vec![zi as u64, li as u64, cu.vias.len() as u64];
        let known = self.fills.0.lock().unwrap().boxes.get(&zi).copied();
        let obb = known.unwrap_or_else(|| {
            let r: Vec<Pt> = self.outline(zi).0.iter().flat_map(ring).collect();
            let x = (!r.is_empty()).then(|| bbox(&r));
            self.fills.0.lock().unwrap().boxes.insert(zi, x);
            x
        });
        if let Some(obb) = obb {
            let near = |r: &[Pt], m: f64| {
                let x = bbox(r);
                x[0] - m <= obb[2] && x[2] + m >= obb[0] && x[1] - m <= obb[3] && x[3] + m >= obb[1]
            };
            for (t, (net, l, w, pts)) in cu.wires.iter().enumerate() {
                if *l == ln && near(pts, NEAR + w) {
                    k.push(t as u64);
                    put_str(&mut k, net);
                    k.push(w.to_bits());
                    k.push(pts.len() as u64);
                    k.extend(pts.iter().flat_map(|p| [p[0].to_bits(), p[1].to_bits()]));
                }
            }
            for (v, (net, pos, (d, h))) in cu.vias.iter().enumerate() {
                if near(&[*pos], NEAR + d) {
                    k.push(v as u64);
                    put_str(&mut k, net);
                    k.extend([pos[0].to_bits(), pos[1].to_bits(), d.to_bits(), h.to_bits()]);
                }
            }
        }
        let on = |o: &Zone| o.layers.iter().any(|l| l == ln);
        for (oi, o) in b.zones.iter().enumerate() {
            if o.above(z) && on(o) && (o.net == z.net || !o.net.is_empty()) {
                let id = self.raw_id(oi, li).0;
                k.extend([oi as u64, id, self.isolated(oi) as u64]);
            }
        }
        k
    }

    /// The zone's layers in `Board::layers`.
    fn layers(&self, zi: usize) -> Vec<usize> {
        let b = self.b;
        b.zones[zi].layers.iter().filter_map(|ln| b.layers.iter().position(|l| &l.name == ln)).collect()
    }

    fn raw_id(&mut self, zi: usize, li: usize) -> (u64, Arc<Pour>) {
        if let Some(p) = self.raw.get(&(zi, li)) {
            return p.clone();
        }
        let key = self.raw_key(zi, li);
        let mut f = self.fills.0.lock().unwrap();
        let check = f.check;
        let known = f.pours.get(&key, check);
        drop(f);
        let p = known.unwrap_or_else(|| {
            let p = Arc::new(self.pour(zi, li));
            let mut f = self.fills.0.lock().unwrap();
            let id = f.next;
            f.next += 1;
            f.pours.put(key, (id, p.clone()), check);
            (id, p)
        });
        self.raw.insert((zi, li), p.clone());
        p
    }

    fn pour(&mut self, zi: usize, li: usize) -> Pour {
        let b = self.b;
        let z: &Zone = &b.zones[zi];
        let ln = b.layers[li].name.as_str();
        // the outline within the board; the pour starts with the net's other pours on the layer that overlap it
        // (KiCad's smoothed outline: no notches where they meet), trimmed to the outline at the end
        let zpoly = |o: &Zone| MultiPolygon(o.poly.iter().map(|p| poly(p)).collect());
        let outline = self.outline(zi);
        let obb = {
            let r: Vec<Pt> = outline.0.iter().flat_map(ring).collect();
            if r.is_empty() {
                return Pour { fill: MultiPolygon(vec![]), thermal: vec![], blocked: vec![], landed: vec![], reach: vec![] };
            }
            bbox(&r)
        };
        let on = |o: &Zone| o.layers.iter().any(|l| l == ln);
        let mut smoothed = outline.clone();
        for o in b.zones.iter().filter(|o| !std::ptr::eq(*o, z) && o.net == z.net && on(o)) {
            let op = zpoly(o);
            if !op.intersection(&outline).0.is_empty() {
                smoothed = smoothed.union(&op.intersection(&self.board));
            }
        }
        let near = |r: &[Pt], m: f64| {
            let x = bbox(r);
            x[0] - m <= obb[2] && x[2] + m >= obb[0] && x[1] - m <= obb[3] && x[3] + m >= obb[1]
        };
        let pad_mp = |pi: usize| MultiPolygon(b.pads[pi].shapes[ln].iter().map(|p| poly(p)).collect());
        // thermal pads: of the net, flashed here, touching the pour
        let thermal: Vec<usize> = (0..b.pads.len())
            .filter(|&pi| {
                let p = &b.pads[pi];
                let c = z.pad(pi).0;
                !p.graphic
                    && p.net == z.net
                    && (c == 1 || (c == 3 && p.drill > 0.0))
                    && p.shapes.get(ln).is_some_and(|s| near(&s[0][0], 0.0))
                    && !pad_mp(pi).intersection(&smoothed).0.is_empty()
            })
            .collect();
        let mut fill = smoothed.difference(&union_all(thermal.iter().map(|&pi| grow(&pad_mp(pi), z.pad(pi).1)).collect()));

        // clearance holes: foreign copper, holes, keepouts
        let mut holes: Vec<MultiPolygon<f64>> = Vec::new();
        for (pi, p) in b.pads.iter().enumerate() {
            // the net's pads connected to it with none are cleared as others' are, by the zone's clearance
            let own = p.net == z.net && !z.net.is_empty();
            if own && z.pad(pi).0 != 0 {
                continue;
            }
            if let Some(s) = p.shapes.get(ln) {
                if near(&s[0][0], NEAR) {
                    let c = if own { z.clearance } else { self.clr.zone_pad(li, zi, pi) };
                    holes.push(grow(&MultiPolygon(s.iter().map(|q| poly(q)).collect()), out(c)));
                }
            }
            if p.drill > 0.0 && near(&[p.pos], NEAR + p.drill) {
                let gap = self.clr.zone_pad(li, zi, pi).max(b.rules.hole_clearance);
                holes.push(disk(p.pos, out(p.drill / 2.0 + gap)));
            }
        }
        for (net, l, w, pts) in &self.cu.wires {
            if *l == ln && *net != z.net && near(pts, NEAR + w) {
                holes.push(self.capsule(pts, out(w / 2.0 + self.clr.zone(li, zi, rules::It::Track, self.clr.net(net)))));
            }
        }
        for (net, pos, (d, h)) in &self.cu.vias {
            if *net != z.net && near(&[*pos], NEAR + d) {
                let c = self.clr.zone(li, zi, rules::It::Via, self.clr.net(net));
                holes.push(disk(*pos, out((d / 2.0 + c).max(h / 2.0 + b.rules.hole_clearance))));
            }
        }
        for k in b.keepout_areas().iter().filter(|k| k.no_pour && k.layers.iter().any(|l| l == ln)) {
            holes.push(MultiPolygon(k.poly.iter().map(|p| poly(p)).collect()));
        }
        let mut holes = union_all(holes);
        // the pours of other nets filled before this one, with the larger clearance of the two
        let mut zones: Vec<MultiPolygon<f64>> = Vec::new();
        for (oi, o) in b.zones.iter().enumerate() {
            if !o.net.is_empty() && o.net != z.net && o.above(z) && on(o) {
                if !self.settled(oi, li).fill.0.is_empty() {
                    zones.push(self.grown(oi, li, out(z.clearance.max(o.clearance))));
                }
            }
        }
        let zones = union_all(zones);

        // spokes, kept where their end lands in the pour (pruned to the minimum width) or in another spoke
        let half = z.min_thickness / 2.0 - EPS;
        let test = {
            let t = fill.difference(&holes).difference(&zones);
            if half > EPS { grow(&shrink(&t, half), half) } else { t }
        };
        // (spoke, its end, pad, axis, width)
        let mut spokes: Vec<(Polygon<f64>, Pt, usize, [Pt; 2], f64)> = Vec::new();
        for &pi in &thermal {
            let p = &b.pads[pi];
            // the pad's box unrotated, round its own centre
            let local: Vec<Pt> = p.shapes[ln][0][0].iter().map(|&q| rot([q[0] - p.pos[0], q[1] - p.pos[1]], -p.orientation)).collect();
            let bb = bbox(&local);
            let c = [(bb[0] + bb[2]) / 2.0, (bb[1] + bb[3]) / 2.0];
            let (sx, sy) = (bb[2] - bb[0], bb[3] - bb[1]);
            let (_, gap, spoke) = z.pad(pi);
            let w = spoke.min(sx.min(sy));
            if w < z.min_thickness {
                continue;
            }
            let r0 = local.iter().map(|q| dist(*q, c)).fold(0.0, f64::max);
            let circular = local.len() > 8 && local.iter().all(|q| (dist(*q, c) - r0).abs() < 0.01 * r0);
            let by = gap + MAX_ERROR + z.min_thickness / 2.0;
            let (hx, hy) = (sx / 2.0 + by, sy / 2.0 + by);
            // a circle's spokes are built square and turned: its box overshoots at 45 degrees
            let (build, turn) = if circular { (0.0, p.spoke_angle) } else { (p.spoke_angle, 0.0) };
            for k in 0..4 {
                let a = (build + 90.0 * k as f64).to_radians();
                let (dx, dy) = (a.pcos(), a.psin());
                let (end, side) = if dx.abs() < 1e-9 {
                    ([0.0, dy.signum() * hy], [w / 2.0, 0.0])
                } else if dy.abs() < 1e-9 {
                    ([dx.signum() * hx, 0.0], [0.0, w / 2.0])
                } else {
                    let (ex, ey) = (hx / dx.abs(), hy / dy.abs());
                    let side = if ex < ey { [0.0, w / 2.0 / dx.abs()] } else { [w / 2.0 / dy.abs(), 0.0] };
                    let t = ex.min(ey);
                    ([dx * t, dy * t], side)
                };
                let pts: Vec<Pt> = [side, [-side[0], -side[1]], [end[0] - side[0], end[1] - side[1]], end, [end[0] + side[0], end[1] + side[1]]]
                    .iter()
                    .map(|&q| {
                        let q = rot(rot(q, turn), p.orientation);
                        let o = rot(c, p.orientation);
                        [p.pos[0] + o[0] + q[0], p.pos[1] + o[1] + q[1]]
                    })
                    .collect();
                // counterclockwise, as the boolean operations take an outer ring; the axis on to where the end
                // needs pour of the minimum width
                let o = rot(c, p.orientation);
                let from = [p.pos[0] + o[0], p.pos[1] + o[1]];
                let d = dist(from, pts[3]).max(1e-9);
                let to = [pts[3][0] + (pts[3][0] - from[0]) / d * z.min_thickness, pts[3][1] + (pts[3][1] - from[1]) / d * z.min_thickness];
                spokes.push((Polygon::new(ls(&pts), vec![]).orient(Direction::Default), pts[3], pi, [from, to], w));
            }
        }
        let lands: Vec<bool> = spokes
            .iter()
            .enumerate()
            .map(|(i, (s, e, ..))| {
                test.contains(&Point::new(e[0], e[1]))
                    || spokes.iter().enumerate().any(|(j, (o, oe, ..))| j != i && o.contains(&Point::new(e[0], e[1])) && s.contains(&Point::new(oe[0], oe[1])))
            })
            .collect();
        let kept: Vec<Polygon<f64>> = spokes.iter().zip(&lands).filter(|(_, k)| **k).map(|((s, ..), _)| s.clone()).collect();
        let blocked: Vec<(usize, [Pt; 2])> = spokes.iter().zip(&lands).filter(|(_, k)| !**k).map(|((_, _, pi, ax, _), _)| (*pi, *ax)).collect();
        let landed: Vec<(usize, [Pt; 2], f64)> = spokes.iter().zip(&lands).filter(|(_, k)| **k).map(|((_, e, pi, ax, w), _)| (*pi, [ax[0], *e], *w)).collect();
        if !kept.is_empty() {
            fill = fill.union(&geo::unary_union(&kept));
        }
        let fill = prune(&fill.difference(&holes), z.min_thickness);
        // the thermal pads' holes, the outline
        for &pi in thermal.iter().filter(|&&pi| b.pads[pi].drill > 0.0) {
            holes = holes.union(&disk(b.pads[pi].pos, out(b.pads[pi].drill / 2.0) - EXTRA));
        }
        let mut fill = fill.intersection(&outline).difference(&holes);
        // less the other nets' pours, pruned again (the net's pours beyond the outline keep it from notching
        // where they meet)
        if !zones.0.is_empty() {
            let apron = smoothed.difference(&outline).difference(&holes).difference(&zones);
            let cut = fill.difference(&zones);
            fill = prune(&cut.union(&grow(&apron, EPS)), z.min_thickness).intersection(&cut);
        }
        // the net's pours of higher priority have their own outlines
        for o in b.zones.iter().filter(|o| o.net == z.net && o.priority > z.priority && on(o)) {
            fill = fill.difference(&zpoly(o));
        }

        // islands: pieces by the items of the net on them, as KiCad's connectivity takes them: pads and vias by
        // their copper, track segments too (each one an item)
        let np = b.pads.len();
        let nv = self.cu.vias.len();
        let mut shapes: Vec<(MultiPolygon<f64>, [f64; 4], usize)> = Vec::new();
        for (pi, p) in b.pads.iter().enumerate() {
            if p.net == z.net && p.shapes.get(ln).is_some_and(|s| near(&s[0][0], 0.0)) {
                shapes.push((pad_mp(pi), bbox(&p.shapes[ln][0][0]), pi));
            }
        }
        for (v, (net, pos, (d, _))) in self.cu.vias.iter().enumerate() {
            if *net == z.net && near(&[*pos], *d) {
                shapes.push((disk(*pos, d / 2.0), [pos[0] - d / 2.0, pos[1] - d / 2.0, pos[0] + d / 2.0, pos[1] + d / 2.0], np + v));
            }
        }
        for (t, (net, l, w, pts)) in self.cu.wires.iter().enumerate() {
            if *net == z.net && *l == ln && near(pts, *w) {
                for s in 0..pts.len() - 1 {
                    // KiCad's tracks are segments: each one an item
                    let seg = [pts[s], pts[s + 1]];
                    let x = bbox(&seg);
                    shapes.push((self.capsule(&seg, w / 2.0), [x[0] - w, x[1] - w, x[2] + w, x[3] + w], np + nv + 1_000_000 * t + s));
                }
            }
        }
        // the pieces of the net's pours filled before this one, touching (KiCad connects zone pieces of a net where
        // a vertex of one lies in the other, edge included); later ones are left out, which keeps the recursion
        // going up the fill order
        let mut pours: Vec<(Polygon<f64>, [f64; 4], usize)> = Vec::new();
        for (oi, o) in b.zones.iter().enumerate() {
            if o.net == z.net && o.above(z) && on(o) {
                let of = self.settled(oi, li);
                for (k, pc) in of.fill.0.iter().enumerate() {
                    let x = bbox(&ring(pc));
                    if near(&[[x[0], x[1]], [x[2], x[3]]], 0.0) {
                        pours.push((pc.clone(), x, POUR_ITEM + 100_000 * oi + k));
                    }
                }
            }
        }
        let reach: Vec<Vec<usize>> = fill
            .0
            .iter()
            .map(|pc| {
                let x = bbox(&ring(pc));
                let over = |y: &[f64; 4]| y[0] <= x[2] + 1e-4 && y[2] >= x[0] - 1e-4 && y[1] <= x[3] + 1e-4 && y[3] >= x[1] - 1e-4;
                // an item is on the piece where their interiors meet; the piece's edges indexed once, as a big
                // piece (a ground plane with thousands of holes) against each item by a boolean operation costs
                // the whole piece every time
                let prep = geo::PreparedGeometry::from(pc);
                let inner = |m: &MultiPolygon<f64>| prep.relate(m).get(geo::coordinate_position::CoordPos::Inside, geo::coordinate_position::CoordPos::Inside) != geo::dimensions::Dimensions::Empty;
                let mut r: Vec<usize> = shapes.iter().filter(|(m, y, _)| over(y) && inner(m)).map(|x| x.2).collect();
                r.extend(pours.iter().filter(|(o, y, _)| over(y) && Euclidean.distance(o, pc) < 1e-4).map(|x| x.2));
                r.sort_unstable();
                r.dedup();
                r
            })
            .collect();
        Pour { fill, thermal, blocked, landed, reach }
    }

    /// Whether no piece of the zone's pours on any of its layers is reached.
    fn isolated(&mut self, zi: usize) -> bool {
        self.layers(zi).into_iter().all(|l| self.raw(zi, l).reach.iter().all(|r| r.is_empty()))
    }

    /// The pour as filled, before islands go.
    fn raw(&mut self, zi: usize, li: usize) -> Arc<Pour> {
        self.raw_id(zi, li).1
    }

    /// The pour less its islands (pieces no copper of the net reaches) by the zone's mode, unless no piece on
    /// any of its layers is reached.
    fn settled(&mut self, zi: usize, li: usize) -> Arc<Pour> {
        if let Some(p) = self.settled.get(&(zi, li)) {
            return p.clone();
        }
        let b = self.b;
        let z = &b.zones[zi];
        let raw = self.raw(zi, li);
        let p = if self.isolated(zi) || z.islands == 1 {
            raw
        } else {
            let keep = |pc: &Polygon<f64>, r: &Vec<usize>| {
                !r.is_empty() || (z.islands == 2 && Polygon::new(pc.exterior().clone(), vec![]).unsigned_area() >= z.min_island_area)
            };
            let (fill, reach): (Vec<Polygon<f64>>, Vec<Vec<usize>>) =
                raw.fill.0.iter().zip(&raw.reach).filter(|(pc, r)| keep(pc, r)).map(|(pc, r)| (pc.clone(), r.clone())).unzip();
            Arc::new(Pour { fill: MultiPolygon(fill), thermal: raw.thermal.clone(), blocked: raw.blocked.clone(), landed: raw.landed.clone(), reach })
        };
        self.settled.insert((zi, li), p.clone());
        p
    }

    /// KiCad's count (DRC_TEST_PROVIDER_ZONE_CONNECTIONS::testZoneLayer).
    fn starved(&mut self, zi: usize, li: usize) -> Vec<Starved> {
        let b = self.b;
        let z = &b.zones[zi];
        let ln = b.layers[li].name.as_str();
        if b.rules.min_spokes == 0 {
            return Vec::new();
        }
        let pr = self.settled(zi, li);
        // KiCad's outlines are fractured (holes joined to the outer ring): all the rings of a piece count
        let rings: Vec<(Vec<Vec<Pt>>, [f64; 4])> = pr
            .fill
            .0
            .iter()
            .map(|pc| {
                let r = ring(pc);
                let x = bbox(&r);
                (std::iter::once(r).chain(pc.interiors().iter().map(|h| h.coords().map(|c| [c.x, c.y]).collect())).collect(), x)
            })
            .collect();
        let mut out = Vec::new();
        for &pi in &pr.thermal {
            let p = &b.pads[pi];
            let outl = grow(&MultiPolygon(vec![poly(&p.shapes[ln][0])]), z.pad(pi).1 / 2.0);
            let Some(po) = outl.0.first() else { continue };
            let pring = ring(po);
            let pb = bbox(&pring);
            let (mut spokes, mut island) = (0, 0);
            let mut islands: Vec<Vec<Pt>> = Vec::new();
            for ((r, x), who) in rings.iter().zip(&pr.reach) {
                if x[0] > pb[2] || x[2] < pb[0] || x[1] > pb[3] || x[3] < pb[1] {
                    continue;
                }
                let n: usize = r.iter().map(|r| crossings(r, &pring)).sum();
                if n >= 2 {
                    if who.len() == 1 {
                        island += n / 2;
                        islands.push(r[0].clone());
                    } else {
                        spokes += n / 2;
                    }
                }
            }
            if spokes == 0 && island == 0 {
                continue;
            }
            if spokes < b.rules.min_spokes {
                // the net's tracks at the pad (on any of its layers: KiCad's GetConnectedTracks) from inside the
                // outline into the pour, and its vias at the pad in the pour
                let inside = |q: Pt| po.contains(&Point::new(q[0], q[1]));
                // KiCad's Collide: a point on the outline is in (within its integer nanometres and our float
                // round-off of grown shapes)
                let poured = |q: Pt| pr.fill.0.iter().any(|pc| Euclidean.distance(pc, &Point::new(q[0], q[1])) < 1e-4);
                for (net, l, _, pts) in &self.cu.wires {
                    let Some(sh) = p.shapes.get(*l) else { continue };
                    if *net == z.net {
                        let at = |q: Pt| in_ring(q, &sh[0][0]);
                        spokes += pts
                            .windows(2)
                            .filter(|s| (at(s[0]) || at(s[1])) && if inside(s[0]) { poured(s[1]) } else { inside(s[1]) && poured(s[0]) })
                            .count();
                    }
                }
                spokes += self.cu.vias.iter().filter(|(net, q, _)| *net == z.net && inside(*q) && poured(*q)).count();
            }
            if spokes == 0 {
                spokes = island;
            }
            if spokes < b.rules.min_spokes {
                let blocked = pr.blocked.iter().filter(|(q, _)| *q == pi).map(|x| x.1).collect();
                // where the spoke's end lies in the pour as filled, on a piece more than this pad reaches (a track
                // from the pad to there counts; into a single-connection island it would add an island's spoke)
                let poured = |q: Pt| pr.fill.0.iter().zip(&pr.reach).any(|(pc, who)| who.len() != 1 && Euclidean.distance(pc, &Point::new(q[0], q[1])) < 1e-4);
                let landed = pr.landed.iter().filter(|(q, ax, _)| *q == pi && poured(ax[1])).map(|x| (x.1, x.2)).collect();
                out.push(Starved { pad: pi, zone: zi, islands, reference: p.reference.clone(), num: p.num.clone(), layer: ln.to_string(), spokes, blocked, landed });
            }
        }
        out
    }
}

fn ctx<'a>(b: &'a Board, cu: &'a Copper<'a>, fills: &'a Fills) -> Ctx<'a> {
    let board = MultiPolygon(b.outline.iter().map(|p| poly(p)).collect());
    let board = if b.rules.edge_clearance > 0.0 { grow(&board, -b.rules.edge_clearance) } else { board };
    Ctx { b, cu, clr: rules::Clr::from_board(b), board, fills, raw: HashMap::new(), settled: HashMap::new() }
}

/// A spoke that lands in its pour on the board without wires: (layer in `Board::layers`, the zone's net, axis
/// from the pad's centre to the spoke's end, half its width with the zone's clearance). Another net's wire
/// across it takes a spoke the pad would have.
pub struct Lane {
    pub layer: usize,
    pub net: String,
    pub axis: [Pt; 2],
    pub half: f64,
}

/// The spokes that land with no wires on the board, of the thermal pads that need all of them.
pub fn lanes(b: &Board) -> Vec<Lane> {
    let cu = Copper { wires: Vec::new(), vias: Vec::new() };
    let fills = Fills::default();
    let mut cx = ctx(b, &cu, &fills);
    let mut out = Vec::new();
    for (zi, z) in b.zones.iter().enumerate() {
        if z.net.is_empty() || b.rules.min_spokes == 0 {
            continue;
        }
        for ln in &z.layers {
            let Some(li) = b.layers.iter().position(|l| &l.name == ln) else { continue };
            let pr = cx.settled(zi, li);
            // only a pad with no spoke to spare: one with more loses a spoke to a wire and still has enough
            let count = |pi: usize| pr.landed.iter().filter(|x| x.0 == pi).count();
            out.extend(pr.landed.iter().filter(|x| count(x.0) <= b.rules.min_spokes).map(|&(_, axis, w)| Lane { layer: li, net: z.net.clone(), axis, half: w / 2.0 + z.clearance }));
        }
    }
    out
}

/// Pads whose thermal reliefs KiCad's DRC finds short of spokes; `fills`: the board's pours filled before.
/// Under `rb_check`, against the pours filled anew.
pub fn check(b: &Board, cu: &Copper, fills: &Fills) -> PourReport {
    let rep = check_in(b, cu, fills);
    if crate::router::rb_check() {
        let (a, now) = (format!("{rep:?}"), format!("{:?}", check_in(b, cu, &Fills::default())));
        if a != now {
            eprintln!("check: stale pours: kept {a}, now {now}");
        }
    }
    rep
}

fn check_in(b: &Board, cu: &Copper, fills: &Fills) -> PourReport {
    let check = {
        let mut f = fills.0.lock().unwrap();
        f.check += 1;
        f.check
    };
    let mut cx = ctx(b, cu, fills);
    let mut starved = Vec::new();
    for (zi, z) in b.zones.iter().enumerate() {
        if z.net.is_empty() {
            continue;
        }
        for ln in &z.layers {
            let Some(li) = b.layers.iter().position(|l| &l.name == ln) else { continue };
            starved.extend(cx.starved(zi, li));
        }
    }
    let mut f = fills.0.lock().unwrap();
    f.pours.keep(check);
    f.capsules.keep(check);
    f.grown.keep(check);
    PourReport { starved }
}
