// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Raster pour model: where zone copper ends up and whether thermal reliefs get enough spokes.
//!
//! The pour of net N on layer L = zone minus (foreign copper + clearance, and keepout areas barring
//! the pour) minus (own pads with thermal relief + thermal gap) minus board edge; then areas thinner
//! than the minimum width are dropped (opening). A pad spoke counts if a spoke-wide corridor across
//! the thermal gap is free of foreign copper and reaches poured copper (or the copper/thermal gap of
//! another pad of the same net). A pad is "starved" as KiCad's DRC counts it (see `check_layer`).

use crate::board::{Board, Pt, Zone};
use crate::geom::*;
use crate::rules;

/// Spokes a thermal relief needs (KiCad's min_resolved_spokes, 2 unless a rule says otherwise).
const MIN_SPOKES: usize = 2;

/// Copper that blocks or helps the pour: (net, layer, width, points) for tracks, and vias.
pub struct Copper<'a> {
    pub wires: Vec<(&'a str, &'a str, f64, Vec<Pt>)>,
    pub vias: Vec<(&'a str, Pt, f64)>,
}

impl<'a> Copper<'a> {
    pub fn from_board(b: &'a Board) -> Copper<'a> {
        Copper {
            wires: b.tracks.iter().map(|t| (t.net.as_str(), t.layer.as_str(), t.width, vec![t.start, t.end])).collect(),
            vias: b.vias.iter().map(|v| (v.net.as_str(), v.pos, v.diameter)).collect(),
        }
    }
}

struct Grid {
    x0: f64,
    y0: f64,
    res: f64,
    w: usize,
    h: usize,
}

impl Grid {
    fn cell(&self, p: Pt) -> (i64, i64) {
        (((p[0] - self.x0) / self.res).floor() as i64, ((p[1] - self.y0) / self.res).floor() as i64)
    }
    fn center(&self, i: usize, j: usize) -> Pt {
        [self.x0 + (i as f64 + 0.5) * self.res, self.y0 + (j as f64 + 0.5) * self.res]
    }
    fn idx(&self, i: i64, j: i64) -> Option<usize> {
        (i >= 0 && j >= 0 && (i as usize) < self.w && (j as usize) < self.h).then(|| j as usize * self.w + i as usize)
    }
    /// Cells in box [b] with margin m.
    fn span(&self, b: [f64; 4], m: f64) -> (usize, usize, usize, usize) {
        let (i0, j0) = self.cell([b[0] - m, b[1] - m]);
        let (i1, j1) = self.cell([b[2] + m, b[3] + m]);
        (i0.max(0) as usize, j0.max(0) as usize, (i1.max(0) as usize).min(self.w - 1), (j1.max(0) as usize).min(self.h - 1))
    }
    /// Mark cells closer than r to the ring or inside it.
    fn paint_ring(&self, m: &mut [bool], ring: &[Pt], r: f64, val: bool) {
        let (i0, j0, i1, j1) = self.span(bbox(ring), r);
        for j in j0..=j1 {
            for i in i0..=i1 {
                let c = self.center(i, j);
                if in_ring(c, ring) || ring_dist(c, ring) < r {
                    m[j * self.w + i] = val;
                }
            }
        }
    }
    /// Mark cells inside the polygon (holes excluded).
    fn paint_poly(&self, m: &mut [bool], poly: &[Vec<Pt>], val: bool) {
        let (i0, j0, i1, j1) = self.span(bbox(&poly[0]), 0.0);
        for j in j0..=j1 {
            for i in i0..=i1 {
                if in_poly(self.center(i, j), poly) {
                    m[j * self.w + i] = val;
                }
            }
        }
    }
    fn paint_capsule(&self, m: &mut [bool], a: Pt, b: Pt, r: f64, val: bool) {
        for k in self.capsule(a, b, r) {
            m[k] = val;
        }
    }
    /// Cells closer than r to the segment.
    fn capsule(&self, a: Pt, b: Pt, r: f64) -> impl Iterator<Item = usize> + '_ {
        let (i0, j0, i1, j1) = self.span(bbox(&[a, b]), r);
        (j0..=j1).flat_map(move |j| (i0..=i1).map(move |i| (i, j))).filter(move |&(i, j)| seg_dist(self.center(i, j), a, b) < r).map(|(i, j)| j * self.w + i)
    }
}

/// Erosion/dilation by a disk of radius r cells (by sum, no excess precision).
fn morph(g: &Grid, m: &[bool], r_mm: f64, erode: bool) -> Vec<bool> {
    let rc = r_mm / g.res;
    let r = rc.floor() as i64;
    let mut offs = Vec::new();
    for dj in -r..=r {
        for di in -r..=r {
            if ((di * di + dj * dj) as f64) <= rc * rc + 1e-9 {
                offs.push((di, dj));
            }
        }
    }
    let mut out = vec![false; m.len()];
    for j in 0..g.h as i64 {
        for i in 0..g.w as i64 {
            let v = if erode {
                offs.iter().all(|&(di, dj)| g.idx(i + di, j + dj).is_some_and(|k| m[k]))
            } else {
                offs.iter().any(|&(di, dj)| g.idx(i + di, j + dj).is_some_and(|k| m[k]))
            };
            out[j as usize * g.w + i as usize] = v;
        }
    }
    out
}

#[derive(Debug, Clone)]
pub struct Starved {
    pub reference: String,
    pub num: String,
    pub layer: String,
    pub spokes: usize,
}

pub struct PourReport {
    pub starved: Vec<Starved>,
}

pub fn check(b: &Board, cu: &Copper, res: f64, count_tracks: bool) -> PourReport {
    let edge = b.edge_rings();
    let ob = b.bbox();
    let g = Grid { x0: ob[0], y0: ob[1], res, w: ((ob[2] - ob[0]) / res).ceil() as usize, h: ((ob[3] - ob[1]) / res).ceil() as usize };
    let mut starved = Vec::new();
    for z in &b.zones {
        if z.net.is_empty() {
            continue;
        }
        for ln in &z.layers {
            starved.extend(check_layer(b, cu, &g, &edge, z, ln, count_tracks));
        }
    }
    PourReport { starved }
}

/// A zone's pour on a layer, by cells: the poured copper (after the opening to its minimum width), the
/// foreign copper with clearance, the thermal gaps round its own pads and their copper, and those pads.
struct Pour {
    fill: Vec<bool>,
    foreign: Vec<bool>,
    own_gap: Vec<bool>,
    own_pad: Vec<bool>,
    thermal: Vec<usize>,
}

fn pour_layer(b: &Board, cu: &Copper, g: &Grid, edge: &[Vec<Pt>], z: &Zone, ln: &str) -> Pour {
    let n = g.w * g.h;
    // zone
    let mut fill = vec![false; n];
    for poly in &z.poly {
        g.paint_poly(&mut fill, poly, true);
    }
    // board edge
    for j in 0..g.h {
        for i in 0..g.w {
            let c = g.center(i, j);
            if !b.on_board(c) || edge.iter().any(|e| ring_dist(c, e) < b.rules.edge_clearance) {
                fill[j * g.w + i] = false;
            }
        }
    }
    // foreign copper with clearance (keepout) as a separate mask: spoke corridors need it too
    let mut foreign = vec![false; n];
    // zone clearances per rules (dru.py tables: zone vs pad, track, via)
    let clr = rules::Clr::from_board(b);
    let zi = b.zones.iter().position(|q| std::ptr::eq(q, z)).expect("board zone");
    let li = b.layers.iter().position(|l| l.name == ln).expect("board layer");
    for (pi, p) in b.pads.iter().enumerate() {
        let Some(shp) = p.shapes.get(ln) else { continue };
        if p.net != z.net {
            g.paint_ring(&mut foreign, &shp[0][0], clr.zone_pad(li, zi, pi), true);
        }
    }
    for (net, l, w, pts) in &cu.wires {
        if *l == ln && *net != z.net {
            let r = w / 2.0 + clr.zone(li, zi, rules::It::Track, clr.net(net));
            for s in pts.windows(2) {
                g.paint_capsule(&mut foreign, s[0], s[1], r, true);
            }
        }
    }
    for (net, pos, d) in &cu.vias {
        if *net != z.net {
            let r = d / 2.0 + clr.zone(li, zi, rules::It::Via, clr.net(net));
            g.paint_capsule(&mut foreign, *pos, *pos, r, true);
        }
    }
    // the pours of other nets filled before this one (higher priority), with the larger of the two clearances
    for o in b.zones.iter().filter(|o| !o.net.is_empty() && o.net != z.net && o.priority > z.priority && o.layers.iter().any(|l| l == ln)) {
        let of = morph(g, &pour_layer(b, cu, g, edge, o, ln).fill, z.clearance.max(o.clearance), false);
        for k in 0..n {
            foreign[k] |= of[k];
        }
    }
    // keepout areas the pour may not enter: like foreign copper, spokes do not cross them either
    for k in b.keepout_areas().iter().filter(|k| k.no_pour && k.layers.iter().any(|l| l == ln)) {
        for poly in &k.poly {
            g.paint_poly(&mut foreign, poly, true);
        }
    }
    // own pads with thermal relief: thermal gap around them
    let mut own_gap = vec![false; n];
    let thermal: Vec<usize> = (0..b.pads.len())
        .filter(|&pi| b.pads[pi].net == z.net && b.pads[pi].shapes.contains_key(ln) && (z.pad_connection == 1 || (z.pad_connection == 3 && b.pads[pi].drill > 0.0)))
        .collect();
    let mut own_pad = vec![false; n];
    for &pi in &thermal {
        g.paint_ring(&mut own_gap, &b.pads[pi].shapes[ln][0][0], z.thermal_gap, true);
        g.paint_poly(&mut own_pad, &b.pads[pi].shapes[ln][0], true);
        // the hole is not poured, nor the zone's clearance round it
        if b.pads[pi].drill > 0.0 {
            let r = b.pads[pi].drill / 2.0 + z.clearance.max(b.rules.hole_clearance);
            g.paint_capsule(&mut own_pad, b.pads[pi].pos, b.pads[pi].pos, r, false);
        }
    }
    for k in 0..n {
        fill[k] = fill[k] && !foreign[k] && !own_gap[k];
    }
    // minimum width: opening with a disk of diameter min_thickness
    let r = z.min_thickness / 2.0;
    let fill = morph(g, &morph(g, &fill, r, true), r, false);
    Pour { fill, foreign, own_gap, own_pad, thermal }
}

fn check_layer(b: &Board, cu: &Copper, g: &Grid, edge: &[Vec<Pt>], z: &Zone, ln: &str, count_tracks: bool) -> Vec<Starved> {
    let n = g.w * g.h;
    let Pour { fill, foreign, own_gap, own_pad, thermal } = pour_layer(b, cu, g, edge, z, ln);
    // pieces of the pour (4-connected): a spoke into a piece no other copper of the net reaches connects
    // the pad to nothing (KiCad: a single-connection island) and does not count
    let mut piece = vec![u32::MAX; n];
    let mut pieces = 0u32;
    for k0 in 0..n {
        if !fill[k0] || piece[k0] != u32::MAX {
            continue;
        }
        let mut stack = vec![k0];
        piece[k0] = pieces;
        while let Some(k) = stack.pop() {
            let (i, j) = ((k % g.w) as i64, (k / g.w) as i64);
            for (di, dj) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                if let Some(q) = g.idx(i + di, j + dj) {
                    if fill[q] && piece[q] == u32::MAX {
                        piece[q] = pieces;
                        stack.push(q);
                    }
                }
            }
        }
        pieces += 1;
    }
    let np = b.pads.len();
    // spokes: a spoke-wide corridor across the thermal gap, free of foreign copper, into the pour
    // (the piece it reaches) or into the gap of another pad of the net (spokes merge)
    let mut reach: Vec<Vec<usize>> = vec![Vec::new(); pieces as usize];
    let mut spoke_to: Vec<Vec<Option<u32>>> = Vec::with_capacity(thermal.len());
    for &pi in &thermal {
        let p = &b.pads[pi];
        let ring = &p.shapes[ln][0][0];
        let mut to = Vec::new();
        for k in 0..4 {
            let a = (p.orientation + p.spoke_angle + 90.0 * k as f64).to_radians();
            // KiCad: angle counterclockwise on screen, y axis down
            let u = [a.cos(), -a.sin()];
            // pad boundary along the direction
            let mut t = 0.0;
            while in_ring([p.pos[0] + u[0] * t, p.pos[1] + u[1] * t], ring) && t < 20.0 {
                t += g.res / 2.0;
            }
            let edge = [p.pos[0] + u[0] * t, p.pos[1] + u[1] * t];
            let end = [edge[0] + u[0] * (z.thermal_gap + g.res), edge[1] + u[1] * (z.thermal_gap + g.res)];
            let half = z.spoke_width / 2.0;
            let mut free = true;
            let steps = ((z.thermal_gap + g.res) / (g.res / 2.0)).ceil() as usize;
            'c: for s in 0..=steps {
                let c = lerp(edge, end, s as f64 / steps as f64);
                for side in [-half, 0.0, half] {
                    let q = [c[0] - u[1] * side, c[1] + u[0] * side];
                    let (i, j) = g.cell(q);
                    if g.idx(i, j).is_none_or(|k| foreign[k]) {
                        free = false;
                        break 'c;
                    }
                }
            }
            if !free {
                continue;
            }
            // look slightly past its end: the pour is taken after opening
            for s in 0..=4 {
                let q = [end[0] + u[0] * g.res * s as f64, end[1] + u[1] * g.res * s as f64];
                let (i, j) = g.cell(q);
                match g.idx(i, j) {
                    Some(k) if fill[k] => {
                        to.push(Some(piece[k]));
                        reach[piece[k] as usize].push(pi);
                        break;
                    }
                    Some(k) if own_gap[k] => {
                        to.push(None);
                        break;
                    }
                    _ => {}
                }
            }
        }
        spoke_to.push(to);
    }
    // what else reaches each piece, by anchors as KiCad's connectivity takes them: the ends of the net's
    // track segments and its vias, on poured copper or on a thermal pad's copper (poured too, with the
    // pieces its spokes go into); items numbered past the pads
    let mut pad_at = vec![u32::MAX; n];
    for (t, &pi) in thermal.iter().enumerate() {
        let ring = &b.pads[pi].shapes[ln][0][0];
        let (i0, j0, i1, j1) = g.span(bbox(ring), 0.0);
        for j in j0..=j1 {
            for i in i0..=i1 {
                let k = j * g.w + i;
                if own_pad[k] && !foreign[k] && pad_at[k] == u32::MAX && in_ring(g.center(i, j), ring) {
                    pad_at[k] = t as u32;
                }
            }
        }
    }
    let anchor = |q: Pt, item: usize, reach: &mut Vec<Vec<usize>>| {
        let (i, j) = g.cell(q);
        let Some(k) = g.idx(i, j) else { return };
        if fill[k] {
            reach[piece[k] as usize].push(item);
        } else if pad_at[k] != u32::MAX {
            for &c in spoke_to[pad_at[k] as usize].iter().flatten() {
                reach[c as usize].push(item);
            }
        }
    };
    for (v, (net, pos, _)) in cu.vias.iter().enumerate() {
        if *net == z.net {
            anchor(*pos, np + v, &mut reach);
        }
    }
    for (t, (net, l, _, pts)) in cu.wires.iter().enumerate() {
        if *net == z.net && *l == ln {
            for &q in pts {
                anchor(q, np + cu.vias.len() + t, &mut reach);
            }
        }
    }
    for r in reach.iter_mut() {
        r.sort_unstable();
        r.dedup();
    }
    // KiCad's count (DRC_TEST_PROVIDER_ZONE_CONNECTIONS): spokes into pieces reached by more than this
    // pad; when short of the minimum, own tracks from inside the pad's mid-gap outline to the pour add
    // one each; spokes into islands count only when nothing else does; a pad with no spoke at all is
    // not connected on this layer, not starved
    let mut out = Vec::new();
    for (&pi, to) in thermal.iter().zip(&spoke_to) {
        let p = &b.pads[pi];
        let ring = &p.shapes[ln][0][0];
        let (mut spokes, mut island) = (0, 0);
        for &t in to {
            match t {
                Some(c) if reach[c as usize].len() < 2 => island += 1,
                _ => spokes += 1,
            }
        }
        if spokes == 0 && island == 0 {
            continue;
        }
        if spokes < MIN_SPOKES && count_tracks {
            // a segment of the net from inside the pad's outline (grown by half the gap) to the pour; KiCad's
            // fill holds the copper of its thermal pads too (clear of foreign copper), so a piece of track
            // inside the pad counts
            let inside = |q: Pt| in_ring(q, ring) || ring_dist(q, ring) < z.thermal_gap / 2.0;
            let poured = |q: Pt| {
                let (i, j) = g.cell(q);
                g.idx(i, j).is_some_and(|k| fill[k] || (own_pad[k] && !foreign[k]))
            };
            for (net, l, _, pts) in &cu.wires {
                if *net == z.net && *l == ln {
                    spokes += pts
                        .windows(2)
                        .filter(|s| (in_ring(s[0], ring) || in_ring(s[1], ring)) && if inside(s[0]) { poured(s[1]) } else { inside(s[1]) && poured(s[0]) })
                        .count();
                }
            }
        }
        if std::env::var("RB_POUR_DEBUG").is_ok_and(|v| v == format!("{}.{}", p.reference, p.num)) {
            eprintln!("{}.{} {ln}: to {:?} reach {:?} spokes {spokes} island {island}", p.reference, p.num, to, to.iter().flatten().map(|&c| reach[c as usize].clone()).collect::<Vec<_>>());
            for (net, l, _, pts) in &cu.wires {
                if *net == z.net && *l == ln {
                    for s in pts.windows(2) {
                        if in_ring(s[0], ring) || in_ring(s[1], ring) {
                            let pc = |q: Pt| { let (i, j) = g.cell(q); g.idx(i, j).map(|k| (fill[k], foreign[k], own_gap[k], piece[k])) };
                            eprintln!("  seg {:?} {:?}: {:?} {:?}", s[0], s[1], pc(s[0]), pc(s[1]));
                        }
                    }
                }
            }
        }
        if spokes == 0 {
            spokes = island;
        }
        if spokes < MIN_SPOKES {
            out.push(Starved { reference: p.reference.clone(), num: p.num.clone(), layer: ln.to_string(), spokes });
        }
    }
    out
}
