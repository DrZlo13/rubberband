// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Raster pour model: where zone copper ends up and whether thermal reliefs get enough spokes.
//!
//! The pour of net N on layer L = zone minus (foreign copper + clearance, and keepout areas barring
//! the pour) minus (own pads with thermal relief + thermal gap) minus board edge; then areas thinner
//! than the minimum width are dropped (opening). A pad spoke counts if a spoke-wide corridor across
//! the thermal gap is free of foreign copper and reaches poured copper (or the copper/thermal gap of
//! another pad of the same net). A pad is "starved" if it has exactly one spoke: this matches KiCad
//! DRC on the test boards.

use crate::board::{Board, Pt, Zone};
use crate::geom::*;
use crate::rules;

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
        let (i0, j0, i1, j1) = self.span(bbox(&[a, b]), r);
        for j in j0..=j1 {
            for i in i0..=i1 {
                if seg_dist(self.center(i, j), a, b) < r {
                    m[j * self.w + i] = val;
                }
            }
        }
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

fn check_layer(b: &Board, cu: &Copper, g: &Grid, edge: &[Vec<Pt>], z: &Zone, ln: &str, count_tracks: bool) -> Vec<Starved> {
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
    // keepout areas the pour may not enter: like foreign copper, spokes do not cross them either
    for k in b.keepout_areas().iter().filter(|k| k.no_pour && k.layers.iter().any(|l| l == ln)) {
        for poly in &k.poly {
            g.paint_poly(&mut foreign, poly, true);
        }
    }
    // own pads with thermal relief: thermal gap around them
    let mut own_gap = vec![false; n];
    let thermal: Vec<usize> = (0..b.pads.len())
        .filter(|&pi| b.pads[pi].net == z.net && b.pads[pi].shapes.contains_key(ln) && z.pad_connection == 1)
        .collect();
    for &pi in &thermal {
        g.paint_ring(&mut own_gap, &b.pads[pi].shapes[ln][0][0], z.thermal_gap, true);
    }
    for k in 0..n {
        fill[k] = fill[k] && !foreign[k] && !own_gap[k];
    }
    // minimum width: opening with a disk of diameter min_thickness
    let r = z.min_thickness / 2.0;
    let fill = morph(g, &morph(g, &fill, r, true), r, false);

    // spokes
    let mut out = Vec::new();
    for &pi in &thermal {
        let p = &b.pads[pi];
        let ring = &p.shapes[ln][0][0];
        let mut spokes = 0;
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
            // the spoke corridor is free of foreign copper with clearance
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
            let dbg = std::env::var("RB_POUR_DEBUG").is_ok_and(|v| v == format!("{}.{}", p.reference, p.num));
            if dbg {
                eprintln!("{}.{} {ln} dir {k} ({:.0}°): edge {:?} free {free}", p.reference, p.num, a.to_degrees(), edge);
            }
            if !free {
                continue;
            }
            // the spoke reaches poured copper (look slightly past its end: the pour is taken
            // after opening)
            let mut hit = false;
            for s in 0..=4 {
                let q = [end[0] + u[0] * g.res * s as f64, end[1] + u[1] * g.res * s as f64];
                let (i, j) = g.cell(q);
                // pour, or copper/thermal gap of another pad of the same net (spokes merge)
                if g.idx(i, j).is_some_and(|k| fill[k] || own_gap[k]) {
                    hit = true;
                    break;
                }
            }
            if dbg {
                eprintln!("   hit fill {hit}");
            }
            if hit {
                spokes += 1;
            }
        }
        // KiCad also counts own-net tracks reaching the pad on this layer as spokes
        if count_tracks {
            spokes += cu.wires.iter().filter(|(net, l, _, pts)| {
                *net == z.net && *l == ln && (in_ring(pts[0], ring) || in_ring(pts[pts.len() - 1], ring))
            }).count();
        }
        // with no spokes at all KiCad does not call the pad "starved" (it is simply
        // unconnected on that layer)
        if spokes == 1 {
            out.push(Starved { reference: p.reference.clone(), num: p.num.clone(), layer: ln.to_string(), spokes });
        }
    }
    out
}
