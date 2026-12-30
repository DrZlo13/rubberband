// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Triangulation of the board shared by all copper layers.
//!
//! Vertices: pad corners, pad centers (terminals), outline corners and the via-site grid. Pad
//! and outline edges are triangulation constraints. A triangle inside a pad on its layer
//! belongs to that pad: only the pad's own net may enter it. The mesh is immutable and shared
//! between threads (`Arc<Mesh>`).

use crate::fm::Portable;
use crate::board::{Board, Pt};
use crate::geom::*;
use crate::rules;
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
use std::collections::HashMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Outline,
    Pad,
    Center,
    Site,
}

pub type LayerMask = u32;

#[derive(Clone, Debug)]
pub struct Pad {
    pub id: usize,
    pub reference: String,
    pub num: String,
    pub net: Option<usize>,
    pub layers: LayerMask,
    pub ring: Vec<Pt>,
    pub bbox: [f64; 4],
    pub center: usize,
    /// largest clearance to foreign copper (per rules)
    pub clearance: f64,
    /// index of the pad in `board.pads`; `KEEPOUT` for a keepout area tracks may not enter (no net,
    /// nothing enters it, clearance 0: see `rules::Clr::pad`)
    pub src: usize,
    /// how far the true outline sticks out past the simplified ring (added to the clearance)
    pub sag: f64,
    /// the same per edge of the ring (edge k: ring[k] to ring[k + 1])
    pub esag: Vec<f64>,
    /// the true outlines (outer contours) by layer, as exported: what the built copper is checked against
    pub outline: Vec<(usize, Vec<Pt>)>,
}

impl Pad {
    pub fn on(&self, l: usize) -> bool {
        self.layers & (1 << l) != 0
    }

    /// `in_ring(p, ring)`, a point off the ring's box (by more than the rounding of the crossings there) told
    /// at once: none of the ring's edges spans its y, or all those that do lie to one side of it.
    pub fn contains(&self, p: Pt) -> bool {
        const PAST: f64 = 1e-9;
        let b = self.bbox;
        p[0] > b[0] - PAST && p[0] < b[2] + PAST && p[1] > b[1] - PAST && p[1] < b[3] + PAST && crate::geom::in_ring(p, &self.ring)
    }

    /// Distance from p outside the ring to the true outline, at least (each edge less its sag).
    pub fn out_dist(&self, p: Pt) -> f64 {
        let n = self.ring.len();
        (0..n).map(|k| seg_dist(p, self.ring[k], self.ring[(k + 1) % n]) - self.esag[k]).fold(f64::INFINITY, f64::min)
    }
}

pub struct Mesh {
    pub layers: Vec<String>,
    pub net_names: Vec<String>,
    pub xy: Vec<Pt>,
    pub kind: Vec<Kind>,
    /// pad of the vertex (Pad/Center)
    pub owner: Vec<Option<usize>>,
    /// second pad of a ring vertex shared by two groups on different layers (rings crossing in plan:
    /// an IC on one side over parts on the other); see [`Mesh::group_on`]
    pub owner2: Vec<Option<usize>>,
    /// counterclockwise triangles in board coordinates
    pub tris: Vec<[usize; 3]>,
    /// pad of a triangle on a layer: tri_pad[t * nl + l] (see [`Mesh::pad_at`])
    pub tri_pad: Vec<Option<usize>>,
    /// groups of pads overlapping on a shared layer (a through pad and SMD pads on it): one ring per
    /// group in the mesh. Groups on different layers may overlap in plan: their rings are split at the
    /// crossings and both are constraints
    pub groups: Vec<Vec<usize>>,
    pub group_of: Vec<usize>,
    /// per pad vertex and layer: the group with copper at the vertex there, `NONE` for none:
    /// vgroup[v * nl + l] (see [`Mesh::group_on`])
    pub vgroup: Vec<u32>,
    /// per vertex: the layers it has no copper on (see [`Mesh::bare`]; a via site's copper is the router's)
    pub bare: Vec<LayerMask>,
    pub edges: Vec<[usize; 2]>,
    pub edge_tris: Vec<[Option<usize>; 2]>,
    /// edge i of a triangle joins tris[t][i] and tris[t][(i+1)%3]
    pub tri_edges: Vec<[usize; 3]>,
    pub vert_tris: Vec<Vec<usize>>,
    pub elen: Vec<f64>,
    pub pads: Vec<Pad>,
    /// per via site: the largest via radius the board edge (less its clearance) and the areas barring vias
    /// leave room for (infinite off sites)
    pub site_room: Vec<f64>,
    /// per vertex: how far the true outline of its pads sticks out past the ring edges at it (0 off pads)
    pub vsag: Vec<f64>,
    /// per vertex: the ring of the board edge it lies on (an outline or a cutout; u32::MAX off the edge)
    pub edge_ring: Vec<u32>,
    pub edge_clearance: f64,
    /// what the built copper is checked against besides copper (`check::copper`): the board's outlines,
    /// its keepout areas as drawn and its bare holes
    pub walls: Walls,
    /// vertices binned into VGRID mm cells, for searching vertices in a rectangle
    pub vgrid: HashMap<(i64, i64), Vec<usize>>,
    /// what its vertices see through free space, worked out when first asked for (`Mesh::sight`)
    sight: std::sync::OnceLock<crate::sight::Sight>,
}

const VGRID: f64 = 1.0;

/// The board's outlines (with cutouts), keepouts and holes as exported, for the check of the built copper.
pub struct Walls {
    pub outline: Vec<crate::board::Poly>,
    pub edge_clearance: f64,
    /// keepout areas: layers, whether tracks / vias are barred, the area
    /// (layers, barring tracks / vias, area, the net whose copper may lie in it)
    pub keepouts: Vec<(LayerMask, [bool; 2], Vec<crate::board::Poly>, Option<usize>)>,
    /// holes: centre, drill, the layers their pad has no copper on (nothing of another net comes nearer
    /// than the hole clearance to the wall there), the pad's net
    pub holes: Vec<(Pt, f64, LayerMask, Option<usize>)>,
    pub hole_clearance: f64,
}

/// `Pad::src` of a keepout area.
pub const KEEPOUT: usize = usize::MAX;

impl Mesh {
    /// What a point sees through free space (pads and the board edge block).
    pub fn sight(&self) -> &crate::sight::Sight {
        self.sight.get_or_init(|| crate::sight::Sight::new(self))
    }
    /// Vertices in the rectangle [x0, x1] × [y0, y1] (by cells, so up to one cell extra).
    pub fn verts_near(&self, x0: f64, y0: f64, x1: f64, y1: f64) -> impl Iterator<Item = usize> + '_ {
        let (cx0, cy0, cx1, cy1) = ((x0 / VGRID).floor() as i64, (y0 / VGRID).floor() as i64, (x1 / VGRID).floor() as i64, (y1 / VGRID).floor() as i64);
        (cx0..=cx1).flat_map(move |x| (cy0..=cy1).flat_map(move |y| self.vgrid.get(&(x, y)).into_iter().flatten().copied()))
    }
    /// Group of a pad vertex on layer l: the one with copper at it there (see `copper_at`), else the
    /// owner's group.
    pub fn group_on(&self, v: usize, l: usize) -> usize {
        match self.vgroup[v * self.layers.len() + l] {
            NONE => self.group_of[self.owner[v].unwrap()],
            g => g as usize,
        }
    }
    /// Has vertex v no copper on layer l: a pad vertex whose group has none there, a center off its pad's
    /// layers, a via site (whether a via is there is the router's).
    pub fn bare(&self, v: usize, l: usize) -> bool {
        self.bare[v] & (1 << l) != 0
    }
    /// Is pad vertex v on the ring of group g.
    pub fn in_group(&self, v: usize, g: usize) -> bool {
        self.owner[v].is_some_and(|o| self.group_of[o] == g) || self.owner2[v].is_some_and(|o| self.group_of[o] == g)
    }
    /// Is via site v inside a pad (`MeshOptions::via_in_pad`).
    pub fn in_pad(&self, v: usize) -> bool {
        self.kind[v] == Kind::Site && self.vert_tris[v].iter().any(|&t| (0..self.layers.len()).any(|l| self.pad_at(t, l).is_some_and(|p| self.pads[p].src != KEEPOUT)))
    }
    pub fn pad_at(&self, t: usize, l: usize) -> Option<usize> {
        self.tri_pad[t * self.layers.len() + l]
    }
    pub fn other_tri(&self, e: usize, t: usize) -> Option<usize> {
        let [a, b] = self.edge_tris[e];
        if a == Some(t) { b } else { a }
    }
    pub fn net_id(&self, name: &str) -> Option<usize> {
        self.net_names.iter().position(|n| n == name)
    }
    pub fn tri_centroid(&self, t: usize) -> Pt {
        let [a, b, c] = self.tris[t];
        let (p, q, r) = (self.xy[a], self.xy[b], self.xy[c]);
        [(p[0] + q[0] + r[0]) / 3.0, (p[1] + q[1] + r[1]) / 3.0]
    }
}

/// The hole of a via keeps this far off the pads of its own net too (mm): nearer, a hole drilled off its
/// place (0.075 mm at usual fabs) opens into the pad's solder mask opening and drains the solder.
pub const PAD_HOLE: f64 = 0.1;
/// Via sites near pads (mm): the spacing where there is no room to spare; with room it grows up to the step.
const SITE_GAP: f64 = 0.45;

pub struct MeshOptions {
    pub site_step: f64,
    /// farther than this from pads (mm), via sites are sparser: every `site_far`-th grid point
    pub site_near: f64,
    pub site_far: usize,
    /// a via site inside each surface pad that holds the via whole (the board made with its vias filled and
    /// capped, IPC-4761 type VII), for the pad's net alone: on the pad's layer such a via is the pad, nothing
    /// round it needs more room
    pub via_in_pad: bool,
}

impl Default for MeshOptions {
    fn default() -> Self {
        MeshOptions { site_step: 1.0, site_near: 3.0, site_far: 3, via_in_pad: false }
    }
}

pub fn build(b: &Board, opt: &MeshOptions) -> anyhow::Result<Mesh> {
    let layers: Vec<String> = b.layers.iter().map(|l| l.name.clone()).collect();
    let lidx = |n: &str| layers.iter().position(|l| l == n);
    let mut net_names: Vec<String> = Vec::new();
    let mut net_of = |n: &str| -> Option<usize> {
        if n.is_empty() {
            return None;
        }
        Some(net_names.iter().position(|x| x == n).unwrap_or_else(|| {
            net_names.push(n.to_string());
            net_names.len() - 1
        }))
    };

    let mut xy: Vec<Pt> = Vec::new();
    let mut kind = Vec::new();
    let mut owner = Vec::new();
    let mut rings: Vec<Vec<usize>> = Vec::new(); // constraint rings
    let mut add = |xy: &mut Vec<Pt>, p: Pt, k: Kind, o: Option<usize>| {
        xy.push(p);
        kind.push(k);
        owner.push(o);
        xy.len() - 1
    };

    // keepout areas where tracks may not go, by layer mask, within the board
    let areas = b.keepout_areas();
    let keep: Vec<(&crate::board::Keepout, LayerMask, Vec<Vec<Pt>>)> = areas
        .iter()
        .filter(|k| k.no_tracks)
        .map(|k| (k, k.layers.iter().filter_map(|l| lidx(l)).fold(0, |m, l| m | 1 << l), clip_to_board(b, &k.poly)))
        .filter(|k| k.1 != 0)
        .collect();
    // the edge is not just outline corners: also perpendicular feet from the vertices of pads and keepout
    // areas (holes) onto its sides (up to EDGE_FEET mm). Otherwise the shortest "pad to edge" cut is missing
    // among vertex-to-vertex cuts, and the topology cannot see that a trace does not fit by the edge
    // every outline and cutout of the board
    let edge = b.edge_rings();
    let feet_from: Vec<Pt> = b
        .pads
        .iter()
        .flat_map(|p| p.shapes.values())
        .flat_map(|polys| polys.iter())
        .flat_map(|poly| poly[0].iter().copied())
        .chain(keep.iter().flat_map(|k| k.2.iter()).flat_map(|part| part.iter().copied()))
        .collect();
    for ring in &edge {
        let ring = with_feet(ring, &feet_from, EDGE_FEET);
        rings.push(ring.iter().map(|&p| add(&mut xy, p, Kind::Outline, None)).collect());
    }
    let edge_dist = |q: Pt| edge.iter().map(|r| ring_dist(q, r)).fold(f64::INFINITY, f64::min);
    let inset = (b.rules.edge_clearance / 2.0).max(SIMPLIFY + 0.01);
    let bbox_area = |r: &Vec<Pt>| {
        let x = bbox(r);
        (x[2] - x[0]) * (x[3] - x[1])
    };

    let pad_clear = rules::pad_clearances(b);
    let mut pads: Vec<Pad> = Vec::new();
    // per pad: its true outlines on all layers, and the point to put its center at
    let mut outl: Vec<Vec<&Vec<Pt>>> = Vec::new();
    let mut spot: Vec<Option<Pt>> = Vec::new();
    for (i, p) in b.pads.iter().enumerate() {
        let Some((_, shp)) = p.shapes.iter().next() else { continue };
        let ring = hold_outline(&simplify_ring(&shp[0][0], SIMPLIFY), p.shapes.values().flat_map(|polys| polys.iter()).flat_map(|poly| poly[0].iter().copied()));
        // copper at or past the board edge (an edge connector, a pad over the outline): in the mesh only the part
        // on the board, kept off the edge as keepout areas are (a ring on the edge shares its corners and sides)
        let ring = if ring.iter().any(|&q| edge_dist(q) < inset || !b.on_board(q)) {
            clip_to_board(b, &[vec![ring.clone()]]).into_iter().max_by(|a, c| bbox_area(a).total_cmp(&bbox_area(c))).unwrap_or(ring)
        } else {
            ring
        };
        // how far the true outline (on all layers) sticks out past each edge of the simplified ring: the
        // sagitta of a rounding arc over its chord. Added to the pad clearance, so a track tangent to the
        // vertex circles keeps at least the clearance from the arc
        let esag = grazed(edge_sags(&ring, p.shapes.values().flat_map(|polys| polys.iter()).flat_map(|poly| poly[0].iter().copied())));
        let sag = esag.iter().copied().fold(crate::geometry::GRAZE, f64::max);
        let mut mask = 0;
        for l in p.shapes.keys() {
            if let Some(k) = lidx(l) {
                mask |= 1 << k;
            }
        }
        pads.push(Pad {
            id: pads.len(),
            reference: p.reference.clone(),
            num: p.num.clone(),
            net: net_of(&p.net),
            layers: mask,
            bbox: bbox(&ring),
            ring,
            center: 0,
            clearance: pad_clear[i],
            src: i,
            sag,
            esag,
            outline: p.shapes.iter().filter_map(|(l, polys)| lidx(l).map(|k| (k, polys))).flat_map(|(k, polys)| polys.iter().map(move |poly| (k, poly[0].clone()))).collect(),
        });
        outl.push(p.shapes.values().flat_map(|polys| polys.iter()).map(|poly| &poly[0]).collect());
        spot.push(Some(p.pos));
    }
    // keepout areas where tracks may not go: a pad of no net on the area's layers, each contour of
    // it whole (its holes barred too); after all the board's pads (`theory::copper_depth` reads them so)
    for (k, mask, parts) in &keep {
        for part in parts {
            let ring = simplify_ring(part, SIMPLIFY);
            let esag = grazed(edge_sags(&ring, part.iter().copied()));
            let sag = esag.iter().copied().fold(0.0, f64::max);
            pads.push(Pad {
                id: pads.len(),
                reference: String::new(),
                num: k.name.clone(),
                net: None,
                layers: *mask,
                bbox: bbox(&ring),
                ring,
                center: 0,
                clearance: 0.0,
                src: KEEPOUT,
                sag,
                esag,
                // a keepout is no copper: the check of built copper takes it apart
                outline: Vec::new(),
            });
            outl.push(vec![part]);
            spot.push(None);
        }
    }
    // pads overlapping or touching on a shared layer form one ring in the mesh, when their union is one
    // piece (a circle grazing a square at a point, or a hair apart, is two: one ring would drop a pad; two
    // rings sharing the point are both constraints)
    let mut parent: Vec<usize> = (0..pads.len()).collect();
    fn root(p: &mut [usize], mut i: usize) -> usize {
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    let mut order: Vec<usize> = (0..pads.len()).collect();
    order.sort_by(|&a, &c| pads[a].bbox[0].total_cmp(&pads[c].bbox[0]));
    for (k, &a) in order.iter().enumerate() {
        for &c in &order[k + 1..] {
            if pads[c].bbox[0] > pads[a].bbox[2] + 1e-3 {
                break;
            }
            let (ba, bc) = (pads[a].bbox, pads[c].bbox);
            if ba[1] > bc[3] + 1e-3 || bc[1] > ba[3] + 1e-3 {
                continue;
            }
            // a keepout is no copper: it never joins a group of pads (a group is one obstacle of one
            // net; a pad in a keepout keeps its own ring, the overlap is the pad's)
            if (pads[a].src == KEEPOUT) != (pads[c].src == KEEPOUT) {
                continue;
            }
            if pads[a].layers & pads[c].layers != 0 && (rings_overlap(&pads[a].ring, &pads[c].ring) || rings_dist(&pads[a].ring, &pads[c].ring) < 1e-3) && one_piece(&pads[a].ring, &pads[c].ring) {
                let (ra, rc) = (root(&mut parent, a), root(&mut parent, c));
                parent[ra.max(rc)] = ra.min(rc);
            }
        }
    }
    let mut groups: Vec<Vec<usize>> = Vec::new();
    let mut group_of = vec![usize::MAX; pads.len()];
    let mut gid: HashMap<usize, usize> = HashMap::new();
    for i in 0..pads.len() {
        let r = root(&mut parent, i);
        let g = *gid.entry(r).or_insert_with(|| {
            groups.push(Vec::new());
            groups.len() - 1
        });
        groups[g].push(i);
        group_of[i] = g;
    }
    // via sites: a grid; a site keeps the smallest via of the board clear of every pad (by that pad's
    // clearance to a foreign via, or the hole clearance from the drill), of the board edge and of the
    // areas barring vias; whether the via of a given net fits is the router's (`site_room`: how big a
    // via the edge and those areas leave room for; the pads it checks itself). Beyond
    // site_near from pads only every site_far-th grid point (a dense grid over empty space only bloats
    // the search). Near pads a finer grid fills the places the coarse one misses (a free spot between
    // pads narrower than the step). There a via may also touch a surface pad of its own net, its hole
    // kept `PAD_HOLE` off the pad; such a site is that net's alone.
    let mut site_pts: Vec<Pt> = Vec::new();
    let ob = b.bbox();
    let via_r = b.classes.values().map(|c| c.via_diameter).reduce(f64::min).unwrap_or(b.rules.min_via) / 2.0;
    let drill_r = b.classes.values().map(|c| c.via_drill).reduce(f64::min).unwrap_or(b.rules.min_drill) / 2.0;
    let margin = |p: &Pad| if p.src == KEEPOUT { via_r } else { (via_r + p.clearance).max(drill_r + b.rules.hole_clearance) };
    // keepout areas where vias may not go (a via goes through every layer)
    let no_via: Vec<&Vec<Vec<Pt>>> = areas.iter().filter(|k| k.no_vias).flat_map(|k| k.poly.iter()).collect();
    // the largest via radius the edge and those areas leave room for at q (infinite past the smallest via and a step:
    // nothing here asks for more)
    let step = opt.site_step;
    let told = via_r + step + b.rules.edge_clearance.max(0.0);
    let barred = Polys::new(no_via.iter().map(|poly| &poly[..]), told);
    let edges = Polys::new(edge.iter().map(std::slice::from_ref), told);
    let board = Polys::new(b.outline.iter().map(|poly| &poly[..]), told);
    let room = |q: Pt| (edges.dist(q) - b.rules.edge_clearance).min(barred.dist(q));
    let open = |q: Pt| board.contain(q) && !barred.contain(q);
    let m_max = pads.iter().map(margin).fold(0.0, f64::max);
    let reach = m_max.max(opt.site_near);
    let cell = 2.0;
    let cx = |x: f64| ((x - ob[0]) / cell).floor() as i64;
    let cy = |y: f64| ((y - ob[1]) / cell).floor() as i64;
    let mut buckets: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (i, p) in pads.iter().enumerate() {
        for gx in cx(p.bbox[0] - reach)..=cx(p.bbox[2] + reach) {
            for gy in cy(p.bbox[1] - reach)..=cy(p.bbox[3] + reach) {
                buckets.entry((gx, gy)).or_default().push(i);
            }
        }
    }
    let empty = Vec::new();
    let bdist = |p: &Pad, q: Pt| {
        let dx = (p.bbox[0] - q[0]).max(q[0] - p.bbox[2]).max(0.0);
        let dy = (p.bbox[1] - q[1]).max(q[1] - p.bbox[3]).max(0.0);
        dx.phypot(dy)
    };
    let fits = |q: Pt| {
        open(q)
            && room(q) >= via_r
            && buckets.get(&(cx(q[0]), cy(q[1]))).unwrap_or(&empty).iter().map(|&i| &pads[i]).all(|p| {
                let mg = margin(p);
                q[0] < p.bbox[0] - mg || q[0] > p.bbox[2] + mg || q[1] < p.bbox[1] - mg || q[1] > p.bbox[3] + mg || (!in_ring(q, &p.ring) && ring_dist(q, &p.ring) >= mg)
            })
    };
    let near = |q: Pt| buckets.get(&(cx(q[0]), cy(q[1]))).unwrap_or(&empty).iter().any(|&i| bdist(&pads[i], q) <= opt.site_near);
    let far = opt.site_far.max(1);
    let mut ix = 0usize;
    let mut x = ob[0] + step / 2.0;
    while x < ob[2] {
        let mut iy = 0usize;
        let mut y = ob[1] + step / 2.0;
        while y < ob[3] {
            let q = [x, y];
            let lattice = ix % far == 0 && iy % far == 0;
            if (lattice || near(q)) && fits(q) {
                site_pts.push(q);
            }
            y += step;
            iy += 1;
        }
        x += step;
        ix += 1;
    }
    let sc = |q: Pt| ((q[0] / step).floor() as i64, (q[1] / step).floor() as i64);
    let mut taken: HashMap<(i64, i64), Vec<Pt>> = HashMap::new();
    for &q in &site_pts {
        taken.entry(sc(q)).or_default().push(q);
    }
    // the finer grid: at each point the room a via's centre has beyond what the pads near it ask (negative:
    // none), up to the step, and the net it is for, if the via would not clear a pad of that net
    let fine = step / 10.0;
    let (nx, ny) = (((ob[2] - ob[0]) / fine).ceil() as usize, ((ob[3] - ob[1]) / fine).ceil() as usize);
    let at = |i: usize, j: usize| [ob[0] + (i as f64 + 0.5) * fine, ob[1] + (j as f64 + 0.5) * fine];
    let span = |a: f64, c: f64, o: f64, n: usize| (((a - o) / fine).floor().max(0.0) as usize)..(((c - o) / fine).ceil().max(0.0) as usize).min(n);
    let mut free: Vec<(f64, Option<usize>)> = vec![(step, None); nx * ny];
    let mut close = vec![false; nx * ny];
    for p in &pads {
        let mg = margin(p) + p.sag;
        let to = opt.site_near.max(mg + step);
        for i in span(p.bbox[0] - to, p.bbox[2] + to, ob[0], nx) {
            for j in span(p.bbox[1] - to, p.bbox[3] + to, ob[1], ny) {
                let (q, k) = (at(i, j), i * ny + j);
                let bd = bdist(p, q);
                close[k] |= bd <= opt.site_near;
                if bd >= mg + step || free[k].0 < 0.0 {
                    continue;
                }
                let d = if in_ring(q, &p.ring) { -1.0 } else { ring_dist(q, &p.ring) };
                if d >= mg {
                    free[k].0 = free[k].0.min(d - mg);
                } else if p.net.is_some() && free[k].1.is_none_or(|n| Some(n) == p.net) && d >= drill_r + PAD_HOLE + p.sag && !(0..layers.len()).all(|l| p.on(l)) {
                    free[k].1 = p.net;
                } else {
                    free[k].0 = -1.0;
                }
            }
        }
    }
    {
        use rayon::prelude::*;
        free.par_iter_mut().enumerate().filter(|(k, f)| close[*k] && f.0 >= 0.0).for_each(|(k, f)| {
            let q = at(k / ny, k % ny);
            f.0 = if open(q) { f.0.min(room(q) - via_r) } else { -1.0 };
        });
    }
    // sites open to every net before those of one net, the roomiest first; none where a site is nearer than
    // `SITE_GAP` and that room, with a clear way for the via between them: a site behind a pad serves nobody here
    let mut spots: Vec<usize> = (0..free.len()).filter(|&k| close[k] && free[k].0 >= 0.0).collect();
    spots.sort_by(|&x, &y| free[x].1.is_some().cmp(&free[y].1.is_some()).then(free[y].0.total_cmp(&free[x].0)));
    let cell_of = |q: Pt| (((q[0] - ob[0]) / fine) as usize).min(nx - 1) * ny + (((q[1] - ob[1]) / fine) as usize).min(ny - 1);
    for k in spots {
        let (q, (f, own)) = (at(k / ny, k % ny), free[k]);
        let ours = |t: Pt| free[cell_of(t)].0 >= 0.0 && free[cell_of(t)].1.is_none_or(|n| Some(n) == own);
        let gap = (SITE_GAP + f).min(step);
        let (gx, gy) = sc(q);
        let served = (gx - 1..=gx + 1).any(|a| {
            (gy - 1..=gy + 1).any(|c| {
                taken.get(&(a, c)).into_iter().flatten().any(|&t| {
                    let d = dist(t, q);
                    let n = (d / fine * 2.0).ceil() as usize;
                    d < gap && (1..=n).all(|i| ours(crate::geom::lerp(q, t, i as f64 / n as f64)))
                })
            })
        });
        if !served {
            site_pts.push(q);
            taken.entry((gx, gy)).or_default().push(q);
        }
    }
    if opt.via_in_pad {
        // the place nearest the pad's centre, off it: the centre is a vertex of its own, where the wires end
        const OFF: f64 = 0.06;
        let mid = |i: usize| spot[i].filter(|&q| in_ring(q, &pads[i].ring)).unwrap_or_else(|| centroid(&pads[i].ring));
        let mut around: Vec<(i32, i32)> = (-20..=20).flat_map(|i| (-20..=20).map(move |j| (i, j))).filter(|&o| o != (0, 0)).collect();
        around.sort_by_key(|&(i, j)| (i * i + j * j, i, j));
        let mut inside: Vec<Pt> = Vec::new();
        for (i, p) in pads.iter().enumerate() {
            if p.net.is_none() || p.src == KEEPOUT || b.pads[p.src].drill > 0.0 || (0..layers.len()).all(|l| p.on(l)) {
                continue;
            }
            let c = mid(i);
            let holds = |q: Pt| {
                buckets.get(&(cx(q[0]), cy(q[1]))).unwrap_or(&empty).iter().all(|&k| {
                    let o = &pads[k];
                    let (inside, d) = (in_ring(q, &o.ring), ring_dist(q, &o.ring));
                    if o.net == p.net && o.src != KEEPOUT { if inside { d >= via_r && dist(q, mid(k)) > OFF - 1e-6 } else { d >= drill_r + PAD_HOLE + o.sag } } else { !inside && d >= margin(o) + o.sag }
                }) && open(q)
                    && room(q) >= via_r
            };
            let at = |i: i32, j: i32| [c[0] + i as f64 * OFF, c[1] + j as f64 * OFF];
            let spot = around.iter().find(|&&(i, j)| in_ring(at(i, j), &p.ring) && holds(at(i, j)));
            // pads of one net one over another share the site
            if let Some(q) = spot.map(|&(i, j)| at(i, j)).filter(|&q| inside.iter().all(|&s| dist(s, q) >= OFF)) {
                inside.push(q);
            }
        }
        site_pts.extend(inside);
    }

    let mut group_ring: Vec<Vec<Pt>> = Vec::with_capacity(groups.len());
    for g in &groups {
        group_ring.push(if g.len() == 1 { pads[g[0]].ring.clone() } else { union_rings(g.iter().map(|&i| &pads[i].ring)) });
    }
    // a pad inside its group's outline (touching it or not: thermal vias along an exposed pad's edge), on a
    // layer where no other pad of the group covers it (their rings on the inner layers and the back lie inside
    // the front square), gets its own ring too: else on that layer it is a bare center, a point with no size
    // for cuts and zones. Its ring is clipped to the outline (both are simplified: a touching pad may stick
    // out by the tolerance and cross it); a pad that is the outline itself (no point inside it) needs none
    let ng = groups.len();
    let mut ring_pad: Vec<Option<usize>> = vec![None; ng];
    for (gi, g) in groups.iter().enumerate() {
        if g.len() < 2 {
            continue;
        }
        for &i in g {
            let gr = &group_ring[gi];
            let hidden = pads[i].ring.iter().any(|&q| in_ring(q, gr) && ring_dist(q, gr) > RING_TOL);
            let bare = (0..layers.len()).any(|l| pads[i].on(l) && !g.iter().any(|&j| j != i && pads[j].on(l) && pads[i].ring.iter().all(|&q| in_ring(q, &pads[j].ring))));
            if hidden && bare {
                for r in clip_ring(&pads[i].ring, gr) {
                    group_ring.push(r);
                    ring_pad.push(Some(i));
                }
            }
        }
    }
    // group of each ring (group rings first, then the hidden pads' rings)
    let ring_group: Vec<usize> = (0..group_ring.len()).map(|k| if k < ng { k } else { group_of[ring_pad[k].unwrap()] }).collect();
    // pad sides get more than corners: perpendicular feet from vertices of neighboring pads (as
    // on the board edge). The point of a square pad nearest a neighbor's corner is the middle of
    // a side; without a vertex there, vertex-to-vertex cuts are longer than the true clearance,
    // and the topology lets a trace into a gap it does not fit (Leiserson–Maley: point obstacles)
    let feet_grid: HashMap<(i64, i64), Vec<(usize, Pt)>> = {
        let mut g: HashMap<(i64, i64), Vec<(usize, Pt)>> = HashMap::new();
        for (k, r) in group_ring.iter().enumerate() {
            for &q in r {
                g.entry(((q[0] / PAD_FEET).floor() as i64, (q[1] / PAD_FEET).floor() as i64)).or_default().push((ring_group[k], q));
            }
        }
        // and from via sites: a via next to a pad side is the same case
        for &q in &site_pts {
            g.entry(((q[0] / PAD_FEET).floor() as i64, (q[1] / PAD_FEET).floor() as i64)).or_default().push((usize::MAX, q));
        }
        g
    };
    // (group rings only: a hidden pad's ring shares the outline's sides, and split_crossing takes the outline's
    // feet into them; feet of its own would land a hair off the outline's)
    for (k, ring) in group_ring.iter_mut().enumerate().take(ng) {
        let gi = ring_group[k];
        let bb = bbox(ring);
        let (x0, y0, x1, y1) = (((bb[0] - PAD_FEET) / PAD_FEET).floor() as i64, ((bb[1] - PAD_FEET) / PAD_FEET).floor() as i64, ((bb[2] + PAD_FEET) / PAD_FEET).floor() as i64, ((bb[3] + PAD_FEET) / PAD_FEET).floor() as i64);
        let pts: Vec<Pt> = (x0..=x1)
            .flat_map(|x| (y0..=y1).map(move |y| (x, y)))
            .flat_map(|k| feet_grid.get(&k).into_iter().flatten())
            .filter(|(g2, _)| *g2 != gi)
            .map(|x| x.1)
            .collect();
        if !pts.is_empty() {
            *ring = with_feet(ring, &pts, PAD_FEET);
        }
    }
    // rings of groups on different layers cross in plan: split both at the crossings, a shared point is
    // one vertex (owned by both groups), so both rings stay constraints
    split_crossing(&mut group_ring);
    let mut owner2: Vec<Option<usize>> = vec![None; xy.len()];
    let mut vsag_at: HashMap<usize, f64> = HashMap::new();
    let mut at: HashMap<(u64, u64), (usize, usize)> = HashMap::new();
    let bits = |q: Pt| (q[0].to_bits(), q[1].to_bits());
    for (k, ring) in group_ring.iter().enumerate() {
        let gi = ring_group[k];
        // a vertex belongs to the group's first pad, or to the hidden pad whose ring it is
        let own = ring_pad[k].unwrap_or(groups[gi][0]);
        let mut r = Vec::with_capacity(ring.len());
        for &q in ring {
            let v = match at.get(&bits(q)) {
                Some(&(v, g0)) => {
                    if g0 != gi && owner2[v].is_none() {
                        owner2[v] = Some(own);
                    }
                    v
                }
                None => {
                    let v = add(&mut xy, q, Kind::Pad, Some(own));
                    owner2.push(None);
                    at.insert(bits(q), (v, gi));
                    v
                }
            };
            if r.last() != Some(&v) && r.first() != Some(&v) {
                r.push(v);
            }
        }
        // the true outlines of the ring's pads: sag per edge (a vertex takes its two edges')
        let members: Vec<usize> = match ring_pad[k] {
            Some(i) => vec![i],
            None => groups[gi].clone(),
        };
        let polys: Vec<&Vec<Pt>> = members.iter().flat_map(|&i| outl[i].iter().copied()).collect();
        let rp: Vec<Pt> = r.iter().map(|&v| xy[v]).collect();
        let es = edge_sags(&rp, polys.iter().flat_map(|poly| poly.iter().copied()));
        let n = r.len();
        for (j, &v) in r.iter().enumerate() {
            let s = es[j].max(es[(j + n - 1) % n]);
            let e = vsag_at.entry(v).or_insert(0.0);
            *e = e.max(s);
        }
        rings.push(r);
    }
    group_ring.truncate(ng);
    let taken = |xy: &[Pt], c: Pt| xy.iter().any(|&q| dist(q, c) < 0.02);
    for g in &groups {
        for &i in g {
            let ring = &pads[i].ring;
            let mut c = match spot[i] {
                Some(q) if in_ring(q, ring) => q,
                _ if in_ring(centroid(ring), ring) => centroid(ring),
                _ => inner_pt(ring),
            };
            // pad centers must not coincide with each other or with ring points (top and bottom at the same spot)
            let mut k = 0;
            while taken(&xy, c) && k < 16 {
                let a = k as f64 * std::f64::consts::FRAC_PI_4;
                let d = 0.05 * (1 + k / 8) as f64;
                let q = [c[0] + d * a.pcos(), c[1] + d * a.psin()];
                if in_ring(q, ring) && ring_dist(q, ring) > 0.01 {
                    c = q;
                }
                k += 1;
            }
            pads[i].center = add(&mut xy, c, Kind::Center, Some(i));
            owner2.push(None);
        }
    }

    // via sites go into the mesh after the centers (read earlier: they cast feet onto pad sides)
    let mut site_room = vec![f64::INFINITY; xy.len()];
    // (how far off they are, however far: a wide wire ends at a via too)
    let rooms: Vec<f64> = {
        use rayon::prelude::*;
        site_pts.par_iter().map(|&q| no_via.iter().flat_map(|poly| poly.iter()).map(|r| ring_dist(q, r)).fold(edge_dist(q) - b.rules.edge_clearance, f64::min)).collect()
    };
    site_room.extend(rooms);
    for &q in &site_pts {
        add(&mut xy, q, Kind::Site, None);
        owner2.push(None);
    }

    // constrained triangulation
    let mut cdt: ConstrainedDelaunayTriangulation<Point2<f64>> = ConstrainedDelaunayTriangulation::new();
    let mut handle = Vec::with_capacity(xy.len());
    for p in &xy {
        handle.push(cdt.insert(Point2::new(p[0], p[1]))?);
    }
    let mut back: HashMap<usize, usize> = HashMap::new();
    for (i, h) in handle.iter().enumerate() {
        if back.insert(h.index(), i).is_some() {
            anyhow::bail!("coincident vertices: {:?}", xy[i]);
        }
    }
    for r in &rings {
        for i in 0..r.len() {
            let (a, c) = (handle[r[i]], handle[r[(i + 1) % r.len()]]);
            if !cdt.can_add_constraint(a, c) {
                anyhow::bail!("constraints intersect at {:?}", xy[r[i]]);
            }
            cdt.add_constraint(a, c);
        }
    }
    if cdt.num_vertices() != xy.len() {
        anyhow::bail!("triangulation added vertices: {} vs {}", cdt.num_vertices(), xy.len());
    }

    let mut tris: Vec<[usize; 3]> = Vec::new();
    for f in cdt.inner_faces() {
        let v = f.vertices().map(|h| back[&h.fix().index()]);
        let (p, q, r) = (xy[v[0]], xy[v[1]], xy[v[2]]);
        let c = [(p[0] + q[0] + r[0]) / 3.0, (p[1] + q[1] + r[1]) / 3.0];
        if !board.contain(c) {
            continue;
        }
        let cross = (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
        tris.push(if cross < 0.0 { [v[0], v[2], v[1]] } else { v });
    }

    let nl = layers.len();
    let mut tri_pad: Vec<Option<usize>> = vec![None; tris.len() * nl];
    let boxes: Vec<[f64; 4]> = group_ring.iter().map(|r| bbox(r)).collect();
    for (ti, t) in tris.iter().enumerate() {
        let (p, q, r) = (xy[t[0]], xy[t[1]], xy[t[2]]);
        let c = [(p[0] + q[0] + r[0]) / 3.0, (p[1] + q[1] + r[1]) / 3.0];
        // triangle inside group rings (several: groups on different layers overlap in plan); on a layer
        // it belongs to the pad of a group on that layer that covers it (see `copper_at`), else it is free
        let gs: Vec<usize> = group_ring
            .iter()
            .zip(&boxes)
            .enumerate()
            .filter(|(_, (gr, bb))| {
                c[0] >= bb[0] && c[0] <= bb[2] && c[1] >= bb[1] && c[1] <= bb[3] && in_ring(c, gr)
            })
            .map(|x| x.0)
            .collect();
        for l in 0..nl {
            tri_pad[ti * nl + l] = gs.iter().flat_map(|&g| groups[g].iter().copied()).find(|&i| copper_at(&pads[i], l, c));
        }
    }

    let mut edge_id: HashMap<(usize, usize), usize> = HashMap::new();
    let mut edges = Vec::new();
    let mut edge_tris: Vec<[Option<usize>; 2]> = Vec::new();
    let mut tri_edges = vec![[0usize; 3]; tris.len()];
    let mut vert_tris = vec![Vec::new(); xy.len()];
    for (ti, t) in tris.iter().enumerate() {
        for i in 0..3 {
            let (a, c) = (t[i], t[(i + 1) % 3]);
            let k = (a.min(c), a.max(c));
            let e = *edge_id.entry(k).or_insert_with(|| {
                edges.push([k.0, k.1]);
                edge_tris.push([None, None]);
                edges.len() - 1
            });
            if edge_tris[e][0].is_none() { edge_tris[e][0] = Some(ti) } else { edge_tris[e][1] = Some(ti) }
            tri_edges[ti][i] = e;
            vert_tris[t[i]].push(ti);
        }
    }
    let elen = edges.iter().map(|&[a, c]| dist(xy[a], xy[c])).collect();
    let mut vgrid: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (v, p) in xy.iter().enumerate() {
        vgrid.entry(((p[0] / VGRID).floor() as i64, (p[1] / VGRID).floor() as i64)).or_default().push(v);
    }
    let vsag: Vec<f64> = (0..xy.len()).map(|v| vsag_at.get(&v).copied().unwrap_or(0.0)).collect();
    let mut edge_ring = vec![u32::MAX; xy.len()];
    for (k, ring) in rings[..edge.len()].iter().enumerate() {
        for &v in ring {
            edge_ring[v] = k as u32;
        }
    }
    let mask = |ls: &mut dyn Iterator<Item = &String>| ls.filter_map(|l| lidx(l)).fold(0, |m: LayerMask, l| m | 1 << l);
    let walls = Walls {
        outline: b.outline.clone(),
        edge_clearance: b.rules.edge_clearance,
        keepouts: b
            .keepouts
            .iter()
            .map(|k| (mask(&mut k.layers.iter()), [k.no_tracks, k.no_vias], k.poly.clone(), k.net.as_deref().and_then(|n| net_names.iter().position(|x| x == n))))
            .filter(|k| k.0 != 0 && (k.1[0] || k.1[1]))
            .collect(),
        holes: b
            .pads
            .iter()
            .filter(|p| p.drill > 0.0)
            .map(|p| (p.pos, p.drill, mask(&mut layers.iter().filter(|l| !p.shapes.contains_key(*l))), net_names.iter().position(|x| *x == p.net)))
            .filter(|h| h.2 != 0)
            .collect(),
        hole_clearance: b.rules.hole_clearance,
    };
    let mut m = Mesh {
        sight: Default::default(),
        bare: Vec::new(),
        layers,
        net_names,
        xy,
        kind,
        owner,
        owner2,
        tris,
        tri_pad,
        vgroup: Vec::new(),
        groups,
        group_of,
        edges,
        edge_tris,
        tri_edges,
        vert_tris,
        elen,
        pads,
        vsag,
        site_room,
        edge_ring,
        edge_clearance: b.rules.edge_clearance,
        walls,
        vgrid,
    };
    let nl = m.layers.len();
    // a group's ring is its pads' outline in plan, over all its layers: on a layer, a vertex of it has
    // copper only where a pad of the group on that layer covers it (an exposed pad's outline on the inner
    // layers its thermal vias reach, a big pad on the back seen from the front). Of the two groups whose
    // rings meet at a vertex, the first with copper there
    m.vgroup = (0..m.xy.len())
        .flat_map(|v| {
            let m = &m;
            (0..nl).map(move |l| {
                if m.kind[v] != Kind::Pad {
                    return NONE;
                }
                [m.owner[v], m.owner2[v]]
                    .into_iter()
                    .flatten()
                    .map(|o| m.group_of[o])
                    .find(|&g| m.groups[g].iter().any(|&i| copper_at(&m.pads[i], l, m.xy[v])))
                    .map_or(NONE, |g| g as u32)
            })
        })
        .collect();
    m.bare = (0..m.xy.len())
        .map(|v| {
            (0..nl)
                .filter(|&l| match m.kind[v] {
                    Kind::Site => true,
                    Kind::Pad => m.vgroup[v * nl + l] == NONE,
                    Kind::Center => !m.pads[m.owner[v].unwrap()].on(l),
                    Kind::Outline => false,
                })
                .fold(0, |a, l| a | 1 << l)
        })
        .collect();
    Ok(m)
}

/// How far the points `pts` of a true outline stick out past each edge of `ring` (edge k: ring[k] to
/// ring[k + 1]; a point counts for its nearest edge). The exported outline holds the copper (its arcs by
/// chords outside them).
fn edge_sags(ring: &[Pt], pts: impl Iterator<Item = Pt>) -> Vec<f64> {
    let n = ring.len();
    let mut es = vec![0.0f64; n];
    for q in pts {
        if n < 2 || in_ring(q, ring) {
            continue;
        }
        let (k, d) = (0..n).map(|k| (k, seg_dist(q, ring[k], ring[(k + 1) % n]))).min_by(|x, y| x.1.total_cmp(&y.1)).unwrap();
        es[k] = es[k].max(d);
    }
    es
}

/// The sags of a pad's edges (`edge_sags`) with the graze (`geometry::GRAZE`) on them.
fn grazed(es: Vec<f64>) -> Vec<f64> {
    es.into_iter().map(|s| s + crate::geometry::GRAZE).collect()
}

/// A simplified ring moved out to hold its true outline `pts`: each side shifted out by as far as the outline
/// sticks out past it (the sagitta of a rounding arc over its chord), each corner where the shifted sides
/// beside it meet (on the bisector, as far as the larger shift, where they are near parallel). A rounded corner
/// cut by one chord leaves no copper outside the ring, so the zones at its vertices need no sag added, and the
/// sides beside it (a pad's straight flank) stay where the copper is.
fn hold_outline(ring: &[Pt], pts: impl Iterator<Item = Pt>) -> Vec<Pt> {
    let n = ring.len();
    let mut out = vec![0.0f64; n];
    for q in pts {
        if n < 3 || in_ring(q, ring) {
            continue;
        }
        let (k, d) = (0..n).map(|k| (k, seg_dist(q, ring[k], ring[(k + 1) % n]))).min_by(|x, y| x.1.total_cmp(&y.1)).unwrap();
        out[k] = out[k].max(d);
    }
    if out.iter().all(|&d| d < 1e-9) {
        return ring.to_vec();
    }
    let area: f64 = (0..n).map(|k| ring[k][0] * ring[(k + 1) % n][1] - ring[(k + 1) % n][0] * ring[k][1]).sum();
    // the outward normal of side k (counterclockwise ring: to the right of travel)
    let normal = |k: usize| {
        let (a, b) = (ring[k], ring[(k + 1) % n]);
        let l = dist(a, b).max(1e-12);
        let (nx, ny) = ((b[1] - a[1]) / l, -(b[0] - a[0]) / l);
        if area > 0.0 { [nx, ny] } else { [-nx, -ny] }
    };
    (0..n)
        .map(|k| {
            let j = (k + n - 1) % n;
            let (nj, nk) = (normal(j), normal(k));
            let (dj, dk) = (out[j], out[k]);
            // corner k on side j shifted by dj and side k shifted by dk: c + u nj + v tj = c + dk nk + w tk ...
            // solve for the point x with x·nj = c·nj + dj and x·nk = c·nk + dk
            let c = ring[k];
            let det = nj[0] * nk[1] - nj[1] * nk[0];
            if det.abs() < 0.2 {
                let d = dj.max(dk);
                let (bx, by) = (nj[0] + nk[0], nj[1] + nk[1]);
                let bl = (bx * bx + by * by).sqrt().max(1e-12);
                return [c[0] + bx / bl * d, c[1] + by / bl * d];
            }
            let (r1, r2) = (dj, dk);
            [c[0] + (r1 * nk[1] - r2 * nj[1]) / det, c[1] + (nj[0] * r2 - nk[0] * r1) / det]
        })
        .collect()
}

/// feet on the board edge are cast from pad and keepout vertices closer than this, mm
const EDGE_FEET: f64 = 10.0;
/// feet on pad sides are cast from neighbor vertices closer than this, mm
const PAD_FEET: f64 = 2.0;

/// Perpendicular feet onto the ring sides from points closer than maxd (no closer than 0.2 mm
/// to corners or to each other).
fn with_feet(ring: &[Pt], pts: &[Pt], maxd: f64) -> Vec<Pt> {
    let n = ring.len();
    let mut out = Vec::new();
    for i in 0..n {
        let (a, c) = (ring[i], ring[(i + 1) % n]);
        let d = [c[0] - a[0], c[1] - a[1]];
        let len = (d[0] * d[0] + d[1] * d[1]).sqrt();
        out.push(a);
        if len < 1e-9 {
            continue;
        }
        let mut ts: Vec<f64> = pts
            .iter()
            .filter_map(|&p| {
                let t = ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / (len * len);
                let f = [a[0] + t * d[0], a[1] + t * d[1]];
                let h = ((p[0] - f[0]).powi(2) + (p[1] - f[1]).powi(2)).sqrt();
                (t * len > 0.2 && (1.0 - t) * len > 0.2 && h < maxd).then_some(t)
            })
            .collect();
        ts.sort_by(f64::total_cmp);
        let mut last = 0.0;
        for t in ts {
            if (t - last) * len >= 0.2 {
                out.push([a[0] + t * d[0], a[1] + t * d[1]]);
                last = t;
            }
        }
    }
    out
}

/// Splits rings that cross each other (groups on different layers): crossing points and points of
/// one ring lying on a side of another go into both, with identical coordinates.
fn split_crossing(rings: &mut [Vec<Pt>]) {
    const EPS: f64 = 1e-6;
    merge_near(rings, EPS);
    let n = rings.len();
    let bbs: Vec<[f64; 4]> = rings.iter().map(|r| bbox(r)).collect();
    // insertions: (ring, side) -> (param along the side, point)
    let mut ins: HashMap<(usize, usize), Vec<(f64, Pt)>> = HashMap::new();
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &c| bbs[a][0].total_cmp(&bbs[c][0]));
    let on_side = |p: Pt, a: Pt, c: Pt| -> Option<f64> {
        let d = [c[0] - a[0], c[1] - a[1]];
        let l2 = d[0] * d[0] + d[1] * d[1];
        if l2 < 1e-18 {
            return None;
        }
        let t = ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2;
        let f = [a[0] + t * d[0], a[1] + t * d[1]];
        (t * l2.sqrt() > EPS && (1.0 - t) * l2.sqrt() > EPS && dist(p, f) < EPS).then_some(t)
    };
    for (k, &i) in order.iter().enumerate() {
        for &j in &order[k + 1..] {
            if bbs[j][0] > bbs[i][2] + EPS {
                break;
            }
            if bbs[i][1] > bbs[j][3] + EPS || bbs[j][1] > bbs[i][3] + EPS {
                continue;
            }
            let (ri, rj) = (&rings[i], &rings[j]);
            for si in 0..ri.len() {
                let (a, c) = (ri[si], ri[(si + 1) % ri.len()]);
                for sj in 0..rj.len() {
                    let (p, q) = (rj[sj], rj[(sj + 1) % rj.len()]);
                    // a point of one ring on a side of the other
                    if let Some(t) = on_side(p, a, c) {
                        ins.entry((i, si)).or_default().push((t, p));
                    }
                    if let Some(t) = on_side(a, p, q) {
                        ins.entry((j, sj)).or_default().push((t, a));
                    }
                    // a proper crossing
                    let r = [c[0] - a[0], c[1] - a[1]];
                    let s = [q[0] - p[0], q[1] - p[1]];
                    let den = r[0] * s[1] - r[1] * s[0];
                    if den.abs() < 1e-15 {
                        continue;
                    }
                    let w = [p[0] - a[0], p[1] - a[1]];
                    let t = (w[0] * s[1] - w[1] * s[0]) / den;
                    let u = (w[0] * r[1] - w[1] * r[0]) / den;
                    let (li, lj) = (dist(a, c), dist(p, q));
                    if t * li > EPS && (1.0 - t) * li > EPS && u * lj > EPS && (1.0 - u) * lj > EPS {
                        let x = [a[0] + t * r[0], a[1] + t * r[1]];
                        ins.entry((i, si)).or_default().push((t, x));
                        ins.entry((j, sj)).or_default().push((u, x));
                    }
                }
            }
        }
    }
    if ins.is_empty() {
        return;
    }
    for (ri, r) in rings.iter_mut().enumerate() {
        if !(0..r.len()).any(|s| ins.contains_key(&(ri, s))) {
            continue;
        }
        let mut out = Vec::with_capacity(r.len() + 4);
        for s in 0..r.len() {
            out.push(r[s]);
            if let Some(v) = ins.get_mut(&(ri, s)) {
                v.sort_by(|a, b| a.0.total_cmp(&b.0));
                for &(_, x) in v.iter() {
                    if out.last().is_none_or(|&l: &Pt| dist(l, x) > EPS) && dist(x, r[(s + 1) % r.len()]) > EPS {
                        out.push(x);
                    }
                }
            }
        }
        *r = out;
    }
    // crossings of several rings through one point, each pair's a hair from the others'
    merge_near(rings, EPS);
}

/// Points of different rings closer than eps are one point (each ring's from its own boolean op, a
/// crossing computed per pair of sides): else two vertices a hair apart cross each other's sides.
fn merge_near(rings: &mut [Vec<Pt>], eps: f64) {
    let mut seen: HashMap<(i64, i64), Vec<Pt>> = HashMap::new();
    let cell = |q: Pt| ((q[0] / eps).floor() as i64, (q[1] / eps).floor() as i64);
    for r in rings.iter_mut() {
        for q in r.iter_mut() {
            let (cx, cy) = cell(*q);
            let near = (cx - 1..=cx + 1).flat_map(|x| (cy - 1..=cy + 1).map(move |y| (x, y))).flat_map(|k| seen.get(&k).into_iter().flatten()).find(|&&p| dist(p, *q) < eps).copied();
            match near {
                Some(p) => *q = p,
                None => seen.entry((cx, cy)).or_default().push(*q),
            }
        }
        r.dedup();
        while r.len() > 1 && r.first() == r.last() {
            r.pop();
        }
    }
}

/// How far a simplified pad or keepout ring may leave the true one (mm). The ring is then moved out to hold the
/// true one, its corners farther yet: a round 1.78 mm pin was 22 um too wide at 0.04, and two wires with 25 um to
/// spare did not pass between two pins.
const SIMPLIFY: f64 = 0.015;

/// The outer contours of a keepout area within the board, the board shrunk by half the edge clearance (at
/// least 1 um): an area drawn over the board edge or a cutout would cross its rings, and no track fits
/// between them there anyway.
fn clip_to_board(b: &Board, area: &[crate::board::Poly]) -> Vec<Vec<Pt>> {
    use geo::{Buffer, BooleanOps, Coord, LineString, MultiPolygon, Polygon};
    use geo::algorithm::buffer::{BufferStyle, LineJoin};
    let ls = |r: &Vec<Pt>| -> LineString<f64> { r.iter().map(|p| Coord { x: p[0], y: p[1] }).collect() };
    let mp = |ps: &[crate::board::Poly]| MultiPolygon(ps.iter().map(|p| Polygon::new(ls(&p[0]), p[1..].iter().map(ls).collect())).collect());
    // past the tolerance of the simplification that follows (a simplified ring may move that far out)
    let inset = (b.rules.edge_clearance / 2.0).max(SIMPLIFY + 0.01);
    let board = mp(&b.outline).buffer_with_style(BufferStyle::new(-inset).line_join(LineJoin::Miter(10.0)));
    // the clipping rounds (about 1e-8): a point on the area's own outline goes back onto it (onto its vertex,
    // else its side)
    let sides: Vec<(Pt, Pt)> = area.iter().flatten().flat_map(|r| (0..r.len()).map(move |k| (r[k], r[(k + 1) % r.len()]))).collect();
    let snap = |q: Pt| {
        if let Some(&(o, _)) = sides.iter().find(|(o, _)| dist(*o, q) < 1e-6) {
            return o;
        }
        sides.iter().find(|(a, c)| seg_dist(q, *a, *c) < 1e-6 && dist(*a, *c) > 1e-12).map_or(q, |&(a, c)| {
            let (dx, dy) = (c[0] - a[0], c[1] - a[1]);
            let t = ((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / (dx * dx + dy * dy);
            [a[0] + t * dx, a[1] + t * dy]
        })
    };
    mp(area)
        .intersection(&board)
        .0
        .iter()
        .map(|p| open_ring(&p.exterior().coords().map(|c| snap([c.x, c.y])).collect::<Vec<_>>()))
        .filter(|r| r.len() >= 3)
        .collect()
}

/// No group (`Mesh::vgroup`).
const NONE: u32 = u32::MAX;

/// Is point q copper of pad p on layer l: inside its ring, or off it by no more than a group's ring is off
/// its pads' (simplified by RING_TOL; a triangle in the seam of two touching pads).
fn copper_at(p: &Pad, l: usize, q: Pt) -> bool {
    p.on(l) && (in_ring(q, &p.ring) || ring_dist(q, &p.ring) <= RING_TOL)
}

/// Tolerance of the pads' rings: the true outline lies up to this outside a ring's edges (the sag,
/// `Mesh::vsag`).
pub const RING_TOL: f64 = 0.01;

fn union_mp<'a>(rs: impl Iterator<Item = &'a [Pt]>) -> geo::MultiPolygon<f64> {
    use geo::{BooleanOps, Coord, LineString, MultiPolygon, Polygon};
    let mut acc: Option<MultiPolygon<f64>> = None;
    for r in rs {
        let ls: LineString<f64> = r.iter().map(|p| Coord { x: p[0], y: p[1] }).collect();
        let mp = MultiPolygon(vec![Polygon::new(ls, vec![])]);
        acc = Some(match acc {
            None => mp,
            Some(a) => a.union(&mp),
        });
    }
    acc.unwrap()
}

/// Is the union of two rings one piece.
fn one_piece(a: &Vec<Pt>, c: &Vec<Pt>) -> bool {
    union_mp([a.as_slice(), c.as_slice()].into_iter()).0.len() == 1
}

/// A ring cut to inside another: its pieces.
fn clip_ring(r: &[Pt], by: &[Pt]) -> Vec<Vec<Pt>> {
    use geo::{BooleanOps, Coord, LineString, Polygon};
    let poly = |r: &[Pt]| Polygon::new(r.iter().map(|p| Coord { x: p[0], y: p[1] }).collect::<LineString<f64>>(), vec![]);
    poly(r).intersection(&poly(by)).0.iter().map(|p| exact(p.exterior(), &[r, by])).filter(|r| r.len() >= 3).collect()
}

/// A boolean op's ring with the points of its inputs as they were: it moves them by ~1e-7, and a vertex a
/// hair off its pad's outline lies inside or outside it (a half-cut from the corner crosses the pad's own side).
fn exact(ls: &geo::LineString<f64>, src: &[&[Pt]]) -> Vec<Pt> {
    const EPS: f64 = 1e-6;
    let mut out: Vec<Pt> = Vec::new();
    for c in ls.coords() {
        let q = [c.x, c.y];
        let q = src.iter().flat_map(|r| r.iter()).copied().find(|&p| dist(p, q) < EPS).unwrap_or(q);
        if out.last() != Some(&q) {
            out.push(q);
        }
    }
    while out.len() > 1 && out.first() == out.last() {
        out.pop();
    }
    out
}

fn union_rings<'a>(rs: impl Iterator<Item = &'a Vec<Pt>>) -> Vec<Pt> {
    let rs: Vec<&[Pt]> = rs.map(|r| r.as_slice()).collect();
    // a group joins pads pairwise in one piece, so its union is one
    let mp = union_mp(rs.iter().copied());
    debug_assert_eq!(mp.0.len(), 1);
    simplify_ring(&exact(mp.0[0].exterior(), &rs), RING_TOL)
}
