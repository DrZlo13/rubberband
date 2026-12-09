// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Triangulation of the board shared by all copper layers.
//!
//! Vertices: pad corners, pad centers (terminals), outline corners and the via-site grid. Pad
//! and outline edges are triangulation constraints. A triangle inside a pad on its layer
//! belongs to that pad: only the pad's own net may enter it. The mesh is immutable and shared
//! between threads (`Arc<Mesh>`).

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
    /// index of the pad in `board.pads`
    pub src: usize,
    /// how far the true outline sticks out past the simplified ring (added to the clearance)
    pub sag: f64,
}

impl Pad {
    pub fn on(&self, l: usize) -> bool {
        self.layers & (1 << l) != 0
    }
}

pub struct Mesh {
    pub layers: Vec<String>,
    pub net_names: Vec<String>,
    pub xy: Vec<Pt>,
    pub kind: Vec<Kind>,
    /// pad of the vertex (Pad/Center)
    pub owner: Vec<Option<usize>>,
    /// counterclockwise triangles in board coordinates
    pub tris: Vec<[usize; 3]>,
    /// pad of a triangle on a layer: tri_pad[t * nl + l] (see [`Mesh::pad_at`])
    pub tri_pad: Vec<Option<usize>>,
    /// groups of overlapping pads (opposite board sides): one ring per group in the mesh
    pub groups: Vec<Vec<usize>>,
    pub group_of: Vec<usize>,
    pub edges: Vec<[usize; 2]>,
    pub edge_tris: Vec<[Option<usize>; 2]>,
    /// edge i of a triangle joins tris[t][i] and tris[t][(i+1)%3]
    pub tri_edges: Vec<[usize; 3]>,
    pub vert_tris: Vec<Vec<usize>>,
    pub elen: Vec<f64>,
    pub pads: Vec<Pad>,
    pub edge_clearance: f64,
    /// vertices binned into VGRID mm cells, for searching vertices in a rectangle
    pub vgrid: HashMap<(i64, i64), Vec<usize>>,
}

const VGRID: f64 = 1.0;

impl Mesh {
    /// Vertices in the rectangle [x0, x1] × [y0, y1] (by cells, so up to one cell extra).
    pub fn verts_near(&self, x0: f64, y0: f64, x1: f64, y1: f64) -> impl Iterator<Item = usize> + '_ {
        let (cx0, cy0, cx1, cy1) = ((x0 / VGRID).floor() as i64, (y0 / VGRID).floor() as i64, (x1 / VGRID).floor() as i64, (y1 / VGRID).floor() as i64);
        (cx0..=cx1).flat_map(move |x| (cy0..=cy1).flat_map(move |y| self.vgrid.get(&(x, y)).into_iter().flatten().copied()))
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

pub struct MeshOptions {
    pub site_step: f64,
    pub site_margin: f64,
    /// farther than this from pads (mm), via sites are sparser: every `site_far`-th grid point
    pub site_near: f64,
    pub site_far: usize,
}

impl Default for MeshOptions {
    fn default() -> Self {
        MeshOptions { site_step: 1.0, site_margin: 0.55, site_near: 3.0, site_far: 3 }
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

    // the edge is not just outline corners: also perpendicular feet from pad vertices onto its
    // sides (up to EDGE_FEET mm). Otherwise the shortest "pad to edge" cut is missing among
    // vertex-to-vertex cuts, and the topology cannot see that a trace does not fit by the edge
    let outline = with_edge_feet(&open_ring(&b.outline[0][0]), b);
    rings.push(outline.iter().map(|&p| add(&mut xy, p, Kind::Outline, None)).collect());

    let pad_clear = rules::pad_clearances(b);
    let mut pads: Vec<Pad> = Vec::new();
    let mut src: Vec<usize> = Vec::new(); // board pad
    for (i, p) in b.pads.iter().enumerate() {
        let Some((_, shp)) = p.shapes.iter().next() else { continue };
        let ring = simplify_ring(&shp[0][0], 0.04);
        // how far the true outline (on all layers) sticks out past the simplified ring: the
        // sagitta of a rounding arc over its chord. Added to the pad clearance, so a track
        // tangent to the vertex circles keeps at least the clearance from the arc
        let sag = p
            .shapes
            .values()
            .flat_map(|polys| polys.iter())
            .flat_map(|poly| poly[0].iter())
            .filter(|&&q| !in_ring(q, &ring))
            .map(|&q| ring_dist(q, &ring))
            .fold(0.0, f64::max)
            // the exported outline is inscribed in the arcs (ERROR_INSIDE): KiCad measures to
            // the arcs, which lie farther out
            + ARC_ERR;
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
        });
        src.push(i);
    }
    // overlapping or touching pads (top and bottom at the same spot) form one ring in the mesh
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
            if rings_overlap(&pads[a].ring, &pads[c].ring) || rings_dist(&pads[a].ring, &pads[c].ring) < 1e-3 {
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
    // via sites: a grid, no closer than site_margin to pads and edge+0.4 to the board edge;
    // beyond site_near from pads only every site_far-th grid point (a dense grid over empty
    // space only bloats the search)
    let mut site_pts: Vec<Pt> = Vec::new();
    let ob = bbox(&outline);
    let edge_keep = b.rules.edge_clearance + 0.4;
    let m = opt.site_margin;
    let reach = m.max(opt.site_near);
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
    let far = opt.site_far.max(1);
    let empty = Vec::new();
    let mut ix = 0usize;
    let mut x = ob[0] + opt.site_step / 2.0;
    while x < ob[2] {
        let mut iy = 0usize;
        let mut y = ob[1] + opt.site_step / 2.0;
        while y < ob[3] {
            let q = [x, y];
            let near_pads = buckets.get(&(cx(x), cy(y))).unwrap_or(&empty);
            let bdist = |p: &Pad| {
                let dx = (p.bbox[0] - q[0]).max(q[0] - p.bbox[2]).max(0.0);
                let dy = (p.bbox[1] - q[1]).max(q[1] - p.bbox[3]).max(0.0);
                dx.hypot(dy)
            };
            let lattice = ix % far == 0 && iy % far == 0;
            let wanted = lattice || near_pads.iter().any(|&i| bdist(&pads[i]) <= opt.site_near);
            if wanted && in_ring(q, &outline) && ring_dist(q, &outline) >= edge_keep {
                let clear = near_pads.iter().map(|&i| &pads[i]).all(|p| {
                    q[0] < p.bbox[0] - m || q[0] > p.bbox[2] + m || q[1] < p.bbox[1] - m || q[1] > p.bbox[3] + m
                        || (!in_ring(q, &p.ring) && ring_dist(q, &p.ring) >= m)
                });
                if clear {
                    site_pts.push(q);
                }
            }
            y += opt.site_step;
            iy += 1;
        }
        x += opt.site_step;
        ix += 1;
    }

    let mut group_ring: Vec<Vec<Pt>> = Vec::with_capacity(groups.len());
    for g in &groups {
        group_ring.push(if g.len() == 1 { pads[g[0]].ring.clone() } else { union_rings(g.iter().map(|&i| &pads[i].ring)) });
    }
    // pad sides get more than corners: perpendicular feet from vertices of neighboring pads (as
    // on the board edge). The point of a square pad nearest a neighbor's corner is the middle of
    // a side; without a vertex there, vertex-to-vertex cuts are longer than the true clearance,
    // and the topology lets a trace into a gap it does not fit (Leiserson–Maley: point obstacles)
    let feet_grid: HashMap<(i64, i64), Vec<(usize, Pt)>> = {
        let mut g: HashMap<(i64, i64), Vec<(usize, Pt)>> = HashMap::new();
        for (gi, r) in group_ring.iter().enumerate() {
            for &q in r {
                g.entry(((q[0] / PAD_FEET).floor() as i64, (q[1] / PAD_FEET).floor() as i64)).or_default().push((gi, q));
            }
        }
        // and from via sites: a via next to a pad side is the same case
        for &q in &site_pts {
            g.entry(((q[0] / PAD_FEET).floor() as i64, (q[1] / PAD_FEET).floor() as i64)).or_default().push((usize::MAX, q));
        }
        g
    };
    for (gi, ring) in group_ring.iter_mut().enumerate() {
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
    for (gi, g) in groups.iter().enumerate() {
        rings.push(group_ring[gi].iter().map(|&q| add(&mut xy, q, Kind::Pad, Some(g[0]))).collect());
    }
    for g in &groups {
        for &i in g {
            let p = &b.pads[src[i]];
            let ring = &pads[i].ring;
            let mut c = if in_ring(p.pos, ring) { p.pos } else { centroid(ring) };
            // pad centers of a group must not coincide (top and bottom at the same spot)
            let mut k = 0;
            while g.iter().take_while(|&&j| j != i).any(|&j| dist(xy[pads[j].center], c) < 0.02) && k < 16 {
                let a = k as f64 * std::f64::consts::FRAC_PI_4;
                let d = 0.05 * (1 + k / 8) as f64;
                let q = [c[0] + d * a.cos(), c[1] + d * a.sin()];
                if in_ring(q, ring) && ring_dist(q, ring) > 0.01 {
                    c = q;
                }
                k += 1;
            }
            pads[i].center = add(&mut xy, c, Kind::Center, Some(i));
        }
    }

    // via sites go into the mesh after the centers (read earlier: they cast feet onto pad sides)
    for &q in &site_pts {
        add(&mut xy, q, Kind::Site, None);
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
        if !in_ring(c, &outline) {
            continue;
        }
        let cross = (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
        tris.push(if cross < 0.0 { [v[0], v[2], v[1]] } else { v });
    }

    let nl = layers.len();
    let mut tri_pad: Vec<Option<usize>> = vec![None; tris.len() * nl];
    for (ti, t) in tris.iter().enumerate() {
        let (p, q, r) = (xy[t[0]], xy[t[1]], xy[t[2]]);
        let c = [(p[0] + q[0] + r[0]) / 3.0, (p[1] + q[1] + r[1]) / 3.0];
        // triangle inside a group ring; on a layer it belongs to the group's pad on that layer
        // that covers it, else to any group pad on the layer (with margin), else it is free
        let Some(g) = groups.iter().zip(&group_ring).position(|(_, gr)| {
            let bb = bbox(gr);
            c[0] >= bb[0] && c[0] <= bb[2] && c[1] >= bb[1] && c[1] <= bb[3] && in_ring(c, gr)
        }) else { continue };
        for l in 0..nl {
            let on: Vec<usize> = groups[g].iter().copied().filter(|&i| pads[i].on(l)).collect();
            tri_pad[ti * nl + l] = on.iter().copied().find(|&i| in_ring(c, &pads[i].ring)).or(on.first().copied());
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
    Ok(Mesh {
        layers,
        net_names,
        xy,
        kind,
        owner,
        tris,
        tri_pad,
        groups,
        group_of,
        edges,
        edge_tris,
        tri_edges,
        vert_tris,
        elen,
        pads,
        edge_clearance: b.rules.edge_clearance,
        vgrid,
    })
}

/// Union of rings (a connected group): the outer outline.
const EDGE_FEET: f64 = 10.0;
/// largest arc error in KiCad polygons (default m_MaxError), mm
const ARC_ERR: f64 = 0.005;
/// feet on pad sides are cast from neighbor vertices closer than this, mm
const PAD_FEET: f64 = 2.0;

/// Outline with added perpendicular feet from pad vertices (closer than EDGE_FEET to a side);
/// nearby feet (< 0.2 mm from each other or from the side ends) merge into one.
fn with_edge_feet(ring: &[Pt], b: &Board) -> Vec<Pt> {
    let pts: Vec<Pt> = b.pads.iter().flat_map(|p| p.shapes.values()).flat_map(|polys| polys.iter()).flat_map(|poly| poly[0].iter().copied()).collect();
    with_feet(ring, &pts, EDGE_FEET)
}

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

fn union_rings<'a>(rs: impl Iterator<Item = &'a Vec<Pt>>) -> Vec<Pt> {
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
    let mp = acc.unwrap();
    let best = mp.0.iter().max_by(|a, c| {
        let ar = |p: &Polygon<f64>| geo::Area::unsigned_area(p);
        ar(a).total_cmp(&ar(c))
    }).unwrap();
    let ring: Vec<Pt> = best.exterior().coords().map(|c| [c.x, c.y]).collect();
    simplify_ring(&open_ring(&ring), 0.01)
}
