// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Geometry from topology: shortest path of a trace in its topological class ("rubber thread").
//!
//! Step 1: zero-width funnel. A trace on a layer runs from a vertex through a
//! sequence of triangulation edges to a vertex; each crossed edge is a "portal" between two
//! obstacle vertices. The shortest path through these portals wraps obstacles at their vertices.
//!
//! Step 2: inflation by stacks (`inflate_stack`). For a trace and each vertex near its thread,
//! what lies between them is given by the threads crossing the vertex-thread segment. Vertex circle:
//! side, radius (vertex core + widths and clearances of traces between + half width), path place.
//! The trace is pulled taut around its circles (funnel over circles, then insert touched ones)
//! independently of others; consistent radii give concentric arcs and parallel neighbor segments.
//! Neck-down to min width at pins: `inflate`, for nets with remaining violations.

use std::collections::HashMap;

use crate::board::Pt;
use crate::geom::{dist, lerp};
use crate::mesh::Kind;
use crate::router::{Router, S};

fn cross(o: Pt, a: Pt, b: Pt) -> f64 {
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
}

/// Shortest path from `start` to `end` through portals `portals` (left, right end along travel).
pub fn funnel(start: Pt, portals: &[(Pt, Pt)], end: Pt) -> Vec<Pt> {
    let mut ps: Vec<(Pt, Pt)> = Vec::with_capacity(portals.len() + 2);
    ps.push((start, start));
    ps.extend_from_slice(portals);
    ps.push((end, end));
    funnel_idx(&ps).into_iter().map(|(i, side)| if side == 0 { ps[i].0 } else { ps[i].1 }).collect()
}

/// Funnel over portals `ps` (first and last are points): path corners as (portal index, 0 = left end,
/// 1 = right), including start and end.
pub(crate) fn funnel_idx(ps: &[(Pt, Pt)]) -> Vec<(usize, u8)> {
    let n = ps.len();
    let mut out = vec![(0usize, 0u8)];
    let start = ps[0].0;
    let (mut apex, mut left, mut right) = (start, start, start);
    let (mut li, mut ri) = (0usize, 0usize);
    let mut i = 1;
    while i < n {
        let (pl, pr) = ps[i];
        // right boundary; an end coinciding with the funnel apex changes nothing; a side coinciding
        // with the apex is undefined, so comparison against it is skipped
        if pr != apex && (right == apex || cross(apex, right, pr) >= 0.0) {
            if left == apex || cross(apex, left, pr) < 0.0 {
                right = pr;
                ri = i;
            } else {
                // right crossed left: the left point is a new path corner
                out.push((li, 0));
                apex = left;
                right = apex;
                ri = li;
                i = li + 1;
                continue;
            }
        }
        // left boundary
        if pl != apex && (left == apex || cross(apex, left, pl) <= 0.0) {
            if right == apex || cross(apex, right, pl) > 0.0 {
                left = pl;
                li = i;
            } else {
                out.push((ri, 1));
                apex = right;
                left = apex;
                li = ri;
                i = ri + 1;
                continue;
            }
        }
        i += 1;
    }
    if out.last().map(|x| x.0) != Some(n - 1) {
        out.push((n - 1, 0));
    }
    out
}

/// Trace section on one layer: from vertex v0 through edges (edge, key, triangle) to v1.
pub(crate) struct Run {
    pub(crate) net: usize,
    pub(crate) l: usize,
    pub(crate) v0: usize,
    pub(crate) v1: usize,
    edges: Vec<(usize, f64, usize)>,
    /// net path and path window k0..k1 (states k0..=k1), for topology pass chords
    pi: usize,
    k0: usize,
    k1: usize,
}

pub(crate) fn runs(r: &Router) -> Vec<Run> {
    let mut out = Vec::new();
    for (net, paths) in r.paths.iter().enumerate() {
        for (pi, st) in paths.iter().enumerate() {
            let mut k = 0;
            while k < st.len() {
                let S::V { l, v, .. } = st[k] else {
                    k += 1;
                    continue;
                };
                let mut edges = Vec::new();
                let mut j = k + 1;
                while j < st.len() {
                    match st[j] {
                        S::E { e, key, t, .. } => {
                            edges.push((e as usize, f64::from_bits(key), t as usize));
                            j += 1;
                        }
                        S::V { .. } => break,
                    }
                }
                if j >= st.len() {
                    break;
                }
                let S::V { l: l2, v: v2, .. } = st[j] else { unreachable!() };
                if l2 == l && (v2 != v || !edges.is_empty()) {
                    out.push(Run { net, l: l as usize, v0: v as usize, v1: v2 as usize, edges, pi, k0: k, k1: j });
                }
                k = j;
            }
        }
    }
    out
}

/// Portal of an edge along travel: (left end, right end) and which vertex is on the left.
pub(crate) fn portal_sides(r: &Router, e: usize, t: usize) -> (usize, usize) {
    let m = &r.m;
    let [a, b] = m.edges[e];
    let c = m.tris[t].iter().copied().find(|&x| x != a && x != b).unwrap();
    // t is left of a->b: we go left across the edge, a is on the left along travel
    if cross(m.xy[a], m.xy[b], m.xy[c]) > 0.0 {
        (a, b)
    } else {
        (b, a)
    }
}

/// Rubber threads of all traces (zero width): (net, layer, polyline).
pub fn rubber(r: &Router) -> Vec<(usize, usize, Vec<Pt>)> {
    let m = &r.m;
    let check = cfg!(debug_assertions) || std::env::var("RB_CHECK").is_ok();
    runs(r)
        .into_iter()
        .map(|run| {
            let portals: Vec<(Pt, Pt)> = run
                .edges
                .iter()
                .map(|&(e, _, t)| {
                    let (a, b) = portal_sides(r, e, t);
                    (m.xy[a], m.xy[b])
                })
                .collect();
            let pts = funnel(m.xy[run.v0], &portals, m.xy[run.v1]);
            if check {
                let bad = portals.iter().filter(|&&(a, b)| !pts.windows(2).any(|w| touches(w[0], w[1], a, b))).count();
                if bad > 0 {
                    eprintln!("rubber: net {} layer {}: {bad} of {} portals missed", m.net_names[run.net], run.l, portals.len());
                }
            }
            (run.net, run.l, pts)
        })
        .collect()
}

/// Path node: circle with center c and signed radius s (+: circle left of travel, path wraps it
/// counterclockwise; -: right; 0: point); id says which vertex and side.
#[derive(Clone, Copy)]
pub(crate) struct Nd {
    pub(crate) c: Pt,
    pub(crate) s: f64,
    pub(crate) id: usize,
    /// vertex of the circle (usize::MAX: a path end)
    pub(crate) v: usize,
}

/// Common tangent from circle a to circle b: tangent points on a and on b. If there is no
/// tangent (circles nested), the line of centers shifted along the normal.
fn tangent(a: Nd, b: Nd) -> (Pt, Pt) {
    let dx = [b.c[0] - a.c[0], b.c[1] - a.c[1]];
    let len = dx[0].hypot(dx[1]);
    if len < 1e-12 {
        return (a.c, b.c);
    }
    let psi = dx[1].atan2(dx[0]);
    let q = (-(b.s - a.s) / len).clamp(-1.0, 1.0);
    let th = psi + q.asin();
    let n = [th.sin(), -th.cos()];
    ([a.c[0] + a.s * n[0], a.c[1] + a.s * n[1]], [b.c[0] + b.s * n[0], b.c[1] + b.s * n[1]])
}

pub(crate) fn seg_dist(c: Pt, a: Pt, b: Pt) -> f64 {
    let ab = [b[0] - a[0], b[1] - a[1]];
    let l2 = ab[0] * ab[0] + ab[1] * ab[1];
    let t = if l2 < 1e-18 { 0.0 } else { (((c[0] - a[0]) * ab[0] + (c[1] - a[1]) * ab[1]) / l2).clamp(0.0, 1.0) };
    dist(c, [a[0] + t * ab[0], a[1] + t * ab[1]])
}

fn cross2(a: Pt, b: Pt) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

/// Arc angle on the node circle from t_in to t_out in travel direction (+ counterclockwise).
fn arc_sweep(nd: Nd, t_in: Pt, t_out: Pt) -> f64 {
    let c = nd.c;
    let a0 = (t_in[1] - c[1]).atan2(t_in[0] - c[0]);
    let a1 = (t_out[1] - c[1]).atan2(t_out[0] - c[0]);
    let tau = std::f64::consts::TAU;
    let sw = if nd.s > 0.0 { (a1 - a0).rem_euclid(tau) } else { -(a0 - a1).rem_euclid(tau) };
    // almost a full turn: these are tangents meeting at a point in reverse order due to rounding
    if sw.abs() > tau - 0.05 {
        0.0
    } else {
        sw
    }
}

/// Polyline over nodes: tangents between circles and arcs on them (chord vertices on the
/// circumscribed circle so chords do not cut inside).
#[allow(dead_code)]
fn disk_path(nodes: &[Nd]) -> Vec<Pt> {
    disk_path_ex(nodes).0
}

/// Same, plus for each point the index of the node (in the input list) it belongs to, and
/// the remaining nodes.
fn disk_path_ex(nodes: &[Nd]) -> (Vec<Pt>, Vec<usize>, Vec<Nd>) {
    disk_path_pin(nodes, &[])
}

/// With nodes `pin` that are never removed (the path without them enters them): a reverse arc on such
/// a node becomes a kink at the tangent points.
pub(crate) fn disk_path_pin(nodes: &[Nd], pin: &[usize]) -> (Vec<Pt>, Vec<usize>, Vec<Nd>) {
    disk_path_keep(nodes, pin, &|_, _, _, _, _| false)
}

/// As `disk_path_pin`; `keep(a, k, b, p, q)` (indices into `nodes`, the bypass tangent p→q from a to b) may veto
/// removing node k: the bypass would change the wire's homotopy.
pub(crate) fn disk_path_keep(nodes: &[Nd], pin: &[usize], keep: &dyn Fn(usize, usize, usize, Pt, Pt) -> bool) -> (Vec<Pt>, Vec<usize>, Vec<Nd>) {
    // a node whose arc exceeds half a turn is not touched by the path (tangent to the neighboring
    // node passes by it): remove it and recompute
    let mut nodes = nodes.to_vec();
    let mut orig: Vec<usize> = (0..nodes.len()).collect();
    // neighboring nodes on opposite sides of the path whose circles touch or overlap have no inner
    // tangent (or it degenerates and the arc becomes a full turn): shrink them, leaving a gap
    for _ in 0..3 {
        for k in 0..nodes.len().saturating_sub(1) {
            let (a, b) = (nodes[k], nodes[k + 1]);
            if a.s * b.s >= 0.0 {
                continue;
            }
            let d = dist(a.c, b.c);
            let sum = a.s.abs() + b.s.abs();
            let lim = (d - 1e-3).max(0.0);
            if sum > lim {
                let q = lim / sum;
                nodes[k].s *= q;
                nodes[k + 1].s *= q;
            }
        }
    }
    let tans = loop {
        let tans: Vec<(Pt, Pt)> = nodes.windows(2).map(|w| tangent(w[0], w[1])).collect();
        // of such nodes remove the one the detour passes with the largest margin (greedily taking
        // the first in a tight gap may remove the wrong one, and the needed one turns out "needed")
        let bad = (1..nodes.len().saturating_sub(1))
            .filter_map(|k| {
                let nd = nodes[k];
                let sw = arc_sweep(nd, tans[k - 1].1, tans[k].0).abs();
                let tau = std::f64::consts::TAU;
                if nd.s.abs() < 1e-9 || sw <= std::f64::consts::PI || pin.contains(&nd.id) && tau - sw < PIN_REV {
                    return None;
                }
                // removal allowed only if the tangent past the node stays outside its circle and on the right side
                let (a, b) = tangent(nodes[k - 1], nodes[k + 1]);
                let side = cross2([b[0] - a[0], b[1] - a[1]], [nd.c[0] - a[0], nd.c[1] - a[1]]);
                let margin = seg_dist(nd.c, a, b) - nd.s.abs();
                // small reverse turn: the node is not really wrapped (near touch), its detour
                // may graze the circle by microns
                let small = tau - sw < 0.6;
                let tol = if small { 0.005 } else { 1e-6 };
                if keep(orig[k - 1], orig[k], orig[k + 1], a, b) {
                    return None;
                }
                (margin >= -tol && (side * nd.s > 0.0 || small)).then_some((margin, k))
            })
            .max_by(|x, y| x.0.total_cmp(&y.0))
            .map(|x| x.1);
        match bad {
            Some(k) => {
                if dbg_flags().rm {
                    eprintln!("rm node {:?} s {:.4} sweep {:.3}", nodes[k].c, nodes[k].s, arc_sweep(nodes[k], tans[k - 1].1, tans[k].0));
                }
                nodes.remove(k);
                orig.remove(k);
            }
            None => break tans,
        }
    };
    let mut pts = vec![tans[0].0];
    let mut own = vec![orig[0]];
    for k in 1..nodes.len() {
        let t_in = tans[k - 1].1;
        pts.push(t_in);
        own.push(orig[k]);
        if k + 1 == nodes.len() {
            break;
        }
        let nd = nodes[k];
        let r = nd.s.abs();
        if r < 1e-9 {
            continue;
        }
        let t_out = tans[k].0;
        let c = nd.c;
        let a0 = (t_in[1] - c[1]).atan2(t_in[0] - c[0]);
        let sw = arc_sweep(nd, t_in, t_out);
        let sw = if pin.contains(&nd.id) && std::f64::consts::TAU - sw.abs() < PIN_REV { 0.0 } else { sw };
        if dbg_flags().sw && sw.abs() > 3.0 {
            let (a, b) = tangent(nodes[k - 1], nodes[k + 1]);
            eprintln!("bigarc {:.3?} s {:.4} sweep {:.3} pin {} margin {:.4}", nd.c, nd.s, sw, pin.contains(&nd.id), seg_dist(nd.c, a, b) - r);
        }
        if sw.abs() < 1e-9 {
            pts.push(t_out);
            own.push(orig[k]);
            continue;
        }
        // every trace keeps to a band EPS wide at its vertex (the circle radius is the top of it): the arc is a
        // polygon inscribed in the circle with chords no closer than r - EPS; stacks count a band per trace
        let half = ((r - EPS).max(0.0) / r).acos().max(1e-3);
        let steps = (sw.abs() / (2.0 * half)).ceil().max(1.0) as usize;
        let rr = r;
        for j in 1..=steps {
            let a = a0 + sw * (j as f64 - 0.5) / steps as f64;
            pts.push([c[0] + rr * a.cos(), c[1] + rr * a.sin()]);
            own.push(orig[k]);
        }
        pts.push(t_out);
        own.push(orig[k]);
    }
    (pts, own, nodes)
}

/// Funnel over circles: portals `np` are pairs (left node, s >= 0; right, s <= 0), first and last are
/// start and end points. Funnel sides are tangents from the current corner (node) to circles; their
/// directions are compared. Path corners: (portal index, 0 = left, 1 = right).
fn disk_funnel(np: &[(Nd, Nd)]) -> Vec<(usize, u8)> {
    let n = np.len();
    let mut out = vec![(0usize, 0u8)];
    let dir = |a: Nd, b: Nd| {
        let (p, q) = tangent(a, b);
        [q[0] - p[0], q[1] - p[1]]
    };
    // tangent from the corner to node b passes through circle x
    let blocks = |a: Nd, b: Nd, x: Nd| {
        let (p, q) = tangent(a, b);
        x.s.abs() > 1e-9 && seg_dist(x.c, p, q) < x.s.abs() - 1e-6
    };
    let mut apex = np[0].0;
    let (mut li, mut ri) = (0usize, 0usize);
    let (mut ln, mut rn) = (apex, apex);
    let mut i = 1;
    let mut guard = 0;
    while i < n {
        guard += 1;
        if guard > 20 * n + 100 {
            break;
        }
        let (pl, pr) = np[i];
        if dbg_flags().df {
            eprintln!("df i{i} apex {} ln {} rn {}", apex.id, ln.id, rn.id);
        }
        // right side
        if pr.id != apex.id {
            let dn = dir(apex, pr);
            let tighter = rn.id == apex.id || cross2(dir(apex, rn), dn) >= 0.0;
            if tighter {
                if ln.id == apex.id || cross2(dir(apex, ln), dn) < 0.0 {
                    rn = pr;
                    ri = i;
                } else if blocks(apex, ln, pr) {
                    // path to the left corner passes through the new circle: wrap that one first
                    out.push((i, 1));
                    apex = pr;
                    (ln, rn) = (apex, apex);
                    (li, ri) = (i, i);
                    i += 1;
                    continue;
                } else {
                    out.push((li, 0));
                    apex = ln;
                    rn = apex;
                    ri = li;
                    i = li + 1;
                    continue;
                }
            }
        }
        if pl.id != apex.id {
            let dn = dir(apex, pl);
            let tighter = ln.id == apex.id || cross2(dir(apex, ln), dn) <= 0.0;
            if tighter {
                if rn.id == apex.id || cross2(dir(apex, rn), dn) > 0.0 {
                    ln = pl;
                    li = i;
                } else if blocks(apex, rn, pl) {
                    out.push((i, 0));
                    apex = pl;
                    (ln, rn) = (apex, apex);
                    (li, ri) = (i, i);
                    i += 1;
                    continue;
                } else {
                    out.push((ri, 1));
                    apex = rn;
                    ln = apex;
                    li = ri;
                    i = ri + 1;
                    continue;
                }
            }
        }
        i += 1;
    }
    if out.last().map(|x| x.0) != Some(n - 1) {
        out.push((n - 1, 0));
    }
    out
}

/// Largest reverse turn on a pinned node, rad (kink instead of detour).
const PIN_REV: f64 = 0.15;

struct DbgFlags {
    df: bool,
    rm: bool,
    sw: bool,
}

/// Debug flags for inner loops: environment variables are read once.
fn dbg_flags() -> &'static DbgFlags {
    static F: std::sync::OnceLock<DbgFlags> = std::sync::OnceLock::new();
    F.get_or_init(|| DbgFlags { df: std::env::var("RB_DEBUG_DF").is_ok(), rm: std::env::var("RB_DEBUG_RM").is_ok(), sw: std::env::var("RB_DEBUG_SW").is_ok() })
}

use crate::router::EPS;

/// Track: net, layer, width, polyline.
pub struct Track {
    pub net: usize,
    pub layer: usize,
    pub width: f64,
    pub pts: Vec<Pt>,
}

#[derive(Default, Debug)]
pub struct InflateStats {
    /// portals where traces did not fit with offsets (squeezed to a point)
    pub squeezed: usize,
    /// largest space deficit between circles on opposite sides of the corridor, mm
    pub deficit: f64,
    /// nets of squeezed portals: own and stacks of both walls (topology fitted their cuts, possibly
    /// only with neck-down, so enable it)
    pub squeezed_nets: Vec<usize>,
}

/// Vertex clearance for a net: own pad, own via and empty space are not obstacles.
fn own_clr(r: &Router, v: usize, l: usize, net: usize) -> f64 {
    let m = &r.m;
    match m.kind[v] {
        Kind::Center => 0.0,
        Kind::Pad => {
            let g = m.group_on(v, l);
            let on: Vec<_> = m.groups[g].iter().map(|&p| &m.pads[p]).filter(|p| p.on(l)).collect();
            if on.is_empty() {
                // no pad on this layer: empty space (half clearance, see vertex_core)
                return 0.0;
            }
            if on.iter().all(|p| p.net == Some(net)) {
                0.0
            } else {
                r.vclr_for(v, l, net)
            }
        }
        Kind::Site => {
            if r.vias[v] == Some(net as u32) {
                0.0
            } else {
                r.vclr_for(v, l, net)
            }
        }
        Kind::Outline => r.vclr(v, l),
    }
}

/// Distance from a vertex to the copper edge of a trace of net `net`: foreign obstacle, its clearance;
/// own pad or via, 0 (trace copper touches the corner without sticking past it); empty space,
/// half clearance (traces on opposite sides of a free vertex diverge by the full clearance).
pub(crate) fn vertex_core(r: &Router, v: usize, l: usize, net: usize) -> f64 {
    let c = own_clr(r, v, l, net);
    if c > 0.0 {
        return c;
    }
    let m = &r.m;
    let empty_pad = |v: usize| {
        let g = m.group_on(v, l);
        !m.groups[g].iter().any(|&p| m.pads[p].on(l))
    };
    match m.kind[v] {
        Kind::Site if r.vias[v].is_none() => 0.0,
        Kind::Pad if empty_pad(v) => 0.0,
        Kind::Center if !m.pads[m.owner[v].unwrap()].on(l) => 0.0,
        _ => 0.0,
    }
}


/// Tracks with width and clearances from topology.
pub fn inflate(r: &Router) -> (Vec<Track>, InflateStats) {
    // neck-down only where needed: first all traces at working width, then nets with violations near
    // their neck-down zones (within 1.5 mm of courtyard) get it enabled, and layout is redone
    // the core lays out with the widths the topology and the cut test used (neck-down at pins wherever a
    // net has a zone): turning it off here would make zones wider than the cuts that admitted them
    if r.net_zones.iter().all(|z| z.is_empty()) || geom() == "core" {
        return inflate_with(r).0;
    }
    let mode = std::env::var("RB_NECK").unwrap_or_default();
    let mut rr = r.clone();
    let nn = r.width.len();
    rr.neck_on = Some(vec![mode == "all"; nn]);
    let mut best = None;
    for _ in 0..4 {
        let (res, pairs) = inflate_with(&rr);
        let on = rr.neck_on.as_mut().unwrap();
        let mut ch = false;
        // squeezed portal: topology fitted the cut with neck-down at pins (w_at), the layout used working
        // width; portal nets with a neck-down zone get it enabled (the violation may involve a pad
        // that track pairs do not see)
        for &n in &res.1.squeezed_nets {
            if !on[n] && !r.net_zones[n].is_empty() {
                on[n] = true;
                ch = true;
            }
        }
        for (nets, segs) in pairs {
            for (n, (a, b)) in nets.into_iter().zip(segs) {
                if on[n] || r.net_zones[n].is_empty() {
                    continue;
                }
                // net with a neck-down zone in violation: neck-down at its pins changes the further course too (fan
                // from a pin row diverges right at the body), so enable it wherever the violation is;
                // a segment at the violation touching the zone, all the more
                let _ = (a, b);
                {
                    on[n] = true;
                    ch = true;
                }
            }
        }
        if std::env::var("RB_DEBUG_NECK").is_ok() {
            eprintln!("neck round: {} nets on, changed {ch}", on.iter().filter(|&&x| x).count());
        }
        best = Some(res);
        if !ch || mode == "all" {
            break;
        }
    }
    best.unwrap()
}

pub(crate) fn tracks_from(r: &Router, out: Vec<Option<Track>>, mut tracks: Vec<Track>) -> Vec<Track> {
    // track is cut by neck-down zones: a segment touching a zone gets minimum width; so does a segment
    // at a vertex where layout treated the net as narrow (w_at): the vertex circle was laid out for a
    // narrow track. Outside courtyard a narrow track is legal (DRC minimum there is board min_track)
    let m = &r.m;
    let narrow_at = |net: usize, l: usize, a: Pt, b: Pt| -> Option<f64> {
        let wo = r.width[net];
        let reach = wo / 2.0 + r.clr.max_ww + 0.05;
        let (x0, x1) = (a[0].min(b[0]) - reach - 1.0, a[0].max(b[0]) + reach + 1.0);
        let (y0, y1) = (a[1].min(b[1]) - reach - 1.0, a[1].max(b[1]) + reach + 1.0);
        let mut w = wo;
        for v in 0..m.xy.len() {
            let c = m.xy[v];
            if c[0] < x0 || c[0] > x1 || c[1] < y0 || c[1] > y1 {
                continue;
            }
            let wv = r.w_at(net, v);
            if wv < w && seg_dist(c, a, b) < wo / 2.0 + r.vclr_for(v, l, net) + 0.05 {
                w = wv;
            }
        }
        (w < wo).then_some(w)
    };
    for t in out.into_iter().flatten() {
        let mut cur: Option<Track> = None;
        let necked = r.width[t.net] > r.w_min_net(t.net);
        for k in 0..t.pts.len().saturating_sub(1) {
            let mut w = r.w_seg(t.net, t.pts[k], t.pts[k + 1]);
            if necked && w >= r.width[t.net] {
                if let Some(wn) = narrow_at(t.net, t.layer, t.pts[k], t.pts[k + 1]) {
                    w = wn;
                }
            }
            match &mut cur {
                Some(c) if (c.width - w).abs() < 1e-9 => c.pts.push(t.pts[k + 1]),
                _ => {
                    if let Some(c) = cur.take() {
                        tracks.push(c);
                    }
                    cur = Some(Track { net: t.net, layer: t.layer, width: w, pts: vec![t.pts[k], t.pts[k + 1]] });
                }
            }
        }
        match cur {
            Some(c) => tracks.push(c),
            None => tracks.push(t),
        }
    }
    tracks
}

/// Layout geometry: the theory's construction (`theory::inflate_core`) by default; the previous layouts stay
/// for comparison (`RB_GEOM=tan`, `RB_GEOM=channel`).
fn geom() -> &'static str {
    match std::env::var("RB_GEOM").as_deref() {
        Ok("tan") => "tan",
        Ok("channel") => "channel",
        _ => "core",
    }
}

/// Layout with the given `r.neck_on`; plus remaining violations (pair nets, location).
fn inflate_with(r: &Router) -> ((Vec<Track>, InflateStats), Vec<([usize; 2], [(Pt, Pt); 2])>) {
    match geom() {
        "channel" => inflate_channel(r),
        "tan" => inflate_tan(r),
        _ => crate::theory::inflate_core(r),
    }
}

fn seg_seg(a: Pt, b: Pt, c: Pt, d: Pt) -> (f64, Pt) {
    if touches(a, b, c, d) {
        return (0.0, a);
    }
    let mut best = (seg_dist(a, c, d), a);
    for (p, q, r2) in [(b, c, d), (c, a, b), (d, a, b)] {
        let x = seg_dist(p, q, r2);
        if x < best.0 {
            best = (x, p);
        }
    }
    best
}

/// Violations by segments: (section i, section j, segment i, segment j), worst per pair.
pub(crate) fn drc_segs(r: &Router, out: &[Option<Track>]) -> Vec<(usize, usize, (Pt, Pt), (Pt, Pt))> {
    let cell = 0.5;
    let mut grid: HashMap<(usize, i64, i64), Vec<(usize, usize)>> = HashMap::new();
    for (i, t) in out.iter().enumerate() {
        let Some(t) = t else { continue };
        for k in 0..t.pts.len().saturating_sub(1) {
            let (a, b) = (t.pts[k], t.pts[k + 1]);
            // bbox with margin for width and clearance: close segments in neighboring cells are compared too
            let pad = 0.4;
            let (x0, x1) = (((a[0].min(b[0]) - pad) / cell).floor() as i64, ((a[0].max(b[0]) + pad) / cell).floor() as i64);
            let (y0, y1) = (((a[1].min(b[1]) - pad) / cell).floor() as i64, ((a[1].max(b[1]) + pad) / cell).floor() as i64);
            for x in x0..=x1 {
                for y in y0..=y1 {
                    grid.entry((t.layer, x, y)).or_default().push((i, k));
                }
            }
        }
    }
    let mut best: HashMap<(usize, usize), (f64, (Pt, Pt), (Pt, Pt))> = HashMap::new();
    for cellv in grid.values() {
        for (u, &(i, k)) in cellv.iter().enumerate() {
            for &(j, q) in &cellv[u + 1..] {
                let (ti, tj) = (out[i].as_ref().unwrap(), out[j].as_ref().unwrap());
                if ti.net == tj.net {
                    continue;
                }
                let (si, sj) = ((ti.pts[k], ti.pts[k + 1]), (tj.pts[q], tj.pts[q + 1]));
                let need = (r.w_seg(ti.net, si.0, si.1) + r.w_seg(tj.net, sj.0, sj.1)) / 2.0 + r.cw(ti.layer, ti.net, tj.net) - 0.002;
                let d = seg_seg(si.0, si.1, sj.0, sj.1).0 - need;
                if d < 0.0 {
                    let (key, a, b) = if i < j { ((i, j), si, sj) } else { ((j, i), sj, si) };
                    let e = best.entry(key).or_insert((f64::INFINITY, a, b));
                    if d < e.0 {
                        *e = (d, a, b);
                    }
                }
            }
        }
    }
    let mut v: Vec<_> = best.into_iter().map(|((i, j), (_, a, b))| (i, j, a, b)).collect();
    v.sort_by_key(|x| (x.0, x.1));
    v
}

/// Segment p-q touches or crosses segment a-b (with tolerance).
fn touches(p: Pt, q: Pt, a: Pt, b: Pt) -> bool {
    let eps = 1e-9;
    let d1 = cross(p, q, a);
    let d2 = cross(p, q, b);
    let d3 = cross(a, b, p);
    let d4 = cross(a, b, q);
    let sc = (q[0] - p[0]).hypot(q[1] - p[1]).max(1e-12);
    let sa = (b[0] - a[0]).hypot(b[1] - a[1]).max(1e-12);
    d1 * d2 <= eps * sc * sc && d3 * d4 <= eps * sa * sa
}

pub fn length(w: &[(usize, usize, Vec<Pt>)]) -> f64 {
    w.iter().map(|(_, _, p)| p.windows(2).map(|s| dist(s[0], s[1])).sum::<f64>()).sum()
}

/// Intersection of segments p0-p1 and q0-q1: (parameter on p, parameter on q), if they cross.
fn seg_x(p0: Pt, p1: Pt, q0: Pt, q1: Pt) -> Option<(f64, f64)> {
    let r = [p1[0] - p0[0], p1[1] - p0[1]];
    let s = [q1[0] - q0[0], q1[1] - q0[1]];
    let den = cross2(r, s);
    if den.abs() < 1e-15 {
        return None;
    }
    let qp = [q0[0] - p0[0], q0[1] - p0[1]];
    let t = cross2(qp, s) / den;
    let u = cross2(qp, r) / den;
    (-1e-12..=1.0 + 1e-12).contains(&t).then_some(())?;
    (-1e-12..=1.0 + 1e-12).contains(&u).then_some((t, u))
}

/// Point of a polyline nearest to c: (distance, point, segment index, path length to the point).
pub(crate) fn nearest_on(c: Pt, pl: &[Pt]) -> (f64, Pt, usize, f64) {
    let mut best = (f64::INFINITY, c, 0, 0.0);
    let mut acc = 0.0;
    for (k, w) in pl.windows(2).enumerate() {
        let ab = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
        let l2 = ab[0] * ab[0] + ab[1] * ab[1];
        let t = if l2 < 1e-18 { 0.0 } else { (((c[0] - w[0][0]) * ab[0] + (c[1] - w[0][1]) * ab[1]) / l2).clamp(0.0, 1.0) };
        let q = [w[0][0] + t * ab[0], w[0][1] + t * ab[1]];
        let d = dist(c, q);
        if d < best.0 {
            best = (d, q, k, acc + t * l2.sqrt());
        }
        acc += l2.sqrt();
    }
    best
}

/// Net of the vertex itself (pad, via): its traces at the vertex are part of the obstacle.
fn vnet_of(r: &Router, v: usize, l: usize) -> Option<usize> {
    r.vnet(v, l)
}

/// Radius of the circle of vertex v for a trace of net `net`: vertex core, then traces between (nets
/// from the vertex outward; adjacent same-net ones share copper; own-net and vertex-net traces are
/// not counted) with clearances, plus half width. Full stack (Gao et al.: rank on ray from vertex).
pub(crate) fn stack_radius(r: &Router, v: usize, l: usize, net: usize, between: impl Iterator<Item = usize>) -> f64 {
    let vnet = vnet_of(r, v, l);
    let core0 = vertex_core(r, v, l, net);
    let wi = r.w_at(net, v);
    // own net in the stack takes space only if there is a foreign one beyond it (farther from vertex):
    // our own other pass, wrapped by a foreign trace
    // the vertex's own net next to its copper leaves it and takes no space; beyond a foreign trace
    // (it comes back around one wrapping the vertex) it does
    let mut list: Vec<usize> = between.skip_while(|&n| Some(n) == vnet).collect();
    while list.last() == Some(&net) {
        list.pop();
    }
    let mut pos = 0.0;
    let mut prev: Option<(usize, f64)> = None;
    for n in list {
        if prev.is_some_and(|p| p.0 == n) {
            continue;
        }
        let w = r.w_at(n, v);
        // inner edge of each trace's band; the band of the one inside is EPS wide
        pos = match prev {
            None => vertex_core(r, v, l, n) + w / 2.0,
            Some((pn, pw)) => pos + EPS + pw / 2.0 + r.cw(l, pn, n) + w / 2.0,
        };
        prev = Some((n, w));
    }
    let rr = match prev {
        None => core0 + wi / 2.0,
        Some((pn, pw)) => (core0 + wi / 2.0).max(pos + EPS + pw / 2.0 + r.cw(l, pn, net) + wi / 2.0),
    };
    rr + EPS
}

/// Channel layout (Gao, Jerrum, Kaufmann, Mehlhorn, Rülling, Storb, 1988). For a trace the forbidden
/// region is the circles of vertices near its thread, radius toward the thread point = vertex core plus
/// the stack of traces between (rank on the ray from vertex to thread). Cross lines run along the
/// thread (on segments, and as a fan at bends); on each, vertex circles left and right set channel walls.
/// The trace is the shortest path through these portals (funnel). Walls met: cut overflowed, portal
/// squeezed to its midpoint, deficit reported.
fn inflate_channel(r: &Router) -> ((Vec<Track>, InflateStats), Vec<([usize; 2], [(Pt, Pt); 2])>) {
    use rayon::prelude::*;
    let m = &r.m;
    let runs = runs(r);
    let overdiag = std::env::var("RB_OVERDIAG").is_ok();
    let mine0 = |x: usize, end: usize| x == end || m.owner[end].is_some_and(|o| m.in_group(x, m.group_of[o]));
    let rub: Vec<Vec<Pt>> = runs
        .iter()
        .map(|run| {
            // portals at own end pads: the trace goes straight through its own pad (otherwise the thread
            // bends at a corner of its own pad where there is no wall); a portal inside the pad is dropped, for a
            // portal with its own corner that end is replaced by the trace end (past a foreign vertex, right side)
            let n = run.edges.len();
            let lead = run.edges.iter().take_while(|&&(e, _, t)| { let (a, b) = portal_sides(r, e, t); mine0(a, run.v0) || mine0(b, run.v0) }).count();
            let trail = run.edges.iter().rev().take(n - lead).take_while(|&&(e, _, t)| { let (a, b) = portal_sides(r, e, t); mine0(a, run.v1) || mine0(b, run.v1) }).count();
            let mut portals: Vec<(Pt, Pt)> = Vec::new();
            for (i, &(e, _, t)) in run.edges.iter().enumerate() {
                let (a, b) = portal_sides(r, e, t);
                let end = if i < lead { Some(run.v0) } else if i >= n - trail { Some(run.v1) } else { None };
                match end {
                    None => portals.push((m.xy[a], m.xy[b])),
                    Some(v) => match (mine0(a, v), mine0(b, v)) {
                        (true, true) => {}
                        (true, false) => portals.push((m.xy[v], m.xy[b])),
                        (false, true) => portals.push((m.xy[a], m.xy[v])),
                        (false, false) => portals.push((m.xy[a], m.xy[b])),
                    },
                }
            }
            let mut p = funnel(m.xy[run.v0], &portals, m.xy[run.v1]);
            p.dedup_by(|a, b| dist(*a, *b) < 1e-12);
            // own end pad is contracted to the trace end point, but a pad is an area: a thread that
            // returned into it (left, wrapped a foreign corner, came back) may leave from there again;
            // everything before the last return to the start and after the first arrival at the end is cut.
            // Arrival is any point of the end pad's copper on this layer (a corner, a foot), not only its center
            let (q0, q1) = (m.xy[run.v0], m.xy[run.v1]);
            // the thread touches pad vertex x with nothing of another net between: at a portal with x as a
            // side, no foreign crossing on that edge between x and our pass. Otherwise a foreign trace runs
            // between our pad and the thread there (to a neighbouring pin), and a cut would cross it
            let bare = |x: Pt| {
                run.edges.iter().all(|&(e, key, t)| {
                    let (a, b) = portal_sides(r, e, t);
                    [a, b].iter().filter(|&&w| dist(m.xy[w], x) < 1e-9).all(|&w| {
                        let near0 = m.edges[e][0] == w;
                        !r.edge_crossings(run.l, e).iter().any(|&(k, n)| n as usize != run.net && if near0 { k < key } else { k > key })
                    })
                })
            };
            let on_end = |x: Pt, end: usize, q: Pt| {
                dist(x, q) < 1e-9
                    || bare(x) && m.owner[end].is_some_and(|o| {
                        m.groups[m.group_of[o]].iter().any(|&pd| {
                            let ring = &m.pads[pd].ring;
                            m.pads[pd].on(run.l) && (crate::geom::in_ring(x, ring) || (0..ring.len()).any(|k| crate::geom::seg_dist(x, ring[k], ring[(k + 1) % ring.len()]) < 1e-9))
                        })
                    })
            };
            if let Some(j) = p.iter().rposition(|&x| on_end(x, run.v0, q0)).filter(|&j| j > 0 && j + 1 < p.len()) {
                p.drain(1..=j);
            }
            if let Some(i) = p.iter().position(|&x| on_end(x, run.v1, q1)).filter(|&i| i > 0 && i + 1 < p.len()) {
                p.truncate(i);
                p.push(q1);
            }
            p
        })
        .collect();
    const CELL: f64 = 1.0;
    let key = |p: Pt| ((p[0] / CELL).floor() as i64, (p[1] / CELL).floor() as i64);
    let mut sg: HashMap<(usize, i64, i64), Vec<(usize, usize)>> = HashMap::new();
    for (i, pl) in rub.iter().enumerate() {
        for (k, w) in pl.windows(2).enumerate() {
            let (a, b) = (key([w[0][0].min(w[1][0]), w[0][1].min(w[1][1])]), key([w[0][0].max(w[1][0]), w[0][1].max(w[1][1])]));
            for x in a.0..=b.0 {
                for y in a.1..=b.1 {
                    sg.entry((runs[i].l, x, y)).or_default().push((i, k));
                }
            }
        }
    }
    let mut vg: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for v in 0..m.xy.len() {
        vg.entry(key(m.xy[v])).or_default().push(v);
    }
    let cidx = r.chord_index();
    let mine_of = |x: usize, end: usize| x == end || m.owner[end].is_some_and(|o| m.in_group(x, m.group_of[o]));
    let step: f64 = std::env::var("RB_CH_STEP").ok().and_then(|x| x.parse().ok()).unwrap_or(0.05);
    // a wall without obstacles; a stack is never wider. Empty points are no support: stacks from
    // obstacles reach far, 3 mm is too little (s9: neighbors came together flush)
    let reach: f64 = std::env::var("RB_REACH").ok().and_then(|x| x.parse().ok()).unwrap_or(8.0);
    const FAN: f64 = 5.0 * std::f64::consts::PI / 180.0;
    let dbg = std::env::var("RB_DEBUG_NET").ok();
    let dbg_pt: Option<Pt> = std::env::var("RB_DEBUG_PT").ok().and_then(|x| {
        let v: Vec<f64> = x.split(',').filter_map(|t| t.parse().ok()).collect();
        (v.len() == 2).then(|| [v[0], v[1]])
    });
    let res: Vec<(Option<Track>, usize, f64, Vec<usize>)> = (0..runs.len())
        .into_par_iter()
        .map(|ri| {
            let run = &runs[ri];
            let (net, l) = (run.net, run.l);
            let my = &rub[ri];
            let (p0, p1) = (m.xy[run.v0], m.xy[run.v1]);
            if my.len() < 2 {
                return (Some(Track { net, layer: l, width: r.width[net], pts: vec![p0, p1] }), 0, 0.0, Vec::new());
            }
            // side of portal vertices from topology (left +1, right -1; both: 0, geometry decides);
            // and who is between the vertex and the trace on each of its edges, by crossing order from vertex:
            // (thread point on the edge, nets)
            let mut topo: HashMap<usize, f64> = HashMap::new();
            // chords of our pass in the topology: triangle -> chords
            let mut own: rustc_hash::FxHashMap<usize, Vec<(f64, f64)>> = Default::default();
            for k in run.k0..run.k1 {
                if let Some((t, a, b)) = r.path_chord(net, run.pi, k) {
                    own.entry(t).or_default().push((a, b));
                }
            }
            for &(e, _, t) in &run.edges {
                let (a, b) = portal_sides(r, e, t);
                for (v, sd) in [(a, 1.0), (b, -1.0)] {
                    let x = topo.entry(v).or_insert(sd);
                    if *x != sd {
                        *x = 0.0;
                    }
                }
            }
            // vertices near the thread and their side: left (+1) or right (-1); +-2 means the side is
            // constant (from topology or thread turn), otherwise per cross line
            let mut near: Vec<(usize, f64, bool)> = Vec::new();
            let mut seen: std::collections::HashSet<usize> = Default::default();
            for w in my.windows(2) {
                let (a, b) = (key([w[0][0].min(w[1][0]) - reach, w[0][1].min(w[1][1]) - reach]), key([w[0][0].max(w[1][0]) + reach, w[0][1].max(w[1][1]) + reach]));
                for x in a.0..=b.0 {
                    for y in a.1..=b.1 {
                        for &v in vg.get(&(x, y)).map_or(&[][..], |c| c.as_slice()) {
                            if !seen.insert(v) {
                                continue;
                            }
                            // own end acts like own pad: holds only via foreign traces between it
                            // and the thread (a foreign thread wraps our end and we go around it); side is
                            // per cross line, except where the thread comes back through the end's center
                            // (a U-turn around a foreign vertex): there the topology knows the side
                            if v == run.v0 || v == run.v1 {
                                match topo.get(&v) {
                                    Some(&sd) if sd != 0.0 => near.push((v, 2.0 * sd, true)),
                                    _ => near.push((v, 1.0, false)),
                                }
                                continue;
                            }
                            let c = m.xy[v];
                            let (dq, q, k, _) = nearest_on(c, my);
                            if dq > reach {
                                continue;
                            }
                            if let Some(&sd) = topo.get(&v) {
                                if sd != 0.0 {
                                    near.push((v, 2.0 * sd, dq < 1e-9));
                                    continue;
                                }
                            }
                            let side = if dq < 1e-9 {
                                // thread wraps the vertex: it is on the side the turn goes
                                let i = (0..my.len()).find(|&i| dist(my[i], c) < 1e-9);
                                match i {
                                    Some(i) if i > 0 && i + 1 < my.len() => {
                                        let t = cross2([my[i][0] - my[i - 1][0], my[i][1] - my[i - 1][1]], [my[i + 1][0] - my[i][0], my[i + 1][1] - my[i][1]]);
                                        if t.abs() < 1e-15 { continue } else { t.signum() }
                                    }
                                    _ => continue,
                                }
                            } else {
                                let s = cross2([my[k + 1][0] - my[k][0], my[k + 1][1] - my[k][1]], [c[0] - q[0], c[1] - q[1]]);
                                if s.abs() < 1e-15 { continue } else { s.signum() }
                            };
                            near.push((v, if dq < 1e-9 { 2.0 * side } else { side }, dq < 1e-9));
                        }
                    }
                }
            }
            if dbg.as_deref() == Some(m.net_names[net].as_str()) {
                if let Some(dp) = dbg_pt {
                    for &(v, sd, on) in &near {
                        if dist(m.xy[v], dp) < 1.2 {
                            eprintln!("  near v{v} {:.3?} side {sd} on_rub {on} kind {:?}", m.xy[v], m.kind[v]);
                        }
                    }
                    eprintln!("  rubber: {:.3?}", my.iter().filter(|p| dist(**p, dp) < 6.0).collect::<Vec<_>>());
                }
            }
            // cross lines: (point on the thread, left normal)
            let mut lines: Vec<(Pt, Pt, usize)> = Vec::new(); // (point, normal, thread segment)
            let nrm = |a: Pt, b: Pt| {
                let d = [b[0] - a[0], b[1] - a[1]];
                let ln = d[0].hypot(d[1]).max(1e-12);
                [-d[1] / ln, d[0] / ln]
            };
            for k in 0..my.len() - 1 {
                let (a, b) = (my[k], my[k + 1]);
                let n = nrm(a, b);
                if k > 0 {
                    // fan at a bend from the previous segment's normal to this one's
                    let n0 = nrm(my[k - 1], a);
                    let (a0, a1) = (n0[1].atan2(n0[0]), n[1].atan2(n[0]));
                    let mut da = a1 - a0;
                    while da > std::f64::consts::PI {
                        da -= std::f64::consts::TAU;
                    }
                    while da < -std::f64::consts::PI {
                        da += std::f64::consts::TAU;
                    }
                    // the thread wraps the bend vertex on the topology side: left means a left turn
                    // (da > 0), right a right turn. For a turn larger than pi (loop around a foreign end)
                    // the short angle says the opposite, so the fan goes the long way. A thread that
                    // only touches the vertex (collinear neighbours, da ~ 0 with a noise sign) does
                    // not wrap it: no fan, not a full circle
                    if let Some(&(_, sd, _)) = near.iter().find(|x| x.2 && x.1.abs() > 1.5 && dist(m.xy[x.0], a) < 1e-9) {
                        if sd * da < 0.0 && da.abs() > 1e-6 {
                            da += sd.signum() * std::f64::consts::TAU;
                        }
                    }
                    let cnt = (da.abs() / FAN).ceil() as usize;
                    for j in 0..=cnt {
                        let t = a0 + da * j as f64 / cnt.max(1) as f64;
                        lines.push((a, [t.cos(), t.sin()], k));
                    }
                }
                let len = dist(a, b);
                let cnt = (len / step).ceil().max(1.0) as usize;
                for j in 1..cnt {
                    lines.push((lerp(a, b, j as f64 / cnt as f64), n, k));
                }
            }
            // walls on each cross line
            let mut portals: Vec<(Pt, Pt)> = Vec::with_capacity(lines.len());
            let mut over = 0usize;
            let mut deficit = 0.0f64;
            let mut sq: Vec<usize> = Vec::new();
            let show = dbg.as_deref() == Some(m.net_names[net].as_str());
            for &(o, n, kl) in &lines {
                let d = [n[1], -n[0]];
                let (mut tl, mut tr) = (reach, -reach);
                let (mut lv, mut rv) = (usize::MAX, usize::MAX);
                let mut lrr = (0.0, 0.0);
                let (mut lst, mut rst): (Vec<usize>, Vec<usize>) = (Vec::new(), Vec::new());
                // radii of visible foreign pad vertices on this line, for walls from pad sides
                let mut rrs: Vec<(usize, f64, Vec<usize>, f64)> = Vec::new();
                for &(v, side, on_rub) in &near {
                    let c = m.xy[v];
                    let rel = [c[0] - o[0], c[1] - o[1]];
                    let (tv, u) = (rel[0] * n[0] + rel[1] * n[1], rel[0] * d[0] + rel[1] * d[1]);
                    if u.abs() >= reach || tv.abs() >= 2.0 * reach {
                        continue;
                    }
                    // side on this line is where the vertex lies; on the line itself (bend, thread
                    // along the vertex) the constant side (+-2: from topology or thread turn).
                    // The thread may pass a vertex twice on different sides (U-turns)
                    let side = if tv.abs() > 1e-6 {
                        tv.signum()
                    } else if side.abs() > 1.5 {
                        side / 2.0
                    } else {
                        continue;
                    };
                    // and the full stack (no wider than reach) does not reach the wall
                    if side > 0.0 && tv - reach >= tl || side < 0.0 && tv + reach <= tr {
                        continue;
                    }
                    // a circle acts where the thread is visible from the vertex: the vertex-thread point segment does
                    // not cross the thread itself
                    if dist(c, o) > 1e-9 && my.windows(2).any(|w| seg_x(c, o, w[0], w[1]).is_some_and(|(t, _)| t > 1e-9 && t < 1.0 - 1e-9)) {
                        continue;
                    }
                    // ray from the vertex to the trace: to the thread point; vertex on the thread: along our side's normal
                    // ray from the vertex goes to its nearest thread point in this span (cross line segment
                    // and neighbors): rank along a ray slanted to o is no good as circle radius
                    let q = if !on_rub || tv.abs() > 1e-6 {
                        // line along a segment: the segment itself; fan at a bend: both neighbors
                        let lo = if dist(o, my[kl]) < 1e-12 { kl.saturating_sub(1) } else { kl };
                        let qq = nearest_on(c, &my[lo..=kl + 1]).1;
                        if dist(qq, c) < 1e-9 { o } else { qq }
                    } else { [c[0] - side * n[0] * 1e-4, c[1] - side * n[1] * 1e-4] };
                    // stack on the ray from vertex to trace, from topology, as the cut flow
                    let lim = if dist(c, q) < 1e-3 { reach } else { 2.0 * dist(c, q) + 0.5 };
                    // the ray runs through the copper of a vertex w of our thread, wrapped by it or its end (the
                    // zero-width thread passes w's center; the real one goes around w's stack or leaves w's
                    // copper): our pass may cross the ray before w and again beyond it, and everything beyond
                    // w is on its far side
                    let before = near
                        .iter()
                        .filter(|x| x.2 && x.1.abs() > 1.5)
                        .map(|x| (x.0, x.0 == run.v0 || x.0 == run.v1))
                        .chain([(run.v0, true), (run.v1, true)])
                        .filter(|&(w, _)| w != v)
                        .filter_map(|(wv, is_end)| {
                            let w = m.xy[wv];
                            let (lq, d) = (dist(c, q).max(1e-12), [q[0] - c[0], q[1] - c[1]]);
                            let s = ((w[0] - c[0]) * d[0] + (w[1] - c[1]) * d[1]) / lq;
                            let h = ((w[0] - c[0]) * d[1] - (w[1] - c[1]) * d[0]).abs() / lq;
                            let core = vertex_core(r, wv, l, net).max(1e-3);
                            (h < core && s > 0.0 && s < lq + core).then_some((s, is_end))
                        })
                        .min_by(|a, b| a.0.total_cmp(&b.0));
                    let st = r.ray_stack(l, v, q, &own, lim, &cidx, before);
                    // own pad needs no clearance from own trace; it holds the trace only via
                    // foreign traces between them (a loop returning to its own pin)
                    let mine = mine_of(v, run.v0) || mine_of(v, run.v1);
                    if mine && !st.iter().any(|&n| n != net) {
                        continue;
                    }
                    // ray from own pad through its own copper (to the trace end at the center): between
                    // own copper and own thread there is nothing
                    if mine && m.owner[v].is_some() && m.groups[m.group_on(v, l)].iter().any(|&p| m.pads[p].on(l) && crate::geom::in_ring(lerp(c, q, 0.5), &m.pads[p].ring)) {
                        continue;
                    }
                    // empty point (via site without a via, no pad on the layer): neither an obstacle nor a
                    // support: trace position relative to it means nothing (its stack lies)
                    if r.empty_pt(v, l) {
                        continue;
                    }
                    let st_dbg = st.clone();
                    let rr0 = stack_radius(r, v, l, net, st.into_iter());
                    // fan lines through FAN: a chord between adjacent portals cuts the circle arc inward
                    let rr0 = rr0 / (FAN / 2.0).cos();
                    // the thread must reach its ends: near an end a foreign stack does not cover it. Away from
                    // the end (the cross line farther from it than the vertex) the stack is the stack
                    let cap = |p: Pt| if dist(o, p) < dist(c, p) { dist(c, p) - 0.002 } else { f64::INFINITY };
                    let rr = if mine { rr0 } else { rr0.min(cap(p0)).min(cap(p1)) };
                    if !mine && m.kind[v] == Kind::Pad {
                        rrs.push((v, rr, st_dbg.clone(), side));
                    }
                    if rr <= u.abs() {
                        continue;
                    }
                    let h = (rr * rr - u * u).sqrt();
                    if show && dbg_pt.is_some_and(|p| dist(p, o) < 0.6) {
                        eprintln!("  line {:.3?} n {:.2?} v{v} {:.3?} q {:.3?} mine {mine} side {side} tv {tv:.3} u {u:.3} rr {rr:.3} before {before:?} st {:?}", o, n, c, q, st_dbg.iter().map(|&x| m.net_names[x].as_str()).collect::<Vec<_>>());
                    }
                    if side > 0.0 {
                        if tv - h < tl {
                            tl = tv - h;
                            lv = v;
                            lrr.0 = rr;
                            lst = st_dbg;
                        }
                    } else if tv + h > tr {
                        tr = tv + h;
                        rv = v;
                        lrr.1 = rr;
                        rst = st_dbg;
                    }
                }
                // sides of foreign pads: corner circles do not cover the middle of a long side, so a wall
                // from the side segment (capsule). Radius is the smaller of the end radii: a net running
                // along the whole side is in the stacks of both corners; a corner off the list has no stack
                for (v, rv0, stv, vside) in &rrs {
                    let v = *v;
                    for &t in &m.vert_tris[v] {
                        for &e in &m.tri_edges[t] {
                            let [ea, eb] = m.edges[e];
                            let w = if ea == v { eb } else if eb == v { ea } else { continue };
                            // contour side on the layer: pad on one side of the edge
                            let [ta, tb] = m.edge_tris[e];
                            let inpad = |x: Option<usize>| x.is_some_and(|x| m.pad_at(x, l).is_some());
                            if w < v && rrs.iter().any(|x| x.0 == w) || m.kind[w] != Kind::Pad || inpad(ta) == inpad(tb) {
                                continue;
                            }
                            let rw = rrs.iter().find(|x| x.0 == w).map_or_else(|| stack_radius(r, w, l, net, std::iter::empty()), |x| x.1);
                            let (a, b) = (m.xy[v], m.xy[w]);
                            let rb = rv0.min(rw).min(seg_dist(p0, a, b) - 0.002).min(seg_dist(p1, a, b) - 0.002);
                            let le = dist(a, b);
                            if rb <= 0.0 || le < 1e-9 {
                                continue;
                            }
                            let ed = [(b[0] - a[0]) / le, (b[1] - a[1]) / le];
                            let nu = [-ed[1], ed[0]];
                            let oa = [o[0] - a[0], o[1] - a[1]];
                            // pad on the same side of the thread as corner v. The line touches the capsule
                            // only on the other side of the thread (the side reaches past the thread axis far from it):
                            // that place is held by the other corner's circle, not this wall
                            let sd = *vside;
                            {
                                let (slo, shi) = (0.0, le);
                                // o + t*n: along side s in [slo, shi], across |e| <= rb
                                let (mut t0, mut t1) = (f64::NEG_INFINITY, f64::INFINITY);
                                for (al, be, lo, hi) in [
                                    (oa[0] * ed[0] + oa[1] * ed[1], n[0] * ed[0] + n[1] * ed[1], slo, shi),
                                    (oa[0] * nu[0] + oa[1] * nu[1], n[0] * nu[0] + n[1] * nu[1], -rb, rb),
                                ] {
                                    if be.abs() < 1e-12 {
                                        if al < lo || al > hi {
                                            t0 = f64::INFINITY;
                                        }
                                        continue;
                                    }
                                    let (x0, x1) = ((lo - al) / be, (hi - al) / be);
                                    t0 = t0.max(x0.min(x1));
                                    t1 = t1.min(x0.max(x1));
                                }
                                if t0 > t1 || sd > 0.0 && t1 < 0.0 || sd < 0.0 && t0 > 0.0 {
                                    continue;
                                }
                                if show && dbg_pt.is_some_and(|p| dist(p, o) < 0.6) {
                                    eprintln!("  band o {:.3?} v{v} {:.3?} w{w} {:.3?} rb {rb:.3} s [{slo:.3}, {shi:.3}] t [{t0:.3}, {t1:.3}] sd {sd}", o, a, b);
                                }
                                // capsule edge nearest to the thread must be visible from the thread (like circles)
                                let te = if sd > 0.0 { t0 } else { t1 };
                                let pe = [o[0] + te * n[0], o[1] + te * n[1]];
                                if te.abs() > 1e-9 && my.windows(2).any(|w| seg_x(pe, o, w[0], w[1]).is_some_and(|(t, _)| t > 1e-9 && t < 1.0 - 1e-9)) {
                                    continue;
                                }
                                if sd > 0.0 {
                                    if t0 < tl {
                                        tl = t0;
                                        lv = v;
                                        lrr.0 = rb;
                                        lst = stv.clone();
                                    }
                                } else if t1 > tr {
                                    tr = t1;
                                    rv = v;
                                    lrr.1 = rb;
                                    rst = stv.clone();
                                }
                            }
                        }
                    }
                }
                // squeezed at working width: where the track lies in a neck-down zone of its net it is drawn
                // at the minimum width anyway (tracks_from), so the walls of vertices laid out at working
                // width move back by the difference — narrowing only where it is needed
                if tl < tr && r.w_min_net(net) < r.width[net] {
                    let (wo, wm) = (r.width[net], r.w_min_net(net));
                    let back = |v: usize| if v == usize::MAX { 0.0 } else { (r.w_at(net, v) - wm).max(0.0) / 2.0 };
                    let (nl, nr) = (tl + back(lv), tr - back(rv));
                    // drawn narrow (as tracks_from decides): inside a zone of the net or next to a vertex of
                    // one laid out narrow
                    let narrow = |t: f64| {
                        let p = [o[0] + t * n[0], o[1] + t * n[1]];
                        r.w_pt(net, p) <= wm || [lv, rv].iter().any(|&v| v != usize::MAX && r.w_at(net, v) <= wm && dist(p, m.xy[v]) < wo / 2.0 + r.vclr_for(v, l, net) + 0.05)
                    };
                    // the part of the narrowed portal (from nr to nl) where the track is drawn narrow
                    const K: usize = 32;
                    let ts: Vec<f64> = if nl < nr { vec![(nl + nr) / 2.0] } else { (0..=K).map(|i| nr + (nl - nr) * i as f64 / K as f64).collect() };
                    let ok: Vec<bool> = ts.iter().map(|&t| narrow(t)).collect();
                    let mut best: Option<(usize, usize)> = None;
                    let mut i = 0;
                    while i < ts.len() {
                        if !ok[i] {
                            i += 1;
                            continue;
                        }
                        let j = (i..ts.len()).take_while(|&j| ok[j]).last().unwrap();
                        if best.is_none_or(|b| j - i > b.1 - b.0) {
                            best = Some((i, j));
                        }
                        i = j + 1;
                    }
                    if let Some((i, j)) = best {
                        if show {
                            eprintln!("  narrow at {:.3?}: tl {tl:.3} -> {:.3} tr {tr:.3} -> {:.3}", o, ts[j], ts[i]);
                        }
                        if nl < nr {
                            (tl, tr) = (nl, nr);
                        } else {
                            (tl, tr) = (ts[j], ts[i]);
                        }
                    }
                }
                if tl < tr {
                    over += 1;
                    sq.push(net);
                    sq.extend(lst.iter().chain(&rst));
                    deficit = deficit.max(tr - tl);
                    if show {
                        eprintln!("  over at {:.3?}: tl {tl:.3} by v{lv} rr {:.3} tr {tr:.3} by v{rv} rr {:.3}", o, lrr.0, lrr.1);
                    }
                    if overdiag && lv != usize::MAX && rv != usize::MAX {
                        eprintln!("OVER {} l{l} v{lv} v{rv} def {:.3} | {}", m.net_names[net], tr - tl, r.pair_status(l, lv, rv));
                    }
                    let mid = (tl + tr) / 2.0;
                    tl = mid;
                    tr = mid;
                }
                let pr = ([o[0] + tl * n[0], o[1] + tl * n[1]], [o[0] + tr * n[0], o[1] + tr * n[1]]);
                if show && dbg_pt.is_some_and(|p| dist(p, pr.0) < 0.05 || dist(p, pr.1) < 0.05) {
                    let vn = |v: usize| if v == usize::MAX { "-".to_string() } else { format!("v{v} {:.3?}", m.xy[v]) };
                    eprintln!("  wallpt o {:.3?} tl {tl:.3} by {} rr {:.3} | tr {tr:.3} by {} rr {:.3}", o, vn(lv), lrr.0, vn(rv), lrr.1);
                }
                portals.push(pr);
            }
            let mut path = funnel(p0, &portals, p1);
            path.dedup_by(|a, b| dist(*a, *b) < 1e-9);
            if show || deficit > 1.0 && std::env::var("RB_DEBUG_DEF").is_ok() {
                eprintln!("channel {} l{l}: near {} lines {} over {over} deficit {deficit:.3} pts {}", m.net_names[net], near.len(), lines.len(), path.len());
            }
            (Some(Track { net, layer: l, width: r.width[net], pts: path }), over, deficit, sq)
        })
        .collect();
    let mut st = InflateStats::default();
    let mut out = Vec::with_capacity(res.len());
    for (t, o, d, sq) in res {
        st.squeezed += o.min(1);
        st.squeezed_nets.extend(sq);
        st.deficit = st.deficit.max(d);
        out.push(t);
    }
    let left: Vec<([usize; 2], [(Pt, Pt); 2])> = {
        let mut v: Vec<_> = drc_segs(r, &out).into_iter().map(|(i, j, si, sj)| ([runs[i].net, runs[j].net], [si, sj])).collect();
        v.sort_by(|a, b| a.0.cmp(&b.0));
        v
    };
    ((tracks_from(r, out, Vec::new()), st), left)
}

/// Tangent layout: the trace is the shortest path in its topological class around vertex circles.
/// Every portal vertex gets a circle on its side of the pass; its radius is the stack between the vertex
/// and our crossing on that edge, in the crossing order the topology keeps (no rays, no thread through
/// vertex centers). Consecutive portals around one vertex (a wrap) share one circle, the largest.
/// Circles of opposite sides that overlap shrink in proportion (squeezed). Own end pad corners with
/// nothing foreign between are free: the trace starts anywhere in its own copper.
fn inflate_tan(r: &Router) -> ((Vec<Track>, InflateStats), Vec<([usize; 2], [(Pt, Pt); 2])>) {
    let runs = runs(r);
    let res = tan_runs(r, &runs, false);
    let mut st = InflateStats::default();
    let mut out = Vec::with_capacity(res.len());
    for (t, o, d, sq, _) in res {
        st.squeezed += o.min(1);
        st.squeezed_nets.extend(sq);
        st.deficit = st.deficit.max(d);
        out.push(Some(t));
    }
    let left: Vec<([usize; 2], [(Pt, Pt); 2])> = {
        let mut v: Vec<_> = drc_segs(r, &out).into_iter().map(|(i, j, si, sj)| ([runs[i].net, runs[j].net], [si, sj])).collect();
        v.sort_by(|a, b| a.0.cmp(&b.0));
        v
    };
    ((tracks_from(r, out, Vec::new()), st), left)
}

/// Spacing between hairline bands wrapping one vertex, mm: the band of rank k (k bands inside it) wraps
/// the vertex at radius HAIR * (k + 1). Bands are zero-width rubber bands; the ranks only keep their order
/// at shared corners so that cut contents can be read off the geometry.
pub(crate) const HAIR: f64 = 1e-3;

/// Pulled-taut paths of the runs over the obstacle triangulation (see `inflate_tan`): per run the
/// track, squeezes, deficit, squeezed nets and the final path nodes (`Nd::v` is the vertex of a circle). `hair`: zero-width bands, circles of radius HAIR * (rank + 1), no off-corridor
/// obstacles.
pub(crate) fn tan_runs(r: &Router, runs: &[Run], hair: bool) -> Vec<(Track, usize, f64, Vec<usize>, Vec<Nd>)> {
    use rayon::prelude::*;
    let m = &r.m;
    let mine_of = |x: usize, end: usize| x == end || m.owner[end].is_some_and(|o| m.in_group(x, m.group_of[o]));
    let dbg = std::env::var("RB_DEBUG_NET").ok();
    let cidx = r.chord_index();
    const REACH: f64 = 1.5;
    let dbg_pt: Option<Pt> = std::env::var("RB_DEBUG_PT").ok().and_then(|x| {
        let v: Vec<f64> = x.split(',').filter_map(|t| t.parse().ok()).collect();
        (v.len() == 2).then(|| [v[0], v[1]])
    });
    // portals of each run on the obstacle triangulation: every obstacle edge carries the cut content in order
    // (from the topology chords); each crossing goes to its run, ordered along the run by window and place
    let mut run_of: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for (i, run) in runs.iter().enumerate() {
        run_of.entry((run.net, run.pi)).or_default().push(i);
    }
    type Port = (f64, [(usize, Vec<usize>); 2]);
    let obst_l: Vec<std::collections::HashSet<usize>> = (0..m.layers.len()).into_par_iter().map(|l| obstacle_edges(r, l).into_iter().flatten().collect()).collect();
    let ports: Vec<Vec<Port>> = {
        let per_layer: Vec<Vec<(usize, Port)>> = (0..m.layers.len())
            .into_par_iter()
            .map(|l| {
                let oe = obstacle_edges(r, l);
                // raw crossings of each obstacle edge in order from its first end: (run, place along the run, chord direction)
                let mut lists: Vec<Vec<(usize, f64, Pt, usize)>> = Vec::with_capacity(oe.len());
                for &[u, v] in &oe {
                    // a chord ending on the edge (which may be a mesh edge: the walk sees the chords of one side of it)
                    // crosses there in its travel direction; chord k ending there and chord k+1 starting at the same point,
                    // both on the walked side, only touch the edge
                    let mut li: Vec<(usize, f64, Pt, usize, f64)> = Vec::new();
                    for (sx, n, pi, k, along, dir) in r.seg_chords(l, u, v, &cidx, false) {
                        let Some(ri) = run_of.get(&(n as usize, pi)).and_then(|rs| rs.iter().copied().find(|&i| runs[i].l == l && runs[i].k0 <= k && k < runs[i].k1)) else { continue };
                        let key = k as f64 + along;
                        if let Some(q) = li.iter().rposition(|x| x.0 == ri && (x.4 - sx).abs() < 1e-6 && (x.1 - key).abs() < 1e-6) {
                            // the run passes through a point of the edge (a vertex on it): it touches the edge if it
                            // comes from and goes to the same side, else it crosses there once
                            let e = [m.xy[v][0] - m.xy[u][0], m.xy[v][1] - m.xy[u][1]];
                            let (din, dout) = if li[q].1 <= key { (li[q].2, dir) } else { (dir, li[q].2) };
                            let side = |d: Pt| e[0] * d[1] - e[1] * d[0];
                            if side([-din[0], -din[1]]) * side(dout) > 0.0 {
                                li.remove(q);
                            }
                            continue;
                        }
                        li.push((ri, key, dir, n as usize, sx));
                    }
                    if std::env::var("RB_DEBUG_EDGE").ok().is_some_and(|x| x == format!("{u},{v}") || x == format!("{v},{u}")) {
                        eprintln!("edge v{u} {:.3?} -> v{v} {:.3?} l{l}", m.xy[u], m.xy[v]);
                        for x in &li {
                            eprintln!("  at {:.4} run {} {} key {:.3} dir {:.3?}", x.4, x.0, m.net_names[x.3], x.1, x.2);
                        }
                    }
                    let li: Vec<(usize, f64, Pt, usize)> = li.into_iter().map(|x| (x.0, x.1, x.2, x.3)).collect();
                    lists.push(li);
                }
                // per run: crossings in order along it, reduced (the same edge twice in a row encloses no obstacle)
                let mut seq: HashMap<usize, Vec<(f64, usize, usize)>> = HashMap::new();
                for (e, li) in lists.iter().enumerate() {
                    for (j, x) in li.iter().enumerate() {
                        seq.entry(x.0).or_default().push((x.1, e, j));
                    }
                }
                let mut alive: Vec<Vec<bool>> = lists.iter().map(|li| vec![true; li.len()]).collect();
                // innermost first: two crossings in a row of the same edge cancel (the run goes out and back,
                // enclosing no obstacle) once no live crossing lies between them on the edge — one between belongs to
                // a finger nested inside, which goes first; cancelling in another order keeps survivors in an order
                // along the edge no plane picture has (two snakes along one long edge)
                const NO: usize = usize::MAX;
                let off: Vec<usize> = lists.iter().scan(0, |a, li| { let o = *a; *a += li.len(); Some(o) }).collect();
                let tot: usize = lists.iter().map(|li| li.len()).sum();
                let mut eof = vec![0usize; tot];
                let (mut ep, mut en) = (vec![NO; tot], vec![NO; tot]);
                for (e, li) in lists.iter().enumerate() {
                    for j in 0..li.len() {
                        let id = off[e] + j;
                        eof[id] = e;
                        if j > 0 { ep[id] = id - 1; }
                        if j + 1 < li.len() { en[id] = id + 1; }
                    }
                }
                let (mut rp, mut rn) = (vec![NO; tot], vec![NO; tot]);
                let mut sqs: Vec<(usize, Vec<usize>)> = Vec::new();
                for (ri, mut sq) in seq {
                    sq.sort_by(|a, b| a.0.total_cmp(&b.0));
                    let ids: Vec<usize> = sq.iter().map(|&(_, e, j)| off[e] + j).collect();
                    for w in ids.windows(2) {
                        rn[w[0]] = w[1];
                        rp[w[1]] = w[0];
                    }
                    sqs.push((ri, ids));
                }
                let mut netof = vec![0usize; tot];
                for (e, li) in lists.iter().enumerate() {
                    for (j, x) in li.iter().enumerate() {
                        netof[off[e] + j] = x.3;
                    }
                }
                let mut live = vec![true; tot];
                // a and the next crossing of its run cancel: same edge, nothing live of another net between (the own
                // net's threads, a sibling run out of the same junction, do not hold a finger)
                let free = |a: usize, rn: &[usize], ep: &[usize], en: &[usize], live: &[bool]| -> bool {
                    let b = rn[a];
                    if b == NO || !live[a] || eof[a] != eof[b] {
                        return false;
                    }
                    let nx = if b > a { en } else { ep };
                    let mut x = nx[a];
                    while x != b {
                        if x == NO || netof[x] != netof[a] {
                            return false;
                        }
                        x = nx[x];
                    }
                    true
                };
                let mut work: Vec<usize> = (0..tot).filter(|&a| rn[a] != NO).collect();
                loop {
                    while let Some(a) = work.pop() {
                        if !free(a, &rn, &ep, &en, &live) {
                            continue;
                        }
                        let b = rn[a];
                        live[a] = false;
                        live[b] = false;
                        let (p, n) = (rp[a], rn[b]);
                        if p != NO { rn[p] = n; }
                        if n != NO { rp[n] = p; }
                        if p != NO && n != NO { work.push(p); }
                        for x in [a, b] {
                            let (l, r) = (ep[x], en[x]);
                            if l != NO { en[l] = r; }
                            if r != NO { ep[r] = l; }
                            for y in [l, r] {
                                if y != NO {
                                    work.push(y);
                                    if rp[y] != NO { work.push(rp[y]); }
                                }
                            }
                        }
                    }
                    // a finger freed by removals beyond the near neighbours: one more sweep
                    work = (0..tot).filter(|&a| free(a, &rn, &ep, &en, &live)).collect();
                    if work.is_empty() {
                        break;
                    }
                }
                for (e, li) in lists.iter().enumerate() {
                    for j in 0..li.len() {
                        alive[e][j] = live[off[e] + j];
                    }
                }
                let mut red: Vec<(usize, Vec<(usize, usize)>)> = Vec::new();
                for (ri, ids) in sqs {
                    let mut st: Vec<(usize, usize)> = ids.into_iter().filter(|&id| live[id]).map(|id| (eof[id], id - off[eof[id]])).collect();
                    // a crossing of an edge out of the run's own end with nothing foreign between the end and us: the
                    // start pivots around its end, no obstacle passed (the same at the far end)
                    let run = &runs[ri];
                    let pivot = |st: &[(usize, usize)], k: usize, end: usize, alive: &Vec<Vec<bool>>| -> bool {
                        let (e, j) = st[k];
                        let [u, v] = oe[e];
                        if u != end && v != end {
                            return false;
                        }
                        let li = &lists[e];
                        let between: Vec<usize> = if u == end { (0..j).collect() } else { (j + 1..li.len()).collect() };
                        !between.into_iter().any(|q| alive[e][q] && li[q].3 != run.net)
                    };
                    while !st.is_empty() && pivot(&st, 0, run.v0, &alive) {
                        let (e, j) = st.remove(0);
                        alive[e][j] = false;
                    }
                    while !st.is_empty() && pivot(&st, st.len() - 1, run.v1, &alive) {
                        let (e, j) = st.pop().unwrap();
                        alive[e][j] = false;
                    }
                    red.push((ri, st));
                }
                // a run along an obstacle edge A-B crosses nothing: the third vertices of the two triangles at that
                // edge hold it, with the threads between them and the edge (on the edges from them to A and to B)
                let eid: HashMap<(usize, usize), usize> = oe.iter().enumerate().map(|(e, &[a, b])| ((a.min(b), a.max(b)), e)).collect();
                let mut adj: HashMap<usize, Vec<usize>> = HashMap::new();
                for &[a, b] in &oe {
                    adj.entry(a).or_default().push(b);
                    adj.entry(b).or_default().push(a);
                }
                // threads between w and a trace beyond edge (x, y) of triangle (w, x, y): those on (w, x) or (w, y) that do
                // not go on through (x, y) (those wrap x or y and the trace passes between them); in order from w
                let wrap = |w: usize, x: usize, y: usize| -> Option<Vec<usize>> {
                    let on_xy: std::collections::HashSet<usize> = eid.get(&(x.min(y), x.max(y))).map_or_else(Default::default, |&e| (0..lists[e].len()).filter(|&q| alive[e][q]).map(|q| lists[e][q].0).collect());
                    let from = |z: usize| -> Option<Vec<usize>> {
                        let &e = eid.get(&(w.min(z), w.max(z)))?;
                        let li = &lists[e];
                        let mut v: Vec<usize> = (0..li.len()).filter(|&q| alive[e][q] && !on_xy.contains(&li[q].0)).map(|q| li[q].3).collect();
                        if oe[e][0] != w {
                            v.reverse();
                        }
                        Some(v)
                    };
                    let (a, b) = (from(x)?, from(y)?);
                    Some(if a.len() >= b.len() { a } else { b })
                };
                let along: Vec<usize> = (0..runs.len()).filter(|&ri| runs[ri].l == l && !red.iter().any(|x| x.0 == ri && !x.1.is_empty())).collect();
                let mut extra: Vec<(usize, (usize, usize, Vec<usize>))> = Vec::new();
                for ri in along {
                    let (a, b) = (runs[ri].v0, runs[ri].v1);
                    if !eid.contains_key(&(a.min(b), a.max(b))) {
                        continue;
                    }
                    let nb = adj.get(&b).cloned().unwrap_or_default();
                    for &w in adj.get(&a).map_or(&[][..], |x| x.as_slice()) {
                        if !nb.contains(&w) {
                            continue;
                        }
                        let (pa, pb, pw) = (m.xy[a], m.xy[b], m.xy[w]);
                        let side = if (pb[0] - pa[0]) * (pw[1] - pa[1]) - (pb[1] - pa[1]) * (pw[0] - pa[0]) > 0.0 { 0 } else { 1 };
                        if let Some(stk) = wrap(w, a, b) {
                            extra.push((ri, (w, side, stk)));
                        }
                    }
                }
                // vertices just outside the corridor of a run: beyond each side edge (x, y) of the corridor triangles
                // lies a triangle with a third vertex w; every thread crossing (x, y) runs between w and the trace
                let side_of = |e: usize, j: usize| -> (usize, usize) {
                    let [u, v] = oe[e];
                    let dir = lists[e][j].2;
                    let (pu, pv) = (m.xy[u], m.xy[v]);
                    if dir[0] * (pu[1] - pv[1]) - dir[1] * (pu[0] - pv[0]) > 0.0 { (u, v) } else { (v, u) }
                };
                for (ri, st) in red.iter() {
                    if st.is_empty() {
                        continue;
                    }
                    let lr: Vec<(usize, usize)> = st.iter().map(|&(e, j)| side_of(e, j)).collect();
                    // corridor triangles as (side edge, its side, opposite vertex inside the corridor)
                    let mut bnd: Vec<((usize, usize), usize, usize)> = Vec::new();
                    let (a, b) = (runs[*ri].v0, runs[*ri].v1);
                    bnd.push(((a, lr[0].0), 0, lr[0].1));
                    bnd.push(((a, lr[0].1), 1, lr[0].0));
                    for k in 0..lr.len() - 1 {
                        let (p, q) = (lr[k], lr[k + 1]);
                        if p.0 == q.0 && p.1 != q.1 {
                            bnd.push(((p.1, q.1), 1, p.0));
                        } else if p.1 == q.1 && p.0 != q.0 {
                            bnd.push(((p.0, q.0), 0, p.1));
                        }
                    }
                    let z = lr[lr.len() - 1];
                    bnd.push(((b, z.0), 0, z.1));
                    bnd.push(((b, z.1), 1, z.0));
                    for ((x, y), side, inner) in bnd {
                        let Some(&e) = eid.get(&(x.min(y), x.max(y))) else { continue };
                        let ny = adj.get(&y).cloned().unwrap_or_default();
                        for &w in adj.get(&x).map_or(&[][..], |v| v.as_slice()) {
                            if w == inner || w == a || w == b || !ny.contains(&w) {
                                continue;
                            }
                            // w on the far side of (x, y) from the corridor
                            let (px, py) = (m.xy[x], m.xy[y]);
                            let sgn = |p: Pt| (py[0] - px[0]) * (p[1] - px[1]) - (py[1] - px[1]) * (p[0] - px[0]);
                            if sgn(m.xy[w]) * sgn(m.xy[inner]) >= 0.0 {
                                continue;
                            }
                            let _ = e;
                            if let Some(stk) = wrap(w, x, y) {
                                extra.push((*ri, (w, side, stk)));
                            }
                        }
                    }
                }
                let mut out: Vec<(usize, Port)> = Vec::new();
                for (ri, (w, side, st)) in extra {
                    out.push((ri, (f64::NAN, [(w, st), (side, Vec::new())])));
                }
                for (ri, st) in red {
                    for (pos, (e, j)) in st.into_iter().enumerate() {
                        let [u, v] = oe[e];
                        let li = &lists[e];
                        let lo: Vec<usize> = (0..j).filter(|&q| alive[e][q]).map(|q| li[q].3).collect();
                        let hi: Vec<usize> = (j + 1..li.len()).rev().filter(|&q| alive[e][q]).map(|q| li[q].3).collect();
                        let dir = li[j].2;
                        let (pu, pv) = (m.xy[u], m.xy[v]);
                        let u_left = dir[0] * (pu[1] - pv[1]) - dir[1] * (pu[0] - pv[0]) > 0.0;
                        let sd = if u_left { [(u, lo), (v, hi)] } else { [(v, hi), (u, lo)] };
                        if dbg.as_deref() == Some(m.net_names[runs[ri].net].as_str()) && std::env::var("RB_DEBUG_PORT").is_ok() {
                            eprintln!("  portal run {ri} ({:.3?}->{:.3?}) #{pos} key {:.3} edge v{u} {:.3?} v{v} {:.3?}", m.xy[runs[ri].v0], m.xy[runs[ri].v1], li[j].1, m.xy[u], m.xy[v]);
                        }
                        out.push((ri, (pos as f64, sd)));
                    }
                }
                out
            })
            .collect();
        let mut ports: Vec<Vec<Port>> = vec![Vec::new(); runs.len()];
        for (ri, p) in per_layer.into_iter().flatten() {
            ports[ri].push(p);
        }
        for p in ports.iter_mut() {
            p.sort_by(|a, b| a.0.total_cmp(&b.0));
        }
        ports
    };
    // side holds of runs along an obstacle edge: (vertex, side, stack)
    let holds: Vec<Vec<(usize, usize, Vec<usize>)>> = ports.iter().map(|p| p.iter().filter(|x| x.0.is_nan()).map(|x| (x.1[0].0, x.1[1].0, x.1[0].1.clone())).collect()).collect();
    let ports: Vec<Vec<Port>> = ports.into_iter().map(|p| p.into_iter().filter(|x| !x.0.is_nan()).collect()).collect();
    (0..runs.len())
        .into_par_iter()
        .map(|ri| {
            let run = &runs[ri];
            let (net, l) = (run.net, run.l);
            let (p0, p1) = (m.xy[run.v0], m.xy[run.v1]);
            let show = dbg.as_deref() == Some(m.net_names[net].as_str());
            // per portal: (left vertex, right vertex), stacks from each toward our crossing
            let sides: Vec<[(usize, Vec<usize>); 2]> = ports[ri].iter().map(|p| p.1.clone()).collect();
            // nodes: id per (side, block of consecutive portals with the same vertex)
            let n = sides.len();
            let mut rad = vec![[0.0f64; 2]; n];
            let mut free = vec![[false; 2]; n];
            // empty point (via site without a via, pad not on this layer): no obstacle, that side of the portal
            // does not constrain the path
            let mut empty = vec![[false; 2]; n];
            for k in 0..n {
                for sd in 0..2 {
                    let (v, st) = &sides[k][sd];
                    if r.empty_pt(*v, l) {
                        empty[k][sd] = true;
                        continue;
                    }
                    let mine = mine_of(*v, run.v0) || mine_of(*v, run.v1);
                    // a zero-width band keeps to its corridor in its own copper too (it starts at the pad's
                    // vertex; the sliding end is the clip at the copper's boundary)
                    if !hair && mine && !st.iter().any(|&x| x != net && Some(x) != vnet_of(r, *v, l)) {
                        free[k][sd] = true;
                        continue;
                    }
                    rad[k][sd] = if hair { HAIR * (1 + st.len()) as f64 } else { stack_radius(r, *v, l, net, st.iter().copied()) };
                }
            }
            let mut bid = vec![[0usize; 2]; n];
            let mut nb = 0usize;
            for sd in 0..2 {
                let mut k = 0;
                while k < n {
                    let v = sides[k][sd].0;
                    let mut e = k;
                    let mut rr: f64 = 0.0;
                    while e < n && sides[e][sd].0 == v && free[e][sd] == free[k][sd] {
                        rr = rr.max(rad[e][sd]);
                        e += 1;
                    }
                    for q in k..e {
                        bid[q][sd] = nb;
                        rad[q][sd] = rr;
                    }
                    nb += 1;
                    k = e;
                }
            }
            // the trace must reach its ends: an end point is never inside a circle
            for k in 0..n {
                for sd in 0..2 {
                    let c = m.xy[sides[k][sd].0];
                    rad[k][sd] = rad[k][sd].min(dist(c, p0) - 0.002).min(dist(c, p1) - 0.002).max(0.0);
                }
            }
            // opposite circles that overlap: not enough room, shrink both in proportion
            let mut over = 0usize;
            let mut deficit = 0.0f64;
            let mut sq: Vec<usize> = Vec::new();
            for _ in 0..3 {
                for i in 0..n {
                    for j in i.saturating_sub(8)..(i + 9).min(n) {
                        let (a, b) = (sides[i][0].0, sides[j][1].0);
                        if a == b || free[i][0] || free[j][1] || empty[i][0] || empty[j][1] {
                            continue;
                        }
                        let d = dist(m.xy[a], m.xy[b]);
                        let sum = rad[i][0] + rad[j][1];
                        if sum > d + 1e-9 {
                            if sum - d > 1e-4 {
                                over += 1;
                                deficit = deficit.max(sum - d);
                                sq.push(net);
                                sq.extend(sides[i][0].1.iter().chain(&sides[j][1].1));
                                if show {
                                    eprintln!("  squeeze v{a} {:.3?} r {:.3} {:?} | v{b} {:.3?} r {:.3} {:?} d {d:.3} | {}", m.xy[a], rad[i][0], sides[i][0].1.iter().map(|&x| &m.net_names[x]).collect::<Vec<_>>(), m.xy[b], rad[j][1], sides[j][1].1.iter().map(|&x| &m.net_names[x]).collect::<Vec<_>>(), r.pair_status(l, a, b));
                                }
                            }
                            let q = d / sum;
                            let (ba, bb) = (bid[i][0], bid[j][1]);
                            for k in 0..n {
                                if bid[k][0] == ba {
                                    rad[k][0] *= q;
                                }
                                if bid[k][1] == bb {
                                    rad[k][1] *= q;
                                }
                            }
                        }
                    }
                }
            }
            let start = Nd { c: p0, s: 0.0, id: usize::MAX - 1, v: usize::MAX };
            let end = Nd { c: p1, s: 0.0, id: usize::MAX, v: usize::MAX };
            let node = |k: usize, sd: usize| -> Nd {
                let s = rad[k][sd];
                Nd { c: m.xy[sides[k][sd].0], s: if sd == 0 { s } else { -s }, id: bid[k][sd], v: sides[k][sd].0 }
            };
            // own copper with nothing foreign between does not constrain: that side is the end point of the run
            // whose pad it is (the trace may start anywhere in its own copper); a portal free on both sides is dropped
            let mut np: Vec<(Nd, Nd)> = vec![(start, start)];
            let mut keep: Vec<usize> = Vec::new();
            // a portal open on one side holds the path only on its other side: no funnel portal (any point
            // standing for the open side turns the portal and can send the path back), its circle is inserted
            // like the others, by its place along the run
            let mut half: Vec<(Nd, f64, Pt)> = Vec::new();
            for k in 0..n {
                let open = |sd: usize| free[k][sd] || empty[k][sd];
                if open(0) && open(1) {
                    continue;
                }
                if open(0) || open(1) {
                    half.push((node(k, if open(0) { 1 } else { 0 }), k as f64 + 1.0, m.xy[sides[k][if open(0) { 0 } else { 1 }].0]));
                    continue;
                }
                np.push((node(k, 0), node(k, 1)));
                keep.push(k);
            }
            np.push((end, end));
            if show && std::env::var("RB_DEBUG_PORT").is_ok() {
                for h in &holds[ri] {
                    eprintln!("  hold v{} {:.3?} side {} stack {:?}", h.0, m.xy[h.0], h.1, h.2.iter().map(|&x| &m.net_names[x]).collect::<Vec<_>>());
                }
                for k in 0..n {
                    let f = |sd: usize| format!("v{} {:.3?} {}{} r {:.3} {:?}", sides[k][sd].0, m.xy[sides[k][sd].0], if empty[k][sd] { "E" } else { "" }, if free[k][sd] { "F" } else { "" }, rad[k][sd], m.kind[sides[k][sd].0]);
                    eprintln!("  port {k}: L {} | R {}", f(0), f(1));
                }
            }
            let pick = |i: usize, sd: usize| if sd == 0 { np[i].0 } else { np[i].1 };
            if show && std::env::var("RB_DEBUG_PORT").is_ok() {
                for (i, (a, b)) in np.iter().enumerate() {
                    eprintln!("  np {i}: L {:.3?} {:.3} #{} | R {:.3?} {:.3} #{}", a.c, a.s, a.id, b.c, b.s, b.id);
                }
                eprintln!("  funnel {:?}", disk_funnel(&np));
            }
            let mut idx: Vec<(usize, Nd)> = Vec::new();
            for &(i, side) in &disk_funnel(&np) {
                let nd = pick(i, side as usize);
                if idx.last().map(|x| x.1.id) != Some(nd.id) {
                    idx.push((i, nd));
                }
            }
            if idx.last().map(|x| x.1.id) != Some(end.id) {
                idx.push((np.len() - 1, end));
            }
            // obstacles off the portals near the path: the stack between such a vertex w and the trace is the content
            // of a cut from w to a portal vertex u on the other side of the trace (Leiserson–Maley), as in the
            // topology: nets in order from w up to our pass. Of the cuts that cross our pass, the one pointing
            // closest to the nearest path point
            let mut own: rustc_hash::FxHashMap<usize, Vec<(f64, f64)>> = Default::default();
            for k in run.k0..run.k1 {
                if let Some((t, a, b)) = r.path_chord(net, run.pi, k) {
                    own.entry(t).or_default().push((a, b));
                }
            }
            let mut pv: [Vec<(usize, usize)>; 2] = [Vec::new(), Vec::new()];
            let mut inport: std::collections::HashSet<usize> = Default::default();
            for k in 0..n {
                for sd in 0..2 {
                    inport.insert(sides[k][sd].0);
                    if !empty[k][sd] && !free[k][sd] && pv[sd].last().map(|x| x.0) != Some(sides[k][sd].0) {
                        pv[sd].push((sides[k][sd].0, k));
                    }
                }
            }
            // off-portal obstacle circle for vertex w, by the cut toward the nearest path point q (None: not an
            // obstacle for us, or no cut across our pass found); cached, the topology does not change
            let ghost = |w: usize, q: Pt| -> Option<Nd> {
                let c = m.xy[w];
                let dq = dist(c, q);
                if dq < 1e-9 || dist(c, p0) < 1e-9 || dist(c, p1) < 1e-9 {
                    return None;
                }
                let dq_dir = [(q[0] - c[0]) / dq, (q[1] - c[1]) / dq];
                let mut best: Option<(f64, usize)> = None;
                for sd in 0..2 {
                    let mut cand = pv[sd].clone();
                    cand.sort_by(|a, b| dist(m.xy[a.0], c).total_cmp(&dist(m.xy[b.0], c)));
                    for &(u, _) in cand.iter().take(4) {
                        let pu = m.xy[u];
                        let lu = dist(c, pu);
                        // the cut w-u in the topology, each crossing tied to its run: ours is this run
                        let xs: Vec<(f64, u32, bool)> = r
                            .seg_chords(l, w, u, &cidx, true)
                            .into_iter()
                            .map(|(sx, n, pi, k, _, _)| (sx, n, n as usize == net && pi == run.pi && run.k0 <= k && k < run.k1))
                            .collect();
                        let _ = lu;
                        if show && dbg_pt.is_some_and(|p| dist(p, c) < 0.02) {
                            eprintln!("    cut v{w} -> v{u} {:.3?} side {sd}: {:?}", pu, xs.iter().map(|x| format!("{:.3} {}{}", x.0, m.net_names[x.1 as usize], if x.2 { "*" } else { "" })).collect::<Vec<_>>());
                        }
                        // across the trace only if the cut crosses our pass an odd number of times
                        if xs.iter().filter(|x| x.2).count() % 2 == 0 {
                            continue;
                        }
                        let cos = ((pu[0] - c[0]) * dq_dir[0] + (pu[1] - c[1]) * dq_dir[1]) / lu.max(1e-12);
                        if best.as_ref().is_none_or(|b| -cos < b.0) {
                            best = Some((-cos, 1 - sd));
                        }
                    }
                }
                let (_, wsd) = best?;
                // only the obstacle's own clearance: the threads crossing that cut before ours need not pass
                // between w and the trace (on a dense fan-out they turn away), and a stack from them pushes
                // paths far off. A circle over an end of the run: there the end pad holds the trace
                let rr = stack_radius(r, w, l, net, std::iter::empty());
                (rr < dist(c, p0) && rr < dist(c, p1)).then_some(Nd { c, s: if wsd == 0 { rr } else { -rr }, id: (1usize << 40) + w, v: w })
            };
            let mut gcache: HashMap<usize, Option<Nd>> = HashMap::new();
            let hold_nodes: Vec<Nd> = holds[ri]
                .iter()
                .filter(|h| !sides.iter().any(|sd| sd[0].0 == h.0 || sd[1].0 == h.0))
                .filter(|h| !r.empty_pt(h.0, l) && !((mine_of(h.0, run.v0) || mine_of(h.0, run.v1)) && !h.2.iter().any(|&x| x != net)))
                .filter_map(|(w, side, st)| {
                    let c = m.xy[*w];
                    // a circle over an end of the run: there the end pad holds the trace, not this vertex
                    let rr = if hair { HAIR * (1 + st.len()) as f64 } else { stack_radius(r, *w, l, net, st.iter().copied()) };
                    (rr < dist(c, p0) && rr < dist(c, p1)).then_some(Nd { c, s: if *side == 0 { rr } else { -rr }, id: (1usize << 45) + w, v: *w })
                })
                .collect();
            // pulling taut: funnel corners, then insert every circle the path still enters (portal circles the
            // funnel passed by comparing directions only, off-portal obstacles), at its place along the path
            let mut nodes: Vec<Nd> = idx.iter().map(|x| x.1).collect();
            // place of each node along the run: portal index (np), fractional for circles off the portals
            // portal k has rank k + 1; start 0, end n + 1
            let npr = |i: usize| if i == 0 { 0.0 } else if i == np.len() - 1 { n as f64 + 1.0 } else { keep[i - 1] as f64 + 1.0 };
            let mut ranks: Vec<f64> = idx.iter().map(|x| npr(x.0)).collect();
            let mut pin: Vec<usize> = Vec::new();
            let mut path: Vec<Pt>;
            let mut rounds = 0;
            // obstacles off the corridor are looked for near the first taut path only: each circle moves the
            // path, and near the moved path there are always new vertices (a cascade around the board)
            let mut base: Vec<Pt> = Vec::new();
            let mut last: Vec<Nd>;
            loop {
                let (p, owner, kept) = disk_path_pin(&nodes, &pin);
                path = p;
                last = kept.clone();
                if base.is_empty() {
                    base = path.clone();
                }
                rounds += 1;
                if rounds > 200 {
                    break;
                }
                let near = |c: Pt| path.windows(2).enumerate().map(|(q, w)| (seg_dist(c, w[0], w[1]), q)).fold((f64::INFINITY, 0), |a, b| if b.0 < a.0 { b } else { a });
                let mut worst: Option<(f64, usize, Nd, Option<f64>)> = None;
                let consider = |d: Nd, rank: Option<f64>, worst: &mut Option<(f64, usize, Nd, Option<f64>)>| {
                    let rr = d.s.abs();
                    if rr < 1e-6 || kept.iter().any(|x| x.id == d.id) || pin.contains(&d.id) && nodes.iter().any(|x| x.id == d.id) {
                        return;
                    }
                    // a circle with a place along the run is entered only by the path between the nodes around
                    // that place: another pass of the run (a snake back along its own first pass) wraps the
                    // same vertex at its own rank and is no reason to insert this circle
                    let (dmin, qi) = match rank {
                        Some(rk) => {
                            let lo = ranks.iter().rposition(|&x| x < rk).unwrap_or(0);
                            let hi = ranks.iter().position(|&x| x > rk).unwrap_or(nodes.len() - 1);
                            path.windows(2)
                                .enumerate()
                                .filter(|&(q, _)| owner[q] >= lo && owner[q + 1] <= hi)
                                .map(|(q, w)| (seg_dist(d.c, w[0], w[1]), q))
                                .fold((f64::INFINITY, 0), |a, b| if b.0 < a.0 { b } else { a })
                        }
                        None => near(d.c),
                    };
                    if dmin < rr - 1e-4 && worst.is_none_or(|w| rr - dmin > w.0) {
                        *worst = Some((rr - dmin, qi, d, rank));
                    }
                };
                for i in 1..np.len() - 1 {
                    for nd in [np[i].0, np[i].1] {
                        if nd.id < (1usize << 40) {
                            consider(nd, Some(npr(i)), &mut worst);
                        }
                    }
                }
                for &(nd, rk, open) in &half {
                    consider(nd, Some(rk), &mut worst);
                    // the path passes the closed side's vertex on the side of the open one: it crosses the ray from
                    // the vertex through the open end (past the open end lies own copper or empty space); one passing
                    // the vertex on the other side, however far, gets its circle (zero-width bands only: their circles are
                    // too small to be entered; the full-width tan paths do better without it)
                    let far = [open[0] + (open[0] - nd.c[0]) * 100.0, open[1] + (open[1] - nd.c[1]) * 100.0];
                    let wrong = !path.windows(2).any(|w| touches(w[0], w[1], nd.c, far));
                    if hair && wrong && !kept.iter().any(|x| x.id == nd.id) && !(pin.contains(&nd.id) && nodes.iter().any(|x| x.id == nd.id)) && worst.is_none_or(|w| w.0 < 1e3) {
                        let qi = near(nd.c).1;
                        worst = Some((1e3, qi, nd, Some(rk)));
                    }
                }
                for nd in &hold_nodes {
                    consider(*nd, None, &mut worst);
                }
                let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
                for p in &base {
                    (x0, y0, x1, y1) = (x0.min(p[0]), y0.min(p[1]), x1.max(p[0]), y1.max(p[1]));
                }
                for w in m.verts_near(x0 - REACH, y0 - REACH, x1 + REACH, y1 + REACH) {
                    if hair {
                        break;
                    }
                    if inport.contains(&w) || r.empty_pt(w, l) || mine_of(w, run.v0) || mine_of(w, run.v1) || hold_nodes.iter().any(|h| h.id == (1usize << 45) + w) || !obst_l[l].contains(&w) {
                        continue;
                    }
                    if base.windows(2).map(|s| seg_dist(m.xy[w], s[0], s[1])).fold(f64::INFINITY, f64::min) > REACH {
                        continue;
                    }
                    let (dmin, qi) = near(m.xy[w]);
                    let g = *gcache.entry(w).or_insert_with(|| {
                        let q = nearest_on(m.xy[w], &path[qi..=qi + 1]).1;
                        let g = ghost(w, q);
                        if show {
                            if let Some(g) = g {
                                eprintln!("  ghost v{w} {:.3?} s {:.3} dq {dmin:.3}", g.c, g.s);
                            }
                        }
                        g
                    });
                    // a circle off the corridor moves the path off, it never flips it to the other side
                    let same_side = |g: &Nd| {
                        let (a, b) = (path[qi], path[qi + 1]);
                        let sd = (b[0] - a[0]) * (g.c[1] - a[1]) - (b[1] - a[1]) * (g.c[0] - a[0]);
                        sd * g.s > 0.0
                    };
                    if let Some(g) = g.filter(same_side) {
                        consider(g, None, &mut worst);
                    }
                }
                let Some((_, qi, nd, rank)) = worst else { break };
                if nodes.iter().any(|x| x.id == nd.id) {
                    pin.push(nd.id);
                    continue;
                }
                // a portal circle by its portal; another between the nodes owning the ends of the nearest path segment
                let pos = match rank {
                    Some(rk) => ranks.iter().position(|&x| x > rk).unwrap_or(nodes.len() - 1),
                    None => {
                        let (oa, ob) = (owner[qi], owner[(qi + 1).min(owner.len() - 1)]);
                        if oa == ob { if oa + 1 >= nodes.len() { oa } else { oa + 1 } } else { ob }
                    }
                };
                let pos = pos.clamp(1, nodes.len() - 1);
                let rk = rank.unwrap_or((ranks[pos - 1] + ranks[pos]) / 2.0);
                // opposite circles that overlap the new one: not enough room
                for x in [pos - 1, pos] {
                    let o = nodes[x];
                    if o.s * nd.s < 0.0 && o.s.abs() + nd.s.abs() > dist(o.c, nd.c) + 1e-4 {
                        over += 1;
                        deficit = deficit.max(o.s.abs() + nd.s.abs() - dist(o.c, nd.c));
                        sq.push(net);
                        if show {
                            eprintln!("  squeeze ins {:.3?} s {:.3} | {:.3?} s {:.3}", nd.c, nd.s, o.c, o.s);
                        }
                    }
                }
                nodes.insert(pos, nd);
                ranks.insert(pos, rk);
            }
            let idx: Vec<(usize, Nd)> = nodes.iter().map(|&x| (0, x)).collect();
            if show {
                eprintln!("tan {} l{l}: portals {n} over {over} deficit {deficit:.3} rounds {rounds}", m.net_names[net]);
                for (k, nd) in &idx {
                    eprintln!("  node {k} {:.3?} s {:.3} id {}", nd.c, nd.s, nd.id);
                }
            }
            path.dedup_by(|a, b| dist(*a, *b) < 1e-9);
            if path.len() < 2 {
                path = vec![p0, p1];
            }
            (Track { net, layer: l, width: r.width[net], pts: path }, over, deficit, sq, last)
        })
        .collect()
}

/// Obstacle vertex of layer l: board outline, placed via, pad center or a point on a ring of a pad
/// with copper on l (not an empty point).
pub(crate) fn is_obstacle(r: &Router, v: usize, l: usize) -> bool {
    let m = &r.m;
    let on_ring = |p: Pt, ring: &[Pt]| (0..ring.len()).any(|k| crate::geom::seg_dist(p, ring[k], ring[(k + 1) % ring.len()]) < 1e-7);
    match m.kind[v] {
        Kind::Outline => true,
        Kind::Site => r.vias[v].is_some(),
        Kind::Center => m.pads[m.owner[v].unwrap()].on(l),
        // the group with copper on l: a point where rings of two groups on different layers meet belongs to both
        Kind::Pad => m.groups[m.group_on(v, l)].iter().any(|&p| m.pads[p].on(l) && (on_ring(m.xy[v], &m.pads[p].ring) || crate::geom::in_ring(m.xy[v], &m.pads[p].ring))),
    }
}

/// Edges of the triangulation of layer l's obstacles only: pads on the layer (corners and feet on their
/// rings, centers), placed vias, the board outline; pad sides and the outline are constraints. Empty points
/// (via sites without a via, pads of other layers) are not there: the topology pins threads to them, but they
/// have no copper and no clearance, so the geometry works between real obstacles, as the cuts do.
pub(crate) fn obstacle_edges(r: &Router, l: usize) -> Vec<[usize; 2]> {
    use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
    let m = &r.m;
    let on_ring = |p: Pt, ring: &[Pt]| (0..ring.len()).any(|k| crate::geom::seg_dist(p, ring[k], ring[(k + 1) % ring.len()]) < 1e-7);
    let pads_of = |v: usize| if m.kind[v] == Kind::Pad { m.groups[m.group_on(v, l)].iter().copied().filter(|&p| m.pads[p].on(l)).collect::<Vec<_>>() } else { m.owner[v].map(|o| m.groups[m.group_of[o]].iter().copied().filter(|&p| m.pads[p].on(l)).collect::<Vec<_>>()).unwrap_or_default() };
    let vs: Vec<usize> = (0..m.xy.len()).filter(|&v| is_obstacle(r, v, l)).collect();
    let mut cdt: ConstrainedDelaunayTriangulation<Point2<f64>> = ConstrainedDelaunayTriangulation::new();
    let mut h = HashMap::new();
    let mut back = HashMap::new();
    for &v in &vs {
        if let Ok(x) = cdt.insert(Point2::new(m.xy[v][0], m.xy[v][1])) {
            h.insert(v, x);
            back.insert(x.index(), v);
        }
    }
    // constraints: mesh edges along a pad side of this layer or along the outline
    for (e, &[a, b]) in m.edges.iter().enumerate() {
        let (Some(&ha), Some(&hb)) = (h.get(&a), h.get(&b)) else { continue };
        let mid = lerp(m.xy[a], m.xy[b], 0.5);
        let side = m.edge_tris[e].iter().any(|t| t.is_none()) || pads_of(a).iter().any(|&p| on_ring(mid, &m.pads[p].ring));
        if side && cdt.can_add_constraint(ha, hb) {
            cdt.add_constraint(ha, hb);
        }
    }
    let mut out = Vec::new();
    for e in cdt.undirected_edges() {
        let [x, y] = e.vertices().map(|v| back[&v.fix().index()]);
        // inside a pad: not a portal
        let mid = lerp(m.xy[x], m.xy[y], 0.5);
        let inside = pads_of(x).iter().any(|&p| crate::geom::in_ring(mid, &m.pads[p].ring) && !on_ring(mid, &m.pads[p].ring));
        if !inside {
            out.push([x, y]);
        }
    }
    out
}
