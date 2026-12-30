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

use crate::fm::Portable;
use rustc_hash::FxHashMap as HashMap;

use crate::board::Pt;
use crate::geom::{dist, lerp, seg_seg_dist};
use crate::mesh::Kind;
use crate::router::{Router, S};

fn cross(o: Pt, a: Pt, b: Pt) -> f64 {
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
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

/// Trace section on one layer: from vertex v0 through mesh edges to v1.
pub(crate) struct Run {
    pub(crate) net: usize,
    pub(crate) l: usize,
    pub(crate) v0: usize,
    pub(crate) v1: usize,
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
                let mut j = k + 1;
                while j < st.len() && matches!(st[j], S::E { .. }) {
                    j += 1;
                }
                if j >= st.len() {
                    break;
                }
                let S::V { l: l2, v: v2, .. } = st[j] else { unreachable!() };
                if l2 == l && (v2 != v || j > k + 1) {
                    out.push(Run { net, l: l as usize, v0: v as usize, v1: v2 as usize, pi, k0: k, k1: j });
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

/// Path node: circle with center c and signed radius s (+: circle left of travel, path wraps it
/// counterclockwise; -: right; 0: point); id says which vertex and side.
#[derive(Clone, Copy)]
pub(crate) struct Nd {
    pub(crate) c: Pt,
    pub(crate) s: f64,
    pub(crate) id: usize,
    /// vertex of the circle (usize::MAX: a path end)
    pub(crate) v: usize,
    /// the radius is the exact need, without a band EPS under it: the arc is drawn round the circle, not in it
    pub(crate) tight: bool,
    /// the radius for this wire at its minimum width (neck-down), at most |s|: where zones on the two
    /// sides of the wire overlap, the wire narrows there (drawing keeps the working width where it fits)
    pub(crate) n: f64,
    /// the exact need, at the working width and at the minimum one: what of the radius is no room to draw in (the
    /// band EPS, the graze in a pad's sag). A zone shrunk against another gives up that first
    pub(crate) need: [f64; 2],
    /// the vertex lies in a neck-down zone of the wire's net: the wire may narrow across a cut from it
    pub(crate) neck: bool,
    /// no wire between the circle's centre and this one: the need is of fixed copper alone. (With wires between it
    /// counts them at their widths at this vertex, more than they take where they are narrower than there)
    pub(crate) bare: bool,
}

/// Common tangent from circle a to circle b: tangent points on a and on b. If there is no
/// tangent (circles nested), the line of centers shifted along the normal.
fn tangent(a: Nd, b: Nd) -> (Pt, Pt) {
    let dx = [b.c[0] - a.c[0], b.c[1] - a.c[1]];
    let len = dx[0].phypot(dx[1]);
    if len < 1e-12 {
        return (a.c, b.c);
    }
    let psi = dx[1].patan2(dx[0]);
    let q = (-(b.s - a.s) / len).clamp(-1.0, 1.0);
    let th = psi + q.pasin();
    let n = [th.psin(), -th.pcos()];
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
    let a0 = (t_in[1] - c[1]).patan2(t_in[0] - c[0]);
    let a1 = (t_out[1] - c[1]).patan2(t_out[0] - c[0]);
    let tau = std::f64::consts::TAU;
    let sw = if nd.s > 0.0 { (a1 - a0).rem_euclid(tau) } else { -(a0 - a1).rem_euclid(tau) };
    // a full turn to rounding: tangents meeting at one point
    if sw.abs() > tau - 1e-9 {
        0.0
    } else {
        sw
    }
}

/// How far the path turns back on node k (`arc_sweep` over half a turn), rad, and how deep it cuts into the circle
/// drawn as a kink there.
fn turn_back(nodes: &[Nd], k: usize) -> (f64, f64) {
    let sw = arc_sweep(nodes[k], tangent(nodes[k - 1], nodes[k]).1, tangent(nodes[k], nodes[k + 1]).0).abs();
    if sw <= std::f64::consts::PI { (0.0, 0.0) } else { (std::f64::consts::TAU - sw, nodes[k].s.abs() * (1.0 + (sw / 2.0).pcos())) }
}

/// Where a path along the segment `a` turns onto the segment `b`: their lines' crossing, held to each of them.
fn turn_at(a: (Pt, Pt), b: (Pt, Pt)) -> (Pt, Pt) {
    let (u, v) = ([a.1[0] - a.0[0], a.1[1] - a.0[1]], [b.1[0] - b.0[0], b.1[1] - b.0[1]]);
    let den = cross2(u, v);
    if den.abs() < 1e-15 {
        return (a.1, b.0);
    }
    let w = [b.0[0] - a.0[0], b.0[1] - a.0[1]];
    let (s, t) = ((cross2(w, v) / den).clamp(0.0, 1.0), (cross2(w, u) / den).clamp(0.0, 1.0));
    ([a.0[0] + s * u[0], a.0[1] + s * u[1]], [b.0[0] + t * v[0], b.0[1] + t * v[1]])
}

/// A turn back by less than this (rad) on a node the path keeps is drawn as a kink at the tangent points, not
/// as a loop round the circle.
const KINK: f64 = 0.05;

/// Polyline over nodes: tangents between circles and arcs on them (chord vertices on the circumscribed
/// circle so chords do not cut inside), with for each point the index of the node (in the input list) it
/// belongs to, and the remaining nodes. Nodes `pin` are never removed (the path without them enters them):
/// a reverse arc on such a node becomes a kink at the tangent points.
pub(crate) fn disk_path_pin(nodes: &[Nd], pin: &[usize]) -> (Vec<Pt>, Vec<usize>, Vec<Nd>, Vec<Option<Arc>>) {
    disk_path_keep(nodes, pin, &|_, _, _, _, _| false, &|_, _| false)
}

/// As `disk_path_pin`; `keep(a, k, b, p, q)` (indices into `nodes`, the bypass tangent p→q from a to b) may veto
/// removing node k: the bypass would change the wire's homotopy; `between(a, b)`: the wire passes between the
/// centres of nodes a and b, not next to each other in the path. Last: for each segment, the circle it is a
/// chord of (the drawn wire follows the circle itself there).
pub(crate) fn disk_path_keep(nodes: &[Nd], pin: &[usize], keep: &dyn Fn(usize, usize, usize, Pt, Pt) -> bool, between: &dyn Fn(usize, usize) -> bool) -> (Vec<Pt>, Vec<usize>, Vec<Nd>, Vec<Option<Arc>>) {
    // a node whose arc exceeds half a turn is not touched by the path (tangent to the neighboring
    // node passes by it): remove it and recompute
    let mut nodes = nodes.to_vec();
    let mut orig: Vec<usize> = (0..nodes.len()).collect();
    // a node whose circle lies inside another's on the same side is never touched by a path round that one
    // (and the tangent between nested circles is degenerate): drop it
    loop {
        let n = nodes.len();
        let inside = |k: usize, j: usize| {
            let (a, b) = (nodes[k], nodes[j]);
            j != k && a.id & !DUP != b.id & !DUP && a.s * b.s > 0.0 && dist(a.c, b.c) + a.s.abs() <= b.s.abs() + 1e-9
        };
        let Some(k) = (1..n.saturating_sub(1)).find(|&k| !pin.contains(&nodes[k].id) && (1..n - 1).any(|j| inside(k, j))) else { break };
        nodes.remove(k);
        orig.remove(k);
    }
    // the tangent past node k, the neighbours it leaves side by side, on opposite sides and overlapping, shrunk
    // as they then are
    let past = |ns: &[Nd], k: usize| {
        let (mut x, mut y) = (ns[k - 1], ns[k + 1]);
        if let Some((rx, ry)) = opposite_fit(x, y) {
            (x.s, y.s) = (rx * x.s.signum(), ry * y.s.signum());
        }
        tangent(x, y)
    };
    let mut swapped: Vec<(usize, usize)> = Vec::new();
    // nodes on opposite sides that overlap: shrunk again whenever a node between them goes
    let tans = loop {
        // a second wrap of a circle next to the first (the node between them gone) is the same wrap: one node,
        // the smaller of the two (each may have shrunk against its other neighbour); the tangent between
        // concentric circles is degenerate
        while let Some(k) = (2..nodes.len().saturating_sub(1)).find(|&k| nodes[k].id & !DUP == nodes[k - 1].id & !DUP && nodes[k].s * nodes[k - 1].s > 0.0) {
            let j = if pin.contains(&nodes[k].id) && !pin.contains(&nodes[k - 1].id) { k - 1 } else { k };
            let i = 2 * k - 1 - j;
            if nodes[j].s.abs() < nodes[i].s.abs() {
                nodes[i].s = nodes[j].s;
            }
            nodes[i].n = nodes[i].n.min(nodes[j].n);
            nodes.remove(j);
            orig.remove(j);
        }
        shrink_opposite(&mut nodes, &|i, j| between(orig[i], orig[j]));
        // shrunk, a circle may have come to lie inside the one next to it on its side: no tangent between them
        let within = |k: usize, j: usize| {
            let (a, b) = (nodes[k], nodes[j]);
            a.s * b.s > 0.0 && dist(a.c, b.c) + a.s.abs() <= b.s.abs() + 1e-9
        };
        if let Some(k) = (1..nodes.len().saturating_sub(1)).find(|&k| k > 1 && within(k, k - 1) || k + 2 < nodes.len() && within(k, k + 1)) {
            nodes.remove(k);
            orig.remove(k);
            continue;
        }
        let tans: Vec<(Pt, Pt)> = nodes.windows(2).map(|w| tangent(w[0], w[1])).collect();
        // two circles with a gap between them, one on each side of the path, touch it in the order of the path aslant
        // through the gap, not of their places along the band: in the wrong order it turns back on them, and each in
        // turn would go for the other's sake. Swapped (once) if the path then turns back on neither
        let aslant = (1..nodes.len().saturating_sub(2)).find(|&k| {
            let (a, b) = (nodes[k], nodes[k + 1]);
            if a.s * b.s >= 0.0 || swapped.contains(&(a.id, b.id)) || swapped.contains(&(b.id, a.id)) {
                return false;
            }
            let ns = [nodes[k - 1], b, a, nodes[k + 2]];
            let back = |i: usize| turn_back(&nodes, i).0 > 0.0 && {
                let (p, q) = past(&nodes, i);
                !keep(orig[i - 1], orig[i], orig[i + 1], p, q)
            };
            (back(k) || back(k + 1)) && turn_back(&ns, 1).0 == 0.0 && turn_back(&ns, 2).0 == 0.0
        });
        if let Some(k) = aslant {
            swapped.push((nodes[k].id, nodes[k + 1].id));
            nodes.swap(k, k + 1);
            orig.swap(k, k + 1);
            continue;
        }
        // of such nodes remove the one the detour passes with the largest margin (greedily taking
        // the first in a tight gap may remove the wrong one, and the needed one turns out "needed")
        let bad = (1..nodes.len().saturating_sub(1))
            .filter_map(|k| {
                let nd = nodes[k];
                let sw = arc_sweep(nd, tans[k - 1].1, tans[k].0).abs();
                let tau = std::f64::consts::TAU;
                if nd.s.abs() < 1e-9 || sw <= std::f64::consts::PI {
                    return None;
                }
                // removal allowed only if the tangent past the node stays outside its circle and on the right side
                let (a, b) = past(&nodes, k);
                let side = cross2([b[0] - a[0], b[1] - a[1]], [nd.c[0] - a[0], nd.c[1] - a[1]]);
                let margin = seg_dist(nd.c, a, b) - nd.s.abs();
                // a pinned node turned back a little is kept as a kink while the path past it would touch it; once
                // the path clears it by the band of a trace (another node now holds the path off it) the kink
                // would only cut into the nodes beside it (the tangent into it passes the next one on the other
                // side)
                if pin.contains(&nd.id) && tau - sw < PIN_REV && margin < EPS {
                    return None;
                }
                // small reverse turn: the node is not really wrapped (near touch), its detour
                // may graze the circle by microns
                let small = tau - sw < 0.6;
                let tol = if small { GRAZE } else { 1e-6 };
                if keep(orig[k - 1], orig[k], orig[k + 1], a, b) {
                    return None;
                }
                (margin >= -tol && (side * nd.s > 0.0 || small)).then_some((pin.contains(&nd.id), margin, sw, k))
            })
            // a pinned node (one the path failed to hold) goes last, and of pinned ones the one turned back the
            // most: the others that go may be what turned it back
            .max_by(|x, y| y.0.cmp(&x.0).then(if x.0 { y.2.total_cmp(&x.2) } else { x.1.total_cmp(&y.1) }))
            .map(|x| x.3);
        match bad {
            Some(k) => {
                if dbg_flags().rm {
                    eprintln!("rm node {:?} s {:.4} sweep {:.3}", nodes[k].c, nodes[k].s, arc_sweep(nodes[k], tans[k - 1].1, tans[k].0));
                }
                nodes.remove(k);
                orig.remove(k);
            }
            None => {
                // two circles on one side of the path, one nearly in the other, touch it the one after the other by
                // where their outlines cross, not by their places along the band: in the wrong order the path turns
                // back on the first. Swapped (once) if it turns back by more than a kink and the turns back then cut
                // less deep into the circles, with what the swap shrinks of them and the nodes beside them. A node the
                // wire winds round (past it is another homotopy) is no turn back, however far the path goes round it
                let swap = (1..nodes.len().saturating_sub(2)).find(|&k| {
                    let (a, b) = (nodes[k], nodes[k + 1]);
                    if a.s * b.s <= 0.0 || swapped.contains(&(a.id, b.id)) || swapped.contains(&(b.id, a.id)) {
                        return false;
                    }
                    // `ns`: four nodes in a row, `at` their places in `nodes`; the turn back on the i-th
                    let turn = |ns: &[Nd], at: [usize; 4], i: usize| {
                        let (p, q) = past(ns, i);
                        if keep(orig[at[i - 1]], orig[at[i]], orig[at[i + 1]], p, q) { (0.0, 0.0) } else { turn_back(ns, i) }
                    };
                    let (now, then) = ([k - 1, k, k + 1, k + 2], [k - 1, k + 1, k, k + 2]);
                    let (x, y) = (turn(&nodes[k - 1..k + 3], now, 1), turn(&nodes[k - 1..k + 3], now, 2));
                    if x.0.max(y.0) < KINK {
                        return false;
                    }
                    let mut ns = nodes[k - 1..k + 3].to_vec();
                    ns.swap(1, 2);
                    let old: Vec<f64> = ns.iter().map(|x| x.s.abs()).collect();
                    shrink_opposite(&mut ns, &|_, _| false);
                    let shrunk = ns.iter().zip(old).map(|(x, r)| r - x.s.abs()).fold(0.0, f64::max);
                    turn(&ns, then, 1).1 + turn(&ns, then, 2).1 + shrunk < x.1 + y.1 - 1e-9
                });
                let Some(k) = swap else { break tans };
                swapped.push((nodes[k].id, nodes[k + 1].id));
                nodes.swap(k, k + 1);
                orig.swap(k, k + 1);
            }
        }
    };
    let mut pts = vec![tans[0].0];
    let mut own = vec![orig[0]];
    let mut arcs = Vec::new();
    for k in 1..nodes.len() {
        let t_in = tans[k - 1].1;
        pts.push(t_in);
        own.push(orig[k]);
        arcs.push(None);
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
        let a0 = (t_in[1] - c[1]).patan2(t_in[0] - c[0]);
        let sw = arc_sweep(nd, t_in, t_out);
        let back = std::f64::consts::TAU - sw.abs();
        // a turn back on a node the wire does not wind round (past it is the same homotopy) that the path could not
        // drop: a kink, however far it turns back. Drawn as an arc it is a loop round the circle, the path then
        // passes every feature about it on the other side and takes their zones in one after another
        let turned = || {
            let (a, b) = past(&nodes, k);
            !keep(orig[k - 1], orig[k], orig[k + 1], a, b)
        };
        let sw = if back < KINK || pin.contains(&nd.id) && back < PIN_REV || sw.abs() > std::f64::consts::PI && turned() { 0.0 } else { sw };
        if dbg_flags().sw && sw.abs() > 3.0 {
            let (a, b) = tangent(nodes[k - 1], nodes[k + 1]);
            eprintln!("bigarc {:.3?} s {:.4} sweep {:.3} pin {} margin {:.4}", nd.c, nd.s, sw, pin.contains(&nd.id), seg_dist(nd.c, a, b) - r);
        }
        if sw.abs() < 1e-9 {
            // a kink: the path turns where the tangents in and out come nearest, not at the far one's point and back
            // to the near one's (a spur as long as the turn is wide on the circle). They lie outside the circle
            let mut t_out = t_out;
            if back < std::f64::consts::PI {
                let (p, q) = turn_at((pts[pts.len() - 2], t_in), (t_out, tans[k].1));
                if seg_dist(c, p, q) >= seg_dist(c, t_in, t_out) - 1e-9 {
                    *pts.last_mut().unwrap() = p;
                    t_out = q;
                }
            }
            pts.push(t_out);
            own.push(orig[k]);
            arcs.push(None);
            continue;
        }
        // every trace keeps to a band EPS wide at its vertex (the circle radius is the top of it): the arc is a
        // polygon inscribed in the circle with chords no closer than r - EPS; stacks count a band per trace
        let half = ((r - EPS).max(0.0) / r).pacos().max(1e-3);
        let steps = (sw.abs() / (2.0 * half)).ceil().max(1.0) as usize;
        // a tight circle: vertices on the circumscribed circle of the step, so every chord touches it
        let rr = if nd.tight { r / (sw.abs() / (2.0 * steps as f64)).pcos() } else { r };
        for j in 1..=steps {
            let a = a0 + sw * (j as f64 - 0.5) / steps as f64;
            pts.push([c[0] + rr * a.pcos(), c[1] + rr * a.psin()]);
            own.push(orig[k]);
            arcs.push(Some(Arc { c, r }));
        }
        pts.push(t_out);
        own.push(orig[k]);
        arcs.push(Some(Arc { c, r }));
    }
    (pts, own, nodes, arcs)
}

/// Drops points closer than KiCad's resolution (1 nm) to the one before, with the segments between: such
/// a segment is written as a track of zero length.
pub(crate) fn dedup_path(pts: &mut Vec<Pt>, arcs: &mut Vec<Option<Arc>>) {
    let mut k = 1;
    while k < pts.len() {
        if dist(pts[k - 1], pts[k]) < 1e-6 {
            pts.remove(k);
            // the merged point is the earlier one: the segment after it goes on from there
            arcs.remove(k - 1);
        } else {
            k += 1;
        }
    }
}

/// Nodes on opposite sides of the path, next to each other or with the wire passing `between` their centres
/// anyway (others of either side beside them), whose circles touch or overlap have no inner tangent (or
/// it degenerates and the arc becomes a full turn): shrink them, leaving a gap (`opposite_fit`).
fn shrink_opposite(nodes: &mut [Nd], between: &dyn Fn(usize, usize) -> bool) {
    for _ in 0..3 {
        for k in 0..nodes.len() {
            for j in k + 1..nodes.len() {
                let (a, b) = (nodes[k], nodes[j]);
                let Some((ra, rb)) = opposite_fit(a, b).filter(|_| j == k + 1 || between(k, j)) else { continue };
                nodes[k].s = ra * a.s.signum();
                nodes[j].s = rb * b.s.signum();
                nodes[k].n = nodes[k].n.min(ra);
                nodes[j].n = nodes[j].n.min(rb);
            }
        }
    }
}

/// The radii two nodes on opposite sides of the path are shrunk to where their circles touch or overlap
/// (see `shrink_opposite`), none where they leave a gap. As little as needed: first toward their radii for the
/// narrow wire (only across a cut where the wire may narrow), then toward their exact needs, and below those only
/// if they overlap too. (Scaled together with what is no need of it, a zone went under its need beside a larger
/// one: between the pins of a row, where the narrow wire fits exactly, it was drawn microns off the middle.) Of
/// a circle with wires between and a bare one only the first goes under its need.
pub(crate) fn opposite_fit(a: Nd, b: Nd) -> Option<(f64, f64)> {
    if a.s * b.s >= 0.0 {
        return None;
    }
    // the gap left: between circles all but touching the path would turn square across the cut
    let lim = (dist(a.c, b.c) - 1e-3).max(0.0);
    // the wire narrows across the cut between them only where one of its ends is in a neck-down zone
    let neck = a.neck || b.neck;
    let mut x = (a.s.abs(), b.s.abs());
    if x.0 + x.1 <= lim {
        return None;
    }
    let need = |z: &Nd| z.need[neck as usize];
    for to in [neck.then_some((a.n, b.n)), Some((need(&a), need(&b)))].into_iter().flatten() {
        let y = (x.0.min(to.0), x.1.min(to.1));
        if y.0 + y.1 <= lim {
            let t = (x.0 + x.1 - lim) / (x.0 + x.1 - y.0 - y.1);
            return Some((x.0 - t * (x.0 - y.0), x.1 - t * (x.1 - y.1)));
        }
        x = y;
    }
    match (a.bare, b.bare) {
        (true, false) if x.0 < lim => return Some((x.0, lim - x.0)),
        (false, true) if x.1 < lim => return Some((lim - x.1, x.1)),
        _ => {}
    }
    let q = lim / (x.0 + x.1).max(1e-12);
    Some((x.0 * q, x.1 * q))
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
/// How far a path may pass inside the circle of a node it drops as only touched (a small reverse turn), mm.
/// Pad zones are this much larger (`vertex_core`), so the dropped node's copper keeps its clearance.
pub(crate) const GRAZE: f64 = 0.005;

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

/// Circle a segment of a track is a chord of: the wire is drawn on the circle there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arc {
    pub c: Pt,
    pub r: f64,
}

impl Arc {
    /// How far the arc over the chord a-b bulges out of it.
    pub(crate) fn sag(&self, a: Pt, b: Pt) -> f64 {
        (self.r - dist(self.c, crate::geom::lerp(a, b, 0.5))).max(0.0)
    }
}

/// Track: net, layer, width, polyline, and for each segment the circle it is a chord of.
pub struct Track {
    pub net: usize,
    pub layer: usize,
    pub width: f64,
    pub pts: Vec<Pt>,
    pub arcs: Vec<Option<Arc>>,
}

/// An arc as drawn: the points `from..=to` of a track replaced by the arc of circle (c, r) from angle `a0`
/// turning by `sw` (signed, at most half a turn).
pub struct DrawnArc {
    pub from: usize,
    pub to: usize,
    pub c: Pt,
    pub r: f64,
    pub a0: f64,
    pub sw: f64,
}

impl DrawnArc {
    /// Point at fraction t of the arc.
    pub fn at(&self, t: f64) -> Pt {
        let a = self.a0 + self.sw * t;
        [self.c[0] + self.r * a.pcos(), self.c[1] + self.r * a.psin()]
    }
}

impl Track {
    /// Runs of segments that are chords of one circle, each drawn as the circle's arc from the first point
    /// of the run to the last (projected on the circle: a vertex of a tight circle's polygon lies off it).
    /// An arc longer than half a turn is split.
    pub fn drawn_arcs(&self) -> Vec<DrawnArc> {
        let ang = |c: Pt, p: Pt| (p[1] - c[1]).patan2(p[0] - c[0]);
        let turn = |c, a, b| {
            let d = ang(c, b) - ang(c, a);
            (d + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
        };
        let mut out = Vec::new();
        let mut k = 0;
        while k < self.arcs.len() {
            let Some(a) = self.arcs[k] else {
                k += 1;
                continue;
            };
            let (from, mut sw) = (k, 0.0);
            // a chord turns by less than half a turn (a step of the polygon): every run takes at least one
            while k < self.arcs.len() && self.arcs[k] == Some(a) && (k == from || (sw + turn(a.c, self.pts[k], self.pts[k + 1])).abs() <= std::f64::consts::PI) {
                sw += turn(a.c, self.pts[k], self.pts[k + 1]);
                k += 1;
            }
            out.push(DrawnArc { from, to: k, c: a.c, r: a.r, a0: ang(a.c, self.pts[from]), sw });
        }
        out
    }
}

#[derive(Default, Debug)]
pub struct InflateStats {
    /// portals where traces did not fit with offsets (squeezed to a point)
    pub squeezed: usize,
    /// largest space deficit between circles on opposite sides of the corridor, mm
    pub deficit: f64,
}

/// Distance from vertex v to the copper edge of a trace of net `net`: a foreign obstacle's clearance (with
/// the sag of its outline there, and for a pad the graze `GRAZE`, which a zone gives up where it is short of room:
/// it is no part of the room a wire needs); own pad or via, or empty space, 0 (the trace's copper may touch the corner).
pub(crate) fn vertex_core(r: &Router, v: usize, l: usize, net: usize) -> f64 {
    let m = &r.m;
    match m.kind[v] {
        Kind::Center => 0.0,
        Kind::Pad => {
            let g = m.group_on(v, l);
            let on: Vec<_> = m.groups[g].iter().map(|&p| &m.pads[p]).filter(|p| p.on(l)).collect();
            if on.is_empty() {
                // no pad on this layer: empty space
                return 0.0;
            }
            if on.iter().all(|p| p.net == Some(net)) {
                0.0
            } else {
                r.clr_for(v, l, net) + GRAZE
            }
        }
        Kind::Site => {
            if r.vias[v] == Some(net as u32) {
                0.0
            } else {
                r.clr_for(v, l, net)
            }
        }
        Kind::Outline => r.vclr(v, l),
    }
}



/// Tracks of the wires with their widths. A net with neck-down is drawn at its working width where that
/// fits and narrowed to its minimum elsewhere: the construction keeps every wire legal at the width it
/// took at each vertex (`w_at`), the minimum where an end or a tight place needed it, so each segment
/// starts at the minimum and is widened when the wide segment clears foreign copper (pads by their true
/// outline, vias, the board edge at its vertices) and the tracks drawn so far, at their current widths.
/// Narrow outside a neck-down zone is legal: KiCad's minimum there is the board's.
pub(crate) fn tracks_from(r: &Router, out: Vec<Option<Track>>) -> Vec<Track> {
    let m = &r.m;
    let wires: Vec<Track> = out.into_iter().flatten().collect();
    // per segment width; necked nets start at their minimum
    let mut ws: Vec<Vec<f64>> = wires
        .iter()
        .map(|t| vec![r.w_min_net(t.net); t.pts.len().saturating_sub(1)])
        .collect();
    // segments in grid cells per layer
    const CELL: f64 = 1.0;
    let cell = |p: Pt| ((p[0] / CELL).floor() as i64, (p[1] / CELL).floor() as i64);
    let mut grid: HashMap<(usize, i64, i64), Vec<(u32, u32)>> = HashMap::default();
    for (i, t) in wires.iter().enumerate() {
        for k in 0..t.pts.len().saturating_sub(1) {
            let (c0, c1) = (cell(t.pts[k]), cell(t.pts[k + 1]));
            for x in c0.0.min(c1.0)..=c0.0.max(c1.0) {
                for y in c0.1.min(c1.1)..=c0.1.max(c1.1) {
                    grid.entry((t.layer, x, y)).or_default().push((i as u32, k as u32));
                }
            }
        }
    }
    let reach = r.width.iter().copied().fold(0.0, f64::max) + r.clr.max_ww + 1.0;
    for i in 0..wires.len() {
        let t = &wires[i];
        let (net, l, wo) = (t.net, t.layer, r.width[t.net]);
        if r.w_min_net(net) >= wo {
            continue;
        }
        for k in 0..t.pts.len() - 1 {
            let (a, b) = (t.pts[k], t.pts[k + 1]);
            let (x0, y0) = (a[0].min(b[0]) - reach, a[1].min(b[1]) - reach);
            let (x1, y1) = (a[0].max(b[0]) + reach, a[1].max(b[1]) + reach);
            // the drawn arc over a chord bulges out of it
            let half = wo / 2.0 + t.arcs[k].map_or(0.0, |c| c.sag(a, b));
            let pads = m.pads.iter().filter(|p| {
                p.net != Some(net) && p.on(l) && p.bbox[0] <= x1 && p.bbox[2] >= x0 && p.bbox[1] <= y1 && p.bbox[3] >= y0
            });
            let pads_ok = pads.into_iter().all(|p| {
                let n = p.ring.len();
                let d = (0..n).map(|j| seg_seg_dist(a, b, p.ring[j], p.ring[(j + 1) % n]) - p.esag[j]).fold(f64::INFINITY, f64::min);
                d >= r.pad_clr(l, p, net) + half
            });
            let verts_ok = || {
                m.verts_near(x0, y0, x1, y1).all(|v| {
                    let need = match m.kind[v] {
                        Kind::Site if r.vias[v].is_some_and(|n| n as usize != net) => r.clr_for(v, l, net),
                        Kind::Outline => r.vclr(v, l),
                        _ => return true,
                    };
                    seg_dist(m.xy[v], a, b) >= need + half
                })
            };
            let tracks_ok = || {
                let (c0, c1) = (cell([x0, y0]), cell([x1, y1]));
                (c0.0..=c1.0).all(|x| {
                    (c0.1..=c1.1).all(|y| {
                        grid.get(&(l, x, y)).is_none_or(|v| {
                            v.iter().all(|&(j, s)| {
                                let o = &wires[j as usize];
                                o.net == net || {
                                    let (c, d) = (o.pts[s as usize], o.pts[s as usize + 1]);
                                    let sag = o.arcs[s as usize].map_or(0.0, |x| x.sag(c, d));
                                    seg_seg_dist(a, b, c, d) >= r.cw(l, net, o.net) + half + ws[j as usize][s as usize] / 2.0 + sag
                                }
                            })
                        })
                    })
                })
            };
            if pads_ok && verts_ok() && tracks_ok() {
                ws[i][k] = wo;
            }
        }
    }
    let mut tracks = Vec::new();
    for (t, w) in wires.into_iter().zip(ws) {
        let mut cur: Option<Track> = None;
        for k in 0..t.pts.len().saturating_sub(1) {
            match &mut cur {
                Some(c) if (c.width - w[k]).abs() < 1e-9 => {
                    c.pts.push(t.pts[k + 1]);
                    c.arcs.push(t.arcs[k]);
                }
                _ => {
                    if let Some(c) = cur.take() {
                        tracks.push(c);
                    }
                    cur = Some(Track { net: t.net, layer: t.layer, width: w[k], pts: vec![t.pts[k], t.pts[k + 1]], arcs: vec![t.arcs[k]] });
                }
            }
        }
        tracks.extend(cur);
    }
    tracks
}

fn touches(p: Pt, q: Pt, a: Pt, b: Pt) -> bool {
    let eps = 1e-9;
    let d1 = cross(p, q, a);
    let d2 = cross(p, q, b);
    let d3 = cross(a, b, p);
    let d4 = cross(a, b, q);
    let sc = (q[0] - p[0]).phypot(q[1] - p[1]).max(1e-12);
    let sa = (b[0] - a[0]).phypot(b[1] - a[1]).max(1e-12);
    d1 * d2 <= eps * sc * sc && d3 * d4 <= eps * sa * sa
}

/// Radius of the circle of vertex v for a trace of net `net`, `wi` wide: vertex core, then traces between (nets
/// and widths from the vertex outward, without those that run into its copper; adjacent same-net ones share copper; the
/// outermost of our own net is not counted) with clearances, plus half width; `eps` per trace (the band EPS, or 0 for the exact need).
/// Full stack (Gao et al.: rank on ray from vertex).
pub(crate) fn stack_radius(r: &Router, v: usize, l: usize, net: usize, wi: f64, between: impl Iterator<Item = (usize, f64)>, eps: f64) -> f64 {
    let core0 = vertex_core(r, v, l, net);
    // own net in the stack takes space only if there is a foreign one beyond it (farther from vertex):
    // our own other pass, wrapped by a foreign trace
    let mut list: Vec<(usize, f64)> = between.collect();
    while list.last().is_some_and(|x| x.0 == net) {
        list.pop();
    }
    let mut pos = 0.0;
    let mut prev: Option<(usize, f64)> = None;
    for (n, w) in list {
        if prev.is_some_and(|p| p.0 == n) {
            continue;
        }
        // inner edge of each trace's band; the band of the one inside is EPS wide. Each keeps off the vertex's
        // copper too (the vertex's own net, inside, need not)
        let bare = vertex_core(r, v, l, n) + w / 2.0;
        pos = match prev {
            None => bare,
            Some((pn, pw)) => bare.max(pos + eps + pw / 2.0 + r.cw(l, pn, n) + w / 2.0),
        };
        prev = Some((n, w));
    }
    let rr = match prev {
        None => core0 + wi / 2.0,
        Some((pn, pw)) => (core0 + wi / 2.0).max(pos + eps + pw / 2.0 + r.cw(l, pn, net) + wi / 2.0),
    };
    rr + eps
}

/// Spacing between hairline bands wrapping one vertex, mm: the band of rank k (k bands inside it) wraps
/// the vertex at radius HAIR * (k + 1). Bands are zero-width rubber bands; the ranks only keep their order
/// at shared corners so that cut contents can be read off the geometry.
pub(crate) const HAIR: f64 = 1e-3;
/// Flag on a node id: a second wrap of the same zone (the path holds a wall's end again, `theory`).
pub(crate) const DUP: usize = 1 << 62;

/// Hairline rubber bands of the runs, pulled taut over the obstacle triangulation: zero-width paths round
/// circles of radius HAIR * (rank + 1) at the portal vertices, in the topology's order. Per run the band
/// and its final nodes (`Nd::v` is the vertex of a circle).
pub(crate) fn tan_runs(r: &Router, runs: &[Run]) -> Vec<(Track, Vec<Nd>)> {
    use rayon::prelude::*;
    let m = &r.m;
    let mine_of = |x: usize, end: usize| x == end || m.owner[end].is_some_and(|o| m.in_group(x, m.group_of[o]));
    let dbg = std::env::var("RB_DEBUG_NET").ok();
    let dbg_edge = std::env::var("RB_DEBUG_EDGE").ok();
    let cidx = r.chord_index();
    // portals of each run on the obstacle triangulation: every obstacle edge carries the cut content in order
    // (from the topology chords); each crossing goes to its run, ordered along the run by window and place
    let mut run_of: HashMap<(usize, usize), Vec<usize>> = HashMap::default();
    for (i, run) in runs.iter().enumerate() {
        run_of.entry((run.net, run.pi)).or_default().push(i);
    }
    type Port = (f64, [(usize, Vec<usize>); 2]);
    let ports: Vec<Vec<Port>> = {
        let per_layer: Vec<Vec<(usize, Port)>> = (0..m.layers.len())
            .into_par_iter()
            .map(|l| {
                if runs.iter().all(|x| x.l != l) {
                    return Vec::new();
                }
                let oe = obstacle_edges(r, l);
                // the box of the layer's runs: an edge clear of it meets none
                let pts = runs.iter().filter(|x| x.l == l).flat_map(|x| r.paths[x.net][x.pi][x.k0..=x.k1].iter().map(|s| r.pos(s)));
                let bb = pts.fold([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY], |b, p| [b[0].min(p[0]), b[1].min(p[1]), b[2].max(p[0]), b[3].max(p[1])]);
                let clear = |a: Pt, b: Pt| (0..2).any(|k| a[k].max(b[k]) < bb[k] - 1e-6 || a[k].min(b[k]) > bb[k + 2] + 1e-6);
                // raw crossings of each obstacle edge in order from its first end: (run, place along the run, chord direction)
                let mut lists: Vec<Vec<(usize, f64, Pt, usize)>> = Vec::with_capacity(oe.len());
                for &[u, v] in &oe {
                    if clear(m.xy[u], m.xy[v]) {
                        lists.push(Vec::new());
                        continue;
                    }
                    // a chord ending on the edge (which may be a mesh edge: the walk sees the chords of one side of it)
                    // crosses there in its travel direction; chord k ending there and chord k+1 starting at the same point,
                    // both on the walked side, only touch the edge
                    let mut li: Vec<(usize, f64, Pt, usize, f64)> = Vec::new();
                    for (sx, n, pi, k, along, dir) in r.seg_chords(l, u, v, &cidx, false) {
                        let Some(ri) = run_of.get(&(n as usize, pi)).and_then(|rs| rs.iter().copied().find(|&i| runs[i].l == l && runs[i].k0 <= k && k < runs[i].k1)) else { continue };
                        let key = k as f64 + along;
                        // the run goes along the edge from one of its states to another: chords on the edge are not met
                        let along_edge = |a: f64, b: f64| {
                            let (i, j) = (a.min(b).round(), a.max(b).round());
                            (a.min(b) - i).abs() < 1e-6 && (a.max(b) - j).abs() < 1e-6 && r.paths[n as usize][pi][i as usize..=j as usize].iter().all(|s| seg_dist(r.pos(s), m.xy[u], m.xy[v]) < 1e-7)
                        };
                        if let Some(q) = li.iter().rposition(|x| x.0 == ri && ((x.4 - sx).abs() < 1e-6 && (x.1 - key).abs() < 1e-6 || along_edge(x.1, key))) {
                            // the run passes through a point of the edge (a vertex on it) or along a part of it: it
                            // touches the edge if it comes from and goes to the same side, else it crosses there once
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
                    if dbg_edge.as_deref().is_some_and(|x| x == format!("{u},{v}") || x == format!("{v},{u}")) {
                        eprintln!("edge v{u} {:.3?} -> v{v} {:.3?} l{l}", m.xy[u], m.xy[v]);
                        for x in &li {
                            eprintln!("  at {:.4} run {} {} key {:.3} dir {:.3?}", x.4, x.0, m.net_names[x.3], x.1, x.2);
                        }
                    }
                    let li: Vec<(usize, f64, Pt, usize)> = li.into_iter().map(|x| (x.0, x.1, x.2, x.3)).collect();
                    lists.push(li);
                }
                // per run: crossings in order along it, reduced (the same edge twice in a row encloses no obstacle)
                let mut seq: HashMap<usize, Vec<(f64, usize, usize)>> = HashMap::default();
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
                let mut adj: HashMap<usize, Vec<usize>> = HashMap::default();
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
                    // a zero-width band keeps to its corridor in its own copper too (it starts at the pad's
                    // vertex; the sliding end is the clip at the copper's boundary)
                    rad[k][sd] = HAIR * (1 + st.len()) as f64;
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
                    while e < n && sides[e][sd].0 == v {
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
            for _ in 0..3 {
                for i in 0..n {
                    for j in i.saturating_sub(8)..(i + 9).min(n) {
                        let (a, b) = (sides[i][0].0, sides[j][1].0);
                        if a == b || empty[i][0] || empty[j][1] {
                            continue;
                        }
                        let d = dist(m.xy[a], m.xy[b]);
                        let sum = rad[i][0] + rad[j][1];
                        if sum > d + 1e-9 {
                            if sum - d > 1e-4 {
                                over += 1;
                                deficit = deficit.max(sum - d);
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
            let start = Nd { c: p0, s: 0.0, id: usize::MAX - 1, v: usize::MAX, tight: false, n: 0.0, need: [0.0; 2], neck: false, bare: false };
            let end = Nd { c: p1, s: 0.0, id: usize::MAX, v: usize::MAX, tight: false, n: 0.0, need: [0.0; 2], neck: false, bare: false };
            let node = |k: usize, sd: usize| -> Nd {
                let s = rad[k][sd];
                Nd { c: m.xy[sides[k][sd].0], s: if sd == 0 { s } else { -s }, id: bid[k][sd], v: sides[k][sd].0, tight: false, n: s.abs(), need: [s.abs(); 2], neck: false, bare: false }
            };
            // a portal empty on both sides is dropped
            let mut np: Vec<(Nd, Nd)> = vec![(start, start)];
            let mut keep: Vec<usize> = Vec::new();
            // a portal open on one side holds the path only on its other side: no funnel portal (any point
            // standing for the open side turns the portal and can send the path back), its circle is inserted
            // like the others, by its place along the run
            let mut half: Vec<(Nd, f64, Pt)> = Vec::new();
            for k in 0..n {
                let open = |sd: usize| empty[k][sd];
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
                    let f = |sd: usize| format!("v{} {:.3?} {} r {:.3} {:?}", sides[k][sd].0, m.xy[sides[k][sd].0], if empty[k][sd] { "E" } else { "" }, rad[k][sd], m.kind[sides[k][sd].0]);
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
            let hold_nodes: Vec<Nd> = holds[ri]
                .iter()
                .filter(|h| !sides.iter().any(|sd| sd[0].0 == h.0 || sd[1].0 == h.0))
                .filter(|h| !r.empty_pt(h.0, l) && !((mine_of(h.0, run.v0) || mine_of(h.0, run.v1)) && !h.2.iter().any(|&x| x != net)))
                .filter_map(|(w, side, st)| {
                    let c = m.xy[*w];
                    // a circle over an end of the run: there the end pad holds the trace, not this vertex
                    let rr = HAIR * (1 + st.len()) as f64;
                    (rr < dist(c, p0) && rr < dist(c, p1)).then_some(Nd { c, s: if *side == 0 { rr } else { -rr }, id: (1usize << 45) + w, v: *w, tight: false, n: rr, need: [rr; 2], neck: false, bare: false })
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
            let mut arcs: Vec<Option<Arc>>;
            let mut rounds = 0;
            // obstacles off the corridor are looked for near the first taut path only: each circle moves the
            // path, and near the moved path there are always new vertices (a cascade around the board)
            let mut base: Vec<Pt> = Vec::new();
            let mut last: Vec<Nd>;
            loop {
                let (p, owner, kept, a) = disk_path_pin(&nodes, &pin);
                path = p;
                arcs = a;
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
                    if wrong && !kept.iter().any(|x| x.id == nd.id) && !(pin.contains(&nd.id) && nodes.iter().any(|x| x.id == nd.id)) && worst.is_none_or(|w| w.0 < 1e3) {
                        let qi = near(nd.c).1;
                        worst = Some((1e3, qi, nd, Some(rk)));
                    }
                }
                for nd in &hold_nodes {
                    consider(*nd, None, &mut worst);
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
            dedup_path(&mut path, &mut arcs);
            if path.len() < 2 {
                path = vec![p0, p1];
                arcs = vec![None];
            }
            (Track { net, layer: l, width: r.width[net], pts: path, arcs }, last)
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
    let mut h = HashMap::default();
    let mut back = HashMap::default();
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

#[cfg(test)]
mod tests {
    use super::*;

    fn nd(c: Pt, s: f64, id: usize) -> Nd {
        Nd { c, s, id, v: id, tight: false, n: s.abs(), need: [s.abs(); 2], neck: false, bare: false }
    }

    /// Distance from c to the line through a and b.
    fn line_dist(c: Pt, a: Pt, b: Pt) -> f64 {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        ((c[0] - a[0]) * dy - (c[1] - a[1]) * dx).abs() / dx.phypot(dy)
    }

    #[test]
    fn tangents_touch_both_circles() {
        let (a, b) = ([0.0, 0.0], [5.0, 1.0]);
        // same side (outer tangent) and opposite sides (inner tangent), radii unequal
        for (sa, sb) in [(1.0, 0.5), (-1.0, -0.5), (1.0, -0.5), (-1.0, 0.5)] {
            let (p, q) = tangent(nd(a, sa, 1), nd(b, sb, 2));
            assert!((dist(p, a) - sa.abs()).abs() < 1e-12 && (dist(q, b) - sb.abs()).abs() < 1e-12);
            assert!((line_dist(a, p, q) - sa.abs()).abs() < 1e-9 && (line_dist(b, p, q) - sb.abs()).abs() < 1e-9, "{sa} {sb}");
            // inner tangents pass between the centres, outer ones keep both on one side
            let side = |c: Pt| (q[0] - p[0]) * (c[1] - p[1]) - (q[1] - p[1]) * (c[0] - p[0]);
            assert_eq!(side(a) * side(b) < 0.0, sa * sb < 0.0, "{sa} {sb}");
        }
    }

    #[test]
    fn path_round_one_disk() {
        // from (-2, 0) round a unit disk at the origin to (2, 0): two tangents of √3 and an arc of 60°
        for s in [1.0, -1.0] {
            let nodes = [nd([-2.0, 0.0], 0.0, 0), nd([0.0, 0.0], s, 1), nd([2.0, 0.0], 0.0, 2)];
            let (pts, _, kept, _) = disk_path_pin(&nodes, &[]);
            assert_eq!(kept.len(), 3);
            let len: f64 = pts.windows(2).map(|w| dist(w[0], w[1])).sum();
            let exact = 2.0 * 3f64.sqrt() + std::f64::consts::PI / 3.0;
            // the arc is a polygon in the band EPS inside the circle
            assert!((len - exact).abs() < 1e-3, "{len} {exact}");
            // chords stay within the band EPS inside the circle
            for w in pts.windows(2) {
                assert!(seg_dist([0.0, 0.0], w[0], w[1]) >= 1.0 - EPS - 1e-9);
            }
            // counterclockwise round the centre (s > 0) going right: below it
            assert!(pts.iter().all(|p| p[1] * s <= 1e-9));
        }
    }

    #[test]
    fn aslant_through_a_gap_the_far_circle_goes_first() {
        // between a circle on the right of the path and a larger one on its left, 11 um apart, the path runs aslant
        // and touches the left one first, though it lies later along the band
        let nd = |x: f64, y: f64, s: f64, id: usize| Nd { c: [x, y], s, id, v: id, tight: false, n: s.abs(), need: [s.abs(); 2], neck: false, bare: false };
        let nodes = [nd(143.640, 93.564, 0.0, 100), nd(143.350, 93.213, -0.221, 1), nd(142.550, 92.550, -0.594, 2), nd(144.350, 91.850, 1.326, 3), nd(143.000, 91.000, 0.594, 4), nd(142.000, 88.000, 0.0, 101)];
        let (pts, _, kept, _) = disk_path_pin(&nodes, &[]);
        assert_eq!(kept.iter().map(|x| x.id).filter(|&i| i == 2 || i == 3).collect::<Vec<_>>(), [3, 2]);
        for z in &nodes[1..5] {
            let d = pts.windows(2).map(|w| seg_dist(z.c, w[0], w[1])).fold(f64::INFINITY, f64::min);
            assert!(d > z.s.abs() - 2.0 * EPS, "{}: {d}", z.id);
        }
    }

    #[test]
    fn neighbours_left_by_a_dropped_node_are_shrunk() {
        // from a local board: zones of a wire (above) and of a pad's corner (below) overlap by 23 um, with a
        // third zone between them in the list that the path drops as only touched; once it goes, the two are
        // neighbours and shrink to leave the path a gap
        let o = [115.0, 96.0];
        let at = |x: f64, y: f64| [x - o[0], y - o[1]];
        let nodes = [
            nd(at(116.696, 93.022), 0.0, 0),
            nd(at(114.995, 95.375), 0.819, 1),
            nd(at(114.939, 95.499), 0.819, 2),
            nd(at(114.815, 95.555), 0.819, 3),
            nd(at(115.215, 96.785), -0.519, 4),
            nd(at(115.091, 96.841), -0.519, 5),
            nd(at(115.035, 96.965), -0.519, 6),
            nd(at(115.035, 97.405), -0.519, 7),
            nd(at(115.269, 98.638), 0.0, 8),
        ];
        let (pts, _, kept, _) = disk_path_pin(&nodes, &[]);
        assert!(kept.iter().all(|k| k.id != 3), "{:?}", kept.iter().map(|k| k.id).collect::<Vec<_>>());
        for w in kept.windows(2).filter(|w| w[0].s * w[1].s < 0.0) {
            assert!(w[0].s.abs() + w[1].s.abs() <= dist(w[0].c, w[1].c), "{} {}", w[0].s, w[1].s);
        }
        // the path keeps out of every circle as shrunk
        for k in &kept[1..kept.len() - 1] {
            assert!(pts.windows(2).all(|w| seg_dist(k.c, w[0], w[1]) >= k.s.abs() - EPS - 1e-9), "{}", k.id);
        }
    }

    #[test]
    fn two_wraps_of_one_circle_side_by_side_are_one() {
        // a circle wrapped twice, the node between the wraps gone (each wrap shrunk apart): one wrap, not a
        // tangent between concentric circles through their centre
        let mut b = nd([2.0, 0.3], -0.9, 1 | DUP);
        b.n = 0.9;
        let nodes = [nd([0.0, 0.0], 0.0, 0), nd([2.0, 0.3], -0.8, 1), b, nd([4.0, 0.0], 0.0, 2)];
        let (pts, _, kept, _) = disk_path_pin(&nodes, &[]);
        assert_eq!(kept.len(), 3, "{:?}", kept.iter().map(|k| k.id).collect::<Vec<_>>());
        assert!((kept[1].s + 0.8).abs() < 1e-12);
        assert!(pts.windows(2).all(|w| seg_dist([2.0, 0.3], w[0], w[1]) >= 0.8 - EPS - 1e-9), "{pts:?}");
    }

    #[test]
    fn zones_across_a_gap_give_up_their_slack_before_their_need() {
        // a wire between two pins 0.6015 apart, 0.3 needed on each side, one zone with more slack than the other:
        // the room is enough, neither goes under its need
        let (mut a, mut b) = (nd([0.0, 0.0], -0.3053, 1), nd([0.6015, 0.0], 0.309, 2));
        (a.need, b.need) = ([0.3; 2], [0.3; 2]);
        let (ra, rb) = opposite_fit(a, b).unwrap();
        assert!(ra >= 0.3 && rb >= 0.3 && ra + rb < 0.6015, "{ra} {rb}");
    }

    #[test]
    fn a_bare_circle_keeps_its_need_beside_one_with_wires_between() {
        // a pad's corner beside the wire and a pad two pins on, the wires between counted wider than they are there:
        // the corner's copper stands where it stands
        let a = Nd { bare: true, ..nd([0.0, 0.0], 0.275, 1) };
        let b = nd([1.8, 0.0], -1.555, 2);
        let (ra, rb) = opposite_fit(a, b).unwrap();
        assert!(ra == 0.275 && ra + rb < 1.8, "{ra} {rb}");
        let (rb, ra) = opposite_fit(b, a).unwrap();
        assert!(ra == 0.275 && ra + rb < 1.8, "{ra} {rb}");
    }

    #[test]
    fn a_kink_is_drawn_without_a_spur() {
        // tangents to a circle of radius 1 at -0.05 and 0.05 rad, the path in along the first past its point and
        // back to the second's: it turns where they cross
        let (t, l) = (|a: f64| [a.cos(), a.sin()], 0.5);
        let on = |a: f64, x: f64| [t(a)[0] - x * a.sin(), t(a)[1] + x * a.cos()];
        let (p, q) = turn_at((on(0.05, -l), t(0.05)), (t(-0.05), on(-0.05, l)));
        assert!(dist(p, q) < 1e-9 && p[1].abs() < 1e-9 && p[0] > 1.0, "{p:?} {q:?}");
        // the segments too short to cross: their nearest ends
        let (p, q) = turn_at((on(0.05, -0.01), t(0.05)), (t(-0.05), on(-0.05, 0.01)));
        assert!(dist(p, on(0.05, -0.01)) < 1e-9 && dist(q, on(-0.05, 0.01)) < 1e-9);
    }

    #[test]
    fn the_arc_is_drawn_on_the_circle() {
        // the chords round the disk are marked with it and drawn as one arc of 60° between the tangent
        // points, through the bottom (s > 0) or the top of the circle, its middle on the circle itself
        for s in [1.0, -1.0] {
            let nodes = [nd([-2.0, 0.0], 0.0, 0), nd([0.0, 0.0], s, 1), nd([2.0, 0.0], 0.0, 2)];
            let (pts, _, _, arcs) = disk_path_pin(&nodes, &[]);
            assert_eq!(arcs.len(), pts.len() - 1);
            assert!(arcs[0].is_none() && arcs[arcs.len() - 1].is_none());
            assert!(arcs[1..arcs.len() - 1].iter().all(|a| *a == Some(Arc { c: [0.0, 0.0], r: 1.0 })));
            let t = Track { net: 0, layer: 0, width: 0.1, pts: pts.clone(), arcs };
            let d = t.drawn_arcs();
            assert_eq!(d.len(), 1);
            let a = &d[0];
            assert_eq!((a.from, a.to), (1, pts.len() - 2));
            assert!((a.sw - s * std::f64::consts::PI / 3.0).abs() < 1e-9, "{}", a.sw);
            assert!(dist(a.at(0.0), pts[1]) < 1e-9 && dist(a.at(1.0), pts[pts.len() - 2]) < 1e-9);
            assert!(dist(a.at(0.5), [0.0, -s]) < 1e-9);
        }
    }

    #[test]
    fn an_arc_over_half_a_turn_is_split() {
        // a path doubling back round a disk (kept: the bypass would change its homotopy): chords of one
        // circle over half a turn make two arcs meeting on it
        let nodes = [nd([-2.0, 0.3], 0.0, 0), nd([0.0, 0.0], 1.0, 1), nd([-2.0, -0.3], 0.0, 2)];
        let (pts, _, _, arcs) = disk_path_keep(&nodes, &[], &|_, _, _, _, _| true, &|_, _| false);
        let t = Track { net: 0, layer: 0, width: 0.1, pts, arcs };
        let d = t.drawn_arcs();
        assert_eq!(d.len(), 2);
        assert_eq!(d[0].to, d[1].from);
        assert!(dist(d[0].at(1.0), d[1].at(0.0)) < 1e-9);
        let sw: f64 = d.iter().map(|a| a.sw).sum();
        assert!(d.iter().all(|a| a.sw.abs() <= std::f64::consts::PI) && sw.abs() > 4.0, "{sw}");
    }

    #[test]
    fn a_disk_the_path_passes_by_is_dropped() {
        // a disk below the straight line, to be kept on the right going right (clockwise, s < 0): the
        // straight line does, the node is dropped
        let nodes = [nd([-2.0, 0.0], 0.0, 0), nd([0.0, -3.0], -1.0, 1), nd([2.0, 0.0], 0.0, 2)];
        let (pts, _, kept, _) = disk_path_pin(&nodes, &[]);
        assert_eq!(kept.len(), 2);
        assert_eq!(pts.len(), 2);
    }

    #[test]
    fn a_second_wrap_of_the_same_circle_stays() {
        // [A, X, A again]: the copy of A is not dropped as a circle inside another
        let a = nd([0.0, 0.0], 1.0, 1);
        let nodes = [nd([-3.0, 1.0], 0.0, 0), a, nd([2.5, 0.5], -1.0, 2), Nd { id: 1 | DUP, ..a }, nd([-3.0, -1.5], 0.0, 3)];
        let (_, _, kept, _) = disk_path_pin(&nodes, &[]);
        assert!(kept.iter().any(|x| x.id == 1) && kept.iter().any(|x| x.id == 1 | DUP), "{:?}", kept.iter().map(|x| x.id).collect::<Vec<_>>());
    }
}
