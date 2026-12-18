// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Differential pairs the board's rules declare (`kicad/dru.py`'s `net_rules`: a `diff_pair_gap` rule holding two
//! nets KiCad pairs by name), and how a route keeps them: each net's length and vias, and the length of P running
//! beside N at the pair's pitch.

use crate::board::{Board, Pt};
use crate::check::axis;
use crate::geom::{dist, in_poly, seg_dist, seg_seg_dist};
use crate::geometry::Track;
use crate::router::Router;
use crate::rules::It;

#[derive(Debug, Clone)]
pub struct Pair {
    pub p: String,
    pub n: String,
    /// the nets' track width (a `track_width` rule, else the class's) and the gap between them
    pub width: f64,
    pub gap: f64,
}

/// The declared pairs to route: both nets with two pads or more.
pub fn pairs(b: &Board) -> Vec<Pair> {
    let routed = |n: &str| b.pads.iter().filter(|p| p.net == n).count() >= 2;
    let width = |n: &str| b.net_rules.width.get(n).copied().or_else(|| b.nets.get(n).and_then(|i| b.classes.get(&i.class)).map(|c| c.track_width));
    b.net_rules
        .pairs
        .iter()
        .filter(|pr| routed(&pr.p) && routed(&pr.n))
        .filter_map(|pr| Some(Pair { p: pr.p.clone(), n: pr.n.clone(), width: width(&pr.p)?.max(width(&pr.n)?), gap: pr.gap }))
        .collect()
}

/// How a pair was routed: tracks as (net, layer, polyline), vias as (net, centre).
#[derive(Debug, Clone, serde::Serialize)]
pub struct Kept {
    pub p: String,
    pub n: String,
    pub len_p: f64,
    pub len_n: f64,
    pub vias_p: usize,
    pub vias_n: usize,
    /// length of P whose centre line runs within the pair's pitch (width + gap, 10 % and 20 um slack) of N's
    /// on the same layer
    pub coupled: f64,
}

pub fn kept(pairs: &[Pair], tracks: &[(&str, usize, Vec<Pt>)], vias: &[(&str, Pt)]) -> Vec<Kept> {
    let len = |net: &str| -> f64 { tracks.iter().filter(|t| t.0 == net).map(|t| t.2.windows(2).map(|w| dist(w[0], w[1])).sum::<f64>()).sum() };
    pairs
        .iter()
        .map(|pr| {
            let pitch = (pr.width + pr.gap) * 1.1 + 0.02;
            let mut coupled = 0.0;
            for (_, l, pts) in tracks.iter().filter(|t| t.0 == pr.p) {
                let ns: Vec<&Vec<Pt>> = tracks.iter().filter(|t| t.0 == pr.n && t.1 == *l).map(|t| &t.2).collect();
                for w in pts.windows(2) {
                    let d = dist(w[0], w[1]);
                    let k = (d / 0.05).ceil().max(1.0) as usize;
                    for i in 0..k {
                        let t = (i as f64 + 0.5) / k as f64;
                        let q = [w[0][0] + (w[1][0] - w[0][0]) * t, w[0][1] + (w[1][1] - w[0][1]) * t];
                        if ns.iter().any(|n| n.windows(2).any(|s| seg_dist(q, s[0], s[1]) <= pitch)) {
                            coupled += d / k as f64;
                        }
                    }
                }
            }
            Kept {
                p: pr.p.clone(),
                n: pr.n.clone(),
                len_p: len(&pr.p),
                len_n: len(&pr.n),
                vias_p: vias.iter().filter(|v| v.0 == pr.p).count(),
                vias_n: vias.iter().filter(|v| v.0 == pr.n).count(),
                coupled,
            }
        })
        .collect()
}

/// A pair's two tracks on a layer run side by side where nothing comes between them: the construction
/// pulls each taut on its own, so two wires of one channel whose ends sit apart differently (vias a site
/// apart, pins at their pitch) run in a V. One of them is laid along the other instead, at the pair's pitch,
/// fanning out to its own ends at 45 degrees: a designer's coupled run. The relaid track lies between the
/// two (no copper there, as the wires are neighbours in their channel); returns the tracks replaced, by
/// index, for the caller's check to put back where the built copper says otherwise.
pub fn couple(r: &Router, pairs: &[Pair], tracks: &mut [Track]) -> Vec<(usize, Track)> {
    let m = &r.m;
    let mut undo = Vec::new();
    for pr in pairs {
        let (Some(p), Some(n)) = (m.net_id(&pr.p), m.net_id(&pr.n)) else { continue };
        let mut used = vec![false; tracks.len()];
        for i in 0..tracks.len() {
            if tracks[i].net != p {
                continue;
            }
            let l = tracks[i].layer;
            let ai = axis(&tracks[i]);
            // the partner's track on the layer with both ends nearest (either way round)
            let Some((j, flip)) = (0..tracks.len())
                .filter(|&j| tracks[j].net == n && tracks[j].layer == l && !used[j])
                .flat_map(|j| {
                    let aj = axis(&tracks[j]);
                    let (s, e) = (aj[0], *aj.last().unwrap());
                    let (a0, a1) = (ai[0], *ai.last().unwrap());
                    [(j, false, dist(a0, s).max(dist(a1, e))), (j, true, dist(a0, e).max(dist(a1, s)))]
                })
                .filter(|x| x.2 <= ENDS)
                .min_by(|x, y| x.2.total_cmp(&y.2))
                .map(|x| (x.0, x.1))
            else {
                continue;
            };
            used[j] = true;
            let mut aj = axis(&tracks[j]);
            if flip {
                aj.reverse();
            }
            let pitch = (tracks[i].width + tracks[j].width) / 2.0 + pr.gap.max(r.clr.ww(l, (It::Track, r.cn[p]), (It::Track, r.cn[n]))) + SLACK;
            // the relaid track (net `me`, half width `hw`) clear of the partner's pads and vias as well (wider
            // than its track, at the ends where the two fan out)
            let axes = |net: usize| -> Vec<Vec<Pt>> { tracks.iter().filter(|t| t.net == net && t.layer == l).map(axis).collect() };
            let (axes_p, axes_n) = (axes(p), axes(n));
            // the partner's pads on the layer (rings) and vias (centres)
            let copper = |net: usize| -> (Vec<(usize, &Vec<Pt>)>, Vec<Pt>) {
                let pads = m.pads.iter().filter(|pd| pd.net == Some(net)).flat_map(|pd| pd.outline.iter().filter(|(pl, _)| *pl == l).map(move |(_, ring)| (pd.src, ring))).collect();
                let vias = r.vias.iter().enumerate().filter(|(_, v)| **v == Some(net as u32)).map(|(v, _)| m.xy[v]).collect();
                (pads, vias)
            };
            let (copper_p, copper_n) = (copper(p), copper(n));
            let off = |me: usize, other: usize, hw: f64| {
                let (others, (pads, vias)) = if other == n { (&axes_n, &copper_n) } else { (&axes_p, &copper_p) };
                let via_need = hw + r.via_d[other] / 2.0 + r.clr.ww(l, (It::Track, r.cn[me]), (It::Via, r.cn[other])) + SLACK;
                move |x: Pt, y: Pt| {
                    others.iter().all(|o| o.windows(2).all(|w| seg_seg_dist(x, y, w[0], w[1]) >= pitch - SLACK))
                        && pads.iter().all(|&(src, ring)| {
                            let need = hw + r.clr.pad(l, src, It::Track, r.cn[me]) + SLACK;
                            !in_poly(x, std::slice::from_ref(ring)) && (0..ring.len()).all(|k| seg_seg_dist(x, y, ring[k], ring[(k + 1) % ring.len()]) >= need)
                        })
                        && vias.iter().all(|&c| seg_dist(c, x, y) >= via_need)
                }
            };
            // either along the other: the longer run side by side
            let a = along(&ai, &aj, pitch, &off(p, n, tracks[i].width / 2.0));
            let b = along(&aj, &ai, pitch, &off(n, p, tracks[j].width / 2.0));
            let (k, pts) = match (a, b) {
                (Some(a), Some(b)) if b.1 > a.1 => (j, b.0),
                (Some(a), _) => (i, a.0),
                (None, Some(b)) => (j, b.0),
                (None, None) => continue,
            };
            let mut pts = pts;
            if k == j && flip {
                pts.reverse();
            }
            let new = Track { net: tracks[k].net, layer: l, width: tracks[k].width, arcs: vec![None; pts.len() - 1], pts };
            let old = std::mem::replace(&mut tracks[k], new);
            undo.push((k, old));
        }
    }
    undo
}

/// How far apart the ends of two tracks of a pair may be for one to run along the other, mm.
const ENDS: f64 = 3.0;
/// Over the pitch, so that the check's rounding passes, mm.
const SLACK: f64 = 2e-4;

/// A polyline by length: its points' lengths along it, and the point and the way at a length.
struct ByLength<'a> {
    pts: &'a [Pt],
    s: Vec<f64>,
}

impl<'a> ByLength<'a> {
    fn new(pts: &'a [Pt]) -> Self {
        let mut s = vec![0.0];
        for w in pts.windows(2) {
            s.push(s.last().unwrap() + dist(w[0], w[1]));
        }
        ByLength { pts, s }
    }
    fn total(&self) -> f64 {
        *self.s.last().unwrap()
    }
    fn at(&self, u: f64) -> (Pt, Pt) {
        let (q, s) = (self.pts, &self.s);
        let k = s.partition_point(|&x| x <= u).clamp(1, q.len() - 1) - 1;
        let (p0, p1) = (q[k], q[k + 1]);
        let l = (s[k + 1] - s[k]).max(1e-12);
        let f = ((u - s[k]) / l).clamp(0.0, 1.0);
        ([p0[0] + (p1[0] - p0[0]) * f, p0[1] + (p1[1] - p0[1]) * f], [(p1[0] - p0[0]) / l, (p1[1] - p0[1]) / l])
    }
    /// its points strictly between lengths u0 and u1
    fn between(&self, u0: f64, u1: f64) -> impl Iterator<Item = Pt> + '_ {
        (0..self.pts.len()).filter(move |&k| self.s[k] > u0 && self.s[k] < u1).map(|k| self.pts[k])
    }
}

/// Track `t` relaid along `o` at `pitch` on its side: from its start along its own way as far as it must,
/// across at 45 degrees onto the offset line, along that, across at 45 degrees back onto its own way and along
/// it to its end; with the length run along. None where no crossing keeps from the partner as far as `apart`
/// asks (its tracks at the pitch, its pads and vias at their clearance).
fn along(t: &[Pt], o: &[Pt], pitch: f64, apart: &dyn Fn(Pt, Pt) -> bool) -> Option<(Vec<Pt>, f64)> {
    if o.len() < 2 || t.len() < 2 || dist(t[0], *t.last().unwrap()) < 1e-9 {
        return None;
    }
    // the side of o that t runs on: that of its middle
    let mid = t[t.len() / 2];
    let (k, _) = o.windows(2).enumerate().map(|(k, s)| (k, seg_dist(mid, s[0], s[1]))).min_by(|x, y| x.1.total_cmp(&y.1))?;
    let side = cross(o[k], o[k + 1], mid).signum();
    let q = offset(o, pitch * side);
    let (q, t) = (ByLength::new(&q), ByLength::new(t));
    let (qt, tt) = (q.total(), t.total());
    // within 45 degrees of q's way, from e onto p (fwd) or from p onto e
    let fan = |e: Pt, p: Pt, dir: Pt, fwd: bool| {
        let v = if fwd { [p[0] - e[0], p[1] - e[1]] } else { [e[0] - p[0], e[1] - p[1]] };
        let l = (v[0] * v[0] + v[1] * v[1]).sqrt();
        l < 1e-6 || (v[0] * dir[0] + v[1] * dir[1]) / l >= std::f64::consts::FRAC_1_SQRT_2 - 1e-9
    };
    const STEP: f64 = 0.02;
    const OWN: f64 = 0.05;
    let grid = |total: f64, step: f64| (0..=(total / step).ceil() as usize).map(move |i| (i as f64 * step).min(total));
    // q is followed from where its next step keeps apart
    let on = |u: f64, fwd: bool| {
        let v = if fwd { (u + STEP).min(qt) } else { (u - STEP).max(0.0) };
        apart(q.at(u).0, q.at(v).0)
    };
    // the first crossing from t's way onto q: (along t, along q)
    let into = grid(tt, OWN).find_map(|v| {
        let e = t.at(v).0;
        grid(qt, STEP).find(|&u| {
            let (p, d) = q.at(u);
            fan(e, p, d, true) && apart(e, p) && on(u, true)
        }).map(|u| (v, u))
    })?;
    let out = grid(tt, OWN).collect::<Vec<_>>().into_iter().rev().find_map(|v| {
        let e = t.at(v).0;
        grid(qt, STEP).collect::<Vec<_>>().into_iter().rev().find(|&u| {
            let (p, d) = q.at(u);
            fan(e, p, d, false) && apart(p, e) && on(u, false)
        }).map(|u| (v, u))
    })?;
    if out.1 <= into.1 || out.0 <= into.0 {
        return None;
    }
    let mut pts = vec![t.pts[0]];
    pts.extend(t.between(0.0, into.0));
    pts.push(t.at(into.0).0);
    let q0 = pts.len();
    pts.push(q.at(into.1).0);
    pts.extend(q.between(into.1, out.1));
    pts.push(q.at(out.1).0);
    let q1 = pts.len();
    pts.push(t.at(out.0).0);
    pts.extend(t.between(out.0, tt));
    pts.push(*t.pts.last().unwrap());
    if !pts[q0..q1].windows(2).all(|w| apart(w[0], w[1])) {
        return None;
    }
    pts.dedup_by(|x, y| dist(*x, *y) < 1e-6);
    Some((pts, out.1 - into.1))
}

fn cross(o: Pt, a: Pt, b: Pt) -> f64 {
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
}

/// The line `d` to the left of polyline o (to its right where d < 0): segments shifted, joined round the
/// vertices on the outer side and where the shifted lines meet on the inner.
fn offset(o: &[Pt], d: f64) -> Vec<Pt> {
    let norm = |a: Pt, b: Pt| {
        let l = dist(a, b).max(1e-12);
        [-(b[1] - a[1]) / l, (b[0] - a[0]) / l]
    };
    let segs: Vec<(Pt, Pt, Pt)> = o
        .windows(2)
        .filter(|w| dist(w[0], w[1]) > 1e-9)
        .map(|w| {
            let nv = norm(w[0], w[1]);
            (w[0], w[1], nv)
        })
        .collect();
    let sh = |p: Pt, nv: Pt| [p[0] + nv[0] * d, p[1] + nv[1] * d];
    let mut out = vec![sh(segs[0].0, segs[0].2)];
    for k in 0..segs.len() {
        let (_, b, nv) = segs[k];
        let Some(&(_, c, nw)) = segs.get(k + 1) else {
            out.push(sh(b, nv));
            break;
        };
        let turn = cross(segs[k].0, b, c);
        if turn * d > 0.0 {
            // inner side: where the two shifted lines meet
            let (p0, p1, q0, q1) = (sh(segs[k].0, nv), sh(b, nv), sh(b, nw), sh(c, nw));
            let (r0, r1) = ([p1[0] - p0[0], p1[1] - p0[1]], [q1[0] - q0[0], q1[1] - q0[1]]);
            let den = r0[0] * r1[1] - r0[1] * r1[0];
            if den.abs() < 1e-12 {
                out.push(p1);
            } else {
                let t = ((q0[0] - p0[0]) * r1[1] - (q0[1] - p0[1]) * r1[0]) / den;
                out.push([p0[0] + r0[0] * t, p0[1] + r0[1] * t]);
            }
        } else {
            // outer side: round the vertex
            let (a0, a1) = (nv[1].atan2(nv[0]), nw[1].atan2(nw[0]));
            let mut sw = a1 - a0;
            while sw > std::f64::consts::PI {
                sw -= 2.0 * std::f64::consts::PI;
            }
            while sw < -std::f64::consts::PI {
                sw += 2.0 * std::f64::consts::PI;
            }
            let k = (sw.abs() / 0.2).ceil().max(1.0) as usize;
            for j in 0..=k {
                let t = a0 + sw * j as f64 / k as f64;
                out.push([b[0] + d * t.cos(), b[1] + d * t.sin()]);
            }
        }
    }
    out.dedup_by(|x, y| dist(*x, *y) < 1e-9);
    out
}
