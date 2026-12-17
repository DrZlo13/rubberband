// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Differential pairs the board's rules declare (`kicad/dru.py`'s `net_rules`: a `diff_pair_gap` rule holding two
//! nets KiCad pairs by name), and how a route keeps them: each net's length and vias, and the length of P running
//! beside N at the pair's pitch.

use crate::board::{Board, Pt};
use crate::geom::{dist, seg_dist};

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
