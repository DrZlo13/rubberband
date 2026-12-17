// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Differential pairs as KiCad finds them (`DRC_ENGINE::MatchDpSuffix`): two nets whose names differ in the
//! last of `+`/`-` or `P`/`N`, past any trailing digits and underscores (`/USB_D+` and `/USB_D-`, `TX0_P`
//! and `TX0_N`, `CLKP1` and `CLKN1`), with the width, gap and via gap of the P net's class. And how a route
//! keeps them: each net's length and vias, and the length of P running beside N at the pair's pitch.

use crate::board::{Board, Pt};
use crate::geom::{dist, seg_dist};

#[derive(Debug, Clone)]
pub struct Pair {
    pub p: String,
    pub n: String,
    pub width: f64,
    pub gap: f64,
    pub via_gap: f64,
}

/// The complement of a pair net's name and its polarity (1: P, -1: N), as KiCad's `MatchDpSuffix`.
fn complement(name: &str) -> Option<(String, i32)> {
    let cs: Vec<char> = name.chars().collect();
    let mut k = cs.len();
    while k > 0 && (cs[k - 1].is_ascii_digit() || cs[k - 1] == '_') {
        k -= 1;
    }
    if k == 0 {
        return None;
    }
    let (other, pol) = match cs[k - 1] {
        '+' => ('-', 1),
        '-' => ('+', -1),
        'P' => ('N', 1),
        'N' => ('P', -1),
        _ => return None,
    };
    let mut out: String = cs[..k - 1].iter().collect();
    out.push(other);
    out.extend(&cs[k..]);
    Some((out, pol))
}

/// The pairs to route: both nets with two pads or more.
pub fn pairs(b: &Board) -> Vec<Pair> {
    let mut names: Vec<&String> = b.nets.keys().collect();
    names.sort();
    let routed = |n: &str| b.pads.iter().filter(|p| p.net == n).count() >= 2;
    let mut out = Vec::new();
    for p in names {
        let Some((n, 1)) = complement(p) else { continue };
        if !b.nets.contains_key(&n) || !routed(p) || !routed(&n) {
            continue;
        }
        let Some(c) = b.classes.get(&b.nets[p].class) else { continue };
        out.push(Pair { p: p.clone(), n, width: c.diff_pair_width, gap: c.diff_pair_gap, via_gap: c.diff_pair_via_gap });
    }
    out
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

#[cfg(test)]
mod tests {
    use super::complement;

    #[test]
    fn kicad_pair_suffixes() {
        assert_eq!(complement("/USB_D+"), Some(("/USB_D-".into(), 1)));
        assert_eq!(complement("TX0_N"), Some(("TX0_P".into(), -1)));
        assert_eq!(complement("/CM5/DPHY0_P.D1_P"), Some(("/CM5/DPHY0_P.D1_N".into(), 1)));
        assert_eq!(complement("CLKP1"), Some(("CLKN1".into(), 1)));
        assert_eq!(complement("GND"), None);
        assert_eq!(complement("VCC_3"), None);
    }
}
