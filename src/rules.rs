// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Clearance rules: pairwise clearance tables computed by `kicad/dru.py` from `.kicad_dru` and
//! net classes (KiCad DRC semantics: the last matching rule, else the larger of the items'
//! clearances, at least the board minimum). This module only reads the tables.

use crate::board::{Board, ClrRow};
use std::collections::HashMap;

/// Kind of a trace copper item.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum It {
    Track,
    Via,
}

/// Pairwise board clearances. Nets by name (column `nb - 1` is "no net"), pads and zones in
/// `Board` order, layers in `board.layers` order.
#[derive(Clone, Debug)]
pub struct Clr {
    pub(crate) nb: usize,
    idx: HashMap<String, usize>,
    /// board layer → table layer
    lt: Vec<usize>,
    /// [table layer][TT, TV, VV]: nb × nb
    ww: Vec<[Vec<f64>; 3]>,
    /// [table layer][T, V]: pad × nb
    pw: Vec<[Vec<f64>; 2]>,
    /// [table layer][T, V]: zone × nb
    zw: Vec<[Vec<f64>; 2]>,
    /// [table layer]: zone × pad
    zp: Vec<Vec<f64>>,
    npads: usize,
    /// largest and smallest clearance between traces of different nets (any kinds, layers)
    pub max_ww: f64,
    pub min_ww: f64,
}

fn dense(rows: &[ClrRow], n: usize) -> Vec<f64> {
    let mut out = Vec::with_capacity(rows.len() * n);
    for (d, x) in rows {
        let base = out.len();
        out.resize(base + n, *d);
        for (k, v) in x {
            out[base + k.parse::<usize>().expect("column index")] = *v;
        }
    }
    out
}

impl Clr {
    pub fn from_board(b: &Board) -> Clr {
        let j = b.clr.as_ref().expect("board JSON has no clearance tables (clr): re-export with kicad/export_board.py or recompute with kicad/dru.py");
        let nb = j.nets.len() + 1;
        let idx: HashMap<String, usize> = j.nets.iter().enumerate().map(|(i, n)| (n.clone(), i)).collect();
        let lt: Vec<usize> = b
            .layers
            .iter()
            .map(|l| j.layers.iter().position(|x| *x == l.name).or_else(|| j.layers.iter().position(|x| x == "*")).expect("table layer"))
            .collect();
        let (np, nz) = (b.pads.len(), b.zones.len());
        let mut c = Clr { nb, idx, lt, ww: vec![], pw: vec![], zw: vec![], zp: vec![], npads: np, max_ww: 0.0, min_ww: f64::INFINITY };
        for l in &j.layers {
            let ww = &j.ww[l];
            c.ww.push([dense(&ww["TT"], nb), dense(&ww["TV"], nb), dense(&ww["VV"], nb)]);
            let pw = &j.pw[l];
            c.pw.push([dense(&pw["T"], nb), dense(&pw["V"], nb)]);
            let zw = &j.zw[l];
            c.zw.push([dense(&zw["T"], nb), dense(&zw["V"], nb)]);
            c.zp.push(dense(&j.zp[l], np));
            assert_eq!(c.pw.last().unwrap()[0].len(), np * nb, "pad table does not match the board: recompute with kicad/dru.py");
            assert_eq!(c.zw.last().unwrap()[0].len(), nz * nb, "zone table does not match the board: recompute with kicad/dru.py");
        }
        for t in &c.ww {
            for m in t {
                for a in 0..nb {
                    for bb in 0..nb {
                        if a != bb {
                            c.max_ww = c.max_ww.max(m[a * nb + bb]);
                            c.min_ww = c.min_ww.min(m[a * nb + bb]);
                        }
                    }
                }
            }
        }
        if !c.min_ww.is_finite() {
            c.min_ww = c.max_ww;
        }
        c
    }

    /// Net column by name ("" and unknown names map to "no net").
    pub fn net(&self, name: &str) -> usize {
        self.idx.get(name).copied().unwrap_or(self.nb - 1)
    }

    pub fn nb(&self) -> usize {
        self.nb
    }

    /// Clearance between trace items of nets a and b (columns) on board layer l.
    pub fn ww(&self, l: usize, a: (It, usize), b: (It, usize)) -> f64 {
        let t = &self.ww[self.lt[l]];
        match (a.0, b.0) {
            (It::Track, It::Track) => t[0][a.1 * self.nb + b.1],
            (It::Track, It::Via) => t[1][a.1 * self.nb + b.1],
            (It::Via, It::Track) => t[1][b.1 * self.nb + a.1],
            (It::Via, It::Via) => t[2][a.1 * self.nb + b.1],
        }
    }

    /// Clearance from a pad (index in `board.pads`) to a trace item of net n on layer l. An index past
    /// the board's pads is a keepout area (see `mesh::Pad::src`): no copper, nothing may enter it, 0.
    pub fn pad(&self, l: usize, pad: usize, it: It, n: usize) -> f64 {
        if pad >= self.npads {
            return 0.0;
        }
        self.pw[self.lt[l]][(it == It::Via) as usize][pad * self.nb + n]
    }

    /// Largest clearance from a pad to a foreign trace or via on any layer.
    pub fn pad_max(&self, pad: usize, own: usize) -> f64 {
        let mut m: f64 = 0.0;
        for t in &self.pw {
            for k in t {
                for n in 0..self.nb {
                    if n != own || own == self.nb - 1 {
                        m = m.max(k[pad * self.nb + n]);
                    }
                }
            }
        }
        m
    }

    /// Clearance from a zone (index in `board.zones`) to a trace item of net n on layer l.
    pub fn zone(&self, l: usize, z: usize, it: It, n: usize) -> f64 {
        self.zw[self.lt[l]][(it == It::Via) as usize][z * self.nb + n]
    }

    /// Clearance from a zone to a pad on layer l.
    pub fn zone_pad(&self, l: usize, z: usize, pad: usize) -> f64 {
        self.zp[self.lt[l]][z * self.npads + pad]
    }
}

/// Clearance from pad copper to foreign copper (the largest), per pad (in `board.pads` order),
/// for placement and other uses where the neighbor's net is unknown.
pub fn pad_clearances(b: &Board) -> Vec<f64> {
    let c = Clr::from_board(b);
    b.pads.iter().enumerate().map(|(i, p)| c.pad_max(i, c.net(&p.net))).collect()
}
