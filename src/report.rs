// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! JSON with a rough routing for `rb/show.py`.

use crate::mesh::Mesh;
use crate::router::Router;
use serde_json::{json, Value};

pub fn route_json(m: &Mesh, r: &Router, seconds: f64) -> Value {
    let c = r.conflicts();
    let pour_vias = r.vias.iter().flatten().filter(|&&n| r.pour[n as usize]).count();
    let vias = r.vias.iter().flatten().count();
    let pour_len: f64 = (0..r.pour.len()).filter(|&n| r.pour[n]).map(|n| r.net_length(n)).sum();
    let wires: Vec<_> = r.sketch().into_iter().map(|(n, l, pts)| json!({
        "net": m.net_names[n], "layer": m.layers[l], "width": r.width[n], "pts": pts})).collect();
    // the sketch's hairline rubber bands: what the cut test and construction work on
    let sk = crate::theory::Sketch::new(r);
    let rubber_len: f64 = sk.bands.iter().map(|b| b.pts.windows(2).map(|w| crate::geom::dist(w[0], w[1])).sum::<f64>()).sum();
    let rubber: Vec<_> = sk.bands.iter().map(|b| json!({
        "net": m.net_names[b.net], "layer": m.layers[b.l], "width": r.width[b.net], "pts": b.pts})).collect();
    let (tr, ist) = crate::theory::inflate_core(r);
    // the cut test of the theory on the topology (skip with RB_NOCHECK)
    if let (Ok(ns), Ok(pt)) = (std::env::var("RB_DEBUG_PATHS"), std::env::var("RB_DEBUG_PT")) {
        let q: Vec<f64> = pt.split(',').filter_map(|x| x.parse().ok()).collect();
        for n in ns.split(',') {
            let Some(net) = m.net_id(n) else { continue };
            for st in r.paths[net].iter().flatten() {
                let p = r.pos(st);
                if (p[0] - q[0]).hypot(p[1] - q[1]) < 0.3 {
                    match *st {
                        crate::router::S::E { l, e, key, t } => eprintln!("{n} l{l} E e{e} {:?} key {:.12} t{t} at {p:.4?}", m.edges[e as usize], f64::from_bits(key)),
                        crate::router::S::V { l, v, .. } => eprintln!("{n} l{l} V v{v} at {p:.4?}"),
                    }
                }
            }
        }
    }
    let cr = if std::env::var("RB_NOCHECK").is_ok() { crate::theory::CutReport::default() } else { crate::theory::check(r, &sk) };
    if std::env::var("RB_DEBUG_BANDS").is_ok() {
        for (l, p, a, b) in &cr.band_crossings {
            eprintln!("band crossing l{l} at {p:.3?}: {} {}", m.net_names[sk.net(*a)], m.net_names[sk.net(*b)]);
        }
    }
    let bad_cuts: Vec<_> = cr.cuts.iter().take(500).map(|c| json!({"layer": m.layers[c.l], "p": c.p, "q": c.q,
        "short": c.need, "short_add": c.need_add, "nets": c.nets.iter().map(|&n| &m.net_names[n]).collect::<Vec<_>>()})).collect();
    let band_x: Vec<_> = cr.band_crossings.iter().take(500).map(|&(l, p, a, b)| json!({"layer": m.layers[l], "p": p,
        "nets": [&m.net_names[sk.net(a)], &m.net_names[sk.net(b)]]})).collect();
    let tracks_len: f64 = tr.iter().map(|t| t.pts.windows(2).map(|w| crate::geom::dist(w[0], w[1])).sum::<f64>()).sum();
    let tracks: Vec<_> = tr.into_iter().map(|t| json!({
        "net": m.net_names[t.net], "layer": m.layers[t.layer], "width": t.width, "arcs": t.drawn_arcs().iter().map(|a| json!({"from": a.from, "to": a.to, "start": a.at(0.0), "mid": a.at(0.5), "end": a.at(1.0)})).collect::<Vec<_>>(), "pts": t.pts})).collect();
    let vias_j: Vec<_> = r.vias.iter().enumerate().filter_map(|(v, n)| n.map(|n| json!({
        "pos": m.xy[v], "diameter": r.via_d[n as usize], "net": m.net_names[n as usize]}))).collect();
    let bad_t: Vec<_> = c.tris.iter().map(|&(l, t)| json!({"layer": m.layers[l], "pos": m.tri_centroid(t)})).collect();
    let bad_e: Vec<_> = c.edges.iter().map(|&(l, e)| json!({"layer": m.layers[l],
        "a": m.xy[m.edges[e][0]], "b": m.xy[m.edges[e][1]]})).collect();
    json!({
        "stats": {"seconds": seconds, "failed": r.failed.iter().map(|&n| &m.net_names[n]).collect::<Vec<_>>(),
                  "crossings": c.tris.len(), "overflow": c.edges.len(), "cuts": c.cuts.len(), "vias": vias, "pour_vias": pour_vias,
                  "length": r.total_length(), "rubber_length": rubber_len, "tracks_length": tracks_len,
                  "squeezed": ist.squeezed, "deficit": ist.deficit,
                  "cuts_tested": cr.tested, "unsafe_cuts": cr.bad, "unsafe_cuts_add": cr.bad_add, "unsafe_worst": cr.worst, "unsafe_worst_add": cr.worst_add, "band_crossings": cr.band_crossings.len(), "pour_length": pour_len, "nets": r.nets.len()},
        "wires": wires, "rubber": rubber, "tracks": tracks, "vias": vias_j, "bad_tris": bad_t, "unsafe_cuts": bad_cuts, "band_crossings": band_x, "bad_edges": bad_e,
        "mesh_edges": m.edges.iter().map(|&[a, b]| [m.xy[a], m.xy[b]]).collect::<Vec<_>>(),
    })
}

