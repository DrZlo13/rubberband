// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! JSON with a rough routing for `rb/show.py`.

use crate::mesh::Mesh;
use crate::router::Router;
use crate::theory::Finished;
use serde_json::{json, Value};

/// Seconds of the stages of one route.
pub struct Times {
    pub mesh: f64,
    pub search: f64,
    /// routing every net alone (`Router::alone_lengths`)
    pub alone: f64,
}

/// Switches that change the result (the rest of `RB_*` only print).
pub const SWITCHES: [&str; 2] = ["RB_CORE_OFF", "RB_PIN_NECK"];

/// How the route was made: code version, mesh options, the search's parameters, the result-changing switches.
pub fn run_json(mesh: &crate::mesh::MeshOptions, p: &crate::router::Params) -> Value {
    let env: serde_json::Map<String, Value> = SWITCHES.iter().filter_map(|k| std::env::var(k).ok().map(|v| (k.to_string(), json!(v)))).collect();
    json!({"version": env!("RB_VERSION"), "site_step": mesh.site_step, "via_in_pad": mesh.via_in_pad, "via_cost": p.via_cost, "via_worth": p.via_worth, "growth": p.growth, "iters": p.iters, "env": env})
}

/// The route as JSON: only what `r` and `f` already hold, nothing is computed again.
pub fn route_json(m: &Mesh, r: &Router, f: &Finished, alone: &[f64], t: &Times, run: Value) -> Value {
    let c = r.conflicts();
    let pour_vias = r.vias.iter().flatten().filter(|&&n| r.pour[n as usize]).count();
    let vias = r.vias.iter().flatten().count();
    let pour_len: f64 = (0..r.pour.len()).filter(|&n| r.pour[n]).map(|n| r.net_length(n)).sum();
    let wires: Vec<_> = r.sketch().into_iter().map(|(n, l, pts)| json!({
        "net": m.net_names[n], "layer": m.layers[l], "width": r.width[n], "pts": pts})).collect();
    // the sketch's hairline rubber bands: what the cut test and construction work on
    let (sk, cr, ist) = (&f.sk, &f.cuts, &f.stats);
    // each net's bands against it routed alone on the empty board: detours, the largest first
    let mut drawn = vec![0.0; r.paths.len()];
    for b in &sk.bands {
        drawn[b.net] += b.pts.windows(2).map(|w| crate::geom::dist(w[0], w[1])).sum::<f64>();
    }
    let both: Vec<usize> = (0..drawn.len()).filter(|&n| drawn[n] > 0.0 && alone[n] > 0.0).collect();
    let (drawn_sum, alone_sum): (f64, f64) = (both.iter().map(|&n| drawn[n]).sum(), both.iter().map(|&n| alone[n]).sum());
    let mut worst = both.clone();
    worst.sort_by(|&a, &b| (drawn[b] - alone[b]).total_cmp(&(drawn[a] - alone[a])));
    let detours: Vec<_> = worst.iter().take(10).map(|&n| json!({"net": m.net_names[n], "length": drawn[n], "alone": alone[n]})).collect();
    let rubber_len: f64 = sk.bands.iter().map(|b| b.pts.windows(2).map(|w| crate::geom::dist(w[0], w[1])).sum::<f64>()).sum();
    let rubber: Vec<_> = sk.bands.iter().map(|b| json!({
        "net": m.net_names[b.net], "layer": m.layers[b.l], "width": r.width[b.net], "pts": b.pts})).collect();
    let bad_cuts: Vec<_> = cr.cuts.iter().take(500).map(|c| json!({"layer": m.layers[c.l], "p": c.p, "q": c.q,
        "short": c.need, "short_add": c.need_add, "nets": c.nets.iter().map(|&n| &m.net_names[n]).collect::<Vec<_>>()})).collect();
    let band_x: Vec<_> = cr.band_crossings.iter().take(500).map(|&(l, p, a, b)| json!({"layer": m.layers[l], "p": p,
        "nets": [&m.net_names[sk.net(a)], &m.net_names[sk.net(b)]]})).collect();
    let tracks_len: f64 = f.tracks.iter().map(|t| t.pts.windows(2).map(|w| crate::geom::dist(w[0], w[1])).sum::<f64>()).sum();
    let tracks: Vec<_> = f.tracks.iter().map(|t| json!({
        "net": m.net_names[t.net], "layer": m.layers[t.layer], "width": t.width, "arcs": t.drawn_arcs().iter().map(|a| json!({"from": a.from, "to": a.to, "start": a.at(0.0), "mid": a.at(0.5), "end": a.at(1.0)})).collect::<Vec<_>>(), "pts": t.pts})).collect();
    let vias_j: Vec<_> = r.vias.iter().enumerate().filter_map(|(v, n)| n.map(|n| json!({
        "pos": m.xy[v], "diameter": r.via_dia(v, n as usize), "drill": r.via_dh(v, n as usize).map(|x| x.1), "net": m.net_names[n as usize], "in_pad": m.in_pad(v)}))).collect();
    let bad_t: Vec<_> = c.tris.iter().map(|&(l, t)| json!({"layer": m.layers[l], "pos": m.tri_centroid(t)})).collect();
    let bad_e: Vec<_> = c.edges.iter().map(|&(l, e)| json!({"layer": m.layers[l],
        "a": m.xy[m.edges[e][0]], "b": m.xy[m.edges[e][1]]})).collect();
    json!({
        "stats": {"seconds": t.search, "mesh_s": t.mesh, "alone_s": t.alone, "check_s": f.check_s, "build_s": f.build_s, "failed": r.failed.iter().map(|&n| &m.net_names[n]).collect::<Vec<_>>(), "unconnected": r.failed.iter().map(|&n| r.unconnected(n)).sum::<usize>(),
                  "crossings": c.tris.len(), "overflow": c.edges.len(), "cuts": c.cuts.len(), "vias": vias, "vias_in_pad": (0..r.vias.len()).filter(|&v| r.vias[v].is_some() && m.in_pad(v)).count(), "pour_vias": pour_vias,
                  "length": r.total_length(), "detour": if alone_sum > 0.0 { drawn_sum / alone_sum } else { 1.0 }, "detour_length": drawn_sum, "alone_length": alone_sum, "rubber_length": rubber_len, "tracks_length": tracks_len,
                  "squeezed": ist.squeezed, "deficit": ist.deficit,
                  "cuts_tested": cr.tested, "unsafe_cuts": cr.bad, "unsafe_cuts_add": cr.bad_add, "unsafe_worst": cr.worst, "unsafe_worst_add": cr.worst_add, "band_crossings": cr.band_crossings.len(), "places": f.places.len(), "places_deep": f.places.iter().filter(|p| p.need - p.d > 0.05).count(), "starved": f.starved.len(), "pour_length": pour_len, "nets": r.nets.len(),
                  "pairs": f.pairs.len(), "pairs_coupled": f.pairs.iter().map(|k| k.coupled).sum::<f64>() / f.pairs.iter().map(|k| k.len_p).sum::<f64>().max(1e-9)},
        "run": run, "topology": r.topology(), "detours": detours, "pairs": f.pairs,
        "wires": wires, "rubber": rubber, "tracks": tracks, "vias": vias_j, "bad_tris": bad_t, "unsafe_cuts": bad_cuts, "band_crossings": band_x, "bad_edges": bad_e,
        "mesh_edges": m.edges.iter().map(|&[a, b]| [m.xy[a], m.xy[b]]).collect::<Vec<_>>(),
    })
}

