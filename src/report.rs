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
    let rb = crate::geometry::rubber(r);
    let rubber_len = crate::geometry::length(&rb);
    let rubber: Vec<_> = rb.into_iter().map(|(n, l, pts)| json!({
        "net": m.net_names[n], "layer": m.layers[l], "width": r.width[n], "pts": pts})).collect();
    let (tr, ist) = crate::geometry::inflate(r);
    let tracks_len: f64 = tr.iter().map(|t| t.pts.windows(2).map(|w| crate::geom::dist(w[0], w[1])).sum::<f64>()).sum();
    let tracks: Vec<_> = tr.into_iter().map(|t| json!({
        "net": m.net_names[t.net], "layer": m.layers[t.layer], "width": t.width, "pts": t.pts})).collect();
    let vias_j: Vec<_> = r.vias.iter().enumerate().filter_map(|(v, n)| n.map(|n| json!({
        "pos": m.xy[v], "diameter": r.via_d[n as usize], "net": m.net_names[n as usize]}))).collect();
    let bad_t: Vec<_> = c.tris.iter().map(|&(l, t)| json!({"layer": m.layers[l], "pos": m.tri_centroid(t)})).collect();
    let bad_e: Vec<_> = c.edges.iter().map(|&(l, e)| json!({"layer": m.layers[l],
        "a": m.xy[m.edges[e][0]], "b": m.xy[m.edges[e][1]]})).collect();
    json!({
        "stats": {"seconds": seconds, "failed": r.failed.iter().map(|&n| &m.net_names[n]).collect::<Vec<_>>(),
                  "crossings": c.tris.len(), "overflow": c.edges.len(), "cuts": c.cuts.len(), "vias": vias, "pour_vias": pour_vias,
                  "length": r.total_length(), "rubber_length": rubber_len, "tracks_length": tracks_len,
                  "squeezed": ist.squeezed, "deficit": ist.deficit, "pour_length": pour_len, "nets": r.nets.len()},
        "wires": wires, "rubber": rubber, "tracks": tracks, "vias": vias_j, "bad_tris": bad_t, "bad_edges": bad_e,
        "mesh_edges": m.edges.iter().map(|&[a, b]| [m.xy[a], m.xy[b]]).collect::<Vec<_>>(),
    })
}
