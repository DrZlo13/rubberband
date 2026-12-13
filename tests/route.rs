// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end cases on tiny synthetic boards: route, build the tracks, check them with an exact clearance
//! check of their own (tracks against foreign tracks, pads and vias, the board edge and keepouts).

use rubberband::board::{Board, Pt};
use rubberband::geom::{dist, in_poly, in_ring, seg_dist, seg_seg_dist};
use rubberband::{mesh, router, rules, theory};
use serde_json::{json, Value};
use std::sync::Arc;

const CLR: f64 = 0.2;
const TRACK: f64 = 0.25;
const EDGE: f64 = 0.3;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<Pt> {
    vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
}

fn circle(c: Pt, r: f64, n: usize) -> Vec<Pt> {
    (0..n).map(|k| {
        let a = std::f64::consts::TAU * k as f64 / n as f64;
        [c[0] + r * a.cos(), c[1] + r * a.sin()]
    }).collect()
}

/// A pad: (ref, net, center, outline), on the given layers.
struct P(&'static str, &'static str, Pt, Vec<Pt>);

/// A board of the given outline (polygons with holes), one clearance everywhere, pads on `layers`.
fn board(outline: Vec<Vec<Vec<Pt>>>, layers: &[&str], pads: Vec<P>, keepouts: Value) -> Board {
    let mut nets: Vec<&str> = pads.iter().map(|p| p.1).filter(|n| !n.is_empty()).collect();
    nets.sort();
    nets.dedup();
    let nb = nets.len() + 1;
    let row = |n: usize| -> Value { json!(vec![json!([CLR, {}]); n]) };
    let js = json!({
        "layers": layers.iter().map(|l| json!({"name": l, "type": "signal"})).collect::<Vec<_>>(),
        "outline": outline,
        "rules": {"min_clearance": CLR, "min_track": TRACK, "min_via": 0.6, "min_drill": 0.3, "edge_clearance": EDGE, "hole_clearance": 0.25},
        "classes": {"Default": {"clearance": CLR, "track_width": TRACK, "via_diameter": 0.6, "via_drill": 0.3}},
        "nets": nets.iter().map(|n| (n.to_string(), json!({"class": "Default"}))).collect::<serde_json::Map<_, _>>(),
        "pads": pads.iter().enumerate().map(|(i, p)| json!({
            "ref": p.0, "num": format!("{i}"), "net": p.1, "pos": p.2, "layers": layers,
            "shapes": layers.iter().map(|l| (l.to_string(), json!([[p.3]]))).collect::<serde_json::Map<_, _>>(),
            "drill": 0.0})).collect::<Vec<_>>(),
        "zones": [],
        "keepouts": keepouts,
        "clr": {"nets": nets, "layers": ["*"],
            "ww": {"*": {"TT": row(nb), "TV": row(nb), "VV": row(nb)}},
            "pw": {"*": {"T": row(pads.len()), "V": row(pads.len())}},
            "zw": {"*": {"T": [], "V": []}}, "zp": {"*": []}},
    });
    serde_json::from_value(js).expect("board")
}

struct Routed {
    failed: usize,
    tracks: Vec<(String, String, f64, Vec<Pt>)>,
    vias: Vec<(String, Pt, f64)>,
}

fn route(b: &Board) -> Routed {
    let m = Arc::new(mesh::build(b, &mesh::MeshOptions::default()).expect("mesh"));
    let mut r = router::Router::new(m.clone(), b, router::Params::default());
    r.run(&mut |_| {});
    let (tr, _) = theory::inflate_core(&r);
    Routed {
        failed: r.failed.len(),
        tracks: tr.into_iter().map(|t| (m.net_names[t.net].clone(), m.layers[t.layer].clone(), t.width, t.pts)).collect(),
        vias: r.vias.iter().enumerate().filter_map(|(v, n)| n.map(|n| (m.net_names[n as usize].clone(), m.xy[v], r.via_d[n as usize]))).collect(),
    }
}

fn ring_seg_dist(ring: &[Pt], a: Pt, b: Pt) -> f64 {
    let n = ring.len();
    let d = (0..n).map(|k| seg_seg_dist(a, b, ring[k], ring[(k + 1) % n])).fold(f64::INFINITY, f64::min);
    if in_ring(a, ring) { 0.0 } else { d }
}

/// Worst shortfall of the routing against the rules (0 if every rule holds), in mm.
fn shortfall(b: &Board, r: &Routed) -> f64 {
    let mut worst: f64 = 0.0;
    let mut need = |d: f64, want: f64| worst = worst.max(want - d);
    let segs = |pts: &Vec<Pt>| pts.windows(2).map(|w| (w[0], w[1])).collect::<Vec<_>>();
    for (i, (n1, l1, w1, p1)) in r.tracks.iter().enumerate() {
        for (n2, l2, w2, p2) in &r.tracks[i + 1..] {
            if n1 != n2 && l1 == l2 {
                for (a, c) in segs(p1) {
                    for (bb, d) in segs(p2) {
                        need(seg_seg_dist(a, c, bb, d) - w1 / 2.0 - w2 / 2.0, CLR);
                    }
                }
            }
        }
        for (vn, pos, vd) in &r.vias {
            if vn != n1 {
                for (a, c) in segs(p1) {
                    need(seg_dist(*pos, a, c) - w1 / 2.0 - vd / 2.0, CLR);
                }
            }
        }
        for p in &b.pads {
            if p.net != *n1 {
                if let Some(sh) = p.shapes.get(l1) {
                    for (a, c) in segs(p1) {
                        need(ring_seg_dist(&sh[0][0], a, c) - w1 / 2.0, CLR);
                    }
                }
            }
        }
        for (a, c) in segs(p1) {
            let on = b.on_board(a) && b.on_board(c);
            let d = b.edge_rings().iter().map(|e| ring_seg_dist_open(e, a, c)).fold(f64::INFINITY, f64::min);
            need(if on { d - w1 / 2.0 } else { -1.0 }, EDGE);
            for k in b.keepouts.iter().filter(|k| k.no_tracks && k.layers.contains(l1)) {
                for poly in &k.poly {
                    let inside = in_poly(a, poly) || in_poly(c, poly);
                    need(if inside { -1.0 } else { ring_seg_dist(&poly[0], a, c) - w1 / 2.0 }, 0.0);
                }
            }
        }
    }
    for (_, pos, vd) in &r.vias {
        for k in b.keepouts.iter().filter(|k| k.no_vias) {
            for poly in &k.poly {
                need(if in_poly(*pos, poly) { -1.0 } else { ring_seg_dist(&poly[0], *pos, *pos) - vd / 2.0 }, 0.0);
            }
        }
    }
    worst
}

/// Distance from a segment to the sides of a ring (not its inside).
fn ring_seg_dist_open(ring: &[Pt], a: Pt, b: Pt) -> f64 {
    let n = ring.len();
    (0..n).map(|k| seg_seg_dist(a, b, ring[k], ring[(k + 1) % n])).fold(f64::INFINITY, f64::min)
}

fn length(r: &Routed, net: &str) -> f64 {
    r.tracks.iter().filter(|t| t.0 == net).map(|t| t.3.windows(2).map(|w| dist(w[0], w[1])).sum::<f64>()).sum()
}

const TOL: f64 = 1e-6;

#[test]
fn straight_wire() {
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        P("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
        P("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
    ], json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    assert!(shortfall(&b, &r) <= TOL, "{}", shortfall(&b, &r));
    // from pad centre to pad centre, straight
    assert!((length(&r, "A") - 16.0).abs() < 1e-6, "{}", length(&r, "A"));
}

#[test]
fn around_a_foreign_pad() {
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        P("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
        P("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
        P("B1", "B", [10.0, 5.0], rect(9.0, 3.0, 11.0, 7.0)),
    ], json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    assert!(shortfall(&b, &r) <= TOL, "{}", shortfall(&b, &r));
    assert!(length(&r, "A") > 16.0 + 0.5);
}

/// A wire pressed between two round pads (rings of many short edges): it must keep the clearance from the
/// pads' sides between their vertices, not only from the vertices.
#[test]
fn squeezed_between_round_pads() {
    for gap in [0.66, 0.7, 0.8] {
        let r0 = 1.0;
        let g = r0 + gap / 2.0;
        let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
            P("A1", "A", [2.0, 7.5], rect(1.5, 7.0, 2.5, 8.0)),
            P("A2", "A", [18.0, 2.5], rect(17.5, 2.0, 18.5, 3.0)),
            P("B1", "B", [9.3, 5.0 + g], circle([9.3, 5.0 + g], r0, 48)),
            P("C1", "C", [10.7, 5.0 - g], circle([10.7, 5.0 - g], r0, 48)),
            // walls that keep the wire from going round the round pads
            P("D1", "D", [10.0, 8.9], rect(8.0, 7.0 + gap / 2.0 + 0.3, 12.0, 10.0 - EDGE - 0.01)),
            P("E1", "E", [10.0, 1.1], rect(8.0, EDGE + 0.01, 12.0, 3.0 - gap / 2.0 - 0.3)),
        ], json!([]));
        let r = route(&b);
        let s = shortfall(&b, &r);
        assert!(r.failed == 0 || r.tracks.iter().all(|t| t.0 != "A"), "gap {gap}");
        assert!(s <= TOL, "gap {gap}: short by {s}");
    }
}

#[test]
fn round_a_cutout() {
    let hole = rect(8.0, 2.0, 12.0, 8.0);
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0), hole.clone()]], &["F.Cu"], vec![
        P("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
        P("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
    ], json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    assert!(shortfall(&b, &r) <= TOL, "{}", shortfall(&b, &r));
    assert!(length(&r, "A") > 16.0 + 1.0);
}

#[test]
fn round_a_keepout() {
    let k = rect(8.0, 2.0, 12.0, 8.0);
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        P("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
        P("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
    ], json!([{"name": "K", "layers": ["F.Cu"], "poly": [[k]], "no_tracks": true, "no_vias": true, "no_pour": true}]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    assert!(shortfall(&b, &r) <= TOL, "{}", shortfall(&b, &r));
    assert!(length(&r, "A") > 16.0 + 1.0);
}

#[test]
fn keepout_on_one_layer_takes_the_other() {
    // a keepout across the whole board on the top: the wire has to go through vias on the bottom
    let k = rect(9.0, -1.0, 11.0, 11.0);
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu", "B.Cu"], vec![
        P("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
        P("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
    ], json!([{"name": "K", "layers": ["F.Cu"], "poly": [[k]], "no_tracks": true, "no_vias": false, "no_pour": false}]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    assert!(shortfall(&b, &r) <= TOL, "{}", shortfall(&b, &r));
    assert!(r.tracks.iter().any(|t| t.1 == "B.Cu"));
}

#[test]
fn no_via_sites_in_a_keepout_barring_vias() {
    let k = rect(5.0, 2.0, 15.0, 8.0);
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu", "B.Cu"], vec![
        P("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
    ], json!([{"name": "K", "layers": ["F.Cu", "B.Cu"], "poly": [[k.clone()]], "no_tracks": false, "no_vias": true, "no_pour": false}]));
    let m = mesh::build(&b, &mesh::MeshOptions::default()).unwrap();
    let sites: Vec<Pt> = (0..m.xy.len()).filter(|&v| m.kind[v] == mesh::Kind::Site).map(|v| m.xy[v]).collect();
    assert!(!sites.is_empty());
    assert!(sites.iter().all(|&q| !in_ring(q, &k) && ring_seg_dist_open(&k, q, q) >= 0.3 - 1e-9));
}

#[test]
fn a_keepout_holds_no_clearance() {
    // keepout pads come after the board's pads: no copper, clearance 0
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![P("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5))], json!([]));
    let c = rules::Clr::from_board(&b);
    assert_eq!(c.pad(0, 0, rules::It::Track, c.net("A")), CLR);
    assert_eq!(c.pad(0, mesh::KEEPOUT, rules::It::Via, c.net("A")), 0.0);
}

#[test]
fn a_keepout_over_the_board_edge_is_clipped() {
    // drawn past the edge on three sides: the mesh builds, the area keeps its barred part
    let k = rect(-5.0, -5.0, 10.0, 15.0);
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![P("A1", "A", [15.0, 5.0], rect(14.5, 4.5, 15.5, 5.5))],
        json!([{"name": "K", "layers": ["F.Cu"], "poly": [[k]], "no_tracks": true, "no_vias": false, "no_pour": false}]));
    let m = mesh::build(&b, &mesh::MeshOptions::default()).expect("mesh");
    let ko: Vec<_> = m.pads.iter().filter(|p| p.src == mesh::KEEPOUT).collect();
    assert_eq!(ko.len(), 1);
    let bb = ko[0].bbox;
    // inside the board by half the edge clearance; the side within the board where it was drawn
    assert!((bb[0] - EDGE / 2.0).abs() < 1e-6 && (bb[1] - EDGE / 2.0).abs() < 1e-6 && (bb[3] - 10.0 + EDGE / 2.0).abs() < 1e-6, "{bb:?}");
    assert_eq!(bb[2], 10.0);
}

/// Two nets through a gap one wire fits (walls to the board edge on both sides, one layer): the cut test
/// lets only one through, the other is reported failed rather than squeezed in.
#[test]
fn a_gap_for_one_wire() {
    // gap 0.7: one track (0.25 + 2 x 0.2 = 0.65) fits, two (1.1) do not
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        P("A1", "A", [2.0, 6.0], rect(1.5, 5.5, 2.5, 6.5)),
        P("A2", "A", [18.0, 6.0], rect(17.5, 5.5, 18.5, 6.5)),
        P("B1", "B", [2.0, 4.0], rect(1.5, 3.5, 2.5, 4.5)),
        P("B2", "B", [18.0, 4.0], rect(17.5, 3.5, 18.5, 4.5)),
        P("W1", "W", [10.0, 7.7], rect(9.0, 5.35, 11.0, 10.0 - EDGE - 0.05)),
        P("W2", "X", [10.0, 2.3], rect(9.0, EDGE + 0.05, 11.0, 4.65)),
    ], json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 1);
    assert!(shortfall(&b, &r) <= TOL, "{}", shortfall(&b, &r));
    // with a gap for two, both go through
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        P("A1", "A", [2.0, 6.0], rect(1.5, 5.5, 2.5, 6.5)),
        P("A2", "A", [18.0, 6.0], rect(17.5, 5.5, 18.5, 6.5)),
        P("B1", "B", [2.0, 4.0], rect(1.5, 3.5, 2.5, 4.5)),
        P("B2", "B", [18.0, 4.0], rect(17.5, 3.5, 18.5, 4.5)),
        P("W1", "W", [10.0, 7.7], rect(9.0, 5.6, 11.0, 10.0 - EDGE - 0.05)),
        P("W2", "X", [10.0, 2.3], rect(9.0, EDGE + 0.05, 11.0, 4.4)),
    ], json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    assert!(shortfall(&b, &r) <= TOL, "{}", shortfall(&b, &r));
}
