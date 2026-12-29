// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! End-to-end cases on tiny synthetic boards: route, build the tracks, check them with an exact clearance
//! check of their own by the board's rule tables (tracks against foreign tracks, pads and vias, vias
//! against foreign copper, the board edge, keepouts) and that every routed net is connected.

use rubberband::board::{Board, Pt};
use rubberband::geom::{dist, in_poly, in_ring, seg_dist, seg_seg_dist};
use rubberband::rules::{Clr, It};
use rubberband::{mesh, pour, router, rules, theory};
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

/// A pad: reference, net, centre, outline, and its layer (None: every layer of the board).
struct P(&'static str, &'static str, Pt, Vec<Pt>, Option<&'static str>);

fn p(r: &'static str, net: &'static str, pos: Pt, outline: Vec<Pt>) -> P {
    P(r, net, pos, outline, None)
}

impl P {
    fn on(self, l: &'static str) -> P {
        P(self.0, self.1, self.2, self.3, Some(l))
    }
}

/// JSON of a board: the outline (polygons with holes), one clearance everywhere, the pads, keepouts.
fn js(outline: Vec<Vec<Vec<Pt>>>, layers: &[&str], pads: Vec<P>, keepouts: Value) -> Value {
    let mut nets: Vec<&str> = pads.iter().map(|p| p.1).filter(|n| !n.is_empty()).collect();
    nets.sort();
    nets.dedup();
    let nb = nets.len() + 1;
    let row = |n: usize| -> Value { json!(vec![json!([CLR, {}]); n]) };
    json!({
        "layers": layers.iter().map(|l| json!({"name": l, "type": "signal"})).collect::<Vec<_>>(),
        "outline": outline,
        "rules": {"min_clearance": CLR, "min_track": TRACK, "min_via": 0.6, "min_drill": 0.3, "edge_clearance": EDGE, "hole_clearance": 0.25},
        "classes": {"Default": {"clearance": CLR, "track_width": TRACK, "via_diameter": 0.6, "via_drill": 0.3}},
        "nets": nets.iter().map(|n| (n.to_string(), json!({"class": "Default"}))).collect::<serde_json::Map<_, _>>(),
        "pads": pads.iter().enumerate().map(|(i, p)| {
            let on: Vec<&str> = p.4.map_or(layers.to_vec(), |l| vec![l]);
            json!({"ref": p.0, "num": format!("{i}"), "net": p.1, "pos": p.2, "layers": on,
                "shapes": on.iter().map(|l| (l.to_string(), json!([[p.3]]))).collect::<serde_json::Map<_, _>>(),
                "drill": 0.0})
        }).collect::<Vec<_>>(),
        "zones": [],
        "keepouts": keepouts,
        "clr": {"nets": nets, "layers": ["*"],
            "ww": {"*": {"TT": row(nb), "TV": row(nb), "VV": row(nb)}},
            "pw": {"*": {"T": row(pads.len()), "V": row(pads.len())}},
            "zw": {"*": {"T": [], "V": []}}, "zp": {"*": []}},
    })
}

fn load(v: Value) -> Board {
    serde_json::from_value(v).expect("board")
}

fn board(outline: Vec<Vec<Vec<Pt>>>, layers: &[&str], pads: Vec<P>, keepouts: Value) -> Board {
    load(js(outline, layers, pads, keepouts))
}

/// Clearance `c` between the traces of nets a and b (both ways, tracks and vias).
fn pair_clr(v: &mut Value, a: &str, b: &str, c: f64) {
    let nets: Vec<String> = serde_json::from_value(v["clr"]["nets"].clone()).unwrap();
    let col = |n: &str| nets.iter().position(|x| x == n).unwrap();
    for t in ["TT", "TV", "VV"] {
        for (x, y) in [(a, b), (b, a)] {
            v["clr"]["ww"]["*"][t][col(x)][1][col(y).to_string()] = json!(c);
        }
    }
}

struct Routed {
    failed: usize,
    /// arcs drawn on the tracks (`tracks` holds them as points on the arcs)
    arcs: usize,
    tracks: Vec<(String, String, f64, Vec<Pt>)>,
    vias: Vec<(String, Pt, f64)>,
}

fn route(b: &Board) -> Routed {
    route_with(b, router::Params::default())
}

fn route_with(b: &Board, p: router::Params) -> Routed {
    route_on(b, p, &mesh::MeshOptions::default())
}

fn route_on(b: &Board, p: router::Params, opt: &mesh::MeshOptions) -> Routed {
    let m = Arc::new(mesh::build(b, opt).expect("mesh"));
    let mut r = router::Router::new(m.clone(), b, p);
    r.run(&mut |_| {});
    // the router's incremental indexes are those its paths give
    let drift = r.index_drift();
    assert!(drift.is_empty(), "{drift:?}");
    let tr = theory::Finished::new(&r, b).tracks;
    // the topology written and laid again on a fresh router builds the same copper
    let topo: router::Topology = serde_json::from_value(serde_json::to_value(r.topology()).unwrap()).unwrap();
    let mut again = router::Router::new(m.clone(), b, router::Params { pin_neck: r.p.pin_neck, ..Default::default() });
    again.set_topology(&topo).unwrap();
    let tr2 = theory::Finished::new(&again, b).tracks;
    assert!(tr.len() == tr2.len() && tr.iter().zip(&tr2).all(|(a, b)| a.net == b.net && a.layer == b.layer && a.pts == b.pts), "replayed topology builds other copper");
    assert_eq!(again.failed, r.failed);
    Routed {
        failed: r.failed.len(),
        arcs: tr.iter().map(|t| t.drawn_arcs().len()).sum(),
        tracks: tr.iter().map(|t| (m.net_names[t.net].clone(), m.layers[t.layer].clone(), t.width, axis(t))).collect(),
        vias: r.vias.iter().enumerate().filter_map(|(v, n)| n.map(|n| (m.net_names[n as usize].clone(), m.xy[v], r.via_d[n as usize]))).collect(),
    }
}

/// Axis of a track as drawn: its points, the chords under each arc replaced by points on the arc (1 nm
/// from it at most).
fn axis(t: &rubberband::geometry::Track) -> Vec<Pt> {
    let mut out = vec![t.pts[0]];
    let mut k = 0;
    for a in t.drawn_arcs() {
        out.extend_from_slice(&t.pts[k + 1..=a.from]);
        let step = 2.0 * (1.0 - 1e-6 / a.r).max(-1.0).acos();
        let n = (a.sw.abs() / step).ceil().max(1.0) as usize;
        out.extend((1..=n).map(|j| a.at(j as f64 / n as f64)));
        k = a.to;
    }
    out.extend_from_slice(&t.pts[k + 1..]);
    out
}

fn ring_seg_dist(ring: &[Pt], a: Pt, b: Pt) -> f64 {
    if in_ring(a, ring) { 0.0 } else { ring_seg_dist_open(ring, a, b) }
}

/// Distance from a segment to the sides of a ring (not its inside).
fn ring_seg_dist_open(ring: &[Pt], a: Pt, b: Pt) -> f64 {
    let n = ring.len();
    (0..n).map(|k| seg_seg_dist(a, b, ring[k], ring[(k + 1) % n])).fold(f64::INFINITY, f64::min)
}

fn segs(pts: &[Pt]) -> Vec<(Pt, Pt)> {
    if pts.len() == 1 { vec![(pts[0], pts[0])] } else { pts.windows(2).map(|w| (w[0], w[1])).collect() }
}

/// Worst shortfall of the routing against the board's rules (0 if every rule holds), in mm.
fn shortfall(b: &Board, r: &Routed) -> f64 {
    let c = Clr::from_board(b);
    let li = |l: &str| b.layers.iter().position(|x| x.name == l).unwrap();
    let mut worst: f64 = 0.0;
    let mut need = |d: f64, want: f64| worst = worst.max(want - d);
    for (i, (n1, l1, w1, p1)) in r.tracks.iter().enumerate() {
        let l = li(l1);
        for (n2, l2, w2, p2) in &r.tracks[i + 1..] {
            if n1 != n2 && l1 == l2 {
                let want = c.ww(l, (It::Track, c.net(n1)), (It::Track, c.net(n2)));
                for (a, e) in segs(p1) {
                    for (bb, d) in segs(p2) {
                        need(seg_seg_dist(a, e, bb, d) - w1 / 2.0 - w2 / 2.0, want);
                    }
                }
            }
        }
        for (vn, pos, vd) in &r.vias {
            if vn != n1 {
                let want = c.ww(l, (It::Track, c.net(n1)), (It::Via, c.net(vn)));
                for (a, e) in segs(p1) {
                    need(seg_dist(*pos, a, e) - w1 / 2.0 - vd / 2.0, want);
                }
            }
        }
        for (pi, pd) in b.pads.iter().enumerate() {
            if pd.net != *n1 {
                if let Some(sh) = pd.shapes.get(l1) {
                    for (a, e) in segs(p1) {
                        need(ring_seg_dist(&sh[0][0], a, e) - w1 / 2.0, c.pad(l, pi, It::Track, c.net(n1)));
                    }
                }
            }
        }
        for (a, e) in segs(p1) {
            let on = b.on_board(a) && b.on_board(e);
            let d = b.edge_rings().iter().map(|g| ring_seg_dist_open(g, a, e)).fold(f64::INFINITY, f64::min);
            need(if on { d - w1 / 2.0 } else { -1.0 }, EDGE);
            for k in b.keepout_areas().iter().filter(|k| k.no_tracks && k.layers.contains(l1)) {
                for poly in &k.poly {
                    let inside = in_poly(a, poly) || in_poly(e, poly);
                    need(if inside { -1.0 } else { ring_seg_dist(&poly[0], a, e) - w1 / 2.0 }, 0.0);
                }
            }
        }
    }
    for (i, (n1, pos, vd)) in r.vias.iter().enumerate() {
        for (n2, q, qd) in &r.vias[i + 1..] {
            if n1 != n2 {
                need(dist(*pos, *q) - vd / 2.0 - qd / 2.0, c.ww(0, (It::Via, c.net(n1)), (It::Via, c.net(n2))));
            }
        }
        for (pi, pd) in b.pads.iter().enumerate() {
            if pd.net != *n1 {
                for (l, sh) in &pd.shapes {
                    need(ring_seg_dist(&sh[0][0], *pos, *pos) - vd / 2.0, c.pad(li(l), pi, It::Via, c.net(n1)));
                }
            }
        }
        for k in b.keepouts.iter().filter(|k| k.no_vias) {
            for poly in &k.poly {
                need(if in_poly(*pos, poly) { -1.0 } else { ring_seg_dist(&poly[0], *pos, *pos) - vd / 2.0 }, 0.0);
            }
        }
    }
    worst
}

/// Nets with pads that are routed but not connected: pads, tracks and vias of a net joined where they
/// touch (a track end in a pad, track ends or points meeting, a track end at a via).
fn broken(b: &Board, r: &Routed) -> Vec<String> {
    let mut out = Vec::new();
    let mut nets: Vec<&str> = b.pads.iter().map(|p| p.net.as_str()).filter(|n| !n.is_empty()).collect();
    nets.sort();
    nets.dedup();
    for net in nets {
        // copper graphics of the net are not ends to connect
        let pads: Vec<&rubberband::board::Pad> = b.pads.iter().filter(|p| p.net == net && !p.graphic).collect();
        let tr: Vec<_> = r.tracks.iter().filter(|t| t.0 == net).collect();
        let vs: Vec<Pt> = r.vias.iter().filter(|v| v.0 == net).map(|v| v.1).collect();
        if pads.len() < 2 || tr.is_empty() {
            continue;
        }
        // items: pads, then tracks, then vias
        let n = pads.len() + tr.len() + vs.len();
        let mut parent: Vec<usize> = (0..n).collect();
        fn root(p: &mut [usize], mut i: usize) -> usize {
            while p[i] != i {
                i = p[i];
            }
            i
        }
        let join = |p: &mut Vec<usize>, a: usize, c: usize| {
            let (x, y) = (root(p, a), root(p, c));
            p[x] = y;
        };
        let near = |q: Pt, pts: &[Pt]| segs(pts).iter().any(|&(a, c)| seg_dist(q, a, c) < 1e-6);
        for (ti, t) in tr.iter().enumerate() {
            let ends = [t.3[0], t.3[t.3.len() - 1]];
            for (pi, pd) in pads.iter().enumerate() {
                if pd.shapes.get(&t.1).is_some_and(|sh| ends.iter().any(|&e| in_ring(e, &sh[0][0]) || ring_seg_dist_open(&sh[0][0], e, e) < 1e-6)) {
                    join(&mut parent, pi, pads.len() + ti);
                }
            }
            for (tj, u) in tr.iter().enumerate().skip(ti + 1) {
                if t.1 == u.1 && (ends.iter().any(|&e| near(e, &u.3)) || near(u.3[0], &t.3) || near(u.3[u.3.len() - 1], &t.3)) {
                    join(&mut parent, pads.len() + ti, pads.len() + tj);
                }
            }
            for (vi, &v) in vs.iter().enumerate() {
                if ends.iter().any(|&e| dist(e, v) < 1e-6) {
                    join(&mut parent, pads.len() + ti, pads.len() + tr.len() + vi);
                }
            }
        }
        let r0 = root(&mut parent, 0);
        if (1..pads.len()).any(|i| root(&mut parent, i) != r0) {
            out.push(net.to_string());
        }
    }
    out
}

fn length(r: &Routed, net: &str) -> f64 {
    r.tracks.iter().filter(|t| t.0 == net).map(|t| t.3.windows(2).map(|w| dist(w[0], w[1])).sum::<f64>()).sum()
}

const TOL: f64 = 1e-6;

/// Every rule holds and every routed net is connected.
fn clean(b: &Board, r: &Routed) {
    let s = shortfall(b, r);
    assert!(s <= TOL, "short by {s}");
    let x = broken(b, r);
    assert!(x.is_empty(), "not connected: {x:?}");
}

#[test]
fn straight_wire() {
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        p("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
        p("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
    ], json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
    // from pad centre to pad centre, straight
    assert!((length(&r, "A") - 16.0).abs() < 1e-6, "{}", length(&r, "A"));
}

#[test]
fn around_a_foreign_pad() {
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        p("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
        p("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
        p("B1", "B", [10.0, 5.0], rect(9.0, 3.0, 11.0, 7.0)),
    ], json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
    assert!(length(&r, "A") > 16.0 + 0.5);
    // round the pad's corners on arcs
    assert!(r.arcs >= 2, "{}", r.arcs);
}

/// A wire pressed between two round pads (rings of many short edges): it must keep the clearance from the
/// pads' sides between their vertices, not only from the vertices.
#[test]
fn squeezed_between_round_pads() {
    for gap in [0.66, 0.7, 0.8] {
        let r0 = 1.0;
        let g = r0 + gap / 2.0;
        let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
            p("A1", "A", [2.0, 7.5], rect(1.5, 7.0, 2.5, 8.0)),
            p("A2", "A", [18.0, 2.5], rect(17.5, 2.0, 18.5, 3.0)),
            p("B1", "B", [9.3, 5.0 + g], circle([9.3, 5.0 + g], r0, 48)),
            p("C1", "C", [10.7, 5.0 - g], circle([10.7, 5.0 - g], r0, 48)),
            // walls that keep the wire from going round the round pads
            p("D1", "D", [10.0, 8.9], rect(8.0, 7.0 + gap / 2.0 + 0.3, 12.0, 10.0 - EDGE - 0.01)),
            p("E1", "E", [10.0, 1.1], rect(8.0, EDGE + 0.01, 12.0, 3.0 - gap / 2.0 - 0.3)),
        ], json!([]));
        let r = route(&b);
        assert!(r.failed == 0 || r.tracks.iter().all(|t| t.0 != "A"), "gap {gap}");
        clean(&b, &r);
    }
}

#[test]
fn round_a_cutout() {
    let hole = rect(8.0, 2.0, 12.0, 8.0);
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0), hole.clone()]], &["F.Cu"], vec![
        p("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
        p("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
    ], json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
    assert!(length(&r, "A") > 16.0 + 1.0);
}

#[test]
fn round_a_keepout() {
    let k = rect(8.0, 2.0, 12.0, 8.0);
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        p("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
        p("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
    ], json!([{"name": "K", "layers": ["F.Cu"], "poly": [[k]], "no_tracks": true, "no_vias": true, "no_pour": true}]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
    assert!(length(&r, "A") > 16.0 + 1.0);
}

/// A mounting hole (a drilled pad with no copper, no net) between the ends: the wire keeps the hole
/// clearance from its wall on both layers, no via goes into it.
#[test]
fn round_a_mounting_hole() {
    let mut v = js(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu", "B.Cu"], vec![
        p("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
        p("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
    ], json!([]));
    v["pads"].as_array_mut().unwrap().push(json!({"ref": "H1", "num": "", "net": "", "pos": [10.0, 5.0],
        "layers": [], "shapes": {}, "drill": 3.0}));
    for t in ["T", "V"] {
        v["clr"]["pw"]["*"][t].as_array_mut().unwrap().push(json!([CLR, {}]));
    }
    let b = load(v);
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
    let need = 1.5 + 0.25 + TRACK / 2.0;
    for t in &r.tracks {
        assert!(segs(&t.3).iter().all(|&(a, c)| seg_dist([10.0, 5.0], a, c) >= need - 1e-6), "{:?}", t.3);
    }
    assert!(r.vias.iter().all(|v| dist(v.1, [10.0, 5.0]) >= 1.5 + 0.25 + v.2 / 2.0));
    // round a circle of radius `need`: two tangents and the arc between them, 16.44 mm
    assert!(length(&r, "A") > 16.4);
}

/// A mounting hole next to a long board edge, with no pad near: the gap between them is too narrow for the
/// wire, and the edge has no vertex near the hole for a cut to start from; the wire goes round the far side.
#[test]
fn not_between_a_hole_and_a_long_edge() {
    let mut v = js(vec![vec![rect(0.0, 0.0, 30.0, 10.0)]], &["F.Cu"], vec![
        p("A1", "A", [5.0, 1.0], rect(4.5, 0.5, 5.5, 1.5)),
        p("A2", "A", [25.0, 1.0], rect(24.5, 0.5, 25.5, 1.5)),
    ], json!([]));
    v["pads"].as_array_mut().unwrap().push(json!({"ref": "H1", "num": "", "net": "", "pos": [15.0, 1.6],
        "layers": [], "shapes": {}, "drill": 2.0}));
    for t in ["T", "V"] {
        v["clr"]["pw"]["*"][t].as_array_mut().unwrap().push(json!([CLR, {}]));
    }
    let b = load(v);
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
    // above the hole: past its keepout (radius 1 + 0.25) and the wire's clearance to it
    let top = r.tracks.iter().flat_map(|t| t.3.iter()).map(|p| p[1]).fold(f64::MIN, f64::max);
    assert!(top > 1.6 + 1.25 + TRACK / 2.0 - 1e-6, "{top}");
}

/// A pad whose centre lies in a keepout barring tracks: the wire ends on the pad's free part, not at its centre.
#[test]
fn a_pad_centre_in_a_keepout() {
    let k = rect(0.5, 3.0, 2.2, 7.0);
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        p("A1", "A", [2.0, 5.0], rect(1.4, 4.4, 2.6, 5.6)),
        p("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
    ], json!([{"name": "K", "layers": ["F.Cu"], "poly": [[k]], "no_tracks": true, "no_vias": true, "no_pour": true}]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
}

/// A part flipped in place to the other side keeps the points of its pads but not their layer: the warm start
/// carries no path of the old routing to them, and the wire runs on the new side.
/// A pin as thin as the wire, its neighbours as close as the clearance allows (10 um to spare): only the
/// pin's middle line holds the whole wire, and the wire leaves the pin's end along it, not from its centre
/// past the neighbours.
#[test]
fn out_of_a_pin_as_thin_as_the_wire() {
    // corners cut as on rounded pins
    let pin = |x: f64| {
        let (a, b, c) = (x - TRACK / 2.0, x + TRACK / 2.0, 0.05);
        vec![[a + c, 3.0], [b - c, 3.0], [b, 3.0 + c], [b, 4.5 - c], [b - c, 4.5], [a + c, 4.5], [a, 4.5 - c], [a, 3.0 + c]]
    };
    let pitch = TRACK + CLR + 0.01;
    let b = board(vec![vec![rect(0.0, 0.0, 12.0, 10.0)]], &["F.Cu"], vec![
        p("U1", "", [5.0 - pitch, 3.75], pin(5.0 - pitch)),
        p("U1", "A", [5.0, 3.75], pin(5.0)),
        p("U1", "", [5.0 + pitch, 3.75], pin(5.0 + pitch)),
        p("A2", "A", [8.0, 8.0], rect(7.5, 7.5, 8.5, 8.5)),
    ], json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
}

#[test]
fn warm_start_after_a_flip() {
    let mut v = js(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu", "B.Cu"], vec![
        p("U1", "A", [6.0, 5.0], rect(5.5, 4.5, 6.5, 5.5)).on("F.Cu"),
        p("U1", "A", [14.0, 5.0], rect(13.5, 4.5, 14.5, 5.5)).on("F.Cu"),
    ], json!([]));
    v["footprints"] = json!([{"ref": "U1", "lib": "x", "pos": [10.0, 5.0], "orientation": 0.0, "side": "F", "locked": false,
        "courtyard": [[rect(5.0, 4.0, 15.0, 6.0)]], "pads": [0, 1]}]);
    let b = load(v);
    let m = Arc::new(mesh::build(&b, &mesh::MeshOptions::default()).expect("mesh"));
    let mut parent = router::Router::new(m, &b, router::Params::default());
    parent.run(&mut |_| {});
    assert!(parent.failed.is_empty());
    let mut nb = b.clone();
    rubberband::place::flip_fp(&mut nb, 0);
    let m = Arc::new(mesh::build(&nb, &mesh::MeshOptions::default()).expect("mesh"));
    let mut r = router::Router::new(m.clone(), &nb, router::Params::default());
    assert_eq!(r.warm(&parent), 0);
    r.run(&mut |_| {});
    assert!(r.failed.is_empty());
    let (tr, _) = theory::inflate_core(&r, &theory::Sketch::new(&r));
    assert!(!tr.is_empty() && tr.iter().all(|t| m.layers[t.layer] == "B.Cu"));
}

/// Copper graphics: one of no net across the way is an obstacle like a foreign pad, one of the wire's own
/// net off to the side is not an end it has to reach.
#[test]
fn copper_graphics() {
    let mut v = js(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        p("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
        p("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
    ], json!([]));
    for (net, r) in [("", rect(9.0, 3.0, 11.0, 7.0)), ("A", rect(9.0, 8.5, 11.0, 9.5))] {
        v["pads"].as_array_mut().unwrap().push(json!({"ref": "", "num": "", "net": net, "pos": [10.0, (r[0][1] + r[2][1]) / 2.0],
            "layers": ["F.Cu"], "shapes": {"F.Cu": [[r]]}, "drill": 0.0, "graphic": true}));
        for t in ["T", "V"] {
            v["clr"]["pw"]["*"][t].as_array_mut().unwrap().push(json!([CLR, {}]));
        }
    }
    let b = load(v);
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
    assert!(length(&r, "A") > 16.0 + 0.5);
    // one wire from pad to pad, none to the graphic of its net
    assert!(r.tracks.iter().all(|t| t.3.iter().all(|q| q[1] < 8.5 - TRACK / 2.0)), "{:?}", r.tracks);
}

#[test]
fn keepout_on_one_layer_takes_the_other() {
    // a keepout across the whole board on the top: the wire has to go through vias on the bottom
    let k = rect(9.0, -1.0, 11.0, 11.0);
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu", "B.Cu"], vec![
        p("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
        p("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
    ], json!([{"name": "K", "layers": ["F.Cu"], "poly": [[k]], "no_tracks": true, "no_vias": false, "no_pour": false}]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
    assert!(r.tracks.iter().any(|t| t.1 == "B.Cu"));
}

#[test]
fn no_via_sites_in_a_keepout_barring_vias() {
    let k = rect(5.0, 2.0, 15.0, 8.0);
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu", "B.Cu"], vec![
        p("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
    ], json!([{"name": "K", "layers": ["F.Cu", "B.Cu"], "poly": [[k.clone()]], "no_tracks": false, "no_vias": true, "no_pour": false}]));
    let m = mesh::build(&b, &mesh::MeshOptions::default()).unwrap();
    let sites: Vec<Pt> = (0..m.xy.len()).filter(|&v| m.kind[v] == mesh::Kind::Site).map(|v| m.xy[v]).collect();
    assert!(!sites.is_empty());
    assert!(sites.iter().all(|&q| !in_ring(q, &k) && ring_seg_dist_open(&k, q, q) >= 0.3 - 1e-9));
}

/// Where a foreign pad leaves no room for a clear via, one may touch a surface pad of its own net, its hole
/// `PAD_HOLE` off it; beside a pad on every layer there is no use in one.
#[test]
fn via_sites_beside_a_pad_of_their_own_net() {
    let (a, t) = (rect(4.5, 4.5, 5.5, 5.5), rect(14.5, 4.5, 15.5, 5.5));
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu", "B.Cu"], vec![
        p("A1", "A", [5.0, 5.0], a.clone()).on("F.Cu"),
        p("B1", "B", [6.9, 5.0], rect(6.4, 1.0, 7.4, 9.0)).on("F.Cu"),
        p("T1", "A", [15.0, 5.0], t.clone()),
        p("B2", "B", [16.9, 5.0], rect(16.4, 1.0, 17.4, 9.0)).on("F.Cu"),
    ], json!([]));
    let m = mesh::build(&b, &mesh::MeshOptions::default()).unwrap();
    let nearest = |r: &[Pt]| (0..m.xy.len()).filter(|&v| m.kind[v] == mesh::Kind::Site).map(|v| m.xy[v])
        .map(|q| if in_ring(q, r) { 0.0 } else { ring_seg_dist_open(r, q, q) }).fold(f64::INFINITY, f64::min);
    // the via 0.6/0.3 mm: 0.25 from the pad to its centre at least, 0.5 from the foreign one, 0.9 between them
    assert!((0.25 - 1e-9..0.4 + 1e-9).contains(&nearest(&a)), "{}", nearest(&a));
    assert!(nearest(&t) >= 0.5 - 1e-9, "{}", nearest(&t));
}

/// A surface pad walled in on its layer: a wire leaves it only through a via in the pad itself.
#[test]
fn a_via_in_the_pad() {
    let wall = |r: &'static str, pos: Pt, o: Vec<Pt>| p(r, "W", pos, o).on("F.Cu");
    let pad = rect(4.5, 4.5, 5.5, 5.5);
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu", "B.Cu"], vec![
        p("A1", "A", [5.0, 5.0], pad.clone()).on("F.Cu"),
        p("A2", "A", [15.0, 5.0], rect(14.5, 4.5, 15.5, 5.5)).on("F.Cu"),
        wall("W1", [4.0, 5.0], rect(3.8, 3.8, 4.2, 6.2)),
        wall("W2", [6.0, 5.0], rect(5.8, 3.8, 6.2, 6.2)),
        wall("W3", [5.0, 4.0], rect(4.2, 3.8, 5.8, 4.2)),
        wall("W4", [5.0, 6.0], rect(4.2, 5.8, 5.8, 6.2)),
    ], json!([]));
    assert_eq!(route(&b).failed, 1);
    let r = route_on(&b, router::Params::default(), &mesh::MeshOptions { via_in_pad: true, ..Default::default() });
    assert_eq!(r.failed, 0);
    clean(&b, &r);
    assert!(r.vias.iter().any(|v| v.0 == "A" && in_ring(v.1, &pad) && ring_seg_dist_open(&pad, v.1, v.1) >= 0.15));
}

#[test]
fn a_keepout_holds_no_clearance() {
    // keepout pads come after the board's pads: no copper, clearance 0
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![p("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5))], json!([]));
    let c = rules::Clr::from_board(&b);
    assert_eq!(c.pad(0, 0, rules::It::Track, c.net("A")), CLR);
    assert_eq!(c.pad(0, mesh::KEEPOUT, rules::It::Via, c.net("A")), 0.0);
}

#[test]
fn a_keepout_over_the_board_edge_is_clipped() {
    // drawn past the edge on three sides: the mesh builds, the area keeps its barred part
    let k = rect(-5.0, -5.0, 10.0, 15.0);
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![p("A1", "A", [15.0, 5.0], rect(14.5, 4.5, 15.5, 5.5))],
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
        p("A1", "A", [2.0, 6.0], rect(1.5, 5.5, 2.5, 6.5)),
        p("A2", "A", [18.0, 6.0], rect(17.5, 5.5, 18.5, 6.5)),
        p("B1", "B", [2.0, 4.0], rect(1.5, 3.5, 2.5, 4.5)),
        p("B2", "B", [18.0, 4.0], rect(17.5, 3.5, 18.5, 4.5)),
        p("W1", "W", [10.0, 7.7], rect(9.0, 5.35, 11.0, 10.0 - EDGE - 0.05)),
        p("W2", "X", [10.0, 2.3], rect(9.0, EDGE + 0.05, 11.0, 4.65)),
    ], json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 1);
    clean(&b, &r);
    // with a gap for two, both go through
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        p("A1", "A", [2.0, 6.0], rect(1.5, 5.5, 2.5, 6.5)),
        p("A2", "A", [18.0, 6.0], rect(17.5, 5.5, 18.5, 6.5)),
        p("B1", "B", [2.0, 4.0], rect(1.5, 3.5, 2.5, 4.5)),
        p("B2", "B", [18.0, 4.0], rect(17.5, 3.5, 18.5, 4.5)),
        p("W1", "W", [10.0, 7.7], rect(9.0, 5.6, 11.0, 10.0 - EDGE - 0.05)),
        p("W2", "X", [10.0, 2.3], rect(9.0, EDGE + 0.05, 11.0, 4.4)),
    ], json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
}

/// Two wires between two round pins of a header with 25 um to spare: the pins' rings in the mesh are not so
/// much wider than their copper that the cut test turns one away.
#[test]
fn two_wires_between_round_pins() {
    let gap = 2.0 * TRACK + 3.0 * CLR + 0.025;
    let r0 = 0.889;
    // the outline as KiCad exports it: 32 sides round the circle, one facing the other pin
    let turn = std::f64::consts::PI / 32.0;
    let pin = |c: Pt| -> Vec<Pt> {
        circle([0.0, 0.0], r0 / turn.cos(), 32).iter().map(|q| [c[0] + q[0] * turn.cos() - q[1] * turn.sin(), c[1] + q[0] * turn.sin() + q[1] * turn.cos()]).collect()
    };
    let y = r0 + gap / 2.0;
    let mut pads = pads_ab(6.0, 4.0);
    pads.push(p("W1", "W", [10.0, 5.0 + y], pin([10.0, 5.0 + y])));
    pads.push(p("W2", "X", [10.0, 5.0 - y], pin([10.0, 5.0 - y])));
    pads.push(p("W3", "W", [10.0, 8.4], rect(9.6, 6.2 + gap / 2.0, 10.4, 10.0 - EDGE - 0.05)));
    pads.push(p("W4", "X", [10.0, 1.6], rect(9.6, EDGE + 0.05, 10.4, 3.8 - gap / 2.0)));
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], pads, json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
}

/// A wire through a gap between two square pads that has 3 um to spare: the graze of the pads' zones, which the
/// construction gives up where it is short of room, is no part of the room the wire needs. The pads stand a little
/// aside of each other: no edge of the mesh is as short as the gap.
#[test]
fn a_wire_that_just_fits_between_two_pads() {
    let half = (TRACK + 2.0 * CLR + 0.003) / 2.0;
    let mut pads = pads_ab(5.0, 5.0);
    pads.retain(|p| p.1 == "A");
    pads.push(p("W1", "W", [10.0, 8.0], rect(9.6, 5.0 + half, 10.4, 10.0 - EDGE - 0.05)));
    pads.push(p("W2", "X", [10.1, 2.0], rect(9.7, EDGE + 0.05, 10.5, 5.0 - half)));
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], pads, json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
}

/// Between the side of a round pad (a polygon) and a small one, with a few microns to spare: the side gives up the
/// graze round its pad as a corner does (1 um short by a via on a board of the regression: the path that held off
/// the via went into the hull of the side's two zones, and the via was let go).
#[test]
fn past_the_side_of_a_round_pad() {
    // (sides of the pad, room to spare): these were 0.1-0.7 um short
    for (n, spare) in [(24, 0.004), (24, 0.005), (30, 0.006), (30, 0.007)] {
        let (c, r) = ([6.0, 6.0], 0.9);
        let ring = circle(c, r, n);
        // across the middle of a side, at 45 degrees or near it
        let i = n / 8;
        let mid = [(ring[i][0] + ring[i + 1][0]) / 2.0 - c[0], (ring[i][1] + ring[i + 1][1]) / 2.0 - c[1]];
        let len = (mid[0] * mid[0] + mid[1] * mid[1]).sqrt();
        let at = len + 2.0 * CLR + TRACK + spare + 0.3;
        let o = [c[0] + mid[0] / len * at, c[1] + mid[1] / len * at];
        let far = [c[0] + mid[0] / len * (at + 3.2), c[1] + mid[1] / len * (at + 3.2)];
        let b = board(
            vec![vec![rect(0.0, 0.0, 12.0, 12.0)]],
            &["F.Cu"],
            vec![
                p("R", "r", c, ring),
                p("O", "o", o, circle(o, 0.3, 64)),
                p("W", "o", far, circle(far, 2.9, 64)),
                p("A", "a", [9.5, 3.0], rect(9.3, 2.8, 9.7, 3.2)),
                p("B", "a", [3.0, 9.5], rect(2.8, 9.3, 3.2, 9.7)),
                p("L", "w", [2.5, 6.0], rect(0.0, 5.8, 5.2, 6.2)),
            ],
            json!([]),
        );
        let r = route(&b);
        clean(&b, &r);
    }
}

fn pads_ab(ya: f64, yb: f64) -> Vec<P> {
    vec![
        p("A1", "A", [2.0, ya], rect(1.5, ya - 0.5, 2.5, ya + 0.5)),
        p("A2", "A", [18.0, ya], rect(17.5, ya - 0.5, 18.5, ya + 0.5)),
        p("B1", "B", [2.0, yb], rect(1.5, yb - 0.5, 2.5, yb + 0.5)),
        p("B2", "B", [18.0, yb], rect(17.5, yb - 0.5, 18.5, yb + 0.5)),
    ]
}

/// A fine-pitch pin between two others: a 0.4 track cannot leave it within clearance, a 0.2 one can. With
/// a neck-down rule on the part's courtyard the wire narrows there and only there.
#[test]
fn neck_down_inside_a_courtyard() {
    let mk = |rule: bool| {
        let mut v = js(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
            p("U1", "A", [10.0, 5.0], rect(9.6, 4.875, 10.4, 5.125)),
            p("U1", "B", [10.0, 5.5], rect(9.6, 5.375, 10.4, 5.625)),
            p("U1", "C", [10.0, 4.5], rect(9.6, 4.375, 10.4, 4.625)),
            p("J1", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
        ], json!([]));
        v["classes"]["Default"]["track_width"] = json!(0.4);
        v["rules"]["min_track"] = json!(0.2);
        v["footprints"] = json!([{"ref": "U1", "lib": "x", "pos": [10.0, 5.0], "orientation": 0.0, "side": "F", "locked": true,
            "courtyard": [[rect(9.3, 4.0, 10.7, 6.0)]], "pads": [0, 1, 2]}]);
        if rule {
            v["width_rules"] = json!([{"name": "neck", "courtyard": "U*", "min": 0.2, "opt": 0.4}]);
        }
        load(v)
    };
    let b = mk(false);
    assert_eq!(route_with(&b, router::Params { pin_neck: router::PinNeck::Off, ..Default::default() }).failed, 1);
    let b = mk(true);
    let r = route_with(&b, router::Params { pin_neck: router::PinNeck::Off, ..Default::default() });
    assert_eq!(r.failed, 0);
    clean(&b, &r);
    let w: Vec<f64> = r.tracks.iter().filter(|t| t.0 == "A").map(|t| t.2).collect();
    assert!(w.iter().all(|&x| x >= 0.2 - 1e-9));
    assert!(w.iter().any(|&x| x < 0.4 - 1e-9), "{w:?}");
    // outside the courtyard the working width
    for t in r.tracks.iter().filter(|t| t.0 == "A") {
        if t.3.iter().all(|q| q[0] > 10.7 + 0.2) {
            assert!((t.2 - 0.4).abs() < 1e-9, "{:?}", t);
        }
    }
}

/// A wire through a gap between two parts' pins that only a narrowed wire fits, in the courtyard of a part
/// with no pad of its net: the rule (KiCad's `intersectsCourtyard`) narrows it there all the same.
#[test]
fn neck_down_in_a_courtyard_of_another_part() {
    let mk = |rule: bool| {
        let mut v = js(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
            p("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
            p("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
            p("U2", "B", [10.0, 7.0], rect(9.6, 5.35, 10.4, 10.0 - EDGE - 0.05)),
            p("U2", "C", [10.0, 3.0], rect(9.6, EDGE + 0.05, 10.4, 4.65)),
        ], json!([]));
        v["classes"]["Default"]["track_width"] = json!(0.4);
        v["rules"]["min_track"] = json!(0.2);
        v["footprints"] = json!([{"ref": "U2", "lib": "x", "pos": [10.0, 5.0], "orientation": 0.0, "side": "F", "locked": true,
            "courtyard": [[rect(9.3, 4.0, 10.7, 6.0)]], "pads": [2, 3]}]);
        if rule {
            v["width_rules"] = json!([{"name": "neck", "courtyard": "U*", "min": 0.2, "opt": 0.4, "nets": ["A"]}]);
        }
        load(v)
    };
    let b = mk(false);
    assert_eq!(route(&b).failed, 1);
    let b = mk(true);
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
}

/// The neck-down area holds the tip of one of the two pins alone: the cut between them ends at that tip, not at the
/// pin's far end (the first vertex of its outline), and the wire is narrow there.
#[test]
fn neck_down_at_the_tip_of_a_pin() {
    let mut v = js(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        p("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
        p("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
        p("W1", "B", [10.0, 7.0], rect(9.6, 5.35, 10.4, 10.0 - EDGE - 0.05)),
        p("U2", "C", [10.0, 3.0], rect(9.6, EDGE + 0.05, 10.4, 4.65)),
    ], json!([]));
    v["classes"]["Default"]["track_width"] = json!(0.4);
    v["rules"]["min_track"] = json!(0.2);
    v["footprints"] = json!([{"ref": "U2", "lib": "x", "pos": [10.0, 3.0], "orientation": 0.0, "side": "F", "locked": true,
        "courtyard": [[rect(9.3, 3.0, 10.7, 5.3)]], "pads": [3]}]);
    v["width_rules"] = json!([{"name": "neck", "courtyard": "U*", "min": 0.2, "opt": 0.4, "nets": ["A"]}]);
    let b = load(v);
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
}

/// Walls leave a channel 1.5 wide: two wires fit at the default clearance (2 x 0.25 + 3 x 0.2), not
/// with 1.2 between these two nets.
#[test]
fn a_rule_between_two_nets() {
    let mk = |pair: bool| {
        let mut pads = pads_ab(3.0, 7.0);
        pads.push(p("W1", "W", [10.0, 8.0], rect(9.0, 5.75, 11.0, 10.0 - EDGE - 0.05)));
        pads.push(p("W2", "X", [10.0, 2.0], rect(9.0, EDGE + 0.05, 11.0, 4.25)));
        let mut v = js(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], pads, json!([]));
        if pair {
            pair_clr(&mut v, "A", "B", 1.2);
        }
        load(v)
    };
    let b = mk(false);
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
    let b = mk(true);
    let r = route(&b);
    assert_eq!(r.failed, 1);
    clean(&b, &r);
}

/// A small square pad, thinner than the wire: the wire's end sticks out of it.
fn dot(r: &'static str, net: &'static str, c: Pt) -> P {
    p(r, net, c, rect(c[0] - 0.05, c[1] - 0.05, c[0] + 0.05, c[1] + 0.05))
}

/// Two pins side by side whose wires leave the wrong way round: b's passes over a's pin, a's goes round b's pin and
/// comes back past its own over b's wire. It keeps off its own end there with b's wire between, as off anybody's
/// (62 and 42 um short on a board of the regression: a wire's own end was no feature to it).
#[test]
fn a_wire_back_past_its_own_end() {
    let b = board(
        vec![vec![rect(0.0, 0.0, 9.0, 6.0)]],
        &["F.Cu"],
        vec![
            dot("A", "a", [3.0, 3.0]),
            dot("B", "b", [2.2, 3.0]),
            p("W", "w", [3.8, 4.5], rect(3.4, 2.95, 4.2, 6.0)),
            p("A2", "a", [8.4, 1.5], rect(7.9, 1.4, 9.0, 1.6)),
            p("B2", "b", [8.4, 3.0], rect(7.95, 2.95, 9.0, 3.05)),
        ],
        json!([]),
    );
    let r = route(&b);
    clean(&b, &r);
    assert!(length(&r, "a") > 7.0, "a goes round b: {}", length(&r, "a"));
}

/// A wire that leaves its pin under the next pin and turns up beyond it, that pin's wire between it and a small pad
/// near its own start: beyond the pin the pad's zone holds it off by all it needs with the wire between, though so
/// wide a zone would swallow the start, and by the start, where there is no wire between, only by the wire's own
/// need (up to 43 um short on these boards, 62 on one of the regression: one zone for both, cut down to the start).
#[test]
fn a_zone_wider_than_the_way_to_the_start() {
    for v in [[6.22, 4.65], [6.26, 4.6], [6.26, 4.65], [6.3, 4.6], [6.3, 4.65]] {
        let b = board(
            vec![vec![rect(0.0, 0.0, 12.0, 8.0)]],
            &["F.Cu"],
            vec![
                dot("S", "s", [6.81, 5.098]),
                dot("N", "n", [6.01, 5.098]),
                dot("V", "v", v),
                p("W", "w", [9.0, 4.5], rect(6.65, 4.3, 12.0, 4.7)),
                dot("S2", "s", [5.6, 0.7]),
                dot("N2", "n", [8.0, 1.0]),
            ],
            json!([]),
        );
        let r = route(&b);
        clean(&b, &r);
        assert!(length(&r, "s") > 5.2, "s goes under n: {}", length(&r, "s"));
    }
}

/// KiCad names the net of a pin left free "unconnected-(...)"; two pins of one number (a switch's) make it a net to
/// route like any other (left out by its name before).
#[test]
fn two_free_pins_of_one_number_are_a_net() {
    let n = "unconnected-(SW2-Pad2)";
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        p("SW2", n, [4.0, 5.0], rect(3.5, 4.5, 4.5, 5.5)),
        p("SW2", n, [16.0, 5.0], rect(15.5, 4.5, 16.5, 5.5)),
    ], json!([]));
    let r = route(&b);
    assert_eq!((r.failed, r.tracks.len()), (0, 1));
    clean(&b, &r);
}

/// Where the class's via does not fit, the smallest goes in: its ring is thinner, and its hole asks for more than the
/// clearance from the ring. The clearance tables know the class's via only (wires 0.16-0.20 mm from holes that ask for
/// 0.25 on four boards, seen by KiCad alone).
#[test]
fn a_small_via_keeps_its_hole_clear() {
    // A drops to the bottom between two pads where only the small via fits; W on the bottom, past the via
    let wall = rect(9.0, 0.0, 9.6, 12.0);
    let mut v = js(vec![vec![rect(0.0, 0.0, 18.0, 12.0)]], &["F.Cu", "B.Cu"], vec![
        p("A1", "A", [3.5, 6.0], rect(3.3, 5.8, 3.7, 6.2)).on("F.Cu"),
        p("A2", "A", [15.0, 6.0], rect(14.8, 5.8, 15.2, 6.2)).on("B.Cu"),
        p("G1", "G", [5.0, 3.0], rect(1.0, 0.6, 8.8, 5.41)).on("F.Cu"),
        p("G2", "G", [5.0, 9.0], rect(1.0, 6.55, 8.8, 11.4)).on("F.Cu"),
        p("W1", "W", [2.0, 6.2], rect(1.8, 6.0, 2.2, 6.4)).on("B.Cu"),
        p("W2", "W", [8.6, 6.2], rect(8.4, 6.0, 8.8, 6.4)).on("B.Cu"),
    ], json!([{"name": "K", "layers": ["F.Cu"], "poly": [[wall]], "no_tracks": true, "no_vias": true, "no_pour": false}]));
    v["classes"]["Default"]["via_diameter"] = json!(0.8);
    v["rules"]["min_via"] = json!(0.4);
    v["rules"]["hole_clearance"] = json!(0.35);
    let b = load(v);
    let m = Arc::new(mesh::build(&b, &mesh::MeshOptions::default()).expect("mesh"));
    let mut r = router::Router::new(m.clone(), &b, router::Params::default());
    r.run(&mut |_| {});
    let f = rubberband::theory::Finished::new(&r, &b);
    let mut small = 0;
    for (v, n) in r.vias.iter().enumerate().filter_map(|(v, n)| n.map(|n| (v, n as usize))) {
        let (d, h) = r.via_size(v, n);
        small += (d < 1.0) as usize;
        for t in f.tracks.iter().filter(|t| t.net != n) {
            for w in t.pts.windows(2) {
                let gap = seg_dist(m.xy[v], w[0], w[1]) - t.width / 2.0 - h / 2.0;
                assert!(gap >= 0.35 - TOL, "{gap} from the hole");
            }
        }
    }
    assert!(r.failed.is_empty() && small == 1);
}

/// Pins of two nets in turn at the board's edge, as at a USB socket: a wire of one passes between the vias of the
/// other. A conflict makes dear what lies round it too, and the net of the vias yields as well: else the two went
/// round and round, a triangle on each time (a socket's pair took hundreds of iterations on a whole board).
#[test]
fn pins_of_a_pair_in_turn() {
    let mut iters = Vec::new();
    for k in 0..12usize {
        let (x, y) = (5.0 + 0.09 * k as f64, 5.0 + 0.05 * (k % 5) as f64);
        let pin = |r, net, i: usize| p(r, net, [x + 0.5 * i as f64, 1.0], rect(x + 0.5 * i as f64 - 0.15, 0.45, x + 0.5 * i as f64 + 0.15, 1.55)).on("F.Cu");
        let b = board(
            vec![vec![rect(0.0, 0.0, 12.0, 12.0)]],
            &["F.Cu", "B.Cu"],
            vec![
                pin("J1", "c", 0), pin("J2", "p", 1), pin("J3", "n", 2), pin("J4", "p", 3), pin("J5", "n", 4), pin("J6", "d", 5),
                p("R1", "c", [x - 0.6, y - 1.6], rect(x - 0.9, y - 1.9, x - 0.3, y - 1.3)).on("F.Cu"),
                p("R2", "d", [x + 3.1, y - 1.6], rect(x + 2.8, y - 1.9, x + 3.4, y - 1.3)).on("F.Cu"),
                p("U1", "p", [x + 0.8, 10.0], rect(x + 0.7, 9.6, x + 0.9, 10.4)).on("F.Cu"),
                p("U2", "n", [x + 1.3, 10.0], rect(x + 1.2, 9.6, x + 1.4, 10.4)).on("F.Cu"),
            ],
            json!([]),
        );
        let m = Arc::new(mesh::build(&b, &mesh::MeshOptions::default()).unwrap());
        let mut n = 0;
        let mut r = router::Router::new(m, &b, router::Params { iters: 80, ..Default::default() });
        r.run(&mut |l| n += l.contains(" iter ") as usize);
        assert!(r.failed.is_empty(), "board {k}: {:?}", r.failed);
        iters.push(n);
    }
    // 119 as written, 577 before
    assert!(iters.iter().sum::<usize>() < 250, "{iters:?}");
}

/// A net of five pads: a tree, connected, clear of a foreign pad in its middle.
#[test]
fn a_net_of_five_pads() {
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        p("A1", "A", [3.0, 2.0], rect(2.5, 1.5, 3.5, 2.5)),
        p("A2", "A", [3.0, 8.0], rect(2.5, 7.5, 3.5, 8.5)),
        p("A3", "A", [17.0, 2.0], rect(16.5, 1.5, 17.5, 2.5)),
        p("A4", "A", [17.0, 8.0], rect(16.5, 7.5, 17.5, 8.5)),
        p("A5", "A", [10.0, 7.0], rect(9.5, 6.5, 10.5, 7.5)),
        p("B1", "B", [10.0, 4.0], rect(9.0, 3.0, 11.0, 5.0)),
    ], json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
    // a tree of five pads takes at least four wires
    assert!(r.tracks.iter().filter(|t| t.0 == "A").count() >= 4);
}

/// Pads on different layers: the wire changes layer through a via, clear of a through pad.
#[test]
fn from_top_to_bottom_through_a_via() {
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu", "B.Cu"], vec![
        p("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)).on("F.Cu"),
        p("A2", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)).on("B.Cu"),
        p("B1", "B", [10.0, 5.0], rect(9.0, 3.0, 11.0, 7.0)),
    ], json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    assert!(r.vias.iter().any(|v| v.0 == "A"));
    assert!(r.tracks.iter().any(|t| t.1 == "F.Cu") && r.tracks.iter().any(|t| t.1 == "B.Cu"));
    clean(&b, &r);
}

/// A large pad on the top over two small ones on the bottom (an IC over parts on the other side): the rings
/// overlap in plan; wires on the bottom leave the small pads, a wire on the top passes the large one.
#[test]
fn pads_over_each_other_on_two_layers() {
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu", "B.Cu"], vec![
        p("U1", "U", [10.0, 5.0], rect(7.0, 3.5, 13.0, 6.5)).on("F.Cu"),
        p("R1", "A", [9.0, 5.0], rect(8.5, 4.5, 9.5, 5.5)).on("B.Cu"),
        p("R2", "B", [11.0, 5.0], rect(10.5, 4.5, 11.5, 5.5)).on("B.Cu"),
        p("A2", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)).on("B.Cu"),
        p("B2", "B", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)).on("B.Cu"),
        p("C1", "C", [2.0, 8.0], rect(1.5, 7.5, 2.5, 8.5)).on("F.Cu"),
        p("C2", "C", [18.0, 2.0], rect(17.5, 1.5, 18.5, 2.5)).on("F.Cu"),
    ], json!([]));
    let r = route(&b);
    assert_eq!(r.failed, 0);
    clean(&b, &r);
}

/// The same board routes to the same tracks, bit for bit (threads included).
#[test]
fn routes_repeat_exactly() {
    let mk = || board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu", "B.Cu"], vec![
        p("A1", "A", [2.0, 2.0], rect(1.5, 1.5, 2.5, 2.5)),
        p("A2", "A", [18.0, 8.0], rect(17.5, 7.5, 18.5, 8.5)),
        p("B1", "B", [2.0, 8.0], rect(1.5, 7.5, 2.5, 8.5)),
        p("B2", "B", [18.0, 2.0], rect(17.5, 1.5, 18.5, 2.5)),
        p("C1", "C", [10.0, 1.0], rect(9.5, 0.5, 10.5, 1.5)),
        p("C2", "C", [10.0, 9.0], rect(9.5, 8.5, 10.5, 9.5)),
        p("D1", "D", [10.0, 5.0], circle([10.0, 5.0], 1.0, 32)),
    ], json!([]));
    let (b1, b2) = (mk(), mk());
    let (r1, r2) = (route(&b1), route(&b2));
    clean(&b1, &r1);
    assert_eq!(r1.tracks, r2.tracks);
    assert_eq!(r1.vias, r2.vias);
}

/// The pour model: a thermal pad with spokes blocked on three sides by foreign tracks, or by keepouts
/// barring the pour, has one spoke left (starved); with all four free it is not.
#[test]
fn pour_spokes_and_keepouts() {
    let mk = |keep: Value| {
        let mut v = js(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![p("G1", "GND", [10.0, 5.0], rect(9.5, 4.5, 10.5, 5.5))], keep);
        v["zones"] = json!([{"name": "Z", "net": "GND", "layers": ["F.Cu"], "poly": [[rect(0.5, 0.5, 19.5, 9.5)]],
            "clearance": CLR, "min_thickness": 0.2, "thermal_gap": 0.3, "spoke_width": 0.3, "pad_connection": 1}]);
        v["clr"]["zw"]["*"] = json!({"T": [[CLR, {}]], "V": [[CLR, {}]]});
        v["clr"]["zp"]["*"] = json!([[CLR, {}]]);
        load(v)
    };
    let none = pour::Copper { wires: vec![], vias: vec![] };
    let b = mk(json!([]));
    assert_eq!(pour::check(&b, &none, &Default::default()).starved.len(), 0);
    // foreign tracks across the right, left and top spokes
    let cu = pour::Copper { wires: vec![
        ("X", "F.Cu", 0.2, vec![[10.65, 3.0], [10.65, 7.0]]),
        ("X", "F.Cu", 0.2, vec![[9.35, 3.0], [9.35, 7.0]]),
        ("X", "F.Cu", 0.2, vec![[8.0, 5.65], [12.0, 5.65]]),
    ], vias: vec![] };
    assert_eq!(pour::check(&b, &cu, &Default::default()).starved.len(), 1);
    // the same sides barred by keepouts
    let k = |r: Vec<Pt>| json!({"name": "K", "layers": ["F.Cu"], "poly": [[r]], "no_tracks": false, "no_vias": false, "no_pour": true});
    let b = mk(json!([k(rect(10.5, 3.0, 12.0, 7.0)), k(rect(8.0, 3.0, 9.5, 7.0)), k(rect(8.0, 5.5, 12.0, 7.0))]));
    assert_eq!(pour::check(&b, &none, &Default::default()).starved.len(), 1);
    // keepouts that do not bar the pour change nothing
    let b = mk(json!([{"name": "K", "layers": ["F.Cu"], "poly": [[rect(10.5, 3.0, 12.0, 7.0)]], "no_tracks": true, "no_vias": true, "no_pour": false}]));
    assert_eq!(pour::check(&b, &none, &Default::default()).starved.len(), 0);
}

/// The checks of this file see what they are for: a wire taken out leaves its net broken, a foreign track
/// across it is short.
#[test]
fn the_checks_see_a_gap_and_a_short() {
    let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu"], vec![
        p("A1", "A", [2.0, 5.0], rect(1.5, 4.5, 2.5, 5.5)),
        p("A2", "A", [10.0, 5.0], rect(9.5, 4.5, 10.5, 5.5)),
        p("A3", "A", [18.0, 5.0], rect(17.5, 4.5, 18.5, 5.5)),
    ], json!([]));
    let mut r = route(&b);
    clean(&b, &r);
    let t = r.tracks.pop().unwrap();
    assert_eq!(broken(&b, &r), vec!["A".to_string()]);
    r.tracks.push(t);
    r.tracks.push(("B".into(), "F.Cu".into(), TRACK, vec![[6.0, 2.0], [6.0, 8.0]]));
    assert!(shortfall(&b, &r) > 0.1);
    // a foreign via on the wire
    r.tracks.pop();
    r.vias.push(("B".into(), [6.0, 5.3], 0.6));
    assert!(shortfall(&b, &r) > 0.1);
}

/// Thermal vias along the edge of an exposed pad: on the inner layer only the vias are copper, each
/// its own obstacle (the pad's square, on the front only, does not hide them), a foreign wire passing
/// between and beside them keeps the clearance from their round outlines.
#[test]
fn past_thermal_vias_on_an_exposed_pad_edge() {
    for (ya, yb) in [(3.0, 3.0), (2.9, 7.1), (3.4, 6.6), (5.0, 3.1)] {
        let mut pads = vec![
            p("A1", "A", [2.0, ya], rect(1.5, ya - 0.3, 2.5, ya + 0.3)).on("In1.Cu"),
            p("A2", "A", [18.0, yb], rect(17.5, yb - 0.3, 18.5, yb + 0.3)).on("In1.Cu"),
            p("U1", "G", [10.0, 5.0], rect(8.0, 3.0, 12.0, 7.0)).on("F.Cu"),
        ];
        for x in [8.3, 10.0, 11.7] {
            for y in [3.3, 6.7] {
                pads.push(p("U1", "G", [x, y], circle([x, y], 0.3, 24)));
            }
        }
        let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu", "In1.Cu"], pads, json!([]));
        let r = route(&b);
        assert_eq!(r.failed, 0, "{ya} {yb}");
        clean(&b, &r);
    }
}


/// A round through pad grazing a square pad of its net on the back at one point: two pieces, not one
/// outline (the round one was dropped from the mesh on every layer and a wire on the front ran across it).
#[test]
fn past_a_round_pad_grazing_a_square_one() {
    for y in [4.4, 5.0, 5.6] {
        let b = board(vec![vec![rect(0.0, 0.0, 20.0, 10.0)]], &["F.Cu", "B.Cu"], vec![
            p("A1", "A", [2.0, y], rect(1.5, y - 0.3, 2.5, y + 0.3)).on("F.Cu"),
            p("A2", "A", [18.0, y], rect(17.5, y - 0.3, 18.5, y + 0.3)).on("F.Cu"),
            p("C1", "S", [10.0, 5.0], circle([10.0, 5.0], 0.76, 32)),
            p("R1", "S", [10.0, 6.5], rect(9.0, 5.76, 11.0, 7.3)).on("B.Cu"),
        ], json!([]));
        let r = route(&b);
        assert_eq!(r.failed, 0, "{y}");
        clean(&b, &r);
    }
}
