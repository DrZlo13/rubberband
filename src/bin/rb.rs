// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! rb route board.json route.json [--via-cost 4] [--via-worth 8] [--growth 1.2] [--site-step 1.0] [--iters 80] [--race 1]
//!          [--no-wires In1.Cu,In2.Cu]
//!   --no-wires: layers kept free of wires, vias pass through them
//!   --race N: N variants of the via price and the price growth routed at once, the best kept
//! rb build board.json route.json out.json — copper and cut test of route.json's topology, no search
//! rb place board.json outdir [--fix REF*]... [--fix-lib LIB*]... [--rounds 40] [--cand 20]
//!          [--patience 6] [--seed 1] [--iters 20] [--via-cost 4]
//!   outdir/placement.json — new positions of moved parts (for kicad/apply_placement.py),
//!   outdir/board.json — board with the new placement, outdir/route.json — its rough routing.

use rubberband::{board::Board, mesh, place, report, router, theory};
use serde_json::json;
use std::sync::Arc;
use std::time::Instant;

fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let usage = "usage: rb route board.json route.json [...] | rb build board.json route.json out.json | rb place board.json outdir [...]";
    anyhow::ensure!(args.len() >= 4, usage);
    let opt = |name: &str, def: f64| -> f64 {
        args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).and_then(|v| v.parse().ok()).unwrap_or(def)
    };
    let many = |name: &str| -> Vec<String> {
        args.windows(2).filter(|w| w[0] == name).map(|w| w[1].clone()).collect()
    };
    let b = Board::load(&args[2])?;
    let mopt = mesh::MeshOptions { site_step: opt("--site-step", 1.0), ..Default::default() };
    let site_step = mopt.site_step;
    match args[1].as_str() {
        "route" => {
            let t0 = Instant::now();
            let m = Arc::new(mesh::build(&b, &mopt)?);
            let mesh_s = t0.elapsed().as_secs_f64();
            let sites = m.kind.iter().filter(|k| **k == mesh::Kind::Site).count();
            eprintln!("mesh: {} vertices ({} via sites), {} triangles, {} edges, {mesh_s:.2} s",
                m.xy.len(), sites, m.tris.len(), m.edges.len());
            let p = router::Params { via_cost: opt("--via-cost", 4.0), via_worth: opt("--via-worth", 8.0), iters: opt("--iters", 80.0) as usize, growth: opt("--growth", 1.2), no_wires: many("--no-wires").iter().flat_map(|x| x.split(',').map(str::to_string)).collect(), ..Default::default() };
            // variants of the race: the via price and the growth of the congestion prices a few per cent off
            const RACE: [(f64, f64); 6] = [(1.0, 1.0), (0.95, 1.0), (1.05, 1.0), (1.0, 0.975), (1.0, 1.025), (0.975, 1.017)];
            let n = (opt("--race", 1.0) as usize).clamp(1, RACE.len());
            let t0 = Instant::now();
            let raced: Vec<(router::Router, theory::Finished)> = {
                use rayon::prelude::*;
                RACE[..n]
                    .par_iter()
                    .enumerate()
                    .map(|(k, &(fv, fg))| {
                        let mut r = router::Router::new(m.clone(), &b, router::Params { via_cost: p.via_cost * fv, growth: p.growth * fg, ..p.clone() });
                        if k == 0 {
                            eprintln!("nets to route: {}", r.nets.len());
                        }
                        let tag = if n > 1 { format!("[{k}] ") } else { String::new() };
                        r.run(&mut |s| eprintln!("{tag}{s}"));
                        let f = r.hold(&b, &mut |s| eprintln!("{tag}{s}"));
                        (r, f)
                    })
                    .collect()
            };
            // the best: fewest failed nets, then places of the built copper and starved pads, band crossings, unsafe cuts (with our
            // additions), then copper with a via at its worth
            let key = |(r, f): &(router::Router, theory::Finished)| {
                let vias = r.vias.iter().flatten().count() as f64;
                (r.failed.len(), f.places.len() + f.starved.len(), f.cuts.band_crossings.len(), f.cuts.bad_add, r.total_length() + r.p.via_worth * vias)
            };
            let best = (0..raced.len()).min_by(|&a, &b| {
                let (x, y) = (key(&raced[a]), key(&raced[b]));
                (x.0, x.1, x.2, x.3).cmp(&(y.0, y.1, y.2, y.3)).then(x.4.total_cmp(&y.4))
            }).unwrap();
            if n > 1 {
                for (k, x) in raced.iter().enumerate() {
                    eprintln!("race [{k}] {:?}{}", key(x), if k == best { " kept" } else { "" });
                }
            }
            let (r, f) = raced.into_iter().nth(best).unwrap();
            let search_s = t0.elapsed().as_secs_f64();
            // RB_CUTDIAG=layer,x,y[,r[,maxlen]]: cuts near the point after negotiation
            if let Ok(d) = std::env::var("RB_CUTDIAG") {
                let v: Vec<f64> = d.split(',').filter_map(|x| x.parse().ok()).collect();
                let (rr, ml) = (v.get(3).copied().unwrap_or(0.3), v.get(4).copied().unwrap_or(4.0));
                for (slack, have, u, w, len, nets) in r.diag_cuts(v[0] as usize, [v[1], v[2]], rr, ml).into_iter().take(15) {
                    eprintln!("cutdiag slack {slack:.3} {} v{u} {:.3?} — v{w} {:.3?} len {len:.3} {:?}", if have { "checked" } else { "MISSING" }, r.m.xy[u], r.m.xy[w], nets);
                }
            }
            // RB_EDGEDIAG=layer,x,y[,r]: edges near the point after negotiation
            if let Ok(d) = std::env::var("RB_EDGEDIAG") {
                let v: Vec<f64> = d.split(',').filter_map(|x| x.parse().ok()).collect();
                for (a, b, ea, eb, nets, over) in r.diag_edges(v[0] as usize, [v[1], v[2]], v.get(3).copied().unwrap_or(0.8)) {
                    eprintln!("edgediag v{a} {:?} {:.3?} — v{b} {:?} {:.3?} empty {ea}/{eb} over {over:.3} {:?} vias {:?}/{:?}", r.m.kind[a], r.m.xy[a], r.m.kind[b], r.m.xy[b], nets, r.vias[a], r.vias[b]);
                }
            }
            debug_paths(&r);
            if std::env::var("RB_DEBUG_BANDS").is_ok() {
                for (l, p, a, b) in &f.cuts.band_crossings {
                    eprintln!("band crossing l{l} at {p:.3?}: {} {}", m.net_names[f.sk.net(*a)], m.net_names[f.sk.net(*b)]);
                }
            }
            let t0 = Instant::now();
            let alone = r.alone_lengths();
            let t = report::Times { mesh: mesh_s, search: search_s, alone: t0.elapsed().as_secs_f64() };
            let out = report::route_json(&m, &r, &f, &alone, &t, report::run_json(mopt.site_step, &r.p));
            eprintln!("{}", out["stats"]);
            warn_places(&m, &f);
            std::fs::write(&args[3], serde_json::to_string(&out)?)?;
        }
        "build" => {
            // rb build board.json route.json out.json: the copper and the cut test of the topology written
            // in route.json, without the search (same board, mesh options and switches as it was made with)
            anyhow::ensure!(args.len() >= 5, "usage: rb build board.json route.json out.json");
            let rt: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&args[3])?)?;
            let run = &rt["run"];
            for k in report::SWITCHES {
                let (was, now) = (run["env"][k].as_str().map(str::to_string), std::env::var(k).ok());
                anyhow::ensure!(was == now, "{k} was {was:?} for this route, now {now:?}");
            }
            let mopt = mesh::MeshOptions { site_step: run["site_step"].as_f64().unwrap_or(site_step), ..Default::default() };
            let t0 = Instant::now();
            let m = Arc::new(mesh::build(&b, &mopt)?);
            let mesh_s = t0.elapsed().as_secs_f64();
            // the search's parameters as recorded: not used without a search, written back as they were
            let d = router::Params::default();
            let p = router::Params { via_cost: run["via_cost"].as_f64().unwrap_or(d.via_cost), growth: run["growth"].as_f64().unwrap_or(d.growth), iters: run["iters"].as_u64().map_or(d.iters, |x| x as usize), no_wires: serde_json::from_value(run["no_wires"].clone()).unwrap_or_default(), ..d };
            let mut r = router::Router::new(m.clone(), &b, p);
            r.set_topology(&serde_json::from_value(rt["topology"].clone())?)?;
            let f = theory::Finished::new(&r, &b);
            debug_paths(&r);
            let t0 = Instant::now();
            let alone = r.alone_lengths();
            let t = report::Times { mesh: mesh_s, search: 0.0, alone: t0.elapsed().as_secs_f64() };
            let out = report::route_json(&m, &r, &f, &alone, &t, report::run_json(mopt.site_step, &r.p));
            eprintln!("{}", out["stats"]);
            warn_places(&m, &f);
            std::fs::write(&args[4], serde_json::to_string(&out)?)?;
        }
        "place" => {
            let outdir = &args[3];
            std::fs::create_dir_all(outdir)?;
            let ev = place::Evaluator {
                params: router::Params { via_cost: opt("--via-cost", 4.0), iters: opt("--iters", 20.0) as usize, cap_margin: opt("--cap-margin", 0.0), ..Default::default() },
                mesh: mopt,
                conflict_cost: 50.0,
                fail_cost: 1000.0,
                starved_cost: opt("--starved-cost", 15.0),
            };
            let so = place::SearchOptions {
                fixed: many("--fix"),
                fixed_lib: many("--fix-lib"),
                rounds: opt("--rounds", 40.0) as usize,
                candidates: opt("--cand", 20.0) as usize,
                patience: opt("--patience", 6.0) as usize,
                seed: opt("--seed", 1.0) as u64,
                flip: !args.iter().any(|a| a == "--no-flip"),
                bound: !args.iter().any(|a| a == "--no-bound"),
                warm: !args.iter().any(|a| a == "--cold"),
            };
            let t0 = Instant::now();
            // start pool: the original placement (unless --no-orig) + a global phase from the
            // current one + (--starts − 1) global ones from random scatter (--jitter mm, default:
            // half the board)
            let ng = opt("--global", 0.0) as usize;
            let nstarts = opt("--starts", 1.0).max(1.0) as usize;
            let mut starts: Vec<(String, rubberband::board::Board)> = Vec::new();
            if !args.iter().any(|a| a == "--no-orig") {
                starts.push(("orig".into(), b.clone()));
            }
            // external start: {ref: [x, y, rotation°]}: an outside global placement, legalized
            // by us
            if let Some(i) = args.iter().position(|a| a == "--init") {
                let t: std::collections::HashMap<String, Vec<f64>> = serde_json::from_str(&std::fs::read_to_string(&args[i + 1])?)?;
                let mov = place::movable(&b, &so);
                let mut target: Vec<[f64; 2]> = b.footprints.iter().map(|f| f.pos).collect();
                let mut orient: Vec<f64> = b.footprints.iter().map(|f| f.orientation).collect();
                for (k, f) in b.footprints.iter().enumerate() {
                    if let Some(v) = t.get(&f.reference) {
                        target[k] = [v[0], v[1]];
                        orient[k] = f.orientation + v.get(2).copied().unwrap_or(0.0) * opt("--init-rot-sign", 1.0);
                    }
                }
                let ib = rubberband::global::legalize(&b, &mov, &target, &orient, &mut |s| eprintln!("[init] {s}"));
                match ev.eval(&ib) {
                    Some(e) => eprintln!("[init] {}", e.line()),
                    None => eprintln!("[init] does not route"),
                }
                starts.push(("init".into(), ib));
            }
            if ng > 0 {
                let mov = place::movable(&b, &so);
                let ob = b.bbox();
                let jitter = opt("--jitter", 0.5 * (ob[2] - ob[0]).min(ob[3] - ob[1]));
                let pc = rubberband::rules::pad_clearances(&b);
                for k in 0..nstarts {
                    let go = rubberband::global::GlobalOptions {
                        iters: ng,
                        jitter: if k == 0 { 0.0 } else { jitter },
                        gap: opt("--gap", 0.5),
                        crossing: opt("--nc", 10.0),
                        rot_every: opt("--rot-every", 100.0) as usize,
                        seed: so.seed + k as u64,
                        // flips in the global phase: cross-side overlap at half weight, via cost per
                        // connection between sides, flips only after 60% of iterations
                        flip: so.flip && !args.iter().any(|a| a == "--no-global-flip"),
                        opposite: opt("--opp", 0.5),
                        via: opt("--gvia", 4.0),
                        flip_from: opt("--flip-from", 0.6),
                        ..Default::default()
                    };
                    let name = if k == 0 { "global".to_string() } else { format!("global~{k}") };
                    let gb = rubberband::global::global_place(&b, &mov, &go, &mut |s| eprintln!("[{name}] {s}"));
                    let bad = (0..gb.footprints.len()).filter(|&i| !place::legal(&gb, &[i], &pc)).count();
                    match ev.eval(&gb) {
                        Some(e) => eprintln!("[{name}] {:.0} s, illegal {bad}: {}", t0.elapsed().as_secs_f64(), e.line()),
                        None => eprintln!("[{name}] does not route"),
                    }
                    starts.push((name, gb));
                }
            }
            let nforce = opt("--forces", 0.0) as usize;
            let nseeds = opt("--seeds", 1.0).max(1.0) as u64;
            // each start: force phase, then a pool of search seeds. Starts and seeds run on
            // their own system threads, the rayon pool is for candidates only: otherwise a
            // thread waiting for its candidates picks up a whole foreign search from the queue,
            // and its own search stalls
            let outs: Vec<(String, place::Outcome)> = std::thread::scope(|sc| -> anyhow::Result<Vec<_>> {
                let (ev, so, starts) = (&ev, &so, &starts);
                let pressure = opt("--pressure", 0.5);
                let handles: Vec<_> = starts
                    .iter()
                    .map(|(name, sb)| {
                        sc.spawn(move || -> anyhow::Result<Vec<(String, place::Outcome)>> {
                            let fb = if nforce == 0 {
                                sb.clone()
                            } else {
                                let (fb, _, fe) = place::force_phase(sb, ev, so, nforce, pressure, &mut |s| eprintln!("[{name}] {s}"))?;
                                eprintln!("[{name}] forces done: {}", fe.line());
                                fb
                            };
                            std::thread::scope(|sc2| {
                                let hs: Vec<_> = (0..nseeds)
                                    .map(|k| {
                                        let fb = &fb;
                                        sc2.spawn(move || -> anyhow::Result<(String, place::Outcome)> {
                                            let so_k = place::SearchOptions { seed: so.seed + k, fixed: so.fixed.clone(), fixed_lib: so.fixed_lib.clone(), ..*so };
                                            let tag = format!("{name} seed {}", so_k.seed);
                                            let o = place::search(fb, ev, &so_k, &mut |s| eprintln!("[{tag}] {s}"))?;
                                            Ok((tag, o))
                                        })
                                    })
                                    .collect();
                                hs.into_iter().map(|h| h.join().unwrap()).collect()
                            })
                        })
                    })
                    .collect();
                let mut all = Vec::new();
                for h in handles {
                    all.extend(h.join().unwrap()?);
                }
                Ok(all)
            })?;
            for (tag, o) in &outs {
                eprintln!("{tag}: {}", o.best.line());
            }
            let (best_tag, mut out) = outs.into_iter().min_by(|a, c| a.1.best.score.total_cmp(&c.1.best.score)).unwrap();
            eprintln!("winner: {best_tag}");
            {
                out.start = ev.eval(&b).unwrap();
            }
            eprintln!("search {:.0} s; start {}\n                best  {}", t0.elapsed().as_secs_f64(), out.start.line(), out.best.line());
            let changed: Vec<_> = out.board.footprints.iter().zip(&b.footprints)
                .filter(|(n, o)| n.pos != o.pos || n.orientation != o.orientation || n.side != o.side)
                .map(|(n, _)| json!({"ref": n.reference, "pos": n.pos, "orientation": n.orientation, "side": n.side}))
                .collect();
            std::fs::write(format!("{outdir}/placement.json"), serde_json::to_string_pretty(&json!({
                "moves": out.accepted, "footprints": changed,
                "start": out.start.line(), "best": out.best.line()}))?)?;
            // board with the new placement: replace pads and footprints in the original JSON
            let mut raw: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&args[2])?)?;
            for (i, p) in out.board.pads.iter().enumerate() {
                raw["pads"][i]["pos"] = json!(p.pos);
                raw["pads"][i]["shapes"] = json!(p.shapes);
                raw["pads"][i]["layers"] = json!(p.layers);
                raw["pads"][i]["orientation"] = json!(p.orientation);
            }
            for (i, f) in out.board.footprints.iter().enumerate() {
                raw["footprints"][i]["pos"] = json!(f.pos);
                raw["footprints"][i]["orientation"] = json!(f.orientation);
                raw["footprints"][i]["courtyard"] = json!(f.courtyard);
                raw["footprints"][i]["side"] = json!(f.side);
            }
            raw["tracks"] = json!([]);
            raw["vias"] = json!([]);
            std::fs::write(format!("{outdir}/board.json"), serde_json::to_string(&raw)?)?;
            let t0 = Instant::now();
            let (m, r) = ev.route(&out.board).ok_or_else(|| anyhow::anyhow!("the best placement does not route"))?;
            let search = t0.elapsed().as_secs_f64();
            let f = theory::Finished::new(&r, &b);
            let t0 = Instant::now();
            let alone = r.alone_lengths();
            let t = report::Times { mesh: 0.0, search, alone: t0.elapsed().as_secs_f64() };
            std::fs::write(format!("{outdir}/route.json"), serde_json::to_string(&report::route_json(&m, &r, &f, &alone, &t, report::run_json(site_step, &r.p)))?)?;
        }
        "flip" => {
            // check flipping against KiCad: rb flip board.json out.json REF...
            let mut nb = b.clone();
            for r in &args[4..] {
                let i = nb.footprints.iter().position(|f| &f.reference == r).ok_or_else(|| anyhow::anyhow!("no {r}"))?;
                place::flip_fp(&mut nb, i);
            }
            let mut raw: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&args[2])?)?;
            for (i, p) in nb.pads.iter().enumerate() {
                raw["pads"][i]["pos"] = json!(p.pos);
                raw["pads"][i]["shapes"] = json!(p.shapes);
                raw["pads"][i]["layers"] = json!(p.layers);
                raw["pads"][i]["orientation"] = json!(p.orientation);
            }
            for (i, f) in nb.footprints.iter().enumerate() {
                raw["footprints"][i]["orientation"] = json!(f.orientation);
                raw["footprints"][i]["courtyard"] = json!(f.courtyard);
                raw["footprints"][i]["side"] = json!(f.side);
            }
            std::fs::write(&args[3], serde_json::to_string(&raw)?)?;
        }
        "pourcheck" => {
            let t0 = Instant::now();
            let rep = rubberband::pour::check(&b, &rubberband::pour::Copper::from_board(&b));
            eprintln!("pour check {:.2} s, starved {}:", t0.elapsed().as_secs_f64(), rep.starved.len());
            for s in &rep.starved {
                println!("{} {}.{} spokes {}", s.layer, s.reference, s.num, s.spokes);
            }
        }
        "check" => {
            // legality of the original placement and trial moves to check rotation against KiCad
            let pc = rubberband::rules::pad_clearances(&b);
            let bad: Vec<_> = (0..b.footprints.len()).filter(|&i| !place::legal(&b, &[i], &pc))
                .map(|i| b.footprints[i].reference.clone()).collect();
            eprintln!("illegal in original placement: {bad:?}");
            let refs = ["VT1", "DA1", "C10"];
            let mut nb = b.clone();
            for (k, r) in refs.iter().enumerate() {
                let i = nb.footprints.iter().position(|f| f.reference == *r).unwrap();
                let f = nb.footprints[i].clone();
                place::set_fp(&mut nb, i, [f.pos[0] + 0.5 * k as f64, f.pos[1] - 0.3], f.orientation + 90.0 * (k + 1) as f64);
            }
            let fps: Vec<_> = refs.iter().map(|r| nb.footprints.iter().find(|f| f.reference == *r).unwrap())
                .map(|f| json!({"ref": f.reference, "pos": f.pos, "orientation": f.orientation})).collect();
            let pads: Vec<_> = nb.pads.iter().filter(|p| refs.contains(&p.reference.as_str()))
                .map(|p| json!({"ref": p.reference, "num": p.num, "pos": p.pos})).collect();
            std::fs::create_dir_all(&args[3])?;
            std::fs::write(format!("{}/placement.json", args[3]), serde_json::to_string(&json!({"footprints": fps}))?)?;
            std::fs::write(format!("{}/pads.json", args[3]), serde_json::to_string(&pads)?)?;
        }
        _ => anyhow::bail!(usage),
    }
    Ok(())
}

/// RB_DEBUG_PATHS=net,net and RB_DEBUG_PT=x,y: the path states of those nets near the point.
/// Clearance violations left in the built copper, said aloud: the copper is written as it is, and each of
/// them has to be fixed by hand (or the board routed again).
fn warn_places(m: &mesh::Mesh, f: &theory::Finished) {
    if !f.starved.is_empty() {
        eprintln!("WARNING: {} thermal relief(s) short of spokes:", f.starved.len());
        for s in &f.starved {
            eprintln!("  {}.{} on {}: {} spoke(s)", s.reference, s.num, s.layer, s.spokes);
        }
    }
    if f.places.is_empty() {
        return;
    }
    eprintln!("WARNING: {} clearance violation(s) left in the built copper:", f.places.len());
    let mut ps: Vec<_> = f.places.iter().collect();
    ps.sort_by(|a, b| (b.need - b.d).total_cmp(&(a.need - a.d)));
    let name = |n: Option<usize>| n.map_or("no net", |n| m.net_names[n].as_str());
    for p in ps {
        let other = if p.nets[1].is_some() || matches!(p.what, "track" | "via" | "pad") { format!("{} of {}", p.what, name(p.nets[1])) } else { p.what.to_string() };
        eprintln!("  {} at ({:.3}, {:.3}): {} to {other}, {:.3} mm where {:.3} is needed", m.layers[p.l], p.p[0], p.p[1], name(p.nets[0]), p.d, p.need);
    }
}

fn debug_paths(r: &router::Router) {
    let (Ok(ns), Ok(pt)) = (std::env::var("RB_DEBUG_PATHS"), std::env::var("RB_DEBUG_PT")) else { return };
    let m = &r.m;
    let q: Vec<f64> = pt.split(',').filter_map(|x| x.parse().ok()).collect();
    for n in ns.split(',') {
        let Some(net) = m.net_id(n) else { continue };
        for st in r.paths[net].iter().flatten() {
            let p = r.pos(st);
            if (p[0] - q[0]).hypot(p[1] - q[1]) < 0.3 {
                match *st {
                    router::S::E { l, e, key, t } => eprintln!("{n} l{l} E e{e} {:?} key {:.12} t{t} at {p:.4?}", m.edges[e as usize], f64::from_bits(key)),
                    router::S::V { l, v, .. } => eprintln!("{n} l{l} V v{v} at {p:.4?}"),
                }
            }
        }
    }
}
