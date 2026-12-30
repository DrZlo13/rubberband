// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Topological routing on a triangulation.
//!
//! A trace is a sequence of crossings of triangulation edges on a layer, from vertex to vertex
//! (pad centers, vias). On an edge only the order of traces matters (key in (0, 1) along the edge),
//! not the coordinate: geometry is computed later. Inside a triangle a trace is a chord between points
//! of its boundary; chords of different nets must not cross.
//!
//! Negotiation as in PathFinder: chord crossings and edge overuse are allowed with a penalty, nets with
//! conflicts are ripped up and rerouted with a grown penalty history. Phases: signals until
//! convergence; pour nets (those that have a zone) as traces through what is left, moves inside their own
//! zone are cheap; if conflicts remain, negotiation among only the nets involved in them.
//!
//! Router state is cheap to clone (the mesh is shared, `Arc`), so placement variants can be
//! evaluated in parallel.
//!
//! # Caches
//!
//! Each holds an answer worked out before and is right only while what it was worked out from is unchanged.
//! A change to a price, a rule or a test must keep that true: put what it newly reads into the cache's key, or
//! drop the cache where that changes. `RB_CHECK=1` (`rb_check`) works each kept answer out again where it is
//! taken and prints `check: stale …` where the two differ; one run of a board with it after such a change.
//!
//! - `Bufs::tris`, `Bufs::sites` (one search): a triangle's `tri_cuts` and a site's via price for the net
//!   searched. The state changes only by the wires the net lays between its connections; `commit_on` drops the
//!   triangles and works out anew the sites these change, and the next net starts empty.
//! - `Wave` (one net): the costs of the states the search of its connections has got to. A connection laid,
//!   `commit_on` drops those that cost more now. A price that newly reads the net's own wires must have the
//!   triangles or sites where it can change by one among those `commit_on` looks at; the check searches every
//!   connection from the start too.
//! - `Live` (per layer triangle, the router's, not copied): the cuts through it `tri_cuts` must read (it
//!   may hold more, not less): both ends with copper, and content, or room for an empty one not sure, or
//!   a history (`live_now`). Dropped (`stale`) for the triangles of a cut whose nets go from none to some,
//!   at whose ends a via comes or goes (`refresh_cuts_at_verts`), whose history goes from 0 to more, whose
//!   content `restore` puts back; all of it at `restore`, `replay` and a new cut set. A new reason for a
//!   cut to cost a chord goes into `live_now` and drops it where that reason can come.
//! - `cut_room` (per cut, with `cut_nets`/`cut_need`/`cut_free`): the first and the last net taking the
//!   cut's room (`via_penalty` prices a via of a net not in the cut from it, the room at the via's end new),
//!   and what a wire laid between them would take beyond its own width (`tri_cuts`);
//!   kept with the rest of the cut's content (`refresh_cut`, `Snapshot`; `index_drift` rebuilds it).
//! - `checked` (shared between copies): the cut test (`theory::check`) of the last two routings, by
//!   `Routed`: paths, crossings, chords, vias, stitching, to the bit. A test that reads anything else of
//!   the router (a price, a rule, the history) must put it into `Routed`.
//! - `alone` (shared between copies): each net `undo_detours` laid alone on the empty board (`empty_board`),
//!   by `empty_key`: that board's `Routed` and the via prices. `alone_lengths` lays them again from it. A
//!   price `route_net` reads that `empty_board` does not reset goes into `empty_key`.
//! - `fills` (`pour::Fills`, shared between copies, one board): pours filled before, by `Ctx::raw_key`
//!   (zone, layer, the wires and vias near the zone's outline, the pours above it), each with a number
//!   never given twice; clearance capsules by points and radius; the pours above others grown, by number,
//!   isolation and clearance; each zone outline's box, by zone. The board's zones, pads and outline are not
//!   in a key: a `Fills` serves the board its router was made for. What a check did not use is dropped
//!   after it (`Kept`). A pour that newly reads other copper or a rule puts it into `raw_key`.
//!
//! Built once from what does not change and not checked: `TriEntry` (with the cut set), `Clr` (the
//! rules), `Mesh::bare` and `Mesh::group_on` (the mesh), and in `theory` a sketch's `Along` and `pad_terms`.

use crate::fm::Portable;
use crate::board::{Board, Pt};
use crate::geom::*;
use crate::mesh::{Kind, Mesh};
use crate::rules::{Clr, It};
use std::cmp::Ordering;
use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::collections::BinaryHeap;
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, serde::Serialize, serde::Deserialize)]
pub enum S {
    /// at a vertex; `ready`: may leave along the layer (otherwise we just arrived along the layer)
    V { l: u8, v: u32, ready: bool },
    /// cross edge e with key `key` (f64 bits) and enter triangle t
    E { l: u8, e: u32, key: u64, t: u32 },
}

impl S {
    fn layer(&self) -> usize {
        match *self {
            S::V { l, .. } | S::E { l, .. } => l as usize,
        }
    }
}

/// The debug check (`RB_CHECK`): the paths and the derived indexes against ones rebuilt, and each cache's
/// answer against one worked out again (the module's "Caches"); what differs goes to stderr.
pub(crate) fn rb_check() -> bool {
    static F: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *F.get_or_init(|| std::env::var("RB_CHECK").is_ok())
}

/// Places for a new crossing on an edge with crossings at `ks` (0..1 along it): the middle of each gap.
fn gap_keys(mut ks: Vec<f64>, out: &mut Vec<f64>) {
    out.clear();
    ks.sort_by(f64::total_cmp);
    // one place taken twice (two pieces of one net through the same point) is one place: the midpoint
    // of a key with itself is that key, a foreign thread put there touches it and crosses unseen
    ks.dedup();
    let mut prev = 0.0;
    for k in ks {
        out.push((prev + k) / 2.0);
        prev = k;
    }
    out.push((prev + 1.0) / 2.0);
}

/// Room beside a key, to the next one or the end of its edge, under which the edge's keys are spread anew
/// (`Router::respace`). Every crossing put beside another halves it, and coordinates nearer than 1e-12 are one
/// point (`same`): wires crossing there cross unseen.
const KEY_ROOM: f64 = 1e-5;

/// The keys `ks` of an edge spread evenly over it, their order kept (equal ones stay equal), where two of them, or
/// one and an end, are nearer than `KEY_ROOM`: (old, new).
fn spread_keys(mut ks: Vec<f64>) -> Option<Vec<(f64, f64)>> {
    ks.sort_by(f64::total_cmp);
    ks.dedup();
    let near = |a: f64, b: f64| b - a < KEY_ROOM;
    if !(ks.first().is_some_and(|&k| near(0.0, k)) || ks.last().is_some_and(|&k| near(k, 1.0)) || ks.windows(2).any(|w| near(w[0], w[1]))) {
        return None;
    }
    let n = ks.len() as f64 + 1.0;
    Some(ks.into_iter().enumerate().map(|(i, k)| (k, (i + 1) as f64 / n)).collect())
}

fn key_f(k: u64) -> f64 {
    f64::from_bits(k)
}

/// `x.rem_euclid(3.0)`, without the division for the x boundary coordinates give (within a turn either way of
/// [0, 3)): there one addition or subtraction, exact (Sterbenz), is the same value.
fn rem3(x: f64) -> f64 {
    if (0.0..3.0).contains(&x) {
        x
    } else if -3.0 < x && x < 0.0 {
        x + 3.0
    } else if (3.0..6.0).contains(&x) {
        x - 3.0
    } else {
        x.rem_euclid(3.0)
    }
}

fn between(x: f64, a: f64, b: f64) -> bool {
    let d = rem3(b - a);
    let y = rem3(x - a);
    1e-12 < y && y < d - 1e-12
}

fn same(a: f64, b: f64) -> bool {
    (rem3(a - b + 1.5) - 1.5).abs() < 1e-12
}

pub fn chords_cross(p1: f64, p2: f64, q1: f64, q2: f64) -> bool {
    if same(p1, q1) || same(p1, q2) || same(p2, q1) || same(p2, q2) {
        return false;
    }
    between(q1, p1, p2) != between(q2, p1, p2)
}

/// Critical cut (Leiserson–Maley): a straight segment from a vertex of a layer to another, or to the point nearest
/// to it on a side of a pad or of the board edge, that touches no pads or other vertices. Everything traces must pass through it has to fit into its length minus
/// the end cores. Mesh edges are cuts too and are checked by `overflow`; here are the rest.
pub struct Cut {
    pub l: u8,
    pub u: u32,
    /// the vertex at its end; of a side, the nearer of its two
    pub v: u32,
    /// where it ends
    pub q: Pt,
    pub len: f64,
    /// corridor: (triangle, entry, exit) — segment coordinates on the triangle boundary
    pub steps: Vec<(u32, f64, f64)>,
    /// one widest trace fits even with the largest end cores — an empty cut cannot overflow
    pub empty_safe: bool,
}

/// The nets taking the room of a cut.
#[derive(Clone, Copy, PartialEq, Debug)]
struct Room {
    /// the first and the last of them
    ends: [u32; 2],
    /// what their widths take with a wire laid between two of them, at the dearest place, less what they take now
    /// (`widths`)
    spare: f64,
}

/// The room the wires across a cut take by their widths, `ws` at its one end and at its other, in order from the
/// first: laid from each end as the construction lays them, a wire's zone from an end holds the wires between it and
/// that end at their width there, and the wire itself narrows where either end allows; the most of this over the
/// wires. And the most over the places between them (before the first and after the last too) of a wire laid there,
/// without its own width.
pub(crate) fn widths<T: Copy + Default + PartialOrd + std::ops::Add<Output = T> + std::ops::Sub<Output = T>>(ws: &[(T, T)]) -> (T, T) {
    let more = |a: T, b: T| if a > b { a } else { b };
    // the wires before a place at their first width, those after it at their second
    let mut at = ws.iter().fold(T::default(), |s, w| s + w.1);
    let (mut most, mut split) = (T::default(), at);
    for &(a, b) in ws {
        let rest = at - b;
        most = more(most, rest + if a < b { a } else { b });
        at = rest + a;
        split = more(split, at);
    }
    (most, split)
}

/// A cut through a triangle that may cost a chord of a net there (`Router::tri_cuts`): where it enters and
/// leaves the triangle, its history and its overflow penalty to the chord crossing it, the ends where the
/// net's own copper may take the chord (no penalty then).
#[derive(PartialEq, Debug)]
struct TriCut {
    cin: f64,
    cout: f64,
    hist: f64,
    pen: f64,
    own: [Option<usize>; 2],
}

/// Scratch of a search: the gaps on an edge, the cuts of each triangle met (`Router::tri_cuts`, by
/// `Router::it`) and the price of a via at each site met (none where the net may not have one), each found
/// once: the state changes only by the net's own wires, and `Router::commit_on` drops what they change.
#[derive(Default)]
struct Bufs {
    gaps: Vec<f64>,
    tris: HashMap<usize, Vec<TriCut>>,
    sites: HashMap<usize, Option<f64>>,
}

/// A cut through a triangle: where it enters and leaves it, and what of its ends `tri_cuts` asks of the
/// state without reading the cut: its via sites (`NO_SITE` for an end that is none) and whether an end
/// is bare copper-less (`Mesh::bare`, fixed).
#[derive(Clone)]
struct TriEntry {
    ci: u32,
    sites: [u32; 2],
    bare: bool,
    cin: f64,
    cout: f64,
}

const NO_SITE: u32 = u32::MAX;

/// Per layer triangle (`it`), the places in its `CutSet::by_tri` of the cuts `tri_cuts` may price: both ends
/// with copper, and with content, room for an empty one not sure, or a history. A place that may come in
/// (a via at an end, content, a history) drops the list, one that goes leaves it (`tri_cuts` tests each
/// anyway). A copy starts with none.
#[derive(Default)]
struct Live(Vec<Option<Box<[u32]>>>);

impl Clone for Live {
    fn clone(&self) -> Live {
        Live::default()
    }
}

#[derive(Default)]
pub struct CutSet {
    pub cuts: Vec<Cut>,
    /// cuts through a layer triangle: by_tri[l * nt + t]
    by_tri: Vec<Vec<TriEntry>>,
    /// cuts with an end at a vertex (any layer): by_vert[v]
    by_vert: Vec<Vec<u32>>,
}

fn cr2(o: Pt, p: Pt, q: Pt) -> f64 {
    (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
}

/// Where a cut ends: at a vertex, or at a point of a mesh edge.
#[derive(Clone, Copy)]
enum CutEnd {
    V(usize),
    E(usize, Pt),
}

/// Corridor of the straight segment from u to its end through triangles, no longer than kmax. None: the segment
/// touches a vertex on the way, a pad (`blocked`) or leaves the board.
fn walk_cut(m: &Mesh, u: usize, end: CutEnd, kmax: usize, blocked: &dyn Fn(usize) -> bool, thru: &dyn Fn(usize) -> bool) -> Option<Vec<(u32, f64, f64)>> {
    let (v, side, pv) = match end {
        CutEnd::V(v) => (v, usize::MAX, m.xy[v]),
        CutEnd::E(e, q) => (usize::MAX, e, q),
    };
    let pu = m.xy[u];
    let len = dist(pu, pv);
    let eps = 1e-6 * len;
    // side of a vertex relative to line u→v (signed distance); the cut passes straight through a via site
    // on the line itself (traces do not go through an empty site — a shift to either side gives the
    // same contents; one occupied by a via is covered by the cuts up to it), as if slightly left; same for
    // a point that is empty on this layer forever (a pad vertex of another layer) — `thru`
    let side_v = |w: usize| {
        let s = cr2(pu, pv, m.xy[w]) / len;
        if s.abs() <= eps && thru(w) { 2.0 * eps } else { s }
    };
    // point on an edge; slightly offset: crossing keys are binary fractions (0.5, 0.25…), and a cut along
    // a diagonal of the site grid crosses an edge exactly in the middle — a chord ending at the same point
    // would be counted in neither of the two triangles (the net would pass through the cut)
    let bpar = |a: usize, b: usize| {
        let (sa, sb) = (side_v(a), side_v(b));
        (sa / (sa - sb) + 3.1e-7).min(1.0 - 1e-9)
    };
    let mut steps = Vec::new();
    // first triangle: ray u→v between the two other vertices
    let mut cur = None;
    for &t in &m.vert_tris[u] {
        let i = m.tris[t].iter().position(|&x| x == u).unwrap();
        let (a, b) = (m.tris[t][(i + 1) % 3], m.tris[t][(i + 2) % 3]);
        let (sa, sb) = (side_v(a), side_v(b));
        // counterclockwise triangle: a to the right of the ray (sa<0), b to the left (sb>0)
        if sa.abs() <= eps && dot2(pu, pv, m.xy[a]) > 0.0 || sb.abs() <= eps && dot2(pu, pv, m.xy[b]) > 0.0 {
            return None; // the ray runs along an edge — through a vertex
        }
        if sa < 0.0 && sb > 0.0 {
            if blocked(t) {
                return None;
            }
            let f = bpar(a, b);
            steps.push((t as u32, i as f64, ((i + 1) % 3) as f64 + f));
            if m.tri_edges[t][(i + 1) % 3] == side {
                return Some(steps);
            }
            cur = Some((t, m.tri_edges[t][(i + 1) % 3], f));
            break;
        }
    }
    let (mut t, mut e, mut f) = cur?;
    loop {
        if steps.len() >= kmax {
            return None;
        }
        let t2 = m.other_tri(e, t)?;
        if blocked(t2) {
            return None;
        }
        let j = m.tri_edges[t2].iter().position(|&x| x == e).unwrap();
        // in t2 the edge runs the opposite way
        let cin = j as f64 + (1.0 - f);
        let w = m.tris[t2][(j + 2) % 3];
        if w == v {
            steps.push((t2 as u32, cin, ((j + 2) % 3) as f64));
            return Some(steps);
        }
        let sw = side_v(w);
        if sw.abs() <= eps {
            return None;
        }
        let a = m.tris[t2][(j + 1) % 3];
        // exit through the edge whose ends are on opposite sides of the line
        let k = if (sw > 0.0) == (side_v(a) > 0.0) { (j + 2) % 3 } else { (j + 1) % 3 };
        let fk = bpar(m.tris[t2][k], m.tris[t2][(k + 1) % 3]);
        steps.push((t2 as u32, cin, k as f64 + fk));
        t = t2;
        e = m.tri_edges[t2][k];
        f = fk;
        if e == side {
            return Some(steps);
        }
    }
}

/// Cost of one unit of cut history, mm of path.
const HIST_UNIT: f64 = 1.0;
/// Cost of a mesh edge across the lane of a spoke another net's thermal pad would land in its pour, mm of path.
const LANE: f64 = 2.0;
/// Extra price of a differential pair net's path, per mm, where it does not run beside its partner (the two
/// crossing an edge with nothing between them): 1 doubles the length apart.
const APART: f64 = 1.0;
/// Longest cut negotiated, mm: between potential obstacles, and between two via sites (both must be
/// occupied for it to matter). A bound on cost alone: the oracle's test (`theory::check`) has none, and a
/// longer cut over its room (a wide bundle between the rows of a DIP) is routed again from there.
pub(crate) const CUT_R: f64 = 5.0;
/// Steps of a search before one back from its targets starts (`Back`): most searches end sooner.
const BACK_FROM: usize = 500;
/// `Back::cells`: the open states' box in this many cells a side.
const BACK_GRID: usize = 8;
/// Rounds of the cut-test oracle after negotiation.
const ORACLE_ROUNDS: usize = 3;
/// A negotiation ends when its state (failed nets, the conflicts, vias, length) has come back to what it was two
/// iterations before this many times in a row: two nets taking a place from each other in turn, which no
/// history on that place undoes (each has no way round while the other stays; on the full set such a swing
/// never ended better).
const SWING: usize = 10;
/// Rounds two nets may cross in before their crossing grows dearer (`Router::hist_x`).
const STUCK: f64 = 4.0;
/// Rounds of `hold`: the built copper checked and its places routed again.
const HOLD_ROUNDS: usize = 3;
/// `hold` raises the history of the edges of triangles with a corner this close to a place, mm.
const HOLD_R: f64 = 1.0;
/// `undo_detours` tries the nets longest beyond their way on the empty board, at most this many, longer by
/// more than `DETOUR_MIN` mm, with at most `DETOUR_LIFT` wires to lift.
const DETOURS: usize = 30;
const DETOUR_MIN: f64 = 1.0;
const DETOUR_LIFT: usize = 12;
/// `tidy_vias` routes a net again at the via price doubled up to this many times.
const TIDY_STEPS: u32 = 4;

fn dot2(o: Pt, p: Pt, q: Pt) -> f64 {
    (p[0] - o[0]) * (q[0] - o[0]) + (p[1] - o[1]) * (q[1] - o[1])
}

#[derive(Clone)]
pub struct Params {
    pub via_cost: f64,
    /// copper (mm) a via removed after routing may cost (`tidy_vias`)
    pub via_worth: f64,
    pub pour_discount: f64,
    pub pour_via_factor: f64,
    pub iters: usize,
    /// edge capacity margin, mm: traces need this much more room (for placement evaluation —
    /// the per-edge capacity model is optimistic near dense packages)
    pub cap_margin: f64,
    /// neck-down at pins narrower than the trace
    pub pin_neck: PinNeck,
    /// growth of the prices of a crossing and of an overflow per negotiation round
    pub growth: f64,
}

/// Neck-down at fine-pitch pins (our addition): off, down to the board's minimum track width, or below it.
/// The default is `RB_PIN_NECK` (`off`, `any`), else down to the minimum.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PinNeck {
    Off,
    Min,
    Any,
}

impl PinNeck {
    fn from_env() -> PinNeck {
        match std::env::var("RB_PIN_NECK").as_deref() {
            Ok("off") => PinNeck::Off,
            Ok("any") => PinNeck::Any,
            _ => PinNeck::Min,
        }
    }
}

/// A net's paths and the triangles of their chords (`Router::paths`, `Router::path_tris`).
type Laid = (Vec<Vec<S>>, Vec<Vec<Option<u32>>>);

/// A path found: its states, each with the triangle of the step on.
type Way = Vec<(S, Option<usize>)>;

/// The routing a cut test reads (`theory::check`): the paths and what they lay down, the vias.
#[derive(Clone)]
struct Routed {
    crossings: Vec<Vec<(f64, u32)>>,
    chords: Vec<Vec<(u32, f64, f64)>>,
    vias: Vec<Option<u32>>,
    paths: Vec<Vec<Vec<S>>>,
    path_tris: Vec<Vec<Vec<Option<u32>>>>,
    stitch: Vec<(usize, u32)>,
}

impl Routed {
    /// The same to the bit.
    fn same(&self, o: &Routed) -> bool {
        let f = |x: f64, y: f64| x.to_bits() == y.to_bits();
        let cr = |a: &Vec<(f64, u32)>, b: &Vec<(f64, u32)>| a.len() == b.len() && a.iter().zip(b).all(|(x, y)| f(x.0, y.0) && x.1 == y.1);
        let ch = |a: &Vec<(u32, f64, f64)>, b: &Vec<(u32, f64, f64)>| a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.0 == y.0 && f(x.1, y.1) && f(x.2, y.2));
        self.vias == o.vias
            && self.stitch == o.stitch
            && self.paths == o.paths
            && self.path_tris == o.path_tris
            && self.crossings.len() == o.crossings.len()
            && self.crossings.iter().zip(&o.crossings).all(|(a, b)| cr(a, b))
            && self.chords.len() == o.chords.len()
            && self.chords.iter().zip(&o.chords).all(|(a, b)| ch(a, b))
    }
}

/// Cut tests of routings tested before, the latest last (the phases after negotiation test a routing one
/// left again: `oracle`'s best, `drop_unsafe`, `undo_detours`, `tidy_vias`, `hold` begin where the one
/// before ended).
const CHECKED: usize = 2;

/// Routing state for returning to the best negotiation iteration
struct Snapshot {
    crossings: Vec<Vec<(f64, u32)>>,
    chords: Vec<Vec<(u32, f64, f64)>>,
    vias: Vec<Option<u32>>,
    paths: Vec<Vec<Vec<S>>>,
    path_tris: Vec<Vec<Vec<Option<u32>>>>,
    cut_need: Vec<f64>,
    cut_free: Vec<f64>,
    cut_nets: Vec<Vec<u32>>,
    cut_room: Vec<Option<Room>>,
    stitch: Vec<(usize, u32)>,
}

impl Default for Params {
    fn default() -> Self {
        Params { via_cost: 4.0, via_worth: 8.0, pour_discount: 0.2, pour_via_factor: 0.25, iters: 30, cap_margin: 0.0, pin_neck: PinNeck::from_env(), growth: 1.2 }
    }
}

/// See [`Router::chord_index`].
/// Band of a trace at a vertex in the geometry, mm: the arc is a polygon inside its circle, chords no closer
/// than EPS below it (also covers rounding to KiCad nm). Stacks count one band per trace, so a cut or an edge
/// with n traces needs n * EPS more — the same room in topology and geometry.
pub const EPS: f64 = 2.5e-4;

/// Starting prices of a crossing and of an overflow in negotiation.
const P_CROSS: f64 = 4.0;
/// `site_fit`: a via fits by every net's pads, by none's
const FIT_ANY: u32 = u32::MAX - 1;
const FIT_NONE: u32 = u32::MAX;
const P_OVER: f64 = 2.0;

pub type ChordIdx = HashMap<(usize, usize, usize), Vec<(usize, usize, f64, f64)>>;

#[derive(Clone)]
pub struct Router {
    pub m: Arc<Mesh>,
    pub p: Params,
    nl: usize,
    /// per layer and net (`l * nets + n`): a `disallow track` rule bars the net's wires from the layer (vias pass)
    no_wire: Vec<bool>,
    /// routing order: signals by size, then pour nets
    pub nets: Vec<usize>,
    pub pour: Vec<bool>,
    pub width: Vec<f64>,
    /// a differential pair net's partner (`crate::pairs`) and the gap the two keep
    pub(crate) partner: Vec<Option<usize>>,
    pub(crate) pair_gap: Vec<f64>,
    /// a net's via (its class's): diameter and drill; where it does not fit, the board's smallest (`via_dh`)
    pub via_d: Vec<f64>,
    pub(crate) via_h: Vec<f64>,
    /// the board's smallest via: diameter and drill
    via_min: (f64, f64),
    /// a net's kind of via: its class's size and clearance column (index into the rows of `site_fit`)
    via_kind: Vec<u32>,
    /// per via site and kind of via, for the kind's own size and the smallest: the nets whose pads it
    /// does not fit by (`FIT_ANY`: none, `FIT_NONE`: two or more, or the edge, or a keepout)
    site_fit: Arc<Vec<[u32; 2]>>,
    /// pairwise clearances from the board rules
    pub clr: Arc<Clr>,
    /// router net → column of the clearance tables
    pub(crate) cn: Vec<usize>,
    pub(crate) net_pads: Vec<Vec<usize>>,
    pour_tris: HashMap<(usize, usize), Arc<Vec<bool>>>,
    /// mesh edges (`ie`) across the lanes of spokes that land in their pour on the board without wires, with
    /// the nets of those pads: another net's wire there takes a spoke (`pour::lanes`)
    lanes: Arc<HashMap<usize, Vec<u32>>>,
    crossings: Vec<Vec<(f64, u32)>>,
    chords: Vec<Vec<(u32, f64, f64)>>,
    pub vias: Vec<Option<u32>>,
    /// via sites holding a via of a pour net on no wire, set by `hold`: a piece of its pour that only one item
    /// reaches (an island, KiCad drops its spokes) joined to the net's pour on another layer (rerouting first
    /// to join it cost castor-mainboard 15 vias and did not)
    stitch: Vec<(usize, u32)>,
    pub paths: Vec<Vec<Vec<S>>>,
    /// triangle of the chord between adjacent path states (None: a layer change)
    path_tris: Vec<Vec<Vec<Option<u32>>>>,
    /// nets whose paths were carried over from the parent routing (`warm`) — leave them in the first iteration
    warm_clean: HashSet<usize>,
    hist_t: Vec<f64>,
    /// how often two nets (the lower first) have crossed in this phase, wherever it was: past `STUCK` times the
    /// crossing grows dearer than one of a third net. The history of the triangles only moves it on along the wires,
    /// and the nets round the two, in no conflict, are never asked to yield
    hist_x: HashMap<(u32, u32), f64>,
    hist_e: Vec<f64>,
    p_cross: f64,
    p_over: f64,
    pour_via_cost: f64,
    /// the price of a via in the search (`via_cost`; `tidy_vias` raises it)
    via_price: f64,
    /// nets the last `run` failed to route
    pub failed: HashSet<usize>,
    /// nets no routing of the others lets through (`find_impossible`): failed from the start, never routed
    impossible: HashSet<usize>,
    /// the search passes no gap between fixed copper its wire alone does not fit (`find_impossible`)
    strict: bool,
    /// abort negotiation if the optimistic lower bound of the cost (no conflicts) is not better than
    /// this threshold — the candidate cannot win anyway (placement evaluation)
    pub abort_above: Option<f64>,
    /// negotiation was aborted by `abort_above`
    pub aborted: bool,
    /// neck-down: zones (courtyard ring, minimum width), zones of each vertex and net (where the net
    /// may be necked down)
    pub neck_zones: Vec<(Vec<Pt>, f64)>,
    vzone: Vec<Vec<u32>>,
    pub net_zones: Vec<Vec<u32>>,
    /// at a via site: nearby pads (mesh index, distance to the ring) and nearby sites
    site_pads: Arc<Vec<Vec<(u32, f32)>>>,
    site_nb: Arc<Vec<Vec<(u32, f32)>>>,
    /// critical cuts (shared between clones) and their current contents: nets in order from u to v
    /// (adjacent ones of the same net merged), required width and free length, the first and the last net
    /// of those that take room (`strip_own`)
    pub cutset: Arc<CutSet>,
    cut_nets: Vec<Vec<u32>>,
    cut_need: Vec<f64>,
    cut_free: Vec<f64>,
    cut_room: Vec<Option<Room>>,
    hist_c: Vec<f64>,
    live: Live,
    /// the nets `undo_detours` laid alone, with the empty board they were laid on (`empty_key`; shared between
    /// clones): `alone_lengths` lays them so again
    alone: Arc<std::sync::Mutex<Option<((Routed, [u64; 2]), HashMap<usize, Option<Laid>>)>>>,
    /// cut tests of routings tested before (`checked`, shared between clones)
    checked: Arc<std::sync::Mutex<Vec<(Routed, crate::theory::CutReport)>>>,
    /// the board's pours filled before (shared between clones): `pour::check` of copper that changed away from
    /// a pour fills it again, not the others
    pub(crate) fills: Arc<crate::pour::Fills>,
}

/// A route's topology as written to `route.json` (`Router::topology`, `Router::set_topology`).
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Topology {
    /// size of the mesh it lies on: the same board and mesh options give the same mesh
    pub vertices: usize,
    pub edges: usize,
    /// net name, its paths, the triangle of each chord of each path
    pub nets: Vec<(String, Vec<Vec<S>>, Vec<Vec<Option<u32>>>)>,
    pub failed: Vec<String>,
    /// stitching vias (`hold`): net name and via site
    #[serde(default)]
    pub stitch: Vec<(String, usize)>,
}

pub struct Conflicts {
    pub tris: Vec<(usize, usize)>,
    /// the nets that cross, two by two, the lower first
    pub crossing: HashSet<(u32, u32)>,
    pub edges: Vec<(usize, usize)>,
    pub cuts: Vec<usize>,
    pub nets: HashSet<usize>,
}

impl Conflicts {
    pub fn is_empty(&self) -> bool {
        self.tris.is_empty() && self.edges.is_empty() && self.cuts.is_empty()
    }
}

/// The least cost found to a state, the label it came from (`NO_LABEL`: a source) through which triangle, and the
/// labels that came from it: the first, and its neighbours in its own parent's list.
struct Label {
    s: S,
    g: f64,
    from: u32,
    t: Option<usize>,
    kids: u32,
    next: u32,
    prev: u32,
    live: bool,
}

const NO_LABEL: u32 = u32::MAX;

/// The search of a net's connections, one wave for all of them: a connection found, its wire laid, the wave goes on
/// from there, only what the wire changed worked out again (`Router::commit_on`). Begun anew for every pad, the search
/// of a net of 270 pads went over the same ground 17 times.
#[derive(Default)]
struct Wave {
    at: HashMap<S, u32>,
    labels: Vec<Label>,
    /// labels by the layer and the triangle of the step to them (maybe some that are no more)
    through: HashMap<(usize, usize), Vec<u32>>,
    heap: BinaryHeap<Item>,
    /// items with no way to a target left by the bound from the targets back: of use to later targets
    parked: Vec<Item>,
    /// the heap has bounds of before, lower than now: each is worked out again when its turn comes
    old: bool,
    buf: Bufs,
}

impl Wave {
    /// Empty again, its room kept (allocating it anew for every net is expensive, especially on Windows).
    fn clear(&mut self) {
        self.at.clear();
        self.labels.clear();
        self.through.clear();
        self.heap.clear();
        self.parked.clear();
        self.old = false;
        self.buf.tris.clear();
        self.buf.sites.clear();
    }

    fn get(&self, s: &S) -> Option<(u32, f64)> {
        self.at.get(s).map(|&k| (k, self.labels[k as usize].g))
    }

    fn unlink(&mut self, k: u32) {
        let Label { from, next, prev, .. } = self.labels[k as usize];
        if from == NO_LABEL {
            return;
        }
        if prev == NO_LABEL {
            self.labels[from as usize].kids = next;
        } else {
            self.labels[prev as usize].next = next;
        }
        if next != NO_LABEL {
            self.labels[next as usize].prev = prev;
        }
    }

    /// State `s` got to at cost `g` from label `from` through triangle `t`; what came from it stays.
    fn put(&mut self, s: S, g: f64, from: u32, t: Option<usize>) {
        let k = match self.at.get(&s) {
            Some(&k) => {
                self.unlink(k);
                k
            }
            None => {
                let k = self.labels.len() as u32;
                self.labels.push(Label { s, g, from, t: None, kids: NO_LABEL, next: NO_LABEL, prev: NO_LABEL, live: true });
                self.at.insert(s, k);
                k
            }
        };
        let next = if from == NO_LABEL { NO_LABEL } else { std::mem::replace(&mut self.labels[from as usize].kids, k) };
        if next != NO_LABEL {
            self.labels[next as usize].prev = k;
        }
        if let Some(t) = t.filter(|_| self.labels[k as usize].t != t) {
            self.through.entry((s.layer(), t)).or_default().push(k);
        }
        let x = &mut self.labels[k as usize];
        (x.g, x.from, x.t, x.next, x.prev) = (g, from, t, next, NO_LABEL);
    }

    fn source(&mut self, s: S) {
        self.put(s, 0.0, NO_LABEL, None);
        self.heap.push(Item { f: 0.0, g: 0.0, s });
    }

    /// Label `k` and all that came from it dropped; their states go to `out`.
    fn cut_off(&mut self, k: u32, out: &mut Vec<S>) {
        if !self.labels[k as usize].live {
            return;
        }
        self.unlink(k);
        let mut todo = vec![k];
        while let Some(k) = todo.pop() {
            let x = &mut self.labels[k as usize];
            x.live = false;
            self.at.remove(&x.s);
            out.push(x.s);
            let mut kid = x.kids;
            while kid != NO_LABEL {
                todo.push(kid);
                kid = self.labels[kid as usize].next;
            }
        }
    }
}

thread_local! {
    static WAVE: std::cell::RefCell<Wave> = std::cell::RefCell::default();
}

#[derive(PartialEq)]
struct Item {
    f: f64,
    g: f64,
    s: S,
}
impl Eq for Item {}
impl Ord for Item {
    fn cmp(&self, o: &Self) -> Ordering {
        o.f.total_cmp(&self.f)
    }
}
impl PartialOrd for Item {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

/// A search from the targets back (Dijkstra's, by `Router::before`), what is left to pay from a state on: the
/// straight line to a target knows of no price on the way, and a target every way to which crosses other nets
/// (a pin boxed in by its neighbours' wires) had the search go through all of the board cheaper than that
/// crossing first. From the target back the crossing is met in a few steps. The two go in turns, as many steps
/// each (`Router::route_on`): at worst about twice the steps of the search alone.
struct Back {
    /// state → (least cost from it to a target, whether final)
    d: HashMap<S, (f64, bool)>,
    heap: BinaryHeap<Item>,
    steps: usize,
    /// the states met and not final yet, by cells of a grid: the least cost of a cell's and the box of their
    /// points, cheapest first. A path from a state not final leaves the last such state on it for a final one,
    /// at that cost at least.
    cells: Vec<(f64, [f64; 4])>,
}

impl Back {
    fn new(targets: &[S]) -> Back {
        Back {
            d: targets.iter().map(|&s| (s, (0.0, false))).collect(),
            heap: targets.iter().map(|&s| Item { f: 0.0, g: 0.0, s }).collect(),
            steps: 0,
            cells: Vec::new(),
        }
    }

    /// No path from `s` at point `p` to a target costs less (infinite: there is none), a mm of it costing `hk`
    /// at least.
    fn bound(&self, s: &S, p: Pt, hk: f64) -> f64 {
        if let Some(&(c, true)) = self.d.get(s) {
            return c;
        }
        let mut b = f64::INFINITY;
        for (c, [x0, y0, x1, y1]) in &self.cells {
            if *c >= b {
                break;
            }
            let (dx, dy) = ((x0 - p[0]).max(p[0] - x1).max(0.0), (y0 - p[1]).max(p[1] - y1).max(0.0));
            b = b.min(c + hk * dx.phypot(dy));
        }
        b
    }
}

impl Router {
    pub fn new(m: Arc<Mesh>, b: &Board, p: Params) -> Router {
        let nn = m.net_names.len();
        let nl = m.layers.len();
        let mut net_pads = vec![Vec::new(); nn];
        // copper graphics are copper of their net, never a wire's end
        for pad in m.pads.iter().filter(|p| p.src == crate::mesh::KEEPOUT || !b.pads[p.src].graphic) {
            if let Some(n) = pad.net {
                net_pads[n].push(pad.id);
            }
        }
        let mut pour = vec![false; nn];
        for z in &b.zones {
            if let Some(n) = m.net_id(&z.net) {
                pour[n] = true;
            }
        }
        let mut clr = Clr::from_board(b);
        let cn: Vec<usize> = m.net_names.iter().map(|n| clr.net(n)).collect();
        let (mut width, mut via_d, mut via_h) = (vec![0.3; nn], vec![0.6; nn], vec![b.rules.min_drill; nn]);
        for (n, name) in m.net_names.iter().enumerate() {
            if let Some(c) = b.nets.get(name).and_then(|i| b.classes.get(&i.class)) {
                width[n] = c.track_width;
                via_d[n] = c.via_diameter;
                via_h[n] = c.via_drill;
            }
            if let Some(&w) = b.net_rules.width.get(name) {
                width[n] = w;
            }
        }
        let via_min = ((b.rules.min_via).max(b.rules.min_drill + 2.0 * b.rules.min_annular), b.rules.min_drill);
        // round the smallest via its hole may ask for more than any clearance (`via_hold`)
        clr.max_ww = clr.max_ww.max(b.rules.hole_clearance + (via_min.1 - via_min.0) / 2.0);
        let mut kinds: Vec<(u64, u64, usize)> = Vec::new();
        let via_kind: Vec<u32> = (0..nn)
            .map(|n| {
                let k = (via_d[n].to_bits(), via_h[n].to_bits(), cn[n]);
                (kinds.iter().position(|&x| x == k).unwrap_or_else(|| {
                    kinds.push(k);
                    kinds.len() - 1
                })) as u32
            })
            .collect();
        let mut no_wire = vec![false; nl * nn];
        for (l, name) in m.layers.iter().enumerate() {
            for n in b.net_rules.no_track.get(name).into_iter().flatten().filter_map(|x| m.net_id(x)) {
                no_wire[l * nn + n] = true;
            }
        }
        // neck-down by width rules: footprint courtyards matching a pattern (KiCad's `intersectsCourtyard`: a
        // track of the rule's nets in the courtyard, whether or not it has a pad of that footprint)
        let mut neck_zones: Vec<(Vec<Pt>, f64)> = Vec::new();
        let mut net_zones: Vec<Vec<u32>> = vec![Vec::new(); nn];
        for rule in &b.width_rules {
            let nets: Vec<usize> = (0..nn).filter(|&n| rule.min < width[n] && rule.nets.as_ref().is_none_or(|v| v.iter().any(|x| *x == m.net_names[n]))).collect();
            for fp in b.footprints.iter().filter(|f| glob(&rule.courtyard, &f.reference)) {
                for poly in &fp.courtyard {
                    let z = neck_zones.len() as u32;
                    neck_zones.push((poly[0].clone(), rule.min));
                    for &n in &nets {
                        net_zones[n].push(z);
                    }
                }
            }
        }
        // neck-down at pins narrower than the trace (our addition, `Params::pin_neck`): a trace wider
        // than its pad cannot leave a fine-pitch pin within clearance; around such a pad the trace narrows to the
        // pad's narrow side less a margin each side (KiCad-style neck-down without a rule on the board): the
        // neighbours' outlines stick out past their simplified rings by their sag (rounded corners) and the band
        // takes EPS, so a trace as wide as the pin would fit with no slack and miss its clearance by microns
        // `PinNeck::Any` goes below the board's minimum track width too: it breaks that rule, to be asked for
        // explicitly (what Freerouting does on fine pitch)
        if p.pin_neck != PinNeck::Off {
            let floor = if p.pin_neck == PinNeck::Any { 0.0 } else { b.rules.min_track };
            for pad in &m.pads {
                let Some(n) = pad.net else { continue };
                let e = width[n];
                let (x0, y0, x1, y1) = (pad.bbox[0] - e, pad.bbox[1] - e, pad.bbox[2] + e, pad.bbox[3] + e);
                // the largest sag of the pads the trace passes between (its own and those by it)
                let sag = m.pads.iter().filter(|q| q.bbox[0] < x1 + q.clearance && q.bbox[2] > x0 - q.clearance && q.bbox[1] < y1 + q.clearance && q.bbox[3] > y0 - q.clearance).map(|q| q.sag).fold(pad.sag, f64::max);
                // the trace ends at the pad's center: as wide at most as that end keeps its clearance from the
                // foreign pads beside it (a pin closer to a neighbour than its clearance and half the trace)
                let c = m.xy[pad.center];
                let room = m
                    .pads
                    .iter()
                    .filter(|q| q.net != pad.net && q.layers & pad.layers != 0 && q.bbox[0] < c[0] + e + q.clearance && q.bbox[2] > c[0] - e - q.clearance && q.bbox[1] < c[1] + e + q.clearance && q.bbox[3] > c[1] - e - q.clearance)
                    .map(|q| {
                        let cl = (0..nl).filter(|l| pad.layers & q.layers & 1 << l != 0).map(|l| clr.pad(l, q.src, It::Track, cn[n])).fold(0.0, f64::max);
                        2.0 * (q.out_dist(c) - cl - EPS)
                    })
                    .fold(f64::INFINITY, f64::min);
                // and it leaves the pin beside the traces of the pins by it, as near as their centers: what their clearance
                // leaves of that distance is the two traces' halves, shared evenly or, where the other needs less, the rest
                let beside = m
                    .pads
                    .iter()
                    .filter(|q| q.net != pad.net && q.layers & pad.layers != 0)
                    .filter_map(|q| {
                        let o = q.net.filter(|&o| net_pads[o].len() >= 2)?;
                        let cl = (0..nl).filter(|l| pad.layers & q.layers & 1 << l != 0).map(|l| clr.ww(l, (It::Track, cn[n]), (It::Track, cn[o]))).fold(0.0, f64::max);
                        let half = dist(c, m.xy[q.center]) - cl - 2.0 * EPS;
                        Some(half.max(2.0 * half - width[o]))
                    })
                    .fold(f64::INFINITY, f64::min);
                let narrow = ((pad.bbox[2] - pad.bbox[0]).min(pad.bbox[3] - pad.bbox[1]) - 2.0 * (sag + EPS)).min(room).min(beside).max(floor);
                if narrow >= width[n] - 1e-9 {
                    continue;
                }
                let z = neck_zones.len() as u32;
                neck_zones.push((vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]], narrow));
                net_zones[n].push(z);
            }
        }
        let vzone: Vec<Vec<u32>> = m
            .xy
            .iter()
            .map(|&p| (0..neck_zones.len() as u32).filter(|&z| crate::geom::in_ring(p, &neck_zones[z as usize].0)).collect())
            .collect();
        let size = |n: usize| {
            let pts: Vec<Pt> = net_pads[n].iter().map(|&p| m.xy[m.pads[p].center]).collect();
            let b = bbox(&pts);
            (b[2] - b[0]) + (b[3] - b[1])
        };
        let routable: Vec<usize> = (0..nn)
            .filter(|&n| net_pads[n].len() >= 2)
            .collect();
        let mut sig: Vec<usize> = routable.iter().copied().filter(|&n| !pour[n]).collect();
        let mut pr: Vec<usize> = routable.iter().copied().filter(|&n| pour[n]).collect();
        sig.sort_by(|&a, &b| size(a).total_cmp(&size(b)));
        pr.sort_by(|&a, &b| size(a).total_cmp(&size(b)));
        let nets = [sig, pr].concat();

        // triangles inside the zone of their own net
        let cent: Vec<Pt> = (0..m.tris.len()).map(|t| m.tri_centroid(t)).collect();
        let mut pour_tris: HashMap<(usize, usize), Vec<bool>> = HashMap::default();
        for z in &b.zones {
            let Some(n) = m.net_id(&z.net) else { continue };
            for poly in &z.poly {
                let inside: Vec<bool> = cent.iter().map(|&c| in_poly(c, poly)).collect();
                for ln in &z.layers {
                    if let Some(l) = m.layers.iter().position(|x| x == ln) {
                        let v = pour_tris.entry((n, l)).or_insert_with(|| vec![false; cent.len()]);
                        for (a, &b) in v.iter_mut().zip(&inside) {
                            *a |= b;
                        }
                    }
                }
            }
        }
        let ne = m.edges.len();
        let nt = m.tris.len();
        let nv = m.xy.len();
        let mut lanes: HashMap<usize, Vec<u32>> = HashMap::default();
        if !b.zones.is_empty() {
            for ln in crate::pour::lanes(b) {
                let (Some(l), Some(n)) = (m.layers.iter().position(|x| *x == b.layers[ln.layer].name), m.net_id(&ln.net)) else { continue };
                let [a, q] = ln.axis;
                // edges near enough to cross it: from the vertices round it (the mesh is fine by the pads)
                let reach = ln.half + 2.0;
                let mut es: Vec<usize> = m
                    .verts_near(a[0].min(q[0]) - reach, a[1].min(q[1]) - reach, a[0].max(q[0]) + reach, a[1].max(q[1]) + reach)
                    .into_iter()
                    .flat_map(|v| m.vert_tris[v].iter().flat_map(|&t| m.tri_edges[t]))
                    .collect();
                es.sort_unstable();
                es.dedup();
                for e in es {
                    let [u, v] = m.edges[e];
                    if seg_seg_dist(a, q, m.xy[u], m.xy[v]) < ln.half {
                        let ns = lanes.entry(l * ne + e).or_default();
                        if !ns.contains(&(n as u32)) {
                            ns.push(n as u32);
                        }
                    }
                }
            }
        }
        // differential pairs: the gap between the two (no less than their clearance)
        let (mut partner, mut pair_gap) = (vec![None; nn], vec![0.0; nn]);
        for pr in crate::pairs::pairs(b) {
            if let (Some(a), Some(c)) = (m.net_id(&pr.p), m.net_id(&pr.n)) {
                (partner[a], partner[c]) = (Some(c), Some(a));
                (pair_gap[a], pair_gap[c]) = (pr.gap, pr.gap);
            }
        }
        let pour_via_cost = p.via_cost * p.pour_via_factor;
        let via_price = p.via_cost;
        let mut r = Router {
            p,
            nl,
            no_wire,
            nets,
            pour,
            width,
            partner,
            pair_gap,
            via_d,
            via_h,
            clr: Arc::new(clr),
            cn,
            net_pads,
            pour_tris: pour_tris.into_iter().map(|(k, v)| (k, Arc::new(v))).collect(),
            lanes: Arc::new(lanes),
            crossings: vec![Vec::new(); nl * ne],
            chords: vec![Vec::new(); nl * nt],
            vias: vec![None; nv],
            stitch: Vec::new(),
            paths: vec![Vec::new(); nn],
            path_tris: vec![Vec::new(); nn],
            warm_clean: HashSet::default(),
            hist_t: vec![0.0; nl * nt],
            hist_x: HashMap::default(),
            hist_e: vec![0.0; nl * ne],
            p_cross: P_CROSS,
            p_over: P_OVER,
            pour_via_cost,
            via_price,
            failed: HashSet::default(),
            impossible: HashSet::default(),
            strict: false,
            abort_above: None,
            aborted: false,
            neck_zones,
            vzone,
            net_zones,
            site_pads: Arc::default(),
            site_nb: Arc::default(),
            via_min,
            via_kind,
            site_fit: Arc::default(),
            m,
            cutset: Arc::new(CutSet::default()),
            cut_nets: Vec::new(),
            cut_need: Vec::new(),
            cut_free: Vec::new(),
            cut_room: Vec::new(),
            hist_c: Vec::new(),
            live: Live::default(),
            alone: Arc::default(),
            checked: Arc::default(),
            fills: Arc::default(),
        };
        r.build_cuts();
        r.build_site_near();
        r
    }

    /// Critical cuts between potential obstacles of each layer, no longer than CUT_R (5 mm);
    /// cuts pass straight through empty points on the line. Cut uv is not needed if cuts uw and wv cover it, via a vertex w
    /// of its corridor: everything crossing uv crosses uw or wv, and the stack of uv equals their sum plus
    /// one clearance — so with |uw| + |wv| − 2·core(w) + CLR ≤ |uv|, safety of uw and wv implies
    /// safety of uv. The core of w is the smallest for any trace (`core_min`: for a pad with a net and a via
    /// site it is 0 — traces may end there, and the inequality through w does not hold for them).
    /// Via site neighbourhood: pads and sites closer than SITE_REACH (for via clearance checks).
    fn build_site_near(&mut self) {
        const SITE_REACH: f64 = 2.0;
        let m = self.m.clone();
        let nv = m.xy.len();
        let cell = SITE_REACH;
        let key = |p: Pt| ((p[0] / cell).floor() as i64, (p[1] / cell).floor() as i64);
        let mut sites: HashMap<(i64, i64), Vec<usize>> = HashMap::default();
        for v in 0..nv {
            if m.kind[v] == Kind::Site {
                sites.entry(key(m.xy[v])).or_default().push(v);
            }
        }
        let mut pads: HashMap<(i64, i64), Vec<usize>> = HashMap::default();
        for (i, p) in m.pads.iter().enumerate() {
            let (a, b) = (key([p.bbox[0] - SITE_REACH, p.bbox[1] - SITE_REACH]), key([p.bbox[2] + SITE_REACH, p.bbox[3] + SITE_REACH]));
            for x in a.0..=b.0 {
                for y in a.1..=b.1 {
                    pads.entry((x, y)).or_default().push(i);
                }
            }
        }
        let mut site_pads = vec![Vec::new(); nv];
        let mut site_nb = vec![Vec::new(); nv];
        for v in 0..nv {
            if m.kind[v] != Kind::Site {
                continue;
            }
            let c = m.xy[v];
            let k = key(c);
            for &i in pads.get(&k).into_iter().flatten() {
                // inside the pad less than nothing: how deep
                let d = crate::geom::ring_dist(c, &m.pads[i].ring) * if in_ring(c, &m.pads[i].ring) { -1.0 } else { 1.0 };
                if d < SITE_REACH {
                    site_pads[v].push((i as u32, d as f32));
                }
            }
            for x in k.0 - 1..=k.0 + 1 {
                for y in k.1 - 1..=k.1 + 1 {
                    for &w in sites.get(&(x, y)).into_iter().flatten() {
                        let d = dist(c, m.xy[w]);
                        if w != v && d < SITE_REACH {
                            site_nb[v].push((w as u32, d as f32));
                        }
                    }
                }
            }
        }
        self.site_pads = Arc::new(site_pads);
        self.site_nb = Arc::new(site_nb);
        // which size of each kind of via fits each site, by whose pads
        let nk = self.via_kind.iter().max().map_or(0, |&k| k as usize + 1);
        let mut kinds = vec![usize::MAX; nk];
        for (n, &k) in self.via_kind.iter().enumerate() {
            if kinds[k as usize] == usize::MAX {
                kinds[k as usize] = n;
            }
        }
        let mut fit = vec![[FIT_NONE; 2]; nv * nk];
        for v in (0..nv).filter(|&v| m.kind[v] == Kind::Site) {
            for (k, &n) in kinds.iter().enumerate() {
                for (j, (d, h)) in [(self.via_d[n], self.via_h[n]), self.via_min].into_iter().enumerate() {
                    let (r, hole) = (d / 2.0, h / 2.0 + m.walls.hole_clearance);
                    if r > m.site_room[v] + 1e-9 {
                        continue;
                    }
                    let mut by = FIT_ANY;
                    for &(i, dd) in &self.site_pads[v] {
                        let p = &m.pads[i as usize];
                        // the hole off the pad, or the whole via in it
                        if p.src != crate::mesh::KEEPOUT && (dd as f64) < h / 2.0 + p.sag + crate::mesh::PAD_HOLE - 1e-6 && dd as f64 > 1e-6 - r {
                            by = FIT_NONE;
                        }
                        if self.pad_bars(v, i as usize, dd as f64, r, hole, self.cn[n]) {
                            by = match (by, p.net) {
                                (FIT_ANY, Some(pn)) if p.src != crate::mesh::KEEPOUT => pn as u32,
                                (b, Some(pn)) if b == pn as u32 => b,
                                _ => FIT_NONE,
                            };
                        }
                    }
                    fit[v * nk + k][j] = by;
                }
            }
        }
        self.site_fit = Arc::new(fit);
    }

    /// Does pad i (at distance d from site v) bar a via there of copper radius r, hole plus hole clearance
    /// `hole`, clearance column c: its copper on any layer, or the end of its own net's wire at its centre (on
    /// a pad narrower than that wire the end sticks out).
    fn pad_bars(&self, v: usize, i: usize, d: f64, r: f64, hole: f64, c: usize) -> bool {
        let p = &self.m.pads[i];
        if p.src != crate::mesh::KEEPOUT && d < hole + p.sag - 1e-6 {
            return true;
        }
        (0..self.nl).filter(|&l| p.on(l)).any(|l| {
            d < r + p.sag + self.clr.pad(l, p.src, It::Via, c) - 1e-6
                || p.net.is_some_and(|pn| dist(self.m.xy[v], self.m.xy[p.center]) < self.w_at(pn, p.center) / 2.0 + hole.max(r + self.clr.ww(l, (It::Track, self.cn[pn]), (It::Via, c))) - 1e-6)
        })
    }

    /// The via of net n at site v: diameter and drill, its class's where that fits by the pads, the board edge
    /// and the areas barring vias, else the board's smallest; None where neither does.
    pub fn via_dh(&self, v: usize, n: usize) -> Option<(f64, f64)> {
        let nk = self.site_fit.len() / self.m.xy.len().max(1);
        let ok = |b: u32| b == FIT_ANY || b == n as u32;
        let f = self.site_fit.get(v * nk + self.via_kind[n] as usize)?;
        if ok(f[0]) {
            Some((self.via_d[n], self.via_h[n]))
        } else if ok(f[1]) {
            Some(self.via_min)
        } else {
            None
        }
    }

    /// Diameter and drill of the via of net n at site v (`via_dh`; a via is placed only where one fits).
    pub fn via_size(&self, v: usize, n: usize) -> (f64, f64) {
        self.via_dh(v, n).unwrap_or((self.via_d[n], self.via_h[n]))
    }

    /// Its diameter alone.
    pub fn via_dia(&self, v: usize, n: usize) -> f64 {
        self.via_size(v, n).0
    }

    /// How far from the centre of the via of net n at site v other nets' copper stays that has clearance c to a via of
    /// this net: off its copper by c, and off its hole by the board's hole clearance (the clearance tables know the
    /// hole of the class's via, the smallest one has a thinner ring round its own).
    pub(crate) fn via_hold(&self, v: usize, n: usize, c: f64) -> f64 {
        let (d, h) = self.via_size(v, n);
        (d / 2.0 + c).max(h / 2.0 + self.m.walls.hole_clearance)
    }

    /// Can a via of net `net` be placed at site v: within the room the board edge and the areas barring vias
    /// leave there (`Mesh::site_room`), no closer than the rule clearance to foreign pads (on all their
    /// layers), to the ends of their wires (on a pad narrower than its wire the end at its centre sticks out),
    /// and to vias of foreign nets at neighbouring sites; its hole no closer than the hole clearance to their
    /// copper, nor their holes to its.
    fn site_ok(&self, v: usize, net: usize) -> bool {
        let Some((_, h)) = self.via_dh(v, net) else { return false };
        // copper at the via: the via circle or the end of the connecting trace, whichever is wider
        let cu = |n: usize, w: usize| (self.via_dia(w, n) / 2.0).max(self.w_at(n, w) / 2.0);
        let r = cu(net, v);
        if r > self.m.site_room[v] + 1e-9 {
            return false;
        }
        let hole = h / 2.0 + self.m.walls.hole_clearance;
        for &(i, d) in &self.site_pads[v] {
            if self.m.pads[i as usize].net != Some(net) && self.pad_bars(v, i as usize, d as f64, r, hole, self.cn[net]) {
                return false;
            }
        }
        // a foreign trace circling the site (its spoke crossings span more than half a turn):
        // a via inside its loop would turn it into a hairpin around the via
        if self.wrapped_by_other(v, net) {
            return false;
        }
        for &(w, d) in &self.site_nb[v] {
            if let Some(n) = self.vias[w as usize] {
                let n = n as usize;
                let other = cu(n, w as usize);
                let oh = self.via_size(w as usize, n).1;
                let need = (r + other + self.clr.ww(0, (It::Via, self.cn[net]), (It::Via, self.cn[n]))).max(hole + other).max(oh / 2.0 + self.m.walls.hole_clearance + r);
                if n != net && (d as f64) < need - 1e-6 {
                    return false;
                }
            }
        }
        true
    }

    /// Does a foreign net circle site v: the angle its path turns around v — from the point
    /// before the star of v through the spoke crossings to the point after — exceeds π (on some layer).
    /// A via inside a foreign loop is a hairpin around an obstacle.
    fn wrapped_by_other(&self, v: usize, net: usize) -> bool {
        let m = &self.m;
        let c = m.xy[v];
        let ang = |p: Pt| (p[1] - c[1]).patan2(p[0] - c[0]);
        let mut nets: Vec<u32> = Vec::new();
        for &t in &m.vert_tris[v] {
            for &e in &m.tri_edges[t] {
                if m.edges[e].contains(&v) {
                    for l in 0..self.nl {
                        for &(_, n) in &self.crossings[self.ie(l, e)] {
                            if n as usize != net {
                                nets.push(n);
                            }
                        }
                    }
                }
            }
        }
        nets.sort_unstable();
        nets.dedup();
        let pi = std::f64::consts::PI;
        for n in nets {
            for st in &self.paths[n as usize] {
                let inc = |s: &S| matches!(*s, S::E { e, .. } if m.edges[e as usize].contains(&v));
                let mut k = 1;
                while k + 1 < st.len() {
                    if !inc(&st[k]) {
                        k += 1;
                        continue;
                    }
                    let mut j = k;
                    while j + 1 < st.len() && inc(&st[j + 1]) && st[j + 1].layer() == st[k].layer() {
                        j += 1;
                    }
                    // turn: sum of angle increments over the points before, on the spokes, after
                    let mut pts: Vec<Pt> = vec![self.pos(&st[k - 1])];
                    pts.extend(st[k..=j].iter().map(|s| self.pos(s)));
                    pts.push(self.pos(&st[j + 1]));
                    let mut tot = 0.0;
                    for w in pts.windows(2) {
                        let mut d = ang(w[1]) - ang(w[0]);
                        while d > pi {
                            d -= 2.0 * pi;
                        }
                        while d < -pi {
                            d += 2.0 * pi;
                        }
                        tot += d;
                    }
                    if tot.abs() > pi {
                        return true;
                    }
                    k = j + 1;
                }
            }
        }
        false
    }

    fn build_cuts(&mut self) {
        use rayon::prelude::*;
        let site_pair = CUT_R;
        let m = self.m.clone();
        let (nl, nt, nv) = (self.nl, m.tris.len(), m.xy.len());
        let this = &*self;
        let maxw = self.width.iter().copied().fold(0.0, f64::max);
        // cuts by distance (CUT_R) between potential obstacles — not by the number of triangles: through
        // a grid of empty sites a cut is longer than any number of steps
        let rcut = CUT_R;
        let mut grid: HashMap<(i64, i64), Vec<usize>> = HashMap::default();
        for v in 0..nv {
            if m.kind[v] != Kind::Center {
                let p = m.xy[v];
                grid.entry(((p[0] / rcut).floor() as i64, (p[1] / rcut).floor() as i64)).or_default().push(v);
            }
        }
        let grid = &grid;
        // the sides of the copper and the board edge (copper or no board on one side of the mesh edge alone), by
        // layer and every cell a vertex no farther than CUT_R from them can be in
        let side_grid: Vec<HashMap<(i64, i64), Vec<usize>>> = (0..nl)
            .map(|l| {
                let mut g: HashMap<(i64, i64), Vec<usize>> = HashMap::default();
                let shut = |t: Option<usize>| t.is_none_or(|t| this.in_copper_tri(t, l));
                for (e, ts) in m.edge_tris.iter().enumerate().filter(|(_, ts)| shut(ts[0]) != shut(ts[1])) {
                    let [a, b] = m.edges[e].map(|v| m.xy[v]);
                    debug_assert!(ts.iter().any(|t| t.is_some()));
                    let c = |x: f64| (x / rcut).floor() as i64;
                    for x in c(a[0].min(b[0]) - rcut)..=c(a[0].max(b[0]) + rcut) {
                        for y in c(a[1].min(b[1]) - rcut)..=c(a[1].max(b[1]) + rcut) {
                            g.entry((x, y)).or_default().push(e);
                        }
                    }
                }
                g
            })
            .collect();
        let side_grid = &side_grid;
        let lists: Vec<Vec<Cut>> = (0..nl * nv)
            .into_par_iter()
            .map(|i| {
                let (l, u) = (i / nv, i % nv);
                let blocked = |t: usize| this.in_copper_tri(t, l);
                let mut near: Vec<usize> = Vec::new();
                for &t in &m.vert_tris[u] {
                    near.extend(m.tris[t]);
                }
                if m.kind[u] == Kind::Center {
                    return Vec::new();
                }
                let mut out = Vec::new();
                let pu = m.xy[u];
                let key = |p: Pt| ((p[0] / rcut).floor() as i64, (p[1] / rcut).floor() as i64);
                let k = key(pu);
                let mut cand: Vec<usize> = Vec::new();
                for x in k.0 - 1..=k.0 + 1 {
                    for y in k.1 - 1..=k.1 + 1 {
                        for &v in grid.get(&(x, y)).into_iter().flatten() {
                            if v > u && !near.contains(&v) && dist(pu, m.xy[v]) <= rcut {
                                cand.push(v);
                            }
                        }
                    }
                }
                cand.sort_unstable();
                // an end that never becomes an obstacle on this layer (a pad vertex of
                // another layer) is not needed by the cut; two via sites — only when close
                let never = |w: usize| m.kind[w] == Kind::Pad && m.bare(w, l);
                if never(u) {
                    return Vec::new();
                }
                let thru = |w: usize| m.kind[w] == Kind::Site || never(w) || m.kind[w] == Kind::Center && !m.pads[m.owner[w].unwrap()].on(l);
                for v in cand {
                    if never(v) || m.kind[u] == Kind::Site && m.kind[v] == Kind::Site && dist(pu, m.xy[v]) > site_pair {
                        continue;
                    }
                    let Some(steps) = walk_cut(&m, u, CutEnd::V(v), 10_000, &blocked, &thru) else { continue };
                    let len = dist(pu, m.xy[v]);
                    let covered = steps.iter().flat_map(|s| m.tris[s.0 as usize]).any(|w| {
                        w != u && w != v && dist(pu, m.xy[w]) + dist(m.xy[w], m.xy[v]) - 2.0 * this.core_min(w, l) + this.clr.max_ww <= len + 1e-9
                    });
                    if !covered {
                        let empty_safe = len - this.core_max(u, l) - this.core_max(v, l) > maxw;
                        out.push(Cut { l: l as u8, u: u as u32, v: v as u32, q: m.xy[v], len, steps, empty_safe });
                    }
                }
                // the sides nearer than both their ends: u can lie in the triangle over the side too
                let own = |w: usize| m.kind[u] == m.kind[w] && match m.kind[u] {
                    Kind::Pad => m.group_on(u, l) == m.group_on(w, l),
                    Kind::Outline => m.edge_ring[u] == m.edge_ring[w],
                    _ => false,
                };
                for &e in side_grid[l].get(&k).into_iter().flatten() {
                    let [a, b] = m.edges[e];
                    let q = crate::theory::closest_on_seg(pu, m.xy[a], m.xy[b]);
                    let len = dist(pu, q);
                    let v = if dist(q, m.xy[a]) <= dist(q, m.xy[b]) { a } else { b };
                    if len > rcut || dist(pu, m.xy[v]) - len < 1e-6 || own(v) {
                        continue;
                    }
                    let Some(steps) = walk_cut(&m, u, CutEnd::E(e, q), 10_000, &blocked, &thru) else { continue };
                    let covered = steps.iter().flat_map(|s| m.tris[s.0 as usize]).any(|w| {
                        w != u && w != a && w != b && dist(pu, m.xy[w]) + dist(m.xy[w], q) - 2.0 * this.core_min(w, l) + this.clr.max_ww <= len + 1e-9
                    });
                    if !covered {
                        let empty_safe = len - this.core_max(u, l) - this.core_max(v, l) > maxw;
                        out.push(Cut { l: l as u8, u: u as u32, v: v as u32, q, len, steps, empty_safe });
                    }
                }
                out
            })
            .collect();
        let cuts: Vec<Cut> = lists.into_iter().flatten().collect();
        let mut by_tri = vec![Vec::new(); nl * nt];
        for (ci, c) in cuts.iter().enumerate() {
            for s in &c.steps {
                let &(_, cin, cout) = c.steps.iter().find(|x| x.0 == s.0).unwrap();
                let l = c.l as usize;
                let site = |v: u32| if self.m.kind[v as usize] == Kind::Site { v } else { NO_SITE };
                let bare = |v: u32| self.m.kind[v as usize] != Kind::Site && self.m.bare(v as usize, l);
                by_tri[l * nt + s.0 as usize].push(TriEntry { ci: ci as u32, sites: [site(c.u), site(c.v)], bare: bare(c.u) || bare(c.v), cin, cout });
            }
        }
        let n = cuts.len();
        if std::env::var("RB_DEBUG_CUTS").is_ok() {
            eprintln!("cuts: {n} (r {rcut} mm)");
        }
        let mut by_vert = vec![Vec::new(); self.m.xy.len()];
        for (ci, c) in cuts.iter().enumerate() {
            by_vert[c.u as usize].push(ci as u32);
            by_vert[c.v as usize].push(ci as u32);
        }
        self.cutset = Arc::new(CutSet { cuts, by_tri, by_vert });
        self.live = Live::default();
        self.cut_nets = vec![Vec::new(); n];
        self.cut_need = vec![0.0; n];
        self.cut_free = vec![0.0; n];
        self.cut_room = vec![None; n];
        self.hist_c = vec![0.0; n];
        // contents of the empty board (the free room of an empty cut is read by nothing, but a cut emptied
        // later holds it: the same state either way)
        self.refresh_cuts();
    }

    /// Recompute the contents of every cut.
    fn refresh_cuts(&mut self) {
        for ci in 0..self.cut_nets.len() {
            self.refresh_cut(ci);
        }
    }

    /// Point on a triangle boundary by coordinate (edge index + fraction).
    fn bpt(&self, t: usize, c: f64) -> Pt {
        let i = (c.floor() as usize).min(2);
        let tr = self.m.tris[t];
        lerp(self.m.xy[tr[i]], self.m.xy[tr[(i + 1) % 3]], c - i as f64)
    }

    /// Recompute the cut contents: chords crossing its segment in each corridor triangle,
    /// in order from u (chords of different nets do not cross — ordering by the intersection point
    /// of the straight chords is consistent).
    fn refresh_cut(&mut self, ci: usize) {
        let cs = self.cutset.clone();
        let c = &cs.cuts[ci];
        let (nets, need, free, room) = self.cut_content(c.l as usize, c.u as usize, c.v as usize, c.q, c.len, &c.steps);
        if self.cut_nets[ci].is_empty() && !nets.is_empty() {
            self.stale(ci);
        }
        self.cut_nets[ci] = nets;
        self.cut_need[ci] = need;
        self.cut_free[ci] = free;
        self.cut_room[ci] = room;
    }

    /// Cut contents: nets in order from u, required room, free room, the nets taking room (`Room`).
    fn cut_content(&self, l: usize, u: usize, v: usize, pv: Pt, len: f64, steps: &[(u32, f64, f64)]) -> (Vec<u32>, f64, f64, Option<Room>) {
        let pu = self.m.xy[u];
        let d2 = len * len;
        let (nu, nv) = (self.vnet(u, l), self.vnet(v, l));
        let mut xs: Vec<(f64, (u32, bool, bool))> = Vec::new();
        for &(t, cin, cout) in steps {
            let t = t as usize;
            for &(n, a, b) in &self.chords[self.it(l, t)] {
                if !chords_cross(a, b, cin, cout) {
                    continue;
                }
                let (p, q) = (self.bpt(t, a), self.bpt(t, b));
                let (sp, sq) = (cr2(pu, pv, p), cr2(pu, pv, q));
                let x = if (sp - sq).abs() > 1e-15 { lerp(p, q, sp / (sp - sq)) } else { lerp(p, q, 0.5) };
                let iu = Some(n as usize) == nu && self.chord_in_copper(l, t, a, b, u);
                let iv = Some(n as usize) == nv && self.chord_in_copper(l, t, a, b, v);
                xs.push((dot2(pu, pv, x) / d2, (n, iu, iv)));
            }
        }
        xs.sort_by(|a, b| a.0.total_cmp(&b.0));
        // one net in a row is one copper: it runs into an end's copper if any of its crossings does
        let mut ys: Vec<(u32, bool, bool)> = Vec::new();
        for (_, x) in xs {
            match ys.last_mut() {
                Some(y) if y.0 == x.0 => {
                    y.1 |= x.1;
                    y.2 |= x.2;
                }
                _ => ys.push(x),
            }
        }
        let nets: Vec<u32> = ys.iter().map(|x| x.0).collect();
        let room: Vec<u32> = self.strip_own(l, u, v, &ys).iter().map(|x| x.0).collect();
        if room.is_empty() {
            return (nets, 0.0, len, None);
        }
        let ws: Vec<(f64, f64)> = room.iter().map(|&n| (self.w_at(n as usize, u), self.w_at(n as usize, v))).collect();
        let (wide, split) = widths(&ws);
        let need = wide + self.spacing(l, room.iter().map(|&n| n as usize)) + self.p.cap_margin + room.len() as f64 * EPS;
        let ends = [room[0], room[room.len() - 1]];
        (nets, need, self.room_free(l, u, v, len, ends), Some(Room { ends, spare: split - wide }))
    }

    /// Free room of a cut u–v whose room starts and ends with nets `ends`: its length less the clearances of
    /// its ends.
    fn room_free(&self, l: usize, u: usize, v: usize, len: f64, ends: [u32; 2]) -> f64 {
        len - self.vclr_for(u, l, ends[0] as usize) - self.vclr_for(v, l, ends[1] as usize)
    }

    /// Chords of the topology crossed by the segment from vertex c to vertex o, in order from c: (distance,
    /// net, path, window k, place on the chord in travel direction 0..1), bigons dropped — the content
    /// of the cut c–o with each crossing tied to its pass.
    pub fn seg_chords(&self, l: usize, c: usize, o: usize, idx: &ChordIdx, bigons: bool) -> Vec<(f64, u32, usize, usize, f64, Pt)> {
        let (pc, po) = (self.m.xy[c], self.m.xy[o]);
        let len = dist(pc, po);
        self.seg_walk(l, c, po, idx, bigons)
            .into_iter()
            .filter(|x| x.0 > 1e-7 && x.0 < len - 1e-7)
            // a chord out of an end of the segment only touches it there (nearly collinear, the hit drifts off it)
            .filter(|&(_, _, t, a, b, _)| {
                let end = |x: f64| { let p = self.bpt(t, x); dist(p, pc) < 1e-9 || dist(p, po) < 1e-9 };
                !(end(a) || end(b))
            })
            .filter_map(|(sx, n, t, a, b, u)| {
                if std::env::var("RB_DEBUG_SEG").ok().is_some_and(|x| x == format!("{c}") || x == format!("{o}")) {
                    eprintln!("    seg v{c}->v{o} sx {sx:.6} len {len:.6} net {} t {t} {:?} chord {a:.4}->{b:.4} {:.6?} {:.6?} u {u:.4}", self.m.net_names[n as usize], self.m.tris[t], self.bpt(t, a), self.bpt(t, b));
                }
                // by its direction too, a -> b as it travels: a wire going out and coming back by the same way has two
                // chords between the same ends (taken for one, the way back was lost, and an empty loop held on)
                let ch = idx.get(&(l, t, n as usize))?.iter().find(|x| same(x.2, a) && same(x.3, b))?;
                let (p, q) = (self.bpt(t, a), self.bpt(t, b));
                Some((sx, n, ch.0, ch.1, u, [q[0] - p[0], q[1] - p[1]]))
            })
            .collect()
    }

    /// Walk of the segment from vertex c to o through the triangles: crossed chords (distance, net,
    /// triangle, chord ends, place on the chord a -> b), sorted; bigons dropped when asked.
    #[allow(clippy::type_complexity)]
    fn seg_walk(&self, l: usize, c: usize, o: Pt, idx: &ChordIdx, bigons: bool) -> Vec<(f64, u32, usize, f64, f64, f64)> {
        let m = &self.m;
        let pc = m.xy[c];
        let len = dist(pc, o);
        if len < 1e-12 {
            return Vec::new();
        }
        let d = [(o[0] - pc[0]) / len, (o[1] - pc[1]) / len];
        let side = |p: Pt| d[0] * (p[1] - pc[1]) - d[1] * (p[0] - pc[0]);
        // intersection of the ray with segment pq: (s along the ray, u along pq)
        let hit = |p: Pt, q: Pt| -> Option<(f64, f64)> {
            let e = [q[0] - p[0], q[1] - p[1]];
            let den = d[0] * e[1] - d[1] * e[0];
            if den.abs() < 1e-15 {
                return None;
            }
            let w = [p[0] - pc[0], p[1] - pc[1]];
            Some(((w[0] * e[1] - w[1] * e[0]) / den, (w[0] * d[1] - w[1] * d[0]) / den))
        };
        // first triangle: ray direction between the two other vertices
        let mut t = None;
        for &tt in &m.vert_tris[c] {
            let i = m.tris[tt].iter().position(|&x| x == c).unwrap();
            let (a, b) = (m.xy[m.tris[tt][(i + 1) % 3]], m.xy[m.tris[tt][(i + 2) % 3]]);
            if side(a) <= 0.0 && side(b) >= 0.0 && (dot2(pc, [pc[0] + d[0], pc[1] + d[1]], a) > 0.0 || dot2(pc, [pc[0] + d[0], pc[1] + d[1]], b) > 0.0) {
                t = Some(tt);
                break;
            }
        }
        let Some(mut t) = t else { return Vec::new() };
        let mut xs: Vec<(f64, u32)> = Vec::new();
        let mut xt: Vec<(usize, f64, f64)> = Vec::new(); // triangle and chord of each crossing
        let mut xu: Vec<f64> = Vec::new();
        let mut s_in = 0.0;
        // up to the end of the segment (an obstacle edge across a via-site grid crosses thousands of triangles)
        for _ in 0..1_000_000 {
            for &(n, a, b) in &self.chords[self.it(l, t)] {
                let (p, q) = (self.bpt(t, a), self.bpt(t, b));
                let Some((sx, u)) = hit(p, q) else { continue };
                if sx <= 1e-9 || !(-1e-9..=1.0 + 1e-9).contains(&u) {
                    continue;
                }
                xs.push((sx, n));
                xt.push((t, a, b));
                xu.push(u);
            }
            // exit: the next intersection of the ray with the triangle edges
            let mut best: Option<(f64, usize, f64)> = None;
            for i in 0..3 {
                let (p, q) = (m.xy[m.tris[t][i]], m.xy[m.tris[t][(i + 1) % 3]]);
                if let Some((sx, u)) = hit(p, q) {
                    if (-1e-9..=1.0 + 1e-9).contains(&u) && sx > s_in + 1e-12 && best.is_none_or(|b| sx > b.0) {
                        best = Some((sx, i, u));
                    }
                }
            }
            let Some((sx, i, u)) = best else { break };
            if sx > len {
                break;
            }
            // ray through a vertex (via sites form a grid, the ray runs along a grid row): next is the
            // triangle of the vertex fan the ray looks into, not the neighbour across the edge
            let w = if u < 1e-7 { Some(m.tris[t][i]) } else if u > 1.0 - 1e-7 { Some(m.tris[t][(i + 1) % 3]) } else { None };
            let t2 = match w {
                Some(w) => {
                    let pw = m.xy[w];
                    let fwd = |p: Pt| (p[0] - pw[0]) * d[0] + (p[1] - pw[1]) * d[1] > 1e-12;
                    m.vert_tris[w].iter().copied().find(|&tt| {
                        let k = m.tris[tt].iter().position(|&x| x == w).unwrap();
                        let (a, b) = (m.xy[m.tris[tt][(k + 1) % 3]], m.xy[m.tris[tt][(k + 2) % 3]]);
                        side(a) <= 1e-12 && side(b) >= -1e-12 && (fwd(a) || fwd(b))
                    })
                }
                None => m.other_tri(m.tri_edges[t][i], t),
            };
            let Some(t2) = t2 else { break };
            s_in = sx;
            t = t2;
        }
        let mut ord: Vec<usize> = (0..xs.len()).collect();
        ord.sort_by(|&a, &b| xs[a].0.total_cmp(&xs[b].0));
        let xt: Vec<(usize, f64, f64)> = ord.iter().map(|&i| xt[i]).collect();
        let xu: Vec<f64> = ord.iter().map(|&i| xu[i]).collect();
        let xs: Vec<(f64, u32)> = ord.iter().map(|&i| xs[i]).collect();
        let alive = if bigons { self.drop_bigons(l, pc, d, &xs, &xt, idx) } else { vec![true; xs.len()] };
        (0..xs.len()).filter(|&i| alive[i]).map(|i| (xs[i].0, xs[i].1, xt[i].0, xt[i].1, xt[i].2, xu[i])).collect()
    }

    /// Chord index: (layer, triangle, net) → (path, window k, chord start, chord end);
    /// built before geometry (paths do not change then).
    pub fn chord_index(&self) -> ChordIdx {
        let mut idx: ChordIdx = HashMap::default();
        for (n, ps) in self.paths.iter().enumerate() {
            for (pi, st) in ps.iter().enumerate() {
                for k in 0..st.len().saturating_sub(1) {
                    if let Some(t) = self.path_tris[n][pi][k] {
                        let t = t as usize;
                        let (c0, c1) = (self.coord(t, &st[k]), self.coord(t, &st[k + 1]));
                        idx.entry((st[k].layer(), t, n)).or_default().push((pi, k, c0, c1));
                    }
                }
            }
        }
        idx
    }

    /// Minimum number of path crossings with the ray: a pair of crossings of one net, consecutive along it,
    /// between which the path and the ray segment enclose no obstacle (empty sites are not
    /// obstacles), is contracted (a bigon). So loops are not counted twice; the order of the rest comes
    /// from the topology. `xs` in order along the ray, `xt` — their triangles and chords.
    fn drop_bigons(&self, l: usize, pc: Pt, d: Pt, xs: &[(f64, u32)], xt: &[(usize, f64, f64)], idx: &ChordIdx) -> Vec<bool> {
        let m = &self.m;
        let mut cnt: HashMap<u32, usize> = HashMap::default();
        for x in xs.iter() {
            *cnt.entry(x.1).or_default() += 1;
        }
        if cnt.values().all(|&c| c < 2) {
            return vec![true; xs.len()];
        }
        // each crossing — (path, window k) of its net
        let loc: Vec<Option<(usize, usize)>> = (0..xs.len())
            .map(|i| {
                let n = xs[i].1 as usize;
                if cnt[&xs[i].1] < 2 {
                    return None;
                }
                let (t, a, b) = xt[i];
                idx.get(&(l, t, n)).and_then(|v| v.iter().find(|x| same(x.2, a) && same(x.3, b)).map(|x| (x.0, x.1)))
            })
            .collect();
        let mut alive = vec![true; xs.len()];
        let at = |s: f64| [pc[0] + d[0] * s, pc[1] + d[1] * s];
        loop {
            let mut changed = false;
            for i in 0..xs.len() {
                let Some((pi, ki)) = loc[i].filter(|_| alive[i]) else { continue };
                let n = xs[i].1;
                // the next crossing of the same net with the ray along the path
                let next = (0..xs.len())
                    .filter(|&j| j != i && alive[j] && xs[j].1 == n && loc[j].is_some_and(|(pj, kj)| pj == pi && kj > ki))
                    .min_by_key(|&j| loc[j].unwrap().1);
                let Some(j) = next else { continue };
                let kj = loc[j].unwrap().1;
                let st = &self.paths[n as usize][pi];
                // polygon: point on the ray, path between crossings, point on the ray
                let mut poly: Vec<Pt> = vec![at(xs[i].0)];
                poly.extend(st[ki + 1..=kj].iter().map(|s| self.pos(s)));
                poly.push(at(xs[j].0));
                let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
                for p in &poly {
                    x0 = x0.min(p[0]);
                    y0 = y0.min(p[1]);
                    x1 = x1.max(p[0]);
                    y1 = y1.max(p[1]);
                }
                let inside = |p: Pt| {
                    let mut c = false;
                    for k in 0..poly.len() {
                        let (a, b) = (poly[k], poly[(k + 1) % poly.len()]);
                        if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]) {
                            c = !c;
                        }
                    }
                    c
                };
                let blocked = m.verts_near(x0, y0, x1, y1).any(|w| {
                    let p = m.xy[w];
                    p[0] > x0 && p[0] < x1 && p[1] > y0 && p[1] < y1 && !self.empty_pt(w, l) && inside(p)
                });
                if !blocked {
                    alive[i] = false;
                    alive[j] = false;
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        alive
    }

    /// Diagnostics: all cuts of layer l between vertices at most maxlen apart whose segment
    /// passes closer than r to point p — without the corridor limit and without dropping covered ones.
    /// (margin, whether it is in the checked set, u, v, length, nets)
    /// Edges near a point after negotiation: (u, v, empty ends, nets, overflow).
    pub fn diag_edges(&self, l: usize, p: Pt, r: f64) -> Vec<(usize, usize, bool, bool, Vec<String>, f64)> {
        let mut out = Vec::new();
        for (e, &[a, b]) in self.m.edges.iter().enumerate() {
            let mid = lerp(self.m.xy[a], self.m.xy[b], 0.5);
            if dist(mid, p) > r {
                continue;
            }
            let nets = self.crossings[self.ie(l, e)].iter().map(|c| self.m.net_names[c.1 as usize].clone()).collect();
            out.push((a, b, self.empty_pt(a, l), self.empty_pt(b, l), nets, self.overflow(l, e, None)));
        }
        out
    }

    pub fn diag_cuts(&self, l: usize, p: Pt, r: f64, maxlen: f64) -> Vec<(f64, bool, usize, usize, f64, Vec<String>)> {
        let m = &self.m;
        let blocked = |t: usize| self.in_copper_tri(t, l);
        let near: Vec<usize> = (0..m.xy.len()).filter(|&v| dist(m.xy[v], p) <= maxlen).collect();
        let have: HashSet<(usize, usize)> = self.cutset.cuts.iter().filter(|c| c.l as usize == l).map(|c| (c.u as usize, c.v as usize)).collect();
        let mut out = Vec::new();
        for (i, &u) in near.iter().enumerate() {
            for &v in &near[i + 1..] {
                let (a, b) = (m.xy[u], m.xy[v]);
                let len = dist(a, b);
                if len > maxlen || len < 1e-9 {
                    continue;
                }
                let t = (((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / (len * len)).clamp(0.0, 1.0);
                if dist(lerp(a, b, t), p) > r {
                    continue;
                }
                let Some(steps) = walk_cut(m, u, CutEnd::V(v), 10_000, &blocked, &|w| m.kind[w] == Kind::Site) else { continue };
                if steps.len() < 2 {
                    continue; // mesh edge
                }
                let (nets, need, free, _) = self.cut_content(l, u, v, self.m.xy[v], len, &steps);
                if nets.is_empty() {
                    continue;
                }
                let (lo, hi) = (u.min(v), u.max(v));
                let covered = steps.iter().flat_map(|s| m.tris[s.0 as usize]).find(|&w| {
                    w != u && w != v && dist(m.xy[u], m.xy[w]) + dist(m.xy[w], m.xy[v]) - 2.0 * self.vclr(w, l) + self.clr.max_ww <= len + 1e-9
                });
                let mut names: Vec<String> = nets.iter().map(|&n| m.net_names[n as usize].clone()).collect();
                names.push(format!("steps {} covered_by {:?}", steps.len(), covered.map(|w| (w, m.xy[w]))));
                out.push((free - need, have.contains(&(lo, hi)), u, v, len, names));
            }
        }
        out.sort_by(|x, y| x.0.total_cmp(&y.0));
        out
    }

    fn refresh_cuts_at(&mut self, lt: &[(usize, usize)]) {
        let nt = self.m.tris.len();
        let cs = self.cutset.clone();
        let mut ids: Vec<u32> = lt.iter().flat_map(|&(l, t)| cs.by_tri[l * nt + t].iter().map(|x| x.ci)).collect();
        ids.sort_unstable();
        ids.dedup();
        for ci in ids {
            self.refresh_cut(ci as usize);
        }
    }

    /// Empty point on a layer: a via site without a via, a pad vertex, or a center where there is no
    /// pad on this layer. Not an obstacle — cuts and edges with such an end do not constrain
    /// (Leiserson–Maley: cuts only between obstacles; a via at a site makes it an obstacle).
    pub(crate) fn empty_pt(&self, v: usize, l: usize) -> bool {
        match self.m.kind[v] {
            Kind::Site => self.vias[v].is_none(),
            _ => self.m.bare(v, l),
        }
    }

    /// What the topology knows about vertex pair (u, v) of layer l: a mesh edge or a cut and its deficit.
    /// Diagnostics for geometry squeezes.
    pub fn pair_status(&self, l: usize, u: usize, v: usize) -> String {
        let m = &self.m;
        if let Some(&t) = m.vert_tris[u].iter().find(|&&t| m.tris[t].contains(&v)) {
            let e = *m.tri_edges[t].iter().find(|&&e| m.edges[e].contains(&u) && m.edges[e].contains(&v)).unwrap();
            let ns: Vec<String> = self.crossings[self.ie(l, e)].iter().map(|c| format!("{}:{:.2}/{:.2}", m.net_names[c.1 as usize], self.w_at(c.1 as usize, u), self.w_at(c.1 as usize, v))).collect();
            return format!("edge over {:.3} len {:.3} clr {:.3}/{:.3} kinds {:?}/{:?} {:?}", self.overflow(l, e, None), m.elen[e], self.vclr(u, l), self.vclr(v, l), m.kind[u], m.kind[v], ns);
        }
        let (lo, hi) = (u.min(v), u.max(v));
        match self.cutset.by_vert[lo].iter().map(|&c| c as usize).find(|&c| {
            let k = &self.cutset.cuts[c];
            k.l as usize == l && k.u as usize == lo && k.v as usize == hi
        }) {
            Some(ci) => {
                let ns = &self.cut_nets[ci];
                let full = ns.iter().map(|&n| self.width[n as usize]).sum::<f64>() + self.spacing(l, ns.iter().map(|&n| n as usize)) + self.p.cap_margin + ns.len() as f64 * EPS;
                let names: Vec<String> = ns.iter().map(|&n| format!("{}:{:.2}/{:.2}/{:.2}", m.net_names[n as usize], self.width[n as usize], self.w_at(n as usize, lo), self.w_at(n as usize, hi))).collect();
                let k = &self.cutset.cuts[ci];
                let (fn_, fneed, ffree, _) = self.cut_content(l, lo, hi, k.q, k.len, &k.steps);
                format!("cut over {:.3} need {:.3} full {:.3} free {:.3} n {} fresh n {} need {:.3} free {:.3} {:?}", self.cut_over(ci), self.cut_need[ci], full, self.cut_free[ci], ns.len(), fn_.len(), fneed, ffree, names)
            }
            None => format!("nocut len {:.3}", dist(m.xy[u], m.xy[v])),
        }
    }

    /// Room deficit in a cut, mm (a single trace must fit too).
    fn cut_over(&self, ci: usize) -> f64 {
        let c = &self.cutset.cuts[ci];
        if self.cut_nets[ci].is_empty() || self.empty_pt(c.u as usize, c.l as usize) || self.empty_pt(c.v as usize, c.l as usize) {
            return 0.0;
        }
        (self.cut_need[ci] - self.cut_free[ci]).max(0.0)
    }

    /// The cuts through triangle t that may cost a chord of net `net` there, in their order (`TriCut`): what
    /// does not hang on the chord, found once for all the chords a step tries in t.
    fn tri_cuts(&self, l: usize, t: usize, net: usize) -> Vec<TriCut> {
        let mut out = Vec::new();
        let i = self.it(l, t);
        let cs = &self.cutset;
        let all = &cs.by_tri[i];
        for e in self.live.0[i].as_ref().expect("live_at first").iter().map(|&k| &all[k as usize]) {
            // `empty_pt` of its ends
            if e.bare || e.sites.iter().any(|&v| v != NO_SITE && self.vias[v as usize].is_none()) {
                continue;
            }
            if let Some((hist, pen, own)) = self.cut_price(e.ci as usize, net) {
                out.push(TriCut { cin: e.cin, cout: e.cout, hist, pen, own });
            }
        }
        out
    }

    /// What cut `ci`, copper at both its ends, costs a chord of net `net` across it: `TriCut`'s history, penalty and
    /// own ends; none if nothing.
    fn cut_price(&self, ci: usize, net: usize) -> Option<(f64, f64, [Option<usize>; 2])> {
        let nets = &self.cut_nets[ci];
        let c = &self.cutset.cuts[ci];
        let l = c.l as usize;
        // history (PathFinder): a cut that has been in conflict is expensive by itself — otherwise a net
        // crossing a cut twice does not see its own overflow (its first pass is not recorded yet)
        let hist = if self.hist_c[ci] > 0.0 { self.hist_c[ci] * HIST_UNIT } else { 0.0 };
        let mut own = [None; 2];
        let over = 'over: {
            // margin larger than the trace width plus clearance — will not overflow
            if nets.is_empty() {
                if c.empty_safe || c.len - self.vclr(c.u as usize, l) - self.vclr(c.v as usize, l) > self.width[net] + EPS {
                    break 'over 0.0;
                }
            } else if self.cut_free[ci] - self.cut_need[ci] > self.cut_room[ci].map_or(0.0, |x| x.spare) + self.width[net] + EPS + self.cw_max(l, net, nets) {
                break 'over 0.0;
            }
            if nets.contains(&(net as u32)) {
                self.cut_over(ci)
            } else if nets.is_empty() {
                // a single trace must fit too, with its band as `cut_over` counts it, unless it lies next to its own
                // copper at an end (no room)
                for (k, &x) in [c.u, c.v].iter().enumerate() {
                    if self.vnet(x as usize, l) == Some(net) {
                        own[k] = Some(x as usize);
                    }
                }
                let w = self.w_at(net, c.u as usize).min(self.w_at(net, c.v as usize));
                (w + EPS - (c.len - self.vclr_for(c.u as usize, l, net) - self.vclr_for(c.v as usize, l, net))).max(0.0)
            } else {
                // at the dearest place among them
                let (wu, wv) = (self.w_at(net, c.u as usize), self.w_at(net, c.v as usize));
                let w = self.cut_room[ci].map_or(wu.min(wv), |x| (x.spare + wu.min(wv)).max(wu.max(wv)));
                (self.cut_need[ci] + w + EPS + self.cw_max(l, net, nets) - self.cut_free[ci]).max(0.0)
            }
        };
        let pen = if over > 0.0 { self.p_over * (1.0 + self.hist_c[ci]) * (1.0 + over / 0.5) } else { 0.0 };
        (hist > 0.0 || pen > 0.0).then_some((hist, pen, own))
    }

    /// Penalty of chord (c1, c2) in triangle t for the cuts it overflows (`tri_cuts` of t and its net).
    fn cut_cost(&self, l: usize, t: usize, c1: f64, c2: f64, cuts: &[TriCut]) -> f64 {
        let mut worst = 0.0f64;
        let mut hist = 0.0f64;
        for c in cuts {
            if !chords_cross(c1, c2, c.cin, c.cout) {
                continue;
            }
            if c.hist > 0.0 {
                hist += c.hist;
            }
            if c.pen > 0.0 && !c.own.iter().flatten().any(|&x| self.chord_in_copper(l, t, c1, c2, x)) {
                worst = worst.max(c.pen);
            }
        }
        worst + hist
    }

    /// Smallest net width over neck-down zones (with neck-down enabled), otherwise the working width.
    pub fn w_min_net(&self, n: usize) -> f64 {
        if !self.necked(n) {
            return self.width[n];
        }
        self.net_zones[n].iter().map(|&z| self.neck_zones[z as usize].1).fold(self.width[n], f64::min)
    }

    fn necked(&self, n: usize) -> bool {
        !self.net_zones[n].is_empty()
    }

    /// Net width at a vertex: in neck-down zones of the net, the smallest.
    pub fn w_at(&self, n: usize, v: usize) -> f64 {
        let mut w = self.width[n];
        if !self.necked(n) {
            return w;
        }
        for z in &self.vzone[v] {
            if self.net_zones[n].contains(z) {
                w = w.min(self.neck_zones[*z as usize].1);
            }
        }
        w
    }

    /// Net width at point p: in neck-down zones of the net, the smallest.
    pub(crate) fn w_in(&self, n: usize, p: Pt) -> f64 {
        self.net_zones[n].iter().map(|&z| &self.neck_zones[z as usize]).filter(|z| z.1 < self.width[n] && crate::geom::in_ring(p, &z.0)).fold(self.width[n], |w, z| w.min(z.1))
    }

    fn ie(&self, l: usize, e: usize) -> usize {
        l * self.m.edges.len() + e
    }
    fn it(&self, l: usize, t: usize) -> usize {
        l * self.m.tris.len() + t
    }

    // ---- triangle boundary
    fn coord_edge(&self, t: usize, e: usize, key: f64) -> f64 {
        let i = self.m.tri_edges[t].iter().position(|&x| x == e).unwrap();
        let a = self.m.tris[t][i];
        i as f64 + if a == self.m.edges[e][0] { key } else { 1.0 - key }
    }
    fn coord_vert(&self, t: usize, v: usize) -> f64 {
        self.m.tris[t].iter().position(|&x| x == v).unwrap() as f64
    }
    fn coord(&self, t: usize, s: &S) -> f64 {
        match *s {
            S::V { v, .. } => self.coord_vert(t, v as usize),
            S::E { e, key, .. } => self.coord_edge(t, e as usize, key_f(key)),
        }
    }
    pub fn pos(&self, s: &S) -> Pt {
        match *s {
            S::V { v, .. } => self.m.xy[v as usize],
            S::E { e, key, .. } => {
                let [a, b] = self.m.edges[e as usize];
                lerp(self.m.xy[a], self.m.xy[b], key_f(key))
            }
        }
    }

    // ---- rules
    fn blocked(&self, t: usize, l: usize, net: usize) -> bool {
        self.no_wire[l * self.paths.len() + net] || self.m.pad_at(t, l).is_some_and(|p| self.m.pads[p].net != Some(net))
    }
    fn in_pad(&self, t: usize, l: usize) -> bool {
        self.m.pad_at(t, l).is_some()
    }
    /// In a pad's copper, not a keepout: a keepout is no copper, a cut runs across it (a pad inside one still
    /// needs its clearance across it)
    fn in_copper_tri(&self, t: usize, l: usize) -> bool {
        self.m.pad_at(t, l).is_some_and(|p| self.m.pads[p].src != crate::mesh::KEEPOUT)
    }
    fn edge_in_pad(&self, e: usize, l: usize) -> bool {
        self.m.edge_tris[e].iter().flatten().any(|&t| self.in_pad(t, l))
    }
    fn usable(&self, v: usize, l: usize, net: usize) -> bool {
        match self.m.kind[v] {
            Kind::Center => {
                let pad = &self.m.pads[self.m.owner[v].unwrap()];
                pad.net == Some(net) && pad.on(l)
            }
            Kind::Site => self.vias[v].is_none_or(|n| n as usize == net),
            _ => false,
        }
    }
    pub(crate) fn vclr(&self, v: usize, l: usize) -> f64 {
        match self.m.kind[v] {
            Kind::Outline => self.m.edge_clearance,
            Kind::Pad => {
                // pad narrower than its own net's trace: the trace copper sticks out past its edges — neighbours
                // need clearance from the protrusion too
                // no pad on this layer — empty site
                if self.m.bare(v, l) {
                    return 0.0;
                }
                let g = self.m.group_on(v, l);
                self.m.groups[g]
                    .iter()
                    .map(|&p| &self.m.pads[p])
                    .filter(|p| p.on(l))
                    .map(|p| {
                        let half = (p.bbox[2] - p.bbox[0]).min(p.bbox[3] - p.bbox[1]) / 2.0;
                        let w = p.net.map_or(0.0, |n| self.w_at(n, p.center));
                        p.clearance + p.sag + (w / 2.0 - half).max(0.0)
                    })
                    .fold(0.0, f64::max)
            }
            Kind::Site => self.vias[v].map_or(0.0, |n| (self.via_dia(v, n as usize) / 2.0).max(self.w_at(n as usize, v) / 2.0) + self.clr.max_ww),
            Kind::Center => {
                if self.m.pads[self.m.owner[v].unwrap()].on(l) {
                    0.0
                } else {
                    0.0
                }
            }
        }
    }

    /// Largest vertex core: for a via site — with the largest via.
    fn core_max(&self, v: usize, l: usize) -> f64 {
        match self.m.kind[v] {
            Kind::Site => self.via_d.iter().zip(&self.width).map(|(d, w)| d.max(*w) / 2.0 + self.clr.max_ww).fold(0.0, f64::max),
            _ => self.vclr(v, l),
        }
    }

    /// Smallest vertex core for any trace: for a pad with a net and a via site (a via may
    /// go there) — 0; traces may also end there.
    fn core_min(&self, v: usize, l: usize) -> f64 {
        match self.m.kind[v] {
            Kind::Site | Kind::Center => 0.0,
            Kind::Pad => {
                let g = self.m.group_on(v, l);
                if self.m.groups[g].iter().any(|&p| self.m.pads[p].net.is_some() && self.m.pads[p].on(l)) {
                    0.0
                } else {
                    self.vclr(v, l)
                }
            }
            _ => self.vclr(v, l),
        }
    }

    /// Net of the copper at vertex v: its pad group's net, or the net of the via placed at a site.
    pub(crate) fn vnet(&self, v: usize, l: usize) -> Option<usize> {
        let m = &self.m;
        match m.kind[v] {
            Kind::Pad | Kind::Center => m.groups[m.group_on(v, l)].iter().find_map(|&p| m.pads[p].net),
            Kind::Site => self.vias[v].map(|x| x as usize),
            Kind::Outline => None,
        }
    }

    /// Is x the same copper as vertex u on layer l (u itself, or a vertex of u's pad group there).
    fn same_copper(&self, l: usize, u: usize, x: usize) -> bool {
        let m = &self.m;
        let pad = |v: usize| matches!(m.kind[v], Kind::Pad | Kind::Center);
        x == u || pad(u) && pad(x) && m.in_group(x, m.group_on(u, l))
    }

    /// Does chord end c of triangle t lie in u's copper: at a vertex of it, or on an edge between two of its
    /// vertices (a pad side or through the pad).
    fn coord_in_copper(&self, l: usize, t: usize, c: f64, u: usize) -> bool {
        let tr = self.m.tris[t];
        let i = (c.floor() as usize).min(2);
        let f = c - i as f64;
        let (a, b) = (tr[i], tr[(i + 1) % 3]);
        if f < 1e-9 {
            self.same_copper(l, u, a)
        } else if f > 1.0 - 1e-9 {
            self.same_copper(l, u, b)
        } else {
            self.same_copper(l, u, a) && self.same_copper(l, u, b)
        }
    }

    /// Does chord (a, b) of triangle t run into u's copper (the thread ends there or goes over it).
    fn chord_in_copper(&self, l: usize, t: usize, a: f64, b: f64, u: usize) -> bool {
        self.coord_in_copper(l, t, a, u) || self.coord_in_copper(l, t, b, u)
    }

    /// Crossings of a cut or an edge from u to v that take room: a thread next to u (or v) that runs into
    /// that copper, of its net, leaves it there and takes none (the geometry starts the trace in its own
    /// copper); one passing by its own copper wraps it and takes room. `xs`: (net, into u, into v) in order.
    fn strip_own<'a>(&self, l: usize, u: usize, v: usize, xs: &'a [(u32, bool, bool)]) -> &'a [(u32, bool, bool)] {
        let (nu, nv) = (self.vnet(u, l), self.vnet(v, l));
        let a = xs.iter().take_while(|x| x.1 && Some(x.0 as usize) == nu).count();
        let b = xs[a..].iter().rev().take_while(|x| x.2 && Some(x.0 as usize) == nv).count();
        &xs[a..xs.len() - b]
    }

    /// Vertex clearance for a trace of net `net` (by rules, pairwise), for the search: own pad — 0; own via —
    /// what of its radius the trace passing round it leaves bare (the next net keeps off the via); foreign pad — its clearance to this net's trace plus the protrusion of its net's wide trace (all
    /// round: the search does not know where that trace leaves); foreign via — half
    /// the diameter plus the via-to-trace clearance, or the end of its trace if that is wider.
    pub(crate) fn vclr_for(&self, v: usize, l: usize, net: usize) -> f64 {
        self.clr_ex(v, l, net, true)
    }

    /// Vertex clearance for a trace of net `net` from the copper of the feature alone, for the core: the
    /// wires ending at the feature are bands with their own terminals there.
    pub(crate) fn clr_for(&self, v: usize, l: usize, net: usize) -> f64 {
        self.clr_ex(v, l, net, false)
    }

    /// Clearance of pad `p` on layer l to a trace of net `net` by the rules (measure it from the true
    /// outline: `Pad::out_dist`).
    pub(crate) fn pad_clr(&self, l: usize, p: &crate::mesh::Pad, net: usize) -> f64 {
        self.clr.pad(l, p.src, It::Track, self.cn[net])
    }

    fn clr_ex(&self, v: usize, l: usize, net: usize, bulge: bool) -> f64 {
        match self.m.kind[v] {
            Kind::Site => match self.vias[v] {
                // a wire round its own via ends no nearer than the via's copper
                Some(n) if n as usize == net => if bulge { (self.via_dia(v, net) / 2.0 - self.w_at(net, v)).max(0.0) } else { 0.0 },
                Some(n) => {
                    let n = n as usize;
                    let c = self.via_hold(v, n, self.clr.ww(l, (It::Via, self.cn[n]), (It::Track, self.cn[net])));
                    if bulge { c.max(self.w_at(n, v) / 2.0 + self.cw(l, n, net)) } else { c }
                }
                None => 0.0,
            },
            Kind::Pad => {
                let g = self.m.group_on(v, l);
                let on: Vec<_> = self.m.groups[g].iter().map(|&p| &self.m.pads[p]).filter(|p| p.on(l)).collect();
                if on.is_empty() {
                    return 0.0;
                }
                on.iter()
                    .filter(|p| p.net != Some(net))
                    .map(|p| {
                        let c = self.clr.pad(l, p.src, It::Track, self.cn[net]);
                        let n = p.net.filter(|_| bulge);
                        // the outline's sag at this vertex, not the pad's largest
                        let sag = self.m.vsag[v];
                        let Some(n) = n else { return sag + c };
                        let half = (p.bbox[2] - p.bbox[0]).min(p.bbox[3] - p.bbox[1]) / 2.0;
                        sag + c.max(self.cw(l, n, net) + (self.w_at(n, p.center) / 2.0 - half).max(0.0))
                    })
                    .fold(0.0, f64::max)
            }
            _ => self.vclr(v, l),
        }
    }

    /// Clearance between traces of nets a and b on layer l (per board rules).
    pub(crate) fn cw(&self, l: usize, a: usize, b: usize) -> f64 {
        let c = self.clr.ww(l, (It::Track, self.cn[a]), (It::Track, self.cn[b]));
        if self.partner[a] == Some(b) { c.max(self.pair_gap[a]) } else { c }
    }

    /// A pair net's crossing of edge e at `key` runs beside its partner's: the partner crosses there with no
    /// other net's crossing between them.
    fn beside(&self, l: usize, e: usize, key: f64, net: usize, q: usize) -> bool {
        let cs = &self.crossings[self.ie(l, e)];
        cs.iter().filter(|c| c.1 as usize == q).any(|&(k, _)| {
            let (lo, hi) = if k < key { (k, key) } else { (key, k) };
            !cs.iter().any(|&(x, n)| n as usize != q && n as usize != net && lo < x && x < hi)
        })
    }

    /// Largest clearance from net `net` to the traces in the list (room for a new trace in a cut where its
    /// position among the others is not known yet).
    fn cw_max(&self, l: usize, net: usize, nets: &[u32]) -> f64 {
        nets.iter().map(|&n| self.cw(l, net, n as usize)).fold(0.0, f64::max)
    }

    /// Sum of clearances between adjacent traces in order along the cut (a repeated net in a row — one
    /// copper).
    fn spacing(&self, l: usize, nets: impl Iterator<Item = usize>) -> f64 {
        let mut s = 0.0;
        let mut prev: Option<usize> = None;
        for n in nets {
            if let Some(p) = prev {
                if p != n {
                    s += self.cw(l, p, n);
                }
            }
            prev = Some(n);
        }
        s
    }

    /// Does a wire of `net` alone not fit across edge e of layer l, between two pieces of fixed copper (pads, the
    /// board edge), as the cut test measures it (`theory::need` of a cut with this wire alone, from the copper of
    /// the features: their clearances to it, its width at its narrowest there, a band EPS; past the test's
    /// tolerance of a nanometre; the cut between the features is no longer than the edge): what no other net
    /// yielding frees, and what the cut test rips the net up for in the end. (A via site is fixed copper only
    /// while a via stands there.)
    fn alone_short(&self, l: usize, e: usize, net: usize) -> bool {
        let [a, b] = self.m.edges[e];
        // a wire beside copper of its own net takes no room of the cut there
        let fixed = |v: usize| self.m.kind[v] != Kind::Site && !self.m.bare(v, l) && self.vnet(v, l) != Some(net);
        if !fixed(a) || !fixed(b) || self.edge_in_pad(e, l) {
            return false;
        }
        let need = self.clr_for(a, l, net) + self.clr_for(b, l, net) + self.w_at(net, a).min(self.w_at(net, b)) + EPS;
        need - self.m.elen[e] > 1e-6
    }

    /// How much the traces do not fit into the edge (mm), including the added net (net, position on edge).
    /// Adjacent traces of one net on an edge share copper; across a foreign one — separate (A B A — three).
    fn overflow(&self, l: usize, e: usize, extra: Option<(usize, f64)>) -> f64 {
        let cs = &self.crossings[self.ie(l, e)];
        if cs.is_empty() && extra.is_none() {
            return 0.0;
        }
        let [a0, b0] = self.m.edges[e];
        if self.empty_pt(a0, l) || self.empty_pt(b0, l) {
            return 0.0;
        }
        let mut v: Vec<(f64, usize)> = cs.iter().map(|&(k, n)| (k, n as usize)).collect();
        // a pair net's candidate crossing where its partner does not cross yet keeps the partner's room
        let mut reserve = 0.0;
        if let Some((n, k)) = extra {
            v.push((k, n));
            if let Some(q) = self.partner[n].filter(|&q| !cs.iter().any(|c| c.1 as usize == q)) {
                reserve = self.w_at(q, self.m.edges[e][0]) + self.cw(l, n, q);
            }
        }
        v.sort_by(|x, y| x.0.total_cmp(&y.0));
        v.dedup_by(|x, y| x.1 == y.1);
        let [a, b] = self.m.edges[e];
        // a thread next to its own via or pad that runs into that copper (a chord of it at this crossing
        // does) leaves it there and takes no room
        let (na, nb) = (self.vnet(a, l), self.vnet(b, l));
        let into = |k: f64, n: usize, u: usize| {
            self.m.edge_tris[e].iter().flatten().any(|&t| {
                let c = self.coord_edge(t, e, k);
                self.chords[self.it(l, t)].iter().any(|&(cn, x, y)| cn as usize == n && ((x - c).abs() < 1e-9 || (y - c).abs() < 1e-9) && self.chord_in_copper(l, t, x, y, u))
            })
        };
        let xs: Vec<(u32, bool, bool)> = v.iter().map(|&(k, n)| (n as u32, Some(n) == na && into(k, n, a), Some(n) == nb && into(k, n, b))).collect();
        let v: Vec<(f64, usize)> = self.strip_own(l, a, b, &xs).iter().map(|x| (0.0, x.0 as usize)).collect();
        if v.is_empty() {
            return 0.0;
        }
        let free = self.m.elen[e] - self.vclr_for(a, l, v[0].1) - self.vclr_for(b, l, v[v.len() - 1].1);
        // a wire narrows across the edge where one of its ends lies in a neck-down zone, as across a cut
        let ws: Vec<(f64, f64)> = v.iter().map(|&(_, n)| (self.w_at(n, a), self.w_at(n, b))).collect();
        let need: f64 = widths(&ws).0 + self.spacing(l, v.iter().map(|x| x.1)) + self.p.cap_margin + v.len() as f64 * EPS + reserve;
        (need - free).max(0.0)
    }

    fn gaps(&self, l: usize, e: usize, out: &mut Vec<f64>) {
        gap_keys(self.crossings[self.ie(l, e)].iter().map(|c| c.0).collect(), out);
    }

    fn crossing_cost(&self, l: usize, t: usize, c1: f64, c2: f64, net: usize, cuts: &[TriCut]) -> f64 {
        let i = self.it(l, t);
        let stuck = |n: u32| self.hist_x.get(&(n.min(net as u32), n.max(net as u32))).map_or(0.0, |x| (x - STUCK).max(0.0));
        let n: f64 = self.chords[i].iter().filter(|&&(cn, a, b)| cn as usize != net && chords_cross(c1, c2, a, b)).map(|c| 1.0 + self.hist_t[i] + stuck(c.0)).sum();
        n * self.p_cross + self.cut_cost(l, t, c1, c2, cuts)
    }

    /// Penalty for a via at site v: the via takes room from the traces on the edges around it. The history of the
    /// edges and cuts it would be an end of counts by itself, as for a wire across them: what the net's own next wire
    /// overfills there is not seen yet (two vias a wire each side of which has no other way out between them stayed
    /// where they were, both nets paying for the cut and neither moving its via).
    fn via_penalty(&mut self, v: usize, net: usize) -> f64 {
        if self.vias[v].is_some() {
            return 0.0;
        }
        self.vias[v] = Some(net as u32);
        let mut pen = 0.0;
        let mut edges: Vec<usize> = Vec::new();
        for &t in &self.m.vert_tris[v] {
            for &e in &self.m.tri_edges[t] {
                if self.m.edges[e].contains(&v) {
                    edges.push(e);
                }
            }
        }
        edges.sort_unstable();
        edges.dedup();
        for l in 0..self.nl {
            for &e in &edges {
                if self.edge_in_pad(e, l) {
                    continue;
                }
                let [a, b] = self.m.edges[e];
                if !self.empty_pt(if a == v { b } else { a }, l) {
                    pen += self.hist_e[self.ie(l, e)] * HIST_UNIT;
                }
                if self.crossings[self.ie(l, e)].iter().any(|&(_, n)| n as usize != net) {
                    let over = self.overflow(l, e, None);
                    if over > 1e-9 {
                        pen += self.p_over * (1.0 + self.hist_e[self.ie(l, e)]) * (1.0 + over / 0.5);
                    }
                }
            }
        }
        // cuts from the via to obstacles: foreign traces in them must fit along with the via
        let cs = self.cutset.clone();
        for &ci in &cs.by_vert[v] {
            let ci = ci as usize;
            let c = &cs.cuts[ci];
            let (cl, cu, cv) = (c.l as usize, c.u as usize, c.v as usize);
            let other = if cu == v { cv } else { cu };
            if self.empty_pt(other, cl) {
                continue;
            }
            pen += self.hist_c[ci] * HIST_UNIT;
            if !self.cut_nets[ci].iter().any(|&n| n as usize != net) {
                continue;
            }
            // a net crossing it not: its chords and the nets taking room stay (none of them runs into the via's
            // copper), only the via narrows the room at its end
            let (need, free) = if self.cut_nets[ci].contains(&(net as u32)) {
                let (_, need, free, _) = self.cut_content(cl, cu, cv, c.q, c.len, &c.steps);
                (need, free)
            } else {
                let kept = self.cut_room[ci].map(|x| (self.cut_need[ci], self.room_free(cl, cu, cv, c.len, x.ends)));
                if rb_check() {
                    let (_, need, free, room) = self.cut_content(cl, cu, cv, c.q, c.len, &c.steps);
                    let now = room.map(|_| (need, free));
                    if kept.map(|(a, b)| [a.to_bits(), b.to_bits()]) != now.map(|(a, b)| [a.to_bits(), b.to_bits()]) {
                        eprintln!("check: stale room of cut {ci} with a via of net {net} at v{v}: kept (need, free) {kept:?}, now {now:?}");
                    }
                }
                match kept {
                    Some(x) => x,
                    None => continue,
                }
            };
            if need > free + 1e-9 {
                pen += self.p_over * (1.0 + self.hist_c[ci]) * (1.0 + (need - free) / 0.5);
            }
        }
        self.vias[v] = None;
        pen
    }

    // ---- search
    /// A via's price at site `v` (none where the net may not have one), the same to every layer and on every
    /// arrival there: worked out once in a search, when the site is first met, and kept in its `sites`.
    fn kept_via_price(&mut self, sites: &mut HashMap<usize, Option<f64>>, v: usize, net: usize) -> Option<f64> {
        let price = |r: &mut Self| {
            (r.vias[v].is_some_and(|x| x as usize == net) || r.site_ok(v, net))
                .then(|| (if r.pour[net] { r.pour_via_cost } else { r.via_price }) + r.via_penalty(v, net))
        };
        match sites.get(&v) {
            Some(&c) => {
                if rb_check() && price(self).map(f64::to_bits) != c.map(f64::to_bits) {
                    eprintln!("check: stale via price at v{v} for net {net}: kept {c:?}, now {:?}", price(self));
                }
                c
            }
            None => *sites.entry(v).or_insert(price(self)),
        }
    }

    fn neighbors(&mut self, s: &S, net: usize, out: &mut Vec<(S, Option<usize>, f64)>, buf: &mut Bufs) {
        out.clear();
        match *s {
            S::V { l, v, ready: false } => {
                // arrived along the layer. Via site — only a layer change (passing straight through on the same
                // layer gives no trace order around the vertex); own pin — onward anywhere.
                let vu = v as usize;
                let k = self.m.kind[vu];
                if k == Kind::Center {
                    out.push((S::V { l, v, ready: true }, None, 0.0));
                }
                let via = if k == Kind::Site { self.kept_via_price(&mut buf.sites, vu, net) } else { None };
                for l2 in 0..self.nl {
                    if l2 == l as usize {
                        continue;
                    }
                    if k == Kind::Site {
                        if let Some(c) = via {
                            out.push((S::V { l: l2 as u8, v, ready: true }, None, c));
                        }
                    } else if k == Kind::Center && self.m.pads[self.m.owner[vu].unwrap()].on(l2) {
                        out.push((S::V { l: l2 as u8, v, ready: true }, None, 0.0));
                    }
                }
            }
            S::V { l, v, ready: true } => {
                let (lu, vu) = (l as usize, v as usize);
                let m = self.m.clone();
                for &t in &m.vert_tris[vu] {
                    if self.blocked(t, lu, net) {
                        continue;
                    }
                    let Bufs { gaps, tris, .. } = &mut *buf;
                    let cuts = self.kept_tri_cuts(tris, lu, t, net);
                    let c0 = self.coord_vert(t, vu);
                    let i = m.tris[t].iter().position(|&x| x == vu).unwrap();
                    for w in [m.tris[t][(i + 1) % 3], m.tris[t][(i + 2) % 3]] {
                        if self.usable(w, lu, net) {
                            let cw = self.coord_vert(t, w);
                            out.push((S::V { l, v: w as u32, ready: false }, Some(t), self.crossing_cost(lu, t, c0, cw, net, cuts)));
                        }
                    }
                    let e = m.tri_edges[t][(i + 1) % 3];
                    self.cross(lu, t, e, c0, net, out, gaps, cuts);
                }
            }
            S::E { l, e, key, t } => {
                let (lu, e0, t) = (l as usize, e as usize, t as usize);
                let c0 = self.coord_edge(t, e0, key_f(key));
                let Bufs { gaps, tris, .. } = &mut *buf;
                let cuts = self.kept_tri_cuts(tris, lu, t, net);
                let i0 = self.m.tri_edges[t].iter().position(|&x| x == e0).unwrap();
                let w = self.m.tris[t][(i0 + 2) % 3];
                if self.usable(w, lu, net) {
                    let cw = self.coord_vert(t, w);
                    out.push((S::V { l, v: w as u32, ready: false }, Some(t), self.crossing_cost(lu, t, c0, cw, net, cuts)));
                }
                for k in 0..3 {
                    let e2 = self.m.tri_edges[t][k];
                    if e2 != e0 {
                        self.cross(lu, t, e2, c0, net, out, gaps, cuts);
                    }
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn cross(&self, l: usize, t: usize, e: usize, c0: f64, net: usize, out: &mut Vec<(S, Option<usize>, f64)>, gaps: &mut Vec<f64>, cuts: &[TriCut]) {
        let Some(t2) = self.m.other_tri(e, t) else { return };
        if self.blocked(t2, l, net) {
            return;
        }
        let skip_cap = self.in_pad(t, l) || self.in_pad(t2, l);
        if self.strict && !skip_cap && self.alone_short(l, e, net) {
            return;
        }
        self.gaps(l, e, gaps);
        for &key in gaps.iter() {
            let c1 = self.coord_edge(t, e, key);
            out.push((
                S::E { l: l as u8, e: e as u32, key: key.to_bits(), t: t2 as u32 },
                Some(t),
                self.edge_price(l, e, key, net, skip_cap) + self.crossing_cost(l, t, c0, c1, net, cuts),
            ));
        }
    }

    /// Price of crossing edge `e` at `key`: the room the net lacks there (`skip_cap`: by a pad, none asked), the
    /// edge's history, a spoke's lane.
    fn edge_price(&self, l: usize, e: usize, key: f64, net: usize, skip_cap: bool) -> f64 {
        let over = if skip_cap { 0.0 } else { self.overflow(l, e, Some((net, key))) };
        let he = self.hist_e[self.ie(l, e)];
        // edge history as an additive term (PathFinder), as for cuts
        let pen_over = if over > 0.0 { self.p_over * (1.0 + he) * (1.0 + over / 0.5) } else { 0.0 } + if skip_cap { 0.0 } else { he * HIST_UNIT };
        let lane = if self.lanes.get(&self.ie(l, e)).is_some_and(|ns| ns.iter().any(|&n| n as usize != net)) { LANE } else { 0.0 };
        pen_over + lane
    }

    /// Length of a step from a state at `p0` to state `s2` through triangle `t`, as the search counts it:
    /// longer away from the partner of a pair (`follow`), shorter over the net's pour (its triangles on the layer).
    fn step_len(&self, p0: Pt, s2: &S, t: Option<usize>, net: usize, follow: Option<usize>, pour: Option<&Vec<bool>>) -> f64 {
        let mut step = dist(p0, self.pos(s2));
        if let (Some(q), S::E { l, e, key, .. }) = (follow, *s2) {
            if !self.beside(l as usize, e as usize, key_f(key), net, q) {
                step *= 1.0 + APART;
            }
        }
        if let (Some(pour), Some(t)) = (pour, t) {
            if pour[t] {
                step *= self.p.pour_discount;
            }
        }
        step
    }

    /// The states a step before `s2`, each with the triangle and the penalty of that step: `neighbors`
    /// backwards. States no search gets to may be among them.
    fn before(&mut self, s2: &S, net: usize, out: &mut Vec<(S, Option<usize>, f64)>, buf: &mut Bufs) {
        out.clear();
        let m = self.m.clone();
        // the triangle passed, where the chord ends in it, the edge and the vertices it may start from
        let (l, t, c1, pen, edges, verts) = match *s2 {
            S::V { l, v, ready: true } => {
                let vu = v as usize;
                let site = m.kind[vu] == Kind::Site;
                let price = if site { self.kept_via_price(&mut buf.sites, vu, net) } else { Some(0.0) };
                if let Some(c) = price {
                    out.extend((0..self.nl).filter(|&l1| !site || l1 != l as usize).map(|l1| (S::V { l: l1 as u8, v, ready: false }, None, c)));
                }
                return;
            }
            S::V { l, v, ready: false } => {
                let (lu, vu) = (l as usize, v as usize);
                if self.usable(vu, lu, net) {
                    for &t in &m.vert_tris[vu] {
                        let i = m.tris[t].iter().position(|&x| x == vu).unwrap();
                        let (a, b) = (m.tris[t][(i + 1) % 3], m.tris[t][(i + 2) % 3]);
                        self.before_in(lu, t, self.coord_vert(t, vu), 0.0, &[m.tri_edges[t][(i + 1) % 3]], &[a, b], net, out, buf);
                    }
                }
                return;
            }
            S::E { l, e, key, t: t2 } => {
                let (lu, e, t2) = (l as usize, e as usize, t2 as usize);
                let Some(t) = m.other_tri(e, t2) else { return };
                let skip_cap = self.in_pad(t, lu) || self.in_pad(t2, lu);
                if self.blocked(t2, lu, net) || self.strict && !skip_cap && self.alone_short(lu, e, net) {
                    return;
                }
                let i = m.tri_edges[t].iter().position(|&x| x == e).unwrap();
                let edges = [m.tri_edges[t][(i + 1) % 3], m.tri_edges[t][(i + 2) % 3]];
                (lu, t, self.coord_edge(t, e, key_f(key)), self.edge_price(lu, e, key_f(key), net, skip_cap), edges, [m.tris[t][(i + 2) % 3]])
            }
        };
        self.before_in(l, t, c1, pen, &edges, &verts, net, out, buf);
    }

    /// `before` through triangle `t`: the states on its edges `edges` and at its vertices `verts` a chord to its
    /// place `c1` may start from; `pen`: the penalty of what is at `c1`.
    #[allow(clippy::too_many_arguments)]
    fn before_in(&mut self, l: usize, t: usize, c1: f64, pen: f64, edges: &[usize], verts: &[usize], net: usize, out: &mut Vec<(S, Option<usize>, f64)>, buf: &mut Bufs) {
        if self.blocked(t, l, net) {
            return;
        }
        let Bufs { gaps, tris, .. } = &mut *buf;
        let cuts = self.kept_tri_cuts(tris, l, t, net);
        for &e in edges {
            if self.m.other_tri(e, t).is_none() {
                continue;
            }
            self.gaps(l, e, gaps);
            for &key in gaps.iter() {
                let c0 = self.coord_edge(t, e, key);
                out.push((S::E { l: l as u8, e: e as u32, key: key.to_bits(), t: t as u32 }, Some(t), pen + self.crossing_cost(l, t, c0, c1, net, cuts)));
            }
        }
        for &v in verts {
            if self.usable(v, l, net) {
                let c0 = self.coord_vert(t, v);
                out.push((S::V { l: l as u8, v: v as u32, ready: true }, Some(t), pen + self.crossing_cost(l, t, c0, c1, net, cuts)));
            }
        }
    }

    /// `back` taken on to `steps` steps in all.
    fn search_back(&mut self, back: &mut Back, steps: usize, net: usize, follow: Option<usize>, nb: &mut Vec<(S, Option<usize>, f64)>, buf: &mut Bufs) {
        while back.steps < steps {
            let Some(Item { g, s, .. }) = back.heap.pop() else { break };
            let x = back.d.get_mut(&s).unwrap();
            if x.1 {
                continue;
            }
            x.1 = true;
            back.steps += 1;
            self.before(&s, net, nb, buf);
            let pour = self.pour_tris.get(&(net, s.layer())).filter(|_| self.pour[net]);
            for &(s0, t, pen) in nb.iter() {
                let cost = g + self.step_len(self.pos(&s0), &s, t, net, follow, pour.map(|x| &**x)) + pen;
                let x = back.d.entry(s0).or_insert((f64::INFINITY, false));
                if !x.1 && cost < x.0 {
                    x.0 = cost;
                    back.heap.push(Item { f: cost, g: cost, s: s0 });
                }
            }
        }
        let open: Vec<(Pt, f64)> = back.d.iter().filter(|x| !x.1 .1).map(|(s, x)| (self.pos(s), x.0)).collect();
        let grown = |b: [f64; 4], p: Pt| [b[0].min(p[0]), b[1].min(p[1]), b[2].max(p[0]), b[3].max(p[1])];
        let none = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        let all = open.iter().fold(none, |b, x| grown(b, x.0));
        let mut grid = vec![(f64::INFINITY, none); BACK_GRID * BACK_GRID];
        for (p, c) in open {
            let at = |k: usize| (((p[k] - all[k]) / (all[k + 2] - all[k]).max(1e-9) * BACK_GRID as f64) as usize).min(BACK_GRID - 1);
            let x = &mut grid[at(0) * BACK_GRID + at(1)];
            *x = (x.0.min(c), grown(x.1, p));
        }
        grid.retain(|x| x.0 < f64::INFINITY);
        grid.sort_by(|a, b| a.0.total_cmp(&b.0));
        back.cells = grid;
    }

    /// The cheapest path from `sources` to any of `targets`.
    fn route_connection(&mut self, net: usize, sources: &[S], targets: &[S]) -> Option<Way> {
        let mut w = Wave::default();
        sources.iter().for_each(|&s| w.source(s));
        self.route_on(net, targets, &mut w).map(|x| x.0)
    }

    /// The wave `w` of net `net` on to the nearest of `targets` (A*): the path there and its cost.
    fn route_on(&mut self, net: usize, targets: &[S], w: &mut Wave) -> Option<(Way, f64)> {
        let tpts: Vec<Pt> = targets.iter().map(|s| self.pos(s)).collect();
        let hk = if self.pour[net] { self.p.pour_discount } else { 1.0 };
        let h = |back: &Option<Back>, s: &S, p: Pt| {
            let line = hk * tpts.iter().map(|&q| dist(p, q)).fold(f64::INFINITY, f64::min);
            back.as_ref().map_or(line, |b| line.max(b.bound(s, p, hk)))
        };
        let tset: HashSet<S> = targets.iter().copied().collect();
        let follow = self.follows(net);
        let mut nb = Vec::new();
        let mut back: Option<Back> = None;
        let (mut steps, mut turn) = (0, BACK_FROM);
        while let Some(Item { f, g: gs, s }) = w.heap.pop() {
            // (a label dropped and found again may cost more than the item of the one before)
            let Some((k, _)) = w.get(&s).filter(|x| (x.1 - gs).abs() <= 1e-12) else { continue };
            let p0 = self.pos(&s);
            if w.old {
                let now = gs + h(&back, &s, p0);
                if now > f + 1e-9 {
                    let to = Item { f: now, g: gs, s };
                    if now < f64::INFINITY { w.heap.push(to) } else { w.parked.push(to) }
                    continue;
                }
            }
            if tset.contains(&s) {
                let mut path = vec![(s, None)];
                let mut x = &w.labels[k as usize];
                while x.from != NO_LABEL {
                    let t = x.t;
                    x = &w.labels[x.from as usize];
                    path.push((x.s, t));
                }
                path.reverse();
                // the wave goes on from here too, for the targets left: they bound it by the straight line at first
                w.heap.push(Item { f, g: gs, s });
                if back.is_some() {
                    let all = std::mem::take(&mut w.heap).into_iter().chain(std::mem::take(&mut w.parked));
                    w.heap = all.map(|x| Item { f: x.g, ..x }).collect();
                }
                w.old = true;
                return Some((path, gs));
            }
            let pour = if self.pour[net] { self.pour_tris.get(&(net, s.layer())).cloned() } else { None };
            self.neighbors(&s, net, &mut nb, &mut w.buf);
            for &(s2, t, pen) in &nb {
                let cost = gs + self.step_len(p0, &s2, t, net, follow, pour.as_deref()) + pen;
                if rb_check() {
                    let (here, by) = (h(&back, &s, p0), cost - gs + h(&back, &s2, self.pos(&s2)));
                    if here > by + 1e-9 {
                        eprintln!("check: the bound at {s:?} for net {net} is over the way by {s2:?}: {here} > {by}");
                    }
                }
                if w.get(&s2).is_none_or(|x| cost < x.1 - 1e-12) {
                    w.put(s2, cost, k, t);
                    let x = Item { f: cost + h(&back, &s2, self.pos(&s2)), g: cost, s: s2 };
                    if x.f < f64::INFINITY {
                        w.heap.push(x);
                    } else {
                        w.parked.push(x);
                    }
                }
            }
            steps += 1;
            if steps == turn {
                let mut b = back.take().unwrap_or_else(|| Back::new(targets));
                self.search_back(&mut b, steps, net, follow, &mut nb, &mut w.buf);
                back = Some(b);
                w.old = true;
                turn *= 2;
            }
        }
        None
    }

    /// The routed partner a pair net follows.
    fn follows(&self, net: usize) -> Option<usize> {
        self.partner[net].filter(|&q| !self.paths[q].is_empty())
    }

    /// `path` of net `net` laid, and the wave it was found by put right for it: a label whose own step costs more now
    /// is dropped with all that came from it, and the wave goes over the places the path changed again. A wire
    /// changes prices for its own net at the edges of the triangles it runs through and round its vias, and in
    /// the triangles of the cuts it crosses or its vias are ends of; the price of a via, at the corners of those
    /// triangles and at the ends of those cuts.
    fn commit_on(&mut self, net: usize, path: &[(S, Option<usize>)], w: &mut Wave) {
        let m = self.m.clone();
        let cs = self.cutset.clone();
        let mut tris: HashSet<(usize, usize)> = HashSet::default();
        let mut sites: HashSet<usize> = HashSet::default();
        let mut cuts: Vec<u32> = Vec::new();
        for x in path.windows(2) {
            let ((s0, t), (s1, _)) = (x[0], x[1]);
            match (t, s0) {
                (Some(t), _) => {
                    let l = s0.layer();
                    cuts.extend(cs.by_tri[self.it(l, t)].iter().map(|x| x.ci));
                    tris.insert((l, t));
                    tris.extend(m.tri_edges[t].iter().filter_map(|&e| Some((l, m.other_tri(e, t)?))));
                    sites.extend(m.tris[t]);
                }
                (None, S::V { v, .. }) if m.kind[v as usize] == Kind::Site && s0.layer() != s1.layer() => {
                    let v = v as usize;
                    cuts.extend(cs.by_vert[v].iter().copied());
                    for &t in &m.vert_tris[v] {
                        tris.extend((0..self.nl).map(|l| (l, t)));
                        sites.extend(m.tris[t]);
                    }
                }
                _ => {}
            }
        }
        cuts.sort_unstable();
        cuts.dedup();
        let price = |r: &Self, ci: u32| {
            let c = &cs.cuts[ci as usize];
            let bare = r.empty_pt(c.u as usize, c.l as usize) || r.empty_pt(c.v as usize, c.l as usize);
            if bare { None } else { r.cut_price(ci as usize, net) }
        };
        let was: Vec<_> = cuts.iter().map(|&ci| price(self, ci)).collect();
        self.commit(net, path);
        for (&ci, was) in cuts.iter().zip(was) {
            let c = &cs.cuts[ci as usize];
            sites.extend([c.u as usize, c.v as usize]);
            if price(self, ci) != was {
                tris.extend(c.steps.iter().map(|s| (c.l as usize, s.0 as usize)));
            }
        }
        for &(l, t) in &tris {
            w.buf.tris.remove(&self.it(l, t));
        }
        let mut priced: Vec<usize> = Vec::new();
        for v in sites {
            if let Some(old) = w.buf.sites.remove(&v) {
                if self.kept_via_price(&mut w.buf.sites, v, net) != old {
                    priced.push(v);
                }
            }
        }
        // the labels whose step costs more now, or is no more
        let follow = self.follows(net);
        let mut nb = Vec::new();
        let mut dear: Vec<u32> = Vec::new();
        for &(l, t) in &tris {
            let Some(ks) = w.through.remove(&(l, t)) else { continue };
            let pour = self.pour_tris.get(&(net, l)).filter(|_| self.pour[net]).cloned();
            let mut steps: HashMap<u32, Vec<(S, f64)>> = HashMap::default();
            let mut kept = Vec::new();
            for k in ks {
                let x = &w.labels[k as usize];
                if !x.live || x.t != Some(t) {
                    continue;
                }
                let o = &w.labels[x.from as usize];
                let out = steps.entry(x.from).or_insert_with(|| {
                    self.neighbors(&o.s, net, &mut nb, &mut w.buf);
                    let p0 = self.pos(&o.s);
                    nb.iter().filter(|y| y.1 == Some(t)).map(|&(s2, t, pen)| (s2, o.g + self.step_len(p0, &s2, t, net, follow, pour.as_deref()) + pen)).collect()
                });
                if out.iter().any(|y| y.0 == x.s && y.1 <= x.g + 1e-12) {
                    kept.push(k);
                } else {
                    dear.push(k);
                }
            }
            w.through.insert((l, t), kept);
        }
        for &v in &priced {
            let c = w.buf.sites[&v].unwrap_or(f64::INFINITY);
            for l in 0..self.nl {
                let Some((k, g)) = w.get(&S::V { l: l as u8, v: v as u32, ready: true }) else { continue };
                let from = w.labels[k as usize].from;
                if from != NO_LABEL && w.labels[from as usize].g + c > g + 1e-12 {
                    dear.push(k);
                }
            }
        }
        let mut lost = Vec::new();
        for k in dear {
            w.cut_off(k, &mut lost);
        }
        // the wave again from the states with a step into what changed
        let mut again: HashSet<u32> = HashSet::default();
        for &(l, t) in &tris {
            again.extend(m.tris[t].iter().filter_map(|&v| w.at.get(&S::V { l: l as u8, v: v as u32, ready: true })));
            for &e in &m.tri_edges[t] {
                let Some(ks) = m.other_tri(e, t).and_then(|t1| w.through.get(&(l, t1))) else { continue };
                again.extend(ks.iter().filter(|&&k| {
                    let x = &w.labels[k as usize];
                    x.live && matches!(x.s, S::E { t: t2, .. } if t2 as usize == t)
                }));
            }
        }
        for &v in &priced {
            again.extend((0..self.nl).filter_map(|l| w.at.get(&S::V { l: l as u8, v: v as u32, ready: false })));
        }
        for s in &lost {
            self.before(s, net, &mut nb, &mut w.buf);
            again.extend(nb.iter().filter_map(|x| w.at.get(&x.0)));
        }
        for k in again {
            let Label { s, g, .. } = w.labels[k as usize];
            w.heap.push(Item { f: g, g, s });
        }
    }

    fn commit(&mut self, net: usize, path: &[(S, Option<usize>)]) {
        for (s, _) in path {
            if let S::E { l, e, key, .. } = *s {
                let i = self.ie(l as usize, e as usize);
                self.crossings[i].push((key_f(key), net as u32));
            }
        }
        for w in path.windows(2) {
            let ((s0, t), (s1, _)) = (w[0], w[1]);
            match t {
                None => {
                    if let S::V { v, .. } = s0 {
                        if self.m.kind[v as usize] == Kind::Site && s0.layer() != s1.layer() {
                            self.vias[v as usize] = Some(net as u32);
                        }
                    }
                }
                Some(t) => {
                    let (c0, c1) = (self.coord(t, &s0), self.coord(t, &s1));
                    let i = self.it(s0.layer(), t);
                    self.chords[i].push((net as u32, c0, c1));
                }
            }
        }
        self.paths[net].push(path.iter().map(|p| p.0).collect());
        self.path_tris[net].push(path.iter().map(|p| p.1.map(|t| t as u32)).collect());
        let lt: Vec<(usize, usize)> = path.windows(2).filter_map(|w| w[0].1.map(|t| (w[0].0.layer(), t))).collect();
        self.refresh_cuts_at(&lt);
        // a via makes the site an obstacle: its cuts are rebuilt
        let vs: Vec<usize> = path.iter().filter_map(|p| if let S::V { v, .. } = p.0 { Some(v as usize) } else { None }).filter(|&v| self.vias[v] == Some(net as u32)).collect();
        self.refresh_cuts_at_verts(&vs);
    }

    fn refresh_cuts_at_verts(&mut self, vs: &[usize]) {
        let cs = self.cutset.clone();
        let mut ids: Vec<u32> = vs.iter().flat_map(|&v| cs.by_vert[v].iter().copied()).collect();
        ids.sort_unstable();
        ids.dedup();
        for ci in ids {
            // a via there may give a cut its end
            self.stale(ci as usize);
            self.refresh_cut(ci as usize);
        }
    }

    /// `Live` of the triangles cut `ci` runs through dropped.
    fn stale(&mut self, ci: usize) {
        if self.live.0.is_empty() {
            return;
        }
        let c = &self.cutset.cuts[ci];
        let base = c.l as usize * self.m.tris.len();
        for s in &c.steps {
            self.live.0[base + s.0 as usize] = None;
        }
    }

    /// `Live` of layer triangle `i`, found if it is not.
    fn live_at(&mut self, i: usize) {
        if self.live.0.is_empty() {
            self.live.0 = vec![None; self.nl * self.m.tris.len()];
        }
        if self.live.0[i].is_none() {
            self.live.0[i] = Some(self.live_now(i));
        }
    }

    /// The cuts through layer triangle `i` a chord there may cost (`Live`), as the state is now.
    fn live_now(&self, i: usize) -> Box<[u32]> {
        let cs = &self.cutset;
        cs.by_tri[i]
            .iter()
            .enumerate()
            .filter(|(_, e)| !e.bare && e.sites.iter().all(|&v| v == NO_SITE || self.vias[v as usize].is_some()))
            .filter(|(_, e)| {
                let ci = e.ci as usize;
                !(self.cut_nets[ci].is_empty() && cs.cuts[ci].empty_safe && self.hist_c[ci] == 0.0)
            })
            .map(|(k, _)| k as u32)
            .collect()
    }

    /// `tri_cuts` of a triangle of layer `l` kept in a search's `tris`, found when the search first meets it.
    /// Under `rb_check`: the kept `Live` and cuts against ones found again.
    fn kept_tri_cuts<'b>(&mut self, tris: &'b mut HashMap<usize, Vec<TriCut>>, l: usize, t: usize, net: usize) -> &'b [TriCut] {
        let i = self.it(l, t);
        self.live_at(i);
        if rb_check() {
            // `Live` may hold more than it must (`tri_cuts` passes those over), not less
            let kept = self.tri_cuts(l, t, net);
            let fresh = self.live_now(i);
            let live = self.live.0[i].replace(fresh);
            let now = self.tri_cuts(l, t, net);
            self.live.0[i] = live;
            if kept != now {
                eprintln!("check: stale Live of layer {l} triangle {t} for net {net}: cuts {kept:?}, now {now:?}");
            }
            if tris.get(&i).is_some_and(|x| *x != now) {
                eprintln!("check: stale cuts of layer {l} triangle {t} in the search of net {net}: kept {:?}, now {now:?}", tris[&i]);
            }
        }
        tris.entry(i).or_insert_with(|| self.tri_cuts(l, t, net))
    }

    pub fn ripup(&mut self, net: usize) {
        let paths = std::mem::take(&mut self.paths[net]);
        self.path_tris[net].clear();
        let n32 = net as u32;
        let mut lt: Vec<(usize, usize)> = Vec::new();
        for st in &paths {
            for s in st {
                if let S::E { l, e, .. } = *s {
                    let i = self.ie(l as usize, e as usize);
                    self.crossings[i].retain(|c| c.1 != n32);
                }
            }
            // chords lie in triangles where the path crossed edges or touched vertices
            for s in st {
                let ts: Vec<usize> = match *s {
                    S::E { e, .. } => self.m.edge_tris[e as usize].iter().flatten().copied().collect(),
                    S::V { v, .. } => self.m.vert_tris[v as usize].clone(),
                };
                for t in ts {
                    for l in 0..self.nl {
                        let i = self.it(l, t);
                        let k = self.chords[i].len();
                        self.chords[i].retain(|c| c.0 != n32);
                        if self.chords[i].len() != k {
                            lt.push((l, t));
                        }
                    }
                }
            }
        }
        let mut freed = Vec::new();
        for (i, v) in self.vias.iter_mut().enumerate() {
            if *v == Some(n32) && !self.stitch.contains(&(i, n32)) {
                *v = None;
                freed.push(i);
            }
        }
        self.refresh_cuts_at(&lt);
        self.refresh_cuts_at_verts(&freed);
    }

    /// The states a wire may leave vertex `v` of its net by: on every layer, a pad's own ones.
    fn starts(&self, v: usize) -> Vec<S> {
        let on = |l: usize| self.m.kind[v] != Kind::Center || self.m.pads[self.m.owner[v].unwrap()].on(l);
        (0..self.nl).filter(|&l| on(l)).map(|l| S::V { l: l as u8, v: v as u32, ready: true }).collect()
    }

    /// The cost of the cheapest path from the vertices of `tree` to `targets`, searched from the start: what the
    /// net's wave must come to (`rb_check`).
    fn cost_anew(&mut self, net: usize, tree: &[usize], targets: &[S]) -> Option<f64> {
        let mut w = Wave::default();
        tree.iter().flat_map(|&v| self.starts(v)).for_each(|s| w.source(s));
        self.route_on(net, targets, &mut w).map(|x| x.1)
    }

    pub fn route_net(&mut self, net: usize) -> bool {
        if self.impossible.contains(&net) {
            return false;
        }
        let m = self.m.clone();
        let mut pads = self.net_pads[net].clone();
        let pts: Vec<Pt> = pads.iter().map(|&p| m.xy[m.pads[p].center]).collect();
        let ctr = centroid(&pts);
        pads.sort_by(|&a, &b| dist(m.xy[m.pads[a].center], ctr).total_cmp(&dist(m.xy[m.pads[b].center], ctr)));
        let mut tree: Vec<usize> = vec![m.pads[pads[0]].center];
        let mut left: std::collections::BTreeMap<usize, usize> = pads[1..].iter().map(|&p| (m.pads[p].center, p)).collect();
        let mut w = WAVE.take();
        w.clear();
        self.starts(tree[0]).into_iter().for_each(|s| w.source(s));
        while !left.is_empty() {
            let mut targets = Vec::new();
            for (&v, &p) in &left {
                for l in 0..self.nl {
                    if m.pads[p].on(l) {
                        targets.push(S::V { l: l as u8, v: v as u32, ready: false });
                    }
                }
            }
            let found = self.route_on(net, &targets, &mut w);
            if rb_check() {
                let (a, b) = (found.as_ref().map(|x| x.1), self.cost_anew(net, &tree, &targets));
                if a.is_some() != b.is_some() || a.zip(b).is_some_and(|(a, b)| (a - b).abs() > 1e-6) {
                    eprintln!("check: stale wave of net {net}, {} pads left: a path at {a:?}, searched from the start {b:?}", left.len());
                }
            }
            let Some((path, _)) = found else { break };
            let ends: Vec<usize> = path.iter().filter_map(|x| if let S::V { v, .. } = x.0 { Some(v as usize) } else { None }).collect();
            ends.iter().for_each(|v| {
                left.remove(v);
            });
            if left.is_empty() {
                self.commit(net, &path);
                break;
            }
            self.commit_on(net, &path, &mut w);
            for v in ends {
                if !tree.contains(&v) {
                    tree.push(v);
                    self.starts(v).into_iter().for_each(|s| w.source(s));
                }
            }
        }
        WAVE.set(w);
        left.is_empty()
    }

    // ---- conflicts
    pub fn conflicts(&self) -> Conflicts {
        let nt = self.m.tris.len();
        let ne = self.m.edges.len();
        let tris: Vec<((usize, usize), Vec<u32>)> = (0..self.nl * nt)
            .into_iter()
            .filter_map(|i| {
                let cs = &self.chords[i];
                let mut nets = Vec::new();
                for a in 0..cs.len() {
                    for b in a + 1..cs.len() {
                        if cs[a].0 != cs[b].0 && chords_cross(cs[a].1, cs[a].2, cs[b].1, cs[b].2) {
                            nets.push(cs[a].0);
                            nets.push(cs[b].0);
                        }
                    }
                }
                let (l, t) = (i / nt, i % nt);
                (!nets.is_empty()).then(|| ((l, t), nets))
            })
            .collect();
        let edges: Vec<((usize, usize), Vec<u32>)> = (0..self.nl * ne)
            .into_iter()
            .filter_map(|i| {
                let (l, e) = (i / ne, i % ne);
                let cs = &self.crossings[i];
                if cs.is_empty() || self.edge_in_pad(e, l) || self.overflow(l, e, None) <= 1e-9 {
                    return None;
                }
                if std::env::var("RB_DEBUG_OVER").is_ok() {
                    let [a, b] = self.m.edges[e];
                    eprintln!(
                        "over l{l} {:?} {:?}-{:?} {:?}: len {:.3} vclr {:.3} {:.3} over {:.3} nets {:?} vias {:?} {:?}",
                        self.m.xy[a], self.m.kind[a], self.m.kind[b], self.m.xy[b], self.m.elen[e], self.vclr(a, l), self.vclr(b, l), self.overflow(l, e, None),
                        cs.iter().map(|c| (&self.m.net_names[c.1 as usize], (c.0 * 1000.0).round() / 1000.0)).collect::<Vec<_>>(),
                        self.vias[a].map(|n| &self.m.net_names[n as usize]), self.vias[b].map(|n| &self.m.net_names[n as usize])
                    );
                }
                Some(((l, e), cs.iter().map(|c| c.1).collect()))
            })
            .collect();
        let crossing = tris.iter().flat_map(|(_, ns)| ns.chunks(2).map(|x| (x[0].min(x[1]), x[0].max(x[1])))).collect();
        let mut tris = tris;
        tris.extend(self.lassos());
        let mut nets = HashSet::default();
        for (_, ns) in tris.iter().chain(edges.iter()) {
            nets.extend(ns.iter().map(|&n| n as usize));
        }
        // a via at an end takes the room as the wires do, and its net yields too: a wire alone between two vias of
        // another net had nobody to make way for it
        let via = |v: usize| self.vias[v].filter(|&n| !self.stitch.contains(&(v, n))).map(|n| n as usize);
        for &((_, e), _) in &edges {
            nets.extend(self.m.edges[e].into_iter().filter_map(via));
        }
        let mut cuts = Vec::new();
        for ci in 0..self.cut_nets.len() {
            let over = self.cut_over(ci);
            if over <= 1e-9 {
                continue;
            }
            if std::env::var("RB_DEBUG_OVER").is_ok() {
                let c = &self.cutset.cuts[ci];
                let (u, v) = (c.u as usize, c.v as usize);
                eprintln!(
                    "cut l{} {:?} {:?}-{:?} {:?}: len {:.3} free {:.3} need {:.3} over {:.3} tris {} nets {:?}",
                    c.l, self.m.xy[u], self.m.kind[u], self.m.kind[v], self.m.xy[v], c.len, self.cut_free[ci], self.cut_need[ci], over, c.steps.len(),
                    self.cut_nets[ci].iter().map(|&n| &self.m.net_names[n as usize]).collect::<Vec<_>>()
                );
            }
            nets.extend(self.cut_nets[ci].iter().map(|&n| n as usize));
            nets.extend([self.cutset.cuts[ci].u, self.cutset.cuts[ci].v].into_iter().filter_map(|v| via(v as usize)));
            cuts.push(ci);
        }
        Conflicts { tris: tris.into_iter().map(|x| x.0).collect(), crossing, edges: edges.into_iter().map(|x| x.0).collect(), cuts, nets }
    }

    /// Wires that pass their own run's end vertex again with a foreign wire between them and it (out of a via
    /// and back round it, another net's wire in the gap): such a lasso is no crossing on the mesh, but the
    /// rubber band starts at that vertex and cannot hold the other wire inside its wrap there, so it is
    /// counted as a crossing at the triangle by that edge, of both nets.
    fn lassos(&self) -> Vec<((usize, usize), Vec<u32>)> {
        let mut out = Vec::new();
        for (net, paths) in self.paths.iter().enumerate() {
            for st in paths {
                let vs: Vec<usize> = (0..st.len()).filter(|&k| matches!(st[k], S::V { .. })).collect();
                for w in vs.windows(2) {
                    let (S::V { v: v0, .. }, S::V { v: v1, .. }) = (st[w[0]], st[w[1]]) else { continue };
                    for s in &st[w[0] + 1..w[1]] {
                        let S::E { l, e, key, .. } = *s else { continue };
                        let [a, b] = self.m.edges[e as usize];
                        let k = key_f(key);
                        for end in [v0 as usize, v1 as usize] {
                            if a != end && b != end {
                                continue;
                            }
                            let between: Vec<u32> = self.crossings[self.ie(l as usize, e as usize)]
                                .iter()
                                .filter(|c| c.1 as usize != net && if a == end { c.0 < k } else { c.0 > k })
                                .map(|c| c.1)
                                .collect();
                            if !between.is_empty() {
                                let t = self.m.edge_tris[e as usize].iter().flatten().copied().next().unwrap();
                                let mut ns = between;
                                ns.push(net as u32);
                                out.push(((l as usize, t), ns));
                            }
                        }
                    }
                }
            }
        }
        out
    }

    /// Warm start: carries over net paths from the routing of the parent placement (another mesh of the same
    /// board). Vertices are matched by exact coordinates, edges by vertex pair, triangles by
    /// triple; a net is carried over only if everything is found. Nets on moved parts and those hit by
    /// the triangulation rebuild are not carried over — `run` reroutes them. Returns the number of
    /// nets carried over.
    pub fn warm(&mut self, parent: &Router) -> usize {
        let m = self.m.clone();
        let pm = &parent.m;
        if pm.net_names != m.net_names || pm.layers != m.layers {
            return 0;
        }
        let key = |p: Pt| (p[0].to_bits(), p[1].to_bits());
        let vnew: HashMap<(u64, u64), usize> = m.xy.iter().enumerate().map(|(i, &p)| (key(p), i)).collect();
        // a vertex is the same only with the same copper: a part flipped in place keeps the points of its pads,
        // not their layers
        let copper = |mm: &crate::mesh::Mesh, v: usize| ([mm.owner[v], mm.owner2[v]].map(|o| o.map(|o| mm.pads[o].layers)), mm.bare[v]);
        let vmap: Vec<Option<usize>> = pm.xy.iter().enumerate().map(|(i, &p)| vnew.get(&key(p)).copied().filter(|&v| pm.kind[i] == m.kind[v] && copper(pm, i) == copper(&m, v))).collect();
        let enew: HashMap<(usize, usize), usize> = m.edges.iter().enumerate().map(|(i, e)| ((e[0].min(e[1]), e[0].max(e[1])), i)).collect();
        let tri_of = |t: usize| -> Option<usize> {
            let mut vs = [vmap[pm.tris[t][0]]?, vmap[pm.tris[t][1]]?, vmap[pm.tris[t][2]]?];
            vs.sort_unstable();
            let e = *enew.get(&(vs[0], vs[1]))?;
            m.edge_tris[e].iter().flatten().copied().find(|&nt| {
                let mut ws = m.tris[nt];
                ws.sort_unstable();
                ws == vs
            })
        };
        let map_s = |s: &S| -> Option<S> {
            Some(match *s {
                S::V { l, v, ready } => S::V { l, v: vmap[v as usize]? as u32, ready },
                S::E { l, e, key, t } => {
                    let [a, b] = pm.edges[e as usize];
                    let (na, nb) = (vmap[a]?, vmap[b]?);
                    let ne = *enew.get(&(na.min(nb), na.max(nb)))?;
                    let k = if m.edges[ne][0] == na { key } else { (1.0 - key_f(key)).to_bits() };
                    S::E { l, e: ne as u32, key: k, t: tri_of(t as usize)? as u32 }
                }
            })
        };
        let mut moved = 0;
        for &net in &parent.nets {
            if parent.failed.contains(&net) || parent.paths[net].is_empty() {
                continue;
            }
            let mut out = Vec::new();
            let ok = parent.paths[net].iter().zip(&parent.path_tris[net]).all(|(st, ts)| {
                let mut p = Vec::with_capacity(st.len());
                for (s, t) in st.iter().zip(ts) {
                    let Some(ns) = map_s(s) else { return false };
                    let nt = match t {
                        None => None,
                        Some(t) => match tri_of(*t as usize) {
                            Some(x) => Some(x),
                            None => return false,
                        },
                    };
                    p.push((ns, nt));
                }
                out.push(p);
                true
            });
            if !ok {
                continue;
            }
            for p in &out {
                self.commit(net, p);
            }
            self.warm_clean.insert(net);
            moved += 1;
        }
        moved
    }

    fn routed(&self) -> Routed {
        Routed {
            crossings: self.crossings.clone(),
            chords: self.chords.clone(),
            vias: self.vias.clone(),
            paths: self.paths.clone(),
            path_tris: self.path_tris.clone(),
            stitch: self.stitch.clone(),
        }
    }

    /// The routing put back as it was; the contents of the cuts are left as they are (`refresh_cuts`).
    fn lay(&mut self, x: Routed) {
        (self.crossings, self.chords, self.vias) = (x.crossings, x.chords, x.vias);
        (self.paths, self.path_tris, self.stitch) = (x.paths, x.path_tris, x.stitch);
        self.live = Live::default();
    }

    /// The cut test of the routing as it is: `test`'s, or the one of the same routing tested before.
    pub(crate) fn checked(&self, test: impl FnOnce() -> crate::theory::CutReport) -> crate::theory::CutReport {
        let now = self.routed();
        let kept = self.checked.lock().unwrap().iter().find(|(r, _)| r.same(&now)).map(|x| x.1.clone());
        if let Some(rep) = kept {
            if rb_check() {
                let (a, b) = (format!("{rep:?}"), format!("{:?}", test()));
                if a != b {
                    eprintln!("check: stale cut test: kept {a}, now {b}");
                }
            }
            return rep;
        }
        let rep = test();
        let mut known = self.checked.lock().unwrap();
        if known.len() >= CHECKED {
            known.remove(0);
        }
        known.push((now, rep.clone()));
        rep
    }

    fn snapshot(&self) -> Snapshot {
        Snapshot {
            crossings: self.crossings.clone(),
            chords: self.chords.clone(),
            vias: self.vias.clone(),
            paths: self.paths.clone(),
            path_tris: self.path_tris.clone(),
            cut_need: self.cut_need.clone(),
            cut_free: self.cut_free.clone(),
            cut_room: self.cut_room.clone(),
            cut_nets: self.cut_nets.clone(),
            stitch: self.stitch.clone(),
        }
    }

    fn restore(&mut self, s: Snapshot) {
        self.crossings = s.crossings;
        self.chords = s.chords;
        self.vias = s.vias;
        self.paths = s.paths;
        self.path_tris = s.path_tris;
        self.cut_need = s.cut_need;
        self.cut_free = s.cut_free;
        self.cut_room = s.cut_room;
        self.cut_nets = s.cut_nets;
        self.stitch = s.stitch;
        self.live = Live::default();
    }

    pub fn run(&mut self, log: &mut dyn FnMut(&str)) -> HashSet<usize> {
        let signals: Vec<usize> = self.nets.iter().copied().filter(|&n| !self.pour[n]).collect();
        let pours: Vec<usize> = self.nets.iter().copied().filter(|&n| self.pour[n]).collect();
        let all = self.nets.clone();
        self.find_impossible(log);
        let mut failed: HashSet<usize> = self.impossible.clone();
        for (phase, nets) in [("signals", signals), ("pour", pours), ("all", all)] {
            if nets.is_empty() {
                continue;
            }
            let todo: Vec<usize> = if phase == "all" {
                let c = self.conflicts();
                if c.is_empty() && failed.is_subset(&self.impossible) {
                    break;
                }
                nets.iter().copied().filter(|n| (c.nets.contains(n) || failed.contains(n)) && !self.impossible.contains(n)).collect()
            } else {
                nets.iter().copied().filter(|n| !self.warm_clean.contains(n)).collect()
            };
            if !self.negotiate(phase, &nets, todo, &mut failed, log) {
                return failed;
            }
        }
        if std::env::var("RB_DUMP_NET").is_ok() {
            self.dump_net(&std::env::var("RB_DUMP_NET").unwrap());
        }
        self.straighten(log);
        self.oracle(&mut failed, log);
        self.undo_detours(&failed, log);
        self.tidy_vias(&failed, log);
        self.drop_loops(log);
        self.drop_crossing(&mut failed, log);
        self.drop_unsafe(&mut failed, log);
        self.refit(&mut failed, log);
        self.failed = failed.clone();
        failed
    }

    /// Nets no routing of the others lets through: a connection every way of which passes a gap between fixed copper
    /// (pads, the board edge) its wire alone does not fit (`alone_short`), searched for on the board without the other
    /// nets (their vias bar sites only as long as they stand). Negotiation cannot clear such an overflow; the net
    /// would hold every phase to its last iteration and be ripped up by the cut test in the end (`drop_unsafe`).
    fn find_impossible(&mut self, log: &mut dyn FnMut(&str)) {
        let mut bare = self.clone();
        for n in 0..bare.paths.len() {
            bare.ripup(n);
        }
        bare.strict = true;
        for n in self.nets.clone() {
            if !bare.route_net(n) {
                log(&format!("impossible: {} (a connection's every way passes a gap its wire alone does not fit)", self.m.net_names[n]));
                self.impossible.insert(n);
            }
            bare.ripup(n);
        }
    }

    /// Crossings (and lassos) the negotiation could not resolve: no geometry separates two crossing wires, so such a
    /// topology is not a routing. Of the nets still crossing, the one in most crossings (then the shorter)
    /// is ripped up and reported failed, until none cross (as Freerouting leaves a connection unrouted
    /// rather than shorting it).
    fn drop_crossing(&mut self, failed: &mut HashSet<usize>, log: &mut dyn FnMut(&str)) {
        loop {
            let mut cnt: HashMap<usize, usize> = HashMap::default();
            for cs in &self.chords {
                for a in 0..cs.len() {
                    for b in a + 1..cs.len() {
                        if cs[a].0 != cs[b].0 && chords_cross(cs[a].1, cs[a].2, cs[b].1, cs[b].2) {
                            *cnt.entry(cs[a].0 as usize).or_default() += 1;
                            *cnt.entry(cs[b].0 as usize).or_default() += 1;
                        }
                    }
                }
            }
            for (_, ns) in self.lassos() {
                for n in ns {
                    *cnt.entry(n as usize).or_default() += 1;
                }
            }
            let Some(net) = cnt
                .iter()
                .max_by(|x, y| x.1.cmp(y.1).then(self.net_length(*y.0).total_cmp(&self.net_length(*x.0))).then(y.0.cmp(x.0)))
                .map(|x| *x.0)
            else {
                break;
            };
            log(&format!("unresolved crossings: {} ripped up ({} crossings)", self.m.net_names[net], cnt[&net]));
            self.ripup(net);
            failed.insert(net);
        }
    }

    /// Cuts still unsafe after the oracle (with our additions): their content does not fit, so the
    /// topology is not a routing there. Of the nets across such cuts, the one in most of them (then the
    /// shorter) is ripped up and reported failed, until every cut is safe.
    fn drop_unsafe(&mut self, failed: &mut HashSet<usize>, log: &mut dyn FnMut(&str)) {
        loop {
            let rep = crate::theory::check(self);
            let mut cnt: HashMap<usize, usize> = HashMap::default();
            for cut in rep.cuts.iter().filter(|c| c.short_add) {
                let mut ns = cut.nets.clone();
                ns.sort_unstable();
                ns.dedup();
                for n in ns {
                    *cnt.entry(n).or_default() += 1;
                }
            }
            let Some(net) = cnt
                .iter()
                .max_by(|x, y| x.1.cmp(y.1).then(self.net_length(*y.0).total_cmp(&self.net_length(*x.0))).then(y.0.cmp(x.0)))
                .map(|x| *x.0)
            else {
                break;
            };
            log(&format!("unsafe cuts: {} ripped up ({} cuts)", self.m.net_names[net], cnt[&net]));
            self.ripup(net);
            failed.insert(net);
        }
    }

    /// Failed nets put back: with the nets that conflicted off the board the rest is a clean routing, and each failed
    /// net in turn is routed on it, those it conflicts with yielding (a negotiation of its own); what still conflicts
    /// is ripped up as before, and the result kept when fewer nets fail. A net is tried again only on a
    /// board changed since, until none gets on.
    fn refit(&mut self, failed: &mut HashSet<usize>, log: &mut dyn FnMut(&str)) {
        let n0 = failed.len();
        // the nets to try, and how many in a row were tried on the board as it is
        let mut todo: std::collections::VecDeque<usize> = self.nets.iter().copied().filter(|n| failed.contains(n) && !self.impossible.contains(n)).collect();
        let mut idle = 0;
        while idle < todo.len() {
            let n = todo.pop_front().unwrap();
            let snap = self.snapshot();
            let mut f = failed.clone();
            if !self.negotiate("refit", &[n], vec![n], &mut f, log) {
                return;
            }
            self.straighten(log);
            self.drop_crossing(&mut f, log);
            self.drop_unsafe(&mut f, log);
            log(&format!("refit {}: failed {} -> {}", self.m.net_names[n], failed.len(), f.len()));
            if f.len() < failed.len() {
                *failed = f;
                idle = 0;
                todo.retain(|x| failed.contains(x));
                let new: Vec<usize> = self.nets.iter().copied().filter(|x| failed.contains(x) && !self.impossible.contains(x) && !todo.contains(x)).collect();
                todo.extend(new);
            } else {
                self.restore(snap);
                todo.push_back(n);
                idle += 1;
            }
        }
        log(&format!("refit: failed {n0} -> {}", failed.len()));
    }

    /// The theory's cut test as the oracle of negotiation: cuts whose content does not fit (with our
    /// additions) raise the history of the mesh edges they cross, their nets are rerouted, and the
    /// negotiation goes on (ORACLE_ROUNDS rounds). The best state is kept. A round
    /// that does not better the state still counts: the history it raised can clear the cut in the next.
    fn oracle(&mut self, failed: &mut HashSet<usize>, log: &mut dyn FnMut(&str)) {
        let rounds = ORACLE_ROUNDS;
        let mut best: Option<((usize, usize, usize, usize), Snapshot, HashSet<usize>)> = None;
        for round in 0..=rounds {
            let rep = crate::theory::check(self);
            let bad: Vec<&crate::theory::BadCut> = rep.cuts.iter().filter(|c| c.short_add).collect();
            let c = self.conflicts();
            let score = (failed.len(), c.tris.len(), c.edges.len() + c.cuts.len(), bad.len());
            log(&format!("oracle round {round}: unsafe cuts {} (worst {:.3}), crossings {}, overflow+cuts {}, failed {}", bad.len(), rep.worst_add, score.1, score.2, score.0));
            if best.as_ref().is_none_or(|b| score < b.0) {
                best = Some((score, self.snapshot(), failed.clone()));
            }
            if bad.is_empty() || round == rounds {
                break;
            }
            let mut nets: Vec<usize> = Vec::new();
            // a wire across the cut crosses an edge of a triangle the cut runs through
            let add = 2.0 * (round + 1) as f64;
            for cut in &bad {
                let mut es: Vec<usize> = self.seg_tris(cut.pv, cut.q).into_iter().flat_map(|t| self.m.tri_edges[t]).collect();
                es.sort_unstable();
                es.dedup();
                for e in es {
                    let i = self.ie(cut.l, e);
                    self.hist_e[i] += add;
                }
                nets.extend(cut.nets.iter().copied());
                // a via at an end of the cut can go elsewhere too: it pays for the history of these edges
                nets.extend(self.vias[cut.pv].map(|n| n as usize));
                let far = self.seg_tris(cut.pv, cut.q).into_iter().flat_map(|t| self.m.tris[t]).find(|&v| dist(self.m.xy[v], cut.q) < 1e-6);
                nets.extend(far.and_then(|v| self.vias[v]).map(|n| n as usize));
            }
            nets.extend(c.nets.iter().copied());
            nets.extend(failed.iter().copied());
            nets.sort_unstable();
            nets.dedup();
            let all = self.nets.clone();
            if !self.negotiate("oracle", &all, nets, failed, log) {
                return;
            }
            self.straighten(log);
        }
        if let Some((score, snap, f)) = best {
            log(&format!("oracle: best state (unsafe cuts {}, crossings {}, overflow+cuts {}, failed {})", score.3, score.1, score.2, score.0));
            self.restore(snap);
            *failed = f;
        }
    }

    /// The copper built and checked (`check::copper`) and the pours round it (`crate::pour`); where the copper
    /// misses a clearance, or a thermal relief is short of spokes, the history of the edges round the place
    /// goes up and the nets there are routed again (at a starved pad: the other nets' copper where its spokes
    /// would run), as the oracle does for unsafe cuts (`HOLD_ROUNDS` rounds), the vias tidied after each. The
    /// best state is kept (fewest failed nets, then places and starved pads, then vias), with its copper.
    pub fn hold(&mut self, b: &crate::board::Board, log: &mut dyn FnMut(&str)) -> crate::theory::Finished {
        let mut failed = self.failed.clone();
        let mut best: Option<((usize, usize, usize), Snapshot, HashSet<usize>, crate::theory::Finished)> = None;
        for round in 0..=HOLD_ROUNDS {
            let f = crate::theory::Finished::new(self, b);
            let score = (failed.len(), f.places.len() + f.starved.len(), self.vias.iter().flatten().count());
            log(&format!("hold round {round}: places {}, starved {}, failed {}", f.places.len(), f.starved.len(), score.0));
            let done = score.1 == 0 || round == HOLD_ROUNDS;
            // (layer, centre, radius, nets to route again)
            let mut spots: Vec<(usize, Pt, f64, Vec<usize>)> = f.places.iter().map(|pl| (pl.l, pl.p, HOLD_R, pl.nets.iter().flatten().copied().collect())).collect();
            // (layer, axis, half width, nets to route again)
            let mut lanes: Vec<(usize, [Pt; 2], f64, Vec<usize>)> = Vec::new();
            // (layer, net, island, what for the log)
            let mut stitch: Vec<(usize, usize, Vec<Pt>, String)> = Vec::new();
            for s in &f.starved {
                let (p, z) = (&b.pads[s.pad], &b.zones[s.zone]);
                let Some(l) = self.m.layers.iter().position(|x| *x == s.layer) else { continue };
                let own = self.m.net_names.iter().position(|n| *n == p.net);
                // the lanes of its spokes that do not reach the pour: the other nets' copper across them (a
                // spoke and its clearance each side), not all round the pad, where wires to its neighbours pass
                let half = z.pad(s.pad).2 / 2.0 + z.clearance;
                for &[a, q] in &s.blocked {
                    let mut nets: Vec<usize> = f
                        .tracks
                        .iter()
                        .filter(|t| t.layer == l && Some(t.net) != own && crate::check::axis(t).windows(2).any(|w| seg_seg_dist(a, q, w[0], w[1]) < half + t.width / 2.0))
                        .map(|t| t.net)
                        .collect();
                    nets.extend(self.vias.iter().enumerate().filter_map(|(v, n)| n.map(|n| n as usize).filter(|&n| Some(n) != own && seg_dist(self.m.xy[v], a, q) < half + self.via_dia(v, n) / 2.0)));
                    lanes.push((l, [a, q], half, nets));
                }
                // a piece of pour cut off from the rest: the other nets' copper along its edge
                for ring in &s.islands {
                    let x = bbox(ring);
                    let c = [(x[0] + x[2]) / 2.0, (x[1] + x[3]) / 2.0];
                    let edge = z.clearance + z.min_thickness;
                    let near = |a: Pt, q: Pt, w: f64| (0..ring.len()).any(|k| seg_seg_dist(a, q, ring[k], ring[(k + 1) % ring.len()]) < edge + w / 2.0);
                    let mut ns: Vec<usize> = f
                        .tracks
                        .iter()
                        .filter(|t| t.layer == l && Some(t.net) != own && crate::check::axis(t).windows(2).any(|w| near(w[0], w[1], t.width)))
                        .map(|t| t.net)
                        .collect();
                    ns.extend(self.vias.iter().enumerate().filter_map(|(v, n)| n.map(|n| n as usize).filter(|&n| Some(n) != own && near(self.m.xy[v], self.m.xy[v], self.via_dia(v, n)))));
                    spots.push((l, c, dist(c, [x[0], x[1]]) + edge, ns));
                    if let Some(net) = own {
                        stitch.push((l, net, ring.clone(), format!("{} ({}.{})", p.net, p.reference, p.num)));
                    }
                }
            }
            if best.as_ref().is_none_or(|b| score < b.0) {
                best = Some((score, self.snapshot(), failed.clone(), f));
            }
            if done {
                break;
            }
            for (l, net, ring, what) in stitch {
                if let Some(v) = self.stitch_island(b, l, net, &ring) {
                    log(&format!("hold: stitching via of {what} at {:.3},{:.3}", self.m.xy[v][0], self.m.xy[v][1]));
                }
            }
            let add = 2.0 * (round + 1) as f64;
            let mut nets: Vec<usize> = Vec::new();
            for (l, c, rad, ns) in spots {
                for t in 0..self.m.tris.len() {
                    if self.m.tris[t].iter().any(|&v| dist(self.m.xy[v], c) < rad) {
                        for e in self.m.tri_edges[t] {
                            let i = self.ie(l, e);
                            self.hist_e[i] += add;
                        }
                    }
                }
                nets.extend(ns.into_iter().filter(|&n| !self.pour[n]));
            }
            for (l, [a, q], half, ns) in lanes {
                for e in 0..self.m.edges.len() {
                    let [u, v] = self.m.edges[e];
                    if seg_seg_dist(a, q, self.m.xy[u], self.m.xy[v]) < half {
                        let i = self.ie(l, e);
                        self.hist_e[i] += add;
                    }
                }
                nets.extend(ns.into_iter().filter(|&n| !self.pour[n]));
            }
            nets.sort_unstable();
            nets.dedup();
            let all = self.nets.clone();
            if !self.negotiate("hold", &all, nets, &mut failed, log) {
                break;
            }
            self.straighten(log);
            self.drop_crossing(&mut failed, log);
            self.drop_unsafe(&mut failed, log);
            self.tidy_vias(&failed, log);
            self.drop_loops(log);
        }
        let (score, snap, f, built) = best.unwrap();
        log(&format!("hold: best state (places and starved {}, failed {}, vias {})", score.1, score.0, score.2));
        self.restore(snap);
        self.failed = f;
        self.connect_rest(b, built, log)
    }

    /// The connections of the failed nets that fit beside the finished routing, laid (`lay_clean`): a net that finds
    /// no room at one of its pads is ripped up whole, and the rest of it need not stay so. Nothing else moves; what
    /// brings a new place or a starved pad into the copper comes off again. A net laid whole has not failed.
    fn connect_rest(&mut self, b: &crate::board::Board, built: crate::theory::Finished, log: &mut dyn FnMut(&str)) -> crate::theory::Finished {
        let mut nets: Vec<usize> = self.failed.iter().copied().collect();
        // the widest spread first: small nets find room in what is left
        nets.sort_unstable_by_key(|&n| (std::cmp::Reverse(self.net_pads[n].len()), n));
        let all: usize = nets.iter().map(|&n| self.unconnected(n)).sum();
        let snap = self.snapshot();
        for &n in &nets {
            self.lay_clean(n);
        }
        let mut out = None;
        while nets.iter().any(|&n| !self.paths[n].is_empty()) {
            let f = crate::theory::Finished::new(self, b);
            if f.places.len() + f.starved.len() <= built.places.len() + built.starved.len() {
                out = Some(f);
                break;
            }
            let near = |p: Pt, r: &Router| -> HashSet<usize> { (0..r.m.tris.len()).filter(|&t| r.m.tris[t].iter().any(|&v| dist(r.m.xy[v], p) < HOLD_R)).collect() };
            let mut spots: Vec<(usize, HashSet<usize>)> = f.places.iter().filter(|x| !built.places.iter().any(|y| y.l == x.l && y.nets == x.nets && dist(x.p, y.p) < HOLD_R)).map(|x| (x.l, near(x.p, self))).collect();
            for s in f.starved.iter().filter(|x| !built.starved.iter().any(|y| y.pad == x.pad && y.zone == x.zone)) {
                spots.extend(self.m.layers.iter().position(|x| *x == s.layer).map(|l| (l, near(b.pads[s.pad].pos, self))));
            }
            let off: usize = nets.iter().map(|&n| spots.iter().map(|(l, ts)| self.take_off(n, *l, ts)).sum::<usize>()).sum();
            if off == 0 {
                break;
            }
        }
        if out.is_none() {
            self.restore(snap);
        }
        self.failed = nets.iter().copied().filter(|&n| self.unconnected(n) > 0).collect();
        if !nets.is_empty() {
            log(&format!("connect rest: of {all} connections of the {} failed nets {} left", nets.len(), nets.iter().map(|&n| self.unconnected(n)).sum::<usize>()));
        }
        out.unwrap_or(built)
    }

    /// The pads of net `net` and the free vertices its wires stop at, in the pieces its wires join them into.
    fn pieces(&self, net: usize) -> Vec<Vec<usize>> {
        let mut out: Vec<Vec<usize>> = self.net_pads[net].iter().map(|&p| vec![self.m.pads[p].center]).collect();
        for st in &self.paths[net] {
            let mut one: Vec<usize> = st.iter().filter_map(|s| if let S::V { v, .. } = *s { Some(v as usize) } else { None }).collect();
            out.retain(|p| {
                let on = p.iter().any(|v| one.contains(v));
                if on {
                    one.extend(p);
                }
                !on
            });
            one.sort_unstable();
            one.dedup();
            out.push(one);
        }
        out
    }

    /// Connections of net `net` that its wires do not make.
    pub fn unconnected(&self, net: usize) -> usize {
        self.pieces(net).len().saturating_sub(1)
    }

    /// Net `net` laid as far as it goes without a conflict: from each of its pieces in turn the cheapest way to
    /// another, as long as that way is clear; then what makes a cut unsafe comes off.
    fn lay_clean(&mut self, net: usize) {
        let was = (self.p_cross, self.p_over, self.strict);
        // a conflict costs more than any way round
        (self.p_cross, self.p_over, self.strict) = (1e6, 1e6, true);
        let count = |c: &Conflicts| (c.tris.len(), c.edges.len(), c.cuts.len());
        let before = count(&self.conflicts());
        // pieces the cheapest way out of which is not clear
        let mut shut: HashSet<usize> = HashSet::default();
        loop {
            let mut ps = self.pieces(net);
            ps.retain(|p| !p.iter().any(|v| shut.contains(v)));
            ps.sort_unstable_by_key(|p| (std::cmp::Reverse(p.len()), p[0]));
            if ps.len() < 2 {
                break;
            }
            let ends = |p: &[usize], ready: bool| -> Vec<S> {
                let on = |v: usize, l: usize| self.m.kind[v] != Kind::Center || self.m.pads[self.m.owner[v].unwrap()].on(l);
                p.iter().flat_map(|&v| (0..self.nl).filter(move |&l| on(v, l)).map(move |l| S::V { l: l as u8, v: v as u32, ready })).collect()
            };
            let (sources, targets) = (ends(&ps[0], true), ps[1..].iter().flat_map(|p| ends(p, false)).collect::<Vec<_>>());
            let snap = self.snapshot();
            let clear = match self.route_connection(net, &sources, &targets) {
                Some(path) => {
                    self.commit(net, &path);
                    count(&self.conflicts()) == before
                }
                None => false,
            };
            if !clear {
                self.restore(snap);
                shut.insert(ps[0][0]);
            }
        }
        (self.p_cross, self.p_over, self.strict) = was;
        self.straighten(&mut |_| {});
        loop {
            let rep = crate::theory::check(self);
            let spots: Vec<(usize, HashSet<usize>)> = rep.cuts.iter().filter(|c| c.short_add).map(|c| (c.l, self.seg_tris(c.pv, c.q).into_iter().collect())).collect();
            if spots.is_empty() || spots.iter().map(|(l, ts)| self.take_off(net, *l, ts)).sum::<usize>() == 0 {
                break;
            }
        }
    }

    /// The paths of net `net` through the triangles `ts` on layer `l`, or with a via at one of their vertices, taken
    /// off, and those left hanging on them with an end at no pad. Returns how many.
    fn take_off(&mut self, net: usize, l: usize, ts: &HashSet<usize>) -> usize {
        let mut paths: Vec<Vec<(S, Option<usize>)>> = self.paths[net].iter().zip(&self.path_tris[net]).map(|(st, pt)| st.iter().copied().zip(pt.iter().map(|t| t.map(|t| t as usize))).collect()).collect();
        let n0 = paths.len();
        let vs: HashSet<usize> = ts.iter().flat_map(|&t| self.m.tris[t]).collect();
        paths.retain(|p| {
            !p.iter().any(|&(s, t)| t.is_some_and(|t| s.layer() == l && ts.contains(&t)) || matches!(s, S::V { v, .. } if self.m.kind[v as usize] == Kind::Site && vs.contains(&(v as usize))))
        });
        if paths.len() == n0 {
            return 0;
        }
        while let Some(k) = (0..paths.len()).find(|&k| {
            [paths[k][0].0, paths[k][paths[k].len() - 1].0].iter().any(|e| {
                let S::V { v, .. } = *e else { return false };
                self.m.kind[v as usize] == Kind::Site && !paths.iter().enumerate().any(|(j, p)| j != k && p.iter().any(|(s, _)| matches!(*s, S::V { v: x, .. } if x == v)))
            })
        }) {
            paths.remove(k);
        }
        self.ripup(net);
        for p in &paths {
            self.commit(net, p);
        }
        n0 - paths.len()
    }

    /// Detours undone: of the nets longest beyond their way on the empty board, each in turn laid that way
    /// first, the wires in it lifted and routed again after it; kept when nothing fails, no conflict or unsafe
    /// cut is added, and the copper of them all (a via at `via_worth`) falls.
    fn undo_detours(&mut self, failed: &HashSet<usize>, log: &mut dyn FnMut(&str)) {
        let unsafe_cuts = |r: &Router| crate::theory::check(r).cuts.iter().filter(|c| c.short_add).count();
        let score = |c: &Conflicts| (c.tris.len(), c.edges.len() + c.cuts.len());
        // each net alone on the empty board: its length and the triangles of its way
        let f = self.empty_board();
        // each on a copy of the empty board of its own, all at once
        let mut alone: Vec<(f64, Vec<(usize, usize)>)> = vec![(0.0, Vec::new()); self.paths.len()];
        let ways: Vec<(usize, Option<Laid>, (f64, Vec<(usize, usize)>))> = {
            use rayon::prelude::*;
            self.nets
                .par_iter()
                .filter(|&&n| !self.pour[n] && !failed.contains(&n))
                .map(|&n| {
                    let mut f = f.clone();
                    if !f.route_net(n) {
                        return (n, None, (0.0, Vec::new()));
                    }
                    let way = f.paths[n].iter().zip(&f.path_tris[n]).flat_map(|(st, ts)| st.iter().zip(ts).filter_map(|(s, t)| t.map(|t| (s.layer(), t as usize)))).collect();
                    (n, Some((f.paths[n].clone(), f.path_tris[n].clone())), (f.net_length(n), way))
                })
                .collect()
        };
        let mut laid = HashMap::default();
        for (n, l, w) in ways {
            alone[n] = w;
            laid.insert(n, l);
        }
        *self.alone.lock().unwrap() = Some((f.empty_key(), laid));
        drop(f);
        let vias_of = |r: &Router, n: usize| r.vias.iter().filter(|&&x| x == Some(n as u32)).count();
        let cost = |r: &Router, ns: &[usize]| ns.iter().map(|&n| r.net_length(n) + r.p.via_worth * vias_of(r, n) as f64).sum::<f64>();
        let mut nets: Vec<(f64, usize)> = self.nets.iter().copied().filter(|&n| !alone[n].1.is_empty()).map(|n| (self.net_length(n) - alone[n].0, n)).filter(|x| x.0 > DETOUR_MIN).collect();
        nets.sort_by(|a, b| b.0.total_cmp(&a.0));
        nets.truncate(DETOURS);
        let mut c0 = score(&self.conflicts());
        let mut u0 = unsafe_cuts(self);
        let (mut kept, mut saved) = (0usize, 0.0f64);
        for (_, n) in nets {
            // the wires in its short way
            let mut lift: Vec<usize> = alone[n].1.iter().flat_map(|&(l, t)| self.chords[self.it(l, t)].iter().map(|c| c.0 as usize)).filter(|&x| x != n && !self.pour[x]).collect();
            lift.sort_unstable();
            lift.dedup();
            if lift.is_empty() || lift.len() > DETOUR_LIFT {
                continue;
            }
            let mut all = vec![n];
            all.extend(&lift);
            let before = cost(self, &all);
            let snap = self.snapshot();
            for &x in &all {
                self.ripup(x);
            }
            let ok = all.iter().all(|&x| self.route_net(x));
            let c1 = score(&self.conflicts());
            let gain = before - cost(self, &all);
            if ok && gain > 1e-6 && c1.0 <= c0.0 && c1.1 <= c0.1 {
                let u1 = unsafe_cuts(self);
                if u1 <= u0 {
                    (c0, u0) = (c1, u1);
                    kept += 1;
                    saved += gain;
                    continue;
                }
            }
            self.restore(snap);
        }
        log(&format!("undo detours: {kept} kept, {saved:.1} mm saved"));
    }

    /// Vias tidied after routing: each net through vias routed again among the others at raised via prices,
    /// kept at the price that gains most when it has fewer vias, no conflict or unsafe cut is added, and the
    /// copper it adds is under `via_worth` per via it drops. (The passage a via bars on every layer, 1.6 mm on
    /// two, is under the negotiation's price already and drops none; a via all but barred trades layer
    /// changes for crossings: the prices step up instead.)
    ///
    /// The cut test looks at the whole board and next to never finds a net tidied without conflicts at fault, so
    /// it is made once, for all of them. Where it finds unsafe cuts added, the first net to add them is looked for
    /// by halves; it takes its next best price, or stays as it was, and the nets after it are tidied anew.
    fn tidy_vias(&mut self, failed: &HashSet<usize>, log: &mut dyn FnMut(&str)) {
        /// A net tidied: its place in the order, the routing before it, how many of its prices were passed over,
        /// the vias it dropped and the copper it added.
        struct Step {
            at: usize,
            before: Routed,
            passed: usize,
            dropped: usize,
            added: f64,
        }
        let unsafe_cuts = |r: &Router| crate::theory::check(r).cuts.iter().filter(|c| c.short_add).count();
        let score = |c: &Conflicts| (c.tris.len(), c.edges.len() + c.cuts.len());
        let vias_of = |r: &Router, n: usize| r.vias.iter().filter(|&&x| x == Some(n as u32)).count();
        let mut nets: Vec<(usize, usize)> = self.nets.iter().copied().filter(|&n| !self.pour[n] && !failed.contains(&n)).map(|n| (vias_of(self, n), n)).filter(|x| x.0 > 0).collect();
        nets.sort_unstable_by(|a, b| b.cmp(a));
        let mut steps: Vec<Step> = Vec::new();
        let (mut from, mut passed) = (0, 0);
        loop {
            let mut c0 = score(&self.conflicts());
            for (at, &(v0, n)) in nets.iter().enumerate().skip(from) {
                let len0 = self.net_length(n);
                // the prices tried at once, each on a copy of the state of its own, kept with the state it leaves,
                // where it gains: the gain, the state, the vias left, the copper added, its conflicts
                let mut cands: Vec<(f64, Router, usize, f64, (usize, usize))> = {
                    use rayon::prelude::*;
                    (1..=TIDY_STEPS)
                        .into_par_iter()
                        .filter_map(|k| {
                            let mut r = self.clone();
                            r.ripup(n);
                            r.via_price = self.p.via_cost * (1u32 << k) as f64;
                            let ok = r.route_net(n);
                            r.via_price = self.p.via_cost;
                            let (v1, more) = (vias_of(&r, n), r.net_length(n) - len0);
                            let gain = (v0 as f64 - v1 as f64) * self.p.via_worth - more;
                            if !ok || v1 >= v0 || gain < 0.0 {
                                return None;
                            }
                            let c1 = score(&r.conflicts());
                            (c1.0 <= c0.0 && c1.1 <= c0.1).then_some((gain, r, v1, more, c1))
                        })
                        .collect()
                };
                cands.sort_by(|a, b| b.0.total_cmp(&a.0));
                let passed = std::mem::take(&mut passed);
                if let Some((_, r, v1, more, c1)) = cands.into_iter().nth(passed) {
                    c0 = c1;
                    steps.push(Step { at, before: self.routed(), passed, dropped: v0 - v1, added: more });
                    *self = r;
                }
            }
            let u = if steps.is_empty() { 0 } else { unsafe_cuts(self) };
            if u == 0 {
                break;
            }
            let last = self.routed();
            // (the cut test reads no cut contents: they wait for the state gone back to)
            let mut unsafe_before = |s: &Step| {
                self.lay(s.before.clone());
                unsafe_cuts(self)
            };
            let u0 = unsafe_before(&steps[0]);
            if u <= u0 {
                self.lay(last);
                break;
            }
            // the state before step `good` has no unsafe cut added, that before step `bad` (or the last) has
            let (mut good, mut bad) = (0, steps.len());
            while bad - good > 1 {
                let mid = (good + bad) / 2;
                if unsafe_before(&steps[mid]) <= u0 {
                    good = mid;
                } else {
                    bad = mid;
                }
            }
            steps.truncate(bad);
            let s = steps.pop().unwrap();
            self.lay(s.before);
            self.refresh_cuts();
            (from, passed) = (s.at, s.passed + 1);
        }
        let (dropped, added) = (steps.iter().map(|s| s.dropped).sum::<usize>(), steps.iter().map(|s| s.added).sum::<f64>());
        log(&format!("tidy vias: {} nets, {dropped} vias fewer, {added:.1} mm more", steps.len()));
    }

    /// Loops cut out of the paths: a path that comes to a via, changes layer, goes round there and back into the
    /// same via and goes on along the layer it came by. The search goes through a via only by changing layer, and
    /// where the way on past it was dearer than two changes it goes round like that; the loop joins nothing. Without
    /// it the via is not needed (unless another path of the net ends there), and the wire passes the free site next
    /// to it, on the shorter side: nothing else lies between, and a wire is narrower than the via that stood there.
    fn drop_loops(&mut self, log: &mut dyn FnMut(&str)) {
        let mut dropped = 0usize;
        for net in 0..self.paths.len() {
            while let Some((pi, i, j)) = self.find_loop(net) {
                self.cut_loop(net, pi, i, j);
                dropped += 1;
            }
        }
        while dropped > 0 && self.reduce_backtracks() > 0 {}
        log(&format!("drop loops: {dropped}"));
    }

    /// The first loop of the net's paths (`drop_loops`): the path, its state where it first comes to a via and the
    /// one where it last is there on the same layer.
    fn find_loop(&self, net: usize) -> Option<(usize, usize, usize)> {
        self.paths[net].iter().enumerate().find_map(|(pi, st)| {
            let at = |s: &S| match *s {
                S::V { l, v, .. } if self.m.kind[v as usize] == Kind::Site => Some((l, v)),
                _ => None,
            };
            st.iter().enumerate().find_map(|(i, s)| {
                let a = at(s)?;
                let j = st.iter().rposition(|x| at(x) == Some(a))?;
                (j > i + 1).then_some((pi, i, j))
            })
        })
    }

    /// The loop from state i to state j of a path cut out (`drop_loops`).
    fn cut_loop(&mut self, net: usize, pi: usize, i: usize, j: usize) {
        let S::V { l, v, .. } = self.paths[net][pi][i] else { unreachable!() };
        let mut paths: Vec<Vec<(S, Option<usize>)>> = self.paths[net].iter().zip(&self.path_tris[net]).map(|(st, pt)| st.iter().copied().zip(pt.iter().map(|t| t.map(|t| t as usize))).collect()).collect();
        let path = paths.remove(pi);
        self.ripup(net);
        for p in &paths {
            self.commit(net, p);
        }
        let used = self.vias[v as usize].is_some() || paths.iter().flatten().any(|(s, _)| matches!(*s, S::V { v: x, .. } if x == v));
        let past = if used || i == 0 || j + 1 == path.len() { None } else { self.pass_site(l as usize, v as usize, net, path[i - 1], path[j]) };
        let (head, tail) = (&path[..i], &path[j + 1..]);
        match past {
            Some(fan) => self.commit(net, &[head, &fan, tail].concat()),
            // the via stays: a path to it and one from it
            None => {
                if i > 0 {
                    self.commit(net, &[head, &[(path[i].0, None)]].concat());
                }
                if j + 1 < path.len() {
                    self.commit(net, &path[j..]);
                }
            }
        }
    }

    /// The states of a wire past the free site `v` in place of a stop there: next to it, across the edges on the
    /// shorter side between the triangle it comes by (`from`: the state before) and the one it leaves by (`to`).
    fn pass_site(&self, l: usize, v: usize, net: usize, from: (S, Option<usize>), to: (S, Option<usize>)) -> Option<Vec<(S, Option<usize>)>> {
        let m = &self.m;
        let (t_in, t_out) = (from.1?, to.1?);
        if t_in == t_out {
            return Some(Vec::new());
        }
        let side = |first: usize| {
            let (mut t, mut e) = (t_in, first);
            let mut fan = Vec::new();
            loop {
                t = m.other_tri(e, t)?;
                if self.blocked(t, l, net) || fan.len() > m.vert_tris[v].len() {
                    return None;
                }
                let ks = self.crossings[self.ie(l, e)].iter().map(|c| c.0);
                let key = if m.edges[e][0] == v { ks.fold(1.0, f64::min) / 2.0 } else { (1.0 + ks.fold(0.0, f64::max)) / 2.0 };
                fan.push((S::E { l: l as u8, e: e as u32, key: key.to_bits(), t: t as u32 }, Some(t)));
                if t == t_out {
                    return Some(fan);
                }
                e = m.tri_edges[t].iter().copied().find(|&x| x != e && m.edges[x].contains(&v))?;
            }
        };
        m.tri_edges[t_in].iter().copied().filter(|&e| m.edges[e].contains(&v)).filter_map(side).min_by_key(Vec::len)
    }

    /// A via of `net` in a piece of its pour on layer `l` that nothing else of the net reaches (`ring`), where on
    /// another layer it lands in the net's pour: the free site deepest in the piece, clear of other nets
    /// (`site_ok`) and of pads; none if the piece holds a stitching via already.
    fn stitch_island(&mut self, b: &Board, l: usize, net: usize, ring: &[Pt]) -> Option<usize> {
        let m = self.m.clone();
        if self.stitch.iter().any(|&(v, _)| in_ring(m.xy[v], ring)) {
            return None;
        }
        let name = &m.net_names[net];
        let poured = |q: Pt| {
            b.zones.iter().any(|z| {
                z.net == *name && z.layers.iter().any(|x| *x != m.layers[l]) && z.poly.iter().any(|pl| in_poly(q, pl))
            })
        };
        let r = self.via_d[net] / 2.0;
        let depth = |q: Pt| ring_dist(q, ring);
        let in_pad = |q: Pt| b.pads.iter().any(|p| p.shapes.values().any(|sh| sh.iter().any(|pl| in_ring(q, &pl[0]) || ring_dist(q, &pl[0]) < r)));
        let v = (0..m.xy.len())
            .filter(|&v| m.kind[v] == Kind::Site && self.vias[v].is_none() && in_ring(m.xy[v], ring) && depth(m.xy[v]) >= r && poured(m.xy[v]))
            .filter(|&v| !in_pad(m.xy[v]) && self.site_ok(v, net))
            .max_by(|&a, &c| depth(m.xy[a]).total_cmp(&depth(m.xy[c])))?;
        self.vias[v] = Some(net as u32);
        self.stitch.push((v, net as u32));
        self.refresh_cuts_at_verts(&[v]);
        Some(v)
    }

    /// Mesh triangles the segment from vertex c to point o runs through, in order.
    pub(crate) fn seg_tris(&self, c: usize, o: Pt) -> Vec<usize> {
        let m = &self.m;
        let pc = m.xy[c];
        let len = dist(pc, o);
        if len < 1e-12 {
            return Vec::new();
        }
        let d = [(o[0] - pc[0]) / len, (o[1] - pc[1]) / len];
        let side = |p: Pt| d[0] * (p[1] - pc[1]) - d[1] * (p[0] - pc[0]);
        let hit = |p: Pt, q: Pt| -> Option<(f64, f64)> {
            let e = [q[0] - p[0], q[1] - p[1]];
            let den = d[0] * e[1] - d[1] * e[0];
            if den.abs() < 1e-15 {
                return None;
            }
            let w = [p[0] - pc[0], p[1] - pc[1]];
            Some(((w[0] * e[1] - w[1] * e[0]) / den, (w[0] * d[1] - w[1] * d[0]) / den))
        };
        let mut t = None;
        for &tt in &m.vert_tris[c] {
            let i = m.tris[tt].iter().position(|&x| x == c).unwrap();
            let (a, b) = (m.xy[m.tris[tt][(i + 1) % 3]], m.xy[m.tris[tt][(i + 2) % 3]]);
            if side(a) <= 0.0 && side(b) >= 0.0 && (dot2(pc, [pc[0] + d[0], pc[1] + d[1]], a) > 0.0 || dot2(pc, [pc[0] + d[0], pc[1] + d[1]], b) > 0.0) {
                t = Some(tt);
                break;
            }
        }
        let Some(mut t) = t else { return Vec::new() };
        let mut out = vec![t];
        let mut s_in = 0.0;
        for _ in 0..100_000 {
            let mut best: Option<(f64, usize)> = None;
            for i in 0..3 {
                let (p, q) = (m.xy[m.tris[t][i]], m.xy[m.tris[t][(i + 1) % 3]]);
                if let Some((sx, u)) = hit(p, q) {
                    if (-1e-9..=1.0 + 1e-9).contains(&u) && sx > s_in + 1e-12 && best.is_none_or(|b| sx > b.0) {
                        best = Some((sx, i));
                    }
                }
            }
            let Some((sx, i)) = best else { break };
            if sx >= len - 1e-9 {
                break;
            }
            let e = m.tri_edges[t][i];
            let Some(t2) = m.other_tri(e, t) else { break };
            out.push(t2);
            s_in = sx;
            t = t2;
        }
        out
    }

    /// Straightening after negotiation: flips through empty points and backtracks removed.
    fn straighten(&mut self, log: &mut dyn FnMut(&str)) {
        let mut n = self.straighten_empty();
        // a backtrack (out through an edge and straight back) wraps nothing; removing it may expose
        // more empty bends
        while self.reduce_backtracks() > 0 {
            n += self.straighten_empty();
        }
        if rb_check() {
            self.check_paths();
            for d in self.index_drift().iter().take(20) {
                eprintln!("check: index drift: {d}");
            }
        }
        if let Ok(n) = std::env::var("RB_DUMP_NET") {
            self.dump_net(&n);
        }
        let c = self.conflicts();
        log(&format!("straighten: {n} flips; crossings {}, overflow edges {}, cuts {}", c.tris.len(), c.edges.len(), c.cuts.len()));
    }

    /// The history of the triangles and edges in a conflict grows, once for the place itself and once for all that
    /// touch it: with the place alone dearer the wire moved on by a triangle, to the same conflict at the first
    /// price, round and round it (the pins of a pair in turn at a USB socket: hundreds of iterations).
    fn remember(&mut self, c: &Conflicts) {
        let m = self.m.clone();
        let near = |vs: &[usize]| vs.iter().flat_map(|&v| m.vert_tris[v].iter().copied()).collect::<Vec<_>>();
        let mut tris: Vec<usize> = c.tris.iter().flat_map(|&(l, t)| near(&m.tris[t]).into_iter().map(move |x| (l, x))).map(|(l, x)| self.it(l, x)).collect();
        let mut edges: Vec<usize> = c.edges.iter().flat_map(|&(l, e)| near(&m.edges[e]).into_iter().flat_map(|t| m.tri_edges[t]).map(move |x| (l, x))).map(|(l, x)| self.ie(l, x)).collect();
        for x in [&mut tris, &mut edges] {
            x.sort_unstable();
            x.dedup();
        }
        tris.extend(c.tris.iter().map(|&(l, t)| self.it(l, t)));
        edges.extend(c.edges.iter().map(|&(l, e)| self.ie(l, e)));
        for i in tris {
            self.hist_t[i] += 1.0;
        }
        for i in edges {
            self.hist_e[i] += 1.0;
        }
        for &x in &c.crossing {
            *self.hist_x.entry(x).or_default() += 1.0;
        }
    }

    /// PathFinder negotiation of the phase's `nets` starting with `todo`, then of every net in a conflict (the
    /// phase's or not) and the phase's failed ones; the best state of the phase is kept.
    /// False: aborted (cost bound exceeded).
    fn negotiate(&mut self, phase: &str, nets: &[usize], mut todo: Vec<usize>, failed: &mut HashSet<usize>, log: &mut dyn FnMut(&str)) -> bool {
        (self.p_cross, self.p_over) = (P_CROSS, P_OVER);
        self.hist_x.clear();
        // best phase state: negotiation is not monotone, by the end it may drift away from an almost clean one
        let mut best: Option<((usize, usize, usize, f64), Snapshot, HashSet<usize>)> = None;
        let mut states: Vec<_> = Vec::new();
        let mut swing = 0;
        for it in 0..self.p.iters {
            for &n in &todo {
                self.ripup(n);
                if self.route_net(n) {
                    failed.remove(&n);
                } else {
                    failed.insert(n);
                }
            }
            self.respace();
            let c = self.conflicts();
            log(&format!(
                "{phase} iter {it}: crossings {}, overflow edges {}, cuts {}, nets in conflict {}, failed {}, vias {}, length {:.0} mm",
                c.tris.len(),
                c.edges.len(),
                c.cuts.len(),
                c.nets.len(),
                failed.len(),
                self.vias.iter().flatten().count(),
                self.total_length()
            ));
            let score = (failed.len(), c.tris.len(), c.edges.len() + c.cuts.len(), self.total_length());
            if best.as_ref().is_none_or(|b| score < b.0) {
                best = Some((score, self.snapshot(), failed.clone()));
            }
            let mut nets_c: Vec<usize> = c.nets.iter().copied().collect();
            nets_c.sort_unstable();
            let state = (failed.len(), c.tris.clone(), c.edges.clone(), c.cuts.clone(), nets_c, self.vias.iter().flatten().count(), self.total_length().to_bits());
            swing = if states.len() >= 2 && states[states.len() - 2] == state { swing + 1 } else { 0 };
            states.push(state);
            if swing >= SWING {
                log(&format!("{phase}: swinging between two states, stopped"));
                break;
            }
            // every net in a conflict yields, not only the phase's: a pour net that crosses a signal no detour
            // of its own avoids would go round the same conflict until the iterations run out
            todo = self.nets.iter().copied().filter(|n| (c.nets.contains(n) || nets.contains(n) && failed.contains(n)) && !self.impossible.contains(n)).collect();
            if todo.is_empty() {
                best = None;
                break;
            }
            if it >= 2 && self.abort_above.is_some_and(|lim| self.cost_lower_bound() >= lim) {
                self.aborted = true;
                self.failed = failed.clone();
                return false;
            }
            self.remember(&c);
            for &ci in &c.cuts {
                if self.hist_c[ci] == 0.0 {
                    self.stale(ci);
                }
                self.hist_c[ci] += 1.0;
            }
            self.p_cross *= self.p.growth;
            self.p_over *= self.p.growth;
        }
        if let Some((score, snap, f)) = best {
            log(&format!("{phase}: best state restored (crossings {}, overflow+cuts {})", score.1, score.2));
            self.restore(snap);
            *failed = f;
        }
        true
    }

    /// Straightening through empty points: an empty vertex is not an obstacle, the path should not
    /// go around it. The thread of a section (funnel through the path's gaps) bends at an empty vertex w —
    /// the path is flipped to the other side of w: instead of the edges of w's fan it crossed, the remaining
    /// edges of w's star, closest to w. Allowed when on the fan edges it is already closest to w (nothing
    /// between it and w) — then there are no new crossings. Each flip shortens the thread; repeat until done.
    /// Returns the number of flips.
    pub fn straighten_empty(&mut self) -> usize {
        let mut total = 0;
        for _pass in 0..50 {
            self.respace();
            let mut done = 0;
            for net in 0..self.paths.len() {
                for pi in 0..self.paths[net].len() {
                    // one flip per path at a time: states after it shift
                    let mut cnt = 0;
                    while let Some((k0, j0, j1, w, l)) = self.empty_bend(net, pi) {
                        if cnt >= 200 || !self.flip_around(net, pi, k0, j0, j1, w, l) {
                            break;
                        }
                        cnt += 1;
                        done += 1;
                    }
                }
            }
            total += done;
            if std::env::var("RB_DEBUG_STRAIGHT").is_ok() {
                eprintln!("straighten pass {_pass}: {done} flips, rubber {:.1}", crate::theory::Sketch::new(self).bands.iter().map(|b| b.pts.windows(2).map(|w| dist(w[0], w[1])).sum::<f64>()).sum::<f64>());
            }
            if done == 0 {
                break;
            }
        }
        total
    }

    /// First removable bend of a path's thread at an empty vertex: (section start, first and
    /// last fan edge state, vertex, layer).
    fn empty_bend(&self, net: usize, pi: usize) -> Option<(usize, usize, usize, usize, usize)> {
        let m = &self.m;
        let st = &self.paths[net][pi];
        let mut k = 0;
        while k < st.len() {
            let S::V { l, v, .. } = st[k] else {
                k += 1;
                continue;
            };
            let mut j = k + 1;
            while j < st.len() && matches!(st[j], S::E { .. }) {
                j += 1;
            }
            if j >= st.len() {
                break;
            }
            let lu = l as usize;
            if j > k + 1 && st[j].layer() == lu {
                let mut ps: Vec<(Pt, Pt)> = vec![(m.xy[v as usize], m.xy[v as usize])];
                let mut pv: Vec<(usize, usize)> = vec![(v as usize, v as usize)];
                for s in &st[k + 1..j] {
                    let S::E { e, t, .. } = *s else { unreachable!() };
                    let (a, b) = crate::geometry::portal_sides(self, e as usize, t as usize);
                    ps.push((m.xy[a], m.xy[b]));
                    pv.push((a, b));
                }
                let S::V { v: v2, .. } = st[j] else { unreachable!() };
                ps.push((m.xy[v2 as usize], m.xy[v2 as usize]));
                pv.push((v2 as usize, v2 as usize));
                let bends = crate::geometry::funnel_idx(&ps);
                let bp = |b: (usize, u8)| if b.1 == 0 { ps[b.0].0 } else { ps[b.0].1 };
                for bi in 1..bends.len() - 1 {
                    let (i, side) = bends[bi];
                    let w = if side == 0 { pv[i].0 } else { pv[i].1 };
                    if !self.empty_pt(w, lu) {
                        continue;
                    }
                    // a real turn: a site right on the line (site grid) is not a bend, flipping
                    // back and forth gains nothing
                    let (a, c, b) = (bp(bends[bi - 1]), bp(bends[bi]), bp(bends[bi + 1]));
                    let (u, v) = ([c[0] - a[0], c[1] - a[1]], [b[0] - c[0], b[1] - c[1]]);
                    if (u[0] * v[1] - u[1] * v[0]).abs() <= 1e-9 * u[0].phypot(u[1]) * v[0].phypot(v[1]) {
                        continue;
                    }
                    // fan of w around this edge: adjacent edge states with an end at w
                    let at = k + i;
                    let inc = |s: &S| matches!(*s, S::E { e, .. } if m.edges[e as usize].contains(&w));
                    let (mut j0, mut j1) = (at, at);
                    while j0 > k + 1 && inc(&st[j0 - 1]) {
                        j0 -= 1;
                    }
                    while j1 + 1 < j && inc(&st[j1 + 1]) {
                        j1 += 1;
                    }
                    if self.innermost(net, &st[j0..=j1], w) {
                        return Some((k, j0, j1, w, lu));
                    }
                    if std::env::var("RB_DEBUG_STRAIGHT").ok().as_deref() == Some(m.net_names[net].as_str()) {
                        let inner: Vec<&str> = st[j0..=j1].iter().flat_map(|s| {
                            let S::E { l, e, key, .. } = *s else { unreachable!() };
                            let k = key_f(key);
                            let near0 = m.edges[e as usize][0] == w;
                            self.crossings[self.ie(l as usize, e as usize)].iter().filter(move |&&(x, _)| if near0 { x < k } else { x > k }).map(|c| m.net_names[c.1 as usize].as_str()).collect::<Vec<_>>()
                        }).collect();
                        eprintln!("straighten {}: bend at v{w} {:.3?} blocked by {:?}", m.net_names[net], m.xy[w], inner);
                    }
                }
            }
            k = j;
        }
        None
    }

    /// The topology the search found: per net its paths (states and the triangle of each chord) by net
    /// name, and the failed nets. Everything else (crossings, chords, vias, cut contents) follows from it.
    pub fn topology(&self) -> Topology {
        let m = &self.m;
        let mut failed: Vec<String> = self.failed.iter().map(|&n| m.net_names[n].clone()).collect();
        failed.sort();
        Topology {
            vertices: m.xy.len(),
            edges: m.edges.len(),
            nets: (0..self.paths.len()).filter(|&n| !self.paths[n].is_empty()).map(|n| (m.net_names[n].clone(), self.paths[n].clone(), self.path_tris[n].clone())).collect(),
            failed,
            stitch: self.stitch.iter().map(|&(v, n)| (m.net_names[n as usize].clone(), v)).collect(),
        }
    }

    /// Lay a topology written by `topology` on this router (on the same mesh): its paths and what follows
    /// from them, nothing searched.
    pub fn set_topology(&mut self, t: &Topology) -> anyhow::Result<()> {
        anyhow::ensure!(t.vertices == self.m.xy.len() && t.edges == self.m.edges.len(),
            "the topology is of another mesh ({} vertices, {} edges; this one {}, {})", t.vertices, t.edges, self.m.xy.len(), self.m.edges.len());
        let id = |name: &str| self.m.net_id(name).ok_or_else(|| anyhow::anyhow!("no net {name}"));
        let mut paths = vec![Vec::new(); self.paths.len()];
        let mut tris = vec![Vec::new(); self.paths.len()];
        for (name, p, pt) in &t.nets {
            let n = id(name)?;
            paths[n] = p.clone();
            tris[n] = pt.clone();
        }
        self.failed = t.failed.iter().map(|x| id(x)).collect::<anyhow::Result<_>>()?;
        self.stitch = t.stitch.iter().map(|(name, v)| Ok((*v, id(name)? as u32))).collect::<anyhow::Result<_>>()?;
        self.replay(&paths, &tris);
        Ok(())
    }

    /// Clear the paths and the indexes, then commit `paths` (with the triangles of their chords) anew; the
    /// stitching vias stay.
    fn replay(&mut self, paths: &[Vec<Vec<S>>], tris: &[Vec<Vec<Option<u32>>>]) {
        self.live = Live::default();
        self.crossings.iter_mut().for_each(Vec::clear);
        self.chords.iter_mut().for_each(Vec::clear);
        self.vias.iter_mut().for_each(|v| *v = None);
        for &(v, n) in &self.stitch {
            self.vias[v] = Some(n);
        }
        self.paths.iter_mut().for_each(Vec::clear);
        self.path_tris.iter_mut().for_each(Vec::clear);
        for (net, (ps, ts)) in paths.iter().zip(tris).enumerate() {
            for (p, t) in ps.iter().zip(ts) {
                let path: Vec<(S, Option<usize>)> = p.iter().zip(t).map(|(s, t)| (*s, t.map(|t| t as usize))).collect();
                self.commit(net, &path);
            }
        }
        for ci in 0..self.cut_need.len() {
            self.refresh_cut(ci);
        }
    }

    /// The keys of the edges where they have crowded together spread anew (`spread_keys`), with all that is kept by
    /// them. The order of the wires, so the topology, stays.
    fn respace(&mut self) {
        let new: HashMap<usize, Vec<(f64, f64)>> = self.crossings.iter().enumerate().filter_map(|(i, cs)| Some((i, spread_keys(cs.iter().map(|c| c.0).collect())?))).collect();
        if new.is_empty() {
            return;
        }
        let (mut paths, tris) = (self.paths.clone(), self.path_tris.clone());
        for s in paths.iter_mut().flatten().flatten() {
            let S::E { l, e, key, .. } = s else { continue };
            let Some(ks) = new.get(&self.ie(*l as usize, *e as usize)) else { continue };
            *key = ks.iter().find(|k| k.0.to_bits() == *key).unwrap().1.to_bits();
        }
        self.replay(&paths, &tris);
    }

    /// The derived indexes (edge crossings, chords, vias, cut contents) rebuilt from the paths alone, and
    /// where the incremental ones differ: what `commit`, `ripup`, `restore` and the flips must keep equal.
    pub fn index_drift(&self) -> Vec<String> {
        let mut f = self.clone();
        f.replay(&self.paths, &self.path_tris);
        let mut out = Vec::new();
        let sorted = |v: &Vec<(f64, u32)>| {
            let mut v = v.clone();
            v.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            v
        };
        for i in 0..self.crossings.len() {
            if sorted(&self.crossings[i]) != sorted(&f.crossings[i]) {
                out.push(format!("crossings of edge slot {i}: {:?} rebuilt {:?}", self.crossings[i], f.crossings[i]));
            }
        }
        let sorted = |v: &Vec<(u32, f64, f64)>| {
            let mut v = v.clone();
            v.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)).then(a.2.total_cmp(&b.2)));
            v
        };
        for i in 0..self.chords.len() {
            let (a, b) = (sorted(&self.chords[i]), sorted(&f.chords[i]));
            if a.len() != b.len() || a.iter().zip(&b).any(|(x, y)| x.0 != y.0 || !same(x.1, y.1) || !same(x.2, y.2)) {
                out.push(format!("chords of triangle slot {i}: {a:?} rebuilt {b:?}"));
            }
        }
        for v in 0..self.vias.len() {
            if self.vias[v] != f.vias[v] {
                out.push(format!("via at v{v}: {:?} rebuilt {:?}", self.vias[v], f.vias[v]));
            }
        }
        for ci in 0..self.cut_need.len() {
            if self.cut_nets[ci] != f.cut_nets[ci] || self.cut_room[ci] != f.cut_room[ci] || (self.cut_need[ci] - f.cut_need[ci]).abs() > 1e-9 || (self.cut_free[ci] - f.cut_free[ci]).abs() > 1e-9 {
                out.push(format!("cut {ci}: nets {:?} need {} free {} rebuilt {:?} {} {}", self.cut_nets[ci], self.cut_need[ci], self.cut_free[ci], f.cut_nets[ci], f.cut_need[ci], f.cut_free[ci]));
            }
        }
        out
    }

    /// Path consistency check (RB_CHECK): a chord lies in the triangle of both states,
    /// an edge belongs to its triangle.
    fn check_paths(&self) {
        let m = &self.m;
        let in_t = |t: usize, s: &S| match *s {
            S::V { v, .. } => m.tris[t].contains(&(v as usize)),
            S::E { e, .. } => m.tri_edges[t].contains(&(e as usize)),
        };
        for net in 0..self.paths.len() {
            for (pi, st) in self.paths[net].iter().enumerate() {
                let pt = &self.path_tris[net][pi];
                for k in 0..st.len().saturating_sub(1) {
                    if let Some(t) = pt[k] {
                        let t = t as usize;
                        if !in_t(t, &st[k]) || !in_t(t, &st[k + 1]) {
                            eprintln!("check: {} path {pi} state {k}: chord tri {t} misses state", m.net_names[net]);
                        }
                        if let S::E { t: te, .. } = st[k] {
                            if te as usize != t {
                                eprintln!("check: {} path {pi} state {k}: E.t {te} != chord tri {t}", m.net_names[net]);
                            }
                        }
                        let (c0, c1) = (self.coord(t, &st[k]), self.coord(t, &st[k + 1]));
                        let i = self.it(st[k].layer(), t);
                        if !self.chords[i].iter().any(|c| c.0 as usize == net && same(c.1, c0) && same(c.2, c1)) {
                            eprintln!("check: {} path {pi} state {k}: chord missing in tri {t}", m.net_names[net]);
                        }
                    }
                }
            }
        }
    }

    /// Diagnostics (RB_DUMP_NET): path states of a net — vertices and edges (ends, key).
    fn dump_net(&self, name: &str) {
        let m = &self.m;
        let Some(net) = m.net_names.iter().position(|x| x == name) else { return };
        for (pi, st) in self.paths[net].iter().enumerate() {
            eprintln!("dump {name} path {pi}:");
            for s in st {
                match *s {
                    S::V { l, v, .. } => eprintln!("  V l{l} v{v} {:?} {:.3?}", m.kind[v as usize], m.xy[v as usize]),
                    S::E { l, e, key, .. } => {
                        let [a, b] = m.edges[e as usize];
                        let ks: Vec<(f64, &str)> = self.crossings[self.ie(l as usize, e as usize)].iter().map(|c| (c.0, m.net_names[c.1 as usize].as_str())).collect();
                        eprintln!("  E l{l} v{a} {:.3?} — v{b} {:.3?} key {:.4} at {:.3?} all {:?}", m.xy[a], m.xy[b], key_f(key), self.pos(s), ks);
                    }
                }
            }
        }
    }

    /// On every edge the net is closest to w (no foreign crossings between it and w; own net is the same
    /// copper and may be crossed).
    fn innermost(&self, net: usize, ss: &[S], w: usize) -> bool {
        ss.iter().all(|s| {
            let S::E { l, e, key, .. } = *s else { return false };
            let k = key_f(key);
            let near0 = self.m.edges[e as usize][0] == w;
            self.crossings[self.ie(l as usize, e as usize)].iter().all(|&(x, n)| n as usize == net || if near0 { x > k } else { x < k })
        })
    }

    /// Flip a path (states j0..=j1 — edges of w's fan) to the other side of w.
    /// Backtracks: a path crossing an edge and then the same edge straight back (a hairpin inside the
    /// triangle beyond it) encloses no vertex, so the pair cancels without changing the homotopy class;
    /// paths nested inside such a hairpin stay nested in nothing, so no crossing appears. Left in place,
    /// the thread through its portals bends at an edge end it never had to wrap (a U-turn through a
    /// foreign via). Returns the number of nets changed.
    pub fn reduce_backtracks(&mut self) -> usize {
        let mut changed = 0;
        for net in 0..self.paths.len() {
            let mut any = false;
            let mut out: Vec<Vec<(S, Option<usize>)>> = Vec::new();
            for (st, pt) in self.paths[net].iter().zip(&self.path_tris[net]) {
                let mut v: Vec<(S, Option<usize>)> = st.iter().copied().zip(pt.iter().map(|t| t.map(|t| t as usize))).collect();
                let mut i = 1;
                while i + 1 < v.len() {
                    // the loop beyond the edge wraps whatever crosses the edge between its two crossings: only
                    // an empty loop is a backtrack
                    let empty_loop = |l: u8, e: u32, k1: u64, k2: u64| {
                        let (a, b) = (key_f(k1).min(key_f(k2)), key_f(k1).max(key_f(k2)));
                        !self.crossings[self.ie(l as usize, e as usize)].iter().any(|c| c.1 as usize != net && c.0 > a && c.0 < b)
                    };
                    match (v[i].0, v[i + 1].0) {
                        (S::E { l: l1, e: e1, key: k1, .. }, S::E { l: l2, e: e2, key: k2, .. }) if l1 == l2 && e1 == e2 && v[i - 1].1.is_some() && v[i - 1].1 == v[i + 1].1 && empty_loop(l1, e1, k1, k2) && {
                            // the joined chord in the near triangle must cross no foreign one
                            let t = v[i - 1].1.unwrap();
                            let (c0, c1) = (self.coord(t, &v[i - 1].0), self.coord(t, &v[i + 2].0));
                            !self.chords[self.it(l1 as usize, t)].iter().any(|&(n, a, b)| n as usize != net && chords_cross(a, b, c0, c1))
                        } => {
                            v.drain(i..i + 2);
                            any = true;
                            i = i.saturating_sub(1).max(1);
                        }
                        _ => i += 1,
                    }
                }
                out.push(v);
            }
            if any {
                self.ripup(net);
                for p in &out {
                    self.commit(net, p);
                }
                changed += 1;
            }
        }
        changed
    }

    fn flip_around(&mut self, net: usize, pi: usize, _k0: usize, j0: usize, j1: usize, w: usize, l: usize) -> bool {
        let m = self.m.clone();
        let st = self.paths[net][pi].clone();
        let pt = self.path_tris[net][pi].clone();
        let (Some(t_in), Some(t_out)) = (pt[j0 - 1], pt[j1]) else { return false };
        let (t_in, t_out) = (t_in as usize, t_out as usize);
        let S::E { e: e_first, .. } = st[j0] else { return false };
        // walk w's star from t_in the other way (via the second edge of w at t_in) to t_out
        let wedge = |t: usize, not: usize| m.tri_edges[t].iter().copied().find(|&x| x != not && m.edges[x].contains(&w));
        let mut new_st: Vec<S> = Vec::new();
        let mut tris: Vec<usize> = vec![t_in];
        let mut t = t_in;
        let mut prev_e = e_first as usize;
        if t_in != t_out {
            loop {
                let Some(f) = wedge(t, prev_e) else { return false };
                let Some(t2) = m.other_tri(f, t) else { return false };
                if self.blocked(t2, l, net) {
                    return false;
                }
                // closest to w on edge f
                let ks: Vec<f64> = self.crossings[self.ie(l, f)].iter().map(|c| c.0).collect();
                let key = if m.edges[f][0] == w {
                    ks.iter().copied().fold(1.0f64, f64::min) / 2.0
                } else {
                    (1.0 + ks.iter().copied().fold(0.0f64, f64::max)) / 2.0
                };
                new_st.push(S::E { l: l as u8, e: f as u32, key: key.to_bits(), t: t2 as u32 });
                tris.push(t2);
                if t2 == t_out {
                    break;
                }
                if tris.len() > 64 {
                    return false;
                }
                prev_e = f;
                t = t2;
            }
        }
        // what the flip touches, to undo it if it overfills or crosses: the straightened thread must stay as
        // legal as the negotiated one
        let mut es: Vec<usize> = st[j0..=j1].iter().chain(&new_st).map(|s| match *s { S::E { e, .. } => self.ie(l, e as usize), _ => unreachable!() }).collect();
        es.sort_unstable();
        es.dedup();
        let mut ts: Vec<usize> = (j0 - 1..=j1).map(|k| pt[k].unwrap() as usize).chain(tris.iter().copied()).map(|t| self.it(l, t)).collect();
        ts.sort_unstable();
        ts.dedup();
        let mut cis: Vec<usize> = ts.iter().flat_map(|&i| self.cutset.by_tri[i].iter().map(|x| x.ci as usize)).collect();
        cis.sort_unstable();
        cis.dedup();
        let ne = m.edges.len();
        let badness = |r: &Self| -> (usize, f64) {
            let cross: usize = ts.iter().map(|&i| {
                let ch = &r.chords[i];
                (0..ch.len()).map(|a| (a + 1..ch.len()).filter(|&b| ch[a].0 != ch[b].0 && chords_cross(ch[a].1, ch[a].2, ch[b].1, ch[b].2)).count()).sum::<usize>()
            }).sum();
            let over: f64 = es.iter().map(|&i| r.overflow(i / ne, i % ne, None)).sum::<f64>() + cis.iter().map(|&c| r.cut_over(c)).sum::<f64>();
            (cross, over)
        };
        let before = badness(self);
        let saved_cross: Vec<Vec<(f64, u32)>> = es.iter().map(|&i| self.crossings[i].clone()).collect();
        let saved_chords: Vec<Vec<(u32, f64, f64)>> = ts.iter().map(|&i| self.chords[i].clone()).collect();
        let saved_cuts: Vec<(Vec<u32>, f64, f64, Option<Room>)> = cis.iter().map(|&c| (self.cut_nets[c].clone(), self.cut_need[c], self.cut_free[c], self.cut_room[c])).collect();
        // remove the old: crossings of fan edges and chords in t_in, the fan and t_out
        let n32 = net as u32;
        let mut lt: Vec<(usize, usize)> = Vec::new();
        for s in &st[j0..=j1] {
            let S::E { e, key, .. } = *s else { unreachable!() };
            let i = self.ie(l, e as usize);
            let k = key_f(key);
            if let Some(p) = self.crossings[i].iter().position(|c| c.1 == n32 && same(c.0, k)) {
                self.crossings[i].swap_remove(p);
            }
        }
        for k in j0 - 1..=j1 {
            let t = pt[k].unwrap() as usize;
            let (c0, c1) = (self.coord(t, &st[k]), self.coord(t, &st[k + 1]));
            let i = self.it(l, t);
            if let Some(p) = self.chords[i].iter().position(|c| c.0 == n32 && same(c.1, c0) && same(c.2, c1)) {
                self.chords[i].swap_remove(p);
            }
            lt.push((l, t));
        }
        // add the new
        let mut ns: Vec<S> = st[..j0].to_vec();
        ns.extend_from_slice(&new_st);
        ns.extend_from_slice(&st[j1 + 1..]);
        let mut npt: Vec<Option<u32>> = pt[..j0 - 1].to_vec();
        npt.extend(tris.iter().map(|&t| Some(t as u32)));
        npt.extend_from_slice(&pt[j1 + 1..]);
        debug_assert_eq!(ns.len(), npt.len());
        for s in &new_st {
            let S::E { e, key, .. } = *s else { unreachable!() };
            let i = self.ie(l, e as usize);
            self.crossings[i].push((key_f(key), n32));
        }
        for (q, &t) in tris.iter().enumerate() {
            let k = j0 - 1 + q;
            let (c0, c1) = (self.coord(t, &ns[k]), self.coord(t, &ns[k + 1]));
            let i = self.it(l, t);
            self.chords[i].push((n32, c0, c1));
            lt.push((l, t));
        }
        self.paths[net][pi] = ns;
        self.path_tris[net][pi] = npt;
        self.refresh_cuts_at(&lt);
        let after = badness(self);
        if after.0 > before.0 || after.1 > before.1 + 1e-9 {
            for (q, &i) in es.iter().enumerate() {
                self.crossings[i] = saved_cross[q].clone();
            }
            for (q, &i) in ts.iter().enumerate() {
                self.chords[i] = saved_chords[q].clone();
            }
            for (q, &c) in cis.iter().enumerate() {
                (self.cut_nets[c], self.cut_need[c], self.cut_free[c], self.cut_room[c]) = saved_cuts[q].clone();
                self.stale(c);
            }
            self.paths[net][pi] = st;
            self.path_tris[net][pi] = pt;
            return false;
        }
        true
    }

    /// Lower bound of the routing cost: only the current length — conflicts are assumed resolved for free,
    /// vias are not counted (resolving conflicts may reduce their number), and resolving conflicts
    /// almost always lengthens traces.
    pub fn cost_lower_bound(&self) -> f64 {
        let length = self.total_length();
        let pour_length: f64 = (0..self.pour.len()).filter(|&n| self.pour[n]).map(|n| self.net_length(n)).sum();
        (length - pour_length) + pour_length * self.p.pour_discount
    }

    /// Trace tension on pins: for each pad — the sum of unit vectors from its center to
    /// the neighbouring points of its traces (where the traces pull the pad).
    pub fn pad_tension(&self) -> Vec<Pt> {
        let mut f = vec![[0.0, 0.0]; self.m.pads.len()];
        for paths in &self.paths {
            for st in paths {
                for (i, s) in st.iter().enumerate() {
                    let S::V { v, .. } = *s else { continue };
                    if self.m.kind[v as usize] != Kind::Center {
                        continue;
                    }
                    let p0 = self.m.xy[v as usize];
                    let pad = self.m.owner[v as usize].unwrap();
                    // nearest point along the path away from the pin (a layer change at the same spot — skip)
                    for dir in [-1i64, 1] {
                        let mut j = i as i64 + dir;
                        while j >= 0 && (j as usize) < st.len() {
                            let q = self.pos(&st[j as usize]);
                            let d = dist(p0, q);
                            if d > 1e-6 {
                                f[pad][0] += (q[0] - p0[0]) / d;
                                f[pad][1] += (q[1] - p0[1]) / d;
                                break;
                            }
                            j += dir;
                        }
                    }
                }
            }
        }
        f
    }

    /// Overflow pressure: (layer, edge, cost) for edges where traces take more than `frac` of the room
    /// or penalty history has accumulated. Cost ≈ the PathFinder dual variable.
    pub fn edge_pressure(&self, frac: f64) -> Vec<(usize, usize, f64)> {
        let ne = self.m.edges.len();
        let mut out = Vec::new();
        for i in 0..self.crossings.len() {
            let (l, e) = (i / ne, i % ne);
            if self.edge_in_pad(e, l) {
                continue;
            }
            let h = self.hist_e[i];
            let cs = &self.crossings[i];
            if cs.is_empty() && h == 0.0 {
                continue;
            }
            let mut nets: Vec<usize> = cs.iter().map(|c| c.1 as usize).collect();
            nets.sort_unstable();
            nets.dedup();
            let [a, b] = self.m.edges[e];
            if self.empty_pt(a, l) || self.empty_pt(b, l) {
                continue;
            }
            let free = (self.m.elen[e] - self.vclr(a, l) - self.vclr(b, l)).max(1e-3);
            let need = nets.iter().map(|&n| self.width[n]).sum::<f64>() + self.spacing(l, nets.iter().copied()) + self.p.cap_margin + nets.len() as f64 * EPS;
            let util = need / free;
            let price = h + (util - frac).max(0.0) * 4.0;
            if price > 0.0 {
                out.push((l, e, price));
            }
        }
        out
    }

    pub fn net_length(&self, net: usize) -> f64 {
        self.paths[net].iter().flat_map(|st| st.windows(2)).map(|w| dist(self.pos(&w[0]), self.pos(&w[1]))).sum()
    }

    /// Each net routed alone on the empty board, the length of its taut bands (0 where it does not route):
    /// what the board's parts cost a net, against which its length among the others is its detour.
    /// The routing with every net ripped up and its history and prices as at the start: where a net is laid alone.
    fn empty_board(&self) -> Router {
        let mut f = self.clone();
        for n in 0..f.paths.len() {
            f.ripup(n);
        }
        f.hist_t.iter_mut().for_each(|x| *x = 0.0);
        f.hist_x.clear();
        f.hist_e.iter_mut().for_each(|x| *x = 0.0);
        f.hist_c.iter_mut().for_each(|x| *x = 0.0);
        (f.p_cross, f.p_over) = (P_CROSS, P_OVER);
        f
    }

    /// What a net laid alone on an empty board (`empty_board`) depends on besides the net: the board left (its
    /// stitching vias) and the prices of a via.
    fn empty_key(&self) -> (Routed, [u64; 2]) {
        (self.routed(), [self.via_price.to_bits(), self.pour_via_cost.to_bits()])
    }

    pub fn alone_lengths(&self) -> Vec<f64> {
        use rayon::prelude::*;
        let f = self.empty_board();
        // the nets `undo_detours` laid alone on the same empty board, laid as it laid them
        let key = f.empty_key();
        let laid: HashMap<usize, Option<Laid>> = match &*self.alone.lock().unwrap() {
            Some((k, laid)) if k.0.same(&key.0) && k.1 == key.1 => laid.clone(),
            _ => HashMap::default(),
        };
        // each thread on a copy of the board of its own, the net off it again after
        let one = |f: &mut Router, n: usize| -> f64 {
            if let Some(kept) = laid.get(&n).filter(|_| rb_check()) {
                let mut g = f.clone();
                let now = g.route_net(n).then(|| (g.paths[n].clone(), g.path_tris[n].clone()));
                if now != *kept {
                    eprintln!("check: stale lay of net {n} alone: kept {kept:?}, now {now:?}");
                }
            }
            let ok = match laid.get(&n) {
                Some(Some((ps, ts))) => {
                    for (p, t) in ps.iter().zip(ts) {
                        let path: Vec<(S, Option<usize>)> = p.iter().zip(t).map(|(s, t)| (*s, t.map(|t| t as usize))).collect();
                        f.commit(n, &path);
                    }
                    true
                }
                Some(None) => false,
                None => f.route_net(n),
            };
            let len = if ok { crate::geometry::tan_runs(f, &crate::geometry::runs(f)).iter().map(|(t, _)| t.pts.windows(2).map(|w| dist(w[0], w[1])).sum::<f64>()).sum() } else { 0.0 };
            f.ripup(n);
            len
        };
        let mut out = vec![0.0; f.paths.len()];
        for (n, len) in self.nets.par_iter().map_init(|| f.clone(), |f, &n| (n, one(f, n))).collect::<Vec<_>>() {
            out[n] = len;
        }
        out
    }

    pub fn total_length(&self) -> f64 {
        (0..self.paths.len()).map(|n| self.net_length(n)).sum()
    }

    /// Sketch: traces spread evenly over the free part of edges. (net, layer, points)
    pub fn sketch(&self) -> Vec<(usize, usize, Vec<Pt>)> {
        let mut place: HashMap<(usize, usize, u64), Pt> = HashMap::default();
        let ne = self.m.edges.len();
        for (i, cs) in self.crossings.iter().enumerate() {
            if cs.is_empty() {
                continue;
            }
            let (l, e) = (i / ne, i % ne);
            let [a, b] = self.m.edges[e];
            let ln = self.m.elen[e];
            let (ca, cb) = (self.vclr(a, l), self.vclr(b, l));
            let free = ln - ca - cb;
            let mut order: Vec<f64> = cs.iter().map(|c| c.0).collect();
            order.sort_by(f64::total_cmp);
            let k = order.len() as f64;
            for (j, key) in order.iter().enumerate() {
                let u = if free > 0.0 { (ca + (j as f64 + 0.5) / k * free) / ln } else { (j as f64 + 0.5) / k };
                place.insert((l, e, key.to_bits()), lerp(self.m.xy[a], self.m.xy[b], u));
            }
        }
        let mut wires = Vec::new();
        for (net, paths) in self.paths.iter().enumerate() {
            for st in paths {
                let mut seg: Vec<Pt> = Vec::new();
                let mut seg_l = st[0].layer();
                for s in st {
                    let p = match *s {
                        S::V { v, .. } => self.m.xy[v as usize],
                        S::E { l, e, key, .. } => place[&(l as usize, e as usize, key)],
                    };
                    if s.layer() != seg_l {
                        if seg.len() > 1 {
                            wires.push((net, seg_l, seg.clone()));
                        }
                        seg = vec![*seg.last().unwrap()];
                        seg_l = s.layer();
                    }
                    if seg.last() != Some(&p) || seg.len() == 0 {
                        seg.push(p);
                    }
                }
                if seg.len() > 1 {
                    wires.push((net, seg_l, seg));
                }
            }
        }
        wires
    }
}

/// Pattern with * and ? (as in KiCad conditions).
pub fn glob(pat: &str, s: &str) -> bool {
    fn go(p: &[u8], s: &[u8]) -> bool {
        match (p.first(), s.first()) {
            (None, None) => true,
            (Some(b'*'), _) => go(&p[1..], s) || (!s.is_empty() && go(p, &s[1..])),
            (Some(b'?'), Some(_)) => go(&p[1..], &s[1..]),
            (Some(a), Some(b)) if a == b => go(&p[1..], &s[1..]),
            _ => false,
        }
    }
    go(pat.as_bytes(), s.as_bytes())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chords_on_a_triangle() {
        // places on the boundary: edge index + fraction (0..3, round)
        assert!(chords_cross(0.5, 1.5, 1.2, 2.5));
        assert!(!chords_cross(0.5, 1.5, 1.6, 2.5));
        // nested chords do not cross
        assert!(!chords_cross(0.2, 2.8, 0.5, 1.5));
        // across the wrap of the boundary
        assert!(chords_cross(2.5, 0.5, 0.2, 1.0));
        assert!(!chords_cross(2.5, 0.5, 2.7, 2.9));
        // chords with a common end touch, they do not cross
        assert!(!chords_cross(0.5, 1.5, 1.5, 2.5));
        assert!(!chords_cross(0.5, 1.5, 0.5, 2.5));
        // the same place as 0 and 3
        assert!(!chords_cross(0.0, 1.5, 3.0, 2.5));
    }

    /// A board 20 x 10 with no pads: its mesh is the outline and the via sites.
    fn empty_mesh() -> Mesh {
        let row = || serde_json::json!([[0.2, {}]]);
        let b: crate::board::Board = serde_json::from_value(serde_json::json!({
            "layers": [{"name": "F.Cu", "type": "signal"}],
            "outline": [[[[0.0, 0.0], [20.0, 0.0], [20.0, 10.0], [0.0, 10.0]]]],
            "rules": {"min_clearance": 0.2, "min_track": 0.2, "min_via": 0.6, "min_drill": 0.3, "edge_clearance": 0.3, "hole_clearance": 0.25},
            "classes": {}, "nets": {}, "pads": [], "zones": [],
            "clr": {"nets": [], "layers": ["*"], "ww": {"*": {"TT": row(), "TV": row(), "VV": row()}},
                "pw": {"*": {"T": [], "V": []}}, "zw": {"*": {"T": [], "V": []}}, "zp": {"*": []}},
        }))
        .unwrap();
        crate::mesh::build(&b, &crate::mesh::MeshOptions::default()).unwrap()
    }

    #[test]
    fn a_wire_round_its_own_via() {
        // the next net keeps off the via, not off the wire wound round it: with the wire (0.2) between them the
        // room taken is the via's radius (0.3) and one clearance
        let row = || serde_json::json!([[0.2, {}], [0.2, {}]]);
        let pad = |x: f64, k: usize| serde_json::json!({"ref": "A", "num": format!("{k}"), "net": "A", "pos": [x, 5.0], "layers": ["F.Cu", "B.Cu"], "drill": 0.0,
            "shapes": {"F.Cu": [[[[x - 0.5, 4.5], [x + 0.5, 4.5], [x + 0.5, 5.5], [x - 0.5, 5.5]]]]}});
        let b: crate::board::Board = serde_json::from_value(serde_json::json!({
            "layers": [{"name": "F.Cu", "type": "signal"}, {"name": "B.Cu", "type": "signal"}],
            "outline": [[[[0.0, 0.0], [20.0, 0.0], [20.0, 10.0], [0.0, 10.0]]]],
            "rules": {"min_clearance": 0.2, "min_track": 0.2, "min_via": 0.6, "min_drill": 0.3, "edge_clearance": 0.3, "hole_clearance": 0.25},
            "classes": {"Default": {"clearance": 0.2, "track_width": 0.2, "via_diameter": 0.6, "via_drill": 0.3}},
            "nets": {"A": {"class": "Default"}}, "pads": [pad(2.0, 0), pad(18.0, 1)], "zones": [],
            "clr": {"nets": ["A"], "layers": ["*"], "ww": {"*": {"TT": row(), "TV": row(), "VV": row()}},
                "pw": {"*": {"T": row(), "V": row()}}, "zw": {"*": {"T": [], "V": []}}, "zp": {"*": []}},
        }))
        .unwrap();
        let m = Arc::new(crate::mesh::build(&b, &crate::mesh::MeshOptions::default()).unwrap());
        let mut r = Router::new(m.clone(), &b, Params::default());
        let v = m.kind.iter().position(|&k| k == Kind::Site).unwrap();
        assert_eq!(r.vclr_for(v, 0, 0), 0.0);
        r.vias[v] = Some(0);
        assert!((r.vclr_for(v, 0, 0) + r.w_at(0, v) - 0.3).abs() < 1e-9);
        // the construction starts a wire at the centre of its own via
        assert_eq!(r.clr_for(v, 0, 0), 0.0);
    }

    #[test]
    fn rem3_is_rem_euclid() {
        let mut x = 0x2545_f491_4f6c_dd1du64;
        let mut next = || {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            x
        };
        let edges = [-6.0, -3.0, -3.0 + 1e-16, -1e-300, -0.0, 0.0, 3.0 - 1e-16, 3.0, 6.0 - 1e-15, 6.0, 9.5];
        for v in edges.into_iter().chain((0..100_000).map(|_| (next() >> 11) as f64 / (1u64 << 53) as f64 * 14.0 - 7.0)) {
            assert_eq!(rem3(v).to_bits(), v.rem_euclid(3.0).to_bits(), "{v}");
        }
    }

    #[test]
    fn a_cut_walks_its_corridor() {
        let m = empty_mesh();
        let corner = |p: Pt| (0..m.xy.len()).find(|&v| dist(m.xy[v], p) < 1e-9).unwrap();
        let (u, v) = (corner([0.0, 0.0]), corner([20.0, 10.0]));
        let free = |_: usize| false;
        let steps = walk_cut(&m, u, CutEnd::V(v), 10_000, &free, &free).expect("corridor");
        // from a triangle at u to one at v, each next sharing an edge with the one before
        assert!(m.tris[steps[0].0 as usize].contains(&u));
        assert!(m.tris[steps[steps.len() - 1].0 as usize].contains(&v));
        for w in steps.windows(2) {
            let (a, b) = (w[0].0 as usize, w[1].0 as usize);
            assert!(m.tri_edges[a].iter().any(|e| m.tri_edges[b].contains(e)), "{a} {b}");
        }
        // every crossing point lies on the segment
        for &(t, x, y) in &steps {
            for k in [x, y] {
                let (i, f) = (k.floor() as usize % 3, k.fract());
                let tr = m.tris[t as usize];
                let q = crate::geom::lerp(m.xy[tr[i]], m.xy[tr[(i + 1) % 3]], f);
                assert!(crate::geom::seg_dist(q, m.xy[u], m.xy[v]) < 1e-5, "{q:?}");
            }
        }
        // too long for the limit, or through a blocked triangle: no corridor
        assert!(walk_cut(&m, u, CutEnd::V(v), 1, &free, &free).is_none());
        let all = |_: usize| true;
        assert!(walk_cut(&m, u, CutEnd::V(v), 10_000, &all, &free).is_none());
    }

    #[test]
    fn a_cut_ends_at_the_side_of_a_pad() {
        // a corner of the upper pad stands 0.6 over the side of the lower one, farther from every vertex on it
        let row = |n: usize| vec![serde_json::json!([0.2, {}]); n];
        let pad = |k: usize, x0: f64, y0: f64, x1: f64, y1: f64| serde_json::json!({"ref": "P", "num": format!("{k}"), "net": "A",
            "pos": [(x0 + x1) / 2.0, (y0 + y1) / 2.0], "layers": ["F.Cu"], "shapes": {"F.Cu": [[[[x0, y0], [x1, y0], [x1, y1], [x0, y1]]]]}, "drill": 0.0});
        let b: Board = serde_json::from_value(serde_json::json!({
            "layers": [{"name": "F.Cu", "type": "signal"}],
            "outline": [[[[0.0, 0.0], [20.0, 0.0], [20.0, 10.0], [0.0, 10.0]]]],
            "rules": {"min_clearance": 0.2, "min_track": 0.2, "min_via": 0.6, "min_drill": 0.3, "edge_clearance": 0.3, "hole_clearance": 0.25},
            "classes": {"Default": {"clearance": 0.2, "track_width": 0.2, "via_diameter": 0.6, "via_drill": 0.3}},
            "nets": {"A": {"class": "Default"}}, "pads": [pad(0, 8.0, 3.0, 12.0, 4.0), pad(1, 9.5, 4.6, 10.5, 6.0)], "zones": [],
            "clr": {"nets": ["A"], "layers": ["*"], "ww": {"*": {"TT": row(2), "TV": row(2), "VV": row(2)}},
                "pw": {"*": {"T": row(2), "V": row(2)}}, "zw": {"*": {"T": [], "V": []}}, "zp": {"*": []}},
        }))
        .unwrap();
        let m = Arc::new(crate::mesh::build(&b, &crate::mesh::MeshOptions::default()).unwrap());
        let r = Router::new(m.clone(), &b, Params::default());
        let c = r.cutset.cuts.iter().find(|c| dist(m.xy[c.u as usize], [9.5, 4.6]) < 1e-9 && dist(c.q, [9.5, 4.0]) < 1e-9).expect("cut");
        assert!((c.len - 0.6).abs() < 1e-9 && m.xy[c.v as usize][1] == 4.0 && dist(m.xy[c.v as usize], c.q) > 0.01);
    }

    /// Three pads of a net, the last walled in: the net fails, its other connection is laid all the same.
    #[test]
    fn the_rest_of_a_failed_net_is_laid() {
        let row = |n: usize| vec![serde_json::json!([0.2, {}]); n];
        let pad = |net: &str, x0: f64, y0: f64, x1: f64, y1: f64| {
            let sq = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
            serde_json::json!({"ref": "P", "num": format!("{x0}"), "net": net, "pos": [(x0 + x1) / 2.0, (y0 + y1) / 2.0], "layers": ["F.Cu", "B.Cu"], "shapes": {"F.Cu": [[sq]], "B.Cu": [[sq]]}, "drill": 0.0})
        };
        let mut pads: Vec<serde_json::Value> = [2.0, 10.0, 17.0].iter().map(|&x| pad("a", x - 0.4, 4.6, x + 0.4, 5.4)).collect();
        pads.extend([pad("", 16.0, 3.8, 18.0, 4.2), pad("", 16.0, 5.8, 18.0, 6.2), pad("", 16.0, 4.2, 16.2, 5.8), pad("", 17.8, 4.2, 18.0, 5.8)]);
        let b: Board = serde_json::from_value(serde_json::json!({
            "layers": [{"name": "F.Cu", "type": "signal"}, {"name": "B.Cu", "type": "signal"}],
            "outline": [[[[0.0, 0.0], [20.0, 0.0], [20.0, 10.0], [0.0, 10.0]]]],
            "rules": {"min_clearance": 0.2, "min_track": 0.25, "min_via": 0.6, "min_drill": 0.3, "edge_clearance": 0.3, "hole_clearance": 0.25},
            "classes": {"Default": {"clearance": 0.2, "track_width": 0.25, "via_diameter": 0.6, "via_drill": 0.3}},
            "nets": {"a": {"class": "Default"}},
            "pads": pads,
            "zones": [],
            "keepouts": [],
            "clr": {"nets": ["a"], "layers": ["*"],
                "ww": {"*": {"TT": row(2), "TV": row(2), "VV": row(2)}},
                "pw": {"*": {"T": row(7), "V": row(7)}},
                "zw": {"*": {"T": [], "V": []}}, "zp": {"*": []}},
        }))
        .unwrap();
        let m = Arc::new(crate::mesh::build(&b, &crate::mesh::MeshOptions::default()).unwrap());
        let mut r = Router::new(m.clone(), &b, Params::default());
        let net = m.net_id("a").unwrap();
        assert!(r.run(&mut |_| {}).contains(&net));
        assert_eq!(r.unconnected(net), 2);
        let f = r.hold(&b, &mut |_| {});
        assert_eq!((r.unconnected(net), f.places.len()), (1, 0));
        assert!(r.failed.contains(&net));
    }

    #[test]
    fn a_wave_goes_on_as_if_begun_anew() {
        // twelve pads of net a in two rows, wires of others laid between and across them: after every connection the
        // wave must find the next at the cost a search from the start finds, tight cuts, vias and history and all
        let row = |n: usize| vec![serde_json::json!([0.2, {}]); n];
        let pad = |net: &str, x: f64, y: f64| {
            let sq = [[x - 0.4, y - 0.4], [x + 0.4, y - 0.4], [x + 0.4, y + 0.4], [x - 0.4, y + 0.4]];
            serde_json::json!({"ref": "P", "num": format!("{x},{y}"), "net": net, "pos": [x, y], "layers": ["F.Cu"], "shapes": {"F.Cu": [[sq]]}, "drill": 0.0})
        };
        let mut pads: Vec<_> = (0..12).map(|i| pad("a", 2.0 + 1.3 * (i / 2) as f64, if i % 2 == 0 { 2.0 } else { 5.5 })).collect();
        for (k, net) in ["b", "c", "d"].into_iter().enumerate() {
            pads.extend([pad(net, 0.7, 3.1 + 1.1 * k as f64), pad(net, 10.3, 5.3 - 1.1 * k as f64)]);
        }
        let b: Board = serde_json::from_value(serde_json::json!({
            "layers": [{"name": "F.Cu", "type": "signal"}, {"name": "B.Cu", "type": "signal"}],
            "outline": [[[[0.0, 0.0], [11.0, 0.0], [11.0, 7.0], [0.0, 7.0]]]],
            "rules": {"min_clearance": 0.2, "min_track": 0.25, "min_via": 0.6, "min_drill": 0.3, "edge_clearance": 0.3, "hole_clearance": 0.25},
            "classes": {"Default": {"clearance": 0.2, "track_width": 0.25, "via_diameter": 0.6, "via_drill": 0.3}},
            "nets": {"a": {"class": "Default"}, "b": {"class": "Default"}, "c": {"class": "Default"}, "d": {"class": "Default"}},
            "pads": pads,
            "zones": [],
            "keepouts": [],
            "clr": {"nets": ["a", "b", "c", "d"], "layers": ["*"],
                "ww": {"*": {"TT": row(5), "TV": row(5), "VV": row(5)}},
                "pw": {"*": {"T": row(18), "V": row(18)}},
                "zw": {"*": {"T": [], "V": []}}, "zp": {"*": []}},
        }))
        .unwrap();
        let m = Arc::new(crate::mesh::build(&b, &crate::mesh::MeshOptions::default()).unwrap());
        let mut r = Router::new(m.clone(), &b, Params::default());
        for n in ["b", "c", "d"] {
            assert!(r.route_net(m.net_id(n).unwrap()));
        }
        (r.p_cross, r.p_over) = (30.0, 30.0);
        for (i, x) in r.hist_c.iter_mut().enumerate() {
            *x = (i % 7 == 0) as usize as f64;
        }
        r.live = Live::default();
        let net = m.net_id("a").unwrap();
        let pins: Vec<usize> = r.net_pads[net].iter().map(|&p| m.pads[p].center).collect();
        // the wave run out over the board, whatever its bounds
        let run_out = |r: &mut Router, w: &mut Wave| {
            let mut nb = Vec::new();
            let mut open: BinaryHeap<Item> = w.heap.drain().chain(w.parked.drain(..)).map(|x| Item { f: x.g, ..x }).collect();
            while let Some(Item { g, s, .. }) = open.pop() {
                let Some((k, _)) = w.get(&s).filter(|x| x.1 == g) else { continue };
                r.neighbors(&s, net, &mut nb, &mut w.buf);
                for &(s2, t, pen) in &nb {
                    let c = g + r.step_len(r.pos(&s), &s2, t, net, None, None) + pen;
                    if w.get(&s2).is_none_or(|x| c < x.1 - 1e-12) {
                        w.put(s2, c, k, t);
                        open.push(Item { f: c, g: c, s: s2 });
                    }
                }
            }
        };
        for early in [false, true] {
            for stop in 1..pins.len() {
                let mut r = r.clone();
                let (mut left, mut tree, mut w) = (pins[1..].to_vec(), vec![pins[0]], Wave::default());
                r.starts(pins[0]).into_iter().for_each(|s| w.source(s));
                for _ in 0..stop {
                    if early {
                        run_out(&mut r, &mut w);
                        let all = w.at.values().map(|&k| Item { f: 0.0, g: w.labels[k as usize].g, s: w.labels[k as usize].s }).collect();
                        (w.heap, w.old) = (all, true);
                    }
                    let targets: Vec<S> = left.iter().map(|&v| S::V { l: 0, v: v as u32, ready: false }).collect();
                    let (path, cost) = r.route_on(net, &targets, &mut w).unwrap();
                    let anew = r.cost_anew(net, &tree, &targets).unwrap();
                    assert!((cost - anew).abs() < 1e-9, "{cost} from the start {anew}, {} pads left", left.len());
                    if early {
                        // nothing waiting but what the wire laid sets going again
                        w.heap.clear();
                    }
                    r.commit_on(net, &path, &mut w);
                    for v in path.iter().filter_map(|x| if let S::V { v, .. } = x.0 { Some(v as usize) } else { None }) {
                        left.retain(|&x| x != v);
                        if !tree.contains(&v) {
                            tree.push(v);
                            r.starts(v).into_iter().for_each(|s| w.source(s));
                        }
                    }
                }
                let mut anew = Wave::default();
                tree.iter().flat_map(|&v| r.starts(v)).for_each(|s| anew.source(s));
                run_out(&mut r, &mut w);
                run_out(&mut r, &mut anew);
                assert_eq!(w.at.len(), anew.at.len());
                for (s, &k) in &anew.at {
                    let (a, b) = (w.get(s).map(|x| x.1), anew.labels[k as usize].g);
                    assert!(a.is_some_and(|a| (a - b).abs() < 1e-9), "{s:?} at {a:?}, from the start {b}, after {stop} wires");
                }
            }
        }
    }

    #[test]
    fn a_loop_through_a_via_is_cut_out() {
        let row = |n: usize| vec![serde_json::json!([0.2, {}]); n];
        let pad = |x: f64| {
            let sq = [[x - 0.5, 4.5], [x + 0.5, 4.5], [x + 0.5, 5.5], [x - 0.5, 5.5]];
            serde_json::json!({"ref": "P", "num": format!("{x}"), "net": "a", "pos": [x, 5.0], "layers": ["F.Cu", "B.Cu"], "shapes": {"F.Cu": [[sq]], "B.Cu": [[sq]]}, "drill": 0.0})
        };
        let b: Board = serde_json::from_value(serde_json::json!({
            "layers": [{"name": "F.Cu", "type": "signal"}, {"name": "B.Cu", "type": "signal"}],
            "outline": [[[[0.0, 0.0], [20.0, 0.0], [20.0, 10.0], [0.0, 10.0]]]],
            "rules": {"min_clearance": 0.2, "min_track": 0.25, "min_via": 0.6, "min_drill": 0.3, "edge_clearance": 0.3, "hole_clearance": 0.25},
            "classes": {"Default": {"clearance": 0.2, "track_width": 0.25, "via_diameter": 0.6, "via_drill": 0.3}},
            "nets": {"a": {"class": "Default"}},
            "pads": [pad(2.0), pad(18.0)],
            "zones": [],
            "keepouts": [],
            "clr": {"nets": ["a"], "layers": ["*"],
                "ww": {"*": {"TT": row(2), "TV": row(2), "VV": row(2)}},
                "pw": {"*": {"T": row(2), "V": row(2)}},
                "zw": {"*": {"T": [], "V": []}}, "zp": {"*": []}},
        }))
        .unwrap();
        let m = Arc::new(crate::mesh::build(&b, &crate::mesh::MeshOptions::default()).unwrap());
        let mut r = Router::new(m.clone(), &b, Params::default());
        let net = m.net_id("a").unwrap();
        // a site in the middle and one next to it, both with their stars whole
        let mid = |v: &usize| dist(m.xy[*v], [10.0, 5.0]);
        let v = (0..m.xy.len()).filter(|&v| m.kind[v] == Kind::Site).min_by(|a, b| mid(a).total_cmp(&mid(b))).unwrap();
        let w = m.edges.iter().filter(|e| e.contains(&v)).map(|e| e[0] + e[1] - v).find(|&w| m.kind[w] == Kind::Site).unwrap();
        // on the other layer from v round w and back to v
        let mut t = m.vert_tris[v].iter().copied().find(|&t| m.tris[t].contains(&w)).unwrap();
        let mut e = (0..3).map(|k| m.tri_edges[t][k]).find(|&e| m.edges[e].contains(&w) && !m.edges[e].contains(&v)).unwrap();
        let mut round = vec![(S::V { l: 0, v: v as u32, ready: false }, None), (S::V { l: 1, v: v as u32, ready: true }, Some(t))];
        loop {
            t = m.other_tri(e, t).unwrap();
            round.push((S::E { l: 1, e: e as u32, key: 0.5f64.to_bits(), t: t as u32 }, Some(t)));
            if m.tris[t].contains(&v) {
                break;
            }
            e = m.tri_edges[t].iter().copied().find(|&x| x != e && m.edges[x].contains(&w)).unwrap();
        }
        round.push((S::V { l: 1, v: v as u32, ready: false }, None));
        let at = |v: usize, ready: bool| S::V { l: 0, v: v as u32, ready };
        let (p0, p1) = (m.pads[r.net_pads[net][0]].center, m.pads[r.net_pads[net][1]].center);
        let mut path = r.route_connection(net, &[at(p0, true)], &[at(v, false)]).unwrap();
        path.pop();
        path.extend(round);
        path.extend(r.route_connection(net, &[at(v, true)], &[at(p1, false)]).unwrap());
        r.commit(net, &path);
        assert_eq!(r.vias[v], Some(net as u32));
        r.drop_loops(&mut |_| {});
        assert!(r.vias.iter().all(Option::is_none));
        assert!(r.conflicts().is_empty());
        let drift = r.index_drift();
        assert!(drift.is_empty(), "{drift:?}");
        // one path from pad to pad, each chord in the triangle both its states are on
        let (st, pt) = (&r.paths[net][0], &r.path_tris[net][0]);
        assert_eq!((r.paths[net].len(), st[0], st[st.len() - 1]), (1, at(p0, true), at(p1, false)));
        for k in 0..st.len() - 1 {
            let t = pt[k].unwrap() as usize;
            for s in [&st[k], &st[k + 1]] {
                assert!(match *s {
                    S::V { v, .. } => m.tris[t].contains(&(v as usize)),
                    S::E { e, .. } => m.tri_edges[t].contains(&(e as usize)),
                });
            }
        }
    }

    /// A wire that goes over the line between two pads and back along it (its crossings of the mesh happen to lie on
    /// it) meets that line in no other way than one keeping off it, and is pulled taut the same.
    #[test]
    fn a_wire_along_the_line_between_two_pads_is_pulled_taut() {
        let row = |n: usize| vec![serde_json::json!([0.2, {}]); n];
        let pad = |net: &str, num: &str, x: [f64; 2], y: [f64; 2]| {
            let q = [[x[0], y[0]], [x[1], y[0]], [x[1], y[1]], [x[0], y[1]]];
            serde_json::json!({"ref": "P", "num": num, "net": net, "pos": [(x[0] + x[1]) / 2.0, (y[0] + y[1]) / 2.0], "layers": ["F.Cu"], "shapes": {"F.Cu": [[q]]}, "drill": 0.0})
        };
        // a wall on the left: from above it to below it the wire goes through the gap on its right
        let b: Board = serde_json::from_value(serde_json::json!({
            "layers": [{"name": "F.Cu", "type": "signal"}],
            "outline": [[[[0.0, 0.0], [20.0, 0.0], [20.0, 10.0], [0.0, 10.0]]]],
            "rules": {"min_clearance": 0.2, "min_track": 0.25, "min_via": 0.6, "min_drill": 0.3, "edge_clearance": 0.3, "hole_clearance": 0.25},
            "classes": {"Default": {"clearance": 0.2, "track_width": 0.25, "via_diameter": 0.6, "via_drill": 0.3}},
            "nets": {"a": {"class": "Default"}, "b": {"class": "Default"}},
            "pads": [pad("a", "1", [2.5, 3.5], [1.0, 2.0]), pad("a", "2", [2.5, 3.5], [8.0, 9.0]), pad("b", "3", [0.4, 6.5], [4.6, 5.4]), pad("b", "4", [13.5, 14.5], [4.6, 5.4])],
            "zones": [],
            "keepouts": [],
            "clr": {"nets": ["a", "b"], "layers": ["*"],
                "ww": {"*": {"TT": row(3), "TV": row(3), "VV": row(3)}},
                "pw": {"*": {"T": row(4), "V": row(4)}},
                "zw": {"*": {"T": [], "V": []}}, "zp": {"*": []}},
        }))
        .unwrap();
        let m = Arc::new(crate::mesh::build(&b, &crate::mesh::MeshOptions::default()).unwrap());
        let mut r = Router::new(m.clone(), &b, Params::default());
        let net = m.net_id("a").unwrap();
        assert!(r.route_net(net));
        let taut = |r: &Router| crate::geometry::tan_runs(r, &crate::geometry::runs(r))[0].0.pts.clone();
        let want = taut(&r);
        let path: Vec<(S, Option<usize>)> = r.paths[net][0].iter().copied().zip(r.path_tris[net][0].iter().map(|t| t.map(|t| t as usize))).collect();
        let mut met = 0;
        for [u, v] in crate::geometry::obstacle_edges(&r, 0) {
            // the state moved along its edge to the line, or past it by a part of the edge
            let to_line = |s: S, past: f64| {
                let S::E { l, e, t, .. } = s else { return None };
                let [p, q] = m.edges[e as usize].map(|x| (m.xy[v][0] - m.xy[u][0]) * (m.xy[x][1] - m.xy[u][1]) - (m.xy[v][1] - m.xy[u][1]) * (m.xy[x][0] - m.xy[u][0]));
                let k = p / (p - q) + past * (p - q).signum();
                (k > 0.01 && k < 0.99).then(|| S::E { l, e, key: k.to_bits(), t })
            };
            for k in 0..path.len() - 2 {
                for past in [-0.1, 0.1] {
                    let (Some(a), Some(b), Some(c)) = (to_line(path[k].0, past), to_line(path[k + 1].0, 0.0), to_line(path[k + 2].0, 0.0)) else { continue };
                    let mut p = path.clone();
                    (p[k].0, p[k + 1].0, p[k + 2].0) = (a, b, c);
                    r.ripup(net);
                    r.commit(net, &p);
                    let got = taut(&r);
                    assert!(got.len() == want.len() && got.iter().zip(&want).all(|(a, b)| dist(*a, *b) < 1e-9), "{got:?}, not {want:?}");
                    met += 1;
                }
            }
        }
        assert!(met > 0);
    }

    #[test]
    fn widths_across_a_cut() {
        // as wide at one end as at the other: their sum
        assert_eq!(widths(&[(3, 3), (5, 5)]), (8, 8));
        // each narrow by the first end only: one narrows, those beyond it do not
        assert_eq!(widths(&[(1, 3), (1, 3), (1, 3)]), (7, 9));
        // narrow by the end each is next to: none is in the other's way, a wire outside both sees one of them wide
        assert_eq!(widths(&[(1, 3), (3, 1)]), (2, 4));
        // the room with one more wire: at each place it may take, no more than told by `split`, and that at one
        let ws = [(1, 3), (2, 2), (4, 1), (1, 5)];
        let (most, split) = widths(&ws);
        for w in [(1, 1), (1, 3), (4, 2)] {
            let with = (0..=ws.len()).map(|k| widths(&[&ws[..k], &[w], &ws[k..]].concat()).0).max().unwrap();
            assert_eq!(with, (split + w.0.min(w.1)).max(most + w.0.max(w.1)));
        }
    }

    #[test]
    fn crowded_keys_are_spread() {
        assert_eq!(spread_keys(vec![0.5, 0.25, 0.5]), None);
        // nearer than `same` tells apart: their order stays, two pieces at one place stay together
        assert_eq!(spread_keys(vec![9e-13, 4.5e-13, 0.5, 9e-13]), Some(vec![(4.5e-13, 0.25), (9e-13, 0.5), (0.5, 0.75)]));
        assert!(spread_keys(vec![1.0 - 1e-9]).is_some());
    }

    #[test]
    fn gap_keys_skip_a_doubly_taken_place() {
        let mut out = Vec::new();
        gap_keys(vec![0.5], &mut out);
        assert_eq!(out, vec![0.25, 0.75]);
        // two pieces of one net at 0.25: no gap at 0.25 itself
        gap_keys(vec![0.25, 0.25], &mut out);
        assert_eq!(out, vec![0.125, 0.625]);
    }
}
