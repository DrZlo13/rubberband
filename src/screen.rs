//! The cut test's screen on a GPU. For each cut of `theory::check`: whether it is tested at all, and whether it may
//! be short, from the bands crossing it found exactly as the processor finds them (the same cells walked, the same
//! test in whole nanometres), so its answer holds on any device. Each crossing found takes its wire's width, a band's
//! room and the most spacing its net keeps to any other (whatever the order of the wires across, no spacing between
//! two of them is more), and the cut's ends the most clearance they can take: a cut whose length holds that much
//! fits; the others (a few in ten thousand) are tested again on the processor.

use cubecl::prelude::*;
use std::sync::OnceLock;

/// No band.
pub const NONE: u32 = u32::MAX;
/// A cell of the band grid, nm (`theory::CELL`).
pub const CELL_NM: i64 = 500_000;
/// Coordinates within this of the origin keep every product of the screen in 64 bits, nm.
pub const REACH_NM: i64 = 1 << 29;

/// Settled by the screen: no content and no terminal at an end (not tested).
pub const UNTESTED: u8 = 0;
/// Settled: tested, and its content fits.
pub const FITS: u8 = 1;
/// To be tested on the processor: it may be short.
pub const MAYBE: u8 = 2;

/// The sketch as the screen reads it: band segments and their grid by layer.
pub struct Sketch {
    /// per segment: its ends (x, y, x, y), nm
    pub seg: Vec<i64>,
    /// per segment: its band, and the integer square root of its length squared (nm)
    pub seg_band: Vec<u32>,
    pub seg_root: Vec<i64>,
    pub band_net: Vec<u32>,
    /// per layer: the box of cells (x0, y0, w, h) and where its cells start in `start`
    pub grid_box: Vec<i64>,
    /// per cell of each layer's box, then one past the last: where its segments start in `items`
    pub start: Vec<u32>,
    pub items: Vec<u32>,
    /// per layer and net (`l * nets + n`): the most room a wire of the net takes across a cut (its width, a
    /// band's room, the most spacing it keeps to any wire), half-nanometres
    pub share: Vec<i64>,
    pub nets: u32,
}

/// Cuts as the screen reads them, as few bytes as they take: tens of millions go to the device in a cut test.
pub struct Cuts {
    /// per cut: its ends (x, y, x, y), nm (a board within ±2 m)
    ends: Vec<[i32; 4]>,
    /// per cut: its layer and, in bit 16, whether an end is a terminal; the bands of terminals at its ends (not its
    /// content)
    info: Vec<[u32; 3]>,
    /// per cut: the most its ends' clearances can take, half-nanometres
    bound: Vec<i64>,
}

/// A cut for the screen: its layer, ends (nm), the bands of terminals at its ends, whether an end is a terminal,
/// the most its ends' clearances can take.
pub type Cut = (usize, [i64; 2], [i64; 2], [u32; 2], bool, i64);

impl Cuts {
    /// The cuts `of`, put in their arrays together (many of them).
    pub fn of(cuts: impl rayon::iter::IndexedParallelIterator<Item = Cut>) -> Cuts {
        use rayon::prelude::*;
        let nm = |x: i64| i32::try_from(x).expect("a board within ±2 m");
        let (ends, (info, bound)) = cuts
            .map(|(l, a, b, bands, term, bound)| ([nm(a[0]), nm(a[1]), nm(b[0]), nm(b[1])], ([l as u32 | (term as u32) << 16, bands[0], bands[1]], bound)))
            .unzip();
        Cuts { ends, info, bound }
    }

    pub fn len(&self) -> usize {
        self.bound.len()
    }

    pub fn is_empty(&self) -> bool {
        self.bound.is_empty()
    }
}

type Client = cubecl::client::Client;

/// The device, found once: of what the build links and the machine has, a discrete GPU before an integrated one
/// (a desktop with a graphics card often has a processor with graphics of its own too), before a virtual one or a
/// software one.
fn client() -> Option<&'static Client> {
    use cubecl::device::WgpuDeviceKind as K;
    static C: OnceLock<Option<Client>> = OnceLock::new();
    let rank = |d: &cubecl::Device| match d {
        cubecl::Device::Wgpu(w) => match w.kind {
            K::DiscreteGpu(_) => 1,
            K::IntegratedGpu(_) => 2,
            K::Cpu => 4,
            _ => 3,
        },
        _ => 0,
    };
    C.get_or_init(|| cubecl::Device::enumerate_all().into_iter().min_by_key(rank).map(|d| d.client())).as_ref()
}

/// A sketch on the device.
pub struct Screen {
    client: &'static Client,
    bufs: Vec<(cubecl::server::Handle, usize)>,
    nets: u32,
}

impl Screen {
    /// The sketch on the device; none where there is no device.
    pub fn new(sk: &Sketch) -> Option<Screen> {
        let client = client()?;
        let up64 = |v: &Vec<i64>| (client.create_from_slice(i64::as_bytes(if v.is_empty() { &[0] } else { v })), v.len().max(1));
        let up32 = |v: &Vec<u32>| (client.create_from_slice(u32::as_bytes(if v.is_empty() { &[0] } else { v })), v.len().max(1));
        let bufs = vec![up64(&sk.seg), up32(&sk.seg_band), up64(&sk.seg_root), up32(&sk.band_net), up64(&sk.grid_box), up32(&sk.start), up32(&sk.items), up64(&sk.share)];
        Some(Screen { client, bufs, nets: sk.nets })
    }

    /// The cuts sent to the device, their verdicts to be read when they are needed: the processor goes on (listing
    /// the next run of cuts) while the device tests these.
    pub fn submit(&self, cuts: &Cuts) -> Pending {
        let n = cuts.len();
        let c = self.client;
        if n == 0 {
            return Pending { client: c, out: None, _inputs: Vec::new() };
        }
        let ends = c.create_from_slice(i32::as_bytes(cuts.ends.as_flattened()));
        let info = c.create_from_slice(u32::as_bytes(cuts.info.as_flattened()));
        let bound = c.create_from_slice(i64::as_bytes(&cuts.bound));
        let out = c.empty(n * 4);
        let b = |i: usize| unsafe { BufferArg::from_raw_parts(self.bufs[i].0.clone(), self.bufs[i].1) };
        const DIM: u32 = 64;
        // a launch at a time of at most this many cuts: a GPU that draws the screen too has a launch stopped that
        // runs for more than a few seconds (Windows' timeout detection)
        const LAUNCH: usize = 1 << 18;
        for first in (0..n).step_by(LAUNCH) {
            let groups = (n - first).min(LAUNCH).div_ceil(DIM as usize) as u32;
            screen_k::launch(
                c,
                CubeCount::Static(groups, 1, 1),
                CubeDim::new_1d(DIM),
                unsafe { BufferArg::from_raw_parts(ends.clone(), n * 4) },
                unsafe { BufferArg::from_raw_parts(info.clone(), n * 3) },
                unsafe { BufferArg::from_raw_parts(bound.clone(), n) },
                b(0),
                b(1),
                b(2),
                b(3),
                b(4),
                b(5),
                b(6),
                b(7),
                unsafe { BufferArg::from_raw_parts(out.clone(), n) },
                self.nets,
                first as u32,
                n as u32,
            );
            // its own submission: launches queued together run (and are timed) as one
            c.flush().expect("GPU screen");
        }
        Pending { client: c, out: Some(out), _inputs: vec![ends, info, bound] }
    }
}

/// Cuts on the device (`Screen::submit`), with their buffers.
pub struct Pending {
    client: &'static Client,
    out: Option<cubecl::server::Handle>,
    _inputs: Vec<cubecl::server::Handle>,
}

impl Pending {
    /// Each cut's verdict, `UNTESTED`, `FITS` or `MAYBE`, once the device is done with them.
    pub fn verdicts(self) -> Vec<u8> {
        match self.out {
            Some(out) => u32::from_bytes(&self.client.read_one_unchecked(out)).iter().map(|&v| v as u8).collect(),
            None => Vec::new(),
        }
    }
}

#[cube]
fn orient(ax: i64, ay: i64, bx: i64, by: i64, cx: i64, cy: i64) -> i64 {
    (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
}

#[cube]
fn floor_div(x: i64, d: i64) -> i64 {
    let q = x / d;
    if x % d != 0 && x < 0 { q - 1 } else { q }
}

/// The room the wires take that cross the cut a-b in one cell (`theory::Sketch::crossings`, `crossing`): more than
/// none where any does (each takes a band's room).
#[cube]
#[allow(clippy::too_many_arguments)]
fn cell_crossings(
    gx: i64,
    gy: i64,
    x0: i64,
    y0: i64,
    w: i64,
    h: i64,
    s0: i64,
    ax: i64,
    ay: i64,
    bx: i64,
    by: i64,
    skip_a: u32,
    skip_b: u32,
    share0: u32,
    seg: &[i64],
    seg_band: &[u32],
    seg_root: &[i64],
    band_net: &[u32],
    start: &[u32],
    items: &[u32],
    share: &[i64],
) -> i64 {
    let mut room = 0i64.runtime();
    let cx = gx - x0;
    let cy = gy - y0;
    if cx >= 0 && cy >= 0 && cx < w && cy < h {
        let cell = (s0 + cy * w + cx) as usize;
        for t in start[cell]..start[cell + 1] {
            let su = items[t as usize] as usize;
            let band = seg_band[su];
            if band != skip_a && band != skip_b {
                let (ccx, ccy, ddx, ddy) = (seg[su * 4], seg[su * 4 + 1], seg[su * 4 + 2], seg[su * 4 + 3]);
                let oc = orient(ax, ay, bx, by, ccx, ccy);
                let od = orient(ax, ay, bx, by, ddx, ddy);
                if (oc < 0 && od >= 0) || (oc >= 0 && od < 0) {
                    let oa = orient(ccx, ccy, ddx, ddy, ax, ay);
                    let ob = orient(ccx, ccy, ddx, ddy, bx, by);
                    let pa = if oa < 0 { -oa } else { oa };
                    let pb = if ob < 0 { -ob } else { ob };
                    // open: an end within a nanometre of the segment's line is on it
                    if ((oa < 0 && ob >= 0) || (oa >= 0 && ob < 0)) && pa > seg_root[su] && pb > seg_root[su] {
                        room += share[(share0 + band_net[band as usize]) as usize];
                    }
                }
            }
        }
    }
    room
}

#[cube(launch)]
#[allow(clippy::too_many_arguments)]
fn screen_k(
    ends: &[i32],
    info: &[u32],
    bound: &[i64],
    seg: &[i64],
    seg_band: &[u32],
    seg_root: &[i64],
    band_net: &[u32],
    grid_box: &[i64],
    start: &[u32],
    items: &[u32],
    share: &[i64],
    out: &mut [u32],
    nets: u32,
    first: u32,
    n: u32,
) {
    let i = first + CUBE_POS_X * CUBE_DIM_X + UNIT_POS_X;
    if i < n {
        let iu = i as usize;
        let (ax, ay) = (i64::cast_from(ends[iu * 4]), i64::cast_from(ends[iu * 4 + 1]));
        let (bx, by) = (i64::cast_from(ends[iu * 4 + 2]), i64::cast_from(ends[iu * 4 + 3]));
        let l = info[iu * 3] & 0xffff;
        let (skip_a, skip_b, term) = (info[iu * 3 + 1], info[iu * 3 + 2], info[iu * 3] >> 16);
        let mut verdict = 0u32.runtime();
        if ax != bx || ay != by {
            let lu = l as usize;
            let (x0, y0, w, h, s0) = (grid_box[lu * 5], grid_box[lu * 5 + 1], grid_box[lu * 5 + 2], grid_box[lu * 5 + 3], grid_box[lu * 5 + 4]);
            let share0 = l * nets;
            let mut room = 0i64.runtime();
            // the cells walked exactly as `theory::cells`: where it passes through a corner, the two beside it too
            let mut x = floor_div(ax, CELL_NM);
            let mut y = floor_div(ay, CELL_NM);
            let x1 = floor_div(bx, CELL_NM);
            let y1 = floor_div(by, CELL_NM);
            let dx = if bx > ax { bx - ax } else { ax - bx };
            let dy = if by > ay { by - ay } else { ay - by };
            let sx = if bx > ax { 1i64 } else { -1i64 };
            let sy = if by > ay { 1i64 } else { -1i64 };
            let mut nx = if sx > 0 { (x + 1) * CELL_NM - ax } else { ax - x * CELL_NM };
            let mut ny = if sy > 0 { (y + 1) * CELL_NM - ay } else { ay - y * CELL_NM };
            room += cell_crossings(x, y, x0, y0, w, h, s0, ax, ay, bx, by, skip_a, skip_b, share0, seg, seg_band, seg_root, band_net, start, items, share);
            while x != x1 || y != y1 {
                let mut ord = 0i32.runtime();
                if x == x1 {
                    ord = 1i32;
                } else if y == y1 {
                    ord = -1i32;
                } else {
                    let lhs = nx * dy;
                    let rhs = ny * dx;
                    if lhs < rhs {
                        ord = -1i32;
                    } else if lhs > rhs {
                        ord = 1i32;
                    }
                }
                if ord < 0 {
                    x += sx;
                    nx += CELL_NM;
                } else if ord > 0 {
                    y += sy;
                    ny += CELL_NM;
                } else {
                    room += cell_crossings(x + sx, y, x0, y0, w, h, s0, ax, ay, bx, by, skip_a, skip_b, share0, seg, seg_band, seg_root, band_net, start, items, share);
                    room += cell_crossings(x, y + sy, x0, y0, w, h, s0, ax, ay, bx, by, skip_a, skip_b, share0, seg, seg_band, seg_root, band_net, start, items, share);
                    x += sx;
                    y += sy;
                    nx += CELL_NM;
                    ny += CELL_NM;
                }
                room += cell_crossings(x, y, x0, y0, w, h, s0, ax, ay, bx, by, skip_a, skip_b, share0, seg, seg_band, seg_root, band_net, start, items, share);
            }
            if room > 0 || term != 0 {
                verdict = 1u32;
                // more than the cut's length (`theory::SHORT` beyond it)?
                let need = room + bound[iu] - 2;
                if need > 0 {
                    let m = need as u64;
                    let (ux, uy) = (dx as u64, dy as u64);
                    if m * m > 4u64 * (ux * ux + uy * uy) {
                        verdict = 2u32;
                    }
                }
            }
        }
        out[iu] = verdict;
    }
}
