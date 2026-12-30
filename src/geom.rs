// SPDX-FileCopyrightText: 2026 Sergei Gavrilov
// SPDX-License-Identifier: AGPL-3.0-only
//! Small planar geometry.

use crate::fm::Portable;
use crate::board::Pt;

pub fn dist(a: Pt, b: Pt) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}

pub fn lerp(a: Pt, b: Pt, u: f64) -> Pt {
    [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u]
}

pub fn seg_dist(p: Pt, a: Pt, b: Pt) -> f64 {
    dist(p, seg_near(p, a, b))
}

/// The point of the segment a-b nearest p.
pub fn seg_near(p: Pt, a: Pt, b: Pt) -> Pt {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let u = if l2 > 0.0 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    [a[0] + u * dx, a[1] + u * dy]
}

/// Does the ray from p along +x cross the segment a-b.
fn crosses(p: Pt, a: Pt, b: Pt) -> bool {
    (a[1] > p[1]) != (b[1] > p[1]) && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]
}

/// Point inside a ring (crossing parity).
pub fn in_ring(p: Pt, ring: &[Pt]) -> bool {
    let mut inside = false;
    let n = ring.len();
    let mut j = n - 1;
    for i in 0..n {
        if crosses(p, ring[i], ring[j]) {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Inside a polygon with holes.
pub fn in_poly(p: Pt, poly: &[Vec<Pt>]) -> bool {
    !poly.is_empty() && in_ring(p, &poly[0]) && !poly[1..].iter().any(|h| in_ring(p, h))
}

/// Distance from a point to the ring boundary (not 0 inside: it measures to the outline only).
pub fn ring_dist(p: Pt, ring: &[Pt]) -> f64 {
    let n = ring.len();
    (0..n).map(|i| seg_dist(p, ring[i], ring[(i + 1) % n])).fold(f64::INFINITY, f64::min)
}

/// Polygons with holes for many points: `in_poly` of any and the least `ring_dist`, by the segments near the point.
pub struct Polys {
    /// the distance told exactly up to here
    reach: f64,
    /// the cells' corner and side, and how many along x and y
    at: Pt,
    cell: f64,
    n: [usize; 2],
    /// by cells: the segments (a point and the next) whose box is within reach
    near: Vec<Vec<[Pt; 2]>>,
    /// by rows of cells: segments (polygon, ring of it, a point, the one before) spanning them, by polygon and ring
    rows: Vec<Vec<(usize, usize, Pt, Pt)>>,
}

impl Polys {
    pub fn new<'a>(polys: impl Iterator<Item = &'a [Vec<Pt>]>, reach: f64) -> Polys {
        let polys: Vec<&[Vec<Pt>]> = polys.collect();
        let pts: Vec<Pt> = polys.iter().flat_map(|p| p.iter()).flatten().copied().collect();
        if pts.is_empty() {
            return Polys { reach, at: [0.0; 2], cell: 1.0, n: [0; 2], near: Vec::new(), rows: Vec::new() };
        }
        // (past the reach by the rounding of a distance)
        let pad = reach + 1e-9;
        let bb = bbox(&pts);
        let at = [bb[0] - pad, bb[1] - pad];
        let (w, h) = (bb[2] + pad - at[0], bb[3] + pad - at[1]);
        let cell = reach.max(w.max(h) / 1000.0);
        let n = [(w / cell) as usize + 1, (h / cell) as usize + 1];
        let mut out = Polys { reach, at, cell, n, near: vec![Vec::new(); n[0] * n[1]], rows: vec![Vec::new(); n[1]] };
        for (pi, poly) in polys.iter().enumerate() {
            for (ri, ring) in poly.iter().enumerate() {
                let len = ring.len();
                for i in 0..len {
                    let (a, b, z) = (ring[i], ring[(i + 1) % len], ring[(i + len - 1) % len]);
                    for y in out.along(1, a[1].min(z[1]))..=out.along(1, a[1].max(z[1])) {
                        out.rows[y].push((pi, ri, a, z));
                    }
                    for x in out.along(0, a[0].min(b[0]) - pad)..=out.along(0, a[0].max(b[0]) + pad) {
                        for y in out.along(1, a[1].min(b[1]) - pad)..=out.along(1, a[1].max(b[1]) + pad) {
                            out.near[x * n[1] + y].push([a, b]);
                        }
                    }
                }
            }
        }
        out
    }

    /// The cell of coordinate v along axis k, the nearest one if off the grid.
    fn along(&self, k: usize, v: f64) -> usize {
        (((v - self.at[k]) / self.cell).max(0.0) as usize).min(self.n[k] - 1)
    }

    /// `in_poly` of any of the polygons.
    pub fn contain(&self, p: Pt) -> bool {
        if self.rows.is_empty() {
            return false;
        }
        self.rows[self.along(1, p[1])].chunk_by(|x, y| x.0 == y.0).any(|poly| {
            let odd = |ring: &[(usize, usize, Pt, Pt)]| ring.iter().filter(|x| crosses(p, x.2, x.3)).count() % 2 == 1;
            let mut outer = false;
            let holed = poly.chunk_by(|x, y| x.1 == y.1).any(|ring| if ring[0].1 == 0 { outer = odd(ring); !outer } else { odd(ring) });
            outer && !holed
        })
    }

    /// The distance to the nearest contour, infinite past `reach`.
    pub fn dist(&self, p: Pt) -> f64 {
        let off = |k: usize| p[k] < self.at[k] || p[k] >= self.at[k] + self.cell * self.n[k] as f64;
        if self.near.is_empty() || off(0) || off(1) {
            return f64::INFINITY;
        }
        self.near[self.along(0, p[0]) * self.n[1] + self.along(1, p[1])].iter().map(|s| seg_dist(p, s[0], s[1])).filter(|&d| d <= self.reach).fold(f64::INFINITY, f64::min)
    }
}

/// Ring without the duplicate closing point.
pub fn open_ring(r: &[Pt]) -> Vec<Pt> {
    let mut v = r.to_vec();
    if v.len() > 1 && v[0] == v[v.len() - 1] {
        v.pop();
    }
    v
}

/// Douglas–Peucker for a closed ring; tol in mm.
pub fn simplify_ring(r: &[Pt], tol: f64) -> Vec<Pt> {
    let r = open_ring(r);
    if r.len() <= 4 {
        return r;
    }
    // cut the ring at the two points farthest from each other
    let i0 = 0;
    let i1 = (0..r.len()).max_by(|&a, &b| dist(r[i0], r[a]).total_cmp(&dist(r[i0], r[b]))).unwrap();
    let mut keep = vec![false; r.len()];
    keep[i0] = true;
    keep[i1] = true;
    fn dp(r: &[Pt], idx: &[usize], tol: f64, keep: &mut [bool]) {
        if idx.len() < 3 {
            return;
        }
        let (a, b) = (r[idx[0]], r[idx[idx.len() - 1]]);
        let (k, d) = idx[1..idx.len() - 1]
            .iter()
            .enumerate()
            .map(|(k, &i)| (k + 1, seg_dist(r[i], a, b)))
            .max_by(|x, y| x.1.total_cmp(&y.1))
            .unwrap();
        if d > tol {
            keep[idx[k]] = true;
            dp(r, &idx[..=k], tol, keep);
            dp(r, &idx[k..], tol, keep);
        }
    }
    let n = r.len();
    let first: Vec<usize> = (i0..=i1).collect();
    let second: Vec<usize> = (i1..=n).map(|i| i % n).collect();
    dp(&r, &first, tol, &mut keep);
    dp(&r, &second, tol, &mut keep);
    let out: Vec<Pt> = (0..n).filter(|&i| keep[i]).map(|i| r[i]).collect();
    if out.len() >= 3 { out } else { r }
}

pub fn centroid(r: &[Pt]) -> Pt {
    let n = r.len() as f64;
    [r.iter().map(|p| p[0]).sum::<f64>() / n, r.iter().map(|p| p[1]).sum::<f64>() / n]
}

/// A point strictly inside a simple ring (convex or not): inside the ear at its leftmost vertex, or
/// halfway to the nearest vertex that cuts into that ear.
pub fn inner_pt(r: &[Pt]) -> Pt {
    let n = r.len();
    let i = (0..n).min_by(|&a, &c| r[a][0].total_cmp(&r[c][0]).then(r[a][1].total_cmp(&r[c][1]))).unwrap();
    let (a, v, c) = (r[(i + n - 1) % n], r[i], r[(i + 1) % n]);
    let ear = [a, v, c];
    let cut = (0..n).filter(|&k| k != i && k != (i + n - 1) % n && k != (i + 1) % n && in_ring(r[k], &ear)).min_by(|&p, &q| dist(r[p], v).total_cmp(&dist(r[q], v)));
    match cut {
        Some(k) => lerp(v, r[k], 0.5),
        None => centroid(&ear),
    }
}

pub fn bbox(r: &[Pt]) -> [f64; 4] {
    let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for p in r {
        b[0] = b[0].min(p[0]);
        b[1] = b[1].min(p[1]);
        b[2] = b[2].max(p[0]);
        b[3] = b[3].max(p[1]);
    }
    b
}

fn orient(a: Pt, b: Pt, c: Pt) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// Segments intersect (touching included).
pub fn segs_cross(a: Pt, b: Pt, c: Pt, d: Pt) -> bool {
    let (d1, d2, d3, d4) = (orient(c, d, a), orient(c, d, b), orient(a, b, c), orient(a, b, d));
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
        return true;
    }
    let on = |p: Pt, q: Pt, r: Pt| seg_dist(r, p, q) < 1e-9;
    on(c, d, a) || on(c, d, b) || on(a, b, c) || on(a, b, d)
}

/// Distance between segments ab and cd.
pub fn seg_seg_dist(a: Pt, b: Pt, c: Pt, d: Pt) -> f64 {
    if segs_cross(a, b, c, d) {
        return 0.0;
    }
    seg_dist(a, c, d).min(seg_dist(b, c, d)).min(seg_dist(c, a, b)).min(seg_dist(d, a, b))
}

/// Rings overlap (boundaries intersect or one lies inside the other).
pub fn rings_overlap(a: &[Pt], b: &[Pt]) -> bool {
    let (ba, bb) = (bbox(a), bbox(b));
    if ba[2] < bb[0] || bb[2] < ba[0] || ba[3] < bb[1] || bb[3] < ba[1] {
        return false;
    }
    for i in 0..a.len() {
        for j in 0..b.len() {
            if segs_cross(a[i], a[(i + 1) % a.len()], b[j], b[(j + 1) % b.len()]) {
                return true;
            }
        }
    }
    in_ring(a[0], b) || in_ring(b[0], a)
}

/// Distance between rings (0 if they overlap).
pub fn rings_dist(a: &[Pt], b: &[Pt]) -> f64 {
    if rings_overlap(a, b) {
        return 0.0;
    }
    let d1 = a.iter().map(|&p| ring_dist(p, b)).fold(f64::INFINITY, f64::min);
    let d2 = b.iter().map(|&p| ring_dist(p, a)).fold(f64::INFINITY, f64::min);
    d1.min(d2)
}

/// Rotation about c by deg degrees in the KiCad sense (counterclockwise on screen, y axis down).
pub fn rotate_kicad(p: Pt, c: Pt, deg: f64) -> Pt {
    let (s, co) = deg.to_radians().psin_cos();
    let (dx, dy) = (p[0] - c[0], p[1] - c[1]);
    [c[0] + dx * co + dy * s, c[1] - dx * s + dy * co]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn polygons_by_cells_as_one_by_one() {
        let round = |c: Pt, r: f64, n: usize| (0..=n).map(|k| std::f64::consts::TAU * (k % n) as f64 / n as f64).map(|a| [c[0] + r * a.cos(), c[1] + r * a.sin()]).collect::<Vec<Pt>>();
        // a square with a hole, a disk over its side, one apart from both and an open ring
        let polys = [
            vec![vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]], round([3.0, 3.0], 1.5, 24), round([7.0, 6.0], 2.0, 7)],
            vec![round([10.0, 5.0], 1.0, 32)],
            vec![round([14.0, 1.0], 0.3, 12)],
        ];
        for reach in [0.05, 0.7, 30.0] {
            let all = Polys::new(polys.iter().map(|p| &p[..]), reach);
            for k in 0..160 * 130 {
                // (every tenth on the lines of the square)
                let p = [-1.0 + (k / 130) as f64 * 0.1, -1.0 + (k % 130) as f64 * 0.1];
                let d = polys.iter().flatten().map(|r| ring_dist(p, r)).fold(f64::INFINITY, f64::min);
                assert_eq!(all.dist(p), if d <= reach { d } else { f64::INFINITY }, "{p:?} within {reach}");
                assert_eq!(all.contain(p), polys.iter().any(|x| in_poly(p, x)), "{p:?} within {reach}");
            }
        }
        let none = Polys::new(std::iter::empty(), 1.0);
        assert!(!none.contain([0.0, 0.0]) && none.dist([0.0, 0.0]) == f64::INFINITY);
    }

    #[test]
    fn inner_point_of_concave_rings() {
        let l = [[0.0, 0.0], [3.0, 0.0], [3.0, 1.0], [1.0, 1.0], [1.0, 3.0], [0.0, 3.0]];
        // a U open upwards: its centroid lies in the gap
        let u = [[0.0, 0.0], [3.0, 0.0], [3.0, 3.0], [2.0, 3.0], [2.0, 1.0], [1.0, 1.0], [1.0, 3.0], [0.0, 3.0]];
        assert!(!in_ring(centroid(&u), &u));
        // a ring whose leftmost vertex has a reflex neighbour cutting into its ear
        let notch = [[0.0, 0.0], [4.0, -2.0], [0.5, 0.0], [4.0, 2.0]];
        for r in [&l[..], &u[..], &notch[..]] {
            let p = inner_pt(r);
            assert!(in_ring(p, r) && ring_dist(p, r) > 1e-6, "{p:?}");
        }
    }

    #[test]
    fn segment_distances() {
        assert!((seg_seg_dist([0.0, 0.0], [2.0, 0.0], [1.0, 1.0], [1.0, 3.0]) - 1.0).abs() < 1e-12);
        assert_eq!(seg_seg_dist([0.0, 0.0], [2.0, 2.0], [0.0, 2.0], [2.0, 0.0]), 0.0);
        assert!((seg_dist([3.0, 4.0], [0.0, 0.0], [0.0, 0.0]) - 5.0).abs() < 1e-12);
    }
}
