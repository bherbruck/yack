// yack: the nearest point of a spline surface, certain to within the tolerance: branch and bound over its Bézier patches.
// Adapted from springrep@f2ad60e src/geom/nurbs.rs `bounded`, `bounded_to`, `BoundNets`, `Piece`, `Bound` (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: written onto yack's spline surface: checked access in place of indexing, no cached nets (each is
// worked out where used) and no patch tree (the patches' boxes are sorted by their gap); the seeds' answer
// is `NurbsSurface::project`; unrouted: nothing calls it yet (w-h6, S2a).
//! The nearest point of a spline surface to a point, certain to within [`tol::LINEAR`], where the
//! seeds' answer is not: a surface folded back on itself, or narrowing past its face, can put every
//! nearby seed in the basin of a farther point. Branch and bound over the surface's Bézier patches
//! (Y. L. Ma and W. T. Hewitt, "Point inversion and projection for NURBS curve and surface: control
//! polygon approach", CAGD 20, 2003; I. Selimovic, "Improved algorithms for the projection of points on
//! NURBS curves and surfaces", CAGD 23, 2006).
//!
//! A patch, or a piece of one, is set aside where it cannot come nearer than the best point so far by
//! more than the tolerance: where the box of its control points is that far off (with positive weights
//! the patch lies in their convex hull), or where the squared distance, a polynomial in Bernstein form
//! over the piece once multiplied by the squared weight, has every control value that large. A piece
//! left is done with once its stationary points are known: a nearer point inside a patch is a zero of
//! the squared distance's gradient, and one on a side of a patch, where the surface may kink or end, a
//! zero of its derivative along that side, or a corner. Each is ruled out where a Bernstein form keeps
//! one sign. Inside a piece where interval bounds on the gradient's derivatives leave room for one
//! stationary point at most, an interval Newton step (R. E. Moore, *Interval Analysis*, 1966) rules it
//! out, or the surface's own search finds it; along a side whose derivative is monotone, Newton's method
//! on a bracket finds it. A piece neither set aside nor done with is halved across its longer side,
//! until it is smaller than the tolerance.
#![allow(dead_code)] // unrouted until `NurbsSurface::project` is switched to it (w-h6 S2)

use std::sync::OnceLock;

use super::{
    NurbsSurface,
    bernstein::{Net, mul, scalar_casteljau},
    bezier::Bezier,
};
use crate::{
    math::{Aabb, Point3, Vec2, Vec3},
    tol,
};

/// Halvings of a Bézier patch before the search takes a piece it could not settle as settled by its corners.
const BOUND_DEPTH: usize = 64;

/// Pieces one search looks at before it takes the rest as settled by their corners.
const BOUND_BUDGET: usize = 1 << 14;

/// The squared distance from `p` to the box `b`.
fn box_gap2(b: &Aabb, p: Point3) -> f64 {
    (0..3)
        .map(|k| {
            let (lo, hi, x) = (b.min[k], b.max[k], p[k]);
            let d = (lo - x).max(x - hi).max(0.0);
            d * d
        })
        .sum()
}

/// What the search needs of a Bézier patch that does not depend on the point. With `X` the
/// homogeneous coordinates about the patch's own `centre` and `W` the weight, the offset `Q = X − p W`
/// of a point `p` about it has `Q·Q = X·X − 2 p·(X W) + |p|² W²`, so the squared distance's
/// polynomials for any point are one sum of five fixed ones. `qq` holds `X·X`, `X W` (three) and `W²`,
/// in Bernstein form; the gradient's holds `W·B_u / 2 − W_u·B` for each `B` of them, and its
/// counterpart across v. About the centre the sum loses no more to cancellation than the patch's size
/// and the point's distance allow.
struct BoundNets {
    centre: Point3,
    w: Net,
    qq: [Net; 5],
    /// `gu` and `gv`, worked out on first use: most patches are set aside on `qq` alone.
    grad: OnceLock<[[Net; 5]; 2]>,
}

impl BoundNets {
    fn of(bz: &Bezier) -> BoundNets {
        let net = |f: &dyn Fn(&[f64; 4]) -> f64| Net { rows: bz.rows, cols: bz.cols, c: bz.net.iter().map(f).collect() };
        let bb = bz.bbox();
        let centre = (bb.min + bb.max) * 0.5;
        let w = net(&|h| h[3]);
        let x: [Net; 3] = std::array::from_fn(|k| net(&|h| h.get(k).copied().unwrap_or(f64::NAN) - centre[k] * h[3]));
        let qq = [
            x[0].times(&x[0]).plus(&x[1].times(&x[1])).plus(&x[2].times(&x[2])),
            x[0].times(&w),
            x[1].times(&w),
            x[2].times(&w),
            w.times(&w),
        ];
        BoundNets { centre, w, qq, grad: OnceLock::new() }
    }

    fn grad(&self) -> &[[Net; 5]; 2] {
        self.grad.get_or_init(|| {
            let (w, qq) = (&self.w, &self.qq);
            let g = |across_u: bool| -> [Net; 5] {
                let wd = w.derivative(across_u);
                std::array::from_fn(|k| match qq.get(k) {
                    Some(q) => w.times(&q.derivative(across_u)).scaled(0.5).minus(&wd.times(q)),
                    None => w.clone(),
                })
            };
            [g(true), g(false)]
        })
    }

    /// The sum of `b` that stands for `p`: `b₀ − 2 q·(b₁, b₂, b₃) + |q|² b₄` for `q` the point about
    /// the centre.
    fn at(&self, b: &[Net; 5], p: Point3) -> Net {
        let q = p - self.centre;
        let k = [1.0, -2.0 * q.x, -2.0 * q.y, -2.0 * q.z, q.norm2()];
        let mut c = vec![0.0; b[0].c.len()];
        for (net, &f) in b.iter().zip(&k) {
            for (x, &y) in c.iter_mut().zip(&net.c) {
                *x += f * y;
            }
        }
        Net { rows: b[0].rows, cols: b[0].cols, c }
    }
}

/// A piece of a Bézier patch in the search, with polynomials over it in Bernstein form for the point
/// `p`: with `Q = X − p·W` the homogeneous offset, `qq = Q·Q` and `ww = W²`, whose ratio is the squared
/// distance, and `W·Q·Q_u − W_u·Q·Q` and its like across v, which have the signs of the squared
/// distance's derivatives, as `W > 0`.
struct Piece {
    bz: Bezier,
    qq: Net,
    ww: Net,
    grad: [Net; 2],
}

impl Piece {
    /// The whole patch `bz`, with its polynomials for `p` from the patch's own `nets`, `qq` among them.
    fn of(bz: &Bezier, nets: &BoundNets, qq: Net, p: Point3) -> Piece {
        Piece { bz: bz.clone(), qq, ww: nets.qq[4].clone(), grad: nets.grad().each_ref().map(|g| nets.at(g, p)) }
    }

    fn halves(&self, across_u: bool) -> [Piece; 2] {
        let [b0, b1] = self.bz.halves(across_u);
        let [q0, q1] = self.qq.halves(across_u);
        let [w0, w1] = self.ww.halves(across_u);
        let [gu, gv] = &self.grad;
        let ([u0, u1], [v0, v1]) = (gu.halves(across_u), gv.halves(across_u));
        [Piece { bz: b0, qq: q0, ww: w0, grad: [u0, v0] }, Piece { bz: b1, qq: q1, ww: w1, grad: [u1, v1] }]
    }

    /// The point at `st` of the piece's own unit square, as parameters on the surface.
    fn at(&self, st: Vec2) -> Vec2 {
        let (lo, hi) = (self.bz.lo, self.bz.hi);
        Vec2::new(lo.x + st.x * (hi.x - lo.x), lo.y + st.y * (hi.y - lo.y))
    }

    /// The control point at row `i`, column `j`, in Euclidean coordinates.
    fn point(&self, i: usize, j: usize) -> Point3 {
        match self.bz.net.get(i * self.bz.cols + j) {
            Some(h) => Vec3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3]),
            None => Vec3::new(f64::NAN, f64::NAN, f64::NAN),
        }
    }

    /// Whether the control net runs longer along u than along v.
    fn longer_along_u(&self) -> bool {
        let (r, c) = (self.bz.rows, self.bz.cols);
        let along = |n: usize, m: usize, at: &dyn Fn(usize, usize) -> Point3| {
            (0..m).map(|l| (1..n).map(|k| at(k - 1, l).dist(at(k, l))).sum::<f64>()).fold(0.0, f64::max)
        };
        along(r, c, &|i, j| self.point(i, j)) >= along(c, r, &|j, i| self.point(i, j))
    }
}

/// The state of one search.
struct Bound<'a> {
    s: &'a NurbsSurface,
    p: Point3,
    best: (f64, Vec2),
    margin: f64,
    /// A distance the search stops at once it has a point that near.
    enough: f64,
    looked: usize,
    /// [`NurbsSurface::kinks`] along u and along v.
    kinks: [Vec<f64>; 2],
}

impl Bound<'_> {
    /// The distance a piece must come within to be looked at.
    fn reach(&self) -> f64 {
        self.best.0 - self.margin
    }

    /// Takes the point at `uv` as the nearest where it is nearer by more than the margin: one nearer
    /// by less is as good, and keeping the point found first keeps the answer the seeds gave wherever
    /// it was right.
    fn offer(&mut self, uv: Vec2) {
        let d = self.s.eval(uv.x, uv.y).dist(self.p);
        if d < self.best.0 - self.margin {
            self.best = (d, uv);
        }
    }

    /// Searches `pc`, at `depth` halvings into its patch.
    fn piece(&mut self, pc: Piece, depth: usize) {
        if self.best.0 <= self.enough {
            return;
        }
        self.looked += 1;
        let bb = pc.bz.bbox();
        if box_gap2(&bb, self.p).sqrt() > self.reach() {
            return;
        }
        // The corners are points of the surface.
        let (r, c) = (pc.bz.rows, pc.bz.cols);
        for (i, j) in [(0, 0), (r - 1, 0), (0, c - 1), (r - 1, c - 1)] {
            let d = pc.point(i, j).dist(self.p);
            if d < self.best.0 - self.margin {
                let st = Vec2::new(f64::from(u8::from(i > 0)), f64::from(u8::from(j > 0)));
                self.best = (d, pc.at(st));
            }
        }
        let m = self.reach();
        if m <= 0.0 || pc.qq.minus(&pc.ww.scaled(m * m)).range().0 > 0.0 {
            return;
        }
        let [gu, gv] = &pc.grad;
        let settled = (gu.clear_of_zero() || gv.clear_of_zero() || self.inside(&pc, gu, gv)) && (0..4).all(|side| self.side(&pc, gu, gv, side));
        if settled || (bb.max - bb.min).norm() <= self.margin || depth >= BOUND_DEPTH || self.looked >= BOUND_BUDGET {
            return;
        }
        let [a, b] = pc.halves(pc.longer_along_u());
        let gap = |h: &Piece| box_gap2(&h.bz.bbox(), self.p);
        let (a, b) = if gap(&b) < gap(&a) { (b, a) } else { (a, b) };
        self.piece(a, depth + 1);
        self.piece(b, depth + 1);
    }

    /// Whether the piece's stationary points are known: where no matrix the interval bounds on the
    /// gradient's derivatives allow is singular, two points of the piece cannot both be stationary
    /// (the mean value theorem), and the one there may be is ruled out by an interval Newton step or
    /// found by the surface's own search.
    fn inside(&mut self, pc: &Piece, gu: &Net, gv: &Net) -> bool {
        let r = [gu.derivative_range(true), gu.derivative_range(false), gv.derivative_range(true), gv.derivative_range(false)];
        let (ad, bc) = (mul(r[0], r[3]), mul(r[1], r[2]));
        let det = (ad.0 - bc.1, ad.1 - bc.0);
        if !(det.0 > 0.0 || det.1 < 0.0) {
            return false;
        }
        // Interval Newton (Moore): a zero of the gradient in the piece lies in m − J⁻¹·g(m) for some J
        // the bounds allow, m the middle; where that set misses the piece, the piece holds none.
        let (f, g) = (gu.eval(0.5, 0.5), gv.eval(0.5, 0.5));
        let scale = |(lo, hi): (f64, f64), k: f64| mul((lo, hi), (k, k));
        let less = |x: (f64, f64), y: (f64, f64)| (x.0 - y.1, x.1 - y.0);
        let over = |x: (f64, f64)| mul(x, (1.0 / det.1, 1.0 / det.0));
        let step_s = over(less(scale(r[3], f), scale(r[1], g)));
        let step_t = over(less(scale(r[0], g), scale(r[2], f)));
        let slack = 1e-9; // tol: slack on the unit square of a piece
        let misses = |step: (f64, f64)| 0.5 - step.0 < -slack || 0.5 - step.1 > 1.0 + slack;
        if misses(step_s) || misses(step_t) {
            return true;
        }
        // The surface's own search finds the one quickly, from the nearest point so far where it lies
        // in the piece, as the seeds' foot mostly does, or from the piece's middle: a point it settles
        // on inside the piece and off the ends of the domain is stationary.
        let s = self.s;
        let ((u0, u1), (v0, v1)) = s.domain();
        let (lo, hi) = (pc.bz.lo, pc.bz.hi);
        let slack = 1e-12 * (1.0 + (hi - lo).norm()); // tol: relative rounding of a parameter
        let held = |x: f64, a: f64, b: f64, free: bool| !free && (x <= a || x >= b);
        let within = |uv: Vec2| {
            let wrap = |x: f64, a: f64, b: f64, period: Option<f64>| match period {
                Some(t) if x < a - slack => x + t,
                Some(t) if x > b + slack => x - t,
                _ => x,
            };
            let (x, y) = (wrap(uv.x, lo.x, hi.x, s.u_period), wrap(uv.y, lo.y, hi.y, s.v_period));
            x >= lo.x - slack
                && x <= hi.x + slack
                && y >= lo.y - slack
                && y <= hi.y + slack
                && !held(uv.x, u0, u1, s.u_period.is_some())
                && !held(uv.y, v0, v1, s.v_period.is_some())
        };
        let mut starts = vec![pc.at(Vec2::new(0.5, 0.5))];
        if within(self.best.1) {
            starts.insert(0, self.best.1);
        }
        for start in starts {
            let (uv, _, settled) = s.search(self.p, start, None);
            if settled && within(uv) {
                self.offer(uv);
                return true;
            }
        }
        // Not found: the piece is halved, and a half without one is ruled out.
        false
    }

    /// Whether the stationary points along side `side` of the piece (v low, v high, u low, u high)
    /// are known, where the surface may kink or end along it: none, or the one a derivative that
    /// keeps one sign allows, found by Newton's method on a bracket. Elsewhere a nearer point on the
    /// side is a stationary point of the piece, which [`Bound::inside`] finds. A side that is one
    /// point, a pole, is its corners.
    fn side(&mut self, pc: &Piece, gu: &Net, gv: &Net, side: usize) -> bool {
        let (lo, hi) = (pc.bz.lo, pc.bz.hi);
        let (at, kinks) = match side {
            0 => (lo.y, &self.kinks[1]),
            1 => (hi.y, &self.kinks[1]),
            2 => (lo.x, &self.kinks[0]),
            _ => (hi.x, &self.kinks[0]),
        };
        if !kinks.contains(&at) {
            return true;
        }
        let (r, c) = (pc.bz.rows, pc.bz.cols);
        let points: Vec<Point3> = match side {
            0 => (0..r).map(|i| pc.point(i, 0)).collect(),
            1 => (0..r).map(|i| pc.point(i, c - 1)).collect(),
            2 => (0..c).map(|j| pc.point(0, j)).collect(),
            _ => (0..c).map(|j| pc.point(r - 1, j)).collect(),
        };
        let Some(&first) = points.first() else { return true };
        if points.iter().all(|q| q.dist(first) <= 1e-3 * tol::LINEAR) { // tol: a thousandth of the linear tolerance: one point
            return true;
        }
        // Along the side alone the squared distance may keep clear of the reach.
        let m = self.reach();
        let row = |n: &Net| -> Vec<f64> {
            match side {
                0 => (0..n.rows).map(|i| n.at(i, 0)).collect(),
                1 => (0..n.rows).map(|i| n.at(i, n.cols - 1)).collect(),
                2 => (0..n.cols).map(|j| n.at(0, j)).collect(),
                _ => (0..n.cols).map(|j| n.at(n.rows - 1, j)).collect(),
            }
        };
        if row(&pc.qq).iter().zip(row(&pc.ww)).all(|(a, w)| a - m * m * w > 0.0) {
            return true;
        }
        // The derivative along the side: the gradient's control values on it.
        let e = row(if side < 2 { gu } else { gv });
        let clear = |v: &mut dyn Iterator<Item = f64>| {
            let (lo, hi) = v.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(x), b.max(x)));
            lo > 0.0 || hi < 0.0
        };
        if clear(&mut e.iter().copied()) {
            return true;
        }
        if !clear(&mut e.iter().zip(e.iter().skip(1)).map(|(a, b)| b - a)) {
            return false;
        }
        // Monotone along the side: one zero at most, between ends of opposite sign.
        let (Some(&ea), Some(&eb)) = (e.first(), e.last()) else { return true };
        if ea * eb > 0.0 {
            return true;
        }
        // Newton's method on the bracket, halving it where a step would leave it.
        let de: Vec<f64> = e.iter().zip(e.iter().skip(1)).map(|(a, b)| (e.len() - 1) as f64 * (b - a)).collect();
        let (mut a, mut b, mut t) = (0.0, 1.0, 0.5);
        for _ in 0..60 {
            let f = scalar_casteljau(&e, t);
            if (f > 0.0) == (ea > 0.0) {
                a = t;
            } else {
                b = t;
            }
            let step = f / scalar_casteljau(&de, t);
            let next = if (t - step > a) && (t - step < b) { t - step } else { 0.5 * (a + b) };
            let done = (next - t).abs() <= 1e-13 || b - a <= 1e-13; // tol: rounding of a unit parameter
            t = next;
            if done {
                break;
            }
        }
        let st = match side {
            0 => Vec2::new(t, 0.0),
            1 => Vec2::new(t, 1.0),
            2 => Vec2::new(0.0, t),
            _ => Vec2::new(1.0, t),
        };
        self.offer(pc.at(st));
        true
    }
}

impl NurbsSurface {
    /// The parameters of the surface point nearest `p`, certain to within [`tol::LINEAR`]: the
    /// seeds' answer ([`NurbsSurface::project`]) as a first bound, then the bounded search.
    pub fn certain_project(&self, p: Point3) -> Vec2 {
        let uv = self.project(p);
        self.bounded_to(p, (self.eval(uv.x, uv.y).dist(p), uv), None).1
    }

    /// The parameters of a point of the surface within `r` of `p`, if there is one, found with the
    /// certainty of [`NurbsSurface::certain_project`] but sooner: the seeds' nearest point where it is
    /// that near, and otherwise the bounded search held to `r`, which sets aside every piece farther
    /// than `r` and stops at the first point it finds within it.
    pub fn point_within(&self, p: Point3, r: f64) -> Option<Vec2> {
        let uv = self.project(p);
        let best = (self.eval(uv.x, uv.y).dist(p), uv);
        if best.0 <= r {
            return Some(best.1);
        }
        let found = self.bounded_to(p, best, Some(r));
        (found.0 <= r).then_some(found.1)
    }

    /// The search for the nearest point (or, with `within`, a point that near), given a point `best`
    /// found already as its distance and parameters.
    fn bounded_to(&self, p: Point3, mut best: (f64, Vec2), within: Option<f64>) -> (f64, Vec2) {
        // Rounding in the squared distance's Bernstein forms grows with the coordinates.
        let margin = tol::LINEAR.max(1e-12 * (p.norm() + best.0)); // tol: relative rounding of a squared distance
        if let Some(r) = within {
            best.0 = best.0.min(r + margin);
        }
        if best.0 <= margin {
            return best;
        }
        let patches = self.patches();
        let mut near: Vec<usize> =
            (0..patches.len()).filter(|&k| patches.get(k).is_some_and(|q| box_gap2(&q.bbox, p).sqrt() <= best.0 - margin)).collect();
        if near.is_empty() {
            return best;
        }
        let gap = |k: usize| patches.get(k).map_or(f64::INFINITY, |q| box_gap2(&q.bbox, p));
        near.sort_by(|&a, &b| gap(a).total_cmp(&gap(b)));
        let mut bound = Bound {
            s: self,
            p,
            best,
            margin,
            enough: within.unwrap_or(f64::NEG_INFINITY),
            looked: 0,
            kinks: [self.kinks(true), self.kinks(false)],
        };
        let beziers = self.beziers();
        for k in near {
            if bound.best.0 <= bound.enough {
                break;
            }
            if gap(k).sqrt() <= bound.reach()
                && let Some(bz) = beziers.get(k)
            {
                let nets = BoundNets::of(bz);
                // The squared distance's bound first, before the rest is worked out.
                let qq = nets.at(&nets.qq, p);
                let m = bound.reach();
                let far = qq.c.iter().zip(&nets.qq[4].c).all(|(a, w)| a - m * m * w > 0.0);
                if !far {
                    bound.piece(Piece::of(bz, &nets, qq, p), 0);
                }
            }
        }
        bound.best
    }

    /// The values of u, or of v, along whose lines the surface may kink or end: the ends of its
    /// domain, which for a periodic parameter is its seam, and its knots repeated as often as the
    /// degree.
    fn kinks(&self, along_u: bool) -> Vec<f64> {
        let b = if along_u { &self.bu } else { &self.bv };
        let (lo, hi) = b.domain();
        let mut out = vec![lo, hi];
        let k = &b.knots;
        let mut i = 0;
        while let Some(&x) = k.get(i) {
            let mut j = i;
            while k.get(j + 1) == Some(&x) {
                j += 1;
            }
            if j + 1 - i >= b.degree && x > lo && x < hi {
                out.push(x);
            }
            i = j + 1;
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_1_SQRT_2;

    /// A quarter of a cylinder of radius 1 and height 2 about z, from the x axis to the y axis, as a
    /// rational quadratic by a line: the point at `(u, v)` is `(cos φ, sin φ, 2v)` with `φ = π u / 2`
    /// along the arc's own (non-uniform) parameter.
    fn quarter() -> NurbsSurface {
        let w = FRAC_1_SQRT_2;
        let mut ctrl = Vec::new();
        let mut weights = Vec::new();
        for &(x, y, wt) in &[(1.0, 0.0, 1.0), (1.0, 1.0, w), (0.0, 1.0, 1.0)] {
            for z in [0.0, 2.0] {
                ctrl.push(Vec3::new(x, y, z));
                weights.push(wt);
            }
        }
        NurbsSurface::new((2, 1), (vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], vec![0.0, 0.0, 1.0, 1.0]), (3, 2), ctrl, Some(weights)).unwrap()
    }

    #[test]
    fn the_nearest_point_of_a_cylinder_is_found_along_the_radius_from_either_side() {
        // For a point at radius ρ, angle φ in the quarter and height z in [0, 2], the foot is
        // (cos φ, sin φ, z) and the distance |ρ − 1|.
        let s = quarter();
        for rho in [0.3, 1.7] {
            for phi in [0.4_f64, 1.0] {
                for z in [0.5, 1.5] {
                    let p = Vec3::new(rho * phi.cos(), rho * phi.sin(), z);
                    let uv = s.certain_project(p);
                    let foot = s.eval(uv.x, uv.y);
                    let want = Vec3::new(phi.cos(), phi.sin(), z);
                    assert!(foot.dist(want) < 1e-9, "rho {rho} phi {phi} z {z}: foot {foot:?} against {want:?}");
                }
            }
        }
    }

    #[test]
    fn beyond_an_end_the_nearest_point_is_on_the_edge_and_within_finds_it_only_in_reach() {
        let s = quarter();
        // Above the top edge (z = 2) at angle 0.7: the nearest point is (cos 0.7, sin 0.7, 2), 1 away.
        let p = Vec3::new(0.7_f64.cos(), 0.7_f64.sin(), 3.0);
        let uv = s.certain_project(p);
        assert!(s.eval(uv.x, uv.y).dist(Vec3::new(0.7_f64.cos(), 0.7_f64.sin(), 2.0)) < 1e-9);
        // A point 0.3 outside the cylinder: within 0.31 there is one, within 0.29 none.
        let q = Vec3::new(1.3 * 0.9_f64.cos(), 1.3 * 0.9_f64.sin(), 1.0);
        let found = s.point_within(q, 0.31).expect("a point within 0.31");
        assert!((s.eval(found.x, found.y).dist(q) - 0.3).abs() < 1e-8);
        assert!(s.point_within(q, 0.29).is_none());
    }

    #[test]
    fn a_point_on_the_axis_is_one_away_from_every_point_of_the_arc() {
        let s = quarter();
        let p = Vec3::new(0.0, 0.0, 1.0);
        let uv = s.certain_project(p);
        assert!((s.eval(uv.x, uv.y).dist(p) - 1.0).abs() < 1e-8);
    }

    /// A closed tube of three rings, a rational quadratic through the control rings of radius 5 at z = 0,
    /// 5 at z = 10 and 0.2 at z = 11 (a quadratic B-spline in v: it narrows sharply to the last ring and
    /// stops short of it), which the seeds of a uniform grid crowd on at its narrow end.
    fn tapered() -> NurbsSurface {
        let w = FRAC_1_SQRT_2;
        let ring: [(f64, f64, f64); 9] = [
            (1.0, 0.0, 1.0),
            (1.0, 1.0, w),
            (0.0, 1.0, 1.0),
            (-1.0, 1.0, w),
            (-1.0, 0.0, 1.0),
            (-1.0, -1.0, w),
            (0.0, -1.0, 1.0),
            (1.0, -1.0, w),
            (1.0, 0.0, 1.0),
        ];
        let sections = [(5.0, 0.0), (5.0, 10.0), (0.2, 11.0)];
        let mut ctrl = Vec::new();
        let mut weights = Vec::new();
        for &(x, y, wt) in &ring {
            for &(radius, z) in &sections {
                ctrl.push(Vec3::new(radius * x, radius * y, z));
                weights.push(wt);
            }
        }
        let u = vec![0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 3.0, 3.0, 4.0, 4.0, 4.0];
        NurbsSurface::new((2, 2), (u, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]), (9, 3), ctrl, Some(weights)).unwrap()
    }

    #[test]
    fn the_certain_nearest_point_is_never_farther_than_any_sampled_point_nor_than_the_seeds() {
        // Independent bound: no point of a dense grid of the surface is nearer than the certain answer
        // (less the tolerance), and the answer is never farther than the seeds'. Points scattered
        // round the tube, nearest its narrow end, from a fixed generator.
        let s = tapered();
        let ((u0, u1), (v0, v1)) = s.domain();
        let grid: Vec<Vec3> = (0..240)
            .flat_map(|i| (0..120).map(move |j| (i, j)))
            .map(|(i, j)| s.eval(u0 + (u1 - u0) * i as f64 / 240.0, v0 + (v1 - v0) * j as f64 / 119.0))
            .collect();
        let mut seed = 12345u64;
        let mut next = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((seed >> 11) as f64) / (1u64 << 53) as f64
        };
        for _ in 0..60 {
            let p = Vec3::new(8.0 * next() - 4.0, 8.0 * next() - 4.0, 12.0 * next() - 0.5);
            let uv = s.certain_project(p);
            let got = s.eval(uv.x, uv.y).dist(p);
            let sampled = grid.iter().map(|q| q.dist(p)).fold(f64::INFINITY, f64::min);
            let seeds = {
                let q = s.project(p);
                s.eval(q.x, q.y).dist(p)
            };
            assert!(got <= sampled + tol::LINEAR, "point {p:?}: certain {got} against a sampled {sampled}");
            assert!(got <= seeds + tol::LINEAR, "point {p:?}: certain {got} against the seeds' {seeds}");
        }
    }
}
