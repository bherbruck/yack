// yack: the conical helix as one clamped quintic B-spline: quintic Hermite pieces, its height along the axis exactly linear in the parameter, within the linear tolerance by an a-priori bound.
//! [`conical_helix`]: the helix about `axis` through `origin`, at angle `θ(s) = start + 2π·turns·s`
//! from `x`, radius `r(s) = r0 + (r1 − r0)·s` and height `h(s) = height·s`, for `s` in [0, 1], as a
//! clamped quintic whose interior knots each have multiplicity five (one Bézier piece per span).
//!
//! - The height is exact: a B-spline reproduces a linear function when its coefficients are the
//!   function at the Greville abscissae, so each control point's axial coordinate is
//!   `height·gᵢ`. Equal parameters are equal heights.
//! - Across the axis, each piece is the quintic Hermite interpolant of the helix's point and first
//!   two derivatives at the span's ends. So neighbouring pieces meet with equal first and second
//!   derivatives, and the error inside a span of length `δ` is at most `M₆·(δ/2)⁶/6!`, `M₆` a bound
//!   on the sixth derivative.
//! - With `ω = 2π·turns`, the planar part is `r(s)·e^{iθ(s)}`, whose sixth derivative is
//!   `e^{iθ}·(r·(iω)⁶ + 6·r′·(iω)⁵)`. So `M₆ = ω⁶·max|r| + 6·|r′|·ω⁵`.
//! - The span count is the least that brings the bound under half the linear tolerance. More than
//!   [`SPAN_BUDGET`] spans declines.
//!
//! The fit also reports its radial, angular (as arc length) and axial errors, measured at 32
//! points in every span.

use crate::{
    Error, Result,
    math::{Point3, Vec3},
    tol,
};
use std::f64::consts::TAU;

/// The most spans a fit may use.
pub const SPAN_BUDGET: usize = 4096;

/// Samples per span for the measured errors.
const SAMPLES: usize = 32;

fn decline<T>(why: &str) -> Result<T> {
    Err(Error::Unsupported(why.into()))
}

/// A fitted conical helix: the quintic's knots and control points, and how far it strays.
#[derive(Clone, Debug)]
pub struct HelixFit {
    pub knots: Vec<f64>,
    pub ctrl: Vec<Point3>,
    /// The spans.
    pub spans: usize,
    /// The a-priori bound on the distance from the exact helix at equal parameters.
    pub bound: f64,
    /// The largest measured `|ρ − r(s)|`, ρ the fit's distance from the axis.
    pub radial: f64,
    /// The largest measured angular error times the radius: an arc length.
    pub angular: f64,
    /// The largest measured `|h_fit(s) − height·s|`.
    pub axial: f64,
}

/// The helix's law across its axis: angle, radius, and their rates in `s`.
struct Law {
    start: f64,
    omega: f64,
    r0: f64,
    dr: f64,
}

impl Law {
    fn r(&self, s: f64) -> f64 {
        self.r0 + self.dr * s
    }
    fn theta(&self, s: f64) -> f64 {
        self.start + self.omega * s
    }
    /// The planar point and its first two derivatives in s.
    fn planar(&self, s: f64) -> [[f64; 2]; 3] {
        let (sin, cos) = self.theta(s).sin_cos();
        let (r, w, dr) = (self.r(s), self.omega, self.dr);
        let p = [r * cos, r * sin];
        // d/ds (r e^{iθ}) = e^{iθ} (r' + i r ω)
        let d1 = [dr * cos - r * w * sin, dr * sin + r * w * cos];
        // d²/ds² = e^{iθ} (2 i r' ω − r ω²)
        let d2 = [-2.0 * dr * w * sin - r * w * w * cos, 2.0 * dr * w * cos - r * w * w * sin];
        [p, d1, d2]
    }
}

/// The quintic Hermite interpolant on a span of length `d` of one coordinate: its value and
/// first two derivatives `(p, a, b)` at each end, as six Bézier coefficients.
fn hermite(start: [f64; 3], end: [f64; 3], d: f64) -> [f64; 6] {
    let ([p0, a0, b0], [p1, a1, b1]) = (start, end);
    [p0, p0 + a0 * d / 5.0, p0 + a0 * 2.0 * d / 5.0 + b0 * d * d / 20.0, p1 - a1 * 2.0 * d / 5.0 + b1 * d * d / 20.0, p1 - a1 * d / 5.0, p1]
}

/// The quintic Hermite piece on `[s0, s1]` as six Bézier points across the axis.
fn piece(law: &Law, s0: f64, s1: f64) -> [[f64; 2]; 6] {
    let d = s1 - s0;
    let [p0, a0, b0] = law.planar(s0);
    let [p1, a1, b1] = law.planar(s1);
    let x = hermite([p0[0], a0[0], b0[0]], [p1[0], a1[0], b1[0]], d);
    let y = hermite([p0[1], a0[1], b0[1]], [p1[1], a1[1], b1[1]], d);
    [[x[0], y[0]], [x[1], y[1]], [x[2], y[2]], [x[3], y[3]], [x[4], y[4]], [x[5], y[5]]]
}

/// A Bézier quintic at `t` in [0, 1] (de Casteljau), in three coordinates.
fn bezier(b: &[Vec3; 6], t: f64) -> Vec3 {
    let mut q = *b;
    for level in (1..6).rev() {
        for i in 0..level {
            if let (Some(&a), Some(&c)) = (q.get(i), q.get(i + 1))
                && let Some(slot) = q.get_mut(i)
            {
                *slot = a.lerp(c, t);
            }
        }
    }
    q[0]
}

/// The conical helix fitted to within the linear tolerance; see the module. Declines (`Unsupported`)
/// an axis that is zero, an `x` along it, turns that are zero or not finite, a negative radius,
/// and a helix that needs more than [`SPAN_BUDGET`] spans.
#[allow(clippy::too_many_arguments)]
pub fn conical_helix(origin: Point3, axis: Vec3, x: Vec3, r0: f64, r1: f64, height: f64, start: f64, turns: f64) -> Result<HelixFit> {
    fit(origin, axis, x, [r0, r1], height, start, turns, None)
}

/// The spans a conical helix of radius `r0` to `r1` over `turns` needs for the bound to be under
/// half the linear tolerance; past [`SPAN_BUDGET`] declines.
pub fn spans_needed(r0: f64, r1: f64, turns: f64) -> Result<usize> {
    let w = (TAU * turns).abs();
    let m6 = w.powi(6) * r0.max(r1) + 6.0 * (r1 - r0).abs() * w.powi(5);
    let need = (m6 / (720.0 * 64.0) / (0.5 * tol::LINEAR)).powf(1.0 / 6.0).ceil().max(1.0);
    if need.is_nan() || need > SPAN_BUDGET as f64 {
        return decline("a helix that needs more spans than the budget");
    }
    Ok(need as usize)
}

/// [`conical_helix`] on `spans` spans (at least [`spans_needed`]), so that tracks fitted alike share
/// one knot vector: the columns of a swept surface's net.
#[allow(clippy::too_many_arguments)]
pub fn conical_helix_on(origin: Point3, axis: Vec3, x: Vec3, r0: f64, r1: f64, height: f64, start: f64, turns: f64, spans: usize) -> Result<HelixFit> {
    fit(origin, axis, x, [r0, r1], height, start, turns, Some(spans))
}

#[allow(clippy::too_many_arguments)]
fn fit(origin: Point3, axis: Vec3, x: Vec3, [r0, r1]: [f64; 2], height: f64, start: f64, turns: f64, spans: Option<usize>) -> Result<HelixFit> {
    let Some(a) = axis.unit() else { return decline("a helix's axis is zero") };
    let Some(xs) = (x - a * x.dot(a)).unit().filter(|_| (x - a * x.dot(a)).norm() > tol::ANGULAR * x.norm()) else {
        return decline("a helix's x lies along its axis");
    };
    let ys = a.cross(xs);
    if !(turns.is_finite() && turns != 0.0 && r0.is_finite() && r1.is_finite() && height.is_finite() && start.is_finite()) {
        return decline("a helix needs finite turns, radii, height and start, and some turns");
    }
    if r0 < 0.0 || r1 < 0.0 {
        return decline("a helix's radius is negative");
    }
    let law = Law { start, omega: TAU * turns, r0, dr: r1 - r0 };
    let w = law.omega.abs();
    let m6 = w.powi(6) * r0.max(r1) + 6.0 * law.dr.abs() * w.powi(5);
    // the least n with m6·(1/(2n))⁶/720 ≤ LINEAR/2, or the n given if it is no fewer
    let need = spans_needed(r0, r1, turns)?;
    let n = match spans {
        Some(given) if given >= need && given <= SPAN_BUDGET => given,
        Some(_) => return decline("a helix fitted on fewer spans than its bound needs"),
        None => need,
    };
    let bound = m6 * (0.5 / n as f64).powi(6) / 720.0;
    let world = |px: f64, py: f64, h: f64| origin + xs * px + ys * py + a * h;
    let mut knots = vec![0.0; 6];
    let mut ctrl = Vec::with_capacity(5 * n + 1);
    let (mut radial, mut angular, mut axial) = (0.0f64, 0.0f64, 0.0f64);
    for k in 0..n {
        let (s0, s1) = (k as f64 / n as f64, (k + 1) as f64 / n as f64);
        let b = piece(&law, s0, s1);
        // the axial coordinate at each control point's Greville abscissa, s0 + j·(s1 − s0)/5
        let local: [Vec3; 6] = std::array::from_fn(|j| {
            let g = s0 + (s1 - s0) * j as f64 / 5.0;
            let [px, py] = b.get(j).copied().unwrap_or([0.0, 0.0]);
            Vec3::new(px, py, height * g)
        });
        ctrl.extend(local.iter().skip(usize::from(k > 0)).map(|l| world(l.x, l.y, l.z)));
        if k + 1 < n {
            knots.extend([s1; 5]);
        }
        for i in 0..=SAMPLES {
            let t = i as f64 / SAMPLES as f64;
            let s = s0 + (s1 - s0) * t;
            let q = bezier(&local, t);
            let r = law.r(s);
            let rho = q.x.hypot(q.y);
            radial = radial.max((rho - r).abs());
            let mut dth = q.y.atan2(q.x) - law.theta(s);
            dth -= TAU * (dth / TAU).round();
            angular = angular.max(dth.abs() * r);
            axial = axial.max((q.z - height * s).abs());
        }
    }
    knots.extend([1.0; 6]);
    Ok(HelixFit { knots, ctrl, spans: n, bound, radial, angular, axial })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The fit's point at parameter `s`: its span's Bézier piece at the local parameter.
    fn at(f: &HelixFit, s: f64) -> Point3 {
        let n = f.spans;
        let k = ((s * n as f64).floor() as usize).min(n - 1);
        let (s0, s1) = (k as f64 / n as f64, (k + 1) as f64 / n as f64);
        let b: [Vec3; 6] = std::array::from_fn(|j| f.ctrl[5 * k + j]);
        bezier(&b, (s - s0) / (s1 - s0))
    }

    #[test]
    fn the_fit_follows_the_exact_helix_at_a_hundred_parameters() {
        // About the z axis from x: r from 10 to 5 over a rise of 20 in two turns, from 30°.
        // The exact point is (r cos θ, r sin θ, 20 s), r = 10 − 5 s, θ = π/6 + 4π s.
        let start = std::f64::consts::PI / 6.0;
        let f = conical_helix(Point3::ZERO, Vec3::Z, Vec3::X, 10.0, 5.0, 20.0, start, 2.0).unwrap();
        assert!(f.bound <= 0.5 * tol::LINEAR && f.spans <= SPAN_BUDGET);
        assert_eq!(f.ctrl.len(), 5 * f.spans + 1);
        assert_eq!(f.knots.len(), f.ctrl.len() + 6);
        for i in 0..100 {
            let s = (i as f64 + 0.5) / 100.0;
            let (r, th) = (10.0 - 5.0 * s, start + 4.0 * std::f64::consts::PI * s);
            let exact = Point3::new(r * th.cos(), r * th.sin(), 20.0 * s);
            let q = at(&f, s);
            assert!(q.dist(exact) <= tol::LINEAR, "{s}: {}", q.dist(exact));
            assert!((q.z - 20.0 * s).abs() <= 1e-12, "z at {s}: {}", q.z - 20.0 * s);
        }
        assert!(f.radial <= tol::LINEAR && f.angular <= tol::LINEAR && f.axial <= 1e-12, "{f:?}");
    }

    #[test]
    fn its_height_is_linear_in_the_parameter_off_axis_too() {
        // An axis along (1, 1, 1) through (1, 2, 3): every control point's height along the axis
        // is height times its Greville abscissa.
        let axis = Vec3::new(1.0, 1.0, 1.0);
        let o = Point3::new(1.0, 2.0, 3.0);
        let f = conical_helix(o, axis, Vec3::X, 4.0, 4.0, 9.0, 0.0, 0.75).unwrap();
        let a = axis.unit().unwrap();
        let n = f.spans;
        for (i, p) in f.ctrl.iter().enumerate() {
            let g = i as f64 / (5 * n) as f64;
            assert!(((*p - o).dot(a) - 9.0 * g).abs() <= 1e-12, "{i}");
        }
    }

    #[test]
    fn it_declines_what_it_cannot_fit_in_its_budget() {
        // A million turns needs far more than SPAN_BUDGET spans.
        assert!(matches!(conical_helix(Point3::ZERO, Vec3::Z, Vec3::X, 10.0, 10.0, 1.0, 0.0, 1e6), Err(Error::Unsupported(_))));
        assert!(matches!(conical_helix(Point3::ZERO, Vec3::Z, Vec3::Z, 10.0, 10.0, 1.0, 0.0, 1.0), Err(Error::Unsupported(_))));
        assert!(matches!(conical_helix(Point3::ZERO, Vec3::Z, Vec3::X, -1.0, 10.0, 1.0, 0.0, 1.0), Err(Error::Unsupported(_))));
        assert!(matches!(conical_helix(Point3::ZERO, Vec3::Z, Vec3::X, 1.0, 1.0, 1.0, 0.0, 0.0), Err(Error::Unsupported(_))));
    }
}
