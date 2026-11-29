// yack: a face's own parameters along a curve on it, as a fitted spline, for the envelope's trimmed faces (M4, w-h5).
// Adapted from springrep@f2ad60e src/topo/pcurve.rs `fit_spline`, `nearest_param`, `settle` (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: yack's kernel paths; the spline is returned as a `NurbsCurve` (the form yack's `UvMap::Fitted` and `PCurve::Fitted` carry);
//   no indexing or expect (a short list of points, or a spline that cannot be built, is `None`); `// tol:` marks; tests are new.
//! The cubic B-spline in `t` through parameter-plane points of a surface along a curve on it: the
//! pcurve of a trimmed face of a swept sheet, whose points are found by the sweep and not by
//! projection (a surface that folds projects a point onto the wrong sheet).

use yack_geom::{BSpline, Curve, NurbsCurve, Surface};
use yack_math::kernel::{Point3, Vec2, Vec3};
use yack_tol as tol;

/// How far a spline pcurve's point may lie from its curve's.
const SPLINE_FIT: f64 = tol::LINEAR / 4.0;

fn spline_uv(s: &BSpline, t: f64) -> Vec2 {
    let p = s.eval(t);
    Vec2::new(p.x, p.y)
}

/// The cubic B-spline in `t` through `pts`, parameter-plane points of `s` along `curve` from
/// `range.0` to `range.1`, each at the parameter of `curve` its point is nearest, so that `s` at
/// the spline's point lies within [`SPLINE_FIT`] of `curve` all along. Each span whose middle
/// strays further gets a point there, its parameters moved from the spline's by the least change
/// that brings it onto the curve, so along a direction the map nearly drops it stays put (Nocedal
/// and Wright 2006, ch. 10). `None` where no such spline is found.
pub(crate) fn fit_spline(s: &Surface, curve: &Curve, range: (f64, f64), pts: &[Vec2]) -> Option<NurbsCurve> {
    let spline = fit(s, curve, range, pts)?;
    NurbsCurve::new(spline.degree(), spline.knots().to_vec(), spline.control_points().to_vec(), None).ok()
}

fn fit(s: &Surface, curve: &Curve, range: (f64, f64), pts: &[Vec2]) -> Option<BSpline> {
    let (lo, hi) = range;
    let (&first, &last) = (pts.first()?, pts.last()?);
    if pts.len() < 2 || hi <= lo {
        return None;
    }
    // A link of few points (a straight one, along a line of the plane) gets points between them,
    // each at the parameter its share of the chords in space gives as a first guess.
    const LEAST: usize = 32;
    let per = LEAST.div_ceil(pts.len() - 1).max(1);
    let mut dense = Vec::with_capacity((pts.len() - 1) * per + 1);
    for w in pts.windows(2) {
        if let [a, b] = w {
            for j in 0..per {
                dense.push(a.lerp(*b, j as f64 / per as f64));
            }
        }
    }
    dense.push(last);
    let at: Vec<Point3> = dense.iter().map(|q| s.eval(q.x, q.y)).collect();
    let mut along = vec![0.0];
    for w in at.windows(2) {
        if let [a, b] = w {
            along.push(along.last().copied().unwrap_or(0.0) + a.dist(*b));
        }
    }
    let total = along.last().copied().unwrap_or(0.0).max(f64::MIN_POSITIVE);
    // Points all on one parameter line keep to it: there the pcurve is that line exactly.
    let held = if pts.iter().all(|q| q.x == first.x) {
        Some(true)
    } else if pts.iter().all(|q| q.y == first.y) {
        Some(false)
    } else {
        None
    };
    let mut ts = vec![lo];
    let mut uvs = vec![first];
    let spacing = (hi - lo) * 1e-9; // tol: a parameter, two samples that are one
    for (k, q) in dense.iter().enumerate().take(dense.len() - 1).skip(1) {
        let prev = ts.last().copied().unwrap_or(lo);
        let guess = lo + (hi - lo) * along.get(k).copied().unwrap_or(0.0) / total;
        let t = nearest_param(curve, *at.get(k)?, guess.max(prev), (prev, hi));
        if t <= prev + spacing || t >= hi - spacing {
            continue;
        }
        let p = curve.eval(t);
        let q = if s.eval(q.x, q.y).dist(p) <= SPLINE_FIT { Some(*q) } else { settle(s, p, *q, held) };
        if let Some(q) = q {
            ts.push(t);
            uvs.push(q);
        }
    }
    ts.push(hi);
    uvs.push(last);
    for _ in 0..12 {
        let at: Vec<Vec3> = uvs.iter().map(|q| Vec3::new(q.x, q.y, 0.0)).collect();
        let spline = BSpline::interpolate_at(&at, &ts).ok()?;
        let mut next_t = vec![*ts.first()?];
        let mut next_uv = vec![*uvs.first()?];
        let mut fits = true;
        for (w, u) in ts.windows(2).zip(uvs.iter().skip(1)) {
            let [t0, t1] = *w else { continue };
            for f in [0.25, 0.5, 0.75] {
                let t = t0 + (t1 - t0) * f;
                let uv = spline_uv(&spline, t);
                let p = curve.eval(t);
                if s.eval(uv.x, uv.y).dist(p) <= SPLINE_FIT {
                    continue;
                }
                fits = false;
                let mid = 0.5 * (t0 + t1);
                if mid > t0 + spacing && mid < t1 - spacing {
                    let guess = spline_uv(&spline, mid);
                    next_t.push(mid);
                    next_uv.push(settle(s, curve.eval(mid), guess, held)?);
                }
                break;
            }
            next_t.push(t1);
            next_uv.push(*u);
        }
        if fits {
            return Some(spline);
        }
        if next_t.len() == ts.len() {
            return None;
        }
        (ts, uvs) = (next_t, next_uv);
    }
    None
}

/// The parameter of `curve` in `(lo, hi)` nearest `p`, by Newton steps from `guess`, or the
/// nearest over the range where those leave it.
fn nearest_param(curve: &Curve, p: Point3, guess: f64, (lo, hi): (f64, f64)) -> f64 {
    let mut t = guess.clamp(lo, hi);
    for _ in 0..32 {
        let (c, d, dd) = curve.d2(t);
        let r = c - p;
        let slope = d.dot(d) + r.dot(dd);
        if slope <= 0.0 {
            break;
        }
        let step = r.dot(d) / slope;
        t = (t - step).clamp(lo, hi);
        if step.abs() <= 1e-15 * (1.0 + t.abs()) { // tol: relative, Newton's convergence
            return t;
        }
    }
    if curve.eval(t).dist(p) <= SPLINE_FIT { t } else { curve.project(p, lo, hi) }
}

/// The solution of `[[a, b], [c, d]] · (x, y) = (e, f)`, or `None` where it is singular.
fn solve2(a: f64, b: f64, c: f64, d: f64, e: f64, f: f64) -> Option<(f64, f64)> {
    let det = a * d - b * c;
    if det.abs() <= f64::MIN_POSITIVE {
        return None;
    }
    Some(((e * d - b * f) / det, (a * f - e * c) / det))
}

/// Parameters near `uv` where `s` reaches `p` to within a tenth of [`SPLINE_FIT`], by damped
/// Gauss–Newton steps, each the least change that meets the linearised map; with `held`, `u`
/// (`Some(true)`) or `v` stays as it is.
fn settle(s: &Surface, p: Point3, mut uv: Vec2, held: Option<bool>) -> Option<Vec2> {
    for _ in 0..64 {
        let (at, su, sv) = s.d1(uv.x, uv.y);
        let r = p - at;
        if r.norm() <= 0.1 * SPLINE_FIT {
            return Some(uv);
        }
        let (a, b, d) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let damp = 1e-10 * (a + d); // tol: relative, the damping of the normal equations
        let (x, y) = match held {
            Some(true) => (0.0, sv.dot(r) / (d + damp)),
            Some(false) => (su.dot(r) / (a + damp), 0.0),
            None => solve2(a + damp, b, b, d + damp, su.dot(r), sv.dot(r))?,
        };
        if !(x.is_finite() && y.is_finite()) {
            return None;
        }
        uv = Vec2::new(uv.x + x, uv.y + y);
    }
    let at = s.eval(uv.x, uv.y);
    (at.dist(p) <= SPLINE_FIT).then_some(uv)
}

#[cfg(test)]
mod tests {
    use yack_geom::{Circle, Cylinder, Plane};
    use yack_math::kernel::Frame;

    use super::*;

    /// A circle round a cylinder (a line of its parameters, `v` held) and a circle drawn on a plane (a curved
    /// pcurve): the fitted pcurve puts every parameter on the surface within the fit of the curve.
    #[test]
    fn a_curve_on_a_surface_is_fitted_through_points_along_it() {
        let cyl = Surface::Cylinder(Cylinder { frame: Frame::WORLD, radius: 2.0 });
        let ring = Curve::Circle(Circle { frame: Frame::WORLD.translated(Vec3::new(0.0, 0.0, 0.5)), radius: 2.0 });
        let pts: Vec<Vec2> = (0..=6).map(|k| Vec2::new(3.0 * k as f64 / 6.0, 0.5)).collect();
        let fit = fit_spline(&cyl, &ring, (0.0, 3.0), &pts).unwrap();
        for k in 0..=12 {
            let t = 3.0 * k as f64 / 12.0;
            let uv = fit.eval(t);
            assert!(cyl.eval(uv.x, uv.y).dist(ring.eval(t)) < 1e-7, "{t}");
            assert!((uv.x - t).abs() < 1e-6 && (uv.y - 0.5).abs() < 1e-9, "{t}: {uv:?}");
        }
        let plane = Surface::Plane(Plane { frame: Frame::WORLD });
        let circle = Curve::Circle(Circle { frame: Frame::WORLD, radius: 2.0 });
        let pts: Vec<Vec2> = (0..=8).map(|k| { let t = 2.0 * k as f64 / 8.0; Vec2::new(2.0 * t.cos(), 2.0 * t.sin()) }).collect();
        let fit = fit_spline(&plane, &circle, (0.0, 2.0), &pts).unwrap();
        for k in 0..=20 {
            let t = 2.0 * k as f64 / 20.0;
            let uv = fit.eval(t);
            assert!(plane.eval(uv.x, uv.y).dist(circle.eval(t)) < 1e-7, "{t}");
        }
    }

    #[test]
    fn too_few_points_or_an_empty_range_has_no_fit() {
        let s = Surface::Plane(Plane { frame: Frame::WORLD });
        let curve = Curve::Circle(Circle { frame: Frame::WORLD, radius: 1.0 });
        assert!(fit_spline(&s, &curve, (0.0, 1.0), &[Vec2::ZERO]).is_none());
        assert!(fit_spline(&s, &curve, (1.0, 1.0), &[Vec2::ZERO, Vec2::new(1.0, 0.0)]).is_none());
        assert!(fit_spline(&s, &curve, (0.0, 1.0), &[]).is_none());
    }

    #[test]
    fn solve2_solves_a_two_by_two_system_and_refuses_a_singular_one() {
        let (x, y) = solve2(2.0, 1.0, 1.0, 3.0, 5.0, 10.0).unwrap();
        assert!((2.0 * x + y - 5.0).abs() < 1e-12 && (x + 3.0 * y - 10.0).abs() < 1e-12);
        assert!(solve2(1.0, 2.0, 2.0, 4.0, 1.0, 1.0).is_none());
    }
}
