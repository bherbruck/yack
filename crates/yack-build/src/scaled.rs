// yack: a profile swept along one line or arc while it scales and twists evenly: each corner's path a quintic Hermite fit, each side the ruled patch between two of them.
//! [`sweep_scaled`]: `profile` (drawn on `frame`, its z the heading) carried along one path piece
//! (a [`Leg::Line`] or a [`Leg::Arc`]) while it turns by `twist` about the path and scales to
//! `end_scale` times its size, both evenly along the piece. At the fraction `g` of the way, the
//! section point `q` is at `F(g)·(s(g)·R(β·g)·q)`:
//! - `F(g)` is the frame carried along the piece;
//! - `s(g) = 1 + (end_scale − 1)·g`;
//! - `R` is the turn by `β·g`, `β` = `twist`.
//!
//! The section stays a similar copy of the profile, so a profile side stays straight, and each
//! side face is the ruled surface between the paths of its two corners. Those corner paths are not
//! rational: a radius linear in the angle traces a spiral. So each is fitted:
//! - one quintic Hermite piece per span, from the exact point and first two derivatives in `g` at
//!   the span's ends, so neighbouring spans meet with equal first and second derivatives;
//! - the span count is doubled until the error, measured at 32 points per span against the exact
//!   path, is at most half the linear tolerance; past [`SPAN_BUDGET`] spans the sweep declines.
//!
//! A ruled side between two fitted corners is within the larger of their errors of the exact side,
//! a convex combination at each parameter.
//!
//! Faces: `start` and `end` (the flat ends) and, for each profile segment, `side` with its names.

use crate::{
    Error, Result,
    build::{PartFace, Parts, solid_of},
    geom::{Curve, Line, NurbsCurve, NurbsSurface, Plane, Surface},
    math::{Frame, Point3, Vec2, Vec3},
    profile::{Profile, Segment},
    sweep::Leg,
    tol,
    topo::{Brep, FaceName},
};
use std::f64::consts::TAU;

/// The most spans a corner's fit may use.
pub const SPAN_BUDGET: usize = 1024;

/// Samples per span for the measured error.
const SAMPLES: usize = 32;

fn decline<T>(why: &str) -> Result<T> {
    Err(Error::Unsupported(why.into()))
}

/// `items[i]`; an index past the end (a bug: every index is built from the lists' own lengths)
/// declines, so the next rung answers.
fn at<T: Copy>(items: &[T], i: usize) -> Result<T> {
    items.get(i).copied().map_or_else(|| decline("a scaled sweep's index past its list"), Ok)
}

/// `v` turned by `a` right-handed about unit `n`.
fn turn(v: Vec3, n: Vec3, a: f64) -> Vec3 {
    let (s, c) = a.sin_cos();
    v * c + n.cross(v) * s + n * (n.dot(v) * (1.0 - c))
}

/// The motion: the frame at the start, the piece, the scale's rate and the twist.
struct Motion {
    frame: Frame,
    /// `None` for a line of this length; `Some((centre, axis, angle))` for an arc.
    arc: Option<(Point3, Vec3, f64)>,
    length: f64,
    rate: f64,
    twist: f64,
}

impl Motion {
    /// Section point `q`'s place at `g`, with its first two derivatives in `g`.
    fn at(&self, q: Vec2, g: f64) -> [Vec3; 3] {
        let (x, y, z) = (self.frame.x, self.frame.y, self.frame.z);
        // the section coordinates s·R(βg)·q and their derivatives
        let (sn, cs) = (self.twist * g).sin_cos();
        let r = Vec2::new(q.x * cs - q.y * sn, q.x * sn + q.y * cs);
        let jr = Vec2::new(-r.y, r.x);
        let (s, k, b) = (1.0 + self.rate * g, self.rate, self.twist);
        let c0 = r * s;
        let c1 = r * k + jr * (s * b);
        let c2 = jr * (2.0 * k * b) - r * (s * b * b);
        let lift = |c: Vec2| x * c.x + y * c.y;
        match self.arc {
            None => [self.frame.origin + lift(c0) + z * (self.length * g), lift(c1) + z * self.length, lift(c2)],
            Some((centre, n, angle)) => {
                let v0 = self.frame.origin - centre + lift(c0);
                let (v1, v2) = (lift(c1), lift(c2));
                let a = angle * g;
                let w = n * angle;
                let d1 = w.cross(v0) + v1;
                let d2 = w.cross(w.cross(v0)) + w.cross(v1) * 2.0 + v2;
                [centre + turn(v0, n, a), turn(d1, n, a), turn(d2, n, a)]
            }
        }
    }
}

/// The quintic Hermite piece on a span of length `d` between `(p, p′, p″)` at its ends, as six
/// Bézier points.
fn hermite(a: [Vec3; 3], b: [Vec3; 3], d: f64) -> [Vec3; 6] {
    let ([p0, a0, b0], [p1, a1, b1]) = (a, b);
    [p0, p0 + a0 * (d / 5.0), p0 + a0 * (2.0 * d / 5.0) + b0 * (d * d / 20.0), p1 - a1 * (2.0 * d / 5.0) + b1 * (d * d / 20.0), p1 - a1 * (d / 5.0), p1]
}

/// A Bézier quintic at `t` (de Casteljau).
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

/// Corner `q`'s path on `n` uniform spans: its control points (5n + 1) and its measured error.
fn fit(m: &Motion, q: Vec2, n: usize) -> (Vec<Point3>, f64) {
    let mut ctrl = Vec::with_capacity(5 * n + 1);
    let mut err = 0.0f64;
    for k in 0..n {
        let (g0, g1) = (k as f64 / n as f64, (k + 1) as f64 / n as f64);
        let b = hermite(m.at(q, g0), m.at(q, g1), g1 - g0);
        ctrl.extend(b.iter().skip(usize::from(k > 0)).copied());
        for i in 0..=SAMPLES {
            let t = i as f64 / SAMPLES as f64;
            let [exact, _, _] = m.at(q, g0 + (g1 - g0) * t);
            err = err.max(bezier(&b, t).dist(exact));
        }
    }
    (ctrl, err)
}

/// `profile` swept along `leg` from `frame` (its z the heading), turning `twist` (radians) about the
/// path and scaling to `end_scale`, both evenly; named under `feature`. Returns the solid and the
/// largest measured fit error. Declines (`Unsupported`):
/// - a profile with holes, or a segment other than a line;
/// - a turn on the spot ([`Leg::Turn`]), an arc of negative angle or of a whole turn or more, or an
///   arc whose radius does not clear the section at its largest (the sweep would cross its axis);
/// - a fit that needs more than [`SPAN_BUDGET`] spans.
pub fn sweep_scaled(frame: &Frame, profile: &Profile, leg: &Leg, twist: f64, end_scale: f64, feature: &str) -> Result<(Brep, f64)> {
    if !(end_scale.is_finite() && end_scale > 0.0 && twist.is_finite()) {
        return Err(Error::InvalidInput("a scaled sweep needs a positive end scale and a finite twist".into()));
    }
    let [outline] = profile.loops.as_slice() else {
        return decline("a scaled sweep of a profile with holes");
    };
    let mut outline = outline.clone();
    if outline.signed_area2() < 0.0 {
        outline.reverse();
    }
    let corners = outline
        .segments
        .iter()
        .map(|s| match s.segment {
            Segment::Line { a, .. } => Ok(a),
            _ => decline("a scaled sweep of a segment other than a line"),
        })
        .collect::<Result<Vec<_>>>()?;
    let ns = corners.len();
    if ns < 3 {
        return decline("a scaled sweep of fewer than three sides");
    }
    let reach = corners.iter().map(|c| c.norm()).fold(0.0, f64::max) * end_scale.max(1.0);
    let (arc, length) = match *leg {
        Leg::Line { length } if length.is_finite() && length > tol::LINEAR => (None, length),
        Leg::Arc { radius, angle, axis } => {
            let Some(n) = axis.unit().filter(|n| n.dot(frame.z).abs() <= tol::ANGULAR) else {
                return Err(Error::InvalidInput("a bend's axis must be square to the path".into()));
            };
            if !(radius.is_finite() && angle.is_finite() && angle != 0.0) {
                return Err(Error::InvalidInput("a bend needs a radius and an angle".into()));
            }
            if angle < 0.0 {
                return decline("a scaled sweep round a bend of negative angle");
            }
            if angle.abs() >= TAU - tol::ANGULAR {
                return decline("a scaled sweep round a whole turn or more");
            }
            if radius <= reach + tol::LINEAR {
                return decline("a scaled sweep whose section reaches its bend's axis");
            }
            (Some((frame.origin + n.cross(frame.z) * radius, n, angle)), radius * angle.abs())
        }
        _ => return decline("a scaled sweep along a turn on the spot, or a line of no length"),
    };
    let m = Motion { frame: *frame, arc, length, rate: end_scale - 1.0, twist };
    // the least power-of-two span count that fits every corner within half the tolerance
    let mut n = 1usize;
    let fits = loop {
        let fits: Vec<(Vec<Point3>, f64)> = corners.iter().map(|&q| fit(&m, q, n)).collect();
        if fits.iter().all(|(_, e)| *e <= 0.5 * tol::LINEAR) {
            break fits;
        }
        n *= 2;
        if n > SPAN_BUDGET {
            return decline("a scaled sweep whose corners need more spans than the budget");
        }
    };
    let error = fits.iter().map(|(_, e)| *e).fold(0.0, f64::max);
    let mut knots = vec![0.0; 6];
    for k in 1..n {
        knots.extend([k as f64 / n as f64; 5]);
    }
    knots.extend([1.0; 6]);
    let mut parts = Parts::default();
    // points: each corner at the start, then at the end
    for (ctrl, _) in &fits {
        let (Some(&a), Some(&b)) = (ctrl.first(), ctrl.last()) else { return decline("a scaled sweep's empty fit") };
        parts.points.push(a);
        parts.points.push(b);
    }
    let (start, end) = (|j: usize| 2 * (j % ns), |j: usize| 2 * (j % ns) + 1);
    // edges: each corner's path, then the start and end sections' sides
    for (j, (ctrl, _)) in fits.iter().enumerate() {
        // a quintic: past BSpline's cubic limit, so a non-rational NurbsCurve
        parts.edges.push((Curve::Nurbs(Box::new(NurbsCurve::new(5, knots.clone(), ctrl.clone(), None)?)), start(j), end(j)));
    }
    let along = |j: usize| j % ns;
    // the start section's sides are edges ns.., the end section's 2·ns..
    for which in [0usize, 1] {
        for j in 0..ns {
            let (a, b) = (2 * (j % ns) + which, 2 * ((j + 1) % ns) + which);
            let (pa, pb) = (at(&parts.points, a)?, at(&parts.points, b)?);
            parts.edges.push((Curve::Line(Line { origin: pa, dir: (pb - pa).unit_or_zero() }), a, b));
        }
    }
    let lo = |j: usize| ns + j % ns;
    let hi = |j: usize| 2 * ns + j % ns;
    let face = |surface: Surface, reversed: bool, loop_: Vec<(usize, bool)>, names: Vec<FaceName>| PartFace { surface, reversed, loops: vec![loop_], names: names.into_iter().collect(), shell: 0 };
    let nc = 5 * n + 1;
    for (j, named) in outline.segments.iter().enumerate() {
        let (Some((c0, _)), Some((c1, _))) = (fits.get(j), fits.get((j + 1) % ns)) else { return decline("a scaled sweep's side past its corners") };
        let flat: Vec<Point3> = c0.iter().zip(c1).flat_map(|(&a, &b)| [a, b]).collect();
        let surface = NurbsSurface::new((5, 1), (knots.clone(), vec![0.0, 0.0, 1.0, 1.0]), (nc, 2), flat, None)?;
        // S_u (along the path) × S_v (along the side) points in: the side's outward normal is
        // the side's direction × the heading, for a counter-clockwise profile
        let loop_ = vec![(lo(j), false), (along(j + 1), false), (hi(j), true), (along(j), true)];
        let mut names = vec![FaceName::new(feature, FaceName::SIDE)];
        names.extend(FaceName::all(feature, named.names.iter().filter(|x| !x.is_empty())));
        parts.faces.push(face(Surface::Nurbs(Box::new(surface)), true, loop_, names));
    }
    let start_loop = (0..ns).rev().map(|j| (lo(j), true)).collect();
    parts.faces.push(face(Surface::Plane(Plane { frame: *frame }), true, start_loop, vec![FaceName::new(feature, FaceName::START)]));
    // the end plane: through the end corners, its normal the heading there
    let [o1, d1, _] = m.at(Vec2::ZERO, 1.0);
    let x_hint = at(&parts.points, end(0))? - o1;
    let end_frame = Frame::new(o1, d1, if x_hint.norm() > tol::LINEAR { x_hint } else { frame.x })?;
    let end_loop = (0..ns).map(|j| (hi(j), false)).collect();
    parts.faces.push(face(Surface::Plane(Plane { frame: end_frame }), false, end_loop, vec![FaceName::new(feature, FaceName::END)]));
    Ok((solid_of(&parts)?, error))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn square(a: f64) -> Profile {
        Profile::rect(Vec2::ZERO, 2.0 * a, 2.0 * a)
    }

    fn checked(b: &Brep) {
        assert!(crate::check::check(b).is_empty(), "{:?}", crate::check::check(b));
    }

    #[test]
    fn a_square_narrowing_round_a_bend_holds_its_mean_area_times_the_arc() {
        // Half-width 5 → 3 round a quarter turn of radius 40: the section's centroid stays on the
        // arc, so V = 40·∫A dθ = 40·(π/2)·4·(5² + 5·3 + 3²)/3, the mean of h² for h linear.
        let f = Frame { origin: Point3::new(40.0, 0.0, 0.0), x: -Vec3::X, y: Vec3::Z, z: Vec3::Y };
        let (b, err) = sweep_scaled(&f, &square(5.0), &Leg::Arc { radius: 40.0, angle: PI / 2.0, axis: Vec3::Z }, 0.0, 0.6, "s").unwrap();
        checked(&b);
        assert!(err <= 0.5 * tol::LINEAR, "{err}");
        let want = 40.0 * (PI / 2.0) * 4.0 * (25.0 + 15.0 + 9.0) / 3.0;
        let v = crate::measure::volume(&b);
        let area = crate::measure::area(&b);
        assert!((v - want).abs() <= area * tol::LINEAR, "{v} {want}");
        let bsplines = b.face_ids().filter(|&g| matches!(b.face(g).surface, Surface::Nurbs(_))).count();
        assert_eq!((bsplines, b.face_ids().count()), (4, 6));
    }

    #[test]
    fn a_twisted_tapering_bar_holds_its_mean_area_times_its_length() {
        // Half-width 2 → 1 over a straight 10, turning a quarter turn: the sections are parallel
        // squares of area 4h², so the twist moves nothing and V = 10·4·(2² + 2·1 + 1²)/3.
        let f = Frame::WORLD;
        let (b, err) = sweep_scaled(&f, &square(2.0), &Leg::Line { length: 10.0 }, PI / 2.0, 0.5, "s").unwrap();
        checked(&b);
        assert!(err <= 0.5 * tol::LINEAR, "{err}");
        let want = 10.0 * 4.0 * (4.0 + 2.0 + 1.0) / 3.0;
        let v = crate::measure::volume(&b);
        let area = crate::measure::area(&b);
        assert!((v - want).abs() <= area * tol::LINEAR, "{v} {want}");
    }

    #[test]
    fn it_declines_what_it_does_not_build() {
        let f = Frame { origin: Point3::new(10.0, 0.0, 0.0), x: -Vec3::X, y: Vec3::Z, z: Vec3::Y };
        // a section reaching past the bend's axis (half-width 5 at scale 2 against a radius of 10)
        let r = sweep_scaled(&f, &square(5.0), &Leg::Arc { radius: 10.0, angle: 1.0, axis: Vec3::Z }, 0.0, 2.0, "s");
        assert!(matches!(r, Err(Error::Unsupported(_))), "{r:?}");
        // a whole turn
        let r = sweep_scaled(&f, &square(1.0), &Leg::Arc { radius: 10.0, angle: TAU, axis: Vec3::Z }, 0.0, 0.5, "s");
        assert!(matches!(r, Err(Error::Unsupported(_))), "{r:?}");
        // a round profile
        let r = sweep_scaled(&Frame::WORLD, &Profile::circle(Vec2::ZERO, 2.0), &Leg::Line { length: 5.0 }, 0.0, 0.5, "s");
        assert!(matches!(r, Err(Error::Unsupported(_))), "{r:?}");
        // a turn on the spot
        let r = sweep_scaled(&Frame::WORLD, &square(1.0), &Leg::Turn { angle: 1.0, axis: Vec3::X }, 0.0, 0.5, "s");
        assert!(matches!(r, Err(Error::Unsupported(_))), "{r:?}");
    }
}
