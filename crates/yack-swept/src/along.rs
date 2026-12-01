// yack: a solid carried along a path, built by the envelope's sweep of a motion whose velocity changes (SA1).
//! A solid carried along a path, its frame following a law. A rotation-minimising frame on a path
//! that lies in one plane keeps that plane's normal and turns about it with the tangent: it is the
//! envelope's frame with `up` the plane's normal, x on the tangent, exactly. The envelope's sweep of
//! a motion whose velocity on the body changes as it runs builds that. A frame that keeps its
//! orientation turns nothing: where the body is the same turned any way about the line through the
//! path's start along that normal (a ball, or a body of revolution about it), the up-law frame,
//! which only turns about that line, carries it through the same points. Every other law, body and
//! path declines.

use yack_base::kernel::{Error, Result};
use yack_geom::Curve;
use yack_math::kernel::{Point3, Vec3};
use yack_tol as tol;
use yack_topo::Brep;

use crate::Law;
use crate::envelope::{motion, moving};

/// `body` carried along `path` over `range` (given where it is at `range.0`), its frame following
/// `law`.
pub(crate) fn swept(body: &Brep, path: &Curve, range: (f64, f64), law: Law, feature: &str) -> Result<Brep> {
    let up = match law {
        Law::RotationMinimising => plane_normal(path).ok_or_else(|| {
            Error::Unsupported("a rotation-minimising frame along a path that does not lie in one plane".into())
        })?,
        Law::Fixed => {
            let n = plane_normal(path).ok_or_else(|| Error::Unsupported("a fixed frame along a path that does not lie in one plane".into()))?;
            if !round_about(body, path.eval(range.0), n) {
                return Err(Error::Unsupported("a fixed frame along a path, carrying a body not round about the path's normal".into()));
            }
            n
        }
    };
    // Where the path bends tighter than the body reaches from it, the sweep's inner side cusps and
    // folds over itself: no oracle stands behind that here, so it declines (a looping path with a
    // tool wider than its tightest bend).
    let o = path.eval(range.0);
    if tightest_bend(path, range) <= reach(body, o, up) {
        return Err(Error::Unsupported("along a path that bends tighter than the body reaches from it".into()));
    }
    let m = motion::Motion::Along { path: path.clone(), range, up };
    // A path the envelope's frame cannot ride is a decline here, so the next rung still has its turn.
    m.validate().map_err(|e| Error::Unsupported(format!("along a path: {e}")))?;
    moving::sweep(body, &m, feature)
}

/// How many places inside each smooth piece of the path [`tightest_bend`] samples.
const BEND_SAMPLES: usize = 64;

/// The least radius of curvature of `path` over `range`: on each smooth piece (between the
/// spline's breakpoints, where curvature may jump), its ends and [`BEND_SAMPLES`] places between,
/// then a golden-section search about the least of them, so a peak of curvature narrower than the
/// samples' spacing inside one piece is found as well as one at a joint.
fn tightest_bend(path: &Curve, range: (f64, f64)) -> f64 {
    let radius = |t: f64| {
        let (_, d1, d2) = path.d2(t);
        let bend = d1.cross(d2).norm();
        if bend <= f64::MIN_POSITIVE { f64::INFINITY } else { d1.norm().powi(3) / bend }
    };
    let mut ends = vec![range.0];
    ends.extend(path.breakpoints(range.0, range.1));
    ends.push(range.1);
    let mut least = f64::INFINITY;
    for w in ends.windows(2) {
        let &[a, b] = w else { continue };
        let step = (b - a) / BEND_SAMPLES as f64;
        let at = |k: usize| a + step * k as f64;
        let (k, r) = (0..=BEND_SAMPLES).map(|k| (k, radius(at(k)))).fold((0, f64::INFINITY), |m, x| if x.1 < m.1 { x } else { m });
        // Golden-section search over the samples either side of the least one.
        let (mut lo, mut hi) = (at(k.saturating_sub(1)), at((k + 1).min(BEND_SAMPLES)));
        let g = 0.5 * (5f64.sqrt() - 1.0);
        for _ in 0..60 {
            let (m1, m2) = (hi - g * (hi - lo), lo + g * (hi - lo));
            if radius(m1) < radius(m2) { hi = m2 } else { lo = m1 }
        }
        least = least.min(r).min(radius(0.5 * (lo + hi)));
    }
    least
}

/// How far `body` reaches from the line through `o` along `n`, at most: its box's farthest corner.
fn reach(body: &Brep, o: Point3, n: Vec3) -> f64 {
    let b = yack_topo::bbox::bbox(body);
    let (lo, hi) = (b.min, b.max);
    (0..8)
        .map(|i| {
            let c = Vec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z });
            (c - o).cross(n).norm()
        })
        .fold(0.0, f64::max)
}

/// Whether `body` is the same turned any way about the line through `o` along `n`: every face's
/// surface turned about it (a plane square to it; a cylinder, cone or torus on it; a ball centred on
/// it) and every edge but a seam a circle about it.
fn round_about(body: &Brep, o: Point3, n: Vec3) -> bool {
    use yack_geom::Surface;
    let on = |p: Point3| (p - o).cross(n).norm() <= tol::LINEAR;
    let along = |z: Vec3| z.cross(n).norm() <= tol::TANGENT;
    let faces = body.face_ids().all(|f| match &body.face(f).surface {
        Surface::Plane(p) => along(p.frame.z),
        Surface::Sphere(b) => on(b.frame.origin),
        Surface::Cylinder(c) => along(c.frame.z) && on(c.frame.origin),
        Surface::Cone(c) => along(c.frame.z) && on(c.frame.origin),
        Surface::Torus(t) => along(t.frame.z) && on(t.frame.origin),
        _ => false,
    });
    let edges = body.edge_ids().all(|e| {
        let seam = matches!(body.edge_uses(e), [a, b] if body.coedge_face(*a) == body.coedge_face(*b));
        seam || match &body.edge(e).curve {
            Some(Curve::Circle(c)) => along(c.frame.z) && on(c.frame.origin),
            None => true,
            _ => false,
        }
    });
    faces && edges
}

/// The normal of the one plane a spline path's control points lie in (so the whole path lies in
/// it); `None` for a path of another kind, one off every plane, or one along a line.
fn plane_normal(path: &Curve) -> Option<Vec3> {
    let ctrl: &[Point3] = match path {
        Curve::BSpline(b) => b.control_points(),
        Curve::Nurbs(n) => n.control_points(),
        _ => return None,
    };
    let (&p0, rest) = ctrl.split_first()?;
    let far = rest.iter().copied().max_by(|a, b| a.dist(p0).total_cmp(&b.dist(p0)))?;
    let along = (far - p0).unit()?;
    let wide = rest.iter().copied().max_by(|a, b| along.cross(*a - p0).norm().total_cmp(&along.cross(*b - p0).norm()))?;
    let n = along.cross(wide - p0);
    if n.norm() <= tol::LINEAR {
        return None;
    }
    let n = n.unit()?;
    ctrl.iter().all(|p| (*p - p0).dot(n).abs() <= tol::LINEAR).then_some(n)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used)]
    use super::*;
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};
    use yack_geom::NurbsCurve;
    use yack_math::kernel::Frame;

    /// A box 2a along the path, 2b across it and `h` tall, carried a quarter turn round a circle of
    /// radius R (an exact rational arc) in the frame that turns with the tangent. In polar terms
    /// about the circle's centre each radius ρ meets the box in one arc of half-angle α(ρ), or past
    /// the outer side c = R + b in two, [β, γ] and [−γ, −β] with β = acos(c / ρ); a turn through Θ
    /// ≥ 2 atan(a / c) covers 2α + Θ, or 2γ + Θ where there are two. So the area swept is the box's
    /// 4ab, Θ(ρ_out² − (R − b)²) / 2, and ∫ 2ρβ dρ from c to ρ_out = ρ_out² atan(a / c) − c a,
    /// where ρ_out = √(c² + a²) is the outer corners' radius.
    #[test]
    fn a_box_carried_round_a_quarter_circle_covers_its_annular_sector_and_corners() {
        let (r, a, b, h) = (6.0, 1.5, 0.8, 2.0);
        let arc = NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![Vec3::new(r, 0.0, 0.0), Vec3::new(r, r, 0.0), Vec3::new(0.0, r, 0.0)],
            Some(vec![1.0, FRAC_1_SQRT_2, 1.0]),
        )
        .unwrap();
        // Long along the path's start tangent (+y), across it along x.
        let key = yack_build::primitive::block(&Frame::WORLD.translated(Vec3::new(r - b, -a, 0.0)), Vec3::new(2.0 * b, 2.0 * a, h), "key").unwrap();
        let s = swept(&key, &Curve::Nurbs(Box::new(arc)), (0.0, 1.0), Law::RotationMinimising, "s").unwrap();
        let (c, theta) = (r + b, FRAC_PI_2);
        assert!(theta >= 2.0 * (a / c).atan());
        let out2 = c * c + a * a;
        let area = 4.0 * a * b + theta * (out2 - (r - b) * (r - b)) / 2.0 + out2 * (a / c).atan() - c * a;
        let v = yack_measure::volume(&s);
        assert!((v - h * area).abs() <= 1e-7 * h * area, "{v} against {}", h * area);
        assert!(yack_check::check(&s).is_empty());
    }

    /// A ball of radius 1 carried, its frame fixed, along a Bézier in z = 0 whose least radius of
    /// curvature (7.5) is past the ball's: a tube about the path and the ball at each end, its
    /// volume πr²L + 4πr³/3 and area 2πrL + 4πr², L the path's length by Simpson on |B′(t)|.
    #[test]
    fn a_ball_carried_with_a_fixed_frame_is_its_tube_and_end_balls() {
        let ctrl = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 0.0), Vec3::new(30.0, 20.0, 0.0)];
        let path = Curve::BSpline(yack_geom::BSpline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], ctrl.clone()).unwrap());
        let ball = yack_build::primitive::sphere(&Frame::WORLD, 1.0, "ball").unwrap();
        let s = swept(&ball, &path, (0.0, 1.0), Law::Fixed, "s").unwrap();
        let speed = |t: f64| {
            let u = 1.0 - t;
            let d = (ctrl[1] - ctrl[0]) * (3.0 * u * u) + (ctrl[2] - ctrl[1]) * (6.0 * u * t) + (ctrl[3] - ctrl[2]) * (3.0 * t * t);
            d.norm()
        };
        let n = 2000;
        let h = 1.0 / f64::from(n);
        let length = (0..=n).map(|i| speed(h * f64::from(i)) * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0;
        let pi = std::f64::consts::PI;
        let (v, a) = (pi * length + 4.0 * pi / 3.0, 2.0 * pi * length + 4.0 * pi);
        let (gv, ga) = (yack_measure::volume(&s), yack_measure::area(&s));
        assert!((gv - v).abs() <= 1e-9 * v, "{gv} against {v}");
        assert!((ga - a).abs() <= 1e-9 * a, "{ga} against {a}");
        assert!(yack_check::check(&s).is_empty());
    }

    /// The looping bull-nose's path (least radius of curvature 1.79) carrying a drum of radius 2:
    /// the sweep would cusp, so it declines, with either law.
    #[test]
    fn a_path_bending_tighter_than_the_body_reaches_declines() {
        let ctrl = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(30.0, 20.0, 0.0), Vec3::new(-10.0, 20.0, 0.0), Vec3::new(20.0, 0.0, 0.0)];
        let path = Curve::BSpline(yack_geom::BSpline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], ctrl).unwrap());
        assert!(tightest_bend(&path, (0.0, 1.0)) < 1.8);
        let drum = yack_build::primitive::cylinder(&Frame::WORLD.translated(Vec3::new(0.0, 0.0, -1.5)), 2.0, 6.5, "mill").unwrap();
        for law in [Law::Fixed, Law::RotationMinimising] {
            assert!(matches!(swept(&drum, &path, (0.0, 1.0), law, "s"), Err(Error::Unsupported(m)) if m.contains("bends tighter")));
        }
    }

    /// A quadratic spline that runs straight for 20 and then turns back on itself within 0.1, its
    /// tightest bend (radius about 1e-3) at the joint of its last two pieces: the search, which takes
    /// every piece's ends, finds it.
    #[test]
    fn a_tight_turn_at_a_joint_of_a_spline_is_found() {
        let ctrl = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 0.0), Vec3::new(20.0, 0.0, 0.0), Vec3::new(20.05, 0.05, 0.0), Vec3::new(20.0, 0.1, 0.0)];
        let path = Curve::BSpline(yack_geom::BSpline::new(2, vec![0.0, 0.0, 0.0, 0.5, 0.75, 1.0, 1.0, 1.0], ctrl).unwrap());
        assert!(tightest_bend(&path, (0.0, 1.0)) < 0.1, "{}", tightest_bend(&path, (0.0, 1.0)));
    }

    #[test]
    fn a_path_off_every_plane_and_a_fixed_frame_decline() {
        let key = yack_build::primitive::block(&Frame::WORLD, Vec3::new(1.0, 1.0, 1.0), "key").unwrap();
        let ctrl = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 0.0), Vec3::new(5.0, 5.0, 0.0), Vec3::new(5.0, 5.0, 5.0)];
        let twisted = Curve::BSpline(yack_geom::BSpline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], ctrl).unwrap());
        assert!(matches!(swept(&key, &twisted, (0.0, 1.0), Law::RotationMinimising, "s"), Err(Error::Unsupported(_))));
        let ctrl = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 0.0), Vec3::new(5.0, 5.0, 0.0), Vec3::new(10.0, 5.0, 0.0)];
        let flat = Curve::BSpline(yack_geom::BSpline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], ctrl).unwrap());
        assert!(plane_normal(&flat).is_some_and(|n| (n.z.abs() - 1.0).abs() < 1e-12));
        assert!(matches!(swept(&key, &flat, (0.0, 1.0), Law::Fixed, "s"), Err(Error::Unsupported(_))));
    }
    /// Not a check: the bench's key (3 × 1.6 × 4) carried along its S-shaped Bézier, as built and
    /// in what time. Run with `--ignored --nocapture`.
    #[test]
    #[ignore]
    fn probe_the_key_along_the_bench_spline() {
        let ctrl = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 0.0), Vec3::new(20.0, 20.0, 0.0), Vec3::new(30.0, 20.0, 0.0)];
        let path = Curve::BSpline(yack_geom::BSpline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], ctrl).unwrap());
        let key = yack_build::primitive::block(&Frame::WORLD.translated(Vec3::new(-1.5, -0.8, -1.5)), Vec3::new(3.0, 1.6, 4.0), "key").unwrap();
        match swept(&key, &path, (0.0, 1.0), Law::RotationMinimising, "s") {
            Ok(s) => println!("key along S: V {:.10} faces {} issues {}", yack_measure::volume(&s), s.face_ids().count(), yack_check::check(&s).len()),
            Err(e) => println!("key along S: {e}"),
        }
    }
}
