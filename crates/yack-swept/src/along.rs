// yack: a solid carried along a path, built by the envelope's sweep of a motion whose velocity changes (SA1).
//! A solid carried along a path, its frame following a law. A rotation-minimising frame on a path
//! that lies in one plane keeps that plane's normal and turns about it with the tangent: it is the
//! envelope's frame with `up` the plane's normal, x on the tangent, exactly. The envelope's sweep of
//! a motion whose velocity on the body changes as it runs builds that. Every other law and path
//! declines.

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
            return Err(Error::Unsupported("a frame that keeps its orientation along a path".into()));
        }
    };
    let m = motion::Motion::Along { path: path.clone(), range, up };
    // A path the envelope's frame cannot ride is a decline here, so the next rung still has its turn.
    m.validate().map_err(|e| Error::Unsupported(format!("along a path: {e}")))?;
    moving::sweep(body, &m, feature)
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
