// yack: the envelope strategy's entry: the solid a body passes through under a steady motion.
// Adapted from springrep@f2ad60e src/sweep/solid.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: only the steady path is carried: a whole turn (two halves united with shared edges), a
// sweep built in parts, and the non-steady motions decline (`Error::Unsupported`) until the union
// with shared-edge facts is in yack_boolean::pieces and `moving` has its entry; unrouted.
//! The solid a body passes through as it moves rigidly: the body at the start, and what the region
//! of its surface that the motion carries outward sweeps.

use std::f64::consts::TAU;

use yack_base::kernel::{Error, Result};
use yack_tol as tol;
use yack_topo::Brep;

use super::cut;
use super::motion::Motion;
use super::product;
use super::sheet::Steady;
use super::trim::Reach;

/// The solid `body` passes through as `motion` carries it, `τ` from 0 to 1: the union of
/// `M(τ)·body`. The faces the body's faces are cut from keep their names; each face a curve sweeps
/// is `feature.side`. Declines (`Unsupported`) where only the steady path would not do.
pub(crate) fn solid(body: &Brep, motion: &Motion, feature: &str) -> Result<Brep> {
    motion.validate()?;
    let mut solids = body.solid_ids();
    let (Some(s), None) = (solids.next(), solids.next()) else {
        return Err(Error::InvalidInput("a sweep moves one solid".into()));
    };
    if body.solid(s).shells.len() != 1 {
        return Err(Error::Unsupported("a sweep of a solid with a void".into()));
    }
    // A whole turn ends where it starts, so its two ends would be one: it is two half turns, united.
    if let Motion::Turn { from, to, .. } = *motion
        && (to - from).abs() >= TAU - tol::ANGULAR
    {
        return Err(Error::Unsupported("a whole turn: two half turns united along their shared edges".into()));
    }
    let (Some(steady), Some(twist)) = (Steady::of(motion), motion.steady()) else {
        return Err(Error::Unsupported("a motion that is not a slide, a turn or a screw".into()));
    };
    let field = move |p| twist.at(p);
    let cut = cut::cut(body, &field, steady.held())?;
    // Where the envelope folds, the faces are trimmed to what the moving body never reaches into.
    if product::folded(&cut, &steady)
        && let Some(reach) = Reach::new(body, motion, (0.0, 1.0))
    {
        return product::product(&cut, &steady, feature, None, Some(&reach));
    }
    product::product(&cut, &steady, feature, None, None)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;
    use yack_math::kernel::{Frame, Vec3};

    /// The swept volume of a convex body slid by `d`: the body's, and the slide times the area of
    /// its shadow on a plane square to the slide.
    fn slid_volume(body: f64, shadow: f64, d: f64) -> f64 {
        body + d * shadow
    }

    #[test]
    fn a_cylinder_slid_across_its_axis_sweeps_its_volume_and_its_shadow_times_the_slide() {
        // Radius 2, height 5, slid by 3 along x: the shadow on the plane x = 0 is the rectangle 4 by 5.
        let body = yack_build::primitive::cylinder(&Frame::WORLD, 2.0, 5.0, "c").unwrap();
        let swept = solid(&body, &Motion::Slide(Vec3::new(3.0, 0.0, 0.0)), "s").unwrap();
        assert!(yack_check::check(&swept).is_empty());
        let want = slid_volume(PI * 4.0 * 5.0, 4.0 * 5.0, 3.0);
        assert!((yack_measure::volume(&swept) - want).abs() < 1e-6 * want, "{} against {want}", yack_measure::volume(&swept));
    }

    #[test]
    fn a_ball_slid_aslant_sweeps_its_volume_and_its_shadow_times_the_slide() {
        // Radius 1.5 slid by (2, 1, 2), 3 long: its shadow is a disc of radius 1.5 whichever way.
        let r = 1.5;
        let body = yack_build::primitive::sphere(&Frame::WORLD, r, "b").unwrap();
        let swept = solid(&body, &Motion::Slide(Vec3::new(2.0, 1.0, 2.0)), "s").unwrap();
        assert!(yack_check::check(&swept).is_empty());
        let want = slid_volume(4.0 / 3.0 * PI * r * r * r, PI * r * r, 3.0);
        assert!((yack_measure::volume(&swept) - want).abs() < 1e-6 * want, "{} against {want}", yack_measure::volume(&swept));
    }

    #[test]
    fn a_whole_turn_and_a_motion_that_is_not_steady_decline() {
        let body = yack_build::primitive::cylinder(&Frame::WORLD, 1.0, 1.0, "c").unwrap();
        let whole = Motion::Turn { origin: Vec3::new(5.0, 0.0, 0.0), axis: Vec3::Z, from: 0.0, to: TAU };
        assert!(matches!(solid(&body, &whole, "s"), Err(Error::Unsupported(_))));
        let then = Motion::Then(Box::new(Motion::Slide(Vec3::X)), Box::new(Motion::Slide(Vec3::Y)));
        assert!(matches!(solid(&body, &then, "s"), Err(Error::Unsupported(_))));
        let nowhere = Motion::Slide(Vec3::ZERO);
        assert!(matches!(solid(&body, &nowhere, "s"), Err(Error::InvalidInput(_))));
    }
}
