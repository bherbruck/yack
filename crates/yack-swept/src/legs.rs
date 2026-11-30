// yack: a motion one leg after another, each leg's sweep from where the last left the solid (M4, cut_swept).
//! What a solid cut by a tool moving leg after leg loses: everything the tool passes through, the
//! union of what each leg sweeps from the pose the legs before it left the tool in. A leg's pose is
//! where the motions before it carried the tool; this module works those poses out, so that the
//! facade only routes (it sweeps each placed leg through its own ladder and cuts them all at once).
//!
//! A leg here is one rigid motion that starts where the tool is: a turn or screw from angle 0. A
//! leg that starts part way round is not a motion from the tool's pose, and declines.

use yack_base::kernel::{Error, Result};
use yack_math::kernel::{Transform, Vec3};
use yack_topo::Brep;

use crate::{Motion, Rise};

/// Where `leg` carries a solid from where it is: its rigid move at its end.
pub fn moved(leg: &Motion) -> Result<Transform> {
    let unit =
        |axis: &Vec3| axis.unit().ok_or_else(|| Error::InvalidInput("a turn needs an axis".into()));
    let from_start = |from: f64| {
        if from.abs() > yack_tol::ANGULAR {
            Err(Error::Unsupported("a leg that starts part way round its turn".into()))
        } else {
            Ok(())
        }
    };
    match leg {
        Motion::Slide { by } => Ok(Transform::translation(*by)),
        Motion::Along { .. } => Err(Error::Unsupported("a leg along a path".into())),
        Motion::Together(_) => Err(Error::Unsupported("a leg of several motions at once".into())),
        Motion::Turn { axis_point, axis, from, to } => {
            from_start(*from)?;
            Ok(Transform::rotation(*axis_point, unit(axis)?, *to))
        }
        Motion::Screw { axis_point, axis, from, to, rise } => {
            from_start(*from)?;
            let z = unit(axis)?;
            let up = match rise {
                Rise::PerTurn(x) => x / std::f64::consts::TAU * to,
                Rise::PerRadian(x) => x * to,
                Rise::Polynomial(c) => {
                    // The rise from turn 0 to `to`: the polynomial's own value there less at 0.
                    let mut at = 0.0;
                    for &k in c.iter().rev() {
                        at = at * to + k;
                    }
                    at - c.first().copied().unwrap_or(0.0)
                }
            };
            Ok(Transform::rotation(*axis_point, z, *to).then(&Transform::translation(z * up)))
        }
    }
}

/// Each leg's starting pose: where the legs before it carried the tool (the first starts where
/// the tool is given).
pub fn poses(legs: &[Motion]) -> Result<Vec<Transform>> {
    let mut at = Transform::translation(Vec3::ZERO);
    let mut out = Vec::with_capacity(legs.len());
    for leg in legs {
        out.push(at);
        at = at.then(&moved(leg)?);
    }
    Ok(out)
}

/// Everything `body` passes through as it moves by `legs`, one after another: the union of what
/// each leg sweeps from the pose the legs before it left the body in (yack-swept's own strategies
/// for each, through [`crate::swept`], checked). A leg none of them builds declines the whole.
pub fn swept_legs(body: &Brep, legs: &[Motion], feature: &str) -> Result<Brep> {
    if legs.is_empty() {
        return Err(Error::InvalidInput("a motion of no legs moves nothing".into()));
    }
    let at = poses(legs)?;
    let mut swept = Vec::with_capacity(legs.len());
    for (leg, pose) in legs.iter().zip(&at) {
        swept.push(crate::swept(&placed(body, pose), leg, feature)?);
    }
    let union = yack_boolean::union_all(&swept.iter().collect::<Vec<_>>())?;
    crate::finish(union)
}

/// `body` moved to `pose`.
pub fn placed(body: &Brep, pose: &Transform) -> Brep {
    let mut b = body.clone();
    b.transform(pose);
    b
}

#[cfg(test)]
mod tests {
    use super::*;
    use yack_math::kernel::{Frame, Point3};

    fn near(got: f64, want: f64) {
        assert!((got - want).abs() <= 1e-9 * want, "{got} against {want}");
    }

    #[test]
    fn two_perpendicular_slides_sweep_their_union() {
        // The cube [0, 10]³ slid 5 along x, then 5 along y: [0, 15]×[0, 10]×[0, 10] (1500) and,
        // from where the first left it, [5, 15]×[0, 15]×[0, 10] (1500), overlapping in
        // [5, 15]×[0, 10]×[0, 10] (1000): 2000 in all.
        let cube =
            yack_build::primitive::block(&Frame::WORLD, Vec3::new(10.0, 10.0, 10.0), "c").unwrap();
        let legs = [
            Motion::Slide { by: Vec3::new(5.0, 0.0, 0.0) },
            Motion::Slide { by: Vec3::new(0.0, 5.0, 0.0) },
        ];
        let at = poses(&legs).unwrap();
        let swept: Vec<Brep> = legs
            .iter()
            .zip(&at)
            .map(|(leg, pose)| crate::swept(&placed(&cube, pose), leg, "f").unwrap())
            .collect();
        near(yack_measure::volume(&swept[1]), 1500.0);
        let union = yack_boolean::union_all(&swept.iter().collect::<Vec<_>>()).unwrap();
        near(yack_measure::volume(&union), 2000.0);
    }

    #[test]
    fn swept_legs_is_the_union_of_its_legs() {
        // As above, through swept_legs: 2000; with a leg nothing builds (a growing screw), a decline.
        let cube =
            yack_build::primitive::block(&Frame::WORLD, Vec3::new(10.0, 10.0, 10.0), "c").unwrap();
        let legs = [
            Motion::Slide { by: Vec3::new(5.0, 0.0, 0.0) },
            Motion::Slide { by: Vec3::new(0.0, 5.0, 0.0) },
        ];
        near(yack_measure::volume(&swept_legs(&cube, &legs, "f").unwrap()), 2000.0);
        let growing = Motion::Screw {
            axis_point: Point3::ZERO,
            axis: Vec3::Z,
            from: 0.0,
            to: 1.0,
            rise: Rise::Polynomial(vec![0.0, 1.0, 0.5]),
        };
        let mixed = [legs[0].clone(), growing];
        assert!(matches!(swept_legs(&cube, &mixed, "f"), Err(Error::Unsupported(_))));
    }

    #[test]
    fn a_turn_then_a_slide_starts_the_slide_where_the_turn_left_off() {
        // A quarter turn about z through the origin carries (10, 0, 0) to (0, 10, 0).
        let legs = [
            Motion::Turn {
                axis_point: Point3::ZERO,
                axis: Vec3::Z,
                from: 0.0,
                to: std::f64::consts::FRAC_PI_2,
            },
            Motion::Slide { by: Vec3::new(0.0, 0.0, 3.0) },
        ];
        let at = poses(&legs).unwrap();
        let p = at[1].point(Point3::new(10.0, 0.0, 0.0));
        assert!(p.dist(Point3::new(0.0, 10.0, 0.0)) < 1e-12, "{p:?}");
        // A screw rising 2 a turn, a whole turn: back round and 2 up.
        let screw = Motion::Screw {
            axis_point: Point3::ZERO,
            axis: Vec3::Z,
            from: 0.0,
            to: std::f64::consts::TAU,
            rise: Rise::PerTurn(2.0),
        };
        let q = moved(&screw).unwrap().point(Point3::new(1.0, 0.0, 0.0));
        assert!(q.dist(Point3::new(1.0, 0.0, 2.0)) < 1e-12, "{q:?}");
        // A leg starting part way round declines.
        let late = Motion::Turn { axis_point: Point3::ZERO, axis: Vec3::Z, from: 1.0, to: 2.0 };
        assert!(matches!(moved(&late), Err(Error::Unsupported(_))));
    }
}
