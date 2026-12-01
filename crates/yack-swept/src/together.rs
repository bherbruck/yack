// yack: several slides and turns over one parameter, built by the envelope's sweep of their composition (M4, w-h5).
//! Motions all at once: one parameter runs 0 to 1, each leg is at that fraction of itself, applied in order at every
//! instant. That is the envelope's `Then`, folded to the left, and its velocity on the body changes as it runs, so
//! the sweep is `moving::sweep`'s. A leg other than a slide or a turn declines; so does a motion the envelope's sweep
//! refuses (never a wrong solid: the result also goes through the checker).

use yack_base::kernel::{Error, Result};
use yack_topo::Brep;

use crate::Motion;
use crate::envelope::{motion, moving};

fn leg(m: &Motion) -> Result<motion::Motion> {
    match m {
        Motion::Slide { by } => Ok(motion::Motion::Slide(*by)),
        Motion::Turn { axis_point, axis, from, to } => {
            let axis = axis.unit().ok_or_else(|| Error::InvalidInput("a turn about no axis".into()))?;
            Ok(motion::Motion::Turn { origin: *axis_point, axis, from: *from, to: *to })
        }
        _ => Err(Error::Unsupported("several motions at once: a leg that is not a slide or a turn".into())),
    }
}

/// `body` moved by all of `legs` at once.
pub(crate) fn swept(body: &Brep, legs: &[Motion], feature: &str) -> Result<Brep> {
    let mut folded: Option<motion::Motion> = None;
    for l in legs {
        let next = leg(l)?;
        folded = Some(match folded {
            None => next,
            Some(first) => motion::Motion::Then(Box::new(first), Box::new(next)),
        });
    }
    let m = folded.ok_or_else(|| Error::InvalidInput("a motion of no legs moves nothing".into()))?;
    m.validate().map_err(|e| Error::Unsupported(format!("several motions at once: {e}")))?;
    moving::sweep(body, &m, feature)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used)]
    use super::*;
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};
    use yack_math::kernel::{Frame, Point3, Vec3};

    /// A unit cube turned a quarter about the z axis through its middle by two eighth turns at once: the circumscribed disc's
    /// cylinder, pi/2 (the same closed form as the single turn's).
    #[test]
    fn two_eighth_turns_at_once_sweep_a_quarter_turns_cylinder() {
        let cube = yack_build::primitive::block(&Frame::WORLD, Vec3::new(1.0, 1.0, 1.0), "c").unwrap();
        let mid = Point3::new(0.5, 0.5, 0.0);
        let eighth = Motion::Turn { axis_point: mid, axis: Vec3::Z, from: 0.0, to: FRAC_PI_4 };
        let s = crate::swept(&cube, &Motion::Together(vec![eighth.clone(), eighth]), "t").unwrap();
        assert!((yack_measure::volume(&s) - FRAC_PI_2).abs() < 1e-6, "{}", yack_measure::volume(&s));
    }

    /// A leg that is not a slide or a turn, and no legs, are refused before any sweep.
    #[test]
    fn a_screw_leg_declines_and_no_legs_is_invalid() {
        let cube = yack_build::primitive::block(&Frame::WORLD, Vec3::new(1.0, 1.0, 1.0), "c").unwrap();
        let screw = Motion::Screw {
            axis_point: Point3::ZERO,
            axis: Vec3::Z,
            from: 0.0,
            to: 1.0,
            rise: crate::Rise::PerTurn(1.0),
        };
        assert!(matches!(swept(&cube, &[screw], "t"), Err(Error::Unsupported(_))));
        assert!(matches!(swept(&cube, &[], "t"), Err(Error::InvalidInput(_))));
    }

    /// The tumbling torus of brep-bench's half-turn case (a torus 1 by 0.16 at (3, 0, 2), a roll of -33.75 to 33.75 degrees about the
    /// upright line through (2, 0, 0) at once with a tumble of 90 to -90 degrees about the line through q along u): no closed
    /// form, so the volume is w-h5's numerical oracle, scripts/w-h5-oracle/tumble: 12.2392 at its grid 0.05 (+-0.002; the same oracle
    /// reads the bench's own value to 1.2e-4). The sweep answers within 3e-3 of it or refuses; never another volume. The verdict
    /// is printed for the log.
    #[test]
    #[ignore = "slow (a minute or more under load): cargo test -p yack-swept --lib the_half_turn_tumbling_torus -- --ignored --nocapture"]
    fn the_half_turn_tumbling_torus_is_the_oracles_or_refused() {
        let ring = yack_build::primitive::torus(&Frame::WORLD.translated(Vec3::new(3.0, 0.0, 2.0)), 1.0, 0.16, "r").unwrap();
        let (l, a, h) = (30.0f64.to_radians(), 20.0f64.to_radians(), std::f64::consts::FRAC_1_SQRT_2); // the case uses 0.7071, 1e-5 away: far inside the oracle's 3e-3
        let q = Point3::new(0.0, h * l.cos(), h * l.sin());
        let u = Vec3::new(a.cos(), a.sin() * l.cos(), a.sin() * l.sin());
        let roll = Motion::Turn { axis_point: Point3::new(2.0, 0.0, 0.0), axis: Vec3::Z, from: -33.75f64.to_radians(), to: 33.75f64.to_radians() };
        let tumble = Motion::Turn { axis_point: q, axis: u, from: FRAC_PI_2, to: -FRAC_PI_2 };
        match crate::swept(&ring, &Motion::Together(vec![roll, tumble]), "t") {
            Ok(s) => {
                let v = yack_measure::volume(&s);
                eprintln!("TUMBLE half-turn answered: volume {v}");
                assert!((v - 12.2392).abs() < 3e-3 * 12.2392, "{v}");
            }
            Err(e) => eprintln!("TUMBLE half-turn refused: {e:?}"),
        }
    }

    /// brep-bench's swept/tumbling-cube: a cube 1.2 on a side at (2.4, -0.6, 1.4), a roll of -18.75 to 18.75 degrees about the upright line
    /// through (2, 0, 0) at once with a tumble of 75 to -75 degrees about the x line through (0, 0.5, 0.5). Planes only. Its volume is w-h5's numerical oracle
    /// (scripts/w-h5-oracle/tumble/cube.py, 11.10 +- 0.03); only the verdict is printed until it answers.
    #[test]
    #[ignore = "slow (a minute or more under load) and only prints a verdict: cargo test -p yack-swept --lib the_tumbling_cube_verdict -- --ignored --nocapture"]
    fn the_tumbling_cube_verdict() {
        let cube = yack_build::primitive::block(&Frame::WORLD.translated(Vec3::new(2.4, -0.6, 1.4)), Vec3::new(1.2, 1.2, 1.2), "c").unwrap();
        let roll = Motion::Turn { axis_point: Point3::new(2.0, 0.0, 0.0), axis: Vec3::Z, from: -18.75f64.to_radians(), to: 18.75f64.to_radians() };
        let tumble = Motion::Turn { axis_point: Point3::new(0.0, 0.5, 0.5), axis: Vec3::X, from: 75f64.to_radians(), to: -75f64.to_radians() };
        match crate::swept(&cube, &Motion::Together(vec![roll, tumble]), "t") {
            Ok(s) => eprintln!("TUMBLE cube answered: volume {}", yack_measure::volume(&s)),
            Err(e) => eprintln!("TUMBLE cube refused: {}", format!("{e:?}").chars().take(600).collect::<String>()),
        }
    }
}
