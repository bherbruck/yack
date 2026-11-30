// yack: the facade's route to yack-swept's own rungs (M4.1): routes, never computes.
use crate::engine;
use crate::input::{LeadKind, MotionKind};
use crate::{Error, ErrorKind, FrameLaw, Motion, Result, Solid};

/// `s` swept along `m` by yack-swept: a slide, a turn, a screw, a path, several of those at once,
/// or legs one after another (yack-swept works out each leg's starting pose). What yack-swept does
/// not build yet it declines.
pub(crate) fn swept(s: &Solid, m: &Motion) -> Result<Solid> {
    let op = "swept";
    // faces the motion makes carry this op's feature (`end`, `side`; `start` if one survives)
    let feature = engine::feature();
    let built = match &m.0 {
        MotionKind::Then(legs) => {
            let legs = legs.iter().map(|l| leg(op, &l.0)).collect::<Result<Vec<_>>>()?;
            yack_swept::legs::swept_legs(s.need(op)?, &legs, &feature)
        }
        other => yack_swept::swept(s.need(op)?, &leg(op, other)?, &feature),
    };
    engine::made(&feature, op, built)
}

/// One slide, turn, screw, path motion, or motions at once, as yack-swept's; legs one after
/// another inside a leg decline.
fn leg(op: &'static str, m: &MotionKind) -> Result<yack_swept::Motion> {
    Ok(match m {
        MotionKind::Slide { by } => yack_swept::Motion::Slide { by: engine::v3(*by) },
        MotionKind::Turn { axis_point, axis, from, to } => yack_swept::Motion::Turn {
            axis_point: engine::p3(*axis_point),
            axis: engine::v3(*axis),
            from: from.radians(),
            to: to.radians(),
        },
        MotionKind::Screw { axis_point, axis, from, to, lead } => yack_swept::Motion::Screw {
            axis_point: engine::p3(*axis_point),
            axis: engine::v3(*axis),
            from: from.radians(),
            to: to.radians(),
            rise: match &lead.0 {
                LeadKind::PerTurn(x) => yack_swept::Rise::PerTurn(*x),
                LeadKind::PerRadian(x) => yack_swept::Rise::PerRadian(*x),
                LeadKind::Polynomial(c) => yack_swept::Rise::Polynomial(c.clone()),
            },
        },
        // along a spline: yack-swept checks the reduction it can build (a planar path, the body)
        // and declines the rest
        MotionKind::Along { path, law } => {
            let law = match law {
                FrameLaw::RotationMinimising => yack_swept::Law::RotationMinimising,
                FrameLaw::Fixed => yack_swept::Law::Fixed,
                FrameLaw::Toward(_) => return Err(Error::new(ErrorKind::Unsupported, op, "a path sweep facing a direction")),
            };
            let (path, range) = engine::spline(op, path, |p| p)?;
            yack_swept::Motion::Along { path, range, law }
        }
        // several motions at once: yack-swept composes them (each relative to the solid's start)
        MotionKind::Together(parts) => yack_swept::Motion::Together(parts.iter().map(|p| leg(op, &p.0)).collect::<Result<Vec<_>>>()?),
        MotionKind::Then(_) => {
            return Err(Error::new(ErrorKind::Unsupported, op, "this motion is not built natively yet"));
        }
    })
}
