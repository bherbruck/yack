// yack: whether the faces a steady motion's sheets make pass through themselves, each other or the caps (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/orbit.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: written onto yack's kernel types (checked access: no indexing, a sample list that is short answers false);
//   `crossed` and `pierced` are `pub(crate)`; tests are new, one carried from upstream with its closed forms.
//! Whether the faces that curves sweep under a steady motion pass through themselves or each
//! other. A steady motion carries each point along its orbit: a line, a circle or a helix. Two
//! points of the curves on one orbit, less than the motion's span apart along it, are one point of
//! two sheets, or of one sheet twice. An orbit is named by two lengths the motion keeps, so the
//! curves are drawn in the plane of those two, and the sheets cross where the drawings do.

use std::f64::consts::TAU;

use yack_base::kernel::Result;
use yack_geom::Curve;
use yack_intersect::csi;
use yack_math::kernel::{Vec2, Vec3};
use yack_tol as tol;
use yack_topo::domain::{Domain, Where};

use super::sheet::Steady;

/// Samples along each curve.
const SAMPLES: usize = 128;

/// A curve and the range of it that is swept.
type Swept = (Curve, (f64, f64));

/// A curve drawn in the plane of the two lengths the motion keeps, and how far along its orbit
/// each point is, in the motion's own parameter.
struct Drawing {
    pts: Vec<Vec2>,
    phase: Vec<f64>,
}

impl Drawing {
    /// The `k`th drawn point, or `None` past the samples.
    fn point(&self, k: usize) -> Option<Vec2> {
        self.pts.get(k).copied()
    }

    /// The `k`th phase.
    fn phase_at(&self, k: usize) -> Option<f64> {
        self.phase.get(k).copied()
    }
}

/// What a whole turn about the axis adds to a point's drawing and to its place along the orbit.
fn turn_of(motion: &Steady) -> Option<(Vec2, f64)> {
    match motion {
        Steady::Slide { .. } => None,
        Steady::Turn { .. } => Some((Vec2::ZERO, TAU)),
        Steady::Screw { screw, .. } => Some((Vec2::new(0.0, -screw.rise * TAU), TAU)),
    }
}

/// Where the point `p` is drawn and how far along its orbit it is, an angle about the axis read
/// within half a turn of `near`.
fn drawn(motion: &Steady, p: Vec3, near: f64) -> (Vec2, f64) {
    let (origin, axis, sign, rise) = match motion {
        Steady::Slide { by } => (Vec3::ZERO, by.unit_or_zero(), 0.0, 0.0),
        Steady::Turn { origin, axis, .. } => (*origin, *axis, 1.0, 0.0),
        Steady::Screw { screw, .. } => (screw.origin, screw.axis, screw.sign, screw.rise),
    };
    let x = axis.any_perpendicular().unit_or_zero();
    let y = axis.cross(x);
    let q = p - origin;
    let (a, b, z) = (q.dot(x), q.dot(y), q.dot(axis));
    if sign == 0.0 {
        return (Vec2::new(a, b), z);
    }
    let mut phase = sign * b.atan2(a);
    phase += TAU * ((near - phase) / TAU).round();
    (Vec2::new(a.hypot(b), z - rise * phase), phase)
}

fn draw(motion: &Steady, (curve, range): &Swept) -> Drawing {
    let mut out = Drawing {
        pts: Vec::with_capacity(SAMPLES + 1),
        phase: Vec::with_capacity(SAMPLES + 1),
    };
    for k in 0..=SAMPLES {
        let p = curve.eval(range.0 + (range.1 - range.0) * k as f64 / SAMPLES as f64);
        // An angle is carried on from the last sample's without a jump.
        let (at, phase) = drawn(motion, p, out.phase.last().copied().unwrap_or(0.0));
        out.pts.push(at);
        out.phase.push(phase);
    }
    out
}

/// Where two curves' drawings cross, the second drawn `shift` on, and how far along their orbit
/// the first curve's point is past the second's: Newton's method on the two parameters from
/// `seed`, where their chords cross, the points there `phases` along their orbits. Chords cross
/// where the curves only touch, as two that leave a shared end along one line do; there the steps
/// run to the end, or nowhere.
fn crossing(
    motion: &Steady,
    curves: [&Swept; 2],
    seed: [f64; 2],
    phases: [f64; 2],
    shift: Vec2,
    size: f64,
) -> Option<(Vec2, f64)> {
    let [first, second] = curves;
    let at = |k: usize, t: f64| {
        let (curve, _) = if k == 0 { first } else { second };
        drawn(motion, curve.eval(t), if k == 0 { phases[0] } else { phases[1] })
    };
    let range = |k: usize| if k == 0 { first.1 } else { second.1 };
    let inside = |k: usize, t: f64| {
        let (a, b) = range(k);
        t >= a.min(b) && t <= a.max(b)
    };
    let mut t = seed;
    for _ in 0..50 {
        let (a, b) = (at(0, t[0]), at(1, t[1]));
        let gap = a.0 - b.0 - shift;
        if gap.norm() <= 1e-12 * size { // tol: relative, Newton's convergence on the crossing
            return (inside(0, t[0]) && inside(1, t[1])).then_some((a.0, a.1 - b.1));
        }
        let rate = |k: usize| {
            let r = range(k);
            let tk = if k == 0 { t[0] } else { t[1] };
            let h = 1e-6 * (r.1 - r.0); // tol: relative, a central difference step
            (at(k, tk + h).0 - at(k, tk - h).0) / (2.0 * h)
        };
        // gap + da·δ₀ − db·δ₁ = 0.
        let (da, db) = (rate(0), rate(1));
        let det = db.cross(da);
        if det.abs() <= 1e-12 * da.norm() * db.norm() { // tol: relative, parallel drawings
            return None;
        }
        t[0] += gap.cross(db) / det;
        t[1] += gap.cross(da) / det;
        if !t[0].is_finite() || !t[1].is_finite() {
            return None;
        }
    }
    None
}

/// Whether two of the faces that `curves` sweep under `motion`, or one of them twice, hold one
/// point away from the curves' ends: the drawings cross, at points less than the motion's span
/// apart along their orbit. `size` is the body's.
pub(crate) fn crossed(motion: &Steady, curves: &[Swept], size: f64) -> bool {
    let span = motion.span();
    let drawings: Vec<Drawing> = curves.iter().map(|c| draw(motion, c)).collect();
    let turn = turn_of(motion);
    let turns = match turn {
        Some(_) => (span / TAU).ceil() as i32 + 1,
        None => 0,
    };
    let near = 1e-6 * size; // tol: relative, a drawing's end
    let slack = 1e-6 * span; // tol: relative, the span's own ends
    let param = |c: usize, m: usize, s: f64| {
        let (t0, t1) = curves.get(c).map_or((0.0, 0.0), |c| c.1);
        t0 + (t1 - t0) * (m as f64 + s) / SAMPLES as f64
    };
    for (i, a) in drawings.iter().enumerate() {
        for (j, b) in drawings.iter().enumerate().skip(i) {
            let (Some(ci), Some(cj)) = (curves.get(i), curves.get(j)) else {
                continue;
            };
            for k in -turns..=turns {
                let (shift, lag) = turn.map_or((Vec2::ZERO, 0.0), |(s, p)| {
                    (s * f64::from(k), p * f64::from(k))
                });
                let (Some(a0), Some(a1), Some(b0), Some(b1)) =
                    (a.point(0), a.point(SAMPLES), b.point(0), b.point(SAMPLES))
                else {
                    continue;
                };
                let ends = [a0, a1, b0 + shift, b1 + shift];
                for m in 0..SAMPLES {
                    // A curve's neighbouring stretches meet where they join.
                    let from = if i == j && k == 0 { m + 2 } else { 0 };
                    for n in from..SAMPLES {
                        let (Some(pa), Some(pa1), Some(qb), Some(qb1)) =
                            (a.point(m), a.point(m + 1), b.point(n), b.point(n + 1))
                        else {
                            continue;
                        };
                        let (p, q) = (pa, qb + shift);
                        let (dp, dq) = (pa1 - pa, qb1 - qb);
                        let det = dp.cross(dq);
                        if det.abs() <= 1e-9 * dp.norm() * dq.norm() { // tol: relative, parallel chords
                            continue;
                        }
                        let (s, t) = ((q - p).cross(dq) / det, (q - p).cross(dp) / det);
                        if !(0.0..1.0).contains(&s) || !(0.0..1.0).contains(&t) {
                            continue;
                        }
                        let (Some(ph_m), Some(ph_m1), Some(ph_n), Some(ph_n1)) =
                            (a.phase_at(m), a.phase_at(m + 1), b.phase_at(n), b.phase_at(n + 1))
                        else {
                            continue;
                        };
                        let phases = [ph_m + (ph_m1 - ph_m) * s, ph_n + (ph_n1 - ph_n) * t];
                        let seed = [param(i, m, s), param(j, n, t)];
                        let Some((at, apart)) = crossing(motion, [ci, cj], seed, phases, shift, size)
                        else {
                            continue;
                        };
                        let apart = (apart - lag).abs();
                        if ends.iter().all(|e| e.dist(at) > near)
                            && apart > slack
                            && apart < span - slack
                        {
                            return true;
                        }
                    }
                }
            }
        }
    }
    false
}

/// Paths followed from each swept curve.
const PATHS: usize = 32;

/// Whether a face that a curve of `curves` sweeps under `motion` passes through one of `caps`, the
/// faces the sweep starts and ends on: the path of a point of the curve comes through the inside
/// of one. A swept face shares an edge with the caps beside its curve, and may cross any cap along
/// a curve that meets no edge, so the checker's pairs do not show it.
pub(crate) fn pierced(motion: &Steady, curves: &[Swept], caps: &[Domain]) -> Result<bool> {
    let span = motion.span();
    for (curve, range) in curves {
        for k in 0..PATHS {
            let t = range.0 + (range.1 - range.0) * (k as f64 + 0.5) / PATHS as f64;
            let path = motion.path(curve.eval(t))?;
            for cap in caps {
                let hits = csi::curve_surface(&path, (0.0, span), &cap.surface);
                // The path starts and ends on edges of the caps beside its curve. Where it leaves
                // one of those at a shallow angle, the meeting found is the path's own end if
                // the path stays on the cap's surface from there to the end.
                let at_end = |s: f64| {
                    [0.0, span].iter().any(|&end| {
                        (0..=8).all(|k| {
                            let x = path.eval(s + (end - s) * f64::from(k) / 8.0);
                            csi::signed_distance(&cap.surface, x).abs() <= tol::LINEAR
                        })
                    })
                };
                let inside =
                    |&s: &f64| !at_end(s) && matches!(cap.locate(path.eval(s)), Where::Inside(_));
                if hits.ts.iter().any(inside) {
                    return Ok(true);
                }
            }
        }
    }
    Ok(false)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use yack_geom::Line;

    use super::*;

    fn turn(angle: f64) -> Steady {
        Steady::Turn { origin: Vec3::ZERO, axis: Vec3::Z, from: 0.0, angle }
    }

    fn line(origin: Vec3, dir: Vec3) -> Curve {
        Curve::Line(Line { origin, dir: dir.unit().unwrap() })
    }

    #[test]
    fn sheets_cross_where_two_points_share_an_orbit_within_the_span() {
        // A line in a plane square to the axis is drawn running back along itself, and a leaning
        // one has its points at one distance from the axis at different heights: neither crosses.
        let level = line(Vec3::new(1.0, -2.0, 0.0), Vec3::Y);
        assert!(!crossed(&turn(PI), &[(level, (0.0, 4.0))], 4.0));
        let leaning = line(Vec3::new(1.0, -2.0, -1.0), Vec3::new(0.0, 2.0, 1.0));
        assert!(!crossed(&turn(PI), &[(leaning, (0.0, 4.4))], 4.0));
        // `aslant` passes (1, -0.5, 0.5), a quarter turn back round the axis from `upright` there.
        let aslant = line(Vec3::new(1.0, -2.0, -1.0), Vec3::new(0.0, 1.0, 1.0));
        let upright = line(Vec3::new(0.5, 1.0, 0.5), Vec3::Z);
        let pair = [(aslant, (0.0, 3.0)), (upright, (-1.0, 1.0))];
        assert!(crossed(&turn(2.0), &pair, 4.0));
        assert!(!crossed(&turn(1.5), &pair, 4.0));
    }

    #[test]
    fn a_slide_crosses_where_two_lines_at_different_heights_are_drawn_across_each_other_within_the_span() {
        // Two lines, one at height 0 and one at 1, that cross in the drawing at (1, 1): slid along z, the
        // sheets hold the point (1, 1, z) for z from 0 to the span, from both, if the span is more than the
        // heights' difference (1) and the crossing is not at either curve's end.
        let a = line(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 0.0));
        let b = line(Vec3::new(0.0, 2.0, 1.0), Vec3::new(1.0, -1.0, 0.0));
        let pair = [(a, (-1.0, 3.0)), (b, (-1.0, 3.0))];
        assert!(crossed(&Steady::Slide { by: Vec3::new(0.0, 0.0, 2.0) }, &pair, 4.0));
        assert!(!crossed(&Steady::Slide { by: Vec3::new(0.0, 0.0, 0.5) }, &pair, 4.0));
        // At one height the curves meet at one point of both: no crossing.
        let c = line(Vec3::new(0.0, 2.0, 0.0), Vec3::new(1.0, -1.0, 0.0));
        let a = line(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 0.0));
        assert!(!crossed(&Steady::Slide { by: Vec3::new(0.0, 0.0, 2.0) }, &[(a, (-1.0, 3.0)), (c, (-1.0, 3.0))], 4.0));
    }
}
