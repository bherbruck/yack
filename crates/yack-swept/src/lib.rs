// yack: everything a solid passes through as it slides, turns or screws: yack's own swept rungs (M4.1).
//! What a solid passes through as it moves: yack's own rungs for `Solid::swept`, behind cadrs's
//! bridged one until they answer at least as well (lead's ruling A on M4 step 1).
//!
//! Each way of building the swept solid is a private strategy (PLAN §3.5, rule 7). It answers, or
//! declines with why (an [`Error::Unsupported`]); an [`Error::InvalidInput`] ends the ladder. The
//! first strategy that answers wins, and its solid goes through [`finish`]: a solid the checker
//! finds any issue in is a decline, never an answer (rule 8). A strategy declines wherever it is
//! unsure.

mod along;
mod by_faces;
mod envelope;
pub mod legs;
mod together;

use yack_base::kernel::{Error, Result};
use yack_math::kernel::{Point3, Vec3};
use yack_topo::Brep;

/// How far a screw rises along its axis as it turns.
#[derive(Clone, Debug, PartialEq)]
pub enum Rise {
    /// This much along the axis each whole turn.
    PerTurn(f64),
    /// This much along the axis each radian.
    PerRadian(f64),
    /// The rise at the turn `t` (radians) as the polynomial `c[0] + c[1]·t + …`.
    Polynomial(Vec<f64>),
}

/// One rigid motion of a solid, from where it is given.
#[derive(Clone, Debug, PartialEq)]
pub enum Motion {
    /// A straight slide by `by`.
    Slide { by: Vec3 },
    /// A turn about the line through `axis_point` along `axis` from the angle `from` to `to`
    /// (radians, counter-clockwise looking down `axis`); the solid is as given at angle 0.
    Turn { axis_point: Point3, axis: Vec3, from: f64, to: f64 },
    /// A turn as [`Motion::Turn`] that rises along the axis by `rise` as it turns.
    Screw { axis_point: Point3, axis: Vec3, from: f64, to: f64, rise: Rise },
    /// Carried along `path` over its parameters `range`, the solid given where it is at
    /// `range.0`, its frame following `law`.
    Along { path: yack_geom::Curve, range: (f64, f64), law: Law },
    /// These motions all at once over one parameter: each leg is at its own fraction of itself, applied in order at every
    /// instant (the first places the solid, the next carries it on), about the axes as given. Slides and turns only.
    Together(Vec<Motion>),
}

/// How a solid's frame turns as it is carried along a path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Law {
    /// No twist about the tangent.
    RotationMinimising,
    /// The frame keeps its orientation: the solid only translates.
    Fixed,
}

/// A way of building the swept solid: its name, and its run, which answers or declines.
struct Strategy {
    name: &'static str,
    run: fn(&Brep, &Motion, &str) -> Result<Brep>,
}

/// The strategies in the order they are tried (doc/donors.md orders them once there are two).
const STRATEGIES: &[Strategy] = &[
    Strategy { name: "by-faces", run: by_faces::swept },
    Strategy { name: "envelope", run: envelope_slides },
];

/// The envelope strategy (M4, w-h5/w-h6) for slides only: its turns and screws wait for their own routed oracles
/// (a slide of an ellipsoid is the first, `crates/yack/tests/swept_envelope.rs`), the rest decline.
fn envelope_slides(body: &Brep, motion: &Motion, feature: &str) -> Result<Brep> {
    match motion {
        Motion::Slide { by } => {
            envelope::sweep::solid(body, &envelope::motion::Motion::Slide(*by), feature)
        }
        Motion::Along { path, range, law } => along::swept(body, path, *range, *law, feature),
        Motion::Together(legs) => together::swept(body, legs, feature),
        _ => Err(Error::Unsupported("the envelope strategy answers slides only so far".into())),
    }
}

/// Everything `body` passes through as it moves by `motion`: the first strategy's answer that
/// passes the checker. Faces carried over from `body` keep their names; faces it makes are named
/// under `feature`: `end` where a face of `body` ends up, `side` what an edge sweeps (and `start`,
/// a face's sweep where it starts, should one survive the union). Declines (an [`Error::Unsupported`] naming each strategy's reason) where no
/// strategy answers; an [`Error::InvalidInput`] from a strategy is final.
pub fn swept(body: &Brep, motion: &Motion, feature: &str) -> Result<Brep> {
    let mut why = Vec::new();
    for s in STRATEGIES {
        match (s.run)(body, motion, feature).and_then(finish) {
            Ok(b) => return Ok(b),
            Err(e @ Error::InvalidInput(_)) => return Err(e),
            Err(e) => why.push(format!("{}: {e}", s.name)),
        }
    }
    Err(Error::Unsupported(format!("no swept strategy answers: {}", why.join("; "))))
}

/// `b`, where the checker finds no issue in it; else a decline listing the issues.
pub(crate) fn finish(b: Brep) -> Result<Brep> {
    let issues = yack_check::check(&b);
    if issues.is_empty() {
        Ok(b)
    } else {
        Err(Error::InvalidResult(issues.into_iter().map(|i| i.to_string()).collect()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use yack_math::kernel::Frame;

    fn cube() -> Brep {
        yack_build::primitive::block(&Frame::WORLD, Vec3::new(10.0, 10.0, 10.0), "box").unwrap()
    }

    #[test]
    fn a_box_slid_along_an_edge_is_a_longer_box() {
        let s = swept(&cube(), &Motion::Slide { by: Vec3::new(5.0, 0.0, 0.0) }, "f").unwrap();
        assert!((yack_measure::volume(&s) - 1500.0).abs() < 1e-9, "{}", yack_measure::volume(&s));
    }

    #[test]
    fn a_box_slid_aslant_covers_its_shadow_along_the_slide() {
        // A box slid by (3, 4, 0): itself, and the prisms its two leading faces sweep, 300 + 400.
        let s = swept(&cube(), &Motion::Slide { by: Vec3::new(3.0, 4.0, 0.0) }, "f").unwrap();
        assert!((yack_measure::volume(&s) - 1700.0).abs() < 1e-9, "{}", yack_measure::volume(&s));
        let s = swept(&cube(), &Motion::Slide { by: Vec3::new(1.0, 2.0, 3.0) }, "f").unwrap();
        assert!((yack_measure::volume(&s) - 1600.0).abs() < 1e-9, "{}", yack_measure::volume(&s));
    }

    fn near(got: f64, want: f64) {
        assert!((got - want).abs() <= 1e-6 * want, "{got} against {want}");
    }

    #[test]
    fn a_cylinder_slid_aslant_covers_its_shadow_along_the_slide() {
        // r 2, 10 tall, slid by (3, 0, 4): its volume and 5 times its shadow across the slide, the
        // disc's (cos 0.8) and the side's (2r·h·sin 0.6).
        let c = yack_build::primitive::cylinder(&Frame::WORLD, 2.0, 10.0, "c").unwrap();
        let s = swept(&c, &Motion::Slide { by: Vec3::new(3.0, 0.0, 4.0) }, "f").unwrap();
        let pi = std::f64::consts::PI;
        near(yack_measure::volume(&s), pi * 40.0 + 5.0 * (pi * 4.0 * 0.8 + 40.0 * 0.6));
    }

    #[test]
    fn a_ball_slid_is_a_capsule() {
        let ball = yack_build::primitive::sphere(&Frame::WORLD, 2.0, "ball").unwrap();
        let s = swept(&ball, &Motion::Slide { by: Vec3::new(0.0, 0.0, 5.0) }, "f").unwrap();
        let pi = std::f64::consts::PI;
        near(yack_measure::volume(&s), pi * 32.0 / 3.0 + pi * 4.0 * 5.0);
    }

    #[test]
    fn a_cylinder_slid_square_to_its_axis_is_a_stadium_prism() {
        // r 2, 10 tall, slid 5 across: its volume and 5 times its 4 × 10 shadow.
        let c = yack_build::primitive::cylinder(&Frame::WORLD, 2.0, 10.0, "c").unwrap();
        let s = swept(&c, &Motion::Slide { by: Vec3::new(5.0, 0.0, 0.0) }, "f").unwrap();
        near(yack_measure::volume(&s), std::f64::consts::PI * 40.0 + 200.0);
    }

    #[test]
    fn the_end_mill_slid_across_a_block_answers_and_never_refuses_its_input() {
        // brep-bench swept/end-mill-slid-across-block's tool: r 2, 8 tall at (-5, 0, 7), slid 30
        // along x. A malformed piece once came back as InvalidInput, a final refusal; any failure
        // of the pieces is a decline, and this one answers: πr²h + 30·(2r·h).
        let frame = Frame::new(Point3::new(-5.0, 0.0, 7.0), Vec3::Z, Vec3::X).unwrap();
        let c = yack_build::primitive::cylinder(&frame, 2.0, 8.0, "c").unwrap();
        let s = swept(&c, &Motion::Slide { by: Vec3::new(30.0, 0.0, 0.0) }, "f");
        assert!(!matches!(s, Err(Error::InvalidInput(_))), "{s:?}");
        near(yack_measure::volume(&s.unwrap()), std::f64::consts::PI * 32.0 + 960.0);
    }

    #[test]
    fn cones_slid_cover_their_shadows_along_the_slide() {
        let pi = std::f64::consts::PI;
        // A point up (r 2, 6 tall) slid 5 across: its volume and 5 times its triangle shadow.
        let point = yack_build::primitive::cone(&Frame::WORLD, 2.0, 0.0, 6.0, "p").unwrap();
        let s = swept(&point, &Motion::Slide { by: Vec3::new(5.0, 0.0, 0.0) }, "f").unwrap();
        near(yack_measure::volume(&s), pi * 4.0 * 2.0 + 5.0 * 12.0);
        // A frustum (r 3 to 1, 4 tall) slid 5 across: its shadow is a trapezoid, 16.
        let frustum = yack_build::primitive::cone(&Frame::WORLD, 3.0, 1.0, 4.0, "q").unwrap();
        let s = swept(&frustum, &Motion::Slide { by: Vec3::new(0.0, 5.0, 0.0) }, "f").unwrap();
        near(yack_measure::volume(&s), pi * 4.0 * (9.0 + 3.0 + 1.0) / 3.0 + 5.0 * 16.0);
        // The point slid down its axis: itself and the cylinder its base sweeps.
        let s = swept(&point, &Motion::Slide { by: Vec3::new(0.0, 0.0, -5.0) }, "f").unwrap();
        near(yack_measure::volume(&s), pi * 4.0 * 2.0 + pi * 4.0 * 5.0);
    }

    #[test]
    fn a_ring_slid_along_its_axis_covers_its_annulus() {
        // R 5, r 1, slid 3 up its axis: 2π²Rr² and 3 times the annulus 4πRr.
        let ring = yack_build::primitive::torus(&Frame::WORLD, 5.0, 1.0, "ring").unwrap();
        let s = swept(&ring, &Motion::Slide { by: Vec3::new(0.0, 0.0, 3.0) }, "f").unwrap();
        let pi = std::f64::consts::PI;
        near(yack_measure::volume(&s), 10.0 * pi * pi + 3.0 * 20.0 * pi);
    }

    #[test]
    fn a_ring_slid_flat_past_its_hole() {
        // R 5, r 1, slid 12 along x, past the widest gap (2R) in its hole: each line along x
        // through its shadow is covered from the ring's first point to 12 past its last, so the
        // volume is 12 × the shadow (4Rr + πr²) and the spans' integral, ∫ π(R + √(r² − z²))² dz
        // = π(2rR² + πRr² + 4r³/3).
        let ring = yack_build::primitive::torus(&Frame::WORLD, 5.0, 1.0, "ring").unwrap();
        let s = swept(&ring, &Motion::Slide { by: Vec3::new(12.0, 0.0, 0.0) }, "f").unwrap();
        let pi = std::f64::consts::PI;
        near(yack_measure::volume(&s), 12.0 * (20.0 + pi) + pi * (50.0 + 5.0 * pi + 4.0 / 3.0));
    }

    #[test]
    fn a_ring_slid_flat_short_of_its_hole() {
        // brep-bench swept/ring-slid-flat-short-of-its-hole: R 6, r 2, slid 6 along x, short of
        // the hole's widest gap, so lines through the hole keep a gap. No closed form: the value
        // is a converged independent integral of each line's covered length over the shadow
        // (nested Gauss–Legendre with the square-root ends smoothed; its control, the ring slid
        // past its hole, matches that case's closed form to 7e-16).
        let ring = yack_build::primitive::torus(&Frame::WORLD, 6.0, 2.0, "ring").unwrap();
        let s = swept(&ring, &Motion::Slide { by: Vec3::new(6.0, 0.0, 0.0) }, "f").unwrap();
        let got = yack_measure::volume(&s);
        let want = 1031.8762370261993;
        assert!((got - want).abs() <= 1e-9 * want, "{got} against {want}");
    }

    /// A ring (torus R 5, r 1) slid by (3, 0, 4), 5 long: by-faces declines it and the envelope answers. Its volume is its own
    /// (2 pi^2 R r^2) and the slide times its shadow on a plane square to the slide. The shadow is what a disc of radius r
    /// covers going round the projection of the core circle, an ellipse of semi-axes R and R * 0.8 (the core lies in the
    /// plane z = 0 and the slide's z part is 4/5); a ribbon of width 2r about a closed curve of length P, whose own
    /// curvature radius b^2/a = 3.2 is over r so the ribbon does not fold: its area is 2 r P. P is quadratured here.
    #[test]
    fn a_ring_slid_aslant_sweeps_its_volume_and_its_shadow_times_the_slide() {
        let ring = yack_build::primitive::torus(&Frame::WORLD, 5.0, 1.0, "ring").unwrap();
        let s = swept(&ring, &Motion::Slide { by: Vec3::new(3.0, 0.0, 4.0) }, "f").unwrap();
        let (a, b) = (5.0_f64, 4.0_f64);
        let n = 20000;
        let h = std::f64::consts::TAU / n as f64;
        let perimeter: f64 = (0..n)
            .map(|k| {
                let t = (k as f64 + 0.5) * h;
                h * (a * a * t.sin() * t.sin() + b * b * t.cos() * t.cos()).sqrt()
            })
            .sum();
        let want = 2.0 * std::f64::consts::PI.powi(2) * 5.0 + 5.0 * 2.0 * perimeter;
        near(yack_measure::volume(&s), want);
    }

    #[test]
    fn a_box_turned_a_quarter_about_its_edge() {
        // The 10 mm cube [0, 10]³ a quarter turn about the z axis (its edge): its square sweeps two
        // half-squares' triangles (50 each) and a quarter of the disc through its far corner
        // (radius 10√2, 50π), 10 tall.
        let turn = Motion::Turn {
            axis_point: Point3::ZERO,
            axis: Vec3::Z,
            from: 0.0,
            to: std::f64::consts::FRAC_PI_2,
        };
        let s = swept(&cube(), &turn, "f").unwrap();
        near(yack_measure::volume(&s), 1000.0 + 500.0 * std::f64::consts::PI);
    }

    #[test]
    fn a_ball_turned_half_round_is_half_a_ring_with_round_ends() {
        // r 2 about (5, 0, 0), half a turn about z: half the torus R 5, r 2 (π²Rr²) and the ball.
        let pi = std::f64::consts::PI;
        let frame = Frame::new(Point3::new(5.0, 0.0, 0.0), Vec3::Z, Vec3::X).unwrap();
        let ball = yack_build::primitive::sphere(&frame, 2.0, "ball").unwrap();
        let want = 20.0 * pi * pi + 32.0 * pi / 3.0;
        let half = Motion::Turn { axis_point: Point3::ZERO, axis: Vec3::Z, from: 0.0, to: pi };
        near(yack_measure::volume(&swept(&ball, &half, "f").unwrap()), want);
        // The same half turn from −90° to 90°, given backwards.
        let back =
            Motion::Turn { axis_point: Point3::ZERO, axis: Vec3::Z, from: pi / 2.0, to: -pi / 2.0 };
        near(yack_measure::volume(&swept(&ball, &back, "f").unwrap()), want);
    }

    #[test]
    fn whole_turns_are_solids_of_revolution() {
        let pi = std::f64::consts::PI;
        // The cube [0, 10]³ about its edge, the z axis: the cylinder through its far corner.
        let whole =
            Motion::Turn { axis_point: Point3::ZERO, axis: Vec3::Z, from: 0.0, to: 2.0 * pi };
        near(yack_measure::volume(&swept(&cube(), &whole, "f").unwrap()), 2000.0 * pi);
        // More than a whole turn covers the same.
        let more = Motion::Turn { axis_point: Point3::ZERO, axis: Vec3::Z, from: -1.0, to: 7.0 };
        near(yack_measure::volume(&swept(&cube(), &more, "f").unwrap()), 2000.0 * pi);
        // A ball r 2 about (5, 0, 0), all the way round z: the torus R 5, r 2.
        let frame = Frame::new(Point3::new(5.0, 0.0, 0.0), Vec3::Z, Vec3::X).unwrap();
        let ball = yack_build::primitive::sphere(&frame, 2.0, "ball").unwrap();
        near(yack_measure::volume(&swept(&ball, &whole, "f").unwrap()), 40.0 * pi * pi);
    }

    #[test]
    fn a_convex_solids_leading_faces_sweep_one_prism() {
        // A 10 × 6 × 4 block slid by (8, 5, 3): convex, so its three leading faces sweep one
        // prism together; the volume is its own and each leading face's area times the slide's
        // part along its normal: 240 + 24·8 + 40·5 + 60·3.
        let b =
            yack_build::primitive::block(&Frame::WORLD, Vec3::new(10.0, 6.0, 4.0), "b").unwrap();
        let s = swept(&b, &Motion::Slide { by: Vec3::new(8.0, 5.0, 3.0) }, "f").unwrap();
        near(yack_measure::volume(&s), 240.0 + 24.0 * 8.0 + 40.0 * 5.0 + 60.0 * 3.0);
    }

    #[test]
    fn a_rod_screwed_along_its_own_axis_is_a_longer_rod() {
        // r 2, 3 tall about z, half a turn rising 1 a radian: it turns within itself and rises π.
        let pi = std::f64::consts::PI;
        let rod = yack_build::primitive::cylinder(&Frame::WORLD, 2.0, 3.0, "rod").unwrap();
        let screw = Motion::Screw {
            axis_point: Point3::ZERO,
            axis: Vec3::Z,
            from: 0.0,
            to: pi,
            rise: Rise::PerRadian(1.0),
        };
        near(yack_measure::volume(&swept(&rod, &screw, "f").unwrap()), pi * 4.0 * (3.0 + pi));
    }

    #[test]
    fn a_ball_screwed_is_a_tube_round_its_helix_with_round_ends() {
        // r 1 about (5, 0, 0), half a turn about z rising 1 a radian (one turn's rise 2π): the
        // tube of radius 1 round the helix of its centre, πr² times the helix's length
        // π·√(5² + 1²) (Pappus; the helix bends no tighter than 26/5 > 1), and the ball.
        let pi = std::f64::consts::PI;
        let frame = Frame::new(Point3::new(5.0, 0.0, 0.0), Vec3::Z, Vec3::X).unwrap();
        let ball = yack_build::primitive::sphere(&frame, 1.0, "ball").unwrap();
        let screw = Motion::Screw {
            axis_point: Point3::ZERO,
            axis: Vec3::Z,
            from: 0.0,
            to: pi,
            rise: Rise::PerTurn(2.0 * pi),
        };
        let want = pi * pi * 26f64.sqrt() + 4.0 * pi / 3.0;
        near(yack_measure::volume(&swept(&ball, &screw, "f").unwrap()), want);
    }

    #[test]
    fn a_tetrahedron_screwed_one_and_a_half_turns() {
        // The regular tetrahedron with corners (4, 0, 0) − (±1, ±1, ±1) (an even number of minus
        // signs), screwed 540° about z at 5 a turn. The velocity z × p + (5/2π)·z has no
        // divergence, so the sweep is V_T + θ·½∮|v·n| dA where no point is entered twice (2 tall
        // against a pitch of 5): 8/3 + 3π·½∮|v·n| dA, |v·n| affine on each face, integrated exactly.
        let corner = Frame::new(Point3::new(3.0, -1.0, -1.0), Vec3::Z, Vec3::X).unwrap();
        let mut tet = yack_build::primitive::block(&corner, Vec3::new(2.0, 2.0, 2.0), "t").unwrap();
        for [a, b, c] in [[-1.0, -1.0, -1.0], [-1.0, 1.0, 1.0], [1.0, -1.0, 1.0], [1.0, 1.0, -1.0]]
        {
            let at = Point3::new(4.0 + a / 3.0, b / 3.0, c / 3.0);
            tet = yack_boolean::split(&tet, at, Vec3::new(a, b, c)).unwrap().1;
        }
        let screw = Motion::Screw {
            axis_point: Point3::ZERO,
            axis: Vec3::Z,
            from: 0.0,
            to: 3.0 * std::f64::consts::PI,
            rise: Rise::PerTurn(5.0),
        };
        let got = yack_measure::volume(&swept(&tet, &screw, "f").unwrap());
        let want = 153.46311403897673;
        assert!((got - want).abs() <= 1e-9 * want, "{got} against {want}");
    }

    #[test]
    fn a_ring_beside_the_axis_turned_whole() {
        // brep-bench swept/ring-lying-flat-turned-whole's ring: R 3, r 1, about (8, 0, 0), z up,
        // all the way round z. At height z (|z| ≤ 1) the ring reaches from 5 − s to 11 + s from
        // the axis (s = √(1 − z²)), every distance between: π∫((11 + s)² − (5 − s)²) dz
        // = π∫(96 + 32 s) dz = π(192 + 16π).
        let frame = Frame::new(Point3::new(8.0, 0.0, 0.0), Vec3::Z, Vec3::X).unwrap();
        let ring = yack_build::primitive::torus(&frame, 3.0, 1.0, "ring").unwrap();
        let pi = std::f64::consts::PI;
        let whole =
            Motion::Turn { axis_point: Point3::ZERO, axis: Vec3::Z, from: 0.0, to: 2.0 * pi };
        near(yack_measure::volume(&swept(&ring, &whole, "f").unwrap()), pi * (192.0 + 16.0 * pi));
    }

    #[test]
    fn a_box_round_the_axis_turned_whole_keeps_itself_in_the_union() {
        // [−5, 5] × [−2, 2] × [0, 4] all the way round z: it holds whole circles about the axis
        // (radius under 2), so it is no wedge and stays in the union; the sweep is the cylinder
        // through its far corners, radius √29, 4 tall: 116π.
        let corner = Frame::new(Point3::new(-5.0, -2.0, 0.0), Vec3::Z, Vec3::X).unwrap();
        let b = yack_build::primitive::block(&corner, Vec3::new(10.0, 4.0, 4.0), "b").unwrap();
        let pi = std::f64::consts::PI;
        let whole =
            Motion::Turn { axis_point: Point3::ZERO, axis: Vec3::Z, from: 0.0, to: 2.0 * pi };
        near(yack_measure::volume(&swept(&b, &whole, "f").unwrap()), 116.0 * pi);
    }

    /// The names of `b`'s plane faces whose outward normal is `n` and that lie at `offset`
    /// along it.
    fn named_at(b: &Brep, n: Vec3, offset: f64) -> Vec<yack_topo::FaceName> {
        b.face_ids()
            .filter(|&f| match &b.face(f).surface {
                yack_geom::Surface::Plane(p) => {
                    let out = if b.face(f).reversed { -p.frame.z } else { p.frame.z };
                    out.dot(n) > 1.0 - 1e-9 && (p.frame.origin.dot(n) - offset).abs() < 1e-9
                }
                _ => false,
            })
            .flat_map(|f| b.face(f).names.iter().cloned())
            .collect()
    }

    /// A face's names, by the face of `b` on that plane.
    fn names_of(b: &Brep, n: Vec3, offset: f64) -> std::collections::BTreeSet<yack_topo::FaceName> {
        named_at(b, n, offset).into_iter().collect()
    }

    #[test]
    fn every_face_of_a_screwed_tetrahedron_is_named() {
        // The facade's History (crates/yack/tests/history.rs) needs every face named: the box's
        // own names, or the sweep's. Its contact splits make faces of the cutting tool's; those
        // are new, so the sweep names them.
        let corner = Frame::new(Point3::new(3.0, -1.0, -1.0), Vec3::Z, Vec3::X).unwrap();
        let mut tet = yack_build::primitive::block(&corner, Vec3::new(2.0, 2.0, 2.0), "t").unwrap();
        for [a, b, c] in [[-1.0, -1.0, -1.0], [-1.0, 1.0, 1.0], [1.0, -1.0, 1.0], [1.0, 1.0, -1.0]]
        {
            let at = Point3::new(4.0 + a / 3.0, b / 3.0, c / 3.0);
            tet = yack_boolean::split(&tet, at, Vec3::new(a, b, c)).unwrap().1;
        }
        let own: std::collections::BTreeSet<_> =
            tet.face_ids().flat_map(|f| tet.face(f).names.iter().cloned()).collect();
        let screw = Motion::Screw {
            axis_point: Point3::ZERO,
            axis: Vec3::Z,
            from: 0.0,
            to: std::f64::consts::PI,
            rise: Rise::PerTurn(5.0),
        };
        let s = swept(&tet, &screw, "f").unwrap();
        // The facade traces a face to the solid's face by its names, so a name the solid gives
        // several faces (all four of the tetrahedron's come from one split, `half`) traces to
        // none: a moved face must not keep such names, but the sweep's.
        let mut count = std::collections::BTreeMap::new();
        for f in tet.face_ids() {
            for n in &tet.face(f).names {
                *count.entry(n.clone()).or_insert(0) += 1;
            }
        }
        let unmoved = |f| tet.face_ids().any(|g| tet.face(g).surface == s.face(f).surface);
        for f in s.face_ids() {
            let names = &s.face(f).names;
            assert!(
                names.iter().any(|n| own.contains(n) || n.feature == "f"),
                "face {f:?} named {names:?}"
            );
            let shared = names.iter().any(|n| count.get(n).is_some_and(|&k| k > 1));
            assert!(unmoved(f) || !shared, "moved face {f:?} keeps the shared {names:?}");
        }
    }

    #[test]
    fn a_rod_beside_the_axis_turned_whole_is_an_annular_ring() {
        // The borer of brep-bench cnc/pocket-with-an-island, simply: a rod r 3, 5 tall, its axis
        // 6 from z, all the way round z: the annulus 3 ≤ ρ ≤ 9, 5 tall, π(81 − 9)·5 = 360π. Each
        // rail its two faces (a wall and an annulus) run opposite ways.
        let frame = Frame::new(Point3::new(6.0, 0.0, 0.0), Vec3::Z, Vec3::X).unwrap();
        let rod = yack_build::primitive::cylinder(&frame, 3.0, 5.0, "rod").unwrap();
        let pi = std::f64::consts::PI;
        let whole =
            Motion::Turn { axis_point: Point3::ZERO, axis: Vec3::Z, from: 0.0, to: 2.0 * pi };
        near(yack_measure::volume(&swept(&rod, &whole, "f").unwrap()), 360.0 * pi);
    }

    /// The sweep of the frustum r 1 to 0.5, 1 tall, about (6, 0, 0) along z, half a turn about z
    /// rising 4 a turn (c = 2/π a radian). Convex, and no point is entered twice (1 tall against a
    /// pitch of 4; one arc of each circle about z meets it), so it is V + θ·½∮|v·n| dA,
    /// v = z × p + c z. On the side v·n dA is (6 sin u + c/2) ρ dh du (the slant cancels): ∫ρ dh
    /// = 3/4 times ∫|6 sin u + c/2| du = 24 cos φ + 2c φ (sin φ = c/12); the ends give c·(π + π/4).
    fn screwed_frustum() -> (Brep, Motion, f64) {
        let frame = Frame::new(Point3::new(6.0, 0.0, 0.0), Vec3::Z, Vec3::X).unwrap();
        let frustum = yack_build::primitive::cone(&frame, 1.0, 0.5, 1.0, "f").unwrap();
        let pi = std::f64::consts::PI;
        let c = 2.0 / pi;
        let phi = (c / 12.0).asin();
        let flux = 0.75 * (24.0 * phi.cos() + 2.0 * c * phi) + 1.25 * pi * c;
        let screw = Motion::Screw {
            axis_point: Point3::ZERO,
            axis: Vec3::Z,
            from: 0.0,
            to: pi,
            rise: Rise::PerTurn(4.0),
        };
        (frustum, screw, 1.75 * pi / 3.0 + pi / 2.0 * flux)
    }

    #[test]
    #[ignore = "yack-boolean's face split fails on the union (a region's boundary does not close: the G5 class); the stand and the prisms build"]
    fn a_frustum_beside_the_axis_screwed_half_a_turn() {
        let (frustum, screw, want) = screwed_frustum();
        near(yack_measure::volume(&swept(&frustum, &screw, "f").unwrap()), want);
    }

    #[test]
    fn a_frustum_beside_the_axis_screwed_answers_right_or_declines() {
        // As it stands: the closed form, or a decline (never a wrong answer, never InvalidInput).
        let (frustum, screw, want) = screwed_frustum();
        match swept(&frustum, &screw, "f") {
            Ok(s) => near(yack_measure::volume(&s), want),
            Err(e) => assert!(matches!(e, Error::Unsupported(_)), "{e:?}"),
        }
    }

    #[test]
    fn a_ball_screwed_six_turns_is_a_tube_round_its_helix() {
        // brep-bench swept/ball-thread-groove's tool: r 1 about (5, 0, −2), 2160° about z at 4 a
        // turn (c = 2/π): the tube round its centre's helix, πr² times its length 12π·√(25 + c²)
        // (Pappus: the helix bends no tighter than (25 + c²)/5 > 1, and a turn's rise 4 > 2r), and
        // the ball.
        let pi = std::f64::consts::PI;
        let frame = Frame::new(Point3::new(5.0, 0.0, -2.0), Vec3::Z, Vec3::X).unwrap();
        let ball = yack_build::primitive::sphere(&frame, 1.0, "ball").unwrap();
        let screw = Motion::Screw {
            axis_point: Point3::ZERO,
            axis: Vec3::Z,
            from: 0.0,
            to: 12.0 * pi,
            rise: Rise::PerTurn(4.0),
        };
        let c = 2.0 / pi;
        let want = pi * 12.0 * pi * (25.0 + c * c).sqrt() + 4.0 * pi / 3.0;
        near(yack_measure::volume(&swept(&ball, &screw, "f").unwrap()), want);
    }

    /// brep-bench swept/rod-spun-about-a-line-through-it: the rod r 0.5 along x from −3 to 5,
    /// 120° about z, and its exact-model volume (scratchpad/w-h4/rodspun.py: at height z the
    /// section x ∈ [−3, 5], |y| ≤ √(0.25 − z²); each circle about z meets it in arcs, and the
    /// turn covers each arc shifted by [0, 120°]): 41.68570629260758, which cadrs matches.
    fn spun_rod() -> (Brep, Motion, f64) {
        let frame = Frame::new(Point3::new(-3.0, 0.0, 0.0), Vec3::X, Vec3::Y).unwrap();
        let rod = yack_build::primitive::cylinder(&frame, 0.5, 8.0, "rod").unwrap();
        let turn = Motion::Turn {
            axis_point: Point3::ZERO,
            axis: Vec3::Z,
            from: 0.0,
            to: 2.0 * std::f64::consts::PI / 3.0,
        };
        (rod, turn, 41.68570629260758)
    }

    #[test]
    #[ignore = "the rod's end circles lie in no plane of the axis: their sides need an exact rational revolution, not built yet"]
    fn a_rod_through_the_axis_spun_a_third_of_a_turn() {
        let (rod, turn, want) = spun_rod();
        near(yack_measure::volume(&swept(&rod, &turn, "f").unwrap()), want);
    }

    #[test]
    fn a_rod_through_the_axis_spun_answers_right_or_declines() {
        let (rod, turn, want) = spun_rod();
        match swept(&rod, &turn, "f") {
            Ok(s) => near(yack_measure::volume(&s), want),
            Err(e) => assert!(matches!(e, Error::Unsupported(_)), "{e:?}"),
        }
    }

    #[test]
    fn moved_faces_keep_their_names_and_swept_sides_are_new() {
        // The public contract (crates/yack/tests/held.rs): a 4 mm box slid by (3, 2, 0) keeps
        // its face names on its moved faces (the far x = 7 wall is its x_max); the sides its
        // edges sweep are new (the feature's `side`), with none of the box's names.
        let corner = Frame::WORLD;
        let b = yack_build::primitive::block(&corner, Vec3::new(4.0, 4.0, 4.0), "box").unwrap();
        let x_max = names_of(&b, Vec3::X, 4.0);
        let y_max = names_of(&b, Vec3::Y, 4.0);
        let x_min = names_of(&b, -Vec3::X, 0.0);
        assert!(!x_max.is_empty() && !y_max.is_empty() && !x_min.is_empty());
        let has =
            |s: &Brep, n: Vec3, at: f64, want: &std::collections::BTreeSet<yack_topo::FaceName>| {
                let got = names_of(s, n, at);
                assert!(want.is_subset(&got), "{want:?} not in {got:?} at {at} along {n:?}");
            };
        let s = swept(&b, &Motion::Slide { by: Vec3::new(3.0, 2.0, 0.0) }, "f").unwrap();
        has(&s, Vec3::X, 7.0, &x_max);
        has(&s, Vec3::Y, 6.0, &y_max);
        has(&s, -Vec3::X, 0.0, &x_min);
        // the side the edge (4, 0) swept to (7, 2): its outward normal (2, −3, 0)/√13
        let n = Vec3::new(2.0, -3.0, 0.0).unit().unwrap();
        let side = names_of(&s, n, Vec3::new(4.0, 0.0, 0.0).dot(n));
        assert!(!side.is_empty() && side.iter().all(|f| f.feature == "f"), "{side:?}");
        // a slide then a slide: the far x = 7 wall is still x_max
        let legs = [
            Motion::Slide { by: Vec3::new(3.0, 0.0, 0.0) },
            Motion::Slide { by: Vec3::new(0.0, 2.0, 0.0) },
        ];
        let l = crate::legs::swept_legs(&b, &legs, "f").unwrap();
        has(&l, Vec3::X, 7.0, &x_max);
        // a quarter turn about z (the box's edge): y_max ends on the plane x = −4, facing −x, the
        // outer wall of the last quarter
        let quarter = std::f64::consts::FRAC_PI_2;
        let turn = Motion::Turn { axis_point: Point3::ZERO, axis: Vec3::Z, from: 0.0, to: quarter };
        has(&swept(&b, &turn, "f").unwrap(), -Vec3::X, 4.0, &y_max);
        // a rod (r 2, 3 tall about z) screwed half a turn along its own axis rising 1 a radian:
        // its top ends at z = 3 + π and keeps its name
        let rod = yack_build::primitive::cylinder(&Frame::WORLD, 2.0, 3.0, "rod").unwrap();
        let top = names_of(&rod, Vec3::Z, 3.0);
        assert!(!top.is_empty());
        let pi = std::f64::consts::PI;
        let screw = Motion::Screw {
            axis_point: Point3::ZERO,
            axis: Vec3::Z,
            from: 0.0,
            to: pi,
            rise: Rise::PerRadian(1.0),
        };
        has(&swept(&rod, &screw, "f").unwrap(), Vec3::Z, 3.0 + pi, &top);
    }

    #[test]
    fn what_is_not_built_yet_declines() {
        let growing = Motion::Screw {
            axis_point: Point3::ZERO,
            axis: Vec3::Z,
            from: 0.0,
            to: 1.0,
            rise: Rise::Polynomial(vec![0.0, 1.0, 0.5]),
        };
        assert!(matches!(swept(&cube(), &growing, "f"), Err(Error::Unsupported(_))));
        let nothing = Motion::Slide { by: Vec3::ZERO };
        assert!(matches!(swept(&cube(), &nothing, "f"), Err(Error::InvalidInput(_))));
    }
}
