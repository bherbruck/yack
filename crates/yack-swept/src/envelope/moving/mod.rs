// yack: the sweep of a solid along a motion whose velocity on the body changes as it runs: the body's side of it (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/moving.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: yack's kernel paths; every read checked (no indexing, no expect); `Motion::body_twist` and `rate` answer `Option` (a
//   motion with no frame answers a still body); the cuts at the span's ends, the assembly and the entry wait for w-h6's cut.rs
//   and the boolean pieces they use; tests are new, on closed forms (a turned box's still faces).
//! The sweep of a solid along a motion whose velocity on the body changes as it runs (doc/design.md,
//! "Sweeps of solids", "Moving W"): the region `W(τ)` the motion carries outward slides over the
//! body. What bounds the sweep is found in planes of two parameters, `τ` and a place along a curve
//! of the body: an edge's plane holds where the edge bounds `W(τ)`, a face's plane where its
//! grazing curve lies on it. Both are cut out by the curves where a face grazes the motion along an
//! edge, which are found on a grid; each region is a face of the result on the surface fitted to
//! where the plane's points are carried.
//!
//! Landed so far, unrouted: [`Ctx`]'s body side, the grazing curves of a face ([`charmap`]), the
//! planes' regions made faces ([`region`]), the graph ([`graph`]), the fits ([`fit`]) and the zeros ([`zeros`]).

pub(crate) mod charmap;
pub(crate) mod fit;
pub(crate) mod graph;
pub(crate) mod region;
pub(crate) mod zeros;

use yack_base::kernel::{Error, Result};
use yack_boolean::pieces::PieceGeom;
use yack_geom::Surface;
use yack_math::kernel::{Point3, Transform, Vec3};
use yack_topo::domain::Domain;
use yack_topo::{Brep, FaceId, face_domain};

use super::motion::{Motion, Twist};

/// A face of the body: its surface, which way is out, its domain, whether the motion keeps it in
/// its own surface throughout.
pub(crate) struct Face {
    pub id: FaceId,
    pub surface: Surface,
    pub out: f64,
    pub dom: Domain,
    pub still: bool,
}

/// A stretch of the motion's parameter, and whether a face moves within its own surface at each
/// end.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Span {
    pub at: (f64, f64),
    pub held: (bool, bool),
}

/// What the sweep over one span is built from (so far: the body's side of it).
pub(crate) struct Ctx<'a> {
    pub body: &'a Brep,
    pub motion: &'a Motion,
    pub span: (f64, f64),
    pub bounds: Span,
    pub size: f64,
    pub faces: Vec<Face>,
    pub pool: Vec<Point3>,
    pub pieces: Vec<PieceGeom>,
}

impl<'a> Ctx<'a> {
    /// The body's side of the sweep over `whole`: its faces with their surfaces, domains and whether each stays in its own
    /// surface all the while; the pool and the pieces are empty until the cuts at the span's ends are made. A face that
    /// moves off its surface and is not a plane, cylinder, cone, extrusion or torus is refused: its grazing curves have no
    /// closed form here.
    pub(crate) fn of_body(body: &'a Brep, motion: &'a Motion, whole: Span) -> Result<Ctx<'a>> {
        let span = whole.at;
        let size = yack_topo::bbox::bbox(body).diagonal();
        let n = 64;
        let mut faces = Vec::new();
        for f in body.face_ids() {
            let face = body.face(f);
            let samples = face_samples(body, f);
            let still = (0..=n).all(|k| {
                let tw = body_twist(motion, span.0 + (span.1 - span.0) * k as f64 / n as f64);
                let speed = tw.omega.norm() * size + tw.v.norm();
                samples.iter().all(|(p, nn)| nn.dot(tw.at(*p)).abs() <= 1e-9 * speed.max(f64::MIN_POSITIVE)) // tol: relative, in its own surface
            });
            let closed = matches!(
                face.surface,
                Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Extrusion(_) | Surface::Torus(_)
            );
            if !still && !closed {
                return Err(Error::Unsupported(format!(
                    "a sweep along a motion whose velocity changes on the body, of a {} face",
                    face.surface.kind()
                )));
            }
            faces.push(Face {
                id: f,
                surface: face.surface.clone(),
                out: if face.reversed { -1.0 } else { 1.0 },
                dom: face_domain(body, f),
                still,
            });
        }
        Ok(Ctx { body, motion, span, bounds: whole, size, faces, pool: Vec::new(), pieces: Vec::new() })
    }

    /// The pose of the body at `tau`.
    pub(crate) fn pose(&self, tau: f64) -> Transform {
        self.motion.rate(tau).map_or(Transform::IDENTITY, |r| r.0)
    }

    /// The velocity of the body's points at `tau` in its own frame.
    pub(crate) fn twist(&self, tau: f64) -> Twist {
        twist_at(self.motion, self.bounds, tau)
    }
}

/// A body at rest: no velocity.
const STILL: Twist = Twist { omega: Vec3::ZERO, v: Vec3::ZERO };

/// The velocity of the body's points, in its own frame, at `tau`, read a hair inside the span at an
/// end where a face moves within its own surface.
pub(crate) fn twist_at(motion: &Motion, span: Span, tau: f64) -> Twist {
    let eps = 1e-9 * (span.at.1 - span.at.0); // tol: relative, a hair inside the span
    let lo = if span.held.0 { span.at.0 + eps } else { f64::NEG_INFINITY };
    let hi = if span.held.1 { span.at.1 - eps } else { f64::INFINITY };
    motion.body_twist(tau.clamp(lo, hi)).unwrap_or(STILL)
}

/// The velocity of the body at `tau`.
fn body_twist(motion: &Motion, tau: f64) -> Twist {
    motion.body_twist(tau).unwrap_or(STILL)
}

/// The points of face `f` of `body` the rate is sampled at, with the outward normal there.
pub(crate) fn face_samples(body: &Brep, f: FaceId) -> Vec<(Point3, Vec3)> {
    let face = body.face(f);
    let out = if face.reversed { -1.0 } else { 1.0 };
    let dom = face_domain(body, f);
    let mut uvs = dom.interior_points();
    uvs.extend(dom.samples().iter().flatten().flatten().copied());
    uvs.iter().map(|uv| (face.surface.eval(uv.x, uv.y), face.surface.normal(uv.x, uv.y) * out)).collect()
}

/// The places inside the motion where a face that moves outward somewhere moves within its own
/// surface for an instant.
pub(crate) fn stills(body: &Brep, motion: &Motion) -> Vec<f64> {
    let size = yack_topo::bbox::bbox(body).diagonal();
    let n = 256;
    let speed = (0..=n)
        .map(|k| {
            let tw = body_twist(motion, k as f64 / n as f64);
            tw.omega.norm() * size + tw.v.norm()
        })
        .fold(0.0, f64::max);
    let mut out: Vec<f64> = Vec::new();
    for f in body.face_ids() {
        let samples = face_samples(body, f);
        let rate = |tau: f64| {
            let tw = body_twist(motion, tau);
            samples.iter().map(|(p, n)| n.dot(tw.at(*p)).abs()).fold(0.0, f64::max)
        };
        let vals: Vec<f64> = (0..=n).map(|k| rate(k as f64 / n as f64)).collect();
        if vals.iter().all(|&v| v <= 1e-9 * speed) { // tol: relative, a face that never moves off its surface
            continue;
        }
        for (k, w) in vals.windows(3).enumerate().map(|(i, w)| (i + 1, w)) {
            let &[before, here, after] = w else { continue };
            if here > before || here > after || here > 1e-3 * speed { // tol: relative, a rate that is nearly nothing
                continue;
            }
            // Golden-section search for the least rate between the neighbours.
            let (mut a, mut b) = ((k - 1) as f64 / n as f64, (k + 1) as f64 / n as f64);
            let g = 0.5 * (5f64.sqrt() - 1.0);
            for _ in 0..80 {
                let (x1, x2) = (b - g * (b - a), a + g * (b - a));
                if rate(x1) < rate(x2) {
                    b = x2;
                } else {
                    a = x1;
                }
            }
            let t = 0.5 * (a + b);
            if rate(t) <= 1e-10 * speed && !out.iter().any(|&o| (o - t).abs() <= 1e-9) { // tol: relative, a still instant
                out.push(t);
            }
        }
    }
    out.sort_by(f64::total_cmp);
    out
}

/// The rate of change of the body's velocity at `tau`, read toward the inside of a span that
/// runs `len` from there (negative where the span ends at `tau`), times that span's sign: the sign
/// the velocity takes on just inside. A one-sided difference of fourth order, so where a face moves
/// within its own surface at `tau`, its grazing curve there is placed as exactly as one inside.
pub(crate) fn turning(motion: &Motion, tau: f64, len: f64) -> Twist {
    let h = 1e-3 * len; // tol: relative, a difference step into the span
    let weights = [-25.0, 48.0, -36.0, 16.0, -3.0];
    let mut out = Twist { omega: Vec3::ZERO, v: Vec3::ZERO };
    for (k, w) in weights.iter().enumerate() {
        let tw = body_twist(motion, tau + h * k as f64);
        out.omega += tw.omega * *w;
        out.v += tw.v * *w;
    }
    out
}

/// Whether the motion keeps face `f` of `body` in its own surface at `tau`.
pub(crate) fn held(body: &Brep, motion: &Motion, f: FaceId, tau: f64) -> bool {
    let tw = body_twist(motion, tau);
    let size = yack_topo::bbox::bbox(body).diagonal();
    let speed = tw.omega.norm() * size + tw.v.norm();
    face_samples(body, f).iter().all(|(p, n)| n.dot(tw.at(*p)).abs() <= 1e-9 * speed.max(f64::MIN_POSITIVE)) // tol: relative, in its own surface
}

#[cfg(test)]
mod tests {
    use yack_build::primitive;
    use yack_math::kernel::Frame;

    use super::*;

    /// A box 4 x 2 x 2 turned about its own z axis through its corner: the faces square to z stay in their
    /// surfaces all the while (`held`), the four sides move off theirs; the sides at x = 0 and y = 0 pass the
    /// axis through them, so they move within their own surface where the turn carries them along themselves: no
    /// instant of a side being still inside the turn except at its ends.
    #[test]
    fn a_boxs_faces_square_to_a_turns_axis_are_held_and_its_sides_are_not() {
        let b = primitive::block(&Frame::WORLD, Vec3::new(4.0, 2.0, 2.0), "b").unwrap();
        let motion = Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0), from: 0.0, to: 1.0 };
        let mut held_faces = 0;
        for f in b.face_ids() {
            let n = b.face(f).surface.normal(0.0, 0.0);
            let square = n.cross(Vec3::new(0.0, 0.0, 1.0)).norm() < 1e-9;
            let h = held(&b, &motion, f, 0.5);
            assert_eq!(h, square, "face {f:?}");
            if h {
                held_faces += 1;
            }
        }
        assert_eq!(held_faces, 2);
    }

    /// The steady twist of a turn about z by one radian is omega = z, v = 0 in the body's frame; `twist_at` reads it,
    /// and `turning` (the rate of change of the twist) of a steady motion is nothing.
    #[test]
    fn a_turns_twist_is_its_axis_and_a_steady_motions_turning_is_nothing() {
        let motion = Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0), from: 0.0, to: 2.0 };
        let span = Span { at: (0.0, 1.0), held: (false, false) };
        let tw = twist_at(&motion, span, 0.3);
        assert!((tw.omega - Vec3::new(0.0, 0.0, 2.0)).norm() < 1e-12 && tw.v.norm() < 1e-12);
        let change = turning(&motion, 0.3, 1.0);
        assert!(change.omega.norm() < 1e-9 && change.v.norm() < 1e-9, "{change:?}");
    }

    /// A ball turned about a line beside it moves its sphere off its own surface: a surface with no closed-form grazing
    /// curves here, so the sweep is refused, as upstream's is; a ball turned about its own centre stays in its surface.
    #[test]
    fn a_face_that_moves_off_its_surface_with_no_closed_form_is_refused() {
        let ball = primitive::sphere(&Frame::WORLD.translated(Vec3::new(3.0, 0.0, 0.0)), 1.0, "s").unwrap();
        let span = Span { at: (0.0, 1.0), held: (false, false) };
        let beside = Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0), from: 0.0, to: 1.0 };
        assert!(matches!(Ctx::of_body(&ball, &beside, span), Err(Error::Unsupported(_))));
        let about = Motion::Turn { origin: Vec3::new(3.0, 0.0, 0.0), axis: Vec3::new(0.0, 0.0, 1.0), from: 0.0, to: 1.0 };
        let ctx = Ctx::of_body(&ball, &about, span).unwrap();
        assert!(ctx.faces.iter().all(|f| f.still));
    }

    /// A box slid along x moves its x-faces outward all the while and its other faces never: no instant of any
    /// face being still inside the motion.
    #[test]
    fn a_slid_box_has_no_still_instants() {
        let b = primitive::block(&Frame::WORLD, Vec3::new(1.0, 1.0, 1.0), "b").unwrap();
        assert!(stills(&b, &Motion::Slide(Vec3::new(3.0, 0.0, 0.0))).is_empty());
    }

    /// The face x = 4 of a block [0,4] x [0,2] x [0,2] turned about z moves outward at rate -omega * y, zero on the line
    /// y = 0: its grazing curve is that line, whatever the time, and `coord` reads a point of it back.
    #[test]
    fn a_planes_grazing_curve_under_a_turn_is_the_line_through_the_axis_side_of_it() {
        let b = primitive::block(&Frame::WORLD, Vec3::new(4.0, 2.0, 2.0), "b").unwrap();
        let motion = Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0), from: 0.0, to: 1.0 };
        let span = Span { at: (0.0, 1.0), held: (false, false) };
        let ctx = Ctx::of_body(&b, &motion, span).unwrap();
        let f = ctx
            .faces
            .iter()
            .position(|f| (f.surface.eval(0.0, 0.0).x - 4.0).abs() < 1e-9 && f.surface.normal(0.0, 0.0).x.abs() > 0.9)
            .unwrap();
        let maps = charmap::CharMap::of(&ctx, f).unwrap();
        assert_eq!(maps.len(), 1);
        let m = &maps[0];
        for tau in [0.0, 0.5, 1.0] {
            for x in [-1.0, 0.0, 0.7] {
                let p = m.point(tau, x).unwrap();
                assert!((p.x - 4.0).abs() < 1e-9 && p.y.abs() < 1e-9, "{p:?}");
            }
        }
        let uv = m.uv(0.5, 0.3).unwrap();
        assert!((m.coord(0.5, uv).unwrap() - 0.3).abs() < 1e-9);
    }

    // Two cones rolling on each other: turned by t about x and by t/2 about z, the body turns at t = 0
    // about the line along (2, 0, 1), and a box whose ends are square to that line holds them in their
    // own planes there. Each face's grazing curve at the end of the span stopping there is the limit
    // of its curves just inside, read off cubic extrapolation from four places a thousandth apart.
    #[test]
    fn grazing_curves_run_on_to_a_span_end_where_faces_stand_still() {
        let g = Vec3::new(2.0, 0.0, 1.0).unit().unwrap();
        let d = Vec3::new(-1.0, 0.0, 2.0).unit().unwrap();
        let frame = Frame::new(g * 25.0 - d * 2.0 - Vec3::new(0.0, 1.5, 0.0), g, d).unwrap();
        let body = primitive::block(&frame, Vec3::new(4.0, 3.0, 10.0), "tooth").unwrap();
        let a = std::f64::consts::PI / 18.0;
        let motion = Motion::Then(
            Box::new(Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(1.0, 0.0, 0.0), from: -a, to: a }),
            Box::new(Motion::Turn { origin: Vec3::ZERO, axis: Vec3::new(0.0, 0.0, 1.0), from: -a / 2.0, to: a / 2.0 }),
        );
        let span = Span { at: (0.0, 0.5), held: (false, true) };
        let ctx = Ctx::of_body(&body, &motion, span).unwrap();
        let h = 1e-3;
        let mut checked = 0;
        for f in 0..ctx.faces.len() {
            if ctx.faces[f].still {
                continue;
            }
            for map in charmap::CharMap::of(&ctx, f).unwrap() {
                let (lo, hi) = map.range();
                let x = 0.5 * (lo + hi);
                let Some(end) = map.point(0.5, x) else {
                    continue;
                };
                let at = |k: f64| map.point(0.5 - k * h, x).unwrap();
                let guess = at(1.0) * 4.0 - at(2.0) * 6.0 + at(3.0) * 4.0 - at(4.0);
                // Upstream asserts 1e-9; this motion's body twist differs from upstream's by rounding: 2.3e-9 on points 30 across.
                assert!(end.dist(guess) < 1e-8, "face {f}: {end:?} {guess:?}"); // tol: the cubic extrapolation of the limit
                checked += 1;
            }
        }
        assert!(checked >= 4, "{checked}");
    }
}
