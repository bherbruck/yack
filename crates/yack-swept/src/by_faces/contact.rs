// yack: how a cone, torus or cylinder off the turn's axis stands to a turn: its planar contacts (M4.1 step 1).
//! The faces [`super::turn::stand`] does not build by itself: a cone or torus whose axis is parallel
//! to the turn's but off it, and a cylinder or cone whose axis crosses the turn's, or a cylinder's
//! whose axis is square to it.
//!
//! A turn about the line through `o` along the unit `l` moves a point `p` at the velocity
//! `v = l × (p − o)` a radian. A surface point with outward normal `n` is on the contact where
//! `n · v = 0`, and `n · (l × x) = x · (n × l)` for `x = p − o`.
//!
//! # Contacts
//!
//! A cylinder of radius `r` about the axis through `q` along the unit `a`: `p = q + t a + r u`, `u`
//! square to `a` and the normal. With `x = (q − o) + t a + r u`, `n · v = x · (u × l)` and
//! `u · (u × l) = 0`, so
//! `n · v = u · (l × (q − o)) + t u · (l × a)`.
//! Put `m = l × a` (not nothing: the axes are not parallel). If `l × (q − o)` is itself `0` or along
//! `a` (the axes meet at `q`, or `a` is square to `l` and `q` is the foot of the common square), then
//! `u · (l × (q − o)) = 0` for every `u` and `n · v = t (u · m)`. The contact is where `t = 0` (the
//! plane through `q` square to `a`) or `u · m = 0` (the plane through the axis square to `m`: it
//! holds `a` and, where the axes meet, `l`). Any other pair of axes touches along a space curve and
//! declines. `q` is found by sliding along the axis: `l × (q' − o) = l × (q − o) + s m`.
//!
//! A cone of half-angle `α` whose radius grows as `r(t) = r_q + κ t` (`κ = tan α`) along `a`, `n` along
//! `u − κ a`: the same working gives `n · v ∝ (t + κ r(t)) (u · m)`, so the contact is `u · m = 0` and
//! the plane `t = t₁ = −κ r_q / (1 + κ²)`, square to `a`. (Through the apex `r_q = 0` and `t₁ = 0`:
//! the apex itself.) A cylinder is the `κ = 0` case.
//!
//! A cone or torus whose axis `a` is parallel to `l`, through `c`: `v` has no part along `l`, a
//! normal's part along `l` drops out, and the radial part `u` of `n` (`cos φ u` for a torus) gives
//! `u · (l × (c − o))`: zero on the plane through `l` and `c` (square to `l × (c − o)`), and for a
//! torus where `cos φ = 0` too, the tube of its major radius.
//!
//! # No piece meets a circle about the axis twice
//!
//! Each cut splits the whole solid first, so a face's piece lies in one quadrant (or, for a torus
//! in the parallel case, one of four pieces) of its surface. A circle about `l` is a fixed height
//! `z = (p − o) · l` and a fixed distance from it.
//!
//! - The axes meet at `q = o`, `p = t a + k u` with `k = r_q + κ t`, `|p|² = t² + k²`, so the
//!   circle fixes `t² + k(t)² = D`: a quadratic in `t`, symmetric about its vertex, which is
//!   `t₁` (where `d/dt (t² + k²) = 0`). Its two roots lie one on each side of `t₁`. For a root `t`,
//!   `z = t (a · l) + k (u · l)` and `u · l = sin β cos ψ` (`ψ` from the direction of `l`
//!   square to `a`, `β` the angle between the axes) fixes `cos ψ`: the two `u` are mirror images
//!   across the plane holding `a` and `l`, one each side of it, `u · m` of opposite sign.
//!   So the four candidate points lie one in each quadrant.
//! - `a` square to `l`, `q = o + d g` (`g = a × l`, a unit vector square to both): `p = o + (d + r u_g) g
//!   + t a + r u_l l`, so `z = r u_l` fixes `u_l` and `u_g = ± √(1 − u_l²)`: mirror images across
//!   the plane through the axis square to `g` (that is `m`'s), and `ρ² = (d + r u_g)² + t²` fixes
//!   `|t|`: `t = ± T`, one each side of the plane `t = 0`. Again one point to a quadrant.
//! - Parallel: a height `z` meets a cone in one circle about `c` and a torus in two, one inside the
//!   major radius's tube and one outside. A circle about `l` and one about `c` meet in at most
//!   two points, mirror images across the plane through `l` and `c`, one to each of its sides,
//!   which is the plane a piece lies on one side of.
//!
//! So a leading piece's revolved prism never overlaps itself, whatever the turn short of a whole
//! one, and on a whole turn each piece still sweeps once.
//!
//! The cuts are exactly these planes and tubes, not samples. A face a turn does not cross in these
//! ways is not this module's: `None`.

use yack_base::kernel::Result;
use yack_build::build::PartFace;
use yack_geom::{Cone, Cylinder, Surface, Torus};
use yack_math::kernel::{Point3, Vec3};

use super::{Cut, Stand};

/// How `face` stands to a turn about the line through `origin` along the unit `axis`, where this
/// module knows its contacts, else `None`.
pub(super) fn stand_off_axis(
    face: &PartFace,
    origin: Point3,
    axis: Vec3,
) -> Option<Result<Stand>> {
    of_surface(&face.surface, origin, axis).map(Ok)
}

fn of_surface(surface: &Surface, origin: Point3, axis: Vec3) -> Option<Stand> {
    match surface {
        Surface::Cylinder(c) => crossing(&Quadric::Cylinder(c), origin, axis),
        Surface::Cone(c) => crossing(&Quadric::Cone(c), origin, axis),
        Surface::Torus(t) => parallel_torus(t, origin, axis),
        _ => None,
    }
}

/// A cylinder or cone, as its axis and how its radius grows along it.
enum Quadric<'a> {
    Cylinder(&'a Cylinder),
    Cone(&'a Cone),
}

impl Quadric<'_> {
    fn axis(&self) -> (Point3, Vec3) {
        match self {
            Quadric::Cylinder(c) => (c.frame.origin, c.frame.z),
            Quadric::Cone(c) => (c.frame.origin, c.frame.z),
        }
    }

    /// The radius at the frame's origin and how fast it grows along the axis.
    fn radius(&self) -> (f64, f64) {
        match self {
            Quadric::Cylinder(c) => (c.radius, 0.0),
            Quadric::Cone(c) => (c.radius, c.half_angle.tan()),
        }
    }
}

fn is_parallel(a: Vec3, b: Vec3) -> bool {
    a.cross(b).norm() <= yack_tol::ANGULAR
}

/// The plane through `through` square to `axis × (through − origin)`.
fn plane_through_axis(through: Point3, origin: Point3, axis: Vec3) -> Option<Cut> {
    let normal = axis.cross(through - origin).unit()?;
    Some(Cut::Plane { origin: through, normal })
}

/// A cone or torus parallel to the turn's axis and off it: the plane through both axes (and for a
/// torus its major radius's tube); on it, not this module's.
fn parallel_cone(c: &Cone, origin: Point3, axis: Vec3) -> Option<Stand> {
    let cut = plane_through_axis(c.frame.origin, origin, axis)?;
    Some(Stand::Contact(cut, None))
}

fn parallel_torus(t: &Torus, origin: Point3, axis: Vec3) -> Option<Stand> {
    if !is_parallel(t.frame.z, axis) {
        return None;
    }
    let cut = plane_through_axis(t.frame.origin, origin, axis)?;
    let tube = Cut::Tube { origin: t.frame.origin, axis: t.frame.z, radius: t.major };
    Some(Stand::Contact(cut, Some(tube)))
}

/// A cylinder or cone whose axis crosses the turn's, or a cylinder's that is square to it.
fn crossing(q: &Quadric<'_>, origin: Point3, axis: Vec3) -> Option<Stand> {
    let (through, a) = q.axis();
    if is_parallel(a, axis) {
        return match q {
            Quadric::Cone(c) => parallel_cone(c, origin, axis),
            // A cylinder parallel to the axis is built by `turn::stand` itself.
            Quadric::Cylinder(_) => None,
        };
    }
    let m = axis.cross(a);
    let w = axis.cross(through - origin);
    // `w` square to `a` must lie along `m`: then sliding along the axis by `s` takes it to nothing.
    let w_perp = w - a * a.dot(w);
    let along_m = m * (w_perp.dot(m) / m.dot(m));
    if (w_perp - along_m).norm() > yack_tol::LINEAR {
        return None;
    }
    let foot = through + a * (-w_perp.dot(m) / m.dot(m));
    let (radius, kappa) = q.radius();
    let radius_at_foot = radius + kappa * (foot - through).dot(a);
    let t1 = -kappa * radius_at_foot / (1.0 + kappa * kappa);
    let square = Cut::Plane { origin: foot + a * t1, normal: a };
    let holding = Cut::Plane { origin: foot, normal: m.unit()? };
    Some(Stand::Contact(square, Some(holding)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};
    use yack_math::kernel::Frame;

    const L: Vec3 = Vec3::new(0.0, 0.0, 1.0);

    /// `n · v` at the point `p` of `surface`, from the surface's own normal.
    fn lean(surface: &Surface, origin: Point3, p: Point3) -> f64 {
        let uv = surface.project(p);
        let n = surface.normal(uv.x, uv.y);
        n.dot(L.cross(p - origin))
    }

    fn cuts(stand: Stand) -> (Cut, Option<Cut>) {
        match stand {
            Stand::Contact(a, b) => (a, b),
            other => panic!("not a contact: {other:?}"),
        }
    }

    fn on(cut: &Cut, p: Point3) -> bool {
        match *cut {
            Cut::Plane { origin, normal } => (p - origin).dot(normal).abs() < 1e-9, // tol: a test's exact-arithmetic bound
            Cut::Tube { origin, axis, radius } => {
                ((p - origin).cross(axis).norm() - radius).abs() < 1e-9 // tol: a test's exact-arithmetic bound
            }
        }
    }

    /// The surface leans square to its velocity exactly on a cut, from a grid of points on it.
    fn contact_is_the_cuts(surface: &Surface, origin: Point3, points: &[Point3], stand: Stand) {
        let (a, b) = cuts(stand);
        let mut touching = 0;
        let mut off = 0;
        for &p in points {
            let on_cut = on(&a, p) || b.as_ref().is_some_and(|b| on(b, p));
            let f = lean(surface, origin, p);
            if on_cut {
                assert!(f.abs() < 1e-9, // tol: a test's exact-arithmetic bound
                     "on a cut but leans {f} at {p:?}");
                touching += 1;
            } else {
                assert!(f.abs() > 1e-6, // tol: a test's clear lean
                     "off the cuts but square at {p:?}: {f}");
                off += 1;
            }
        }
        assert!(touching > 0 && off > 0, "{touching} on the cuts, {off} off");
    }

    /// Points `q + t a + k(t) (cos φ e1 + sin φ e2)` on a cone or cylinder about `(q, a)`, with a
    /// grid of `t` that contains the contact plane `t1`, and of `φ` that contains `u · m = 0`.
    fn grid(q: Point3, a: Vec3, r0: f64, kappa: f64, t1: f64) -> Vec<Point3> {
        let m = L.cross(a).unit().expect("not parallel");
        let e2 = m; // square to a
        let e1 = e2.cross(a);
        let mut out = Vec::new();
        for t in [t1 - 1.3, t1 - 0.4, t1, t1 + 0.7, t1 + 1.9] {
            let k = r0 + kappa * t;
            if k <= 0.0 {
                continue;
            }
            for phi in [0.0_f64, 0.7, 1.3, FRAC_PI_2, 2.2, PI, 4.0, 5.0] {
                out.push(q + a * t + (e1 * phi.cos() + e2 * phi.sin()) * k);
            }
        }
        out
    }

    #[test]
    fn a_rod_across_the_axis_touches_on_two_planes() {
        // x axis rod radius 0.5 crossing the z axis at the origin.
        let a = Vec3::new(1.0, 0.0, 0.0);
        let frame = Frame::new(Point3::new(-3.0, 0.0, 0.0), a, Vec3::new(0.0, 1.0, 0.0)).unwrap();
        let s = Surface::Cylinder(Cylinder { frame, radius: 0.5 });
        let o = Point3::new(0.0, 0.0, 0.0);
        let stand = of_surface(&s, o, L).expect("planar contact");
        let (a1, b1) = cuts(stand);
        // t = 0: the plane x = 0; u . m = 0: the plane through the axis holding z, y = 0... as z = +-0.5
        assert!(on(&a1, Point3::new(0.0, 0.3, 0.3)));
        assert!(on(&b1.unwrap(), Point3::new(2.0, 0.0, 0.5)));
        let q = Point3::new(0.0, 0.0, 0.0);
        contact_is_the_cuts(&s, o, &grid(q, a, 0.5, 0.0, 0.0), stand);
    }

    #[test]
    fn a_coin_with_its_rim_on_the_axis_touches_on_its_face_and_a_plane() {
        // axis y through (2, 0, 0): square to z and offset: the foot of the common square is the centre
        let a = Vec3::new(0.0, 1.0, 0.0);
        let frame = Frame::new(Point3::new(2.0, 0.0, 0.0), a, Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let s = Surface::Cylinder(Cylinder { frame, radius: 2.0 });
        let o = Point3::new(0.0, 0.0, 0.0);
        let stand = of_surface(&s, o, L).expect("planar contact");
        let (a1, _) = cuts(stand);
        assert!(on(&a1, Point3::new(2.0, 0.0, 2.0)), "the face plane y = 0");
        contact_is_the_cuts(&s, o, &grid(Point3::new(2.0, 0.0, 0.0), a, 2.0, 0.0, 0.0), stand);
    }

    #[test]
    fn a_cone_through_the_axis_touches_on_two_planes() {
        // The bench's cone: axis (cos 30, 0, sin 30) through the origin, point at -2, 25 deg half angle.
        let a = Vec3::new(30f64.to_radians().cos(), 0.0, 30f64.to_radians().sin());
        let kappa = 25f64.to_radians().tan();
        let apex = Point3::new(0.0, 0.0, 0.0) + a * -2.0;
        let frame = Frame::new(apex, a, Vec3::new(0.0, 1.0, 0.0)).unwrap();
        let s = Surface::Cone(Cone { frame, radius: 0.0, half_angle: 25f64.to_radians() });
        let o = Point3::new(0.0, 0.0, 0.0);
        let stand = of_surface(&s, o, L).expect("planar contact");
        // At the origin (t = 2 from the apex) the plane square to a sits at t1 = -k kappa / (1 + kappa^2).
        let r_q = 2.0 * kappa;
        let t1 = -kappa * r_q / (1.0 + kappa * kappa);
        let (a1, _) = cuts(stand);
        let foot = Point3::new(0.0, 0.0, 0.0);
        assert!(on(&a1, foot + a * t1));
        contact_is_the_cuts(&s, o, &grid(foot, a, r_q, kappa, t1), stand);
    }

    #[test]
    fn a_torus_beside_the_axis_touches_on_a_plane_and_a_tube() {
        let frame = Frame::new(Point3::new(8.0, 0.0, 0.0), L, Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let s = Surface::Torus(Torus { frame, major: 3.0, minor: 1.0 });
        let o = Point3::new(0.0, 0.0, 0.0);
        let stand = of_surface(&s, o, L).expect("planar contact");
        let (a1, b1) = cuts(stand);
        assert!(on(&a1, Point3::new(11.0, 0.0, 0.0)) && !on(&a1, Point3::new(8.0, 3.0, 0.0)));
        assert!(matches!(b1, Some(Cut::Tube { radius, .. }) if (radius - 3.0).abs() < 1e-12 // tol: a test's exact value
        ));
        // a few torus points: both lobes, top, side
        let c = |th: f64, ph: f64| {
            let d = Vec3::new(th.cos(), th.sin(), 0.0);
            Point3::new(8.0, 0.0, 0.0) + d * (3.0 + ph.cos()) + L * ph.sin()
        };
        let mut pts = Vec::new();
        for th in [0.0, 0.8, FRAC_PI_2, 2.4, PI, 4.2, 5.5] {
            for ph in [0.0, 0.6, FRAC_PI_2, 2.5, PI, 4.4] {
                pts.push(c(th, ph));
            }
        }
        contact_is_the_cuts(&s, o, &pts, stand);
    }

    #[test]
    fn skew_axes_off_the_common_square_decline() {
        // leaning 25 degrees and offset: neither meets nor square to the turn's axis
        let a = Vec3::new(0.0, 25f64.to_radians().sin(), 25f64.to_radians().cos());
        let frame = Frame::new(Point3::new(5.0, 1.2, 0.0), a, Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let s = Surface::Cylinder(Cylinder { frame, radius: 1.0 });
        assert!(of_surface(&s, Point3::new(0.0, 0.0, 0.0), L).is_none());
    }
}
