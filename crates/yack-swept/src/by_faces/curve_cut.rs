// yack: a cylinder's contact with a turn or a screw, exactly, and a cylindrical side band of a solid's parts split along it into the part that leads and the part that trails.
//! A turn or a screw about the line through `o` along the unit `a`, rising `rise` a radian, moves
//! a point at `w(p) = a × (p − o) + rise·a` a radian. On a cylinder about the line `c + v·d` of
//! radius `r`, its point `p = c + r·n(u) + v·d`, the outward normal `n(u)` sees
//!
//!   n·w = n·k + v·(n·m),   k = a × (c − o) + rise·a,   m = a × d
//!
//! (`n·(a × n)` is nothing): linear in `v`. So the contact, where the normal is square to the
//! motion, is `v(u) = −P/Q` with `P = n·k`, `Q = n·m`, exactly. `Q` vanishes at two opposite
//! angles, where the contact runs off along the cylinder; between them lie its two branches, on
//! each of which `v′ = −N/Q²` with `N = P′Q − PQ′` constant, so `v` is monotone: each branch
//! crosses a band of the cylinder once, from one end to the other.
//!
//! A side band, the face whose one loop is two closed edges (its ends) and a seam between them
//! used both ways (as extrusions and primitive cylinders build a cylinder's side), is split along
//! the two branches into two regions, each bounded by a piece of either end and the two contact
//! arcs; the seam drops out (no contact reaches the angles where `Q` vanishes, so neither region
//! needs one). Each arc is a quintic Hermite fit of the exact contact in `u`, within half the
//! linear tolerance where measured. Anything else declines: a cylinder along the motion's axis, a
//! face of another shape, an end the contact does not cross exactly twice.

use yack_base::kernel::{Error, Result};
use yack_build::build::{PartFace, Parts, edge_range};
use yack_geom::{Curve, Cylinder, NurbsCurve, Surface};
use yack_math::kernel::{Point3, Vec3};

fn decline<T>(why: &str) -> Result<T> {
    Err(Error::Unsupported(format!("by faces: {why}")))
}

/// Samples along an end edge to find where the contact crosses it.
const ROOT_SAMPLES: usize = 128;

/// The most spans an arc's fit may take.
const FIT_BUDGET: usize = 512;

/// A cylinder's contact with a turn or a screw: see the module.
#[derive(Clone, Copy, Debug)]
pub(super) struct Contact {
    c: Point3,
    x: Vec3,
    y: Vec3,
    d: Vec3,
    r: f64,
    k: Vec3,
    m: Vec3,
    origin: Point3,
    axis: Vec3,
    rise: f64,
}

impl Contact {
    /// The contact of `cyl` with the motion, or `None` for a cylinder along the motion's axis
    /// (its contact is no curve across it).
    pub(super) fn new(cyl: &Cylinder, origin: Point3, axis: Vec3, rise: f64) -> Option<Contact> {
        let f = cyl.frame;
        let m = axis.cross(f.z);
        (m.norm() > yack_tol::ANGULAR).then(|| Contact {
            c: f.origin,
            x: f.x,
            y: f.y,
            d: f.z,
            r: cyl.radius,
            k: axis.cross(f.origin - origin) + axis * rise,
            m,
            origin,
            axis,
            rise,
        })
    }

    fn n(&self, u: f64) -> (Vec3, Vec3) {
        let (s, c) = u.sin_cos();
        (self.x * c + self.y * s, self.y * c - self.x * s)
    }

    /// `Q` at `u`: its sign names the branch.
    fn q(&self, u: f64) -> f64 {
        self.n(u).0.dot(self.m)
    }

    /// The contact's point at angle `u` and its first two derivatives in `u`, exactly; `None`
    /// where it runs off along the cylinder.
    fn at(&self, u: f64) -> Option<[Point3; 3]> {
        let (n, dn) = self.n(u);
        let (p, q) = (n.dot(self.k), n.dot(self.m));
        let (dp, dq) = (dn.dot(self.k), dn.dot(self.m));
        if q.abs() <= yack_tol::ANGULAR {
            return None;
        }
        let big_n = dp * q - p * dq;
        let v = -p / q;
        let v1 = -big_n / (q * q);
        let v2 = 2.0 * big_n * dq / (q * q * q);
        Some([self.c + n * self.r + self.d * v, dn * self.r + self.d * v1, n * (-self.r) + self.d * v2])
    }

    /// How the outward normal at `p` (a point on the cylinder) leans on the motion: zero on the
    /// contact.
    fn lean(&self, p: Point3) -> f64 {
        let off = p - self.c;
        let radial = off - self.d * off.dot(self.d);
        let w = self.axis.cross(p - self.origin) + self.axis * self.rise;
        radial.unit().map_or(0.0, |n| n.dot(w))
    }

    /// `p`'s angle about the cylinder's axis.
    fn angle(&self, p: Point3) -> f64 {
        let off = p - self.c;
        off.dot(self.y).atan2(off.dot(self.x))
    }

    /// The contact from angle `u0` to `u1` (one branch), as a quintic in Hermite pieces within
    /// half the linear tolerance of the exact one, measured at 32 points a span.
    fn arc(&self, u0: f64, u1: f64) -> Result<Curve> {
        let mut spans = 1usize;
        loop {
            let mut ctrl: Vec<Point3> = Vec::with_capacity(5 * spans + 1);
            let mut knots = vec![0.0; 6];
            let mut err = 0.0f64;
            for k in 0..spans {
                let (s0, s1) = (k as f64 / spans as f64, (k + 1) as f64 / spans as f64);
                let (a0, a1) = (u0 + (u1 - u0) * s0, u0 + (u1 - u0) * s1);
                let (Some([p0, d0, e0]), Some([p1, d1, e1])) = (self.at(a0), self.at(a1)) else {
                    return decline("a contact arc that runs off along its cylinder");
                };
                // derivatives in s: u = u0 + (u1 − u0)·s
                let (du, h) = (u1 - u0, s1 - s0);
                let (d0, d1, e0, e1) = (d0 * du, d1 * du, e0 * (du * du), e1 * (du * du));
                let b = [p0, p0 + d0 * (h / 5.0), p0 + d0 * (2.0 * h / 5.0) + e0 * (h * h / 20.0), p1 - d1 * (2.0 * h / 5.0) + e1 * (h * h / 20.0), p1 - d1 * (h / 5.0), p1];
                ctrl.extend(b.iter().skip(usize::from(k > 0)).copied());
                if k + 1 < spans {
                    knots.extend([s1; 5]);
                }
                for i in 0..=32 {
                    let t = f64::from(i) / 32.0;
                    let mut q = b;
                    for level in (1..6).rev() {
                        for j in 0..level {
                            if let (Some(&lo), Some(&hi)) = (q.get(j), q.get(j + 1))
                                && let Some(slot) = q.get_mut(j)
                            {
                                *slot = lo.lerp(hi, t);
                            }
                        }
                    }
                    let Some([exact, _, _]) = self.at(a0 + (a1 - a0) * t) else {
                        return decline("a contact arc that runs off along its cylinder");
                    };
                    err = err.max(q[0].dist(exact));
                }
            }
            knots.extend([1.0; 6]);
            if err <= 0.5 * yack_tol::LINEAR {
                return Ok(Curve::Nurbs(Box::new(NurbsCurve::new(5, knots, ctrl, None)?)));
            }
            spans *= 2;
            if spans > FIT_BUDGET {
                return decline("a contact arc that needs more spans than its budget");
            }
        }
    }
}

/// Where the contact crosses the closed edge `e` (curve and its one vertex): exactly two points,
/// with their parameters along it in order and their angles about the cylinder.
fn crossings(contact: &Contact, curve: &Curve, at: Point3) -> Result<[(f64, Point3); 2]> {
    let Some((t0, t1)) = edge_range(curve, at, at, true) else {
        return decline("a band's end with no range");
    };
    let lean = |t: f64| contact.lean(curve.eval(t));
    let ts: Vec<f64> = (0..=ROOT_SAMPLES).map(|i| t0 + (t1 - t0) * i as f64 / ROOT_SAMPLES as f64).collect();
    if lean(t0).abs() <= yack_tol::LINEAR {
        return decline("a contact through a band's vertex");
    }
    let mut roots = Vec::new();
    for w in ts.windows(2) {
        let &[mut a, mut b] = w else { continue };
        let (mut fa, fb) = (lean(a), lean(b));
        if fa == 0.0 || fa * fb > 0.0 {
            continue;
        }
        for _ in 0..80 {
            let mid = 0.5 * (a + b);
            let fm = lean(mid);
            if fm * fa <= 0.0 {
                b = mid;
            } else {
                (a, fa) = (mid, fm);
            }
        }
        let t = 0.5 * (a + b);
        roots.push((t, curve.eval(t)));
    }
    match roots.as_slice() {
        [p, q] => Ok([*p, *q]),
        _ => decline("a band's end the contact crosses other than twice"),
    }
}

/// `parts` with face `k`, a cylinder's side band, split along its contact with the motion into
/// two faces (`k` and a new last one), each leading or trailing all over; their names are none
/// (a split's faces are the sweep's). Declines what [the module](self) does not split.
pub(super) fn split_band(parts: &Parts, k: usize, origin: Point3, axis: Vec3, rise: f64) -> Result<(Parts, [usize; 2])> {
    let missing = |what: &str| Error::Unsupported(format!("by faces: no such {what}"));
    let face = parts.faces.get(k).ok_or_else(|| missing("face"))?;
    let Surface::Cylinder(cyl) = &face.surface else { return decline("a band that is no cylinder") };
    let Some(contact) = Contact::new(cyl, origin, axis, rise) else {
        return decline("a cylinder along the motion's axis");
    };
    let [lp] = face.loops.as_slice() else { return decline("a band with more than one loop") };
    // the two ends (closed edges) and the seam (one edge used both ways)
    let count = |e: usize| lp.iter().filter(|&&(x, _)| x == e).count();
    let closed: Vec<usize> = lp
        .iter()
        .filter(|&&(e, _)| count(e) == 1 && parts.edges.get(e).is_some_and(|(_, a, b)| a == b))
        .map(|&(e, _)| e)
        .collect();
    let seams = lp.iter().filter(|&&(e, _)| count(e) == 2).count();
    let (&[e_lo, e_hi], 4, 2) = (closed.as_slice(), lp.len(), seams) else {
        return decline("a cylinder face that is no side band (two closed ends and a seam)");
    };
    let end = |e: usize| -> Result<(Curve, Point3)> {
        let (curve, a, _) = parts.edges.get(e).ok_or_else(|| missing("edge"))?;
        Ok((curve.clone(), *parts.points.get(*a).ok_or_else(|| missing("point"))?))
    };
    // the bottom is the end lower along the cylinder's axis
    let height = |p: Point3| (p - contact.c).dot(contact.d);
    let ((c_lo, at_lo), (c_hi, at_hi)) = (end(e_lo)?, end(e_hi)?);
    let ((e_b, c_b, at_b), (e_t, c_t, at_t)) =
        if height(at_lo) <= height(at_hi) { ((e_lo, c_lo, at_lo), (e_hi, c_hi, at_hi)) } else { ((e_hi, c_hi, at_hi), (e_lo, c_lo, at_lo)) };
    let (xb, xt) = (crossings(&contact, &c_b, at_b)?, crossings(&contact, &c_t, at_t)?);
    // each bottom crossing's partner on top: the one on its branch (the sign of Q)
    let branch = |p: Point3| contact.q(contact.angle(p)) > 0.0;
    let [(_, b0), (_, b1)] = xb;
    let [(_, t0), (_, t1)] = xt;
    if branch(b0) == branch(b1) || branch(t0) == branch(t1) {
        return decline("a band end whose two crossings lie on one branch");
    }
    let partner = |p: Point3| if branch(p) == branch(t0) { 0usize } else { 1 };
    let mut out = parts.clone();
    let base = out.points.len();
    out.points.extend([b0, b1, t0, t1]);
    let (ib, it) = ([base, base + 1], [base + 2, base + 3]);
    // each end split at its crossings: the edge keeps the piece from the first crossing to the
    // second along its curve, a new edge the piece from the second back round to the first
    let split_end = |out: &mut Parts, e: usize, at: [usize; 2]| -> Result<usize> {
        let curve = out.edges.get(e).map(|(c, _, _)| c.clone()).ok_or_else(|| missing("edge"))?;
        if let Some(edge) = out.edges.get_mut(e) {
            *edge = (curve.clone(), at[0], at[1]);
        }
        out.edges.push((curve, at[1], at[0]));
        let back = out.edges.len() - 1;
        for f in &mut out.faces {
            for lp in &mut f.loops {
                let mut next = Vec::with_capacity(lp.len() + 1);
                for &(x, rev) in lp.iter() {
                    match (x == e, rev) {
                        (true, false) => next.extend([(e, false), (back, false)]),
                        (true, true) => next.extend([(back, true), (e, true)]),
                        _ => next.push((x, rev)),
                    }
                }
                *lp = next;
            }
        }
        Ok(back)
    };
    let b_back = split_end(&mut out, e_b, ib)?;
    let t_back = split_end(&mut out, e_t, it)?;
    // the two arcs, each bottom crossing up to its partner, within one branch (the angles less
    // than a half turn apart)
    let mut arcs: Vec<(usize, f64, usize, usize)> = Vec::with_capacity(2);
    for (i, b) in [b0, b1].into_iter().enumerate() {
        let j = partner(b);
        let top = if j == 0 { t0 } else { t1 };
        let ub = contact.angle(b);
        let ut = ub + (contact.angle(top) - ub + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
        let curve = contact.arc(ub, ut)?;
        if curve.eval(0.0).dist(b) > 1e2 * yack_tol::LINEAR || curve.eval(1.0).dist(top) > 1e2 * yack_tol::LINEAR {
            return decline("a contact arc that misses its crossings");
        }
        let (bi, ti) = (if i == 0 { ib[0] } else { ib[1] }, if j == 0 { it[0] } else { it[1] });
        out.edges.push((curve, bi, ti));
        arcs.push((out.edges.len() - 1, ub, bi, ti));
    }
    let [arc_a, arc_b] = <[(usize, f64, usize, usize); 2]>::try_from(arcs).map_err(|_| missing("arc"))?;
    // whether an end's curve runs the +u way (at its first crossing)
    let plus_u = |curve: &Curve, at: Point3| -> bool {
        let t = yack_build::build::param_of(curve, at);
        let (_, d) = curve.d1(t);
        d.dot(contact.n(contact.angle(at)).1) > 0.0
    };
    let (b_plus, t_plus) = (plus_u(&c_b, b0), plus_u(&c_t, t0));
    // a piece of an end from crossing `from` to `to`, run along the end's curve or against it:
    // the stored edge and whether the loop runs against it
    let pick = |fwd: usize, back: usize, ends: [usize; 2], from: usize, to: usize, along: bool| -> (usize, bool) {
        let starts = |s: usize| if ends[0] == s { fwd } else { back };
        if along { (starts(from), false) } else { (starts(to), true) }
    };
    // each region holds one angle where Q vanishes; from it, +u meets its right arc first
    let zero = contact.m.dot(contact.y).atan2(contact.m.dot(contact.x)) + 0.5 * std::f64::consts::PI;
    let ahead = |from: f64, to: f64| (to - from).rem_euclid(std::f64::consts::TAU);
    let mut regions = Vec::with_capacity(2);
    for z in [zero, zero + std::f64::consts::PI] {
        let (right, left) = if ahead(z, arc_a.1) < ahead(z, arc_b.1) { (arc_a, arc_b) } else { (arc_b, arc_a) };
        // natural (u, v) counter-clockwise: the bottom +u from left to right, the right arc up,
        // the top −u from right to left, the left arc down
        let bottom = pick(e_b, b_back, ib, left.2, right.2, b_plus);
        let top = pick(e_t, t_back, it, right.3, left.3, !t_plus);
        let mut lp = vec![bottom, (right.0, false), top, (left.0, true)];
        if face.reversed {
            lp.reverse();
            for u in &mut lp {
                u.1 = !u.1;
            }
        }
        regions.push(lp);
    }
    let make = |lp: Vec<(usize, bool)>| PartFace { surface: face.surface.clone(), reversed: face.reversed, loops: vec![lp], names: Default::default(), shell: face.shell };
    let [r0, r1] = <[Vec<(usize, bool)>; 2]>::try_from(regions).map_err(|_| missing("region"))?;
    if let Some(f) = out.faces.get_mut(k) {
        *f = make(r0);
    }
    out.faces.push(make(r1));
    let last = out.faces.len() - 1;
    Ok((out, [k, last]))
}

#[cfg(test)]
mod tests {
    use super::*;
    use yack_build::build::{parts_of, solid_of};
    use yack_math::kernel::Frame;
    use yack_topo::Brep;

    /// A drum of radius 1.2 and length 8 lying along x out from (4, 0, −1.5), its axis square to
    /// a screw about z rising 6 a turn: the shape of bench swept/drum-end-screwed-through-rod's
    /// tool.
    fn drum() -> Brep {
        let frame = Frame::new(Point3::new(4.0, 0.0, -1.5), Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)).unwrap();
        yack_build::primitive::cylinder(&frame, 1.2, 8.0, "d").unwrap()
    }

    fn rise() -> f64 {
        6.0 / std::f64::consts::TAU
    }

    #[test]
    fn the_contact_is_where_the_normal_is_square_to_the_motion() {
        let cyl = Cylinder { frame: Frame::new(Point3::new(4.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)).unwrap(), radius: 1.2 };
        let c = Contact::new(&cyl, Point3::ZERO, Vec3::new(0.0, 0.0, 1.0), rise()).unwrap();
        let zero = c.m.dot(c.y).atan2(c.m.dot(c.x)) + 0.5 * std::f64::consts::PI;
        for branch in [0.0, std::f64::consts::PI] {
            for i in 1..20 {
                let u = zero + branch + std::f64::consts::PI * f64::from(i) / 20.0;
                let [p, _, _] = c.at(u).unwrap();
                let off = p - cyl.frame.origin;
                let radial = (off - cyl.frame.z * off.dot(cyl.frame.z)).norm();
                assert!(c.lean(p).abs() <= 1e-12 * (1.0 + p.norm()), "u {u}: lean {:e}", c.lean(p));
                assert!((radial - 1.2).abs() <= 1e-12, "u {u}: off the cylinder by {:e}", radial - 1.2);
            }
        }
        // a cylinder along the screw's axis has no contact curve across it
        let along = Cylinder { frame: Frame::new(Point3::new(4.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)).unwrap(), radius: 1.2 };
        assert!(Contact::new(&along, Point3::ZERO, Vec3::new(0.0, 0.0, 1.0), rise()).is_none());
    }

    #[test]
    fn an_arc_fits_its_exact_contact() {
        let cyl = Cylinder { frame: Frame::new(Point3::new(4.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)).unwrap(), radius: 1.2 };
        let c = Contact::new(&cyl, Point3::ZERO, Vec3::new(0.0, 0.0, 1.0), rise()).unwrap();
        let zero = c.m.dot(c.y).atan2(c.m.dot(c.x)) + 0.5 * std::f64::consts::PI;
        let (u0, u1) = (zero + 0.3, zero + 2.8);
        let arc = c.arc(u0, u1).unwrap();
        for i in 0..=100 {
            let s = f64::from(i) / 100.0;
            let [exact, _, _] = c.at(u0 + (u1 - u0) * s).unwrap();
            assert!(arc.eval(s).dist(exact) <= yack_tol::LINEAR, "s {s}: {:e}", arc.eval(s).dist(exact));
        }
    }

    #[test]
    fn a_drum_band_splits_into_two_regions_of_the_same_solid() {
        let b = drum();
        let parts = parts_of(&b).unwrap();
        let k = parts.faces.iter().position(|f| matches!(f.surface, Surface::Cylinder(_))).unwrap();
        let (split, regions) = split_band(&parts, k, Point3::ZERO, Vec3::new(0.0, 0.0, 1.0), rise()).unwrap();
        assert_eq!(split.faces.len(), parts.faces.len() + 1, "one more face");
        for r in regions {
            assert_eq!(split.faces[r].loops[0].len(), 4, "region {r}: an end piece, an arc, the other end's piece, the other arc");
        }
        let back = solid_of(&split).unwrap_or_else(|e| panic!("the split drum does not build: {e:?}"));
        let issues = yack_check::check(&back);
        assert!(issues.is_empty(), "checker: {issues:?}");
        let want = std::f64::consts::PI * 1.2 * 1.2 * 8.0;
        let v = yack_measure::volume(&back);
        assert!((v - want).abs() <= 1e-9 * want, "volume {v} against {want}");
    }
}
