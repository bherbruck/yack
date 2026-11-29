// yack: the bilinearly blended Coons patch of four B-spline rails, as an exact B-spline net, a face replaced by it, and the exact ruled patch from a point to a rational rail.
//! [`coons`]: the Coons patch of a closed chain of four non-rational clamped B-spline rails laid
//! end to end, `a`, `b`, `c`, `d`. Its u runs along `a` and its v along `d` reversed. The patch
//! is three surfaces added together:
//! - the ruled surface between `a` and `c` reversed, linear in v;
//! - plus the ruled surface between `d` reversed and `b`, linear in u;
//! - less the bilinear surface on the four corners.
//!
//! A B-spline basis reproduces any linear function, its coefficients being the function at the
//! basis's Greville abscissae. So each of the three surfaces is exactly a net on the rails' own
//! bases, and the patch is their sum: nothing is fitted. Opposite rails are first brought to one
//! basis: a Bézier rail by degree elevation, a rail of the same degree by inserting the other's
//! knots. Rails of different degrees with more than one span are declined.
//! [`fill_face`] puts the patch in a face's place through [`replace_face`].
//! [`ruled_to_point`] is the cone from a point to a rational rail, exact in homogeneous form.

use crate::{
    error::{Error, Result},
    math::Point3,
    replace::{Patch, replace_face},
    tol,
    topo::{Brep, FaceId},
};

/// A non-rational clamped B-spline rail: `ctrl.len() + degree + 1` knots.
#[derive(Clone, Debug)]
pub struct Rail {
    pub degree: u32,
    pub knots: Vec<f64>,
    pub ctrl: Vec<Point3>,
}

/// Two knots of a [0, 1] parametrisation this close are one knot.
const KNOT: f64 = 1e-12; // tol: knot identity on a unit domain, far under any span a rail can have

fn decline<T>(why: &str) -> Result<T> {
    Err(Error::Unsupported(why.into()))
}

/// `items[i]`; an index past the end (a bug: every index is built from the lists' own lengths)
/// declines, so the next rung answers.
fn at<T: Copy>(items: &[T], i: usize) -> Result<T> {
    items.get(i).copied().map_or_else(|| decline("a Coons fill's index past its list"), Ok)
}

/// A rail on [0, 1]: degree, knots, control points.
#[derive(Clone, Debug)]
struct Basis {
    p: usize,
    k: Vec<f64>,
    c: Vec<Point3>,
}

impl Basis {
    fn of(r: &Rail) -> Result<Basis> {
        let p = usize::try_from(r.degree).unwrap_or(usize::MAX);
        let n = r.ctrl.len();
        let k = &r.knots;
        if p == 0 || n < p + 1 || k.len() != n + p + 1 || k.iter().zip(k.iter().skip(1)).any(|(a, b)| b < a) {
            return decline("a Coons rail must be a B-spline of degree one or more with ctrl + degree + 1 knots");
        }
        let (k0, k1) = (at(k, 0)?, at(k, k.len() - 1)?);
        if at(k, p)? != k0 || at(k, n)? != k1 || k1 - k0 <= 0.0 {
            return decline("a Coons rail must be clamped");
        }
        Ok(Basis { p, k: k.iter().map(|&t| (t - k0) / (k1 - k0)).collect(), c: r.ctrl.clone() })
    }

    fn reversed(&self) -> Basis {
        Basis { p: self.p, k: self.k.iter().rev().map(|&t| 1.0 - t).collect(), c: self.c.iter().rev().copied().collect() }
    }

    fn is_bezier(&self) -> bool {
        self.c.len() == self.p + 1
    }

    /// The same Bézier curve one degree higher: Q_i = (i/q)·P_{i−1} + (1 − i/q)·P_i, q = p + 1.
    fn elevated(&self) -> Result<Basis> {
        let q = self.p + 1;
        let (Some(&first), Some(&last)) = (self.c.first(), self.c.last()) else {
            return decline("a Coons rail has no control points");
        };
        let mut c = vec![first];
        for (i, (a, b)) in self.c.iter().zip(self.c.iter().skip(1)).enumerate() {
            c.push(a.lerp(*b, 1.0 - (i + 1) as f64 / q as f64));
        }
        c.push(last);
        let k = std::iter::repeat_n(0.0, q + 1).chain(std::iter::repeat_n(1.0, q + 1)).collect();
        Ok(Basis { p: q, k, c })
    }

    /// The same curve with knot `t` inserted once (Boehm).
    fn insert(&mut self, t: f64) -> Result<()> {
        let p = self.p;
        let n = self.c.len();
        // the span s with k[s] <= t < k[s + 1], p <= s < n
        let s = (p..n).rev().find(|&s| self.k.get(s).is_some_and(|&ks| ks <= t)).unwrap_or(p);
        let mut c: Vec<Point3> = self.c.iter().take(s - p + 1).copied().collect();
        for i in s - p + 1..=s {
            let (ki, kip) = (at(&self.k, i)?, at(&self.k, i + p)?);
            c.push(at(&self.c, i - 1)?.lerp(at(&self.c, i)?, (t - ki) / (kip - ki)));
        }
        c.extend(self.c.iter().skip(s).copied());
        self.c = c;
        if s + 1 > self.k.len() {
            return decline("a Coons knot past its rail");
        }
        self.k.insert(s + 1, t);
        Ok(())
    }

    /// The interior knots, each with its multiplicity.
    fn interior(&self) -> Vec<(f64, usize)> {
        let mut out: Vec<(f64, usize)> = Vec::new();
        for &t in self.k.iter().take(self.c.len()).skip(self.p + 1) {
            match out.last_mut() {
                Some((u, m)) if (t - *u).abs() <= KNOT => *m += 1,
                _ => out.push((t, 1)),
            }
        }
        out
    }

    /// The Greville abscissae: where the basis's coefficients of a linear function are taken.
    fn greville(&self) -> Vec<f64> {
        (0..self.c.len()).map(|i| self.k.iter().skip(i + 1).take(self.p).sum::<f64>() / self.p as f64).collect()
    }
}

/// `x` and `y` on one basis: equal degrees (Bézier rails elevated), then each with the other's
/// interior knots.
fn one_basis(mut x: Basis, mut y: Basis) -> Result<(Basis, Basis)> {
    while x.p != y.p {
        let low = if x.p < y.p { &mut x } else { &mut y };
        if !low.is_bezier() {
            return decline("opposite Coons rails of different degrees, the lower one with more than one span");
        }
        *low = low.elevated()?;
    }
    let (ix, iy) = (x.interior(), y.interior());
    let need = |from: &[(f64, usize)], into: &[(f64, usize)]| -> Vec<f64> {
        from.iter()
            .flat_map(|&(t, m)| {
                let have = into.iter().find(|(u, _)| (u - t).abs() <= KNOT).map_or(0, |&(_, h)| h);
                std::iter::repeat_n(t, m.saturating_sub(have))
            })
            .collect()
    };
    for t in need(&iy, &ix) {
        x.insert(t)?;
    }
    for t in need(&ix, &iy) {
        y.insert(t)?;
    }
    if x.k.len() != y.k.len() {
        return decline("opposite Coons rails whose knots cannot be merged");
    }
    // a knot within KNOT of the other's is taken as the other's, so the knot vectors are equal
    y.k.clone_from(&x.k);
    Ok((x, y))
}

/// The Coons patch of four rails laid end to end, as a B-spline net (rows along u). Declines
/// (`Unsupported`) another number of rails, a chain that does not close, and rails it cannot put on
/// one basis.
pub fn coons(rails: &[Rail]) -> Result<Patch> {
    let [r0, r1, r2, r3] = rails else {
        return decline("a Coons fill needs four rails");
    };
    let all = [r0, r1, r2, r3];
    for (r, next) in all.iter().zip(all.iter().cycle().skip(1)) {
        let (Some(end), Some(start)) = (r.ctrl.last(), next.ctrl.first()) else {
            return decline("a Coons rail has no control points");
        };
        if end.dist(*start) > tol::LINEAR {
            return decline("the Coons rails do not close end to end");
        }
    }
    let (a, c) = one_basis(Basis::of(r0)?, Basis::of(r2)?.reversed())?;
    let (d, b) = one_basis(Basis::of(r3)?.reversed(), Basis::of(r1)?)?;
    let (gu, gv) = (a.greville(), d.greville());
    let (Some(&p00), Some(&p10), Some(&p01), Some(&p11)) = (a.c.first(), a.c.last(), c.c.first(), c.c.last()) else {
        return decline("a Coons rail has no control points");
    };
    let mut ctrl = Vec::with_capacity(a.c.len());
    for ((&ai, &ci), &u) in a.c.iter().zip(&c.c).zip(&gu) {
        let row = d.c.iter().zip(&b.c).zip(&gv).map(|((&dj, &bj), &v)| {
            let ruled_v = ai.lerp(ci, v);
            let ruled_u = dj.lerp(bj, u);
            let corners = p00.lerp(p10, u).lerp(p01.lerp(p11, u), v);
            ruled_v + ruled_u - corners
        });
        ctrl.push(row.collect());
    }
    let deg = |p: usize| u32::try_from(p).unwrap_or(u32::MAX);
    Ok(Patch::Bspline { degree: [deg(a.p), deg(d.p)], knots: [a.k, d.k], ctrl, weights: None })
}

/// `b` with face `f` replaced by the Coons patch of `rails`, named under `feature`; see [`coons`]
/// and [`replace_face`] for what is declined.
pub fn fill_face(b: &Brep, f: FaceId, rails: &[Rail], feature: &str) -> Result<Brep> {
    replace_face(b, f, &coons(rails)?, feature)
}

/// A clamped B-spline rail with a positive weight on each control point: a conic arc, among
/// others.
#[derive(Clone, Debug)]
pub struct RationalRail {
    pub degree: u32,
    pub knots: Vec<f64>,
    pub ctrl: Vec<Point3>,
    pub weights: Vec<f64>,
}

/// The ruled patch from `apex` to `rail`, `(1 − v)·apex + v·rail(u)`, exactly: the net's v = 0 row
/// is the apex repeated with the rail's weights, its v = 1 row the rail, so in homogeneous form
/// each column is the line from `w_i·apex` to `w_i·P_i` and the quotient is the straight line from
/// the apex to the rail's point. Rows along u (the rail), degree one in v; the v = 0 side is a
/// pole. A cone over a circular arc is one. Declines a rail that is not a clamped B-spline, and a
/// weight that is not positive.
pub fn ruled_to_point(apex: Point3, rail: &RationalRail) -> Result<Patch> {
    let b = Basis::of(&Rail { degree: rail.degree, knots: rail.knots.clone(), ctrl: rail.ctrl.clone() })?;
    if rail.weights.len() != rail.ctrl.len() || rail.weights.iter().any(|&w| !(w.is_finite() && w > 0.0)) {
        return decline("a ruled patch's rail needs one positive weight per control point");
    }
    let ctrl = rail.ctrl.iter().map(|&q| vec![apex, q]).collect();
    let weights = rail.weights.iter().map(|&w| vec![w, w]).collect();
    Ok(Patch::Bspline { degree: [rail.degree, 1], knots: [b.k, vec![0.0, 0.0, 1.0, 1.0]], ctrl, weights: Some(weights) })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::NurbsSurface;
    use crate::math::{Frame, Vec3};

    fn p(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    fn bez(pts: &[Point3]) -> Rail {
        let n = pts.len();
        Rail { degree: u32::try_from(n - 1).unwrap(), knots: std::iter::repeat_n(0.0, n).chain(std::iter::repeat_n(1.0, n)).collect(), ctrl: pts.to_vec() }
    }

    fn surface(patch: &Patch) -> NurbsSurface {
        let Patch::Bspline { degree, knots, ctrl, .. } = patch else { panic!("a net") };
        let (nu, nv) = (ctrl.len(), ctrl[0].len());
        let d = |x: u32| usize::try_from(x).unwrap();
        NurbsSurface::new((d(degree[0]), d(degree[1])), (knots[0].clone(), knots[1].clone()), (nu, nv), ctrl.iter().flatten().copied().collect(), None).unwrap()
    }

    fn top_of(b: &Brep, z: f64) -> FaceId {
        b.face_ids().find(|&g| (crate::measure::face_bbox(b, g).min.z - z).abs() < 1e-9 && (crate::measure::face_bbox(b, g).max.z - z).abs() < 1e-9).unwrap()
    }

    fn filled(rails: &[Rail]) -> Brep {
        let b = crate::primitive::block(&Frame::WORLD, Vec3::new(20.0, 20.0, 10.0), "b").unwrap();
        let r = fill_face(&b, top_of(&b, 10.0), rails, "f").unwrap();
        assert!(crate::check::check(&r).is_empty(), "{:?}", crate::check::check(&r));
        r
    }

    #[test]
    fn four_lines_make_the_hyperbolic_paraboloid() {
        // The skew quadrilateral over [0, 20]² rising to 18 at (20, 20): the Coons patch is
        // z = 10 + 8·(x/20)·(y/20) = 10 + xy/50, so V = 20·20·10 + ∫∫ xy/50 = 4000 + 800.
        let q = [p(0.0, 0.0, 10.0), p(20.0, 0.0, 10.0), p(20.0, 20.0, 18.0), p(0.0, 20.0, 10.0)];
        let rails: Vec<Rail> = (0..4).map(|i| bez(&[q[i], q[(i + 1) % 4]])).collect();
        let s = surface(&coons(&rails).unwrap());
        let at = s.eval(0.25, 0.75);
        assert!(at.dist(p(5.0, 15.0, 10.0 + 75.0 / 50.0)) <= 1e-12, "{at:?}");
        let v = crate::measure::volume(&filled(&rails));
        assert!((v - 4800.0).abs() <= 1e-9 * 4800.0, "{v}");
    }

    #[test]
    fn four_arcs_raise_the_patch_by_the_mean_of_their_bumps() {
        // Over [0, 20]² at height 10: a quadratic arc whose middle control point is d above its
        // chord bumps by 2u(1 − u)·d, d/2 at its middle and d/3 on average. The Coons patch is
        // 10 + Σ (blend · bump), so its middle is 10 + Σd/4 and V = 400·(10 + Σd/6). The left
        // rail is a line, elevated to meet the quadratic right one. Σd = 6 − 3 + 3 + 0.
        let rails = [
            bez(&[p(0.0, 0.0, 10.0), p(10.0, 0.0, 16.0), p(20.0, 0.0, 10.0)]),
            bez(&[p(20.0, 0.0, 10.0), p(20.0, 10.0, 7.0), p(20.0, 20.0, 10.0)]),
            bez(&[p(20.0, 20.0, 10.0), p(10.0, 20.0, 13.0), p(0.0, 20.0, 10.0)]),
            bez(&[p(0.0, 20.0, 10.0), p(0.0, 0.0, 10.0)]),
        ];
        let s = surface(&coons(&rails).unwrap());
        let mid = s.eval(0.5, 0.5);
        assert!(mid.dist(p(10.0, 10.0, 11.5)) <= 1e-12, "{mid:?}");
        let v = crate::measure::volume(&filled(&rails));
        assert!((v - 4400.0).abs() <= 1e-9 * 4400.0, "{v}");
    }

    #[test]
    fn a_two_span_rail_gives_its_knot_to_the_opposite_one() {
        // The bottom rail a quadratic on knots 0 0 0 ½ 1 1 1, its control points at the Greville
        // abscissae (x = 20u exactly), lifted [0, 3, 3, 0]: its mean lift is
        // Σ c_i·(k_{i+3} − k_i)/3 = 3·(1 + 1)/3 = 2. The top is a flat quadratic Bézier, which takes
        // the knot ½. V = 400·(10 + 2/2).
        let bottom = Rail { degree: 2, knots: vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0], ctrl: vec![p(0.0, 0.0, 10.0), p(5.0, 0.0, 13.0), p(15.0, 0.0, 13.0), p(20.0, 0.0, 10.0)] };
        let rails = [
            bottom,
            bez(&[p(20.0, 0.0, 10.0), p(20.0, 20.0, 10.0)]),
            bez(&[p(20.0, 20.0, 10.0), p(10.0, 20.0, 10.0), p(0.0, 20.0, 10.0)]),
            bez(&[p(0.0, 20.0, 10.0), p(0.0, 0.0, 10.0)]),
        ];
        let patch = coons(&rails).unwrap();
        let Patch::Bspline { ctrl, knots, .. } = &patch else { panic!("a net") };
        assert_eq!((ctrl.len(), ctrl[0].len()), (4, 2));
        assert_eq!(knots[0], vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0]);
        let v = crate::measure::volume(&filled(&rails));
        assert!((v - 4400.0).abs() <= 1e-9 * 4400.0, "{v}");
    }

    #[test]
    fn a_point_ruled_to_a_quarter_circle_is_a_cone() {
        // Apex (0, 0, 6) over the quarter circle of radius 2 in z = 0 (weights 1, √½, 1): the
        // cone x² + y² = (2·(6 − z)/6)², so at v the point is at height 6(1 − v) and radius 2v,
        // and every point is on the cone for every u.
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let rail = RationalRail { degree: 2, knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], ctrl: vec![p(2.0, 0.0, 0.0), p(2.0, 2.0, 0.0), p(0.0, 2.0, 0.0)], weights: vec![1.0, w, 1.0] };
        let patch = ruled_to_point(p(0.0, 0.0, 6.0), &rail).unwrap();
        let Patch::Bspline { degree, knots, ctrl, weights } = &patch else { panic!("a net") };
        let d = |x: u32| usize::try_from(x).unwrap();
        let wf: Vec<f64> = weights.as_ref().unwrap().iter().flatten().copied().collect();
        let s = NurbsSurface::new((d(degree[0]), d(degree[1])), (knots[0].clone(), knots[1].clone()), (ctrl.len(), 2), ctrl.iter().flatten().copied().collect(), Some(wf)).unwrap();
        for i in 0..=8 {
            for j in 0..=4 {
                let (u, v) = (f64::from(i) / 8.0, f64::from(j) / 4.0);
                let q = s.eval(u, v);
                let r = (q.x * q.x + q.y * q.y).sqrt();
                assert!((q.z - 6.0 * (1.0 - v)).abs() <= 1e-12, "{q:?}");
                assert!((r - 2.0 * v).abs() <= 1e-12, "{q:?} at {u} {v}");
                assert!(q.x >= -1e-12 && q.y >= -1e-12);
            }
        }
        // a weight that is not positive
        let bad = RationalRail { weights: vec![1.0, 0.0, 1.0], ..rail };
        assert!(matches!(ruled_to_point(p(0.0, 0.0, 6.0), &bad), Err(Error::Unsupported(_))));
    }

    #[test]
    fn it_declines_what_it_cannot_blend() {
        let q = [p(0.0, 0.0, 10.0), p(20.0, 0.0, 10.0), p(20.0, 20.0, 10.0), p(0.0, 20.0, 10.0)];
        let lines: Vec<Rail> = (0..4).map(|i| bez(&[q[i], q[(i + 1) % 4]])).collect();
        // three rails
        assert!(matches!(coons(&lines[..3]), Err(Error::Unsupported(_))));
        // a chain that does not close
        let mut open = lines.clone();
        open[3] = bez(&[q[3], p(0.0, 1.0, 10.0)]);
        assert!(matches!(coons(&open), Err(Error::Unsupported(_))));
        // a two-span polyline opposite a quadratic: the lower degree has more than one span
        let mut mixed = lines.clone();
        mixed[0] = Rail { degree: 1, knots: vec![0.0, 0.0, 0.5, 1.0, 1.0], ctrl: vec![q[0], p(10.0, 0.0, 10.0), q[1]] };
        mixed[2] = bez(&[q[2], p(10.0, 20.0, 10.0), q[3]]);
        assert!(matches!(coons(&mixed), Err(Error::Unsupported(_))));
    }
}
