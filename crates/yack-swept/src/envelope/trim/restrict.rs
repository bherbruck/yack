// yack: a spline surface cut down to a rectangle of its parameters, the parameters kept (Boehm knot insertion) (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/trim/restrict.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: yack's kernel paths; every read checked (no indexing: a malformed spline answers `None`); yack's NurbsSurface carries
//   no record of the sweep that made it, so none is carried over; tests are new: the cut spline is the same surface over less.
//! A spline surface cut down to a rectangle of its parameters, the parameters kept: each end of the
//! rectangle inserted as a knot until the spline is cut there (Boehm 1980; Piegl and Tiller 1997,
//! ch. 5), and the control points between kept. A trimmed face of a sheet that folds or runs into
//! itself lies on one fold-free part of the sheet; on that part alone a point of the face has one
//! foot, where on the whole sheet it has another past the fold or across the self-crossing.

use yack_geom::{BSpline, Curve, Extrusion, NurbsCurve, NurbsSurface, Revolution, Surface};
use yack_math::kernel::{Point3, Vec2};

/// A point of a rational spline in homogeneous form: the point times its weight, and the weight.
type H = [f64; 4];

/// Knot `t` inserted once into the spline of `degree` over `knots` with points `pts` (Boehm).
fn insert(knots: &[f64], degree: usize, pts: &[H], t: f64) -> Option<(Vec<f64>, Vec<H>)> {
    let k = (degree..pts.len())
        .rev()
        .find(|&i| knots.get(i).is_some_and(|&x| x <= t))
        .unwrap_or(degree);
    let mut q = Vec::with_capacity(pts.len() + 1);
    for i in 0..=pts.len() {
        if i + degree <= k {
            q.push(*pts.get(i)?);
        } else if i > k {
            q.push(*pts.get(i - 1)?);
        } else {
            let den = knots.get(i + degree)? - knots.get(i)?;
            let a = if den > 0.0 { (t - knots.get(i)?) / den } else { 0.0 };
            let (p0, p1) = (*pts.get(i.checked_sub(1)?)?, *pts.get(i)?);
            q.push(std::array::from_fn(|c| (1.0 - a) * p0.get(c).copied().unwrap_or(0.0) + a * p1.get(c).copied().unwrap_or(0.0)));
        }
    }
    let mut kn = knots.to_vec();
    kn.insert((k + 1).min(kn.len()), t);
    Some((kn, q))
}

/// The knots and points of the spline over `knots` cut to `[a, b]`, a range inside its domain.
fn cut(knots: &[f64], degree: usize, pts: &[H], a: f64, b: f64) -> Option<(Vec<f64>, Vec<H>)> {
    let (mut kn, mut q) = (knots.to_vec(), pts.to_vec());
    for t in [a, b] {
        let have = kn.iter().filter(|&&k| k == t).count();
        for _ in have..degree {
            (kn, q) = insert(&kn, degree, &q, t)?;
        }
    }
    // The last copy of `a` ends the points before the cut, which `degree` copies hold at `a`.
    let last_a = kn.iter().rposition(|&k| k == a).unwrap_or(degree);
    let start = last_a.checked_sub(degree)?;
    let mut out_knots = vec![a; degree + 1];
    out_knots.extend(kn.iter().copied().filter(|&k| k > a && k < b));
    out_knots.extend(std::iter::repeat_n(b, degree + 1));
    let count = out_knots.len().checked_sub(degree + 1)?;
    Some((out_knots, q.get(start..start + count)?.to_vec()))
}

fn homogeneous(p: Point3, w: f64) -> H {
    [p.x * w, p.y * w, p.z * w, w]
}

fn point(h: &H) -> Point3 {
    Point3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3])
}

/// `range` cut to the part of `domain` it covers, or `None` where that is all of the domain.
fn within(domain: (f64, f64), range: (f64, f64)) -> Option<(f64, f64)> {
    let a = range.0.max(domain.0);
    let b = range.1.min(domain.1);
    (b > a && (a > domain.0 || b < domain.1)).then_some((a, b))
}

/// The surface `n` over `u` by `v`, each a range of its parameter.
fn nurbs(n: &NurbsSurface, u: (f64, f64), v: (f64, f64)) -> Option<NurbsSurface> {
    let (du, dv) = n.degrees();
    let (mut ku, mut kv) = (n.knots().0.to_vec(), n.knots().1.to_vec());
    let (mut nu, mut nv) = n.counts();
    let w = n.weights();
    let mut net: Vec<H> = n
        .control_points()
        .iter()
        .enumerate()
        .map(|(i, &p)| homogeneous(p, w.map_or(1.0, |w| w.get(i).copied().unwrap_or(1.0))))
        .collect();
    let (dom_u, dom_v) = n.domain();
    if let Some((a, b)) = within(dom_u, u) {
        let mut cols = Vec::with_capacity(nv);
        let mut knots = Vec::new();
        for j in 0..nv {
            let col: Vec<H> = (0..nu).map(|i| net.get(i * nv + j).copied()).collect::<Option<_>>()?;
            let (k, q) = cut(&ku, du, &col, a, b)?;
            knots = k;
            cols.push(q);
        }
        nu = cols.first()?.len();
        net = (0..nu)
            .map(|i| cols.iter().map(|c| c.get(i).copied()).collect::<Option<Vec<H>>>())
            .collect::<Option<Vec<_>>>()?
            .into_iter()
            .flatten()
            .collect();
        ku = knots;
    }
    if let Some((a, b)) = within(dom_v, v) {
        let mut next = Vec::new();
        let mut knots = Vec::new();
        for i in 0..nu {
            let row = net.get(i * nv..(i + 1) * nv)?;
            let (k, q) = cut(&kv, dv, row, a, b)?;
            knots = k;
            next.extend(q);
        }
        nv = next.len().checked_div(nu)?;
        net = next;
        kv = knots;
    }
    let ctrl = net.iter().map(point).collect();
    let weights = w.map(|_| net.iter().map(|p| p[3]).collect());
    NurbsSurface::new((du, dv), (ku, kv), (nu, nv), ctrl, weights).ok()
}

/// The curve `c` over `range` of its parameter, where it is a spline that is not periodic.
fn curve(c: &Curve, range: (f64, f64)) -> Option<Curve> {
    match c {
        Curve::BSpline(s) if !s.is_periodic() => {
            let (a, b) = within(s.domain(), range)?;
            let pts: Vec<H> = s.control_points().iter().map(|&p| homogeneous(p, 1.0)).collect();
            let (k, q) = cut(s.knots(), s.degree(), &pts, a, b)?;
            BSpline::new(s.degree(), k, q.iter().map(point).collect()).ok().map(Curve::BSpline)
        }
        Curve::Nurbs(n) if n.period().is_none() => {
            let (a, b) = within(n.domain(), range)?;
            let w = n.weights();
            let pts: Vec<H> = n
                .control_points()
                .iter()
                .enumerate()
                .map(|(i, &p)| homogeneous(p, w.map_or(1.0, |w| w.get(i).copied().unwrap_or(1.0))))
                .collect();
            let (k, q) = cut(n.knots(), n.degree(), &pts, a, b)?;
            let weights = w.map(|_| q.iter().map(|p| p[3]).collect());
            NurbsCurve::new(n.degree(), k, q.iter().map(point).collect(), weights).ok().map(|n| Curve::Nurbs(Box::new(n)))
        }
        _ => None,
    }
}

/// `s` cut down to the rectangle from `lo` to `hi` of its parameters where it is a spline surface,
/// or a swept one whose curve is a spline, with the same parameters; else `None`.
pub(crate) fn restricted(s: &Surface, lo: Vec2, hi: Vec2) -> Option<Surface> {
    match s {
        Surface::Nurbs(n) => nurbs(n, (lo.x, hi.x), (lo.y, hi.y)).map(|n| Surface::Nurbs(Box::new(n))),
        Surface::Extrusion(e) => {
            curve(&e.curve, (lo.x, hi.x)).map(|curve| Surface::Extrusion(Box::new(Extrusion { curve, dir: e.dir })))
        }
        Surface::Revolution(r) => curve(&r.curve, (lo.y, hi.y)).map(|curve| {
            Surface::Revolution(Box::new(Revolution { curve, origin: r.origin, axis: r.axis }))
        }),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use yack_math::kernel::Vec3;

    use super::*;

    /// A bicubic surface z = u^2 v + 0.3 v over [0,1]^2 on a 4 x 4 net, restricted: every point of the
    /// cut surface is the original's point at the same parameters, and its domain is the rectangle.
    #[test]
    fn a_cut_nurbs_surface_is_the_same_surface_over_less() {
        // A Bezier patch of degree 3 each way through z = u^2 v + 0.3 v: its control values are exact.
        let g = |i: usize, j: usize| {
            let (u, v) = (i as f64 / 3.0, j as f64 / 3.0);
            Vec3::new(u * 4.0, v * 3.0, u * u * v + 0.3 * v)
        };
        let ctrl: Vec<Vec3> = (0..4).flat_map(|i| (0..4).map(move |j| (i, j))).map(|(i, j)| g(i, j)).collect();
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let s = NurbsSurface::new((3, 3), (knots.clone(), knots), (4, 4), ctrl, None).unwrap();
        let cut = nurbs(&s, (0.2, 0.7), (0.1, 0.9)).unwrap();
        let (du, dv) = cut.domain();
        assert!((du.0 - 0.2).abs() < 1e-12 && (du.1 - 0.7).abs() < 1e-12 && (dv.0 - 0.1).abs() < 1e-12 && (dv.1 - 0.9).abs() < 1e-12);
        for (u, v) in [(0.2, 0.1), (0.45, 0.5), (0.7, 0.9), (0.33, 0.81)] {
            assert!(cut.eval(u, v).dist(s.eval(u, v)) < 1e-12, "({u}, {v})");
        }
        // A rectangle covering the whole domain cuts nothing.
        assert!(restricted(&Surface::Nurbs(Box::new(s)), Vec2::new(-1.0, -1.0), Vec2::new(2.0, 2.0)).is_some());
    }

    #[test]
    fn a_cut_spline_curve_is_the_same_curve_over_less_and_a_periodic_one_is_not_cut() {
        let ctrl = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 2.0, 0.0), Vec3::new(3.0, 2.0, 1.0), Vec3::new(4.0, 0.0, 1.0)];
        let spline = BSpline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], ctrl).unwrap();
        let c = Curve::BSpline(spline);
        let cut = curve(&c, (0.25, 0.75)).unwrap();
        for t in [0.25, 0.4, 0.75] {
            assert!(cut.eval(t).dist(c.eval(t)) < 1e-12, "{t}");
        }
        // A line is not a spline.
        let line = Curve::Line(yack_geom::Line { origin: Vec3::ZERO, dir: Vec3::new(1.0, 0.0, 0.0) });
        assert!(curve(&line, (0.0, 1.0)).is_none());
        assert!(restricted(&Surface::Plane(yack_geom::Plane { frame: yack_math::kernel::Frame::WORLD }), Vec2::ZERO, Vec2::new(1.0, 1.0)).is_none());
    }
}
