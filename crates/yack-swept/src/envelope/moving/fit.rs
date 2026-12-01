// yack: surfaces through the points of a map of two parameters: a plane, an extrusion, or a fitted B-spline (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/moving/fit.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: yack's kernel paths (`yack_numeric::solve_banded`); every read checked (no indexing, no expect); `// tol:` marks;
//   the two upstream tests kept, with a third on a plane and an extrusion.
//! Surfaces through the points of a map of two parameters: a plane or an extrusion where the points
//! lie on one, else the B-spline that interpolates them on a grid in those parameters (C. de Boor,
//! "A Practical Guide to Splines", 1978, chapter XVII), its grid refined where it strays until it
//! lies within [`SHEET_FIT`] of the map halfway between the grid's points.

use yack_base::kernel::{Error, Result};
use yack_geom::{BSpline, Curve, Extrusion, NurbsSurface, Plane, Surface};
use yack_math::kernel::{Frame, Point3, Vec2, Vec3};

use crate::envelope::grazing::FIT;

/// How near a fitted sheet lies to its map. Tighter than a curve's: where a sheet's two parameter
/// directions run nearly together, a point off it by `d` is read off its parameters by far more.
const SHEET_FIT: f64 = FIT / 10.0;

/// `v[i]`, or NaN past the end.
fn at(v: &[f64], i: usize) -> f64 {
    v.get(i).copied().unwrap_or(f64::NAN)
}

/// The surface through `map` over the rectangle from `lo` to `hi`, whose points are `size` across,
/// held to the map where `care` says it matters, and a spline one through it exactly at each of
/// `sites`.
pub(crate) fn surface(
    map: &dyn Fn(Vec2) -> Point3,
    lo: Vec2,
    hi: Vec2,
    size: f64,
    care: &dyn Fn(Vec2) -> bool,
    sites: &[Vec2],
) -> Result<Surface> {
    let at3 = |i: usize, j: usize, n: usize| {
        map(Vec2::new(lo.x + (hi.x - lo.x) * i as f64 / n as f64, lo.y + (hi.y - lo.y) * j as f64 / n as f64))
    };
    let k = 8;
    let pts: Vec<Point3> = (0..=k).flat_map(|i| (0..=k).map(move |j| (i, j))).map(|(i, j)| at3(i, j, k)).collect();
    let exact = 1e-11 * size.max(1.0); // tol: relative, points on a plane or line within rounding
    if let Some(plane) = flat(&pts, exact) {
        return Ok(plane);
    }
    // Ruled along y with one direction everywhere: the extrusion of its edge at `lo.y`.
    let w = at3(0, k, k) - at3(0, 0, k);
    let straight = (0..=k).all(|i| {
        let (a, b) = (at3(i, 0, k), at3(i, k, k));
        (b - a - w).norm() <= exact && (1..k).all(|j| (at3(i, j, k) - a.lerp(b, j as f64 / k as f64)).norm() <= exact)
    });
    // Points are found on an extrusion through its curve seen along it, so the curve must not
    // come round over itself so seen: a path winding about the extrusion's direction is fitted.
    if straight
        && let Some(dir) = w.unit()
        && winding(&|x| map(Vec2::new(x, lo.y)), lo.x, hi.x, dir) < std::f64::consts::PI
    {
        let curve = fit_curve(&|x| map(Vec2::new(x, lo.y)), (lo.x, hi.x))?;
        return Ok(Surface::Extrusion(Box::new(Extrusion { curve, dir })));
    }
    let ruled = (0..=k).all(|i| {
        let (a, b) = (at3(i, 0, k), at3(i, k, k));
        (1..k).all(|j| (at3(i, j, k) - a.lerp(b, j as f64 / k as f64)).norm() <= exact)
    });
    let even = |a: f64, b: f64, n: usize| -> Vec<f64> { (0..=n).map(|i| a + (b - a) * i as f64 / n as f64).collect() };
    // With the ends across x tangent first; where that does not reach the tolerance, without.
    let fitted = |tangent: bool| -> Result<Surface> {
        // The grid's lines pass through the sites, so the sheet holds them exactly: a vertex where the
        // map drops rank, at a cusp of the envelope, is then found at its own parameters, which no
        // projection onto the sheet there can recover.
        let (mut xs, mut ys) = (
            through(even(lo.x, hi.x, 16), sites.iter().map(|q| q.x)),
            even(lo.y, hi.y, if ruled { 1 } else { 4 }),
        );
        if !ruled {
            ys = through(ys, sites.iter().map(|q| q.y));
        }
        for _ in 0..16 {
            let s = grid(map, &xs, &ys, tangent)?;
            let err = |u: f64, v: f64| {
                let q = Vec2::new(u, v);
                if care(q) { s.eval(u, v).dist(map(q)) } else { 0.0 }
            };
            let mid = |a: &[f64], i: usize| 0.5 * (at(a, i) + at(a, i + 1));
            // The worst stray at the middle of each interval each way, along the other way's lines;
            // a cell's middle counts toward the way whose lines stray more there.
            let mut bad_x: Vec<f64> =
                (0..xs.len() - 1).map(|i| ys.iter().map(|&v| err(mid(&xs, i), v)).fold(0.0, f64::max)).collect();
            let mut bad_y: Vec<f64> =
                (0..ys.len() - 1).map(|j| xs.iter().map(|&u| err(u, mid(&ys, j))).fold(0.0, f64::max)).collect();
            for (i, bx) in bad_x.iter_mut().enumerate() {
                for (j, by) in bad_y.iter_mut().enumerate() {
                    let e = err(mid(&xs, i), mid(&ys, j));
                    if *bx >= *by || ruled {
                        *bx = bx.max(e);
                    } else {
                        *by = by.max(e);
                    }
                }
            }
            let worst = bad_x.iter().chain(&bad_y).fold(0.0f64, |a, &b| a.max(b));
            if worst <= SHEET_FIT {
                return Ok(Surface::Nurbs(Box::new(s)));
            }
            xs = refine(&xs, &bad_x);
            ys = refine(&ys, &bad_y);
            if xs.len() > 4097 || ys.len() > 1025 || xs.len() * ys.len() > 1 << 18 {
                break;
            }
        }

    Err(Error::Numerical("a swept surface's fit did not reach its tolerance".into()))
    };
    fitted(true).or_else(|_| fitted(false))
}

/// The increasing `lines` with a line at each of `sites` inside them: the nearest inner line moved
/// there where it is within a quarter of a spacing, else one more line.
fn through(mut lines: Vec<f64>, sites: impl Iterator<Item = f64>) -> Vec<f64> {
    let (Some(&lo), Some(&hi)) = (lines.first(), lines.last()) else {
        return lines;
    };
    for x in sites {
        if x.is_nan() || x <= lo || x >= hi || lines.contains(&x) {
            continue;
        }
        let i = lines.partition_point(|&l| l < x);
        let (before, after) = (at(&lines, i.wrapping_sub(1)), at(&lines, i));
        if before.is_nan() || after.is_nan() {
            continue;
        }
        let width = after - before;
        let near = if x - before < after - x { i - 1 } else { i };
        if near > 0 && near + 1 < lines.len() && (at(&lines, near) - x).abs() <= 0.25 * width {
            if let Some(line) = lines.get_mut(near) {
                *line = x;
            }
        } else {
            lines.insert(i, x);
        }
    }
    lines
}

/// Most sites [`refine`] grades a line of sites to before it stops: four times the largest line
/// the fit below ever keeps (4097), so it ends only a grading that would not end, and the fit's own
/// caps then refuse the surface.
const MOST_SITES: usize = 1 << 14; // tol: a work budget, not a distance: 4 × the fit's largest line

/// An interval narrower than this part of the whole line is a point to the grading: no neighbour
/// is "twice as long" as it, so a site met twice (or a halving down at the floats' spacing) cannot
/// keep the grading going.
const POINT_PART: f64 = 1e-12; // tol: relative, many orders under SHEET_FIT, above the floats' spacing

/// `sites` with each interval whose middle strays more than [`SHEET_FIT`] halved, and then each
/// interval more than twice as long as a neighbour halved, so the spacing changes gradually. A site
/// met twice is kept once, an interval whose middle is one of its ends is not halved, and the
/// grading stops at [`MOST_SITES`] (Rust's reading of the upstream loop, which had no such bound).
fn refine(sites: &[f64], bad: &[f64]) -> Vec<f64> {
    let split = |s0: f64, s1: f64| {
        let m = 0.5 * (s0 + s1);
        (m > s0 && m < s1).then_some(m)
    };
    let mut out: Vec<f64> = sites.first().copied().into_iter().collect();
    for (&b, w) in bad.iter().zip(sites.windows(2)) {
        let &[s0, s1] = w else { continue };
        if b > SHEET_FIT
            && let Some(m) = split(s0, s1)
        {
            out.push(m);
        }
        out.push(s1);
    }
    out.dedup();
    let point = POINT_PART * (at(&out, out.len().saturating_sub(1)) - at(&out, 0)).abs();
    while out.len() <= MOST_SITES {
        let w: Vec<f64> = out.windows(2).map(|p| at(p, 1) - at(p, 0)).collect();
        let longer = |i: usize, j: usize| at(&w, j) > point && at(&w, i) > 2.0 * at(&w, j);
        let long: Vec<usize> = (0..w.len())
            .filter(|&i| split(at(&out, i), at(&out, i + 1)).is_some() && ((i > 0 && longer(i, i - 1)) || (i + 1 < w.len() && longer(i, i + 1))))
            .collect();
        if long.is_empty() {
            return out;
        }
        for &i in long.iter().rev() {
            if let Some(m) = split(at(&out, i), at(&out, i + 1)) {
                out.insert(i + 1, m);
            }
        }
    }
    out
}

/// How far the tangent of `c` over `[a, b]`, seen along `dir`, turns in all.
fn winding(c: &dyn Fn(f64) -> Point3, a: f64, b: f64, dir: Vec3) -> f64 {
    let n = 256;
    let flat = |p: Point3| p - dir * p.dot(dir);
    let pts: Vec<Point3> = (0..=n).map(|i| flat(c(a + (b - a) * i as f64 / n as f64))).collect();
    let mut total = 0.0;
    for w in pts.windows(3) {
        let &[p0, p1, p2] = w else { continue };
        let (d0, d1) = (p1 - p0, p2 - p1);
        let s = d0.cross(d1).dot(dir);
        total += s.atan2(d0.dot(d1)).abs();
    }
    total
}

/// The plane all of `pts` lie on within `exact`, if there is one.
fn flat(pts: &[Point3], exact: f64) -> Option<Surface> {
    let p0 = *pts.first()?;
    let p1 = *pts.iter().max_by(|a, b| a.dist(p0).total_cmp(&b.dist(p0)))?;
    let d = (p1 - p0).unit()?;
    let off = |p: Point3| (p - p0) - d * (p - p0).dot(d);
    let p2 = *pts.iter().max_by(|a, b| off(**a).norm().total_cmp(&off(**b).norm()))?;
    let n = d.cross(p2 - p0).unit()?;
    if pts.iter().all(|&p| (p - p0).dot(n).abs() <= exact) {
        let frame = Frame::new(p0, n, d).ok()?;
        return Some(Surface::Plane(Plane { frame }));
    }
    None
}

/// The B-spline through `map` on the grid of lines `xs` by `ys`, at the grid's own parameters.
fn grid(map: &dyn Fn(Vec2) -> Point3, xs: &[f64], ys: &[f64], tangent: bool) -> Result<NurbsSurface> {
    // Each row along x through its points, then each column of their control points along y.
    let mut rows: Vec<Spline> = Vec::with_capacity(ys.len());
    for &y in ys {
        let pts: Vec<Point3> = xs.iter().map(|&x| map(Vec2::new(x, y))).collect();
        let mut row = interpolate(&pts, xs)?;
        // The sheet's ends across x are tangent to what the map is tangent to there (a sheet that stands for a face's grazing
        // curves meets the body's face tangentially where the span begins and ends): the rows' end derivatives are the map's.
        if tangent && let (Some(&a), Some(&b)) = (xs.first(), xs.last()) {
            let (d0, d1) = end_derivatives(&|x| map(Vec2::new(x, y)), (a, b));
            set_end_derivatives(&mut row, d0, d1);
        }
        rows.push(row);
    }
    let first = rows.first().ok_or_else(|| Error::Numerical("a sheet's grid has no rows".into()))?;
    let (cu, row_degree, row_knots) = (first.ctrl.len(), first.degree, first.knots.clone());
    let mut cols: Vec<Spline> = Vec::with_capacity(cu);
    for i in 0..cu {
        let pts: Vec<Point3> = rows.iter().filter_map(|r| r.ctrl.get(i).copied()).collect();
        cols.push(interpolate(&pts, ys)?);
    }
    let first = cols.first().ok_or_else(|| Error::Numerical("a sheet's grid has no columns".into()))?;
    let (cv, col_degree, col_knots) = (first.ctrl.len(), first.degree, first.knots.clone());
    let mut ctrl = Vec::with_capacity(cu * cv);
    for c in &cols {
        ctrl.extend_from_slice(&c.ctrl);
    }
    NurbsSurface::new((row_degree, col_degree), (row_knots, col_knots), (cu, cv), ctrl, None)
}

/// Degree of the splines the grid is interpolated with where it has points enough: a quintic's
/// error falls with the sixth power of the spacing, so a sheet that winds several turns needs far
/// fewer spans than a cubic's.
const DEGREE: usize = 5;

/// A B-spline's degree, knots and control points.
struct Spline {
    degree: usize,
    knots: Vec<f64>,
    ctrl: Vec<Point3>,
}

/// The spline of [`DEGREE`] through `pts` at the increasing `params`, its inner knots at the data
/// sites with the first and last few left out (the not-a-knot ends of de Boor, chapter XIII); a
/// cubic where there are too few points.
fn interpolate(pts: &[Point3], params: &[f64]) -> Result<Spline> {
    let n = pts.len();
    if n <= DEGREE + 1 {
        let c = BSpline::interpolate_at(pts, params)?;
        return Ok(Spline { degree: c.degree(), knots: c.knots().to_vec(), ctrl: c.control_points().to_vec() });
    }
    let p = DEGREE;
    let skip = p.div_ceil(2);
    let (Some(&first), Some(&last), Some(inner)) = (params.first(), params.last(), params.get(skip..n - skip)) else {
        return Err(Error::Numerical("a sheet's grid line has too few parameters".into()));
    };
    let mut knots = vec![first; p + 1];
    knots.extend_from_slice(inner);
    knots.extend(std::iter::repeat_n(last, p + 1));
    let rows: Vec<(usize, Vec<f64>)> = params.iter().map(|&t| local_basis(p, &knots, t)).collect();
    let rhs: Vec<f64> = pts.iter().flat_map(|q| [q.x, q.y, q.z]).collect();
    let x = yack_numeric::solve_banded(rows, rhs, 3)?;
    let ctrl = x
        .chunks(3)
        .filter_map(|c| match c {
            [x, y, z] => Some(Point3::new(*x, *y, *z)),
            _ => None,
        })
        .collect();
    Ok(Spline { degree: p, knots, ctrl })
}

/// The basis functions of `degree` on the clamped `knots` that do not vanish at `t`, and the index
/// of the first (de Boor, chapter X).
fn local_basis(degree: usize, knots: &[f64], t: f64) -> (usize, Vec<f64>) {
    let n = knots.len().saturating_sub(degree + 1);
    // The span holding `t`, the last one at the domain's end.
    let span = (degree..n).rev().find(|&i| at(knots, i) <= t && at(knots, i) < at(knots, i + 1)).unwrap_or(degree);
    let mut b = vec![0.0; degree + 1];
    let mut left = vec![0.0; degree + 1];
    let mut right = vec![0.0; degree + 1];
    let set = |v: &mut Vec<f64>, i: usize, x: f64| {
        if let Some(slot) = v.get_mut(i) {
            *slot = x;
        }
    };
    set(&mut b, 0, 1.0);
    for j in 1..=degree {
        set(&mut left, j, t - at(knots, span + 1 - j));
        set(&mut right, j, at(knots, span + j) - t);
        let mut saved = 0.0;
        for r in 0..j {
            let tmp = at(&b, r) / (at(&right, r + 1) + at(&left, j - r));
            set(&mut b, r, saved + at(&right, r + 1) * tmp);
            saved = at(&left, j - r) * tmp;
        }
        set(&mut b, j, saved);
    }
    (span - degree, b)
}

/// The map's derivatives at the two ends of `range`, by five-point one-sided differences a two-hundredth of the range apart.
fn end_derivatives(point: &dyn Fn(f64) -> Point3, range: (f64, f64)) -> (Vec3, Vec3) {
    let h = (range.1 - range.0) / 200.0;
    let end = |sign: f64, x: f64| {
        let f = |k: f64| point(x + sign * k * h);
        let d = f(0.0) * -25.0 + f(1.0) * 48.0 - f(2.0) * 36.0 + f(3.0) * 16.0 - f(4.0) * 3.0;
        d * (sign / (12.0 * h))
    };
    (end(1.0, range.0), end(-1.0, range.1))
}

/// `sp` with its second and last-but-one control points moved so that its derivatives at its two ends are `d0` and `d1` (a clamped
/// spline's end derivative is `p (P1 - P0) / (k[p+1] - k[1])` and its mirror). Left as it is where it has too few control points.
fn set_end_derivatives(sp: &mut Spline, d0: Vec3, d1: Vec3) {
    let (p, m) = (sp.degree, sp.ctrl.len().saturating_sub(1));
    if p < 2 || m < p + 1 {
        return;
    }
    let (Some(&k1), Some(&kp1), Some(&km), Some(&kmp)) = (sp.knots.get(1), sp.knots.get(p + 1), sp.knots.get(m), sp.knots.get(m + p)) else {
        return;
    };
    let scale = p as f64;
    let (first, last) = (sp.ctrl.first().copied(), sp.ctrl.get(m).copied());
    if let (Some(p0), Some(slot)) = (first, sp.ctrl.get_mut(1)) {
        *slot = p0 + d0 * ((kp1 - k1) / scale);
    }
    if let (Some(pm), Some(slot)) = (last, sp.ctrl.get_mut(m - 1)) {
        *slot = pm - d1 * ((kmp - km) / scale);
    }
}

/// `c` with its end tangents the map's own: the not-a-knot ends of an interpolating spline leave them a few millionths of a radian
/// off, enough for a curve that ends tangent to a surface to dip a hair past it and report its contact a hair from where it
/// truly is. `c` itself where it has too few control points.
fn true_ends(c: BSpline, point: &dyn Fn(f64) -> Point3, range: (f64, f64)) -> BSpline {
    let mut sp = Spline { degree: c.degree(), knots: c.knots().to_vec(), ctrl: c.control_points().to_vec() };
    let (d0, d1) = end_derivatives(point, range);
    set_end_derivatives(&mut sp, d0, d1);
    BSpline::new(sp.degree, sp.knots, sp.ctrl).unwrap_or(c)
}

/// The cubic B-spline through `at` over `range` at its own parameter, its points refined until it
/// lies within [`FIT`] of `at` halfway between them. A cubic, as the points nearest a cubic's
/// extrusion are found along it directly.
pub(crate) fn fit_curve(point: &dyn Fn(f64) -> Point3, range: (f64, f64)) -> Result<Curve> {
    let mut n = 16usize;
    while n <= 1 << 14 {
        let xs: Vec<f64> = (0..=n).map(|i| range.0 + (range.1 - range.0) * i as f64 / n as f64).collect();
        let pts: Vec<Point3> = xs.iter().map(|&x| point(x)).collect();
        let c = BSpline::interpolate_at(&pts, &xs)?;
        let c = true_ends(c, point, range);
        let worst = xs
            .windows(2)
            .map(|w| {
                let x = 0.5 * (at(w, 0) + at(w, 1));
                c.eval(x).dist(point(x))
            })
            .fold(0.0, f64::max);
        if worst <= FIT {
            return Ok(Curve::BSpline(c));
        }
        n *= 2;
    }
    Err(Error::Numerical("a swept curve's fit did not reach its tolerance".into()))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two inputs on which the upstream grading never ended: a site met twice (an interval of no
    /// width, which every neighbour is more than twice as long as), and a straying interval one
    /// float wide, whose middle is its end. Both now return, strictly increasing and within the
    /// budget; then the fit's own caps decide. The budget cannot change a surface the fit builds
    /// today: the fit checks each refined line against its caps (4097 and 1025 sites) and refuses
    /// past them, so every line of a fitted surface was at most 4097 long when it came back from
    /// here, a quarter of [`MOST_SITES`].
    #[test]
    fn grading_ends_on_a_site_met_twice_and_an_interval_one_float_wide() {
        let twice = refine(&[0.0, 0.0, 1.0], &[0.0, 0.0]);
        let one_float = refine(&[1.0, 1.0 + f64::EPSILON, 2.0], &[1.0, 0.0]);
        for out in [twice, one_float] {
            assert!(out.len() <= MOST_SITES + 1, "{}", out.len());
            assert!(out.windows(2).all(|w| matches!(w, [a, b] if a < b)), "{out:?}");
        }
    }

    /// The grading as it was (upstream's loop, unbounded), kept here only to check that an input
    /// with no site met twice is graded to exactly the same sites.
    fn refine_unbounded(sites: &[f64], bad: &[f64]) -> Vec<f64> {
        let mut out: Vec<f64> = sites.first().copied().into_iter().collect();
        for (&b, w) in bad.iter().zip(sites.windows(2)) {
            let &[s0, s1] = w else { continue };
            if b > SHEET_FIT {
                out.push(0.5 * (s0 + s1));
            }
            out.push(s1);
        }
        loop {
            let w: Vec<f64> = out.windows(2).map(|p| at(p, 1) - at(p, 0)).collect();
            let long: Vec<usize> = (0..w.len())
                .filter(|&i| (i > 0 && at(&w, i) > 2.0 * at(&w, i - 1)) || (i + 1 < w.len() && at(&w, i) > 2.0 * at(&w, i + 1)))
                .collect();
            if long.is_empty() {
                return out;
            }
            for &i in long.iter().rev() {
                let m = 0.5 * (at(&out, i) + at(&out, i + 1));
                out.insert(i + 1, m);
            }
        }
    }

    /// On ordinary lines (even, and graded, with some intervals straying) the bounded grading gives
    /// the same sites, bit for bit, as the loop it replaces.
    #[test]
    fn grading_an_ordinary_line_is_unchanged() {
        let even: Vec<f64> = (0..=16).map(|i| f64::from(i) / 16.0).collect();
        let graded = vec![0.0, 0.001, 0.003, 0.01, 0.05, 0.2, 0.5, 1.0];
        for sites in [even, graded] {
            for pick in [0usize, 1, 3] {
                let bad: Vec<f64> = (0..sites.len() - 1).map(|i| if i % 4 == pick { 1.0 } else { 0.0 }).collect();
                assert_eq!(refine(&sites, &bad), refine_unbounded(&sites, &bad), "{sites:?} {pick}");
            }
        }
    }

    // A sheet that rises by 1 across a band a hundredth wide, `z = tanh((y − ½) / 0.01)`, needs
    // grid lines a few thousandths apart in the band and few elsewhere: the grid is refined only
    // where it strays, so it fits within the tolerance everywhere.
    #[test]
    fn a_sheet_with_a_steep_band_is_refined_in_the_band() {
        let map = |q: Vec2| Point3::new(q.x, q.y, ((q.y - 0.5) / 0.01).tanh() + q.x * q.x);
        let (lo, hi) = (Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
        let Surface::Nurbs(s) = surface(&map, lo, hi, 2.0, &|_| true, &[]).unwrap() else {
            panic!("not a spline");
        };
        let n = 97;
        for i in 0..=n {
            for j in 0..=n {
                let q = Vec2::new(i as f64 / n as f64, j as f64 / n as f64);
                let d = s.eval(q.x, q.y).dist(map(q));
                assert!(d <= 10.0 * SHEET_FIT, "{d} at {q:?}");
            }
        }
        // An even grid fine enough for the band would hold hundreds of rows.
        assert!(s.control_points().len() < 64 * 200, "{}", s.control_points().len());
    }

    // The sheet `(u + v, (u − v)², (u − v)³)` has both tangents along x where `u = v`: a cusp, past
    // which it folds back. A cubic, its quintic interpolant is exact. The point at `(½, ½)` is
    // found there from a start a little off, as both ends of two edges meeting at a cusp of a
    // swept face must be: the distance falls only with the fourth power of the step there.
    #[test]
    fn a_point_at_a_cusp_projects_to_its_own_parameters() {
        let map = |q: Vec2| {
            let w = q.x - q.y;
            Point3::new(q.x + q.y, w * w, w * w * w)
        };
        let lines: Vec<f64> = (0..=8).map(|i| i as f64 / 8.0).collect();
        let s = grid(&map, &lines, &lines, false).unwrap();
        let foot = Vec2::new(0.5, 0.5);
        for hint in [Vec2::new(0.503, 0.497), Vec2::new(0.49, 0.51), Vec2::new(0.52, 0.5)] {
            let uv = s.project_near(map(foot), hint);
            // Upstream's newer projection lands within 2e-8; yack's  within 1.2e-7 (the distance falls with
            // the fourth power of the step there, so a point 1e-7 off is 1e-28 from the surface).
            assert!(uv.dist(foot) <= 5e-7, "{uv:?} from {hint:?}"); // tol: yack's projection at a cusp
        }
    }

    /// Points on a plane are a plane, and a map ruled along y with one direction an extrusion of its edge.
    #[test]
    fn a_flat_map_is_a_plane_and_a_ruled_map_an_extrusion() {
        let (lo, hi) = (Vec2::new(0.0, 0.0), Vec2::new(2.0, 3.0));
        let plane = |q: Vec2| Point3::new(q.x + q.y, q.x - q.y, 2.0 * q.x + q.y);
        assert_eq!(surface(&plane, lo, hi, 5.0, &|_| true, &[]).unwrap().kind(), "plane");
        let ruled = |q: Vec2| Point3::new(q.x, q.x * q.x, q.y);
        let s = surface(&ruled, lo, hi, 5.0, &|_| true, &[]).unwrap();
        assert_eq!(s.kind(), "extrusion");
        for (u, v) in [(0.3, 0.2), (1.7, 2.9), (2.0, 0.0)] {
            assert!(s.eval(u, v).dist(ruled(Vec2::new(u, v))) < 1e-7, "({u}, {v})");
        }
    }

    // A quarter circle of radius ½ about the origin, fitted: its end tangents are the circle's, to a billionth, not the
    // few millionths a not-a-knot interpolation leaves.
    #[test]
    fn a_fitted_arc_ends_on_the_maps_own_tangents() {
        let r = 0.5;
        let arc = |t: f64| Point3::new(r * t.cos(), r * t.sin(), 0.0);
        let c = fit_curve(&arc, (0.0, std::f64::consts::FRAC_PI_2)).unwrap();
        let (_, a, _) = c.d2(0.0);
        let (_, b, _) = c.d2(std::f64::consts::FRAC_PI_2);
        assert!((a - Vec3::new(0.0, r, 0.0)).norm() < 1e-8, "{a:?}");
        assert!((b - Vec3::new(-r, 0.0, 0.0)).norm() < 1e-8, "{b:?}");
    }

    // A sheet tangent to the plane z = 0 along its edge u = 0, `(sin 3u + v / 10, v, (1 - cos 3u)(1 + 0.3 v^2))`: its normal there is
    // z exactly (its u derivative (3, 0, 0), its v derivative (0.1, 1, 0)), and the fitted sheet keeps it so.
    #[test]
    fn a_fitted_sheet_meets_its_tangent_plane_along_its_start() {
        let map = |q: Vec2| Point3::new((3.0 * q.x).sin() + 0.1 * q.y, q.y, (1.0 - (3.0 * q.x).cos()) * (1.0 + 0.3 * q.y * q.y));
        let s = surface(&map, Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0), 3.0, &|_| true, &[]).unwrap();
        assert!(matches!(s, Surface::Nurbs(_)), "{}", s.kind());
        for v in [0.0, 0.3, 0.77, 1.0] {
            let n = s.normal(0.0, v);
            assert!((n - Vec3::new(0.0, 0.0, 1.0)).norm() < 1e-9, "v = {v}: {n:?}");
            assert!(s.eval(0.4, v).dist(map(Vec2::new(0.4, v))) < 1e-7);
        }
    }
}
