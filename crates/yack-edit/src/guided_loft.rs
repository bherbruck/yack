// yack: lofts that follow guide curves: each wall the Coons patch of a section piece, two guides and the next section's piece.
//! [`loft_guided`] and [`loft_to_point`]: a solid lofted from a section to a section (or to a
//! point), its sides running along guide curves. Between two neighbouring guides the wall is the
//! bilinearly blended Coons patch (see [`crate::coons`]) of four rails: the bottom section's piece
//! between the guides' feet, the one guide, the top section's piece between their heads, and the
//! other guide. Where the section pieces are straight, the loft and corner terms of that patch
//! cancel and it is exactly the surface ruled between the two guides at equal parameter: the
//! straight segment from one guide's point to the other's, which is the wall a guided loft through
//! straight-sided sections is. A piece that is a point (two guides from one corner, or all to the
//! apex) is a pole of the wall: a flat triangle where the other piece is straight and the guides
//! are too, and where the other piece is a circular arc and the guides are the lines from the
//! point to its ends, the cone of lines from the point to the arc ([`crate::coons::ruled_to_point`],
//! exact in homogeneous form).
//!
//! Built here: two sections (or a section and an apex) of one loop each, of lines and circular
//! arcs; guides from points of the first to points of the second, in the same order round both
//! loops, each wall's pieces within one edge of its section. A wall with a curved piece is built
//! only as that cone; walls of guides of one degree and (past one span) one knot vector, as
//! [`coons`] needs. Anything else declines (`Unsupported`), for the next rung. Faces: `start` (the
//! first section), `end` (the second) and `side_<k>` (the wall from the `k`-th guide, in the order
//! round the first section).

use crate::{
    coons::{RationalRail, Rail, coons, ruled_to_point},
    error::{Error, Result},
    math::{Frame, Point3, Vec3},
    profile::{Profile, Segment},
    replace,
    tol,
    topo::{Brep, FaceName},
};
use std::f64::consts::{PI, TAU};
use yack_build::sewn::{FillCurve, Patch, sewn};

fn decline<T>(why: &str) -> Result<T> {
    Err(Error::Unsupported(format!("a guided loft: {why}")))
}

/// One edge of a section, placed in space.
#[derive(Clone, Copy, Debug)]
enum Piece {
    Line { a: Point3, b: Point3 },
    /// The arc about `centre` of `radius`, from the angle `start` through `sweep`, angles measured
    /// from `x` toward `y`.
    Arc { centre: Point3, x: Vec3, y: Vec3, radius: f64, start: f64, sweep: f64 },
}

impl Piece {
    fn at(&self, t: f64) -> Point3 {
        match *self {
            Piece::Line { a, b } => a.lerp(b, t),
            Piece::Arc { centre, x, y, radius, start, sweep } => {
                let phi = start + sweep * t;
                centre + (x * phi.cos() + y * phi.sin()) * radius
            }
        }
    }

    /// The parameter in [0, 1] of the point `p` of this piece, if it lies on it.
    fn locate(&self, p: Point3) -> Option<f64> {
        match *self {
            Piece::Line { a, b } => {
                let d = b - a;
                let t = ((p - a).dot(d) / d.dot(d)).clamp(0.0, 1.0);
                (a.lerp(b, t).dist(p) <= tol::LINEAR).then_some(t)
            }
            Piece::Arc { centre, x, y, radius, start, sweep } => {
                let q = p - centre;
                let phi = q.dot(y).atan2(q.dot(x));
                // The angle past the start, the arc's way round, in [0, 2π).
                let past = ((phi - start) * sweep.signum()).rem_euclid(TAU);
                let near_end = (past - sweep.abs()).abs() * radius <= tol::LINEAR;
                let near_start = (TAU - past) * radius <= tol::LINEAR;
                let t = if near_start { 0.0 } else if near_end { 1.0 } else { past / sweep.abs() };
                (t <= 1.0 && self.at(t).dist(p) <= tol::LINEAR).then_some(t)
            }
        }
    }
}

/// A section's loop as pieces, placed by `frame`.
fn pieces(frame: &Frame, profile: &Profile) -> Result<Vec<Piece>> {
    let [outline] = profile.loops.as_slice() else {
        return decline("a section of more than one loop");
    };
    let mut out = Vec::new();
    for s in &outline.segments {
        out.push(match s.segment {
            Segment::Line { a, b } => Piece::Line { a: frame.at(a.x, a.y), b: frame.at(b.x, b.y) },
            Segment::Arc { center, radius, start, sweep } => {
                Piece::Arc { centre: frame.at(center.x, center.y), x: frame.x, y: frame.y, radius, start, sweep }
            }
            Segment::Circle { center, radius, ccw } => Piece::Arc {
                centre: frame.at(center.x, center.y),
                x: frame.x,
                y: frame.y,
                radius,
                start: 0.0,
                sweep: if ccw { TAU } else { -TAU },
            },
            _ => return decline("a section with an edge that is neither a line nor a circular arc"),
        });
    }
    if out.is_empty() {
        return decline("an empty section");
    }
    Ok(out)
}

/// Where `p` lies round the loop `loop_`: the piece and the parameter on it, a piece's end taken
/// as the next one's start.
fn place(loop_: &[Piece], p: Point3) -> Option<(usize, f64)> {
    let n = loop_.len();
    let (i, t) = loop_.iter().enumerate().find_map(|(i, s)| Some((i, s.locate(p)?)))?;
    if t >= 1.0 - tol::ANGULAR { Some(((i + 1) % n, 0.0)) } else { Some((i, t)) }
}

/// Where a point lies round a loop: the piece and the parameter on it.
type Place = (usize, f64);

/// A guide run bottom to top, with its foot's place on the first loop and its head's on the second
/// (none at an apex).
type Guide = (Rail, Place, Option<Place>);

/// The straight rail from `a` to `b`.
fn line(a: Point3, b: Point3) -> Rail {
    Rail { degree: 1, knots: vec![0.0, 0.0, 1.0, 1.0], ctrl: vec![a, b] }
}

/// `r` run the other way.
fn reversed(r: &Rail) -> Rail {
    let (lo, hi) = (r.knots.first().copied().unwrap_or(0.0), r.knots.last().copied().unwrap_or(1.0));
    Rail {
        degree: r.degree,
        knots: r.knots.iter().rev().map(|k| lo + hi - k).collect(),
        ctrl: r.ctrl.iter().rev().copied().collect(),
    }
}

/// Whether `r` is the straight segment from its first control point to its last.
fn straight(r: &Rail) -> bool {
    let (Some(&a), Some(&b)) = (r.ctrl.first(), r.ctrl.last()) else { return false };
    r.ctrl.iter().all(|&p| {
        let d = b - a;
        let t = ((p - a).dot(d) / d.dot(d)).clamp(0.0, 1.0);
        a.lerp(b, t).dist(p) <= tol::LINEAR
    })
}

/// The piece of a section between two places on its loop, the loop's way round (`forward`) or
/// against it: a point, a straight rail, or a rational quadratic arc of at most a half turn.
enum Span {
    Point(Point3),
    Straight(Rail),
    Curved(RationalRail),
}

fn span(loop_: &[Piece], from: (usize, f64), to: (usize, f64), forward: bool) -> Result<Span> {
    let n = loop_.len();
    // Forward, the run is on `from`'s piece up to `to` (or its end, where `to` starts the next).
    let (i, t0, t1) = if forward {
        match (from, to) {
            ((i, a), (j, b)) if i == j && b >= a => (i, a, b),
            ((i, a), (j, b)) if j == (i + 1) % n && b == 0.0 => (i, a, 1.0),
            _ => return decline("a wall whose section piece runs over a corner without a guide"),
        }
    } else {
        match (from, to) {
            ((i, a), (j, b)) if i == j && b <= a => (i, a, b),
            ((i, 0.0), (j, b)) if (j + 1) % n == i => (j, 1.0, b),
            _ => return decline("a wall whose section piece runs over a corner without a guide"),
        }
    };
    let Some(&piece) = loop_.get(i) else { return decline("a place past the loop") };
    let (p, q) = (piece.at(t0), piece.at(t1));
    if p.dist(q) <= tol::LINEAR {
        return Ok(Span::Point(p));
    }
    Ok(match piece {
        Piece::Line { .. } => Span::Straight(line(p, q)),
        Piece::Arc { centre, x, y, radius, start, sweep } => {
            let (a0, a1) = (start + sweep * t0, start + sweep * t1);
            let half = 0.5 * (a1 - a0);
            if half.abs() > 0.5 * PI - tol::ANGULAR {
                return decline("a wall over more than a half turn of an arc");
            }
            let mid = 0.5 * (a0 + a1);
            let w = half.cos();
            let apex = centre + (x * mid.cos() + y * mid.sin()) * (radius / w);
            Span::Curved(RationalRail { degree: 2, knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], ctrl: vec![p, apex, q], weights: vec![1.0, w, 1.0] })
        }
    })
}

/// The wall `patch` built by the bilinear Coons patch: one Bézier patch where it is one span, else
/// the B-spline net on the guides' own knots.
fn sewn_patch(patch: replace::Patch) -> Patch {
    match patch {
        replace::Patch::Bezier { ctrl } => Patch::Bezier { ctrl },
        replace::Patch::Bspline { degree, knots, ctrl, weights } => {
            let one_span = |d: u32, n: usize| usize::try_from(d).is_ok_and(|d| d + 1 == n);
            let nu = ctrl.len();
            let nv = ctrl.first().map_or(0, Vec::len);
            if weights.is_none() && one_span(degree[0], nu) && one_span(degree[1], nv) {
                Patch::Bezier { ctrl }
            } else {
                Patch::Bspline { degree, knots, ctrl, weights }
            }
        }
    }
}

fn fill_curve(r: &Rail) -> FillCurve {
    FillCurve { degree: r.degree, knots: r.knots.clone(), ctrl: r.ctrl.clone(), weights: None }
}

fn fill_arc(r: &RationalRail) -> FillCurve {
    FillCurve { degree: r.degree, knots: r.knots.clone(), ctrl: r.ctrl.clone(), weights: Some(r.weights.clone()) }
}

/// The wall from guide `g0` to guide `g1` (each run bottom to top) over the pieces `bottom`
/// (from `g0`'s foot to `g1`'s) and `top` (from `g0`'s head to `g1`'s).
fn wall(bottom: &Span, top: &Span, g0: &Rail, g1: &Rail) -> Result<Patch> {
    match (bottom, top) {
        (Span::Straight(a), Span::Straight(c)) => Ok(sewn_patch(coons(&[a.clone(), g1.clone(), reversed(c), reversed(g0)])?)),
        (Span::Straight(a), Span::Point(p)) => {
            if straight(g0) && straight(g1) {
                // A flat triangle: the side and the two straight guides to the one point.
                Ok(Patch::PlanarFillCurves { boundary: vec![fill_curve(a), fill_curve(g1), fill_curve(&reversed(g0))] })
            } else {
                Ok(sewn_patch(coons(&[a.clone(), g1.clone(), line(*p, *p), reversed(g0)])?))
            }
        }
        (Span::Point(p), Span::Curved(arc)) if straight(g0) && straight(g1) => Ok(sewn_patch(ruled_to_point(*p, arc)?)),
        (Span::Point(_), Span::Point(_)) => decline("a wall between two guides that run together"),
        _ => decline("a wall with a curved section piece that is not a cone from a point"),
    }
}

/// The flat cap bounded by `spans` in order; points among them are skipped.
fn cap(spans: &[Span]) -> Patch {
    let boundary = spans
        .iter()
        .filter_map(|s| match s {
            Span::Point(_) => None,
            Span::Straight(r) => Some(fill_curve(r)),
            Span::Curved(r) => Some(fill_arc(r)),
        })
        .collect();
    Patch::PlanarFillCurves { boundary }
}

/// The span run the other way.
fn back(s: &Span) -> Span {
    match s {
        Span::Point(p) => Span::Point(*p),
        Span::Straight(r) => Span::Straight(reversed(r)),
        Span::Curved(r) => Span::Curved(RationalRail {
            degree: r.degree,
            knots: r.knots.iter().rev().map(|k| 1.0 - k).collect(),
            ctrl: r.ctrl.iter().rev().copied().collect(),
            weights: r.weights.iter().rev().copied().collect(),
        }),
    }
}

/// The solid lofted from the loop `bottom` to the loop `top` (or the point `apex`) along `guides`.
fn lofted(bottom: &[Piece], top: Option<&[Piece]>, apex: Option<Point3>, guides: &[Rail], feature: &str) -> Result<Brep> {
    if guides.len() < 2 {
        return decline("fewer than two guides");
    }
    // Each guide run bottom to top, with its places on the two loops.
    let mut placed: Vec<Guide> = Vec::new();
    for g in guides {
        let (Some(&s), Some(&e)) = (g.ctrl.first(), g.ctrl.last()) else {
            return decline("a guide with no control points");
        };
        let on_top = |p: Point3| -> Option<Option<(usize, f64)>> {
            match (top, apex) {
                (Some(t), _) => place(t, p).map(Some),
                (None, Some(a)) => (a.dist(p) <= tol::LINEAR).then_some(None),
                _ => None,
            }
        };
        let entry = match (place(bottom, s), on_top(e), place(bottom, e), on_top(s)) {
            (Some(f), Some(h), _, _) => (g.clone(), f, h),
            (_, _, Some(f), Some(h)) => (reversed(g), f, h),
            _ => return decline("a guide that does not run from the first section to the second"),
        };
        placed.push(entry);
    }
    let m = placed.len();
    let (nb, nt) = (bottom.len() as f64, top.map_or(1.0, |t| t.len() as f64));
    let key = |p: (usize, f64)| p.0 as f64 + p.1;
    // The guides in their order round the solid, heads going round the second loop its way
    // (`forward`) or against it. Both feet and heads advance round their loops once, so with the
    // heads' positions unwrapped next to the feet's (by the mean turn between them), the sum of the
    // two only grows along the order: sort by it, then check both go round once.
    let order = |forward: bool| -> Option<Vec<usize>> {
        let at = |k: usize| -> Option<(f64, f64)> {
            let (_, f, h) = placed.get(k)?;
            let uf = key(*f) / nb;
            let uh = h.map_or(uf, |h| if forward { key(h) / nt } else { (1.0 - key(h) / nt).rem_euclid(1.0) });
            Some((uf, uh))
        };
        let (mut c, mut s) = (0.0, 0.0);
        for k in 0..m {
            let (uf, uh) = at(k)?;
            c += (TAU * (uh - uf)).cos();
            s += (TAU * (uh - uf)).sin();
        }
        let turn = s.atan2(c) / TAU;
        let mut keyed: Vec<(f64, usize)> = (0..m)
            .map(|k| {
                let (uf, uh) = at(k)?;
                let d = (uh - uf - turn + 0.5).rem_euclid(1.0) - 0.5 + turn;
                Some((2.0 * uf + d, k))
            })
            .collect::<Option<_>>()?;
        keyed.sort_by(|x, y| x.0.total_cmp(&y.0));
        let ids: Vec<usize> = keyed.into_iter().map(|(_, k)| k).collect();
        // Feet and heads each round once, never back.
        let laps = |of: &dyn Fn(usize) -> Option<f64>| -> Option<f64> {
            let mut sum = 0.0;
            for (k, &id) in ids.iter().enumerate() {
                let next = *ids.get((k + 1) % m)?;
                sum += (of(next)? - of(id)?).rem_euclid(1.0);
            }
            Some(sum)
        };
        let feet = laps(&|k| at(k).map(|x| x.0))?;
        let heads = if top.is_some() { laps(&|k| at(k).map(|x| x.1))? } else { 1.0 };
        ((feet - 1.0).abs() <= tol::ANGULAR && (heads - 1.0).abs() <= tol::ANGULAR).then_some(ids)
    };
    let (forward, ids) = match (order(true), order(false)) {
        (Some(ids), _) => (true, ids),
        (None, Some(ids)) => (false, ids),
        _ => return decline("guides that do not go round both sections once, in one order"),
    };
    let placed: Vec<Guide> = ids.iter().filter_map(|&k| placed.get(k).cloned()).collect();
    let mut patches = Vec::new();
    let mut names = Vec::new();
    let mut bottoms = Vec::new();
    let mut tops = Vec::new();
    for k in 0..m {
        let (Some((g0, f0, h0)), Some((g1, f1, h1))) = (placed.get(k), placed.get((k + 1) % m)) else {
            return decline("a wall past the guides");
        };
        let b = span(bottom, *f0, *f1, true)?;
        let t = match (top, h0, h1) {
            (Some(t), Some(h0), Some(h1)) => span(t, *h0, *h1, forward)?,
            _ => Span::Point(apex.map_or_else(|| decline("no apex"), Ok)?),
        };
        patches.push(wall(&b, &t, g0, g1)?);
        names.push(format!("side_{k}"));
        bottoms.push(b);
        tops.push(t);
    }
    // The caps run against the walls: the first section back round its loop, the second forward.
    let start: Vec<Span> = bottoms.iter().rev().map(back).collect();
    patches.push(cap(&start));
    names.push("start".to_string());
    if top.is_some() {
        patches.push(cap(&tops));
        names.push("end".to_string());
    }
    let mut out = sewn(&patches, feature).map_err(|e| match e {
        Error::InvalidInput(m) => Error::Unsupported(format!("a guided loft: {m}")),
        e => e,
    })?;
    for f in out.face_ids().collect::<Vec<_>>() {
        let renamed = out.face(f).names.iter().find_map(|n| {
            let k: usize = n.face.strip_prefix("patch_")?.parse().ok()?;
            names.get(k).map(|name| FaceName::new(feature, name.clone()))
        });
        if let Some(name) = renamed {
            out.set_face_names(f, std::iter::once(name).collect());
        }
    }
    Ok(out)
}

/// The solid lofted from the first of two `sections` (each a profile in its frame) to the second,
/// its sides following `guides`, each from a point of the first to a point of the second.
pub fn loft_guided(sections: &[(Frame, Profile)], guides: &[Rail], feature: &str) -> Result<Brep> {
    let [(f0, p0), (f1, p1)] = sections else {
        return decline("other than two sections");
    };
    lofted(&pieces(f0, p0)?, Some(&pieces(f1, p1)?), None, guides, feature)
}

/// The solid lofted from `profile` in `frame` to the point `apex`, its sides following `guides`,
/// each from a point of the profile to the apex. Its walls meet at the apex, a pole of each.
pub fn loft_to_point(frame: &Frame, profile: &Profile, apex: Point3, guides: &[Rail], feature: &str) -> Result<Brep> {
    lofted(&pieces(frame, profile)?, None, Some(apex), guides, feature)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Vec2, measure, profile::NamedSegment};

    fn close(got: f64, want: f64) {
        assert!((got - want).abs() < 1e-9 * want.abs().max(1.0), "{got} against {want}");
    }

    fn polygon(pts: &[[f64; 2]]) -> Profile {
        let v: Vec<Vec2> = pts.iter().map(|p| Vec2::new(p[0], p[1])).collect();
        let segments = v
            .iter()
            .zip(v.iter().cycle().skip(1))
            .map(|(&a, &b)| NamedSegment::new(Segment::Line { a, b }, "e"))
            .collect();
        Profile::outline(segments)
    }

    fn bezier(ctrl: &[[f64; 3]]) -> Rail {
        let n = ctrl.len();
        let knots = std::iter::repeat_n(0.0, n).chain(std::iter::repeat_n(1.0, n)).collect();
        Rail { degree: u32::try_from(n - 1).unwrap(), knots, ctrl: ctrl.iter().map(|&[x, y, z]| Point3::new(x, y, z)).collect() }
    }

    /// A cubic Bézier's value at `t`.
    fn cubic(c: [f64; 4], t: f64) -> f64 {
        let s = 1.0 - t;
        s * s * s * c[0] + 3.0 * s * s * t * c[1] + 3.0 * s * t * t * c[2] + t * t * t * c[3]
    }

    /// ∫₀¹ f by five-point Gauss–Legendre: exact for polynomials up to degree 9.
    fn gauss(f: impl Fn(f64) -> f64) -> f64 {
        // The nodes ±x₁, ±x₂ and 0 on [−1, 1] and their weights, in closed form.
        let r = 2.0 * (10.0f64 / 7.0).sqrt();
        let (x1, x2) = ((5.0 - r).sqrt() / 3.0, (5.0 + r).sqrt() / 3.0);
        let s70 = 13.0 * 70f64.sqrt();
        let (w0, w1, w2) = (128.0 / 225.0, (322.0 + s70) / 900.0, (322.0 - s70) / 900.0);
        let pair = |x: f64| f(0.5 + 0.5 * x) + f(0.5 - 0.5 * x);
        0.5 * (w0 * f(0.5) + w1 * pair(x1) + w2 * pair(x2))
    }

    fn check(out: &Brep, faces: usize) {
        assert!(crate::check::check(out).is_empty());
        assert_eq!(out.face_ids().count(), faces);
        assert!(out.face_ids().all(|f| !out.face(f).names.is_empty()));
    }

    #[test]
    fn a_square_lofts_to_a_turned_diamond_along_straight_guides() {
        // Each corner X of the square at y = 0 runs straight to X′ of the diamond at y = 40; the
        // section at y = 40s is the quadrilateral of the points X + s(X′ − X), its walls the
        // segments between neighbouring guides at equal s. Its area is quadratic in s (the
        // shoelace of corners linear in s), so V = 40(A₀ + 4A½ + A₁)/6 by Simpson's rule, exactly.
        let a = [[10.0, 0.0, -10.0], [-10.0, 0.0, -10.0], [-10.0, 0.0, 10.0], [10.0, 0.0, 10.0]];
        let b = [[0.0, 40.0, -12.0], [-12.0, 40.0, 0.0], [0.0, 40.0, 12.0], [12.0, 40.0, 0.0]];
        let guides: Vec<Rail> = a.iter().zip(&b).map(|(p, q)| bezier(&[*p, *q])).collect();
        let foot = Frame::new(Point3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)).unwrap();
        let end = Frame::new(Point3::new(0.0, 40.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)).unwrap();
        // In these frames x is world z and y is world x.
        let square = polygon(&[[-10.0, 10.0], [-10.0, -10.0], [10.0, -10.0], [10.0, 10.0]]);
        let diamond = polygon(&[[-12.0, 0.0], [0.0, -12.0], [12.0, 0.0], [0.0, 12.0]]);
        let out = loft_guided(&[(foot, square), (end, diamond)], &guides, "l").unwrap();
        let area = |s: f64| {
            let p: Vec<[f64; 2]> = a.iter().zip(&b).map(|(p, q)| [p[0] + s * (q[0] - p[0]), p[2] + s * (q[2] - p[2])]).collect();
            let twice: f64 = p.iter().zip(p.iter().cycle().skip(1)).map(|(u, v)| u[0] * v[1] - v[0] * u[1]).sum();
            0.5 * twice.abs()
        };
        close(measure::volume(&out), 40.0 * (area(0.0) + 4.0 * area(0.5) + area(1.0)) / 6.0);
        check(&out, 6);
    }

    #[test]
    fn a_slab_lofted_on_four_cubic_guides_follows_them() {
        // The guide through the corner with x, y > 0 is the cubic Bézier (p, q, z)(t), the others its
        // mirror images, so the section at height z(t) is the rectangle 2p × 2q and the walls are
        // the segments between neighbouring guides at equal t: V = ∫₀¹ 4p q z′ dt, a polynomial of
        // degree 8 in t that five-point Gauss integrates exactly.
        let (p, q, z) = ([12.0, 18.0, 15.0, 3.0], [3.2, -2.8, 0.2, 12.2], [0.0, 8.0, 19.0, 24.0]);
        let guide = |sx: f64, sy: f64| bezier(&[0, 1, 2, 3].map(|i| [sx * p[i], sy * q[i], z[i]]));
        let guides = [guide(1.0, 1.0), guide(1.0, -1.0), guide(-1.0, 1.0), guide(-1.0, -1.0)];
        let foot = polygon(&[[-12.0, -3.2], [12.0, -3.2], [12.0, 3.2], [-12.0, 3.2]]);
        let top = polygon(&[[-3.0, -12.2], [3.0, -12.2], [3.0, 12.2], [-3.0, 12.2]]);
        let up = Frame::new(Point3::new(0.0, 0.0, 24.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let out = loft_guided(&[(Frame::WORLD, foot), (up, top)], &guides, "l").unwrap();
        let dz = |t: f64| 3.0 * ((1.0 - t) * (1.0 - t) * (z[1] - z[0]) + 2.0 * (1.0 - t) * t * (z[2] - z[1]) + t * t * (z[3] - z[2]));
        close(measure::volume(&out), gauss(|t| 4.0 * cubic(p, t) * cubic(q, t) * dz(t)));
        check(&out, 6);
    }

    #[test]
    fn a_spire_lofted_to_its_apex_closes_at_a_pole() {
        // The ridge through the corner with x, y > 0 is the cubic Bézier (g, g, z)(t) ending at the
        // apex (0, 0, 24): the section at z(t) is the square of side 2g and V = ∫₀¹ 4g² z′ dt. Each
        // wall's top rail is the apex itself, a pole of the patch.
        let (g, z) = ([9.0, 15.0, 12.0, 0.0], [0.0, 8.0, 19.0, 24.0]);
        let ridge = |sx: f64, sy: f64| bezier(&[0, 1, 2, 3].map(|i| [sx * g[i], sy * g[i], z[i]]));
        let ridges = [ridge(1.0, 1.0), ridge(-1.0, 1.0), ridge(-1.0, -1.0), ridge(1.0, -1.0)];
        let foot = polygon(&[[-9.0, -9.0], [9.0, -9.0], [9.0, 9.0], [-9.0, 9.0]]);
        let out = loft_to_point(&Frame::WORLD, &foot, Point3::new(0.0, 0.0, 24.0), &ridges, "l").unwrap();
        let dz = |t: f64| 3.0 * ((1.0 - t) * (1.0 - t) * (z[1] - z[0]) + 2.0 * (1.0 - t) * t * (z[2] - z[1]) + t * t * (z[3] - z[2]));
        close(measure::volume(&out), gauss(|t| 4.0 * cubic(g, t) * cubic(g, t) * dz(t)));
        check(&out, 5);
    }

    #[test]
    fn a_square_lofts_to_a_circle_by_triangles_and_cones() {
        // The square [−20, 20]² at z = 0 to the circle of radius 15 at z = 30: each side's flat
        // triangle to the circle's nearest point, each corner's cone of lines to the quarter circle
        // between. So the solid is the convex hull of the two, its section at z = 30t the Minkowski
        // combination (1 − t)S ⊕ tD of the square and the disc, of area
        // (1 − t)²|S| + t(1 − t)·perimeter(S)·r + t²|D| (the mixed term the square's perimeter
        // times the disc's radius): V = 30∫₀¹ that dt.
        let corner = [[20.0, -20.0], [20.0, 20.0], [-20.0, 20.0], [-20.0, -20.0]];
        let point = [[0.0, -15.0], [15.0, 0.0], [0.0, 15.0], [-15.0, 0.0]];
        let mut guides = Vec::new();
        for k in 0..4 {
            let c = corner[k];
            for p in [point[k], point[(k + 1) % 4]] {
                guides.push(bezier(&[[c[0], c[1], 0.0], [p[0], p[1], 30.0]]));
            }
        }
        let foot = polygon(&[[-20.0, -20.0], [20.0, -20.0], [20.0, 20.0], [-20.0, 20.0]]);
        let circle = Profile::outline(vec![NamedSegment::new(Segment::Circle { center: Vec2::new(0.0, 0.0), radius: 15.0, ccw: true }, "c")]);
        let up = Frame::new(Point3::new(0.0, 0.0, 30.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let out = loft_guided(&[(Frame::WORLD, foot), (up, circle)], &guides, "l").unwrap();
        let (s, perimeter, r) = (1600.0, 160.0, 15.0);
        let mean = s / 3.0 + perimeter * r / 6.0 + PI * r * r / 3.0;
        close(measure::volume(&out), 30.0 * mean);
        check(&out, 10);
    }

    #[test]
    fn a_square_tapering_as_it_twists_follows_its_spiral_guides() {
        // Each corner runs along the conical helix from 15√2 off the axis at 45° + 90°k in to 5√2,
        // turning half a turn over the height 40, its height exactly linear in the parameter: the
        // section at height z is the square of half-side 15 − z/4 turned by 4.5°·z, its walls the
        // segments between neighbouring guides at equal height. Its area (30 − z/2)² does not depend
        // on the turn: V = ∫₀⁴⁰ (30 − z/2)² dz = 40(30² + 30·10 + 10²)/3. The guides are fitted
        // within `bound` of the exact helices, so the walls are too, and V may differ by at most the
        // walls' area times that.
        let (r0, r1) = (15.0 * 2f64.sqrt(), 5.0 * 2f64.sqrt());
        let mut guides = Vec::new();
        let mut bound = 0.0_f64;
        for k in 0..4 {
            let start = (45.0 + 90.0 * f64::from(k)).to_radians();
            let fit = yack_build::helix_fit::conical_helix(
                Point3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
                r0,
                r1,
                40.0,
                start,
                0.5,
            )
            .unwrap();
            assert!(fit.axial <= tol::LINEAR && fit.radial <= tol::LINEAR && fit.angular <= tol::LINEAR);
            bound = bound.max(fit.bound);
            guides.push(Rail { degree: 5, knots: fit.knots, ctrl: fit.ctrl });
        }
        let foot = polygon(&[[-15.0, -15.0], [15.0, -15.0], [15.0, 15.0], [-15.0, 15.0]]);
        let top = polygon(&[[-5.0, -5.0], [5.0, -5.0], [5.0, 5.0], [-5.0, 5.0]]);
        let turned = Frame::new(Point3::new(0.0, 0.0, 40.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(-1.0, 0.0, 0.0)).unwrap();
        let out = loft_guided(&[(Frame::WORLD, foot), (turned, top)], &guides, "l").unwrap();
        let exact = 40.0 * (900.0 + 300.0 + 100.0) / 3.0;
        let v = measure::volume(&out);
        assert!((v - exact).abs() <= bound * measure::area(&out) + 1e-9 * exact, "{v} against {exact}");
        check(&out, 6);
    }

    #[test]
    fn guides_that_miss_the_corners_decline() {
        let foot = polygon(&[[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]]);
        let up = Frame::new(Point3::new(0.0, 0.0, 4.0), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let off = [[1.5, 1.0], [-1.0, 1.0], [-1.0, -1.0], [1.0, -1.0]].map(|[x, y]| bezier(&[[x, y, 0.0], [x, y, 4.0]]));
        let sections = [(Frame::WORLD, foot.clone()), (up, foot.clone())];
        assert!(matches!(loft_guided(&sections, &off, "l"), Err(Error::Unsupported(_))));
        // Three guides for four corners, and one guide too many: declined as well.
        assert!(matches!(loft_guided(&sections, off.get(1..).unwrap(), "l"), Err(Error::Unsupported(_))));
        let good = [[1.0, 1.0], [-1.0, 1.0], [-1.0, -1.0], [1.0, -1.0]].map(|[x, y]| bezier(&[[x, y, 0.0], [x, y, 4.0]]));
        let prism = loft_guided(&sections, &good, "l").unwrap();
        close(measure::volume(&prism), 16.0);
    }
}
