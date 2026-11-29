// yack: lofts that follow guide curves: each wall the Coons patch of a section piece, two guides and the next section's piece.
//! [`loft_guided`] and [`loft_to_point`]: a solid lofted from a section to a section (or to a
//! point), its corners running along guide curves. Between two neighbouring guides the wall is the
//! bilinearly blended Coons patch (see [`crate::coons`]) of four rails: the bottom section's edge
//! between the guides' feet, the one guide, the top section's edge between their heads, and the
//! other guide. Where the section edges are straight, the loft and corner terms of that patch
//! cancel and it is exactly the surface ruled between the two guides at equal parameter: the
//! straight segment from one guide's point to the other's, which is the wall a guided loft through
//! straight-sided sections is. A section that is a point makes its rail a pole of each wall.
//!
//! Built here: two sections (or a section and an apex) whose loops are polygons, one guide from
//! each corner, the guides' feet and heads on the corners in order. Each wall must come out as one
//! Bézier patch, which it does when every guide is one Bézier span. Anything else declines
//! (`Unsupported`), for the next rung. Faces: `start` (the first section), `end` (the second) and
//! `side_<k>` (the wall from the first section's `k`-th edge).

use crate::{
    coons::{Rail, coons},
    error::{Error, Result},
    geom::BSpline,
    math::{Frame, Point3},
    profile::{Profile, Segment},
    replace,
    tol,
    topo::{Brep, FaceName},
};
use yack_build::sewn::{Patch, sewn};

fn decline<T>(why: &str) -> Result<T> {
    Err(Error::Unsupported(format!("a guided loft: {why}")))
}

/// The corners of a section whose one loop is a polygon, in the loop's order, placed by `frame`.
fn corners(frame: &Frame, profile: &Profile) -> Result<Vec<Point3>> {
    let [outline] = profile.loops.as_slice() else {
        return decline("a section of more than one loop");
    };
    let mut out = Vec::new();
    for s in &outline.segments {
        let Segment::Line { a, .. } = &s.segment else {
            return decline("a section with a curved edge");
        };
        out.push(frame.at(a.x, a.y));
    }
    if out.len() < 3 {
        return decline("a section of fewer than three corners");
    }
    Ok(out)
}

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

/// The index of the point of `pts` within the tolerance of `p`, if one is.
fn find(pts: &[Point3], p: Point3) -> Option<usize> {
    pts.iter().position(|q| q.dist(p) <= tol::LINEAR)
}

/// The guides, each run from the bottom to the top, in the order of the bottom corners they leave
/// from, with the top corner each reaches. Declines guides that do not run from distinct bottom
/// corners, one each, to top corners in the top loop's order (either way round).
fn arranged(bottom: &[Point3], top: &[Point3], guides: &[Rail]) -> Result<Vec<(Rail, usize)>> {
    if guides.len() != bottom.len() {
        return decline("guides not one to each corner of the first section");
    }
    let mut slots: Vec<Option<(Rail, usize)>> = vec![None; bottom.len()];
    for g in guides {
        let (Some(&s), Some(&e)) = (g.ctrl.first(), g.ctrl.last()) else {
            return decline("a guide with no control points");
        };
        let (rail, foot, head) = match (find(bottom, s), find(top, e), find(bottom, e), find(top, s)) {
            (Some(i), Some(j), _, _) => (g.clone(), i, j),
            (_, _, Some(i), Some(j)) => (reversed(g), i, j),
            _ => return decline("a guide that does not run from a corner of one section to a corner of the other"),
        };
        match slots.get_mut(foot) {
            Some(slot) if slot.is_none() => *slot = Some((rail, head)),
            _ => return decline("two guides from one corner"),
        }
    }
    let arranged: Vec<(Rail, usize)> = slots.into_iter().collect::<Option<_>>().map_or_else(|| decline("a corner with no guide"), Ok)?;
    // Neighbouring feet reach neighbouring heads, all the same way round the top loop (or all at
    // the one apex).
    let n = top.len();
    if n > 1 {
        let step = |k: usize| -> Option<usize> {
            let (a, b) = (arranged.get(k)?.1, arranged.get((k + 1) % arranged.len())?.1);
            Some((b + n - a) % n)
        };
        let first = step(0);
        if !matches!(first, Some(1)) && first != Some(n - 1) || (0..arranged.len()).any(|k| step(k) != first) || n != bottom.len() {
            return decline("guides whose heads do not follow the second section's corners in order");
        }
    }
    Ok(arranged)
}

/// The wall between two neighbouring guides as one Bézier patch.
fn wall(rails: [Rail; 4]) -> Result<Patch> {
    match coons(&rails)? {
        replace::Patch::Bezier { ctrl } => Ok(Patch::Bezier { ctrl }),
        replace::Patch::Bspline { degree, ctrl, weights: None, .. } => {
            let one_span = |d: u32, n: usize| usize::try_from(d).is_ok_and(|d| d + 1 == n);
            let nu = ctrl.len();
            let nv = ctrl.first().map_or(0, Vec::len);
            if one_span(degree[0], nu) && one_span(degree[1], nv) {
                Ok(Patch::Bezier { ctrl })
            } else {
                decline("a wall of more than one span")
            }
        }
        replace::Patch::Bspline { .. } => decline("a rational wall"),
    }
}

/// The flat cap through `pts` in order.
fn cap(pts: &[Point3]) -> Result<Patch> {
    let mut boundary = Vec::new();
    for (&a, &b) in pts.iter().zip(pts.iter().cycle().skip(1)) {
        boundary.push(BSpline::new(1, vec![0.0, 0.0, 1.0, 1.0], vec![a, b])?);
    }
    Ok(Patch::PlanarFill { boundary })
}

/// The solid lofted from `bottom` to `top` (corners, or one apex) along `guides`.
fn lofted(bottom: Vec<Point3>, top: Vec<Point3>, guides: &[Rail], feature: &str) -> Result<Brep> {
    let arranged = arranged(&bottom, &top, guides)?;
    let n = bottom.len();
    let head = |j: usize| top.get(j).copied().map_or_else(|| decline("a guide's head past the corners"), Ok);
    let mut patches = Vec::new();
    let mut names = Vec::new();
    for k in 0..n {
        let (Some(&p0), Some(&p1), Some((g0, h0)), Some((g1, h1))) =
            (bottom.get(k), bottom.get((k + 1) % n), arranged.get(k), arranged.get((k + 1) % n))
        else {
            return decline("a wall past the corners");
        };
        let rails = [line(p0, p1), g1.clone(), line(head(*h1)?, head(*h0)?), reversed(g0)];
        patches.push(wall(rails)?);
        names.push(format!("side_{k}"));
    }
    // The caps run against the walls: the first section's back round its loop, the second's
    // forward from the first guide's head.
    let mut back: Vec<Point3> = bottom.clone();
    back.reverse();
    patches.push(cap(&back)?);
    names.push("start".to_string());
    if top.len() > 1 {
        let heads: Vec<Point3> = arranged.iter().map(|(_, j)| head(*j)).collect::<Result<_>>()?;
        patches.push(cap(&heads)?);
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
/// its corners following `guides`, one from each corner of the first to a corner of the second.
pub fn loft_guided(sections: &[(Frame, Profile)], guides: &[Rail], feature: &str) -> Result<Brep> {
    let [(f0, p0), (f1, p1)] = sections else {
        return decline("other than two sections");
    };
    lofted(corners(f0, p0)?, corners(f1, p1)?, guides, feature)
}

/// The solid lofted from `profile` in `frame` to the point `apex`, its corners following `guides`,
/// one from each corner to the apex. Its walls meet at the apex, a pole of each.
pub fn loft_to_point(frame: &Frame, profile: &Profile, apex: Point3, guides: &[Rail], feature: &str) -> Result<Brep> {
    lofted(corners(frame, profile)?, vec![apex], guides, feature)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        math::{Vec2, Vec3},
        measure,
        profile::NamedSegment,
    };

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
