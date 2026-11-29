// yack: Whether a point lies inside a solid, by the parity of a ray's crossings of its exact faces. A
// Adapted from springrep@a03e8a1 src/boolean/classify.rs (MIT, (c) 2026 Springcraft, Inc.).
// Changes: moved from boolean/classify.rs to locate/classify.rs (M2.1, T1); paths only; then to yack-locate (M3 W5), paths and visibility only;
// hardening (w-h1): per-axis work runs over the three axes' values, not positions;
// w-h2: a touch a little off its contact curve is decided at the contact (side_at_contact).
//! Whether a point lies inside a solid, by the parity of a ray's crossings of its exact faces. A
//! ray that passes through an edge, grazes a surface or starts on a face is ambiguous and the next
//! direction is tried. A piece of face whose point lies on the solid's boundary, touching it, is
//! decided by the contact instead, since no ray from there has a parity.

use crate::topo::domain::{Domain, OnBoundary, Where};
use crate::intersect::{
    contact,
    csi::{ray_surface, signed_distance},
};
use crate::{
    geom::Surface,
    math::{Aabb, Point3, Vec3},
    tol,
};

/// A gap between a point of one surface and another surface that is no rounding of a touch: a
/// thousand times what evaluating both leaves at [`tol::MODEL_SIZE`], and a thousandth of the
/// tolerance.
const CLEAR: f64 = tol::LINEAR * 1e-3;

/// Directions with no simple relation to the axes or each other; each is normalised before use.
pub(crate) const DIRECTIONS: [[f64; 3]; 9] = [
    [0.5773, 0.6129, 0.5395],
    [-0.4219, 0.7064, 0.5675],
    [0.8123, -0.3311, 0.4801],
    [-0.2672, -0.5345, 0.8018],
    [0.6247, 0.2179, -0.7499],
    [-0.7064, -0.3963, -0.5857],
    [0.1302, -0.9129, 0.3869],
    [0.9411, 0.1903, -0.2793],
    [-0.3517, 0.1491, -0.9241],
];

/// Each axis's `(point, step, box low, box high)`: the per-axis view the box tests below take.
fn axes(p: Point3, d: Vec3, bb: &Aabb) -> [(f64, f64, f64, f64); 3] {
    [
        (p.x, d.x, bb.min.x, bb.max.x),
        (p.y, d.y, bb.min.y, bb.max.y),
        (p.z, d.z, bb.min.z, bb.max.z),
    ]
}

/// The span of the ray `p + t·d` inside `bb`, padded by a millionth of its size, when the ray
/// meets it ahead of `p`.
fn ray_box(p: Point3, d: Vec3, bb: &Aabb) -> Option<(f64, f64)> {
    let pad = 1e-6 * (1.0 + bb.diagonal());
    let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
    for (pk, dk, min, max) in axes(p, d, bb) {
        let (mn, mx) = (min - pad, max + pad);
        if dk.abs() < 1e-300 {
            if pk < mn || pk > mx {
                return None;
            }
            continue;
        }
        let (a, b) = ((mn - pk) / dk, (mx - pk) / dk);
        lo = lo.max(a.min(b));
        hi = hi.min(a.max(b));
    }
    (hi >= lo && hi >= 0.0).then_some((lo, hi))
}

/// The crossings of one ray, or `None` when the ray is ambiguous.
fn crossings(faces: &[(&Domain, Aabb)], p: Point3, d: Vec3) -> Option<usize> {
    let mut count = 0;
    for (dom, bb) in faces {
        let Some((lo, hi)) = ray_box(p, d, bb) else {
            continue;
        };
        for t in ray_surface(&dom.surface, p, d, hi.max(0.0)) {
            if t < lo - tol::LINEAR || t > hi + tol::LINEAR {
                continue;
            }
            let q = p + d * t;
            let near = t.abs() <= tol::LINEAR;
            let uv = match dom.locate(q) {
                Where::Outside => continue,
                Where::Inside(uv) => uv,
                // A piece within the tolerance of another solid's face is a sliver cut along that
                // face's edges, so the exact side of the hit stands for the whole piece.
                Where::Boundary if near => match dom.exact_side(q) {
                    Some(uv) => uv,
                    None => continue,
                },
                Where::Boundary => return None,
            };
            if t == 0.0 {
                return None;
            }
            if t < 0.0 {
                continue;
            }
            if dom.outward(uv).dot(d).abs() < tol::TANGENT {
                return None;
            }
            count += 1;
        }
    }
    Some(count)
}

/// Whether a piece of `surface` that touches the solid bounded by `faces` at `p`, without crossing
/// it, lies inside. A point on the solid's boundary has no parity, but every other point of the
/// piece lies on one side of it, which the contact decides: on a face, the side of it the piece's
/// surface bends to (the gap between the two surfaces); on an edge, whether the piece's tangent
/// plane, which holds the edge, runs into the wedge of material the edge's faces bound. `None` where
/// `p` touches nothing, or the contact does not decide (a corner, surfaces that osculate or cross).
pub fn touching(surface: &Surface, faces: &[(&Domain, Aabb)], p: Point3) -> Option<bool> {
    let mut on_face = Vec::new();
    let mut on_edge = Vec::new();
    for (dom, bb) in faces {
        let near_box = axes(p, Vec3::ZERO, bb)
            .iter()
            .all(|&(pk, _, min, max)| pk >= min - tol::LINEAR && pk <= max + tol::LINEAR);
        if !near_box {
            continue;
        }
        match dom.locate(p) {
            Where::Outside => {}
            Where::Boundary => match dom.boundary_at(p) {
                Some(OnBoundary::Seam) => on_face.push(*dom),
                Some(OnBoundary::Edge(along)) => on_edge.push((*dom, along)),
                _ => return None,
            },
            Where::Inside(_) => on_face.push(*dom),
        }
    }
    match (on_face.as_slice(), on_edge.as_slice()) {
        ([], []) => None,
        ([dom], []) => {
            // A piece cut where it crosses the face at a small angle lies within the tolerance
            // of it for some way, a sliver's wall between two crossings all over, and still
            // stands clear of it by more than rounding: on the side `p` stands on. Only a piece
            // that touches the face without a gap is left to how the two bend.
            let uv = dom.surface.project(p);
            let gap = (p - dom.surface.eval(uv.x, uv.y)).dot(dom.outward(uv));
            if gap.abs() > CLEAR {
                return Some(gap < 0.0);
            }
            let above = contact::side_of(surface, &dom.surface, p)
                .or_else(|| side_at_contact(surface, &dom.surface, p))?;
            Some(above == dom.reversed)
        }
        ([], &[a, b]) => in_wedge(surface, a, b, p),
        _ => None,
    }
}

/// How far from `p` the contact [`side_at_contact`] looks for may lie: a hundred times the
/// tolerance, far more than a piece cut along a touch strays from it (rounding, and a marched copy of
/// the contact within the tolerance), and far less than any feature.
const CONTACT_REACH: f64 = tol::LINEAR * 1e2;

/// The step the normals' turn is measured over: ten times the tolerance, where their difference
/// (of order the step times the curvatures' difference) still stands well clear of rounding.
const PROBE: f64 = tol::LINEAR * 10.0;

/// Gauss–Newton steps toward the contact; the normals' difference is linear in the step to first
/// order, so two or three reach it.
const CONTACT_STEPS: usize = 6;

/// Which side of `b` the surface `a` lies on near `p`, a point of `a` within rounding of `b` but a
/// little off the curve where the two touch: their normals at `p` differ by more than
/// [`tol::TANGENT`] (or their gap form there is too flat to read), so [`contact::side_of`] at `p`
/// decides nothing. The surfaces touch without crossing near `p` (they are tangent along the
/// contact, and the piece lies along it), so `a` lies on one side of `b` all along there, the side
/// the gap form gives at the contact itself: the point of `a` nearest `p` where `a`'s normal lines
/// up with `b`'s. It is found by Gauss–Newton on the normals' difference, in the one direction of
/// the tangent plane it changes along (along the contact it does not). `None` where no such point
/// lies within [`CONTACT_REACH`] of `p`, or where the form there does not decide either.
fn side_at_contact(a: &Surface, b: &Surface, p: Point3) -> Option<bool> {
    let on_a = |x: Point3| {
        let w = a.project(x);
        a.eval(w.x, w.y)
    };
    // `a`'s normal less `b`'s (taken the way `a`'s points), and `a`'s normal, at `a`'s point near `x`.
    let mismatch = |x: Point3| -> (Vec3, Vec3) {
        let (ua, ub) = (a.project(x), b.project(x));
        let (na, nb) = (a.normal(ua.x, ua.y), b.normal(ub.x, ub.y));
        let nb = if na.dot(nb) < 0.0 { -nb } else { nb };
        (na - nb, na)
    };
    let mut q = on_a(p);
    for _ in 0..CONTACT_STEPS {
        if let Some(side) = contact::side_of(a, b, q) {
            return Some(side);
        }
        let (m, na) = mismatch(q);
        let e0 = na.any_perpendicular().unit()?;
        let e1 = na.cross(e0);
        let d0 = (mismatch(on_a(q + e0 * PROBE)).0 - m) / PROBE;
        let d1 = (mismatch(on_a(q + e1 * PROBE)).0 - m) / PROBE;
        // The normal equations' matrix, and its greater eigenvalue and eigenvector: the direction
        // the normals turn apart along.
        let (g00, g01, g11) = (d0.dot(d0), d0.dot(d1), d1.dot(d1));
        let mean = 0.5 * (g00 + g11);
        let big = mean + (0.25 * (g00 - g11) * (g00 - g11) + g01 * g01).sqrt();
        if !(big.is_finite() && big > 0.0) {
            return None;
        }
        let (x0, y0, x1, y1) = (g01, big - g00, big - g11, g01);
        let (vx, vy) = if x0 * x0 + y0 * y0 >= x1 * x1 + y1 * y1 { (x0, y0) } else { (x1, y1) };
        let len = (vx * vx + vy * vy).sqrt();
        if len == 0.0 {
            return None;
        }
        let (vx, vy) = (vx / len, vy / len);
        let t = -(vx * d0.dot(m) + vy * d1.dot(m)) / big;
        q = on_a(q + (e0 * vx + e1 * vy) * t);
        if q.dist(p) > CONTACT_REACH {
            return None;
        }
    }
    contact::side_of(a, b, q)
}

/// Whether the plane tangent to `surface` at `p`, which holds the edge between faces `a` and `b`
/// of a solid, runs into the solid on both sides of the edge; `None` where it runs in on one side
/// only (it crosses the solid). Along a face it is tangent to, the gap decides that face's side.
fn in_wedge(
    surface: &Surface,
    (a, along): (&Domain, Vec3),
    (b, _): (&Domain, Vec3),
    p: Point3,
) -> Option<bool> {
    let outward = |dom: &Domain| dom.outward(dom.surface.project(p));
    let (na, nb) = (outward(a), outward(b));
    // The loops keep the material on their left, seen from outside.
    let ta = na.cross(along).unit_or_zero();
    let w = surface.project(p);
    let normal = surface.normal(w.x, w.y);
    let clear = |x: f64| x.abs() > tol::TANGENT;
    if clear(normal.dot(along)) {
        return None;
    }
    let across = normal.cross(along).unit()?;
    if !clear(ta.dot(nb)) {
        return None;
    }
    let convex = ta.dot(nb) < 0.0;
    // Whether a step along `d` enters the material behind face `dom`; along the face, the side
    // its surface bends the piece's to.
    let behind = |dom: &Domain, n: Vec3, d: Vec3| -> Option<bool> {
        let s = d.dot(n);
        if clear(s) {
            return Some(s < 0.0);
        }
        let above = contact::side_of(surface, &dom.surface, p)?;
        Some(above == dom.reversed)
    };
    let into = |d: Vec3| -> Option<bool> {
        let (ia, ib) = (behind(a, na, d)?, behind(b, nb, d)?);
        Some(if convex { ia && ib } else { ia || ib })
    };
    let (fwd, back) = (into(across)?, into(-across)?);
    if fwd == back {
        return Some(fwd);
    }
    // The plane runs into the solid on one side of the edge only. The edge was cut into the piece,
    // so the piece lies on one side, the side of `b`'s surface `p` is on: exact however near the
    // edge, where a piece thinner than twice the tolerance always is.
    let off = signed_distance(&b.surface, p) * if b.reversed { -1.0 } else { 1.0 };
    let tilt = across.dot(nb);
    if off.abs() <= 1e-3 * tol::LINEAR || !clear(tilt) {
        return None;
    }
    Some(if (tilt < 0.0) == (off < 0.0) {
        fwd
    } else {
        back
    })
}

/// Whether `p` is inside the solid bounded by `faces`, or `None` when every ray was ambiguous.
/// Every unambiguous ray gives the same parity, so the directions are tried cheapest first: by
/// how far each runs through the boxes of faces whose crossings are found by sampling.
pub fn contains(faces: &[(&Domain, Aabb)], p: Point3) -> Option<bool> {
    let sampled = |s: &Surface| {
        !matches!(
            s,
            Surface::Plane(_) | Surface::Cylinder(_) | Surface::Sphere(_) | Surface::Cone(_)
        )
    };
    let cost = |d: Vec3| -> f64 {
        faces
            .iter()
            .filter(|(dom, _)| sampled(&dom.surface))
            .filter_map(|(_, bb)| ray_box(p, d, bb))
            .map(|(lo, hi)| hi - lo.max(0.0))
            .sum()
    };
    let mut order: Vec<(f64, Vec3)> = DIRECTIONS
        .iter()
        .map(|d| {
            let d = Vec3::from_array(*d).unit_or_zero();
            (cost(d), d)
        })
        .collect();
    order.sort_by(|a, b| a.0.total_cmp(&b.0));
    order
        .into_iter()
        .find_map(|(_, d)| crossings(faces, p, d).map(|n| n % 2 == 1))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit_box() -> Aabb {
        Aabb { min: Vec3::ZERO, max: Vec3::new(1.0, 1.0, 1.0) }
    }

    use crate::{
        geom::{Plane, Torus},
        math::Frame,
    };

    fn torus(centre: Point3, major: f64, minor: f64) -> Surface {
        let frame = Frame::new(centre, Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)).unwrap();
        Surface::Torus(Torus { frame, major, minor })
    }

    #[test]
    fn a_plane_a_little_off_its_touch_with_a_torus_takes_the_touch_s_side() {
        // cnc/five-axis-dome's sliver: the plane z = 0 and the torus about the z axis through (0, 0, 2),
        // major 6, minor 2, which touches the plane along its bottom circle of radius 6. At p, 3.4e-6
        // outside that circle on the plane, the normals differ by p's offset over the minor radius,
        // 1.7e-6, more than the tangent tolerance: the form at p decides nothing. The plane lies on
        // the torus's outside there, as at (6.5, 0, 0), plainly clear of it.
        let plane = Surface::Plane(Plane { frame: Frame::WORLD });
        let tor = torus(Vec3::new(0.0, 0.0, 2.0), 6.0, 2.0);
        let p = Vec3::new(6.0 + 3.4e-6, 0.0, 0.0);
        assert_eq!(contact::side_of(&plane, &tor, p), None);
        let outside = signed_distance(&tor, Vec3::new(6.5, 0.0, 0.0)) > 0.0;
        assert_eq!(side_at_contact(&plane, &tor, p), Some(outside));
    }

    #[test]
    fn a_torus_a_little_off_its_touch_along_a_meridian_takes_the_touch_s_side() {
        // cnc/bull-nose-profile's sliver: two tori about parallel axes 12 apart at one height, minor
        // radius 1.5 each, majors 2.5 and 14.5 (= 2.5 + 12), touching along the small one's meridian
        // that faces the big one's axis' far side. A point of the small torus 1e-6 round from that
        // meridian (3.7e-6 mm off it, as far as the bench's sliver strays), part way up it: the
        // touch's side, which a point well round from it shows.
        let small = torus(Vec3::new(0.0, 0.0, 0.0), 2.5, 1.5);
        let big = torus(Vec3::new(12.0, 0.0, 0.0), 14.5, 1.5);
        let at = |u: f64, v: f64| small.eval(u, v);
        let p = at(std::f64::consts::PI + 1e-6, -0.6);
        let far = signed_distance(&big, at(std::f64::consts::PI + 0.05, -0.6));
        let got = side_at_contact(&small, &big, p);
        assert_eq!(got, Some(far > 0.0), "p {p:?}, gap at p {:e}, far gap {far:e}, side_of at p {:?}", signed_distance(&big, p), contact::side_of(&small, &big, p));
    }

    #[test]
    fn a_ray_through_a_box_spans_its_slabs() {
        let (lo, hi) = ray_box(Vec3::new(-1.0, 0.5, 0.5), Vec3::X, &unit_box()).unwrap();
        let pad = 1e-6 * (1.0 + 3f64.sqrt());
        assert!((lo - (1.0 - pad)).abs() < 1e-15 && (hi - (2.0 + pad)).abs() < 1e-15, "{lo} {hi}");
    }

    #[test]
    fn a_ray_beside_or_behind_a_box_misses_it() {
        assert_eq!(ray_box(Vec3::new(-1.0, 2.0, 0.5), Vec3::X, &unit_box()), None);
        assert_eq!(ray_box(Vec3::new(3.0, 0.5, 0.5), Vec3::X, &unit_box()), None);
    }

    #[test]
    fn a_ray_from_inside_a_box_starts_behind_its_point() {
        let (lo, hi) = ray_box(Vec3::new(0.5, 0.5, 0.5), Vec3::Z, &unit_box()).unwrap();
        assert!(lo < 0.0 && hi > 0.5, "{lo} {hi}");
    }

    #[test]
    fn no_faces_hold_nothing() {
        assert_eq!(contains(&[], Vec3::new(0.5, 0.5, 0.5)), Some(false));
        let plane = Surface::Plane(crate::geom::Plane { frame: crate::math::Frame::WORLD });
        assert_eq!(touching(&plane, &[], Vec3::ZERO), None);
    }
}
