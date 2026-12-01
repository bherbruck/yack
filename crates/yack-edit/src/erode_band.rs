// yack: an inward offset as the solid less the band within the distance of its boundary (w-h1).
//! A solid shrunk by a ball of radius `d`, where the faces' own moves cannot follow it (a neck
//! that parts, a flange that goes): the points at least `d` inside it are the solid less the band
//! of points within `d` of its boundary, `S ⊖ B_d = S ∖ (∂S ⊕ B_d)`. Every point that near the
//! boundary is that near a face's inside, an edge or a vertex, so the band is the union of a
//! two-sided slab over each face, a tube about each edge and a ball at each vertex. The boundary
//! lies strictly inside the band, so the one subtraction meets no face of the solid.
//!
//! Two kinds of solid are built: one turned about an axis (see [`crate::grow_turned`]), and one of
//! plane faces and whole cylinder walls bounded by straight edges and whole circles. Any other
//! declines.

use crate::{
    Error, Result, boolean,
    geom::{Curve, Surface},
    math::{Frame, Vec2, Vec3},
    profile::{Profile, ProfileLoop, Segment},
    sweep, tol,
    grow_turned::Naming,
    topo::{Brep, FaceId, FaceName},
};

/// `s` shrunk by `d`: every point at least `d` inside it, in as many bodies as that leaves.
///
/// Each face left is a piece of the band's inside, named for what swept it: a face's slab carries
/// that face's own names, a tube about the k-th edge `<feature>.round_e<k>`, a ball at the k-th
/// vertex `<feature>.corner_v<k>`.
pub(crate) fn erode(s: &Brep, d: f64, feature: &str) -> Result<Brep> {
    if d.is_nan() || d <= tol::LINEAR {
        return Err(Error::InvalidInput("a shrink must be positive".into()));
    }
    let band = band(s, &[], d, feature, Naming::Inner).ok_or_else(|| Error::Unsupported("a shrink by the band of a solid neither planar nor turned".into()))??;
    boolean::difference(s, &band).and_then(checked)
}

/// `b`, where the checker finds no issue in it; else a refusal listing the issues (rule 8): a
/// fallback's result is checked as it stands, after the boolean's last merges and any renames.
pub(crate) fn checked(b: Brep) -> Result<Brep> {
    let issues = crate::check::check(&b);
    if issues.is_empty() { Ok(b) } else { Err(Error::InvalidResult(issues.into_iter().map(|i| i.to_string()).collect())) }
}

/// The band within `d` of the boundary of `s`, less the slabs over `skip` (and the tubes and balls
/// that lie on those faces alone): the points within `d` of the other faces. For a solid of plane
/// faces and straight edges, or one turned about an axis; `None` for any other. A shell's wall is
/// `s` ∩ the band over its walls, `skip` its openings.
pub(crate) fn band(s: &Brep, skip: &[FaceId], d: f64, feature: &str, naming: Naming) -> Option<Result<Brep>> {
    // A turned solid keeps its turned pieces; the rest of planes and whole walls take the plane band.
    if crate::grow_turned::turned(s) {
        return Some(crate::grow_turned::turned_band(s, skip, d, feature, naming));
    }
    planar_band(s, skip, d, feature, naming)
}


/// `s` grown by `d`, where `s` has plane faces and whole cylinder walls, straight edges and whole
/// circles only (see [`planar_band`]): the solid and the band
/// within `d` of its boundary, `S ⊕ B_d = S ∪ (∂S ⊕ B_d)`. Its outside is the band's: the slabs'
/// fronts named for their faces, tubes `<feature>.round_e<k>`, balls `<feature>.corner_v<k>`.
pub(crate) fn grow(s: &Brep, d: f64, feature: &str) -> Result<Brep> {
    if d.is_nan() || d <= tol::LINEAR {
        return Err(Error::InvalidInput("a growth must be positive".into()));
    }
    let band = planar_band(s, &[], d, feature, Naming::Inner).ok_or_else(|| Error::Unsupported("a growth by the band of a solid that is not planar".into()))??;
    boolean::union(s, &band).and_then(checked)
}

/// The band within `d` of the boundary of `s` when every face is a plane or a whole cylinder wall
/// and every edge a line or a whole circle: each plane's region (holes too) extruded `d` to either
/// side, each wall's band of radii `ρ ± d` turned about its axis (clipped at the axis, which a whole
/// wall's band covers from the other side), a cylinder of radius `d` along each line, a torus of
/// tube `d` about each circle (a spindle or horn torus where the circle's radius is no more than
/// `d`) and a ball at each vertex an edge ends at. `None` where a face or an edge is of another kind.
fn planar_band(s: &Brep, skip: &[FaceId], d: f64, feature: &str, naming: Naming) -> Option<Result<Brep>> {
    let faces = s.face_ids().all(|f| match &s.face(f).surface {
        Surface::Plane(_) => true,
        Surface::Cylinder(_) => wall(s, f).is_some(),
        _ => false,
    });
    let edges = s.edge_ids().all(|e| {
        seam(s, e)
            || match &s.edge(e).curve {
                Some(Curve::Line(_)) => true,
                Some(Curve::Circle(_)) => whole(s, e),
                _ => false,
            }
    });
    if !(faces && edges) {
        return None;
    }
    Some(planar_pieces(s, skip, d, feature, naming).and_then(|pieces| {
        let refs: Vec<&Brep> = pieces.iter().collect();
        boolean::union_all(&refs)
    }))
}

/// Whether edge `e` is a seam: both its uses on one face.
fn seam(s: &Brep, e: crate::topo::EdgeId) -> bool {
    matches!(s.edge_uses(e), [a, b] if s.coedge_face(*a) == s.coedge_face(*b))
}

/// Whether edge `e` runs once all the way round its curve, from a vertex back to it.
fn whole(s: &Brep, e: crate::topo::EdgeId) -> bool {
    let x = s.edge(e);
    x.start == x.end && (x.range.1 - x.range.0).abs() >= std::f64::consts::TAU - tol::ANGULAR
}

/// A whole cylinder wall's axis point and direction, radius and the heights along the axis of its
/// two rails: a cylinder face bounded by two whole circles about its axis (and its seam). `None` for
/// any other face.
fn wall(s: &Brep, f: FaceId) -> Option<(Vec3, Vec3, f64, f64, f64)> {
    let face = s.face(f);
    let Surface::Cylinder(c) = &face.surface else { return None };
    let (o, k) = (c.frame.origin, c.frame.z);
    let mut heights: Vec<f64> = Vec::new();
    for &lp in &face.loops {
        for &co in &s.lp(lp).coedges {
            let e = s.coedge(co).edge;
            if seam(s, e) {
                continue;
            }
            let Some(Curve::Circle(r)) = &s.edge(e).curve else { return None };
            let off = r.frame.origin - o;
            let on_axis = (off - k * off.dot(k)).norm() <= tol::LINEAR;
            if !(whole(s, e) && on_axis && r.frame.z.cross(k).norm() <= tol::TANGENT && (r.radius - c.radius).abs() <= tol::LINEAR) {
                return None;
            }
            heights.push(off.dot(k));
        }
    }
    heights.sort_by(f64::total_cmp);
    heights.dedup_by(|a, b| (*a - *b).abs() <= tol::LINEAR);
    match heights.as_slice() {
        &[z0, z1] => Some((o, k, c.radius, z0, z1)),
        _ => None,
    }
}

/// The pieces of [`planar_band`].
fn planar_pieces(s: &Brep, skip: &[FaceId], d: f64, feature: &str, naming: Naming) -> Result<Vec<Brep>> {
    let mut pieces = Vec::new();
    for f in s.face_ids().filter(|f| !skip.contains(f)) {
        let piece = match wall(s, f) {
            Some(w) => wall_slab(w, d, feature)?,
            None => slab(s, f, d)?,
        };
        pieces.push(crate::grow_turned::named_all(piece, naming.of_slab(s, f, feature)));
    }
    for e in s.edge_ids() {
        if seam(s, e) || crate::grow_turned::only_on(s, e, skip) {
            continue;
        }
        let x = s.edge(e);
        let tube = match &x.curve {
            Some(Curve::Circle(c)) if c.radius > d + tol::LINEAR => yack_build::primitive::torus(&c.frame, c.radius, d, feature)?,
            // The tube reaches the circle's axis: the whole disc about the circle turned (a horn torus
            // where the radii are equal).
            Some(Curve::Circle(c)) => yack_build::spindle::spindle_torus(&c.frame, c.radius, d, feature)?,
            _ => {
                let (a, b) = (s.vertex(x.start).point, s.vertex(x.end).point);
                let along = b - a;
                let Some(dir) = along.unit() else { continue };
                yack_build::primitive::cylinder(&Frame::from_axis(a, dir)?, d, along.norm(), feature)?
            }
        };
        pieces.push(crate::grow_turned::named_all(tube, [FaceName::new(feature, format!("round_e{}", e.index()))].into()));
    }
    // A ball at each vertex a tube ends at; one only on whole circles (and seams) lies inside their
    // tori, and one whose edges' tubes are all skipped lies on the skipped faces alone.
    let ends = |v: crate::topo::VertexId| {
        s.edge_ids().filter(|&e| (s.edge(e).start == v || s.edge(e).end == v) && !seam(s, e) && !whole(s, e)).collect::<Vec<_>>()
    };
    for v in s.vertex_ids() {
        let tubes = ends(v);
        if tubes.is_empty() || (!skip.is_empty() && tubes.iter().all(|&e| crate::grow_turned::only_on(s, e, skip))) {
            continue;
        }
        let ball = yack_build::primitive::sphere(&Frame::WORLD.translated(s.vertex(v).point), d, feature)?;
        pieces.push(crate::grow_turned::named_all(ball, [FaceName::new(feature, format!("corner_v{}", v.index()))].into()));
    }
    Ok(pieces)
}

/// A whole cylinder wall's two-sided slab: radii `ρ − d` (or the axis) to `ρ + d` between its
/// rails, turned about its axis.
fn wall_slab((o, k, r, z0, z1): (Vec3, Vec3, f64, f64, f64), d: f64, feature: &str) -> Result<Brep> {
    use crate::grow_turned::Piece;
    let (r0, r1) = ((r - d).max(0.0), r + d);
    let corners = [Vec2::new(r0, z0), Vec2::new(r1, z0), Vec2::new(r1, z1), Vec2::new(r0, z1)];
    let region: Vec<Piece> = corners.iter().zip(corners.iter().cycle().skip(1)).map(|(&a, &b)| Piece::Line(a, b)).collect();
    crate::grow_turned::turn(&region, (o, k), "band", feature)
}

/// Face `f`'s region, its holes too, extruded from `d` behind it to `d` before it: its loops of
/// straight edges by their corners, a whole circle as one.
fn slab(s: &Brep, f: FaceId, d: f64) -> Result<Brep> {
    let face = s.face(f);
    let Surface::Plane(pl) = &face.surface else {
        return Err(Error::Unsupported("a band over a face that is not a plane".into()));
    };
    let fr = pl.frame;
    let local = |p: Vec3| {
        let q = p - fr.origin;
        Vec2::new(q.dot(fr.x), q.dot(fr.y))
    };
    let mut loops: Vec<ProfileLoop> = Vec::new();
    for &lp in &face.loops {
        let coedges = &s.lp(lp).coedges;
        if let [c] = coedges.as_slice()
            && let Some(Curve::Circle(circle)) = &s.edge(s.coedge(*c).edge).curve
        {
            // A loop that is one whole circle, run the way the face's loop runs it.
            let ccw = (circle.frame.z.dot(fr.z) > 0.0) != s.coedge(*c).reversed;
            let segment = Segment::Circle { center: local(circle.frame.origin), radius: circle.radius, ccw: ccw != face.reversed };
            loops.push(ProfileLoop { segments: vec![crate::named(segment, "band")] });
            continue;
        }
        // The loop's corners in turn, each coedge's start.
        let corners: Vec<Vec2> = coedges
            .iter()
            .map(|&c| {
                let co = s.coedge(c);
                let x = s.edge(co.edge);
                local(s.vertex(if co.reversed { x.end } else { x.start }).point)
            })
            .collect();
        let segments = corners
            .iter()
            .zip(corners.iter().cycle().skip(1))
            .map(|(&a, &b)| crate::named(Segment::Line { a, b }, "band"))
            .collect();
        loops.push(ProfileLoop { segments });
    }
    let profile = Profile { loops };
    sweep::extrude(&profile, &fr.translated(fr.z * -d), 2.0 * d, "band")
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used)]
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn a_band_over_all_faces_but_the_opening_is_the_wall_of_an_open_shell() {
        // A puck of radius 5, 10 tall, open at its top, walls 1 thick: the points of it within 1 of
        // its side and floor are the puck less the drum of radius 4 from z = 1 up through the
        // top, 250π − 144π. The wall's inside faces are named for the faces they line.
        let puck = yack_build::primitive::cylinder(&Frame::WORLD, 5.0, 10.0, "c").unwrap();
        let top = puck.face_ids().find(|&f| measure_z(&puck, f) > 9.9).unwrap();
        let band = band(&puck, &[top], 1.0, "w", Naming::Inner).unwrap().unwrap();
        let wall = boolean::intersection(&puck, &band).unwrap();
        let v = crate::measure::volume(&wall);
        assert!((v - 106.0 * PI).abs() < 1e-7 * v, "{v} against {}", 106.0 * PI);
        assert!(wall.face_ids().all(|f| !wall.face(f).names.is_empty()));
        assert!(wall.face_ids().any(|f| wall.face(f).names.iter().any(|n| n.face.starts_with("inner_f"))));
    }

    #[test]
    fn a_drilled_plate_grown_by_its_holes_radius_fills_the_hole_and_dimples_its_ends() {
        // brep-bench offset/drilled-plate-grown-by-its-hole: the plate [−10, 10]² × [0, 4] less the
        // hole of radius ρ = 3 along z, grown by d = ρ. The hole fills; over each end a point is
        // within d of the plate only within d of the rim, so the end dips in a dimple, the inside of
        // the horn torus about the rim, down to a cusp on the axis. Against the plate grown whole
        // (V₀, A₀, Steiner for a box), each end loses, by Pappus over the meridian half plane with
        // u = ρ − r, 2π∫₀^ρ r(d − √(d² − u²)) dr = 2π(d³/2 − πd³/4 + d³/3), and swaps its disc
        // πρ² for the dimple 2π∫₀^{π/2} (ρ − d cos t) d dt = 2πd²(π/2 − 1).
        let (a, b, c, d) = (20.0, 20.0, 4.0, 3.0);
        let plate = yack_build::primitive::block(&Frame::WORLD.translated(Vec3::new(-10.0, -10.0, 0.0)), Vec3::new(a, b, c), "p").unwrap();
        let drill = yack_build::primitive::cylinder(&Frame::WORLD.translated(Vec3::new(0.0, 0.0, -1.0)), d, 6.0, "h").unwrap();
        let drilled = boolean::difference(&plate, &drill).unwrap();
        let grown = crate::glue::offset(&drilled, d).unwrap();
        let v0 = a * b * c + 2.0 * (a * b + b * c + c * a) * d + PI * (a + b + c) * d * d + 4.0 / 3.0 * PI * d.powi(3);
        let a0 = 2.0 * (a * b + b * c + c * a) + 2.0 * PI * (a + b + c) * d + 4.0 * PI * d * d;
        let v = v0 - 2.0 * 2.0 * PI * d.powi(3) * (5.0 / 6.0 - PI / 4.0);
        let area = a0 - 2.0 * PI * d * d + 2.0 * 2.0 * PI * d * d * (PI / 2.0 - 1.0);
        let (gv, ga) = (crate::measure::volume(&grown), crate::measure::area(&grown));
        assert!((gv - v).abs() < 1e-9 * v, "{gv} against {v}");
        assert!((ga - area).abs() < 1e-9 * area, "{ga} against {area}");
        assert!(crate::check::check(&grown).is_empty());
        assert!(grown.face_ids().all(|f| !grown.face(f).names.is_empty()));
    }

    #[test]
    fn drilled_plates_grown_by_their_holes_radius_match_the_closed_form() {
        // Seeded draws of the drilled plate grown by its hole's radius: a plate a × b × c with a hole
        // of radius ρ along z anywhere at least ρ + 0.5 inside its sides, grown by d = ρ. The growth
        // is the whole plate's (Steiner for a box) with the hole filled and each end's disc of
        // radius ρ dimpled: −2π d³(5/6 − π/4) of volume and 2πd²(π/2 − 1) − πd² of area per end
        // (as in the bench case's test above; they do not depend on the plate or the place).
        let mut state: u64 = 0x9e37_79b9_7f4a_7c15;
        let mut draw = |lo: f64, hi: f64| {
            state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
            lo + (hi - lo) * ((state >> 11) as f64 / (1u64 << 53) as f64)
        };
        for _ in 0..6 {
            let d = draw(0.8, 3.0);
            let (a, b, c) = (draw(2.0 * d + 2.0, 30.0), draw(2.0 * d + 2.0, 30.0), draw(1.0, 8.0));
            let (x, y) = (draw(d + 0.5, a - d - 0.5), draw(d + 0.5, b - d - 0.5));
            let plate = yack_build::primitive::block(&Frame::WORLD, Vec3::new(a, b, c), "p").unwrap();
            let drill = yack_build::primitive::cylinder(&Frame::WORLD.translated(Vec3::new(x, y, -1.0)), d, c + 2.0, "h").unwrap();
            let drilled = boolean::difference(&plate, &drill).unwrap();
            let grown = crate::glue::offset(&drilled, d).unwrap();
            let v0 = a * b * c + 2.0 * (a * b + b * c + c * a) * d + PI * (a + b + c) * d * d + 4.0 / 3.0 * PI * d.powi(3);
            let a0 = 2.0 * (a * b + b * c + c * a) + 2.0 * PI * (a + b + c) * d + 4.0 * PI * d * d;
            let v = v0 - 2.0 * 2.0 * PI * d.powi(3) * (5.0 / 6.0 - PI / 4.0);
            let area = a0 - 2.0 * PI * d * d + 2.0 * 2.0 * PI * d * d * (PI / 2.0 - 1.0);
            let (gv, ga) = (crate::measure::volume(&grown), crate::measure::area(&grown));
            assert!((gv - v).abs() < 1e-9 * v, "{a} {b} {c} {x} {y} {d}: {gv} against {v}");
            assert!((ga - area).abs() < 1e-9 * area, "{a} {b} {c} {x} {y} {d}: {ga} against {area}");
            assert!(crate::check::check(&grown).is_empty());
            assert!(grown.face_ids().all(|f| !grown.face(f).names.is_empty()));
        }
    }

    fn measure_z(s: &Brep, f: FaceId) -> f64 {
        crate::measure::face_bbox(s, f).min.z
    }
}
