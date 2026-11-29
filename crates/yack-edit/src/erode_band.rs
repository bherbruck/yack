// yack: an inward offset as the solid less the band within the distance of its boundary (w-h1).
//! A solid shrunk by a ball of radius `d`, where the faces' own moves cannot follow it (a neck
//! that parts, a flange that goes): the points at least `d` inside it are the solid less the band
//! of points within `d` of its boundary, `S ⊖ B_d = S ∖ (∂S ⊕ B_d)`. Every point that near the
//! boundary is that near a face's inside, an edge or a vertex, so the band is the union of a
//! two-sided slab over each face, a tube about each edge and a ball at each vertex. The boundary
//! lies strictly inside the band, so the one subtraction meets no face of the solid.
//!
//! Two kinds of solid are built: one of plane faces and straight edges, and one turned about an
//! axis (see [`crate::grow_turned`]). Any other declines.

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
    let band = band(s, &[], d, feature, Naming::Source).ok_or_else(|| Error::Unsupported("a shrink by the band of a solid neither planar nor turned".into()))??;
    boolean::difference(s, &band)
}

/// The band within `d` of the boundary of `s`, less the slabs over `skip` (and the tubes and balls
/// that lie on those faces alone): the points within `d` of the other faces. For a solid of plane
/// faces and straight edges, or one turned about an axis; `None` for any other. A shell's wall is
/// `s` ∩ the band over its walls, `skip` its openings.
pub(crate) fn band(s: &Brep, skip: &[FaceId], d: f64, feature: &str, naming: Naming) -> Option<Result<Brep>> {
    if let Some(b) = planar_band(s, skip, d, feature, naming) {
        return Some(b);
    }
    crate::grow_turned::turned(s).then(|| crate::grow_turned::turned_band(s, skip, d, feature, naming))
}


/// `s` grown by `d`, where `s` has plane faces and straight edges only: the solid and the band
/// within `d` of its boundary, `S ⊕ B_d = S ∪ (∂S ⊕ B_d)`. Its outside is the band's: the slabs'
/// fronts named for their faces, tubes `<feature>.round_e<k>`, balls `<feature>.corner_v<k>`.
pub(crate) fn grow(s: &Brep, d: f64, feature: &str) -> Result<Brep> {
    if d.is_nan() || d <= tol::LINEAR {
        return Err(Error::InvalidInput("a growth must be positive".into()));
    }
    let band = planar_band(s, &[], d, feature, Naming::Source).ok_or_else(|| Error::Unsupported("a growth by the band of a solid that is not planar".into()))??;
    boolean::union(s, &band)
}

/// The band within `d` of the boundary of `s` when every face is a plane bounded by straight
/// edges: each face's polygon (with its holes) extruded `d` to either side, a cylinder of radius
/// `d` along each edge and a ball at each vertex. `None` where a face or an edge is of another kind.
fn planar_band(s: &Brep, skip: &[FaceId], d: f64, feature: &str, naming: Naming) -> Option<Result<Brep>> {
    let planar = s.face_ids().all(|f| matches!(s.face(f).surface, Surface::Plane(_)))
        && s.edge_ids().all(|e| matches!(s.edge(e).curve, Some(Curve::Line(_))));
    if !planar {
        return None;
    }
    Some(planar_pieces(s, skip, d, feature, naming).and_then(|pieces| {
        let refs: Vec<&Brep> = pieces.iter().collect();
        boolean::union_all(&refs)
    }))
}

/// The pieces of [`planar_band`].
fn planar_pieces(s: &Brep, skip: &[FaceId], d: f64, feature: &str, naming: Naming) -> Result<Vec<Brep>> {
    let mut pieces = Vec::new();
    for f in s.face_ids().filter(|f| !skip.contains(f)) {
        pieces.push(crate::grow_turned::named_all(slab(s, f, d)?, naming.of_slab(s, f, feature)));
    }
    for e in s.edge_ids() {
        if crate::grow_turned::only_on(s, e, skip) {
            continue;
        }
        let x = s.edge(e);
        let (a, b) = (s.vertex(x.start).point, s.vertex(x.end).point);
        let along = b - a;
        let Some(dir) = along.unit() else { continue };
        let frame = Frame::from_axis(a, dir)?;
        let tube = yack_build::primitive::cylinder(&frame, d, along.norm(), feature)?;
        pieces.push(crate::grow_turned::named_all(tube, [FaceName::new(feature, format!("round_e{}", e.index()))].into()));
    }
    // A vertex none of whose edges a tube is laid about lies on the skipped faces alone.
    let lone: std::collections::BTreeSet<_> = s.vertex_ids().filter(|&v| {
        !skip.is_empty()
            && s.edge_ids().filter(|&e| s.edge(e).start == v || s.edge(e).end == v).all(|e| crate::grow_turned::only_on(s, e, skip))
    }).collect();
    for v in s.vertex_ids().filter(|v| !lone.contains(v)) {
        let ball = yack_build::primitive::sphere(&Frame::WORLD.translated(s.vertex(v).point), d, feature)?;
        pieces.push(crate::grow_turned::named_all(ball, [FaceName::new(feature, format!("corner_v{}", v.index()))].into()));
    }
    Ok(pieces)
}

/// Face `f`'s polygon, its holes too, extruded from `d` behind it to `d` before it.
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
    let loops: Vec<ProfileLoop> = face
        .loops
        .iter()
        .map(|&lp| {
            // The loop's corners in turn, each coedge's start.
            let corners: Vec<Vec2> = s
                .lp(lp)
                .coedges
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
            ProfileLoop { segments }
        })
        .collect();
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

    fn measure_z(s: &Brep, f: FaceId) -> f64 {
        crate::measure::face_bbox(s, f).min.z
    }
}
