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
    let band = match planar_band(s, d, feature) {
        Some(band) => band?,
        None => crate::grow_turned::turned_band(s, d, feature)?,
    };
    boolean::difference(s, &band)
}


/// `s` grown by `d`, where `s` has plane faces and straight edges only: the solid and the band
/// within `d` of its boundary, `S ⊕ B_d = S ∪ (∂S ⊕ B_d)`. Its outside is the band's: the slabs'
/// fronts named for their faces, tubes `<feature>.round_e<k>`, balls `<feature>.corner_v<k>`.
pub(crate) fn grow(s: &Brep, d: f64, feature: &str) -> Result<Brep> {
    if d.is_nan() || d <= tol::LINEAR {
        return Err(Error::InvalidInput("a growth must be positive".into()));
    }
    let band = planar_band(s, d, feature).ok_or_else(|| Error::Unsupported("a growth by the band of a solid that is not planar".into()))??;
    boolean::union(s, &band)
}

/// The band within `d` of the boundary of `s` when every face is a plane bounded by straight
/// edges: each face's polygon (with its holes) extruded `d` to either side, a cylinder of radius
/// `d` along each edge and a ball at each vertex. `None` where a face or an edge is of another kind.
fn planar_band(s: &Brep, d: f64, feature: &str) -> Option<Result<Brep>> {
    let planar = s.face_ids().all(|f| matches!(s.face(f).surface, Surface::Plane(_)))
        && s.edge_ids().all(|e| matches!(s.edge(e).curve, Some(Curve::Line(_))));
    if !planar {
        return None;
    }
    Some(planar_pieces(s, d, feature).and_then(|pieces| {
        let refs: Vec<&Brep> = pieces.iter().collect();
        boolean::union_all(&refs)
    }))
}

/// The pieces of [`planar_band`].
fn planar_pieces(s: &Brep, d: f64, feature: &str) -> Result<Vec<Brep>> {
    let mut pieces = Vec::new();
    for f in s.face_ids() {
        pieces.push(crate::grow_turned::named_all(slab(s, f, d)?, s.face(f).names.clone()));
    }
    for e in s.edge_ids() {
        let x = s.edge(e);
        let (a, b) = (s.vertex(x.start).point, s.vertex(x.end).point);
        let along = b - a;
        let Some(dir) = along.unit() else { continue };
        let frame = Frame::from_axis(a, dir)?;
        let tube = yack_build::primitive::cylinder(&frame, d, along.norm(), feature)?;
        pieces.push(crate::grow_turned::named_all(tube, [FaceName::new(feature, format!("round_e{}", e.index()))].into()));
    }
    for v in s.vertex_ids() {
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
