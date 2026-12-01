// yack: through-holes widened or narrowed by re-drilling them (w-h1).
//! A through-hole's wall moved radially is the solid drilled again: the old hole filled and a new
//! one of the moved radius cut through. Moving the walls face by face cannot follow two holes
//! that widen into one another (their walls meet and part); re-drilling builds the merged opening
//! at once, the solid less the union of the new holes.
//!
//! Only holes it can re-drill exactly: each moved face a whole concave cylinder whose two rails lie
//! on plane faces square to its axis, widened (a narrowed hole would need its old one filled), its
//! axis along a coordinate axis, and no other face within reach of the new holes but those planes
//! and the other moved holes. Anything else declines.

use std::collections::BTreeMap;

use crate::{
    Error, Result, boolean,
    geom::{Curve, Surface},
    math::{Frame, Point3, Vec3},
    tol,
    topo::{Brep, FaceId},
};

/// One hole: the face of `s` that is its wall, its axis (a point and a unit direction) and its
/// span along the axis.
struct Hole {
    wall: FaceId,
    origin: Point3,
    axis: Vec3,
    span: (f64, f64),
}

/// `s` with each face of `by` (a through-hole's wall) moved that far along its outward normal, by
/// re-drilling: `None` where a face is no such hole or anything else lies in the way.
pub(crate) fn redrilled(s: &Brep, by: &BTreeMap<FaceId, f64>) -> Option<Result<Brep>> {
    let mut holes: Vec<(Hole, f64)> = Vec::new();
    let mut rails: Vec<FaceId> = Vec::new();
    for (&f, &d) in by {
        let face = s.face(f);
        let Surface::Cylinder(c) = &face.surface else { return None };
        // A hole's wall faces its axis; its outward normal points in, so a move by d sets its
        // radius to r − d.
        if !face.reversed {
            return None;
        }
        let k = c.frame.z;
        let mut ends: Vec<f64> = Vec::new();
        for &lp in &face.loops {
            for &co in &s.lp(lp).coedges {
                let e = s.coedge(co).edge;
                let x = s.edge(e);
                match &x.curve {
                    Some(Curve::Circle(circle)) => {
                        // A rail: a whole circle about the axis on a plane square to it.
                        let g = s.edge_uses(e).iter().map(|&u| s.coedge_face(u)).find(|&g| g != f)?;
                        let Surface::Plane(pl) = &s.face(g).surface else { return None };
                        if x.start != x.end || pl.frame.z.cross(k).norm() > tol::TANGENT || (circle.radius - c.radius).abs() > tol::LINEAR {
                            return None;
                        }
                        ends.push((circle.frame.origin - c.frame.origin).dot(k));
                        rails.push(g);
                    }
                    // Its seam, along the axis, used twice by the wall.
                    Some(Curve::Line(_)) if s.edge_uses(e).iter().all(|&u| s.coedge_face(u) == f) => {}
                    _ => return None,
                }
            }
        }
        let (&lo, &hi) = (ends.iter().min_by(|a, b| a.total_cmp(b))?, ends.iter().max_by(|a, b| a.total_cmp(b))?);
        if ends.len() != 2 || hi - lo <= tol::LINEAR {
            return None;
        }
        let radius = c.radius - d;
        // Widened only: the old hole then lies inside the new one, and drilling the new one is all.
        if radius < c.radius + tol::LINEAR {
            return None;
        }
        // Along a coordinate axis, so the reach test below is exact on face boxes.
        if [Vec3::X, Vec3::Y, Vec3::Z].iter().all(|a| a.cross(k).norm() > tol::TANGENT) {
            return None;
        }
        holes.push((Hole { wall: f, origin: c.frame.origin, axis: k, span: (lo, hi) }, radius));
    }
    // Nothing else may lie within reach of a new hole: every face but the holes and their rail
    // planes keeps its box clear of the new hole's span, or farther from its axis than its radius.
    let clear = s.face_ids().filter(|f| !by.contains_key(f) && !rails.contains(f)).all(|g| {
        let bb = crate::measure::face_bbox(s, g);
        holes.iter().all(|(h, r)| {
            let (lo, hi) = (bb.min - h.origin, bb.max - h.origin);
            // Along the axis, and across it in the two other coordinates: the box's nearest point.
            let (a0, a1) = (lo.dot(h.axis).min(hi.dot(h.axis)), lo.dot(h.axis).max(hi.dot(h.axis)));
            let beyond = a1 < h.span.0 - tol::LINEAR || a0 > h.span.1 + tol::LINEAR;
            let gap = |l: f64, u: f64| if l > 0.0 { l } else if u < 0.0 { -u } else { 0.0 };
            let across = [(lo.x, hi.x, h.axis.x), (lo.y, hi.y, h.axis.y), (lo.z, hi.z, h.axis.z)]
                .iter()
                .filter(|(_, _, k)| k.abs() < 0.5)
                .map(|&(l, u, _)| gap(l, u))
                .fold(0.0f64, |acc, g| acc.hypot(g));
            beyond || across > r + tol::LINEAR
        })
    });
    if !clear {
        return None;
    }
    Some(drill(s, &holes))
}

/// `s` with each hole drilled again at its new radius, through and a little past its span on
/// either side, so the bore meets the rails' planes across them and no face of `s` lies on it.
/// Each new bore's wall carries its old wall's names: it is that face moved.
fn drill(s: &Brep, holes: &[(Hole, f64)]) -> Result<Brep> {
    let mut out = s.clone();
    for (h, r) in holes {
        let len = h.span.1 - h.span.0;
        let start = h.origin + h.axis * (h.span.0 - len);
        let bore = yack_build::primitive::cylinder(&Frame::from_axis(start, h.axis)?, *r, 3.0 * len, "hole")?;
        out = boolean::difference(&out, &bore)?;
    }
    for f in out.face_ids().collect::<Vec<_>>() {
        let Surface::Cylinder(c) = &out.face(f).surface else { continue };
        let source = holes.iter().find(|(h, r)| {
            (c.radius - r).abs() <= tol::LINEAR && c.frame.z.cross(h.axis).norm() <= tol::TANGENT && (c.frame.origin - h.origin).cross(h.axis).norm() <= tol::LINEAR
        });
        if let Some((h, _)) = source {
            out.set_face_names(f, s.face(h.wall).names.clone());
        }
    }
    if out.face_ids().next().is_none() {
        return Err(Error::Unsupported("re-drilling left nothing".into()));
    }
    // Checked as it stands, after the renames (rule 8): a result with any issue is a refusal.
    let issues = crate::check::check(&out);
    if issues.is_empty() { Ok(out) } else { Err(Error::InvalidResult(issues.into_iter().map(|i| i.to_string()).collect())) }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used)]
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn two_holes_widened_until_they_merge_are_one_opening() {
        // brep-bench edit/holes-widened-until-merged: the box 40 × 30 × 8 drilled through by two
        // holes of radius 3 about (15, 15) and (25, 15), both walls moved 3 into the plate: the box
        // less the union of two discs of radius 6 whose centres are 10 apart, through its height.
        // Their lens is 2r²α − (c/2)√(4r² − c²) with α = acos(c/2r), c = 10, r = 6, so the union
        // holds U = 72(π − α) + 10√11 and runs 24(π − α) round.
        let at = |x: f64| Frame::WORLD.translated(Vec3::new(x, 15.0, -1.0));
        let plate = yack_build::primitive::block(&Frame::WORLD, Vec3::new(40.0, 30.0, 8.0), "b").unwrap();
        let left = yack_build::primitive::cylinder(&at(15.0), 3.0, 10.0, "l").unwrap();
        let right = yack_build::primitive::cylinder(&at(25.0), 3.0, 10.0, "r").unwrap();
        let drilled = boolean::difference(&boolean::difference(&plate, &left).unwrap(), &right).unwrap();
        let walls: BTreeMap<FaceId, f64> = drilled.face_ids().filter(|&f| matches!(drilled.face(f).surface, Surface::Cylinder(_))).map(|f| (f, -3.0)).collect();
        assert_eq!(walls.len(), 2);
        let wide = redrilled(&drilled, &walls).unwrap().unwrap();
        let alpha = (5.0f64 / 6.0).acos();
        let union = 72.0 * (PI - alpha) + 10.0 * 11f64.sqrt();
        let close = |got: f64, want: f64| assert!((got - want).abs() < 1e-7 * want, "{got} against {want}");
        close(crate::measure::volume(&wide), 8.0 * (1200.0 - union));
        close(crate::measure::area(&wide), 2.0 * (1200.0 - union) + 140.0 * 8.0 + 24.0 * (PI - alpha) * 8.0);
        // Every face carries a name the plate had: the bores their old walls', the rest their own.
        let known: std::collections::BTreeSet<_> = drilled.face_ids().flat_map(|f| drilled.face(f).names.clone()).collect();
        assert!(wide.face_ids().all(|f| wide.face(f).names.iter().any(|n| known.contains(n))), "a face with no name from the plate");
    }

    #[test]
    fn a_hole_narrowed_or_a_face_in_the_way_declines() {
        let plate = yack_build::primitive::block(&Frame::WORLD, Vec3::new(40.0, 30.0, 8.0), "b").unwrap();
        let hole = yack_build::primitive::cylinder(&Frame::WORLD.translated(Vec3::new(15.0, 15.0, -1.0)), 3.0, 10.0, "h").unwrap();
        let drilled = boolean::difference(&plate, &hole).unwrap();
        let wall: Vec<FaceId> = drilled.face_ids().filter(|&f| matches!(drilled.face(f).surface, Surface::Cylinder(_))).collect();
        // Narrowed: the old hole would need filling.
        assert!(redrilled(&drilled, &wall.iter().map(|&f| (f, 1.0)).collect()).is_none());
        // Widened past the plate's side (15 from the axis): another face lies in the way.
        assert!(redrilled(&drilled, &wall.iter().map(|&f| (f, -14.0)).collect()).is_none());
    }
}
