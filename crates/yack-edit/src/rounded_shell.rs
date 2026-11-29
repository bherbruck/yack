// yack: the rounded shells: a wall of every point within the thickness of the solid's faces other than the open ones.
//! The rounded shells, built from the offsets and fillets this crate already has.
//!
//! Inward, the wall is every point of the solid within the thickness `t` of its faces other than
//! the open ones: the cavity is what lies farther than `t` from them. At a convex edge the faces
//! moved `t` inward meet, so the cavity's edge there is sharp, as the sharp shell's is. At a concave
//! edge the moved faces part, and the points farther than `t` from both faces and from the edge
//! itself are bounded by the cylinder of radius `t` about the old edge: the moved solid's concave
//! edge rounded at `t`, whose fillet is tangent to both moved faces with radius `t` and so has the
//! old edge for its axis (a ball's patch about a concave corner, likewise). So the cavity is the
//! sharp shell's cavity, its concave edges filleted at `t`, and where the solid has no concave edge
//! the rounded shell is the sharp one.
//!
//! Outward, the wall is every point outside a convex polyhedron within `t` of it, up to the planes
//! of the open faces: the solid grown by `t` (its faces moved out, its edges rounded, its corners
//! balls), cut at each open face's plane, less the solid.
//!
//! Each declines (`Unsupported`) outside what that reasoning covers, for the next rung to try.

use std::collections::{BTreeMap, BTreeSet};

use crate::{
    blend::{self, shaped::plane_of},
    boolean,
    error::{Error, Result},
    geom::Surface,
    math::{Point3, Vec3},
    tol,
    topo::{self, Brep, FaceId, FaceName},
};

fn thick_enough(thickness: f64) -> Result<()> {
    if thickness.is_nan() || thickness <= tol::LINEAR {
        return Err(Error::InvalidInput(
            "a shell's wall must be thicker than the tolerance".into(),
        ));
    }
    Ok(())
}

/// A step's refusal of its input, past this rung's own checks: a case the rung does not build,
/// which the next rung may.
fn declined(e: Error) -> Error {
    match e {
        Error::InvalidInput(m) => Error::Unsupported(format!("a rounded shell: {m}")),
        e => e,
    }
}

/// `s` hollowed to a wall of every point within `thickness` of its faces other than `open`, open
/// through those. The cavity's faces are `<feature>.inner`.
pub fn shell_rounded(s: &Brep, open: &[FaceId], thickness: f64, feature: &str) -> Result<Brep> {
    thick_enough(thickness)?;
    // Every point within the thickness of the walls: nothing is hollowed, and the wall is `s`.
    if cavity_depth(s, open, thickness).is_some_and(|depth| depth <= tol::LINEAR) {
        return Ok(s.clone());
    }
    if let Some(sealed) = sealed_ball(s, open, thickness, feature) {
        return sealed;
    }
    if let Some(merged) = bores_through_walls(s, open, thickness, feature) {
        return merged;
    }
    // The walls moved in, the open faces moved out so the cavity runs out through them.
    let move_of = |f: FaceId, open: &[FaceId]| if open.contains(&f) { thickness } else { -thickness };
    let by: BTreeMap<FaceId, f64> = s.face_ids().map(|f| (f, move_of(f, open))).collect();
    // A round the walls move in past its radius vanishes from the cavity: the points farther than
    // the thickness from it are those farther from the sharp edge it rounded. So the cavity is cut
    // from the solid with those rounds taken out (`base`), and the wall is the solid itself less
    // the cavity. `of` takes each face of `base` back to the face of `s` it is.
    let (base, of): (Brep, BTreeMap<FaceId, FaceId>) =
        match crate::tweak::drop_vanishing_rounds(s, &by).map_err(declined)? {
            Some((sharp, kept)) => (sharp, kept.into_iter().map(|(old, new)| (new, old)).collect()),
            None => (s.clone(), s.face_ids().map(|f| (f, f)).collect()),
        };
    let open: Vec<FaceId> =
        of.iter().filter(|&(_, old)| open.contains(old)).map(|(&new, _)| new).collect();
    let inner = FaceName::new(feature, FaceName::INNER);
    // A frustum (with its rounds taken out) whose cavity, the cone moved in, comes to its apex
    // before the plane nearer that apex: that plane never bounds the cavity, which is the moved
    // cone completed to its apex on the far plane. It is convex, so it has no concave edge to round,
    // and the rounded shell is the sharp one.
    if let Some((mut cavity, from)) =
        crate::cone_cavity::closed_cavity(&base, &open, thickness).map_err(declined)?
    {
        for f in cavity.face_ids().collect::<Vec<_>>() {
            let mut names: BTreeSet<FaceName> = std::iter::once(inner.clone()).collect();
            if let Some(old) = from.get(&f).and_then(|g| of.get(g)) {
                names.insert(FaceName::new(feature, format!("inner_f{}", old.index())));
            }
            cavity.set_face_names(f, names);
        }
        return boolean::difference(s, &cavity);
    }
    // A frustum (its rounds taken out) whose side, moved in, closes to its apex before its far face
    // moved: every point is within the thickness of a wall, nothing is hollowed, the wall is `s`.
    if crate::cone_cavity::cavity_vanishes(&base, &open, thickness) {
        return Ok(s.clone());
    }
    let walls: Vec<FaceId> = base.face_ids().filter(|f| !open.contains(f)).collect();
    // Straight rounds between plane faces that the walls move past close in the face move itself:
    // their neighbours, moved, run on until they meet sharp, as the rounds' sharp edges would.
    let closing = straight_rounds_closing(&base, &walls, thickness);
    let collapses = |f: &FaceId| topo::local::radius_collapses(&base, Some(&[*f]), thickness, true);
    if walls.iter().filter(|f| collapses(f)).any(|f| !closing.contains(f)) {
        return Err(Error::Unsupported(
            "a rounded shell past a round face's radius (a round that does not vanish cleanly)".into(),
        ));
    }
    if topo::local::open_at_concave_edge(&base, &open) {
        return Err(Error::Unsupported("a rounded shell open at a concave edge".into()));
    }
    let by: BTreeMap<FaceId, f64> = base.face_ids().map(|f| (f, move_of(f, &open))).collect();
    let moved = crate::offset_faces(&base, &by).map_err(declined)?;
    // Where the moved walls cross (a neck thinner than twice the wall), faces of the moved solid
    // vanish, and the cavity is no longer the moved faces with their concave edges rounded: the
    // erosion bulges round the corners whose walls went (bench shell/dumbbell-neck-filled), which
    // this construction cannot make. Only a move that keeps every face is built here.
    // Where straight rounds closed, the moved solid is `base` less exactly those faces: each of its
    // faces offsets a distinct face of `base`, and the faces of `base` so offset are all but the
    // rounds. Any other loss of faces is a crossing.
    let source: BTreeMap<FaceId, FaceId> = if crate::same_topology(&base, &moved) {
        moved.face_ids().map(|f| (f, f)).collect()
    } else {
        let found = crate::offsets_of(&base, &moved, &by);
        let hit: BTreeSet<FaceId> = found.values().copied().collect();
        let kept: BTreeSet<FaceId> = base.face_ids().filter(|f| !closing.contains(f)).collect();
        if closing.is_empty() || found.len() != moved.face_ids().count() || hit.len() != found.len() || hit != kept {
            // Moved walls that cross (a neck thinner than twice the wall): the wall is still every
            // point of `s` within the thickness of its faces other than the open ones, which for a
            // solid of plane faces is `s` ∩ the band over those faces.
            if of.iter().all(|(a, b)| a == b)
                && let Some(wall) = wall_by_band(s, &open, thickness, feature)
            {
                return wall;
            }
            return Err(Error::Unsupported(
                "a rounded shell whose moved walls cross or vanish (the cavity's rounds are not the moved solid's)".into(),
            ));
        }
        found
    };
    // Each cavity face offsets the face `source` gives of `base`, which is the face `of` names in `s`.
    let mut moved = moved;
    for f in moved.face_ids().collect::<Vec<_>>() {
        let mut names: BTreeSet<FaceName> = std::iter::once(inner.clone()).collect();
        if let Some(old) = source.get(&f).and_then(|g| of.get(g)) {
            names.insert(FaceName::new(feature, format!("inner_f{}", old.index())));
        }
        moved.set_face_names(f, names);
    }
    let concave = crate::concave_edges(&moved);
    let mut cavity = if concave.is_empty() {
        moved
    } else {
        if crate::offset_in::rounds_cross(&moved, &concave) {
            return Err(Error::Unsupported(
                "a rounded shell whose rounds meet over a convex edge (they cross in a crease there)".into(),
            ));
        }
        blend::fillet_edges(&moved, &concave, thickness, feature).map_err(declined)?
    };
    for f in cavity.face_ids().collect::<Vec<_>>() {
        if !cavity.face(f).names.contains(&inner) {
            let mut names = cavity.face(f).names.clone();
            names.insert(inner.clone());
            cavity.set_face_names(f, names);
        }
    }
    boolean::difference(s, &cavity)
}

/// A convex polyhedron with straight bores right through it, where the tube a bore's wall leaves
/// (the bore grown by `t`) runs past a side wall moved `t` in: that moved wall is split in two by
/// the tube and the bore's arc beyond it is no part of the cavity, which the face move cannot make.
/// The points of a solid with a hole farther than `t` from its walls are the points of the solid
/// without the hole farther than `t` from its walls, less those within `t` of the hole's wall; inside
/// the solid, the bore being straight and right through, those are the bore grown by `t`. So the
/// cavity is the filled solid's (its walls moved in, its open faces out) less each bore grown by
/// `t`. Cavity faces are `<feature>.inner` and `<feature>.inner_f<k>` for the face `k` of `s` each
/// offsets. `None` unless every precondition holds and some tube runs past a moved wall.
fn bores_through_walls(s: &Brep, open: &[FaceId], t: f64, feature: &str) -> Option<Result<Brep>> {
    use crate::geom::Curve;
    // The bores: concave cylinders whose edges are whole circles about their axis (and the seam),
    // each circle on a plane square to the axis; every other face a plane.
    let mut bores: Vec<(FaceId, Point3, Vec3, f64)> = Vec::new();
    for f in s.face_ids() {
        match &s.face(f).surface {
            Surface::Plane(_) => {}
            Surface::Cylinder(c) if s.face(f).reversed && !open.contains(&f) => {
                let axis = c.frame.z;
                let mut ends = 0;
                for &lp in &s.face(f).loops {
                    for &co in &s.lp(lp).coedges {
                        let e = s.coedge(co).edge;
                        let uses: Vec<FaceId> = s.edge_uses(e).iter().map(|&u| s.coedge_face(u)).collect();
                        if uses.iter().all(|&g| g == f) {
                            continue; // the seam
                        }
                        let edge = s.edge(e);
                        let Some(Curve::Circle(circle)) = &edge.curve else { return None };
                        let whole = ((edge.range.1 - edge.range.0).abs() - std::f64::consts::TAU).abs() <= tol::LINEAR;
                        let d = circle.frame.origin - c.frame.origin;
                        let on_axis = (d - axis * d.dot(axis)).norm() <= tol::LINEAR;
                        let square_planes = uses.iter().filter(|&&g| g != f).all(|&g| {
                            plane_of(s, g).is_ok_and(|(_, n)| n.cross(axis).norm() <= tol::ANGULAR)
                        });
                        if !whole || !on_axis || !square_planes || (circle.radius - c.radius).abs() > tol::LINEAR {
                            return None;
                        }
                        ends += 1;
                    }
                }
                if ends != 2 {
                    return None;
                }
                bores.push((f, c.frame.origin, axis, c.radius));
            }
            _ => return None,
        }
    }
    if bores.is_empty() {
        return None;
    }
    // Some bore's tube runs past a side wall (a plane along its axis) moved in.
    let crosses = |&(_, o, axis, r): &(FaceId, Point3, Vec3, f64)| {
        s.face_ids().filter(|g| !open.contains(g)).any(|g| {
            plane_of(s, g).is_ok_and(|(p, n)| n.dot(axis).abs() <= tol::ANGULAR && (p - o).dot(n) - t < r + t - tol::LINEAR)
        })
    };
    if !bores.iter().any(crosses) {
        return None;
    }
    let by_s: BTreeMap<FaceId, f64> = s.face_ids().map(|f| (f, if open.contains(&f) { t } else { -t })).collect();
    Some((|| {
        let holes: Vec<FaceId> = bores.iter().map(|b| b.0).collect();
        let filled = crate::delete_faces(s, &holes).map_err(declined)?;
        let all_planes = filled.face_ids().all(|f| matches!(filled.face(f).surface, Surface::Plane(_)));
        if !all_planes || !crate::concave_edges(&filled).is_empty() || filled.face_ids().count() + holes.len() != s.face_ids().count() {
            return Err(Error::Unsupported("a rounded shell of a bored solid that is not a convex polyhedron filled".into()));
        }
        // Each face of the filled solid lies on a face of `s` (healed over its hole), open or not.
        let open_planes: Vec<(Point3, Vec3)> = open.iter().filter_map(|&f| plane_of(s, f).ok()).collect();
        let mut by: BTreeMap<FaceId, f64> = BTreeMap::new();
        for f in filled.face_ids() {
            let (p, n) = plane_of(&filled, f).map_err(declined)?;
            let is_open = open_planes.iter().any(|&(q, m)| m.dot(n) > 1.0 - tol::ANGULAR && (p - q).dot(m).abs() <= tol::LINEAR);
            by.insert(f, if is_open { t } else { -t });
        }
        let moved = crate::offset_faces(&filled, &by).map_err(declined)?;
        if !crate::same_topology(&filled, &moved) {
            return Err(Error::Unsupported("a rounded shell of a bored solid whose filled walls cross".into()));
        }
        // Each bore grown by `t`, long enough to pass through the cavity at both ends.
        let mut tubes = Vec::new();
        for &(_, o, axis, r) in &bores {
            let span = s.vertex_ids().map(|v| (s.vertex(v).point - o).norm()).fold(0.0_f64, f64::max);
            let reach = 2.0 * span + 4.0 * t;
            let hint = if axis.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
            let frame = crate::math::Frame::new(o - axis * (span + 2.0 * t), axis, hint)?;
            tubes.push(yack_build::primitive::cylinder(&frame, r + t, reach, feature).map_err(declined)?);
        }
        let mut cavity = boolean::difference_all(&moved, &tubes.iter().collect::<Vec<_>>())?;
        let from = crate::offsets_of(s, &cavity, &by_s);
        let inner = FaceName::new(feature, FaceName::INNER);
        for f in cavity.face_ids().collect::<Vec<_>>() {
            let mut names: BTreeSet<FaceName> = std::iter::once(inner.clone()).collect();
            if let Some(src) = from.get(&f) {
                names.insert(FaceName::new(feature, format!("inner_f{}", src.index())));
            }
            cavity.set_face_names(f, names);
        }
        boolean::difference(s, &cavity)
    })())
}

/// The wall as every point of `s` within `t` of its faces other than `open`: `s` ∩ the band of
/// slabs over those faces, tubes about their edges and balls at their corners (see
/// [`crate::erode_band::band`]). Exact for that definition wherever the band is built (plane faces
/// and straight edges, or a solid turned about an axis), however the moved walls cross. The band's
/// faces are the cavity's: `<feature>.inner` beside the band's own `inner_f<k>`, `round_e<k>` and
/// `corner_v<k>`. `None` where the band is not built.
fn wall_by_band(s: &Brep, open: &[FaceId], t: f64, feature: &str) -> Option<Result<Brep>> {
    let band = crate::erode_band::band(s, open, t, feature, crate::grow_turned::Naming::Inner)?;
    Some((|| {
        let mut out = boolean::intersection(s, &band?)?;
        let inner = FaceName::new(feature, FaceName::INNER);
        for f in out.face_ids().collect::<Vec<_>>() {
            let from_band = out.face(f).names.iter().any(|n| {
                n.feature == feature && ["inner_f", "round_e", "corner_v"].iter().any(|p| n.face.starts_with(p))
            });
            if from_band {
                let mut names = out.face(f).names.clone();
                names.insert(inner.clone());
                out.set_face_names(f, names);
            }
        }
        Ok(out)
    })())
}

/// The faces among `walls` that a wall of `t` closes, when every one is a straight round: a convex
/// cylinder of radius at most `t` whose edges all meet plane faces. Empty where none closes, or
/// where any closing face is of another kind.
fn straight_rounds_closing(b: &Brep, walls: &[FaceId], t: f64) -> Vec<FaceId> {
    let closing: Vec<FaceId> = walls
        .iter()
        .copied()
        .filter(|&f| topo::local::radius_collapses(b, Some(&[f]), t, true))
        .collect();
    let straight = |f: FaceId| {
        matches!(b.face(f).surface, Surface::Cylinder(_))
            && !b.face(f).reversed
            && b.face(f).loops.iter().all(|&lp| {
                b.lp(lp).coedges.iter().all(|&c| {
                    let e = b.coedge(c).edge;
                    b.edge_uses(e)
                        .iter()
                        .map(|&u| b.coedge_face(u))
                        .all(|g| g == f || matches!(b.face(g).surface, Surface::Plane(_)))
                })
            })
    };
    if closing.iter().all(|&f| straight(f)) { closing } else { Vec::new() }
}

/// How deep the cavity of a convex polyhedron `s` shelled by `t` (open through `open`) is: the
/// largest `δ` such that some point lies `δ` behind every wall moved `t` in and every open face
/// moved `t` out, the cavity being the points behind all of them. Zero or less means the cavity
/// has no inside: the moved walls meet or cross. `None` for a solid that is not a convex
/// polyhedron, or where the planes do not pin the depth down.
fn cavity_depth(s: &Brep, open: &[FaceId], t: f64) -> Option<f64> {
    if s.face_ids().any(|f| !matches!(s.face(f).surface, Surface::Plane(_)))
        || !crate::concave_edges(s).is_empty()
    {
        return None;
    }
    // Each moved plane as n·x ≤ b.
    let mut planes: Vec<(Vec3, f64)> = Vec::new();
    for f in s.face_ids() {
        let (p, n) = plane_of(s, f).ok()?;
        let by = if open.contains(&f) { t } else { -t };
        planes.push((n, n.dot(p) + by));
    }
    // A linear programme in (x, δ): maximise δ subject to n·x + δ ≤ b for every plane. It is
    // bounded (the normals of a closed polyhedron surround the origin), so its optimum is a vertex
    // where four of the planes hold with equality: try each four.
    let mut best: Option<f64> = None;
    for (i, &pa) in planes.iter().enumerate() {
        for (j, &pb) in planes.iter().enumerate().skip(i + 1) {
            for (k, &pc) in planes.iter().enumerate().skip(j + 1) {
                for &pd in planes.iter().skip(k + 1) {
                    let Some((x, depth)) = solve4([pa, pb, pc, pd]) else { continue };
                    let feasible =
                        planes.iter().all(|&(n, rhs)| n.dot(x) + depth <= rhs + tol::LINEAR);
                    if feasible && best.is_none_or(|v| depth > v) {
                        best = Some(depth);
                    }
                }
            }
        }
    }
    best
}

/// The point and depth where the four planes `n·x + δ = b` meet: less the first, the other three
/// are `(n − n₀)·x = b − b₀`, solved by Cramer's rule; `None` where they do not meet in one point.
fn solve4(rows: [(Vec3, f64); 4]) -> Option<(Point3, f64)> {
    let [(n0, b0), (n1, b1), (n2, b2), (n3, b3)] = rows;
    let (a1, a2, a3) = (n1 - n0, n2 - n0, n3 - n0);
    let (c1, c2, c3) = (b1 - b0, b2 - b0, b3 - b0);
    let det = a1.dot(a2.cross(a3));
    if det.abs() <= tol::ANGULAR {
        return None;
    }
    let x = (a2.cross(a3) * c1 + a3.cross(a1) * c2 + a1.cross(a2) * c3) / det;
    Some((x, b0 - n0.dot(x)))
}

/// A solid whose one wall is a ball's sphere, cut by open planes the sphere moved `t` in lies
/// wholly behind: the moved sphere never reaches an opening, so the cavity is the closed ball of
/// the moved radius and the open faces stay as they were (`s` less the ball, two shells). Its
/// sphere is `<feature>.inner` and `<feature>.inner_f<wall>`. `None` for every other solid, and
/// where the moved ball touches or crosses an open plane.
fn sealed_ball(s: &Brep, open: &[FaceId], t: f64, feature: &str) -> Option<Result<Brep>> {
    let walls: Vec<FaceId> = s.face_ids().filter(|f| !open.contains(f)).collect();
    let &[wall] = walls.as_slice() else { return None };
    let Surface::Sphere(sphere) = &s.face(wall).surface else { return None };
    if s.face(wall).reversed || open.is_empty() {
        return None;
    }
    let radius = sphere.radius - t;
    if radius <= tol::LINEAR {
        return None;
    }
    let centre = sphere.frame.origin;
    for &f in open {
        let (p, n) = plane_of(s, f).ok()?;
        if (centre - p).dot(n) + radius >= -tol::LINEAR {
            return None;
        }
    }
    Some((|| {
        let mut ball = yack_build::primitive::sphere(&sphere.frame, radius, feature).map_err(declined)?;
        let names: BTreeSet<FaceName> = [
            FaceName::new(feature, FaceName::INNER),
            FaceName::new(feature, format!("inner_f{}", wall.index())),
        ]
        .into_iter()
        .collect();
        for f in ball.face_ids().collect::<Vec<_>>() {
            ball.set_face_names(f, names.clone());
        }
        boolean::difference(s, &ball)
    })())
}

/// `s` wrapped in a wall of every point outside it within `thickness` of its faces other than
/// `open`, up to the planes of the open faces: the grown solid cut at those planes, less `s`. Only
/// a convex polyhedron (every face a plane, no concave edge), with the whole solid behind each open
/// face's plane.
pub fn shell_outward_rounded(
    s: &Brep,
    open: &[FaceId],
    thickness: f64,
    feature: &str,
) -> Result<Brep> {
    thick_enough(thickness)?;
    if s.face_ids().any(|f| !matches!(s.face(f).surface, Surface::Plane(_)))
        || !crate::concave_edges(s).is_empty()
    {
        return Err(Error::Unsupported(
            "an outward rounded shell of a solid that is not a convex polyhedron".into(),
        ));
    }
    let planes: Vec<(Point3, Vec3)> =
        open.iter().map(|&f| plane_of(s, f)).collect::<Result<_>>().map_err(declined)?;
    // A convex polyhedron lies behind a plane when its vertices do.
    let past =
        |o: Point3, n: Vec3| s.vertex_ids().any(|v| (s.vertex(v).point - o).dot(n) > tol::LINEAR);
    if planes.iter().any(|&(o, n)| past(o, n)) {
        return Err(Error::Unsupported(
            "an outward rounded shell of a solid reaching past an open face's plane".into(),
        ));
    }
    let mut wall = crate::offset(s, thickness, feature).map_err(declined)?;
    for &(origin, normal) in &planes {
        // The part behind the plane: the side the normal leaves.
        let (_, behind) = boolean::split(&wall, origin, normal)?;
        wall = behind;
    }
    let mut out = boolean::difference(&wall, s)?;
    // The cut leaves a rim on each open face's plane, between the solid's outline and the wall's:
    // what is left of the open face's place, so it carries that face's names (and its origin), as
    // the sharp outward shell's rim does.
    for f in out.face_ids().collect::<Vec<_>>() {
        let Ok((p, m)) = plane_of(&out, f) else {
            continue;
        };
        let on = |&(&(o, n), _): &(&(Point3, Vec3), &FaceId)| {
            m.dot(n) > 1.0 - tol::ANGULAR && (p - o).dot(n).abs() <= tol::LINEAR
        };
        if let Some((_, &g)) = planes.iter().zip(open).find(on) {
            out.set_face_names(f, s.face(g).names.clone());
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::{
        math::{Frame, Vec2, Vec3},
        measure,
        profile::Profile,
        sweep::extrude,
    };

    fn close(got: f64, want: f64) {
        assert!((got - want).abs() < 1e-7 * want.max(1.0), "{got} against {want}");
    }

    /// A prism on the polygon `pts`, `h` tall.
    fn prism(pts: &[[f64; 2]], h: f64) -> Brep {
        let pts: Vec<Vec2> = pts.iter().map(|p| Vec2::new(p[0], p[1])).collect();
        let names: Vec<String> = (0..pts.len()).map(|i| format!("e{i}")).collect();
        let names: Vec<&str> = names.iter().map(String::as_str).collect();
        extrude(&Profile::polygon(&pts, &names), &Frame::WORLD, h, "p").unwrap()
    }

    /// The face of `b` whose box lies at height `z`.
    fn top(b: &Brep, z: f64) -> FaceId {
        b.face_ids().find(|&f| (measure::face_bbox(b, f).min.z - z).abs() < 1e-9).unwrap()
    }

    #[test]
    fn a_box_shelled_nearly_through_leaves_a_hairline_slot() {
        // bench shell/box-hairline-cavity: abc − (a − 2t)(b − 2t)(c − t), t = 3.99.
        let b = prism(&[[0.0, 0.0], [10.0, 0.0], [10.0, 8.0], [0.0, 8.0]], 6.0);
        let out = shell_rounded(&b, &[top(&b, 6.0)], 3.99, "s").unwrap();
        close(measure::volume(&out), 480.0 - 2.02 * 0.02 * 2.01);
        assert!(crate::check::check(&out).is_empty());
    }

    #[test]
    fn an_l_plate_shelled_open_rounds_its_wall_about_the_concave_edge() {
        // bench shell/l-block-open-top: 8·150 − 7(85 − π/4), the cavity's corner at the concave
        // edge a quarter round of radius 1 about it.
        let l = prism(
            &[[0.0, 0.0], [20.0, 0.0], [20.0, 5.0], [5.0, 5.0], [5.0, 15.0], [0.0, 15.0]],
            8.0,
        );
        let out = shell_rounded(&l, &[top(&l, 8.0)], 1.0, "s").unwrap();
        close(measure::volume(&out), 605.0 + 7.0 * PI / 4.0);
        assert!(crate::check::check(&out).is_empty());
    }

    #[test]
    fn a_neck_thinner_than_two_walls_fills_and_parts_the_cavity() {
        // The dumbbell plate: two 10 × 10 squares joined by a neck 4 long and 2 wide, 6 high, open at
        // its top, walls 1.5 thick: every point within 1.5 of a face other than the top is wall. The
        // neck (2 < 3) is all wall, and each square's pocket is the square moved in by 1.5 with a
        // bulge at the neck's mouth, bounded by the arcs of radius 1.5 about the mouth's corners
        // (10, 4) and (10, 6), from z = 1.5 up. The left pocket's area by Green's theorem,
        // ½∮(x dy − y dx): a segment adds ½(x₀y₁ − x₁y₀), an arc about c of radius r from angle a₀ to
        // a₁ adds ½(r·cx·(sin a₁ − sin a₀) − r·cy·(cos a₁ − cos a₀) + r²(a₁ − a₀)). The right
        // pocket is its mirror image. V = 6·|outline| − 4.5·2·|pocket|.
        let outline = [
            [0.0, 0.0], [10.0, 0.0], [10.0, 4.0], [14.0, 4.0], [14.0, 0.0], [24.0, 0.0],
            [24.0, 10.0], [14.0, 10.0], [14.0, 6.0], [10.0, 6.0], [10.0, 10.0], [0.0, 10.0],
        ];
        let plate = prism(&outline, 6.0);
        let out = shell_rounded(&plate, &[top(&plate, 6.0)], 1.5, "s").unwrap();
        let seg = |a: [f64; 2], b: [f64; 2]| 0.5 * (a[0] * b[1] - b[0] * a[1]);
        let arc = |c: [f64; 2], r: f64, a0: f64, a1: f64| {
            0.5 * (r * c[0] * (a1.sin() - a0.sin()) - r * c[1] * (a1.cos() - a0.cos()) + r * r * (a1 - a0))
        };
        let shoelace: f64 = outline.iter().zip(outline.iter().cycle().skip(1)).map(|(&a, &b)| seg(a, b)).sum();
        let turn = (2.0f64 / 3.0).asin();
        let meet = [10.0 - 5f64.sqrt() / 2.0, 5.0];
        let pocket = seg([1.5, 1.5], [8.5, 1.5])
            + seg([8.5, 1.5], [8.5, 4.0])
            + arc([10.0, 4.0], 1.5, PI, PI - turn)
            + arc([10.0, 6.0], 1.5, PI + turn, PI)
            + seg([8.5, 6.0], [8.5, 8.5])
            + seg([8.5, 8.5], [1.5, 8.5])
            + seg([1.5, 8.5], [1.5, 1.5]);
        // The arcs meet where the test says they do.
        assert!((10.0 + 1.5 * (PI - turn).cos() - meet[0]).abs() < 1e-12);
        close(measure::volume(&out), 6.0 * shoelace - 4.5 * 2.0 * pocket);
        assert!(crate::check::check(&out).is_empty());
        assert!(out.face_ids().all(|f| !out.face(f).names.is_empty()));
        let inner = FaceName::new("s", FaceName::INNER);
        assert!(out.face_ids().any(|f| out.face(f).names.contains(&inner)));
    }

    #[test]
    fn a_rounded_puck_hollowed_past_its_rounds_loses_them_inside() {
        // bench shell/rounded-puck-hollowed-past-its-rounds: a cylinder r 6, h 10, both rims rounded
        // to 2, hollowed to 3 with no opening. The rounds vanish from the cavity, which is the sharp
        // cylinder r 3 from z 3 to 7: V = (the rounded puck) − 36π.
        let puck = crate::primitive::cylinder(&Frame::WORLD, 6.0, 10.0, "c").unwrap();
        let rims: Vec<_> = crate::convex_edges(&puck).unwrap();
        let rounded = blend::fillet_edges(&puck, &rims, 2.0, "r").unwrap();
        let out = shell_rounded(&rounded, &[], 3.0, "s").unwrap();
        close(measure::volume(&out), measure::volume(&rounded) - 36.0 * PI);
        assert!(crate::check::check(&out).is_empty());
    }

    #[test]
    fn a_rounded_frustum_shelled_past_its_round_closes_its_cavity_to_a_point() {
        // The frustum from radius 6 at z = 0 to 3 at z = 6 (radius 6 − z/2: its cone's apex at
        // z = 12, tan a = 1/2, sin a = 1/√5), its bottom rim rounded 1.5, shelled 2 open at the top.
        // The round is thinner than the wall and vanishes; the side moved 2 in is the cone of the
        // same angle with its apex 2/sin a = 2√5 lower, at h = 12 − 2√5 < 8 (where the open top
        // would move), so the cavity is that cone down to the bottom moved up to z = 2, radius
        // (h − z)/2. Inside the frustum it runs from z = 2 to the top at z = 6, a frustum of radii
        // R₁ = (h − 2)/2 and R₂ = (h − 6)/2 that the wall loses: V = V(s) − (4π/3)(R₁² + R₁R₂ + R₂²).
        let frustum = crate::primitive::cone(&Frame::WORLD, 6.0, 3.0, 6.0, "c").unwrap();
        let rim: Vec<_> = crate::convex_edges(&frustum)
            .unwrap()
            .into_iter()
            .filter(|&e| frustum.vertex(frustum.edge(e).start).point.z.abs() < 1e-9)
            .collect();
        let rounded = blend::fillet_edges(&frustum, &rim, 1.5, "r").unwrap();
        let out = shell_rounded(&rounded, &[top(&rounded, 6.0)], 2.0, "s").unwrap();
        let h = 12.0 - 2.0 * 5f64.sqrt();
        let (r1, r2) = ((h - 2.0) / 2.0, (h - 6.0) / 2.0);
        close(measure::volume(&out), measure::volume(&rounded) - 4.0 * PI / 3.0 * (r1 * r1 + r1 * r2 + r2 * r2));
        assert!(crate::check::check(&out).is_empty());
        let inner = FaceName::new("s", FaceName::INNER);
        assert!(out.face_ids().all(|f| !out.face(f).names.is_empty()));
        assert!(out.face_ids().filter(|&f| out.face(f).names.contains(&inner)).count() == 2);
    }

    #[test]
    fn walls_that_meet_hollow_nothing() {
        // The box 10 × 8 × 6 open at its top: walls 4 thick moved in from y = 0 and y = 8 meet in
        // y = 4, so the cavity has no inside and the wall is the box. At 4.5 they cross: likewise.
        // At 3.9 the cavity is 2.2 × 0.2 × 2.1 and is made.
        let b = prism(&[[0.0, 0.0], [10.0, 0.0], [10.0, 8.0], [0.0, 8.0]], 6.0);
        let open = [top(&b, 6.0)];
        for t in [4.0, 4.5] {
            let out = shell_rounded(&b, &open, t, "s").unwrap();
            assert_eq!(out, b);
        }
        assert!(cavity_depth(&b, &open, 4.0).is_some_and(|d| d.abs() <= 1e-9));
        assert!(cavity_depth(&b, &open, 3.9).is_some_and(|d| (d - 0.1).abs() <= 1e-9));
        let out = shell_rounded(&b, &open, 3.9, "s").unwrap();
        close(measure::volume(&out), 480.0 - 2.2 * 0.2 * 2.1);
    }

    #[test]
    fn a_ball_cut_below_its_moved_sphere_seals_its_cavity() {
        // The ball of radius 5 below z = 4.5, open at its flat face, walls 1 thick: the sphere moved
        // in is the sphere of radius 4, wholly below z = 4.5, so the cavity is the closed ball of
        // radius 4 and the flat face stays. V = (4/3)π(5³ − 4³) less the cap above z = 4.5,
        // πh²(3·5 − h)/3 with h = 0.5.
        let ball = crate::primitive::sphere(&Frame::WORLD, 5.0, "b").unwrap();
        let (_, cut) =
            boolean::split(&ball, Vec3::new(0.0, 0.0, 4.5), Vec3::new(0.0, 0.0, 1.0)).unwrap();
        let open = [top(&cut, 4.5)];
        let out = shell_rounded(&cut, &open, 1.0, "s").unwrap();
        close(measure::volume(&out), 4.0 / 3.0 * PI * 61.0 - PI * 0.25 * 14.5 / 3.0);
        assert!(crate::check::check(&out).is_empty());
        assert!(out.face_ids().all(|f| !out.face(f).names.is_empty()));
        assert_eq!(out.face_ids().count(), 3);
        // Walls 0.4 thick: the sphere moved in (radius 4.6) reaches the opening; not this case.
        assert!(sealed_ball(&cut, &open, 0.4, "s").is_none());
    }

    #[test]
    fn a_frustum_too_thick_to_hollow_is_itself() {
        // The frustum from radius 6 at z = 0 to 3 at z = 4 (sin a = 3/5, apex z = 8), open at its
        // top. Its side moved t in has its apex t/sin a lower, at 8 − 5t/3; its base moved t up is at
        // z = t. At t = 3.5 the apex, 13/6, is below the base: no cavity, the wall is the frustum.
        // At t = 3 they meet (a cavity of one point); at 2.9 the apex is 1/6 + 0.1 above: a cavity.
        let frustum = crate::primitive::cone(&Frame::WORLD, 6.0, 3.0, 4.0, "c").unwrap();
        let open = [top(&frustum, 4.0)];
        assert_eq!(shell_rounded(&frustum, &open, 3.5, "s").unwrap(), frustum);
        assert!(crate::cone_cavity::cavity_vanishes(&frustum, &open, 3.5));
        assert!(crate::cone_cavity::cavity_vanishes(&frustum, &open, 3.0));
        assert!(!crate::cone_cavity::cavity_vanishes(&frustum, &open, 2.9));
        assert!(!crate::cone_cavity::cavity_vanishes(&frustum, &open, 2.0));
    }

    #[test]
    fn straight_rounds_the_wall_moves_past_close_sharp() {
        // The block 20 × 14 × 10 with its four vertical edges rounded to 2, open at its top, walls
        // 3 thick: the rounds (radius 2 < 3) close, the side walls moved in meet sharp, and the
        // cavity is the box [3, 17] × [3, 11] × [3, 10]. The block's section is 280 less four
        // corners of 4 − π, so V = 10(264 + 4π) − 14·8·7 = 1856 + 40π.
        let block = prism(&[[0.0, 0.0], [20.0, 0.0], [20.0, 14.0], [0.0, 14.0]], 10.0);
        let upright: Vec<_> = crate::convex_edges(&block)
            .unwrap()
            .into_iter()
            .filter(|&e| {
                let (a, b) = (block.edge(e).start, block.edge(e).end);
                let (p, q) = (block.vertex(a).point, block.vertex(b).point);
                (p.x - q.x).abs() < 1e-9 && (p.y - q.y).abs() < 1e-9
            })
            .collect();
        assert_eq!(upright.len(), 4);
        let rounded = blend::fillet_edges(&block, &upright, 2.0, "r").unwrap();
        let out = shell_rounded(&rounded, &[top(&rounded, 10.0)], 3.0, "s").unwrap();
        close(measure::volume(&out), 1856.0 + 40.0 * PI);
        assert!(crate::check::check(&out).is_empty());
        assert!(out.face_ids().all(|f| !out.face(f).names.is_empty()));
        // Walls 1.5 thick leave the rounds (radius 0.5 in the cavity): the cavity is the section
        // 17 × 11 less four corners of 0.25(4 − π), 8.5 deep.
        let thin = shell_rounded(&rounded, &[top(&rounded, 10.0)], 1.5, "s").unwrap();
        close(measure::volume(&thin), 10.0 * (264.0 + 4.0 * PI) - 8.5 * (187.0 - (4.0 - PI) * 0.25));
    }

    #[test]
    fn a_bore_whose_tube_runs_into_a_wall_merges_with_it() {
        // The block 20 × 20 × 10 bored right through by a hole of radius 3 about x = 15.5, y = 10,
        // open at its top, walls 1 thick. The bore grown by 1 (radius 4) reaches x = 19.5, past the
        // side wall moved in to x = 19: the cavity is [1, 19]² × [1, 10] outside that cylinder. In
        // the section the cylinder loses the segment beyond x = 19, 3.5 from its axis:
        // seg = 16·acos(7/8) − 3.5·√(16 − 3.5²). V = 10(400 − 9π) − 9(324 − (16π − seg)).
        let at = |x: f64, y: f64, z: f64| Frame::new(Vec3::new(x, y, z), Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let block = crate::primitive::block(&Frame::WORLD, Vec3::new(20.0, 20.0, 10.0), "b").unwrap();
        let bored = |x: f64| {
            let bore = crate::primitive::cylinder(&at(x, 10.0, -1.0), 3.0, 12.0, "h").unwrap();
            boolean::difference(&block, &bore).unwrap()
        };
        let b = bored(15.5);
        let out = shell_rounded(&b, &[top(&b, 10.0)], 1.0, "s").unwrap();
        let seg = 16.0 * (7.0f64 / 8.0).acos() - 3.5 * (16.0f64 - 12.25).sqrt();
        close(measure::volume(&out), 10.0 * (400.0 - 9.0 * PI) - 9.0 * (324.0 - (16.0 * PI - seg)));
        assert!(crate::check::check(&out).is_empty());
        let inner = FaceName::new("s", FaceName::INNER);
        let cavity: Vec<FaceId> = out.face_ids().filter(|&f| out.face(f).names.contains(&inner)).collect();
        assert!(!cavity.is_empty());
        assert!(cavity.iter().all(|&f| out.face(f).names.iter().any(|n| n.face.starts_with("inner_f"))));
        // A bore at the middle: its tube (radius 4) stays clear of the walls moved in; not this case.
        let middle = bored(10.0);
        assert!(bores_through_walls(&middle, &[top(&middle, 10.0)], 1.0, "s").is_none());
    }

    #[test]
    fn a_rounded_shell_declines_past_a_round() {
        // A cylinder's side is a round of radius 2: a wall 3 thick would turn it inside out.
        let rod = crate::primitive::cylinder(&Frame::WORLD, 2.0, 10.0, "c").unwrap();
        assert!(matches!(
            shell_rounded(&rod, &[top(&rod, 10.0)], 3.0, "s"),
            Err(Error::Unsupported(_))
        ));
    }

    #[test]
    fn a_box_shelled_outward_open_at_its_top_rounds_its_outside() {
        // bench shell/box-open-top-outward: 2tc(a + b) + πt²c + abt + πt²(a + b)/2 + 2πt³/3.
        let b = prism(&[[0.0, 0.0], [10.0, 0.0], [10.0, 8.0], [0.0, 8.0]], 6.0);
        let out = shell_outward_rounded(&b, &[top(&b, 6.0)], 1.0, "s").unwrap();
        close(measure::volume(&out), 296.0 + 47.0 * PI / 3.0);
        assert!(crate::check::check(&out).is_empty());
        // Every face is named: the inside carries the block's, the outside the offset's, and the
        // rim on the top's plane the top's own.
        let top_names = b.face(top(&b, 6.0)).names.clone();
        assert!(out.face_ids().all(|f| !out.face(f).names.is_empty()));
        assert!(out.face_ids().any(|f| out.face(f).names == top_names));
    }

    #[test]
    fn an_outward_rounded_shell_declines_a_solid_with_a_concave_edge() {
        let l = prism(
            &[[0.0, 0.0], [20.0, 0.0], [20.0, 5.0], [5.0, 5.0], [5.0, 15.0], [0.0, 15.0]],
            8.0,
        );
        assert!(matches!(
            shell_outward_rounded(&l, &[top(&l, 8.0)], 1.0, "s"),
            Err(Error::Unsupported(_))
        ));
    }
}
