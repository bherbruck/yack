// yack: the inward offset, a solid eroded by a ball (OF2, moved out of lib.rs).
//! The inward offset: every face moved in, the concave edges rounded about where they were, and the
//! refusals where the erosion would change the solid's topology.

use std::collections::{BTreeMap, BTreeSet};

use crate::{
    blend,
    error::{Error, Result},
    geom::Surface,
    math::{Point3, Vec2},
    measure, offset_faces, tol, topo,
    topo::{Brep, EdgeId, FaceId},
};

/// The edges of `b` where its faces meet concavely, the solid's inside a wedge wider than a half
/// turn: [`convex_edges`]'s other side.
pub fn concave_edges(b: &Brep) -> Vec<EdgeId> {
    creased_edges(b, false)
}

/// The edges of `b` between two faces at a crease, convex ones or concave ones.
pub(crate) fn creased_edges(b: &Brep, convex: bool) -> Vec<EdgeId> {
    let outward = |f: FaceId, p: Point3| {
        let s = &b.face(f).surface;
        let uv = s.project(p);
        let n = s.normal(uv.x, uv.y);
        if b.face(f).reversed { -n } else { n }
    };
    let mut out = Vec::new();
    for e in b.edge_ids() {
        let edge = b.edge(e);
        let Some(c) = &edge.curve else { continue };
        let &[cf, cg] = b.edge_uses(e) else { continue };
        let (f, g) = (b.coedge_face(cf), b.coedge_face(cg));
        if f == g {
            continue;
        }
        let (p, dp) = c.d1(0.5 * (edge.range.0 + edge.range.1));
        let (n, m) = (outward(f, p), outward(g, p));
        if n.cross(m).norm() <= 1e-7 {
            continue;
        }
        let t = if b.coedge(cf).reversed { -dp } else { dp };
        let side = m.dot(n.cross(t));
        if (convex && side < 0.0) || (!convex && side > 0.0) {
            out.push(e);
        }
    }
    out
}

/// The points of `s` farther than `d` inside it: its erosion by a ball of radius `d`. Every face
/// moves `d` inward; where two faces meet concavely the moved ones part, and the erosion's boundary
/// there is a cylinder of radius `d` about the old edge, the moved solid's concave edge rounded
/// at `d` (a ball's patch at each concave corner). Convex edges and corners stay sharp: their
/// moved faces meet. A round of radius at most `d` vanishes: the erosion there is the erosion of
/// the edge it rounded, so it is taken out first, its neighbours meeting in that edge. Declines
/// where another round face would collapse (a rod, ball or tube no thicker than `d`), which
/// changes the solid's topology.
pub(crate) fn offset_inward(s: &Brep, d: f64, feature: &str) -> Result<Brep> {
    // Where the faces' moves refuse (a neck that parts, a flange that goes, a round that collapses),
    // the shrink is built as the solid less the band within `d` of its boundary; the moves' own
    // refusal stands if that declines too. A refusal of the input is never rescued.
    match moved_inward(s, d, feature) {
        Err(e @ (Error::Unsupported(_) | Error::InvalidResult(_) | Error::Numerical(_))) => {
            // The band for a solid of planes or one turned about an axis; a prism on a convex outline
            // by its trimmed offset.
            crate::erode_band::erode(s, d, feature)
                .or_else(|_| crate::prism_erode::shrunk(s, d, feature).unwrap_or_else(|| Err(Error::Unsupported("no shrink rebuilds this".into()))))
                .map_err(|_| e)
        }
        r => r,
    }
}

/// [`offset_inward`] by the faces' own moves.
fn moved_inward(s: &Brep, d: f64, feature: &str) -> Result<Brep> {
    let by: BTreeMap<FaceId, f64> = s.face_ids().map(|f| (f, -d)).collect();
    let sharp = crate::tweak::drop_vanishing_rounds(s, &by)?.map(|(b, _)| b);
    let s = sharp.as_ref().unwrap_or(s);
    if topo::local::radius_collapses(s, None, -d, false) {
        return Err(Error::Unsupported(
            "an inward offset that collapses a round face (a rod, ball or tube no thicker than the offset)".into(),
        ));
    }
    if thin_wall(s, d) {
        return Err(Error::Unsupported(
            "an inward offset past a flat wall's half thickness (the solid parts or vanishes there)".into(),
        ));
    }
    if bends_tighter_than(s, d) {
        return Err(Error::Unsupported(
            "an inward offset past a face's least radius of curvature (its offset folds over)".into(),
        ));
    }
    // Past the guard the input is a fair one: a step that calls it invalid (a round too big for its
    // faces) has met a case this rung does not build, and the next rung may.
    let declined = |e: Error| match e {
        Error::InvalidInput(m) => Error::Unsupported(format!("an inward offset: {m}")),
        e => e,
    };
    let by: BTreeMap<FaceId, f64> = s.face_ids().map(|f| (f, -d)).collect();
    let moved = offset_faces(s, &by).map_err(declined)?;
    let edges = concave_edges(&moved);
    if edges.is_empty() {
        return Ok(moved);
    }
    if rounds_cross(&moved, &edges) {
        return Err(Error::Unsupported(
            "an inward offset whose rounds meet over a convex edge (they cross in a crease there)".into(),
        ));
    }
    blend::fillet_edges(&moved, &edges, d, feature).map_err(declined)
}

/// [`offset_faces`] with the rounds the move goes past taken out first (a convex one moved in, a
/// concave one out, past its radius; see [`crate::tweak::drop_vanishing_rounds`]): their
/// neighbours meet in the edge they rounded, which then moves as any edge does.
pub(crate) fn offset_faces_past_rounds(s: &Brep, by: &BTreeMap<FaceId, f64>) -> Result<Brep> {
    if let Some(grown) = spindle(s, by) {
        return grown;
    }
    match crate::tweak::drop_vanishing_rounds(s, by)? {
        None => offset_faces(s, by),
        Some((sharp, map)) => {
            let by: BTreeMap<FaceId, f64> = by.iter().filter_map(|(f, &d)| Some((*map.get(f)?, d))).collect();
            offset_faces(&sharp, &by)
        }
    }
}

/// A lone ring torus (major `R`, minor `r`) grown by `d` past its hole, `r + d > R`: every point
/// within `r + d` of its spine circle, a spindle. Its boundary is the outer arc of the meridian
/// circle of radius `r + d` about `(R, 0)`, from where it crosses the axis to where it crosses it
/// again, turned once about the axis. `None` for any other solid or move.
fn spindle(s: &Brep, by: &BTreeMap<FaceId, f64>) -> Option<Result<Brep>> {
    let mut faces = s.face_ids();
    let (Some(f), None) = (faces.next(), faces.next()) else { return None };
    let face = s.face(f);
    let Surface::Torus(t) = &face.surface else { return None };
    let d = *by.get(&f)?;
    let rho = t.minor + d;
    if face.reversed || d <= 0.0 || rho <= t.major + tol::LINEAR {
        return None;
    }
    let h = (rho * rho - t.major * t.major).sqrt();
    // From the axis below the spine, round the outside, to the axis above it.
    let top = h.atan2(-t.major);
    let meridian = crate::profile::Profile {
        loops: vec![crate::profile::ProfileLoop {
            segments: vec![
                crate::named(crate::profile::Segment::Arc { center: Vec2::new(t.major, 0.0), radius: rho, start: -top, sweep: 2.0 * top }, "spindle"),
                crate::named(crate::profile::Segment::Line { a: Vec2::new(0.0, h), b: Vec2::new(0.0, -h) }, "axis"),
            ],
        }],
    };
    let o = t.frame.origin;
    Some(crate::math::Frame::from_axis(o, t.frame.z).and_then(|axes| {
        crate::sweep::revolve(&meridian, &crate::math::Frame::new(o, -axes.y, axes.x)?, o, axes.z, std::f64::consts::TAU, "offset")
    }))
}

/// Whether `s` has a flat wall no thicker than `2d`: two plane faces turned apart with the
/// material between them, whose boxes overlap across the gap. Eroding by `d` there parts the solid
/// (a dumbbell's neck) or leaves nothing of it. Boxes overlap where faces need not, so this may
/// decline more than it must, never less.
fn thin_wall(s: &Brep, d: f64) -> bool {
    let planes: Vec<_> = s
        .face_ids()
        .filter_map(|f| match &s.face(f).surface {
            Surface::Plane(pl) => {
                let n = if s.face(f).reversed { -pl.frame.z } else { pl.frame.z };
                Some((n, n.dot(pl.frame.origin), measure::face_bbox(s, f)))
            }
            _ => None,
        })
        .collect();
    planes.iter().enumerate().any(|(i, &(n, c, ref a))| {
        planes.iter().skip(i + 1).any(|&(m, e, ref b)| {
            // Turned apart: m = −n, and the material lies between the planes n·x = c and n·x = −e.
            let gap = c + e;
            n.dot(m) <= -1.0 + tol::TANGENT
                && gap > 0.0
                && gap <= 2.0 * d
                && [(a.min.x, a.max.x, b.min.x, b.max.x), (a.min.y, a.max.y, b.min.y, b.max.y), (a.min.z, a.max.z, b.min.z, b.max.z)]
                    .iter()
                    .all(|&(lo, hi, blo, bhi)| lo <= bhi + gap && blo <= hi + gap)
        })
    })
}

/// Whether a curved face of `s` bends convexly tighter than `d` somewhere: an inward offset there
/// passes the face's centre of curvature and folds over (an elliptic wall past b²/a). Sampled on a
/// 9 × 9 grid of each curved face's parameter box, at the points inside its trims.
fn bends_tighter_than(s: &Brep, d: f64) -> bool {
    let outlines = measure::Outlines::new(s);
    s.face_ids().any(|f| {
        let surface = &s.face(f).surface;
        // A plane, cylinder, cone, ball or torus moves onto its own exact offset; where one runs
        // out (a rod, a ball, a tube) the round checks see it, and a cone's tip just moves.
        if matches!(surface, Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_)) {
            return false;
        }
        let dom = topo::face_domain(s, f);
        let at = |i: u32, lo: f64, hi: f64| lo + (hi - lo) * f64::from(i) / 8.0;
        (0..=8).any(|i| {
            (0..=8).any(|j| {
                let uv = Vec2::new(at(i, dom.lo.x, dom.hi.x), at(j, dom.lo.y, dom.hi.y));
                dom.winding(uv) != 0 && outlines.curvature(surface.eval(uv.x, uv.y)).is_some_and(|[k1, _]| k1 * d >= 1.0)
            })
        })
    })
}

/// Whether two of `edges` (the concave ones of `b`) meet at a vertex another edge also reaches.
/// The erosion's cylinders about them cross there in a crease; a fillet would swing a ball round
/// it instead. A vertex where only concave edges meet takes a ball's patch, which is the erosion's
/// own boundary there, and a vertex with one concave edge ends its round on the faces it meets.
pub(crate) fn rounds_cross(b: &Brep, edges: &[EdgeId]) -> bool {
    let concave: BTreeSet<EdgeId> = edges.iter().copied().collect();
    let mut at = BTreeMap::new();
    for e in b.edge_ids() {
        let edge = b.edge(e);
        if edge.curve.is_none() {
            continue;
        }
        let ends: BTreeSet<_> = [edge.start, edge.end].into_iter().collect();
        for v in ends {
            let (all, hollow) = at.entry(v).or_insert((0_usize, 0_usize));
            *all += 1;
            if concave.contains(&e) {
                *hollow += 1;
            }
        }
    }
    at.values().any(|&(all, hollow)| hollow >= 2 && all > hollow)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Frame;
    use std::f64::consts::PI;

    fn prism(pts: &[[f64; 2]], h: f64) -> Brep {
        let pts: Vec<Vec2> = pts.iter().map(|p| Vec2::new(p[0], p[1])).collect();
        let names: Vec<String> = (0..pts.len()).map(|i| format!("e{i}")).collect();
        let names: Vec<&str> = names.iter().map(String::as_str).collect();
        crate::sweep::extrude(&crate::profile::Profile::polygon(&pts, &names), &Frame::WORLD, h, "p").unwrap()
    }

    fn close(got: f64, want: f64) {
        assert!((got - want).abs() < 1e-7 * want.max(1.0), "{got} against {want}");
    }

    #[test]
    fn an_inward_offset_keeps_convex_edges_sharp() {
        // A 10 × 8 × 6 block offset −1 is the 8 × 6 × 4 block: an erosion's convex edges stay sharp.
        let b = prism(&[[0.0, 0.0], [10.0, 0.0], [10.0, 8.0], [0.0, 8.0]], 6.0);
        let o = crate::offset(&b, -1.0, "o").unwrap();
        close(measure::volume(&o), 192.0);
        close(measure::area(&o), 208.0);
    }

    #[test]
    fn an_inward_offset_rounds_a_concave_edge_about_it() {
        // An L (arms 20 × 5 and 5 × 15), 8 tall, offset −1: its outline eroded is the arms' boxes
        // 18 × 3 and 3 × 10, and at the concave corner the unit square past their mitre less the
        // quarter disc about the old edge, 1 − π/4; 6 tall. Its outline's length is 60 + π/2.
        let b = prism(&[[0.0, 0.0], [20.0, 0.0], [20.0, 5.0], [5.0, 5.0], [5.0, 15.0], [0.0, 15.0]], 8.0);
        let o = crate::offset(&b, -1.0, "o").unwrap();
        let plan = 85.0 - PI / 4.0;
        close(measure::volume(&o), plan * 6.0);
        close(measure::area(&o), 2.0 * plan + (60.0 + PI / 2.0) * 6.0);
    }

    #[test]
    fn a_torus_offset_inward_thins_its_tube() {
        // Torus R 10, r 3, offset −1.5: the torus of tube 1.5, V = 2π²Rr², A = 4π²Rr.
        let t = crate::primitive::torus(&Frame::WORLD, 10.0, 3.0, "t").unwrap();
        let o = crate::offset(&t, -1.5, "o").unwrap();
        close(measure::volume(&o), 2.0 * PI * PI * 10.0 * 1.5 * 1.5);
        close(measure::area(&o), 4.0 * PI * PI * 10.0 * 1.5);
    }

    #[test]
    fn an_inward_offset_past_a_wall_or_a_bend_declines() {
        // A dumbbell whose neck is 2 thick: offset −1.5 parts it; −0.5 keeps it whole. A wall on a
        // spline through an ellipse 12 × 8 bends tightest at the ends of its long axis, radius
        // 8²/12 = 5.3: tighter than 6, not than 4. A ball's collapse is the round checks' (its
        // offset is exact), so it never bends too tight here.
        let bell = prism(
            &[[0.0, 0.0], [10.0, 0.0], [10.0, 4.0], [14.0, 4.0], [14.0, 0.0], [24.0, 0.0], [24.0, 10.0], [14.0, 10.0], [14.0, 6.0], [10.0, 6.0], [10.0, 10.0], [0.0, 10.0]],
            6.0,
        );
        assert!(thin_wall(&bell, 1.5) && !thin_wall(&bell, 0.5));
        let pts: Vec<Vec2> = (0..24)
            .map(|k| {
                let a = std::f64::consts::TAU * f64::from(k) / 24.0;
                Vec2::new(12.0 * a.cos(), 8.0 * a.sin())
            })
            .collect();
        let outline = crate::profile::Profile::points(&pts, crate::profile::PointsInterp::PeriodicSpline, "wall").unwrap();
        let can = crate::sweep::extrude(&outline, &Frame::WORLD, 10.0, "can").unwrap();
        assert!(bends_tighter_than(&can, 6.0) && !bends_tighter_than(&can, 4.0));
        let ball = crate::primitive::sphere(&Frame::WORLD, 2.0, "b").unwrap();
        assert!(!bends_tighter_than(&ball, 2.5));
    }

    /// `s` with its convex edges rounded `r`.
    fn rounded(s: Brep, r: f64) -> Brep {
        let e: Vec<EdgeId> = crate::convex_edges(&s).unwrap();
        blend::fillet_edges(&s, &e, r, "r").unwrap()
    }

    #[test]
    fn an_inward_offset_past_a_puck_s_rounds_is_the_sharp_puck_s() {
        // A puck of radius 6, 10 tall, both rims rounded 2: offset −3 (past the rounds) is the
        // puck of radius 3, 4 tall; offset −2 (just to them) the puck of radius 4, 6 tall.
        let puck = rounded(crate::primitive::cylinder(&Frame::WORLD, 6.0, 10.0, "c").unwrap(), 2.0);
        let past = crate::offset(&puck, -3.0, "o").unwrap();
        close(measure::volume(&past), PI * 9.0 * 4.0);
        close(measure::area(&past), 2.0 * PI * 9.0 + 2.0 * PI * 3.0 * 4.0);
        let by = crate::offset(&puck, -2.0, "o").unwrap();
        close(measure::volume(&by), PI * 16.0 * 6.0);
        close(measure::area(&by), 2.0 * PI * 16.0 + 2.0 * PI * 4.0 * 6.0);
    }

    #[test]
    fn an_inward_offset_past_a_hemisphere_s_round_is_a_cap() {
        // A hemisphere of radius 5, its rim rounded 1, offset −1.5: the ball of radius 3.5 above
        // the plane 1.5 up, a cap 2 high, V = πh²(3R − h)/3, A = 2πRh + π(R² − (R − h)²).
        let ball = crate::primitive::sphere(&Frame::WORLD, 5.0, "b").unwrap();
        let below = crate::primitive::block(&Frame::WORLD.translated(crate::math::Vec3::new(-6.0, -6.0, -6.0)), crate::math::Vec3::new(12.0, 12.0, 6.0), "k").unwrap();
        let half = rounded(crate::boolean::difference(&ball, &below).unwrap(), 1.0);
        let o = crate::offset(&half, -1.5, "o").unwrap();
        let (r, h) = (3.5, 2.0);
        close(measure::volume(&o), PI * h * h * (3.0 * r - h) / 3.0);
        close(measure::area(&o), 2.0 * PI * r * h + PI * (r * r - (r - h) * (r - h)));
    }

    #[test]
    fn an_inward_offset_past_a_frustum_s_rounds_is_the_sharp_frustum_s() {
        // A frustum of radii 6 and 3, 6 tall, both rims rounded 1.5, offset −2: the sharp frustum's
        // erosion, its flat ends 2 in and its side's line ρ = 6 − z/2 moved 2 in along its normal,
        // √5 across: the frustum from z = 2 to 4 of radii 5 − √5 and 4 − √5, its side √5 long.
        let k = rounded(crate::primitive::cone(&Frame::WORLD, 6.0, 3.0, 6.0, "k").unwrap(), 1.5);
        let o = crate::offset(&k, -2.0, "o").unwrap();
        let (a, c) = (5.0 - 5f64.sqrt(), 4.0 - 5f64.sqrt());
        close(measure::volume(&o), PI * 2.0 / 3.0 * (a * a + a * c + c * c));
        close(measure::area(&o), PI * (a * a + c * c) + PI * (a + c) * 5f64.sqrt());
    }

    #[test]
    fn an_inward_offset_past_a_turned_post_s_round_is_the_sharp_post_s() {
        // A post of radius 5, 6 tall, under a frustum 5 to 2 over 4, the step between rounded 1,
        // offset −1.5: the cylinder of radius 3.5 from z = 1.5 meets the cone's side moved in
        // (ρ = 3.125 − 0.75·(z − 6)) at z = 5.5, which runs to the top moved down to 8.5, ρ = 1.25.
        let post = crate::boolean::union(
            &crate::primitive::cylinder(&Frame::WORLD, 5.0, 6.0, "c").unwrap(),
            &crate::primitive::cone(&Frame::WORLD.translated(crate::math::Vec3::new(0.0, 0.0, 6.0)), 5.0, 2.0, 4.0, "k").unwrap(),
        )
        .unwrap();
        let step: Vec<EdgeId> = crate::convex_edges(&post)
            .unwrap()
            .into_iter()
            .filter(|&e| post.edge(e).curve.as_ref().is_some_and(|c| (c.eval(post.edge(e).range.0).z - 6.0).abs() < 1e-6))
            .collect();
        let post = blend::fillet_edges(&post, &step, 1.0, "r").unwrap();
        let o = crate::offset(&post, -1.5, "o").unwrap();
        close(measure::volume(&o), PI * (12.25 * 4.0 + (12.25 + 3.5 * 1.25 + 1.5625)));
        close(measure::area(&o), PI * (12.25 + 28.0 + 4.75 * 3.75 + 1.5625));
    }

    /// The solid of revolution about z whose half section is bounded, anticlockwise, by `path`:
    /// lines between points and arcs `(centre, radius, from, to)` in angle. Its volume and area by
    /// Pappus and Green: V = 2π∮ρ²/2 dz, A = 2π∮ρ ds, each piece in closed form.
    enum Piece {
        Line([f64; 2], [f64; 2]),
        Arc([f64; 2], f64, f64, f64),
    }
    fn turned(path: &[Piece]) -> (f64, f64) {
        let (mut v, mut a) = (0.0, 0.0);
        for piece in path {
            match *piece {
                Piece::Line([r0, z0], [r1, z1]) => {
                    v += (z1 - z0) * (r0 * r0 + r0 * r1 + r1 * r1) / 6.0;
                    a += 0.5 * (r0 + r1) * ((r1 - r0).hypot(z1 - z0));
                }
                Piece::Arc([c, _], d, t0, t1) => {
                    let f = |t: f64| 0.5 * d * (c * c * t.sin() + c * d * (t + t.sin() * t.cos()) + d * d * (t.sin() - t.sin().powi(3) / 3.0));
                    v += f(t1) - f(t0);
                    // An arc's length counts whichever way it runs.
                    let way = (t1 - t0).signum();
                    a += way * d * (c * (t1 - t0) + d * (t1.sin() - t0.sin()));
                }
            }
        }
        (2.0 * PI * v, 2.0 * PI * a)
    }

    /// A plate of radius 8, 2 thick, under a frustum of radii 4 and 1, 6 tall, the root between
    /// them rounded `r`.
    fn cone_boss(r: f64) -> Brep {
        let plate = crate::primitive::cylinder(&Frame::WORLD.translated(crate::math::Vec3::new(0.0, 0.0, -2.0)), 8.0, 2.0, "p").unwrap();
        let boss = crate::primitive::cone(&Frame::WORLD, 4.0, 1.0, 6.0, "k").unwrap();
        let sharp = crate::boolean::union(&plate, &boss).unwrap();
        let root = concave_edges(&sharp);
        blend::fillet_edges(&sharp, &root, r, "r").unwrap()
    }

    /// The half section of the sharp cone boss grown `d`: the plate's foot moved down `d` and its
    /// rim out `d` with arcs of `d` about (8, −2) and (8, 0); the plate's top up `d` to where it
    /// meets the cone's side moved out `d` along (2, 1)/√5; that side up to the arc of `d` about
    /// (1, 6); the top up `d`.
    fn cone_boss_grown(d: f64) -> (f64, f64) {
        let n = [2.0 / 5f64.sqrt(), 1.0 / 5f64.sqrt()];
        // The side (4, 0) + t(−1, 2)/√5 moved out by d, where it reaches the plate's top z = d.
        let t = (d - d * n[1]) * 5f64.sqrt() / 2.0;
        let meet = [4.0 - t / 5f64.sqrt() + d * n[0], d];
        let lip = [1.0 + d * n[0], 6.0 + d * n[1]];
        turned(&[
            Piece::Line([0.0, -2.0 - d], [8.0, -2.0 - d]),
            Piece::Arc([8.0, -2.0], d, -PI / 2.0, 0.0),
            Piece::Line([8.0 + d, -2.0], [8.0 + d, 0.0]),
            Piece::Arc([8.0, 0.0], d, 0.0, PI / 2.0),
            Piece::Line([8.0, d], meet),
            Piece::Line(meet, lip),
            Piece::Arc([1.0, 6.0], d, n[1].atan2(n[0]), PI / 2.0),
            Piece::Line([1.0, 6.0 + d], [0.0, 6.0 + d]),
        ])
    }

    #[test]
    fn a_cone_boss_grown_by_its_root_round_is_no_closing_hole() {
        // The root round 1 grown by exactly 1 through the solid's own offset (the one the facade
        // calls): the round is taken out, not refused as a hole closing; the sharp boss grown 1.
        let (v, a) = cone_boss_grown(1.0);
        let grown = crate::glue::offset(&cone_boss(1.0), 1.0).unwrap();
        close(measure::volume(&grown), v);
        close(measure::area(&grown), a);
    }

    #[test]
    fn a_cone_boss_grown_twice_its_root_round_is_the_sharp_boss_grown() {
        // The root round 1.5, grown 3: the plate's rim lies 4 from the root, inside 3 + 1.5, and the
        // growth is still the sharp solid's.
        let d = 3.0;
        let (v, a) = cone_boss_grown(d);
        let grown = crate::offset(&cone_boss(1.5), d, "o").unwrap();
        close(measure::volume(&grown), v);
        close(measure::area(&grown), a);
    }

    #[test]
    fn a_move_past_a_round_not_tangent_to_its_faces_declines() {
        // A puck of radius 6, 10 tall, its top corner cut by an arc of radius 1.2 about (5, 9),
        // which meets the side and the top at an angle: no rolling-ball round, so moving in past
        // it declines.
        let s = 0.44f64.sqrt();
        let (a0, a1) = (s.atan2(1.0), 1f64.atan2(s));
        let profile = crate::profile::Profile {
            loops: vec![crate::profile::ProfileLoop {
                segments: vec![
                    crate::named(crate::profile::Segment::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(6.0, 0.0) }, "foot"),
                    crate::named(crate::profile::Segment::Line { a: Vec2::new(6.0, 0.0), b: Vec2::new(6.0, 9.0 + s) }, "side"),
                    crate::named(crate::profile::Segment::Arc { center: Vec2::new(5.0, 9.0), radius: 1.2, start: a0, sweep: a1 - a0 }, "cut"),
                    crate::named(crate::profile::Segment::Line { a: Vec2::new(5.0 + s, 10.0), b: Vec2::new(0.0, 10.0) }, "top"),
                    crate::named(crate::profile::Segment::Line { a: Vec2::new(0.0, 10.0), b: Vec2::new(0.0, 0.0) }, "axis"),
                ],
            }],
        };
        let axes = Frame::from_axis(crate::math::Vec3::ZERO, crate::math::Vec3::Z).unwrap();
        let puck = crate::sweep::revolve(&profile, &Frame::new(crate::math::Vec3::ZERO, -axes.y, axes.x).unwrap(), crate::math::Vec3::ZERO, axes.z, std::f64::consts::TAU, "c").unwrap();
        let by: BTreeMap<FaceId, f64> = puck.face_ids().map(|f| (f, -2.0)).collect();
        let e = crate::tweak::drop_vanishing_rounds(&puck, &by).unwrap_err();
        assert!(matches!(&e, Error::Unsupported(m) if m.contains("not tangent")), "{e}");
        // The shrink itself is the band's: every point 2 inside the cut puck. The cut's ends lie
        // 2.6 from the corner (4, 8) of the shrunk drum and its centre further, so that drum, radius
        // 4 from z = 2 to 8, is all of it.
        let o = crate::offset(&puck, -2.0, "o").unwrap();
        close(measure::volume(&o), PI * 16.0 * 6.0);
        close(measure::area(&o), 2.0 * PI * 16.0 + 2.0 * PI * 4.0 * 6.0);
        assert!(crate::check::check(&o).is_empty());
    }

    #[test]
    fn a_move_past_a_round_another_face_meets_declines() {
        // A puck whose top rim is rounded 2, with a boss of radius 4.5 standing on the round itself:
        // the boss's foot lies in the corner the round cut off, so the round is no ring between two
        // faces, and moving in past it declines.
        let puck = crate::primitive::cylinder(&Frame::WORLD, 6.0, 10.0, "c").unwrap();
        let rim: Vec<EdgeId> = crate::convex_edges(&puck)
            .unwrap()
            .into_iter()
            .filter(|&e| puck.edge(e).curve.as_ref().is_some_and(|c| (c.eval(puck.edge(e).range.0).z - 10.0).abs() < 1e-6))
            .collect();
        let puck = blend::fillet_edges(&puck, &rim, 2.0, "r").unwrap();
        let boss = crate::primitive::cylinder(&Frame::WORLD.translated(crate::math::Vec3::new(0.0, 0.0, 9.9)), 4.5, 1.1, "b").unwrap();
        let bossed = crate::boolean::union(&puck, &boss).unwrap();
        let by: BTreeMap<FaceId, f64> = bossed.face_ids().map(|f| (f, -3.0)).collect();
        let e = crate::tweak::drop_vanishing_rounds(&bossed, &by).unwrap_err();
        assert!(matches!(&e, Error::Unsupported(m) if m.contains("round")), "{e}");
        // The shrink itself the band builds. Its volume by a second route: the half section's
        // points at least 3 from its boundary (the axis is none: its mirror is never nearer), row
        // by row in z, each row out to where that distance first falls under 3, by bisection; then
        // 2π∫ρ²/2 dz by Simpson. The section: foot, side to the round's start, the round of 2 about
        // (4, 8) up to where the boss's side ρ = 4.5 meets it, that side, the boss's top.
        let o = crate::offset(&bossed, -3.0, "o").unwrap();
        assert!(crate::check::check(&o).is_empty() && o.face_ids().all(|f| !o.face(f).names.is_empty()));
        let foot = 8.0 + (4.0f64 - 0.25).sqrt();
        let seg = |q: Vec2, a: Vec2, b: Vec2| {
            let d = b - a;
            let s = ((q - a).dot(d) / d.dot(d)).clamp(0.0, 1.0);
            (a + d * s).dist(q)
        };
        let (c, top) = (Vec2::new(4.0, 8.0), (foot - 8.0f64).atan2(0.5));
        let arc = |q: Vec2| {
            let w = q - c;
            let ang = w.y.atan2(w.x);
            if (0.0..=top).contains(&ang) { (w.norm() - 2.0).abs() } else { q.dist(Vec2::new(6.0, 8.0)).min(q.dist(Vec2::new(4.5, foot))) }
        };
        let near = |q: Vec2| {
            [
                seg(q, Vec2::new(0.0, 0.0), Vec2::new(6.0, 0.0)),
                seg(q, Vec2::new(6.0, 0.0), Vec2::new(6.0, 8.0)),
                arc(q),
                seg(q, Vec2::new(4.5, foot), Vec2::new(4.5, 11.0)),
                seg(q, Vec2::new(4.5, 11.0), Vec2::new(0.0, 11.0)),
            ]
            .into_iter()
            .fold(f64::INFINITY, f64::min)
        };
        let reach = |z: f64| {
            if near(Vec2::new(0.0, z)) < 3.0 {
                return 0.0;
            }
            let (mut lo, mut hi) = (0.0, 6.0);
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if near(Vec2::new(mid, z)) >= 3.0 { lo = mid } else { hi = mid }
            }
            lo
        };
        // The body runs from the foot moved up 3 to the boss's top moved down 3, z 3 to 8, where
        // its rows start and stop at once: Simpson over just that span, no jump inside it.
        let (z0, z1) = (3.0, 8.0);
        let n = 6000;
        let h = (z1 - z0) / f64::from(n);
        let v: f64 = (0..=n)
            .map(|i| {
                let r = reach(z0 + h * f64::from(i));
                PI * r * r * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }
            })
            .sum::<f64>()
            * h
            / 3.0;
        // The rows' ends kink where the nearest feature changes; Simpson on 6000 rows holds to about
        // 5e-9 here (it moves by 7e-7 mm³ from 6000 to 60000 rows).
        assert!((measure::volume(&o) - v).abs() < 1e-7 * v, "{} against {v}", measure::volume(&o));
    }

    #[test]
    fn a_growth_past_a_root_round_is_the_sharp_root_s() {
        // A puck of radius 6, 4 tall, under a boss of radius 2, 4 tall, the root between them
        // rounded 0.5: grown by 1 the root's round is gone, and the solid is the sharp stepped
        // puck grown by 1, built here without the round.
        let at = |z: f64| Frame::WORLD.translated(crate::math::Vec3::new(0.0, 0.0, z));
        let sharp = crate::boolean::union(
            &crate::primitive::cylinder(&Frame::WORLD, 6.0, 4.0, "p").unwrap(),
            &crate::primitive::cylinder(&at(4.0), 2.0, 4.0, "b").unwrap(),
        )
        .unwrap();
        let root = concave_edges(&sharp);
        assert_eq!(root.len(), 1);
        let rooted = blend::fillet_edges(&sharp, &root, 0.5, "r").unwrap();
        let (grown, want) = (crate::offset(&rooted, 1.0, "o").unwrap(), crate::offset(&sharp, 1.0, "o").unwrap());
        close(measure::volume(&grown), measure::volume(&want));
        close(measure::area(&grown), measure::area(&want));
        // Short of the round's radius the round stays, a round of 0.25 filling the root's corner.
        assert!(measure::volume(&crate::offset(&rooted, 0.25, "o").unwrap()) > measure::volume(&crate::offset(&sharp, 0.25, "o").unwrap()));
    }

    #[test]
    fn a_torus_grown_past_its_hole_is_a_spindle() {
        // brep-bench offset/torus-grown-past-its-hole: R 4, r 2, grown 3; s = 5, c = √(s² − R²) = 3,
        // φ = acos(R/s): V = 2π(πRs² + 2c³/3 − R(s²φ − Rc)), A = 2π(2Rs(π − φ) + 2sc).
        let t = crate::primitive::torus(&Frame::WORLD, 4.0, 2.0, "t").unwrap();
        let o = crate::offset(&t, 3.0, "o").unwrap();
        let (r, s, c) = (4.0, 5.0, 3.0);
        let phi = f64::acos(r / s);
        close(measure::volume(&o), 2.0 * PI * (PI * r * s * s + 2.0 * c * c * c / 3.0 - r * (s * s * phi - r * c)));
        close(measure::area(&o), 2.0 * PI * (2.0 * r * s * (PI - phi) + 2.0 * s * c));
        // Short of the hole it is the torus of tube 2 + 1.
        close(measure::volume(&crate::offset(&t, 1.0, "o").unwrap()), 2.0 * PI * PI * 4.0 * 9.0);
    }

    #[test]
    fn an_inward_offset_past_a_ball_tipped_cone_s_tip_is_the_sharp_cone_s() {
        // A cone of radius 6 and height 12 whose tip is rounded by a ball of radius 1 (tangent
        // where the side reaches (2/√5, 12 − 4/√5)), offset −1.5: the sharp cone's erosion. The
        // side moves in 1.5, so its tip comes down 1.5/sin a = 1.5√5; the base comes up 1.5. The
        // cone of height h = 12 − 1.5√5 − 1.5 and radius h/2: V = πh³/12, A = πh²(1 + √5)/4.
        let s5 = 5f64.sqrt();
        let c = 12.0 - s5;
        let from = (12.0 - 4.0 / s5 - c).atan2(2.0 / s5);
        let profile = crate::profile::Profile {
            loops: vec![crate::profile::ProfileLoop {
                segments: vec![
                    crate::named(crate::profile::Segment::Line { a: Vec2::new(0.0, 0.0), b: Vec2::new(6.0, 0.0) }, "foot"),
                    crate::named(crate::profile::Segment::Line { a: Vec2::new(6.0, 0.0), b: Vec2::new(2.0 / s5, 12.0 - 4.0 / s5) }, "side"),
                    crate::named(crate::profile::Segment::Arc { center: Vec2::new(0.0, c), radius: 1.0, start: from, sweep: PI / 2.0 - from }, "tip"),
                    crate::named(crate::profile::Segment::Line { a: Vec2::new(0.0, c + 1.0), b: Vec2::new(0.0, 0.0) }, "axis"),
                ],
            }],
        };
        let axes = Frame::from_axis(crate::math::Vec3::ZERO, crate::math::Vec3::Z).unwrap();
        let cone = crate::sweep::revolve(&profile, &Frame::new(crate::math::Vec3::ZERO, -axes.y, axes.x).unwrap(), crate::math::Vec3::ZERO, axes.z, std::f64::consts::TAU, "c").unwrap();
        let o = crate::offset(&cone, -1.5, "o").unwrap();
        let h = 12.0 - 1.5 * s5 - 1.5;
        close(measure::volume(&o), PI * h * h * h / 12.0);
        close(measure::area(&o), PI * h * h * (1.0 + s5) / 4.0);
    }

    #[test]
    fn a_grooved_drum_grown_past_its_groove_fills_it_and_keeps_the_notch() {
        // brep-bench offset/grooved-drum-grown: a drum of radius 10, 10 tall, a ring groove from
        // radius 7 out, 1.6 wide (4.2 to 5.8), grown by 1. Every point of the groove lies within
        // 0.8 of a wall, so it fills; at its mouth the rims' arcs of 1 about (10, 4.2) and
        // (10, 5.8) cross at (10.6, 5) and leave a notch. The faces' own move cannot follow the
        // walls meeting (and would lose the rims and the notch); the turned growth builds it.
        let at = |z: f64| Frame::WORLD.translated(crate::math::Vec3::new(0.0, 0.0, z));
        let disc = |r: f64, z0: f64, z1: f64| crate::primitive::cylinder(&at(z0), r, z1 - z0, "s").unwrap();
        let ring = crate::boolean::difference(&disc(11.0, 4.2, 5.8), &disc(7.0, 3.2, 6.8)).unwrap();
        let drum = crate::boolean::difference(&disc(10.0, 0.0, 10.0), &ring).unwrap();
        let grown = crate::glue::offset(&drum, 1.0).unwrap();
        let k = 0.8f64.atan2(0.6);
        let (v, a) = turned(&[
            Piece::Line([0.0, -1.0], [10.0, -1.0]),
            Piece::Arc([10.0, 0.0], 1.0, -PI / 2.0, 0.0),
            Piece::Line([11.0, 0.0], [11.0, 4.2]),
            Piece::Arc([10.0, 4.2], 1.0, 0.0, k),
            Piece::Arc([10.0, 5.8], 1.0, -k, 0.0),
            Piece::Line([11.0, 5.8], [11.0, 10.0]),
            Piece::Arc([10.0, 10.0], 1.0, 0.0, PI / 2.0),
            Piece::Line([10.0, 11.0], [0.0, 11.0]),
        ]);
        close(measure::volume(&grown), v);
        close(measure::area(&grown), a);
        assert!(crate::check::check(&grown).is_empty());
        assert!(grown.face_ids().all(|f| !grown.face(f).names.is_empty()));
    }

    #[test]
    fn a_flanged_drum_shrunk_past_its_flange_keeps_a_ridge() {
        // A drum of radius 8 from z = 0 to 6, a flange out to radius 11 from z = 2.2 to 3.8,
        // shrunk by 1. Every point of the flange is within 0.8 of its faces, so it goes; the drum
        // shrinks to radius 7, z 1 to 5, sharp at its rims; where the flange met it, tubes of 1
        // about its root circles (8, 2.2) and (8, 3.8) leave a ridge out to where they cross,
        // (7.4, 3). Its half section, by Pappus.
        let at = |z: f64| Frame::WORLD.translated(crate::math::Vec3::new(0.0, 0.0, z));
        let drum = crate::boolean::union(
            &crate::primitive::cylinder(&Frame::WORLD, 8.0, 6.0, "d").unwrap(),
            &crate::primitive::cylinder(&at(2.2), 11.0, 1.6, "f").unwrap(),
        )
        .unwrap();
        let o = crate::offset(&drum, -1.0, "o").unwrap();
        let (v, a) = ridge_drum();
        // A second route: the drum 7 × 4 and the ridge by Pappus on its own, its section between
        // ρ = 7 and the two arcs, 2π∫∫ρ, by Simpson's rule in z (smooth on each half).
        let ridge = |z: f64| {
            // The ridge's outer edge at height z: the arc about (8, 2.2) below z = 3, about (8, 3.8) above.
            let c = if z <= 3.0 { 2.2 } else { 3.8 };
            8.0 - (1.0 - (z - c) * (z - c)).sqrt()
        };
        let simpson = |f: &dyn Fn(f64) -> f64, a: f64, b: f64| {
            let n = 2000;
            let h = (b - a) / f64::from(n);
            (0..=n).map(|i| f(a + h * f64::from(i)) * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0
        };
        let shell = |z: f64| PI * (ridge(z) * ridge(z) - 49.0);
        let v2 = PI * 49.0 * 4.0 + simpson(&shell, 2.2, 3.0) + simpson(&shell, 3.0, 3.8);
        close(v, v2);
        close(measure::volume(&o), v);
        close(measure::area(&o), a);
        assert!(crate::check::check(&o).is_empty());
        assert!(o.face_ids().all(|f| !o.face(f).names.is_empty()));
    }

    /// The flanged drum shrunk by 1, its half section: the side at radius 7 from z = 1 up to the
    /// arc of 1 about (8, 2.2), which runs from (7, 2.2) up and out to (7.4, 3), the arc of 1 about
    /// (8, 3.8) on from there to (7, 3.8), the side on to z = 5, the top.
    fn ridge_drum() -> (f64, f64) {
        // Angles about each centre: (7, 2.2) is π from (8, 2.2), and (7.4, 3) is at (−0.6, 0.8),
        // so the lower arc turns from π back to atan2(0.8, −0.6), clockwise; the upper one from
        // atan2(−0.8, −0.6) on to π, clockwise too.
        let lo = 0.8f64.atan2(-0.6);
        let hi = (-0.8f64).atan2(-0.6);
        turned(&[
            Piece::Line([0.0, 1.0], [7.0, 1.0]),
            Piece::Line([7.0, 1.0], [7.0, 2.2]),
            Piece::Arc([8.0, 2.2], 1.0, PI, lo),
            Piece::Arc([8.0, 3.8], 1.0, hi + 2.0 * PI, PI),
            Piece::Line([7.0, 3.8], [7.0, 5.0]),
            Piece::Line([7.0, 5.0], [0.0, 5.0]),
        ])
    }

    #[test]
    fn a_dumbbell_shrunk_past_its_neck_splits_in_two() {
        // brep-bench offset/dumbbell-split: two 10 × 10 squares joined by a neck 4 long and 2 wide,
        // 6 tall, shrunk by 1.5. The neck goes and two bodies are left (the case keeps both), each
        // 3 tall: the square 7 × 7 and a bulge towards the lost neck between arcs of 1.5 about the
        // neck's corners (10, 4) and (10, 6), which leave x = 8.5 at y = 4 and y = 6 and meet at
        // (10 − √5/2, 5). The bulge: the strip 8.5..x, 4..6 under those arcs, by its own integral.
        let pts = [[0.0, 0.0], [10.0, 0.0], [10.0, 4.0], [14.0, 4.0], [14.0, 0.0], [24.0, 0.0], [24.0, 10.0], [14.0, 10.0], [14.0, 6.0], [10.0, 6.0], [10.0, 10.0], [0.0, 10.0]];
        let bell = prism(&pts, 6.0);
        let o = crate::offset(&bell, -1.5, "o").unwrap();
        // The bulge over x from 8.5 to 10 − √5/2: between y = 4 + s and 6 − s, s = √(2.25 − u²) with
        // u = x − 10, so its area is 2(1.5 − √5/2) − 2∫s du, by the antiderivative of √(r² − u²).
        let r = 1.5f64;
        let prim = |u: f64| 0.5 * (u * (r * r - u * u).sqrt() + r * r * (u / r).asin());
        let (u0, u1) = (-1.5, -(5f64.sqrt()) / 2.0);
        let bulge = 2.0 * (1.5 - 5f64.sqrt() / 2.0) - 2.0 * (prim(u1) - prim(u0));
        let section = 49.0 + bulge;
        // Its outline: the square's three full sides (21), the side x = 8.5 less the mouth (7 − 2),
        // and the two arcs, each from the angle π to atan2(1, −√5/2) about its corner.
        let arc = 1.5 * (PI - 1f64.atan2(-(5f64.sqrt()) / 2.0));
        let run = 21.0 + 5.0 + 2.0 * arc;
        // A second route to the section: Green's ∮x dy round its outline, the left body's lines and
        // its two arcs (about (10, 4) from π down to the meeting angle, about (10, 6) on to π).
        let meet = 1f64.atan2(-(5f64.sqrt()) / 2.0);
        let line = |a: [f64; 2], b: [f64; 2]| 0.5 * (a[0] + b[0]) * (b[1] - a[1]);
        let arc = |c: [f64; 2], t0: f64, t1: f64| {
            // ∫ x dy with x = cx + r cos t, y = cy + r sin t: r∫(cx + r cos t) cos t dt.
            let f = |t: f64| r * (c[0] * t.sin() + r * 0.5 * (t + t.sin() * t.cos()));
            f(t1) - f(t0)
        };
        let green = line([1.5, 1.5], [8.5, 1.5]) + line([8.5, 1.5], [8.5, 4.0]) + arc([10.0, 4.0], PI, meet)
            + arc([10.0, 6.0], -meet, -PI) + line([8.5, 6.0], [8.5, 8.5]) + line([8.5, 8.5], [1.5, 8.5]) + line([1.5, 8.5], [1.5, 1.5]);
        close(green, section);
        close(measure::volume(&o), 2.0 * 3.0 * section);
        close(measure::area(&o), 2.0 * (2.0 * section + 3.0 * run));
        // The case: "The neck disappears, leaving two separate bodies; keep both." Two shells of one
        // solid, the checker clean on it, every face named.
        assert_eq!(o.shell_ids().count(), 2);
        assert!(crate::check::check(&o).is_empty());
        assert!(o.face_ids().all(|f| !o.face(f).names.is_empty()));
    }

    #[test]
    fn a_shrink_built_from_the_band_agrees_with_the_moves() {
        // A stepped puck, its root rounded 0.5, shrunk by 1: the faces' moves build it (the root
        // round grows to 1.5), and so does the band, whose slab over the root round reaches past
        // the round's centre and is clipped there. The two routes agree.
        let at = |z: f64| Frame::WORLD.translated(crate::math::Vec3::new(0.0, 0.0, z));
        let sharp = crate::boolean::union(
            &crate::primitive::cylinder(&Frame::WORLD, 6.0, 4.0, "p").unwrap(),
            &crate::primitive::cylinder(&at(4.0), 3.0, 4.0, "b").unwrap(),
        )
        .unwrap();
        let root = concave_edges(&sharp);
        let rooted = blend::fillet_edges(&sharp, &root, 0.5, "r").unwrap();
        let moved = crate::offset(&rooted, -1.0, "o").unwrap();
        let banded = crate::erode_band::erode(&rooted, 1.0, "o").unwrap();
        close(measure::volume(&banded), measure::volume(&moved));
        close(measure::area(&banded), measure::area(&moved));
        assert!(crate::check::check(&banded).is_empty());
    }

    #[test]
    fn a_shrink_the_band_cannot_build_declines() {
        // A prism on a spline outline: neither plane faces nor a turned solid.
        let pts: Vec<Vec2> = (0..12)
            .map(|k| {
                let a = std::f64::consts::TAU * f64::from(k) / 12.0;
                Vec2::new(6.0 * a.cos(), 4.0 * a.sin())
            })
            .collect();
        let outline = crate::profile::Profile::points(&pts, crate::profile::PointsInterp::PeriodicSpline, "wall").unwrap();
        let can = crate::sweep::extrude(&outline, &Frame::WORLD, 5.0, "can").unwrap();
        assert!(matches!(crate::erode_band::erode(&can, 1.0, "o"), Err(Error::Unsupported(_))));
    }

    #[test]
    fn a_pyramid_opened_by_a_ball_is_its_inner_body_grown_by_steiner() {
        // brep-bench fillet/rectangular-pyramid-all-edges: a block 20 × 12 × 12 cut by two sides
        // (normals (0, ±2, 1) through (0, ±6, 0)) and two ends ((±6, 0, 5) through (±10, 0, 0)),
        // shrunk by 3/2 and grown back. The shrunk body Q is a convex polyhedron of planes, and a
        // convex body grown by r holds Steiner's V(Q) + S(Q)r + M(Q)r² + 4πr³/3, its outside
        // S(Q) + 2M(Q)r + 4πr², with M(Q) = ½Σ L·θ over Q's edges (θ the turn between its faces'
        // normals). Q's own measures are read from Q; the growth is the band's (its apex, where four
        // faces meet, is no corner of three that the rounds can take).
        let block = crate::primitive::block(&Frame::WORLD.translated(crate::math::Vec3::new(-10.0, -6.0, 0.0)), crate::math::Vec3::new(20.0, 12.0, 12.0), "b").unwrap();
        let cuts = [([0.0, 6.0, 0.0], [0.0, 2.0, 1.0]), ([0.0, -6.0, 0.0], [0.0, -2.0, 1.0]), ([10.0, 0.0, 0.0], [6.0, 0.0, 5.0]), ([-10.0, 0.0, 0.0], [-6.0, 0.0, 5.0])];
        let pyramid = cuts.iter().fold(block, |s, (o, n)| {
            let (o, n) = (crate::math::Vec3::new(o[0], o[1], o[2]), crate::math::Vec3::new(n[0], n[1], n[2]));
            crate::boolean::difference(&s, &crate::boolean::half_space(&s, o, n).unwrap()).unwrap()
        });
        let r = 1.5;
        let q = crate::offset(&pyramid, -r, "o").unwrap();
        let normal = |f: FaceId| match &q.face(f).surface {
            Surface::Plane(pl) => if q.face(f).reversed { -pl.frame.z } else { pl.frame.z },
            _ => crate::math::Vec3::ZERO,
        };
        assert!(q.face_ids().all(|f| matches!(q.face(f).surface, Surface::Plane(_))));
        let m: f64 = q
            .edge_ids()
            .map(|e| {
                let x = q.edge(e);
                let &[cf, cg] = q.edge_uses(e) else { return 0.0 };
                let (n, k) = (normal(q.coedge_face(cf)), normal(q.coedge_face(cg)));
                0.5 * q.vertex(x.start).point.dist(q.vertex(x.end).point) * n.dot(k).clamp(-1.0, 1.0).acos()
            })
            .sum();
        let grown = crate::glue::offset(&q, r).unwrap();
        // Every face has an origin in Q by the History's own reading of its names (Q's four sides
        // share one name, so a slab is named for its face by id, not by that name).
        let history = crate::topo::history::derive(&[&q], &grown, "offset", &[]);
        assert!(history.faces.iter().all(|(_, _, o)| !o.is_empty()), "{:?}", history.faces);
        let (vq, sq) = (measure::volume(&q), measure::area(&q));
        close(measure::volume(&grown), vq + sq * r + m * r * r + 4.0 / 3.0 * PI * r * r * r);
        close(measure::area(&grown), sq + 2.0 * m * r + 4.0 * PI * r * r);
        assert!(crate::check::check(&grown).is_empty());
        assert!(grown.face_ids().all(|f| !grown.face(f).names.is_empty()));
    }

    /// The growth by `d` of the prism on the L (0,0), (w,0), (w,t), (t,t), (t,h), (0,h), `z` tall,
    /// exactly, where t < w − d (arm A is long enough) and h − t may be shorter than d. The slice at
    /// height ζ is the L's plane offset by r = √(d² − e²), e the distance of ζ outside [0, z]; that
    /// offset's area is the L's, its perimeter times r, the five convex corners' quarter discs
    /// (5π/4) r², less the overlap of the two strips at the reflex corner, r·min(r, s) with s = h − t,
    /// less, where r > s, the overlap of strip A with the corner disc at (t, h), ∫₀^{r−s} √(r² − u²) du.
    /// So V = z·A₂(d) + 2∫₀^d A₂(√(d² − e²)) de, by Gauss–Legendre in e = d sin φ split at r = s, and A
    /// is dV/dd, by Richardson's central differences.
    fn grown_l(w: f64, t: f64, h: f64, z: f64, d: f64) -> (f64, f64) {
        let (al, p, s) = (w * t + t * (h - t), 2.0 * (w + h), h - t);
        let disc = |r: f64, a: f64| 0.5 * (a * (r * r - a * a).max(0.0).sqrt() + r * r * (a / r).min(1.0).asin());
        let a2 = |r: f64| al + p * r + 1.25 * PI * r * r - r * r.min(s) - if r > s { disc(r, r - s) } else { 0.0 };
        // 60 Gauss–Legendre nodes on [−1, 1], by Newton on the Legendre polynomial.
        let n = 60;
        let nodes: Vec<(f64, f64)> = (1..=n)
            .map(|i| {
                let mut x = (PI * (f64::from(i) - 0.25) / (f64::from(n) + 0.5)).cos();
                let mut dp = 1.0;
                for _ in 0..100 {
                    let (mut p0, mut p1) = (1.0, x);
                    for k in 2..=n {
                        let k = f64::from(k);
                        (p0, p1) = (p1, ((2.0 * k - 1.0) * x * p1 - (k - 1.0) * p0) / k);
                    }
                    dp = f64::from(n) * (x * p1 - p0) / (x * x - 1.0);
                    let step = p1 / dp;
                    x -= step;
                    if step.abs() < 1e-16 {
                        break;
                    }
                }
                (x, 2.0 / ((1.0 - x * x) * dp * dp))
            })
            .collect();
        let quad = |f: &dyn Fn(f64) -> f64, lo: f64, hi: f64| nodes.iter().map(|&(x, wt)| wt * f(0.5 * (lo + hi) + 0.5 * (hi - lo) * x)).sum::<f64>() * 0.5 * (hi - lo);
        let v = |dd: f64| {
            let f = |ph: f64| a2(dd * ph.cos()) * dd * ph.cos();
            let caps = if dd > s {
                let k = (s / dd).acos();
                quad(&f, 0.0, k) + quad(&f, k, std::f64::consts::FRAC_PI_2)
            } else {
                quad(&f, 0.0, std::f64::consts::FRAC_PI_2)
            };
            z * a2(dd) + 2.0 * caps
        };
        let e = 1e-4;
        let wide = (v(d + e) - v(d - e)) / (2.0 * e);
        let narrow = (v(d + e / 2.0) - v(d - e / 2.0)) / e;
        (v(d), (4.0 * narrow - wide) / 3.0)
    }

    #[test]
    fn an_l_prism_grown_past_its_short_arm_is_its_exact_parallel_body() {
        // Conformance offset-l-prisms seed 6 (f895aed8f528dcce): an L prism grown by d, past its arm B's
        // inner length h − t = 1.888 < d, where the generator's closed form (the full reflex square)
        // no longer holds. The reference is the parallel body by slices (`grown_l`), which drops back
        // to that closed form when the truncation is left out.
        let (w, t, h, z, d) = (5.570341544402837, 3.333126245467356, 5.221303402488591, 5.127732727355324, 1.9085504644368492);
        let l = prism(&[[0.0, 0.0], [w, 0.0], [w, t], [t, t], [t, h], [0.0, h]], z);
        let grown = crate::glue::offset(&l, d).unwrap();
        let (v, a) = grown_l(w, t, h, z, d);
        assert!((measure::volume(&grown) - v).abs() < 1e-9 * v, "{} against {v}", measure::volume(&grown));
        assert!((measure::area(&grown) - a).abs() < 1e-8 * a, "{} against {a}", measure::area(&grown));
        assert!(crate::check::check(&grown).is_empty());
        assert!(grown.face_ids().all(|f| !grown.face(f).names.is_empty()));
        // Within both arms (d below h − t), the slices are the generator's closed form.
        let d = 1.5;
        let (v, a) = grown_l(w, t, h, z, d);
        let k = 1.0 - PI / 4.0;
        let block = |x: f64, y: f64| {
            (x * y * z + 2.0 * d * (x * y + y * z + z * x) + PI * d * d * (x + y + z) + 4.0 / 3.0 * PI * d.powi(3), 2.0 * (x * y + y * z + z * x) + 2.0 * PI * d * (x + y + z) + 4.0 * PI * d * d)
        };
        let ((va, sa), (vb, sb), (vc, sc)) = (block(w, t), block(t, h), block(t, t));
        assert!((v - (va + vb - vc - k * (z * d * d + 4.0 / 3.0 * d.powi(3)))).abs() < 1e-9 * v);
        assert!((a - (sa + sb - sc - k * (2.0 * z * d + 4.0 * d * d))).abs() < 1e-8 * a);
    }

    #[test]
    fn an_inward_offset_that_eats_a_rod_declines() {
        // A rod of radius 1, 10 long: offset −0.5 is the rod of radius 0.5, 9 long; offset −1.5
        // leaves nothing of it: the faces' moves decline the collapse, and the band takes it all.
        let rod = crate::primitive::cylinder(&Frame::WORLD, 1.0, 10.0, "rod").unwrap();
        close(measure::volume(&crate::offset(&rod, -0.5, "o").unwrap()), PI * 0.25 * 9.0);
        assert!(matches!(moved_inward(&rod, 1.5, "o"), Err(Error::Unsupported(_))));
        assert!(crate::offset(&rod, -1.5, "o").map_or(true, |o| o.face_ids().count() == 0));
    }

    /// Not a check: what following an inward offset through its vanishing rounds gives on the
    /// bench's rounded solids (step 2's probe). Run with `--ignored --nocapture`.
    #[test]
    #[ignore]
    fn probe_rounds_past_their_radius() {
        let at = |z: f64| Frame::WORLD.translated(crate::math::Vec3::new(0.0, 0.0, z));
        let rounded = |s: Brep, r: f64| {
            let e: Vec<EdgeId> = crate::convex_edges(&s).unwrap();
            blend::fillet_edges(&s, &e, r, "r").unwrap()
        };
        let puck = rounded(crate::primitive::cylinder(&Frame::WORLD, 6.0, 10.0, "c").unwrap(), 2.0);
        let frustum = rounded(crate::primitive::cone(&Frame::WORLD, 6.0, 3.0, 6.0, "k").unwrap(), 1.5);
        let post = crate::boolean::union(
            &crate::primitive::cylinder(&Frame::WORLD, 5.0, 6.0, "c").unwrap(),
            &crate::primitive::cone(&at(6.0), 5.0, 2.0, 4.0, "k").unwrap(),
        )
        .unwrap();
        let post_edge: Vec<EdgeId> = post
            .edge_ids()
            .filter(|&e| post.edge(e).curve.as_ref().is_some_and(|c| (c.eval(post.edge(e).range.0).z - 6.0).abs() < 1e-6))
            .collect();
        let post = blend::fillet_edges(&post, &post_edge, 1.0, "r").unwrap();
        for (name, s, d) in [("puck past", &puck, 3.0), ("puck by", &puck, 2.0), ("frustum past", &frustum, 2.0), ("post past", &post, 1.5)] {
            let by: BTreeMap<FaceId, f64> = s.face_ids().map(|f| (f, -d)).collect();
            match crate::tweak::offset_followed(s, &by) {
                Ok((b, changed)) => eprintln!(
                    "PROBE {name}: ok changed={changed} faces={} V={} valid={:?}",
                    b.face_ids().count(),
                    measure::volume(&b),
                    crate::check::check(&b).len()
                ),
                Err(e) => eprintln!("PROBE {name}: {e}"),
            }
            match crate::offset(s, -d, "o") {
                Ok(b) => eprintln!("PROBE {name} offset: V={} faces={}", measure::volume(&b), b.face_ids().count()),
                Err(e) => eprintln!("PROBE {name} offset: {e}"),
            }
        }
    }
}
