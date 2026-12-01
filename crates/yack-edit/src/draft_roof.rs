// yack: a rectilinear prism with all its sides drafted alike, past where they close, as the union of its rectangles' roofs (w-h1).
//! A prism whose sides are all drafted by one angle about its floor (the neutral plane), leaning in
//! as they rise: its section at height z is its outline with every side moved `z·tan θ` into the
//! material, parallel to itself. Where the sides run along two square directions that is the
//! outline eroded by the square of half side `z·tan θ`, and an axis-aligned square inside the
//! outline lies inside one of its maximal rectangles, so the section is the union of the maximal
//! rectangles' own sections. Each rectangle's drafted solid is a hip roof, the meet of the two
//! gable prisms across its two directions, cut at the prism's top; the result is their union. This
//! builds what the faces' own moves cannot follow once two sides meet in a ridge (a vertex runs
//! into an edge as the bar and the stem of a T close).

use crate::{
    Error, Result, boolean,
    geom::{Curve, Surface},
    math::{Frame, Vec2, Vec3},
    profile::Profile,
    sweep, tol,
    topo::{Brep, FaceId, FaceName},
};
use std::collections::BTreeSet;

/// Most cells the outline's grid may have before the roofs decline.
const MOST_CELLS: usize = 400;

/// One drafted side: its floor edge in the floor's axes, its outward normal there, and its names.
struct Side {
    a: Vec2,
    b: Vec2,
    n: Vec2,
    names: BTreeSet<FaceName>,
}

/// `b` with `faces` drafted by `angle` about `neutral`, where `b` is a prism standing on the neutral
/// plane, `faces` are all its sides and they run along two square directions; `None` for anything
/// else.
pub(crate) fn roofed(b: &Brep, faces: &[FaceId], neutral: &Frame, angle: f64) -> Option<Result<Brep>> {
    if !(angle > tol::ANGULAR && angle < std::f64::consts::FRAC_PI_2 - tol::ANGULAR) {
        return None;
    }
    let k = neutral.z;
    if !b.edge_ids().all(|e| matches!(b.edge(e).curve, Some(Curve::Line(_)))) {
        return None;
    }
    // Every face a plane: the floor (out along −k, on the neutral plane), the top, the sides.
    let out = |f: FaceId| -> Option<(Vec3, Vec3)> {
        let Surface::Plane(p) = &b.face(f).surface else { return None };
        Some((p.frame.origin, if b.face(f).reversed { -p.frame.z } else { p.frame.z }))
    };
    let (mut floor, mut top, mut sides) = (None, None, Vec::new());
    for f in b.face_ids() {
        let (o, n) = out(f)?;
        if n.dot(k) < -1.0 + tol::TANGENT {
            floor = Some((f, o));
        } else if n.dot(k) > 1.0 - tol::TANGENT {
            top = Some((f, o));
        } else if n.dot(k).abs() <= tol::TANGENT {
            sides.push((f, n));
        } else {
            return None;
        }
    }
    let ((floor, fo), (top, to)) = (floor?, top?);
    if (fo - neutral.origin).dot(k).abs() > tol::LINEAR {
        return None;
    }
    let height = (to - fo).dot(k);
    let drafted: BTreeSet<FaceId> = faces.iter().copied().collect();
    let all: BTreeSet<FaceId> = sides.iter().map(|&(f, _)| f).collect();
    if height <= tol::LINEAR || drafted != all {
        return None;
    }
    // The floor's axes: x along the first side's normal, y square to it in the floor.
    let u = sides.first()?.1;
    let v = k.cross(u);
    let flat = |p: Vec3| {
        let q = p - neutral.origin;
        Vec2::new(q.dot(u), q.dot(v))
    };
    let mut edges: Vec<Side> = Vec::new();
    for &(f, n) in &sides {
        let n2 = Vec2::new(n.dot(u), n.dot(v));
        if !(n2.x.abs() > 1.0 - tol::TANGENT || n2.y.abs() > 1.0 - tol::TANGENT) {
            return None;
        }
        // The side's floor edge: its vertices on the floor.
        let mut low: Vec<Vec2> = Vec::new();
        for &lp in &b.face(f).loops {
            for &c in &b.lp(lp).coedges {
                let x = b.edge(b.coedge(c).edge);
                for p in [b.vertex(x.start).point, b.vertex(x.end).point] {
                    if (p - neutral.origin).dot(k).abs() <= tol::LINEAR {
                        low.push(flat(p));
                    }
                }
            }
        }
        low.sort_by(|p, q| p.x.total_cmp(&q.x).then(p.y.total_cmp(&q.y)));
        low.dedup_by(|p, q| p.dist(*q) <= tol::LINEAR);
        let &[a, bb] = low.as_slice() else { return None };
        edges.push(Side { a, b: bb, n: n2, names: b.face(f).names.clone() });
    }
    Some(build(b, &edges, (floor, top), (neutral.origin, u, v, k), height, angle.tan()))
}

/// The union of the maximal rectangles' roofs, its faces named for the faces they come from.
fn build(b: &Brep, edges: &[Side], (floor, top): (FaceId, FaceId), (o, u, v, k): (Vec3, Vec3, Vec3, Vec3), h: f64, t: f64) -> Result<Brep> {
    let no = |why: &str| Error::Unsupported(format!("a drafted prism by its roofs: {why}"));
    let mut xs: Vec<f64> = edges.iter().flat_map(|s| [s.a.x, s.b.x]).collect();
    let mut ys: Vec<f64> = edges.iter().flat_map(|s| [s.a.y, s.b.y]).collect();
    for c in [&mut xs, &mut ys] {
        c.sort_by(f64::total_cmp);
        c.dedup_by(|p, q| (*p - *q).abs() <= tol::LINEAR);
    }
    let (nx, ny) = (xs.len().saturating_sub(1), ys.len().saturating_sub(1));
    if nx * ny > MOST_CELLS || nx == 0 || ny == 0 {
        return Err(no("an outline of too many cells"));
    }
    // A cell is inside where a ray from its middle crosses the outline an odd number of times.
    let inside = |p: Vec2| {
        edges
            .iter()
            .filter(|s| (s.a.y > p.y) != (s.b.y > p.y) && p.x < s.a.x + (p.y - s.a.y) / (s.b.y - s.a.y) * (s.b.x - s.a.x))
            .count()
            % 2
            == 1
    };
    let at = |c: &[f64], i: usize| c.get(i).copied().unwrap_or(0.0);
    let cell: Vec<Vec<bool>> = (0..nx)
        .map(|i| (0..ny).map(|j| inside(Vec2::new(0.5 * (at(&xs, i) + at(&xs, i + 1)), 0.5 * (at(&ys, j) + at(&ys, j + 1))))).collect())
        .collect();
    let full = |i0: usize, i1: usize, j0: usize, j1: usize| (i0..i1).all(|i| (j0..j1).all(|j| cell.get(i).and_then(|r| r.get(j)).copied().unwrap_or(false)));
    // The maximal rectangles of cells: full, and none of the four sides can be pushed out.
    let mut rects = Vec::new();
    for i0 in 0..nx {
        for i1 in i0 + 1..=nx {
            for j0 in 0..ny {
                for j1 in j0 + 1..=ny {
                    if !full(i0, i1, j0, j1) {
                        continue;
                    }
                    let grows = (i0 > 0 && full(i0 - 1, i1, j0, j1))
                        || (i1 < nx && full(i0, i1 + 1, j0, j1))
                        || (j0 > 0 && full(i0, i1, j0 - 1, j1))
                        || (j1 < ny && full(i0, i1, j0, j1 + 1));
                    if !grows {
                        rects.push((at(&xs, i0), at(&xs, i1), at(&ys, j0), at(&ys, j1)));
                    }
                }
            }
        }
    }
    let roofs = rects.iter().map(|&r| roof(r, (o, u, v), h, t)).collect::<Result<Vec<_>>>()?;
    let refs: Vec<&Brep> = roofs.iter().collect();
    let mut out = boolean::union_all(&refs)?;
    // Each face named for the face it lies over: the floor, the top, or the side whose floor edge
    // its plane rises from, found by following the face's middle down its slope to the floor.
    let names = |f: FaceId| b.face(f).names.clone();
    for f in out.face_ids().collect::<Vec<_>>() {
        let Surface::Plane(p) = &out.face(f).surface else { return Err(no("a face that is not a plane")) };
        let n = if out.face(f).reversed { -p.frame.z } else { p.frame.z };
        let given = if n.dot(k) < -1.0 + tol::TANGENT {
            names(floor)
        } else if n.dot(k) > 1.0 - tol::TANGENT {
            names(top)
        } else {
            let mid = crate::topo::face_domain(&out, f).interior_point().ok_or_else(|| no("a face with no inside"))?;
            let q = p.frame.origin + p.frame.x * mid.x + p.frame.y * mid.y - o;
            let n2 = Vec2::new(n.dot(u), n.dot(v));
            let n2 = n2 * (1.0 / n2.norm().max(f64::MIN_POSITIVE));
            let foot = Vec2::new(q.dot(u), q.dot(v)) + n2 * (q.dot(k) * t);
            let side = edges
                .iter()
                .find(|s| s.n.dist(n2) <= tol::TANGENT.sqrt() && on_segment(foot, s.a, s.b))
                .ok_or_else(|| no("a sloped face over no side"))?;
            side.names.clone()
        };
        out.set_face_names(f, given);
    }
    // A result the checker finds any issue in is a refusal, never an answer (rule 8).
    let issues = crate::check::check(&out);
    if issues.is_empty() { Ok(out) } else { Err(Error::InvalidResult(issues.into_iter().map(|i| i.to_string()).collect())) }
}

/// Whether `p` lies on the segment from `a` to `b`, within the tolerance.
fn on_segment(p: Vec2, a: Vec2, b: Vec2) -> bool {
    let d = b - a;
    let l2 = d.dot(d);
    if l2 <= f64::MIN_POSITIVE {
        return p.dist(a) <= 1e3 * tol::LINEAR; // tol: a degenerate edge's own point
    }
    let s = (p - a).dot(d) / l2;
    let ends = 1e3 * tol::LINEAR / l2.sqrt(); // tol: a sloped face's middle followed down, near an edge's end
    s >= -ends && s <= 1.0 + ends && (a + d * s.clamp(0.0, 1.0)).dist(p) <= 1e3 * tol::LINEAR // tol: as above
}

/// The drafted solid of the rectangle `[x0, x1] × [y0, y1]` in the floor's axes: the meet of the gable
/// across x (its section in y extruded along x, beyond both ends) and the gable across y, each cut at
/// height `h` or its ridge.
fn roof((x0, x1, y0, y1): (f64, f64, f64, f64), (o, u, v): (Vec3, Vec3, Vec3), h: f64, t: f64) -> Result<Brep> {
    let gable = |lo: f64, hi: f64| {
        let z = h.min((hi - lo) / (2.0 * t));
        let (l, r) = (lo + z * t, hi - z * t);
        let mut pts = vec![Vec2::new(lo, 0.0), Vec2::new(hi, 0.0), Vec2::new(r, z)];
        if r - l > tol::LINEAR {
            pts.push(Vec2::new(l, z));
        }
        Profile::polygon(&pts, &["roof"])
    };
    let (mx, my) = (x1 - x0 + 1.0, y1 - y0 + 1.0);
    // Across x: the profile in (y, up), extruded along u. Across y: in (x, up), along −v.
    let gx = sweep::extrude(&gable(y0, y1), &Frame::new(o + u * (x0 - mx), u, v)?, x1 - x0 + 2.0 * mx, "roof")?;
    let gy = sweep::extrude(&gable(x0, x1), &Frame::new(o + v * (y1 + my), -v, u)?, y1 - y0 + 2.0 * my, "roof")?;
    boolean::intersection(&gx, &gy)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used)]
    use super::*;

    fn prism(pts: &[[f64; 2]], h: f64) -> Brep {
        let pts: Vec<Vec2> = pts.iter().map(|p| Vec2::new(p[0], p[1])).collect();
        let names: Vec<String> = (0..pts.len()).map(|i| format!("e{i}")).collect();
        let names: Vec<&str> = names.iter().map(String::as_str).collect();
        sweep::extrude(&Profile::polygon(&pts, &names), &Frame::WORLD, h, "p").unwrap()
    }

    fn sides(b: &Brep) -> Vec<FaceId> {
        b.face_ids().filter(|&f| { let bb = crate::measure::face_bbox(b, f); bb.max.z - bb.min.z > 1.0 }).collect()
    }

    #[test]
    fn a_t_blocks_sides_drafted_until_they_close_are_its_bar_and_stems_roofs() {
        // brep-bench draft/t-block-sides-drafted-until-its-bar-and-stem-close: the T through (0, 0),
        // (20, 0), (20, 4), (13, 4), (13, 16), (7, 16), (7, 4), (0, 4), 8 tall, every side drafted
        // 45° about the floor. At height d the section is the bar [d, 20 − d] × [d, 4 − d] with the
        // stem [7 + d, 13 − d] × [d, 16 − d], their overlap counted once, the bar gone at its ridge
        // d = 2 and the stem at d = 3: a quadratic in d on each span, so Simpson's rule on each is
        // exact. Every sloped face lies over the floor once, at 45°: the area is the floor's and the
        // floor's over sin 45°.
        let t = prism(&[[0.0, 0.0], [20.0, 0.0], [20.0, 4.0], [13.0, 4.0], [13.0, 16.0], [7.0, 16.0], [7.0, 4.0], [0.0, 4.0]], 8.0);
        let quarter = std::f64::consts::FRAC_PI_4;
        let out = roofed(&t, &sides(&t), &Frame::WORLD, quarter).unwrap().unwrap();
        let low = |d: f64| (20.0 - 2.0 * d) * (4.0 - 2.0 * d) + (6.0 - 2.0 * d) * (16.0 - 2.0 * d) - (6.0 - 2.0 * d) * (4.0 - 2.0 * d);
        let high = |d: f64| (6.0 - 2.0 * d) * (16.0 - 2.0 * d);
        let simpson = |f: &dyn Fn(f64) -> f64, a: f64, b: f64| (b - a) / 6.0 * (f(a) + 4.0 * f(0.5 * (a + b)) + f(b));
        let v = simpson(&low, 0.0, 2.0) + simpson(&high, 2.0, 3.0);
        let floor = 20.0 * 4.0 + 6.0 * 12.0;
        let a = floor + floor / quarter.sin();
        let (gv, ga) = (crate::measure::volume(&out), crate::measure::area(&out));
        assert!((gv - v).abs() < 1e-9 * v, "{gv} against {v}");
        assert!((ga - a).abs() < 1e-9 * a, "{ga} against {a}");
        assert!(crate::check::check(&out).is_empty());
        assert!(out.face_ids().all(|f| !out.face(f).names.is_empty()));
        // Each sloped face carries one side's names: the two in the line y = 4 stay two.
        let bar_top: Vec<_> = out.face_ids().filter(|&f| out.face(f).names.iter().any(|n| n.face == "e2" || n.face == "e6")).collect();
        assert!(bar_top.len() >= 2, "{bar_top:?}");
    }

    #[test]
    fn a_prism_off_the_square_directions_or_partly_drafted_declines() {
        let tri = prism(&[[0.0, 0.0], [6.0, 0.0], [0.0, 5.0]], 4.0);
        assert!(roofed(&tri, &sides(&tri), &Frame::WORLD, 0.3).is_none());
        let block = prism(&[[0.0, 0.0], [6.0, 0.0], [6.0, 5.0], [0.0, 5.0]], 4.0);
        let some = sides(&block);
        assert!(roofed(&block, some.get(..2).unwrap(), &Frame::WORLD, 0.3).is_none());
    }
}
