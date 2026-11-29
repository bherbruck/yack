// yack: the block that closes a gap left by a chain of rounds round a planar face: the prism of the chain's lower rim.
//! Deleting the rounds along a flat's whole outline (a box's rimmed top) leaves a gap bounded above by the flat and below by a loop
//! of lines and arcs on the walls, all in one plane square to the flat. The walls are straight there (planes square to the flat,
//! cylinders along its normal), so the sharp solid is the prism of that loop, as tall as the flat lies above it. The block of
//! the intersections of the neighbours' insides does not do for a loop with rounded corners: a cylinder's inside is the whole
//! post. `None` for any gap that is not so.

use super::*;

/// One edge of the lower loop, as the 2D segment it draws in the loop's plane.
struct Piece {
    /// Its two ends and a point between, in the plane's 2D coordinates.
    ends: [Vec2; 2],
    mid: Vec2,
    /// For a circle: its centre and radius.
    circle: Option<(Vec2, f64)>,
}

fn wrap(a: f64) -> f64 {
    let t = a.rem_euclid(TAU);
    if t > PI { t - TAU } else { t }
}

/// The fill block, or `None` where the gap is not a chain of rounds round a flat.
pub(super) fn fill(s: &Brep, faces: &[FaceId], near: &[FaceId]) -> Result<Option<Brep>> {
    for &t in near {
        if !matches!(s.face(t).surface, Surface::Plane(_)) {
            continue;
        }
        if let Some(block) = under(s, faces, near, t)? {
            return Ok(Some(block));
        }
    }
    Ok(None)
}

fn under(s: &Brep, faces: &[FaceId], near: &[FaceId], t: FaceId) -> Result<Option<Brep>> {
    // The edges that bound the gap: one use in a deleted face, another in a face that stays. Those on `t` are the flat's.
    let mut top = 0usize;
    let mut lower: Vec<EdgeId> = Vec::new();
    let mut seen: BTreeSet<EdgeId> = BTreeSet::new();
    for &f in faces {
        for &lp in &s.face(f).loops {
            for &c in &s.lp(lp).coedges {
                let e = s.coedge(c).edge;
                if !seen.insert(e) {
                    continue;
                }
                let others: Vec<FaceId> = s.edge_uses(e).iter().map(|&u| s.coedge_face(u)).filter(|g| !faces.contains(g)).collect();
                let [g] = others.as_slice() else { continue };
                if *g == t {
                    top += 1;
                } else if near.contains(g) {
                    lower.push(e);
                }
            }
        }
    }
    if top == 0 || lower.len() < 2 {
        return Ok(None);
    }
    let Ok((to, n)) = plane_of(s, t) else { return Ok(None) };
    let along = |p: Point3| (p - to).dot(n);
    // The walls the lower edges lie on stand square to the flat, and every lower edge lies in one plane square to it.
    let mut level: Option<f64> = None;
    let mut ends: Vec<(EdgeId, Point3, Point3, Point3)> = Vec::new();
    for &e in &lower {
        let edge = s.edge(e);
        let Some(curve) = &edge.curve else { return Ok(None) };
        let (a, m, b) = (curve.eval(edge.range.0), curve.eval(0.5 * (edge.range.0 + edge.range.1)), curve.eval(edge.range.1));
        match curve {
            Curve::Line(_) => {}
            Curve::Circle(c) if c.frame.z.cross(n).norm() <= 1e-9 => {} // tol: an axis along the flat's normal
            _ => return Ok(None),
        }
        for p in [a, m, b] {
            let h = along(p);
            if level.is_some_and(|l| (l - h).abs() > 1e-7) { // tol: one plane
                return Ok(None);
            }
            level = Some(h);
        }
        for &u in s.edge_uses(e).iter() {
            let g = s.coedge_face(u);
            if faces.contains(&g) {
                continue;
            }
            let square = match &s.face(g).surface {
                Surface::Plane(pl) => pl.frame.z.dot(n).abs() <= 1e-9, // tol: a wall square to the flat
                Surface::Cylinder(c) => c.frame.z.cross(n).norm() <= 1e-9,
                _ => false,
            };
            if !square {
                return Ok(None);
            }
        }
        ends.push((e, a, m, b));
    }
    let Some(level) = level else { return Ok(None) };
    // The flat lies beyond the loop, outward.
    let height = -level;
    if height <= tol::LINEAR {
        return Ok(None);
    }
    let Some(&(_, o, _, _)) = ends.first() else { return Ok(None) };
    let fr = Frame::new(o, n, n.any_perpendicular())?;
    let flat = |p: Point3| Vec2::new((p - o).dot(fr.x), (p - o).dot(fr.y));
    let mut pieces: Vec<Piece> = Vec::new();
    for &(e, a, m, b) in &ends {
        let circle = match &s.edge(e).curve {
            Some(Curve::Circle(c)) => Some((flat(c.frame.origin), c.radius)),
            _ => None,
        };
        pieces.push(Piece { ends: [flat(a), flat(b)], mid: flat(m), circle });
    }
    // End to end: each next piece starts where the last one ended, turned round if it must.
    let join = 1e-6; // tol: where two edges of a loop meet
    let mut used = vec![false; pieces.len()];
    let mut segs: Vec<NamedSegment> = Vec::new();
    let Some(head) = pieces.first() else { return Ok(None) };
    let start = head.ends[0];
    let mut at = start;
    for _ in 0..pieces.len() {
        let Some((k, flip)) = pieces.iter().enumerate().find_map(|(k, p)| {
            if used.get(k) != Some(&false) {
                None
            } else if p.ends[0].dist(at) <= join {
                Some((k, false))
            } else if p.ends[1].dist(at) <= join {
                Some((k, true))
            } else {
                None
            }
        }) else {
            return Ok(None);
        };
        let Some(p) = pieces.get(k) else { return Ok(None) };
        if let Some(u) = used.get_mut(k) {
            *u = true;
        }
        let (a, b) = if flip { (p.ends[1], p.ends[0]) } else { (p.ends[0], p.ends[1]) };
        segs.push(match p.circle {
            None => NamedSegment::line(a, b, "fill"),
            Some((c, r)) => {
                let ang = |q: Vec2| (q.y - c.y).atan2(q.x - c.x);
                let (a0, am, a1) = (ang(a), ang(p.mid), ang(b));
                NamedSegment::arc(c, r, a0, wrap(am - a0) + wrap(a1 - am), "fill")
            }
        });
        at = b;
    }
    if at.dist(start) > join {
        return Ok(None);
    }
    extrude(&Profile::outline(segs), &fr, height, "fill").map(Some)
}
