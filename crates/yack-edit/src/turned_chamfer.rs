// yack: a circular edge between two faces turned about its axis, chamfered by distances along each face
//! A chamfer on a full circular edge whose two faces are surfaces of revolution about the circle's
//! axis (a plane square to it, a coaxial cylinder, a sphere centred on it). In the half plane of the
//! axis each face is a curve through the edge's point; the chamfer's contact points lie the given
//! distances along them (along the arc on a sphere), and the chamfer is the cone through the two
//! circles they turn into. What it takes off is the solid of revolution, beyond the chord of the
//! contact points, of a strip as long as the chord that reaches past the corner.

use std::f64::consts::TAU;

use crate::{
    Error, Result, boolean,
    geom::{Curve, Surface},
    math::{Frame, Point3, Vec2, Vec3},
    profile::{NamedSegment, Profile, ProfileLoop, Segment},
    sweep::revolve,
    tol,
    topo::{Brep, EdgeId, FaceId, FaceName},
};

/// One face's curve in the half plane of the axis through the edge point: where it goes on from
/// `at` the distance `d` along it, away from `other`'s side, and the outward normal there.
struct Face {
    surface: Surface,
    /// Outward normal at the edge point, in (radial, axial) coordinates.
    normal: Vec2,
}

fn perp(v: Vec2) -> Vec2 {
    Vec2::new(-v.y, v.x)
}

impl Face {
    /// The point `d` along the face from `at` (a sphere's centre taken as the origin) in the
    /// tangent direction `away`, and the outward normal there.
    fn along(&self, at: Vec2, away: Vec2, d: f64) -> Option<(Vec2, Vec2)> {
        match &self.surface {
            Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) => Some((at + away * d, self.normal)),
            Surface::Sphere(sp) => {
                let r = sp.radius;
                // The distance is the chord, straight from the edge in the half plane: it turns the point
                // about the centre by twice the arcsine of half the chord over the radius.
                let angle = 2.0 * (d / (2.0 * r)).clamp(-1.0, 1.0).asin();
                let turned = |s: f64| {
                    let (sn, cs) = (angle * s).sin_cos();
                    Vec2::new(at.x * cs - at.y * sn, at.x * sn + at.y * cs)
                };
                let (a, b) = (turned(1.0), turned(-1.0));
                let p = if (a - at).dot(away) >= (b - at).dot(away) { a } else { b };
                let out = if self.normal.dot(at) >= 0.0 { 1.0 } else { -1.0 };
                Some((p, p * (out / r)))
            }
            _ => None,
        }
    }
}

/// How far along a face of revolution about the axis through `o` along `up`, in the half plane of the
/// axis, `p` lies: the distance from the axis on a plane, the height on a cylinder or cone, the angle
/// from the axis at the centre on a sphere. A circle about the axis is one value of it.
fn along_profile(surface: &Surface, o: Point3, up: Vec3, p: Point3) -> Option<f64> {
    let height = (p - o).dot(up);
    let radial = (p - o - up * height).norm();
    match surface {
        Surface::Plane(_) => Some(radial),
        Surface::Cylinder(_) | Surface::Cone(_) => Some(height),
        Surface::Sphere(sp) => Some(radial.atan2((p - sp.frame.origin).dot(up))),
        // The angle round the tube's centre in the half plane, from the outward radial direction.
        Surface::Torus(t) => Some((height - (t.frame.origin - o).dot(up)).atan2(radial - t.major)),
        _ => None,
    }
}

/// The least and greatest [`along_profile`] over the edge `x` of a face on `surface`: one value for
/// a circle about the axis, and on a plane (square to the axis through `o`) the distances of a line
/// or of any circle from `o`. `None` for anything else.
fn edge_span(s: &Brep, x: EdgeId, surface: &Surface, o: Point3, up: Vec3) -> Option<(f64, f64)> {
    let edge = s.edge(x);
    // A pole: an edge that is one point, with no curve.
    let Some(curve) = edge.curve.as_ref() else {
        let v = along_profile(surface, o, up, s.vertex(edge.start).point).filter(|_| edge.start == edge.end)?;
        return Some((v, v));
    };
    match (curve, surface) {
        (Curve::Circle(c), _) if c.frame.z.cross(up).norm() <= 1e-9 && (c.frame.origin - o).cross(up).norm() <= 1e-9 => { // tol: a cosine, and a distance
            let v = along_profile(surface, o, up, c.frame.origin + c.frame.x * c.radius)?;
            Some((v, v))
        }
        (Curve::Circle(c), Surface::Plane(_)) => {
            let off = (c.frame.origin - o).norm();
            Some(((c.radius - off).abs(), c.radius + off))
        }
        (Curve::Line(_), Surface::Plane(_)) => {
            let (p0, p1) = (curve.eval(edge.range.0), curve.eval(edge.range.1));
            let v = p1 - p0;
            let len2 = v.dot(v);
            let t = if len2 > 0.0 { ((o - p0).dot(v) / len2).clamp(0.0, 1.0) } else { 0.0 };
            Some(((p0 + v * t - o).norm(), (p0 - o).norm().max((p1 - o).norm())))
        }
        _ => None,
    }
}

/// The circle of radius `r` that rolls between a torus's meridian and the other face's line in the half plane (a torus against a plane,
/// cylinder or cone, not against another torus): its centre, and its contact point on `a` and on `b`. The rolling circle lies inside the
/// material of a `convex` edge and outside it of a concave one, so its centre is `r` inside (outside) each face: on the line shifted
/// by `r` against (along) the normal, and on the circle about the tube's centre of radius `rho - r` (`rho + r`). Of the two places those
/// meet, the one nearer the edge point `k`. `None` where the faces are not so, or the circles miss.
fn rolling(a: &Face, b: &Face, k: Vec2, r: f64, convex: bool, o: Point3, up: Vec3) -> Option<(Vec2, Vec2, Vec2)> {
    let tube = |f: &Face| match &f.surface {
        Surface::Torus(t) => Some((Vec2::new(t.major, (t.frame.origin - o).dot(up)), t.minor)),
        _ => None,
    };
    let (swap, (centre, rho), line) = match (tube(a), tube(b)) {
        (Some(c), None) => (true, c, b),
        (None, Some(c)) => (false, c, a),
        _ => return None,
    };
    if !matches!(line.surface, Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_)) {
        return None;
    }
    let s = if convex { 1.0 } else { -1.0 };
    let n = line.normal;
    let d = perp(n);
    let base = k - n * (s * r);
    let reach = rho - s * r;
    if reach <= 0.0 {
        return None;
    }
    let w = base - centre;
    let (half, c0) = (d.dot(w), w.dot(w) - reach * reach);
    let disc = half * half - c0;
    if disc < 0.0 {
        return None;
    }
    let root = disc.sqrt();
    let pick = [-half + root, -half - root]
        .into_iter()
        .map(|t| base + d * t)
        .min_by(|p, q| (*p - k).dot(*p - k).total_cmp(&((*q - k).dot(*q - k))))?;
    let on_line = pick + n * (s * r);
    let from = pick - centre;
    let len = from.dot(from).sqrt();
    if len <= f64::MIN_POSITIVE {
        return None;
    }
    let on_tube = centre + from * (rho / len);
    Some(if swap { (pick, on_tube, on_line) } else { (pick, on_line, on_tube) })
}

/// `s` with the circular edge `e`, between the face `face` and its other face, chamfered by
/// `along_face` along `face` and `along_other` along the other. The chamfer is named
/// `<feature>.bevel_0`. Declines an edge that is not a whole circle between two faces of the kinds
/// above about its axis, or distances that leave a face.
pub fn chamfer_two(s: &Brep, e: EdgeId, face: FaceId, along_face: f64, along_other: f64, feature: &str) -> Result<Brep> {
    turned(s, e, face, along_face, along_other, false, feature)
}

/// `s` with the circular edge `e`, between `face` and its other face, rounded to radius `r`: the
/// faces' lines in the half plane of the axis (a plane, a cylinder or a cone; a sphere is declined)
/// are rounded by the arc of the circle of radius `r` tangent to both, its feet `r / tan(phi / 2)`
/// from the edge along them, revolved about the axis, and cut from a convex edge or added to a
/// concave one. The round is named `<feature>.round_0`.
pub fn fillet_edge(s: &Brep, e: EdgeId, face: FaceId, r: f64, feature: &str) -> Result<Brep> {
    turned(s, e, face, r, r, true, feature)
}

/// [`chamfer_two`], or with `round` the round of radius `along_face` ([`fillet_edge`]).
fn turned(s: &Brep, e: EdgeId, face: FaceId, along_face: f64, along_other: f64, round: bool, feature: &str) -> Result<Brep> {
    let edge = s.edge(e);
    let Some(Curve::Circle(circle)) = &edge.curve else {
        return Err(Error::Unsupported("a turned chamfer on an edge that is not a circle".into()));
    };
    if (edge.range.1 - edge.range.0).abs() < TAU - 1e-6 { // tol: an angle: a whole turn
        return Err(Error::Unsupported("a turned chamfer on an arc of a circle".into()));
    }
    let [cf, cg] = s.edge_uses(e) else {
        return Err(Error::InvalidInput("a chamfered edge lies between two faces".into()));
    };
    let (f0, f1) = (s.coedge_face(*cf), s.coedge_face(*cg));
    let (first, second) = if f0 == face { (f0, f1) } else if f1 == face { (f1, f0) } else {
        return Err(Error::InvalidInput("the face is not one of the edge's two faces".into()));
    };
    // A concave edge is chamfered by filling its corner, a convex one by cutting it.
    let Some(convex) = crate::topo::local::convexity(s, e) else {
        return Err(Error::Unsupported("a turned chamfer on an edge that meets tangentially".into()));
    };
    let (o, up) = (circle.frame.origin, circle.frame.z);
    let radial = circle.frame.x;
    let rho_k = circle.radius;
    let k3 = o + radial * rho_k;
    // (radial, axial) of a point, and the point of (radial, axial).
    let flat = |p: Point3| Vec2::new((p - o).dot(radial), (p - o).dot(up));
    let space = |v: Vec2| o + radial * v.x + up * v.y;
    let k = flat(k3);
    let build = |f: FaceId| -> Result<Face> {
        let surface = s.face(f).surface.clone();
        let about_axis = match &surface {
            Surface::Plane(p) => p.frame.z.cross(up).norm() <= 1e-9, // tol: a cosine
            Surface::Cylinder(c) => c.frame.z.cross(up).norm() <= 1e-9 && (c.frame.origin - o).cross(up).norm() <= 1e-9, // tol: a cosine, and a distance
            Surface::Sphere(sp) => (sp.frame.origin - o).cross(up).norm() <= 1e-9, // tol: a distance
            Surface::Cone(c) => c.frame.z.cross(up).norm() <= 1e-9 && (c.frame.origin - o).cross(up).norm() <= 1e-9, // tol: a cosine, and a distance
            Surface::Torus(t) => t.frame.z.cross(up).norm() <= 1e-9 && (t.frame.origin - o).cross(up).norm() <= 1e-9, // tol: a cosine, and a distance
            _ => false,
        };
        if !about_axis {
            return Err(Error::Unsupported("a turned chamfer between faces not turned about the edge's axis".into()));
        }
        let n3 = crate::topo::local::face_normal_at(s, f, k3).ok_or_else(|| Error::Unsupported("a face with no normal at its edge".into()))?;
        Ok(Face { surface, normal: Vec2::new(n3.dot(radial), n3.dot(up)) })
    };
    let (a, b) = (build(first)?, build(second)?);
    // The sphere's centre is on the axis: its centre in (radial, axial) is (0, zc); put it at the origin.
    let shifted = |face: &Face, p: Vec2| match &face.surface {
        Surface::Sphere(sp) => p - Vec2::new(0.0, (sp.frame.origin - o).dot(up)),
        _ => p,
    };
    let unshifted = |face: &Face, p: Vec2| match &face.surface {
        Surface::Sphere(sp) => p + Vec2::new(0.0, (sp.frame.origin - o).dot(up)),
        _ => p,
    };
    // Along each face away from the edge: square to its normal, toward the other face's inside.
    let toward = |n: Vec2, other: Vec2| {
        let t = perp(n);
        if (t.dot(other) < 0.0) == convex { t } else { -t }
    };
    let (ta, tb) = (toward(a.normal, b.normal), toward(b.normal, a.normal));
    // A round against a torus: the rolling circle's centre is where the offset of the other face's line (or of a circle) meets the
    // offset of the tube's meridian circle, found directly (the foot-along-the-face way below is for lines).
    let rolled = if round { rolling(&a, &b, k, along_face, convex, o, up) } else { None };
    if round && rolled.is_none() && (matches!(a.surface, Surface::Torus(_)) || matches!(b.surface, Surface::Torus(_))) {
        return Err(Error::Unsupported("a turned round against a torus that no circle rolls between".into()));
    }
    let go = |face: &Face, t: Vec2, d: f64| -> Result<(Vec2, Vec2)> {
        let (p, n) = face.along(shifted(face, k), t, d).ok_or_else(|| Error::Unsupported("a turned chamfer along a face of this kind".into()))?;
        Ok((unshifted(face, p), n))
    };
    let radius = along_face;
    let (along_face, along_other, half_turn) = if round {
        if matches!(a.surface, Surface::Sphere(_)) || matches!(b.surface, Surface::Sphere(_)) {
            return Err(Error::Unsupported("a turned round against a sphere".into()));
        }
        let phi = ta.dot(tb).clamp(-1.0, 1.0).acos();
        if phi <= 1e-6 || phi >= std::f64::consts::PI - 1e-6 { // tol: an angle: faces that are not a corner
            return Err(Error::InvalidInput("a round on a flat edge".into()));
        }
        let foot = radius / (phi / 2.0).tan();
        (foot, foot, phi)
    } else {
        (along_face, along_other, 0.0)
    };
    let (pa, pb) = match rolled {
        Some((_, pa, pb)) => (pa, pb),
        None => (go(&a, ta, along_face)?.0, go(&b, tb, along_other)?.0),
    };
    let along_face = if rolled.is_some() { (pa - k).norm().max((pb - k).norm()) } else { along_face };
    // Both contact points lie on their faces (one may be on the axis: the chamfer then runs to its apex).
    for (face, p) in [(first, pa), (second, pb)] {
        if p.x < -tol::LINEAR || !crate::measure::face_at(s, space(p)).is_some_and(|(g, d)| g == face && d <= 10.0 * tol::LINEAR) {
            return Err(Error::InvalidInput("a chamfer whose contact leaves its face".into()));
        }
    }
    // The strip turns all the way round the axis: no other edge of either face may lie between the edge
    // and its contact circle, or the cut runs off the face where it is narrower (the one point above is
    // only where the edge's own start is).
    for (face, f, p) in [(&a, first, pa), (&b, second, pb)] {
        let (Some(from), Some(to)) = (along_profile(&face.surface, o, up, k3), along_profile(&face.surface, o, up, space(p))) else {
            return Err(Error::Unsupported("a turned chamfer along a face of this kind".into()));
        };
        let (lo, hi) = (from.min(to) + tol::LINEAR, from.max(to) - tol::LINEAR);
        for x in s.edge_ids().filter(|&x| x != e) {
            let uses = s.edge_uses(x);
            let on_face = uses.iter().filter(|&&u| s.coedge_face(u) == f).count();
            // Not an edge of this face, or the seam of a face of revolution (both its uses).
            if on_face == 0 || on_face >= 2 {
                continue;
            }
            let Some((near, far)) = edge_span(s, x, &face.surface, o, up) else {
                return Err(Error::Unsupported("a turned chamfer past an edge it cannot place".into()));
            };
            if far > lo && near < hi {
                return Err(Error::InvalidInput("a chamfer whose strip runs into another edge of its face".into()));
            }
        }
    }
    // What the chamfer takes off a convex edge is the strip beyond the chord, reaching past the corner;
    // what it puts on a concave one is the triangle between the chord and the corner.
    let sketch = Frame::new(o, radial.cross(up), radial)?;
    if round {
        let sum = ta + tb;
        let norm = sum.dot(sum).sqrt();
        if norm <= tol::LINEAR {
            return Err(Error::InvalidInput("a round on a flat edge".into()));
        }
        let centre = rolled.map_or_else(|| k + sum * (radius / (half_turn / 2.0).sin() / norm), |(c, _, _)| c);
        let angle = |p: Vec2| (p.y - centre.y).atan2(p.x - centre.x);
        let start = angle(pa);
        let mut sweep = angle(pb) - start;
        while sweep > std::f64::consts::PI {
            sweep -= TAU;
        }
        while sweep <= -std::f64::consts::PI {
            sweep += TAU;
        }
        let named = |segment: Segment, name: &str| NamedSegment::new(segment, name);
        // A convex edge's round is cut by the kite and a margin beyond the faces (the kite's own sides
        // would lie on the faces, which the cut does not take off cleanly where the round consumes a
        // whole face); a concave one is filled by the kite alone.
        let margin = radius + along_face;
        let mut segments = vec![named(Segment::Arc { center: centre, radius, start, sweep }, "round")];
        if convex {
            let (na, nb) = (a.normal, b.normal);
            let points = [pb + nb * margin, k + (na + nb) * margin, pa + na * margin];
            let mut from = pb;
            for (i, &to) in points.iter().enumerate() {
                segments.push(named(Segment::Line { a: from, b: to }, &format!("m{i}")));
                from = to;
            }
            segments.push(named(Segment::Line { a: from, b: pa }, "m3"));
        } else {
            segments.push(named(Segment::Line { a: pb, b: k }, "b"));
            segments.push(named(Segment::Line { a: k, b: pa }, "corner"));
        }
        let kite = Profile { loops: vec![ProfileLoop { segments }] };
        let ring = revolve(&kite, &sketch, o, up, TAU, "\u{1}round")?;
        let mut done = if convex { boolean::difference(s, &ring)? } else { boolean::union(s, &ring)? };
        done.rename_faces(|n| match n.feature.strip_prefix('\u{1}') {
            Some(_) if n.face == "round" => vec![FaceName::new(feature, "round_0")],
            Some(_) => Vec::new(),
            None => vec![n.clone()],
        });
        return Ok(done);
    }
    let section: Vec<Vec2> = if convex {
        let mid = (pa + pb) * 0.5;
        let gap = (k - mid).dot(k - mid).sqrt();
        if gap <= tol::LINEAR {
            return Err(Error::InvalidInput("a chamfer with no width".into()));
        }
        let out = (k - mid) * (1.0 / gap);
        let reach = 2.0 * gap + along_face + along_other;
        vec![pa, pb, pb + out * reach, pa + out * reach]
    } else {
        vec![pa, pb, k]
    };
    let names = ["chord", "b", "far", "a"];
    let profile = Profile::polygon(&section, names.get(..section.len()).unwrap_or(&names));
    let ring = revolve(&profile, &sketch, o, up, TAU, "\u{1}bevel")?;
    let mut done = if convex { boolean::difference(s, &ring)? } else { boolean::union(s, &ring)? };
    done.rename_faces(|n| match n.feature.strip_prefix('\u{1}') {
        Some(_) => vec![FaceName::new(feature, "bevel_0")],
        None => vec![n.clone()],
    });
    Ok(done)
}
