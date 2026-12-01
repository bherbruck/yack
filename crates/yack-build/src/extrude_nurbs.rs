// yack: a NURBS profile segment (rational, periodic, any degree) as the exact profile segments extrude and revolve build from: circles, arcs and ellipse arcs where it is a conic, a clamped spline or rational Bézier pieces where not.
//! [`nurbs_segments`]: a planar NURBS segment as the segments `sweep::extrude` and `sweep::revolve`
//! take, with no fitting. The curve is cut, by knot insertion in homogeneous coordinates, into its
//! Bézier pieces over its domain (a periodic curve's domain being `[k_p, k_n]`). Then:
//! - **Non-rational, cubic at most:** a periodic curve stays one periodic spline
//!   ([`BSpline::periodic`]), so one segment and one face. Otherwise the pieces are joined again
//!   as one clamped B-spline, or as two halves when that closes, since a lone segment must be closed.
//! - **Rational quadratic:** each piece is a conic arc. The conic is recognised exactly:
//!   - its centre is `(M − w²·P₁)/(1 − w²)` (`M` the chord's middle, `w` the middle weight
//!     with the end weights made one), and its shoulder is `S = (M + w·P₁)/(1 + w)`;
//!   - `S − C` and `(P₂ − P₀)/(2 sin φ)` are conjugate semi-diameters, `cos φ = |M − C|/|S − C|`.
//!
//!   Equal ones are a circle's arc, others an ellipse's. Neighbouring arcs of one conic are joined.
//!   A circle all the way round is one [`Segment::Circle`].
//!
//!   An ellipse's arc is given back as exact rational Bézier pieces, not as a periodic ellipse: a
//!   revolved closed meridian that crosses its axis covers every point twice, at (u, v) and on its
//!   other half at (u + π, ·), and a reader tracking a loop through the poles can follow the wrong
//!   copy (bench spline/rational-spheroid). Half an ellipse is one rational cubic, the affine image
//!   of the semicircle (1, 0), (1, 2), (−1, 2), (−1, 0) weighted 1, ⅓, ⅓, 1; an arc to 0.9π one
//!   rational quadratic, its middle weight cos(sweep/2); a longer one is halved.
//! - **Otherwise:** rational Bézier pieces.

use crate::{
    Error, Result,
    geom::BSpline,
    math::{Vec2, Vec3},
    profile::Segment,
};
use std::f64::consts::{PI, TAU};

/// Two values of one conic this close, relative to its size, are one.
const SAME: f64 = 1e-12; // tol: relative rounding of a conic's centre, radii and angles, and of a closed curve's ends

fn decline<T>(why: &str) -> Result<T> {
    Err(Error::Unsupported(why.into()))
}

/// A homogeneous control point: (w·x, w·y, w).
type H = [f64; 3];

fn lerp(a: H, b: H, t: f64) -> H {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
}

/// `items[i]`; past the end declines (a bug: indices come from the lists' own lengths).
fn at<T: Copy>(items: &[T], i: usize) -> Result<T> {
    items.get(i).copied().map_or_else(|| decline("a NURBS segment's index past its list"), Ok)
}

/// Knot `t` inserted once into degree `p`'s `knots` and `ctrl` (Boehm).
fn insert(p: usize, knots: &mut Vec<f64>, ctrl: &mut Vec<H>, t: f64) -> Result<()> {
    let n = ctrl.len();
    let s = (p..n).rev().find(|&s| knots.get(s).is_some_and(|&k| k <= t)).unwrap_or(p);
    let mut c: Vec<H> = ctrl.iter().take(s + 1 - p).copied().collect();
    for i in s + 1 - p..=s {
        let (ki, kip) = (at(knots, i)?, at(knots, i + p)?);
        c.push(lerp(at(ctrl, i - 1)?, at(ctrl, i)?, (t - ki) / (kip - ki)));
    }
    c.extend(ctrl.iter().skip(s).copied());
    *ctrl = c;
    knots.insert(s + 1, t);
    Ok(())
}

/// The curve's Bézier pieces over `[a, b]`: each knot there brought to multiplicity `p`.
fn pieces(p: usize, knots: &[f64], ctrl: &[H], a: f64, b: f64) -> Result<Vec<Vec<H>>> {
    let (mut k, mut c) = (knots.to_vec(), ctrl.to_vec());
    let mut distinct: Vec<f64> = Vec::new();
    for &t in knots {
        if t >= a && t <= b && distinct.last() != Some(&t) {
            distinct.push(t);
        }
    }
    for &t in &distinct {
        let have = k.iter().filter(|&&x| x == t).count();
        for _ in have..p {
            insert(p, &mut k, &mut c, t)?;
        }
    }
    let mut out = Vec::new();
    for w in distinct.windows(2) {
        let [u0, _] = w else { continue };
        // the span starting at u0: its last knot index j with k[j] = u0 < k[j + 1]
        let Some(j) = (0..k.len().saturating_sub(1)).rev().find(|&j| k.get(j) == Some(u0) && k.get(j + 1).is_some_and(|x| x > u0)) else {
            return decline("a NURBS segment whose span is lost");
        };
        if j < p {
            return decline("a NURBS segment whose span starts before its control points");
        }
        out.push((j - p..=j).map(|i| at(&c, i)).collect::<Result<Vec<_>>>()?);
    }
    Ok(out)
}

/// One conic arc: centre, conjugate semi-diameters and the parameter range on them, as
/// `C + cos t·a + sin t·b`, `t ∈ [−φ, φ]`.
struct Arc {
    centre: Vec2,
    a: Vec2,
    b: Vec2,
    phi: f64,
}

/// A rational quadratic Bézier piece's conic arc, or `None` when it is not an ellipse's (a
/// parabola or hyperbola, or degenerate).
fn conic(piece: &[H]) -> Option<Arc> {
    let [h0, h1, h2] = piece else { return None };
    let (w0, w1, w2) = (h0[2], h1[2], h2[2]);
    if !(w0 > 0.0 && w2 > 0.0 && w1 > 0.0) {
        return None;
    }
    let pt = |h: &H| Vec2::new(h[0] / h[2], h[1] / h[2]);
    let (p0, p1, p2) = (pt(h0), pt(h1), pt(h2));
    let w = w1 / (w0 * w2).sqrt();
    if w >= 1.0 - SAME {
        return None;
    }
    let m = (p0 + p2) * 0.5;
    let centre = (m - p1 * (w * w)) * (1.0 / (1.0 - w * w));
    let shoulder = (m + p1 * w) * (1.0 / (1.0 + w));
    let a = shoulder - centre;
    let cos = ((m - centre).norm() / a.norm()).min(1.0);
    let sin = (1.0 - cos * cos).sqrt();
    if !(a.norm() > 0.0 && sin > SAME) {
        return None;
    }
    let b = (p2 - p0) * (0.5 / sin);
    Some(Arc { centre, a, b, phi: cos.acos() })
}

/// The arc as a profile segment: a circle's [`Segment::Arc`] when its semi-diameters are equal
/// and square, an ellipse's [`Segment::Ellipse`] otherwise; with its principal axes, centre,
/// start and sweep.
fn segment_of(arc: &Arc) -> Segment {
    let Arc { centre, a, b, phi } = *arc;
    // principal axes: t0 with (a cos t0 + b sin t0) ⟂ (−a sin t0 + b cos t0)
    let t0 = 0.5 * (2.0 * a.dot(b)).atan2(a.dot(a) - b.dot(b));
    let (sn, cs) = t0.sin_cos();
    let (mut e1, mut e2, mut t0) = (a * cs + b * sn, b * cs - a * sn, t0);
    if e1.norm() < e2.norm() {
        (e1, e2, t0) = (e2, -e1, t0 + 0.5 * PI);
    }
    // point = C + e1 cos(t − t0) + e2 sin(t − t0), t from −φ to φ
    let ccw = e1.cross(e2) > 0.0;
    let (start, sweep) = if ccw { (-phi - t0, 2.0 * phi) } else { (phi + t0, -2.0 * phi) };
    let (major, minor) = (e1.norm(), e2.norm());
    let rotation = e1.y.atan2(e1.x);
    if (major - minor).abs() <= SAME * major {
        Segment::Arc { center: centre, radius: major, start: start + rotation, sweep }
    } else {
        Segment::Ellipse { center: centre, rotation, major, minor, start, sweep }
    }
}

/// `x` and `y` agree to within SAME of `scale`.
fn near(x: f64, y: f64, scale: f64) -> bool {
    (x - y).abs() <= SAME * scale.max(1.0)
}

/// `b` continuing `a` on the same circle or ellipse: one segment, or `None`.
fn joined(a: &Segment, b: &Segment) -> Option<Segment> {
    let same_angle = |x: f64, y: f64| {
        let d = (x - y).rem_euclid(TAU);
        d <= SAME * TAU || TAU - d <= SAME * TAU
    };
    match (a, b) {
        (Segment::Arc { center: c0, radius: r0, start: s0, sweep: w0 }, Segment::Arc { center: c1, radius: r1, start: s1, sweep: w1 })
            if (*c0 - *c1).norm() <= SAME * r0.max(1.0) && near(*r0, *r1, *r0) && (*w0 > 0.0) == (*w1 > 0.0) && same_angle(s0 + w0, *s1) =>
        {
            Some(Segment::Arc { center: *c0, radius: *r0, start: *s0, sweep: w0 + w1 })
        }
        (
            Segment::Ellipse { center: c0, rotation: q0, major: a0, minor: b0, start: s0, sweep: w0 },
            Segment::Ellipse { center: c1, rotation: q1, major: a1, minor: b1, start: s1, sweep: w1 },
        ) if (*c0 - *c1).norm() <= SAME * a0.max(1.0) && near(*a0, *a1, *a0) && near(*b0, *b1, *a0) && (*w0 > 0.0) == (*w1 > 0.0) => {
            // the same ellipse may be given with its axis turned a half turn: t shifts by π
            let shift = if same_angle(*q0, *q1) { 0.0 } else if same_angle(*q0 + PI, *q1) { PI } else { return None };
            same_angle(s0 + w0, s1 + shift).then(|| Segment::Ellipse { center: *c0, rotation: *q0, major: *a0, minor: *b0, start: *s0, sweep: w0 + w1 })
        }
        _ => None,
    }
}

/// The planar NURBS segment of `degree` on `knots` through `ctrl` (weighted by `weights`;
/// periodic, its last `degree` points the first again, with `periodic`) as exact profile
/// segments in order; see the module. Declines (`Unsupported`) a malformed curve and a weight
/// that is not positive.
pub fn nurbs_segments(degree: usize, knots: &[f64], ctrl: &[Vec2], weights: Option<&[f64]>, periodic: bool) -> Result<Vec<Segment>> {
    let (p, n) = (degree, ctrl.len());
    if p == 0 || n <= p || knots.len() != n + p + 1 || knots.windows(2).any(|w| matches!(w, [x, y] if y < x)) {
        return decline("a NURBS segment needs degree ≥ 1, more points than its degree and n + p + 1 non-decreasing knots");
    }
    if let Some(w) = weights
        && (w.len() != n || w.iter().any(|&x| !(x.is_finite() && x > 0.0)))
    {
        return decline("a NURBS segment needs one positive weight per point");
    }
    let h: Vec<H> = ctrl.iter().enumerate().map(|(i, c)| {
        let w = weights.and_then(|w| w.get(i).copied()).unwrap_or(1.0);
        [c.x * w, c.y * w, w]
    }).collect();
    let (a, b) = if periodic { (at(knots, p)?, at(knots, n)?) } else { (at(knots, 0)?, at(knots, knots.len() - 1)?) };
    if a.is_nan() || b.is_nan() || b <= a {
        return decline("a NURBS segment on an empty domain");
    }
    let rational = weights.is_some_and(|w| w.iter().any(|&x| (x - w.first().copied().unwrap_or(1.0)).abs() > SAME * x));
    if periodic && !rational && p <= 3 {
        // one periodic spline, as given: a profile's lone closed segment, one face
        let pts = ctrl.iter().map(|c| Vec3::new(c.x, c.y, 0.0)).collect();
        return Ok(vec![Segment::Spline { curve: BSpline::periodic(p, knots.to_vec(), pts)?, reversed: false }]);
    }
    let bez = pieces(p, knots, &h, a, b)?;
    if !rational && p <= 3 {
        // clamped B-splines again: pieces joined, interior knots of multiplicity p. A clamped curve
        // that closes is two of them, split at its middle knot (a profile's lone segment must be
        // a closed curve: a circle or a periodic spline), so a loop of two.
        let mut bounds: Vec<f64> = knots.iter().copied().filter(|&t| t >= a && t <= b).collect();
        bounds.dedup();
        let point = |q: &H| Vec2::new(q[0] / q[2], q[1] / q[2]);
        let first = bez.first().and_then(|pc| pc.first()).map(point);
        let last = bez.last().and_then(|pc| pc.last()).map(point);
        let closed = matches!((first, last), (Some(s0), Some(z)) if (s0 - z).norm() <= SAME * z.norm().max(1.0));
        let cut = if closed { bez.len() / 2 } else { bez.len() };
        if closed && cut == 0 {
            return decline("a closed NURBS segment of one span");
        }
        let joined = |from: usize, to: usize| -> Result<Segment> {
            let mut pts: Vec<Vec3> = Vec::new();
            for (i, piece) in bez.iter().enumerate().take(to).skip(from) {
                pts.extend(piece.iter().skip(usize::from(i > from)).map(|q| Vec3::new(q[0] / q[2], q[1] / q[2], 0.0)));
            }
            let (t0, t1) = (at(&bounds, from)?, at(&bounds, to)?);
            let mut k = vec![t0; p + 1];
            for t in bounds.iter().take(to).skip(from + 1) {
                k.extend(std::iter::repeat_n(*t, p));
            }
            k.extend(std::iter::repeat_n(t1, p + 1));
            Ok(Segment::Spline { curve: BSpline::new(p, k, pts)?, reversed: false })
        };
        return if cut < bez.len() { Ok(vec![joined(0, cut)?, joined(cut, bez.len())?]) } else { Ok(vec![joined(0, bez.len())?]) };
    }
    let mut out: Vec<Segment> = Vec::new();
    for piece in &bez {
        let seg = match (p, conic(piece)) {
            (2, Some(arc)) => segment_of(&arc),
            _ => Segment::Bezier {
                ctrl: piece.iter().map(|q| Vec2::new(q[0] / q[2], q[1] / q[2])).collect(),
                weights: piece.iter().map(|q| q[2]).collect(),
            },
        };
        match out.last().and_then(|last| joined(last, &seg)) {
            Some(j) => {
                if let Some(last) = out.last_mut() {
                    *last = j;
                }
            }
            None => out.push(seg),
        }
    }
    // a circle all the way round; an ellipse all the way round is two halves (a profile's lone
    // segment must be closed, and an ellipse segment is not)
    if let [Segment::Arc { center, radius, sweep, .. }] = out.as_slice()
        && (sweep.abs() - TAU).abs() <= SAME * TAU
    {
        let (center, radius, ccw) = (*center, *radius, *sweep > 0.0);
        return Ok(vec![Segment::Circle { center, radius, ccw }]);
    }
    if let [Segment::Ellipse { center, rotation, major, minor, start, sweep }] = out.as_slice()
        && (sweep.abs() - TAU).abs() <= SAME * TAU
    {
        let half = |s: f64| Segment::Ellipse { center: *center, rotation: *rotation, major: *major, minor: *minor, start: s, sweep: 0.5 * sweep };
        return Ok([half(*start), half(start + 0.5 * sweep)].into_iter().flat_map(as_bezier).collect());
    }
    Ok(out.into_iter().flat_map(as_bezier).collect())
}

/// An ellipse's arc as exact rational Bézier pieces (see the module); other segments as they are.
fn as_bezier(seg: Segment) -> Vec<Segment> {
    let Segment::Ellipse { center, rotation, major, minor, start, sweep } = seg else { return vec![seg] };
    let (m, n) = (Vec2::new(rotation.cos(), rotation.sin()), Vec2::new(-rotation.sin(), rotation.cos()));
    // the affine map of the unit circle's plane onto the ellipse's
    let map = |p: Vec2| center + m * (major * p.x) + n * (minor * p.y);
    let unit = |t: f64| Vec2::new(t.cos(), t.sin());
    let w = sweep.abs();
    if (w - PI).abs() <= SAME * PI {
        // half a turn: the semicircle's cubic, its middle control points 2 out along the middle
        let (a, b, mid) = (unit(start), unit(start + sweep), unit(start + 0.5 * sweep));
        let ctrl = [a, a + mid * 2.0, b + mid * 2.0, b].map(map).to_vec();
        return vec![Segment::Bezier { ctrl, weights: vec![1.0, 1.0 / 3.0, 1.0 / 3.0, 1.0] }];
    }
    if w <= 0.9 * PI {
        let c = (0.5 * w).cos();
        let ctrl = [unit(start), unit(start + 0.5 * sweep) * (1.0 / c), unit(start + sweep)].map(map).to_vec();
        return vec![Segment::Bezier { ctrl, weights: vec![1.0, c, 1.0] }];
    }
    let half = |s: f64| Segment::Ellipse { center, rotation, major, minor, start: s, sweep: 0.5 * sweep };
    [half(start), half(start + 0.5 * sweep)].into_iter().flat_map(as_bezier).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(x: f64, y: f64) -> Vec2 {
        Vec2::new(x, y)
    }

    #[test]
    fn a_nine_point_rational_circle_is_one_circle() {
        // The standard circle of radius 3 about (1, 2): four quarter arcs, corner weights √½.
        let c = [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (-1.0, 1.0), (-1.0, 0.0), (-1.0, -1.0), (0.0, -1.0), (1.0, -1.0), (1.0, 0.0)];
        let ctrl: Vec<Vec2> = c.iter().map(|&(x, y)| v(1.0 + 3.0 * x, 2.0 + 3.0 * y)).collect();
        let w: Vec<f64> = (0..9).map(|i| if i % 2 == 0 { 1.0 } else { 0.5f64.sqrt() }).collect();
        let knots = [0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0];
        let s = nurbs_segments(2, &knots, &ctrl, Some(&w), false).unwrap();
        let [Segment::Circle { center, radius, ccw }] = s.as_slice() else { panic!("{s:?}") };
        assert!((*center - v(1.0, 2.0)).norm() <= 1e-12 && (radius - 3.0).abs() <= 1e-12 && *ccw, "{s:?}");
    }

    #[test]
    fn a_rational_half_ellipse_is_one_rational_cubic() {
        // Semi-axes 6 (x) and 10 (y) about the origin, from (0, −10) round x > 0 to (0, 10): two
        // quarter arcs with corner weights √½, joined as half an ellipse, given back as the
        // semicircle's rational cubic mapped onto it: one segment, not a periodic ellipse.
        let ctrl = [v(0.0, -10.0), v(6.0, -10.0), v(6.0, 0.0), v(6.0, 10.0), v(0.0, 10.0)];
        let h = 0.5f64.sqrt();
        let knots = [0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0];
        let s = nurbs_segments(2, &knots, &ctrl, Some(&[1.0, h, 1.0, h, 1.0]), false).unwrap();
        let [seg @ Segment::Bezier { ctrl: c, weights }] = s.as_slice() else { panic!("not one Bézier: {s:?}") };
        assert!(c.len() == 4 && weights.len() == 4, "degree {} weights {:?}", c.len().saturating_sub(1), weights);
        // its ends and its middle where the ellipse has them
        for (t, want) in [(0.0, v(0.0, -10.0)), (0.5, v(6.0, 0.0)), (1.0, v(0.0, 10.0))] {
            assert!((seg.at(t) - want).norm() <= 1e-12, "{t}: {:?}", seg.at(t));
        }
        // every point on x²/36 + y²/100 = 1, x ≥ 0
        for k in 1..20 {
            let p = seg.at(f64::from(k) / 20.0);
            let on = p.x * p.x / 36.0 + p.y * p.y / 100.0;
            assert!((on - 1.0).abs() <= 1e-12 && p.x >= 0.0, "{k}: {p:?} gives {on}");
        }
    }

    /// One short line of what the reader sees of the parts' edge 0 on face 0's surface: `u` and `v`
    /// of `project` at 17 points (2 decimals), the worst project-then-eval distance, the `u` its
    /// surface gives the curve's own point at t = 0.5 back, and the worst distance of the
    /// `project_near` walks seeded at u = 0 and u = 2π.
    fn seam_report(parts: &crate::build::Parts) -> String {
        let (Some(face), Some((c, a, b))) = (parts.faces.first(), parts.edges.first()) else { return "none".into() };
        let s = &face.surface;
        let (Some(&pa), Some(&pb)) = (parts.points.get(*a), parts.points.get(*b)) else { return "pts".into() };
        let Some((t0, t1)) = crate::build::edge_range(c, pa, pb, a == b) else { return "range".into() };
        let at = |i: u32| t0 + (t1 - t0) * f64::from(i) / 16.0;
        let uvs: Vec<Vec2> = (0..=16).map(|i| s.project(c.eval(at(i)))).collect();
        let worst = (0..=16u32).map(|i| s.eval(uvs[i as usize].x, uvs[i as usize].y).dist(c.eval(at(i)))).fold(0.0, f64::max);
        let walk = |u0: f64| {
            let mut prev = Vec2::new(u0, uvs[0].y);
            (0..=16).map(|i| {
                prev = s.project_near(c.eval(at(i)), prev);
                s.eval(prev.x, prev.y).dist(c.eval(at(i)))
            }).fold(0.0, f64::max)
        };
        let u: Vec<String> = uvs.iter().map(|q| format!("{:.2}", q.x)).collect();
        let v: Vec<String> = uvs.iter().map(|q| format!("{:.2}", q.y)).collect();
        format!("SEAM {} t({t0},{t1}) u[{}] v[{}] d{:.1e} w0 {:.1e} w2pi {:.1e}", c.kind(), u.join(" "), v.join(" "), worst, walk(0.0), walk(TAU))
    }

    #[test]
    fn the_spheroid_it_revolves_reads_back_through_the_reader_s_path() {
        // The half ellipse closed by the axis, revolved about it: the spheroid 4π·6²·10/3 = 480π,
        // one face; then taken apart and built again as a file's solid is (parts_of → solid_of,
        // the path a STEP read takes): the same volume and area.
        let ctrl = [v(0.0, -10.0), v(6.0, -10.0), v(6.0, 0.0), v(6.0, 10.0), v(0.0, 10.0)];
        let h = 0.5f64.sqrt();
        let knots = [0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0];
        let mut segments: Vec<crate::profile::NamedSegment> = nurbs_segments(2, &knots, &ctrl, Some(&[1.0, h, 1.0, h, 1.0]), false)
            .unwrap()
            .into_iter()
            .map(|g| crate::profile::NamedSegment::new(g, "side"))
            .collect();
        segments.push(crate::profile::NamedSegment::new(Segment::Line { a: v(0.0, 10.0), b: v(0.0, -10.0) }, "axis"));
        let profile = crate::profile::Profile { loops: vec![crate::profile::ProfileLoop { segments }] };
        let plane = crate::math::Frame::new(Vec3::ZERO, Vec3::new(0.0, -1.0, 0.0), Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let b = crate::sweep::revolve(&profile, &plane, Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), TAU, "s").unwrap();
        let issues = crate::check::check(&b);
        assert!(issues.is_empty(), "checker: {issues:?}");
        let want = 480.0 * PI;
        let (v0, a0) = (crate::measure::volume(&b), crate::measure::area(&b));
        assert!((v0 - want).abs() <= 1e-9 * want, "volume {v0} against {want}");
        assert_eq!(b.face_count(), 1, "faces");
        let parts = crate::build::parts_of(&b).unwrap();
        let report = seam_report(&parts);
        let back = match crate::build::solid_of(&parts) { Ok(x) => x, Err(e) => panic!("{report} | {}", format!("{e:?}").chars().take(90).collect::<String>()) };
        let (v1, a1) = (crate::measure::volume(&back), crate::measure::area(&back));
        assert!((v1 - v0).abs() <= 1e-9 * v0 && (a1 - a0).abs() <= 1e-9 * a0, "read back V {v1} A {a1} against V {v0} A {a0}");
    }

    #[test]
    fn a_periodic_quadratic_square_is_one_clamped_spline_with_its_area() {
        // The uniform periodic quadratic on the square of half-side 4: it runs through the sides'
        // middles, a parabola across each corner cutting off a third of the corner's triangle, so
        // it bounds (2·4)² − 4·(1/3)·(4·4/2) = 64 − 32/3.
        let sq = [v(4.0, 4.0), v(-4.0, 4.0), v(-4.0, -4.0), v(4.0, -4.0)];
        let ctrl: Vec<Vec2> = sq.iter().chain(sq.iter().take(2)).copied().collect();
        let knots: Vec<f64> = (0..9).map(f64::from).collect();
        let s = nurbs_segments(2, &knots, &ctrl, None, true).unwrap();
        // one periodic quadratic: one segment, so one side face
        let [Segment::Spline { curve, .. }] = s.as_slice() else { panic!("not one spline: {s:?}") };
        assert!(curve.degree() == 2 && curve.is_periodic(), "degree {} periodic {}", curve.degree(), curve.is_periodic());
        // extruded 3: V = 3·(64 − 32/3) = 160
        let segments = s.iter().enumerate().map(|(i, g)| crate::profile::NamedSegment::new(g.clone(), format!("s{i}"))).collect();
        let lp = crate::profile::ProfileLoop { segments };
        let prism = crate::sweep::extrude(&crate::profile::Profile { loops: vec![lp] }, &crate::math::Frame::WORLD, 3.0, "p");
        let prism = match prism { Ok(b) => b, Err(e) => panic!("extrude refused: {e:?}") };
        let issues = crate::check::check(&prism);
        assert!(issues.is_empty(), "checker: {issues:?}");
        let vol = crate::measure::volume(&prism);
        assert!((vol - 160.0).abs() <= 1e-9 * 160.0, "volume {vol} against 160, off {:e}", vol - 160.0);
        assert_eq!(prism.face_ids().count(), 3, "faces: one side and two caps");
    }

    #[test]
    fn a_rational_cubic_stays_rational_bezier_pieces() {
        let ctrl = [v(0.0, 0.0), v(1.0, 2.0), v(3.0, 2.0), v(4.0, 0.0)];
        let s = nurbs_segments(3, &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], &ctrl, Some(&[1.0, 2.0, 2.0, 1.0]), false).unwrap();
        assert!(matches!(s.as_slice(), [Segment::Bezier { .. }]), "{s:?}");
        assert!(matches!(nurbs_segments(2, &[0.0, 1.0], &ctrl, None, false), Err(Error::Unsupported(_))));
    }
}
