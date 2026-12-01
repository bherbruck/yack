// yack: a prism on a convex outline shrunk past its outline's tightest bend, its offset trimmed (w-h1).
//! A prism on a smooth convex outline, shrunk by `d`: its section is the outline's inner parallel
//! body, every point at least `d` inside it, and its height loses `d` at each end. Past the outline's
//! least radius of curvature the outline's inner offset curve folds over itself (a swallowtail at
//! each tight bend); the parallel body's boundary is that curve with its folds trimmed away, a
//! convex curve with a corner where each fold closed. Here each piece of it is the offset of one of
//! the outline's arcs over the span of the arc whose offset points stay `d` from the outline, fitted
//! and checked within the offset fit's budget; neighbouring pieces meet at their corners.

use crate::{
    Error, Result,
    geom::{BSpline, Curve, Surface},
    math::{Frame, Point3, Vec2, Vec3},
    profile::{Profile, ProfileLoop, Segment},
    sweep, tol,
    topo::{Brep, FaceId},
};

/// How far a fitted piece may stray from the true trimmed offset at a checked point.
const FIT: f64 = 0.1 * tol::LINEAR;

/// The most pieces a fitted arc may take before the shrink declines.
const MOST: usize = 1 << 12;

/// One arc of the outline, the way the cap's loop runs it: its curve and parameter range, start to
/// end, and the face its wall is.
struct Arc {
    curve: Curve,
    from: f64,
    to: f64,
    wall: FaceId,
}

/// `s` shrunk by `d`, where `s` is a prism on a smooth convex outline (two caps, walls swept
/// square between them); `None` for any other solid or a shrink that leaves nothing.
pub(crate) fn shrunk(s: &Brep, d: f64, feature: &str) -> Option<Result<Brep>> {
    // The two caps: planes facing apart, every other face a wall square to them.
    let caps: Vec<FaceId> = s.face_ids().filter(|&f| matches!(s.face(f).surface, Surface::Plane(_))).collect();
    let &[top, bottom] = caps.as_slice() else { return None };
    let (Surface::Plane(pt), Surface::Plane(pb)) = (&s.face(top).surface, &s.face(bottom).surface) else { return None };
    let out = |f: FaceId, n: Vec3| if s.face(f).reversed { -n } else { n };
    let (nt, nb) = (out(top, pt.frame.z), out(bottom, pb.frame.z));
    if nt.dot(nb) > -1.0 + tol::TANGENT {
        return None;
    }
    let height = (pt.frame.origin - pb.frame.origin).dot(nt);
    if height <= 2.0 * d + tol::LINEAR || s.face(top).loops.len() != 1 {
        return None;
    }
    // The outline in the top cap's plane, run anticlockwise about its outward normal.
    let frame = Frame::new(pt.frame.origin, nt, pt.frame.x).ok()?;
    let local = |p: Point3| {
        let q = p - frame.origin;
        Vec2::new(q.dot(frame.x), q.dot(frame.y))
    };
    let lp = *s.face(top).loops.first()?;
    let mut arcs: Vec<Arc> = Vec::new();
    for &c in &s.lp(lp).coedges {
        let co = s.coedge(c);
        let x = s.edge(co.edge);
        let curve = x.curve.clone()?;
        let wall = s.edge_uses(co.edge).iter().map(|&u| s.coedge_face(u)).find(|&g| g != top)?;
        // A wall swept along the caps' normal.
        if !matches!(s.face(wall).surface, Surface::Extrusion(_) | Surface::Cylinder(_)) {
            return None;
        }
        let (from, to) = if co.reversed { (x.range.1, x.range.0) } else { x.range };
        arcs.push(Arc { curve, from, to, wall });
    }
    let at = |a: &Arc, u: f64| local(a.curve.eval(a.from + (a.to - a.from) * u));
    // Anticlockwise: the outline's signed area, by its samples, is positive.
    let ring: Vec<Vec2> = arcs.iter().flat_map(|a| (0..32).map(move |i| (a, f64::from(i) / 32.0))).map(|(a, u)| at(a, u)).collect();
    let area: f64 = ring.iter().zip(ring.iter().cycle().skip(1)).map(|(p, q)| p.cross(*q)).sum::<f64>() * 0.5;
    // A cap's loop runs anticlockwise about its outward normal; anything else is no prism here.
    if area <= 0.0 {
        return None;
    }
    let sign = 1.0;
    // Convex: every turn of the sampled outline the same way.
    let n = ring.len();
    let convex = (0..n).all(|i| {
        let (Some(&p), Some(&q), Some(&r)) = (ring.get(i), ring.get((i + 1) % n), ring.get((i + 2) % n)) else { return false };
        sign * (q - p).cross(r - q) >= -tol::LINEAR
    });
    if !convex {
        return None;
    }
    // The inner offset point of arc `a` at `u`: d along the inward normal (left of the run).
    let offset = |a: &Arc, u: f64| -> Option<Vec2> {
        let t = a.from + (a.to - a.from) * u;
        let (p, dp) = a.curve.d1(t);
        let tan = Vec2::new(dp.dot(frame.x), dp.dot(frame.y)) * (a.to - a.from).signum();
        let len = tan.norm();
        if len <= tol::ANGULAR {
            return None;
        }
        let inward = Vec2::new(-tan.y, tan.x) * (sign / len);
        Some(local(p) + inward * d)
    };
    // A point of the trimmed offset stays d from the whole outline; a fold's points come nearer.
    let from_outline = |q: Vec2| {
        arcs.iter()
            .map(|a| {
                let p3 = frame.origin + frame.x * q.x + frame.y * q.y;
                let (lo, hi) = (a.from.min(a.to), a.from.max(a.to));
                let t = a.curve.project(p3, lo, hi);
                local(a.curve.eval(t)).dist(q)
            })
            .fold(f64::INFINITY, f64::min)
    };
    let kept = |a: &Arc, u: f64| offset(a, u).is_some_and(|q| from_outline(q) >= d - 10.0 * tol::LINEAR);
    // Each arc's kept span: from where its offset first stays d from the outline to where it last
    // does (the trimmed offset of a convex outline is one span per arc, or none).
    let mut pieces: Vec<(usize, f64, f64)> = Vec::new();
    for (k, a) in arcs.iter().enumerate() {
        let samples: Vec<f64> = (0..=256).map(|i| f64::from(i) / 256.0).collect();
        let ok: Vec<bool> = samples.iter().map(|&u| kept(a, u)).collect();
        let (Some(first), Some(last)) = (ok.iter().position(|&b| b), ok.iter().rposition(|&b| b)) else { continue };
        if ok.get(first..=last).is_some_and(|run| run.iter().any(|&b| !b)) {
            return None;
        }
        let edge = |inside: f64, outside: Option<f64>| -> f64 {
            let Some(mut out) = outside else { return inside };
            let mut inn = inside;
            for _ in 0..60 {
                let mid = 0.5 * (inn + out);
                if kept(a, mid) { inn = mid } else { out = mid }
            }
            inn
        };
        let u0 = edge(*samples.get(first)?, first.checked_sub(1).and_then(|i| samples.get(i)).copied());
        let u1 = edge(*samples.get(last)?, samples.get(last + 1).copied());
        if u1 - u0 > tol::ANGULAR {
            pieces.push((k, u0, u1));
        }
    }
    if pieces.len() < 2 {
        return None;
    }
    // Where a fold was trimmed, the ends the samples found lie just past the corner (within the
    // `kept` margin): each corner is where the two pieces' offsets cross, by Newton's method from
    // there. A smooth joint already meets and is left as it is.
    let m = pieces.len();
    for i in 0..m {
        let j = (i + 1) % m;
        let (&(ki, _, mut u), &(kj, mut v, _)) = (pieces.get(i)?, pieces.get(j)?);
        let (ai, aj) = (arcs.get(ki)?, arcs.get(kj)?);
        let h = 1e-7; // tol: the central-difference step for the corner's Newton slopes, in the unit arc parameter
        for _ in 0..40 {
            let gap = offset(aj, v)? - offset(ai, u)?;
            if gap.norm() <= 0.01 * tol::LINEAR {
                break;
            }
            let dp = (offset(ai, u + h)? - offset(ai, u - h)?) / (2.0 * h);
            let dq = (offset(aj, v + h)? - offset(aj, v - h)?) / (2.0 * h);
            // dp·du − dq·dv = gap
            let det = dq.cross(dp);
            if det.abs() <= tol::ANGULAR * dp.norm() * dq.norm() {
                break;
            }
            u += dq.cross(gap) / det;
            v += dp.cross(gap) / det;
        }
        if let Some(p) = pieces.get_mut(i) {
            p.2 = u.clamp(0.0, 1.0);
        }
        if let Some(q) = pieces.get_mut(j) {
            q.1 = v.clamp(0.0, 1.0);
        }
    }
    // Fit each piece; its ends are where its neighbours' meet it.
    let mut segments = Vec::new();
    let ends: Vec<(Vec2, Vec2)> = pieces.iter().map(|&(k, u0, u1)| {
        let a = arcs.get(k)?;
        Some((offset(a, u0)?, offset(a, u1)?))
    }).collect::<Option<_>>()?;
    let m = pieces.len();
    for (i, &(k, u0, u1)) in pieces.iter().enumerate() {
        let a = arcs.get(k)?;
        // This piece's start is the last one's end (one corner, or a smooth joint), and so on.
        let (start, end) = (ends.get(i)?.0, ends.get(i)?.1);
        let prev_end = ends.get((i + m - 1) % m)?.1;
        let next_start = ends.get((i + 1) % m)?.0;
        if prev_end.dist(start) > tol::LINEAR || end.dist(next_start) > tol::LINEAR {
            return Some(Err(Error::Unsupported("a trimmed offset whose pieces do not meet".into())));
        }
        let corner_a = (prev_end + start) * 0.5;
        let corner_b = (end + next_start) * 0.5;
        let fit = match fit_piece(&|u| offset(a, u), (u0, u1), (corner_a, corner_b)) {
            Some(f) => f,
            None => return Some(Err(Error::Unsupported("a trimmed offset no fit holds to the tolerance".into()))),
        };
        // Named for the wall it is the inside of, by id.
        segments.push(crate::named(Segment::Spline { curve: fit, reversed: false }, &format!("inner_f{}", a.wall.index())));
    }
    let profile = Profile { loops: vec![ProfileLoop { segments }] };
    // Extruded up from the bottom cap moved in by d, in the top cap's own axes, through the height
    // less both ends.
    let base = frame.translated(nt * (d - height));
    Some(sweep::extrude(&profile, &base, height - 2.0 * d, feature).map(|mut out| {
        for f in out.face_ids().collect::<Vec<_>>() {
            if let Surface::Plane(pl) = &out.face(f).surface {
                let up = if out.face(f).reversed { -pl.frame.z } else { pl.frame.z };
                let cap = if up.dot(nt) > 0.0 { top } else { bottom };
                out.set_face_names(f, [crate::topo::FaceName::new(feature, format!("inner_f{}", cap.index()))].into());
            }
        }
        out
    }).and_then(|out| {
        // Checked as it stands (rule 8): a result with any issue is a refusal.
        let issues = crate::check::check(&out);
        if issues.is_empty() { Ok(out) } else { Err(Error::InvalidResult(issues.into_iter().map(|i| i.to_string()).collect())) }
    }))
}

/// The C¹ cubic through `f` over `(u0, u1)`, its ends pinned to `ends`, at enough pieces that it
/// stays within [`FIT`] of `f` at every piece's middle; `None` past [`MOST`] pieces.
fn fit_piece(f: &dyn Fn(f64) -> Option<Vec2>, (u0, u1): (f64, f64), (first, last): (Vec2, Vec2)) -> Option<BSpline> {
    let h = 1e-6 * (u1 - u0); // tol: the central-difference step for the fit's slopes, relative to the span
    let slope = |u: f64| -> Option<Vec2> {
        let (a, b) = ((u - h).max(u0), (u + h).min(u1));
        Some((f(b)? - f(a)?) / (b - a))
    };
    let mut per: u32 = 4;
    while per as usize <= MOST {
        let nodes: Vec<f64> = (0..=per).map(|i| u0 + (u1 - u0) * f64::from(i) / f64::from(per)).collect();
        let pts: Vec<Vec2> = nodes
            .iter()
            .enumerate()
            .map(|(i, &u)| if i == 0 { Some(first) } else if i == per as usize { Some(last) } else { f(u) })
            .collect::<Option<_>>()?;
        let dirs: Vec<Vec2> = nodes.iter().map(|&u| slope(u)).collect::<Option<_>>()?;
        let span = (u1 - u0) / f64::from(per);
        let mut ctrl = vec![Vec3::new(first.x, first.y, 0.0)];
        for j in 0..per as usize {
            let (p, dp, q, dq) = (*pts.get(j)?, *dirs.get(j)?, *pts.get(j + 1)?, *dirs.get(j + 1)?);
            let c1 = p + dp * (span / 3.0);
            let c2 = q - dq * (span / 3.0);
            ctrl.push(Vec3::new(c1.x, c1.y, 0.0));
            ctrl.push(Vec3::new(c2.x, c2.y, 0.0));
            ctrl.push(Vec3::new(q.x, q.y, 0.0));
        }
        // Bézier pieces joined at triple knots: each node is a control point of both.
        let mut knots = vec![u0; 4];
        for &t in nodes.iter().skip(1).take(per as usize - 1) {
            knots.extend([t, t, t]);
        }
        knots.extend([u1; 4]);
        let fit = BSpline::new(3, knots, ctrl).ok()?;
        let worst = nodes
            .windows(2)
            .filter_map(|w| match *w {
                [a, b] => {
                    let m = 0.5 * (a + b);
                    let p = fit.eval(m);
                    f(m).map(|q| Vec2::new(p.x, p.y).dist(q))
                }
                _ => None,
            })
            .fold(0.0f64, f64::max);
        if worst <= FIT {
            return Some(fit);
        }
        per *= 2;
    }
    None
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used)]
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    #[test]
    fn an_elliptic_prism_shrunk_past_its_bend_has_its_offset_trimmed() {
        // brep-bench offset/elliptic-cylinder-shrunk-past-its-curvature: the ellipse 5 × 3 (four exact
        // quarters), 10 tall, shrunk by 2.5, past its tightest bend b²/a = 1.8. The inner offset
        // P(t) = E(t) + d·n(t), n the inward normal (−b cos t, −a sin t)/|E′|, folds near t = 0 and π;
        // trimmed, it runs t* to π − t* and π + t* to 2π − t*, where it crosses the major axis:
        // |E′(t*)| = da/b, so sin² t* = ((da/b)² − b²)/(a² − b²). The section by Green's ∮x dy and its
        // outline's length, both by Simpson in t on P itself; 5 tall.
        let (a, b, d) = (5.0f64, 3.0f64, 2.5f64);
        let quarter = |k: f64| {
            crate::profile::NamedSegment::new(
                Segment::Ellipse { center: Vec2::new(0.0, 0.0), rotation: 0.0, major: a, minor: b, start: k * FRAC_PI_2, sweep: FRAC_PI_2 },
                "wall",
            )
        };
        let outline = Profile { loops: vec![ProfileLoop { segments: (0..4).map(|k| quarter(f64::from(k))).collect() }] };
        let can = sweep::extrude(&outline, &Frame::WORLD, 10.0, "e").unwrap();
        let o = shrunk(&can, d, "o").unwrap().unwrap();
        let p = |t: f64| {
            let len = (a * t.sin()).hypot(b * t.cos());
            Vec2::new(a * t.cos() - d * b * t.cos() / len, b * t.sin() - d * a * t.sin() / len)
        };
        let dp = |t: f64| (p(t + 1e-6) - p(t - 1e-6)) / 2e-6;
        let s = (((d * a / b).powi(2) - b * b) / (a * a - b * b)).sqrt().asin();
        let simpson = |f: &dyn Fn(f64) -> f64, lo: f64, hi: f64| {
            let n = 20000;
            let h = (hi - lo) / f64::from(n);
            (0..=n).map(|i| f(lo + h * f64::from(i)) * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0
        };
        let spans = [(s, PI - s), (PI + s, TAU - s)];
        let area: f64 = spans.iter().map(|&(lo, hi)| simpson(&|t| p(t).x * dp(t).y, lo, hi)).sum();
        let run: f64 = spans.iter().map(|&(lo, hi)| simpson(&|t| dp(t).norm(), lo, hi)).sum();
        let close = |got: f64, want: f64| assert!((got - want).abs() < 1e-7 * want, "{got} against {want}");
        close(crate::measure::volume(&o), area * 5.0);
        close(crate::measure::area(&o), 2.0 * area + run * 5.0);
        assert!(o.face_ids().all(|f| !o.face(f).names.is_empty()));
        // Short of the bend nothing folds: this builds the plain offset too.
        assert!(shrunk(&can, 1.0, "o").is_some());
    }

    #[test]
    fn a_solid_that_is_no_convex_prism_declines() {
        let l = sweep::extrude(
            &Profile::polygon(&[Vec2::new(0.0, 0.0), Vec2::new(4.0, 0.0), Vec2::new(4.0, 1.0), Vec2::new(1.0, 1.0), Vec2::new(1.0, 4.0), Vec2::new(0.0, 4.0)], &["a", "b", "c", "d", "e", "f"]),
            &Frame::WORLD,
            3.0,
            "l",
        )
        .unwrap();
        assert!(shrunk(&l, 0.3, "o").is_none());
    }
}
