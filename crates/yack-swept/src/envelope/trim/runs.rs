// yack: the runs of a trimmed face: where the reached part of the face begins, cut, densified and placed (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/trim.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: split from trim.rs for the file size limit; yack's kernel paths; every read checked (no indexing, no expect); the
//   pcurve splines are `NurbsCurve`s (yack's `UvMap::Fitted`); `// tol:` marks.
//! The curves across a face where the reached part of it begins ([`Run`]s): cut at the vertices
//! that lie on them, filled in where the grid left them sparse, measured against each other, and
//! the pcurves of the faces they trim.

use yack_base::kernel::{Error, Result};
use yack_geom::{BSpline, Curve, NurbsCurve, Surface};
use yack_math::kernel::{Point3, Vec2, Vec3};
use yack_tol as tol;

use super::contour;
use super::reach::Reach;
use super::{Run, Work};

/// The direction square to `dir` in a plane measured in grid cells of size `cell`, one cell
/// long there.
pub(super) fn across(cell: Vec2, dir: Vec2) -> Vec2 {
    let d = Vec2::new(dir.x / cell.x, dir.y / cell.y);
    Vec2::new(-d.y * cell.x, d.x * cell.y) / d.norm().max(f64::MIN_POSITIVE)
}

/// Cuts each run of `work` at each vertex of `marks` that lies on it, between its ends.
pub(super) fn cut_runs(work: &mut Work, marks: &[usize], pool: &[Point3], reach: &Reach, size: f64) {
    let s = work.face.surface.clone();
    let mut k = 0;
    while let Some(run) = work.runs.get(k).cloned() {
        let pts: Vec<Point3> = run.uvs.iter().map(|q| s.eval(q.x, q.y)).collect();
        let mut hit: Option<(usize, usize, Vec2)> = None;
        'marks: for &v in marks {
            if v == run.ends.0 || v == run.ends.1 {
                continue;
            }
            let Some(&p) = pool.get(v) else { continue };
            for (i, w) in pts.windows(2).enumerate() {
                let &[a, b] = w else { continue };
                let (Some(&u0), Some(&u1)) = (run.uvs.get(i), run.uvs.get(i + 1)) else { continue };
                let d = b - a;
                let len = d.norm();
                let t = ((p - a).dot(d) / (len * len).max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
                if p.dist(a + d * t) > 0.25 * len + 1e-7 * size { // tol: relative, a vertex near a chord
                    continue;
                }
                let hint = u0.lerp(u1, t);
                let uv = s.project_near(p, hint);
                if s.eval(uv.x, uv.y).dist(p) > 1e-7 * size.max(1.0) { // tol: relative, the vertex is on the surface
                    continue;
                }
                // On the curve itself, not just beside it: the curve's exact point there is the
                // vertex.
                let cross = across(work.cell, u1 - u0);
                if let Some(q) = contour::settle(&s, reach, uv, cross, 0.25)
                    && s.eval(q.x, q.y).dist(p) <= 1e-6 * size.max(1.0) // tol: relative, the vertex is on the curve
                {
                    hit = Some((i, v, uv));
                    break 'marks;
                }
            }
        }
        let Some((i, v, uv)) = hit else {
            k += 1;
            continue;
        };
        let mut first: Vec<Vec2> = run.uvs.iter().take(i + 1).copied().collect();
        first.push(uv);
        let mut second = vec![uv];
        second.extend(run.uvs.iter().skip(i + 1).copied());
        if let Some(slot) = work.runs.get_mut(k) {
            *slot = Run { uvs: first, ends: (run.ends.0, v) };
        }
        work.runs.push(Run { uvs: second, ends: (v, run.ends.1) });
    }
}

/// The points of `run` with exact points added between any two more than half a cell apart, so
/// its polyline follows the curve closely: where a run leaves the face nearly along its boundary,
/// the grid finds no point between the last cell it crossed and the vertex where it ends.
pub(super) fn densify(work: &Work, run: &Run, reach: &Reach) -> Vec<Vec2> {
    let s = &work.face.surface;
    let unit = |q: Vec2| Vec2::new(q.x / work.cell.x, q.y / work.cell.y);
    let mut out: Vec<Vec2> = run.uvs.first().copied().into_iter().collect();
    for w in run.uvs.windows(2) {
        let &[w0, w1] = w else { continue };
        let mut stack = vec![(w0, w1, 0)];
        let mut seg = Vec::new();
        while let Some((a, b, depth)) = stack.pop() {
            let len = unit(b - a).norm();
            if len <= 0.5 || depth >= 6 {
                seg.push(b);
                continue;
            }
            let mid = a.lerp(b, 0.5);
            match contour::settle(s, reach, mid, across(work.cell, b - a), 0.5 * len) {
                Some(m) => {
                    stack.push((m, b, depth + 1));
                    stack.push((a, m, depth + 1));
                }
                None => seg.push(b),
            }
        }
        out.extend(seg);
    }
    out
}

/// The point halfway along `run` in space.
pub(super) fn middle(work: &Work, run: &Run) -> Point3 {
    let q = run.uvs.get(run.uvs.len() / 2).copied().unwrap_or(Vec2::ZERO);
    work.face.surface.eval(q.x, q.y)
}

/// How near `run`'s polyline passes `p`, in lengths of the polyline's segment there.
pub(super) fn near(work: &Work, run: &Run, p: Point3) -> f64 {
    let s = &work.face.surface;
    let pts: Vec<Point3> = run.uvs.iter().map(|q| s.eval(q.x, q.y)).collect();
    let mut best = f64::INFINITY;
    for w in pts.windows(2) {
        let &[a, b] = w else { continue };
        let d = b - a;
        let t = ((p - a).dot(d) / d.dot(d).max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
        best = best.min(p.dist(a + d * t) / d.norm().max(f64::MIN_POSITIVE));
    }
    best
}

/// The exact point a share `f` of the way along `run`, by length in the grid's cells: the point
/// there on its polyline moved across it onto the curve.
pub(super) fn along(work: &Work, run: &Run, f: f64, g: &dyn Fn(Point3) -> f64) -> Point3 {
    let q = along_uv(work, run, f, g);
    work.face.surface.eval(q.x, q.y)
}

/// [`along`]'s point in the face's parameters.
pub(super) fn along_uv(work: &Work, run: &Run, f: f64, g: &dyn Fn(Point3) -> f64) -> Vec2 {
    let s = &work.face.surface;
    let unit = |q: Vec2| Vec2::new(q.x / work.cell.x, q.y / work.cell.y);
    let mut lens = vec![0.0];
    for w in run.uvs.windows(2) {
        if let &[a, b] = w {
            lens.push(lens.last().copied().unwrap_or(0.0) + unit(b - a).norm());
        }
    }
    let total = lens.last().copied().unwrap_or(0.0);
    let x = f * total;
    let i = lens.partition_point(|&l| l <= x).clamp(1, run.uvs.len().saturating_sub(1).max(1));
    let (Some(&l0), Some(&l1), Some(&u0), Some(&u1)) = (lens.get(i - 1), lens.get(i), run.uvs.get(i - 1), run.uvs.get(i)) else {
        return run.uvs.first().copied().unwrap_or(Vec2::ZERO);
    };
    let h = ((x - l0) / (l1 - l0).max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
    let q = u0.lerp(u1, h);
    let span = 0.5 * (l1 - l0).max(0.05); // tol: a share of a cell, the search's floor
    let dir = across(work.cell, u1 - u0);
    contour::settle_on(s, g, q, dir, span).unwrap_or(q)
}

/// How far a run's pcurve may lead its face from the run's curve.
const PCURVE_FIT: f64 = tol::LINEAR / 4.0;

fn nurbs_of(s: &BSpline) -> Option<NurbsCurve> {
    NurbsCurve::new(s.degree(), s.knots().to_vec(), s.control_points().to_vec(), None).ok()
}

/// The spline in the curve's parameter through the curve's points projected onto `s`, each from
/// the nearest of `hints` (the face's own points of the run), where the projection holds every
/// point and the face over the spline stays within [`PCURVE_FIT`] of the curve; else `None`. On
/// a face whose map is regular all along the curve, as a cap of the sweep, this is exact however
/// poorly the run's own points were found near a fold.
pub(super) fn projected(s: &Surface, curve: &Curve, range: (f64, f64), hints: &[Vec2]) -> Option<NurbsCurve> {
    let at: Vec<Point3> = hints.iter().map(|q| s.eval(q.x, q.y)).collect();
    let mut n = 32;
    while n <= 1024 {
        let ts: Vec<f64> = (0..=n).map(|k| range.0 + (range.1 - range.0) * k as f64 / n as f64).collect();
        let mut uvs = Vec::with_capacity(n + 1);
        let mut last: Option<Vec2> = None;
        for &t in &ts {
            let p = curve.eval(t);
            let hint = match last {
                Some(l) => l,
                None => {
                    let k = (0..at.len()).min_by(|&a, &b| {
                        let da = at.get(a).map_or(f64::INFINITY, |x| x.dist(p));
                        let db = at.get(b).map_or(f64::INFINITY, |x| x.dist(p));
                        da.total_cmp(&db)
                    })?;
                    *hints.get(k)?
                }
            };
            let uv = s.project_near(p, hint);
            if s.eval(uv.x, uv.y).dist(p) > PCURVE_FIT {
                return None;
            }
            uvs.push(uv);
            last = Some(uv);
        }
        let pts: Vec<Vec3> = uvs.iter().map(|q| Vec3::new(q.x, q.y, 0.0)).collect();
        let spline = BSpline::interpolate_at(&pts, &ts).ok()?;
        let fits = ts.windows(2).all(|w| match w {
            [t0, t1] => [0.25, 0.5, 0.75].iter().all(|f| {
                let t = t0 + (t1 - t0) * f;
                let q = spline.eval(t);
                s.eval(q.x, q.y).dist(curve.eval(t)) <= PCURVE_FIT
            }),
            _ => true,
        });
        if fits {
            return nurbs_of(&spline);
        }
        n *= 2;
    }
    None
}

/// The spline in the curve's parameter through a run's points `pts` on face `s`, in order from
/// the curve's start, each at the curve's parameter nearest its point, and how far the face over it
/// strays from the curve. Where the face's map nearly drops rank, as where a run ends on a fold of
/// a swept sheet, a projection onto the face lands on the wrong foot; the run's own points need
/// none.
pub(super) fn own_pcurve(s: &Surface, pts: &[Vec2], curve: &Curve, range: (f64, f64)) -> Result<(NurbsCurve, f64)> {
    let (lo, hi) = range;
    let spacing = 1e-9 * (hi - lo); // tol: a parameter, two samples that are one
    let (Some(&first), Some(&last)) = (pts.first(), pts.last()) else {
        return Err(Error::Numerical("a run with no points has no pcurve".into()));
    };
    let mut ts = vec![lo];
    let mut uvs = vec![first];
    for q in pts.iter().skip(1).take(pts.len().saturating_sub(2)) {
        let prev = ts.last().copied().unwrap_or(lo);
        let t = curve.project(s.eval(q.x, q.y), prev, hi);
        if t > prev + spacing && t < hi - spacing {
            ts.push(t);
            uvs.push(*q);
        }
    }
    ts.push(hi);
    uvs.push(last);
    let at: Vec<Vec3> = uvs.iter().map(|q| Vec3::new(q.x, q.y, 0.0)).collect();
    let spline = BSpline::interpolate_at(&at, &ts)?;
    let mut off = 0.0f64;
    for w in ts.windows(2) {
        let &[t0, t1] = w else { continue };
        for f in [0.25, 0.5, 0.75] {
            let t = t0 + (t1 - t0) * f;
            let q = spline.eval(t);
            off = off.max(s.eval(q.x, q.y).dist(curve.eval(t)));
        }
    }
    let nurbs = nurbs_of(&spline).ok_or_else(|| Error::Numerical("a run's pcurve is not a spline".into()))?;
    Ok((nurbs, off))
}

/// Where along the motion the body reaches deepest just beside the middle of `run`, on the side
/// it reaches: the face the run's face crosses there is swept by the body at that place.
pub(super) fn partner_place(work: &Work, run: &Run, reach: &Reach) -> Option<f64> {
    let s = &work.face.surface;
    let k = run.uvs.len() / 2;
    let (p, q) = (*run.uvs.get(k.saturating_sub(1))?, *run.uvs.get((k + 1).min(run.uvs.len().saturating_sub(1)))?);
    let m = *run.uvs.get(k)?;
    let dir = across(work.cell, q - p) * 0.01; // tol: a hundredth of a cell, beside the run
    [m + dir, m - dir]
        .into_iter()
        .map(|x| s.eval(x.x, x.y))
        .find(|&x| reach.holds(x))
        .map(|x| reach.deepest_place(x))
}
