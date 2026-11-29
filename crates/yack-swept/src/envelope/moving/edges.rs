// yack: the edges' planes of (tau, edge parameter): where each face beside an edge grazes the motion at it (M4, w-h5).
// Adapted from springrep@f2ad60e src/sweep/solid/moving/edges.rs (MIT OR Apache-2.0, (c) 2026 Springcraft, Inc.).
// Changes: yack's kernel paths; every read checked (no indexing, no expect: a missing edge, side or piece is an
//   `Error::Numerical`); BTreeMap for HashMap; `// tol:` marks.
//! The edges' planes of (τ, edge parameter): the curves along which each face beside an edge grazes
//! the motion at the edge, and the regions where the edge bounds what the motion carries outward,
//! each swept into a face of the result.

use std::collections::BTreeSet;
use std::rc::Rc;

use yack_base::kernel::{Error, Result};
use yack_boolean::pieces::PieceGeom;
use yack_math::kernel::{Point3, Vec2};
use yack_tol as tol;

use super::region::{self, Along, Plane};
use super::zeros::{self, Chain, Grid};
use super::{Ctx, Graze, Side};

/// Cells of the grid each way that grazing curves are looked for on.
const GRID: (usize, usize) = (256, 16);

fn missing(what: &str) -> Error {
    Error::Numerical(format!("a sweep's edge names a {what} that is not there"))
}

/// The sides of edge `e` whose faces move off their own surfaces: none where both are one face.
fn moving_sides(ctx: &Ctx, e: usize) -> Vec<usize> {
    let Some(edge) = ctx.edges.get(e) else { return Vec::new() };
    let [a, b] = edge.sides.as_slice() else { return Vec::new() };
    if a.1 == b.1 {
        return Vec::new();
    }
    [a, b].iter().enumerate().filter(|(_, s)| ctx.faces.get(s.1).is_some_and(|f| !f.still)).map(|(k, _)| k).collect()
}

/// The sides of edge `e` whose grazing curves are found: a seam's one face once, and of an edge
/// the two faces meet smoothly along, the one face's curve, which is the other's too.
fn grazing_sides(ctx: &Ctx, e: usize) -> Vec<usize> {
    let Some(edge) = ctx.edges.get(e) else { return Vec::new() };
    if let [a, b] = edge.sides.as_slice()
        && a.1 == b.1
    {
        return if ctx.faces.get(a.1).is_some_and(|f| f.still) { Vec::new() } else { vec![0] };
    }
    let moving = moving_sides(ctx, e);
    if moving.len() == 2 && smooth(ctx, e) {
        return vec![0];
    }
    moving
}

/// Whether the two faces beside edge `e` have one normal all along it.
fn smooth(ctx: &Ctx, e: usize) -> bool {
    let Some(edge) = ctx.edges.get(e) else { return false };
    let [a, b] = edge.sides.as_slice() else { return false };
    (0..=16).all(|k| {
        let t = edge.range.0 + (edge.range.1 - edge.range.0) * k as f64 / 16.0;
        ctx.normal_on(a.0, a.1, t).dot(ctx.normal_on(b.0, b.1, t)) >= 1.0 - 1e-9 // tol: a cosine, one normal
    })
}

/// The rate face `side` of edge `e` moves outward at the edge's point `t` at `tau`.
fn rate(ctx: &Ctx, e: usize, side: usize, tau: f64, t: f64) -> f64 {
    let Some(edge) = ctx.edges.get(e) else { return 0.0 };
    let Some(&(c, f)) = edge.sides.get(side) else { return 0.0 };
    let p = edge.curve.eval(t);
    ctx.normal_on(c, f, t).dot(ctx.twist(tau).at(p))
}

fn grid(ctx: &Ctx, e: usize) -> Grid {
    let r = ctx.edges.get(e).map_or((0.0, 1.0), |x| x.range);
    Grid { lo: Vec2::new(ctx.span.0, r.0), hi: Vec2::new(ctx.span.1, r.1), n: GRID }
}

/// Where two polylines cross: the index of each one's segment and the point.
fn crossings(a: &[Vec2], b: &[Vec2]) -> Vec<(usize, usize, Vec2)> {
    let mut out = Vec::new();
    for (i, wa) in a.windows(2).enumerate() {
        let &[p0, p1] = wa else { continue };
        let (p, r) = (p0, p1 - p0);
        for (j, wb) in b.windows(2).enumerate() {
            let &[q0, q1] = wb else { continue };
            let (q, s) = (q0, q1 - q0);
            let d = r.cross(s);
            if d.abs() <= f64::MIN_POSITIVE {
                continue;
            }
            let t = (q - p).cross(s) / d;
            let u = (q - p).cross(r) / d;
            if (0.0..1.0).contains(&t) && (0.0..1.0).contains(&u) {
                out.push((i, j, p + r * t));
            }
        }
    }
    out
}

/// The point near `p` where both `f` and `g` vanish, by Newton steps on differences `h` apart.
fn both(f: &dyn Fn(Vec2) -> f64, g: &dyn Fn(Vec2) -> f64, p: Vec2, h: Vec2) -> Vec2 {
    let mut x = p;
    for _ in 0..30 {
        let d = |k: &dyn Fn(Vec2) -> f64| {
            (
                (k(x + Vec2::new(h.x, 0.0)) - k(x - Vec2::new(h.x, 0.0))) / (2.0 * h.x),
                (k(x + Vec2::new(0.0, h.y)) - k(x - Vec2::new(0.0, h.y))) / (2.0 * h.y),
            )
        };
        let (fx, fy) = d(f);
        let (gx, gy) = d(g);
        let det = fx * gy - fy * gx;
        if det.abs() <= f64::MIN_POSITIVE {
            break;
        }
        let (fv, gv) = (f(x), g(x));
        let step = Vec2::new((fv * gy - gv * fy) / det, (fx * gv - gx * fv) / det);
        x = x - step;
        if step.x.abs() <= 1e-6 * h.x && step.y.abs() <= 1e-6 * h.y { // tol: relative to the difference step, Newton's convergence
            break;
        }
    }
    x
}

/// The vertex of the result where a grazing curve on edge `e` ends at `q`: on the start or the end
/// of the span, a place where the edge was cut there; at an end of the edge, a place along that
/// vertex's path; else a new vertex, one for each place of the plane `inner` holds.
fn end(ctx: &mut Ctx, e: usize, q: Vec2, inner: &mut Vec<(Vec2, usize)>) -> Result<usize> {
    let (span, range, id, v0, v1) = {
        let edge = ctx.edges.get(e).ok_or_else(|| missing("edge"))?;
        (ctx.span, edge.range, edge.id, edge.v0, edge.v1)
    };
    let near_tau = 1e-9 * (span.1 - span.0); // tol: relative, an end of the span
    let near_t = 1e-9 * (range.1 - range.0); // tol: relative, an end of the edge
    for (at, first) in [(span.0, true), (span.1, false)] {
        if (q.x - at).abs() > near_tau {
            continue;
        }
        let (cut, shift) = if first { (&ctx.cut0, 0) } else { (&ctx.cut1, ctx.cut0.pool.len()) };
        let list = cut.edges.get(&id).ok_or_else(|| missing("edge cut"))?;
        let mut best: Option<(f64, usize)> = None;
        for &pid in list {
            let pg = cut.pieces.get(pid).ok_or_else(|| missing("piece"))?;
            for (t, v) in [(pg.range.0, pg.v0), (pg.range.1, pg.v1)] {
                if best.is_none_or(|b| (t - q.y).abs() < b.0) {
                    best = Some(((t - q.y).abs(), v));
                }
            }
        }
        let (_, v) = best.ok_or_else(|| Error::Numerical("an edge with no pieces".into()))?;
        let p = *cut.pool.get(v).ok_or_else(|| missing("vertex"))?;
        let curve = ctx.edges.get(e).ok_or_else(|| missing("edge"))?.curve.clone();
        if p.dist(curve.eval(q.y)) > 1e-6 * ctx.size.max(1.0) { // tol: relative, the edge's own point there
            return Err(Error::Numerical("a grazing curve meets the start or end of a sweep where no root was found".into()));
        }
        return Ok(v + shift);
    }
    if (q.y - range.0).abs() <= near_t {
        return Ok(ctx.event(v0, q.x));
    }
    if (q.y - range.1).abs() <= near_t {
        return Ok(ctx.event(v1, q.x));
    }
    if let Some(&(_, v)) = inner.iter().find(|x| x.0.dist(q) <= 1e-9) { // tol: a parameter, one place
        return Ok(v);
    }
    let curve = ctx.edges.get(e).ok_or_else(|| missing("edge"))?.curve.clone();
    let p = ctx.pose(q.x).point(curve.eval(q.y));
    let v = ctx.vertex(p);
    inner.push((q, v));
    Ok(v)
}

/// Whether face `side` of edge `e` grazes the motion all along the edge over the whole span, as a
/// face of a box turned about a line through one of its edges does there: no curve of its plane
/// stands apart, and the edge is no boundary of what the face carries outward.
fn level(ctx: &Ctx, e: usize, side: usize) -> bool {
    let g = grid(ctx, e);
    let Some(edge) = ctx.edges.get(e) else { return true };
    let n = (32, 8);
    let mut most = 0.0f64;
    let mut speed = 0.0f64;
    for i in 0..=n.0 {
        for j in 0..=n.1 {
            let tau = g.lo.x + (g.hi.x - g.lo.x) * i as f64 / n.0 as f64;
            let t = g.lo.y + (g.hi.y - g.lo.y) * j as f64 / n.1 as f64;
            most = most.max(rate(ctx, e, side, tau, t).abs());
            speed = speed.max(ctx.twist(tau).at(edge.curve.eval(t)).norm());
        }
    }
    most <= 1e-12 * speed // tol: relative, a rate that is nothing all along
}

/// The grazing curves of every edge, each cut where the other face's crosses it, made pieces of
/// the result.
pub(crate) fn grazes(ctx: &mut Ctx) -> Result<()> {
    for e in 0..ctx.edges.len() {
        let sides = grazing_sides(ctx, e);
        let g = grid(ctx, e);
        let h = (g.hi - g.lo) * 1e-7; // tol: relative, a difference step
        let mut chains: Vec<(usize, Chain)> = Vec::new();
        for &s in &sides {
            if level(ctx, e, s) {
                continue;
            }
            let f = |q: Vec2| rate(ctx, e, s, q.x, q.y);
            chains.extend(zeros::chains(&f, g).into_iter().map(|c| (s, c)));
        }
        // Each chain's cuts: where along it (segment and point) and the vertex there.
        let mut cuts: Vec<Vec<(usize, Vec2, usize)>> = vec![Vec::new(); chains.len()];
        let mut inner: Vec<(Vec2, usize)> = Vec::new();
        for a in 0..chains.len() {
            for b in a + 1..chains.len() {
                let (Some((sa, ca)), Some((sb, cb))) = (chains.get(a), chains.get(b)) else { continue };
                if sa == sb {
                    continue;
                }
                let (sa, sb) = (*sa, *sb);
                for (i, j, p) in crossings(&ca.pts, &cb.pts) {
                    let fa = |q: Vec2| rate(ctx, e, sa, q.x, q.y);
                    let fb = |q: Vec2| rate(ctx, e, sb, q.x, q.y);
                    let q = both(&fa, &fb, p, h);
                    let v = end(ctx, e, q, &mut inner)?;
                    if let Some(list) = cuts.get_mut(a) {
                        list.push((i, q, v));
                    }
                    if let Some(list) = cuts.get_mut(b) {
                        list.push((j, q, v));
                    }
                }
            }
        }
        for (k, (side, chain)) in chains.iter().enumerate() {
            let mut pts = chain.pts.clone();
            let mut marks: Vec<(usize, Vec2, usize)> = cuts.get(k).cloned().unwrap_or_default();
            let (Some(&first), Some(&last)) = (pts.first(), pts.last()) else { continue };
            if chain.closed {
                // A closed curve is cut at its start and halfway round, so no piece ends where
                // it starts.
                pts.pop();
                let half = pts.len() / 2;
                let mid = pts.get(half).copied().ok_or_else(|| missing("point"))?;
                let v0 = end(ctx, e, first, &mut inner)?;
                let v1 = end(ctx, e, mid, &mut inner)?;
                pts.push(first);
                marks.push((0, first, v0));
                marks.push((half, mid, v1));
                marks.push((pts.len() - 1, first, v0));
            } else {
                let v0 = end(ctx, e, first, &mut inner)?;
                let v1 = end(ctx, e, last, &mut inner)?;
                marks.push((0, first, v0));
                marks.push((pts.len() - 1, last, v1));
            }
            // Order the cuts along the chain: by segment, then by distance from its start.
            let at = |i: usize| pts.get(i).copied().unwrap_or(Vec2::ZERO);
            marks.sort_by(|x, y| x.0.cmp(&y.0).then((x.1 - at(x.0)).norm().total_cmp(&(y.1 - at(y.0)).norm())));
            for w in marks.windows(2) {
                let &[(ia, pa, va), (ib, pb, vb)] = w else { continue };
                if va == vb && ia == ib {
                    continue;
                }
                let mut seg = vec![pa];
                seg.extend(pts.iter().skip((ia + 1).min(pts.len())).take((ib.min(pts.len().saturating_sub(1)) + 1).saturating_sub((ia + 1).min(pts.len()))).copied());
                if seg.last().is_some_and(|l| l.dist(pb) > 0.0) {
                    seg.push(pb);
                }
                seg.dedup_by(|x, y| x.dist(*y) <= 0.0);
                if seg.len() < 2 {
                    continue;
                }
                piece(ctx, e, *side, seg, (va, vb))?;
            }
        }
    }
    Ok(())
}

/// The piece of the result along the grazing curve of side `side` of edge `e` through `pts`.
fn piece(ctx: &mut Ctx, e: usize, side: usize, pts: Vec<Vec2>, ends: (usize, usize)) -> Result<()> {
    let g = grid(ctx, e);
    let scale = g.hi - g.lo;
    let norm = |p: Vec2| Vec2::new(p.x / scale.x, p.y / scale.y);
    let mut lens = vec![0.0];
    for w in pts.windows(2) {
        if let &[a, b] = w {
            lens.push(lens.last().copied().unwrap_or(0.0) + norm(b - a).norm());
        }
    }
    let total = lens.last().copied().unwrap_or(0.0);
    let h = scale * 1e-7; // tol: relative, a difference step
    let curve = ctx.edges.get(e).ok_or_else(|| missing("edge"))?.curve.clone();
    let (p0, p1) = (
        *ctx.pool.get(ends.0).ok_or_else(|| missing("vertex"))?,
        *ctx.pool.get(ends.1).ok_or_else(|| missing("vertex"))?,
    );
    let along = |s: f64| -> Point3 {
        let x = s * total;
        let i = lens.partition_point(|&l| l <= x).clamp(1, pts.len().saturating_sub(1).max(1));
        let (Some(&l0), Some(&l1), Some(&a), Some(&b)) = (lens.get(i - 1), lens.get(i), pts.get(i - 1), pts.get(i)) else {
            return p0;
        };
        let f = ((x - l0) / (l1 - l0).max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
        let q = a.lerp(b, f);
        let rate_of = |q: Vec2| rate(ctx, e, side, q.x, q.y);
        let q = zeros::settle(&rate_of, q, h);
        ctx.pose(q.x).point(curve.eval(q.y))
    };
    let (fitted, range) = super::super::grazing::fit_exact(&along, (0.0, 1.0), (p0, p1), ctx.size)?;
    ctx.pieces.push(PieceGeom { curve: Some(Rc::new(fitted)), range, v0: ends.0, v1: ends.1, tol: tol::LINEAR });
    let piece = ctx.pieces.len() - 1;
    let edge = ctx.edges.get(e).ok_or_else(|| missing("edge"))?;
    let mut faces = vec![edge.sides.get(side).ok_or_else(|| missing("side"))?.1];
    // Where the faces meet smoothly the one curve is where both graze.
    if let [a, b] = edge.sides.as_slice()
        && a.1 != b.1
        && moving_sides(ctx, e).len() == 2
        && smooth(ctx, e)
    {
        faces.push(if side == 0 { b.1 } else { a.1 });
    }
    for face in faces {
        ctx.grazes.push(Graze { edge: e, face, pts: pts.clone(), piece, ends });
    }
    Ok(())
}

/// The faces the edges sweep where they bound what the motion carries outward.
pub(crate) fn faces(ctx: &mut Ctx, feature: &str) -> Result<()> {
    for e in 0..ctx.edges.len() {
        let sides = moving_sides(ctx, e);
        if sides.is_empty() {
            continue;
        }
        let plane = plane_of(ctx, e)?;
        let g = grid(ctx, e);
        let reach = 1e-3 * (g.hi.x - g.lo.x).min(g.hi.y - g.lo.y); // tol: relative, the graph's reach
        let regions = plane.regions(reach)?;
        let curve = ctx.edges.get(e).ok_or_else(|| missing("edge"))?.curve.clone();
        let map = |q: Vec2| ctx.pose(q.x).point(curve.eval(q.y));
        let sheet = region::sheet(ctx, &plane, &map, &|_| true)?;
        let mut made = Vec::new();
        for region in &regions {
            let at = plane.inside(region, reach).ok_or_else(|| Error::Numerical("a region of an edge's sweep has no inside".into()))?;
            let speed = ctx.twist(at.x).omega.norm() * ctx.size + ctx.twist(at.x).v.norm();
            let fronts: Vec<usize> = sides.iter().copied().filter(|&s| rate(ctx, e, s, at.x, at.y) > 1e-12 * speed).collect(); // tol: relative, outward
            let pose = ctx.pose(at.x);
            let h = (g.hi - g.lo) * 1e-6; // tol: relative, a difference step
            let along_tau = map(at + Vec2::new(h.x, 0.0)) - map(at - Vec2::new(h.x, 0.0));
            let along_t = map(at + Vec2::new(0.0, h.y)) - map(at - Vec2::new(0.0, h.y));
            let normal = along_tau.cross(along_t);
            for &s in &fronts {
                // The face beside the edge lies inside what it sweeps: the swept face faces away
                // from it.
                let &(c, f) = ctx.edges.get(e).and_then(|x| x.sides.get(s)).ok_or_else(|| missing("side"))?;
                let (_, d) = curve.d1(at.y);
                let d = if ctx.body.coedge(c).reversed { -d } else { d };
                let into = pose.vector(ctx.normal_on(c, f, at.y).cross(d));
                let outward = if normal.dot(into) < 0.0 { normal } else { -normal };
                let (face, folds) = region::face(ctx, &plane, region, &sheet, at, outward, feature)?;
                made.push(Side { face, owner: f, whole: fronts.len() == 1, folds });
            }
        }
        ctx.sides.extend(made);
    }
    Ok(())
}

/// Edge `e`'s plane: its sides the edge cut at the span's start and end and the paths of its two
/// vertices, and the grazing curves on it.
fn plane_of(ctx: &mut Ctx, e: usize) -> Result<Plane> {
    let (range, id, ev0, ev1) = {
        let edge = ctx.edges.get(e).ok_or_else(|| missing("edge"))?;
        (edge.range, edge.id, edge.v0, edge.v1)
    };
    let mut plane = Plane::new(Vec2::new(ctx.span.1 - ctx.span.0, range.1 - range.0));
    let span = ctx.span;
    let (n0, np0) = (ctx.cut0.pool.len(), ctx.cut0.pieces.len());
    for (at, first) in [(span.0, true), (span.1, false)] {
        let (cut, shift, pshift) = if first { (&ctx.cut0, 0, 0) } else { (&ctx.cut1, n0, np0) };
        for &pid in cut.edges.get(&id).ok_or_else(|| missing("edge cut"))? {
            let pg = cut.pieces.get(pid).ok_or_else(|| missing("piece"))?;
            let a = plane.node(Vec2::new(at, pg.range.0), Some(pg.v0 + shift));
            let b = plane.node(Vec2::new(at, pg.range.1), Some(pg.v1 + shift));
            let pts = vec![Vec2::new(at, pg.range.0), Vec2::new(at, pg.range.1)];
            let line = Along::Line { piece: pid + pshift, origin: Vec2::new(at, 0.0), dir: Vec2::new(0.0, 1.0) };
            plane.link(a, b, pts, line);
        }
    }
    for (v, t) in [(ev0, range.0), (ev1, range.1)] {
        let stops = ctx.stops(v);
        for w in stops.windows(2) {
            let &[s0, s1] = w else { continue };
            let pid = ctx.path(v, s0, s1)?;
            let a = plane.node(Vec2::new(s0.0, t), Some(s0.1));
            let b = plane.node(Vec2::new(s1.0, t), Some(s1.1));
            let pts = vec![Vec2::new(s0.0, t), Vec2::new(s1.0, t)];
            let line = Along::Line { piece: pid, origin: Vec2::new(0.0, t), dir: Vec2::new(1.0, 0.0) };
            plane.link(a, b, pts, line);
        }
    }
    let mut seen: BTreeSet<usize> = BTreeSet::new();
    for gz in ctx.grazes.iter().filter(|g| g.edge == e) {
        if !seen.insert(gz.piece) {
            continue;
        }
        let (Some(&first), Some(&last)) = (gz.pts.first(), gz.pts.last()) else { continue };
        let a = plane.node(first, Some(gz.ends.0));
        let b = plane.node(last, Some(gz.ends.1));
        plane.link(a, b, gz.pts.clone(), Along::Piece(gz.piece, true));
    }
    Ok(plane)
}
